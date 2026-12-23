#include "core/PersistentArtifactCache.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <shared_mutex>
#include <sstream>
#include <stdexcept>
#include <system_error>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace openbus::core {
namespace {

constexpr std::array<unsigned char, 8> magic = {'O', 'B', 'V', 'R', 'C', '0', '0', '1'};
constexpr std::size_t headerSize = 28;
std::shared_mutex processMutex;
std::atomic<std::uint64_t> sequence{0};

void appendInteger(std::vector<std::byte>& bytes, std::uint64_t value, unsigned count) {
    for (unsigned i = 0; i < count; ++i) {
        bytes.push_back(static_cast<std::byte>((value >> (i * 8)) & 0xff));
    }
}

std::uint64_t integerAt(std::span<const std::byte> bytes, std::size_t offset, unsigned count) {
    std::uint64_t value = 0;
    for (unsigned i = 0; i < count; ++i) {
        value |= std::uint64_t{std::to_integer<unsigned char>(bytes[offset + i])} << (8 * i);
    }
    return value;
}

std::uint32_t checksum(std::span<const std::byte> first, std::span<const std::byte> second) {
    static constexpr auto table = [] {
        std::array<std::uint32_t, 256> values{};
        for (std::uint32_t index = 0; index != values.size(); ++index) {
            std::uint32_t value = index;
            for (int bit = 0; bit != 8; ++bit) {
                value = (value >> 1) ^ (0xedb88320U & (0U - (value & 1U)));
            }
            values[index] = value;
        }
        return values;
    }();
    std::uint32_t crc = 0xffffffffU;
    for (const auto bytes : {first, second}) {
        for (const std::byte byte : bytes) {
            crc = (crc >> 8) ^ table[(crc ^ std::to_integer<unsigned char>(byte)) & 0xffU];
        }
    }
    return crc ^ 0xffffffffU;
}

std::string entryName(std::span<const std::byte> key) {
    std::uint64_t hash = 14695981039346656037ULL;
    for (const std::byte byte : key) {
        hash = (hash ^ std::to_integer<unsigned char>(byte)) * 1099511628211ULL;
    }
    std::ostringstream name;
    name << "entry-" << std::hex << std::setfill('0') << std::setw(16) << hash << ".vrc";
    return name.str();
}

bool ownedName(const std::string& name, const std::string& suffix) {
    return name.starts_with("entry-") && name.ends_with(suffix);
}

bool cacheRequiresMaintenance(const std::filesystem::path& directory, std::uint64_t budget) {
    std::uint64_t total = 0;
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        const std::string name = entry.path().filename().string();
        if (!ownedName(name, ".vrc") && !ownedName(name, ".tmp")) {
            continue;
        }
        if (!std::filesystem::is_regular_file(entry.symlink_status())) {
            throw std::runtime_error("owned cache path is not a regular file");
        }
        if (ownedName(name, ".tmp")) {
            return true;
        }
        const auto size = entry.file_size();
        if (size > budget - total) {
            return true;
        }
        total += size;
    }
    return false;
}

bool trimCache(const std::filesystem::path& directory, std::uint64_t available,
               const std::filesystem::path* protectedPath = nullptr) {
    constexpr std::size_t evictionBatchSize = 128;
    struct Entry {
        std::filesystem::path path;
        std::uint64_t size;
        std::filesystem::file_time_type time;
    };
    std::uint64_t total = 0;
    std::uint64_t protectedSize = 0;
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        const std::string name = entry.path().filename().string();
        if (!ownedName(name, ".vrc") && !ownedName(name, ".tmp")) {
            continue;
        }
        if (!std::filesystem::is_regular_file(entry.symlink_status())) {
            throw std::runtime_error("owned cache path is not a regular file");
        }
        const auto size = entry.file_size();
        if (ownedName(name, ".tmp")) {
            if (!std::filesystem::remove(entry.path())) {
                throw std::runtime_error("could not remove interrupted cache temporary");
            }
            continue;
        }
        if (size > std::numeric_limits<std::uint64_t>::max() - total) {
            throw std::runtime_error("cache size overflow");
        }
        total += size;
        if (protectedPath && entry.path() == *protectedPath) {
            protectedSize = size;
        }
    }
    if (protectedSize > available) {
        return false;
    }
    if (total <= available) {
        return true;
    }
    const auto older = [](const Entry& first, const Entry& second) {
        return first.time < second.time;
    };
    {
        std::vector<Entry> entries;
        entries.reserve(evictionBatchSize);
        for (const auto& entry : std::filesystem::directory_iterator(directory)) {
            const auto path = entry.path();
            if (!ownedName(path.filename().string(), ".vrc") ||
                (protectedPath && path == *protectedPath)) {
                continue;
            }
            if (!std::filesystem::is_regular_file(entry.symlink_status())) {
                throw std::runtime_error("owned cache path is not a regular file");
            }
            Entry candidate{path, entry.file_size(), entry.last_write_time()};
            if (candidate.size == 0) {
                continue;
            }
            if (entries.size() < evictionBatchSize) {
                entries.push_back(std::move(candidate));
                std::push_heap(entries.begin(), entries.end(), older);
            } else if (older(candidate, entries.front())) {
                std::pop_heap(entries.begin(), entries.end(), older);
                entries.back() = std::move(candidate);
                std::push_heap(entries.begin(), entries.end(), older);
            }
        }
        if (entries.empty()) {
            throw std::runtime_error("cache size changed during maintenance");
        }
        std::sort(entries.begin(), entries.end(), older);
        for (const Entry& entry : entries) {
            if (total <= available) {
                break;
            }
            if (entry.size > total) {
                throw std::runtime_error("cache size changed during maintenance");
            }
            if (!std::filesystem::remove(entry.path)) {
                throw std::runtime_error("could not evict cache entry");
            }
            total -= entry.size;
        }
    }
    if (total > available) {
        throw std::runtime_error("cache maintenance incomplete; retry later");
    }
    return true;
}

void enforceBudget(const std::filesystem::path& directory, std::uint64_t budget,
                   const std::filesystem::path* protectedPath) {
    if (!trimCache(directory, budget, protectedPath)) {
        // A newly reduced budget can be smaller than the protected entry itself.
        // Enforcing that budget necessarily makes the entry evictable.
        trimCache(directory, budget);
    }
}

// Readers share both locks; writers and maintenance hold them exclusively.
// A crashed process releases its OS lock, allowing later temporary cleanup.
class CacheLock {
  public:
    enum class Mode { Shared, Exclusive };

    explicit CacheLock(const std::filesystem::path& directory, Mode mode = Mode::Exclusive)
        : exclusive_(processMutex, std::defer_lock), shared_(processMutex, std::defer_lock) {
        if (!(mode == Mode::Shared ? shared_.try_lock() : exclusive_.try_lock())) {
            return;
        }
        std::filesystem::create_directories(directory);
#ifdef _WIN32
        handle_ = CreateFileW((directory / "cache.lock").c_str(), GENERIC_READ | GENERIC_WRITE,
                              FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_ALWAYS,
                              FILE_ATTRIBUTE_NORMAL, nullptr);
        if (handle_ == INVALID_HANDLE_VALUE) {
            throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                    "open cache lock");
        }
        OVERLAPPED overlap{};
        const DWORD flags =
            LOCKFILE_FAIL_IMMEDIATELY | (mode == Mode::Exclusive ? LOCKFILE_EXCLUSIVE_LOCK : 0);
        locked_ = LockFileEx(handle_, flags, 0, 1, 0, &overlap) != 0;
        if (!locked_ && GetLastError() != ERROR_LOCK_VIOLATION) {
            const auto error = GetLastError();
            CloseHandle(handle_);
            handle_ = INVALID_HANDLE_VALUE;
            throw std::system_error(static_cast<int>(error), std::system_category(), "lock cache");
        }
#else
        handle_ = ::open((directory / "cache.lock").c_str(), O_CREAT | O_RDWR, 0600);
        if (handle_ < 0) {
            throw std::system_error(errno, std::generic_category(), "open cache lock");
        }
        locked_ = flock(handle_, (mode == Mode::Shared ? LOCK_SH : LOCK_EX) | LOCK_NB) == 0;
        if (!locked_ && errno != EWOULDBLOCK && errno != EAGAIN) {
            const int error = errno;
            ::close(handle_);
            handle_ = -1;
            throw std::system_error(error, std::generic_category(), "lock cache");
        }
#endif
    }
    ~CacheLock() {
        release();
    }
    void release() {
#ifdef _WIN32
        if (handle_ != INVALID_HANDLE_VALUE) {
            if (locked_) {
                OVERLAPPED overlap{};
                UnlockFileEx(handle_, 0, 1, 0, &overlap);
            }
            CloseHandle(handle_);
            handle_ = INVALID_HANDLE_VALUE;
        }
#else
        if (handle_ >= 0) {
            if (locked_) {
                flock(handle_, LOCK_UN);
            }
            ::close(handle_);
            handle_ = -1;
        }
#endif
        locked_ = false;
        if (shared_.owns_lock()) {
            shared_.unlock();
        }
        if (exclusive_.owns_lock()) {
            exclusive_.unlock();
        }
    }
    bool locked() const {
        return locked_;
    }

  private:
    std::unique_lock<std::shared_mutex> exclusive_;
    std::shared_lock<std::shared_mutex> shared_;
    bool locked_ = false;
#ifdef _WIN32
    HANDLE handle_ = INVALID_HANDLE_VALUE;
#else
    int handle_ = -1;
#endif
};

void writeExclusive(const std::filesystem::path& path, std::span<const std::byte> bytes,
                    bool& created) {
#ifdef _WIN32
    HANDLE file = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
                              FILE_ATTRIBUTE_NORMAL, nullptr);
    if (file == INVALID_HANDLE_VALUE) {
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "create cache temporary");
    }
    created = true;
    bool ok = true;
    std::size_t offset = 0;
    while (offset < bytes.size()) {
        DWORD written = 0;
        const DWORD chunk =
            static_cast<DWORD>(std::min<std::size_t>(bytes.size() - offset, 1U << 20));
        if (!WriteFile(file, bytes.data() + offset, chunk, &written, nullptr) || written == 0) {
            ok = false;
            break;
        }
        offset += written;
    }
    if (!CloseHandle(file)) {
        ok = false;
    }
#else
    const int file = ::open(path.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0600);
    if (file < 0) {
        throw std::system_error(errno, std::generic_category(), "create cache temporary");
    }
    created = true;
    bool ok = true;
    std::size_t offset = 0;
    while (offset < bytes.size()) {
        const auto written = ::write(file, bytes.data() + offset,
                                     std::min<std::size_t>(bytes.size() - offset, 1U << 20));
        if (written < 0 && errno == EINTR) {
            continue;
        }
        if (written <= 0) {
            ok = false;
            break;
        }
        offset += static_cast<std::size_t>(written);
    }
    if (::close(file) != 0) {
        ok = false;
    }
#endif
    if (!ok) {
        throw std::runtime_error("writing cache temporary failed");
    }
}

void replaceFile(const std::filesystem::path& from, const std::filesystem::path& to) {
#ifdef _WIN32
    if (!MoveFileExW(from.c_str(), to.c_str(),
                     MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "publish cache entry");
    }
#else
    std::filesystem::rename(from, to);
#endif
}

} // namespace

PersistentArtifactCache::PersistentArtifactCache(std::filesystem::path directory,
                                                 std::uint64_t budget)
    : directory_(std::move(directory)), budget_(budget) {}

std::optional<std::vector<std::byte>> PersistentArtifactCache::read(std::span<const std::byte> key,
                                                                    std::string& diagnostic) const {
    diagnostic.clear();
    try {
        std::vector<std::byte> savedKey;
        std::vector<std::byte> payload;
        std::uint64_t expectedChecksum = 0;
        {
            CacheLock lock(directory_, CacheLock::Mode::Shared);
            if (!lock.locked()) {
                diagnostic = "cache busy";
                return std::nullopt;
            }
            std::optional<CacheLock> maintenance;
            if (cacheRequiresMaintenance(directory_, budget_)) {
                lock.release();
                maintenance.emplace(directory_);
                if (!maintenance->locked()) {
                    diagnostic = "cache busy";
                    return std::nullopt;
                }
                trimCache(directory_, budget_);
            }
            if (key.size() > maxKeyBytes || budget_ < headerSize) {
                diagnostic = "key or budget exceeds cache limits";
                return std::nullopt;
            }
            const auto path = directory_ / entryName(key);
            std::error_code error;
            const auto status = std::filesystem::symlink_status(path, error);
            if (error == std::errc::no_such_file_or_directory ||
                status.type() == std::filesystem::file_type::not_found) {
                diagnostic = "miss";
                return std::nullopt;
            }
            if (error || !std::filesystem::is_regular_file(status)) {
                throw std::runtime_error("cache entry is not a regular file");
            }
            const auto size = std::filesystem::file_size(path);
            if (size < headerSize || size > headerSize + maxKeyBytes + maxPayloadBytes ||
                size > budget_) {
                throw std::runtime_error("cache entry size is invalid");
            }
            std::ifstream input(path, std::ios::binary);
            std::array<std::byte, headerSize> header{};
            input.read(reinterpret_cast<char*>(header.data()),
                       static_cast<std::streamsize>(header.size()));
            if (!input || !std::equal(magic.begin(), magic.end(), header.begin(),
                                      [](unsigned char a, std::byte b) {
                                          return a == std::to_integer<unsigned char>(b);
                                      })) {
                throw std::runtime_error("cache entry header or version is invalid");
            }
            const auto keySize = integerAt(header, 8, 8);
            const auto payloadSize = integerAt(header, 16, 8);
            if (keySize > maxKeyBytes || payloadSize > maxPayloadBytes ||
                headerSize + keySize + payloadSize != size) {
                throw std::runtime_error("cache entry lengths are invalid");
            }
            if (keySize != key.size()) {
                diagnostic = "key collision";
                return std::nullopt;
            }
            savedKey.resize(static_cast<std::size_t>(keySize));
            payload.resize(static_cast<std::size_t>(payloadSize));
            input.read(reinterpret_cast<char*>(savedKey.data()),
                       static_cast<std::streamsize>(savedKey.size()));
            input.read(reinterpret_cast<char*>(payload.data()),
                       static_cast<std::streamsize>(payload.size()));
            if (!input) {
                throw std::runtime_error("cache entry is truncated or checksum failed");
            }
            expectedChecksum = integerAt(header, 24, 4);
        }
        // The complete entry was copied while holding the interprocess lock.
        // Validation no longer blocks other cache readers or writers.
        if (checksum(savedKey, payload) != expectedChecksum) {
            throw std::runtime_error("cache entry is truncated or checksum failed");
        }
        if (!std::equal(key.begin(), key.end(), savedKey.begin())) {
            diagnostic = "key collision";
            return std::nullopt;
        }
        diagnostic = "hit";
        return payload;
    } catch (const std::exception& error) {
        diagnostic = error.what();
        return std::nullopt;
    }
}

bool PersistentArtifactCache::write(std::span<const std::byte> key,
                                    std::span<const std::byte> payload,
                                    std::string& diagnostic) const {
    diagnostic.clear();
    try {
        CacheLock lock(directory_);
        if (!lock.locked()) {
            diagnostic = "cache busy";
            return false;
        }
        std::filesystem::path destination;
        if (key.size() <= maxKeyBytes) {
            destination = directory_ / entryName(key);
        }
        if (key.size() > maxKeyBytes || payload.size() > maxPayloadBytes ||
            headerSize + key.size() + payload.size() > budget_) {
            enforceBudget(directory_, budget_, destination.empty() ? nullptr : &destination);
            diagnostic = "entry exceeds cache limits or budget";
            return false;
        }
        struct Temporary {
            std::filesystem::path path;
            bool created = false;
            ~Temporary() {
                if (created) {
                    std::error_code ignored;
                    std::filesystem::remove(path, ignored);
                }
            }
        } temporary;
        const std::uint64_t newSize = headerSize + key.size() + payload.size();
        if (!trimCache(directory_, budget_ - newSize, &destination)) {
            enforceBudget(directory_, budget_, &destination);
            diagnostic = "insufficient budget for atomic replacement";
            return false;
        }
        std::vector<std::byte> bytes;
        bytes.reserve(static_cast<std::size_t>(newSize));
        for (const auto byte : magic) {
            bytes.push_back(static_cast<std::byte>(byte));
        }
        appendInteger(bytes, key.size(), 8);
        appendInteger(bytes, payload.size(), 8);
        appendInteger(bytes, checksum(key, payload), 4);
        bytes.insert(bytes.end(), key.begin(), key.end());
        bytes.insert(bytes.end(), payload.begin(), payload.end());
        // The lock serializes cooperating processes; CREATE_NEW/O_EXCL also
        // guarantees that an abandoned or foreign name is never overwritten.
        temporary.path =
            directory_ /
            ("entry-" +
#ifdef _WIN32
             std::to_string(GetCurrentProcessId()) + "-" +
#else
             std::to_string(getpid()) + "-" +
#endif
             std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "-" +
             std::to_string(sequence.fetch_add(1, std::memory_order_relaxed)) + ".tmp");
        writeExclusive(temporary.path, bytes, temporary.created);
        replaceFile(temporary.path, destination);
        temporary.created = false;
        diagnostic = "stored";
        return true;
    } catch (const std::exception& error) {
        diagnostic = error.what();
        return false;
    }
}

} // namespace openbus::core
