#include "app/vehicle/VehicleFileDependencies.h"

#include "config/VehicleMeshLookupProbe.h"
#include "core/AssetPath.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <system_error>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#ifdef OPENBUS_VEHICLE_DEPENDENCIES_PROBE_HOOKS
void vehicleDependenciesProbePoint(const char* stage);
#endif

namespace openbus::app::vehicle {
namespace {

constexpr std::size_t chunkSize = 64U * 1024;

enum class CandidateState { Missing, Regular, Unsupported };

// Do not open an unchecked replacement FIFO for blocking reads. Verify the
// opened handle itself, not just the preceding path status. This does not make
// disk or network I/O time-bounded.
class RegularFile {
  public:
    explicit RegularFile(const std::filesystem::path& path) {
#ifdef OPENBUS_VEHICLE_DEPENDENCIES_PROBE_HOOKS
        vehicleDependenciesProbePoint("before-open");
#endif
#ifdef _WIN32
        handle_ = CreateFileW(path.c_str(), GENERIC_READ,
                              FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
                              OPEN_EXISTING,
                              FILE_FLAG_OPEN_REPARSE_POINT | FILE_FLAG_SEQUENTIAL_SCAN, nullptr);
        BY_HANDLE_FILE_INFORMATION info{};
        if (handle_ != INVALID_HANDLE_VALUE &&
            (GetFileType(handle_) != FILE_TYPE_DISK ||
             !GetFileInformationByHandle(handle_, &info) ||
             (info.dwFileAttributes & (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_REPARSE_POINT)))) {
            CloseHandle(handle_);
            handle_ = INVALID_HANDLE_VALUE;
        }
#else
        handle_ = ::open(path.c_str(), O_RDONLY | O_NONBLOCK);
        struct stat info{};
        if (handle_ >= 0 && (::fstat(handle_, &info) != 0 || !S_ISREG(info.st_mode))) {
            ::close(handle_);
            handle_ = -1;
        }
#endif
    }
    ~RegularFile() {
#ifdef _WIN32
        if (handle_ != INVALID_HANDLE_VALUE) {
            CloseHandle(handle_);
        }
#else
        if (handle_ >= 0) {
            ::close(handle_);
        }
#endif
    }
    RegularFile(const RegularFile&) = delete;
    RegularFile& operator=(const RegularFile&) = delete;

    bool valid() const {
#ifdef _WIN32
        return handle_ != INVALID_HANDLE_VALUE;
#else
        return handle_ >= 0;
#endif
    }
    bool read(char* buffer, std::size_t capacity, std::size_t& count) {
#ifdef _WIN32
        DWORD readCount = 0;
        if (!ReadFile(handle_, buffer, static_cast<DWORD>(capacity), &readCount, nullptr)) {
            return false;
        }
        count = readCount;
#else
        ssize_t readCount;
        do {
            readCount = ::read(handle_, buffer, capacity);
        } while (readCount < 0 && errno == EINTR);
        if (readCount < 0) {
            return false;
        }
        count = static_cast<std::size_t>(readCount);
#endif
        return true;
    }

  private:
#ifdef _WIN32
    HANDLE handle_ = INVALID_HANDLE_VALUE;
#else
    int handle_ = -1;
#endif
};

CandidateState candidateState(const std::filesystem::path& requested,
                              std::filesystem::path& resolved, std::string& diagnostic) {
    // strictAccess avoids both stale path results and stale directory indexes.
    // It can still scan an arbitrarily large directory; it is not a work bound.
    resolved = openbus::assets::resolveCaseInsensitivePath(requested, true).lexically_normal();
    std::error_code error;
    const auto status = std::filesystem::status(resolved, error);
    if (error == std::errc::no_such_file_or_directory ||
        (!error && status.type() == std::filesystem::file_type::not_found)) {
        return CandidateState::Missing;
    }
    if (error || !std::filesystem::is_regular_file(status)) {
        diagnostic = "candidate is inaccessible or not a regular file";
        return CandidateState::Unsupported;
    }
    return CandidateState::Regular;
}

bool readSelected(const std::filesystem::path& path, std::vector<std::uint8_t>& bytes,
                  std::string& diagnostic) {
    RegularFile input(path);
    if (!input.valid()) {
        diagnostic = "cannot open selected regular source";
        return false;
    }
    std::array<char, chunkSize> buffer{};
    for (;;) {
        std::size_t count = 0;
        if (!input.read(buffer.data(), buffer.size(), count)) {
            diagnostic = "selected source read failed";
            return false;
        }
        if (count > VehicleFileDependencies::maxSourceBytes - bytes.size()) {
            diagnostic = "selected source exceeds snapshot limit";
            return false;
        }
        bytes.insert(bytes.end(), buffer.data(), buffer.data() + count);
        if (count == 0) {
            return true;
        }
    }
}

bool sameBytes(const std::filesystem::path& path, std::span<const std::uint8_t> bytes) {
    RegularFile input(path);
    if (!input.valid()) {
        return false;
    }
    std::array<char, chunkSize> buffer{};
    std::size_t offset = 0;
    for (;;) {
        std::size_t count = 0;
        if (!input.read(buffer.data(), buffer.size(), count) || count > bytes.size() - offset ||
            !std::equal(buffer.begin(), buffer.begin() + count, bytes.begin() + offset,
                        [](char left, std::uint8_t right) {
                            return static_cast<unsigned char>(left) == right;
                        })) {
            return false;
        }
        if (count == 0) {
            return offset == bytes.size();
        }
        offset += count;
    }
}

bool validAbsolutePath(const std::filesystem::path& path) {
    return path.is_absolute() && path.native().find(std::filesystem::path::value_type{}) ==
                                     std::filesystem::path::string_type::npos;
}

} // namespace

std::optional<VehicleFileDependencies>
VehicleFileDependencies::captureObserved(const VehicleMeshLookupTrace& trace,
                                         std::string& diagnostic) {
    diagnostic.clear();
    if (!trace.complete || trace.observations.empty() ||
        trace.observations.size() > maxCandidates || !trace.bundleEntry.empty()) {
        diagnostic = "incomplete lookup or selected bundle is unsupported";
        return std::nullopt;
    }
    try {
        std::size_t pathUnits = trace.selectedPath.native().size();
        if (pathUnits > maxPathUnits) {
            diagnostic = "observed paths exceed snapshot limit";
            return std::nullopt;
        }
        std::vector<std::filesystem::path> candidates;
        candidates.reserve(trace.observations.size());
        for (std::size_t index = 0; index < trace.observations.size(); ++index) {
            const auto& observation = trace.observations[index];
            if (!validAbsolutePath(observation.requested) ||
                !validAbsolutePath(observation.resolved) ||
                observation.requested.native().size() > maxPathUnits - pathUnits) {
                diagnostic = "invalid or oversized observed path";
                return std::nullopt;
            }
            pathUnits += observation.requested.native().size();
            if (observation.resolved.native().size() > maxPathUnits - pathUnits) {
                diagnostic = "observed paths exceed snapshot limit";
                return std::nullopt;
            }
            pathUnits += observation.resolved.native().size();
            if (observation.kind == VehicleMeshLookupKind::BundleExists && observation.matched) {
                diagnostic = "selected bundle is unsupported";
                return std::nullopt;
            }
            if (observation.kind != VehicleMeshLookupKind::BundleExists &&
                observation.kind != VehicleMeshLookupKind::RegularFile) {
                diagnostic = "unsupported lookup predicate";
                return std::nullopt;
            }
            const bool last = index + 1 == trace.observations.size();
            if (observation.matched != (last && !trace.selectedPath.empty()) ||
                (observation.matched && observation.resolved.lexically_normal() !=
                                            trace.selectedPath.lexically_normal())) {
                diagnostic = "observations do not describe the selected mesh";
                return std::nullopt;
            }
            std::filesystem::path resolved;
            const auto state = candidateState(observation.requested, resolved, diagnostic);
            if (state == CandidateState::Unsupported) {
                return std::nullopt;
            }
            if (resolved != observation.resolved.lexically_normal() ||
                (state == CandidateState::Regular) != observation.matched) {
                diagnostic = "fresh lookup differs from loader observation";
                return std::nullopt;
            }
            candidates.push_back(observation.requested);
        }
        return capture(candidates, trace.selectedPath, diagnostic);
    } catch (const std::filesystem::filesystem_error& error) {
        diagnostic = std::string("dependency lookup failed: ") + error.what();
        return std::nullopt;
    }
}

std::optional<VehicleFileDependencies>
VehicleFileDependencies::capture(std::span<const std::filesystem::path> candidates,
                                 const std::filesystem::path& expectedSelected,
                                 std::string& diagnostic) {
    diagnostic.clear();
    if (candidates.empty() || candidates.size() > maxCandidates ||
        (!expectedSelected.empty() && !validAbsolutePath(expectedSelected))) {
        diagnostic = "invalid candidate count or selected path";
        return std::nullopt;
    }
    try {
        VehicleFileDependencies result;
        std::size_t pathUnits = expectedSelected.native().size();
        if (pathUnits > maxPathUnits) {
            diagnostic = "candidate paths exceed snapshot limit";
            return std::nullopt;
        }
        for (const auto& candidate : candidates) {
            if (!validAbsolutePath(candidate) ||
                candidate.native().size() > maxPathUnits - pathUnits) {
                diagnostic = "invalid or oversized candidate path";
                return std::nullopt;
            }
            pathUnits += candidate.native().size();
            result.candidates_.push_back(candidate.lexically_normal());
            std::filesystem::path resolved;
            const auto state = candidateState(result.candidates_.back(), resolved, diagnostic);
            if (state == CandidateState::Unsupported) {
                return std::nullopt;
            }
            if (state == CandidateState::Regular) {
                if (resolved.native().size() > maxPathUnits) {
                    diagnostic = "resolved path exceeds snapshot limit";
                    return std::nullopt;
                }
                if (resolved != expectedSelected.lexically_normal()) {
                    diagnostic = "fresh lookup differs from loader selection";
                    return std::nullopt;
                }
                result.selectedPath_ = std::move(resolved);
                if (!readSelected(result.selectedPath_, result.selectedBytes_, diagnostic)) {
                    return std::nullopt;
                }
                break;
            }
        }
        if (result.selectedPath_.empty() && !expectedSelected.empty()) {
            diagnostic = "fresh lookup differs from loader selection";
            return std::nullopt;
        }
#ifdef OPENBUS_VEHICLE_DEPENDENCIES_PROBE_HOOKS
        vehicleDependenciesProbePoint("before-capture-recheck");
#endif
        if (!result.matches(diagnostic)) {
            return std::nullopt;
        }
        return result;
    } catch (const std::filesystem::filesystem_error& error) {
        diagnostic = std::string("dependency lookup failed: ") + error.what();
        return std::nullopt;
    }
}

bool VehicleFileDependencies::matches(std::string& diagnostic) const {
    diagnostic.clear();
    if (candidates_.empty()) {
        diagnostic = "empty dependency witness";
        return false;
    }
    try {
        for (std::size_t index = 0; index < candidates_.size(); ++index) {
            std::filesystem::path resolved;
            const auto state = candidateState(candidates_[index], resolved, diagnostic);
            if (state == CandidateState::Unsupported) {
                return false;
            }
            const bool selected = !selectedPath_.empty() && index + 1 == candidates_.size();
            if (selected) {
                if (state != CandidateState::Regular || resolved != selectedPath_ ||
                    !sameBytes(resolved, selectedBytes_)) {
                    diagnostic = "selected source or resolution changed";
                    return false;
                }
            } else if (state != CandidateState::Missing) {
                diagnostic = "previously missing candidate appeared";
                return false;
            }
        }
        return true;
    } catch (const std::filesystem::filesystem_error& error) {
        diagnostic = std::string("dependency lookup failed: ") + error.what();
        return false;
    }
}

} // namespace openbus::app::vehicle
