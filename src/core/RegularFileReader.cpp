#include "core/RegularFileReader.h"

#include <array>
#include <cerrno>
#include <cstdio>
#include <limits>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/magic.h>
#include <sys/syscall.h>
#include <sys/vfs.h>
#if __has_include(<linux/openat2.h>)
#include <linux/openat2.h>
#define OPENBUS_HAS_OPENAT2_HEADER 1
#endif
#endif
#endif

namespace openbus {

#if defined(__linux__) && defined(O_PATH) && defined(OPENBUS_HAS_OPENAT2_HEADER) &&                \
    defined(SYS_openat2)
namespace {
int openThreadDescriptorDirectory() {
    const int root = ::open("/proc", O_PATH | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (root < 0) {
        return -1;
    }
    struct statfs info{};
    if (::fstatfs(root, &info) != 0 || info.f_type != PROC_SUPER_MAGIC) {
        ::close(root);
        return -1;
    }
    struct open_how how{};
    how.flags = O_PATH | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC;
    how.resolve = RESOLVE_BENEATH | RESOLVE_NO_MAGICLINKS | RESOLVE_NO_XDEV;
    const int directory =
        static_cast<int>(::syscall(SYS_openat2, root, "thread-self/fd", &how, sizeof(how)));
    ::close(root);
    return directory;
}
} // namespace
#endif

RegularFileReader::RegularFileReader(const std::filesystem::path& path) {
#ifdef _WIN32
    const HANDLE handle = CreateFileW(
        path.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
        OPEN_EXISTING, FILE_FLAG_OPEN_REPARSE_POINT | FILE_FLAG_SEQUENTIAL_SCAN, nullptr);
    BY_HANDLE_FILE_INFORMATION info{};
    if (handle == INVALID_HANDLE_VALUE) {
        return;
    }
    if (GetFileType(handle) != FILE_TYPE_DISK || !GetFileInformationByHandle(handle, &info) ||
        (info.dwFileAttributes & (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_REPARSE_POINT))) {
        CloseHandle(handle);
        return;
    }
    handle_ = handle;
#elif defined(__linux__) && defined(O_PATH) && defined(OPENBUS_HAS_OPENAT2_HEADER) &&              \
    defined(SYS_openat2)
    const int reference = ::open(path.c_str(), O_PATH | O_CLOEXEC);
    if (reference < 0) {
        return;
    }
    struct stat info{};
    if (::fstat(reference, &info) == 0 && S_ISREG(info.st_mode)) {
        const int directory = openThreadDescriptorDirectory();
        std::array<char, 32> descriptorName{};
        const int length =
            std::snprintf(descriptorName.data(), descriptorName.size(), "%d", reference);
        const int opened =
            directory >= 0 && length > 0 && static_cast<std::size_t>(length) < descriptorName.size()
                ? ::openat(directory, descriptorName.data(),
                           O_RDONLY | O_NONBLOCK | O_NOCTTY | O_CLOEXEC)
                : -1;
        if (directory >= 0) {
            ::close(directory);
        }
        struct stat openedInfo{};
        if (opened >= 0 && ::fstat(opened, &openedInfo) == 0 && S_ISREG(openedInfo.st_mode) &&
            openedInfo.st_dev == info.st_dev && openedInfo.st_ino == info.st_ino) {
            handle_ = opened;
        } else if (opened >= 0) {
            ::close(opened);
        }
    }
    ::close(reference);
#else
    (void)path;
#endif
}

RegularFileReader::~RegularFileReader() {
#ifdef _WIN32
    if (handle_) {
        CloseHandle(handle_);
    }
#else
    if (handle_ >= 0) {
        ::close(handle_);
    }
#endif
}

bool RegularFileReader::valid() const {
#ifdef _WIN32
    return handle_ != nullptr;
#else
    return handle_ >= 0;
#endif
}

bool RegularFileReader::read(char* buffer, std::size_t capacity, std::size_t& count) {
#ifdef _WIN32
    if (!valid() || capacity > std::numeric_limits<DWORD>::max()) {
        return false;
    }
    DWORD readCount = 0;
    if (!ReadFile(handle_, buffer, static_cast<DWORD>(capacity), &readCount, nullptr)) {
        return false;
    }
    count = readCount;
#else
    if (!valid() || capacity > static_cast<std::size_t>(std::numeric_limits<ssize_t>::max())) {
        return false;
    }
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

} // namespace openbus
