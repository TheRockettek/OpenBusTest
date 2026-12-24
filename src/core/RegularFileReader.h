#pragma once

#include <cstddef>
#include <filesystem>

namespace openbus {

// Reads only an opened regular file. Unsupported platforms and Linux systems
// without usable openat2 and procfs fail closed. Disk and network I/O may block.
class RegularFileReader {
  public:
    explicit RegularFileReader(const std::filesystem::path& path);
    ~RegularFileReader();
    RegularFileReader(const RegularFileReader&) = delete;
    RegularFileReader& operator=(const RegularFileReader&) = delete;

    [[nodiscard]] bool valid() const;
    bool read(char* buffer, std::size_t capacity, std::size_t& count);

  private:
#ifdef _WIN32
    void* handle_ = nullptr;
#else
    int handle_ = -1;
#endif
};

} // namespace openbus
