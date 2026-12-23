#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace openbus::core {

// A private, disposable cache. Keys are compared byte-for-byte, not merely by hash.
// The caller remains responsible for validating the semantics of the payload.
class PersistentArtifactCache {
  public:
    static constexpr std::uint64_t defaultBudget = 5ULL * 1024 * 1024 * 1024;
    static constexpr std::size_t maxKeyBytes = 64U * 1024 * 1024;
    static constexpr std::size_t maxPayloadBytes = 128U * 1024 * 1024;

    PersistentArtifactCache(std::filesystem::path directory, std::uint64_t budget);
    std::optional<std::vector<std::byte>> read(std::span<const std::byte> key,
                                               std::string& diagnostic) const;
    bool write(std::span<const std::byte> key, std::span<const std::byte> payload,
               std::string& diagnostic) const;

  private:
    std::filesystem::path directory_;
    std::uint64_t budget_;
};

} // namespace openbus::core
