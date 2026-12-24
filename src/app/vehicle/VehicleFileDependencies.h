#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace openbus::app::vehicle {

struct VehicleMeshLookupTrace;

// Probe-only groundwork for one ordered lookup whose candidates are all tested
// as regular files. It is not a complete vehicle dependency manifest. OBJ
// material lookups and bundle parser semantics need separate coverage. The
// caller must build from these bytes or otherwise prove that the loader used
// the same bytes; ObjLoader's process-wide bundle cache does not provide that
// guarantee. This witness cannot make filesystem reads atomic.
// Limits are per lookup only; aggregate memory, directory scan work and I/O
// latency are not bounded. Final symlinks are rejected on Windows.
//
// The strict resolver deliberately bypasses AssetPath's process-wide caches.
// Thus capture fails if its result differs from the loader's observed result;
// this does not repair stale loader caches or make later reloads safe.
class VehicleFileDependencies {
  public:
    static constexpr std::size_t maxCandidates = 256;
    static constexpr std::size_t maxPathUnits = 32768;
    static constexpr std::size_t maxSourceBytes = 8U * 1024 * 1024;

    // expectedSelected is empty when the loader found no candidate. Paths
    // must be absolute. Only candidates through the selected file are kept.
    static std::optional<VehicleFileDependencies>
    capture(std::span<const std::filesystem::path> candidates,
            const std::filesystem::path& expectedSelected, std::string& diagnostic);

    // Validate the loader's observed predicates and resolutions before
    // capturing the ordered search. A selected bundle must be a regular file;
    // its entry name and complete file bytes are recorded, not parsed.
    static std::optional<VehicleFileDependencies>
    captureObserved(const VehicleMeshLookupTrace& trace, std::string& diagnostic);

    // Re-resolves every retained candidate and compares all selected bytes,
    // including size. Call around construction and publication/acceptance;
    // successful checks are observations, not a filesystem transaction.
    bool matches(std::string& diagnostic) const;

    const std::filesystem::path& selectedPath() const {
        return selectedPath_;
    }
    std::span<const std::uint8_t> selectedBytes() const {
        return selectedBytes_;
    }
    const std::string& selectedBundleEntry() const {
        return selectedBundleEntry_;
    }

  private:
    VehicleFileDependencies() = default;
    std::vector<std::filesystem::path> candidates_;
    std::filesystem::path selectedPath_;
    std::vector<std::uint8_t> selectedBytes_;
    std::string selectedBundleEntry_;
};

} // namespace openbus::app::vehicle
