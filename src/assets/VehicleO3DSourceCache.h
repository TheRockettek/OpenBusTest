#pragma once

#include "assets/ObjLoader.h"
#include "core/PersistentArtifactCache.h"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>

namespace openbus::rendering {

// Experimental groundwork only. This is not wired into vehicle loading.
// The build must provide OPENBUS_VEHICLE_O3D_BUILD_ID from all parser, codec,
// ABI, compiler, library and compilation inputs before this can be enabled.
// An arbitrary or manually maintained version string is not sufficient.
// Cache-miss parsing has collection limits, but total transient allocations,
// the normal fallback parser, and shared-cache maintenance are not yet fully
// bounded. These must be addressed before integration into vehicle loading.
struct VehicleO3DSourceCacheSettings {
    bool enabled = false;
    // Must be the SAME directory and budget used by the geometry cache.
    std::filesystem::path directory;
    std::uint64_t budget = openbus::core::PersistentArtifactCache::defaultBudget;
};

struct VehicleO3DSourceCacheResult {
    std::shared_ptr<ParsedObj> mesh;
    bool cacheHit = false;
    std::string diagnostic;
};

// Synchronous by design: a future vehicle integration must call this on an
// asset worker and provide in-flight deduplication without retaining results
// by path. Cache operations have nonblocking, process-wide admission control.
VehicleO3DSourceCacheResult
loadVehicleO3DSourceCached(const std::filesystem::path& path,
                           const VehicleO3DSourceCacheSettings& settings);

namespace detail {
// Compare the entire current source with the snapshot, without another large
// allocation. This is a recheck, not a filesystem transaction or file lock.
bool vehicleO3DSourceMatches(const std::filesystem::path& path,
                             std::span<const std::uint8_t> snapshot);
} // namespace detail

} // namespace openbus::rendering
