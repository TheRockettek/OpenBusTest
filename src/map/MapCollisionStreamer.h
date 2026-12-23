#pragma once

#include "map/MapConfigLoader.h"
#include "map/MapTileWindow.h"

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <utility>

class World;

namespace openbus::map {

enum class MapCollisionPublicationState {
    Missing,
    Pending,
    Failed,
    Published,
};

struct MapCollisionStaticBuildDiagnostics {
    std::size_t skippedProfiles = 0;
    std::size_t skippedSplines = 0;
    std::size_t sceneryCollisionMeshesMissing = 0;
    // The scenery index spans the whole map, not just this source tile.
    std::size_t sceneryIndexTileLoadFailures = 0;
    // Counts unresolved issue reports, not necessarily distinct placements.
    std::size_t sceneryIndexUnresolvedPlacements = 0;
    std::size_t failedSurfaceHeightMaps = 0;
    std::size_t sceneryTerrainPositionUncertainties = 0;
    // Counts distinct normalized path spellings, not unique filesystem identities.
    std::size_t profilesWithCollisionInputIssues = 0;
    std::string firstProfileCollisionInputIssue;
    std::size_t malformedSplineChainOffsets = 0;
    std::size_t unsupportedTileSections = 0;
    std::string firstUnsupportedTileSection;
    // May include a section already counted by unsupportedTileSections.
    std::size_t tileInputDiagnostics = 0;
    std::string firstTileInputDiagnostic;
    std::size_t profilesWithUnsupportedDirectives = 0;
    std::string firstUnsupportedProfileDirective;
    // Road connection evidence covers the whole map, not just this source tile.
    bool connectionIndexFinalized = false;
    std::size_t connectionInputIssues = 0;
    std::string firstConnectionInputIssue;
    std::size_t unresolvedConnections = 0;
};

struct MapCollisionTilePublication {
    bool mapTileExists = false;
    bool geometryResident = false;
    MapCollisionPublicationState terrain = MapCollisionPublicationState::Missing;
    MapCollisionPublicationState sourceTileStatic = MapCollisionPublicationState::Missing;
    std::optional<MapCollisionStaticBuildDiagnostics> staticBuildDiagnostics;
};

// Keeps collision resident around the moving vehicle instead of building ODE meshes for the
// complete map during startup. Explicit collision requests are independent of render residency.
class MapCollisionStreamer {
  public:
    MapCollisionStreamer(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                         World& world, int loadRadius = 1, int unloadRadius = 2,
                         std::vector<std::pair<int, int>> preloadedTerrainTiles = {});
    ~MapCollisionStreamer();

    // Explicit requests are retained until omitted by a subsequent update. They identify source
    // tiles, not a proof of coverage; callers must include every required source and terrain tile.
    // The center tile is prioritized first, followed by explicit requests, then visual neighbors.
    void update(double worldX, double worldY,
                const std::vector<MapTileCoordinate>& loadedGeometryTiles,
                const std::vector<MapTileCoordinate>& requestedCollisionTiles = {});
    void setRadius(int radius);
    void waitForPendingBuilds();
    // Waiting preserves the explicit requests supplied to the most recent update.
    void waitForTileCollision(double worldX, double worldY,
                              const std::vector<MapTileCoordinate>& loadedGeometryTiles);
    std::size_t loadedTileCount() const;

    // Owner-thread snapshot; geometry residency is supplied by the caller and must be current.
    // It assumes preloadedTerrainTiles really were preloaded into World, and that no other code
    // modifies the tracked World collision. Pending includes unscheduled work and retryable
    // failures; Failed means the retry limit was reached in the current desired window. Missing
    // terrain includes tiles with no terrain file. Published means only that this component's
    // generated data was published (possibly empty), even if geometry is no longer resident.
    // Roads are owned by their source tile, poles by their base tile, and builders can omit assets:
    // even both components Published cannot establish spatial coverage or safe driving. This query
    // neither schedules work nor verifies coverage, a vehicle footprint, or a swept path. Static
    // diagnostics exist only while that component is published; zero counts do not prove coverage.
    MapCollisionTilePublication
    tilePublication(int tileX, int tileY,
                    const std::vector<MapTileCoordinate>& loadedGeometryTiles) const;

  private:
    struct WorkerState;
    struct RetryState {
        std::size_t attempts = 0;
        std::chrono::steady_clock::time_point retryAt;
    };

    const MapDefinition& map_;
    std::filesystem::path omsiRoot_;
    World& world_;
    int loadRadius_;
    int unloadRadius_;
    std::unordered_map<std::uint64_t, std::pair<int, int>> loadedTiles_;
    std::unordered_set<std::uint64_t> preloadedTerrainKeys_;
    std::unordered_set<std::uint64_t> terrainLoadedKeys_;
    std::unordered_set<std::uint64_t> prefetchOnlyKeys_;
    std::vector<MapTileCoordinate> requestedCollisionTiles_;
    std::unordered_map<std::uint64_t, MapCollisionStaticBuildDiagnostics>
        completedCollisionDiagnostics_;
    std::unordered_map<std::uint64_t, RetryState> collisionRetries_;
    std::unordered_map<std::uint64_t, RetryState> terrainRetries_;
    std::unique_ptr<WorkerState> worker_;
};

} // namespace openbus::map
