#pragma once

#include "core/BusTypes.h"
#include "config/SceneryObjectConfigLoader.h"
#include "map/MapConfigLoader.h"
#include "map/geometry/MapSceneryPlacement.h"
#include "map/geometry/MapRoadGeometry.h"
#include "assets/O3DLoader.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace openbus::map {

struct MapRoadCollisionResult {
    std::vector<StaticCollisionMesh> meshes;
    std::vector<MapPoleCollision> poles;
    std::size_t tilesVisited = 0;
    std::size_t splineSectionsAdded = 0;
    std::size_t sceneryCollisionObjectsAdded = 0;
    std::size_t sceneryCollisionMeshesMissing = 0;
    std::size_t skippedProfiles = 0;
    std::size_t skippedSplines = 0;
    // Number of road sections whose present surface height map could not be applied.
    std::size_t failedSurfaceHeightMaps = 0;
    // Counts distinct normalized path spellings, not unique filesystem identities.
    std::size_t profilesWithCollisionInputIssues = 0;
    std::string firstProfileCollisionInputIssue;
    std::size_t malformedSplineChainOffsets = 0;
    std::size_t unsupportedTileSections = 0;
    std::string firstUnsupportedTileSection;
    // Tile diagnostics may include the same unsupported section reported above.
    std::size_t tileInputDiagnostics = 0;
    std::string firstTileInputDiagnostic;
    // Distinct normalized profile paths with directives not implemented by the parser.
    std::size_t profilesWithUnsupportedDirectives = 0;
    std::string firstUnsupportedProfileDirective;
    // Connection evidence covers all authored tiles, not only this source.
    std::size_t connectionInputIssues = 0;
    std::string firstConnectionInputIssue;
    std::size_t unresolvedConnections = 0;
    bool connectionIndexFinalized = false;
    // Set only by a successful single-source spline-only build.
    std::optional<std::pair<int, int>> splineSourceTile;
};

// Returns the optional collision height map using the runtime's texture search order.
// Strict access reports filesystem errors and bypasses cached path resolutions.
std::filesystem::path resolveRoadSurfaceHeightMap(const std::filesystem::path& mapRoot,
                                                  const std::filesystem::path& omsiRoot,
                                                  const std::filesystem::path& profilePath,
                                                  const std::string& texturePath,
                                                  bool strictAccess = false);

struct MapSceneryCollisionObject {
    int mapObjectId = 0;
    int sourceTileX = 0;
    int sourceTileY = 0;
    std::string assetPath;
    MapSceneryPose pose;
    double worldZ = 0.0;
    double minX = 0.0;
    double minY = 0.0;
    double maxX = 0.0;
    double maxY = 0.0;
    bool surface = false;
    bool absoluteHeight = false;
    bool surfaceHeightFallbackApplied = false;
    bool terrainHoleDirectivePresent = false;
    std::optional<SceneryPoleCrashConfiguration> poleCrash;
    std::array<double, 6> localBounds = {};
    std::vector<std::shared_ptr<openbus::rendering::ParsedObj>> meshes;
    std::vector<std::shared_ptr<openbus::rendering::ParsedObj>> modelMeshes;
};

struct MapSceneryTileLoadFailure {
    int tileX = 0;
    int tileY = 0;
    std::string detail;
};

struct MapSceneryPositioningIssue {
    int mapObjectId = 0;
    int sourceTileX = 0;
    int sourceTileY = 0;
    std::string assetPath;
    std::string detail;
};

struct MapSceneryCollisionIssue {
    int mapObjectId = 0;
    int sourceTileX = 0;
    int sourceTileY = 0;
    std::string assetPath;
    std::string detail;
};

struct MapSceneryCollisionSourceIssues {
    std::size_t count = 0;
    MapSceneryCollisionIssue first;
};

struct MapSplineHeightSample {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct MapSceneryCollisionIndexOptions {
    bool collectPositioningGeometry = false;
    bool collectSplineHeightSamples = false;
};

// Parsed once for streamed collision tiles. Large scenery meshes (bridges and custom
// junctions) are indexed into every tile their collision bounds overlap.
struct MapSceneryCollisionIndex {
    std::vector<MapSceneryCollisionObject> objects;
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> objectsByTile;
    std::vector<MapSceneryTileLoadFailure> tileLoadFailures;
    std::vector<MapSceneryPositioningIssue> positioningIssues;
    // Counts reports, which can include multiple issues for the same placement.
    std::size_t unresolvedCollisionPlacements = 0;
    std::size_t unresolvedAmbiguousPlacements = 0;
    std::optional<MapSceneryCollisionIssue> firstUnresolvedCollisionPlacement;
    std::optional<MapSceneryCollisionIssue> firstOtherUnresolvedCollisionPlacement;
    std::size_t terrainPositionUncertainPlacements = 0;
    std::optional<MapSceneryCollisionIssue> firstTerrainPositionUncertainty;
    // Source locations are diagnostic only: omitted geometry can extend beyond its source tile.
    std::map<std::pair<int, int>, MapSceneryCollisionSourceIssues> unresolvedBySourceTile;
    std::vector<MapSplineHeightSample> splineHeightSamples;
};

std::shared_ptr<const MapSceneryCollisionIndex>
buildMapSceneryCollisionIndex(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                              MapSceneryCollisionIndexOptions options = {});

// Builds map collision from road-profile strips and SCO/model scenery throughout the selected
// map. Scenery prefers authored [collision_mesh], then non-degenerate [boundingbox], then first-LOD
// O3D/X geometry. [nocollision] is honored unless the SCO also declares [surface].
MapRoadCollisionResult buildMapRoadCollision(const MapDefinition& map,
                                             const std::filesystem::path& omsiRoot);
// Builds only the requested tile; an absent tile returns an empty result.
MapRoadCollisionResult
buildMapRoadCollisionTile(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                          int tileX, int tileY, const MapRoadConnectionIndex* connections = nullptr,
                          const MapSceneryCollisionIndex* scenery = nullptr);
// Builds spline-strip collision for one tile without constructing the map-wide scenery index.
// Bounds generated road and surface-subdivision vertices; exceeding the limit throws
// std::length_error without returning partial collision. This is not a total memory limit.
MapRoadCollisionResult
buildMapSplineCollisionTile(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                            int tileX, int tileY,
                            const MapRoadConnectionIndex* connections = nullptr,
                            std::size_t maxGeneratedVertices = 4'000'000);
std::vector<MapPoleCollision>
buildMapPoleCollisionTile(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                          int tileX, int tileY, const MapSceneryCollisionIndex* scenery = nullptr);

// Metadata only, independent of geometry residency. Streaming workers retain this once per map.
// Resolve profile cant widths before finalizing joins; unavailable widths retain legacy cant.
MapRoadConnectionIndex loadMapRoadConnections(const MapDefinition& map,
                                              const std::filesystem::path& omsiRoot = {});

} // namespace openbus::map
