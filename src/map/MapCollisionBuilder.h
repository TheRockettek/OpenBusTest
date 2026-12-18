#pragma once

#include "core/BusTypes.h"
#include "config/SceneryObjectConfigLoader.h"
#include "map/MapConfigLoader.h"
#include "map/MapSceneryPlacement.h"
#include "map/MapRoadGeometry.h"
#include "assets/O3DLoader.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>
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
    std::vector<MapSplineHeightSample> splineHeightSamples;
};

std::shared_ptr<const MapSceneryCollisionIndex>
buildMapSceneryCollisionIndex(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                              MapSceneryCollisionIndexOptions options = {});

// Builds map collision from road-profile strips and SCO/model scenery throughout the selected
// map. Scenery prefers authored [collision_mesh], then non-degenerate [boundingbox], then first-LOD
// O3D geometry. [nocollision] is honored unless the SCO also declares [surface].
MapRoadCollisionResult buildMapRoadCollision(const MapDefinition& map,
                                             const std::filesystem::path& omsiRoot);
// Builds only the requested tile; an absent tile returns an empty result.
MapRoadCollisionResult
buildMapRoadCollisionTile(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                          int tileX, int tileY, const MapRoadConnectionIndex* connections = nullptr,
                          const MapSceneryCollisionIndex* scenery = nullptr);
// Builds spline-strip collision for one tile without constructing the map-wide scenery index.
MapRoadCollisionResult
buildMapSplineCollisionTile(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                            int tileX, int tileY,
                            const MapRoadConnectionIndex* connections = nullptr);
std::vector<MapPoleCollision>
buildMapPoleCollisionTile(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                          int tileX, int tileY, const MapSceneryCollisionIndex* scenery = nullptr);

// Metadata only, independent of geometry residency. Streaming workers retain this once per map.
// Resolve profile cant widths before finalizing joins; unavailable widths retain legacy cant.
MapRoadConnectionIndex loadMapRoadConnections(const MapDefinition& map,
                                              const std::filesystem::path& omsiRoot = {});

} // namespace openbus::map
