#pragma once

// Internal to the map renderer: shared helper types and the MapRenderer::Impl state.

#include "assets/O3DLoader.h"
#include "assets/ObjLoader.h"
#include "assets/TextureLoader.h"
#include "assets/XLoader.h"
#include "config/ModelConfigLoader.h"
#include "config/SceneryObjectConfigLoader.h"
#include "core/AssetPath.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Variables.h"
#include "map/geometry/MapSceneryPlacement.h"
#include "map/geometry/MapSplineGeometry.h"
#include "map/geometry/MapSplineProfile.h"
#include "map/traffic/MapTrafficRuntime.h"
#include "map/MapTileWindow.h"
#include "map/geometry/MapWaterGeometry.h"
#include "render/human/HumanMeshGeometry.h"
#include "render/human/HumanSkinning.h"
#include "render/math/MatrixMath.h"
#include "render/map/MapRenderer.h"
#include "render/map/StaticLightTileIndex.h"
#include "render/map/StaticLightViewCache.h"
#include "render/map/TreeSeason.h"
#include "scripting/ScriptRuntime.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <future>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace openbus::rendering {

namespace map_detail {

inline constexpr std::size_t MAX_SKIP_EXAMPLES = 3;
inline constexpr double MAP_VISIBILITY_RADIUS_METERS = 10000.0;
inline constexpr int DEFAULT_MAP_ACTIVE_TILE_RADIUS = 2;
inline constexpr int MAX_MAP_ACTIVE_TILE_RADIUS = 5;
inline constexpr double MAP_VISIBILITY_RADIUS_SQUARED =
    MAP_VISIBILITY_RADIUS_METERS * MAP_VISIBILITY_RADIUS_METERS;

std::vector<openbus::map::MapTrafficSignalRequest>
trafficSignalRequestsForPlayer(const std::vector<TrafficPathDebugSegment>& segments,
                               std::optional<std::array<double, 2>> playerBusPosition,
                               double playerSpeedMetersPerSecond);

double squaredDistanceToBounds(double x, double y, double minX, double minY, double maxX,
                               double maxY);

struct SkipSummary {
    std::size_t count = 0;
    std::vector<std::string> examples;
    LogLevel level = LogLevel::Info;
};

using SkipSummaries = std::map<std::string, SkipSummary>;

long long elapsedMilliseconds(std::chrono::steady_clock::time_point start);

std::string tileLabel(int x, int y);

void recordSkipped(SkipSummaries& summaries, const std::string& reason, const std::string& example,
                   std::size_t count = 1, LogLevel level = LogLevel::Warning);

void logSkipped(const SkipSummaries& summaries);

std::filesystem::path groundTexturePath(const openbus::map::MapDefinition& map,
                                        const std::filesystem::path& omsiRoot,
                                        const std::string& configuredPath);

std::filesystem::path normalizedAssetPath(const std::string& value);

std::filesystem::path findSceneryTexture(const std::filesystem::path& objectRoot,
                                         const std::filesystem::path& modelRoot,
                                         const std::filesystem::path& omsiRoot,
                                         const std::string& textureName);

std::uint64_t tileKey(int x, int y);

std::filesystem::path resolveSplineProfile(const openbus::map::MapDefinition& map,
                                           const std::filesystem::path& omsiRoot,
                                           const std::string& assetPath);

Matrix4 makeSceneryInstanceTransform(double x, double y, double z,
                                     const std::array<double, 6>& rotationDegrees,
                                     std::size_t rotationCount,
                                     const std::array<double, 9>* orientationMatrix);
Matrix4 bentPoleTransform(const Matrix4& baseTransform, const MapPoleState& state);

} // namespace map_detail

using namespace map_detail;

struct MapRenderer::Impl {
    openbus::map::MapCoordinates coordinates;
    double sceneryProjectionRadiusScale = 1.0;

    struct TileBuffer {
        int tileX = 0;
        int tileY = 0;
    };

    struct SeasonalSceneryTextures {
        std::array<std::filesystem::path, treeSeasonDirectories.size()> paths;
    };

    struct ModelBatch {
        std::filesystem::path sourceConfigPath;
        std::size_t vertexCount = 0;
        std::size_t indexCount = 0;
        std::shared_ptr<SeasonalSceneryTextures> seasonalSceneryTextures;
        std::array<double, 3> color = {1.0, 1.0, 1.0};
        double alpha = 1.0;
        int alphaMode = 0;
        TextureAddressMode textureAddressS = TextureAddressMode::Repeat;
        TextureAddressMode textureAddressT = TextureAddressMode::Repeat;
        std::array<float, 3> specularColor = {};
        std::array<float, 3> emissionColor = {};
        float specularPower = 8.0F;
        int renderType = 2;
        double detailFactor = 1.0;
        bool noZwrite = false;
        bool noZcheck = false;
        double boundingRadius = 0.0;
        bool cullBackFaces = false;
        bool helpArrow = false;
        int tileX = 0;
        int tileY = 0;
    };

    struct HumanModelAsset {
        std::vector<std::size_t> batchIndexes;
        std::vector<std::filesystem::path> texturePaths;
        std::vector<std::shared_future<std::shared_ptr<Image>>> textureImages;
        std::vector<HumanMeshGeometry> preparedGeometry;
        std::vector<std::size_t> geometryIndexByBatch;
        std::vector<int> materialIndexByBatch;
        HumanGaitParameters gait;
        std::optional<HumanJoints> joints;
        std::optional<double> seatHeight;
    };

    struct HumanModelConfiguration {
        std::filesystem::path modelConfigPath;
        ModelConfig configuration;
        HumanGaitParameters gait;
        std::optional<HumanJoints> joints;
        std::optional<double> seatHeight;
    };

    struct PendingHumanModel {
        std::filesystem::path humanConfigPath;
        std::future<HumanModelConfiguration> configurationRequest;
        std::optional<HumanModelConfiguration> configuration;
        std::vector<std::shared_future<std::shared_ptr<ParsedObj>>> meshRequests;
    };

    struct SceneryInstance {
        std::uint64_t motionObjectId = 0;
        std::size_t batchIndex = 0;
        std::optional<int> mapObjectId;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double boundingRadius = 0.0;
        bool poleCrash = false;
        Matrix4 baseTransform = {};
        Matrix4 transform = {};
        std::size_t scriptStateIndex = std::numeric_limits<std::size_t>::max();
        int sourceTileX = 0;
        int sourceTileY = 0;
    };

    struct SceneryInstanceReference {
        std::uint64_t chunkKey = 0;
        std::size_t instanceIndex = 0;
    };

    struct SceneryRuntimeDefinition {
        VehicleConfig configuration;
        std::vector<ModelScriptTexture> scriptTextures;
        std::vector<ModelTextTexture> textTextures;
        std::vector<std::string> floatVariables;
        std::vector<std::string> stringVariables;
        bool hasRuntime = false;
    };

    struct SceneryScriptState {
        openbus::scripting::SceneryObject variables;
        std::unique_ptr<ScriptRuntime> runtime;
        std::shared_ptr<SceneryRuntimeDefinition> definition;
        std::optional<openbus::map::MapTrafficSignalSchedule> trafficSignal;
        std::map<std::size_t, openbus::map::MapTrafficSignalSchedule> trafficSignalsByLightIndex;
        std::optional<int> mapObjectId;
        std::optional<int> variableParentId;
        std::optional<int> resolvedSignalParentObjectId;
        std::array<double, 3> worldPosition = {};
        bool trafficLightModel = false;
        std::vector<std::string> placementLabels;
        std::string assetKey;
        int ownerTileX = 0;
        int ownerTileY = 0;
        bool runtimeInitialized = false;
    };

    struct SceneryChunk {
        std::vector<SceneryInstance> instances;
    };

    std::vector<TileBuffer> terrainBuffers;
    std::unordered_map<std::uint64_t, openbus::map::TerrainGrid> terrainByCoordinate;
    std::vector<ModelBatch> sceneryBatches;
    std::vector<std::size_t> freeSceneryBatchIndexes;
    std::unordered_map<std::string, HumanModelAsset> humanTrafficModels;
    std::unordered_map<std::string, PendingHumanModel> pendingHumanTrafficModels;
    std::unordered_set<std::string> failedHumanTrafficModels;
    std::unordered_map<std::string, std::shared_future<std::shared_ptr<Image>>>
        humanTextureRequests;
    std::vector<MapPointLight> sceneryMapLights;
    std::uint64_t sceneryMapLightRevision = 0;
    mutable map_detail::StaticLightTileIndex sceneryMapLightIndex;
    mutable map_detail::StaticLightViewCache sceneryMapLightViewCache;
    std::vector<std::unique_ptr<SceneryScriptState>> sceneryScriptStates;
    std::vector<std::size_t> activeSceneryScriptStateIndices;
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> sceneryScriptStatesByTile;
    std::size_t sceneryScriptRuntimeCount = 0;
    std::unordered_map<std::uint64_t, SceneryChunk> sceneryChunks;
    std::unordered_map<std::uint64_t, std::vector<SceneryInstanceReference>>
        sceneryInstancesBySourceTile;
    mutable bool activeSceneryAssetSourcesCached = false;
    mutable std::optional<std::size_t> activeSceneryAssetSourcesSeasonIndex;
    mutable MapSceneryAssetSources activeSceneryAssetSourcesCache;
    mutable bool activeSceneryPlacementsCached = false;
    std::uint64_t activeSceneryPlacementsRevision = 1;
    mutable std::vector<MapSceneryPlacementSnapshot> activeSceneryPlacementsCache;
    std::size_t sceneryInstanceCount = 0;
    std::size_t sceneryObjectCount = 0;
    std::uint64_t trafficDebugGeometryRevision = 0;
    openbus::map::MapTrafficRouteNetwork trafficRouteNetwork;
    openbus::map::MapTrafficRouteNetwork roadTrafficRouteNetwork;
    openbus::map::MapTrafficLaneNetwork roadTrafficLaneNetwork;
    openbus::map::MapTrafficRouteNetwork humanTrafficRouteNetwork;
    openbus::map::MapTrafficLaneNetwork humanTrafficLaneNetwork;
    openbus::map::MapTrafficRouteNetwork railTrafficRouteNetwork;
    openbus::map::MapTrafficLaneNetwork railTrafficLaneNetwork;
    std::vector<TrafficPathDebugSegment> sceneryTrafficPathSegments;
    std::unordered_set<std::uint64_t> sceneryTrafficPathTileKeys;
    std::vector<EditorPassengerDebugObject> editorPassengerDebugObjects;
    std::vector<std::shared_ptr<openbus::map::MapTrafficSignalController>> trafficSignalControllers;
    std::unordered_map<int, std::vector<openbus::map::MapSplinePathOffset>>
        roadTrafficSplinePathOffsets;
    std::unordered_map<int, std::vector<openbus::map::MapSplinePathOffset>>
        humanTrafficSplinePathOffsets;
    std::unordered_map<int, std::vector<openbus::map::MapSplinePathOffset>>
        railTrafficSplinePathOffsets;
    std::vector<openbus::map::MapTrafficActor> trafficActors;
    std::unordered_map<std::uint64_t, std::size_t> terrainTilesByTile;
    std::unordered_map<std::uint64_t, std::size_t> sceneryObjectsByTile;
    MapRenderStats renderStats;
    std::filesystem::path omsiRoot;
    std::vector<openbus::map::MapTileCoordinate> mapTileCoordinates;
    int activeTileRadius = DEFAULT_MAP_ACTIVE_TILE_RADIUS;
    std::vector<openbus::map::MapTileCoordinate> activeTileCoordinates;
    std::vector<openbus::map::MapTileCoordinate> requestedTileCoordinates;
    std::unordered_set<std::uint64_t> activeTileKeys;
    std::optional<openbus::map::MapTileCoordinate> activeCenterTile;
    std::optional<openbus::map::MapTileCoordinate> requestedCenterTile;
    bool leftHandTraffic = false;
    bool showHelpArrows = false;
    SimulationState* simulationState = nullptr;
    std::vector<TreeSeasonPeriod> treeSeasons;

    ~Impl();
};

} // namespace openbus::rendering
