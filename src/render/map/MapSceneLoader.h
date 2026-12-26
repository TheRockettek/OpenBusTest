#pragma once

// Builds static map content into a MapRenderer::Impl, loading tile content as
// it enters the active window and evicting inactive tile-local resources afterward.

#include "render/map/MapRendererInternal.h"
#include "render/map/PreparedMapScenery.h"
#include "render/map/SharedMapTextureImages.h"
#include "render/AssetRequestManager.h"
#include "config/SceneryObjectConfigLoader.h"
#include "map/geometry/MapRoadGeometry.h"
#include "map/geometry/MapSceneryGeometry.h"

#include <atomic>
#include <exception>
#include <future>
#include <memory>
#include <tuple>

namespace openbus::rendering {

class MapSceneLoader {
  public:
    enum class TileLoadStatus {
        Pending,
        Ready,
        Updated,
    };

    MapSceneLoader(const openbus::map::MapDefinition& map, std::size_t centerTileIndex,
                   std::size_t groundTextureIndex, const std::filesystem::path& omsiRoot,
                   MapRenderer::Impl& impl, AssetRequestManager& assetRequests,
                   std::optional<int> sceneryComplexityLimit = std::nullopt);
    ~MapSceneLoader();

    // Loads map-wide indexes and shared textures.
    void load(const std::vector<std::pair<int, int>>& initialTileCoordinates,
              const openbus::map::MapTileCoordinate& initialCenter);
    bool finishLoad(bool waitForCompletion);
    [[nodiscard]] std::shared_ptr<const openbus::map::MapRoadConnectionIndex>
    roadConnectionIndex() const noexcept;
    bool roadTrafficLaneNetworkReady() const noexcept {
        return loadFinished_ && !roadTrafficLaneNetworkDirty &&
               !pendingRoadTrafficLaneNetworkFinalization_.valid();
    }
    bool humanTrafficLaneNetworkReady() const noexcept {
        return loadFinished_ && !humanTrafficLaneNetworkDirty &&
               !pendingHumanTrafficLaneNetworkFinalization_.valid();
    }
    bool railTrafficLaneNetworkReady() const noexcept {
        return loadFinished_ && !railTrafficLaneNetworkDirty &&
               !pendingRailTrafficLaneNetworkFinalization_.valid();
    }
    // Loads render assets for active tiles that have not been loaded yet.
    TileLoadStatus loadActiveTiles(const std::vector<std::pair<int, int>>& tileCoordinates,
                                   const openbus::map::MapTileCoordinate& priorityCenter,
                                   bool waitForCompletion = false,
                                   bool failOnExhaustedRetries = false);
    // Call after the replacement window is ready; up to eight recently used inactive tiles within
    // one tile of the active window remain cached. Inactive placement scripts are restarted when
    // their owner tile becomes active again.
    void evictInactiveTileContent(const std::vector<std::pair<int, int>>& activeTileCoordinates);
    // Logs totals and skip summaries; call after the initial streaming update.
    void logSummary() const;

  private:
    using Impl = MapRenderer::Impl;

    struct PreparedTerrainTile {
        openbus::map::TerrainGrid grid;
    };

    struct PendingSceneryAsset {
        std::string key;
        std::shared_future<std::shared_ptr<PreparedSceneryAsset>> result;
    };

    struct TilePreparationFailure {
        std::size_t attempts = 0;
        std::chrono::steady_clock::time_point retryAfter;
        bool exhausted = false;
        bool terrainPreparation = false;
        std::string diagnostic;
    };

    struct PreparedRoadTile {
        std::vector<std::tuple<std::string, std::string, std::size_t>> skipped;
        std::unordered_set<std::string> editorOnlyProfileKeys;
        std::string waterError;
        std::optional<openbus::map::WaterData> waterData;
    };

    struct RoadSplineInput {
        openbus::map::MapSplinePlacement spline;
        std::filesystem::path profilePath;
        std::optional<openbus::map::MapSplineProfile> profile;
    };

    struct IndexedSceneryObject {
        std::string assetPath;
        openbus::map::MapSceneryPose pose;
        std::vector<std::string> labels;
        std::vector<openbus::map::MapTileRule> rules;
        int tileX = 0;
        int tileY = 0;
        bool transformValid = false;
        bool splineTerrainAlign = false;
    };
    struct IndexedAttachedObject {
        std::string assetPath;
        int parentId = 0;
        int attachmentIndex = 0;
        std::array<double, 3> rotationDegrees = {};
        std::vector<std::string> labels;
        std::vector<openbus::map::MapTileRule> rules;
        int tileX = 0;
        int tileY = 0;
        bool transformValid = false;
        bool splineTerrainAlign = false;
    };
    enum class MapObjectRecordKind {
        Scenery,
        Attached,
        SplineAttachment,
    };
    struct ResolvedSceneryPlacement {
        std::string assetPath;
        openbus::map::MapSceneryPose pose;
        bool worldHeightResolved = true;
    };

    // Phases, in execution order.
    void configureGroundTextures();
    void validateGroundTextures();
    bool loadTerrainTiles(const std::unordered_set<std::uint64_t>& tileKeys,
                          const openbus::map::MapTileCoordinate& priorityCenter,
                          bool waitForCompletion);
    void indexMapContent();
    void indexSceneryTrafficPathsMapWide();
    void indexSceneryLightsMapWide();
    void registerSceneryMapLights(const SceneryObjectConfig& metadata,
                                  const openbus::map::MapSceneryPose& pose, int tileX, int tileY,
                                  int objectId, const std::vector<std::string>& labels);
    [[nodiscard]] bool sceneryComplexityVisible(const SceneryObjectConfig& metadata) const noexcept;
    void refreshUnresolvedSceneryLights(int tileX, int tileY,
                                        const openbus::map::MapTileData& tile);
    bool finishTrafficLaneNetworkPreparation(bool waitForCompletion);
    void buildTileContent(const openbus::map::MapTileReference& tileReference,
                          const openbus::map::MapTileData& tile, PreparedRoadTile& preparedRoads);
    bool requestTileRoadPreparation(const openbus::map::MapTileData& tile,
                                    const openbus::map::MapTileReference& tileReference,
                                    std::uint64_t tileKeyValue);
    static PreparedRoadTile prepareRoadTile(const std::vector<RoadSplineInput>& splines, int tileX,
                                            int tileY, bool hasWaterMarker,
                                            const std::filesystem::path& waterPath);
    std::vector<std::string> collectTileSceneryAssets(const openbus::map::MapTileData& tile);
    void requestTileSceneryAssets(const std::vector<std::string>& assetKeys,
                                  std::uint64_t tileKeyValue);
    bool completeSceneryAssetPreparation(std::uint64_t tileKeyValue, bool waitForCompletion);
    bool sceneryAssetPreparationsReady(const std::vector<std::string>& assetKeys) const;
    bool tilePreparationRetryReady(std::uint64_t tileKeyValue) const;
    std::size_t storeSceneryBatch(Impl::ModelBatch batch);
    void recordTilePreparationFailure(std::uint64_t tileKeyValue, bool terrainPreparation,
                                      const std::string& stage, const std::filesystem::path& path,
                                      std::exception_ptr error, bool waitForCompletion);
    static Impl::ModelBatch makeSceneryBatch(const openbus::map::MapSceneryBatch& source);
    void resolveTrafficLightVariableParents();

    [[nodiscard]] std::optional<double> sampleTerrainHeight(int tileX, int tileY, double localX,
                                                            double localY) const;
    [[nodiscard]] std::optional<std::array<double, 3>> sampleTerrainNormal(double worldX,
                                                                           double worldY) const;
    [[nodiscard]] const openbus::map::TerrainGrid* sceneryPlacementTerrain(int tileX,
                                                                           int tileY) const;
    [[nodiscard]] std::filesystem::path
    resolveSceneryConfigPath(const std::string& assetPath) const;
    static std::string sceneryConfigIdentityKey(const std::filesystem::path& configPath);
    const SceneryObjectConfig* loadSceneryObjectMetadata(const std::string& assetPath);
    const std::vector<std::string>& loadCarparkVehicleList(int listIndex);
    const std::vector<std::size_t>& loadSceneryAsset(const std::filesystem::path& configPath,
                                                     bool prepareRenderAssets = true);
    const openbus::map::MapSplineProfile* cachedSplineProfile(const std::filesystem::path& path);
    bool applyTerrainAlignment(openbus::map::MapSceneryPose& pose, bool requested,
                               const std::string& description);
    std::optional<ResolvedSceneryPlacement> resolveMapSceneryPlacement(int objectId,
                                                                       bool useCache = true);

    const openbus::map::MapDefinition& map;
    std::size_t centerTileIndex;
    std::size_t groundTextureIndex;
    std::filesystem::path omsiRoot;
    Impl* impl_;
    AssetRequestManager* assetRequests_;
    std::unordered_map<std::uint64_t, openbus::map::TerrainGrid>& terrainByCoordinate;
    mutable std::unordered_map<std::uint64_t, openbus::map::TerrainGrid> sceneryPlacementTerrain_;
    mutable std::unordered_set<std::uint64_t> unavailableSceneryPlacementTerrain_;
    std::unordered_map<std::uint64_t, const openbus::map::MapTileReference*> terrainTileReferences_;
    std::unordered_map<std::uint64_t, std::future<PreparedTerrainTile>> pendingTerrainRequests;
    std::unordered_map<std::uint64_t, std::future<openbus::map::MapTileData>>
        pendingTileDataRequests;
    std::unordered_map<std::uint64_t, openbus::map::MapTileData> pendingTileContentData;
    std::unordered_set<std::uint64_t> initialTileParseCacheKeys_;
    std::unordered_map<std::uint64_t, openbus::map::MapTileData> initialTileParseCache_;
    std::unordered_map<std::uint64_t, std::vector<std::string>> pendingTileAssetKeys;
    std::unordered_map<std::uint64_t, std::future<PreparedRoadTile>> pendingTileRoadRequests;
    std::unordered_map<std::uint64_t, PreparedRoadTile> preparedTileRoads;
    std::unordered_map<std::uint64_t, std::vector<PendingSceneryAsset>> pendingTileSceneryRequests;
    std::unordered_map<std::string, std::shared_future<std::shared_ptr<PreparedSceneryAsset>>>
        pendingSceneryAssetRequests;
    std::unordered_map<std::string, std::shared_ptr<PreparedSceneryAsset>>
        preparedSceneryAssetConfigs;
    std::unordered_map<std::uint64_t, TilePreparationFailure> tilePreparationFailures;

    std::chrono::steady_clock::time_point mapLoadStart = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point lastTileProgressLog{};
    SkipSummaries skipped;
    std::shared_ptr<SharedMapTextureImages> sharedSceneryTextureImages_ =
        std::make_shared<SharedMapTextureImages>();
    std::future<void> mapIndexRequest_;
    bool loadStarted_ = false;
    bool loadFinished_ = false;

    std::unordered_map<std::string, std::string> sceneryConfigKeysByIdentity;
    std::unordered_map<std::string, bool> sceneryAssetRenderModes;
    std::unordered_map<std::string, std::vector<std::size_t>> sceneryAssetBatches;
    std::unordered_map<std::string, SceneryObjectConfig> sceneryObjectMetadata;
    std::unordered_map<int, std::vector<std::string>> carparkVehicleLists_;
    std::unordered_map<std::string, std::vector<ModelAttachmentPoint>> sceneryAttachmentPoints;
    std::unordered_map<std::string, std::vector<SceneryObjectTrafficPath>> sceneryTrafficPaths;
    struct EditorPassengerAsset {
        bool busStop = false;
        bool passengerCabin = false;
        bool hasBoundingBox = false;
        std::array<double, 6> boundingBox = {};
        std::vector<PassengerCabinPosition> positions;
    };
    std::unordered_map<std::string, EditorPassengerAsset> editorPassengerAssets;
    std::unordered_map<std::string,
                       std::vector<std::optional<openbus::map::MapTrafficSignalSchedule>>>
        sceneryTrafficLightSchedules;
    std::unordered_map<std::string, VehicleConfig> sceneryScriptConfigurations;
    std::unordered_map<std::string, std::vector<ModelScriptTexture>> sceneryModelScriptTextures;
    std::unordered_map<std::string, std::vector<ModelTextTexture>> sceneryModelTextTextures;
    std::unordered_map<std::string, std::vector<std::string>> sceneryModelFloatVariables;
    std::unordered_map<std::string, std::vector<std::string>> sceneryModelStringVariables;
    std::unordered_map<std::string, std::vector<std::string>> sceneryFreeTextureVariables;
    std::unordered_map<std::string, std::shared_ptr<Impl::SceneryRuntimeDefinition>>
        sceneryRuntimeDefinitions;
    std::unordered_set<std::string> sceneryAssetsNeedingVariables;
    std::unordered_set<std::string> sceneryTrafficLightAssets;
    std::unordered_set<std::string> poleCrashSceneryAssets;
    std::unordered_set<std::string> editorOnlySceneryAssets;
    std::unordered_set<std::string> absoluteHeightSceneryAssets;
    std::unordered_set<std::string> surfaceSceneryAssets;
    bool surfaceHeightFallbackEnabled = false;
    bool verboseAlphaMaterials = false;
    double carParkChancePercent_ = 50.0;
    std::optional<int> sceneryComplexityLimit_;

    std::unordered_map<std::string, openbus::map::MapSplineProfile> splineProfiles;
    std::unordered_set<std::string> failedSplineProfiles;
    std::unordered_set<std::string> editorOnlySplineProfiles;
    std::unordered_map<std::string, std::optional<double>> splineCantWidths;
    openbus::map::MapSplineCantWidthResolver splineCantWidth;

    std::size_t tilesProcessed = 0;
    std::size_t sceneryPlacementsParsed = 0;
    std::size_t sceneryAssetCollectionPasses = 0;
    std::size_t sceneryAssetPathResolutions = 0;
    std::size_t sceneryAssetRequestBatches = 0;
    std::size_t sceneryTextureLookups = 0;
    std::size_t sceneryTextureResolutions = 0;
    std::size_t splinePlacementsParsed = 0;
    bool roadTrafficLaneNetworkDirty = false;
    bool humanTrafficLaneNetworkDirty = false;
    bool railTrafficLaneNetworkDirty = false;
    std::future<openbus::map::MapTrafficLaneNetwork> pendingRoadTrafficLaneNetworkFinalization_;
    std::future<openbus::map::MapTrafficLaneNetwork> pendingHumanTrafficLaneNetworkFinalization_;
    std::future<openbus::map::MapTrafficLaneNetwork> pendingRailTrafficLaneNetworkFinalization_;
    bool terrainLoadPhaseLogged = false;
    std::unordered_map<int, IndexedSceneryObject> sceneryObjectsById;
    std::unordered_map<int, IndexedAttachedObject> attachedObjectsById;
    std::unordered_map<int, std::size_t> splineAttachmentTileById;
    std::unordered_map<int, std::unordered_set<std::size_t>> mapWideRoadSceneryPathIndexes;
    std::unordered_map<int, std::unordered_set<std::size_t>> mapWideHumanSceneryPathIndexes;
    std::unordered_map<int, std::unordered_set<std::size_t>> mapWideRailSceneryPathIndexes;
    std::unordered_map<std::uint64_t, openbus::map::WaterData> indexedTrafficWaterByTile;
    std::unordered_map<int, MapObjectRecordKind> mapObjectRecordKindsById;
    std::unordered_set<int> ambiguousMapObjectIds;
    std::unordered_map<int, std::uint64_t> mapObjectTileKeysById;
    std::unordered_map<int, std::string> mapObjectAssetPathsById;
    std::unordered_map<int, int> mapObjectVariableParentsById;
    std::unordered_map<int, openbus::map::MapSplinePlacementReference> mapSplinesById;
    std::unordered_set<int> ambiguousMapSplineIds;
    std::shared_ptr<openbus::map::MapRoadConnectionIndex> roadConnections;
    std::atomic<bool> roadConnectionIndexReady_{false};
    openbus::map::MapSplineChainResolver mapSplineResolver;
    std::unordered_map<int, ResolvedSceneryPlacement> resolvedPlacements;
    std::unordered_set<int> indexedSceneryLightObjects_;
    struct UnresolvedSceneryLightPlacement {
        int objectId;
        int tileX;
        int tileY;
        std::size_t firstLight;
        std::size_t lightCount;
    };
    std::vector<UnresolvedSceneryLightPlacement> unresolvedSceneryLightPlacements_;
    struct UnresolvedSplineLightPlacement {
        int objectId;
        int tileX;
        int tileY;
        std::size_t attachmentOrdinal;
        std::size_t poseIndex;
        std::size_t firstLight;
        std::size_t lightCount;
    };
    std::vector<UnresolvedSplineLightPlacement> unresolvedSplineLightPlacements_;
    std::map<std::tuple<std::uint64_t, int, std::size_t>,
             std::vector<std::optional<openbus::map::MapSceneryPose>>>
        resolvedLightSplinePoses;
    std::unordered_map<std::size_t, openbus::map::MapTileData> splineAttachmentParentTiles;
    std::unordered_set<int> resolvingPlacementIds;
    std::unordered_set<std::uint64_t> loadedTerrainTileKeys;
    std::unordered_set<std::uint64_t> loadedContentTileKeys;
    std::unordered_map<std::uint64_t, std::uint64_t> contentTileLastUseSequence_;
    std::uint64_t contentTileUseSequence_ = 0;
};

} // namespace openbus::rendering
