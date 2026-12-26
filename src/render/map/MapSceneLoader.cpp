// Map load orchestration: map indexing and streamed CPU tile data.

#include "render/map/MapSceneLoader.h"

#include "core/Utf8Path.h"
#include "map/geometry/MapSceneryGeometry.h"

#include <algorithm>
#include <cctype>

namespace openbus::rendering {

namespace {

double carParkChancePercent() {
    constexpr double defaultValue = 50.0;
    constexpr const char* environmentName = "OPENBUS_CARPARK_CHANCE_PERCENT";
    const char* value = openbus::getEnvironment(environmentName);
    if (value == nullptr) {
        return defaultValue;
    }
    try {
        std::size_t parsed = 0;
        const double percentage = std::stod(value, &parsed);
        if (value[parsed] != '\0' || !std::isfinite(percentage) || percentage < 0.0 ||
            percentage > 100.0) {
            throw std::invalid_argument("Expected a percentage from 0 to 100");
        }
        return percentage;
    } catch (const std::exception&) {
        gameLog.Warning(std::string("Invalid ") + environmentName +
                        "; using the default car-park occupancy of 50%");
        return defaultValue;
    }
}

} // namespace

std::string MapSceneLoader::sceneryConfigIdentityKey(const std::filesystem::path& configPath) {
    std::string key = openbus::pathToUtf8(configPath.lexically_normal());
#if defined(_WIN32) || defined(WIN32)
    std::transform(key.begin(), key.end(), key.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
#endif
    return key;
}

MapSceneLoader::MapSceneLoader(const openbus::map::MapDefinition& mapDefinition,
                               std::size_t centerTile, std::size_t groundTexture,
                               const std::filesystem::path& omsiRootDirectory,
                               MapRenderer::Impl& impl, AssetRequestManager& assetRequests,
                               std::optional<int> sceneryComplexityLimit)
    : map(mapDefinition), centerTileIndex(centerTile), groundTextureIndex(groundTexture),
      omsiRoot(omsiRootDirectory), impl_(&impl), assetRequests_(&assetRequests),
      terrainByCoordinate(impl.terrainByCoordinate),
      surfaceHeightFallbackEnabled(openbus::map::mapSurfaceHeightFallbackEnabled()),
      verboseAlphaMaterials(
          parseEnabledFlag(openbus::getEnvironment("OPENBUS_VERBOSE_TEXTURE_READ"))),
      roadConnections(
          std::make_shared<openbus::map::MapRoadConnectionIndex>(mapDefinition.coordinates)) {
    carParkChancePercent_ = carParkChancePercent();
    sceneryComplexityLimit_ = sceneryComplexityLimit;
    gameLog.Log(surfaceHeightFallbackEnabled ? "Surface-height compatibility rule enabled."
                                             : "Surface-height compatibility rule disabled by "
                                               "OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK.");
    gameLog.Log("Car-park vehicle occupancy chance: " + std::to_string(carParkChancePercent_) +
                "%.");
    gameLog.Log(sceneryComplexityLimit_.has_value()
                    ? "Scenery complexity limit: " + std::to_string(*sceneryComplexityLimit_) + "."
                    : "Scenery complexity filtering disabled; all authored levels are visible.");
    splineCantWidth =
        [this](const openbus::map::MapSplinePlacement& spline) -> std::optional<double> {
        const auto found = splineCantWidths.find(spline.assetPath);
        if (found != splineCantWidths.end()) {
            return found->second;
        }
        const auto* profile =
            cachedSplineProfile(resolveSplineProfile(map, omsiRoot, spline.assetPath));
        const std::optional<double> width =
            profile != nullptr ? openbus::map::mapSplineProfileCantHalfWidth(*profile)
                               : std::nullopt;
        splineCantWidths.emplace(spline.assetPath, width);
        return width;
    };
    mapSplineResolver =
        [this](int splineId) -> std::optional<openbus::map::MapSplinePlacementReference> {
        const auto found = mapSplinesById.find(splineId);
        if (found == mapSplinesById.end()) {
            return std::nullopt;
        }
        return found->second;
    };
}

bool MapSceneLoader::sceneryComplexityVisible(const SceneryObjectConfig& metadata) const noexcept {
    return openbus::map::mapSceneryComplexityVisible(metadata.complexity, sceneryComplexityLimit_);
}

MapSceneLoader::~MapSceneLoader() {
    if (mapIndexRequest_.valid()) {
        mapIndexRequest_.wait();
    }
    if (pendingRoadTrafficLaneNetworkFinalization_.valid()) {
        pendingRoadTrafficLaneNetworkFinalization_.wait();
    }
    if (pendingHumanTrafficLaneNetworkFinalization_.valid()) {
        pendingHumanTrafficLaneNetworkFinalization_.wait();
    }
    if (pendingRailTrafficLaneNetworkFinalization_.valid()) {
        pendingRailTrafficLaneNetworkFinalization_.wait();
    }
}

void MapSceneLoader::load(const std::vector<std::pair<int, int>>& initialTileCoordinates,
                          const openbus::map::MapTileCoordinate& initialCenter) {
    TraceScope trace("map", "MapSceneLoader::load");
    if (loadStarted_) {
        throw std::logic_error("Map scene loading was already started");
    }
    loadStarted_ = true;
    gameLog.Log("Map scene loading started: root=" + openbus::pathToUtf8(map.rootPath) +
                ", tiles=" + std::to_string(map.tiles.size()) + ".");
    {
        TraceScope textureConfigTrace("map", "MapSceneLoader.configureGroundTextures");
        configureGroundTextures();
    }
    constexpr std::size_t maxInitialTileParseCacheEntries = 8;
    std::vector<std::pair<int, int>> prioritizedInitialTiles = initialTileCoordinates;
    const auto tileDistanceSquared = [&initialCenter](const auto& coordinate) {
        const long long x = static_cast<long long>(coordinate.first) - initialCenter.first;
        const long long y = static_cast<long long>(coordinate.second) - initialCenter.second;
        return x * x + y * y;
    };
    std::sort(prioritizedInitialTiles.begin(), prioritizedInitialTiles.end(),
              [&](const auto& left, const auto& right) {
                  const long long leftDistance = tileDistanceSquared(left);
                  const long long rightDistance = tileDistanceSquared(right);
                  return leftDistance != rightDistance ? leftDistance < rightDistance
                                                       : left < right;
              });
    for (const auto& [tileX, tileY] : prioritizedInitialTiles) {
        initialTileParseCacheKeys_.insert(tileKey(tileX, tileY));
        if (initialTileParseCacheKeys_.size() == maxInitialTileParseCacheEntries) {
            break;
        }
    }
    gameLog.Log("Map phase: loading ground textures.");
    if (std::none_of(
            map.tiles.begin(), map.tiles.end(),
            [](const openbus::map::MapTileReference& tile) { return tile.hasTerrainFile; })) {
        throw std::runtime_error("No terrain files found in the selected map");
    }
    gameLog.Log("Map phase: indexing tile placements and traffic paths.");
    mapIndexRequest_ = assetRequests_->submit([this] {
        TraceScope indexTrace("map", "MapSceneLoader.indexMapContent");
        indexMapContent();
    });
}

bool MapSceneLoader::finishLoad(bool waitForCompletion) {
    std::optional<TraceScope> trace;
    if (!loadFinished_) {
        trace.emplace("map", "MapSceneLoader::finishLoad");
    }
    if (loadFinished_) {
        return true;
    }
    if (!loadStarted_) {
        throw std::logic_error("Map scene loading was not started");
    }
    if (waitForCompletion) {
        TraceScope waitTrace("map", "MapSceneLoader.finishLoad.waitForPreparation");
        mapIndexRequest_.wait();
    } else if (mapIndexRequest_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return false;
    }

    std::exception_ptr preparationError;
    try {
        mapIndexRequest_.get();
    } catch (...) {
        if (!preparationError) {
            preparationError = std::current_exception();
        }
    }
    if (preparationError) {
        loadFinished_ = true;
        std::rethrow_exception(preparationError);
    }
    {
        TraceScope textureValidationTrace("map",
                                          "MapSceneLoader.finishLoad.validateGroundTextures");
        validateGroundTextures();
    }
    loadFinished_ = true;
    return true;
}

bool MapSceneLoader::finishTrafficLaneNetworkPreparation(bool waitForCompletion) {
    const auto finishNetwork = [this, waitForCompletion](
                                   bool& dirty,
                                   std::future<openbus::map::MapTrafficLaneNetwork>& request,
                                   openbus::map::MapTrafficLaneNetwork& network,
                                   const char* networkName, bool roadNetwork) {
        if (dirty) {
            if (request.valid()) {
                throw std::logic_error(
                    "Traffic lane network changed during background finalization");
            }
            dirty = false;
            auto networkToFinalize = std::move(network);
            request = assetRequests_->submit([network = std::move(networkToFinalize)]() mutable {
                network.finalize();
                return network;
            });
            gameLog.Log("Map phase: preparing " + std::string(networkName) +
                        " traffic lane network asynchronously.");
        }
        if (!request.valid()) {
            return true;
        }
        if (waitForCompletion) {
            request.wait();
        } else if (request.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            return false;
        }
        network = request.get();
        if (roadNetwork) {
            const openbus::map::MapTrafficLaneNetworkStats laneStats = network.stats();
            gameLog.Log("Map road lane network: lanes=" + std::to_string(laneStats.lanes) +
                        ", unconnected lane ends=" + std::to_string(laneStats.deadEnds) +
                        ", unconnected ends within 3 m of an aligned lane start=" +
                        std::to_string(laneStats.nearMissDeadEnds) + ".");
        }
        return true;
    };

    const bool roadReady =
        finishNetwork(roadTrafficLaneNetworkDirty, pendingRoadTrafficLaneNetworkFinalization_,
                      impl_->roadTrafficLaneNetwork, "road", true);
    const bool humanReady =
        finishNetwork(humanTrafficLaneNetworkDirty, pendingHumanTrafficLaneNetworkFinalization_,
                      impl_->humanTrafficLaneNetwork, "human", false);
    const bool railReady =
        finishNetwork(railTrafficLaneNetworkDirty, pendingRailTrafficLaneNetworkFinalization_,
                      impl_->railTrafficLaneNetwork, "rail", false);
    return roadReady && humanReady && railReady;
}

std::vector<std::string>
MapSceneLoader::collectTileSceneryAssets(const openbus::map::MapTileData& tile) {
    ++sceneryAssetCollectionPasses;
    std::vector<std::string> assetKeys;
    std::unordered_set<std::string> requestedPaths;
    std::unordered_set<std::string> requestedKeys;
    std::unordered_set<int> visitedObjectIds;
    const auto addAsset = [&](const std::string& assetPath) {
        if (requestedPaths.contains(assetPath)) {
            return;
        }
        ++sceneryAssetPathResolutions;
        const std::filesystem::path configPath = resolveSceneryConfigPath(assetPath);
        if (configPath.empty()) {
            return;
        }
        bool prepareRenderAssets = true;
        if (sceneryComplexityLimit_.has_value()) {
            const SceneryObjectConfig* metadata = loadSceneryObjectMetadata(assetPath);
            prepareRenderAssets = metadata == nullptr || sceneryComplexityVisible(*metadata);
        }
        requestedPaths.insert(assetPath);
        const std::string key = openbus::pathToUtf8(configPath.lexically_normal());
        const std::string identityKey = sceneryConfigIdentityKey(configPath);
        const auto [canonicalKey, inserted] =
            sceneryConfigKeysByIdentity.try_emplace(identityKey, key);
        (void)inserted;
        sceneryAssetRenderModes.insert_or_assign(canonicalKey->second, prepareRenderAssets);
        if (requestedKeys.insert(identityKey).second) {
            assetKeys.push_back(canonicalKey->second);
        }
    };
    const auto addParentChain = [&](int parentId) {
        while (parentId != 0 && visitedObjectIds.insert(parentId).second) {
            const auto asset = mapObjectAssetPathsById.find(parentId);
            if (asset != mapObjectAssetPathsById.end()) {
                addAsset(asset->second);
            }
            const auto attached = attachedObjectsById.find(parentId);
            if (attached == attachedObjectsById.end()) {
                break;
            }
            parentId = attached->second.parentId;
        }
    };
    for (const openbus::map::MapSceneryPlacement& object : tile.sceneryObjects) {
        addAsset(object.assetPath);
    }
    for (const openbus::map::MapAttachedObject& object : tile.attachedObjects) {
        addAsset(object.assetPath);
        addParentChain(object.attachedToObjectId);
    }
    for (const openbus::map::MapSplineAttachment& attachment : tile.splineAttachments) {
        addAsset(attachment.assetPath);
    }
    std::sort(assetKeys.begin(), assetKeys.end());
    return assetKeys;
}

} // namespace openbus::rendering
