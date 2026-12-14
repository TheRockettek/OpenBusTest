// Map load orchestration: map indexing and streamed CPU tile data.

#include "render/map/MapSceneLoader.h"

#include "core/Utf8Path.h"
#include "map/MapSceneryGeometry.h"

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

void MapSceneLoader::requestTileSceneryAssets(const std::vector<std::string>& assetKeys,
                                              std::uint64_t tileKeyValue) {
    constexpr std::size_t maxPendingSceneryAssetPreparations = 8;
    std::size_t availablePreparations =
        pendingSceneryAssetRequests.size() < maxPendingSceneryAssetPreparations
            ? maxPendingSceneryAssetPreparations - pendingSceneryAssetRequests.size()
            : 0;
    std::vector<PendingSceneryAsset> requests;
    for (const std::string& key : assetKeys) {
        if (sceneryAssetBatches.contains(key) || preparedSceneryAssetConfigs.contains(key)) {
            continue;
        }
        auto request = pendingSceneryAssetRequests.find(key);
        if (request == pendingSceneryAssetRequests.end()) {
            if (availablePreparations == 0) {
                continue;
            }
            const std::filesystem::path path = openbus::pathFromUtf8(key);
            const std::filesystem::path omsiRootPath = omsiRoot;
            const auto textureImages = sharedSceneryTextureImages_;
            const auto renderMode = sceneryAssetRenderModes.find(key);
            const bool prepareRenderAssets =
                renderMode == sceneryAssetRenderModes.end() || renderMode->second;
            auto future =
                assetRequests_
                    ->submit([path, omsiRootPath, textureImages, prepareRenderAssets] {
                        TraceScope preparationTrace("map",
                                                    "MapSceneLoader.prepareSceneryAsset.work");
                        auto prepared = std::make_shared<PreparedSceneryAsset>();
                        try {
                            *prepared = prepareSceneryAsset(path, omsiRootPath, *textureImages,
                                                            false, prepareRenderAssets);
                        } catch (...) {
                            prepared->preparationError = std::current_exception();
                        }
                        return prepared;
                    })
                    .share();
            request = pendingSceneryAssetRequests.emplace(key, std::move(future)).first;
            --availablePreparations;
        }
        requests.push_back({key, request->second});
    }
    if (!requests.empty()) {
        ++sceneryAssetRequestBatches;
        pendingTileSceneryRequests.insert_or_assign(tileKeyValue, std::move(requests));
    }
}

bool MapSceneLoader::completeSceneryAssetPreparation(std::uint64_t tileKeyValue,
                                                     bool waitForCompletion) {
    auto request = pendingTileSceneryRequests.find(tileKeyValue);
    if (request == pendingTileSceneryRequests.end()) {
        return true;
    }
    for (const PendingSceneryAsset& assetRequest : request->second) {
        if (waitForCompletion) {
            assetRequest.result.wait();
        } else if (assetRequest.result.wait_for(std::chrono::seconds(0)) !=
                   std::future_status::ready) {
            return false;
        }
    }
    const bool requestedByActiveTile = pendingTileAssetKeys.contains(tileKeyValue);
    bool preparationSucceeded = true;
    std::exception_ptr batchPreparationError;
    std::filesystem::path failedAssetPath;
    std::vector<std::string> completedAssetKeys;
    completedAssetKeys.reserve(request->second.size());
    for (const PendingSceneryAsset& assetRequest : request->second) {
        std::shared_ptr<PreparedSceneryAsset> prepared;
        std::exception_ptr preparationError;
        try {
            prepared = assetRequest.result.get();
            if (!prepared) {
                throw std::runtime_error("worker returned no prepared asset");
            }
            preparationError = prepared->preparationError;
        } catch (...) {
            preparationError = std::current_exception();
        }
        if (preparationError) {
            preparationSucceeded = false;
            if (!batchPreparationError) {
                batchPreparationError = preparationError;
                failedAssetPath = assetRequest.key;
            }
        } else if (requestedByActiveTile && prepared &&
                   !sceneryAssetBatches.contains(assetRequest.key) &&
                   !preparedSceneryAssetConfigs.contains(assetRequest.key)) {
            preparedSceneryAssetConfigs.emplace(assetRequest.key, std::move(prepared));
        }
        completedAssetKeys.push_back(assetRequest.key);
    }
    if (batchPreparationError && requestedByActiveTile) {
        recordTilePreparationFailure(tileKeyValue, false, "scenery/model asset preparation",
                                     failedAssetPath, batchPreparationError, waitForCompletion);
    }
    pendingTileSceneryRequests.erase(request);
    for (const std::string& key : completedAssetKeys) {
        if (sceneryAssetBatches.contains(key) || preparedSceneryAssetConfigs.contains(key)) {
            pendingSceneryAssetRequests.erase(key);
            continue;
        }
        const bool stillRequested =
            std::any_of(pendingTileSceneryRequests.begin(), pendingTileSceneryRequests.end(),
                        [&key](const auto& tileRequest) {
                            return std::any_of(tileRequest.second.begin(), tileRequest.second.end(),
                                               [&key](const PendingSceneryAsset& assetRequest) {
                                                   return assetRequest.key == key;
                                               });
                        });
        if (!stillRequested) {
            pendingSceneryAssetRequests.erase(key);
        }
    }
    if (!preparationSucceeded && requestedByActiveTile) {
        pendingTileAssetKeys.erase(tileKeyValue);
    }
    return preparationSucceeded;
}

bool MapSceneLoader::sceneryAssetPreparationsReady(
    const std::vector<std::string>& assetKeys) const {
    return std::all_of(assetKeys.begin(), assetKeys.end(), [this](const std::string& key) {
        return sceneryAssetBatches.contains(key) || preparedSceneryAssetConfigs.contains(key);
    });
}

bool MapSceneLoader::tilePreparationRetryReady(std::uint64_t tileKeyValue) const {
    const auto failure = tilePreparationFailures.find(tileKeyValue);
    return failure == tilePreparationFailures.end() ||
           (!failure->second.exhausted &&
            std::chrono::steady_clock::now() >= failure->second.retryAfter);
}

void MapSceneLoader::recordTilePreparationFailure(std::uint64_t tileKeyValue,
                                                  bool terrainPreparation, const std::string& stage,
                                                  const std::filesystem::path& path,
                                                  std::exception_ptr error,
                                                  bool waitForCompletion) {
    std::string detail = "unknown error";
    try {
        if (error) {
            std::rethrow_exception(error);
        }
    } catch (const std::exception& exception) {
        detail = exception.what();
    } catch (...) {
    }

    if (waitForCompletion) {
        gameLog.Error("Map " + stage + " failed for " + openbus::pathToUtf8(path) + ": " + detail);
        std::rethrow_exception(error);
    }

    TilePreparationFailure& failure = tilePreparationFailures[tileKeyValue];
    if (failure.attempts == 0) {
        failure.terrainPreparation = terrainPreparation;
    }
    ++failure.attempts;
    failure.exhausted = failure.attempts >= 3;
    failure.diagnostic = stage + " failed for " + openbus::pathToUtf8(path) + ": " + detail;
    if (!failure.exhausted) {
        const auto retryDelay = std::chrono::milliseconds(250 * (1U << (failure.attempts - 1U)));
        failure.retryAfter = std::chrono::steady_clock::now() + retryDelay;
    }
    gameLog.Log(
        failure.exhausted ? LogLevel::Error : LogLevel::Warning,
        "Map " + stage + " failed for " + openbus::pathToUtf8(path) + ": " + detail +
            (failure.exhausted
                 ? "; automatic retries exhausted, retry after the tile leaves the active "
                   "window."
                 : "; retrying in " +
                       std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(
                                          failure.retryAfter - std::chrono::steady_clock::now())
                                          .count()) +
                       " ms (attempt " + std::to_string(failure.attempts) + " of 3)."));
}

bool MapSceneLoader::requestTileRoadPreparation(const openbus::map::MapTileData& tile,
                                                const openbus::map::MapTileReference& tileReference,
                                                std::uint64_t tileKeyValue) {
    if (pendingTileRoadRequests.contains(tileKeyValue) ||
        preparedTileRoads.contains(tileKeyValue)) {
        return true;
    }
    constexpr std::size_t maxPendingRoadPreparations = 8;
    if (pendingTileRoadRequests.size() >= maxPendingRoadPreparations) {
        return false;
    }
    std::vector<RoadSplineInput> splines;
    splines.reserve(tile.splines.size());
    for (const openbus::map::MapSplinePlacement& spline : tile.splines) {
        RoadSplineInput input;
        input.spline = spline;
        input.profilePath = resolveSplineProfile(map, omsiRoot, spline.assetPath);
        const std::string profileKey = openbus::pathToUtf8(input.profilePath.lexically_normal());
        const auto profile = splineProfiles.find(profileKey);
        if (profile != splineProfiles.end()) {
            input.profile = profile->second;
        }
        splines.push_back(std::move(input));
    }
    const int tileX = tile.reference.x;
    const int tileY = tile.reference.y;
    const bool hasWaterMarker = tile.hasWaterMarker;
    const std::filesystem::path waterPath = tileReference.waterPath;
    const bool hasWaterFile = tileReference.hasWaterFile;
    pendingTileRoadRequests.emplace(
        tileKeyValue, assetRequests_->submit([splines = std::move(splines), tileX, tileY,
                                              hasWaterMarker, waterPath, hasWaterFile] {
            TraceScope preparationTrace("map", "MapSceneLoader.prepareRoadTile.work");
            return prepareRoadTile(splines, tileX, tileY, hasWaterMarker && hasWaterFile,
                                   waterPath);
        }));
    return true;
}

std::shared_ptr<const openbus::map::MapRoadConnectionIndex>
MapSceneLoader::roadConnectionIndex() const noexcept {
    return roadConnectionIndexReady_.load(std::memory_order_acquire) ? roadConnections : nullptr;
}

MapSceneLoader::PreparedRoadTile
MapSceneLoader::prepareRoadTile(const std::vector<RoadSplineInput>& splines, int tileX, int tileY,
                                bool loadWater, const std::filesystem::path& waterPath) {
    PreparedRoadTile prepared;
    for (const RoadSplineInput& input : splines) {
        const openbus::map::MapSplinePlacement& spline = input.spline;
        const std::string description =
            map_detail::tileLabel(tileX, tileY) +
            (spline.elevated ? " [spline_h] asset=" : " [spline] asset=") + spline.assetPath;
        if (!spline.geometryValid) {
            prepared.skipped.emplace_back("[spline] sections with invalid numeric geometry",
                                          description, 1);
            continue;
        }
        const std::filesystem::path& profilePath = input.profilePath;
        if (profilePath.empty()) {
            prepared.skipped.emplace_back("spline profile files not found", description, 1);
            continue;
        }
        if (!input.profile.has_value()) {
            continue;
        }
        const openbus::map::MapSplineProfile& profile = *input.profile;
        const std::string profileKey = openbus::pathToUtf8(profilePath.lexically_normal());
        if (profile.editorOnly) {
            prepared.editorOnlyProfileKeys.insert(profileKey);
            continue;
        }
        if (profile.sections.empty()) {
            prepared.skipped.emplace_back("spline profiles with no graphical cross-section strips",
                                          openbus::pathToUtf8(profilePath.filename()), 1);
            continue;
        }
        for (const openbus::map::MapSplineProfileSection& section : profile.sections) {
            if (section.points.size() < 2) {
                prepared.skipped.emplace_back("spline profile strips with fewer than two points",
                                              openbus::pathToUtf8(profilePath.filename()), 1);
                continue;
            }
            if (section.textureIndex < 0 ||
                static_cast<std::size_t>(section.textureIndex) >= profile.textures.size()) {
                prepared.skipped.emplace_back("spline profile strips with invalid texture indices",
                                              openbus::pathToUtf8(profilePath.filename()) +
                                                  " index=" + std::to_string(section.textureIndex),
                                              1);
                continue;
            }
        }
    }
    if (loadWater) {
        try {
            auto water = openbus::map::loadWaterData(waterPath);
            prepared.waterData = std::move(water);
        } catch (const std::exception& error) {
            prepared.waterError = error.what();
        } catch (...) {
            prepared.waterError = "unknown error";
        }
    }
    return prepared;
}

MapSceneLoader::TileLoadStatus
MapSceneLoader::loadActiveTiles(const std::vector<std::pair<int, int>>& tileCoordinates,
                                const openbus::map::MapTileCoordinate& priorityCenter,
                                bool waitForCompletion, bool failOnExhaustedRetries) {
    const bool initialLoad = waitForCompletion || failOnExhaustedRetries;
    std::optional<TraceScope> trace;
    if (initialLoad) {
        trace.emplace("map", "MapSceneLoader::loadActiveTiles.initial");
    }
    std::unordered_set<std::uint64_t> activeTileKeys;
    activeTileKeys.reserve(tileCoordinates.size());
    for (const auto& [tileX, tileY] : tileCoordinates) {
        activeTileKeys.insert(tileKey(tileX, tileY));
    }
    std::unordered_set<std::uint64_t> terrainTileKeys = activeTileKeys;
    for (const auto& [tileX, tileY] : tileCoordinates) {
        for (int offsetY = -1; offsetY <= 1; ++offsetY) {
            for (int offsetX = -1; offsetX <= 1; ++offsetX) {
                terrainTileKeys.insert(tileKey(tileX + offsetX, tileY + offsetY));
            }
        }
    }
    for (auto failure = tilePreparationFailures.begin();
         failure != tilePreparationFailures.end();) {
        const bool stillRequested = failure->second.terrainPreparation
                                        ? terrainTileKeys.contains(failure->first)
                                        : activeTileKeys.contains(failure->first);
        if (!stillRequested) {
            failure = tilePreparationFailures.erase(failure);
        } else {
            ++failure;
        }
    }
    if (failOnExhaustedRetries) {
        for (const auto& [key, failure] : tilePreparationFailures) {
            const bool stillRequested = failure.terrainPreparation ? terrainTileKeys.contains(key)
                                                                   : activeTileKeys.contains(key);
            if (stillRequested && failure.exhausted) {
                throw std::runtime_error("Initial map tile loading failed: " + failure.diagnostic);
            }
        }
    }
    for (auto request = pendingTileDataRequests.begin();
         request != pendingTileDataRequests.end();) {
        if (!activeTileKeys.contains(request->first) ||
            loadedContentTileKeys.contains(request->first) ||
            pendingTileContentData.contains(request->first)) {
            request = pendingTileDataRequests.erase(request);
        } else {
            ++request;
        }
    }
    for (auto request = pendingTileContentData.begin(); request != pendingTileContentData.end();) {
        if (!activeTileKeys.contains(request->first)) {
            pendingTileAssetKeys.erase(request->first);
            preparedTileRoads.erase(request->first);
            request = pendingTileContentData.erase(request);
        } else {
            ++request;
        }
    }
    for (auto request = preparedTileRoads.begin(); request != preparedTileRoads.end();) {
        if (!activeTileKeys.contains(request->first)) {
            request = preparedTileRoads.erase(request);
        } else {
            ++request;
        }
    }
    for (auto request = pendingTileRoadRequests.begin();
         request != pendingTileRoadRequests.end();) {
        if (!activeTileKeys.contains(request->first)) {
            request = pendingTileRoadRequests.erase(request);
        } else {
            ++request;
        }
    }
    std::vector<std::uint64_t> sceneryPreparations;
    sceneryPreparations.reserve(pendingTileSceneryRequests.size());
    for (const auto& [key, request] : pendingTileSceneryRequests) {
        static_cast<void>(request);
        sceneryPreparations.push_back(key);
    }
    for (const std::uint64_t key : sceneryPreparations) {
        completeSceneryAssetPreparation(key, waitForCompletion);
    }
    for (auto request = pendingTerrainRequests.begin(); request != pendingTerrainRequests.end();) {
        if (!terrainTileKeys.contains(request->first)) {
            request = pendingTerrainRequests.erase(request);
        } else {
            ++request;
        }
    }
    for (auto cachedTile = initialTileParseCache_.begin();
         cachedTile != initialTileParseCache_.end();) {
        if (!activeTileKeys.contains(cachedTile->first)) {
            cachedTile = initialTileParseCache_.erase(cachedTile);
            continue;
        }
        pendingTileContentData.emplace(cachedTile->first, std::move(cachedTile->second));
        cachedTile = initialTileParseCache_.erase(cachedTile);
    }
    std::vector<const openbus::map::MapTileReference*> prioritizedActiveTiles;
    prioritizedActiveTiles.reserve(tileCoordinates.size());
    for (const auto& [tileX, tileY] : tileCoordinates) {
        const auto tileReference = terrainTileReferences_.find(tileKey(tileX, tileY));
        if (tileReference != terrainTileReferences_.end() &&
            !loadedContentTileKeys.contains(tileReference->first)) {
            prioritizedActiveTiles.push_back(tileReference->second);
        }
    }
    const auto tileDistanceSquared = [&](const auto* tile) {
        const long long x = static_cast<long long>(tile->x) - priorityCenter.first;
        const long long y = static_cast<long long>(tile->y) - priorityCenter.second;
        return x * x + y * y;
    };
    std::sort(prioritizedActiveTiles.begin(), prioritizedActiveTiles.end(),
              [&](const auto* left, const auto* right) {
                  const long long leftDistance = tileDistanceSquared(left);
                  const long long rightDistance = tileDistanceSquared(right);
                  return leftDistance != rightDistance
                             ? leftDistance < rightDistance
                             : std::pair{left->x, left->y} < std::pair{right->x, right->y};
              });
    constexpr std::size_t maxPendingTileParses = 8;
    std::optional<TraceScope> parseSubmissionTrace;
    if (initialLoad) {
        parseSubmissionTrace.emplace("map", "MapSceneLoader.submitActiveTileParses");
    }
    for (const openbus::map::MapTileReference* tileReference : prioritizedActiveTiles) {
        const std::uint64_t key = tileKey(tileReference->x, tileReference->y);
        if (!tilePreparationRetryReady(key) || pendingTileDataRequests.contains(key) ||
            pendingTileContentData.contains(key) ||
            (!waitForCompletion && pendingTileDataRequests.size() >= maxPendingTileParses)) {
            continue;
        }
        pendingTileDataRequests.emplace(
            key, assetRequests_->submit([tileReference = *tileReference] {
                TraceScope parseTrace("map", "MapSceneLoader.parseActiveTile.work");
                return openbus::map::loadMapTile(tileReference);
            }));
    }
    if (parseSubmissionTrace.has_value()) {
        parseSubmissionTrace->finish();
    }

    if (!terrainLoadPhaseLogged) {
        gameLog.Log("Map phase: loading terrain for the active tile window.");
        terrainLoadPhaseLogged = true;
    }
    bool contentChanged = false;
    if (initialLoad) {
        TraceScope terrainTrace("map", "MapSceneLoader.loadActiveTiles.terrain");
        contentChanged = loadTerrainTiles(terrainTileKeys, priorityCenter, waitForCompletion);
    } else {
        contentChanged = loadTerrainTiles(terrainTileKeys, priorityCenter, waitForCompletion);
    }
    const bool terrainReady =
        std::all_of(terrainTileKeys.begin(), terrainTileKeys.end(), [this](std::uint64_t key) {
            return !terrainTileReferences_.contains(key) || loadedTerrainTileKeys.contains(key);
        });
    const auto reportTileProgress = [&](const char* phase) {
        const auto now = std::chrono::steady_clock::now();
        if (now - lastTileProgressLog < std::chrono::seconds(1)) {
            return;
        }
        lastTileProgressLog = now;
        const auto countActive = [&activeTileKeys](const auto& requests) {
            return static_cast<std::size_t>(std::count_if(
                requests.begin(), requests.end(), [&activeTileKeys](const auto& entry) {
                    return activeTileKeys.contains(entry.first);
                }));
        };
        const AssetRequestManager::QueueStats workerStats = assetRequests_->queueStats();
        const std::size_t contentReady = static_cast<std::size_t>(std::count_if(
            tileCoordinates.begin(), tileCoordinates.end(), [this](const auto& coordinate) {
                return loadedContentTileKeys.contains(tileKey(coordinate.first, coordinate.second));
            }));
        std::size_t parseReady = 0;
        for (const auto& [key, request] : pendingTileDataRequests) {
            if (activeTileKeys.contains(key) &&
                request.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
                ++parseReady;
            }
        }
        std::size_t terrainReadyCount = 0;
        for (const std::uint64_t key : terrainTileKeys) {
            terrainReadyCount += loadedTerrainTileKeys.contains(key) ? 1U : 0U;
        }
        gameLog.Debug(
            "Map active tile progress: phase=" + std::string(phase) +
            ", terrain=" + std::to_string(terrainReadyCount) + "/" +
            std::to_string(terrainTileKeys.size()) + ", content=" + std::to_string(contentReady) +
            "/" + std::to_string(tileCoordinates.size()) +
            ", parse futures=" + std::to_string(countActive(pendingTileDataRequests)) + " (" +
            std::to_string(parseReady) + " ready), parsed waiting for assets=" +
            std::to_string(countActive(pendingTileContentData)) +
            ", scenery batches=" + std::to_string(countActive(pendingTileSceneryRequests)) +
            ", road preparations=" + std::to_string(countActive(pendingTileRoadRequests)) +
            ", prepared roads=" + std::to_string(countActive(preparedTileRoads)) +
            ", asset workers active/total=" + std::to_string(workerStats.activeWorkers) + "/" +
            std::to_string(workerStats.workerCount) +
            ", queued=" + std::to_string(workerStats.queuedTasks) +
            ", peak active/queued=" + std::to_string(workerStats.peakActiveWorkers) + "/" +
            std::to_string(workerStats.peakQueuedTasks) + ".");
    };
    bool laneNetworksReady = false;
    if (initialLoad) {
        TraceScope laneTrace("map", "MapSceneLoader.loadActiveTiles.finishLaneNetworks");
        laneNetworksReady = finishTrafficLaneNetworkPreparation(waitForCompletion);
    } else {
        laneNetworksReady = finishTrafficLaneNetworkPreparation(waitForCompletion);
    }
    if (!laneNetworksReady) {
        reportTileProgress("traffic lane preparation");
        return TileLoadStatus::Pending;
    }
    if (!terrainReady) {
        reportTileProgress("terrain");
        return TileLoadStatus::Pending;
    }
    std::optional<TraceScope> contentTrace;
    if (initialLoad) {
        contentTrace.emplace("map", "MapSceneLoader.prepareActiveTileContent");
    }
    for (const openbus::map::MapTileReference* tileReference : prioritizedActiveTiles) {
        const std::uint64_t key = tileKey(tileReference->x, tileReference->y);
        if (!activeTileKeys.contains(key) || loadedContentTileKeys.contains(key)) {
            continue;
        }
        if (!tilePreparationRetryReady(key)) {
            continue;
        }
        auto tileData = pendingTileContentData.find(key);
        if (tileData == pendingTileContentData.end()) {
            auto request = pendingTileDataRequests.find(key);
            if (request == pendingTileDataRequests.end()) {
                continue;
            }
            if (waitForCompletion) {
                request->second.wait();
            } else if (request->second.wait_for(std::chrono::seconds(0)) !=
                       std::future_status::ready) {
                continue;
            }
            openbus::map::MapTileData parsedTile;
            try {
                parsedTile = request->second.get();
            } catch (...) {
                const std::exception_ptr error = std::current_exception();
                pendingTileDataRequests.erase(request);
                recordTilePreparationFailure(key, false, "tile parsing", tileReference->textPath,
                                             error, waitForCompletion);
                continue;
            }
            pendingTileDataRequests.erase(request);
            tilePreparationFailures.erase(key);
            tileData = pendingTileContentData.emplace(key, std::move(parsedTile)).first;
        }
        auto assetKeys = pendingTileAssetKeys.find(key);
        if (assetKeys == pendingTileAssetKeys.end()) {
            assetKeys =
                pendingTileAssetKeys.emplace(key, collectTileSceneryAssets(tileData->second)).first;
        }
        if (assetKeys != pendingTileAssetKeys.end() &&
            !sceneryAssetPreparationsReady(assetKeys->second)) {
            if (waitForCompletion) {
                while (!sceneryAssetPreparationsReady(assetKeys->second)) {
                    reportTileProgress("scenery/model preparation");
                    if (!pendingTileSceneryRequests.contains(key)) {
                        requestTileSceneryAssets(assetKeys->second, key);
                    }
                    if (pendingTileSceneryRequests.contains(key)) {
                        static_cast<void>(completeSceneryAssetPreparation(key, true));
                    }
                }
            } else {
                if (!pendingTileSceneryRequests.contains(key)) {
                    requestTileSceneryAssets(assetKeys->second, key);
                }
                continue;
            }
        }
        if (!requestTileRoadPreparation(tileData->second, *tileReference, key)) {
            continue;
        }
        if (!preparedTileRoads.contains(key)) {
            auto roadRequest = pendingTileRoadRequests.find(key);
            if (roadRequest == pendingTileRoadRequests.end()) {
                throw std::logic_error("Active map tile has no road preparation request");
            }
            if (waitForCompletion) {
                roadRequest->second.wait();
            } else if (roadRequest->second.wait_for(std::chrono::seconds(0)) !=
                       std::future_status::ready) {
                continue;
            }
            try {
                preparedTileRoads.emplace(key, roadRequest->second.get());
            } catch (...) {
                const std::exception_ptr error = std::current_exception();
                pendingTileRoadRequests.erase(roadRequest);
                recordTilePreparationFailure(key, false, "road geometry preparation",
                                             tileReference->textPath, error, waitForCompletion);
                continue;
            }
            pendingTileRoadRequests.erase(roadRequest);
        }
        tilePreparationFailures.erase(key);
        gameLog.Trace("Map phase: loading active tile " +
                      tileLabel(tileReference->x, tileReference->y) + ".");
        const auto roadData = preparedTileRoads.find(key);
        if (roadData == preparedTileRoads.end()) {
            throw std::logic_error("Active map tile road data was not prepared");
        }
        refreshUnresolvedSceneryLights(tileReference->x, tileReference->y, tileData->second);
        buildTileContent(*tileReference, tileData->second, roadData->second);
        loadedContentTileKeys.insert(key);
        pendingTileContentData.erase(tileData);
        pendingTileAssetKeys.erase(key);
        preparedTileRoads.erase(roadData);
        contentChanged = true;
        resolveTrafficLightVariableParents();
        if (!waitForCompletion) {
            break;
        }
    }
    if (contentTrace.has_value()) {
        contentTrace->finish();
    }
    if (!contentChanged) {
        if (!finishTrafficLaneNetworkPreparation(waitForCompletion)) {
            reportTileProgress("traffic lane preparation");
            return TileLoadStatus::Pending;
        }
        const bool activeTilesReady = std::all_of(
            tileCoordinates.begin(), tileCoordinates.end(), [this](const auto& coordinate) {
                return loadedContentTileKeys.contains(tileKey(coordinate.first, coordinate.second));
            });
        if (!activeTilesReady) {
            reportTileProgress("tile content");
            return TileLoadStatus::Pending;
        }
        return TileLoadStatus::Ready;
    }
    if (!finishTrafficLaneNetworkPreparation(waitForCompletion)) {
        reportTileProgress("traffic lane preparation");
        return TileLoadStatus::Pending;
    }
    const bool activeTilesReady =
        std::all_of(tileCoordinates.begin(), tileCoordinates.end(), [this](const auto& coordinate) {
            return loadedContentTileKeys.contains(tileKey(coordinate.first, coordinate.second));
        });
    if (!activeTilesReady) {
        reportTileProgress("tile content");
        return TileLoadStatus::Pending;
    }
    return TileLoadStatus::Updated;
}

void MapSceneLoader::evictInactiveTileContent(
    const std::vector<std::pair<int, int>>& activeTileCoordinates) {
    constexpr std::size_t maxCachedInactiveTiles = 8;
    std::unordered_set<std::uint64_t> activeTileKeys;
    activeTileKeys.reserve(activeTileCoordinates.size());
    std::unordered_set<std::uint64_t> terrainTileKeys;
    terrainTileKeys.reserve(activeTileCoordinates.size() * 9);
    for (const auto& [tileX, tileY] : activeTileCoordinates) {
        activeTileKeys.insert(tileKey(tileX, tileY));
        for (int offsetY = -1; offsetY <= 1; ++offsetY) {
            for (int offsetX = -1; offsetX <= 1; ++offsetX) {
                terrainTileKeys.insert(tileKey(tileX + offsetX, tileY + offsetY));
            }
        }
    }
    ++contentTileUseSequence_;
    for (const std::uint64_t key : activeTileKeys) {
        contentTileLastUseSequence_[key] = contentTileUseSequence_;
    }
    std::unordered_set<std::uint64_t> retainedContentTileKeys = activeTileKeys;
    std::vector<std::pair<std::uint64_t, std::uint64_t>> recentInactiveTiles;
    recentInactiveTiles.reserve(maxCachedInactiveTiles);
    for (const std::uint64_t key : loadedContentTileKeys) {
        if (activeTileKeys.contains(key) || !terrainTileKeys.contains(key)) {
            continue;
        }
        const auto lastUse = contentTileLastUseSequence_.find(key);
        recentInactiveTiles.emplace_back(
            lastUse == contentTileLastUseSequence_.end() ? 0 : lastUse->second, key);
    }
    std::sort(recentInactiveTiles.begin(), recentInactiveTiles.end(),
              [](const auto& left, const auto& right) {
                  return left.first != right.first ? left.first > right.first
                                                   : left.second < right.second;
              });
    const std::size_t retainedInactiveCount =
        (std::min)(maxCachedInactiveTiles, recentInactiveTiles.size());
    for (std::size_t index = 0; index < retainedInactiveCount; ++index) {
        retainedContentTileKeys.insert(recentInactiveTiles[index].second);
    }
    std::erase_if(contentTileLastUseSequence_, [&retainedContentTileKeys](const auto& entry) {
        return !retainedContentTileKeys.contains(entry.first);
    });

    std::erase_if(impl_->terrainBuffers, [&](const Impl::TileBuffer& tile) {
        if (terrainTileKeys.contains(tileKey(tile.tileX, tile.tileY))) {
            return false;
        }
        return true;
    });
    std::erase_if(loadedContentTileKeys, [&retainedContentTileKeys](std::uint64_t key) {
        return !retainedContentTileKeys.contains(key);
    });
    std::erase_if(loadedTerrainTileKeys,
                  [&terrainTileKeys](std::uint64_t key) { return !terrainTileKeys.contains(key); });
    std::erase_if(terrainByCoordinate, [&terrainTileKeys](const auto& entry) {
        return !terrainTileKeys.contains(entry.first);
    });
    std::erase_if(sceneryPlacementTerrain_, [&terrainTileKeys](const auto& entry) {
        return !terrainTileKeys.contains(entry.first);
    });
    std::erase_if(unavailableSceneryPlacementTerrain_,
                  [&terrainTileKeys](std::uint64_t key) { return !terrainTileKeys.contains(key); });

    for (auto chunk = impl_->sceneryChunks.begin(); chunk != impl_->sceneryChunks.end();) {
        Impl::SceneryChunk& sceneryChunk = chunk->second;
        std::erase_if(sceneryChunk.instances,
                      [&retainedContentTileKeys](const Impl::SceneryInstance& instance) {
                          return !retainedContentTileKeys.contains(
                              tileKey(instance.sourceTileX, instance.sourceTileY));
                      });
        if (sceneryChunk.instances.empty()) {
            chunk = impl_->sceneryChunks.erase(chunk);
            continue;
        }
        ++chunk;
    }

    std::unordered_set<std::string> activeSceneryAssetKeys;
    for (const auto& [key, stateIndexes] : impl_->sceneryScriptStatesByTile) {
        if (!activeTileKeys.contains(key)) {
            for (const std::size_t stateIndex : stateIndexes) {
                if (stateIndex >= impl_->sceneryScriptStates.size() ||
                    !impl_->sceneryScriptStates[stateIndex]) {
                    continue;
                }
                Impl::SceneryScriptState& scriptState = *impl_->sceneryScriptStates[stateIndex];
                if (scriptState.runtime) {
                    scriptState.runtime.reset();
                    if (impl_->sceneryScriptRuntimeCount > 0) {
                        --impl_->sceneryScriptRuntimeCount;
                    }
                }
                // Tile re-entry starts a fresh script lifecycle but keeps placement metadata used
                // by map-wide traffic-light parent resolution.
                scriptState.runtimeInitialized = false;
                scriptState.variables = openbus::scripting::SceneryObject{};
                scriptState.definition.reset();
            }
            continue;
        }
        for (const std::size_t stateIndex : stateIndexes) {
            if (stateIndex < impl_->sceneryScriptStates.size() &&
                impl_->sceneryScriptStates[stateIndex]) {
                activeSceneryAssetKeys.insert(impl_->sceneryScriptStates[stateIndex]->assetKey);
            }
        }
    }

    std::unordered_set<std::size_t> activeSceneryBatchIndexes;
    for (const auto& [chunkKey, sceneryChunk] : impl_->sceneryChunks) {
        (void)chunkKey;
        for (const Impl::SceneryInstance& instance : sceneryChunk.instances) {
            activeSceneryBatchIndexes.insert(instance.batchIndex);
        }
    }
    std::vector<std::size_t> evictedSceneryBatchIndexes;
    for (auto asset = sceneryAssetBatches.begin(); asset != sceneryAssetBatches.end();) {
        const bool active = activeSceneryAssetKeys.contains(asset->first) ||
                            std::any_of(asset->second.begin(), asset->second.end(),
                                        [&activeSceneryBatchIndexes](std::size_t batchIndex) {
                                            return activeSceneryBatchIndexes.contains(batchIndex);
                                        });
        if (active) {
            ++asset;
            continue;
        }

        evictedSceneryBatchIndexes.insert(evictedSceneryBatchIndexes.end(), asset->second.begin(),
                                          asset->second.end());
        preparedSceneryAssetConfigs.erase(asset->first);
        sceneryScriptConfigurations.erase(asset->first);
        sceneryModelScriptTextures.erase(asset->first);
        sceneryModelTextTextures.erase(asset->first);
        sceneryModelFloatVariables.erase(asset->first);
        sceneryModelStringVariables.erase(asset->first);
        sceneryFreeTextureVariables.erase(asset->first);
        sceneryRuntimeDefinitions.erase(asset->first);
        asset = sceneryAssetBatches.erase(asset);
    }

    std::unordered_set<std::size_t> retainedSceneryBatchIndexes = activeSceneryBatchIndexes;
    for (const auto& [assetKey, batchIndexes] : sceneryAssetBatches) {
        (void)assetKey;
        retainedSceneryBatchIndexes.insert(batchIndexes.begin(), batchIndexes.end());
    }
    std::unordered_set<std::size_t> freedSceneryBatchIndexes;
    for (const std::size_t batchIndex : evictedSceneryBatchIndexes) {
        if (batchIndex >= impl_->sceneryBatches.size() ||
            retainedSceneryBatchIndexes.contains(batchIndex) ||
            !freedSceneryBatchIndexes.insert(batchIndex).second) {
            continue;
        }
        impl_->sceneryBatches[batchIndex] = Impl::ModelBatch{};
        impl_->freeSceneryBatchIndexes.push_back(batchIndex);
    }

    impl_->sceneryInstancesBySourceTile.clear();
    impl_->sceneryObjectsByTile.clear();
    impl_->sceneryInstanceCount = 0;
    impl_->sceneryObjectCount = 0;
    std::unordered_set<std::uint64_t> countedPlacements;
    for (const auto& [chunkKey, sceneryChunk] : impl_->sceneryChunks) {
        for (std::size_t instanceIndex = 0; instanceIndex < sceneryChunk.instances.size();
             ++instanceIndex) {
            const Impl::SceneryInstance& instance = sceneryChunk.instances[instanceIndex];
            impl_->sceneryInstancesBySourceTile[tileKey(instance.sourceTileX, instance.sourceTileY)]
                .push_back({chunkKey, instanceIndex});
            ++impl_->sceneryInstanceCount;
            if (countedPlacements.insert(instance.motionObjectId).second) {
                ++impl_->sceneryObjectCount;
                ++impl_->sceneryObjectsByTile[tileKey(instance.sourceTileX, instance.sourceTileY)];
            }
        }
    }

    impl_->terrainTilesByTile.clear();
    for (const Impl::TileBuffer& tile : impl_->terrainBuffers) {
        ++impl_->terrainTilesByTile[tileKey(tile.tileX, tile.tileY)];
    }
    std::erase_if(impl_->editorPassengerDebugObjects, [&activeTileKeys](const auto& object) {
        return !activeTileKeys.contains(tileKey(object.tileX, object.tileY));
    });
}

void MapSceneLoader::resolveTrafficLightVariableParents() {
    std::unordered_map<int, const Impl::SceneryScriptState*> statesByObjectId;
    std::unordered_set<int> ambiguousStateObjectIds = ambiguousMapObjectIds;
    for (const std::unique_ptr<Impl::SceneryScriptState>& scriptState :
         impl_->sceneryScriptStates) {
        if (!scriptState->mapObjectId.has_value() ||
            ambiguousStateObjectIds.contains(*scriptState->mapObjectId)) {
            continue;
        }
        const auto [existing, inserted] =
            statesByObjectId.try_emplace(*scriptState->mapObjectId, scriptState.get());
        if (!inserted) {
            statesByObjectId.erase(existing);
            ambiguousStateObjectIds.insert(*scriptState->mapObjectId);
        }
    }

    for (const std::unique_ptr<Impl::SceneryScriptState>& scriptState :
         impl_->sceneryScriptStates) {
        const bool resolveInheritedTrafficHead = scriptState->trafficLightModel &&
                                                 scriptState->variableParentId.has_value() &&
                                                 scriptState->trafficSignalsByLightIndex.empty();
        if (resolveInheritedTrafficHead) {
            // SCO paths can arrive in later tile-content updates, so earlier matches are
            // provisional.
            scriptState->trafficSignal.reset();
            scriptState->resolvedSignalParentObjectId = scriptState->variableParentId;
        } else if (scriptState->trafficSignal.has_value() ||
                   !scriptState->variableParentId.has_value()) {
            continue;
        }
        std::optional<int> parentObjectId = scriptState->variableParentId;
        std::vector<int> parentChain;
        std::unordered_set<int> visitedParentIds;
        while (parentObjectId.has_value() && visitedParentIds.insert(*parentObjectId).second &&
               !ambiguousStateObjectIds.contains(*parentObjectId)) {
            parentChain.push_back(*parentObjectId);
            const auto parentState = statesByObjectId.find(*parentObjectId);
            if (parentState != statesByObjectId.end()) {
                const auto& parentSchedules = parentState->second->trafficSignalsByLightIndex;
                if (parentSchedules.empty() && parentState->second->trafficSignal.has_value()) {
                    scriptState->trafficSignal = parentState->second->trafficSignal;
                } else if (parentSchedules.size() == 1) {
                    scriptState->trafficSignal = parentSchedules.begin()->second;
                } else {
                    for (const std::string& label : scriptState->placementLabels) {
                        int lightIndex = -1;
                        const auto [end, error] =
                            std::from_chars(label.data(), label.data() + label.size(), lightIndex);
                        if (error != std::errc{} || end != label.data() + label.size() ||
                            lightIndex < 0) {
                            continue;
                        }
                        const auto schedule =
                            parentSchedules.find(static_cast<std::size_t>(lightIndex));
                        if (schedule != parentSchedules.end()) {
                            scriptState->trafficSignal = schedule->second;
                            break;
                        }
                    }
                }
                if (scriptState->trafficSignal.has_value()) {
                    scriptState->resolvedSignalParentObjectId = *parentObjectId;
                    break;
                }
                if (!parentSchedules.empty()) {
                    break;
                }
            }

            const auto attachedParent = attachedObjectsById.find(*parentObjectId);
            if (attachedParent != attachedObjectsById.end()) {
                parentObjectId = attachedParent->second.parentId;
            } else {
                const auto variableParent = mapObjectVariableParentsById.find(*parentObjectId);
                parentObjectId = variableParent == mapObjectVariableParentsById.end()
                                     ? std::nullopt
                                     : std::optional<int>(variableParent->second);
            }
        }
        if (!scriptState->trafficSignal.has_value() &&
            (scriptState->trafficLightModel || scriptState->variableParentId.has_value())) {
            constexpr double maxSignalHeadPathDistanceMeters = 30.0;
            constexpr double ambiguousSignalPathDistanceMeters = 1.0;
            struct NearbySignalPath {
                const TrafficPathDebugSegment* segment = nullptr;
                double distanceSquared = std::numeric_limits<double>::infinity();
            };
            std::vector<NearbySignalPath> nearbySignalPaths;
            for (const TrafficPathDebugSegment& segment : impl_->sceneryTrafficPathSegments) {
                if (!segment.trafficSignal.has_value() ||
                    segment.pathTypeCode != openbus::map::MAP_SPLINE_PATH_TYPE_ROAD ||
                    segment.points.size() < 2) {
                    continue;
                }
                double distanceSquared = std::numeric_limits<double>::infinity();
                for (std::size_t pointIndex = 1; pointIndex < segment.points.size(); ++pointIndex) {
                    const auto& start = segment.points[pointIndex - 1];
                    const auto& end = segment.points[pointIndex];
                    const double dx = end[0] - start[0];
                    const double dy = end[1] - start[1];
                    const double lengthSquared = dx * dx + dy * dy;
                    const double projection =
                        lengthSquared > 1.0e-12
                            ? std::clamp(((scriptState->worldPosition[0] - start[0]) * dx +
                                          (scriptState->worldPosition[1] - start[1]) * dy) /
                                             lengthSquared,
                                         0.0, 1.0)
                            : 0.0;
                    const double offsetX =
                        scriptState->worldPosition[0] - start[0] - projection * dx;
                    const double offsetY =
                        scriptState->worldPosition[1] - start[1] - projection * dy;
                    distanceSquared =
                        std::min(distanceSquared, offsetX * offsetX + offsetY * offsetY);
                }
                nearbySignalPaths.push_back({&segment, distanceSquared});
            }
            const auto belongsToParentChain = [&](const TrafficPathDebugSegment& segment) {
                return segment.mapObjectId.has_value() &&
                       std::find(parentChain.begin(), parentChain.end(), *segment.mapObjectId) !=
                           parentChain.end();
            };
            const bool hasParentOwnedSignalPaths =
                std::any_of(nearbySignalPaths.begin(), nearbySignalPaths.end(),
                            [&](const NearbySignalPath& candidate) {
                                return belongsToParentChain(*candidate.segment);
                            });
            if (hasParentOwnedSignalPaths) {
                std::erase_if(nearbySignalPaths, [&](const NearbySignalPath& candidate) {
                    return !belongsToParentChain(*candidate.segment);
                });
            }
            std::sort(nearbySignalPaths.begin(), nearbySignalPaths.end(),
                      [](const NearbySignalPath& first, const NearbySignalPath& second) {
                          return first.distanceSquared < second.distanceSquared;
                      });
            if (!nearbySignalPaths.empty() &&
                (hasParentOwnedSignalPaths ||
                 nearbySignalPaths.front().distanceSquared <=
                     maxSignalHeadPathDistanceMeters * maxSignalHeadPathDistanceMeters)) {
                const TrafficPathDebugSegment& nearest = *nearbySignalPaths.front().segment;
                const auto sameSignal = [&](const TrafficPathDebugSegment& candidate) {
                    const auto& nearestSignal = *nearest.trafficSignal;
                    const auto& candidateSignal = *candidate.trafficSignal;
                    return nearestSignal.lightIndex == candidateSignal.lightIndex &&
                           ((nearestSignal.controller != nullptr &&
                             nearestSignal.controller == candidateSignal.controller) ||
                            (nearestSignal.controller == nullptr &&
                             candidateSignal.controller == nullptr &&
                             nearest.mapObjectId == candidate.mapObjectId));
                };
                const double nearestDistance = std::sqrt(nearbySignalPaths.front().distanceSquared);
                bool ambiguous = false;
                for (std::size_t index = 1; index < nearbySignalPaths.size(); ++index) {
                    const NearbySignalPath& candidate = nearbySignalPaths[index];
                    if (std::sqrt(candidate.distanceSquared) - nearestDistance >=
                        ambiguousSignalPathDistanceMeters) {
                        break;
                    }
                    if (!sameSignal(*candidate.segment)) {
                        ambiguous = true;
                        break;
                    }
                }
                if (!ambiguous) {
                    scriptState->trafficSignal = nearest.trafficSignal;
                    scriptState->resolvedSignalParentObjectId = nearest.mapObjectId;
                }
            }
        }
        if (!scriptState->trafficSignal.has_value()) {
            const int unresolvedParentId = parentChain.empty() ? 0 : parentChain.back();
            const auto parentTile = mapObjectTileKeysById.find(unresolvedParentId);
            if (parentTile != mapObjectTileKeysById.end() &&
                !ambiguousStateObjectIds.contains(unresolvedParentId) &&
                !loadedContentTileKeys.contains(parentTile->second)) {
                continue;
            }
            std::ostringstream chain;
            for (const int id : parentChain) {
                if (chain.tellp() > 0) {
                    chain << " -> ";
                }
                chain << id;
            }
            if (scriptState->trafficLightModel) {
                recordSkipped(skipped,
                              "[trafficlight] variable parents without a matching schedule",
                              "object ID=" +
                                  (scriptState->mapObjectId.has_value()
                                       ? std::to_string(*scriptState->mapObjectId)
                                       : std::string("unknown")) +
                                  " parent chain=" + chain.str());
            }
        }
    }
}

void MapSceneLoader::configureGroundTextures() {
    if (map.groundTextures.empty()) {
        throw std::runtime_error("Map has no [groundtex] records");
    }
    if (centerTileIndex >= map.tiles.size()) {
        throw std::runtime_error("Map spawn references an invalid tile index");
    }
    if (groundTextureIndex >= map.groundTextures.size()) {
        throw std::runtime_error("Map ground-texture preview references an invalid [groundtex] "
                                 "index");
    }
}

void MapSceneLoader::validateGroundTextures() {
    const char* groundTextureOverride = openbus::getEnvironment("OPENBUS_MAP_GROUNDTEX");
    const bool uniformGroundTexturePreview =
        groundTextureOverride != nullptr && *groundTextureOverride != '\0';
    const std::size_t baseGroundTextureIndex = uniformGroundTexturePreview ? groundTextureIndex : 0;
    const std::filesystem::path texturePath =
        groundTexturePath(map, omsiRoot, map.groundTextures[baseGroundTextureIndex].texturePath);
    if (uniformGroundTexturePreview) {
        gameLog.Log("Map base-ground-texture preview override: [groundtex] index=" +
                    std::to_string(groundTextureIndex) +
                    ", path=" + openbus::pathToUtf8(texturePath) + "; applied uniformly.");
    } else {
        gameLog.Log("Map base-ground-texture: [groundtex] index=0, path=" +
                    openbus::pathToUtf8(texturePath) + "; per-tile ground-texture masks enabled.");
    }
    terrainByCoordinate.reserve(map.tiles.size());
    const openbus::map::MapTileReference& center = map.tiles[centerTileIndex];
    gameLog.Log("Map loading started: root=" + openbus::pathToUtf8(map.rootPath) +
                ", tiles=" + std::to_string(map.tiles.size()) +
                ", render tiles load on demand, render visibility=" +
                std::to_string(static_cast<int>(MAP_VISIBILITY_RADIUS_METERS)) +
                " m, spawn=" + tileLabel(center.x, center.y) + ".");
}

bool MapSceneLoader::loadTerrainTiles(const std::unordered_set<std::uint64_t>& tileKeys,
                                      const openbus::map::MapTileCoordinate& priorityCenter,
                                      bool waitForCompletion) {
    const auto terrainLoadStart = std::chrono::steady_clock::now();
    std::size_t terrainTilesVisited = 0;
    std::size_t terrainTilesLoaded = 0;
    bool terrainChanged = false;
    {
        TraceScope phase("map", "MapRenderer.loadActiveTerrainTiles");
        std::vector<const openbus::map::MapTileReference*> prioritizedTerrainTiles;
        prioritizedTerrainTiles.reserve(tileKeys.size());
        for (const std::uint64_t key : tileKeys) {
            const auto tileReference = terrainTileReferences_.find(key);
            if (tileReference != terrainTileReferences_.end() &&
                !loadedTerrainTileKeys.contains(key)) {
                prioritizedTerrainTiles.push_back(tileReference->second);
            }
        }
        const auto tileDistanceSquared = [&](const auto* tile) {
            const long long x = static_cast<long long>(tile->x) - priorityCenter.first;
            const long long y = static_cast<long long>(tile->y) - priorityCenter.second;
            return x * x + y * y;
        };
        std::sort(prioritizedTerrainTiles.begin(), prioritizedTerrainTiles.end(),
                  [&](const auto* left, const auto* right) {
                      const long long leftDistance = tileDistanceSquared(left);
                      const long long rightDistance = tileDistanceSquared(right);
                      return leftDistance != rightDistance
                                 ? leftDistance < rightDistance
                                 : std::pair{left->x, left->y} < std::pair{right->x, right->y};
                  });
        constexpr std::size_t maxPendingTerrainPreparations = 8;
        for (const openbus::map::MapTileReference* tileReference : prioritizedTerrainTiles) {
            const openbus::map::MapTileReference& tile = *tileReference;
            const std::uint64_t key = tileKey(tile.x, tile.y);
            ++terrainTilesVisited;
            if (!tile.hasTerrainFile) {
                loadedTerrainTileKeys.insert(key);
                recordSkipped(skipped, "listed map tiles without a .terrain sidecar",
                              tileLabel(tile.x, tile.y) + " " +
                                  openbus::pathToUtf8(tile.textPath.filename()));
                terrainChanged = true;
                continue;
            }
            if (!tilePreparationRetryReady(key)) {
                continue;
            }
            auto request = pendingTerrainRequests.find(key);
            if (request == pendingTerrainRequests.end() &&
                (waitForCompletion ||
                 pendingTerrainRequests.size() < maxPendingTerrainPreparations)) {
                const std::filesystem::path terrainPath = tile.terrainPath;
                request = pendingTerrainRequests
                              .emplace(key, assetRequests_->submit([terrainPath] {
                                  TraceScope preparationTrace(
                                      "map", "MapSceneLoader.prepareTerrainTile.work");
                                  PreparedTerrainTile prepared;
                                  prepared.grid = openbus::map::loadTerrainGrid(terrainPath);
                                  return prepared;
                              }))
                              .first;
            }
            if (request == pendingTerrainRequests.end()) {
                continue;
            }
            if (waitForCompletion) {
                request->second.wait();
            } else if (request->second.wait_for(std::chrono::seconds(0)) !=
                       std::future_status::ready) {
                continue;
            }
            if (!waitForCompletion && terrainTilesLoaded >= 1) {
                continue;
            }
            PreparedTerrainTile prepared;
            try {
                prepared = request->second.get();
            } catch (...) {
                const std::exception_ptr error = std::current_exception();
                pendingTerrainRequests.erase(request);
                recordTilePreparationFailure(key, true, "terrain preparation", tile.terrainPath,
                                             error, waitForCompletion);
                continue;
            }
            pendingTerrainRequests.erase(request);
            tilePreparationFailures.erase(key);
            gameLog.Trace("Map terrain tile " + std::to_string(terrainTilesVisited) + ": " +
                          openbus::pathToUtf8(tile.terrainPath) +
                          "; terrain tiles loaded=" + std::to_string(impl_->terrainBuffers.size()) +
                          ", elapsed=" + std::to_string(elapsedMilliseconds(terrainLoadStart)) +
                          " ms.");
            const auto [terrain, inserted] =
                terrainByCoordinate.emplace(key, std::move(prepared.grid));
            static_cast<void>(inserted);
            static_cast<void>(terrain);
            Impl::TileBuffer buffer;
            buffer.tileX = tile.x;
            buffer.tileY = tile.y;
            impl_->terrainBuffers.push_back(buffer);
            ++impl_->terrainTilesByTile[tileKey(buffer.tileX, buffer.tileY)];
            loadedTerrainTileKeys.insert(key);
            terrainChanged = true;
            ++terrainTilesLoaded;
        }
    }
    if (terrainTilesVisited > 0 || terrainTilesLoaded > 0) {
        gameLog.Debug("Map active terrain load progress: " + std::to_string(terrainTilesVisited) +
                      " tiles visited, " + std::to_string(terrainTilesLoaded) + " loaded, " +
                      std::to_string(impl_->terrainBuffers.size()) + " total terrain tiles in " +
                      std::to_string(elapsedMilliseconds(terrainLoadStart)) + " ms.");
    }
    return terrainChanged;
}

void MapSceneLoader::indexMapContent() {
    TraceScope trace("map", "MapSceneLoader::indexMapContent.work");
    const auto indexStart = std::chrono::steady_clock::now();
    const char* configuredDirectionPolicy =
        openbus::getEnvironment("OPENBUS_MIRRORED_ROAD_DIRECTIONS");
    const auto mirroredRoadPolicy = openbus::map::parseMirroredRoadDirectionPolicy(
        configuredDirectionPolicy == nullptr ? "" : configuredDirectionPolicy);
    if (!mirroredRoadPolicy) {
        throw std::runtime_error(
            "OPENBUS_MIRRORED_ROAD_DIRECTIONS must be 'correct' or 'authored'");
    }
    if (*mirroredRoadPolicy == openbus::map::MirroredRoadDirectionPolicy::Authored) {
        gameLog.Log("Mirrored road directions use authored values "
                    "(OPENBUS_MIRRORED_ROAD_DIRECTIONS=authored).");
    }
    std::unordered_set<int> requiredSplineAttachmentIds;
    std::unordered_map<std::string, bool> splineAttachmentTrafficPathsByAsset;
    std::unordered_map<std::string, const openbus::map::MapSplineProfile*> indexedSplineProfiles;
    std::size_t splineProfileLookups = 0;
    const auto registerObjectId = [&](int objectId, MapObjectRecordKind kind,
                                      const std::string& tileName, int tileX, int tileY) {
        mapObjectTileKeysById.try_emplace(objectId, tileKey(tileX, tileY));
        const auto [existing, inserted] = mapObjectRecordKindsById.try_emplace(objectId, kind);
        if (!inserted) {
            ambiguousMapObjectIds.insert(objectId);
            if (existing->second != kind) {
                recordSkipped(skipped, "map object IDs reused across record types",
                              tileName + " object ID=" + std::to_string(objectId));
            }
        }
    };
    std::size_t submergedTrafficLaneCount = 0;
    for (std::size_t tileReferenceIndex = 0; tileReferenceIndex < map.tiles.size();
         ++tileReferenceIndex) {
        const openbus::map::MapTileReference& tileReference = map.tiles[tileReferenceIndex];
        gameLog.Trace("Map index tile " + std::to_string(tileReferenceIndex + 1) + "/" +
                      std::to_string(map.tiles.size()) + ": " +
                      openbus::pathToUtf8(tileReference.textPath) +
                      "; elapsed=" + std::to_string(elapsedMilliseconds(indexStart)) + " ms.");
        openbus::map::MapTileData tile = openbus::map::loadMapTile(tileReference);
        TraceScope tileTrace("map", "MapSceneLoader.indexMapContent.indexTile");
        const std::string tileName = tileLabel(tileReference.x, tileReference.y);
        std::optional<openbus::map::WaterData> trafficWater;
        if (tile.hasWaterMarker && tileReference.hasWaterFile) {
            try {
                trafficWater = openbus::map::loadWaterData(tileReference.waterPath);
            } catch (const std::exception& error) {
                recordSkipped(skipped, "water sidecars unavailable for traffic clearance",
                              tileName + ": " + error.what());
            }
        }
        if (trafficWater) {
            indexedTrafficWaterByTile.emplace(tileKey(tileReference.x, tileReference.y),
                                              *trafficWater);
        }
        impl_->trafficRouteNetwork.addTileSplines(tile.splines, tileReference.x, tileReference.y,
                                                  map.coordinates);
        std::vector<openbus::map::MapSplinePlacement> roadTrafficSplines;
        std::vector<openbus::map::MapSplinePlacement> humanTrafficSplines;
        std::vector<openbus::map::MapSplinePlacement> railTrafficSplines;
        TraceScope splineTrace("map", "MapSceneLoader.indexMapContent.indexSplines");
        for (const auto& spline : tile.splines) {
            ++splineProfileLookups;
            auto profileEntry = indexedSplineProfiles.find(spline.assetPath);
            if (profileEntry == indexedSplineProfiles.end()) {
                TraceScope resolveTrace("map",
                                        "MapSceneLoader.indexMapContent.resolveSplineProfile");
                const auto* resolved =
                    cachedSplineProfile(resolveSplineProfile(map, omsiRoot, spline.assetPath));
                profileEntry = indexedSplineProfiles.emplace(spline.assetPath, resolved).first;
            }
            const auto* profile = profileEntry->second;
            if (profile != nullptr) {
                if (openbus::map::mapSplineProfileHasPathType(
                        *profile, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD)) {
                    roadTrafficSplines.push_back(spline);
                    impl_->roadTrafficSplinePathOffsets[spline.splineId] =
                        openbus::map::mapSplineProfilePathOffsets(
                            *profile, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD, spline.mirrored,
                            *mirroredRoadPolicy);
                    if (spline.geometryValid && std::isfinite(spline.length) &&
                        spline.length > 0.0) {
                        for (const auto& lane :
                             impl_->roadTrafficSplinePathOffsets[spline.splineId]) {
                            openbus::map::MapTrafficRouteSegment segment;
                            segment.spline = {spline, tileReference.x, tileReference.y,
                                              map.coordinates};
                            segment.reversed = lane.reversed;
                            segment.pathLateralMeters = lane.lateralMeters;
                            segment.pathHeightMeters = lane.heightMeters;
                            segment.pathRules =
                                openbus::map::mapTrafficRulesForPath(spline.rules, lane.pathIndex);
                            if (trafficWater &&
                                !openbus::map::mapTrafficRouteSegmentClearsWater(
                                    segment, *trafficWater, map.coordinates.tileSize)) {
                                ++submergedTrafficLaneCount;
                                continue;
                            }
                            if (lane.bidirectional) {
                                impl_->roadTrafficLaneNetwork.addSegment(segment);
                                impl_->roadTrafficLaneNetwork.addSegment(
                                    openbus::map::reverseMapTrafficRouteSegment(segment,
                                                                                spline.length));
                            } else {
                                impl_->roadTrafficLaneNetwork.addSegment(std::move(segment));
                            }
                        }
                    }
                }
                if (openbus::map::mapSplineProfileHasPathType(
                        *profile, openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN)) {
                    humanTrafficSplines.push_back(spline);
                    auto pathOffsets = openbus::map::mapSplineProfilePathOffsets(
                        *profile, openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN, spline.mirrored);
                    impl_->humanTrafficSplinePathOffsets[spline.splineId] = pathOffsets;
                    if (spline.geometryValid && std::isfinite(spline.length) &&
                        spline.length > 0.0) {
                        for (const auto& pathOffset : pathOffsets) {
                            openbus::map::MapTrafficRouteSegment segment;
                            segment.spline = {spline, tileReference.x, tileReference.y,
                                              map.coordinates};
                            segment.reversed = pathOffset.reversed;
                            segment.pathLateralMeters = pathOffset.lateralMeters;
                            segment.pathHeightMeters = pathOffset.heightMeters;
                            segment.pathWidthMeters = 1.0;
                            impl_->humanTrafficLaneNetwork.addSegment(segment);
                            if (pathOffset.bidirectional) {
                                impl_->humanTrafficLaneNetwork.addSegment(
                                    openbus::map::reverseMapTrafficRouteSegment(std::move(segment),
                                                                                spline.length));
                            }
                        }
                    }
                    if (openbus::map::mapSplineProfileHasPathType(
                            *profile, openbus::map::MAP_SPLINE_PATH_TYPE_RAIL)) {
                        railTrafficSplines.push_back(spline);
                        auto pathOffsets = openbus::map::mapSplineProfilePathOffsets(
                            *profile, openbus::map::MAP_SPLINE_PATH_TYPE_RAIL, spline.mirrored);
                        impl_->railTrafficSplinePathOffsets[spline.splineId] = pathOffsets;
                        if (spline.geometryValid && std::isfinite(spline.length) &&
                            spline.length > 0.0) {
                            for (const auto& pathOffset : pathOffsets) {
                                openbus::map::MapTrafficRouteSegment segment;
                                segment.spline = {spline, tileReference.x, tileReference.y,
                                                  map.coordinates};
                                segment.reversed = pathOffset.reversed;
                                segment.pathLateralMeters = pathOffset.lateralMeters;
                                segment.pathHeightMeters = pathOffset.heightMeters;
                                segment.pathRules = openbus::map::mapTrafficRulesForPath(
                                    spline.rules, pathOffset.pathIndex);
                                if (pathOffset.bidirectional) {
                                    impl_->railTrafficLaneNetwork.addSegment(segment);
                                    impl_->railTrafficLaneNetwork.addSegment(
                                        openbus::map::reverseMapTrafficRouteSegment(
                                            std::move(segment), spline.length));
                                } else {
                                    impl_->railTrafficLaneNetwork.addSegment(std::move(segment));
                                }
                            }
                        }
                    }
                }
            }
            roadConnections->addSpline(spline, tileReference.x, tileReference.y,
                                       spline.geometryValid ? splineCantWidth(spline)
                                                            : std::nullopt);
            if (spline.splineId != 0 && !ambiguousMapSplineIds.contains(spline.splineId)) {
                const auto [existing, inserted] = mapSplinesById.try_emplace(
                    spline.splineId,
                    openbus::map::MapSplinePlacementReference{spline, tileReference.x,
                                                              tileReference.y, map.coordinates});
                if (!inserted) {
                    mapSplinesById.erase(existing);
                    ambiguousMapSplineIds.insert(spline.splineId);
                }
            }
        }
        splineTrace.finish();
        impl_->roadTrafficRouteNetwork.addTileSplines(roadTrafficSplines, tileReference.x,
                                                      tileReference.y, map.coordinates);
        impl_->humanTrafficRouteNetwork.addTileSplines(humanTrafficSplines, tileReference.x,
                                                       tileReference.y, map.coordinates);
        impl_->railTrafficRouteNetwork.addTileSplines(railTrafficSplines, tileReference.x,
                                                      tileReference.y, map.coordinates);
        for (const openbus::map::MapSceneryPlacement& object : tile.sceneryObjects) {
            registerObjectId(object.id, MapObjectRecordKind::Scenery, tileName, tileReference.x,
                             tileReference.y);
            mapObjectAssetPathsById.try_emplace(object.id, object.assetPath);
            if (object.variableParentId.has_value()) {
                mapObjectVariableParentsById.try_emplace(object.id, *object.variableParentId);
                requiredSplineAttachmentIds.insert(*object.variableParentId);
            }
            IndexedSceneryObject indexed;
            indexed.assetPath = object.assetPath;
            indexed.labels = object.labels;
            indexed.rules = object.rules;
            indexed.tileX = tileReference.x;
            indexed.tileY = tileReference.y;
            indexed.transformValid = object.transformValid;
            indexed.splineTerrainAlign = object.splineTerrainAlign;
            if (const auto pose = openbus::map::placeMapSceneryObject(
                    object, tileReference.x, tileReference.y, map.coordinates)) {
                indexed.pose = *pose;
            }
            if (!sceneryObjectsById.try_emplace(object.id, std::move(indexed)).second) {
                recordSkipped(skipped, "map placements with duplicate object IDs",
                              tileLabel(tileReference.x, tileReference.y) +
                                  " object ID=" + std::to_string(object.id));
            }
        }
        for (const openbus::map::MapAttachedObject& object : tile.attachedObjects) {
            requiredSplineAttachmentIds.insert(object.attachedToObjectId);
            registerObjectId(object.id, MapObjectRecordKind::Attached, tileName, tileReference.x,
                             tileReference.y);
            mapObjectAssetPathsById.try_emplace(object.id, object.assetPath);
            if (object.variableParentId.has_value()) {
                mapObjectVariableParentsById.try_emplace(object.id, *object.variableParentId);
                requiredSplineAttachmentIds.insert(*object.variableParentId);
            }
            IndexedAttachedObject indexed;
            indexed.assetPath = object.assetPath;
            indexed.parentId = object.attachedToObjectId;
            indexed.attachmentIndex = object.attachPointIndexValue;
            indexed.rotationDegrees = object.rotationDegrees;
            indexed.labels = object.labels;
            indexed.rules = object.rules;
            indexed.tileX = tileReference.x;
            indexed.tileY = tileReference.y;
            indexed.transformValid = object.transformValid;
            indexed.splineTerrainAlign = object.splineTerrainAlign;
            if (!attachedObjectsById.try_emplace(object.id, std::move(indexed)).second) {
                recordSkipped(skipped, "map placements with duplicate object IDs",
                              tileLabel(tileReference.x, tileReference.y) +
                                  " attached object ID=" + std::to_string(object.id));
            }
        }
        for (const openbus::map::MapSplineAttachment& attachment : tile.splineAttachments) {
            registerObjectId(attachment.id, MapObjectRecordKind::SplineAttachment, tileName,
                             tileReference.x, tileReference.y);
            mapObjectAssetPathsById.try_emplace(attachment.id, attachment.assetPath);
            if (attachment.variableParentId.has_value()) {
                mapObjectVariableParentsById.try_emplace(attachment.id,
                                                         *attachment.variableParentId);
                requiredSplineAttachmentIds.insert(*attachment.variableParentId);
            }
            const auto [trafficPaths, inserted] =
                splineAttachmentTrafficPathsByAsset.try_emplace(attachment.assetPath, false);
            if (inserted) {
                const SceneryObjectConfig* metadata =
                    loadSceneryObjectMetadata(attachment.assetPath);
                trafficPaths->second = metadata != nullptr && !metadata->trafficPaths.empty();
            }
            const SceneryObjectConfig* metadata = loadSceneryObjectMetadata(attachment.assetPath);
            if (trafficPaths->second || (metadata != nullptr && !metadata->mapLights.empty())) {
                requiredSplineAttachmentIds.insert(attachment.id);
            }
            if (!splineAttachmentTileById.try_emplace(attachment.id, tileReferenceIndex).second) {
                recordSkipped(
                    skipped,
                    "duplicate spline-attachment ID index entries "
                    "(visual placements processed independently; ID references ambiguous)",
                    tileLabel(tileReference.x, tileReference.y) +
                        " spline attachment ID=" + std::to_string(attachment.id));
            }
        }
        if (!tile.splineAttachments.empty()) {
            openbus::map::MapTileData parentData;
            parentData.reference = tile.reference;
            parentData.splines = tile.splines;
            parentData.splineAttachments = tile.splineAttachments;
            splineAttachmentParentTiles.emplace(tileReferenceIndex, std::move(parentData));
        }
        const std::uint64_t key = tileKey(tileReference.x, tileReference.y);
        if (initialTileParseCacheKeys_.contains(key)) {
            initialTileParseCache_.try_emplace(key, std::move(tile));
        }
    }
    for (auto tile = splineAttachmentParentTiles.begin();
         tile != splineAttachmentParentTiles.end();) {
        auto& attachments = tile->second.splineAttachments;
        std::erase_if(attachments, [&requiredSplineAttachmentIds](
                                       const openbus::map::MapSplineAttachment& attachment) {
            return !requiredSplineAttachmentIds.contains(attachment.id);
        });
        if (attachments.empty()) {
            tile = splineAttachmentParentTiles.erase(tile);
        } else {
            ++tile;
        }
    }
    TraceScope attachmentTrace("map", "MapSceneLoader.indexMapContent.sceneryTrafficPaths");
    indexSceneryTrafficPathsMapWide();
    attachmentTrace.finish();
    indexSceneryLightsMapWide();
    gameLog.Log("Map tile index parsed; connecting road, rail, and human route networks.");
    TraceScope finalizeTrace("map", "MapSceneLoader.indexMapContent.finalizeNetworks");
    roadConnections->finalize();
    roadConnectionIndexReady_.store(true, std::memory_order_release);
    impl_->trafficRouteNetwork.finalize();
    impl_->roadTrafficRouteNetwork.finalize();
    impl_->humanTrafficRouteNetwork.finalize();
    impl_->railTrafficRouteNetwork.finalize();
    finalizeTrace.finish();
    roadTrafficLaneNetworkDirty = true;
    humanTrafficLaneNetworkDirty = true;
    railTrafficLaneNetworkDirty = true;
    if (submergedTrafficLaneCount > 0) {
        gameLog.Log("Map traffic excluded " + std::to_string(submergedTrafficLaneCount) +
                    " road lanes without 0.25 m of clearance above water.");
    }
    gameLog.Log("Map index phase complete: " + std::to_string(map.tiles.size()) + " tiles in " +
                std::to_string(elapsedMilliseconds(indexStart)) +
                " ms; spline profile lookups=" + std::to_string(splineProfileLookups) +
                ", unique asset paths=" + std::to_string(indexedSplineProfiles.size()) + ".");
}

void MapSceneLoader::logSummary() const {
    const auto sceneryTextureStats = sharedSceneryTextureImages_->stats();
    const std::size_t retainedSceneryBatches =
        impl_->sceneryBatches.size() - impl_->freeSceneryBatchIndexes.size();
    gameLog.Log(
        "Map render result: terrain tiles=" + std::to_string(impl_->terrainBuffers.size()) +
        ", scenery instances=" + std::to_string(impl_->sceneryInstanceCount) +
        ", scenery batches=" + std::to_string(retainedSceneryBatches) +
        ", scenery variable states=" + std::to_string(impl_->sceneryScriptStates.size()) +
        ", scenery script runtimes=" + std::to_string(impl_->sceneryScriptRuntimeCount) +
        ", road batches=0, water batches=0" +
        ", scenery image decode attempts=" + std::to_string(sceneryTextureStats.decodeAttempts) +
        ", shared scenery image uses=" + std::to_string(sceneryTextureStats.sharedImageUses) +
        ", scenery key collections=" + std::to_string(sceneryAssetCollectionPasses) +
        ", scenery path resolutions=" + std::to_string(sceneryAssetPathResolutions) +
        ", scenery request batches=" + std::to_string(sceneryAssetRequestBatches) +
        ", scenery texture lookups=" + std::to_string(sceneryTextureLookups) +
        ", scenery texture resolutions=" + std::to_string(sceneryTextureResolutions) + ".");
    logSkipped(skipped);
    gameLog.Log("Map loading complete in " + std::to_string(elapsedMilliseconds(mapLoadStart)) +
                " ms.");
}

std::optional<double> MapSceneLoader::sampleTerrainHeight(int tileX, int tileY, double localX,
                                                          double localY) const {
    const auto found = terrainByCoordinate.find(tileKey(tileX, tileY));
    const auto* grid =
        found != terrainByCoordinate.end() ? &found->second : sceneryPlacementTerrain(tileX, tileY);
    if (grid == nullptr) {
        return std::nullopt;
    }
    return openbus::map::sampleMapTerrainHeight(*grid, localX, localY, map.coordinates.tileSize);
}

std::optional<std::array<double, 3>> MapSceneLoader::sampleTerrainNormal(double worldX,
                                                                         double worldY) const {
    const int tileX = static_cast<int>(std::floor(worldX / map.coordinates.tileSize));
    const int tileY = static_cast<int>(std::floor(worldY / map.coordinates.tileSize));
    const auto found = terrainByCoordinate.find(tileKey(tileX, tileY));
    const auto* grid =
        found != terrainByCoordinate.end() ? &found->second : sceneryPlacementTerrain(tileX, tileY);
    if (grid == nullptr) {
        return std::nullopt;
    }
    const double localX = worldX - static_cast<double>(tileX) * map.coordinates.tileSize;
    const double localY = worldY - static_cast<double>(tileY) * map.coordinates.tileSize;
    return openbus::map::sampleMapTerrainNormal(*grid, localX, localY, map.coordinates.tileSize);
}

const openbus::map::TerrainGrid* MapSceneLoader::sceneryPlacementTerrain(int tileX,
                                                                         int tileY) const {
    const auto key = tileKey(tileX, tileY);
    const auto existing = sceneryPlacementTerrain_.find(key);
    if (existing != sceneryPlacementTerrain_.end()) {
        return &existing->second;
    }
    const auto reference = terrainTileReferences_.find(key);
    if (reference == terrainTileReferences_.end() || !reference->second->hasTerrainFile ||
        unavailableSceneryPlacementTerrain_.contains(key)) {
        return nullptr;
    }
    try {
        auto [it, inserted] = sceneryPlacementTerrain_.emplace(
            key, openbus::map::loadTerrainGrid(reference->second->terrainPath));
        (void)inserted;
        return &it->second;
    } catch (const std::exception& error) {
        unavailableSceneryPlacementTerrain_.insert(key);
        gameLog.Warning("Could not load terrain for scenery placement in " +
                        tileLabel(tileX, tileY) + ": " + error.what());
        return nullptr;
    }
}

} // namespace openbus::rendering
