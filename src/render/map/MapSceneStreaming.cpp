#include "render/map/MapSceneLoader.h"

#include "core/Utf8Path.h"
#include "map/geometry/MapSceneryGeometry.h"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace openbus::rendering {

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

} // namespace openbus::rendering
