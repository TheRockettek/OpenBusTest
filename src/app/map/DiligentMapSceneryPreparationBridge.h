#pragma once

#include "app/map/DiligentMapBridgeTypes.h"
#include "app/map/DiligentMapTileBridge.h"

namespace openbus::app {

template <typename MapSource>
DiligentMapSceneryUpdate&
updateDiligentMapScenery(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                         MapSource& mapSource, DiligentMapSceneryUpdate& update) {
    static_assert(std::is_lvalue_reference_v<decltype(mapSource.activeSceneryPlacements())>,
                  "Map scenery placements must have a stable lifetime");
    openbus::rendering::TraceScope sourceTrace("map",
                                               "updateDiligentMapScenery.collectAssetSources");
    const auto& sources = mapSource.activeSceneryAssetSources();
    sourceTrace.finish();
    update.requestedAssets = 0;
    update.requestedSeasonalTextures = 0;
    update.publishedResources = 0;
    update.removedResources = 0;
    update.removedRuntimeTextureCaches = 0;
    std::size_t seasonIndex = 0;
    if constexpr (requires { mapSource.activeTreeSeason(); }) {
        seasonIndex = mapSource.activeTreeSeason();
    }
    if (seasonIndex >= openbus::rendering::map_detail::treeSeasonDirectories.size()) {
        throw std::invalid_argument("Map scenery season index is out of range");
    }
    const auto& activePlacements = mapSource.activeSceneryPlacements();
    bool rebuildPlacementSnapshots = true;
    std::uint64_t placementRevision = 0;
    if constexpr (requires { mapSource.activeSceneryPlacementsRevision(); }) {
        placementRevision = mapSource.activeSceneryPlacementsRevision();
        rebuildPlacementSnapshots = !update.hasPlacementSnapshotRevision ||
                                    update.placementSnapshotRevision != placementRevision ||
                                    update.placementSnapshotSeasonIndex != seasonIndex;
    }
    rebuildPlacementSnapshots =
        rebuildPlacementSnapshots || update.placements.size() != activePlacements.size();
    openbus::rendering::TraceScope placementTrace(
        "map", "updateDiligentMapScenery.collectPlacementsAndTextureSelections");
    if (rebuildPlacementSnapshots) {
        update.placements.clear();
        update.placements.reserve(activePlacements.size());
        update.activeMotionObjectIds.clear();
        update.activeMotionObjectIds.reserve(activePlacements.size());
    }

    const bool assetSourcesChanged =
        !update.hasResolvedAssetSources || update.resolvedAssetSources != sources.assets;
    openbus::rendering::TraceScope assetResolutionTrace(
        "map", "updateDiligentMapScenery.resolveActiveAssets");
    if (assetSourcesChanged) {
        update.resolvedAssetSources = sources.assets;
        update.resolvedAssetsByPath.clear();
        update.resolvedAssetsByPath.reserve(sources.assets.size());
        for (const auto& [configPath, omsiRoot] : sources.assets) {
            update.resolvedAssetsByPath.emplace(configPath,
                                                frameRenderer.sceneryAsset(configPath, omsiRoot));
        }
        update.hasResolvedAssetSources = true;
    }
    assetResolutionTrace.finish();

    openbus::rendering::TraceScope placementSnapshotTrace(
        "map", "updateDiligentMapScenery.collectPlacementSnapshots");
    for (const auto& placement : activePlacements) {
        if (rebuildPlacementSnapshots) {
            DiligentMapSceneryPlacement drawPlacement;
            drawPlacement.motionObjectId = placement.motionObjectId;
            drawPlacement.configPath = &placement.configPath;
            drawPlacement.worldTransform = placement.worldTransform;
            drawPlacement.worldPosition = placement.worldPosition;
            drawPlacement.boundingRadius = placement.boundingRadius;
            drawPlacement.sourceTileX = placement.sourceTileX;
            drawPlacement.sourceTileY = placement.sourceTileY;
            drawPlacement.variables = placement.variables;
            drawPlacement.seasonIndex = seasonIndex;
            drawPlacement.assetRoot = &mapSource.omsiRoot();
            drawPlacement.scriptRuntime = placement.scriptRuntime;
            drawPlacement.detailFactor = placement.detailFactor;
            update.placements.push_back(std::move(drawPlacement));
            update.activeMotionObjectIds.push_back(placement.motionObjectId);
        }
    }
    placementSnapshotTrace.finish();
    if (rebuildPlacementSnapshots) {
        if constexpr (requires { mapSource.activeSceneryPlacementsRevision(); }) {
            update.placementSnapshotRevision = placementRevision;
            update.placementSnapshotSeasonIndex = seasonIndex;
            update.hasPlacementSnapshotRevision = true;
        } else {
            update.hasPlacementSnapshotRevision = false;
        }
    }

    if (assetSourcesChanged || rebuildPlacementSnapshots ||
        update.resolvedAssets.size() != activePlacements.size()) {
        update.resolvedAssets.clear();
        update.resolvedAssets.reserve(activePlacements.size());
        for (const auto& placement : activePlacements) {
            const auto assetEntry = update.resolvedAssetsByPath.find(placement.configPath);
            update.resolvedAssets.push_back(
                assetEntry == update.resolvedAssetsByPath.end() ? nullptr : assetEntry->second);
        }
    }

    bool reuseFreeTextureSelectionSnapshot = false;
    if constexpr (requires { mapSource.activeSceneryPlacementsRevision(); }) {
        reuseFreeTextureSelectionSnapshot =
            update.hasFreeTextureSelectionSnapshot &&
            update.freeTextureSelectionPlacementRevision == placementRevision &&
            update.freeTextureSelectionSeasonIndex == seasonIndex &&
            update.freeTextureSelectionAssetSources == sources.assets &&
            update.freeTextureSelectionSeasonalSources == sources.seasonalTextures &&
            update.freeTextureSelectionOmsiRoot == mapSource.omsiRoot() &&
            update.freeTextureSelectionVariables.size() == activePlacements.size();
        for (std::size_t index = 0;
             reuseFreeTextureSelectionSnapshot && index < activePlacements.size(); ++index) {
            const auto& placement = activePlacements[index];
            const ::Variables* variables = placement.variables;
            const DiligentMapSceneryVariableStringState currentState{
                placement.motionObjectId, variables,
                variables != nullptr ? variables->stringIdentity() : 0,
                variables != nullptr ? variables->stringRevision() : 0};
            reuseFreeTextureSelectionSnapshot =
                update.freeTextureSelectionVariables[index] == currentState;
        }
    }

    if (!reuseFreeTextureSelectionSnapshot) {
        openbus::rendering::TraceScope freeTextureSelectionTrace(
            "map", "updateDiligentMapScenery.collectFreeTextureSelections");
        auto& retainedTexturePaths = update.retainedTexturePaths;
        auto& retainedTexturePathKeyStorage = update.retainedTexturePathKeyStorage;
        auto& retainedTexturePathKeys = update.retainedTexturePathKeys;
        retainedTexturePaths.clear();
        retainedTexturePathKeyStorage.clear();
        retainedTexturePathKeys.clear();
        retainedTexturePaths.reserve(sources.seasonalTextures.size() + activePlacements.size());
        retainedTexturePathKeyStorage.reserve(sources.seasonalTextures.size());
        retainedTexturePathKeys.reserve(sources.seasonalTextures.size() + activePlacements.size());
        const auto textureRetentionKey = [](const std::filesystem::path& path) {
            std::string key = openbus::pathToUtf8(path.lexically_normal());
#if defined(_WIN32) || defined(WIN32)
            std::transform(key.begin(), key.end(), key.begin(), [](unsigned char character) {
                return static_cast<char>(std::tolower(character));
            });
#endif
            return key;
        };
        for (const std::filesystem::path& path : sources.seasonalTextures) {
            retainedTexturePathKeyStorage.push_back(textureRetentionKey(path));
            if (retainedTexturePathKeys.insert(retainedTexturePathKeyStorage.back()).second) {
                retainedTexturePaths.push_back(path);
            } else {
                retainedTexturePathKeyStorage.pop_back();
            }
        }

        update.freeTextureSelectionVariables.clear();
        update.freeTextureSelectionVariables.reserve(activePlacements.size());
        for (std::size_t placementIndex = 0; placementIndex < activePlacements.size();
             ++placementIndex) {
            const auto& placement = activePlacements[placementIndex];
            const ::Variables* variables = placement.variables;
            update.freeTextureSelectionVariables.push_back(
                {placement.motionObjectId, variables,
                 variables != nullptr ? variables->stringIdentity() : 0,
                 variables != nullptr ? variables->stringRevision() : 0});
            const auto* asset = update.resolvedAssets[placementIndex];
            if (asset == nullptr || variables == nullptr) {
                continue;
            }
            const auto freeTextureBatchIndexes = asset->freeTextureBatchIndexes();
            if (freeTextureBatchIndexes.empty()) {
                continue;
            }
            if (frameRenderer.mapSceneryFreeTextureSelectionsCurrent(
                    placement.motionObjectId, *variables, placement.configPath)) {
                for (const std::size_t batchIndex : freeTextureBatchIndexes) {
                    std::string_view retentionKey;
                    const std::filesystem::path& texturePath =
                        frameRenderer.cachedMapSceneryFreeTexturePath(placement.motionObjectId,
                                                                      batchIndex, &retentionKey);
                    if (!texturePath.empty() &&
                        retainedTexturePathKeys.insert(retentionKey).second) {
                        retainedTexturePaths.push_back(texturePath);
                    }
                }
                continue;
            }
            const auto batches = asset->batches();
            for (const std::size_t batchIndex : freeTextureBatchIndexes) {
                const auto& batch = batches[batchIndex];
                const auto& source = batch.source.batch;
                const std::string_view selectedTexture =
                    variables->getStringView(source.freeTextureVariable);
                std::string_view retentionKey;
                const std::filesystem::path& texturePath =
                    frameRenderer.resolveMapSceneryFreeTexturePath(
                        placement.motionObjectId, batchIndex, source.textureObjectRoot,
                        source.textureModelRoot, mapSource.omsiRoot(), selectedTexture,
                        &retentionKey);
                if (!texturePath.empty() && retainedTexturePathKeys.insert(retentionKey).second) {
                    retainedTexturePaths.push_back(texturePath);
                }
            }
            frameRenderer.markMapSceneryFreeTextureSelectionsCurrent(
                placement.motionObjectId, *variables, placement.configPath);
        }
        update.freeTextureSelectionAssetSources = sources.assets;
        update.freeTextureSelectionSeasonalSources = sources.seasonalTextures;
        update.freeTextureSelectionOmsiRoot = mapSource.omsiRoot();
        update.freeTextureSelectionPlacementRevision = placementRevision;
        update.freeTextureSelectionSeasonIndex = seasonIndex;
        update.hasFreeTextureSelectionSnapshot =
            requires { mapSource.activeSceneryPlacementsRevision(); };
        freeTextureSelectionTrace.finish();
    }
    placementTrace.finish();
    if (!reuseFreeTextureSelectionSnapshot) {
        openbus::rendering::TraceScope retainTrace("map",
                                                   "updateDiligentMapScenery.retainResources");
        update.removedRuntimeTextureCaches =
            frameRenderer.retainMapSceneryRuntimeTextures(update.activeMotionObjectIds);
        update.removedResources =
            frameRenderer.retainSceneryAssets(sources.assets, update.retainedTexturePaths);
        retainTrace.finish();
    }
    const std::size_t residentTextureBytes = frameRenderer.residentSceneryTextureBytes();
    const std::uint64_t textureQualityRevision = frameRenderer.sceneryTextureQualityRevision();
    const bool hasIncompleteResources = frameRenderer.hasIncompleteSceneryResources();
    bool retryableResources = false;
    const auto now = std::chrono::steady_clock::now();
    if (hasIncompleteResources && now >= update.nextSceneryRetryCheck) {
        update.nextSceneryRetryCheck = now + std::chrono::seconds(1);
        retryableResources = frameRenderer.hasRetryableSceneryResources();
    }
    const bool requestSnapshotCurrent =
        update.hasSceneryRequestSnapshot && update.requestedAssetSources == sources.assets &&
        update.requestedSeasonalTexturePaths == update.retainedTexturePaths &&
        update.requestedTextureQualityRevision == textureQualityRevision &&
        update.requestedHasIncompleteResources == hasIncompleteResources &&
        (!hasIncompleteResources || update.requestedResidentTextureBytes == residentTextureBytes) &&
        !retryableResources;
    if (!requestSnapshotCurrent) {
        openbus::rendering::TraceScope requestTrace("map",
                                                    "updateDiligentMapScenery.requestResources");
        for (const auto& [configPath, omsiRoot] : sources.assets) {
            const bool requested = frameRenderer.requestSceneryAsset(configPath, omsiRoot);
            update.requestedAssets += requested ? 1U : 0U;
        }
        for (const std::filesystem::path& path : update.retainedTexturePaths) {
            update.requestedSeasonalTextures +=
                frameRenderer.requestSeasonalSceneryTexture(path) ? 1U : 0U;
        }
        update.requestedAssetSources = sources.assets;
        update.requestedSeasonalTexturePaths = update.retainedTexturePaths;
        update.requestedResidentTextureBytes = residentTextureBytes;
        update.requestedTextureQualityRevision = textureQualityRevision;
        update.requestedHasIncompleteResources = hasIncompleteResources;
        update.hasSceneryRequestSnapshot = true;
        requestTrace.finish();
    }
    openbus::rendering::TraceScope publishTrace("map", "updateDiligentMapScenery.publishResources");
    update.publishedResources = frameRenderer.publishReadySceneryAssets();
    publishTrace.finish();
    const bool resourcesPublished = update.publishedResources != 0U;
    if (resourcesPublished) {
        update.hasFreeTextureSelectionSnapshot = false;
        if (frameRenderer.hasRetryableSceneryResources()) {
            update.hasSceneryRequestSnapshot = false;
        }
    }
    openbus::rendering::TraceScope refreshTrace("map",
                                                "updateDiligentMapScenery.refreshPublishedAssets");
    if (resourcesPublished) {
        for (const auto& [configPath, omsiRoot] : sources.assets) {
            update.resolvedAssetsByPath[configPath] =
                frameRenderer.sceneryAsset(configPath, omsiRoot);
        }
        update.resolvedAssets.clear();
        update.resolvedAssets.reserve(activePlacements.size());
        for (const auto& placement : activePlacements) {
            const auto assetEntry = update.resolvedAssetsByPath.find(placement.configPath);
            update.resolvedAssets.push_back(
                assetEntry == update.resolvedAssetsByPath.end() ? nullptr : assetEntry->second);
        }
    }
    refreshTrace.finish();
    return update;
}

template <typename MapSource>
DiligentMapSceneryUpdate
updateDiligentMapScenery(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                         MapSource& mapSource) {
    DiligentMapSceneryUpdate update;
    updateDiligentMapScenery(frameRenderer, mapSource, update);
    return update;
}

// Update the active tile window and retained scenery resources together before scene submission.
// The MapRenderer must have completed its own streaming update for the current player position.
template <typename MapSource>
DiligentMapFrameResourceUpdate
updateDiligentMapFrameResources(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                                MapSource& mapSource, double worldX, double worldY) {
    DiligentMapFrameResourceUpdate update;
    update.tiles = updateDiligentMapTiles(frameRenderer, mapSource, worldX, worldY);
    if (!update.tiles.roadIndexReady) {
        return update;
    }
    update.scenery = updateDiligentMapScenery(frameRenderer, mapSource);
    return update;
}

// Advance the production map stream and then synchronize Diligent resources for that same
// position. Call before scene submission so tile selection and placement snapshots agree.
template <typename MapSource>
DiligentMapFrameResourceUpdate
updateDiligentMapFrameResourcesAtPosition(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                                          MapSource& mapSource, double worldX, double worldY) {
    mapSource.updateStreaming(worldX, worldY);
    return updateDiligentMapFrameResources(frameRenderer, mapSource, worldX, worldY);
}

} // namespace openbus::app
