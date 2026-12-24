#pragma once

#include "app/DiligentFrameRenderer.h"
#include "core/AssetPath.h"
#include "core/Environment.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"
#include "map/MapSceneryPlacement.h"
#include "render/CameraMath.h"
#include "render/MatrixMath.h"
#include "render/diligent/DiligentMapLighting.h"
#include "render/diligent/DiligentSceneryAsset.h"
#include "render/diligent/DiligentTexture2D.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_set>
#include <unordered_map>
#include <utility>
#include <vector>

class Variables;
class ScriptRuntime;

namespace openbus::rendering {
class DiligentMapTileAsset;
}

namespace openbus::app {

struct DiligentMapStreamingUpdate {
    // False means map-wide road indexing is still running; no tile scheduling or eviction occurred.
    bool roadIndexReady = false;
    std::size_t scheduledTiles = 0;
    std::size_t publishedTiles = 0;
    std::size_t removedTiles = 0;
};

struct DiligentMapSceneryPlacement {
    std::uint64_t motionObjectId = 0;
    const std::filesystem::path* configPath = nullptr;
    openbus::rendering::Matrix4 worldTransform = {};
    std::array<double, 3> worldPosition = {};
    double boundingRadius = 0.0;
    int sourceTileX = 0;
    int sourceTileY = 0;
    const ::Variables* variables = nullptr;
    std::size_t seasonIndex = 0;
    const std::filesystem::path* assetRoot = nullptr;
    ::ScriptRuntime* scriptRuntime = nullptr;
    double detailFactor = 1.0;

    [[nodiscard]] const std::filesystem::path& configPathValue() const {
        if (configPath == nullptr) {
            throw std::logic_error("Diligent map scenery placement has no configuration path");
        }
        return *configPath;
    }

    [[nodiscard]] const std::filesystem::path& assetRootValue() const {
        if (assetRoot == nullptr) {
            throw std::logic_error("Diligent map scenery placement has no asset root");
        }
        return *assetRoot;
    }
};

struct DiligentMapSceneryVariableStringState {
    std::uint64_t motionObjectId = 0;
    const ::Variables* variables = nullptr;
    std::uint64_t identity = 0;
    std::uint64_t revision = 0;

    bool operator==(const DiligentMapSceneryVariableStringState&) const = default;
};

struct DiligentMapSceneryUpdate {
    std::size_t requestedAssets = 0;
    std::size_t requestedSeasonalTextures = 0;
    std::size_t publishedResources = 0;
    std::size_t removedResources = 0;
    std::size_t removedRuntimeTextureCaches = 0;
    std::vector<DiligentMapSceneryPlacement> placements;
    std::vector<const openbus::rendering::DiligentSceneryAsset*> resolvedAssets;
    std::vector<std::pair<std::filesystem::path, std::filesystem::path>> resolvedAssetSources;
    std::unordered_map<std::filesystem::path, const openbus::rendering::DiligentSceneryAsset*>
        resolvedAssetsByPath;
    std::vector<std::uint64_t> activeMotionObjectIds;
    std::vector<std::filesystem::path> retainedTexturePaths;
    std::vector<std::string> retainedTexturePathKeyStorage;
    std::unordered_set<std::string_view> retainedTexturePathKeys;
    std::vector<DiligentMapSceneryVariableStringState> freeTextureSelectionVariables;
    std::vector<std::pair<std::filesystem::path, std::filesystem::path>>
        freeTextureSelectionAssetSources;
    std::vector<std::filesystem::path> freeTextureSelectionSeasonalSources;
    std::filesystem::path freeTextureSelectionOmsiRoot;
    std::uint64_t freeTextureSelectionPlacementRevision = 0;
    std::size_t freeTextureSelectionSeasonIndex = 0;
    bool hasFreeTextureSelectionSnapshot = false;
    std::vector<std::pair<std::filesystem::path, std::filesystem::path>> requestedAssetSources;
    std::vector<std::filesystem::path> requestedSeasonalTexturePaths;
    std::size_t requestedResidentTextureBytes = 0;
    std::uint64_t requestedTextureQualityRevision = 0;
    bool requestedHasIncompleteResources = false;
    bool hasSceneryRequestSnapshot = false;
    std::chrono::steady_clock::time_point nextSceneryRetryCheck{};
    std::uint64_t placementSnapshotRevision = 0;
    std::size_t placementSnapshotSeasonIndex = 0;
    bool hasPlacementSnapshotRevision = false;
    bool hasResolvedAssetSources = false;
};

struct DiligentMapSceneryMousePick {
    std::uint64_t motionObjectId = 0;
    std::string event;
    double viewDepth = 0.0;
};

[[nodiscard]] std::optional<DiligentMapSceneryMousePick>
pickDiligentMapSceneryMouseEvent(const DiligentMapSceneryUpdate& update, double cursorX,
                                 double cursorY, int viewportWidth, int viewportHeight,
                                 const openbus::rendering::Matrix4& view,
                                 const openbus::rendering::Matrix4& projection,
                                 const std::array<double, 3>& cameraWorldPosition);

struct DiligentMapFrameResourceUpdate {
    DiligentMapStreamingUpdate tiles;
    DiligentMapSceneryUpdate scenery;
};

struct DiligentMapSceneryRuntimeState {
    std::span<Diligent::ITextureView* const> seasonalBatchTextures;
    std::span<Diligent::ITextureView* const> dynamicBatchTextures;
    std::span<Diligent::ITextureView* const> textBatchTextures;
    std::span<Diligent::ITextureView* const> seasonalTreeTextures;
    float visibilityFade = 1.0F;
    std::optional<double> weatherBrightness;
    bool reverseWinding = false;
};

struct DiligentMapSceneryPlacementDrawResult {
    std::uint64_t motionObjectId = 0;
    enum class Status {
        AssetPending,
        RuntimeTexturePending,
        Culled,
        Submitted
    } status = Status::AssetPending;
    std::optional<openbus::rendering::DiligentSceneryDrawResult> drawResult;
};

inline float diligentMapSceneryVisibilityFade(const DiligentMapSceneryPlacement& placement,
                                              const openbus::rendering::Matrix4& view,
                                              const openbus::rendering::Matrix4& projection,
                                              double minimumObjectViewportFraction) {
    if (!std::isfinite(minimumObjectViewportFraction) || minimumObjectViewportFraction < 0.0 ||
        minimumObjectViewportFraction > 1.0 || !std::isfinite(placement.detailFactor) ||
        placement.detailFactor <= 0.0 || !std::isfinite(placement.boundingRadius) ||
        placement.boundingRadius < 0.0 ||
        !std::all_of(
            placement.worldPosition.begin(), placement.worldPosition.end(),
            [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Invalid Diligent map scenery visibility-fade inputs");
    }
    const double detailAdjustedMinimum =
        std::min(1.0, minimumObjectViewportFraction * placement.detailFactor);
    return static_cast<float>(openbus::rendering::projectedSizeFadeAlpha(
        view, projection, placement.worldPosition, placement.boundingRadius,
        detailAdjustedMinimum));
}

enum class DiligentMapTileViewPass : std::uint8_t {
    Terrain,
    OpaqueRoads,
    CutoutRoads,
    Water,
    TransparentRoads,
};

enum class DiligentMapMainViewPass : std::uint8_t {
    All,
    Opaque,
    Transparent,
};

struct DiligentMapMainViewDrawResult {
    std::size_t terrainBatches = 0;
    std::size_t opaqueRoadBatches = 0;
    std::size_t cutoutRoadBatches = 0;
    std::size_t waterBatches = 0;
    std::size_t transparentRoadBatches = 0;
};

// Gather opaque/cutout terrain and road casters for one spotlight depth layer.
// Water and transparent road materials do not cast into the production opaque shadow pass.
[[nodiscard]] std::vector<openbus::rendering::DiligentShadowCaster>
buildDiligentMapTileShadowCasters(const openbus::rendering::DiligentMapTileSet& tiles,
                                  double tileSize, const openbus::rendering::Matrix4& view,
                                  const openbus::rendering::Matrix4& lightClipFromView);
[[nodiscard]] std::vector<openbus::rendering::DiligentShadowCaster>
buildDiligentMapTileShadowCasters(const openbus::rendering::DiligentMapTileAsset& tile,
                                  double tileSize, const openbus::rendering::Matrix4& view,
                                  const openbus::rendering::Matrix4& lightClipFromView);
void appendDiligentMapTileShadowCasters(
    const openbus::rendering::DiligentMapTileAsset& tile, double tileSize,
    const openbus::rendering::Matrix4& view, const openbus::rendering::Matrix4& lightClipFromView,
    std::vector<openbus::rendering::DiligentShadowCaster>& casters);

// Submit the main-view tile phases using the frame host's current matrices and motion history.
[[nodiscard]] DiligentMapMainViewDrawResult
drawDiligentMapMainView(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                        Diligent::ITextureView& fallbackTexture,
                        const openbus::rendering::DiligentLightingParameters& lighting = {},
                        DiligentMapMainViewPass pass = DiligentMapMainViewPass::All,
                        const openbus::rendering::DiligentMapWeather* weather = nullptr);

// Submit one map-tile phase with the supplied view. The caller owns pass ordering and
// secondary-view temporal history; these draws intentionally do not update main-view history.
std::size_t drawDiligentMapTilesInView(
    const openbus::rendering::DiligentMapTileSet& tiles,
    openbus::rendering::DiligentTexturedMeshRenderer& meshes, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const openbus::rendering::Matrix4& viewProjection,
    DiligentMapTileViewPass pass,
    const openbus::rendering::DiligentMaterialState* materialOverride = nullptr,
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    const openbus::rendering::DiligentMapWeather* weather = nullptr);

inline std::vector<std::size_t>
orderDiligentMapSceneryPlacementIndices(std::span<const DiligentMapSceneryPlacement> placements,
                                        std::span<const std::size_t> indices,
                                        const openbus::rendering::Matrix4& view) {
    std::vector<std::pair<double, std::size_t>> ordered;
    ordered.reserve(indices.size());
    for (const std::size_t index : indices) {
        if (index >= placements.size()) {
            throw std::out_of_range("Diligent map scenery placement index is out of range");
        }
        const DiligentMapSceneryPlacement& placement = placements[index];
        const auto& position = placement.worldPosition;
        const double depth =
            view[2] * position[0] + view[6] * position[1] + view[10] * position[2] + view[14];
        if (!std::isfinite(depth)) {
            throw std::invalid_argument("Diligent map scenery placement has invalid view depth");
        }
        ordered.emplace_back(depth, index);
    }
    std::stable_sort(ordered.begin(), ordered.end(),
                     [](const auto& left, const auto& right) { return left.first < right.first; });

    std::vector<std::size_t> order;
    order.reserve(ordered.size());
    for (const auto& [depth, index] : ordered) {
        static_cast<void>(depth);
        order.push_back(index);
    }
    return order;
}

inline std::vector<std::size_t>
orderDiligentMapSceneryPlacements(std::span<const DiligentMapSceneryPlacement> placements,
                                  const openbus::rendering::Matrix4& view,
                                  openbus::rendering::DiligentSceneryPass pass) {
    std::vector<std::size_t> order;
    order.reserve(placements.size());
    for (std::size_t index = 0; index < placements.size(); ++index) {
        order.push_back(index);
    }
    if (pass != openbus::rendering::DiligentSceneryPass::Transparent) {
        return order;
    }
    return orderDiligentMapSceneryPlacementIndices(placements, order, view);
}

// MapSource supplies mapDefinition(), omsiRoot(), baseGroundTextureIndex(), and
// roadConnectionIndex(). Call outside scene submission; preparation failures propagate.
template <typename MapSource>
DiligentMapStreamingUpdate
updateDiligentMapTiles(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                       const MapSource& mapSource, double worldX, double worldY, int radius) {
    DiligentMapStreamingUpdate update;
    frameRenderer.configureMapSkyTexture(mapSource.mapDefinition(), mapSource.omsiRoot());
    const auto roadConnections = mapSource.roadConnectionIndex();
    if (!roadConnections) {
        return update;
    }

    update.roadIndexReady = true;
    openbus::rendering::TraceScope requestTrace("map", "updateDiligentMapTiles.requestWindow");
    update.scheduledTiles = frameRenderer.requestMapTileWindow(
        mapSource.mapDefinition(), worldX, worldY, radius, mapSource.omsiRoot(),
        mapSource.baseGroundTextureIndex(), roadConnections);
    requestTrace.finish();
    openbus::rendering::TraceScope publishTrace("map",
                                                "updateDiligentMapTiles.publishAndRetireTiles");
    update.publishedTiles = frameRenderer.publishReadyMapTiles();
    update.removedTiles = frameRenderer.removeInactiveMapTiles();
    publishTrace.finish();
    return update;
}

// MapRenderer exposes its active radius so the Diligent request stays aligned with production
// tile selection instead of duplicating the renderer's streaming policy at each call site.
template <typename MapSource>
DiligentMapStreamingUpdate
updateDiligentMapTiles(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                       const MapSource& mapSource, double worldX, double worldY) {
    return updateDiligentMapTiles(frameRenderer, mapSource, worldX, worldY,
                                  mapSource.activeTileRadius());
}

// Borrowed placement paths and the asset root must remain valid while snapshots are used.
// Call outside scene submission after MapRenderer has updated its active window.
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

inline openbus::rendering::DiligentSceneryDrawResult drawDiligentMapSceneryPlacement(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    const DiligentMapSceneryPlacement& placement,
    const openbus::rendering::DiligentSceneryAsset& asset,
    openbus::rendering::DiligentSceneryPass pass, Diligent::ITextureView& fallbackTexture,
    std::span<const openbus::rendering::DiligentSceneryOpaqueDraw> batchDraws,
    std::span<const openbus::rendering::DiligentSceneryOpaqueDraw> treeDraws,
    std::uint64_t viewId = 0, bool geometryHistoryValid = true,
    const openbus::rendering::DiligentLightingParameters& lighting = {}) {
    return frameRenderer.drawSceneryPlacement(
        asset, placement.worldTransform, placement.boundingRadius, pass, fallbackTexture,
        batchDraws, treeDraws, placement.motionObjectId, viewId, geometryHistoryValid, lighting,
        placement.variables);
}

template <typename Frustum>
inline bool isDiligentMapScenerySphereVisibleInView(const Frustum& frustum,
                                                    const openbus::rendering::Matrix4& modelView,
                                                    double transformScale,
                                                    const std::array<double, 3>& localCenter,
                                                    double localRadius) {
    if (!std::isfinite(localRadius) || localRadius < 0.0 || !std::isfinite(transformScale) ||
        transformScale < 0.0 ||
        !std::all_of(
            modelView.begin(), modelView.end(),
            [](double value) { return std::isfinite(value); }) ||
        !std::all_of(
            localCenter.begin(), localCenter.end(),
            [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent scenery batch bounds must be finite and nonnegative");
    }

    const auto centerView = openbus::rendering::transformPoint(
        modelView, {localCenter[0], localCenter[1], localCenter[2], 1.0});
    if (!std::all_of(centerView.begin(), centerView.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent scenery batch center must be finite in view space");
    }
    const double viewRadius = localRadius * transformScale;
    if (!std::isfinite(viewRadius)) {
        throw std::invalid_argument("Diligent scenery batch view scale must be finite");
    }
    return !openbus::rendering::sphereOutsideFrustum(
        frustum, {centerView[0], centerView[1], centerView[2]}, viewRadius);
}

inline openbus::rendering::DiligentSceneryDrawResult drawDiligentMapSceneryInView(
    const openbus::rendering::DiligentSceneryAsset& asset,
    openbus::rendering::DiligentSceneryPass pass,
    openbus::rendering::DiligentTexturedMeshRenderer& meshes, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const openbus::rendering::Matrix4& modelViewProjection,
    const openbus::rendering::Matrix4& modelView,
    const openbus::rendering::ViewFrustum& viewFrustum,
    std::span<const openbus::rendering::DiligentSceneryOpaqueDraw> batchDraws,
    std::span<const openbus::rendering::DiligentSceneryOpaqueDraw> treeDraws = {},
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    const ::Variables* variables = nullptr) {
    const auto batches = asset.batches();
    const auto trees = asset.trees();
    const auto sceneryLighting =
        openbus::rendering::diligentSceneryLighting(lighting, asset.noMapLighting());
    const bool transparentTrees =
        pass == openbus::rendering::DiligentSceneryPass::Transparent &&
        (std::any_of(trees.begin(), trees.end(),
                     [](const auto& tree) { return tree.source.noZwrite; }) ||
         (treeDraws.size() == trees.size() &&
          std::any_of(treeDraws.begin(), treeDraws.end(),
                      [](const auto& draw) { return draw.visibilityFade < 1.0F; })));
    if (batchDraws.size() != batches.size() ||
        ((pass == openbus::rendering::DiligentSceneryPass::Opaque || transparentTrees) &&
         treeDraws.size() != trees.size())) {
        throw std::invalid_argument("Diligent secondary-view scenery draw state count mismatch");
    }
    std::optional<double> modelViewScale;
    const auto isVisible = [&](const std::array<double, 3>& localCenter, double localRadius) {
        if (!modelViewScale.has_value()) {
            modelViewScale = openbus::rendering::maximumLinearTransformScale(modelView);
        }
        return isDiligentMapScenerySphereVisibleInView(viewFrustum, modelView, *modelViewScale,
                                                       localCenter, localRadius);
    };

    std::vector<std::size_t> order;
    order.reserve(batches.size());
    for (std::size_t index = 0; index < batches.size(); ++index) {
        const auto& draw = batchDraws[index];
        if (!std::isfinite(draw.visibilityFade) || draw.visibilityFade < 0.0F ||
            draw.visibilityFade > 1.0F) {
            throw std::invalid_argument(
                "Diligent secondary-view scenery visibility fade must be finite and in [0, 1]");
        }
        if (draw.viewBoundsTested && !draw.viewBoundsVisible) {
            continue;
        }
        const auto& batch = batches[index].source.batch;
        const bool usesTextTexture = batch.textTextureIndex >= 0;
        const bool fadingOpaqueBatch = !usesTextTexture && !batch.noZwrite &&
                                       draw.visibilityFade < 1.0F &&
                                       (batch.alphaMode == 0 || batch.alphaMode == 1);
        const bool matchesPass =
            (pass == openbus::rendering::DiligentSceneryPass::Opaque && !usesTextTexture &&
             !batch.noZwrite && (batch.alphaMode == 0 || batch.alphaMode == 1) &&
             !fadingOpaqueBatch) ||
            (pass == openbus::rendering::DiligentSceneryPass::Transparent &&
             (usesTextTexture || batch.noZwrite || batch.alphaMode == 2 || batch.alphaMode == 3 ||
              fadingOpaqueBatch)) ||
            (pass == openbus::rendering::DiligentSceneryPass::TransmapDepthPrepass &&
             batch.alphaMode == 2);
        if (!matchesPass) {
            continue;
        }
        const ::Variables* selectedVariables = variables != nullptr ? variables : draw.variables;
        if (draw.visibilityFade == 0.0F ||
            (!batch.visibilityVariable.empty() &&
             (selectedVariables != nullptr ? selectedVariables->get(batch.visibilityVariable)
                                           : 0.0F) != static_cast<float>(batch.visibilityValue))) {
            continue;
        }
        if (batches[index].mesh != nullptr && !draw.viewBoundsTested &&
            !isVisible(batches[index].localCenter, batches[index].localRadius)) {
            continue;
        }
        order.push_back(index);
    }
    openbus::rendering::DiligentSceneryDrawResult result;
    std::vector<std::size_t> transparentTreeOrder;
    if (pass == openbus::rendering::DiligentSceneryPass::Transparent) {
        for (std::size_t index = 0; index < trees.size(); ++index) {
            const auto& draw = treeDraws[index];
            if (!std::isfinite(draw.visibilityFade) || draw.visibilityFade < 0.0F ||
                draw.visibilityFade > 1.0F) {
                throw std::invalid_argument(
                    "Diligent secondary-view tree visibility fade must be finite and in [0, 1]");
            }
            if (draw.viewBoundsTested && !draw.viewBoundsVisible) {
                continue;
            }
            const bool transparentTree = trees[index].source.noZwrite || draw.visibilityFade < 1.0F;
            if (!transparentTree) {
                continue;
            }
            if (draw.visibilityFade > 0.0F && trees[index].mesh != nullptr &&
                (draw.viewBoundsTested ||
                 isVisible(trees[index].localCenter, trees[index].localRadius))) {
                transparentTreeOrder.push_back(index);
            }
        }
    }
    const auto transparentOrder =
        pass == openbus::rendering::DiligentSceneryPass::Transparent
            ? openbus::rendering::orderDiligentTransparentScenery(batches, order, trees,
                                                                  transparentTreeOrder, modelView)
            : std::vector<openbus::rendering::DiligentScenerySubmission>{};
    const auto drawBatch = [&](std::size_t index) {
        auto draw = batchDraws[index];
        if (variables != nullptr) {
            draw.variables = variables;
        }
        const bool submitted =
            pass == openbus::rendering::DiligentSceneryPass::Opaque
                ? batches[index].drawOpaque(meshes, context, fallbackTexture, modelViewProjection,
                                            draw, sceneryLighting)
            : pass == openbus::rendering::DiligentSceneryPass::Transparent
                ? batches[index].drawTransparent(meshes, context, fallbackTexture,
                                                 modelViewProjection, draw, sceneryLighting)
                : batches[index].drawTransmapDepthPrepass(
                      meshes, context, fallbackTexture, modelViewProjection, draw, sceneryLighting);
        result.batchesDrawn += submitted ? 1U : 0U;
    };
    const auto drawTree = [&](std::size_t index) {
        auto draw = treeDraws[index];
        if (variables != nullptr) {
            draw.variables = variables;
        }
        result.treesDrawn += trees[index].draw(meshes, context, fallbackTexture,
                                               modelViewProjection, draw, sceneryLighting)
                                 ? 1U
                                 : 0U;
    };
    if (pass == openbus::rendering::DiligentSceneryPass::Transparent) {
        for (const auto& submission : transparentOrder) {
            if (submission.kind == openbus::rendering::DiligentScenerySubmissionKind::Batch) {
                drawBatch(submission.index);
            } else {
                drawTree(submission.index);
            }
        }
    } else {
        for (const std::size_t index : order) {
            drawBatch(index);
        }
    }
    if (pass == openbus::rendering::DiligentSceneryPass::Opaque) {
        for (std::size_t index = 0; index < trees.size(); ++index) {
            if (trees[index].source.noZwrite || treeDraws[index].visibilityFade < 1.0F) {
                continue;
            }
            const auto& draw = treeDraws[index];
            if (!std::isfinite(draw.visibilityFade) || draw.visibilityFade < 0.0F ||
                draw.visibilityFade > 1.0F) {
                throw std::invalid_argument(
                    "Diligent secondary-view tree visibility fade must be finite and in [0, 1]");
            }
            if (trees[index].mesh == nullptr ||
                (draw.viewBoundsTested && !draw.viewBoundsVisible) ||
                (!draw.viewBoundsTested &&
                 !isVisible(trees[index].localCenter, trees[index].localRadius))) {
                continue;
            }
            drawTree(index);
        }
    }
    return result;
}

template <typename TextureLookup>
Diligent::ITextureView* resolveDiligentMapSeasonalTexture(
    std::size_t seasonIndex,
    const openbus::rendering::SharedMapTextureImages::SeasonalPaths& seasonalPaths,
    TextureLookup&& textureLookup) {
    if (seasonIndex >= seasonalPaths.size()) {
        throw std::invalid_argument("Map placement season index is out of range");
    }
    const std::array<std::size_t, 2> candidates =
        seasonIndex == 4 ? std::array<std::size_t, 2>{4, 3}
                         : std::array<std::size_t, 2>{seasonIndex, seasonIndex};
    const std::size_t candidateCount = seasonIndex == 4 ? 2 : 1;
    for (std::size_t candidate = 0; candidate < candidateCount; ++candidate) {
        const std::filesystem::path& path = seasonalPaths[candidates[candidate]];
        if (path.empty()) {
            continue;
        }
        if (Diligent::ITextureView* texture = textureLookup(path)) {
            return texture;
        }
    }
    return nullptr;
}

inline void appendDiligentMapSceneryShadowCasters(
    const DiligentMapSceneryPlacement& placement,
    const openbus::rendering::DiligentSceneryAsset& asset, const openbus::rendering::Matrix4& view,
    const openbus::rendering::Matrix4& lightClipFromView,
    std::span<Diligent::ITextureView* const> seasonalBatchTextures,
    std::span<Diligent::ITextureView* const> seasonalTreeTextures, float visibilityFade,
    std::vector<openbus::rendering::DiligentShadowCaster>& casters) {
    using namespace openbus::rendering;
    const auto validMatrix = [](const Matrix4& matrix) {
        return std::all_of(matrix.begin(), matrix.end(),
                           [](double value) { return std::isfinite(value); });
    };
    if (placement.motionObjectId == 0 || !validMatrix(placement.worldTransform) ||
        !validMatrix(view) || !validMatrix(lightClipFromView) || !std::isfinite(visibilityFade) ||
        visibilityFade < 0.0F || visibilityFade > 1.0F) {
        throw std::invalid_argument("Invalid Diligent map scenery shadow placement or view");
    }
    if (visibilityFade == 0.0F) {
        return;
    }

    const auto batches = asset.batches();
    const auto trees = asset.trees();
    const auto validateTextureCount = [](std::size_t supplied, std::size_t expected) {
        if (supplied != 0 && supplied != expected) {
            throw std::invalid_argument(
                "Diligent map scenery shadow texture count does not match the asset");
        }
    };
    validateTextureCount(seasonalBatchTextures.size(), batches.size());
    validateTextureCount(seasonalTreeTextures.size(), trees.size());
    // Keep legacy all-mesh casting when an asset has no explicit [shadow] markers.
    const bool hasExplicitShadowMeshes =
        std::any_of(batches.begin(), batches.end(), [](const DiligentSceneryBatch& batch) {
            return batch.source.batch.castsShadow;
        });

    const Matrix4 modelView = multiplyMatrix4(view, placement.worldTransform);
    const auto viewPosition = transformPoint(modelView, {0.0, 0.0, 0.0, 1.0});
    if (!std::all_of(viewPosition.begin(), viewPosition.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Invalid Diligent map scenery shadow placement position");
    }
    const std::size_t selectedLod =
        asset.selectLod(std::hypot(viewPosition[0], viewPosition[1], viewPosition[2]));
    const Matrix4 lightClipFromWorld = multiplyMatrix4(lightClipFromView, view);
    const Matrix4 lightClipFromPlacement =
        multiplyMatrix4(lightClipFromWorld, placement.worldTransform);
    const auto outsideLightClipXY = [&](const std::array<double, 3>& center, double radius) {
        if (!std::isfinite(radius) || radius < 0.0) {
            return false;
        }
        for (std::size_t axis = 0; axis < 2; ++axis) {
            for (const double direction : {-1.0, 1.0}) {
                std::array<double, 3> planeNormal = {};
                for (std::size_t component = 0; component < 3; ++component) {
                    planeNormal[component] =
                        direction * lightClipFromPlacement[component * 4 + axis] +
                        lightClipFromPlacement[component * 4 + 3];
                }
                const double planeOffset =
                    direction * lightClipFromPlacement[12 + axis] + lightClipFromPlacement[15];
                const double signedDistance = planeNormal[0] * center[0] +
                                              planeNormal[1] * center[1] +
                                              planeNormal[2] * center[2] + planeOffset;
                const double radiusInPlane =
                    radius * std::hypot(planeNormal[0], planeNormal[1], planeNormal[2]);
                if (signedDistance + radiusInPlane < 0.0) {
                    return true;
                }
            }
        }
        return false;
    };
    const auto visible = [&](const openbus::map::MapSceneryBatch& batch) {
        return batch.visibilityVariable.empty() ||
               (placement.variables != nullptr ? placement.variables->get(batch.visibilityVariable)
                                               : 0.0F) == static_cast<float>(batch.visibilityValue);
    };
    const auto appendCaster = [&](const DiligentTexturedMesh* mesh, int alphaMode,
                                  Diligent::ITextureView* texture,
                                  const openbus::map::MapSceneryBatch& batch,
                                  const std::array<float, 4>& textureTransform, double baseAlpha) {
        if (mesh == nullptr || (alphaMode != 0 && alphaMode != 1 && alphaMode != 3) ||
            batch.noZwrite || batch.noZcheck || !visible(batch) ||
            (hasExplicitShadowMeshes && !batch.castsShadow)) {
            return;
        }
        const double clampedAlpha = std::clamp(baseAlpha * visibilityFade, 0.0, 1.0);
        const double alphaCutoff = alphaMode == 3 ? 0.99 : 0.5;
        if (alphaMode != 0 && clampedAlpha < alphaCutoff) {
            return;
        }
        DiligentShadowCaster caster;
        caster.mesh = mesh;
        caster.modelViewProjection = lightClipFromPlacement;
        caster.textureTransform = textureTransform;
        if (alphaMode != 0 && texture != nullptr) {
            caster.alphaTexture = texture;
            caster.alphaCutoff = static_cast<float>(alphaCutoff / clampedAlpha);
        }
        casters.push_back(caster);
    };

    for (std::size_t index = 0; index < batches.size(); ++index) {
        const DiligentSceneryBatch& batch = batches[index];
        const auto& source = batch.source.batch;
        if (outsideLightClipXY(batch.localCenter, batch.localRadius) ||
            source.textTextureIndex >= 0 || source.sceneryLodIndex != selectedLod ||
            source.noZwrite || source.noZcheck ||
            (hasExplicitShadowMeshes && !source.castsShadow)) {
            continue;
        }
        const bool fadingOpaque =
            visibilityFade < 1.0F && (source.alphaMode == 0 || source.alphaMode == 1);
        const bool transmapCutout =
            source.alphaMode == 2 ||
            (source.alphaMode == 3 && batch.textures.transmap != nullptr) ||
            ((source.alphaMode == 0 || source.alphaMode == 1) && fadingOpaque);
        if ((source.alphaMode == 2 && batch.textures.transmap == nullptr) ||
            (fadingOpaque && batch.textures.transmap == nullptr) ||
            (source.alphaMode != 0 && source.alphaMode != 1 && source.alphaMode != 2 &&
             source.alphaMode != 3)) {
            continue;
        }
        Diligent::ITextureView* texture = nullptr;
        int shadowAlphaMode = source.alphaMode;
        if (transmapCutout) {
            texture = batch.textures.transmap != nullptr
                          ? &batch.textures.transmap->shaderResourceView()
                          : nullptr;
            shadowAlphaMode = 3;
        } else {
            texture = seasonalBatchTextures.empty() ? nullptr : seasonalBatchTextures[index];
            if (texture == nullptr && batch.textures.base != nullptr) {
                texture = &batch.textures.base->shaderResourceView();
            }
        }
        const auto runtime = batch.resolveRuntime(placement.variables, std::nullopt);
        const bool flipY = batch.source.batch.material.flipTextureY;
        const float scaleY = flipY ? -1.0F : 1.0F;
        const float offsetX = runtime.texcoordOffsetX.value_or(0.0F);
        const float offsetY = (flipY ? 1.0F : 0.0F) + runtime.texcoordOffsetY.value_or(0.0F);
        const std::array<float, 4> textureTransform = {1.0F, scaleY, offsetX, offsetY};
        appendCaster(batch.mesh.get(), shadowAlphaMode, texture, source, textureTransform,
                     source.alpha * runtime.alphaScale);
    }
    for (std::size_t index = 0; index < trees.size(); ++index) {
        const DiligentSceneryTreeBatch& tree = trees[index];
        if (outsideLightClipXY(tree.localCenter, tree.localRadius) ||
            tree.source.sceneryLodIndex != selectedLod || tree.source.noZwrite ||
            tree.source.noZcheck ||
            (visibilityFade < 1.0F && (tree.source.alphaMode == 0 || tree.source.alphaMode == 1))) {
            continue;
        }
        Diligent::ITextureView* texture =
            seasonalTreeTextures.empty() ? nullptr : seasonalTreeTextures[index];
        if (texture == nullptr && tree.texture != nullptr) {
            texture = &tree.texture->shaderResourceView();
        }
        const bool flipY = tree.source.material.flipTextureY;
        const std::array<float, 4> textureTransform = {1.0F, flipY ? -1.0F : 1.0F, 0.0F,
                                                       flipY ? 1.0F : 0.0F};
        appendCaster(tree.mesh.get(), tree.source.alphaMode, texture, tree.source, textureTransform,
                     tree.source.alpha);
    }
}

inline std::vector<openbus::rendering::DiligentShadowCaster> buildDiligentMapSceneryShadowCasters(
    const DiligentMapSceneryPlacement& placement,
    const openbus::rendering::DiligentSceneryAsset& asset, const openbus::rendering::Matrix4& view,
    const openbus::rendering::Matrix4& lightClipFromView,
    std::span<Diligent::ITextureView* const> seasonalBatchTextures = {},
    std::span<Diligent::ITextureView* const> seasonalTreeTextures = {},
    float visibilityFade = 1.0F) {
    std::vector<openbus::rendering::DiligentShadowCaster> casters;
    appendDiligentMapSceneryShadowCasters(placement, asset, view, lightClipFromView,
                                          seasonalBatchTextures, seasonalTreeTextures,
                                          visibilityFade, casters);
    return casters;
}

struct DiligentMapSceneryDrawStates {
    std::vector<openbus::rendering::DiligentSceneryOpaqueDraw> batches;
    std::vector<openbus::rendering::DiligentSceneryOpaqueDraw> trees;
};

struct DiligentMapSceneryPreparedPlacement {
    const openbus::rendering::DiligentSceneryAsset* asset = nullptr;
    openbus::rendering::Matrix4 modelView = {};
    openbus::rendering::Matrix4 modelViewProjection = {};
    DiligentMapSceneryDrawStates drawStates;
    DiligentMapSceneryPlacementDrawResult::Status status =
        DiligentMapSceneryPlacementDrawResult::Status::AssetPending;
    std::uint8_t eligiblePassMask = 0;
};

struct DiligentMapSceneryPreparedView {
    std::span<const DiligentMapSceneryPlacement> placements;
    openbus::rendering::Matrix4 view = {};
    openbus::rendering::Matrix4 projection = {};
    openbus::rendering::ViewFrustum viewFrustum = {};
    std::vector<DiligentMapSceneryPreparedPlacement> preparedPlacements;
    std::array<std::vector<std::size_t>, 3> eligiblePlacementIndices;
};

inline bool diligentMapSceneryBatchCanUseHiZOcclusion(
    const openbus::rendering::DiligentSceneryBatch& batch) noexcept {
    return !batch.source.batch.noZcheck;
}

inline bool
isDiligentMapSceneryPlacementVisibleInView(const DiligentMapSceneryPlacement& placement,
                                           const openbus::rendering::Matrix4& view,
                                           const openbus::rendering::ViewFrustum& viewFrustum);

inline std::size_t
diligentMapSceneryPassIndex(openbus::rendering::DiligentSceneryPass pass) noexcept;

inline void
prepareDiligentMapSceneryIndirectArguments(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                                           DiligentMapSceneryPreparedView& preparedView) {
    using namespace openbus::rendering;
    const char* hiZOverride = openbus::getEnvironment("OPENBUS_DILIGENT_HIZ_OCCLUSION");
    if (hiZOverride != nullptr && !parseEnabledFlag(hiZOverride)) {
        return;
    }
    TraceScope candidatePreparationTrace("render", "prepareDiligentMapSceneryIndirectArguments");
    std::vector<DiligentHiZCandidateDraws> candidates;
    std::vector<DiligentHiZDraw> draws;
    struct DrawReference {
        std::size_t placementIndex = 0;
        std::size_t drawIndex = 0;
        bool tree = false;
    };
    std::vector<DrawReference> drawReferences;

    const auto& transparentPlacements =
        preparedView.eligiblePlacementIndices[diligentMapSceneryPassIndex(
            DiligentSceneryPass::Transparent)];
    const auto& frame = frameRenderer.frameData();
    if (frame.width <= 0 || frame.height <= 0) {
        throw std::logic_error("Diligent scene has invalid dimensions for Hi-Z culling");
    }
    for (const std::size_t placementIndex : transparentPlacements) {
        const DiligentMapSceneryPlacement& placement = preparedView.placements[placementIndex];
        DiligentMapSceneryPreparedPlacement& prepared =
            preparedView.preparedPlacements[placementIndex];
        if (prepared.status != DiligentMapSceneryPlacementDrawResult::Status::Submitted ||
            prepared.asset == nullptr) {
            continue;
        }

        const std::span<const DiligentSceneryBatch> batches = prepared.asset->batches();
        if (prepared.drawStates.batches.size() != batches.size()) {
            throw std::invalid_argument(
                "Diligent scenery draw state count does not match the asset");
        }
        DiligentHiZCandidateDraws candidate;
        if (draws.size() > std::numeric_limits<std::uint32_t>::max()) {
            throw std::length_error("Diligent Hi-Z draw count exceeds the supported range");
        }
        candidate.firstDraw = static_cast<std::uint32_t>(draws.size());
        for (std::size_t batchIndex = 0; batchIndex < batches.size(); ++batchIndex) {
            const DiligentSceneryBatch& batch = batches[batchIndex];
            const auto& source = batch.source.batch;
            const DiligentSceneryOpaqueDraw& draw = prepared.drawStates.batches[batchIndex];
            const bool mayDrawTransparent =
                diligentMapSceneryBatchCanUseHiZOcclusion(batch) && draw.visibilityFade > 0.0F &&
                (!draw.viewBoundsTested || draw.viewBoundsVisible) && batch.mesh != nullptr &&
                (source.textTextureIndex >= 0 || source.noZwrite || source.alphaMode == 2 ||
                 source.alphaMode == 3 ||
                 (draw.visibilityFade < 1.0F &&
                  (source.alphaMode == 0 || source.alphaMode == 1))) &&
                (!draw.sceneryLodIndex || source.sceneryLodIndex == *draw.sceneryLodIndex) &&
                (source.visibilityVariable.empty() ||
                 (placement.variables != nullptr
                      ? placement.variables->get(source.visibilityVariable)
                      : 0.0F) == static_cast<float>(source.visibilityValue));
            if (!mayDrawTransparent) {
                continue;
            }
            const std::uint32_t elementCount =
                batch.mesh->isIndexed() ? batch.mesh->indexCount() : batch.mesh->vertexCount();
            if (elementCount == 0) {
                continue;
            }
            draws.push_back({elementCount});
            drawReferences.push_back({placementIndex, batchIndex, false});
        }

        const auto trees = prepared.asset->trees();
        if (prepared.drawStates.trees.size() != trees.size()) {
            throw std::invalid_argument(
                "Diligent scenery tree draw state count does not match the asset");
        }
        for (std::size_t treeIndex = 0; treeIndex < trees.size(); ++treeIndex) {
            const DiligentSceneryTreeBatch& tree = trees[treeIndex];
            const DiligentSceneryOpaqueDraw& draw = prepared.drawStates.trees[treeIndex];
            const bool mayDrawTransparentTree =
                draw.visibilityFade > 0.0F && (!draw.viewBoundsTested || draw.viewBoundsVisible) &&
                tree.mesh != nullptr && !tree.source.noZcheck &&
                (tree.source.noZwrite || draw.visibilityFade < 1.0F);
            if (!mayDrawTransparentTree) {
                continue;
            }
            const std::uint32_t elementCount =
                tree.mesh->isIndexed() ? tree.mesh->indexCount() : tree.mesh->vertexCount();
            if (elementCount == 0) {
                continue;
            }
            draws.push_back({elementCount});
            drawReferences.push_back({placementIndex, treeIndex, true});
        }
        candidate.drawCount = static_cast<std::uint32_t>(draws.size()) - candidate.firstDraw;
        if (candidate.drawCount == 0) {
            continue;
        }
        const auto bounds = projectDiligentHiZBounds(
            prepared.modelView, frame.currentProjection, {0.0, 0.0, 0.0}, placement.boundingRadius,
            static_cast<std::uint32_t>(frame.width), static_cast<std::uint32_t>(frame.height),
            frameRenderer.device().GetDeviceInfo().NDC.MinZ,
            frameRenderer.device().GetDeviceInfo().NDC.YtoVScale,
            frameRenderer.device().GetDeviceInfo().NDC.ZtoDepthScale);
        if (bounds) {
            candidate.bounds = *bounds;
            candidate.canCull = true;
        }
        candidates.push_back(candidate);
    }

    const char* candidateStatus = candidates.empty() || draws.empty()
                                      ? "prepareDiligentMapSceneryIndirectArguments.noDraws"
                                      : "prepareDiligentMapSceneryIndirectArguments.drawsPrepared";
    TraceScope candidateStatusTrace("render", candidateStatus);
    Diligent::IBuffer* arguments = frameRenderer.buildSceneryOcclusionArguments(candidates, draws);
    if (arguments == nullptr) {
        return;
    }
    if (drawReferences.size() != draws.size()) {
        throw std::logic_error("Diligent Hi-Z draw references do not match the draw list");
    }
    for (std::size_t drawIndex = 0; drawIndex < drawReferences.size(); ++drawIndex) {
        const DrawReference& reference = drawReferences[drawIndex];
        DiligentMapSceneryPreparedPlacement& prepared =
            preparedView.preparedPlacements[reference.placementIndex];
        DiligentSceneryOpaqueDraw& draw = reference.tree
                                              ? prepared.drawStates.trees[reference.drawIndex]
                                              : prepared.drawStates.batches[reference.drawIndex];
        draw.indirectArgsBuffer = arguments;
        draw.indirectArgsOffset = drawIndex * DILIGENT_HIZ_INDIRECT_ARGUMENT_STRIDE_BYTES;
    }
}

struct DiligentOpaqueSceneryBatchGroupKey {
    const openbus::rendering::DiligentSceneryAsset* asset = nullptr;
    std::size_t batchIndex = 0;
    Diligent::ITextureView* seasonalTexture = nullptr;
    Diligent::ITextureView* dynamicTexture = nullptr;
    Diligent::ITextureView* textTexture = nullptr;
    std::optional<double> weatherBrightness;
    float visibilityFade = 1.0F;
    std::optional<std::size_t> sceneryLodIndex;
    bool reverseWinding = false;
    const ModelMaterialState* selectedItem = nullptr;
    float lightmapStrength = 0.0F;
    float nightmapStrength = 0.0F;
    std::optional<float> texcoordOffsetX;
    std::optional<float> texcoordOffsetY;
    double alphaScale = 1.0;

    bool operator==(const DiligentOpaqueSceneryBatchGroupKey&) const = default;
};

struct DiligentOpaqueSceneryBatchGroupKeyHash {
    std::size_t operator()(const DiligentOpaqueSceneryBatchGroupKey& key) const noexcept {
        std::size_t seed = std::hash<const void*>{}(key.asset);
        const auto combine = [&seed](std::size_t value) {
            seed ^= value + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
        };
        combine(std::hash<std::size_t>{}(key.batchIndex));
        combine(std::hash<Diligent::ITextureView*>{}(key.seasonalTexture));
        combine(std::hash<Diligent::ITextureView*>{}(key.dynamicTexture));
        combine(std::hash<Diligent::ITextureView*>{}(key.textTexture));
        combine(std::hash<std::optional<double>>{}(key.weatherBrightness));
        combine(std::hash<float>{}(key.visibilityFade));
        combine(std::hash<std::optional<std::size_t>>{}(key.sceneryLodIndex));
        combine(std::hash<bool>{}(key.reverseWinding));
        combine(std::hash<const void*>{}(key.selectedItem));
        combine(std::hash<float>{}(key.lightmapStrength));
        combine(std::hash<float>{}(key.nightmapStrength));
        combine(std::hash<std::optional<float>>{}(key.texcoordOffsetX));
        combine(std::hash<std::optional<float>>{}(key.texcoordOffsetY));
        combine(std::hash<double>{}(key.alphaScale));
        return seed;
    }
};

inline DiligentOpaqueSceneryBatchGroupKey makeDiligentOpaqueSceneryBatchGroupKey(
    const openbus::rendering::DiligentSceneryAsset& asset, std::size_t batchIndex,
    const openbus::rendering::DiligentSceneryBatch& batch,
    const openbus::rendering::DiligentSceneryOpaqueDraw& draw, const ::Variables* variables) {
    const auto runtime =
        batch.resolveRuntime(variables, draw.weatherBrightness, draw.scheduleVariationSeed,
                             draw.dayOfWeek, draw.schoolHoliday);
    DiligentOpaqueSceneryBatchGroupKey key;
    key.asset = &asset;
    key.batchIndex = batchIndex;
    key.seasonalTexture = draw.seasonalTexture;
    key.dynamicTexture = draw.dynamicTexture;
    key.textTexture = draw.textTexture;
    key.weatherBrightness = draw.weatherBrightness;
    key.visibilityFade = draw.visibilityFade;
    key.sceneryLodIndex = draw.sceneryLodIndex;
    key.reverseWinding = draw.reverseWinding;
    key.selectedItem = runtime.selectedItem;
    key.lightmapStrength = runtime.lightmapStrength;
    key.nightmapStrength = runtime.nightmapStrength;
    key.texcoordOffsetX = runtime.texcoordOffsetX;
    key.texcoordOffsetY = runtime.texcoordOffsetY;
    key.alphaScale = runtime.alphaScale;
    return key;
}

inline std::uint8_t
diligentMapSceneryPassMask(openbus::rendering::DiligentSceneryPass pass) noexcept {
    switch (pass) {
    case openbus::rendering::DiligentSceneryPass::Opaque:
        return 1U;
    case openbus::rendering::DiligentSceneryPass::Transparent:
        return 2U;
    case openbus::rendering::DiligentSceneryPass::TransmapDepthPrepass:
        return 4U;
    }
    return 0U;
}

inline std::size_t
diligentMapSceneryPassIndex(openbus::rendering::DiligentSceneryPass pass) noexcept {
    switch (pass) {
    case openbus::rendering::DiligentSceneryPass::Opaque:
        return 0;
    case openbus::rendering::DiligentSceneryPass::Transparent:
        return 1;
    case openbus::rendering::DiligentSceneryPass::TransmapDepthPrepass:
        return 2;
    }
    return 3;
}

inline void
appendDiligentMapSceneryPassIndices(std::array<std::vector<std::size_t>, 3>& indices,
                                    std::size_t placementIndex,
                                    const DiligentMapSceneryPreparedPlacement& prepared) {
    if (prepared.status != DiligentMapSceneryPlacementDrawResult::Status::Submitted) {
        return;
    }
    constexpr std::array passes = {
        openbus::rendering::DiligentSceneryPass::Opaque,
        openbus::rendering::DiligentSceneryPass::Transparent,
        openbus::rendering::DiligentSceneryPass::TransmapDepthPrepass,
    };
    for (const auto pass : passes) {
        const std::size_t passIndex = diligentMapSceneryPassIndex(pass);
        if ((prepared.eligiblePassMask & diligentMapSceneryPassMask(pass)) != 0U) {
            indices[passIndex].push_back(placementIndex);
        }
    }
}

inline bool
isDiligentMapSceneryOpaquePlacementFullyInstanced(bool hasTreeBatches, std::size_t opaqueBatchCount,
                                                  std::size_t instancedBatchCount) noexcept {
    return !hasTreeBatches && opaqueBatchCount == instancedBatchCount;
}

inline std::size_t
selectDiligentMapSceneryLod(const openbus::rendering::DiligentSceneryAsset& asset,
                            const openbus::rendering::Matrix4& modelView) {
    const auto center = openbus::rendering::transformPoint(modelView, {0.0, 0.0, 0.0, 1.0});
    if (!std::all_of(center.begin(), center.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent map scenery view position is invalid");
    }
    return asset.selectLod(std::hypot(center[0], center[1], center[2]));
}

inline DiligentMapSceneryDrawStates makeDiligentMapSceneryDrawStates(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    const DiligentMapSceneryPlacement& placement,
    const openbus::rendering::DiligentSceneryAsset& asset,
    std::span<Diligent::ITextureView* const> seasonalBatchTextures = {},
    std::span<Diligent::ITextureView* const> dynamicBatchTextures = {},
    std::span<Diligent::ITextureView* const> textBatchTextures = {},
    std::span<Diligent::ITextureView* const> seasonalTreeTextures = {}, float visibilityFade = 1.0F,
    std::optional<double> weatherBrightness = std::nullopt, bool reverseWinding = false,
    std::optional<std::size_t> sceneryLodIndex = std::nullopt,
    std::span<const std::uint8_t> visibleBatchMask = {},
    std::span<const std::uint8_t> visibleTreeMask = {}, std::optional<int> dayOfWeek = std::nullopt,
    bool schoolHoliday = false) {
    const auto validateCount = [](std::size_t supplied, std::size_t expected,
                                  const char* resourceName) {
        if (supplied != 0 && supplied != expected) {
            throw std::invalid_argument(std::string("Diligent map scenery ") + resourceName +
                                        " count does not match the prepared asset");
        }
    };
    const auto batches = asset.batches();
    const auto trees = asset.trees();
    validateCount(seasonalBatchTextures.size(), batches.size(), "seasonal texture");
    validateCount(dynamicBatchTextures.size(), batches.size(), "dynamic texture");
    validateCount(textBatchTextures.size(), batches.size(), "text texture");
    validateCount(seasonalTreeTextures.size(), trees.size(), "seasonal tree texture");
    validateCount(visibleBatchMask.size(), batches.size(), "visible batch");
    validateCount(visibleTreeMask.size(), trees.size(), "visible tree");
    for (std::size_t index = 0; index < batches.size(); ++index) {
        if (!visibleBatchMask.empty() && visibleBatchMask[index] == 0U) {
            continue;
        }
        const auto& source = batches[index].source.batch;
        if ((source.scriptTextureIndex >= 0 || !source.freeTextureVariable.empty()) &&
            (dynamicBatchTextures.empty() || dynamicBatchTextures[index] == nullptr)) {
            throw std::invalid_argument(
                "Diligent map scenery dynamic texture is required for this batch");
        }
        if (source.textTextureIndex >= 0 &&
            (textBatchTextures.empty() || textBatchTextures[index] == nullptr)) {
            throw std::invalid_argument(
                "Diligent map scenery text texture is required for this batch");
        }
    }

    const auto resolveSeasonalTexture =
        [&frameRenderer, seasonIndex = placement.seasonIndex](
            const std::shared_ptr<const openbus::rendering::SharedMapTextureImages::SeasonalPaths>&
                seasonalPaths) -> Diligent::ITextureView* {
        if (!seasonalPaths) {
            return nullptr;
        }
        return resolveDiligentMapSeasonalTexture(
            seasonIndex, *seasonalPaths, [&frameRenderer](const std::filesystem::path& path) {
                const auto* texture = frameRenderer.seasonalSceneryTexture(path);
                return texture ? &texture->shaderResourceView() : nullptr;
            });
    };
    const auto makeDraw =
        [&](std::size_t index,
            const std::shared_ptr<const openbus::rendering::SharedMapTextureImages::SeasonalPaths>&
                seasonalPaths,
            std::span<Diligent::ITextureView* const> seasonalTextures,
            std::span<Diligent::ITextureView* const> dynamicTextures,
            std::span<Diligent::ITextureView* const> textTextures) {
            openbus::rendering::DiligentSceneryOpaqueDraw draw;
            draw.variables = placement.variables;
            draw.weatherBrightness = weatherBrightness;
            draw.scheduleVariationSeed = placement.motionObjectId;
            draw.dayOfWeek = dayOfWeek;
            draw.schoolHoliday = schoolHoliday;
            draw.visibilityFade = visibilityFade;
            draw.reverseWinding = reverseWinding;
            draw.sceneryLodIndex = sceneryLodIndex;
            draw.seasonalTexture = seasonalTextures.empty() ? resolveSeasonalTexture(seasonalPaths)
                                                            : seasonalTextures[index];
            if (!dynamicTextures.empty()) {
                draw.dynamicTexture = dynamicTextures[index];
            }
            if (!textTextures.empty()) {
                draw.textTexture = textTextures[index];
            }
            return draw;
        };

    const auto makeCulledDraw = [&placement]() {
        openbus::rendering::DiligentSceneryOpaqueDraw draw;
        draw.variables = placement.variables;
        draw.viewBoundsTested = true;
        return draw;
    };
    DiligentMapSceneryDrawStates states;
    states.batches.reserve(batches.size());
    for (std::size_t index = 0; index < batches.size(); ++index) {
        if (!visibleBatchMask.empty() && visibleBatchMask[index] == 0U) {
            states.batches.push_back(makeCulledDraw());
        } else {
            auto draw = makeDraw(index, batches[index].source.seasonTexturePaths,
                                 seasonalBatchTextures, dynamicBatchTextures, textBatchTextures);
            draw.viewBoundsTested = !visibleBatchMask.empty();
            draw.viewBoundsVisible = visibleBatchMask.empty() || visibleBatchMask[index] != 0U;
            states.batches.push_back(std::move(draw));
        }
    }
    states.trees.reserve(trees.size());
    for (std::size_t index = 0; index < trees.size(); ++index) {
        if (!visibleTreeMask.empty() && visibleTreeMask[index] == 0U) {
            states.trees.push_back(makeCulledDraw());
        } else {
            auto draw =
                makeDraw(index, trees[index].seasonTexturePaths, seasonalTreeTextures, {}, {});
            draw.viewBoundsTested = !visibleTreeMask.empty();
            draw.viewBoundsVisible = visibleTreeMask.empty() || visibleTreeMask[index] != 0U;
            states.trees.push_back(std::move(draw));
        }
    }
    return states;
}

inline DiligentMapSceneryPreparedView prepareDiligentMapSceneryPlacements(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    std::span<const DiligentMapSceneryPlacement> placements,
    std::span<const openbus::rendering::DiligentSceneryPass> passes,
    const openbus::rendering::Matrix4& view,
    std::span<const DiligentMapSceneryRuntimeState> runtimeStates = {},
    std::optional<double> weatherBrightness = std::nullopt,
    double minimumObjectViewportFraction = 0.0,
    std::span<const openbus::rendering::DiligentSceneryAsset* const> resolvedAssets = {},
    const openbus::rendering::Matrix4* projectionOverride = nullptr,
    std::optional<int> dayOfWeek = std::nullopt, bool schoolHoliday = false) {
    if (!runtimeStates.empty() && runtimeStates.size() != placements.size()) {
        throw std::invalid_argument(
            "Diligent map scenery runtime states do not match the placement count");
    }
    if (!resolvedAssets.empty() && resolvedAssets.size() != placements.size()) {
        throw std::invalid_argument("Diligent map scenery assets do not match the placement count");
    }
    if (!placements.empty() &&
        (!std::isfinite(minimumObjectViewportFraction) || minimumObjectViewportFraction < 0.0 ||
         minimumObjectViewportFraction > 1.0)) {
        throw std::invalid_argument("Diligent map scenery minimum viewport fraction is invalid");
    }

    DiligentMapSceneryPreparedView preparedView;
    preparedView.placements = placements;
    preparedView.view = view;
    preparedView.projection = projectionOverride != nullptr
                                  ? *projectionOverride
                                  : frameRenderer.frameData().currentProjection;
    if (!placements.empty()) {
        preparedView.viewFrustum =
            openbus::rendering::buildReversedZViewFrustum(preparedView.projection);
    }
    preparedView.preparedPlacements.reserve(placements.size());
    std::vector<std::uint8_t> visibleBatchMask;
    std::vector<std::uint8_t> visibleTreeMask;
    std::vector<Diligent::ITextureView*> dynamicBatchTextures;
    std::vector<Diligent::ITextureView*> textBatchTextures;
    for (std::size_t index = 0; index < placements.size(); ++index) {
        const DiligentMapSceneryPlacement& placement = placements[index];
        DiligentMapSceneryPreparedPlacement prepared;
        openbus::rendering::TraceScope preflightTrace(
            "render", "drawDiligentMapSceneryPlacements.preflightPlacement");
        if (placement.motionObjectId == 0) {
            throw std::invalid_argument(
                "Diligent map scenery placement requires a stable motion object identifier");
        }
        DiligentMapSceneryRuntimeState runtime =
            runtimeStates.empty() ? DiligentMapSceneryRuntimeState{} : runtimeStates[index];
        if (!runtime.weatherBrightness.has_value()) {
            runtime.weatherBrightness = weatherBrightness;
        }
        bool placementVisibilityChecked = false;
        const auto placementIsVisible = [&]() {
            openbus::rendering::TraceScope visibilityTrace(
                "render", "drawDiligentMapSceneryPlacements.testPlacementVisibility");
            const bool visible = isDiligentMapSceneryPlacementVisibleInView(
                placement, view, preparedView.viewFrustum);
            visibilityTrace.finish();
            return visible;
        };
        if (minimumObjectViewportFraction > 0.0 &&
            !std::all_of(placement.worldPosition.begin(), placement.worldPosition.end(),
                         [](double value) { return std::isfinite(value); })) {
            throw std::invalid_argument("Invalid Diligent map scenery visibility-fade inputs");
        }
        if (std::isfinite(runtime.visibilityFade) && runtime.visibilityFade > 0.0F &&
            runtime.visibilityFade <= 1.0F) {
            placementVisibilityChecked = true;
            if (!placementIsVisible()) {
                prepared.status = DiligentMapSceneryPlacementDrawResult::Status::Culled;
                preparedView.preparedPlacements.push_back(std::move(prepared));
                continue;
            }
        }
        if (minimumObjectViewportFraction > 0.0) {
            openbus::rendering::TraceScope viewportFadeTrace(
                "render", "drawDiligentMapSceneryPlacements.evaluateViewportFade");
            runtime.visibilityFade *= diligentMapSceneryVisibilityFade(
                placement, view, preparedView.projection, minimumObjectViewportFraction);
            viewportFadeTrace.finish();
        }
        if (!std::isfinite(runtime.visibilityFade) || runtime.visibilityFade < 0.0F ||
            runtime.visibilityFade > 1.0F) {
            throw std::invalid_argument(
                "Diligent map scenery visibility fade must be finite and in [0, 1]");
        }
        if (runtime.visibilityFade == 0.0F) {
            prepared.status = DiligentMapSceneryPlacementDrawResult::Status::Culled;
            preparedView.preparedPlacements.push_back(std::move(prepared));
            continue;
        }

        if (!placementVisibilityChecked && !placementIsVisible()) {
            prepared.status = DiligentMapSceneryPlacementDrawResult::Status::Culled;
            preparedView.preparedPlacements.push_back(std::move(prepared));
            continue;
        }

        if (resolvedAssets.empty()) {
            openbus::rendering::TraceScope assetLookupTrace(
                "render", "drawDiligentMapSceneryPlacements.lookupAsset");
            prepared.asset =
                frameRenderer.sceneryAsset(placement.configPathValue(), placement.assetRootValue());
            assetLookupTrace.finish();
        } else {
            prepared.asset = resolvedAssets[index];
        }
        if (prepared.asset == nullptr) {
            prepared.status = DiligentMapSceneryPlacementDrawResult::Status::AssetPending;
            preparedView.preparedPlacements.push_back(std::move(prepared));
            continue;
        }

        {
            openbus::rendering::TraceScope passEligibilityTrace(
                "render", "drawDiligentMapSceneryPlacements.checkPassEligibility");
            for (const openbus::rendering::DiligentSceneryPass pass : passes) {
                const std::uint8_t passMask = diligentMapSceneryPassMask(pass);
                if (passMask != 0U && (prepared.eligiblePassMask & passMask) == 0U &&
                    prepared.asset->mayRenderPass(pass, runtime.visibilityFade)) {
                    prepared.eligiblePassMask |= passMask;
                }
            }
            passEligibilityTrace.finish();
        }
        if (prepared.eligiblePassMask == 0U) {
            prepared.status = DiligentMapSceneryPlacementDrawResult::Status::Submitted;
            preparedView.preparedPlacements.push_back(std::move(prepared));
            continue;
        }

        prepared.modelView = openbus::rendering::multiplyMatrix4(view, placement.worldTransform);
        prepared.modelViewProjection =
            openbus::rendering::multiplyMatrix4(preparedView.projection, prepared.modelView);
        const std::size_t sceneryLodIndex =
            selectDiligentMapSceneryLod(*prepared.asset, prepared.modelView);
        const double modelViewScale =
            openbus::rendering::maximumLinearTransformScale(prepared.modelView);
        const auto batches = prepared.asset->batches();
        const auto trees = prepared.asset->trees();
        visibleBatchMask.assign(batches.size(), 0U);
        for (std::size_t batchIndex = 0; batchIndex < batches.size(); ++batchIndex) {
            const auto& batch = batches[batchIndex];
            const auto& source = batch.source.batch;
            const bool lodMatches = source.sceneryLodIndex == sceneryLodIndex;
            const bool visibilityMatches =
                source.visibilityVariable.empty() ||
                (placement.variables != nullptr
                     ? placement.variables->get(source.visibilityVariable)
                     : 0.0F) == static_cast<float>(source.visibilityValue);
            visibleBatchMask[batchIndex] =
                batch.mesh != nullptr && lodMatches && visibilityMatches &&
                        isDiligentMapScenerySphereVisibleInView(
                            preparedView.viewFrustum, prepared.modelView, modelViewScale,
                            batch.localCenter, batch.localRadius)
                    ? 1U
                    : 0U;
        }
        visibleTreeMask.assign(trees.size(), 0U);
        for (std::size_t treeIndex = 0; treeIndex < trees.size(); ++treeIndex) {
            const auto& tree = trees[treeIndex];
            visibleTreeMask[treeIndex] =
                tree.mesh != nullptr && tree.source.sceneryLodIndex == sceneryLodIndex &&
                        isDiligentMapScenerySphereVisibleInView(preparedView.viewFrustum,
                                                                prepared.modelView, modelViewScale,
                                                                tree.localCenter, tree.localRadius)
                    ? 1U
                    : 0U;
        }

        preflightTrace.finish();
        if (runtimeStates.empty()) {
            openbus::rendering::TraceScope runtimeTextureTrace(
                "render", "drawDiligentMapSceneryPlacements.syncRuntimeTextures");
            const bool texturesReady = frameRenderer.synchronizeMapSceneryRuntimeTextures(
                placement.motionObjectId, *prepared.asset, placement.scriptRuntime,
                placement.variables, placement.assetRootValue(), dynamicBatchTextures,
                textBatchTextures, visibleBatchMask);
            runtimeTextureTrace.finish();
            if (!texturesReady) {
                prepared.status =
                    DiligentMapSceneryPlacementDrawResult::Status::RuntimeTexturePending;
                preparedView.preparedPlacements.push_back(std::move(prepared));
                continue;
            }
        }

        {
            openbus::rendering::TraceScope drawStatesTrace(
                "render", "drawDiligentMapSceneryPlacementWithResources.prepareDrawStates");
            prepared.drawStates =
                runtimeStates.empty()
                    ? makeDiligentMapSceneryDrawStates(
                          frameRenderer, placement, *prepared.asset, runtime.seasonalBatchTextures,
                          dynamicBatchTextures, textBatchTextures, runtime.seasonalTreeTextures,
                          runtime.visibilityFade, runtime.weatherBrightness, runtime.reverseWinding,
                          sceneryLodIndex, visibleBatchMask, visibleTreeMask, dayOfWeek,
                          schoolHoliday)
                    : makeDiligentMapSceneryDrawStates(
                          frameRenderer, placement, *prepared.asset, runtime.seasonalBatchTextures,
                          runtime.dynamicBatchTextures, runtime.textBatchTextures,
                          runtime.seasonalTreeTextures, runtime.visibilityFade,
                          runtime.weatherBrightness, runtime.reverseWinding, sceneryLodIndex,
                          visibleBatchMask, visibleTreeMask, dayOfWeek, schoolHoliday);
            drawStatesTrace.finish();
        }

        prepared.status = DiligentMapSceneryPlacementDrawResult::Status::Submitted;
        appendDiligentMapSceneryPassIndices(preparedView.eligiblePlacementIndices, index, prepared);
        preparedView.preparedPlacements.push_back(std::move(prepared));
    }
    preparedView.eligiblePlacementIndices[1] = orderDiligentMapSceneryPlacementIndices(
        preparedView.placements, preparedView.eligiblePlacementIndices[1], preparedView.view);
    return preparedView;
}

// Only adjacent, fully visible single-batch opaque placements are instanced. All other
// submissions retain their original order; the optional counter accumulates issued batches.
inline std::vector<DiligentMapSceneryPlacementDrawResult>
drawDiligentMapSceneryPreparedPlacementsInView(
    const DiligentMapSceneryPreparedView& preparedView,
    openbus::rendering::DiligentSceneryPass pass,
    openbus::rendering::DiligentTexturedMeshRenderer& meshes, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture,
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    bool enableOpaqueInstancing = false, std::size_t* instancedDrawCount = nullptr) {
    if (preparedView.preparedPlacements.size() != preparedView.placements.size()) {
        throw std::invalid_argument(
            "Diligent secondary-view prepared states do not match the placement count");
    }
    const std::size_t passIndex = diligentMapSceneryPassIndex(pass);
    std::vector<DiligentMapSceneryPlacementDrawResult> results;
    if (passIndex >= preparedView.eligiblePlacementIndices.size()) {
        return results;
    }

    const auto& placementIndices = preparedView.eligiblePlacementIndices[passIndex];
    results.reserve(placementIndices.size());
    const auto validatePlacement = [&](std::size_t placementIndex) {
        if (placementIndex >= preparedView.placements.size()) {
            throw std::out_of_range(
                "Diligent secondary-view prepared placement index is out of range");
        }
        const DiligentMapSceneryPreparedPlacement& prepared =
            preparedView.preparedPlacements[placementIndex];
        if (prepared.status != DiligentMapSceneryPlacementDrawResult::Status::Submitted ||
            prepared.asset == nullptr) {
            throw std::logic_error(
                "Diligent secondary-view eligible placement is not ready to draw");
        }
    };
    struct InstanceCandidate {
        DiligentOpaqueSceneryBatchGroupKey key;
        openbus::rendering::DiligentSceneryOpaqueDraw draw;
    };
    const auto instanceDraw = [&](std::size_t placementIndex) -> std::optional<InstanceCandidate> {
        const auto& placement = preparedView.placements[placementIndex];
        const auto& prepared = preparedView.preparedPlacements[placementIndex];
        const auto batches = prepared.asset->batches();
        if (batches.size() != 1 || !prepared.asset->trees().empty() ||
            prepared.drawStates.batches.size() != 1 || !prepared.drawStates.trees.empty()) {
            return std::nullopt;
        }
        auto draw = prepared.drawStates.batches.front();
        const auto& batch = batches.front();
        const auto& source = batch.source.batch;
        draw.variables = placement.variables != nullptr ? placement.variables : draw.variables;
        if (batch.mesh == nullptr || source.noZcheck || source.noZwrite ||
            (source.alphaMode != 0 && source.alphaMode != 1) || source.textTextureIndex >= 0 ||
            draw.visibilityFade != 1.0F || !draw.viewBoundsTested || !draw.viewBoundsVisible ||
            draw.indirectArgsBuffer != nullptr ||
            (draw.sceneryLodIndex && source.sceneryLodIndex != *draw.sceneryLodIndex) ||
            (!source.visibilityVariable.empty() &&
             (draw.variables != nullptr ? draw.variables->get(source.visibilityVariable) : 0.0F) !=
                 static_cast<float>(source.visibilityValue))) {
            return std::nullopt;
        }
        return InstanceCandidate{
            makeDiligentOpaqueSceneryBatchGroupKey(*prepared.asset, 0, batch, draw, draw.variables),
            draw};
    };
    for (std::size_t position = 0; position < placementIndices.size();) {
        const std::size_t placementIndex = placementIndices[position];
        validatePlacement(placementIndex);
        const DiligentMapSceneryPlacement& placement = preparedView.placements[placementIndex];
        const DiligentMapSceneryPreparedPlacement& prepared =
            preparedView.preparedPlacements[placementIndex];
        const auto firstDraw =
            enableOpaqueInstancing && pass == openbus::rendering::DiligentSceneryPass::Opaque
                ? instanceDraw(placementIndex)
                : std::nullopt;
        std::size_t end = position + 1;
        if (firstDraw) {
            while (end < placementIndices.size()) {
                const std::size_t nextIndex = placementIndices[end];
                validatePlacement(nextIndex);
                if (preparedView.preparedPlacements[nextIndex].asset != prepared.asset) {
                    break;
                }
                const auto nextDraw = instanceDraw(nextIndex);
                if (!nextDraw || nextDraw->key != firstDraw->key) {
                    break;
                }
                ++end;
            }
        }
        if (end - position >= 2) {
            const auto sceneryLighting = openbus::rendering::diligentSceneryLighting(
                lighting, prepared.asset->noMapLighting());
            std::vector<openbus::rendering::DiligentMeshInstanceTransform> transforms;
            transforms.reserve(end - position);
            for (std::size_t i = position; i < end; ++i) {
                const auto& instance = preparedView.preparedPlacements[placementIndices[i]];
                openbus::rendering::DiligentMeshInstanceTransform transform;
                transform.modelViewProjection = instance.modelViewProjection;
                transform.previousModelViewProjection = instance.modelViewProjection;
                // Match the secondary-view scalar path's supplied lighting matrices exactly.
                transform.objectToView = sceneryLighting.objectToView;
                transform.normalTransform = sceneryLighting.normalTransform;
                transforms.push_back(transform);
            }
            if (prepared.asset->batches().front().drawOpaqueInstanced(
                    meshes, context, fallbackTexture, transforms, firstDraw->draw,
                    sceneryLighting)) {
                if (instancedDrawCount != nullptr) {
                    ++*instancedDrawCount;
                }
                for (std::size_t i = position; i < end; ++i) {
                    openbus::rendering::DiligentSceneryDrawResult drawResult;
                    drawResult.batchesDrawn = 1;
                    results.push_back({preparedView.placements[placementIndices[i]].motionObjectId,
                                       DiligentMapSceneryPlacementDrawResult::Status::Submitted,
                                       drawResult});
                }
                position = end;
                continue;
            }
        }
        const auto drawResult = drawDiligentMapSceneryInView(
            *prepared.asset, pass, meshes, context, fallbackTexture, prepared.modelViewProjection,
            prepared.modelView, preparedView.viewFrustum, prepared.drawStates.batches,
            prepared.drawStates.trees, lighting, placement.variables);
        results.push_back({placement.motionObjectId,
                           DiligentMapSceneryPlacementDrawResult::Status::Submitted, drawResult});
        ++position;
    }
    return results;
}

inline std::vector<DiligentMapSceneryPlacementDrawResult> drawDiligentMapSceneryPreparedPlacements(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    const DiligentMapSceneryPreparedView& preparedView,
    openbus::rendering::DiligentSceneryPass pass, Diligent::ITextureView& fallbackTexture,
    std::uint64_t viewId = 0, bool geometryHistoryValid = true,
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    bool collectResults = true) {
    if (preparedView.preparedPlacements.size() != preparedView.placements.size()) {
        throw std::invalid_argument(
            "Diligent map scenery prepared states do not match the placement count");
    }
    const std::uint8_t passMask = diligentMapSceneryPassMask(pass);
    std::vector<DiligentMapSceneryPlacementDrawResult> results;
    if (collectResults) {
        results.reserve(preparedView.placements.size());
    }
    struct OpaqueBatchGroup {
        DiligentOpaqueSceneryBatchGroupKey key;
        std::size_t batchIndex = 0;
        openbus::rendering::DiligentSceneryOpaqueDraw draw;
        std::vector<openbus::rendering::DiligentSceneryBatchInstance> instances;
        std::vector<std::size_t> placementIndices;
    };
    std::vector<OpaqueBatchGroup> opaqueBatchGroups;
    std::unordered_map<DiligentOpaqueSceneryBatchGroupKey, std::size_t,
                       DiligentOpaqueSceneryBatchGroupKeyHash>
        opaqueBatchGroupLookup;
    const bool collectOpaqueBatchInstances =
        !collectResults && pass == openbus::rendering::DiligentSceneryPass::Opaque;
    std::vector<std::size_t> opaqueBatchCounts;
    if (collectOpaqueBatchInstances) {
        opaqueBatchCounts.resize(preparedView.placements.size(), 0);
        const std::size_t passIndex = diligentMapSceneryPassIndex(pass);
        const auto& placementIndices = preparedView.eligiblePlacementIndices[passIndex];
        opaqueBatchGroupLookup.reserve(placementIndices.size());
        for (const std::size_t placementIndex : placementIndices) {
            const auto& placement = preparedView.placements[placementIndex];
            const auto& prepared = preparedView.preparedPlacements[placementIndex];
            if (prepared.asset == nullptr ||
                prepared.status != DiligentMapSceneryPlacementDrawResult::Status::Submitted) {
                continue;
            }
            const auto batches = prepared.asset->batches();
            if (prepared.drawStates.batches.size() != batches.size()) {
                throw std::invalid_argument(
                    "Diligent scenery draw state count does not match the asset");
            }
            std::optional<double> transformScale;
            for (std::size_t batchIndex = 0; batchIndex < batches.size(); ++batchIndex) {
                const auto& batch = batches[batchIndex];
                const auto& source = batch.source.batch;
                const auto& draw = prepared.drawStates.batches[batchIndex];
                if (draw.viewBoundsTested && !draw.viewBoundsVisible) {
                    continue;
                }
                const ::Variables* selectedVariables =
                    placement.variables != nullptr ? placement.variables : draw.variables;
                const bool opaqueBatch =
                    batch.mesh != nullptr && (source.alphaMode == 0 || source.alphaMode == 1) &&
                    source.textTextureIndex < 0 && !source.noZwrite &&
                    draw.visibilityFade == 1.0F &&
                    (!draw.sceneryLodIndex || source.sceneryLodIndex == *draw.sceneryLodIndex) &&
                    (source.visibilityVariable.empty() ||
                     (selectedVariables != nullptr
                          ? selectedVariables->get(source.visibilityVariable)
                          : 0.0F) == static_cast<float>(source.visibilityValue));
                const auto isBatchVisible = [&]() {
                    if (!transformScale.has_value()) {
                        transformScale =
                            openbus::rendering::maximumLinearTransformScale(prepared.modelView);
                    }
                    return frameRenderer.isSphereVisibleInView(
                        prepared.modelView, batch.localCenter, batch.localRadius, *transformScale);
                };
                if (!opaqueBatch || (!draw.viewBoundsTested && !isBatchVisible())) {
                    continue;
                }
                ++opaqueBatchCounts[placementIndex];
                if (source.noZcheck) {
                    continue;
                }
                const auto key = makeDiligentOpaqueSceneryBatchGroupKey(
                    *prepared.asset, batchIndex, batch, draw, selectedVariables);
                const auto [entry, inserted] =
                    opaqueBatchGroupLookup.emplace(key, opaqueBatchGroups.size());
                if (inserted) {
                    OpaqueBatchGroup group;
                    group.key = key;
                    group.batchIndex = batchIndex;
                    group.draw = draw;
                    group.draw.variables = selectedVariables;
                    opaqueBatchGroups.push_back(std::move(group));
                }
                OpaqueBatchGroup& group = opaqueBatchGroups[entry->second];
                group.instances.push_back(
                    {prepared.modelViewProjection, prepared.modelView, placement.motionObjectId});
                group.placementIndices.push_back(placementIndex);
            }
        }
    }

    std::vector<std::vector<std::size_t>> instancedBatchesByPlacement;
    if (collectOpaqueBatchInstances) {
        instancedBatchesByPlacement.resize(preparedView.placements.size());
    }
    for (const OpaqueBatchGroup& group : opaqueBatchGroups) {
        if (group.instances.size() < 2) {
            continue;
        }
        const auto batches = group.key.asset->batches();
        if (frameRenderer.drawSceneryBatchInstances(batches[group.batchIndex], fallbackTexture,
                                                    group.instances, group.draw, viewId,
                                                    geometryHistoryValid, lighting)) {
            for (const std::size_t placementIndex : group.placementIndices) {
                instancedBatchesByPlacement[placementIndex].push_back(group.batchIndex);
            }
        }
    }

    const auto drawPlacement = [&](std::size_t index,
                                   std::span<const std::size_t> instancedBatchIndices) {
        const DiligentMapSceneryPlacement& placement = preparedView.placements[index];
        const DiligentMapSceneryPreparedPlacement& prepared =
            preparedView.preparedPlacements[index];
        if (prepared.status == DiligentMapSceneryPlacementDrawResult::Status::AssetPending) {
            if (collectResults) {
                results.push_back({placement.motionObjectId,
                                   DiligentMapSceneryPlacementDrawResult::Status::AssetPending,
                                   std::nullopt});
            }
            return;
        }
        if (prepared.status == DiligentMapSceneryPlacementDrawResult::Status::Culled) {
            if (!collectResults) {
                return;
            }
            openbus::rendering::DiligentSceneryDrawResult drawResult;
            drawResult.culled = true;
            results.push_back({placement.motionObjectId,
                               DiligentMapSceneryPlacementDrawResult::Status::Culled,
                               std::move(drawResult)});
            return;
        }
        if (passMask == 0U || (prepared.eligiblePassMask & passMask) == 0U) {
            if (collectResults) {
                results.push_back({placement.motionObjectId,
                                   DiligentMapSceneryPlacementDrawResult::Status::Submitted,
                                   openbus::rendering::DiligentSceneryDrawResult{}});
            }
            return;
        }
        if (prepared.status ==
            DiligentMapSceneryPlacementDrawResult::Status::RuntimeTexturePending) {
            if (collectResults) {
                results.push_back(
                    {placement.motionObjectId,
                     DiligentMapSceneryPlacementDrawResult::Status::RuntimeTexturePending,
                     std::nullopt});
            }
            return;
        }
        if (prepared.asset == nullptr) {
            throw std::logic_error("Ready Diligent map scenery placement has no asset");
        }
        if (collectOpaqueBatchInstances &&
            isDiligentMapSceneryOpaquePlacementFullyInstanced(
                !prepared.asset->trees().empty(), opaqueBatchCounts[index],
                instancedBatchesByPlacement[index].size())) {
            return;
        }

        openbus::rendering::TraceScope placementDrawTrace(
            "render", "drawDiligentMapSceneryPlacements.submitPlacement");
        openbus::rendering::TraceScope rendererDrawTrace(
            "render", "drawDiligentMapSceneryPlacementWithResources.rendererDraw");
        const auto drawResult = frameRenderer.drawSceneryAsset(
            *prepared.asset, pass, fallbackTexture, prepared.modelViewProjection,
            prepared.modelView, prepared.drawStates.batches, prepared.drawStates.trees,
            {placement.motionObjectId, viewId}, geometryHistoryValid, lighting, placement.variables,
            instancedBatchIndices);
        rendererDrawTrace.finish();
        placementDrawTrace.finish();
        if (collectResults) {
            results.push_back({placement.motionObjectId,
                               DiligentMapSceneryPlacementDrawResult::Status::Submitted,
                               drawResult});
        }
    };

    if (!collectResults) {
        const std::size_t passIndex = diligentMapSceneryPassIndex(pass);
        if (passIndex >= preparedView.eligiblePlacementIndices.size()) {
            return results;
        }
        for (const std::size_t index : preparedView.eligiblePlacementIndices[passIndex]) {
            const std::span<const std::size_t> instancedBatchIndices =
                collectOpaqueBatchInstances
                    ? std::span<const std::size_t>{instancedBatchesByPlacement[index]}
                    : std::span<const std::size_t>{};
            drawPlacement(index, instancedBatchIndices);
        }
    } else if (pass == openbus::rendering::DiligentSceneryPass::Transparent) {
        openbus::rendering::TraceScope orderTrace(
            "render", "drawDiligentMapSceneryPlacements.orderPlacements");
        const std::vector<std::size_t> order =
            orderDiligentMapSceneryPlacements(preparedView.placements, preparedView.view, pass);
        orderTrace.finish();
        for (const std::size_t index : order) {
            drawPlacement(index, {});
        }
    } else {
        for (std::size_t index = 0; index < preparedView.placements.size(); ++index) {
            drawPlacement(index, {});
        }
    }
    return results;
}

inline openbus::rendering::DiligentSceneryDrawResult drawDiligentMapSceneryPlacementWithResources(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    const DiligentMapSceneryPlacement& placement,
    const openbus::rendering::DiligentSceneryAsset& asset,
    openbus::rendering::DiligentSceneryPass pass, Diligent::ITextureView& fallbackTexture,
    std::span<Diligent::ITextureView* const> seasonalBatchTextures = {},
    std::span<Diligent::ITextureView* const> dynamicBatchTextures = {},
    std::span<Diligent::ITextureView* const> textBatchTextures = {},
    std::span<Diligent::ITextureView* const> seasonalTreeTextures = {}, std::uint64_t viewId = 0,
    float visibilityFade = 1.0F, std::optional<double> weatherBrightness = std::nullopt,
    bool reverseWinding = false, bool geometryHistoryValid = true,
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    std::optional<int> dayOfWeek = std::nullopt, bool schoolHoliday = false) {
    openbus::rendering::TraceScope drawStatesTrace(
        "render", "drawDiligentMapSceneryPlacementWithResources.prepareDrawStates");
    DiligentMapSceneryDrawStates states = makeDiligentMapSceneryDrawStates(
        frameRenderer, placement, asset, seasonalBatchTextures, dynamicBatchTextures,
        textBatchTextures, seasonalTreeTextures, visibilityFade, weatherBrightness, reverseWinding,
        selectDiligentMapSceneryLod(
            asset, openbus::rendering::multiplyMatrix4(frameRenderer.frameData().currentView,
                                                       placement.worldTransform)),
        {}, {}, dayOfWeek, schoolHoliday);
    drawStatesTrace.finish();
    openbus::rendering::TraceScope submissionTrace(
        "render", "drawDiligentMapSceneryPlacementWithResources.rendererDraw");
    const auto result = frameRenderer.drawSceneryPlacement(
        asset, placement.worldTransform, placement.boundingRadius, pass, fallbackTexture,
        states.batches, states.trees, placement.motionObjectId, viewId, geometryHistoryValid,
        lighting, placement.variables);
    submissionTrace.finish();
    return result;
}

inline openbus::rendering::DiligentSceneryDrawResult
drawDiligentMapSceneryPlacementInViewWithResources(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    const DiligentMapSceneryPlacement& placement,
    const openbus::rendering::DiligentSceneryAsset& asset,
    openbus::rendering::DiligentSceneryPass pass,
    openbus::rendering::DiligentTexturedMeshRenderer& meshes, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const openbus::rendering::Matrix4& modelViewProjection,
    const openbus::rendering::Matrix4& modelView,
    const openbus::rendering::ViewFrustum& viewFrustum,
    std::span<Diligent::ITextureView* const> seasonalBatchTextures = {},
    std::span<Diligent::ITextureView* const> dynamicBatchTextures = {},
    std::span<Diligent::ITextureView* const> textBatchTextures = {},
    std::span<Diligent::ITextureView* const> seasonalTreeTextures = {}, float visibilityFade = 1.0F,
    std::optional<double> weatherBrightness = std::nullopt, bool reverseWinding = false,
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    std::optional<int> dayOfWeek = std::nullopt, bool schoolHoliday = false) {
    const DiligentMapSceneryDrawStates states = makeDiligentMapSceneryDrawStates(
        frameRenderer, placement, asset, seasonalBatchTextures, dynamicBatchTextures,
        textBatchTextures, seasonalTreeTextures, visibilityFade, weatherBrightness, reverseWinding,
        selectDiligentMapSceneryLod(asset, modelView), {}, {}, dayOfWeek, schoolHoliday);
    return drawDiligentMapSceneryInView(asset, pass, meshes, context, fallbackTexture,
                                        modelViewProjection, modelView, viewFrustum, states.batches,
                                        states.trees, lighting, placement.variables);
}

inline std::optional<openbus::rendering::DiligentSceneryDrawResult>
drawCachedDiligentMapSceneryPlacement(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    const DiligentMapSceneryPlacement& placement, openbus::rendering::DiligentSceneryPass pass,
    Diligent::ITextureView& fallbackTexture,
    std::span<Diligent::ITextureView* const> seasonalBatchTextures = {},
    std::span<Diligent::ITextureView* const> dynamicBatchTextures = {},
    std::span<Diligent::ITextureView* const> textBatchTextures = {},
    std::span<Diligent::ITextureView* const> seasonalTreeTextures = {}, std::uint64_t viewId = 0,
    float visibilityFade = 1.0F, std::optional<double> weatherBrightness = std::nullopt,
    bool reverseWinding = false, bool geometryHistoryValid = true,
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    std::optional<int> dayOfWeek = std::nullopt, bool schoolHoliday = false) {
    const auto* asset =
        frameRenderer.sceneryAsset(placement.configPathValue(), placement.assetRootValue());
    if (asset == nullptr) {
        return std::nullopt;
    }
    return drawDiligentMapSceneryPlacementWithResources(
        frameRenderer, placement, *asset, pass, fallbackTexture, seasonalBatchTextures,
        dynamicBatchTextures, textBatchTextures, seasonalTreeTextures, viewId, visibilityFade,
        weatherBrightness, reverseWinding, geometryHistoryValid, lighting, dayOfWeek,
        schoolHoliday);
}

inline std::vector<DiligentMapSceneryPlacementDrawResult> drawDiligentMapSceneryPlacements(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    std::span<const DiligentMapSceneryPlacement> placements,
    openbus::rendering::DiligentSceneryPass pass, Diligent::ITextureView& fallbackTexture,
    const openbus::rendering::Matrix4& view,
    std::span<const DiligentMapSceneryRuntimeState> runtimeStates = {}, std::uint64_t viewId = 0,
    bool geometryHistoryValid = true,
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    std::optional<double> weatherBrightness = std::nullopt,
    double minimumObjectViewportFraction = 0.0,
    std::span<const openbus::rendering::DiligentSceneryAsset* const> resolvedAssets = {},
    std::optional<int> dayOfWeek = std::nullopt, bool schoolHoliday = false) {
    const std::array<openbus::rendering::DiligentSceneryPass, 1> passes = {pass};
    const DiligentMapSceneryPreparedView preparedView = prepareDiligentMapSceneryPlacements(
        frameRenderer, placements, passes, view, runtimeStates, weatherBrightness,
        minimumObjectViewportFraction, resolvedAssets, nullptr, dayOfWeek, schoolHoliday);
    return drawDiligentMapSceneryPreparedPlacements(
        frameRenderer, preparedView, pass, fallbackTexture, viewId, geometryHistoryValid, lighting);
}

inline bool
isDiligentMapSceneryPlacementVisibleInView(const DiligentMapSceneryPlacement& placement,
                                           const openbus::rendering::Matrix4& view,
                                           const openbus::rendering::ViewFrustum& viewFrustum) {
    const auto isFiniteMatrix = [](const openbus::rendering::Matrix4& matrix) {
        return std::all_of(matrix.begin(), matrix.end(),
                           [](double value) { return std::isfinite(value); });
    };
    if (!isFiniteMatrix(placement.worldTransform) || !isFiniteMatrix(view) ||
        !std::isfinite(placement.boundingRadius) || placement.boundingRadius < 0.0) {
        throw std::invalid_argument(
            "Diligent secondary-view scenery bounds or matrices are invalid");
    }

    const openbus::rendering::Matrix4 modelView =
        openbus::rendering::multiplyMatrix4(view, placement.worldTransform);
    const std::array<double, 4> center =
        openbus::rendering::transformPoint(modelView, {0.0, 0.0, 0.0, 1.0});
    const double transformScale =
        openbus::rendering::maximumLinearTransformScale(placement.worldTransform);
    const double viewRadius = placement.boundingRadius * transformScale;
    if (!std::isfinite(transformScale) || !std::isfinite(viewRadius) ||
        !std::all_of(center.begin(), center.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent secondary-view scenery bounds exceed numeric range");
    }
    return !openbus::rendering::sphereOutsideFrustum(viewFrustum, center, viewRadius);
}

inline std::vector<DiligentMapSceneryPlacementDrawResult> drawDiligentMapSceneryPlacementsInView(
    openbus::rendering::DiligentFrameRenderer& frameRenderer,
    std::span<const DiligentMapSceneryPlacement> placements,
    openbus::rendering::DiligentSceneryPass pass,
    openbus::rendering::DiligentTexturedMeshRenderer& meshes, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const openbus::rendering::Matrix4& view,
    const openbus::rendering::Matrix4& projection,
    std::span<const DiligentMapSceneryRuntimeState> runtimeStates = {},
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    double minimumObjectViewportFraction = 0.0,
    std::span<const openbus::rendering::DiligentSceneryAsset* const> resolvedAssets = {}) {
    if (!runtimeStates.empty() && runtimeStates.size() != placements.size()) {
        throw std::invalid_argument(
            "Diligent secondary-view scenery runtime states do not match the placement count");
    }
    if (!resolvedAssets.empty() && resolvedAssets.size() != placements.size()) {
        throw std::invalid_argument(
            "Diligent secondary-view scenery assets do not match the placement count");
    }
    const std::vector<std::size_t> order =
        orderDiligentMapSceneryPlacements(placements, view, pass);
    openbus::rendering::ViewFrustum viewFrustum;
    if (!placements.empty()) {
        viewFrustum = openbus::rendering::buildReversedZViewFrustum(projection);
    }
    std::vector<DiligentMapSceneryPlacementDrawResult> results;
    results.reserve(order.size());
    std::vector<Diligent::ITextureView*> dynamicBatchTextures;
    std::vector<Diligent::ITextureView*> textBatchTextures;
    for (const std::size_t index : order) {
        const DiligentMapSceneryPlacement& placement = placements[index];
        if (placement.motionObjectId == 0) {
            throw std::invalid_argument(
                "Diligent map scenery placement requires a stable object identifier");
        }
        const DiligentMapSceneryRuntimeState runtime =
            runtimeStates.empty() ? DiligentMapSceneryRuntimeState{} : runtimeStates[index];
        if (!isDiligentMapSceneryPlacementVisibleInView(placement, view, viewFrustum)) {
            openbus::rendering::DiligentSceneryDrawResult drawResult;
            drawResult.culled = true;
            results.push_back({placement.motionObjectId,
                               DiligentMapSceneryPlacementDrawResult::Status::Culled,
                               std::move(drawResult)});
            continue;
        }
        const float visibilityFade = runtime.visibilityFade * diligentMapSceneryVisibilityFade(
                                                                  placement, view, projection,
                                                                  minimumObjectViewportFraction);
        if (!std::isfinite(visibilityFade) || visibilityFade < 0.0F || visibilityFade > 1.0F) {
            throw std::invalid_argument(
                "Diligent map scenery visibility fade must be finite and in [0, 1]");
        }
        if (visibilityFade == 0.0F) {
            openbus::rendering::DiligentSceneryDrawResult drawResult;
            drawResult.culled = true;
            results.push_back({placement.motionObjectId,
                               DiligentMapSceneryPlacementDrawResult::Status::Culled,
                               std::move(drawResult)});
            continue;
        }

        const openbus::rendering::DiligentSceneryAsset* asset = nullptr;
        if (resolvedAssets.empty()) {
            asset =
                frameRenderer.sceneryAsset(placement.configPathValue(), placement.assetRootValue());
        } else {
            asset = resolvedAssets[index];
        }
        if (asset == nullptr) {
            results.push_back({placement.motionObjectId,
                               DiligentMapSceneryPlacementDrawResult::Status::AssetPending,
                               std::nullopt});
            continue;
        }
        if (!asset->mayRenderPass(pass, visibilityFade)) {
            results.push_back({placement.motionObjectId,
                               DiligentMapSceneryPlacementDrawResult::Status::Submitted,
                               openbus::rendering::DiligentSceneryDrawResult{}});
            continue;
        }

        if (runtimeStates.empty() &&
            !frameRenderer.synchronizeMapSceneryRuntimeTextures(
                placement.motionObjectId, *asset, placement.scriptRuntime, placement.variables,
                placement.assetRootValue(), dynamicBatchTextures, textBatchTextures)) {
            results.push_back({placement.motionObjectId,
                               DiligentMapSceneryPlacementDrawResult::Status::RuntimeTexturePending,
                               std::nullopt});
            continue;
        }

        const openbus::rendering::Matrix4 modelView =
            openbus::rendering::multiplyMatrix4(view, placement.worldTransform);
        const openbus::rendering::Matrix4 modelViewProjection =
            openbus::rendering::multiplyMatrix4(projection, modelView);
        const auto drawResult =
            runtimeStates.empty()
                ? drawDiligentMapSceneryPlacementInViewWithResources(
                      frameRenderer, placement, *asset, pass, meshes, context, fallbackTexture,
                      modelViewProjection, modelView, viewFrustum, runtime.seasonalBatchTextures,
                      dynamicBatchTextures, textBatchTextures, runtime.seasonalTreeTextures,
                      visibilityFade, runtime.weatherBrightness, runtime.reverseWinding, lighting)
                : drawDiligentMapSceneryPlacementInViewWithResources(
                      frameRenderer, placement, *asset, pass, meshes, context, fallbackTexture,
                      modelViewProjection, modelView, viewFrustum, runtime.seasonalBatchTextures,
                      runtime.dynamicBatchTextures, runtime.textBatchTextures,
                      runtime.seasonalTreeTextures, visibilityFade, runtime.weatherBrightness,
                      runtime.reverseWinding, lighting);
        results.push_back({placement.motionObjectId,
                           DiligentMapSceneryPlacementDrawResult::Status::Submitted, drawResult});
    }
    return results;
}

// Call during scene submission with the view and camera position for that view.
template <typename MapSource>
void uploadDiligentMapLights(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                             const MapSource& mapSource, const openbus::rendering::Matrix4& view,
                             const std::array<double, 3>& cameraWorldPosition, double strength,
                             std::size_t maximumLights) {
    const auto activeLights = mapSource.activeSceneryLights();
    frameRenderer.setMapLights(activeLights, view, cameraWorldPosition, strength, maximumLights);
}

// Mirrors the production map-light policy: light output fades with environment brightness and
// clears stale lights when the weather system has no brightness value.
template <typename MapSource>
void uploadDiligentMapLightsForEnvironment(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                                           const MapSource& mapSource,
                                           const openbus::rendering::Matrix4& view,
                                           const std::array<double, 3>& cameraWorldPosition,
                                           std::optional<double> environmentBrightness,
                                           std::size_t maximumLights) {
    uploadDiligentMapLights(
        frameRenderer, mapSource, view, cameraWorldPosition,
        openbus::rendering::mapLightStrengthForEnvironmentBrightness(environmentBrightness),
        maximumLights);
}

// Configure the caller-owned renderer for an auxiliary view without changing main-view lights.
template <typename MapSource>
std::size_t uploadDiligentMapLightsInView(openbus::rendering::DiligentTexturedMeshRenderer& meshes,
                                          Diligent::IDeviceContext& context,
                                          const MapSource& mapSource,
                                          const openbus::rendering::Matrix4& view,
                                          const std::array<double, 3>& cameraWorldPosition,
                                          double strength, std::size_t maximumLights) {
    const auto activeLights = mapSource.activeSceneryLights();
    const auto viewLights = openbus::rendering::buildDiligentMapPointLights(
        activeLights, view, cameraWorldPosition, strength, maximumLights);
    meshes.setPointLights(context, viewLights);
    return viewLights.size();
}

template <typename MapSource>
std::size_t uploadDiligentMapLightsInViewForEnvironment(
    openbus::rendering::DiligentTexturedMeshRenderer& meshes, Diligent::IDeviceContext& context,
    const MapSource& mapSource, const openbus::rendering::Matrix4& view,
    const std::array<double, 3>& cameraWorldPosition, std::optional<double> environmentBrightness,
    std::size_t maximumLights) {
    return uploadDiligentMapLightsInView(
        meshes, context, mapSource, view, cameraWorldPosition,
        openbus::rendering::mapLightStrengthForEnvironmentBrightness(environmentBrightness),
        maximumLights);
}

} // namespace openbus::app
