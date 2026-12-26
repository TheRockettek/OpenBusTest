#pragma once

#include "app/render/DiligentFrameRenderer.h"
#include "core/AssetPath.h"
#include "core/Environment.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"
#include "map/geometry/MapSceneryPlacement.h"
#include "render/camera/CameraMath.h"
#include "render/math/MatrixMath.h"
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

} // namespace openbus::app
