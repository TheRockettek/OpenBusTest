#pragma once

#include "app/BenchmarkGpuPass.h"
#include "app/window/DiligentGraphicsPreferences.h"
#include "core/PerfTrace.h"
#include "core/Variables.h"
#include "core/WeatherState.h"
#include "render/diligent/DiligentColorPresent.h"
#include "render/diligent/DiligentHumanAsset.h"
#include "render/diligent/DiligentHiZOcclusionGpu.h"
#include "render/diligent/DiligentMapLighting.h"
#include "render/diligent/DiligentMultisampling.h"
#include "render/diligent/DiligentReflectionTarget.h"
#include "render/diligent/DiligentSceneLighting.h"
#include "render/diligent/DiligentSceneFrame.h"
#include "render/diligent/DiligentShadowMapArray.h"
#include "render/diligent/DiligentVehicleAsset.h"
#include "render/diligent/DiligentVulkanFrame.h"
#include "render/PrimitiveVertex.h"
#include "render/RendererFramePresenter.h"
#include "render/VehicleSpotlightData.h"

#include <Graphics/GraphicsEngine/interface/SwapChain.h>
#include <Graphics/GraphicsEngineVulkan/interface/EngineFactoryVk.h>
#include <imgui.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

struct GLFWwindow;
class Variables;
struct Vehicle;

namespace openbus::map {
struct MapDefinition;
class MapRoadConnectionIndex;
} // namespace openbus::map

namespace openbus::app::vehicle {
struct DiligentVehicleMaterialOverrideSet;
}

namespace openbus::app {
struct DiligentCameraView;
}

namespace Diligent {
struct IDeviceContext;
struct IBuffer;
struct IRenderDevice;
struct ITextureView;
} // namespace Diligent

class ScriptRuntime;

namespace openbus::rendering {

class DiligentSceneryAsset;
class DiligentSceneryAssetCache;
class DiligentTexturedMeshRenderer;
struct DiligentSceneryDrawResult;
struct DiligentSceneryBatchInstance {
    Matrix4 modelViewProjection = {};
    Matrix4 modelView = {};
    std::uint64_t motionObjectId = 0;
};
class DiligentHumanPoseHistory;
class DiligentTexture2D;
class DiligentMapTileSet;
struct DiligentMapWeather;
struct DiligentSceneryBatch;
struct DiligentSceneryOpaqueDraw;
struct DiligentSceneryTreeBatch;
enum class DiligentMapRoadPass : std::uint8_t;
enum class DiligentSceneryPass : std::uint8_t;

// Snapshot of the temporal upscaler configuration for settings UI and diagnostics.
struct DiligentTemporalUpscalerStatus {
    TemporalUpscalerProvider requested = TemporalUpscalerProvider::Off;
    TemporalUpscalerProvider effective = TemporalUpscalerProvider::Off;
    TemporalUpscalerQuality quality = TemporalUpscalerQuality::Quality;
    // Why the effective provider differs from the requested one; empty when it does not.
    std::string fallbackReason;
    bool frameGenerationRequested = false;
    bool frameGenerationActive = false;
    std::string frameGenerationReason;
    Diligent::Uint32 renderWidth = 0;
    Diligent::Uint32 renderHeight = 0;
    Diligent::Uint32 outputWidth = 0;
    Diligent::Uint32 outputHeight = 0;
};

class DiligentFrameRenderer final : public RendererFramePresenter {
  public:
    using ReflectionDrawCallback =
        std::function<void(DiligentReflectionTarget&, DiligentTexturedMeshRenderer&)>;

    DiligentFrameRenderer(GLFWwindow& window, const Diligent::NativeWindow& nativeWindow,
                          const Diligent::SwapChainDesc& swapChainDesc,
                          bool includeLinearDepth = true, DiligentMultisampling multisampling = {},
                          bool generateTextureMipmaps = false);
    DiligentFrameRenderer(GLFWwindow& window, const Diligent::NativeWindow& nativeWindow,
                          const Diligent::SwapChainDesc& swapChainDesc,
                          const openbus::app::DiligentGraphicsOptions& graphicsOptions,
                          bool includeLinearDepth = true);
    ~DiligentFrameRenderer();
    DiligentFrameRenderer(const DiligentFrameRenderer&) = delete;
    DiligentFrameRenderer& operator=(const DiligentFrameRenderer&) = delete;

    [[nodiscard]] Diligent::IRenderDevice& device() const noexcept;
    [[nodiscard]] Diligent::IDeviceContext& immediateContext() const noexcept;
    [[nodiscard]] bool supportsGpuFrameTiming() const noexcept;
    void beginGpuFrameTiming();
    void endGpuFrameTiming();
    [[nodiscard]] double consumeGpuFrameTimeMilliseconds();
    void setAsyncGpuPassTimingEnabled(bool enabled);
    [[nodiscard]] bool tryBeginAsyncGpuPassTiming(std::size_t tag);
    void endAsyncGpuPassTiming();
    bool cancelAsyncGpuPassTiming() noexcept;
    [[nodiscard]] openbus::app::BenchmarkGpuPassTimingCounts
    asyncGpuPassTimingCounts(openbus::app::BenchmarkGpuPass pass) const;
    // With endBeforePresent, endFrame closes the query before presenting; otherwise the caller
    // must close it. Collection never waits for GPU completion.
    [[nodiscard]] bool tryBeginAsyncGpuFrameTiming(std::size_t tag, bool endBeforePresent = false);
    void endAsyncGpuFrameTiming();
    // Close an unfinished query without reporting its sample; return whether one was active.
    bool cancelAsyncGpuFrameTiming() noexcept;
    [[nodiscard]] bool finishAsyncGpuFrameTiming() noexcept;
    [[nodiscard]] std::vector<std::pair<std::size_t, double>> collectAsyncGpuFrameTimings();
    [[nodiscard]] std::size_t pendingAsyncGpuFrameTimings() const noexcept;
    [[nodiscard]] Diligent::ITextureView& fallbackTexture() const;
    [[nodiscard]] Diligent::Uint32 maximumAnisotropy() const noexcept;
    // Reconfiguration is outside scene submission; a changed configuration invalidates prior
    // pointers and views returned by this host.
    DiligentShadowMapArray& configureSpotlightShadowMaps(Diligent::Uint32 resolution,
                                                         Diligent::Uint32 capacity);
    DiligentShadowMapArray& configureDirectionalShadowMaps(Diligent::Uint32 resolution);
    void publishDirectionalShadowMaps();
    [[nodiscard]] bool directionalShadowsEnabled() const noexcept;
    [[nodiscard]] DiligentShadowMapArray* spotlightShadowMaps() noexcept;
    [[nodiscard]] const DiligentShadowMapArray* spotlightShadowMaps() const noexcept;
    [[nodiscard]] DiligentShadowMapArray* directionalShadowMaps() noexcept;
    [[nodiscard]] const DiligentShadowMapArray* directionalShadowMaps() const noexcept;
    // Configure reflection targets outside scene submission. Replacing the set waits for
    // immediate-context work; the previous image and scheduling limits are preserved until a
    // resized target can be rendered.
    void configureReflectionTargets(std::span<const Diligent::Uint32> sizes,
                                    std::uint64_t frameInterval = 1, double maximumFrameRate = 0.0,
                                    bool stagger = false);
    [[nodiscard]] const DiligentReflectionTarget& reflectionTarget(std::size_t index) const;
    [[nodiscard]] std::size_t reflectionTargetCount() const noexcept;
    [[nodiscard]] ImTextureID reflectionDebugTextureId(std::size_t index);
    // Returns false when not needed or throttled. Successful draws restore the active scene
    // attachments and viewport. The callback supplies the reflection camera and scene geometry.
    // Prioritizing a newly visible target bypasses staggering, but not interval or FPS limits.
    bool renderReflectionTarget(std::size_t index, std::uint64_t frameId, bool needed,
                                const ReflectionDrawCallback& draw,
                                const std::array<float, 4>& clearColor = {0, 0, 0, 1},
                                bool forceRefresh = false, bool prioritizeRefresh = false);
    [[nodiscard]] DiligentTexturedMeshRenderer& meshes();
    void drawPrimitives(std::span<const PrimitiveVertex> vertices,
                        const Matrix4& modelViewProjection, const Matrix4& modelView);
    std::size_t drawOpaqueSpotlightShadowLayer(Diligent::Uint32 lightIndex,
                                               std::span<const DiligentShadowCaster> casters);
    std::size_t drawOpaqueDirectionalShadowLayer(Diligent::Uint32 cascadeIndex,
                                                 std::span<const DiligentShadowCaster> casters,
                                                 bool clearLayer = true);
    bool drawWeatherClouds(std::optional<WeatherCloudType> type,
                           std::optional<double> baseAboveGroundMeters,
                           std::optional<double> windDirectionDegrees,
                           std::optional<double> windSpeedMetersPerSecond,
                           std::optional<double> brightness, double groundHeightMeters,
                           double simulationSeconds);
    bool drawWeatherCloudsInReflection(
        const Matrix4& view, const Matrix4& projection, const DiligentSceneEnvironment& environment,
        std::optional<WeatherCloudType> type, std::optional<double> baseAboveGroundMeters,
        std::optional<double> windDirectionDegrees, std::optional<double> windSpeedMetersPerSecond,
        std::optional<double> brightness, double groundHeightMeters, double simulationSeconds);
    bool drawWeatherPrecipitation(int type, double rate, double simulationSeconds,
                                  std::optional<double> windDirectionDegrees,
                                  std::optional<double> windSpeedMetersPerSecond,
                                  std::optional<double> brightness);
    [[nodiscard]] DiligentHumanPoseHistory& humanPoseHistory();
    void setMapLights(std::span<const MapPointLight> activeLights, const Matrix4& view,
                      const std::array<double, 3>& cameraWorldPosition, double strength,
                      std::size_t maximumLights);
    void setSpotLights(std::span<const DiligentSpotLight> activeLights);
    // Applies caller-scheduled shadow cameras/layers, then validates and uploads the lights.
    void setSpotLightsWithShadows(std::span<const DiligentSpotLight> activeLights,
                                  std::span<const DiligentSpotlightShadowBinding> shadowBindings,
                                  const Matrix4& cameraView, float minimumNdcZ);
    void setVehicleSpotLights(std::span<const VehicleSpotlight> viewSpaceLights,
                              std::size_t maximumLights);
    // Upload already-selected view-space vehicle spotlights with their aligned scheduled shadow
    // cameras/layers. Shadow bindings must match the selected count after maximumLights is applied.
    void
    setVehicleSpotLightsWithShadows(std::span<const VehicleSpotlight> viewSpaceLights,
                                    std::span<const DiligentSpotlightShadowBinding> shadowBindings,
                                    const Matrix4& cameraView, std::size_t maximumLights,
                                    float minimumNdcZ);
    bool requestSceneryAsset(const std::filesystem::path& configPath,
                             const std::filesystem::path& omsiRoot);
    bool requestSeasonalSceneryTexture(const std::filesystem::path& texturePath);
    [[nodiscard]] const DiligentSceneryAsset*
    sceneryAsset(const std::filesystem::path& configPath,
                 const std::filesystem::path& omsiRoot) const;
    [[nodiscard]] const DiligentTexture2D*
    seasonalSceneryTexture(const std::filesystem::path& texturePath) const;
    [[nodiscard]] const std::filesystem::path& resolveMapSceneryFreeTexturePath(
        std::uint64_t motionObjectId, std::size_t batchIndex,
        const std::filesystem::path& textureObjectRoot,
        const std::filesystem::path& textureModelRoot, const std::filesystem::path& omsiRoot,
        std::string_view textureName, std::string_view* retentionKey = nullptr);
    [[nodiscard]] bool
    mapSceneryFreeTextureSelectionsCurrent(std::uint64_t motionObjectId, const Variables& variables,
                                           const std::filesystem::path& configPath) const;
    void markMapSceneryFreeTextureSelectionsCurrent(std::uint64_t motionObjectId,
                                                    const Variables& variables,
                                                    const std::filesystem::path& configPath);
    [[nodiscard]] const std::filesystem::path&
    cachedMapSceneryFreeTexturePath(std::uint64_t motionObjectId, std::size_t batchIndex,
                                    std::string_view* retentionKey = nullptr) const noexcept;
    bool synchronizeMapSceneryRuntimeTextures(
        std::uint64_t motionObjectId, const DiligentSceneryAsset& asset, ScriptRuntime* scripts,
        const Variables* variables, const std::filesystem::path& omsiRoot,
        std::vector<Diligent::ITextureView*>& dynamicBatchTextures,
        std::vector<Diligent::ITextureView*>& textBatchTextures,
        std::span<const std::uint8_t> visibleBatchMask = {});
    std::size_t retainMapSceneryRuntimeTextures(std::span<const std::uint64_t> motionObjectIds);
    std::size_t publishReadySceneryAssets();
    [[nodiscard]] std::size_t remainingSceneryResourceCount() const noexcept;
    [[nodiscard]] std::size_t residentSceneryTextureBytes() const noexcept;
    [[nodiscard]] std::uint64_t sceneryTextureQualityRevision() const noexcept;
    [[nodiscard]] bool hasIncompleteSceneryResources() const noexcept;
    [[nodiscard]] bool hasRetryableSceneryResources() const noexcept;
    // Evicts scenery assets/textures not needed by the next streamed scene window.
    // Call outside scene submission and do not retain returned asset pointers across this call.
    std::size_t retainSceneryAssets(
        std::span<const std::pair<std::filesystem::path, std::filesystem::path>> assets,
        std::span<const std::filesystem::path> seasonalTextures);
    // Loads root envir.cfg sky stages, with the first map-local sky image as fallback.
    void configureMapSkyTexture(const openbus::map::MapDefinition& map,
                                const std::filesystem::path& omsiRoot);
    std::size_t requestMapTileWindow(
        const openbus::map::MapDefinition& map, double worldX, double worldY, int radius,
        const std::filesystem::path& omsiRoot, std::size_t baseGroundTextureIndex,
        std::shared_ptr<const openbus::map::MapRoadConnectionIndex> roadConnections = {});
    template <typename MapSource>
    std::size_t requestMapTileWindow(const MapSource& source, double worldX, double worldY,
                                     int radius) {
        auto roadConnections = source.roadConnectionIndex();
        if (!roadConnections) {
            return 0;
        }
        return requestMapTileWindow(source.mapDefinition(), worldX, worldY, radius,
                                    source.omsiRoot(), source.baseGroundTextureIndex(),
                                    std::move(roadConnections));
    }
    std::size_t publishReadyMapTiles();
    std::size_t removeInactiveMapTiles();
    [[nodiscard]] const DiligentMapTileSet& mapTiles() const;
    std::size_t drawMapTerrain(Diligent::ITextureView& fallbackTexture,
                               const Matrix4& viewProjection,
                               const DiligentMaterialState* materialOverride = nullptr,
                               const DiligentLightingParameters& lighting = {},
                               const DiligentMotionParameters* motion = nullptr,
                               const DiligentMapWeather* weather = nullptr);
    // Managed MotionHistory generates tile-local motion; raw frame submissions may pass motion.
    std::size_t drawMapWater(Diligent::ITextureView& fallbackTexture, const Matrix4& viewProjection,
                             const DiligentMaterialState* materialOverride = nullptr,
                             const DiligentLightingParameters& lighting = {},
                             const DiligentMotionParameters* motion = nullptr);
    std::size_t drawMapRoads(DiligentMapRoadPass pass, Diligent::ITextureView& fallbackTexture,
                             const Matrix4& viewProjection,
                             const DiligentMaterialState* materialOverride = nullptr,
                             const DiligentLightingParameters& lighting = {},
                             const DiligentMotionParameters* motion = nullptr,
                             const DiligentMapWeather* weather = nullptr);
    bool drawSceneryBatch(const DiligentSceneryBatch& batch, DiligentSceneryPass pass,
                          Diligent::ITextureView& fallbackTexture,
                          const Matrix4& modelViewProjection, const DiligentSceneryOpaqueDraw& draw,
                          const DiligentLightingParameters& lighting = {},
                          const DiligentMotionParameters* motion = nullptr);
    bool drawSceneryBatchInstances(const DiligentSceneryBatch& batch,
                                   Diligent::ITextureView& fallbackTexture,
                                   std::span<const DiligentSceneryBatchInstance> instances,
                                   const DiligentSceneryOpaqueDraw& draw, std::uint64_t viewId,
                                   bool geometryHistoryValid = true,
                                   const DiligentLightingParameters& lighting = {});
    // Call after opaque scene geometry is submitted. Returns null when the active
    // depth target cannot be sampled conservatively, such as with MSAA.
    [[nodiscard]] Diligent::IBuffer*
    buildSceneryOcclusionArguments(std::span<const DiligentHiZCandidateDraws> candidates,
                                   std::span<const DiligentHiZDraw> draws);
    bool drawSceneryTreeBatch(const DiligentSceneryTreeBatch& batch,
                              Diligent::ITextureView& fallbackTexture,
                              const Matrix4& modelViewProjection,
                              const DiligentSceneryOpaqueDraw& draw,
                              const DiligentLightingParameters& lighting = {},
                              const DiligentMotionParameters* motion = nullptr);
    DiligentSceneryDrawResult drawSceneryAsset(
        const DiligentSceneryAsset& asset, DiligentSceneryPass pass,
        Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
        const Matrix4& modelView, std::span<const DiligentSceneryOpaqueDraw> batchDraws,
        std::span<const DiligentSceneryOpaqueDraw> treeDraws, MotionObjectKey motionKey = {},
        bool geometryHistoryValid = true, const DiligentLightingParameters& lighting = {},
        const ::Variables* variables = nullptr,
        std::span<const std::size_t> instancedBatchIndices = {});
    DiligentSceneryDrawResult drawSceneryPlacement(
        const DiligentSceneryAsset& asset, const Matrix4& worldTransform, double boundingRadius,
        DiligentSceneryPass pass, Diligent::ITextureView& fallbackTexture,
        std::span<const DiligentSceneryOpaqueDraw> batchDraws,
        std::span<const DiligentSceneryOpaqueDraw> treeDraws, std::uint64_t motionObjectId,
        std::uint64_t viewId = 0, bool geometryHistoryValid = true,
        const DiligentLightingParameters& lighting = {}, const ::Variables* variables = nullptr);
    [[nodiscard]] bool isSceneryPlacementVisible(const Matrix4& worldTransform,
                                                 double boundingRadius) const;
    [[nodiscard]] bool isSphereVisibleInView(const Matrix4& modelView,
                                             const std::array<double, 3>& localCenter,
                                             double localRadius) const;
    [[nodiscard]] bool isSphereVisibleInView(const Matrix4& modelView,
                                             const std::array<double, 3>& localCenter,
                                             double localRadius, double transformScale) const;
    void drawVehicle(const DiligentVehicleAsset& asset, Diligent::ITextureView& fallbackTexture,
                     const Matrix4& modelViewProjection, const Matrix4& modelView,
                     const DiligentLightingParameters& lighting = {},
                     const DiligentMotionParameters* motion = nullptr,
                     std::span<const DiligentVehicleMaterialOverride> materialOverrides = {},
                     Diligent::ITextureView* normalMap = nullptr,
                     std::span<const DiligentVehicleGroupTransform> groupTransforms = {});
    [[nodiscard]] std::size_t
    drawVehiclePass(const DiligentVehicleAsset& asset, Diligent::ITextureView& fallbackTexture,
                    const Matrix4& modelViewProjection, const Matrix4& modelView,
                    DiligentVehicleRenderPass pass, const DiligentLightingParameters& lighting = {},
                    const DiligentMotionParameters* motion = nullptr,
                    std::span<const DiligentVehicleMaterialOverride> materialOverrides = {},
                    Diligent::ITextureView* normalMap = nullptr,
                    std::span<const DiligentVehicleGroupTransform> groupTransforms = {});
    // Prepare GPU assets outside an active scene. An empty source span reuses an existing cache
    // entry; otherwise it uploads a new asset or synchronizes changed auxiliary textures.
    void prepareVehicleAsset(std::uint64_t vehicleObjectId, std::uint64_t assetGeneration,
                             std::uint64_t auxiliaryTextureGeneration,
                             std::uint64_t materialSelectionGeneration,
                             std::span<const DiligentVehicleBatchSource> batches,
                             double textureScale = 1.0);
    [[nodiscard]] bool vehicleAssetCurrent(std::uint64_t vehicleObjectId,
                                           std::uint64_t assetGeneration) const noexcept;
    [[nodiscard]] bool
    vehicleAssetAuxiliaryTexturesCurrent(std::uint64_t vehicleObjectId,
                                         std::uint64_t auxiliaryTextureGeneration) const noexcept;
    [[nodiscard]] const DiligentVehicleAsset*
    vehicleAsset(std::uint64_t vehicleObjectId) const noexcept;
    // Evict assets not present in the next live vehicle set. Call outside scene submission.
    std::size_t retainVehicleAssets(std::span<const std::uint64_t> vehicleObjectIds);
    // Synchronize script/text textures and build current material-state overrides in an active
    // frame. The output owns the material states referenced by its override entries.
    bool buildVehicleMaterialOverrides(
        Vehicle& vehicle, const Matrix4& vehicleRootModelView,
        openbus::app::vehicle::DiligentVehicleMaterialOverrideSet& overrides);
    [[nodiscard]] DiligentVehicleGroupTransform makeVehicleGroupTransform(
        std::size_t animationGroupIndex, std::uint64_t vehicleObjectId,
        const Matrix4& currentModelView, bool geometryHistoryValid = true, bool visible = true,
        double maximumTranslationDeltaMeters = std::numeric_limits<double>::infinity());
    void drawHuman(const DiligentHumanSubmesh& submesh, Diligent::ITextureView& fallbackTexture,
                   const Matrix4& modelViewProjection, const HumanBonePalette& currentPose,
                   const HumanBonePalette* previousPose, bool seated,
                   const DiligentLightingParameters& lighting = {},
                   const DiligentMotionParameters* motion = nullptr);
    void drawHumanAsset(const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
                        const Matrix4& modelViewProjection, const Matrix4& modelView,
                        const HumanBonePalette& currentPose, const HumanBonePalette* previousPose,
                        bool seated, const DiligentLightingParameters& lighting = {},
                        const DiligentMotionParameters* motion = nullptr);
    [[nodiscard]] std::size_t
    drawHumanAssetPass(const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
                       const Matrix4& modelViewProjection, const Matrix4& modelView,
                       const HumanBonePalette& currentPose, const HumanBonePalette* previousPose,
                       bool seated, DiligentHumanRenderPass pass,
                       const DiligentLightingParameters& lighting = {},
                       const DiligentMotionParameters* motion = nullptr);
    // Human assets are shared by instances using the same model key and source generation.
    // Upload or rebuild them outside scene submission.
    void prepareHumanAsset(std::string_view modelKey, std::uint64_t sourceGeneration,
                           const HumanMeshGeometry& geometry,
                           const std::unordered_map<int, std::shared_ptr<const Image>>& textures,
                           const std::unordered_map<int, DiligentMaterialState>& materials = {});
    [[nodiscard]] bool humanAssetCurrent(std::string_view modelKey,
                                         std::uint64_t sourceGeneration) const;
    [[nodiscard]] const DiligentHumanAsset* humanAsset(std::string_view modelKey) const;
    std::size_t retainHumanAssets(std::span<const std::string> modelKeys);
    [[nodiscard]] DiligentHumanDrawResult drawHumanPlacement(
        const DiligentHumanAsset& asset, const Matrix4& worldTransform, double boundingRadius,
        Diligent::ITextureView& fallbackTexture, DiligentHumanPoseKey poseKey,
        MotionObjectKey motionKey, const HumanBonePalette& currentPose, bool seated,
        const DiligentLightingParameters& lighting = {}, bool geometryHistoryValid = true,
        bool visible = true, DiligentHumanRenderPass pass = DiligentHumanRenderPass::All);
    [[nodiscard]] DiligentHumanDrawResult drawHumanAssetWithHistory(
        const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
        const Matrix4& modelViewProjection, const Matrix4& modelView, DiligentHumanPoseKey poseKey,
        MotionObjectKey motionKey, const HumanBonePalette& currentPose, bool seated,
        const DiligentLightingParameters& lighting = {}, bool geometryHistoryValid = true,
        DiligentHumanRenderPass pass = DiligentHumanRenderPass::All);
    [[nodiscard]] DiligentMotionRenderTargets& targets() noexcept;
    [[nodiscard]] DiligentColorFilter defaultColorFilter() const noexcept;
    // Applies settings at a frame boundary. Texture resources are refreshed without discarding
    // the current assets before replacements are ready.
    void applyGraphicsOptions(const openbus::app::DiligentGraphicsOptions& options);
    // Interface scale applied to the most recent ImGui frame.
    [[nodiscard]] double uiScale() const noexcept;
    void setRenderingScale(double scale);
    void setTextureQuality(bool generateMipmaps, double mapTextureScale);
    void setMultisampling(DiligentMultisampling multisampling);
    // Updates the next frame's composition filter.
    void setDefaultColorFilter(DiligentColorFilter filter, bool multisamplingRequested);
    [[nodiscard]] DiligentTemporalUpscalerStatus temporalUpscalerStatus() const;
    [[nodiscard]] const MotionDataFrame& frameData() const;
    // Returns the primary view environment supplied at frame start; auxiliary views should
    // build and pass their own lighting to their draw adapters.
    [[nodiscard]] const DiligentSceneEnvironment& sceneEnvironment() const;
    [[nodiscard]] bool isSuspended() const noexcept override;

    // Resizes the swap chain and scene attachments together. Zero dimensions suspend rendering.
    void resize(Diligent::Uint32 width, Diligent::Uint32 height) override;
    // Call before beginFrame after a camera cut or other discontinuity.
    void invalidateHistory();
    void setVerticalSync(bool enabled) noexcept override;
    void waitForIdle() override;
    void present() override;
    // Discard the active scene after a caller-side submission failure and invalidate temporal
    // history so partially rendered state cannot be committed by the next frame.
    void abortFrame() noexcept;

    // Returns false while the swap chain is suspended; callers must skip scene submission then.
    bool beginFrame(const MotionDataFrame& frame,
                    const std::array<float, 4>& clearColor = {0, 0, 0, 1});
    bool beginFrame(const MotionDataFrame& frame, const DiligentSceneEnvironment& environment);
    // Starts and commits MotionHistory around presentation. The referenced history must outlive
    // the active frame; host invalidation is applied before the next history frame begins.
    bool beginFrame(MotionHistory& history, std::uint64_t frameId, double timestampSeconds,
                    const openbus::app::DiligentCameraView& camera, int displayWidth = 0,
                    int displayHeight = 0, const std::array<float, 4>& clearColor = {0, 0, 0, 1});
    bool beginFrame(MotionHistory& history, std::uint64_t frameId, double timestampSeconds,
                    const openbus::app::DiligentCameraView& camera, int displayWidth,
                    int displayHeight, const DiligentSceneEnvironment& environment,
                    const PaniniProjection* panini = nullptr);
    bool beginFrame(MotionHistory& history, std::uint64_t frameId, double timestampSeconds,
                    int width, int height, const Matrix4& view, const Matrix4& projection,
                    int displayWidth = 0, int displayHeight = 0,
                    const std::array<float, 4>& clearColor = {0, 0, 0, 1});
    bool beginFrame(MotionHistory& history, std::uint64_t frameId, double timestampSeconds,
                    int width, int height, const Matrix4& view, const Matrix4& projection,
                    int displayWidth, int displayHeight,
                    const DiligentSceneEnvironment& environment);
    void beginUiFrame(bool manageMouseCursor = true);
    void endUiOnlyFrame(const std::array<float, 4>& clearColor = {0, 0, 0, 1});
    void cancelUiFrame() noexcept;
    // Capture the next successfully composed scene frame before swap-chain presentation.
    // GPU-to-CPU readback occurs only for this explicit one-shot request.
    void captureNextFrame(const std::filesystem::path& path);
    [[nodiscard]] bool hasPendingCapture() const noexcept;
    void cancelPendingCapture() noexcept;
    void endFrame();
    void endFrame(DiligentColorFilter filter);
    void endFrame(DiligentColorFilter filter, DiligentDebugView debugView,
                  std::optional<openbus::rendering::PaniniProjection> panini = std::nullopt);

    template <typename DrawScene>
    bool renderFrame(MotionHistory& history, std::uint64_t frameId, double timestampSeconds,
                     const openbus::app::DiligentCameraView& camera, int displayWidth,
                     int displayHeight, const DiligentSceneEnvironment& environment,
                     DrawScene&& drawScene, DiligentColorFilter filter = DiligentColorFilter::None,
                     DiligentDebugView debugView = DiligentDebugView::None,
                     std::optional<openbus::rendering::PaniniProjection> panini = std::nullopt) {
        openbus::rendering::TraceScope frameTrace("render", "DiligentFrameRenderer::renderFrame");
        openbus::rendering::TraceScope beginTrace("render",
                                                  "DiligentFrameRenderer::renderFrame.begin");
        try {
            if (!beginFrame(history, frameId, timestampSeconds, camera, displayWidth, displayHeight,
                            environment,
                            debugView == DiligentDebugView::None && panini ? &*panini : nullptr)) {
                abortFrame();
                return false;
            }
            beginTrace.finish();
            openbus::rendering::TraceScope sceneTrace(
                "render", "DiligentFrameRenderer::renderFrame.sceneCallback");
            std::forward<DrawScene>(drawScene)(*this);
            sceneTrace.finish();
            openbus::rendering::TraceScope endTrace("render",
                                                    "DiligentFrameRenderer::renderFrame.end");
            endFrame(filter, debugView, panini);
            endTrace.finish();
        } catch (...) {
            abortFrame();
            throw;
        }
        return true;
    }

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    // Resolves the requested upscaler against device support and applies its render scale,
    // multisampling, and composition-filter requirements.
    void configureTemporalUpscaling();
    void resizeSceneTargetsForDisplay(int width, int height,
                                      const PaniniProjection* panini = nullptr);
};

} // namespace openbus::rendering
