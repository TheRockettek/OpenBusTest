#pragma once

#include "app/render/DiligentFrameRenderer.h"
#include "app/BenchmarkGpuPass.h"

#include "app/camera/DiligentCameraBridge.h"
#include "app/render/DiligentImGuiLayer.h"
#include "app/scripting/DiligentScriptTexture.h"
#include "app/vehicle/DiligentVehicleBridge.h"
#include "app/vehicle/DiligentVehicleRuntimeTextures.h"
#include "app/vehicle/DiligentVehicleSourceBridge.h"
#include "app/vehicle/VehicleWindshieldRain.h"
#include "assets/ScreenshotWriter.h"
#include "core/AssetPath.h"
#include "core/Environment.h"
#include "core/PerfTrace.h"
#include "core/Logger.h"
#include "config/OmsiSkyConfigurationLoader.h"
#include "map/MapConfigLoader.h"
#include "render/diligent/DiligentHumanAsset.h"
#include "render/diligent/DiligentMapTileSet.h"
#include "render/diligent/DiligentSceneLighting.h"
#include "render/camera/DirectionalShadowCamera.h"
#include "render/diligent/DiligentSceneryAssetCache.h"
#include "render/diligent/DiligentRuntimeTexture2D.h"
#include "render/diligent/DiligentSkybox.h"
#include "render/diligent/DiligentTemporalUpscaler.h"
#include "render/diligent/DiligentTexture2D.h"
#include "render/diligent/DiligentTexturedMesh.h"
#include "render/diligent/DiligentWeatherClouds.h"
#include "render/diligent/DiligentWeatherPrecipitation.h"
#include "render/diligent/DiligentPrimitiveRenderer.h"
#include "render/math/MatrixMath.h"
#include "render/SkyTextureStages.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/Query.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Texture.h>
#include <Graphics/GraphicsEngine/interface/TextureView.h>
#include <GLFW/glfw3.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstring>
#include <exception>
#include <functional>
#include <map>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace openbus::rendering {
namespace diligent_frame_renderer_detail {

inline constexpr int DILIGENT_DISTANT_TERRAIN_TILE_MARGIN = 3;

inline const Diligent::NativeWindow&
requireNoApiWindow(GLFWwindow& window, const Diligent::NativeWindow& nativeWindow) {
    if (glfwGetWindowAttrib(&window, GLFW_CLIENT_API) != GLFW_NO_API) {
        throw std::invalid_argument("Diligent frame renderer requires a GLFW no-API window");
    }
    return nativeWindow;
}

inline std::string normalizeHumanAssetKey(std::string_view modelKey) {
    if (modelKey.empty()) {
        throw std::invalid_argument("Diligent human assets require a non-empty model key");
    }
    return std::filesystem::path(modelKey).lexically_normal().generic_string();
}

inline bool isValidHumanPass(DiligentHumanRenderPass pass) {
    return pass == DiligentHumanRenderPass::All || pass == DiligentHumanRenderPass::Opaque ||
           pass == DiligentHumanRenderPass::Transparent;
}

inline void validateTextureScale(double scale, const char* setting) {
    if (!std::isfinite(scale) || scale < 0.25 || scale > 1.0) {
        throw std::invalid_argument(std::string(setting) +
                                    " must be finite and between 0.25 and 1.0");
    }
}

// Temporal upscaler presets render below the 50% floor offered for plain render scaling.
inline constexpr double minimumInternalRenderScale = 0.25;

inline Diligent::Uint32 scaledRenderDimension(Diligent::Uint32 displayDimension, double scale) {
    if (displayDimension == 0 || !std::isfinite(scale) || scale < minimumInternalRenderScale ||
        scale > 2.0) {
        throw std::invalid_argument("Diligent render scale or display dimension is invalid");
    }
    const double scaled = std::round(static_cast<double>(displayDimension) * scale);
    if (!std::isfinite(scaled) || scaled < 1.0 ||
        scaled > static_cast<double>(std::numeric_limits<Diligent::Uint32>::max())) {
        throw std::length_error("Diligent scaled render dimension exceeds the supported range");
    }
    return static_cast<Diligent::Uint32>(scaled);
}

inline void validateSceneryPlacement(const Matrix4& worldTransform, double boundingRadius) {
    if (!std::isfinite(boundingRadius) || boundingRadius < 0.0) {
        throw std::invalid_argument(
            "Diligent scenery placement radius must be finite and non-negative");
    }
    if (!std::all_of(worldTransform.begin(), worldTransform.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent scenery placement transform must be finite");
    }
}

} // namespace diligent_frame_renderer_detail

using namespace diligent_frame_renderer_detail;

struct DiligentFrameRenderer::Impl {
    struct SceneryDrawScratch {
        std::vector<std::size_t> batchOrder;
        std::vector<std::size_t> opaqueTreeOrder;
        std::vector<std::size_t> transparentTreeOrder;
        DiligentSceneryTransparentOrderScratch transparentOrder;
    };

    struct VehicleAssetRecord {
        std::unique_ptr<DiligentVehicleAsset> asset;
        std::unique_ptr<openbus::app::vehicle::DiligentVehicleRuntimeTextures> runtimeTextures;
        std::vector<std::unique_ptr<DiligentRuntimeTexture2D>> windshieldRainTextures;
        std::uint64_t assetGeneration = 0;
        std::uint64_t auxiliaryTextureGeneration = 0;
        std::uint64_t materialSelectionGeneration = 0;
        double textureScale = 1.0;
        bool generateMipmaps = false;
        ScriptRuntime* scriptRuntime = nullptr;
    };

    struct HumanAssetRecord {
        std::unique_ptr<DiligentHumanAsset> asset;
        std::uint64_t sourceGeneration = 0;
    };

    struct ReflectionPassResources {
        std::unique_ptr<DiligentReflectionTarget> target;
        std::unique_ptr<DiligentReflectionTarget> previousTarget;
        std::unique_ptr<DiligentTexturedMeshRenderer> meshes;
        std::optional<ImTextureID> debugTextureId;
        std::uint64_t lastRenderedFrame = 0;
        std::chrono::steady_clock::time_point lastRenderedTime = {};
        bool hasRendered = false;
        bool targetHasRendered = false;
    };

    struct MapSceneryRuntimeTextureRecord {
        struct FreeTexturePath {
            std::string name;
            std::filesystem::path rawObjectRoot;
            std::filesystem::path rawModelRoot;
            std::filesystem::path rawOmsiRoot;
            std::filesystem::path resolvedPath;
            std::string retentionKey;
        };

        ScriptRuntime* scriptRuntime = nullptr;
        std::uint64_t freeTextureVariableIdentity = 0;
        std::uint64_t freeTextureVariableRevision = 0;
        std::filesystem::path freeTextureConfigPath;
        bool hasFreeTextureVariableRevision = false;
        std::map<std::pair<openbus::app::DiligentScriptTextureKind, int>,
                 std::unique_ptr<openbus::app::DiligentScriptTexture>>
            textures;
        std::unordered_map<std::size_t, FreeTexturePath> freeTexturePaths;
    };

    struct FreeTexturePathKey {
        std::filesystem::path objectRoot;
        std::filesystem::path modelRoot;
        std::filesystem::path omsiRoot;
        std::string textureName;

        bool operator==(const FreeTexturePathKey&) const = default;
    };

    struct FreeTexturePathKeyHash {
        std::size_t operator()(const FreeTexturePathKey& key) const noexcept {
            std::size_t seed = std::hash<std::string>{}(key.textureName);
            const auto combine = [&seed](const std::filesystem::path& path) {
                seed ^= std::hash<std::filesystem::path>{}(path) + 0x9e3779b9U + (seed << 6U) +
                        (seed >> 2U);
            };
            combine(key.objectRoot);
            combine(key.modelRoot);
            combine(key.omsiRoot);
            return seed;
        }
    };

    DiligentVulkanFrame frame;
    Diligent::RefCntAutoPtr<Diligent::IQuery> benchmarkDurationQuery;
    bool benchmarkDurationQueryActive = false;
    bool benchmarkDurationQueryPending = false;
    struct AsyncDurationSlot {
        Diligent::RefCntAutoPtr<Diligent::IQuery> query;
        std::size_t tag = 0;
        bool pending = false;
        bool discard = false;
    };
    std::array<AsyncDurationSlot, 256> asyncDurationSlots;
    std::optional<std::size_t> activeAsyncDurationSlot;
    bool endAsyncDurationBeforePresent = false;
    bool asyncGpuPassTimingEnabled = false;
    std::array<std::size_t, openbus::app::benchmarkGpuPassCount> asyncGpuPassAttempts{};
    std::array<std::size_t, openbus::app::benchmarkGpuPassCount> asyncGpuPassDropped{};
    bool lastAsyncDurationCancelled = false;
    std::size_t nextAsyncDurationSlot = 0;
    DiligentMultisamplingSelection multisamplingSelection;
    std::unique_ptr<DiligentTexture2D> fallbackTexture;
    DiligentSceneFrame scene;
    std::unique_ptr<DiligentHiZOcclusionGpu> sceneryOcclusion;
    SceneryDrawScratch sceneryDrawScratch;
    std::unique_ptr<DiligentPrimitiveRenderer> primitives;
    std::unique_ptr<DiligentWeatherClouds> weatherClouds;
    std::unique_ptr<DiligentWeatherClouds> reflectionWeatherClouds;
    std::unique_ptr<DiligentWeatherPrecipitation> weatherPrecipitation;
    DiligentWeatherQuality weatherQuality = DiligentWeatherQuality::Medium;
    std::unique_ptr<DiligentSkybox> skybox;
    std::unique_ptr<DiligentTexture2D> mapSkyBackgroundTexture;
    std::array<std::unique_ptr<DiligentTexture2D>, 3> omsiSkyStageTextures;
    std::unique_ptr<DiligentTexture2D> omsiMoonTexture;
    std::optional<openbus::config::OmsiSkyConfiguration> omsiSkyConfiguration;
    std::filesystem::path mapSkyMapRoot;
    std::filesystem::path mapSkyOmsiRoot;
    std::string mapSkyTextureName;
    bool mapSkyConfigurationCached = false;
    bool mapSkyGenerateMipmaps = false;
    double mapSkyTextureScale = 1.0;
    DiligentImGuiLayer gui;
    DiligentHumanPoseHistory humanPoseHistory;
    DiligentSceneryAssetCache sceneryAssets;
    std::unique_ptr<DiligentShadowMapArray> spotlightShadowMaps;
    std::unique_ptr<DiligentShadowMapArray> directionalShadowMaps;
    std::unique_ptr<DiligentShadowMapArray> directionalShadowBuildMaps;
    bool directionalShadowsEnabled = false;
    std::vector<ReflectionPassResources> reflectionPasses;
    std::uint64_t reflectionFrameInterval = 1;
    double reflectionMaximumFrameRate = 0.0;
    bool staggerReflectionUpdates = false;
    std::unordered_map<std::uint64_t, VehicleAssetRecord> vehicleAssets;
    std::unordered_map<std::uint64_t, MapSceneryRuntimeTextureRecord> mapSceneryRuntimeTextures;
    std::unordered_map<FreeTexturePathKey, std::filesystem::path, FreeTexturePathKeyHash>
        resolvedMapSceneryFreeTexturePaths;
    std::vector<std::uint64_t> retainedMapSceneryRuntimeTextureIds;
    bool hasRetainedMapSceneryRuntimeTextureIds = false;
    std::unordered_map<std::string, HumanAssetRecord> humanAssets;
    std::unique_ptr<DiligentMapTileSet> mapTiles;
    std::optional<openbus::map::MapCoordinates> mapCoordinates;
    std::filesystem::path mapRoot;
    std::filesystem::path omsiRoot;
    bool generateMipmaps = false;
    Diligent::Uint32 defaultAnisotropy = 0;
    DiligentColorFilter defaultColorFilter = DiligentColorFilter::None;
    bool sceneActive = false;
    bool reflectionPassActive = false;
    bool uiActive = false;
    std::optional<Matrix4> cachedVisibilityProjection;
    std::optional<ViewFrustum> cachedVisibilityFrustum;
    std::optional<DiligentSceneEnvironment> activeEnvironment;
    std::optional<std::filesystem::path> capturePath;
    MotionHistory* activeMotionHistory = nullptr;
    bool invalidateMotionHistoryOnNextFrame = true;
    Diligent::Uint32 displayWidth = 0;
    Diligent::Uint32 displayHeight = 0;
    double renderScale = 1.0;
    bool sceneUsesPaniniScale = false;
    double mapTextureScale = 1.0;
    bool includeLinearDepth = true;
    bool mapTileQualityRefreshPending = false;
    std::unique_ptr<DiligentMapTileSet> pendingMapTiles;

    struct TemporalUpscaling {
        TemporalUpscalerProvider requested = TemporalUpscalerProvider::Off;
        TemporalUpscalerQuality quality = TemporalUpscalerQuality::Quality;
        bool frameGenerationRequested = false;
        TemporalUpscalerResolution resolution;
        // Set once a provider fails at runtime so the next frame falls back to the other one.
        std::optional<std::string> fsrRuntimeFailure;
        std::optional<std::string> dlssRuntimeFailure;
        std::optional<std::optional<std::string>> dlssProbe;
        std::unique_ptr<DiligentTemporalUpscaler> instance;
        DiligentTemporalUpscalerCreateInfo instanceInfo;
        Diligent::RefCntAutoPtr<Diligent::ITexture> output;
        std::array<float, 2> jitter{};
        std::uint64_t jitterIndex = 0;
        bool reconfigurePending = false;
        bool resetPending = true;
        double userRenderScale = 1.0;
        DiligentMultisampling userMultisampling;
        DiligentColorFilter userColorFilter = DiligentColorFilter::None;
        bool userMultisamplingRequested = false;
        std::string loggedState;
    } upscaling;

    [[nodiscard]] bool temporalUpscalerActive() const noexcept {
        return upscaling.resolution.effective != TemporalUpscalerProvider::Off;
    }

    std::optional<std::string> fsrUnavailableReason() const {
        if (upscaling.fsrRuntimeFailure) {
            return upscaling.fsrRuntimeFailure;
        }
        if (frame.device().GetDeviceInfo().Type != Diligent::RENDER_DEVICE_TYPE_VULKAN) {
            return std::string("FidelityFX Super Resolution requires the Vulkan renderer");
        }
        return std::nullopt;
    }

    std::optional<std::string> dlssUnavailableReason() {
        if (upscaling.dlssRuntimeFailure) {
            return upscaling.dlssRuntimeFailure;
        }
        if (!upscaling.dlssProbe) {
            upscaling.dlssProbe = diligentDlssUnavailableReason(frame.device());
        }
        return *upscaling.dlssProbe;
    }

    // Output extent of the upscaler for a scene target extent at the active preset.
    [[nodiscard]] Diligent::Uint32 upscaledDimension(Diligent::Uint32 renderDimension) const {
        const double scale = temporalUpscalerRenderScale(upscaling.quality);
        const double output = std::round(static_cast<double>(renderDimension) / scale);
        return (std::max)(renderDimension, static_cast<Diligent::Uint32>(output));
    }

    void failTemporalUpscaler(TemporalUpscalerProvider provider, const std::string& reason) {
        Logger log("TemporalUpscaling");
        log.Warning(std::string(temporalUpscalerProviderLabel(provider)) + " stopped: " + reason);
        if (provider == TemporalUpscalerProvider::Fsr) {
            upscaling.fsrRuntimeFailure = reason;
        } else if (provider == TemporalUpscalerProvider::Dlss) {
            upscaling.dlssRuntimeFailure = reason;
        }
        upscaling.instance.reset();
        upscaling.output.Release();
        upscaling.reconfigurePending = true;
    }

    Diligent::ITextureView* runTemporalUpscaler(Diligent::IDeviceContext& context,
                                                DiligentMotionRenderTargets& targets,
                                                const MotionDataFrame& data) {
        using namespace Diligent;
        auto& state = upscaling;
        const TemporalUpscalerProvider provider = state.resolution.effective;
        if (provider == TemporalUpscalerProvider::Off || state.reconfigurePending) {
            return nullptr;
        }
        DiligentTemporalUpscalerCreateInfo info;
        info.maxRenderWidth = targets.width();
        info.maxRenderHeight = targets.height();
        info.displayWidth = upscaledDimension(targets.width());
        info.displayHeight = upscaledDimension(targets.height());
        info.quality = state.quality;
        if (state.instance == nullptr || state.instance->provider() != provider ||
            state.instanceInfo.maxRenderWidth != info.maxRenderWidth ||
            state.instanceInfo.maxRenderHeight != info.maxRenderHeight ||
            state.instanceInfo.displayWidth != info.displayWidth ||
            state.instanceInfo.displayHeight != info.displayHeight ||
            state.instanceInfo.quality != info.quality) {
            state.instance.reset();
            state.output.Release();
            TextureDesc desc;
            desc.Name = "OpenBus temporal upscaler output";
            desc.Type = RESOURCE_DIM_TEX_2D;
            desc.Width = info.displayWidth;
            desc.Height = info.displayHeight;
            desc.Format = TEX_FORMAT_RGBA8_UNORM;
            desc.BindFlags = BIND_SHADER_RESOURCE | BIND_UNORDERED_ACCESS;
            desc.Usage = USAGE_DEFAULT;
            frame.device().CreateTexture(desc, nullptr, &state.output);
            if (!state.output) {
                failTemporalUpscaler(provider, "could not allocate the output texture");
                return nullptr;
            }
            std::string reason;
            state.instance =
                provider == TemporalUpscalerProvider::Dlss
                    ? createDiligentDlssUpscaler(frame.device(), context, info, reason)
                    : createDiligentFsr2Upscaler(frame.device(), context, info, reason);
            if (state.instance == nullptr) {
                failTemporalUpscaler(provider, reason.empty() ? "creation failed" : reason);
                return nullptr;
            }
            state.instanceInfo = info;
            state.resetPending = true;
            Logger("TemporalUpscaling")
                .Info(std::string(temporalUpscalerProviderLabel(provider)) + " " +
                      std::string(temporalUpscalerQualityLabel(state.quality)) + ": " +
                      std::to_string(info.maxRenderWidth) + "x" +
                      std::to_string(info.maxRenderHeight) + " -> " +
                      std::to_string(info.displayWidth) + "x" + std::to_string(info.displayHeight));
        }

        DiligentTemporalUpscalerInputs inputs;
        inputs.color = &targets.colorTexture();
        inputs.depth = &targets.depthTexture();
        inputs.motionVectors = &targets.motionVectorTexture();
        inputs.output = state.output->GetDefaultView(TEXTURE_VIEW_UNORDERED_ACCESS);
        inputs.renderWidth = targets.width();
        inputs.renderHeight = targets.height();
        inputs.jitter = state.jitter;
        inputs.reset = state.resetPending || !data.historyValid;
        inputs.deltaSeconds = static_cast<float>(data.deltaSeconds);
        if (const auto camera = describeReversedDepthPerspective(data.currentProjection)) {
            inputs.nearPlane = static_cast<float>(camera->nearPlane);
            inputs.farPlane = static_cast<float>(camera->farPlane);
            inputs.verticalFovRadians = static_cast<float>(camera->verticalFieldOfViewRadians);
        }
        // Light RCAS sharpening offsets FSR 2's temporal softening of 8-bit scene color.
        inputs.sharpness = provider == TemporalUpscalerProvider::Fsr ? 0.25F : 0.0F;
        std::string error;
        if (!state.instance->dispatch(context, inputs, error)) {
            failTemporalUpscaler(provider, error.empty() ? "dispatch failed" : error);
            return nullptr;
        }
        state.resetPending = false;
        return state.output->GetDefaultView(TEXTURE_VIEW_SHADER_RESOURCE);
    }

    Impl(GLFWwindow& window, const Diligent::NativeWindow& nativeWindow,
         const Diligent::SwapChainDesc& swapChainDesc, bool includeLinearDepth,
         DiligentMultisampling multisampling, bool generateTextureMipmaps)
        : frame(requireNoApiWindow(window, nativeWindow), swapChainDesc),
          multisamplingSelection(
              selectDiligentMultisampling(frame.device(), includeLinearDepth, multisampling)),
          scene(frame.device(), swapChainDesc.Width, swapChainDesc.Height,
                frame.swapChain().GetDesc().ColorBufferFormat, includeLinearDepth,
                multisamplingSelection.multisampling),
          gui(window, frame.device(), frame.swapChain().GetDesc().ColorBufferFormat),
          sceneryAssets(frame.device(), generateTextureMipmaps),
          generateMipmaps(generateTextureMipmaps) {
        skybox = std::make_unique<DiligentSkybox>(frame.device());
        primitives = std::make_unique<DiligentPrimitiveRenderer>(
            frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, Diligent::TEX_FORMAT_D32_FLOAT,
            multisamplingSelection.multisampling, includeLinearDepth);
        weatherClouds = std::make_unique<DiligentWeatherClouds>(
            frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, multisamplingSelection.multisampling,
            includeLinearDepth);
        reflectionWeatherClouds = std::make_unique<DiligentWeatherClouds>(
            frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, DiligentMultisampling{}, false, true);
        weatherPrecipitation = std::make_unique<DiligentWeatherPrecipitation>(
            frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, multisamplingSelection.multisampling,
            includeLinearDepth);
        fallbackTexture =
            std::make_unique<DiligentTexture2D>(frame.device(), Image{1, 1, {255, 255, 255, 255}});
        displayWidth = swapChainDesc.Width;
        displayHeight = swapChainDesc.Height;
        this->includeLinearDepth = includeLinearDepth;
        if (multisamplingSelection.useFxaaFallback) {
            defaultColorFilter = DiligentColorFilter::Fxaa;
        }
    }

    void configureMapSkyBackground(const openbus::map::MapDefinition& map,
                                   const std::filesystem::path& omsiRootPath) {
        const std::filesystem::path normalizedMapRoot = map.rootPath.lexically_normal();
        const std::filesystem::path normalizedOmsiRoot = omsiRootPath.lexically_normal();
        const std::string textureName = map.environment.skyTexturePaths.empty()
                                            ? std::string{}
                                            : map.environment.skyTexturePaths.front();
        if (mapSkyConfigurationCached && mapSkyMapRoot == normalizedMapRoot &&
            mapSkyOmsiRoot == normalizedOmsiRoot && mapSkyTextureName == textureName &&
            mapSkyGenerateMipmaps == generateMipmaps && mapSkyTextureScale == mapTextureScale) {
            return;
        }

        mapSkyConfigurationCached = true;
        mapSkyMapRoot = normalizedMapRoot;
        mapSkyOmsiRoot = normalizedOmsiRoot;
        mapSkyTextureName = textureName;
        mapSkyGenerateMipmaps = generateMipmaps;
        mapSkyTextureScale = mapTextureScale;
        mapSkyBackgroundTexture.reset();

        for (auto& skyTexture : omsiSkyStageTextures) {
            skyTexture.reset();
        }
        omsiMoonTexture.reset();
        omsiSkyConfiguration.reset();

        skybox->clearNativeGeometry();
        const std::filesystem::path nativeSkyboxPath = normalizedOmsiRoot / "helper" / "skybox.x";
        std::error_code nativeSkyboxError;
        if (std::filesystem::exists(nativeSkyboxPath, nativeSkyboxError)) {
            try {
                skybox->loadNativeGeometry(nativeSkyboxPath);
                gameLog.Info("Using OMSI helper/skybox.x geometry for the sky texture backdrop");
            } catch (const std::exception& error) {
                gameLog.Warning("OMSI skybox mesh '" + nativeSkyboxPath.string() +
                                "' failed to load: " + error.what() +
                                "; using the screen-space sky backdrop");
            }
        } else if (nativeSkyboxError) {
            gameLog.Warning("Could not inspect OMSI skybox mesh '" + nativeSkyboxPath.string() +
                            "': " + nativeSkyboxError.message() +
                            "; using the screen-space sky backdrop");
        } else {
            gameLog.Info(
                "OMSI helper/skybox.x is unavailable; using the screen-space sky backdrop");
        }

        try {
            const std::filesystem::path moonTexture = openbus::assets::findMapEnvironmentTexture(
                normalizedMapRoot, normalizedOmsiRoot, "mond.bmp");
            if (moonTexture.empty()) {
                gameLog.Info(
                    "OMSI moon texture mond.bmp is unavailable; omitting the sky moon disk");
            } else {
                omsiMoonTexture = DiligentTexture2D::load(frame.device(), moonTexture,
                                                          generateMipmaps, mapTextureScale);
                gameLog.Info("Using OMSI moon texture '" + moonTexture.string() + "'");
            }
        } catch (const std::exception& error) {
            gameLog.Warning("OMSI moon texture mond.bmp failed to load: " +
                            std::string(error.what()) + "; omitting the sky moon disk");
        }

        const std::filesystem::path environmentConfig = normalizedOmsiRoot / "envir.cfg";
        std::error_code environmentConfigError;
        const bool hasEnvironmentConfig =
            std::filesystem::exists(environmentConfig, environmentConfigError);
        if (environmentConfigError) {
            gameLog.Warning("Could not inspect OMSI sky configuration '" +
                            environmentConfig.string() + "': " + environmentConfigError.message());
        } else if (hasEnvironmentConfig) {
            try {
                auto configuration = openbus::config::loadOmsiSkyConfiguration(environmentConfig);
                std::array<std::unique_ptr<DiligentTexture2D>, 3> loadedTextures;
                for (std::size_t index = 0; index < configuration.texturePaths.size(); ++index) {
                    const std::filesystem::path resolved =
                        openbus::assets::findMapEnvironmentTexture(
                            normalizedMapRoot, normalizedOmsiRoot,
                            configuration.texturePaths[index]);
                    if (resolved.empty()) {
                        throw std::runtime_error("configured sky texture '" +
                                                 configuration.texturePaths[index] +
                                                 "' could not be resolved");
                    }
                    loadedTextures[index] = DiligentTexture2D::load(
                        frame.device(), resolved, generateMipmaps, mapTextureScale);
                }
                omsiSkyConfiguration = std::move(configuration);
                omsiSkyStageTextures = std::move(loadedTextures);
                gameLog.Info("Using root envir.cfg sky textures with approximate linear "
                             "night-to-twilight-to-day transitions; native draw parity is open");
                return;
            } catch (const std::exception& error) {
                gameLog.Warning("OMSI sky configuration '" + environmentConfig.string() +
                                "' failed to load: " + error.what() +
                                "; trying the map-local sky texture");
            }
        }

        if (textureName.empty()) {
            if (!environmentConfigError && !hasEnvironmentConfig) {
                gameLog.Info("No root envir.cfg or map-local sky texture is available; "
                             "using the procedural clear color");
            }
            return;
        }

        try {
            const std::filesystem::path resolved = openbus::assets::findMapEnvironmentTexture(
                normalizedMapRoot, normalizedOmsiRoot, textureName);
            if (resolved.empty()) {
                gameLog.Warning("Map sky texture '" + textureName +
                                "' could not be resolved; using the procedural clear color");
                return;
            }
            mapSkyBackgroundTexture =
                DiligentTexture2D::load(frame.device(), resolved, generateMipmaps, mapTextureScale);
            gameLog.Info("Using the first configured map sky texture as a direction-mapped sky "
                         "backdrop");
        } catch (const std::exception& error) {
            mapSkyBackgroundTexture.reset();
            gameLog.Warning("Map sky texture '" + textureName + "' failed to load: " +
                            error.what() + "; using the procedural clear color");
        }
    }

    void drawMapSkyBackground() {
        std::array<Diligent::ITextureView*, 3> textures = {&fallbackTexture->shaderResourceView(),
                                                           &fallbackTexture->shaderResourceView(),
                                                           &fallbackTexture->shaderResourceView()};
        std::array<double, 3> weights{};
        bool useStages = false;
        bool hasSkyTexture = false;
        if (omsiSkyConfiguration.has_value() &&
            std::all_of(omsiSkyStageTextures.begin(), omsiSkyStageTextures.end(),
                        [](const auto& texture) { return texture != nullptr; })) {
            weights = openbus::rendering::skyTextureStageWeights(
                activeEnvironment->sunAltitudeDegrees, omsiSkyConfiguration->twilightStartDegrees,
                omsiSkyConfiguration->twilightEndDegrees);
            for (std::size_t index = 0; index < textures.size(); ++index) {
                textures[index] = &omsiSkyStageTextures[index]->shaderResourceView();
            }
            useStages = true;
            hasSkyTexture = true;
        } else if (mapSkyBackgroundTexture) {
            textures[0] = &mapSkyBackgroundTexture->shaderResourceView();
            weights[0] = 1.0;
            hasSkyTexture = true;
        }
        const MotionDataFrame& frameData = scene.frameData();
        const auto sunDirection = activeEnvironment.has_value()
                                      ? activeEnvironment->sunDirection
                                      : std::array<double, 3>{-0.35, 0.5, 0.8};
        const auto moonDirection = activeEnvironment.has_value()
                                       ? activeEnvironment->moonDirection
                                       : std::array<double, 3>{0.0, 0.0, 0.0};
        const double moonIlluminatedFraction =
            activeEnvironment.has_value() ? activeEnvironment->moonIlluminatedFraction : 0.0;
        skybox->draw(frame.immediateContext(), frameData.currentView, frameData.currentProjection,
                     textures, weights, sunDirection, moonDirection, moonIlluminatedFraction,
                     omsiMoonTexture ? &omsiMoonTexture->shaderResourceView() : nullptr, useStages,
                     hasSkyTexture);
    }

    // Redraws OMSI rain batches with the vehicle's simulated windshield water texture.
    void applyWindshieldRainOverrides(
        const Vehicle& vehicle, VehicleAssetRecord& record,
        openbus::app::vehicle::DiligentVehicleMaterialOverrideSet& overrides);

    void requireActiveScene(const char* operation) const {
        if (!sceneActive) {
            throw std::logic_error(std::string(operation) + " requires an active Diligent frame");
        }
    }

    void captureBackBuffer(const std::filesystem::path& path) {
        using namespace Diligent;
        ITextureView& target = frame.backBufferRenderTarget();
        ITexture* source = target.GetTexture();
        if (source == nullptr) {
            throw std::runtime_error("Diligent screenshot source texture is unavailable");
        }
        const TextureDesc& sourceDesc = source->GetDesc();
        const bool bgraSource = sourceDesc.Format == TEX_FORMAT_BGRA8_UNORM;
        if ((!bgraSource && sourceDesc.Format != TEX_FORMAT_RGBA8_UNORM) ||
            sourceDesc.SampleCount != 1 || sourceDesc.Width == 0 || sourceDesc.Height == 0 ||
            sourceDesc.Width > static_cast<Uint32>(std::numeric_limits<int>::max()) ||
            sourceDesc.Height > static_cast<Uint32>(std::numeric_limits<int>::max())) {
            throw std::runtime_error(
                "Diligent screenshot requires an RGBA8 or BGRA8 single-sample target");
        }
        if (!captureStaging || captureStagingWidth != sourceDesc.Width ||
            captureStagingHeight != sourceDesc.Height) {
            TextureDesc stagingDesc;
            stagingDesc.Name = "OpenBus Diligent screenshot staging";
            stagingDesc.Type = RESOURCE_DIM_TEX_2D;
            stagingDesc.Width = sourceDesc.Width;
            stagingDesc.Height = sourceDesc.Height;
            stagingDesc.MipLevels = 1;
            stagingDesc.Format = sourceDesc.Format;
            stagingDesc.Usage = USAGE_STAGING;
            stagingDesc.BindFlags = BIND_NONE;
            stagingDesc.CPUAccessFlags = CPU_ACCESS_READ;
            frame.device().CreateTexture(stagingDesc, nullptr, &captureStaging);
            if (!captureStaging) {
                throw std::runtime_error("Failed to create Diligent screenshot staging texture");
            }
            captureStagingWidth = sourceDesc.Width;
            captureStagingHeight = sourceDesc.Height;
        }

        IDeviceContext& context = frame.immediateContext();
        context.SetRenderTargets(0, nullptr, nullptr, RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        CopyTextureAttribs copy;
        copy.pSrcTexture = source;
        copy.SrcTextureTransitionMode = RESOURCE_STATE_TRANSITION_MODE_TRANSITION;
        copy.pDstTexture = captureStaging;
        copy.DstTextureTransitionMode = RESOURCE_STATE_TRANSITION_MODE_TRANSITION;
        context.CopyTexture(copy);
        frame.waitForIdle();

        MappedTextureSubresource mapped;
        context.MapTextureSubresource(captureStaging, 0, 0, MAP_READ, MAP_FLAG_DO_NOT_WAIT, nullptr,
                                      mapped);
        if (mapped.pData == nullptr) {
            throw std::runtime_error("Failed to map Diligent screenshot staging texture");
        }
        struct UnmapTexture {
            IDeviceContext& context;
            ITexture& texture;
            ~UnmapTexture() {
                context.UnmapTextureSubresource(&texture, 0, 0);
            }
        } unmap{context, *captureStaging};

        const std::size_t rowBytes = static_cast<std::size_t>(sourceDesc.Width) * 4;
        if (mapped.Stride < rowBytes || static_cast<std::size_t>(sourceDesc.Height) >
                                            std::numeric_limits<std::size_t>::max() / rowBytes) {
            throw std::runtime_error("Diligent screenshot staging stride is invalid");
        }
        std::vector<std::uint8_t> pixels(rowBytes * sourceDesc.Height);
        const auto* sourcePixels = static_cast<const std::uint8_t*>(mapped.pData);
        for (Uint32 row = 0; row < sourceDesc.Height; ++row) {
            auto* outputPixels = pixels.data() + static_cast<std::size_t>(row) * rowBytes;
            std::memcpy(outputPixels, sourcePixels + static_cast<std::size_t>(row) * mapped.Stride,
                        rowBytes);
            if (bgraSource) {
                for (std::size_t pixel = 0; pixel < rowBytes; pixel += 4) {
                    std::swap(outputPixels[pixel], outputPixels[pixel + 2]);
                }
            }
        }
        if (!saveRgbaPng(path, static_cast<int>(sourceDesc.Width),
                         static_cast<int>(sourceDesc.Height), pixels, rowBytes)) {
            throw std::runtime_error("Failed to save Diligent screenshot: " + path.string());
        }
    }

    Diligent::RefCntAutoPtr<Diligent::ITexture> captureStaging;
    Diligent::Uint32 captureStagingWidth = 0;
    Diligent::Uint32 captureStagingHeight = 0;
};

} // namespace openbus::rendering
