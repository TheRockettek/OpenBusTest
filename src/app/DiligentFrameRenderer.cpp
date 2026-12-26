#include "app/DiligentFrameRenderer.h"
#include "app/BenchmarkGpuPass.h"

#include "app/DiligentCameraBridge.h"
#include "app/DiligentImGuiLayer.h"
#include "app/DiligentScriptTexture.h"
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
#include "render/DirectionalShadowCamera.h"
#include "render/diligent/DiligentSceneryAssetCache.h"
#include "render/diligent/DiligentRuntimeTexture2D.h"
#include "render/diligent/DiligentSkybox.h"
#include "render/diligent/DiligentTemporalUpscaler.h"
#include "render/diligent/DiligentTexture2D.h"
#include "render/diligent/DiligentTexturedMesh.h"
#include "render/diligent/DiligentWeatherClouds.h"
#include "render/diligent/DiligentWeatherPrecipitation.h"
#include "render/diligent/DiligentPrimitiveRenderer.h"
#include "render/MatrixMath.h"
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
namespace {

constexpr int DILIGENT_DISTANT_TERRAIN_TILE_MARGIN = 3;

const Diligent::NativeWindow& requireNoApiWindow(GLFWwindow& window,
                                                 const Diligent::NativeWindow& nativeWindow) {
    if (glfwGetWindowAttrib(&window, GLFW_CLIENT_API) != GLFW_NO_API) {
        throw std::invalid_argument("Diligent frame renderer requires a GLFW no-API window");
    }
    return nativeWindow;
}

std::string normalizeHumanAssetKey(std::string_view modelKey) {
    if (modelKey.empty()) {
        throw std::invalid_argument("Diligent human assets require a non-empty model key");
    }
    return std::filesystem::path(modelKey).lexically_normal().generic_string();
}

bool isValidHumanPass(DiligentHumanRenderPass pass) {
    return pass == DiligentHumanRenderPass::All || pass == DiligentHumanRenderPass::Opaque ||
           pass == DiligentHumanRenderPass::Transparent;
}

void validateTextureScale(double scale, const char* setting) {
    if (!std::isfinite(scale) || scale < 0.25 || scale > 1.0) {
        throw std::invalid_argument(std::string(setting) +
                                    " must be finite and between 0.25 and 1.0");
    }
}

// Temporal upscaler presets render below the 50% floor offered for plain render scaling.
constexpr double minimumInternalRenderScale = 0.25;

Diligent::Uint32 scaledRenderDimension(Diligent::Uint32 displayDimension, double scale) {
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

void validateSceneryPlacement(const Matrix4& worldTransform, double boundingRadius) {
    if (!std::isfinite(boundingRadius) || boundingRadius < 0.0) {
        throw std::invalid_argument(
            "Diligent scenery placement radius must be finite and non-negative");
    }
    if (!std::all_of(worldTransform.begin(), worldTransform.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent scenery placement transform must be finite");
    }
}

} // namespace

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

DiligentFrameRenderer::DiligentFrameRenderer(GLFWwindow& window,
                                             const Diligent::NativeWindow& nativeWindow,
                                             const Diligent::SwapChainDesc& swapChainDesc,
                                             bool includeLinearDepth,
                                             DiligentMultisampling multisampling,
                                             bool generateTextureMipmaps)
    : impl_(std::make_unique<Impl>(window, nativeWindow, swapChainDesc, includeLinearDepth,
                                   multisampling, generateTextureMipmaps)) {}

DiligentFrameRenderer::DiligentFrameRenderer(
    GLFWwindow& window, const Diligent::NativeWindow& nativeWindow,
    const Diligent::SwapChainDesc& swapChainDesc,
    const openbus::app::DiligentGraphicsOptions& graphicsOptions, bool includeLinearDepth)
    : DiligentFrameRenderer(window, nativeWindow, swapChainDesc, includeLinearDepth,
                            graphicsOptions.multisampling, graphicsOptions.generateTextureMipmaps) {
    applyGraphicsOptions(graphicsOptions);
}

DiligentFrameRenderer::~DiligentFrameRenderer() {
    if (impl_ && impl_->activeMotionHistory != nullptr) {
        impl_->activeMotionHistory->invalidate();
    }
}

Diligent::IRenderDevice& DiligentFrameRenderer::device() const noexcept {
    return impl_->frame.device();
}

Diligent::IDeviceContext& DiligentFrameRenderer::immediateContext() const noexcept {
    return impl_->frame.immediateContext();
}

bool DiligentFrameRenderer::supportsGpuFrameTiming() const noexcept {
    return device().GetDeviceInfo().Features.DurationQueries ==
           Diligent::DEVICE_FEATURE_STATE_ENABLED;
}

void DiligentFrameRenderer::setAsyncGpuPassTimingEnabled(bool enabled) {
    if (impl_->activeAsyncDurationSlot) {
        throw std::logic_error("Cannot change GPU pass timing while a query is active");
    }
    impl_->asyncGpuPassTimingEnabled = enabled;
    if (enabled) {
        impl_->asyncGpuPassAttempts.fill(0);
        impl_->asyncGpuPassDropped.fill(0);
    }
}

bool DiligentFrameRenderer::tryBeginAsyncGpuPassTiming(std::size_t tag) {
    if (tag >= openbus::app::benchmarkGpuPassCount) {
        throw std::out_of_range("Diligent GPU pass timing tag is invalid");
    }
    if (!impl_->asyncGpuPassTimingEnabled || !supportsGpuFrameTiming()) {
        return false;
    }
    ++impl_->asyncGpuPassAttempts[tag];
    const bool started = tryBeginAsyncGpuFrameTiming(tag, false);
    impl_->asyncGpuPassDropped[tag] += started ? 0 : 1;
    return started;
}

void DiligentFrameRenderer::endAsyncGpuPassTiming() {
    endAsyncGpuFrameTiming();
}

bool DiligentFrameRenderer::cancelAsyncGpuPassTiming() noexcept {
    return cancelAsyncGpuFrameTiming();
}

openbus::app::BenchmarkGpuPassTimingCounts
DiligentFrameRenderer::asyncGpuPassTimingCounts(openbus::app::BenchmarkGpuPass pass) const {
    const std::size_t tag = static_cast<std::size_t>(pass);
    if (tag >= openbus::app::benchmarkGpuPassCount) {
        throw std::out_of_range("Diligent GPU pass timing tag is invalid");
    }
    const std::size_t pending = static_cast<std::size_t>(
        std::count_if(impl_->asyncDurationSlots.begin(), impl_->asyncDurationSlots.end(),
                      [tag](const auto& slot) { return slot.pending && slot.tag == tag; }));
    return {impl_->asyncGpuPassAttempts[tag], impl_->asyncGpuPassDropped[tag], pending};
}

void DiligentFrameRenderer::beginGpuFrameTiming() {
    if (!supportsGpuFrameTiming()) {
        throw std::runtime_error("Diligent duration queries are unavailable on this device");
    }
    if (impl_->benchmarkDurationQueryActive || impl_->benchmarkDurationQueryPending ||
        impl_->activeAsyncDurationSlot || pendingAsyncGpuFrameTimings() != 0) {
        throw std::logic_error("A Diligent GPU frame-timing query is already active or pending");
    }
    if (!impl_->benchmarkDurationQuery) {
        const Diligent::QueryDesc description{Diligent::QUERY_TYPE_DURATION};
        device().CreateQuery(description, &impl_->benchmarkDurationQuery);
        if (!impl_->benchmarkDurationQuery) {
            throw std::runtime_error("Could not create a Diligent GPU duration query");
        }
    }
    immediateContext().BeginQuery(impl_->benchmarkDurationQuery);
    impl_->benchmarkDurationQueryActive = true;
}

void DiligentFrameRenderer::endGpuFrameTiming() {
    if (!impl_->benchmarkDurationQueryActive) {
        throw std::logic_error("No Diligent GPU frame-timing query is active");
    }
    immediateContext().EndQuery(impl_->benchmarkDurationQuery);
    impl_->benchmarkDurationQueryActive = false;
    impl_->benchmarkDurationQueryPending = true;
}

double DiligentFrameRenderer::consumeGpuFrameTimeMilliseconds() {
    if (!impl_->benchmarkDurationQueryPending) {
        throw std::logic_error("No Diligent GPU frame-timing result is pending");
    }
    immediateContext().WaitForIdle();
    Diligent::QueryDataDuration result{};
    if (!impl_->benchmarkDurationQuery->GetData(&result, sizeof(result), true)) {
        throw std::runtime_error("Diligent GPU duration query did not produce a result");
    }
    if (result.Frequency == 0) {
        throw std::runtime_error("Diligent GPU duration query returned a zero frequency");
    }
    impl_->benchmarkDurationQueryPending = false;
    return static_cast<double>(result.Duration) * 1000.0 / static_cast<double>(result.Frequency);
}

bool DiligentFrameRenderer::tryBeginAsyncGpuFrameTiming(std::size_t tag, bool endBeforePresent) {
    if (!supportsGpuFrameTiming()) {
        throw std::runtime_error("Diligent duration queries are unavailable on this device");
    }
    if (impl_->benchmarkDurationQueryActive || impl_->benchmarkDurationQueryPending ||
        impl_->activeAsyncDurationSlot) {
        throw std::logic_error("A Diligent GPU frame-timing query is already active or pending");
    }
    auto& slots = impl_->asyncDurationSlots;
    for (std::size_t offset = 0; offset < slots.size(); ++offset) {
        const std::size_t index = (impl_->nextAsyncDurationSlot + offset) % slots.size();
        auto& slot = slots[index];
        if (slot.pending) {
            continue;
        }
        if (!slot.query) {
            const Diligent::QueryDesc description{Diligent::QUERY_TYPE_DURATION};
            device().CreateQuery(description, &slot.query);
            if (!slot.query) {
                throw std::runtime_error("Could not create a Diligent GPU duration query");
            }
        }
        slot.tag = tag;
        slot.discard = false;
        impl_->lastAsyncDurationCancelled = false;
        immediateContext().BeginQuery(slot.query);
        impl_->activeAsyncDurationSlot = index;
        impl_->endAsyncDurationBeforePresent = endBeforePresent;
        impl_->nextAsyncDurationSlot = (index + 1) % slots.size();
        return true;
    }
    return false;
}

void DiligentFrameRenderer::endAsyncGpuFrameTiming() {
    if (!impl_->activeAsyncDurationSlot) {
        throw std::logic_error("No asynchronous Diligent GPU frame-timing query is active");
    }
    auto& slot = impl_->asyncDurationSlots[*impl_->activeAsyncDurationSlot];
    immediateContext().EndQuery(slot.query);
    slot.pending = true;
    impl_->activeAsyncDurationSlot.reset();
    impl_->endAsyncDurationBeforePresent = false;
}

bool DiligentFrameRenderer::cancelAsyncGpuFrameTiming() noexcept {
    if (!impl_ || !impl_->activeAsyncDurationSlot) {
        return false;
    }
    auto& slot = impl_->asyncDurationSlots[*impl_->activeAsyncDurationSlot];
    immediateContext().EndQuery(slot.query);
    slot.pending = true;
    slot.discard = true;
    impl_->lastAsyncDurationCancelled = true;
    impl_->activeAsyncDurationSlot.reset();
    impl_->endAsyncDurationBeforePresent = false;
    immediateContext().Flush();
    return true;
}

bool DiligentFrameRenderer::finishAsyncGpuFrameTiming() noexcept {
    cancelAsyncGpuFrameTiming();
    return !impl_->lastAsyncDurationCancelled;
}

std::vector<std::pair<std::size_t, double>> DiligentFrameRenderer::collectAsyncGpuFrameTimings() {
    std::vector<std::pair<std::size_t, double>> samples;
    for (auto& slot : impl_->asyncDurationSlots) {
        if (!slot.pending) {
            continue;
        }
        Diligent::QueryDataDuration result{};
        if (!slot.query->GetData(&result, sizeof(result), true)) {
            continue;
        }
        slot.pending = false;
        if (slot.discard) {
            slot.discard = false;
            continue;
        }
        if (result.Frequency == 0) {
            throw std::runtime_error("Diligent GPU duration query returned a zero frequency");
        }
        samples.emplace_back(slot.tag, static_cast<double>(result.Duration) * 1000.0 /
                                           static_cast<double>(result.Frequency));
    }
    return samples;
}

std::size_t DiligentFrameRenderer::pendingAsyncGpuFrameTimings() const noexcept {
    return static_cast<std::size_t>(std::count_if(impl_->asyncDurationSlots.begin(),
                                                  impl_->asyncDurationSlots.end(),
                                                  [](const auto& slot) { return slot.pending; }));
}

Diligent::Uint32 DiligentFrameRenderer::maximumAnisotropy() const noexcept {
    return impl_->scene.maximumAnisotropy();
}

Diligent::ITextureView& DiligentFrameRenderer::fallbackTexture() const {
    return impl_->fallbackTexture->shaderResourceView();
}

DiligentShadowMapArray&
DiligentFrameRenderer::configureSpotlightShadowMaps(Diligent::Uint32 resolution,
                                                    Diligent::Uint32 capacity) {
    if (impl_->sceneActive) {
        throw std::logic_error(
            "Cannot configure Diligent spotlight shadow maps during scene drawing");
    }
    if (impl_->spotlightShadowMaps && impl_->spotlightShadowMaps->resolution() == resolution &&
        impl_->spotlightShadowMaps->capacity() == capacity) {
        return *impl_->spotlightShadowMaps;
    }
    auto shadowMaps =
        std::make_unique<DiligentShadowMapArray>(impl_->frame.device(), resolution, capacity);
    impl_->spotlightShadowMaps = std::move(shadowMaps);
    return *impl_->spotlightShadowMaps;
}

DiligentShadowMapArray&
DiligentFrameRenderer::configureDirectionalShadowMaps(Diligent::Uint32 resolution) {
    if (impl_->sceneActive) {
        throw std::logic_error(
            "Cannot configure Diligent directional shadow maps during scene drawing");
    }
    if (impl_->directionalShadowMaps && impl_->directionalShadowBuildMaps &&
        impl_->directionalShadowMaps->resolution() == resolution &&
        impl_->directionalShadowBuildMaps->resolution() == resolution &&
        impl_->directionalShadowMaps->capacity() == DIRECTIONAL_SHADOW_CASCADE_COUNT &&
        impl_->directionalShadowBuildMaps->capacity() == DIRECTIONAL_SHADOW_CASCADE_COUNT) {
        return *impl_->directionalShadowMaps;
    }
    auto activeShadowMaps = std::make_unique<DiligentShadowMapArray>(
        impl_->frame.device(), resolution,
        static_cast<Diligent::Uint32>(DIRECTIONAL_SHADOW_CASCADE_COUNT));
    auto buildShadowMaps = std::make_unique<DiligentShadowMapArray>(
        impl_->frame.device(), resolution,
        static_cast<Diligent::Uint32>(DIRECTIONAL_SHADOW_CASCADE_COUNT));
    impl_->directionalShadowMaps = std::move(activeShadowMaps);
    impl_->directionalShadowBuildMaps = std::move(buildShadowMaps);
    return *impl_->directionalShadowMaps;
}

void DiligentFrameRenderer::publishDirectionalShadowMaps() {
    if (impl_->sceneActive) {
        throw std::logic_error(
            "Cannot publish Diligent directional shadow maps during scene drawing");
    }
    if (!impl_->directionalShadowMaps || !impl_->directionalShadowBuildMaps) {
        throw std::logic_error("Diligent directional shadow maps are not configured");
    }
    std::swap(impl_->directionalShadowMaps, impl_->directionalShadowBuildMaps);
}

bool DiligentFrameRenderer::directionalShadowsEnabled() const noexcept {
    return impl_->directionalShadowsEnabled;
}

DiligentShadowMapArray* DiligentFrameRenderer::spotlightShadowMaps() noexcept {
    return impl_->spotlightShadowMaps.get();
}

const DiligentShadowMapArray* DiligentFrameRenderer::spotlightShadowMaps() const noexcept {
    return impl_->spotlightShadowMaps.get();
}

DiligentShadowMapArray* DiligentFrameRenderer::directionalShadowMaps() noexcept {
    return impl_->directionalShadowMaps.get();
}

const DiligentShadowMapArray* DiligentFrameRenderer::directionalShadowMaps() const noexcept {
    return impl_->directionalShadowMaps.get();
}

void DiligentFrameRenderer::configureReflectionTargets(std::span<const Diligent::Uint32> sizes,
                                                       std::uint64_t frameInterval,
                                                       double maximumFrameRate, bool stagger) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot configure Diligent reflection targets during scene drawing");
    }
    if (frameInterval == 0 || (stagger && frameInterval != 2) || !std::isfinite(maximumFrameRate) ||
        maximumFrameRate < 0.0 || maximumFrameRate > 1000.0) {
        throw std::invalid_argument("Diligent reflection scheduling options are invalid");
    }
    impl_->reflectionFrameInterval = frameInterval;
    impl_->reflectionMaximumFrameRate = maximumFrameRate;
    impl_->staggerReflectionUpdates = stagger;
    openbus::rendering::TraceScope comparisonTrace(
        "render", "DiligentFrameRenderer.configureReflectionTargets.compareSizes");
    const bool sizesUnchanged =
        sizes.size() == impl_->reflectionPasses.size() &&
        std::equal(sizes.begin(), sizes.end(), impl_->reflectionPasses.begin(),
                   [](Diligent::Uint32 size, const Impl::ReflectionPassResources& resources) {
                       return size == resources.target->size();
                   });
    comparisonTrace.finish();
    const bool hasRetiredTargets =
        std::any_of(impl_->reflectionPasses.begin(), impl_->reflectionPasses.end(),
                    [](const Impl::ReflectionPassResources& resources) {
                        return resources.targetHasRendered && resources.previousTarget != nullptr;
                    });
    if (sizesUnchanged && !hasRetiredTargets) {
        return;
    }
    if (sizesUnchanged) {
        impl_->frame.immediateContext().WaitForIdle();
        for (auto& resources : impl_->reflectionPasses) {
            if (resources.targetHasRendered) {
                resources.previousTarget.reset();
            }
        }
        return;
    }

    openbus::rendering::TraceScope preparationTrace(
        "render", "DiligentFrameRenderer.configureReflectionTargets.prepareReplacements");
    std::vector<bool> unchanged(sizes.size(), false);
    for (std::size_t index = 0; index < std::min(sizes.size(), impl_->reflectionPasses.size());
         ++index) {
        unchanged[index] = sizes[index] == impl_->reflectionPasses[index].target->size();
    }

    std::vector<Impl::ReflectionPassResources> replacement(sizes.size());
    openbus::rendering::TraceScope allocationTrace(
        "render", "DiligentFrameRenderer.configureReflectionTargets.allocateChangedTargets");
    for (std::size_t index = 0; index < sizes.size(); ++index) {
        if (unchanged[index]) {
            continue;
        }
        openbus::rendering::TraceScope targetAllocationTrace(
            "render", "DiligentFrameRenderer.configureReflectionTargets.allocateChangedTarget");
        Impl::ReflectionPassResources& resources = replacement[index];
        resources.target = std::make_unique<DiligentReflectionTarget>(
            impl_->frame.device(), sizes[index], Diligent::TEX_FORMAT_RGBA8_UNORM,
            Diligent::TEX_FORMAT_D32_FLOAT);
        resources.meshes = std::make_unique<DiligentTexturedMeshRenderer>(
            impl_->frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM,
            Diligent::TEX_FORMAT_D32_FLOAT);
    }
    allocationTrace.finish();
    preparationTrace.finish();

    bool releasesExistingResources = false;
    for (std::size_t index = 0; index < impl_->reflectionPasses.size(); ++index) {
        if (index >= unchanged.size() || !unchanged[index]) {
            releasesExistingResources = true;
            break;
        }
    }
    if (releasesExistingResources || hasRetiredTargets) {
        openbus::rendering::TraceScope waitTrace(
            "render", "DiligentFrameRenderer.configureReflectionTargets.waitForIdle");
        impl_->frame.immediateContext().WaitForIdle();
        waitTrace.finish();
    }
    for (std::size_t index = 0; index < impl_->reflectionPasses.size(); ++index) {
        if (index >= unchanged.size() || !unchanged[index]) {
            const Impl::ReflectionPassResources& resources = impl_->reflectionPasses[index];
            if (resources.debugTextureId.has_value()) {
                impl_->gui.unregisterTexture(*resources.debugTextureId);
            }
        }
    }
    for (std::size_t index = 0; index < unchanged.size(); ++index) {
        if (index < impl_->reflectionPasses.size() &&
            impl_->reflectionPasses[index].targetHasRendered) {
            impl_->reflectionPasses[index].previousTarget.reset();
        }
        if (unchanged[index]) {
            replacement[index] = std::move(impl_->reflectionPasses[index]);
        } else if (index < impl_->reflectionPasses.size()) {
            auto& previous = impl_->reflectionPasses[index];
            auto& next = replacement[index];
            next.lastRenderedFrame = previous.lastRenderedFrame;
            next.lastRenderedTime = previous.lastRenderedTime;
            next.hasRendered = previous.hasRendered;
            next.previousTarget = previous.targetHasRendered ? std::move(previous.target)
                                                             : std::move(previous.previousTarget);
        }
    }
    impl_->reflectionPasses = std::move(replacement);
}

const DiligentReflectionTarget& DiligentFrameRenderer::reflectionTarget(std::size_t index) const {
    if (index >= impl_->reflectionPasses.size()) {
        throw std::out_of_range("Diligent reflection target index is not configured");
    }
    const auto& resources = impl_->reflectionPasses[index];
    return !resources.targetHasRendered && resources.previousTarget ? *resources.previousTarget
                                                                    : *resources.target;
}

std::size_t DiligentFrameRenderer::reflectionTargetCount() const noexcept {
    return impl_->reflectionPasses.size();
}

ImTextureID DiligentFrameRenderer::reflectionDebugTextureId(std::size_t index) {
    if (index >= impl_->reflectionPasses.size()) {
        throw std::out_of_range("Diligent reflection target index is not configured");
    }
    Impl::ReflectionPassResources& resources = impl_->reflectionPasses[index];
    if (!resources.debugTextureId.has_value()) {
        resources.debugTextureId =
            impl_->gui.registerTexture(reflectionTarget(index).colorTexture());
    }
    return *resources.debugTextureId;
}

bool DiligentFrameRenderer::renderReflectionTarget(std::size_t index, std::uint64_t frameId,
                                                   bool needed, const ReflectionDrawCallback& draw,
                                                   const std::array<float, 4>& clearColor,
                                                   bool forceRefresh, bool prioritizeRefresh) {
    impl_->requireActiveScene("Reflection pass");
    if (impl_->reflectionPassActive) {
        throw std::logic_error("Diligent reflection passes cannot be nested");
    }
    if (index >= impl_->reflectionPasses.size()) {
        throw std::out_of_range("Diligent reflection target index is not configured");
    }
    if (!draw) {
        throw std::invalid_argument("Diligent reflection pass requires a draw callback");
    }
    if (frameId != impl_->scene.frameData().frameId ||
        !std::all_of(clearColor.begin(), clearColor.end(),
                     [](float value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent reflection frame or clear color is invalid");
    }

    auto& resources = impl_->reflectionPasses[index];
    if (resources.hasRendered && frameId < resources.lastRenderedFrame) {
        throw std::invalid_argument("Diligent reflection frame identifier moved backwards");
    }
    if (!needed) {
        return false;
    }
    const auto renderStart = std::chrono::steady_clock::now();
    if (resources.hasRendered && !forceRefresh) {
        if (impl_->staggerReflectionUpdates && !prioritizeRefresh && frameId % 2 != index % 2) {
            return false;
        }
        if (frameId - resources.lastRenderedFrame < impl_->reflectionFrameInterval) {
            return false;
        }
        if (impl_->reflectionMaximumFrameRate > 0.0 &&
            std::chrono::duration<double>(renderStart - resources.lastRenderedTime).count() <
                1.0 / impl_->reflectionMaximumFrameRate) {
            return false;
        }
    }

    Diligent::IDeviceContext& context = impl_->frame.immediateContext();
    DiligentTexturedMeshRenderer& meshes = *resources.meshes;
    meshes.setPointLights(context, {});
    meshes.setSpotLights(context, {});
    meshes.setSpotlightShadowMapView(nullptr);
    if (impl_->defaultAnisotropy != 0) {
        meshes.setDefaultAnisotropy(impl_->defaultAnisotropy);
    }

    resources.target->clear(context, clearColor);
    impl_->reflectionPassActive = true;
    const auto restoreSceneTarget = [&] {
        try {
            impl_->scene.targets().bind(context);
            const auto width = impl_->scene.targets().width();
            const auto height = impl_->scene.targets().height();
            const Diligent::Viewport viewport{
                0.0F, 0.0F, static_cast<float>(width), static_cast<float>(height), 0.0F, 1.0F};
            context.SetViewports(1, &viewport, width, height);
        } catch (...) {
            impl_->reflectionPassActive = false;
            throw;
        }
        impl_->reflectionPassActive = false;
    };
    try {
        draw(*resources.target, meshes);
    } catch (...) {
        const std::exception_ptr drawError = std::current_exception();
        restoreSceneTarget();
        std::rethrow_exception(drawError);
    }
    restoreSceneTarget();
    if (!resources.targetHasRendered) {
        if (resources.debugTextureId.has_value()) {
            impl_->gui.unregisterTexture(*resources.debugTextureId);
            resources.debugTextureId.reset();
        }
        static const bool benchmark =
            parseEnabledFlag(openbus::getEnvironment("OPENBUS_BENCHMARK"));
        if (benchmark) {
            Logger::Marker("BENCHMARK_REFLECTION_PUBLISHED frame=" + std::to_string(frameId) +
                           " index=" + std::to_string(index) +
                           " size=" + std::to_string(resources.target->size()));
        }
    }
    resources.lastRenderedFrame = frameId;
    resources.lastRenderedTime = renderStart;
    resources.hasRendered = true;
    resources.targetHasRendered = true;
    return true;
}

DiligentTexturedMeshRenderer& DiligentFrameRenderer::meshes() {
    impl_->requireActiveScene("Mesh access");
    return impl_->scene.meshes();
}

void DiligentFrameRenderer::drawPrimitives(std::span<const PrimitiveVertex> vertices,
                                           const Matrix4& modelViewProjection,
                                           const Matrix4& modelView) {
    impl_->requireActiveScene("Primitive draw");
    impl_->primitives->draw(impl_->frame.immediateContext(), vertices, modelViewProjection,
                            modelView);
}

std::size_t DiligentFrameRenderer::drawOpaqueSpotlightShadowLayer(
    Diligent::Uint32 lightIndex, std::span<const DiligentShadowCaster> casters) {
    impl_->requireActiveScene("Spotlight shadow pass");
    if (!impl_->spotlightShadowMaps) {
        throw std::logic_error("Diligent spotlight shadow maps are not configured");
    }
    return impl_->scene.meshes().drawOpaqueShadowLayer(
        impl_->frame.immediateContext(), impl_->scene.targets(), *impl_->spotlightShadowMaps,
        lightIndex, casters);
}

std::size_t DiligentFrameRenderer::drawOpaqueDirectionalShadowLayer(
    Diligent::Uint32 cascadeIndex, std::span<const DiligentShadowCaster> casters, bool clearLayer) {
    impl_->requireActiveScene("Directional shadow pass");
    if (!impl_->directionalShadowBuildMaps) {
        throw std::logic_error("Diligent directional shadow maps are not configured");
    }
    return impl_->scene.meshes().drawOpaqueShadowLayer(
        impl_->frame.immediateContext(), impl_->scene.targets(), *impl_->directionalShadowBuildMaps,
        cascadeIndex, casters, true, clearLayer);
}

bool DiligentFrameRenderer::drawWeatherClouds(std::optional<WeatherCloudType> type,
                                              std::optional<double> baseAboveGroundMeters,
                                              std::optional<double> windDirectionDegrees,
                                              std::optional<double> windSpeedMetersPerSecond,
                                              std::optional<double> brightness,
                                              double groundHeightMeters, double simulationSeconds) {
    impl_->requireActiveScene("Weather cloud draw");
    if (!impl_->activeEnvironment) {
        throw std::logic_error("Diligent weather clouds require an active scene environment");
    }
    const MotionDataFrame& frame = impl_->scene.frameData();
    const auto& environment = *impl_->activeEnvironment;
    return impl_->weatherClouds->draw(
        impl_->frame.immediateContext(), frame.currentView, frame.currentProjection,
        environment.fog, environment.atmosphere, environment.sunDirection, impl_->weatherQuality,
        type, baseAboveGroundMeters, windDirectionDegrees, windSpeedMetersPerSecond, brightness,
        groundHeightMeters, simulationSeconds);
}

bool DiligentFrameRenderer::drawWeatherCloudsInReflection(
    const Matrix4& view, const Matrix4& projection, const DiligentSceneEnvironment& environment,
    std::optional<WeatherCloudType> type, std::optional<double> baseAboveGroundMeters,
    std::optional<double> windDirectionDegrees, std::optional<double> windSpeedMetersPerSecond,
    std::optional<double> brightness, double groundHeightMeters, double simulationSeconds) {
    impl_->requireActiveScene("Reflection weather cloud draw");
    if (!impl_->reflectionPassActive) {
        throw std::logic_error("Reflection weather clouds require an active reflection target");
    }
    // Reflections are small and blurred; High's extra samples are not visible there.
    const DiligentWeatherQuality quality =
        std::min(impl_->weatherQuality, DiligentWeatherQuality::Medium);
    return impl_->reflectionWeatherClouds->draw(
        impl_->frame.immediateContext(), view, projection, environment.fog, environment.atmosphere,
        environment.sunDirection, quality, type, baseAboveGroundMeters, windDirectionDegrees,
        windSpeedMetersPerSecond, brightness, groundHeightMeters, simulationSeconds);
}

bool DiligentFrameRenderer::drawWeatherPrecipitation(int type, double rate,
                                                     double simulationSeconds,
                                                     std::optional<double> windDirectionDegrees,
                                                     std::optional<double> windSpeedMetersPerSecond,
                                                     std::optional<double> brightness) {
    impl_->requireActiveScene("Weather precipitation draw");
    if (!impl_->activeEnvironment) {
        throw std::logic_error("Diligent precipitation requires an active scene environment");
    }
    const MotionDataFrame& frame = impl_->scene.frameData();
    return impl_->weatherPrecipitation->draw(
        impl_->frame.immediateContext(), frame.currentView, frame.currentProjection,
        static_cast<Diligent::Uint32>(frame.width), static_cast<Diligent::Uint32>(frame.height),
        impl_->activeEnvironment->fog, impl_->activeEnvironment->atmosphere, impl_->weatherQuality,
        type, rate, simulationSeconds, windDirectionDegrees, windSpeedMetersPerSecond, brightness);
}

DiligentHumanPoseHistory& DiligentFrameRenderer::humanPoseHistory() {
    impl_->requireActiveScene("Human pose history access");
    return impl_->humanPoseHistory;
}

void DiligentFrameRenderer::setMapLights(std::span<const MapPointLight> activeLights,
                                         const Matrix4& view,
                                         const std::array<double, 3>& cameraWorldPosition,
                                         double strength, std::size_t maximumLights) {
    impl_->requireActiveScene("Map-light update");
    const std::vector<DiligentPointLight> lights = buildDiligentMapPointLights(
        activeLights, view, cameraWorldPosition, strength, maximumLights);
    impl_->scene.meshes().setPointLights(impl_->frame.immediateContext(), lights);
}

void DiligentFrameRenderer::setSpotLights(std::span<const DiligentSpotLight> activeLights) {
    impl_->requireActiveScene("Spotlight update");
    if (std::any_of(activeLights.begin(), activeLights.end(), [&](const auto& light) {
            return light.shadowValid &&
                   (impl_->spotlightShadowMaps == nullptr ||
                    light.shadowMapIndex >= impl_->spotlightShadowMaps->capacity());
        })) {
        throw std::invalid_argument("Diligent spotlight refers to an unavailable shadow-map layer");
    }
    auto& meshes = impl_->scene.meshes();
    meshes.setSpotlightShadowMapView(impl_->spotlightShadowMaps != nullptr
                                         ? &impl_->spotlightShadowMaps->shaderResourceView()
                                         : nullptr);
    meshes.setSpotLights(impl_->frame.immediateContext(), activeLights);
}

void DiligentFrameRenderer::setSpotLightsWithShadows(
    std::span<const DiligentSpotLight> activeLights,
    std::span<const DiligentSpotlightShadowBinding> shadowBindings, const Matrix4& cameraView,
    float minimumNdcZ) {
    impl_->requireActiveScene("Shadowed spotlight update");
    std::vector<DiligentSpotLight> lights(activeLights.begin(), activeLights.end());
    applyDiligentSpotlightShadowBindings(lights, shadowBindings, cameraView, minimumNdcZ);
    setSpotLights(lights);
}

void DiligentFrameRenderer::setVehicleSpotLights(std::span<const VehicleSpotlight> viewSpaceLights,
                                                 std::size_t maximumLights) {
    impl_->requireActiveScene("Vehicle spotlight update");
    const std::vector<DiligentSpotLight> lights =
        openbus::app::vehicle::makeDiligentVehicleSpotLights(viewSpaceLights, maximumLights);
    setSpotLights(lights);
}

void DiligentFrameRenderer::setVehicleSpotLightsWithShadows(
    std::span<const VehicleSpotlight> viewSpaceLights,
    std::span<const DiligentSpotlightShadowBinding> shadowBindings, const Matrix4& cameraView,
    std::size_t maximumLights, float minimumNdcZ) {
    impl_->requireActiveScene("Shadowed vehicle spotlight update");
    const std::vector<DiligentSpotLight> lights =
        openbus::app::vehicle::makeDiligentVehicleSpotLights(viewSpaceLights, maximumLights);
    setSpotLightsWithShadows(lights, shadowBindings, cameraView, minimumNdcZ);
}

bool DiligentFrameRenderer::requestSceneryAsset(const std::filesystem::path& configPath,
                                                const std::filesystem::path& omsiRoot) {
    return impl_->sceneryAssets.request(configPath, omsiRoot);
}

bool DiligentFrameRenderer::requestSeasonalSceneryTexture(
    const std::filesystem::path& texturePath) {
    return impl_->sceneryAssets.requestSeasonalTexture(texturePath);
}

const DiligentSceneryAsset*
DiligentFrameRenderer::sceneryAsset(const std::filesystem::path& configPath,
                                    const std::filesystem::path& omsiRoot) const {
    return impl_->sceneryAssets.find(configPath, omsiRoot);
}

const DiligentTexture2D*
DiligentFrameRenderer::seasonalSceneryTexture(const std::filesystem::path& texturePath) const {
    return impl_->sceneryAssets.seasonalTexture(texturePath);
}

const std::filesystem::path& DiligentFrameRenderer::resolveMapSceneryFreeTexturePath(
    std::uint64_t motionObjectId, std::size_t batchIndex,
    const std::filesystem::path& textureObjectRoot, const std::filesystem::path& textureModelRoot,
    const std::filesystem::path& omsiRoot, std::string_view textureName,
    std::string_view* retentionKey) {
    if (motionObjectId == 0) {
        throw std::invalid_argument("Map scenery free textures require a stable object ID");
    }
    if (textureName.empty()) {
        if (retentionKey != nullptr) {
            *retentionKey = {};
        }
        const auto record = impl_->mapSceneryRuntimeTextures.find(motionObjectId);
        if (record != impl_->mapSceneryRuntimeTextures.end()) {
            record->second.freeTexturePaths.erase(batchIndex);
        }
        static const std::filesystem::path emptyPath;
        return emptyPath;
    }

    Impl::MapSceneryRuntimeTextureRecord& record = impl_->mapSceneryRuntimeTextures[motionObjectId];
    auto selection = record.freeTexturePaths.find(batchIndex);
    if (selection != record.freeTexturePaths.end() &&
        std::string_view(selection->second.name) == textureName &&
        selection->second.rawObjectRoot == textureObjectRoot &&
        selection->second.rawModelRoot == textureModelRoot &&
        selection->second.rawOmsiRoot == omsiRoot) {
        if (retentionKey != nullptr) {
            *retentionKey = selection->second.retentionKey;
        }
        return selection->second.resolvedPath;
    }

    const std::string ownedTextureName(textureName);
    const std::filesystem::path normalizedObjectRoot = textureObjectRoot.lexically_normal();
    const std::filesystem::path normalizedModelRoot = textureModelRoot.lexically_normal();
    const std::filesystem::path normalizedOmsiRoot = omsiRoot.lexically_normal();
    Impl::MapSceneryRuntimeTextureRecord::FreeTexturePath resolved;
    resolved.name = ownedTextureName;
    resolved.rawObjectRoot = textureObjectRoot;
    resolved.rawModelRoot = textureModelRoot;
    resolved.rawOmsiRoot = omsiRoot;
    const Impl::FreeTexturePathKey sharedKey{normalizedObjectRoot, normalizedModelRoot,
                                             normalizedOmsiRoot, ownedTextureName};
    const auto sharedPath = impl_->resolvedMapSceneryFreeTexturePaths.find(sharedKey);
    if (sharedPath != impl_->resolvedMapSceneryFreeTexturePaths.end()) {
        resolved.resolvedPath = sharedPath->second;
    } else {
        resolved.resolvedPath = openbus::assets::findSceneryTexture(
            normalizedObjectRoot, normalizedModelRoot, normalizedOmsiRoot, ownedTextureName);
        if (impl_->resolvedMapSceneryFreeTexturePaths.size() >= 4096) {
            impl_->resolvedMapSceneryFreeTexturePaths.clear();
        }
        impl_->resolvedMapSceneryFreeTexturePaths.emplace(sharedKey, resolved.resolvedPath);
    }
    if (!resolved.resolvedPath.empty()) {
        resolved.retentionKey = openbus::pathToUtf8(resolved.resolvedPath.lexically_normal());
#if defined(_WIN32) || defined(WIN32)
        std::transform(resolved.retentionKey.begin(), resolved.retentionKey.end(),
                       resolved.retentionKey.begin(), [](unsigned char character) {
                           return static_cast<char>(std::tolower(character));
                       });
#endif
    }
    const auto resolvedSelection =
        record.freeTexturePaths.insert_or_assign(batchIndex, std::move(resolved)).first;
    if (retentionKey != nullptr) {
        *retentionKey = resolvedSelection->second.retentionKey;
    }
    return resolvedSelection->second.resolvedPath;
}

bool DiligentFrameRenderer::mapSceneryFreeTextureSelectionsCurrent(
    std::uint64_t motionObjectId, const Variables& variables,
    const std::filesystem::path& configPath) const {
    const auto record = impl_->mapSceneryRuntimeTextures.find(motionObjectId);
    return record != impl_->mapSceneryRuntimeTextures.end() &&
           record->second.hasFreeTextureVariableRevision &&
           record->second.freeTextureConfigPath == configPath &&
           record->second.freeTextureVariableIdentity == variables.stringIdentity() &&
           record->second.freeTextureVariableRevision == variables.stringRevision();
}

void DiligentFrameRenderer::markMapSceneryFreeTextureSelectionsCurrent(
    std::uint64_t motionObjectId, const Variables& variables,
    const std::filesystem::path& configPath) {
    auto& record = impl_->mapSceneryRuntimeTextures[motionObjectId];
    record.freeTextureVariableIdentity = variables.stringIdentity();
    record.freeTextureVariableRevision = variables.stringRevision();
    record.freeTextureConfigPath = configPath;
    record.hasFreeTextureVariableRevision = true;
}

const std::filesystem::path& DiligentFrameRenderer::cachedMapSceneryFreeTexturePath(
    std::uint64_t motionObjectId, std::size_t batchIndex,
    std::string_view* retentionKey) const noexcept {
    const auto record = impl_->mapSceneryRuntimeTextures.find(motionObjectId);
    if (record != impl_->mapSceneryRuntimeTextures.end()) {
        const auto selection = record->second.freeTexturePaths.find(batchIndex);
        if (selection != record->second.freeTexturePaths.end()) {
            if (retentionKey != nullptr) {
                *retentionKey = selection->second.retentionKey;
            }
            return selection->second.resolvedPath;
        }
    }
    if (retentionKey != nullptr) {
        *retentionKey = {};
    }
    static const std::filesystem::path emptyPath;
    return emptyPath;
}

bool DiligentFrameRenderer::synchronizeMapSceneryRuntimeTextures(
    std::uint64_t motionObjectId, const DiligentSceneryAsset& asset, ScriptRuntime* scripts,
    const Variables* variables, const std::filesystem::path& omsiRoot,
    std::vector<Diligent::ITextureView*>& dynamicBatchTextures,
    std::vector<Diligent::ITextureView*>& textBatchTextures,
    std::span<const std::uint8_t> visibleBatchMask) {
    impl_->requireActiveScene("Map scenery runtime texture update");
    if (motionObjectId == 0) {
        throw std::invalid_argument("Map scenery runtime textures require a stable object ID");
    }

    dynamicBatchTextures.clear();
    textBatchTextures.clear();
    const auto batches = asset.batches();
    if (!visibleBatchMask.empty() && visibleBatchMask.size() != batches.size()) {
        throw std::invalid_argument(
            "Map scenery runtime texture visibility mask does not match the asset");
    }
    bool usesScriptTextures = false;
    bool usesFreeTextureVariables = false;
    for (std::size_t index = 0; index < batches.size(); ++index) {
        if (!visibleBatchMask.empty() && visibleBatchMask[index] == 0U) {
            continue;
        }
        const openbus::map::MapSceneryBatch& source = batches[index].source.batch;
        usesScriptTextures =
            usesScriptTextures || source.scriptTextureIndex >= 0 || source.textTextureIndex >= 0;
        usesFreeTextureVariables = usesFreeTextureVariables || !source.freeTextureVariable.empty();
    }
    const bool usesRuntimeTextures = usesScriptTextures || usesFreeTextureVariables;
    if (!usesRuntimeTextures) {
        return true;
    }
    if (usesScriptTextures && scripts == nullptr) {
        return false;
    }

    Impl::MapSceneryRuntimeTextureRecord* record = nullptr;
    if (usesScriptTextures) {
        Impl::MapSceneryRuntimeTextureRecord& runtimeRecord =
            impl_->mapSceneryRuntimeTextures[motionObjectId];
        if (runtimeRecord.scriptRuntime != scripts) {
            runtimeRecord.textures.clear();
            runtimeRecord.scriptRuntime = scripts;
        }
        record = &runtimeRecord;
    }

    dynamicBatchTextures.assign(batches.size(), nullptr);
    textBatchTextures.assign(batches.size(), nullptr);
    const auto clearOutputTextures = [&] {
        dynamicBatchTextures.clear();
        textBatchTextures.clear();
    };
    bool hasDynamicTextures = false;
    bool hasTextTextures = false;
    const auto synchronizeSlot = [&](openbus::app::DiligentScriptTextureKind kind, int index) {
        const auto key = std::pair{kind, index};
        auto texture = record->textures.find(key);
        if (texture == record->textures.end()) {
            texture = record->textures
                          .emplace(key, std::make_unique<openbus::app::DiligentScriptTexture>(
                                            impl_->frame.device(), kind, index))
                          .first;
        }
        openbus::app::DiligentScriptTexture& scriptTexture = *texture->second;
        const bool synchronized =
            scriptTexture.synchronize(*scripts, impl_->frame.immediateContext());
        if (!synchronized && !scriptTexture.texture().initialized()) {
            return static_cast<Diligent::ITextureView*>(nullptr);
        }
        return scriptTexture.texture().shaderResourceView();
    };

    for (std::size_t index = 0; index < batches.size(); ++index) {
        if (!visibleBatchMask.empty() && visibleBatchMask[index] == 0U) {
            continue;
        }
        const openbus::map::MapSceneryBatch& source = batches[index].source.batch;
        if (source.scriptTextureIndex >= 0) {
            hasDynamicTextures = true;
            dynamicBatchTextures[index] = synchronizeSlot(
                openbus::app::DiligentScriptTextureKind::Script, source.scriptTextureIndex);
            if (dynamicBatchTextures[index] == nullptr) {
                clearOutputTextures();
                return false;
            }
        } else if (!source.freeTextureVariable.empty()) {
            hasDynamicTextures = true;
            const std::string_view selectedTexture =
                variables == nullptr ? std::string_view{}
                                     : variables->getStringView(source.freeTextureVariable);
            if (!selectedTexture.empty()) {
                const std::filesystem::path& texturePath = resolveMapSceneryFreeTexturePath(
                    motionObjectId, index, source.textureObjectRoot, source.textureModelRoot,
                    omsiRoot, selectedTexture);
                if (!texturePath.empty()) {
                    const DiligentTexture2D* texture =
                        impl_->sceneryAssets.seasonalTexture(texturePath);
                    if (texture != nullptr) {
                        dynamicBatchTextures[index] = &texture->shaderResourceView();
                    }
                }
            }
            if (dynamicBatchTextures[index] == nullptr &&
                batches[index].textures.freeTexture != nullptr) {
                dynamicBatchTextures[index] =
                    &batches[index].textures.freeTexture->shaderResourceView();
            }
            if (dynamicBatchTextures[index] == nullptr) {
                clearOutputTextures();
                return false;
            }
        }
        if (source.textTextureIndex >= 0) {
            hasTextTextures = true;
            textBatchTextures[index] = synchronizeSlot(
                openbus::app::DiligentScriptTextureKind::Text, source.textTextureIndex);
            if (textBatchTextures[index] == nullptr) {
                clearOutputTextures();
                return false;
            }
        }
    }

    if (!hasDynamicTextures) {
        dynamicBatchTextures.clear();
    }
    if (!hasTextTextures) {
        textBatchTextures.clear();
    }
    return true;
}

std::size_t DiligentFrameRenderer::retainMapSceneryRuntimeTextures(
    std::span<const std::uint64_t> motionObjectIds) {
    if (impl_->sceneActive) {
        throw std::logic_error(
            "Cannot evict Diligent map scenery runtime textures during scene drawing");
    }
    if (impl_->hasRetainedMapSceneryRuntimeTextureIds &&
        motionObjectIds.size() == impl_->retainedMapSceneryRuntimeTextureIds.size() &&
        std::equal(motionObjectIds.begin(), motionObjectIds.end(),
                   impl_->retainedMapSceneryRuntimeTextureIds.begin())) {
        return 0;
    }
    std::unordered_set<std::uint64_t> retained;
    retained.reserve(motionObjectIds.size());
    for (const std::uint64_t objectId : motionObjectIds) {
        if (objectId == 0) {
            throw std::invalid_argument("Map scenery runtime texture IDs must be non-zero");
        }
        retained.insert(objectId);
    }

    std::size_t removed = 0;
    for (auto record = impl_->mapSceneryRuntimeTextures.begin();
         record != impl_->mapSceneryRuntimeTextures.end();) {
        if (!retained.contains(record->first)) {
            record = impl_->mapSceneryRuntimeTextures.erase(record);
            ++removed;
        } else {
            ++record;
        }
    }
    impl_->retainedMapSceneryRuntimeTextureIds.assign(motionObjectIds.begin(),
                                                      motionObjectIds.end());
    impl_->hasRetainedMapSceneryRuntimeTextureIds = true;
    return removed;
}

std::size_t DiligentFrameRenderer::publishReadySceneryAssets() {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot upload Diligent scenery assets during scene drawing");
    }
    return impl_->sceneryAssets.publishReady();
}

std::size_t DiligentFrameRenderer::remainingSceneryResourceCount() const noexcept {
    return impl_->sceneryAssets.remainingResourceCount();
}

std::size_t DiligentFrameRenderer::residentSceneryTextureBytes() const noexcept {
    return impl_->sceneryAssets.residentTextureBytes();
}

std::uint64_t DiligentFrameRenderer::sceneryTextureQualityRevision() const noexcept {
    return impl_->sceneryAssets.textureQualityRevision();
}

bool DiligentFrameRenderer::hasIncompleteSceneryResources() const noexcept {
    return impl_->sceneryAssets.hasIncompleteResources();
}

bool DiligentFrameRenderer::hasRetryableSceneryResources() const noexcept {
    return impl_->sceneryAssets.hasRetryableResources();
}

std::size_t DiligentFrameRenderer::retainSceneryAssets(
    std::span<const std::pair<std::filesystem::path, std::filesystem::path>> assets,
    std::span<const std::filesystem::path> seasonalTextures) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot evict Diligent scenery assets during scene drawing");
    }
    return impl_->sceneryAssets.retain(assets, seasonalTextures);
}

void DiligentFrameRenderer::configureMapSkyTexture(const openbus::map::MapDefinition& map,
                                                   const std::filesystem::path& omsiRoot) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot configure the Diligent map sky during scene drawing");
    }
    impl_->configureMapSkyBackground(map, omsiRoot);
}

std::size_t DiligentFrameRenderer::requestMapTileWindow(
    const openbus::map::MapDefinition& map, double worldX, double worldY, int radius,
    const std::filesystem::path& omsiRoot, std::size_t baseGroundTextureIndex,
    std::shared_ptr<const openbus::map::MapRoadConnectionIndex> roadConnections) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot update Diligent map tiles during scene drawing");
    }
    configureMapSkyTexture(map, omsiRoot);
    const std::filesystem::path mapRoot = map.rootPath.lexically_normal();
    const std::filesystem::path normalizedOmsiRoot = omsiRoot.lexically_normal();
    const int outerRadius =
        radius > (std::numeric_limits<int>::max)() - DILIGENT_DISTANT_TERRAIN_TILE_MARGIN
            ? (std::numeric_limits<int>::max)()
            : radius + DILIGENT_DISTANT_TERRAIN_TILE_MARGIN;
    const bool sourceChanged =
        !impl_->mapTiles || !impl_->mapCoordinates.has_value() ||
        impl_->mapCoordinates->tileSize != map.coordinates.tileSize ||
        impl_->mapCoordinates->worldCoordinates != map.coordinates.worldCoordinates ||
        impl_->mapRoot != mapRoot || impl_->omsiRoot != normalizedOmsiRoot;
    if (sourceChanged) {
        auto replacement = std::make_unique<DiligentMapTileSet>(
            impl_->frame.device(), map.coordinates, impl_->generateMipmaps, impl_->mapTextureScale);
        const std::size_t scheduled =
            replacement->requestTerrainWindow(map, worldX, worldY, radius, outerRadius, omsiRoot,
                                              baseGroundTextureIndex, std::move(roadConnections));
        impl_->mapTiles = std::move(replacement);
        impl_->pendingMapTiles.reset();
        impl_->mapTileQualityRefreshPending = false;
        impl_->mapCoordinates = map.coordinates;
        impl_->mapRoot = mapRoot;
        impl_->omsiRoot = normalizedOmsiRoot;
        return scheduled;
    }
    std::size_t scheduled = 0;
    if (impl_->mapTileQualityRefreshPending) {
        if (!impl_->pendingMapTiles) {
            impl_->pendingMapTiles = std::make_unique<DiligentMapTileSet>(
                impl_->frame.device(), map.coordinates, impl_->generateMipmaps,
                impl_->mapTextureScale);
        }
        scheduled += impl_->pendingMapTiles->requestTerrainWindow(
            map, worldX, worldY, radius, outerRadius, omsiRoot, baseGroundTextureIndex,
            roadConnections);
    }
    scheduled +=
        impl_->mapTiles->requestTerrainWindow(map, worldX, worldY, radius, outerRadius, omsiRoot,
                                              baseGroundTextureIndex, std::move(roadConnections));
    return scheduled;
}

std::size_t DiligentFrameRenderer::publishReadyMapTiles() {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot upload Diligent map tiles during scene drawing");
    }
    constexpr std::size_t maxPublicationsPerFrame = 1;
    std::size_t published =
        impl_->mapTiles ? impl_->mapTiles->publishReadyTerrainTiles(maxPublicationsPerFrame) : 0;
    if (impl_->pendingMapTiles) {
        if (published < maxPublicationsPerFrame) {
            published += impl_->pendingMapTiles->publishReadyTerrainTiles(maxPublicationsPerFrame -
                                                                          published);
        }
        if (impl_->pendingMapTiles->terrainWindowReady()) {
            impl_->mapTiles = std::move(impl_->pendingMapTiles);
            impl_->mapTileQualityRefreshPending = false;
        }
    }
    return published;
}

std::size_t DiligentFrameRenderer::removeInactiveMapTiles() {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot evict Diligent map tiles during scene drawing");
    }
    constexpr std::size_t maxRemovalsPerFrame = 1;
    std::size_t removed =
        impl_->mapTiles ? impl_->mapTiles->removeInactiveTiles(8, maxRemovalsPerFrame) : 0;
    if (impl_->pendingMapTiles && removed < maxRemovalsPerFrame) {
        removed += impl_->pendingMapTiles->removeInactiveTiles(8, maxRemovalsPerFrame - removed);
    }
    return removed;
}

const DiligentMapTileSet& DiligentFrameRenderer::mapTiles() const {
    impl_->requireActiveScene("Map tile access");
    if (!impl_->mapTiles) {
        throw std::logic_error("Diligent map tiles have not been requested");
    }
    return *impl_->mapTiles;
}

std::size_t DiligentFrameRenderer::drawMapTerrain(Diligent::ITextureView& fallbackTexture,
                                                  const Matrix4& viewProjection,
                                                  const DiligentMaterialState* materialOverride,
                                                  const DiligentLightingParameters& lighting,
                                                  const DiligentMotionParameters* motion,
                                                  const DiligentMapWeather* weather) {
    const DiligentMapTileSet& tiles = mapTiles();
    const MotionDataFrame* motionFrame =
        impl_->activeMotionHistory != nullptr ? &impl_->scene.frameData() : nullptr;
    return tiles.drawTerrain(impl_->scene.meshes(), impl_->frame.immediateContext(),
                             fallbackTexture, viewProjection, materialOverride, lighting, motion,
                             motionFrame, impl_->activeMotionHistory, weather);
}

std::size_t DiligentFrameRenderer::drawMapWater(Diligent::ITextureView& fallbackTexture,
                                                const Matrix4& viewProjection,
                                                const DiligentMaterialState* materialOverride,
                                                const DiligentLightingParameters& lighting,
                                                const DiligentMotionParameters* motion) {
    const DiligentMapTileSet& tiles = mapTiles();
    const MotionDataFrame* motionFrame =
        impl_->activeMotionHistory != nullptr ? &impl_->scene.frameData() : nullptr;
    return tiles.drawWater(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                           viewProjection, materialOverride, lighting, motion, motionFrame,
                           impl_->activeMotionHistory);
}

std::size_t DiligentFrameRenderer::drawMapRoads(DiligentMapRoadPass pass,
                                                Diligent::ITextureView& fallbackTexture,
                                                const Matrix4& viewProjection,
                                                const DiligentMaterialState* materialOverride,
                                                const DiligentLightingParameters& lighting,
                                                const DiligentMotionParameters* motion,
                                                const DiligentMapWeather* weather) {
    const DiligentMapTileSet& tiles = mapTiles();
    const MotionDataFrame* motionFrame =
        impl_->activeMotionHistory != nullptr ? &impl_->scene.frameData() : nullptr;
    return tiles.drawRoads(pass, impl_->scene.meshes(), impl_->frame.immediateContext(),
                           fallbackTexture, viewProjection, materialOverride, lighting, motion,
                           motionFrame, impl_->activeMotionHistory, weather);
}

bool DiligentFrameRenderer::drawSceneryBatch(const DiligentSceneryBatch& batch,
                                             DiligentSceneryPass pass,
                                             Diligent::ITextureView& fallbackTexture,
                                             const Matrix4& modelViewProjection,
                                             const DiligentSceneryOpaqueDraw& draw,
                                             const DiligentLightingParameters& lighting,
                                             const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Scenery batch draw");
    switch (pass) {
    case DiligentSceneryPass::Opaque:
        return batch.drawOpaque(impl_->scene.meshes(), impl_->frame.immediateContext(),
                                fallbackTexture, modelViewProjection, draw, lighting, motion);
    case DiligentSceneryPass::Transparent:
        return batch.drawTransparent(impl_->scene.meshes(), impl_->frame.immediateContext(),
                                     fallbackTexture, modelViewProjection, draw, lighting, motion);
    case DiligentSceneryPass::TransmapDepthPrepass:
        return batch.drawTransmapDepthPrepass(impl_->scene.meshes(),
                                              impl_->frame.immediateContext(), fallbackTexture,
                                              modelViewProjection, draw, lighting);
    }
    throw std::invalid_argument("Unknown Diligent scenery render pass");
}

bool DiligentFrameRenderer::drawSceneryBatchInstances(
    const DiligentSceneryBatch& batch, Diligent::ITextureView& fallbackTexture,
    std::span<const DiligentSceneryBatchInstance> instances, const DiligentSceneryOpaqueDraw& draw,
    std::uint64_t viewId, bool geometryHistoryValid, const DiligentLightingParameters& lighting) {
    impl_->requireActiveScene("Instanced scenery batch draw");
    if (instances.size() < 2) {
        return false;
    }

    try {
        std::vector<DiligentMeshInstanceTransform> transforms;
        transforms.reserve(instances.size());
        std::optional<DiligentMotionParameters> motion;
        const MotionDataFrame& frame = impl_->scene.frameData();
        for (const DiligentSceneryBatchInstance& instance : instances) {
            if (instance.motionObjectId == 0) {
                throw std::invalid_argument(
                    "Instanced Diligent scenery requires stable motion object identifiers");
            }
            DiligentMeshInstanceTransform transform;
            transform.modelViewProjection = instance.modelViewProjection;
            const DiligentLightingParameters objectLighting =
                diligentLightingForObject(lighting, instance.modelView);
            transform.objectToView = objectLighting.objectToView;
            transform.normalTransform = objectLighting.normalTransform;
            if (impl_->activeMotionHistory != nullptr) {
                const MotionTransform previous = impl_->activeMotionHistory->previousModelView(
                    instance.modelView, {instance.motionObjectId, viewId}, geometryHistoryValid);
                const DiligentMotionParameters instanceMotion =
                    DiligentMotionParameters::fromHistory(frame, previous);
                transform.previousModelViewProjection = instanceMotion.previousModelViewProjection;
                transform.motionHistoryValid = instanceMotion.historyValid;
                if (!motion) {
                    motion = instanceMotion;
                }
            } else {
                transform.previousModelViewProjection = instance.modelViewProjection;
            }
            transforms.push_back(transform);
        }
        openbus::rendering::TraceScope submissionTrace(
            "render", "DiligentFrameRenderer::drawSceneryBatchInstances.submit");
        return batch.drawOpaqueInstanced(impl_->scene.meshes(), impl_->frame.immediateContext(),
                                         fallbackTexture, transforms, draw, lighting,
                                         motion ? &*motion : nullptr);
    } catch (...) {
        if (impl_->activeMotionHistory != nullptr) {
            impl_->activeMotionHistory->invalidate();
            impl_->activeMotionHistory = nullptr;
            impl_->invalidateMotionHistoryOnNextFrame = true;
        }
        throw;
    }
}

Diligent::IBuffer* DiligentFrameRenderer::buildSceneryOcclusionArguments(
    std::span<const DiligentHiZCandidateDraws> candidates, std::span<const DiligentHiZDraw> draws) {
    impl_->requireActiveScene("Scenery Hi-Z occlusion");
    auto& targets = impl_->scene.targets();
    const char* attemptName =
        targets.samples() != 1
            ? "DiligentFrameRenderer::buildSceneryOcclusionArguments.unsupportedSamples"
            : (candidates.empty() || draws.empty()
                   ? "DiligentFrameRenderer::buildSceneryOcclusionArguments.noDraws"
                   : "DiligentFrameRenderer::buildSceneryOcclusionArguments.eligible");
    TraceScope occlusionAttempt("render", attemptName);
    if (targets.samples() != 1) {
        return nullptr;
    }
    if (candidates.empty() || draws.empty()) {
        return nullptr;
    }
    const char* hiZOverride = openbus::getEnvironment("OPENBUS_DILIGENT_HIZ_OCCLUSION");
    if (hiZOverride != nullptr && !parseEnabledFlag(hiZOverride)) {
        return nullptr;
    }
    TraceScope occlusionTrace("render", "DiligentFrameRenderer::buildSceneryOcclusionArguments");
    if (impl_->sceneryOcclusion == nullptr) {
        impl_->sceneryOcclusion = std::make_unique<DiligentHiZOcclusionGpu>(impl_->frame.device());
    }
    return impl_->sceneryOcclusion->buildIndirectArgs(
        impl_->frame.immediateContext(), targets.depthTexture(), targets.width(), targets.height(),
        targets.samples(), candidates, draws);
}

bool DiligentFrameRenderer::drawSceneryTreeBatch(const DiligentSceneryTreeBatch& batch,
                                                 Diligent::ITextureView& fallbackTexture,
                                                 const Matrix4& modelViewProjection,
                                                 const DiligentSceneryOpaqueDraw& draw,
                                                 const DiligentLightingParameters& lighting,
                                                 const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Scenery tree draw");
    return batch.draw(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                      modelViewProjection, draw, lighting, motion);
}

DiligentSceneryDrawResult DiligentFrameRenderer::drawSceneryAsset(
    const DiligentSceneryAsset& asset, DiligentSceneryPass pass,
    Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
    const Matrix4& modelView, std::span<const DiligentSceneryOpaqueDraw> batchDraws,
    std::span<const DiligentSceneryOpaqueDraw> treeDraws, MotionObjectKey motionKey,
    bool geometryHistoryValid, const DiligentLightingParameters& lighting,
    const ::Variables* variables, std::span<const std::size_t> instancedBatchIndices) {
    impl_->requireActiveScene("Scenery asset draw");
    const auto batches = asset.batches();
    const auto trees = asset.trees();
    const bool transparentTrees =
        pass == DiligentSceneryPass::Transparent &&
        (std::any_of(trees.begin(), trees.end(),
                     [](const auto& tree) { return tree.source.noZwrite; }) ||
         (treeDraws.size() == trees.size() &&
          std::any_of(treeDraws.begin(), treeDraws.end(),
                      [](const auto& draw) { return draw.visibilityFade < 1.0F; })));
    if (batchDraws.size() != batches.size() ||
        ((pass == DiligentSceneryPass::Opaque || transparentTrees) &&
         treeDraws.size() != trees.size())) {
        throw std::invalid_argument("Diligent scenery draw state count does not match the asset");
    }
    const DiligentLightingParameters objectLighting = diligentLightingForObject(
        diligentSceneryLighting(lighting, asset.noMapLighting()), modelView);
    const char* prepareTraceName =
        pass == DiligentSceneryPass::Opaque
            ? "DiligentFrameRenderer::drawSceneryAsset.opaque.prepareSubmissions"
        : pass == DiligentSceneryPass::Transparent
            ? "DiligentFrameRenderer::drawSceneryAsset.transparent.prepareSubmissions"
            : "DiligentFrameRenderer::drawSceneryAsset.transmapDepth.prepareSubmissions";
    const char* submitTraceName =
        pass == DiligentSceneryPass::Opaque
            ? "DiligentFrameRenderer::drawSceneryAsset.opaque.submitBatchesAndTrees"
        : pass == DiligentSceneryPass::Transparent
            ? "DiligentFrameRenderer::drawSceneryAsset.transparent.submitBatchesAndTrees"
            : "DiligentFrameRenderer::drawSceneryAsset.transmapDepth.submitBatchesAndTrees";

    auto& drawScratch = impl_->sceneryDrawScratch;
    auto& order = drawScratch.batchOrder;
    auto& opaqueTreeOrder = drawScratch.opaqueTreeOrder;
    auto& transparentTreeOrder = drawScratch.transparentTreeOrder;
    order.clear();
    opaqueTreeOrder.clear();
    transparentTreeOrder.clear();

    DiligentSceneryDrawResult result;
    std::optional<double> modelViewScale;
    const auto isVisibleInView = [&](const std::array<double, 3>& localCenter, double localRadius) {
        if (!modelViewScale.has_value()) {
            modelViewScale = maximumLinearTransformScale(modelView);
        }
        return isSphereVisibleInView(modelView, localCenter, localRadius, *modelViewScale);
    };
    try {
        openbus::rendering::TraceScope preparationTrace("render", prepareTraceName);
        order.reserve(batches.size());
        for (std::size_t index = 0; index < batches.size(); ++index) {
            if (std::find(instancedBatchIndices.begin(), instancedBatchIndices.end(), index) !=
                instancedBatchIndices.end()) {
                continue;
            }
            const DiligentSceneryOpaqueDraw& draw = batchDraws[index];
            if (!std::isfinite(draw.visibilityFade) || draw.visibilityFade < 0.0F ||
                draw.visibilityFade > 1.0F) {
                throw std::invalid_argument(
                    "Diligent scenery visibility fade must be finite and in [0, 1]");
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
                (pass == DiligentSceneryPass::Opaque && !usesTextTexture && !batch.noZwrite &&
                 (batch.alphaMode == 0 || batch.alphaMode == 1) && !fadingOpaqueBatch) ||
                (pass == DiligentSceneryPass::Transparent &&
                 (usesTextTexture || batch.noZwrite || batch.alphaMode == 2 ||
                  batch.alphaMode == 3 || fadingOpaqueBatch)) ||
                (pass == DiligentSceneryPass::TransmapDepthPrepass && batch.alphaMode == 2);
            if (!matchesPass) {
                continue;
            }
            const ::Variables* selectedVariables =
                variables != nullptr ? variables : draw.variables;
            if (draw.visibilityFade == 0.0F ||
                (!batch.visibilityVariable.empty() &&
                 (selectedVariables != nullptr
                      ? selectedVariables->get(batch.visibilityVariable)
                      : 0.0F) != static_cast<float>(batch.visibilityValue))) {
                continue;
            }
            if (batches[index].mesh != nullptr && !draw.viewBoundsTested &&
                !isVisibleInView(batches[index].localCenter, batches[index].localRadius)) {
                continue;
            }
            order.push_back(index);
        }
        bool drawsTrees = false;
        if (pass == DiligentSceneryPass::Opaque || transparentTrees) {
            opaqueTreeOrder.reserve(trees.size());
            transparentTreeOrder.reserve(trees.size());
            for (std::size_t index = 0; index < trees.size(); ++index) {
                const float visibilityFade = treeDraws[index].visibilityFade;
                if (!std::isfinite(visibilityFade) || visibilityFade < 0.0F ||
                    visibilityFade > 1.0F) {
                    throw std::invalid_argument(
                        "Diligent tree visibility fade must be finite and in [0, 1]");
                }
                if (treeDraws[index].viewBoundsTested && !treeDraws[index].viewBoundsVisible) {
                    continue;
                }
                const bool transparentTree = trees[index].source.noZwrite || visibilityFade < 1.0F;
                if (transparentTree != (pass == DiligentSceneryPass::Transparent)) {
                    continue;
                }
                if (visibilityFade == 0.0F || trees[index].mesh == nullptr ||
                    (!treeDraws[index].viewBoundsTested &&
                     !isVisibleInView(trees[index].localCenter, trees[index].localRadius))) {
                    continue;
                }
                drawsTrees = true;
                if (pass == DiligentSceneryPass::Transparent) {
                    transparentTreeOrder.push_back(index);
                } else {
                    opaqueTreeOrder.push_back(index);
                }
            }
        }
        if (pass == DiligentSceneryPass::Transparent) {
            orderDiligentTransparentScenery(batches, order, trees, transparentTreeOrder, modelView,
                                            drawScratch.transparentOrder);
        }
        if (order.empty() && !drawsTrees) {
            return result;
        }

        std::optional<DiligentMotionParameters> motion;
        if (impl_->activeMotionHistory != nullptr) {
            const MotionTransform transform = impl_->activeMotionHistory->previousModelView(
                modelView, motionKey, geometryHistoryValid);
            motion = DiligentMotionParameters::fromHistory(impl_->scene.frameData(), transform);
            result.motionHistoryValid = motion->historyValid;
        }

        const auto drawBatch = [&](std::size_t index) {
            DiligentSceneryOpaqueDraw draw = batchDraws[index];
            if (variables != nullptr) {
                draw.variables = variables;
            }
            result.batchesDrawn +=
                drawSceneryBatch(batches[index], pass, fallbackTexture, modelViewProjection, draw,
                                 objectLighting, motion ? &*motion : nullptr)
                    ? 1U
                    : 0U;
        };
        const auto drawTree = [&](std::size_t index) {
            DiligentSceneryOpaqueDraw draw = treeDraws[index];
            if (variables != nullptr) {
                draw.variables = variables;
            }
            result.treesDrawn +=
                drawSceneryTreeBatch(trees[index], fallbackTexture, modelViewProjection, draw,
                                     objectLighting, motion ? &*motion : nullptr)
                    ? 1U
                    : 0U;
        };
        preparationTrace.finish();
        openbus::rendering::TraceScope submissionTrace("render", submitTraceName);
        if (pass == DiligentSceneryPass::Transparent) {
            for (const auto& ordered : drawScratch.transparentOrder.ordered) {
                const DiligentScenerySubmission& submission = ordered.submission;
                if (submission.kind == DiligentScenerySubmissionKind::Batch) {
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
        if (pass == DiligentSceneryPass::Opaque) {
            for (const std::size_t index : opaqueTreeOrder) {
                drawTree(index);
            }
        }
        submissionTrace.finish();
    } catch (...) {
        if (impl_->activeMotionHistory != nullptr) {
            impl_->activeMotionHistory->invalidate();
            impl_->activeMotionHistory = nullptr;
            impl_->invalidateMotionHistoryOnNextFrame = true;
        }
        throw;
    }
    return result;
}

DiligentSceneryDrawResult DiligentFrameRenderer::drawSceneryPlacement(
    const DiligentSceneryAsset& asset, const Matrix4& worldTransform, double boundingRadius,
    DiligentSceneryPass pass, Diligent::ITextureView& fallbackTexture,
    std::span<const DiligentSceneryOpaqueDraw> batchDraws,
    std::span<const DiligentSceneryOpaqueDraw> treeDraws, std::uint64_t motionObjectId,
    std::uint64_t viewId, bool geometryHistoryValid, const DiligentLightingParameters& lighting,
    const ::Variables* variables) {
    if (!std::isfinite(boundingRadius) || boundingRadius < 0.0) {
        throw std::invalid_argument(
            "Diligent scenery placement radius must be finite and non-negative");
    }
    if (motionObjectId == 0) {
        throw std::invalid_argument(
            "Diligent scenery placement requires a stable motion object identifier");
    }
    const MotionDataFrame& frame = frameData();
    validateSceneryPlacement(worldTransform, boundingRadius);
    const Matrix4 modelView = multiplyMatrix4(frame.currentView, worldTransform);
    if (!isSphereVisibleInView(modelView, {0.0, 0.0, 0.0}, boundingRadius)) {
        DiligentSceneryDrawResult result;
        result.culled = true;
        return result;
    }
    const Matrix4 modelViewProjection = multiplyMatrix4(frame.currentProjection, modelView);
    return drawSceneryAsset(asset, pass, fallbackTexture, modelViewProjection, modelView,
                            batchDraws, treeDraws, {motionObjectId, viewId}, geometryHistoryValid,
                            lighting, variables);
}

bool DiligentFrameRenderer::isSceneryPlacementVisible(const Matrix4& worldTransform,
                                                      double boundingRadius) const {
    impl_->requireActiveScene("Scenery placement visibility test");
    const MotionDataFrame& frame = frameData();
    validateSceneryPlacement(worldTransform, boundingRadius);
    return isSphereVisibleInView(multiplyMatrix4(frame.currentView, worldTransform),
                                 {0.0, 0.0, 0.0}, boundingRadius);
}

bool DiligentFrameRenderer::isSphereVisibleInView(const Matrix4& modelView,
                                                  const std::array<double, 3>& localCenter,
                                                  double localRadius) const {
    return isSphereVisibleInView(modelView, localCenter, localRadius,
                                 maximumLinearTransformScale(modelView));
}

bool DiligentFrameRenderer::isSphereVisibleInView(const Matrix4& modelView,
                                                  const std::array<double, 3>& localCenter,
                                                  double localRadius, double transformScale) const {
    impl_->requireActiveScene("View-space sphere visibility test");
    if (!std::isfinite(localRadius) || localRadius < 0.0 || !std::isfinite(transformScale) ||
        transformScale < 0.0 ||
        !std::all_of(
            modelView.begin(), modelView.end(),
            [](double value) { return std::isfinite(value); }) ||
        !std::all_of(
            localCenter.begin(), localCenter.end(),
            [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent view-space sphere bounds must be finite");
    }
    const std::array<double, 4> center =
        transformPoint(modelView, {localCenter[0], localCenter[1], localCenter[2], 1.0});
    const double viewRadius = localRadius * transformScale;
    if (!std::isfinite(transformScale) || !std::isfinite(viewRadius) ||
        !std::all_of(center.begin(), center.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent view-space sphere exceeds numeric range");
    }
    const Matrix4& projection = frameData().currentProjection;
    if (!impl_->cachedVisibilityProjection || !impl_->cachedVisibilityFrustum ||
        *impl_->cachedVisibilityProjection != projection) {
        impl_->cachedVisibilityFrustum = buildReversedZViewFrustum(projection);
        impl_->cachedVisibilityProjection = projection;
    }
    return !sphereOutsideFrustum(*impl_->cachedVisibilityFrustum, center, viewRadius);
}

void DiligentFrameRenderer::prepareVehicleAsset(std::uint64_t vehicleObjectId,
                                                std::uint64_t assetGeneration,
                                                std::uint64_t auxiliaryTextureGeneration,
                                                std::uint64_t materialSelectionGeneration,
                                                std::span<const DiligentVehicleBatchSource> batches,
                                                double textureScale) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot prepare a Diligent vehicle asset during scene drawing");
    }
    if (vehicleObjectId == 0) {
        throw std::invalid_argument("Diligent vehicle assets require a stable object identifier");
    }

    validateTextureScale(textureScale, "Diligent vehicle texture scale");
    auto cached = impl_->vehicleAssets.find(vehicleObjectId);
    const bool qualityChanged = cached != impl_->vehicleAssets.end() && cached->second.asset &&
                                (cached->second.textureScale != textureScale ||
                                 cached->second.generateMipmaps != impl_->generateMipmaps);
    if (cached != impl_->vehicleAssets.end() && cached->second.asset &&
        cached->second.assetGeneration == assetGeneration && !qualityChanged) {
        if (cached->second.auxiliaryTextureGeneration != auxiliaryTextureGeneration &&
            !batches.empty()) {
            cached->second.asset->synchronizeAuxiliaryTextures(
                impl_->frame.device(), batches, impl_->generateMipmaps, textureScale);
            cached->second.auxiliaryTextureGeneration = auxiliaryTextureGeneration;
        }
        cached->second.materialSelectionGeneration = materialSelectionGeneration;
        return;
    }
    if (batches.empty()) {
        throw std::invalid_argument("Diligent vehicle asset refresh requires batch sources");
    }
    auto asset = std::make_unique<DiligentVehicleAsset>(impl_->frame.device(), batches,
                                                        impl_->generateMipmaps, textureScale);

    if (cached == impl_->vehicleAssets.end()) {
        Impl::VehicleAssetRecord record;
        record.asset = std::move(asset);
        record.runtimeTextures =
            std::make_unique<openbus::app::vehicle::DiligentVehicleRuntimeTextures>(
                impl_->frame.device());
        record.assetGeneration = assetGeneration;
        record.auxiliaryTextureGeneration = auxiliaryTextureGeneration;
        record.materialSelectionGeneration = materialSelectionGeneration;
        record.textureScale = textureScale;
        record.generateMipmaps = impl_->generateMipmaps;
        impl_->vehicleAssets.emplace(vehicleObjectId, std::move(record));
    } else {
        cached->second.asset = std::move(asset);
        cached->second.assetGeneration = assetGeneration;
        cached->second.auxiliaryTextureGeneration = auxiliaryTextureGeneration;
        cached->second.materialSelectionGeneration = materialSelectionGeneration;
        cached->second.textureScale = textureScale;
        cached->second.generateMipmaps = impl_->generateMipmaps;
        if (!cached->second.runtimeTextures) {
            cached->second.runtimeTextures =
                std::make_unique<openbus::app::vehicle::DiligentVehicleRuntimeTextures>(
                    impl_->frame.device());
        }
    }
}

bool DiligentFrameRenderer::vehicleAssetCurrent(std::uint64_t vehicleObjectId,
                                                std::uint64_t assetGeneration) const noexcept {
    const auto cached = impl_->vehicleAssets.find(vehicleObjectId);
    return cached != impl_->vehicleAssets.end() && cached->second.asset &&
           cached->second.assetGeneration == assetGeneration;
}

bool DiligentFrameRenderer::vehicleAssetAuxiliaryTexturesCurrent(
    std::uint64_t vehicleObjectId, std::uint64_t auxiliaryTextureGeneration) const noexcept {
    const auto cached = impl_->vehicleAssets.find(vehicleObjectId);
    return cached != impl_->vehicleAssets.end() && cached->second.asset &&
           cached->second.auxiliaryTextureGeneration == auxiliaryTextureGeneration;
}

const DiligentVehicleAsset*
DiligentFrameRenderer::vehicleAsset(std::uint64_t vehicleObjectId) const noexcept {
    const auto cached = impl_->vehicleAssets.find(vehicleObjectId);
    return cached == impl_->vehicleAssets.end() ? nullptr : cached->second.asset.get();
}

std::size_t
DiligentFrameRenderer::retainVehicleAssets(std::span<const std::uint64_t> vehicleObjectIds) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot evict Diligent vehicle assets during scene drawing");
    }
    std::unordered_set<std::uint64_t> retained;
    retained.reserve(vehicleObjectIds.size());
    for (const std::uint64_t vehicleObjectId : vehicleObjectIds) {
        if (vehicleObjectId == 0) {
            throw std::invalid_argument(
                "Diligent vehicle retention requires valid object identifiers");
        }
        retained.insert(vehicleObjectId);
    }
    std::size_t removed = 0;
    for (auto vehicle = impl_->vehicleAssets.begin(); vehicle != impl_->vehicleAssets.end();) {
        if (retained.contains(vehicle->first)) {
            ++vehicle;
        } else {
            vehicle = impl_->vehicleAssets.erase(vehicle);
            ++removed;
        }
    }
    return removed;
}

bool DiligentFrameRenderer::buildVehicleMaterialOverrides(
    Vehicle& vehicle, const Matrix4& vehicleRootModelView,
    openbus::app::vehicle::DiligentVehicleMaterialOverrideSet& overrides) {
    impl_->requireActiveScene("Vehicle material overrides");
    const auto cached = impl_->vehicleAssets.find(vehicle.motionObjectId);
    if (cached == impl_->vehicleAssets.end() || !cached->second.asset ||
        cached->second.assetGeneration != vehicle.diligentAssetGeneration ||
        cached->second.materialSelectionGeneration != vehicle.materialSelectionGeneration) {
        throw std::logic_error(
            "Diligent vehicle assets must be prepared for the current material generation");
    }

    Impl::VehicleAssetRecord& record = cached->second;
    ScriptRuntime* const scriptRuntime = vehicle.scripts.get();
    if (record.scriptRuntime != scriptRuntime) {
        record.runtimeTextures =
            std::make_unique<openbus::app::vehicle::DiligentVehicleRuntimeTextures>(
                impl_->frame.device());
        record.scriptRuntime = scriptRuntime;
    }

    std::vector<DiligentVehicleMaterialOverride> runtimeOverrides;
    if (scriptRuntime != nullptr) {
        if (!record.runtimeTextures->synchronize(vehicle.displayLists, *scriptRuntime,
                                                 impl_->frame.immediateContext(),
                                                 runtimeOverrides)) {
            overrides = {};
            return false;
        }
    } else {
        const bool hasRuntimeTextures =
            std::any_of(vehicle.displayLists.begin(), vehicle.displayLists.end(),
                        [](const Vehicle::DisplayPart& part) {
                            return std::any_of(part.batches.begin(), part.batches.end(),
                                               [](const Vehicle::Batch& batch) {
                                                   return batch.scriptTextureIndex >= 0 ||
                                                          batch.textTextureIndex >= 0;
                                               });
                        });
        if (hasRuntimeTextures) {
            overrides = {};
            return false;
        }
    }

    overrides = openbus::app::vehicle::buildDiligentVehicleMaterialOverrides(
        vehicle, vehicleRootModelView, runtimeOverrides);
    impl_->applyWindshieldRainOverrides(vehicle, record, overrides);
    return true;
}

void DiligentFrameRenderer::Impl::applyWindshieldRainOverrides(
    const Vehicle& vehicle, VehicleAssetRecord& record,
    openbus::app::vehicle::DiligentVehicleMaterialOverrideSet& overrides) {
    if (!vehicle.windshieldRain) {
        record.windshieldRainTextures.clear();
        return;
    }
    const auto channels = vehicle.windshieldRain->channels();
    if (record.windshieldRainTextures.size() != channels.size()) {
        record.windshieldRainTextures.clear();
        for (std::size_t index = 0; index < channels.size(); ++index) {
            record.windshieldRainTextures.push_back(
                std::make_unique<DiligentRuntimeTexture2D>(frame.device()));
        }
    }
    for (std::size_t index = 0; index < channels.size(); ++index) {
        const auto& channel = channels[index];
        if (!channel.rendered) {
            continue;
        }
        const auto& surface = channel.water->surface();
        record.windshieldRainTextures[index]->synchronize(
            frame.immediateContext(), surface.textureWidth, surface.textureHeight, channel.pixels,
            true, channel.pixelRevision);
    }

    std::vector<std::size_t> partOffsets(vehicle.displayLists.size() + 1, 0);
    for (std::size_t part = 0; part < vehicle.displayLists.size(); ++part) {
        partOffsets[part + 1] = partOffsets[part] + vehicle.displayLists[part].batches.size();
    }
    if (overrides.overrides.size() != partOffsets.back()) {
        return;
    }
    for (const auto& reference : vehicle.windshieldRain->batches()) {
        if (reference.displayPartIndex >= vehicle.displayLists.size() ||
            reference.batchIndex >=
                vehicle.displayLists[reference.displayPartIndex].batches.size() ||
            reference.channelIndex >= channels.size()) {
            continue;
        }
        const DiligentRuntimeTexture2D& texture =
            *record.windshieldRainTextures[reference.channelIndex];
        if (!texture.initialized()) {
            continue;
        }
        const std::size_t flatIndex =
            partOffsets[reference.displayPartIndex] + reference.batchIndex;
        auto& override = overrides.overrides[flatIndex];
        if (flatIndex >= overrides.materials.size() ||
            override.material != &overrides.materials[flatIndex] ||
            override.freeMapTexture != nullptr || override.textMapTexture != nullptr ||
            override.transMapTexture != nullptr) {
            continue;
        }
        DiligentMaterialState& material = overrides.materials[flatIndex];
        const auto& projection = channels[reference.channelIndex].projection;
        material.alphaMode = DiligentAlphaMode::Blend;
        material.blendEnabled = true;
        material.depthWrite = false;
        material.baseColor = {1.0F, 1.0F, 1.0F, 1.0F};
        material.textureScale = {1.0F, 1.0F};
        material.textureOffset = {0.0F, 0.0F};
        material.flipTextureY = false;
        material.textureAlphaOnly = false;
        material.addressU = TextureAddressMode::Clamp;
        material.addressV = TextureAddressMode::Clamp;
        material.lightMap = nullptr;
        material.nightMap = nullptr;
        material.transMap = nullptr;
        material.detailMap = nullptr;
        material.freeMap = nullptr;
        material.textMap = nullptr;
        material.environmentMap = nullptr;
        material.environmentMaskMap = nullptr;
        material.environmentStrength = 0.0F;
        material.emissionColor = {};
        material.snowCoverage = 0.0F;
        material.surfaceProjectionEnabled = true;
        material.surfaceProjectionObject = projection;
        override.baseTexture = nullptr;
        override.runtimeTexture = &texture;
    }
}

void DiligentFrameRenderer::drawVehicle(
    const DiligentVehicleAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion,
    std::span<const DiligentVehicleMaterialOverride> materialOverrides,
    Diligent::ITextureView* normalMap,
    std::span<const DiligentVehicleGroupTransform> groupTransforms) {
    impl_->requireActiveScene("Vehicle draw");
    asset.draw(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
               modelViewProjection, modelView, lighting, motion, materialOverrides, normalMap,
               groupTransforms);
}

std::size_t DiligentFrameRenderer::drawVehiclePass(
    const DiligentVehicleAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView, DiligentVehicleRenderPass pass,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion,
    std::span<const DiligentVehicleMaterialOverride> materialOverrides,
    Diligent::ITextureView* normalMap,
    std::span<const DiligentVehicleGroupTransform> groupTransforms) {
    impl_->requireActiveScene("Vehicle draw pass");
    return asset.drawPass(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                          modelViewProjection, modelView, pass, lighting, motion, materialOverrides,
                          normalMap, groupTransforms);
}

DiligentVehicleGroupTransform DiligentFrameRenderer::makeVehicleGroupTransform(
    std::size_t animationGroupIndex, std::uint64_t vehicleObjectId, const Matrix4& currentModelView,
    bool geometryHistoryValid, bool visible, double maximumTranslationDeltaMeters) {
    impl_->requireActiveScene("Vehicle group transform");
    if (vehicleObjectId == 0) {
        throw std::invalid_argument("Diligent vehicle motion requires a stable object identifier");
    }
    if (visible && impl_->activeMotionHistory == nullptr) {
        throw std::logic_error("Diligent vehicle group motion requires managed frame history");
    }
    const MotionDataFrame& frame = impl_->scene.frameData();
    if (!visible) {
        DiligentVehicleGroupTransform transform;
        transform.animationGroupIndex = animationGroupIndex;
        transform.modelView = currentModelView;
        transform.modelViewProjection = multiplyMatrix4(frame.currentProjection, currentModelView);
        transform.visible = false;
        return transform;
    }
    return DiligentVehicleGroupTransform::fromMotionHistory(
        animationGroupIndex, frame, *impl_->activeMotionHistory,
        {vehicleObjectId, static_cast<std::uint64_t>(animationGroupIndex)}, currentModelView,
        geometryHistoryValid, maximumTranslationDeltaMeters);
}

void DiligentFrameRenderer::drawHuman(const DiligentHumanSubmesh& submesh,
                                      Diligent::ITextureView& fallbackTexture,
                                      const Matrix4& modelViewProjection,
                                      const HumanBonePalette& currentPose,
                                      const HumanBonePalette* previousPose, bool seated,
                                      const DiligentLightingParameters& lighting,
                                      const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Human draw");
    submesh.draw(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                 modelViewProjection, currentPose, previousPose, seated, lighting, motion);
}

void DiligentFrameRenderer::drawHumanAsset(
    const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView,
    const HumanBonePalette& currentPose, const HumanBonePalette* previousPose, bool seated,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Human asset draw");
    asset.draw(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
               modelViewProjection, modelView, currentPose, previousPose, seated, lighting, motion);
}

std::size_t DiligentFrameRenderer::drawHumanAssetPass(
    const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView,
    const HumanBonePalette& currentPose, const HumanBonePalette* previousPose, bool seated,
    DiligentHumanRenderPass pass, const DiligentLightingParameters& lighting,
    const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Human asset pass");
    return asset.drawPass(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                          modelViewProjection, modelView, currentPose, previousPose, seated, pass,
                          lighting, motion);
}

void DiligentFrameRenderer::prepareHumanAsset(
    std::string_view modelKey, std::uint64_t sourceGeneration, const HumanMeshGeometry& geometry,
    const std::unordered_map<int, std::shared_ptr<const Image>>& textures,
    const std::unordered_map<int, DiligentMaterialState>& materials) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot prepare a Diligent human asset during scene drawing");
    }
    std::string key = normalizeHumanAssetKey(modelKey);
    auto existing = impl_->humanAssets.find(key);
    if (existing != impl_->humanAssets.end() &&
        existing->second.sourceGeneration == sourceGeneration) {
        return;
    }

    auto asset = std::make_unique<DiligentHumanAsset>(impl_->frame.device(), geometry, textures,
                                                      materials, sourceGeneration);
    Impl::HumanAssetRecord record;
    record.asset = std::move(asset);
    record.sourceGeneration = sourceGeneration;
    impl_->humanAssets.insert_or_assign(std::move(key), std::move(record));
}

bool DiligentFrameRenderer::humanAssetCurrent(std::string_view modelKey,
                                              std::uint64_t sourceGeneration) const {
    const auto existing = impl_->humanAssets.find(normalizeHumanAssetKey(modelKey));
    return existing != impl_->humanAssets.end() &&
           existing->second.sourceGeneration == sourceGeneration;
}

const DiligentHumanAsset* DiligentFrameRenderer::humanAsset(std::string_view modelKey) const {
    const auto existing = impl_->humanAssets.find(normalizeHumanAssetKey(modelKey));
    return existing != impl_->humanAssets.end() ? existing->second.asset.get() : nullptr;
}

std::size_t DiligentFrameRenderer::retainHumanAssets(std::span<const std::string> modelKeys) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot evict Diligent human assets during scene drawing");
    }
    std::unordered_set<std::string> retainedKeys;
    retainedKeys.reserve(modelKeys.size());
    for (const std::string& modelKey : modelKeys) {
        retainedKeys.insert(normalizeHumanAssetKey(modelKey));
    }
    const std::size_t previousSize = impl_->humanAssets.size();
    std::erase_if(impl_->humanAssets, [&retainedKeys](const auto& entry) {
        return !retainedKeys.contains(entry.first);
    });
    return previousSize - impl_->humanAssets.size();
}

DiligentHumanDrawResult DiligentFrameRenderer::drawHumanPlacement(
    const DiligentHumanAsset& asset, const Matrix4& worldTransform, double boundingRadius,
    Diligent::ITextureView& fallbackTexture, DiligentHumanPoseKey poseKey,
    MotionObjectKey motionKey, const HumanBonePalette& currentPose, bool seated,
    const DiligentLightingParameters& lighting, bool geometryHistoryValid, bool visible,
    DiligentHumanRenderPass pass) {
    impl_->requireActiveScene("Human placement draw");
    if (!isValidHumanPass(pass)) {
        throw std::invalid_argument("Diligent human render pass is invalid");
    }
    if (poseKey.objectId == 0 || motionKey.isStatic() || poseKey.objectId != motionKey.object ||
        poseKey.subObjectId != motionKey.subObject) {
        throw std::invalid_argument(
            "Diligent human pose and motion keys must identify the same object");
    }
    if (!std::isfinite(boundingRadius) || boundingRadius < 0.0) {
        throw std::invalid_argument(
            "Diligent human placement radius must be finite and non-negative");
    }
    if (!std::all_of(worldTransform.begin(), worldTransform.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent human placement transform must be finite");
    }
    if (!visible || asset.submeshes().empty()) {
        return {};
    }
    const MotionDataFrame& frame = impl_->scene.frameData();
    const Matrix4 modelView = multiplyMatrix4(frame.currentView, worldTransform);
    const std::array<double, 4> center = transformPoint(modelView, {0.0, 0.0, 0.0, 1.0});
    const double transformScale =
        (std::max)({std::hypot(worldTransform[0], worldTransform[1], worldTransform[2]),
                    std::hypot(worldTransform[4], worldTransform[5], worldTransform[6]),
                    std::hypot(worldTransform[8], worldTransform[9], worldTransform[10])});
    const double viewRadius = boundingRadius * transformScale;
    if (!std::isfinite(transformScale) || !std::isfinite(viewRadius) ||
        !std::all_of(center.begin(), center.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent human placement bounds exceed numeric range");
    }
    if (sphereOutsideFrustum(buildReversedZViewFrustum(frame.currentProjection), center,
                             viewRadius)) {
        DiligentHumanDrawResult result;
        result.culled = true;
        return result;
    }
    const Matrix4 modelViewProjection = multiplyMatrix4(frame.currentProjection, modelView);
    return drawHumanAssetWithHistory(asset, fallbackTexture, modelViewProjection, modelView,
                                     poseKey, motionKey, currentPose, seated, lighting,
                                     geometryHistoryValid, pass);
}

DiligentHumanDrawResult DiligentFrameRenderer::drawHumanAssetWithHistory(
    const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView, DiligentHumanPoseKey poseKey,
    MotionObjectKey motionKey, const HumanBonePalette& currentPose, bool seated,
    const DiligentLightingParameters& lighting, bool geometryHistoryValid,
    DiligentHumanRenderPass pass) {
    impl_->requireActiveScene("Human asset history draw");
    if (!isValidHumanPass(pass)) {
        throw std::invalid_argument("Diligent human render pass is invalid");
    }
    DiligentHumanDrawResult result;
    if (asset.submeshes().empty()) {
        return result;
    }
    if (!asset.hasSubmeshesForPass(pass)) {
        return result;
    }
    try {
        const DiligentHumanPoseHistoryResult poseHistory =
            impl_->humanPoseHistory.recordRenderedPose(poseKey, currentPose, geometryHistoryValid,
                                                       seated, asset.sourceGeneration());
        result.poseHistoryValid = poseHistory.historyValid;
        std::optional<DiligentMotionParameters> motion;
        if (impl_->activeMotionHistory != nullptr) {
            MotionTransform transform = impl_->activeMotionHistory->previousModelView(
                modelView, motionKey, geometryHistoryValid);
            transform.valid = transform.valid && poseHistory.historyValid;
            motion = DiligentMotionParameters::fromHistory(impl_->scene.frameData(), transform);
            result.motionHistoryValid = motion->historyValid;
        }
        const std::size_t submeshesDrawn =
            asset.drawPass(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                           modelViewProjection, modelView, currentPose, poseHistory.previousPose,
                           seated, pass, lighting, motion ? &*motion : nullptr);
        result.drawn = submeshesDrawn != 0;
    } catch (...) {
        impl_->humanPoseHistory.invalidate();
        if (impl_->activeMotionHistory != nullptr) {
            impl_->activeMotionHistory->invalidate();
        }
        impl_->invalidateMotionHistoryOnNextFrame = true;
        throw;
    }
    return result;
}

DiligentMotionRenderTargets& DiligentFrameRenderer::targets() noexcept {
    return impl_->scene.targets();
}

DiligentColorFilter DiligentFrameRenderer::defaultColorFilter() const noexcept {
    return impl_->defaultColorFilter;
}

double DiligentFrameRenderer::uiScale() const noexcept {
    return impl_->gui.uiScale();
}

void DiligentFrameRenderer::applyGraphicsOptions(
    const openbus::app::DiligentGraphicsOptions& options) {
    if (options.anisotropy != 1 && options.anisotropy != 2 && options.anisotropy != 4 &&
        options.anisotropy != 8 && options.anisotropy != 16) {
        throw std::invalid_argument("Invalid Diligent graphics anisotropy option");
    }
    validateTextureScale(options.mapTextureScale, "Diligent map texture scale");
    if (!std::isfinite(options.renderScale) || options.renderScale < 0.5 ||
        options.renderScale > 2.0) {
        throw std::invalid_argument("Diligent render scale must be between 0.5 and 2.0");
    }

    impl_->gui.setUiScale(options.uiScale);
    auto& upscaling = impl_->upscaling;
    impl_->weatherQuality = options.weatherQuality;
    upscaling.userRenderScale = options.renderScale;
    upscaling.userMultisampling = options.multisampling;
    upscaling.userColorFilter = options.colorFilter;
    upscaling.userMultisamplingRequested = options.multisampling.samples > 1;
    if (upscaling.requested != options.upscaler) {
        // A new explicit choice gets a fresh attempt at providers that failed earlier.
        upscaling.fsrRuntimeFailure.reset();
        upscaling.dlssRuntimeFailure.reset();
    }
    upscaling.requested = options.upscaler;
    upscaling.quality = options.upscalerQuality;
    upscaling.frameGenerationRequested = options.frameGeneration;
    configureTemporalUpscaling();
    setTextureQuality(options.generateTextureMipmaps, options.mapTextureScale);
    impl_->directionalShadowsEnabled = options.directionalShadows;
    if (!options.directionalShadows) {
        impl_->directionalShadowMaps.reset();
    }
    impl_->defaultAnisotropy = (std::min)(options.anisotropy, maximumAnisotropy());
    setVerticalSync(options.verticalSync);
}

void DiligentFrameRenderer::configureTemporalUpscaling() {
    auto& upscaling = impl_->upscaling;
    upscaling.reconfigurePending = false;
    const TemporalUpscalerProvider previous = upscaling.resolution.effective;
    if (upscaling.requested == TemporalUpscalerProvider::Off) {
        upscaling.resolution = {};
    } else {
        TemporalUpscalerAvailability availability;
        availability.fsrUnavailableReason = impl_->fsrUnavailableReason();
        // Probing DLSS initializes NGX, so only do it when DLSS could actually be selected.
        if (upscaling.requested == TemporalUpscalerProvider::Dlss ||
            availability.fsrUnavailableReason) {
            availability.dlssUnavailableReason = impl_->dlssUnavailableReason();
        }
        upscaling.resolution = resolveTemporalUpscaler(upscaling.requested, availability);
    }
    const bool active = impl_->temporalUpscalerActive();
    if (!active || upscaling.resolution.effective != previous) {
        upscaling.instance.reset();
        upscaling.output.Release();
        upscaling.resetPending = true;
    }
    upscaling.jitter = {};

    // Temporal upscalers replace MSAA and post-process anti-aliasing and own the render scale.
    setRenderingScale(active ? temporalUpscalerRenderScale(upscaling.quality)
                             : upscaling.userRenderScale);
    setMultisampling(active ? DiligentMultisampling{} : upscaling.userMultisampling);
    setDefaultColorFilter(upscaling.userColorFilter, upscaling.userMultisamplingRequested);

    const DiligentTemporalUpscalerStatus status = temporalUpscalerStatus();
    std::string description =
        "requested " + std::string(temporalUpscalerProviderLabel(status.requested)) + ", using " +
        std::string(temporalUpscalerProviderLabel(status.effective));
    if (status.effective != TemporalUpscalerProvider::Off) {
        description += " (" + std::string(temporalUpscalerQualityLabel(status.quality)) + ")";
    }
    if (!status.fallbackReason.empty()) {
        description += "; " + status.fallbackReason;
    }
    if (status.frameGenerationRequested) {
        description += "; frame generation " +
                       std::string(status.frameGenerationActive ? "on" : "off") +
                       (status.frameGenerationReason.empty() ? std::string()
                                                             : ": " + status.frameGenerationReason);
    }
    if (description != upscaling.loggedState) {
        Logger("TemporalUpscaling").Info(description);
        upscaling.loggedState = description;
    }
}

DiligentTemporalUpscalerStatus DiligentFrameRenderer::temporalUpscalerStatus() const {
    const auto& upscaling = impl_->upscaling;
    DiligentTemporalUpscalerStatus status;
    status.requested = upscaling.requested;
    status.effective = upscaling.resolution.effective;
    status.quality = upscaling.quality;
    status.fallbackReason = upscaling.resolution.fallbackReason;
    status.frameGenerationRequested = upscaling.frameGenerationRequested;
    status.renderWidth = impl_->scene.targets().width();
    status.renderHeight = impl_->scene.targets().height();
    if (status.effective != TemporalUpscalerProvider::Off) {
        status.outputWidth = impl_->upscaledDimension(status.renderWidth);
        status.outputHeight = impl_->upscaledDimension(status.renderHeight);
    }
    if (upscaling.frameGenerationRequested) {
        // Frame generation stays off until a provider path is verified on real hardware;
        // super resolution keeps running either way.
        switch (status.effective) {
        case TemporalUpscalerProvider::Off:
            status.frameGenerationReason = "requires an active temporal upscaler";
            break;
        case TemporalUpscalerProvider::Dlss:
            status.frameGenerationReason = "DLSS Frame Generation is not yet verified with OpenBus";
            break;
        case TemporalUpscalerProvider::Fsr:
            status.frameGenerationReason =
                "FidelityFX Super Resolution 2 does not include frame generation";
            break;
        }
    }
    return status;
}

void DiligentFrameRenderer::setRenderingScale(double scale) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot change Diligent render scale during scene drawing");
    }
    if (!std::isfinite(scale) || scale < minimumInternalRenderScale || scale > 2.0) {
        throw std::invalid_argument("Diligent render scale must be between 0.25 and 2.0");
    }
    if (scale == impl_->renderScale) {
        return;
    }
    if (impl_->displayWidth > 0 && impl_->displayHeight > 0 && !impl_->frame.isSuspended()) {
        const Diligent::Uint32 width = scaledRenderDimension(impl_->displayWidth, scale);
        const Diligent::Uint32 height = scaledRenderDimension(impl_->displayHeight, scale);
        impl_->scene.resize(impl_->frame.immediateContext(), width, height);
    }
    impl_->renderScale = scale;
    impl_->sceneUsesPaniniScale = false;
    impl_->scene.invalidateHistory();
    impl_->humanPoseHistory.invalidate();
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

void DiligentFrameRenderer::setTextureQuality(bool generateMipmaps, double mapTextureScale) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot change Diligent texture quality during scene drawing");
    }
    validateTextureScale(mapTextureScale, "Diligent map texture scale");
    if (impl_->generateMipmaps == generateMipmaps && impl_->mapTextureScale == mapTextureScale) {
        return;
    }
    const bool mapQualityChanged =
        impl_->mapTextureScale != mapTextureScale || impl_->generateMipmaps != generateMipmaps;
    impl_->sceneryAssets.setTextureQuality(generateMipmaps, mapTextureScale);
    impl_->generateMipmaps = generateMipmaps;
    impl_->mapTextureScale = mapTextureScale;
    if (mapQualityChanged && impl_->mapTiles) {
        impl_->pendingMapTiles.reset();
        impl_->mapTileQualityRefreshPending = true;
    }
}

void DiligentFrameRenderer::setMultisampling(DiligentMultisampling multisampling) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot change Diligent multisampling during scene drawing");
    }
    const DiligentMultisamplingSelection selection = selectDiligentMultisampling(
        impl_->frame.device(), impl_->includeLinearDepth, multisampling);
    if (selection.multisampling.samples == impl_->scene.targets().samples()) {
        impl_->multisamplingSelection = selection;
        return;
    }

    auto primitives = std::make_unique<DiligentPrimitiveRenderer>(
        impl_->frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, Diligent::TEX_FORMAT_D32_FLOAT,
        selection.multisampling, impl_->includeLinearDepth);
    auto weatherClouds = std::make_unique<DiligentWeatherClouds>(
        impl_->frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, selection.multisampling,
        impl_->includeLinearDepth);
    auto weatherPrecipitation = std::make_unique<DiligentWeatherPrecipitation>(
        impl_->frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, selection.multisampling,
        impl_->includeLinearDepth);

    impl_->frame.waitForIdle();
    impl_->scene.reconfigureMultisampling(impl_->frame.device(), selection.multisampling);
    impl_->primitives.swap(primitives);
    impl_->weatherClouds.swap(weatherClouds);
    impl_->weatherPrecipitation.swap(weatherPrecipitation);
    impl_->multisamplingSelection = selection;
    impl_->humanPoseHistory.invalidate();
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

void DiligentFrameRenderer::setDefaultColorFilter(DiligentColorFilter filter,
                                                  bool multisamplingRequested) {
    switch (filter) {
    case DiligentColorFilter::None:
    case DiligentColorFilter::Fxaa:
    case DiligentColorFilter::Smaa:
        break;
    default:
        throw std::invalid_argument("Invalid Diligent default color filter");
    }
    impl_->upscaling.userColorFilter = filter;
    impl_->upscaling.userMultisamplingRequested = multisamplingRequested;
    if (impl_->temporalUpscalerActive()) {
        impl_->defaultColorFilter = DiligentColorFilter::None;
        return;
    }
    const bool multisamplingUnavailable =
        multisamplingRequested && impl_->scene.targets().samples() == 1;
    impl_->defaultColorFilter = multisamplingUnavailable ? DiligentColorFilter::Fxaa : filter;
}

const MotionDataFrame& DiligentFrameRenderer::frameData() const {
    impl_->requireActiveScene("Frame metadata access");
    return impl_->scene.frameData();
}

const DiligentSceneEnvironment& DiligentFrameRenderer::sceneEnvironment() const {
    impl_->requireActiveScene("Scene environment access");
    if (!impl_->activeEnvironment.has_value()) {
        throw std::logic_error(
            "The active Diligent frame was not started with a scene environment");
    }
    return *impl_->activeEnvironment;
}

bool DiligentFrameRenderer::isSuspended() const noexcept {
    return impl_->frame.isSuspended();
}

void DiligentFrameRenderer::resize(Diligent::Uint32 width, Diligent::Uint32 height) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot resize the Diligent frame renderer during scene drawing");
    }
    const bool wasSuspended = impl_->frame.isSuspended();
    const bool displayDimensionsChanged =
        width != impl_->displayWidth || height != impl_->displayHeight;
    impl_->frame.resize(width, height);
    impl_->displayWidth = width;
    impl_->displayHeight = height;
    bool renderDimensionsChanged = false;
    if (width > 0 && height > 0 &&
        (displayDimensionsChanged || wasSuspended || !impl_->sceneUsesPaniniScale)) {
        const Diligent::Uint32 renderWidth = scaledRenderDimension(width, impl_->renderScale);
        const Diligent::Uint32 renderHeight = scaledRenderDimension(height, impl_->renderScale);
        renderDimensionsChanged = renderWidth != impl_->scene.targets().width() ||
                                  renderHeight != impl_->scene.targets().height();
        if (renderDimensionsChanged) {
            impl_->scene.resize(impl_->frame.immediateContext(), renderWidth, renderHeight);
        }
        impl_->sceneUsesPaniniScale = false;
    }
    if (displayDimensionsChanged || renderDimensionsChanged || wasSuspended || width == 0 ||
        height == 0) {
        impl_->scene.invalidateHistory();
        impl_->humanPoseHistory.invalidate();
        impl_->invalidateMotionHistoryOnNextFrame = true;
    }
}

void DiligentFrameRenderer::invalidateHistory() {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot invalidate Diligent frame history during scene drawing");
    }
    impl_->scene.invalidateHistory();
    impl_->humanPoseHistory.invalidate();
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

void DiligentFrameRenderer::setVerticalSync(bool enabled) noexcept {
    impl_->frame.setVerticalSync(enabled);
}

void DiligentFrameRenderer::waitForIdle() {
    impl_->frame.waitForIdle();
}

bool DiligentFrameRenderer::beginFrame(const MotionDataFrame& frame,
                                       const std::array<float, 4>& clearColor) {
    if (impl_->sceneActive) {
        throw std::logic_error("The previous Diligent scene frame has not been completed");
    }
    if (impl_->frame.isSuspended()) {
        impl_->activeEnvironment.reset();
        impl_->humanPoseHistory.invalidate();
        impl_->invalidateMotionHistoryOnNextFrame = true;
        return false;
    }
    impl_->humanPoseHistory.beginFrame(frame);
    impl_->activeEnvironment.reset();
    try {
        Diligent::IDeviceContext& context = impl_->frame.immediateContext();
        impl_->scene.beginScene(context, frame, clearColor);
        if (impl_->defaultAnisotropy != 0) {
            impl_->scene.meshes().setDefaultAnisotropy(impl_->defaultAnisotropy);
        }
        impl_->scene.meshes().setSpotlightShadowMapView(
            impl_->spotlightShadowMaps != nullptr
                ? &impl_->spotlightShadowMaps->shaderResourceView()
                : nullptr);
        impl_->scene.meshes().setDirectionalShadowMapView(
            impl_->directionalShadowMaps != nullptr
                ? &impl_->directionalShadowMaps->shaderResourceView()
                : nullptr);
        impl_->scene.meshes().setPointLights(context, {});
        impl_->scene.meshes().setSpotLights(context, {});
    } catch (...) {
        impl_->humanPoseHistory.invalidate();
        throw;
    }
    impl_->sceneActive = true;
    return true;
}

bool DiligentFrameRenderer::beginFrame(const MotionDataFrame& frame,
                                       const DiligentSceneEnvironment& environment) {
    if (!beginFrame(frame, environment.clearColor)) {
        return false;
    }
    impl_->activeEnvironment = environment;
    impl_->drawMapSkyBackground();
    return true;
}

void DiligentFrameRenderer::resizeSceneTargetsForDisplay(int width, int height,
                                                         const PaniniProjection* panini) {
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("Diligent display dimensions must be positive");
    }
    if (impl_->frame.isSuspended()) {
        return;
    }
    if (impl_->upscaling.reconfigurePending) {
        configureTemporalUpscaling();
    }
    const double scale =
        panini != nullptr ? paniniRenderScale(impl_->renderScale, *panini) : impl_->renderScale;
    const Diligent::Uint32 renderWidth =
        scaledRenderDimension(static_cast<Diligent::Uint32>(width), scale);
    const Diligent::Uint32 renderHeight =
        scaledRenderDimension(static_cast<Diligent::Uint32>(height), scale);
    if (renderWidth == impl_->scene.targets().width() &&
        renderHeight == impl_->scene.targets().height()) {
        impl_->sceneUsesPaniniScale = scale != impl_->renderScale;
        return;
    }
    impl_->scene.resize(impl_->frame.immediateContext(), renderWidth, renderHeight);
    impl_->sceneUsesPaniniScale = scale != impl_->renderScale;
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

bool DiligentFrameRenderer::beginFrame(MotionHistory& history, std::uint64_t frameId,
                                       double timestampSeconds,
                                       const openbus::app::DiligentCameraView& camera,
                                       int displayWidth, int displayHeight,
                                       const std::array<float, 4>& clearColor) {
    if (impl_->frame.isSuspended()) {
        return beginFrame(history, frameId, timestampSeconds, camera.viewportWidth,
                          camera.viewportHeight, camera.view, camera.projection, displayWidth,
                          displayHeight, clearColor);
    }
    resizeSceneTargetsForDisplay(camera.viewportWidth, camera.viewportHeight);
    return beginFrame(history, frameId, timestampSeconds,
                      static_cast<int>(impl_->scene.targets().width()),
                      static_cast<int>(impl_->scene.targets().height()), camera.view,
                      camera.projection, displayWidth, displayHeight, clearColor);
}

bool DiligentFrameRenderer::beginFrame(MotionHistory& history, std::uint64_t frameId,
                                       double timestampSeconds,
                                       const openbus::app::DiligentCameraView& camera,
                                       int displayWidth, int displayHeight,
                                       const DiligentSceneEnvironment& environment,
                                       const PaniniProjection* panini) {
    if (impl_->frame.isSuspended()) {
        return beginFrame(history, frameId, timestampSeconds, camera.viewportWidth,
                          camera.viewportHeight, camera.view, camera.projection, displayWidth,
                          displayHeight, environment);
    }
    resizeSceneTargetsForDisplay(camera.viewportWidth, camera.viewportHeight, panini);
    return beginFrame(history, frameId, timestampSeconds,
                      static_cast<int>(impl_->scene.targets().width()),
                      static_cast<int>(impl_->scene.targets().height()), camera.view,
                      camera.projection, displayWidth, displayHeight, environment);
}

bool DiligentFrameRenderer::beginFrame(MotionHistory& history, std::uint64_t frameId,
                                       double timestampSeconds, int width, int height,
                                       const Matrix4& view, const Matrix4& projection,
                                       int displayWidth, int displayHeight,
                                       const std::array<float, 4>& clearColor) {
    if (impl_->sceneActive) {
        throw std::logic_error("The previous Diligent scene frame has not been completed");
    }
    if (impl_->frame.isSuspended()) {
        history.invalidate();
        impl_->invalidateMotionHistoryOnNextFrame = true;
        return false;
    }
    if (impl_->invalidateMotionHistoryOnNextFrame) {
        history.invalidate();
    }
    Matrix4 renderProjection = projection;
    auto& upscaling = impl_->upscaling;
    if (impl_->temporalUpscalerActive() && width > 0 && height > 0) {
        // Sub-pixel jitter lets the upscaler accumulate detail between render pixels.
        const int outputWidth =
            static_cast<int>(impl_->upscaledDimension(static_cast<Diligent::Uint32>(width)));
        const int phases = temporalJitterPhaseCount(width, outputWidth);
        const auto offset = temporalJitterOffset(upscaling.jitterIndex++, phases);
        renderProjection = applyProjectionJitter(projection, offset, width, height);
        upscaling.jitter = {static_cast<float>(offset[0]), static_cast<float>(offset[1])};
    } else {
        upscaling.jitter = {};
    }
    history.beginFrame(frameId, timestampSeconds, width, height, view, renderProjection,
                       displayWidth, displayHeight);
    try {
        if (!beginFrame(history.frame(), clearColor)) {
            history.invalidate();
            impl_->invalidateMotionHistoryOnNextFrame = true;
            return false;
        }
    } catch (...) {
        history.invalidate();
        impl_->invalidateMotionHistoryOnNextFrame = true;
        throw;
    }
    impl_->activeMotionHistory = &history;
    impl_->invalidateMotionHistoryOnNextFrame = false;
    return true;
}

bool DiligentFrameRenderer::beginFrame(MotionHistory& history, std::uint64_t frameId,
                                       double timestampSeconds, int width, int height,
                                       const Matrix4& view, const Matrix4& projection,
                                       int displayWidth, int displayHeight,
                                       const DiligentSceneEnvironment& environment) {
    if (!beginFrame(history, frameId, timestampSeconds, width, height, view, projection,
                    displayWidth, displayHeight, environment.clearColor)) {
        return false;
    }
    impl_->activeEnvironment = environment;
    impl_->drawMapSkyBackground();
    return true;
}

void DiligentFrameRenderer::beginUiFrame(bool manageMouseCursor) {
    if (impl_->uiActive) {
        throw std::logic_error("Diligent UI frame has already started");
    }
    impl_->gui.beginFrame(manageMouseCursor);
    impl_->uiActive = true;
}

void DiligentFrameRenderer::endUiOnlyFrame(const std::array<float, 4>& clearColor) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot present a UI-only frame during scene drawing");
    }
    if (!impl_->uiActive) {
        throw std::logic_error("Diligent UI-only frame has not been started");
    }
    if (impl_->frame.isSuspended()) {
        cancelUiFrame();
        return;
    }
    if (!std::all_of(clearColor.begin(), clearColor.end(),
                     [](float value) { return std::isfinite(value); })) {
        cancelUiFrame();
        throw std::invalid_argument("Diligent UI clear color must be finite");
    }

    try {
        Diligent::IDeviceContext& context = impl_->frame.immediateContext();
        auto& target = impl_->frame.backBufferRenderTarget();
        context.ClearRenderTarget(&target, clearColor.data(),
                                  Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        impl_->gui.render(context, target);
        impl_->frame.present();
    } catch (...) {
        cancelUiFrame();
        throw;
    }
    impl_->uiActive = false;
}

void DiligentFrameRenderer::cancelUiFrame() noexcept {
    if (impl_ && impl_->uiActive) {
        impl_->gui.finishFrameWithoutRendering();
        impl_->uiActive = false;
    }
}

void DiligentFrameRenderer::captureNextFrame(const std::filesystem::path& path) {
    if (path.empty()) {
        throw std::invalid_argument("Diligent screenshot path must not be empty");
    }
    if (impl_->sceneActive || impl_->reflectionPassActive) {
        throw std::logic_error("Diligent screenshots must be requested before scene submission");
    }
    if (impl_->capturePath.has_value()) {
        throw std::logic_error("A Diligent screenshot is already pending");
    }
    impl_->capturePath = path;
}

bool DiligentFrameRenderer::hasPendingCapture() const noexcept {
    return impl_ != nullptr && impl_->capturePath.has_value();
}

void DiligentFrameRenderer::cancelPendingCapture() noexcept {
    if (impl_) {
        impl_->capturePath.reset();
    }
}

void DiligentFrameRenderer::present() {
    endFrame();
}

void DiligentFrameRenderer::abortFrame() noexcept {
    if (!impl_) {
        return;
    }
    cancelAsyncGpuFrameTiming();
    if (!impl_->sceneActive) {
        cancelUiFrame();
        return;
    }
    if (impl_->uiActive) {
        impl_->gui.finishFrameWithoutRendering();
    }
    impl_->scene.abortFrame();
    impl_->sceneActive = false;
    impl_->reflectionPassActive = false;
    impl_->uiActive = false;
    impl_->activeEnvironment.reset();
    impl_->capturePath.reset();
    impl_->humanPoseHistory.invalidate();
    if (impl_->activeMotionHistory != nullptr) {
        impl_->activeMotionHistory->invalidate();
        impl_->activeMotionHistory = nullptr;
    }
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

void DiligentFrameRenderer::endFrame() {
    endFrame(impl_->defaultColorFilter);
}

void DiligentFrameRenderer::endFrame(DiligentColorFilter filter) {
    endFrame(filter, DiligentDebugView::None);
}

void DiligentFrameRenderer::endFrame(DiligentColorFilter filter, DiligentDebugView debugView,
                                     std::optional<openbus::rendering::PaniniProjection> panini) {
    openbus::rendering::TraceScope frameTrace("render", "DiligentFrameRenderer::endFrame");
    impl_->requireActiveScene("Frame completion");
    std::optional<std::size_t> completedAsyncSlot;
    try {
        Diligent::IDeviceContext& context = impl_->frame.immediateContext();
        const bool compositionGpuTiming = tryBeginAsyncGpuPassTiming(
            static_cast<std::size_t>(openbus::app::BenchmarkGpuPass::Composition));
        openbus::rendering::TraceScope composeTrace("render",
                                                    "DiligentFrameRenderer::endFrame.composeScene");
        DiligentSceneColorUpscale upscale;
        if (impl_->temporalUpscalerActive()) {
            upscale = [this](Diligent::IDeviceContext& upscaleContext,
                             DiligentMotionRenderTargets& targets, const MotionDataFrame& data) {
                openbus::rendering::TraceScope upscaleTrace(
                    "render", "DiligentFrameRenderer::endFrame.temporalUpscale");
                return impl_->runTemporalUpscaler(upscaleContext, targets, data);
            };
        }
        impl_->scene.finishScene(context, impl_->frame.backBufferRenderTarget(), filter, debugView,
                                 panini.has_value() ? &*panini : nullptr,
                                 upscale ? &upscale : nullptr);
        composeTrace.finish();
        if (impl_->uiActive) {
            openbus::rendering::TraceScope uiTrace("render",
                                                   "DiligentFrameRenderer::endFrame.renderUi");
            impl_->gui.render(context, impl_->frame.backBufferRenderTarget());
            uiTrace.finish();
        }
        if (compositionGpuTiming) {
            endAsyncGpuPassTiming();
        }
        if (impl_->capturePath.has_value()) {
            openbus::rendering::TraceScope captureTrace(
                "capture", "DiligentFrameRenderer::endFrame.captureBackBuffer");
            const std::filesystem::path path = std::move(*impl_->capturePath);
            impl_->capturePath.reset();
            impl_->captureBackBuffer(path);
            captureTrace.finish();
        }
        impl_->scene.completeFrame();
        if (impl_->activeAsyncDurationSlot && impl_->endAsyncDurationBeforePresent) {
            completedAsyncSlot = impl_->activeAsyncDurationSlot;
            endAsyncGpuFrameTiming();
        }
        openbus::rendering::TraceScope presentTrace("render",
                                                    "DiligentFrameRenderer::endFrame.present");
        impl_->frame.present();
        impl_->humanPoseHistory.completeFrame();
        if (impl_->activeMotionHistory != nullptr) {
            impl_->activeMotionHistory->completeFrame();
            impl_->activeMotionHistory = nullptr;
        }
        presentTrace.finish();
    } catch (...) {
        if (completedAsyncSlot) {
            impl_->asyncDurationSlots[*completedAsyncSlot].discard = true;
            impl_->lastAsyncDurationCancelled = true;
        }
        abortFrame();
        throw;
    }
    impl_->uiActive = false;
    impl_->sceneActive = false;
    impl_->activeEnvironment.reset();
}

} // namespace openbus::rendering
