#include "app/RenderLoopInternal.h"
#include "app/RenderLoopInputPolicy.h"
#include "app/MapTrafficWorker.h"
#include "app/PassengerCoinGeometry.h"
#include "app/traffic/AiDriverPlacement.h"
#include "app/vehicle/VehicleSpotlight.h"
#include "app/vehicle/VehicleDefinition.h"
#include "app/vehicle/SpotlightShadowScheduling.h"
#include "app/traffic/PassengerMotionKeys.h"
#include "config/HumanConfigLoader.h"
#include "core/AssetPath.h"
#include "core/PerfTrace.h"
#include "render/LightSelectionSettings.h"
#include "render/ReflectionSettings.h"
#include "render/DirectionalShadowCamera.h"
#include "render/map/MapRenderer.h"
#include "map/MapSplineProfile.h"
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/DiligentCameraBridge.h"
#include "app/DiligentFrameRenderer.h"
#include "app/DiligentGraphicsPreferences.h"
#include "app/DiligentHumanBridge.h"
#include "app/DiligentMapBridge.h"
#include "app/DiligentWindowBridge.h"
#include "app/vehicle/DiligentVehicleBridge.h"
#include "app/vehicle/DiligentVehicleSceneBridge.h"
#include "render/diligent/DiligentMapTileAsset.h"
#include "render/diligent/DiligentMapTileSet.h"
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <numbers>
#include <utility>
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
namespace {

std::optional<double> reflectionDisplayRefreshRate(GLFWwindow* window) {
    GLFWmonitor* monitor = glfwGetWindowMonitor(window);
    if (monitor == nullptr) {
        int x = 0;
        int y = 0;
        int width = 0;
        int height = 0;
        glfwGetWindowPos(window, &x, &y);
        glfwGetWindowSize(window, &width, &height);
        const int centerX = x + width / 2;
        const int centerY = y + height / 2;
        int monitorCount = 0;
        GLFWmonitor** monitors = glfwGetMonitors(&monitorCount);
        for (int index = 0; index < monitorCount; ++index) {
            const GLFWvidmode* mode = glfwGetVideoMode(monitors[index]);
            int monitorX = 0;
            int monitorY = 0;
            glfwGetMonitorPos(monitors[index], &monitorX, &monitorY);
            if (mode != nullptr && centerX >= monitorX && centerX < monitorX + mode->width &&
                centerY >= monitorY && centerY < monitorY + mode->height) {
                monitor = monitors[index];
                break;
            }
        }
    }
    const GLFWvidmode* mode = monitor != nullptr ? glfwGetVideoMode(monitor) : nullptr;
    if (mode == nullptr || mode->refreshRate <= 0) {
        return std::nullopt;
    }
    return static_cast<double>(mode->refreshRate);
}

} // namespace

struct RenderLoop::DiligentDirectionalShadowRefresh {
    struct ScenerySource {
        openbus::app::DiligentMapSceneryPlacement placement;
        std::filesystem::path configPath;
        std::filesystem::path assetRoot;
    };

    std::array<openbus::rendering::DirectionalShadowCascadeCamera,
               openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT>
        cameras;
    std::array<openbus::rendering::Matrix4, openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT>
        clipFromView;
    std::array<bool, openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT> layersCleared = {};
    std::array<std::size_t, openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT> casterOffsets =
        {};
    std::array<std::vector<openbus::rendering::DiligentShadowCaster>,
               openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT>
        workCasters;
    std::vector<std::pair<int, int>> tileCoordinates;
    std::vector<ScenerySource> placements;
    openbus::rendering::Matrix4 view;
    openbus::rendering::Matrix4 projection;
    std::size_t workItemIndex = 0;
    bool usesMoon = false;
    bool readyToPublish = false;
};
#endif

void RenderLoop::prepareDiligentSceneAssets(const BusSimulation& simulation) {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        return;
    }
    static_cast<void>(diligentRenderer->configureSpotlightShadowMaps(256, 4));
    if (diligentRenderer->directionalShadowsEnabled()) {
        const auto graphicsOptions =
            openbus::app::makeDiligentGraphicsOptions(graphicsPreferences_.values);
        const auto* existingShadowMaps = diligentRenderer->directionalShadowMaps();
        const bool shadowMapChanged =
            existingShadowMaps == nullptr ||
            existingShadowMaps->resolution() != graphicsOptions.directionalShadowResolution;
        static_cast<void>(diligentRenderer->configureDirectionalShadowMaps(
            graphicsOptions.directionalShadowResolution));
        if (shadowMapChanged) {
            diligentDirectionalShadowCameras_.reset();
            diligentDirectionalShadowActiveCameras_.reset();
            diligentDirectionalShadowRefresh_.reset();
            diligentDirectionalShadowUsesMoon_ = false;
            diligentDirectionalShadowLastUpdateFrame_ = 0;
        } else if (diligentDirectionalShadowRefresh_ &&
                   diligentDirectionalShadowRefresh_->readyToPublish) {
            diligentRenderer->publishDirectionalShadowMaps();
            diligentDirectionalShadowActiveCameras_ = diligentDirectionalShadowRefresh_->cameras;
            diligentDirectionalShadowCameras_ = diligentDirectionalShadowRefresh_->cameras;
            diligentDirectionalShadowUsesMoon_ = diligentDirectionalShadowRefresh_->usesMoon;
            diligentDirectionalShadowLastUpdateFrame_ = lightingFrameIndex_;
            diligentDirectionalShadowRefresh_.reset();
        }
    }

    const BodyPose chassis = simulation.chassisPose();
    const auto view = buildCameraViewMatrix(simulation, chassis);
    Matrix4 inverseView = {};
    if (!openbus::rendering::invertAffineMatrix(view, inverseView)) {
        throw std::runtime_error("Diligent vehicle preparation requires an invertible camera view");
    }
    const std::array<double, 3> eye = {inverseView[12], inverseView[13], inverseView[14]};
    const RenderViewContext playerContext = RenderViewContext::PlayerReflection;
    std::vector<std::pair<double, Vehicle*>> loadOrder;
    loadOrder.reserve(vehicles_.size());
    for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
        if (vehicle->mapTrafficRouteFinished ||
            (vehicle->followsMapTrafficRoute && !vehicle->mapTrafficTileActive)) {
            continue;
        }
        const std::array<double, 3>& position =
            vehicle.get() == playerVehicle_
                ? chassis.position
                : vehicle->trafficRenderPlacement.value_or(vehicle->placement).position;
        const double dx = position[0] - eye[0];
        const double dy = position[1] - eye[1];
        const double dz = position[2] - eye[2];
        loadOrder.emplace_back(dx * dx + dy * dy + dz * dz, vehicle.get());
    }
    std::sort(loadOrder.begin(), loadOrder.end(),
              [](const auto& left, const auto& right) { return left.first < right.first; });
    const auto modelLoadDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(4);
    for (const auto& [distanceSquared, vehicle] : loadOrder) {
        const RenderViewContext context =
            vehicle == playerVehicle_ ? playerContext : RenderViewContext::NonPlayer;
        vehicle->ensureLoaded(context, std::sqrt(distanceSquared), modelLoadDeadline);
    }

    std::vector<Vehicle*> liveVehicles;
    liveVehicles.reserve(vehicles_.size());
    for (const auto& [distanceSquared, vehicle] : loadOrder) {
        static_cast<void>(distanceSquared);
        liveVehicles.push_back(vehicle);
    }
    static_cast<void>(
        openbus::app::vehicle::prepareDiligentVehicleAssets(liveVehicles, *diligentRenderer));

    if (mapRenderer_ == nullptr) {
        static_cast<void>(diligentRenderer->retainHumanAssets({}));
        return;
    }
    std::vector<std::string> liveHumanModelKeys;
    std::unordered_set<std::string> uniqueHumanModelKeys;
    const std::size_t maximumModelCount = scheduledPassengerHumanModels_.size() +
                                          humanTrafficActors_.size() +
                                          trafficFleet_.vehicles.size();
    liveHumanModelKeys.reserve(maximumModelCount);
    uniqueHumanModelKeys.reserve(maximumModelCount);
    const auto prepareHumanModel = [&](const std::filesystem::path& path) {
        const std::string key = openbus::pathToUtf8(path.lexically_normal());
        if (key.empty() || !uniqueHumanModelKeys.insert(key).second) {
            return;
        }
        liveHumanModelKeys.push_back(key);
        auto source = diligentHumanRenderSources_.find(key);
        if (source == diligentHumanRenderSources_.end()) {
            std::optional<openbus::rendering::HumanTrafficRenderSource> loadedSource =
                mapRenderer_->humanTrafficRenderSource(path);
            if (!loadedSource.has_value()) {
                return;
            }
            double radiusSquared = 0.0;
            for (const auto& [materialIndex, vertices] :
                 loadedSource->geometry.verticesByMaterial) {
                static_cast<void>(materialIndex);
                for (const auto& vertex : vertices) {
                    const double x = vertex.x;
                    const double y = vertex.y;
                    const double z = vertex.z;
                    radiusSquared = (std::max)(radiusSquared, x * x + y * y + z * z);
                }
            }
            diligentHumanBoundingRadii_.insert_or_assign(key, std::sqrt(radiusSquared));
            source =
                diligentHumanRenderSources_
                    .emplace(key,
                             std::make_shared<const openbus::rendering::HumanTrafficRenderSource>(
                                 std::move(*loadedSource)))
                    .first;
        }
        static_cast<void>(
            openbus::rendering::prepareDiligentHumanAsset(*diligentRenderer, key, *source->second));
    };
    for (const std::filesystem::path& path : scheduledPassengerHumanModels_) {
        prepareHumanModel(path);
    }
    for (const HumanTrafficState& human : humanTrafficActors_) {
        prepareHumanModel(std::filesystem::path(human.actor.modelPath));
    }
    for (const TrafficVehicleState& trafficVehicle : trafficFleet_.vehicles) {
        if (trafficVehicle.vehicle != nullptr && trafficVehicle.populationEnabled &&
            trafficVehicle.vehicle->mapTrafficTileActive && trafficVehicle.actor.driverModelPath) {
            prepareHumanModel(std::filesystem::path(*trafficVehicle.actor.driverModelPath));
        }
    }
    static_cast<void>(diligentRenderer->retainHumanAssets(liveHumanModelKeys));
#else
    static_cast<void>(simulation);
#endif
}

void RenderLoop::drawDiligentScene(const BusSimulation& simulation, const World& world) {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    static const bool mirrorSceneryInstancing = openbus::rendering::parseEnabledFlag(
        openbus::getEnvironment("OPENBUS_MIRROR_SCENERY_INSTANCING"));
    static const bool mirrorSceneryInstancingDiagnostics = openbus::rendering::parseEnabledFlag(
        openbus::getEnvironment("OPENBUS_MIRROR_SCENERY_INSTANCING_DIAGNOSTICS"));
    openbus::rendering::TraceScope sceneTrace("render", "RenderLoop::drawDiligentScene.total");
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("Diligent scene submission requires the Diligent frame presenter");
    }
    if (diligentRenderer->isSuspended()) {
        diligentMotionHistory_.invalidate();
        diligentRenderer->invalidateHistory();
        diligentRenderer->cancelUiFrame();
        return;
    }
    if (framebufferWidth_ <= 0 || framebufferHeight_ <= 0) {
        throw std::logic_error("Diligent scene submission requires a nonzero framebuffer");
    }
    if (diligentFrameId_ == std::numeric_limits<std::uint64_t>::max()) {
        throw std::overflow_error("Diligent frame identifier space is exhausted");
    }
    const auto graphicsOptions =
        openbus::app::makeDiligentGraphicsOptions(graphicsPreferences_.values);

    openbus::rendering::TraceScope setupTrace("render", "RenderLoop::drawDiligentScene.setup");
    openbus::rendering::TraceScope cameraSetupTrace(
        "render", "RenderLoop::drawDiligentScene.cameraAndVehicleVisibility");
    const BodyPose chassis = simulation.chassisPose();
    const auto view = buildCameraViewMatrix(simulation, chassis);
    const double cameraNearPlane = playerVehicle_ == nullptr || isExteriorView()
                                       ? openbus::rendering::EXTERIOR_CAMERA_NEAR_PLANE_METERS
                                       : openbus::rendering::CAMERA_NEAR_PLANE_METERS;
    const auto projection = openbus::rendering::makePerspectiveMatrix(
        static_cast<double>(framebufferWidth_), static_cast<double>(framebufferHeight_),
        currentFieldOfView(), cameraNearPlane);
    const auto& paniniPreferences = activeGraphicsPreferences_;
    const bool paniniEnabled = paniniPreferences.paniniProjection && !renderingReflection_ &&
                               diligentDebugView_ == openbus::rendering::DiligentDebugView::None &&
                               paniniPreferences.paniniStrength > 0.0;
    const std::optional<openbus::rendering::PaniniProjection> paniniProjection =
        paniniEnabled
            ? std::optional<openbus::rendering::PaniniProjection>(
                  openbus::rendering::makePaniniProjection(static_cast<double>(framebufferWidth_),
                                                           static_cast<double>(framebufferHeight_),
                                                           currentFieldOfView(),
                                                           paniniPreferences.paniniStrength))
            : std::nullopt;
    trafficCameraViewProjection_ = openbus::rendering::multiplyMatrix4(projection, view);
    const auto mainCameraPose = openbus::rendering::cameraPoseFromViewMatrix(view);
    const std::array<double, 3> cameraPosition = mainCameraPose.position;
    lastMainCameraPose_ = {mainCameraPose.position,
                           std::atan2(mainCameraPose.forward[1], mainCameraPose.forward[0]),
                           std::asin(std::clamp(mainCameraPose.forward[2], -1.0, 1.0))};
    lastMainCameraPoseValid_ = true;
    const auto camera = openbus::app::makeDiligentCameraView(view, projection, cameraPosition,
                                                             framebufferWidth_, framebufferHeight_);
    const RenderViewContext playerContext = renderingReflection_ || isExteriorView()
                                                ? RenderViewContext::PlayerExterior
                                                : RenderViewContext::PlayerInterior;
    const auto vehicleWorldTransform = [&](const Vehicle& vehicle) {
        const Matrix4 localModelOffset =
            openbus::rendering::translationMatrix({0.0, 0.0, vehicle.modelOffsetZ});
        if (&vehicle == playerVehicle_) {
            return openbus::rendering::multiplyMatrix4(openbus::rendering::poseMatrix(chassis),
                                                       localModelOffset);
        }
        if (vehicle.odeSimulation != nullptr) {
            return openbus::rendering::multiplyMatrix4(
                openbus::rendering::poseMatrix(vehicle.odeSimulation->chassisPose()),
                localModelOffset);
        }

        VehiclePlacement placement = vehicle.trafficRenderPlacement.value_or(vehicle.placement);
        if (mapRenderer_ != nullptr && !vehicle.followsMapTrafficRoute) {
            placement.position[2] =
                mapRenderer_->terrainHeightAt(placement.position[0], placement.position[1])
                    .value_or(placement.position[2]);
        }
        const VehiclePlacement modelRoot =
            openbus::rendering::makeModelRootPlacement(placement, vehicle.modelOffsetZ);
        Matrix4 worldTransform = openbus::rendering::translationMatrix(modelRoot.position);
        worldTransform = openbus::rendering::multiplyMatrix4(
            worldTransform,
            openbus::rendering::rotationMatrix(placement.yawDegrees, 0.0, 0.0, 1.0));
        worldTransform = openbus::rendering::multiplyMatrix4(
            worldTransform,
            openbus::rendering::rotationMatrix(-placement.pitchDegrees, 0.0, 1.0, 0.0));
        worldTransform = openbus::rendering::multiplyMatrix4(
            worldTransform,
            openbus::rendering::rotationMatrix(placement.rollDegrees, 1.0, 0.0, 0.0));
        return openbus::rendering::multiplyMatrix4(worldTransform, localModelOffset);
    };
    const auto vehicleGroundShadowTransform = [&](const Vehicle& vehicle,
                                                  const Matrix4& modelToWorld) {
        const bool hasGroundShadow =
            std::any_of(vehicle.displayLists.begin(), vehicle.displayLists.end(),
                        [](const Vehicle::DisplayPart& part) { return part.isShadow; });
        if (!hasGroundShadow) {
            return openbus::rendering::identityMatrix();
        }

        const BusSimulation* physics =
            &vehicle == playerVehicle_ ? &simulation : vehicle.odeSimulation;
        std::optional<double> groundPlaneZ;
        if (physics != nullptr) {
            groundPlaneZ = physics->groundHeightAtChassisOrigin();
        }
        if (!groundPlaneZ && mapRenderer_ != nullptr) {
            groundPlaneZ = mapRenderer_->terrainHeightAt(modelToWorld[12], modelToWorld[13]);
        }
        if (!groundPlaneZ && physics == nullptr) {
            const VehiclePlacement placement =
                vehicle.trafficRenderPlacement.value_or(vehicle.placement);
            groundPlaneZ = placement.position[2];
        }
        if (!groundPlaneZ) {
            groundPlaneZ = modelToWorld[14];
        }
        return openbus::rendering::makeGroundShadowTransform(modelToWorld, *groundPlaneZ);
    };
    std::optional<openbus::rendering::ViewFrustum> vehicleVisibilityFrustum =
        openbus::rendering::buildViewFrustum(projection);
    for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
        if (vehicle->mapTrafficRouteFinished ||
            (vehicle->followsMapTrafficRoute && !vehicle->mapTrafficTileActive) ||
            !vehicle->loaded || vehicle->displayLists.empty()) {
            continue;
        }
        const RenderViewContext context =
            vehicle.get() == playerVehicle_ ? playerContext : RenderViewContext::NonPlayer;
        if (vehicle.get() == playerVehicle_) {
            vehicle->prepareVisiblePartLists(context);
        }
        const RenderViewContext reflectionContext =
            vehicle.get() == playerVehicle_ ? RenderViewContext::PlayerReflection : context;
        const Matrix4 modelView =
            openbus::rendering::multiplyMatrix4(view, vehicleWorldTransform(*vehicle));
        const Matrix4 visibilityModelView = openbus::rendering::multiplyMatrix4(
            modelView, openbus::rendering::translationMatrix({0.0, 0.0, -vehicle->modelOffsetZ}));
        vehicle->prepareReflectionVisibility(reflectionContext, visibilityModelView, projection,
                                             &vehicleVisibilityFrustum);
    }
    cameraSetupTrace.finish();

    openbus::rendering::TraceScope reflectionSetupTrace(
        "render", "RenderLoop::drawDiligentScene.configureReflections");
    openbus::rendering::TraceScope reflectionRequirementsTrace(
        "render", "RenderLoop::drawDiligentScene.configureReflections.aggregateRequirements");
    std::vector<Diligent::Uint32> reflectionTargetSizes;
    reflectionTargetSizes.reserve(vehicleCameras_.size());
    std::vector<bool> reflectionTargetNeeded;
    reflectionTargetNeeded.reserve(vehicleCameras_.size());
    const int maximumReflectionSize =
        openbus::rendering::configuredReflectionSize(graphicsPreferences_.values.reflectionSize);
    const auto userReflectionInterval =
        static_cast<std::uint64_t>(openbus::rendering::configuredReflectionInterval(
            graphicsPreferences_.values.reflectionInterval));
    const double userReflectionMaxFps = openbus::rendering::configuredReflectionMaxFps(
        graphicsPreferences_.values.reflectionMaxFps);
    const bool adaptiveRequested = openbus::rendering::configuredAdaptiveReflectionQuality(
        graphicsPreferences_.values.adaptiveReflectionQuality);
    const auto displayRefreshRate = reflectionDisplayRefreshRate(window_);
    static bool warnedMissingRefreshRate = false;
    if (adaptiveRequested && !displayRefreshRate && !warnedMissingRefreshRate) {
        gameLog.Warning("Adaptive reflections disabled: display refresh rate is unavailable");
        warnedMissingRefreshRate = true;
    }
    double targetFps = displayRefreshRate.value_or(0.0);
    if (frameTiming_.frameRateCap() > 0.0 && targetFps > 0.0) {
        targetFps = std::min(targetFps, frameTiming_.frameRateCap());
    }
    const auto reflectionDecision = adaptiveReflectionQuality_.update(
        glfwGetTime(), frameTiming_.averageRenderFps(), targetFps,
        adaptiveRequested && displayRefreshRate.has_value(), maximumReflectionSize,
        userReflectionInterval, userReflectionMaxFps);
    if (!reflectionQualityDecision_ || *reflectionQualityDecision_ != reflectionDecision) {
        const std::string inputs = "size=" + std::to_string(maximumReflectionSize) +
                                   " interval=" + std::to_string(userReflectionInterval) +
                                   " max_fps=" + std::to_string(userReflectionMaxFps) +
                                   " adaptive=" + (adaptiveRequested ? "true" : "false") +
                                   " adaptive_available=" + (displayRefreshRate ? "true" : "false");
        const std::string quality =
            "frame=" + std::to_string(diligentFrameId_ + 1) +
            " size=" + std::to_string(reflectionDecision.size) +
            " interval=" + std::to_string(reflectionDecision.interval) +
            " staggered=" + (reflectionDecision.stagger ? "true" : "false") +
            " reduced=" + (reflectionDecision.reduced ? "true" : "false");
        gameLog.Log("Reflection scheduling inputs: " + inputs);
        gameLog.Log("Effective reflection quality: " + quality);
        if (openbus::rendering::parseEnabledFlag(openbus::getEnvironment("OPENBUS_BENCHMARK"))) {
            Logger::Marker("BENCHMARK_REFLECTION_INPUTS " + inputs);
            Logger::Marker("BENCHMARK_REFLECTION_QUALITY " + quality);
        }
        reflectionQualityDecision_ = reflectionDecision;
    }
    const auto reflectionTargetSize = static_cast<Diligent::Uint32>(reflectionDecision.size);
    std::size_t reflectionIndex = 0;
    for (const VehicleCamera& cameraDefinition : vehicleCameras_) {
        if (cameraDefinition.kind != VehicleCameraKind::Reflexion &&
            cameraDefinition.kind != VehicleCameraKind::Reflexion2) {
            continue;
        }
        bool needed = false;
        if (!mirrorDebugView_) {
            for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
                if (vehicle->mapTrafficRouteFinished ||
                    (vehicle->followsMapTrafficRoute && !vehicle->mapTrafficTileActive) ||
                    !vehicle->loaded || vehicle->displayLists.empty() ||
                    !vehicle->needsReflectionTexture(reflectionIndex)) {
                    continue;
                }
                needed = true;
                break;
            }
        }
        reflectionTargetSizes.push_back(reflectionTargetSize);
        reflectionTargetNeeded.push_back(needed);
        ++reflectionIndex;
    }
    reflectionPreviouslyNeeded_.resize(reflectionTargetNeeded.size(), false);
    reflectionRequirementsTrace.finish();
    openbus::rendering::TraceScope reflectionTargetConfigurationTrace(
        "render", "RenderLoop::drawDiligentScene.configureReflections.configureTargets");
    diligentRenderer->configureReflectionTargets(reflectionTargetSizes, reflectionDecision.interval,
                                                 userReflectionMaxFps, reflectionDecision.stagger);
    reflectionTargetConfigurationTrace.finish();
    reflectionSetupTrace.finish();

    openbus::rendering::TraceScope mapResourceTrace(
        "map", "RenderLoop::drawDiligentScene.updateMapSceneryResources");
    const auto& sharedVariables = simulationState_.sharedVariables();
    const auto weatherBrightness = sharedVariables.environmentBrightness();
    const bool disableSceneryLights =
        sceneryLightLimitOverride_.has_value() && *sceneryLightLimitOverride_ == 0;
    const std::optional<double> mapLightBrightness =
        disableSceneryLights ? std::nullopt : weatherBrightness;
    const std::size_t sceneryLightLimit =
        sceneryLightLimitOverride_.has_value() && *sceneryLightLimitOverride_ > 0
            ? static_cast<std::size_t>(*sceneryLightLimitOverride_)
            : static_cast<std::size_t>(graphicsPreferences_.values.sceneryLightLimit);
    const int dayOfWeek = static_cast<int>(sharedVariables.get("dayofweek"));
    const auto& roadWeather = sharedVariables.roadWeather();
    const openbus::rendering::DiligentMapWeather mapWeather{
        static_cast<float>(roadWeather.groundSnow), static_cast<float>(roadWeather.snow),
        static_cast<float>(roadWeather.water),
        mapRenderer_ != nullptr ? mapRenderer_->activeTreeSeason() : 0};
    const double groundHeight =
        mapRenderer_ != nullptr
            ? mapRenderer_->terrainHeightAt(cameraPosition[0], cameraPosition[1]).value_or(0.0)
            : 0.0;
    auto environment = openbus::rendering::buildDiligentSceneEnvironment(
        view, sharedVariables.sunDirection(), weatherBrightness, false,
        cameraPosition[2] - groundHeight, sharedVariables.effectiveWeatherVisibilityMeters(),
        sharedVariables.weatherFogTopAboveGroundMeters());
    const bool weatherSunScattering =
        graphicsOptions.weatherQuality != openbus::rendering::DiligentWeatherQuality::Low;
    openbus::rendering::applyDiligentWeatherAtmosphere(
        environment, view, sharedVariables.sunDirection(), weatherBrightness,
        sharedVariables.effectiveWeatherVisibilityMeters(),
        sharedVariables.weatherFogTopAboveGroundMeters(), sharedVariables.weatherCloudType(),
        weatherSunScattering);
    const auto worldSunDirection = sharedVariables.sunDirection();
    const auto lunarLighting = sharedVariables.moonLighting();
    const bool moonAboveHorizon = lunarLighting && lunarLighting->altitudeDegrees > 2.0 &&
                                  lunarLighting->illuminatedFraction > 0.02;
    if (lunarLighting) {
        environment.moonDirection = lunarLighting->direction;
        environment.moonIlluminatedFraction = lunarLighting->illuminatedFraction;
    }
    constexpr double lunarSunAltitudeCutoverDegrees = -6.0;
    const bool useMoonForLighting =
        worldSunDirection && environment.sunAltitudeDegrees <= lunarSunAltitudeCutoverDegrees &&
        moonAboveHorizon;
    if (useMoonForLighting) {
        const double moonDiffuseIntensity = 0.08 * lunarLighting->illuminatedFraction;
        for (std::size_t row = 0; row < environment.lighting.lightDirectionView.size(); ++row) {
            environment.lighting.lightDirectionView[row] =
                static_cast<float>(view[row] * lunarLighting->direction[0] +
                                   view[row + 4] * lunarLighting->direction[1] +
                                   view[row + 8] * lunarLighting->direction[2]);
        }
        environment.lighting.diffuseIntensity = static_cast<float>(moonDiffuseIntensity);
    }
    std::optional<std::array<openbus::rendering::DirectionalShadowCascadeCamera,
                             openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT>>
        directionalShadowCameras;
    bool directionalShadowCascadesNeedUpdate = false;
    const bool useSunForDirectionalShadows =
        worldSunDirection && environment.sunAltitudeDegrees > lunarSunAltitudeCutoverDegrees;
    const bool hasDirectionalShadowLight = diligentRenderer->directionalShadowsEnabled() &&
                                           (useSunForDirectionalShadows || useMoonForLighting);
    const auto& directionalShadowLightDirection =
        useMoonForLighting ? lunarLighting->direction : environment.sunDirection;
    if (!hasDirectionalShadowLight) {
        diligentDirectionalShadowCameras_.reset();
        diligentDirectionalShadowActiveCameras_.reset();
        diligentDirectionalShadowRefresh_.reset();
        diligentDirectionalShadowUsesMoon_ = false;
        diligentDirectionalShadowLastUpdateFrame_ = 0;
    } else {
        environment.lighting.directionalShadowPcfTaps = graphicsOptions.directionalShadowPcfTaps;
        if (diligentDirectionalShadowRefresh_ &&
            diligentDirectionalShadowRefresh_->usesMoon != useMoonForLighting) {
            diligentDirectionalShadowRefresh_.reset();
        }
        directionalShadowCascadesNeedUpdate =
            !diligentDirectionalShadowRefresh_ &&
            (!diligentDirectionalShadowActiveCameras_ ||
             diligentDirectionalShadowUsesMoon_ != useMoonForLighting ||
             lightingFrameIndex_ - diligentDirectionalShadowLastUpdateFrame_ >=
                 graphicsOptions.directionalShadowUpdateInterval);
        if (directionalShadowCascadesNeedUpdate) {
            diligentDirectionalShadowCameras_ =
                openbus::rendering::makeDirectionalShadowCascadeCameras(
                    view, projection, cameraNearPlane, graphicsOptions.directionalShadowDistance,
                    directionalShadowLightDirection, graphicsOptions.directionalShadowResolution,
                    diligentRenderer->device().GetDeviceInfo().NDC.MinZ);
            directionalShadowCameras = diligentDirectionalShadowCameras_;
        }
        if (diligentDirectionalShadowActiveCameras_ &&
            diligentDirectionalShadowUsesMoon_ == useMoonForLighting) {
            Matrix4 worldFromView = {};
            if (!openbus::rendering::invertAffineMatrix(view, worldFromView)) {
                throw std::runtime_error(
                    "Directional shadow preparation requires an invertible camera view");
            }
            for (std::size_t cascade = 0;
                 cascade < openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT; ++cascade) {
                environment.lighting.directionalShadowClipFromView[cascade] =
                    openbus::rendering::multiplyMatrix4(
                        (*diligentDirectionalShadowActiveCameras_)[cascade].clipFromWorld,
                        worldFromView);
                environment.lighting.directionalShadowSplitDepths[cascade] = static_cast<float>(
                    (*diligentDirectionalShadowActiveCameras_)[cascade].splitDepth);
            }
            environment.lighting.directionalShadowsEnabled = true;
        }
    }
    openbus::app::DiligentMapSceneryUpdate emptySceneryUpdate;
    if (mapRenderer_ != nullptr) {
        if (diligentMapSceneryUpdateCache_ == nullptr) {
            diligentMapSceneryUpdateCache_ =
                std::make_unique<openbus::app::DiligentMapSceneryUpdate>();
        }
        openbus::app::updateDiligentMapScenery(*diligentRenderer, *mapRenderer_,
                                               *diligentMapSceneryUpdateCache_);
    }
    openbus::app::DiligentMapSceneryUpdate& sceneryUpdate =
        diligentMapSceneryUpdateCache_ != nullptr ? *diligentMapSceneryUpdateCache_
                                                  : emptySceneryUpdate;
    mapResourceTrace.finish();

    const bool mouseSteeringUiOwnsCursor = paused_ || pauseMenuOpen_ || mainMenuGraphicsOpen_ ||
                                           displayPreviewPending_ || debugMenuOpen_ ||
                                           openPlayerTimetablePopup_;
    const bool mouseSteeringCursorVisible = openbus::app::input::mouseSteeringCursorVisible(
        mouseControlEnabled_, gameMouseInputCaptured_, mouseSteeringUiOwnsCursor, mouseLookEnabled_,
        freeCameraEnabled_, playerVehicle_ != nullptr);
    const bool clickableHoverEnabled =
        window_ != nullptr && !paused_ && !pauseMenuOpen_ && !mainMenuGraphicsOpen_ &&
        !displayPreviewPending_ && !debugMenuOpen_ && !openPlayerTimetablePopup_ &&
        !gameMouseInputCaptured_ && !mouseControlEnabled_ && !mouseLookEnabled_ &&
        !freeCameraEnabled_ && playerVehicle_ != nullptr &&
        (playerVehicle_->scripts || mapRenderer_ != nullptr);
    if (!clickableHoverEnabled) {
        clickableHoverCacheValid_ = false;
        clickableHoverCacheHit_ = false;
        if (window_ != nullptr && !mouseLookEnabled_) {
            glfwSetCursor(window_, mouseSteeringCursorVisible ? mouseSteeringCursor_ : nullptr);
        }
    } else {
        double cursorX = 0.0;
        double cursorY = 0.0;
        int windowWidth = 0;
        int windowHeight = 0;
        glfwGetCursorPos(window_, &cursorX, &cursorY);
        glfwGetWindowSize(window_, &windowWidth, &windowHeight);
        const double scaleX =
            windowWidth > 0 ? static_cast<double>(framebufferWidth_) / windowWidth : 0.0;
        const double scaleY =
            windowHeight > 0 ? static_cast<double>(framebufferHeight_) / windowHeight : 0.0;
        const double framebufferCursorX = cursorX * scaleX;
        const double framebufferCursorY = cursorY * scaleY;
        const auto pickingCursor =
            paniniProjection ? openbus::rendering::paniniScreenToPerspectivePixels(
                                   *paniniProjection, framebufferCursorX, framebufferCursorY,
                                   static_cast<double>(framebufferWidth_),
                                   static_cast<double>(framebufferHeight_))
                             : std::array<double, 2>{framebufferCursorX, framebufferCursorY};
        const int context = static_cast<int>(playerContext);
        const std::uint64_t sceneryRevision =
            sceneryUpdate.hasPlacementSnapshotRevision
                ? sceneryUpdate.placementSnapshotRevision
                : static_cast<std::uint64_t>(sceneryUpdate.placements.size());
        const double now = glfwGetTime();
        const bool cacheMatches =
            clickableHoverCacheValid_ && framebufferWidth_ == clickableHoverCacheWidth_ &&
            framebufferHeight_ == clickableHoverCacheHeight_ &&
            context == clickableHoverCacheContext_ &&
            cameraView_ == clickableHoverCacheCameraView_ &&
            playerVehicle_->diligentAssetGeneration == clickableHoverCacheRevision_ &&
            sceneryRevision == clickableHoverCacheSceneryRevision_ &&
            std::abs(cameraYaw_ - clickableHoverCacheCameraYaw_) <= 1.0e-8 &&
            std::abs(cameraPitch_ - clickableHoverCacheCameraPitch_) <= 1.0e-8 &&
            std::abs(viewLookYaw_ - clickableHoverCacheLookYaw_) <= 1.0e-8 &&
            std::abs(viewLookPitch_ - clickableHoverCacheLookPitch_) <= 1.0e-8 &&
            paniniEnabled == clickableHoverCachePaniniEnabled_ &&
            (!paniniEnabled || std::abs(paniniPreferences.paniniStrength -
                                        clickableHoverCachePaniniStrength_) <= 1.0e-8) &&
            std::abs(framebufferCursorX - clickableHoverCacheX_) < 1.0 &&
            std::abs(framebufferCursorY - clickableHoverCacheY_) < 1.0 &&
            now - clickableHoverCacheTimestamp_ < clickableHoverRefreshInterval_;
        if (!cacheMatches) {
            clickableHoverCacheHit_ = false;
            if (windowWidth > 0 && windowHeight > 0) {
                double vehicleDepth = std::numeric_limits<double>::max();
                bool vehicleHit = false;
                if (playerVehicle_->scripts) {
                    const Matrix4 playerRootTransform = openbus::rendering::multiplyMatrix4(
                        vehicleWorldTransform(*playerVehicle_),
                        openbus::rendering::translationMatrix(
                            {0.0, 0.0, -playerVehicle_->modelOffsetZ}));
                    const Matrix4 playerModelView =
                        openbus::rendering::multiplyMatrix4(view, playerRootTransform);
                    vehicleHit =
                        !playerVehicle_
                             ->mouseEventAt(pickingCursor[0], pickingCursor[1], framebufferWidth_,
                                            framebufferHeight_, playerContext, playerModelView,
                                            projection, &vehicleDepth)
                             .empty();
                }
                const auto sceneryPick =
                    mapRenderer_ != nullptr
                        ? openbus::app::pickDiligentMapSceneryMouseEvent(
                              sceneryUpdate, pickingCursor[0], pickingCursor[1], framebufferWidth_,
                              framebufferHeight_, view, projection, cameraPosition)
                        : std::nullopt;
                clickableHoverCacheHit_ = vehicleHit || (sceneryPick.has_value() &&
                                                         sceneryPick->viewDepth < vehicleDepth);
            }
            clickableHoverCacheValid_ = true;
            clickableHoverCacheX_ = framebufferCursorX;
            clickableHoverCacheY_ = framebufferCursorY;
            clickableHoverCacheWidth_ = framebufferWidth_;
            clickableHoverCacheHeight_ = framebufferHeight_;
            clickableHoverCacheContext_ = context;
            clickableHoverCacheCameraView_ = cameraView_;
            clickableHoverCacheCameraYaw_ = cameraYaw_;
            clickableHoverCacheCameraPitch_ = cameraPitch_;
            clickableHoverCacheLookYaw_ = viewLookYaw_;
            clickableHoverCacheLookPitch_ = viewLookPitch_;
            clickableHoverCachePaniniEnabled_ = paniniEnabled;
            clickableHoverCachePaniniStrength_ = paniniPreferences.paniniStrength;
            clickableHoverCacheRevision_ = playerVehicle_->diligentAssetGeneration;
            clickableHoverCacheSceneryRevision_ = sceneryRevision;
            clickableHoverCacheTimestamp_ = now;
        }
        glfwSetCursor(window_, clickableHoverCacheHit_ ? clickableCursor_ : nullptr);
    }

    const auto releaseMouseEvent = [this](const std::string& event) {
        const std::uint64_t sceneryMotionId = std::exchange(activeSceneryMouseMotionObjectId_, 0);
        if (sceneryMotionId != 0) {
            if (mapRenderer_ != nullptr) {
                static_cast<void>(mapRenderer_->invokeSceneryMouseRelease(sceneryMotionId, event));
            }
        } else if (playerVehicle_ != nullptr && playerVehicle_->scripts) {
            playerVehicle_->scripts->invokeMouseRelease(event);
        }
    };
    const auto dragMouseEvent = [this](const std::string& event, double deltaX, double deltaY,
                                       double cursorX, double cursorY) {
        if (activeSceneryMouseMotionObjectId_ != 0) {
            if (mapRenderer_ != nullptr) {
                static_cast<void>(mapRenderer_->invokeSceneryMouseDrag(
                    activeSceneryMouseMotionObjectId_, event, static_cast<float>(deltaX),
                    static_cast<float>(deltaY), static_cast<float>(cursorX),
                    static_cast<float>(cursorY)));
            }
        } else if (playerVehicle_ != nullptr && playerVehicle_->scripts) {
            playerVehicle_->scripts->invokeMouseDrag(
                event, static_cast<float>(deltaX), static_cast<float>(deltaY),
                static_cast<float>(cursorX), static_cast<float>(cursorY));
        }
    };
    const bool mouseInteractionEnabled =
        mouseInteractionPending_ && !paused_ && !gameMouseInputCaptured_ && !mouseControlEnabled_ &&
        !mouseLookEnabled_ && !freeCameraEnabled_ && playerVehicle_ != nullptr &&
        (playerVehicle_->scripts || mapRenderer_ != nullptr);
    if (!mouseInteractionEnabled) {
        mouseInteraction_.cancel(releaseMouseEvent);
        pendingMouseClick_ = false;
    } else if (pendingMouseClick_ || (mouseInteraction_.active() && leftMousePressed_)) {
        int windowWidth = 0;
        int windowHeight = 0;
        glfwGetWindowSize(window_, &windowWidth, &windowHeight);
        if (windowWidth <= 0 || windowHeight <= 0) {
            gameLog.Warning("Cannot process mouse interaction with a zero-sized window");
            mouseInteraction_.cancel(releaseMouseEvent);
            pendingMouseClick_ = false;
        } else {
            const double scaleX = static_cast<double>(framebufferWidth_) / windowWidth;
            const double scaleY = static_cast<double>(framebufferHeight_) / windowHeight;
            if (pendingMouseClick_) {
                const double clickFramebufferX = pendingMouseClickX_ * scaleX;
                const double clickFramebufferY = pendingMouseClickY_ * scaleY;
                const auto pickingCursor =
                    paniniProjection ? openbus::rendering::paniniScreenToPerspectivePixels(
                                           *paniniProjection, clickFramebufferX, clickFramebufferY,
                                           static_cast<double>(framebufferWidth_),
                                           static_cast<double>(framebufferHeight_))
                                     : std::array<double, 2>{clickFramebufferX, clickFramebufferY};
                std::string vehicleEvent;
                double vehicleDepth = std::numeric_limits<double>::max();
                if (playerVehicle_->scripts) {
                    const Matrix4 playerRootTransform = openbus::rendering::multiplyMatrix4(
                        vehicleWorldTransform(*playerVehicle_),
                        openbus::rendering::translationMatrix(
                            {0.0, 0.0, -playerVehicle_->modelOffsetZ}));
                    const Matrix4 playerModelView =
                        openbus::rendering::multiplyMatrix4(view, playerRootTransform);
                    vehicleEvent = playerVehicle_->mouseEventAt(
                        pickingCursor[0], pickingCursor[1], framebufferWidth_, framebufferHeight_,
                        playerContext, playerModelView, projection, &vehicleDepth);
                }
                const auto sceneryPick =
                    mapRenderer_ != nullptr
                        ? openbus::app::pickDiligentMapSceneryMouseEvent(
                              sceneryUpdate, pickingCursor[0], pickingCursor[1], framebufferWidth_,
                              framebufferHeight_, view, projection, cameraPosition)
                        : std::nullopt;
                const bool selectScenery =
                    sceneryPick.has_value() && sceneryPick->viewDepth < vehicleDepth;
                const std::string event = selectScenery ? sceneryPick->event : vehicleEvent;
                mouseInteraction_.cancel(releaseMouseEvent);
                activeSceneryMouseMotionObjectId_ = selectScenery ? sceneryPick->motionObjectId : 0;
                mouseInteraction_.press(
                    event, pendingMouseClickX_, pendingMouseClickY_,
                    [this, selectScenery, sceneryMotionId = activeSceneryMouseMotionObjectId_](
                        const std::string& pressedEvent) {
                        if (selectScenery && mapRenderer_ != nullptr) {
                            static_cast<void>(mapRenderer_->invokeSceneryMouseEvent(sceneryMotionId,
                                                                                    pressedEvent));
                        } else if (playerVehicle_ != nullptr) {
                            static_cast<void>(playerVehicle_->handleMouseClick(pressedEvent));
                        }
                    },
                    releaseMouseEvent);
                pendingMouseClick_ = false;
                clickableHoverCacheValid_ = false;
            } else {
                mouseInteraction_.update(true, true, previousCursorX_, previousCursorY_,
                                         dragMouseEvent, releaseMouseEvent);
            }
        }
    } else if (mouseInteraction_.active()) {
        mouseInteraction_.update(true, false, 0.0, 0.0, dragMouseEvent, releaseMouseEvent);
    }
    mouseInteractionPending_ = false;

    int displayWidth = 0;
    int displayHeight = 0;
    glfwGetWindowSize(window_, &displayWidth, &displayHeight);
    const std::uint64_t frameId = ++diligentFrameId_;
    const double simulationTimestamp = simulation.simulationTime();
    if (frameId > 1 && simulationTimestamp < diligentMotionHistory_.frame().timestampSeconds) {
        gameLog.Log("Simulation clock moved backwards; invalidating Diligent temporal history");
        diligentMotionHistory_.invalidate();
        diligentRenderer->invalidateHistory();
    }
    ++lightingFrameIndex_;
    if (lightingFrameIndex_ % 10 == 0) {
        spotlightShadowUpdateBudget_ = openbus::app::vehicle::adaptSpotlightShadowUpdateBudget(
            spotlightShadowUpdateBudget_, frameTiming_.averageRenderFps(),
            frameTiming_.frameRateCap());
    }
    std::vector<std::pair<std::pair<int, std::size_t>, openbus::map::MapTrafficPose>>
        diligentWaitingPassengerRenderedPoses;
    setupTrace.finish();
    openbus::rendering::TraceScope renderFrameCallerTrace(
        "render", "RenderLoop::drawDiligentScene.renderFrameCaller");
    const bool rendered = diligentRenderer->renderFrame(
        diligentMotionHistory_, frameId, simulationTimestamp, camera, displayWidth, displayHeight,
        environment,
        [&](openbus::rendering::DiligentFrameRenderer& renderer) {
            openbus::rendering::TraceScope drawStateTrace(
                "render", "RenderLoop::drawDiligentScene.prepareDrawStates");
            openbus::rendering::TraceScope environmentTrace(
                "render", "RenderLoop::drawDiligentScene.prepareWeatherAndMapLighting");
            static_cast<void>(renderer.drawWeatherClouds(
                sharedVariables.weatherCloudType(),
                sharedVariables.weatherCloudBaseAboveGroundMeters(),
                sharedVariables.weatherWindDirectionDegrees(),
                sharedVariables.weatherWindSpeedMetersPerSecond(), weatherBrightness, groundHeight,
                simulation.simulationTime()));
            if (mapRenderer_ != nullptr) {
                openbus::app::uploadDiligentMapLightsForEnvironment(
                    renderer, *mapRenderer_, view, cameraPosition, mapLightBrightness,
                    sceneryLightLimit);
            }
            std::vector<LightDebugSource> lightDebugSources;
            if (lightSourceDebugOverlay_ && mapRenderer_ != nullptr) {
                const auto sceneryLights = mapRenderer_->activeSceneryLights();
                lightDebugSources.reserve(sceneryLights.size());
                for (std::size_t index = 0; index < sceneryLights.size(); ++index) {
                    LightDebugSource source;
                    source.kind = LightDebugSource::Kind::Scenery;
                    source.position = sceneryLights[index].position;
                    source.range = sceneryLights[index].radius;
                    source.label = "Map " + std::to_string(index);
                    lightDebugSources.push_back(std::move(source));
                }
            }
            environmentTrace.finish();
            Diligent::ITextureView& fallbackTexture = renderer.fallbackTexture();
            std::vector<openbus::app::vehicle::DiligentVehicleSceneDrawState> vehicleDrawStates;
            vehicleDrawStates.reserve(vehicles_.size());
            std::vector<openbus::app::vehicle::SpotlightCandidate> vehicleSpotlightCandidates;
            vehicleSpotlightCandidates.reserve(vehicles_.size());
            const auto spotlightFrustum = openbus::rendering::buildViewFrustum(projection);
            struct DiligentSpotlightSource {
                openbus::rendering::VehicleSpotlight worldLight;
                double selection = -1.0;
                double distance = 0.0;
                bool player = false;
                std::size_t sourceIndex = 0;
            };
            std::unordered_map<std::uint64_t,
                               std::unordered_map<std::size_t, DiligentSpotlightSource>>
                diligentSpotlightSources;
            diligentSpotlightSources.reserve(vehicles_.size());
            openbus::rendering::TraceScope vehiclePreparationTrace(
                "render", "RenderLoop::drawDiligentScene.prepareVehicleDrawStates");
            for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
                if (vehicle->mapTrafficRouteFinished ||
                    (vehicle->followsMapTrafficRoute && !vehicle->mapTrafficTileActive) ||
                    !vehicle->loaded || vehicle->displayLists.empty()) {
                    continue;
                }
                const RenderViewContext context =
                    vehicle.get() == playerVehicle_ ? playerContext : RenderViewContext::NonPlayer;
                const Matrix4 worldTransform = vehicleWorldTransform(*vehicle);
                const Matrix4 modelView = openbus::rendering::multiplyMatrix4(view, worldTransform);
                const Matrix4 groundShadowTransform =
                    vehicleGroundShadowTransform(*vehicle, worldTransform);
                if (!vehicle->spotlights.empty()) {
                    const double spotlightSelection = vehicle->variables.get("spot_select");
                    const auto spotlightStatus = openbus::app::vehicle::spotlightSelectionStatus(
                        vehicle->spotlights.size(), spotlightSelection);
                    const std::size_t selectedSpotlightIndex =
                        spotlightStatus == openbus::app::vehicle::SpotlightStatus::Active
                            ? static_cast<std::size_t>(std::nearbyint(spotlightSelection))
                            : std::numeric_limits<std::size_t>::max();
                    if (lightSourceDebugOverlay_) {
                        for (std::size_t index = 0; index < vehicle->spotlights.size(); ++index) {
                            const std::string sourceId =
                                index < vehicle->spotlightSourceIds.size()
                                    ? vehicle->spotlightSourceIds[index]
                                    : openbus::app::busOverrideLightId("spotlight", index);
                            if (!vehicle->busLightEnabled(sourceId)) {
                                continue;
                            }
                            openbus::rendering::VehicleSpotlight worldSpotlight;
                            if (openbus::app::vehicle::makeSpotlight(
                                    vehicle->spotlights, static_cast<double>(index), worldTransform,
                                    worldSpotlight) !=
                                openbus::app::vehicle::SpotlightStatus::Active) {
                                continue;
                            }
                            LightDebugSource source;
                            source.kind = LightDebugSource::Kind::VehicleSpotlight;
                            source.position = worldSpotlight.position;
                            source.direction = worldSpotlight.direction;
                            source.range = worldSpotlight.range;
                            source.outerAngleDegrees = worldSpotlight.outerAngleDegrees;
                            source.hasDirection = true;
                            const bool selectedByController =
                                spotlightStatus == openbus::app::vehicle::SpotlightStatus::Active &&
                                (selectedSpotlightIndex == index ||
                                 (index < vehicle->spotlightCopySourceIndices.size() &&
                                  vehicle->spotlightCopySourceIndices[index] ==
                                      selectedSpotlightIndex));
                            const bool forcedOn =
                                vehicle->busLightTemporaryOverride(sourceId).value_or(false);
                            source.active = (selectedByController || forcedOn) &&
                                            vehicle->busLightEnabled(sourceId);
                            source.label = "V" + std::to_string(vehicle->motionObjectId) + " S" +
                                           std::to_string(index);
                            lightDebugSources.push_back(std::move(source));
                        }
                    }
                    if (spotlightStatus == openbus::app::vehicle::SpotlightStatus::Invalid &&
                        !vehicle->invalidSpotlightLogged) {
                        gameLog.Warning(
                            "Ignoring invalid vehicle spotlight selection or parameters");
                        vehicle->invalidSpotlightLogged = true;
                    }
                    {
                        for (std::size_t index = 0; index < vehicle->spotlights.size(); ++index) {
                            const bool selectedByController =
                                spotlightStatus == openbus::app::vehicle::SpotlightStatus::Active &&
                                (index == selectedSpotlightIndex ||
                                 (index < vehicle->spotlightCopySourceIndices.size() &&
                                  vehicle->spotlightCopySourceIndices[index] ==
                                      selectedSpotlightIndex));
                            const std::string sourceId =
                                index < vehicle->spotlightSourceIds.size()
                                    ? vehicle->spotlightSourceIds[index]
                                    : openbus::app::busOverrideLightId("spotlight", index);
                            const bool forcedOn =
                                vehicle->busLightTemporaryOverride(sourceId).value_or(false);
                            if ((!selectedByController && !forcedOn) ||
                                !vehicle->busLightEnabled(sourceId)) {
                                continue;
                            }
                            openbus::rendering::VehicleSpotlight spotlight;
                            openbus::rendering::VehicleSpotlight worldSpotlight;
                            if (openbus::app::vehicle::makeSpotlight(
                                    vehicle->spotlights, static_cast<double>(index), modelView,
                                    spotlight) != openbus::app::vehicle::SpotlightStatus::Active) {
                                if (!vehicle->invalidSpotlightLogged) {
                                    gameLog.Warning("Ignoring invalid vehicle spotlight selection "
                                                    "or parameters");
                                    vehicle->invalidSpotlightLogged = true;
                                }
                                continue;
                            }
                            const std::array<double, 4> lightCenter = {spotlight.position[0],
                                                                       spotlight.position[1],
                                                                       spotlight.position[2], 1.0};
                            if (!openbus::rendering::sphereOutsideFrustum(
                                    spotlightFrustum, lightCenter, spotlight.range * 4.0)) {
                                vehicleSpotlightCandidates.push_back(
                                    {spotlight, vehicle.get() == playerVehicle_, 0.0,
                                     vehicle->motionObjectId, index});
                                if (openbus::app::vehicle::makeSpotlight(
                                        vehicle->spotlights, static_cast<double>(index),
                                        vehicleWorldTransform(*vehicle), worldSpotlight) ==
                                    openbus::app::vehicle::SpotlightStatus::Active) {
                                    diligentSpotlightSources[vehicle->motionObjectId]
                                        .insert_or_assign(
                                            index, DiligentSpotlightSource{
                                                       worldSpotlight, spotlightSelection,
                                                       std::hypot(spotlight.position[0],
                                                                  spotlight.position[1],
                                                                  spotlight.position[2]),
                                                       vehicle.get() == playerVehicle_, index});
                                }
                            }
                        }
                    }
                }
                if (lightSourceDebugOverlay_) {
                    for (std::size_t lightIndex = 0; lightIndex < vehicle->interiorLights.size();
                         ++lightIndex) {
                        const auto& light = vehicle->interiorLights[lightIndex];
                        const double controllerValue =
                            lightIndex < vehicle->interiorLightControllers.size() &&
                                    vehicle->interiorLightControllers[lightIndex].isNumeric
                                ? vehicle->interiorLightControllers[lightIndex].numericValue
                                : vehicle->variables.get(light.controller);
                        const auto position = openbus::rendering::transformPoint(
                            worldTransform,
                            {light.position[1], -light.position[0], light.position[2], 1.0});
                        LightDebugSource source;
                        source.kind = LightDebugSource::Kind::Interior;
                        source.position = {position[0], position[1], position[2]};
                        source.active =
                            (vehicle
                                 ->busLightTemporaryOverride(
                                     openbus::app::busOverrideLightId("interior", lightIndex))
                                 .value_or(false) ||
                             (std::isfinite(controllerValue) && controllerValue > 0.0)) &&
                            light.intensity > 0.0 &&
                            vehicle->busLightEnabled(
                                openbus::app::busOverrideLightId("interior", lightIndex));
                        source.label = "V" + std::to_string(vehicle->motionObjectId) + " I" +
                                       std::to_string(lightIndex);
                        lightDebugSources.push_back(std::move(source));
                    }
                    for (const Vehicle::InteriorLightCopy& copy : vehicle->interiorLightCopies) {
                        if (copy.sourceIndex >= vehicle->interiorLightControllers.size()) {
                            continue;
                        }
                        const ModelInteriorLight& light = copy.light;
                        const auto& controller =
                            vehicle->interiorLightControllers[copy.sourceIndex];
                        const double controllerValue =
                            controller.isNumeric ? controller.numericValue
                                                 : vehicle->variables.get(light.controller);
                        const auto position = openbus::rendering::transformPoint(
                            worldTransform,
                            {light.position[1], -light.position[0], light.position[2], 1.0});
                        LightDebugSource source;
                        source.kind = LightDebugSource::Kind::Interior;
                        source.position = {position[0], position[1], position[2]};
                        source.active =
                            (vehicle->busLightTemporaryOverride(copy.id).value_or(false) ||
                             (std::isfinite(controllerValue) && controllerValue > 0.0)) &&
                            light.intensity > 0.0 && vehicle->busLightEnabled(copy.id);
                        source.label =
                            "V" + std::to_string(vehicle->motionObjectId) + " " + copy.id;
                        lightDebugSources.push_back(std::move(source));
                    }

                    for (std::size_t partIndex = 0; partIndex < vehicle->displayLists.size();
                         ++partIndex) {
                        const Vehicle::DisplayPart& part = vehicle->displayLists[partIndex];
                        if (part.enhancedLightBatches.empty()) {
                            continue;
                        }
                        const Matrix4 partToWorld = openbus::rendering::multiplyMatrix4(
                            worldTransform, vehicle->animationTransformForPart(part));
                        for (const Vehicle::DisplayPart::EnhancedLightBatch& lightBatch :
                             part.enhancedLightBatches) {
                            if (lightBatch.lightIndex >= vehicle->enhancedLights.size()) {
                                continue;
                            }
                            const ModelEnhancedLight& light =
                                vehicle->enhancedLights[lightBatch.lightIndex];
                            const std::vector<double>& parameters = light.parameters;
                            if (parameters.size() < 3) {
                                continue;
                            }
                            const auto position = openbus::rendering::transformPoint(
                                partToWorld, {parameters[1], -parameters[0], parameters[2], 1.0});
                            LightDebugSource source;
                            source.kind = LightDebugSource::Kind::Enhanced;
                            source.position = {position[0], position[1], position[2]};
                            source.active = (vehicle->busLightTemporaryOverride(lightBatch.sourceId)
                                                 .value_or(false) ||
                                             (std::isfinite(lightBatch.currentBrightness) &&
                                              lightBatch.currentBrightness > 0.001)) &&
                                            vehicle->busLightEnabled(lightBatch.sourceId);
                            source.label = "V" + std::to_string(vehicle->motionObjectId) + " E" +
                                           std::to_string(lightBatch.lightIndex);
                            if (light.enhanced && parameters.size() >= 6) {
                                const auto direction = openbus::rendering::transformPoint(
                                    partToWorld,
                                    {parameters[4], -parameters[3], parameters[5], 0.0});
                                source.direction = {direction[0], direction[1], direction[2]};
                                source.hasDirection =
                                    std::hypot(direction[0], direction[1], direction[2]) > 1e-8;
                            }
                            lightDebugSources.push_back(std::move(source));
                        }
                    }
                }
                auto preparation = openbus::app::vehicle::prepareDiligentVehicleSceneDraw(
                    *vehicle, renderer, modelView, projection, context, environment.lighting, true,
                    &groundShadowTransform);
                if (preparation.drawState.has_value()) {
                    vehicleDrawStates.push_back(std::move(*preparation.drawState));
                }
            }
            const auto vehicleSpotlights = openbus::app::vehicle::selectSpotlights(
                vehicleSpotlightCandidates, openbus::rendering::vehicleSpotlightSelectionLimit());
            vehiclePreparationTrace.finish();
            struct PendingDiligentShadowUpdate {
                std::size_t slot = 0;
                openbus::rendering::SpotlightShadowCamera camera;
                openbus::rendering::Matrix4 clipFromView = {};
            };
            std::vector<PendingDiligentShadowUpdate> pendingShadowUpdates;
            pendingShadowUpdates.reserve(diligentSpotlightShadowSlots_.size());
            std::vector<openbus::rendering::DiligentSpotlightShadowBinding> spotlightShadowBindings(
                vehicleSpotlights.size());
            std::size_t shadowUpdatesRemaining =
                std::min(spotlightShadowUpdateBudget_, diligentSpotlightShadowSlots_.size());
            const auto minimumNdcZ = renderer.device().GetDeviceInfo().NDC.MinZ;
            struct DueDiligentShadowUpdate {
                std::size_t slot = 0;
                bool player = false;
                int interval = 1;
            };
            std::vector<DueDiligentShadowUpdate> dueShadowUpdates;
            std::vector<int> shadowUpdateIntervals(vehicleSpotlights.size(), 1);
            for (std::size_t index = 0;
                 index < vehicleSpotlights.size() && index < diligentSpotlightShadowSlots_.size();
                 ++index) {
                auto& slot = diligentSpotlightShadowSlots_[index];
                const auto vehicleSources =
                    diligentSpotlightSources.find(vehicleSpotlightCandidates[index].vehicleId);
                if (vehicleSources == diligentSpotlightSources.end()) {
                    slot = {};
                    continue;
                }
                const auto source =
                    vehicleSources->second.find(vehicleSpotlightCandidates[index].sourceIndex);
                if (source == vehicleSources->second.end()) {
                    slot = {};
                    continue;
                }
                const DiligentSpotlightSource& selected = source->second;
                if (slot.vehicleId != vehicleSpotlightCandidates[index].vehicleId ||
                    slot.sourceIndex != vehicleSpotlightCandidates[index].sourceIndex ||
                    openbus::app::vehicle::spotlightSelectionChanged(slot.selection,
                                                                     selected.selection)) {
                    slot = {};
                    slot.vehicleId = vehicleSpotlightCandidates[index].vehicleId;
                    slot.sourceIndex = vehicleSpotlightCandidates[index].sourceIndex;
                    slot.selection = selected.selection;
                }
                const int interval = selected.player
                                         ? 1
                                         : openbus::app::vehicle::aiSpotlightUpdateIntervalFrames(
                                               {selected.distance, 0.0, 0.0, false, false},
                                               aiSpotlightScheduleConfig_);
                shadowUpdateIntervals[index] = interval;
                const bool updateDue = selected.player || !slot.valid ||
                                       lightingFrameIndex_ - slot.lastUpdateFrame >=
                                           static_cast<std::uint64_t>(interval);
                if (updateDue) {
                    dueShadowUpdates.push_back({index, selected.player, interval});
                }
            }
            std::stable_sort(
                dueShadowUpdates.begin(), dueShadowUpdates.end(),
                [&](const DueDiligentShadowUpdate& first, const DueDiligentShadowUpdate& second) {
                    return openbus::app::vehicle::spotlightShadowUpdateBefore(
                        first.player, diligentSpotlightShadowSlots_[first.slot].lastUpdateFrame,
                        second.player, diligentSpotlightShadowSlots_[second.slot].lastUpdateFrame,
                        spotlightShadowUpdateBudget_, lightingFrameIndex_);
                });
            for (const DueDiligentShadowUpdate& due : dueShadowUpdates) {
                if (shadowUpdatesRemaining == 0) {
                    break;
                }
                auto& slot = diligentSpotlightShadowSlots_[due.slot];
                const auto vehicleSources =
                    diligentSpotlightSources.find(vehicleSpotlightCandidates[due.slot].vehicleId);
                if (vehicleSources == diligentSpotlightSources.end()) {
                    continue;
                }
                const auto source =
                    vehicleSources->second.find(vehicleSpotlightCandidates[due.slot].sourceIndex);
                if (source == vehicleSources->second.end()) {
                    continue;
                }
                const auto shadowCamera =
                    openbus::rendering::makeSpotlightShadowCamera(source->second.worldLight);
                if (!shadowCamera) {
                    slot.valid = false;
                    slot.camera.reset();
                    continue;
                }
                const auto clipFromView =
                    openbus::rendering::buildDiligentSpotlightShadowClipFromView(*shadowCamera,
                                                                                 view, minimumNdcZ);
                if (!clipFromView) {
                    slot.valid = false;
                    slot.camera.reset();
                    continue;
                }
                slot.valid = false;
                slot.camera.reset();
                pendingShadowUpdates.push_back({due.slot, *shadowCamera, *clipFromView});
                --shadowUpdatesRemaining;
            }
            openbus::rendering::TraceScope humanPreparationTrace(
                "render", "RenderLoop::drawDiligentScene.prepareHumanDrawStates");
            std::vector<openbus::rendering::DiligentHumanPlacementSceneDrawState> humanDrawStates;
            humanDrawStates.reserve(humanTrafficActors_.size() + alightedPassengers_.size() +
                                    trafficFleet_.vehicles.size());
            const auto appendHumanPlacement =
                [&](const std::filesystem::path& modelPath,
                    const openbus::map::MapTrafficPose& pose, double gaitPhaseRadians,
                    double gaitWeight, std::optional<openbus::rendering::HumanSeatPose> seat,
                    openbus::rendering::MotionObjectKey motionKey) {
                    const std::string modelKey = openbus::pathToUtf8(modelPath.lexically_normal());
                    const auto source = diligentHumanRenderSources_.find(modelKey);
                    const auto radius = diligentHumanBoundingRadii_.find(modelKey);
                    if (source == diligentHumanRenderSources_.end() ||
                        radius == diligentHumanBoundingRadii_.end()) {
                        return false;
                    }
                    auto placement = openbus::rendering::prepareDiligentHumanTrafficPlacement(
                        renderer, modelKey, *source->second, pose, gaitPhaseRadians, gaitWeight,
                        seat, radius->second, {motionKey.object, 0, motionKey.subObject}, motionKey,
                        environment.lighting);
                    if (!placement.has_value()) {
                        return false;
                    }
                    humanDrawStates.push_back(std::move(*placement));
                    return true;
                };
            for (const HumanTrafficState& human : humanTrafficActors_) {
                if (!human.populationEnabled) {
                    continue;
                }
                const auto pose = openbus::map::sampleMapTrafficRoute(
                    human.actor.route, human.actor.distanceMeters, human.actor.lateralOffsetMeters);
                if (!pose.has_value()) {
                    throw std::runtime_error("Cannot sample a pedestrian render pose");
                }
                appendHumanPlacement(std::filesystem::path(human.actor.modelPath), *pose,
                                     human.gait.phaseRadians, human.gait.weight, std::nullopt,
                                     {human.motionObjectId, 0});
            }
            if (!scheduledPassengerHumanModels_.empty() && lastMainCameraPoseValid_) {
                for (const auto& passenger : alightedPassengers_) {
                    const auto pose = openbus::app::passengerPedestrianHandoffPose(passenger);
                    if (std::hypot(pose.position[0] - lastMainCameraPose_.position[0],
                                   pose.position[1] - lastMainCameraPose_.position[1]) <= 75.0) {
                        const auto& model =
                            scheduledPassengerHumanModels_[passenger.modelIndex %
                                                           scheduledPassengerHumanModels_.size()];
                        appendHumanPlacement(
                            model, pose,
                            openbus::app::passengerWalkingGaitPhase(
                                passenger.travelledMeters /
                                openbus::app::passengerApproachSpeedMetersPerSecond),
                            1.0, std::nullopt, {passenger.motionObjectId, 0});
                    }
                }
            }
            const auto trafficVehicleRenderPose = [](const TrafficVehicleState& trafficVehicle)
                -> std::optional<openbus::map::MapTrafficPose> {
                auto pose = openbus::map::sampleMapTrafficActorPose(
                    trafficVehicle.actor, trafficVehicle.actor.distanceMeters);
                if (!pose || trafficVehicle.vehicle == nullptr) {
                    return pose;
                }
                pose->position[2] += trafficVehicle.vehicle->aiDeltaHeight;
                if (trafficVehicle.vehicle->trafficRenderPlacement) {
                    const VehiclePlacement& rendered =
                        *trafficVehicle.vehicle->trafficRenderPlacement;
                    pose->position = rendered.position;
                    pose->headingRadians = (90.0 - rendered.yawDegrees) * std::numbers::pi / 180.0;
                    pose->pitchRadians = rendered.pitchDegrees * std::numbers::pi / 180.0;
                    pose->rollRadians = rendered.rollDegrees * std::numbers::pi / 180.0;
                }
                return pose;
            };
            for (const TrafficVehicleState& trafficVehicle : trafficFleet_.vehicles) {
                if (trafficVehicle.vehicle == nullptr || !trafficVehicle.populationEnabled ||
                    !trafficVehicle.vehicle->mapTrafficTileActive ||
                    !trafficVehicle.actor.driverModelPath ||
                    !trafficVehicle.vehicle->sharedDefinition) {
                    continue;
                }
                auto vehiclePose = trafficVehicleRenderPose(trafficVehicle);
                if (!vehiclePose) {
                    throw std::runtime_error("Cannot sample an AI traffic driver render pose");
                }
                const auto driverPlacement = openbus::app::makeAiDriverPlacement(
                    std::filesystem::path(*trafficVehicle.actor.driverModelPath),
                    trafficVehicle.vehicle->sharedDefinition->vehicleConfiguration.driverPosition,
                    *vehiclePose, trafficVehicle.vehicle->motionObjectId);
                if (!driverPlacement) {
                    continue;
                }
                appendHumanPlacement(
                    driverPlacement->modelPath, driverPlacement->pose, 0.0, 0.0,
                    openbus::rendering::HumanSeatPose{driverPlacement->seatHeightMeters, 1.0},
                    driverPlacement->motionKey);
            }
            const auto appendSeatedPassengers = [&](Vehicle& bus,
                                                    const openbus::map::MapTrafficPose& busPose,
                                                    std::size_t modelOffset) {
                if (!bus.passengers || scheduledPassengerHumanModels_.empty() ||
                    !lastMainCameraPoseValid_ ||
                    std::hypot(busPose.position[0] - lastMainCameraPose_.position[0],
                               busPose.position[1] - lastMainCameraPose_.position[1]) > 75.0) {
                    return;
                }
                auto& service = bus.passengers->service;
                const auto cabinSections = passengerCabinSectionPoses(bus, busPose, true);
                std::vector<std::size_t> alightingSeats;
                if (const auto seat = service.alightingSeatIndex()) {
                    alightingSeats.push_back(*seat);
                }
                alightingSeats.insert(alightingSeats.end(),
                                      service.queuedAlightingSeatIndices().begin(),
                                      service.queuedAlightingSeatIndices().end());
                for (std::size_t seatIndex = 0; seatIndex < service.seatCount(); ++seatIndex) {
                    if (service.passengerCountOnSeat(seatIndex) == 0 ||
                        std::find(alightingSeats.begin(), alightingSeats.end(), seatIndex) !=
                            alightingSeats.end()) {
                        continue;
                    }
                    const std::size_t sectionIndex = bus.passengers->sectionIndexForSeat(seatIndex);
                    const auto& cabin = bus.passengers->sectionConfiguration(sectionIndex);
                    const auto& seat =
                        cabin.passengerPositions.at(bus.passengers->localSeatIndex(seatIndex));
                    const auto passengerPose =
                        passengerCabinSeatPose(cabinSections.at(sectionIndex).pose, seat);
                    const std::size_t modelIndex =
                        service.passengerModelIndexOnSeat(seatIndex).value_or(modelOffset +
                                                                              seatIndex) %
                        scheduledPassengerHumanModels_.size();
                    const auto animation = openbus::rendering::makeDiligentPassengerAnimation(
                        seat.seatHeight, {1.0, 1.0});
                    appendHumanPlacement(scheduledPassengerHumanModels_[modelIndex], passengerPose,
                                         0.0, animation.gaitWeight, animation.seat,
                                         openbus::app::seatedPassengerMotionObjectKey(
                                             bus.motionObjectId, seatIndex));
                }
            };
            const auto appendPassengerTransitions =
                [&](Vehicle& bus, const openbus::map::MapTrafficPose& busPose,
                    std::size_t modelOffset, const openbus::map::MapTrafficActor* routeActor,
                    const openbus::map::MapTrafficPassengerStop* boardingStop,
                    const std::optional<openbus::map::MapTrafficPose>& stopPose,
                    const BodyPose* playerChassis) {
                    if (!bus.passengers || boardingStop == nullptr || !stopPose ||
                        scheduledPassengerHumanModels_.empty() || !lastMainCameraPoseValid_ ||
                        bus.passengers->service.currentStopId() != boardingStop->stopId ||
                        std::hypot(busPose.position[0] - lastMainCameraPose_.position[0],
                                   busPose.position[1] - lastMainCameraPose_.position[1]) > 75.0 ||
                        std::hypot(stopPose->position[0] - lastMainCameraPose_.position[0],
                                   stopPose->position[1] - lastMainCameraPose_.position[1]) >
                            75.0) {
                        return;
                    }
                    auto& service = bus.passengers->service;
                    const auto cabinSections = passengerCabinSectionPoses(bus, busPose, true);
                    const double laneOffset =
                        routeActor == nullptr ? 0.0 : routeActor->lateralOffsetMeters;
                    const double vehicleWidth =
                        routeActor == nullptr ? bus.trafficWidthMeters : routeActor->widthMeters;
                    const auto curbPose = passengerCurbPose(
                        *stopPose, mapRenderer_->leftHandTraffic(), laneOffset, vehicleWidth);
                    const auto submitTravelPath = [&](const PassengerCabinTravelPathData& path,
                                                      double progress, double startHeading,
                                                      double endHeading, std::size_t modelIndex,
                                                      double seatHeight, bool boarding,
                                                      std::size_t seatIndex) {
                        const bool hasSeat = seatHeight > 0.0;
                        const auto transition =
                            passengerSeatTransition(progress, boarding, hasSeat);
                        const auto animation = openbus::rendering::makeDiligentPassengerAnimation(
                            seatHeight, transition);
                        const auto sampled = openbus::rendering::sampleHumanPath(
                            path.positions, animation.pathProgress, startHeading, endHeading);
                        openbus::map::MapTrafficPose passengerPose;
                        passengerPose.position = sampled.position;
                        passengerPose.headingRadians = sampled.headingRadians;
                        double pathLength = 0.0;
                        for (std::size_t index = 1; index < path.positions.size(); ++index) {
                            pathLength +=
                                std::hypot(path.positions[index][0] - path.positions[index - 1][0],
                                           path.positions[index][1] - path.positions[index - 1][1],
                                           path.positions[index][2] - path.positions[index - 1][2]);
                        }
                        const double gaitPhase = openbus::app::passengerWalkingGaitPhase(
                            pathLength * animation.pathProgress /
                            openbus::app::passengerApproachSpeedMetersPerSecond);
                        const std::size_t selectedModel =
                            modelIndex % scheduledPassengerHumanModels_.size();
                        appendHumanPlacement(scheduledPassengerHumanModels_[selectedModel],
                                             passengerPose, gaitPhase, animation.gaitWeight,
                                             animation.seat,
                                             openbus::app::seatedPassengerMotionObjectKey(
                                                 bus.motionObjectId, seatIndex));
                    };

                    std::vector<std::size_t> alightingSeats;
                    if (const auto seat = service.alightingSeatIndex()) {
                        alightingSeats.push_back(*seat);
                    }
                    alightingSeats.insert(alightingSeats.end(),
                                          service.queuedAlightingSeatIndices().begin(),
                                          service.queuedAlightingSeatIndices().end());
                    for (const std::size_t seatIndex : alightingSeats) {
                        if (seatIndex >= service.seatCount()) {
                            throw std::logic_error("Alighting passenger has no configured seat");
                        }
                        const std::size_t sectionIndex =
                            bus.passengers->sectionIndexForSeat(seatIndex);
                        const auto& cabin = bus.passengers->sectionConfiguration(sectionIndex);
                        const auto& seat =
                            cabin.passengerPositions.at(bus.passengers->localSeatIndex(seatIndex));
                        const auto& sectionPose = cabinSections.at(sectionIndex).pose;
                        const auto seatPose = passengerCabinSeatPose(sectionPose, seat);
                        const Vehicle* sectionVehicle =
                            bus.passengers->sectionVehicle(sectionIndex);
                        if (sectionVehicle == nullptr) {
                            throw std::logic_error(
                                "Alighting passenger has no owning vehicle section");
                        }
                        const auto exitDoor = bus.passengers->exitDoorForSeat(seatIndex);
                        const auto outsidePose =
                            passengerConfiguredDoorQueuePose(
                                *sectionVehicle, sectionPose, mapRenderer_->leftHandTraffic(),
                                cabin.passengerExitPathPoints, exitDoor, 0)
                                .value_or(curbPose);
                        PassengerCabinTravelPathData path = passengerCabinTravelPath(
                            cabinSections, sectionIndex, seatPose.position, sectionIndex,
                            passengerCabinLocalPoint(sectionPose, outsidePose.position), false,
                            sectionIndex, exitDoor);
                        if (path.positions.empty()) {
                            path.positions = {seatPose.position, outsidePose.position};
                            path.segmentLinkIndices = {std::nullopt};
                        }
                        const std::size_t modelIndex =
                            service.passengerModelIndexOnSeat(seatIndex).value_or(modelOffset +
                                                                                  seatIndex);
                        submitTravelPath(path, service.alightingProgressForSeat(seatIndex),
                                         seatPose.headingRadians, outsidePose.headingRadians,
                                         modelIndex, seat.seatHeight, false, seatIndex);
                    }

                    const auto initialQueue =
                        passengerNetwork_.initialQueues.find(boardingStop->stopId);
                    const std::size_t initialCount =
                        initialQueue == passengerNetwork_.initialQueues.end()
                            ? 0
                            : initialQueue->second;
                    for (const auto& boarding : service.boardingPassengers()) {
                        if (boarding.seatIndex >= service.seatCount()) {
                            throw std::logic_error("Boarding passenger has no configured seat");
                        }
                        const std::size_t sectionIndex =
                            bus.passengers->sectionIndexForSeat(boarding.seatIndex);
                        const auto& cabin = bus.passengers->sectionConfiguration(sectionIndex);
                        const auto& seat = cabin.passengerPositions.at(
                            bus.passengers->localSeatIndex(boarding.seatIndex));
                        const auto seatPose =
                            passengerCabinSeatPose(cabinSections.at(sectionIndex).pose, seat);
                        const auto queueSlot = service.boardingPassengerQueueSlotForSeat(
                            boarding.seatIndex, initialCount);
                        if (!queueSlot) {
                            throw std::logic_error("Boarding passenger has no reserved queue slot");
                        }
                        const auto outsidePose =
                            playerChassis != nullptr
                                ? playerPassengerDoorQueuePose(bus, *playerChassis,
                                                               mapRenderer_->leftHandTraffic(),
                                                               *queueSlot)
                                : passengerQueuePose(boardingStop->stopId, *queueSlot)
                                      .value_or(curbPose);
                        PassengerCabinTravelPathData path = passengerCabinTravelPath(
                            cabinSections, 0, outsidePose.position, sectionIndex,
                            passengerCabinStandingPoint(seat.position, seat.seatHeight), true, 0,
                            bus.passengers->entryDoor());
                        if (path.positions.empty()) {
                            path.positions = {outsidePose.position, curbPose.position,
                                              seatPose.position};
                            path.segmentLinkIndices = {std::nullopt, std::nullopt};
                        }
                        submitTravelPath(path, boarding.progress, outsidePose.headingRadians,
                                         seatPose.headingRadians, boarding.modelIndex,
                                         seat.seatHeight, true, boarding.seatIndex);
                    }
                };
            for (const TrafficVehicleState& trafficVehicle : trafficFleet_.vehicles) {
                if (!trafficVehicle.isBus() || trafficVehicle.vehicle == nullptr ||
                    !trafficVehicle.vehicle->passengers || !trafficVehicle.populationEnabled ||
                    !trafficVehicle.vehicle->mapTrafficTileActive) {
                    continue;
                }
                auto busPose = openbus::map::sampleMapTrafficActorPose(
                    trafficVehicle.actor, trafficVehicle.actor.distanceMeters);
                if (!busPose.has_value()) {
                    throw std::runtime_error("Cannot sample a scheduled AI bus passenger pose");
                }
                busPose->position[2] += trafficVehicle.vehicle->aiDeltaHeight;
                if (trafficVehicle.vehicle->trafficRenderPlacement) {
                    const VehiclePlacement& rendered =
                        *trafficVehicle.vehicle->trafficRenderPlacement;
                    busPose->position = rendered.position;
                    busPose->headingRadians =
                        (90.0 - rendered.yawDegrees) * std::numbers::pi / 180.0;
                    busPose->pitchRadians = rendered.pitchDegrees * std::numbers::pi / 180.0;
                    busPose->rollRadians = rendered.rollDegrees * std::numbers::pi / 180.0;
                }
                const std::size_t modelOffset =
                    trafficVehicle.bus->passengerStops.empty()
                        ? 0
                        : static_cast<std::size_t>(
                              trafficVehicle.bus->passengerStops.front().stopId);
                appendSeatedPassengers(*trafficVehicle.vehicle, *busPose, modelOffset);
                const openbus::map::MapTrafficPassengerStop* boardingStop = nullptr;
                std::optional<openbus::map::MapTrafficPose> stopPose;
                if (trafficVehicle.bus->passengerStopArrived &&
                    trafficVehicle.bus->nextPassengerStopIndex <
                        trafficVehicle.bus->passengerStops.size()) {
                    boardingStop =
                        &trafficVehicle.bus
                             ->passengerStops[trafficVehicle.bus->nextPassengerStopIndex];
                    if (boardingStop->stopId !=
                        trafficVehicle.vehicle->passengers->service.currentStopId()) {
                        throw std::logic_error(
                            "Scheduled bus passenger service stop index does not match its active "
                            "call");
                    }
                    stopPose = openbus::map::sampleMapTrafficRoute(
                        trafficVehicle.actor.route, boardingStop->routeDistanceMeters, 0.0);
                    if (!stopPose.has_value()) {
                        throw std::runtime_error(
                            "Cannot sample a scheduled bus passenger boarding pose");
                    }
                }
                appendPassengerTransitions(*trafficVehicle.vehicle, *busPose, modelOffset,
                                           &trafficVehicle.actor, boardingStop, stopPose, nullptr);
            }
            if (playerVehicle_ != nullptr && playerVehicle_->passengers) {
                openbus::map::MapTrafficPose playerPose;
                playerPose.position =
                    transformLocalPoint(chassis, {0.0, 0.0, playerVehicle_->modelOffsetZ});
                playerPose.headingRadians = std::atan2(chassis.rotation[0], chassis.rotation[3]);
                appendSeatedPassengers(*playerVehicle_, playerPose, 0);
                const openbus::map::MapTrafficPassengerStop* boardingStop = nullptr;
                std::optional<openbus::map::MapTrafficPose> stopPose;
                if (activePlayerPassengerStop_) {
                    if (!activePlayerPassengerStopRouteIndex_ ||
                        *activePlayerPassengerStopRouteIndex_ >= passengerNetwork_.routes.size() ||
                        !activePlayerPassengerStopIndex_) {
                        throw std::logic_error(
                            "Active player passenger stop has no mapped route call");
                    }
                    const auto& route =
                        passengerNetwork_.routes[*activePlayerPassengerStopRouteIndex_];
                    if (*activePlayerPassengerStopIndex_ >= route.stops.size()) {
                        throw std::logic_error(
                            "Active player passenger stop index is out of range");
                    }
                    boardingStop = &route.stops[*activePlayerPassengerStopIndex_];
                    if (boardingStop->stopId != *activePlayerPassengerStop_) {
                        throw std::logic_error(
                            "Active player passenger stop index does not match its ID");
                    }
                    stopPose = route.stopPose(*activePlayerPassengerStopIndex_);
                    if (!stopPose.has_value()) {
                        throw std::runtime_error(
                            "Cannot sample the player passenger boarding pose");
                    }
                }
                appendPassengerTransitions(*playerVehicle_, playerPose, 0, nullptr, boardingStop,
                                           stopPose, &chassis);
            }
            std::vector<openbus::rendering::PrimitiveVertex> diligentTicketVertices;
            struct TicketTransactionActorPose {
                openbus::map::MapTrafficPose pose;
                bool walking = false;
                double gaitTime = 0.0;
                bool ticketVisible = false;
            };
            const auto ticketTransactionActorPose =
                [&](int stopId, const openbus::app::WaitingPassenger& passenger)
                -> std::optional<TicketTransactionActorPose> {
                Vehicle* approachVehicle = nullptr;
                const PassengerApproachProgress* approach = nullptr;
                for (const auto& [vehicle, progress] : passengerApproachProgress_) {
                    if (progress.stopId == stopId && progress.modelIndex == passenger.modelIndex &&
                        (!passenger.journey ||
                         (progress.routeIndex == passenger.journey->routeIndex &&
                          progress.stopCallIndex == passenger.journey->originStopIndex))) {
                        approachVehicle = vehicle;
                        approach = &progress;
                        break;
                    }
                }
                if (approach == nullptr || !approach->ticketBought) {
                    return std::nullopt;
                }

                const VehicleConfig* cabin = nullptr;
                openbus::map::MapTrafficPose busPose;
                std::optional<openbus::map::MapTrafficPose> destination;
                if (approachVehicle == playerVehicle_ && playerVehicle_ != nullptr &&
                    playerVehicle_->passengers != nullptr && activePlayerPassengerStop_ == stopId &&
                    activePlayerPassengerStopRouteIndex_ == approach->routeIndex &&
                    activePlayerPassengerStopIndex_ == approach->stopCallIndex) {
                    cabin = &playerVehicle_->passengers->configuration();
                    busPose.position =
                        transformLocalPoint(chassis, {0.0, 0.0, playerVehicle_->modelOffsetZ});
                    busPose.headingRadians = std::atan2(chassis.rotation[0], chassis.rotation[3]);
                    destination = playerPassengerDoorQueuePose(*playerVehicle_, chassis,
                                                               mapRenderer_->leftHandTraffic(),
                                                               passenger.queueSlot);
                } else {
                    const auto vehicle =
                        std::find_if(trafficFleet_.vehicles.begin(), trafficFleet_.vehicles.end(),
                                     [&](const TrafficVehicleState& state) {
                                         return state.vehicle == approachVehicle && state.isBus() &&
                                                state.bus != nullptr &&
                                                state.vehicle->passengers != nullptr;
                                     });
                    if (vehicle == trafficFleet_.vehicles.end() ||
                        !passengerNetwork_.passengerMatchesService(
                            passenger, approach->routeIndex, vehicle->vehicle->passengers->service,
                            approach->stopCallIndex)) {
                        return std::nullopt;
                    }
                    auto sampledPose = openbus::map::sampleMapTrafficActorPose(
                        vehicle->actor, vehicle->actor.distanceMeters);
                    if (!sampledPose) {
                        throw std::runtime_error(
                            "Cannot sample scheduled passenger ticket transaction bus pose");
                    }
                    sampledPose->position[2] += vehicle->vehicle->aiDeltaHeight;
                    if (vehicle->vehicle->trafficRenderPlacement) {
                        const VehiclePlacement& rendered =
                            *vehicle->vehicle->trafficRenderPlacement;
                        sampledPose->position = rendered.position;
                        sampledPose->headingRadians =
                            (90.0 - rendered.yawDegrees) * std::numbers::pi / 180.0;
                        sampledPose->pitchRadians =
                            rendered.pitchDegrees * std::numbers::pi / 180.0;
                        sampledPose->rollRadians = rendered.rollDegrees * std::numbers::pi / 180.0;
                    }
                    busPose = *sampledPose;
                    cabin = &vehicle->vehicle->passengers->configuration();
                    destination = passengerConfiguredDoorQueuePose(
                        *vehicle->vehicle, busPose, mapRenderer_->leftHandTraffic(),
                        cabin->passengerEntryPathPoints, vehicle->vehicle->passengers->entryDoor(),
                        passenger.queueSlot);
                    if (!destination) {
                        destination = passengerDoorQueuePose(
                            busPose, vehicle->vehicle->trafficLengthMeters * 0.3,
                            vehicle->vehicle->trafficWidthMeters, mapRenderer_->leftHandTraffic(),
                            passenger.queueSlot);
                    }
                }
                if (cabin == nullptr || !destination) {
                    return std::nullopt;
                }

                const auto origin = passengerTicketSaleOriginPose(
                    *cabin, busPose, *destination, approach->ticketMachineConfigurationIndex);
                const auto moneyPoint = approach->ticketPaymentRequired
                                            ? passengerTicketMoneyPointPose(*cabin, busPose, origin)
                                            : origin;
                const auto changePoint = passengerTicketChangePointPose(*cabin, busPose, moneyPoint,
                                                                        approach->changeDue);
                const auto transactionPose = passengerTicketTransactionPose(
                    *cabin, busPose, *destination, approach->ticketMachineConfigurationIndex,
                    approach->ticketPaymentRequired, approach->changeDue);

                if (!approach->ticketPaymentStarted && approach->ticketMachineConfigurationIndex) {
                    const bool walking = approach->ticketMachineApproachSeconds <
                                         passengerApproachDuration(*destination, origin);
                    return TicketTransactionActorPose{
                        passengerApproachPose(*destination, origin,
                                              approach->ticketMachineApproachSeconds),
                        walking, approach->ticketMachineApproachSeconds};
                }
                if (!approach->ticketPrinted) {
                    const auto movement = passengerTicketTransactionActorPose(
                        origin, moneyPoint, changePoint, approach->ticketPaymentRequired,
                        approach->changeDue, approach->ticketMoneyPointReached,
                        approach->ticketChangePointReached,
                        approach->ticketMoneyPointApproachSeconds,
                        approach->ticketChangePointApproachSeconds);
                    return TicketTransactionActorPose{movement.pose, movement.walking,
                                                      approach->elapsedSeconds};
                }
                if (approach->ticketStamped && approach->ticketStamperConfigurationIndex) {
                    const auto& stamper = cabin->passengerCabinStampers.at(
                        *approach->ticketStamperConfigurationIndex);
                    const auto stamperPose = passengerVehicleLocalPose(busPose, stamper.position);
                    const auto movement = passengerStamperActorPose(
                        transactionPose, stamperPose, *destination,
                        approach->ticketStamperApproachSeconds, approach->ticketStamperWaitSeconds,
                        approach->ticketStamperReturnSeconds);
                    return TicketTransactionActorPose{movement.pose, movement.walking,
                                                      approach->elapsedSeconds,
                                                      approach->ticketPrinted};
                }
                const bool walking = approach->ticketMachineReturnSeconds <
                                     passengerApproachDuration(transactionPose, *destination);
                return TicketTransactionActorPose{
                    passengerApproachPose(transactionPose, *destination,
                                          approach->ticketMachineReturnSeconds),
                    walking, approach->ticketMachineReturnSeconds, approach->ticketPrinted};
            };
            if (!scheduledPassengerHumanModels_.empty() && lastMainCameraPoseValid_) {
                constexpr double waitingPassengerIdleGaitWeight = 0.08;
                constexpr double waitingPassengerIdleCycleRadiansPerSecond = 0.7;
                for (const auto& [stopId, waitingCount] : passengerNetwork_.queues) {
                    if (waitingCount == 0) {
                        continue;
                    }
                    const auto& passengers = passengerNetwork_.waitingPassengers(stopId);
                    for (std::size_t index = 0; index < passengers.size(); ++index) {
                        const auto& passenger = passengers[index];
                        auto pose = passengerQueuePose(stopId, passenger);
                        if (!pose.has_value()) {
                            continue;
                        }
                        const PassengerQueueApproachProgress* queueApproach = nullptr;
                        for (const auto& [approachVehicle, approaches] :
                             passengerQueueApproachProgress_) {
                            static_cast<void>(approachVehicle);
                            const auto approach = approaches.find(passenger.modelIndex);
                            if (approach != approaches.end() && approach->second.stopId == stopId &&
                                (!passenger.journey ||
                                 (approach->second.routeIndex == passenger.journey->routeIndex &&
                                  approach->second.stopCallIndex ==
                                      passenger.journey->originStopIndex))) {
                                queueApproach = &approach->second;
                                break;
                            }
                        }
                        double gaitWeight = waitingPassengerIdleGaitWeight;
                        double gaitPhase = simulation.simulationTime() *
                                               waitingPassengerIdleCycleRadiansPerSecond +
                                           static_cast<double>(index) * 1.7;
                        if (queueApproach != nullptr) {
                            const auto& approachStart =
                                queueApproach->posesInitialized ? queueApproach->originPose : *pose;
                            const auto& approachDestination = queueApproach->posesInitialized
                                                                  ? queueApproach->destinationPose
                                                                  : *pose;
                            if (queueApproach->returningToSpawn) {
                                const double duration =
                                    passengerApproachDuration(approachStart, approachDestination);
                                gaitWeight = queueApproach->elapsedSeconds < duration
                                                 ? 1.0
                                                 : waitingPassengerIdleGaitWeight;
                                pose = passengerApproachPose(approachStart, approachDestination,
                                                             queueApproach->elapsedSeconds);
                            } else {
                                const double duration = passengerQueueApproachDuration(
                                    queueApproach->roadApproach, approachStart,
                                    approachDestination);
                                gaitWeight = queueApproach->elapsedSeconds < duration
                                                 ? 1.0
                                                 : waitingPassengerIdleGaitWeight;
                                pose = passengerQueueApproachPose(
                                    queueApproach->roadApproach, approachStart, approachDestination,
                                    queueApproach->elapsedSeconds);
                            }
                            if (gaitWeight == 1.0) {
                                gaitPhase =
                                    passengerWalkingGaitPhase(queueApproach->elapsedSeconds);
                            }
                        }
                        bool ticketVisible = false;
                        if (const auto transactionPose =
                                ticketTransactionActorPose(stopId, passenger)) {
                            pose = transactionPose->pose;
                            ticketVisible = transactionPose->ticketVisible;
                            gaitWeight =
                                transactionPose->walking ? 1.0 : waitingPassengerIdleGaitWeight;
                            if (gaitWeight == 1.0) {
                                gaitPhase = passengerWalkingGaitPhase(transactionPose->gaitTime);
                            }
                        }
                        if (std::hypot(pose->position[0] - lastMainCameraPose_.position[0],
                                       pose->position[1] - lastMainCameraPose_.position[1]) >
                            75.0) {
                            continue;
                        }
                        const std::size_t modelIndex =
                            passenger.modelIndex % scheduledPassengerHumanModels_.size();
                        const auto motionKey = openbus::app::waitingPassengerMotionObjectKey(
                            stopId, passenger.arrivalOrder);
                        const bool actorSubmitted =
                            appendHumanPlacement(scheduledPassengerHumanModels_[modelIndex], *pose,
                                                 gaitPhase, gaitWeight, std::nullopt, motionKey);
                        openbus::app::appendPassengerTicketCard(
                            diligentTicketVertices, pose->position, pose->headingRadians,
                            ticketVisible, actorSubmitted);
                        if (actorSubmitted) {
                            diligentWaitingPassengerRenderedPoses.push_back(
                                {{stopId, passenger.modelIndex}, *pose});
                        }
                    }
                }
            }
            humanPreparationTrace.finish();
            drawStateTrace.finish();
            const auto buildSceneryPlacementShadowCasters =
                [&](const openbus::app::DiligentMapSceneryPlacement& placement,
                    const Matrix4& sourceView, const Matrix4& sourceProjection,
                    const Matrix4& clipFromView,
                    std::vector<openbus::rendering::DiligentShadowCaster>& casters) {
                    const auto* asset = renderer.sceneryAsset(placement.configPathValue(),
                                                              placement.assetRootValue());
                    if (asset == nullptr) {
                        casters.clear();
                        return;
                    }
                    const auto resolveSeasonalTexture = [&renderer,
                                                         &placement](const auto& seasonalPaths) {
                        if (!seasonalPaths) {
                            return static_cast<Diligent::ITextureView*>(nullptr);
                        }
                        return openbus::app::resolveDiligentMapSeasonalTexture(
                            placement.seasonIndex, *seasonalPaths,
                            [&renderer](const std::filesystem::path& path) {
                                const auto* texture = renderer.seasonalSceneryTexture(path);
                                return texture ? &texture->shaderResourceView() : nullptr;
                            });
                    };
                    std::vector<Diligent::ITextureView*> seasonalBatchTextures;
                    seasonalBatchTextures.reserve(asset->batches().size());
                    for (const auto& batch : asset->batches()) {
                        seasonalBatchTextures.push_back(
                            resolveSeasonalTexture(batch.source.seasonTexturePaths));
                    }
                    std::vector<Diligent::ITextureView*> seasonalTreeTextures;
                    seasonalTreeTextures.reserve(asset->trees().size());
                    for (const auto& tree : asset->trees()) {
                        seasonalTreeTextures.push_back(
                            resolveSeasonalTexture(tree.seasonTexturePaths));
                    }
                    const float visibilityFade = openbus::app::diligentMapSceneryVisibilityFade(
                        placement, sourceView, sourceProjection,
                        mainViewMinimumObjectViewportFraction_);
                    openbus::app::appendDiligentMapSceneryShadowCasters(
                        placement, *asset, sourceView, clipFromView, seasonalBatchTextures,
                        seasonalTreeTextures, visibilityFade, casters);
                };
            const auto appendStaticShadowCasters =
                [&](std::vector<openbus::rendering::DiligentShadowCaster>& shadowCasters,
                    const Matrix4& clipFromView) {
                    if (mapRenderer_ != nullptr) {
                        auto mapCasters = openbus::app::buildDiligentMapTileShadowCasters(
                            renderer.mapTiles(), mapRenderer_->mapDefinition().coordinates.tileSize,
                            view, clipFromView);
                        shadowCasters.insert(shadowCasters.end(), mapCasters.begin(),
                                             mapCasters.end());
                    }
                    for (const auto& placement : sceneryUpdate.placements) {
                        std::vector<openbus::rendering::DiligentShadowCaster> sceneryCasters;
                        buildSceneryPlacementShadowCasters(placement, view, projection,
                                                           clipFromView, sceneryCasters);
                        shadowCasters.insert(shadowCasters.end(), sceneryCasters.begin(),
                                             sceneryCasters.end());
                    }
                };
            openbus::rendering::TraceScope shadowTrace(
                "render", "RenderLoop::drawDiligentScene.shadowUpdates");
            for (const PendingDiligentShadowUpdate& update : pendingShadowUpdates) {
                std::vector<openbus::rendering::DiligentShadowCaster> shadowCasters;
                appendStaticShadowCasters(shadowCasters, update.clipFromView);
                for (const auto& vehicleState : vehicleDrawStates) {
                    if (vehicleState.vehicleObjectId ==
                        diligentSpotlightShadowSlots_[update.slot].vehicleId) {
                        continue;
                    }
                    const auto* asset = renderer.vehicleAsset(vehicleState.vehicleObjectId);
                    if (asset == nullptr) {
                        throw std::logic_error(
                            "Diligent vehicle shadow pass lost a prepared vehicle asset");
                    }
                    auto vehicleCasters = asset->shadowCasters(
                        update.clipFromView, vehicleState.modelView, vehicleState.groupTransforms,
                        vehicleState.materialOverrides.overrides);
                    shadowCasters.insert(shadowCasters.end(), vehicleCasters.begin(),
                                         vehicleCasters.end());
                }
                std::vector<openbus::rendering::DiligentHumanShadowDrawState> lightHumanShadows;
                lightHumanShadows.reserve(humanDrawStates.size());
                for (const auto& actor : humanDrawStates) {
                    if (!actor.visible || actor.asset == nullptr) {
                        continue;
                    }
                    const auto modelView =
                        openbus::rendering::multiplyMatrix4(view, actor.worldTransform);
                    auto humanCasters = actor.asset->shadowCasters(
                        openbus::rendering::multiplyMatrix4(update.clipFromView, modelView),
                        actor.currentPose, actor.seated);
                    shadowCasters.insert(shadowCasters.end(), humanCasters.begin(),
                                         humanCasters.end());
                }
                static_cast<void>(renderer.drawOpaqueSpotlightShadowLayer(
                    static_cast<Diligent::Uint32>(update.slot), shadowCasters));
                auto& slot = diligentSpotlightShadowSlots_[update.slot];
                slot.camera = update.camera;
                slot.lastUpdateFrame = lightingFrameIndex_;
                slot.valid = true;
            }
            for (std::size_t index = 0;
                 index < vehicleSpotlights.size() && index < diligentSpotlightShadowSlots_.size();
                 ++index) {
                auto& slot = diligentSpotlightShadowSlots_[index];
                const int interval = shadowUpdateIntervals[index];
                const bool fresh = slot.valid && slot.camera &&
                                   openbus::app::vehicle::spotlightShadowFresh(
                                       lightingFrameIndex_ - slot.lastUpdateFrame, interval);
                slot.visibility =
                    openbus::app::vehicle::advanceSpotlightShadowVisibility(slot.visibility, fresh);
                if (fresh && slot.visibility > 0.0F) {
                    spotlightShadowBindings[index] = {slot.camera,
                                                      static_cast<Diligent::Uint32>(index), 0.001F};
                }
            }
            shadowTrace.finish();
            if (directionalShadowCameras && directionalShadowCascadesNeedUpdate &&
                renderer.directionalShadowMaps() != nullptr && !diligentDirectionalShadowRefresh_) {
                openbus::rendering::TraceScope scenePreparationTrace(
                    "render",
                    "RenderLoop::drawDiligentScene.directionalShadowUpdates.prepareMapCasters");
                auto refresh = std::make_shared<DiligentDirectionalShadowRefresh>();
                refresh->cameras = *directionalShadowCameras;
                refresh->usesMoon = useMoonForLighting;
                refresh->placements.reserve(sceneryUpdate.placements.size());
                for (const auto& placement : sceneryUpdate.placements) {
                    DiligentDirectionalShadowRefresh::ScenerySource source;
                    source.placement = placement;
                    source.configPath = placement.configPathValue();
                    source.assetRoot = placement.assetRootValue();
                    refresh->placements.push_back(std::move(source));
                }
                for (auto& source : refresh->placements) {
                    source.placement.configPath = &source.configPath;
                    source.placement.assetRoot = &source.assetRoot;
                }
                refresh->view = view;
                refresh->projection = projection;
                Matrix4 worldFromView = {};
                if (!openbus::rendering::invertAffineMatrix(view, worldFromView)) {
                    throw std::runtime_error(
                        "Directional shadow preparation requires an invertible camera view");
                }
                for (std::size_t cascade = 0;
                     cascade < openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT; ++cascade) {
                    refresh->clipFromView[cascade] = openbus::rendering::multiplyMatrix4(
                        refresh->cameras[cascade].clipFromWorld, worldFromView);
                }
                if (mapRenderer_ != nullptr) {
                    for (const auto* tile : renderer.mapTiles().activeTiles()) {
                        if (tile == nullptr) {
                            throw std::logic_error(
                                "Diligent map shadow tile set contains a null active tile");
                        }
                        refresh->tileCoordinates.emplace_back(tile->tileX(), tile->tileY());
                    }
                }
                diligentDirectionalShadowRefresh_ = std::move(refresh);
                scenePreparationTrace.finish();
            }
            if (diligentDirectionalShadowRefresh_ &&
                !diligentDirectionalShadowRefresh_->readyToPublish) {
                openbus::rendering::TraceScope directionalShadowTrace(
                    "render", "RenderLoop::drawDiligentScene.directionalShadowUpdates");
                constexpr std::array<const char*,
                                     openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT>
                    cascadeTraceNames = {
                        "RenderLoop::drawDiligentScene.directionalShadowUpdates.cascade0",
                        "RenderLoop::drawDiligentScene.directionalShadowUpdates.cascade1",
                        "RenderLoop::drawDiligentScene.directionalShadowUpdates.cascade2"};
                constexpr std::size_t directionalShadowWorkItemBudgetPerFrame = 4;
                constexpr std::size_t directionalShadowCasterBudgetPerFrame = 8;
                std::size_t remainingBudget = directionalShadowCasterBudgetPerFrame;
                std::size_t processedWorkItems = 0;
                const std::size_t workItemCount =
                    diligentDirectionalShadowRefresh_->tileCoordinates.size() +
                    diligentDirectionalShadowRefresh_->placements.size();
                while (diligentDirectionalShadowRefresh_->workItemIndex < workItemCount &&
                       processedWorkItems < directionalShadowWorkItemBudgetPerFrame) {
                    if (remainingBudget == 0) {
                        break;
                    }
                    auto& workCasters = diligentDirectionalShadowRefresh_->workCasters;
                    for (auto& casters : workCasters) {
                        casters.clear();
                    }
                    {
                        openbus::rendering::TraceScope preparationTrace(
                            "render",
                            "RenderLoop::drawDiligentScene.directionalShadowUpdates.prepareSource");
                        if (diligentDirectionalShadowRefresh_->workItemIndex <
                            diligentDirectionalShadowRefresh_->tileCoordinates.size()) {
                            const auto [tileX, tileY] =
                                diligentDirectionalShadowRefresh_->tileCoordinates
                                    [diligentDirectionalShadowRefresh_->workItemIndex];
                            if (mapRenderer_ != nullptr) {
                                const auto tileSize =
                                    mapRenderer_->mapDefinition().coordinates.tileSize;
                                const auto activeTiles = renderer.mapTiles().activeTiles();
                                const auto tile =
                                    std::find_if(activeTiles.begin(), activeTiles.end(),
                                                 [tileX, tileY](const auto* candidate) {
                                                     return candidate != nullptr &&
                                                            candidate->tileX() == tileX &&
                                                            candidate->tileY() == tileY;
                                                 });
                                if (tile != activeTiles.end()) {
                                    for (std::size_t cascade = 0;
                                         cascade <
                                         openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT;
                                         ++cascade) {
                                        openbus::app::appendDiligentMapTileShadowCasters(
                                            **tile, tileSize,
                                            diligentDirectionalShadowRefresh_->view,
                                            diligentDirectionalShadowRefresh_
                                                ->clipFromView[cascade],
                                            workCasters[cascade]);
                                    }
                                }
                            }
                        } else {
                            const std::size_t placementIndex =
                                diligentDirectionalShadowRefresh_->workItemIndex -
                                diligentDirectionalShadowRefresh_->tileCoordinates.size();
                            const auto& placement =
                                diligentDirectionalShadowRefresh_->placements[placementIndex]
                                    .placement;
                            for (std::size_t cascade = 0;
                                 cascade < openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT;
                                 ++cascade) {
                                buildSceneryPlacementShadowCasters(
                                    placement, diligentDirectionalShadowRefresh_->view,
                                    diligentDirectionalShadowRefresh_->projection,
                                    diligentDirectionalShadowRefresh_->clipFromView[cascade],
                                    workCasters[cascade]);
                            }
                        }
                        preparationTrace.finish();
                    }

                    bool workItemComplete = true;
                    for (std::size_t cascade = 0;
                         cascade < openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT;
                         ++cascade) {
                        const std::size_t casterOffset =
                            diligentDirectionalShadowRefresh_->casterOffsets[cascade];
                        const auto& casters = workCasters[cascade];
                        if (casterOffset > casters.size()) {
                            diligentDirectionalShadowRefresh_.reset();
                            workItemComplete = false;
                            break;
                        }
                        if (casterOffset == casters.size()) {
                            continue;
                        }
                        if (remainingBudget == 0) {
                            workItemComplete = false;
                            break;
                        }
                        const std::size_t casterCount =
                            std::min(remainingBudget, casters.size() - casterOffset);
                        openbus::rendering::TraceScope cascadeTrace("render",
                                                                    cascadeTraceNames[cascade]);
                        static_cast<void>(renderer.drawOpaqueDirectionalShadowLayer(
                            static_cast<Diligent::Uint32>(cascade),
                            std::span<const openbus::rendering::DiligentShadowCaster>(casters)
                                .subspan(casterOffset, casterCount),
                            !diligentDirectionalShadowRefresh_->layersCleared[cascade]));
                        diligentDirectionalShadowRefresh_->layersCleared[cascade] = true;
                        diligentDirectionalShadowRefresh_->casterOffsets[cascade] += casterCount;
                        remainingBudget -= casterCount;
                        cascadeTrace.finish();
                        if (diligentDirectionalShadowRefresh_->casterOffsets[cascade] <
                            casters.size()) {
                            workItemComplete = false;
                            break;
                        }
                    }

                    if (!diligentDirectionalShadowRefresh_) {
                        break;
                    }
                    if (!workItemComplete) {
                        break;
                    }
                    ++diligentDirectionalShadowRefresh_->workItemIndex;
                    diligentDirectionalShadowRefresh_->casterOffsets.fill(0);
                    ++processedWorkItems;
                }

                if (diligentDirectionalShadowRefresh_ &&
                    diligentDirectionalShadowRefresh_->workItemIndex == workItemCount) {
                    for (std::size_t cascade = 0;
                         cascade < openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT;
                         ++cascade) {
                        if (diligentDirectionalShadowRefresh_->layersCleared[cascade]) {
                            continue;
                        }
                        openbus::rendering::TraceScope cascadeTrace("render",
                                                                    cascadeTraceNames[cascade]);
                        static_cast<void>(renderer.drawOpaqueDirectionalShadowLayer(
                            static_cast<Diligent::Uint32>(cascade),
                            std::span<const openbus::rendering::DiligentShadowCaster>{}, true));
                        diligentDirectionalShadowRefresh_->layersCleared[cascade] = true;
                        cascadeTrace.finish();
                    }
                    diligentDirectionalShadowRefresh_->readyToPublish = true;
                }
                directionalShadowTrace.finish();
            }
            const auto mainCameraLocalEye = [&] {
                const double x = cameraPosition[0] - chassis.position[0];
                const double y = cameraPosition[1] - chassis.position[1];
                const double z = cameraPosition[2] - chassis.position[2];
                return std::array<double, 3>{
                    chassis.rotation[0] * x + chassis.rotation[3] * y + chassis.rotation[6] * z,
                    chassis.rotation[1] * x + chassis.rotation[4] * y + chassis.rotation[7] * z,
                    chassis.rotation[2] * x + chassis.rotation[5] * y + chassis.rotation[8] * z};
            }();
            openbus::rendering::TraceScope reflectionTrace(
                "render", "RenderLoop::drawDiligentScene.reflections");
            BenchmarkGpuPassTimingScope reflectionGpuTiming(*this, BenchmarkGpuPass::Reflections);
            std::size_t reflectionIndex = 0;
            for (std::size_t cameraIndex = 0; cameraIndex < vehicleCameras_.size(); ++cameraIndex) {
                const VehicleCamera& reflectionCamera = vehicleCameras_[cameraIndex];
                if (reflectionCamera.kind != VehicleCameraKind::Reflexion &&
                    reflectionCamera.kind != VehicleCameraKind::Reflexion2) {
                    continue;
                }

                const bool needed = reflectionTargetNeeded.at(reflectionIndex);
                const bool becameNeeded = needed && !reflectionPreviouslyNeeded_[reflectionIndex];
                reflectionPreviouslyNeeded_[reflectionIndex] = needed;
                if (needed || mirrorDebugView_) {
                    const int reflectionWidth =
                        static_cast<int>(reflectionTargetSizes.at(reflectionIndex));
                    const int reflectionHeight = reflectionWidth;
                    static_cast<void>(renderer.renderReflectionTarget(
                        reflectionIndex, frameId, true,
                        [&](openbus::rendering::DiligentReflectionTarget&,
                            openbus::rendering::DiligentTexturedMeshRenderer& reflectionMeshes) {
                            openbus::rendering::TraceScope reflectionTargetTrace(
                                "render", "RenderLoop::drawDiligentScene.reflections.target");
                            const int previousCameraView = cameraView_;
                            const int previousFramebufferWidth = framebufferWidth_;
                            const int previousFramebufferHeight = framebufferHeight_;
                            const double previousFovOffset = fieldOfViewOffset_;
                            const double previousLookYaw = viewLookYaw_;
                            const double previousLookPitch = viewLookPitch_;
                            const bool previousRenderingReflection = renderingReflection_;
                            const auto previousReflectionEye = reflectionViewerEyeLocal_;
                            const bool previousReflectionEyeValid = reflectionViewerEyeLocalValid_;
                            const auto restoreCameraState = [&] {
                                cameraView_ = previousCameraView;
                                framebufferWidth_ = previousFramebufferWidth;
                                framebufferHeight_ = previousFramebufferHeight;
                                fieldOfViewOffset_ = previousFovOffset;
                                viewLookYaw_ = previousLookYaw;
                                viewLookPitch_ = previousLookPitch;
                                renderingReflection_ = previousRenderingReflection;
                                reflectionViewerEyeLocal_ = previousReflectionEye;
                                reflectionViewerEyeLocalValid_ = previousReflectionEyeValid;
                            };

                            try {
                                framebufferWidth_ = reflectionWidth;
                                framebufferHeight_ = reflectionHeight;
                                cameraView_ = static_cast<int>(cameraIndex + 1);
                                fieldOfViewOffset_ = 0.0;
                                viewLookYaw_ = 0.0;
                                viewLookPitch_ = 0.0;
                                renderingReflection_ = true;
                                reflectionViewerEyeLocal_ = mainCameraLocalEye;
                                reflectionViewerEyeLocalValid_ = true;

                                const Matrix4 reflectionView =
                                    buildCameraViewMatrix(simulation, chassis);
                                const Matrix4 reflectionProjection =
                                    openbus::app::convertSourceProjectionToDiligent(
                                        openbus::rendering::makePerspectiveMatrix(
                                            static_cast<double>(reflectionWidth),
                                            static_cast<double>(reflectionHeight),
                                            currentFieldOfView(), cameraNearPlane));
                                const std::array<double, 3> reflectionCameraPosition = {
                                    -(reflectionView[0] * reflectionView[12] +
                                      reflectionView[1] * reflectionView[13] +
                                      reflectionView[2] * reflectionView[14]),
                                    -(reflectionView[4] * reflectionView[12] +
                                      reflectionView[5] * reflectionView[13] +
                                      reflectionView[6] * reflectionView[14]),
                                    -(reflectionView[8] * reflectionView[12] +
                                      reflectionView[9] * reflectionView[13] +
                                      reflectionView[10] * reflectionView[14])};
                                const double reflectionGroundHeight =
                                    mapRenderer_ != nullptr
                                        ? mapRenderer_
                                              ->terrainHeightAt(reflectionCameraPosition[0],
                                                                reflectionCameraPosition[1])
                                              .value_or(0.0)
                                        : 0.0;
                                auto reflectionEnvironment =
                                    openbus::rendering::buildDiligentSceneEnvironment(
                                        reflectionView, sharedVariables.sunDirection(),
                                        weatherBrightness, true,
                                        reflectionCameraPosition[2] - reflectionGroundHeight,
                                        sharedVariables.effectiveWeatherVisibilityMeters(),
                                        sharedVariables.weatherFogTopAboveGroundMeters(),
                                        openbus::rendering::configuredReflectionAmbientFloor());
                                openbus::rendering::applyDiligentWeatherAtmosphere(
                                    reflectionEnvironment, reflectionView,
                                    sharedVariables.sunDirection(), weatherBrightness,
                                    sharedVariables.effectiveWeatherVisibilityMeters(),
                                    sharedVariables.weatherFogTopAboveGroundMeters(),
                                    sharedVariables.weatherCloudType(), weatherSunScattering);
                                Diligent::IDeviceContext& reflectionContext =
                                    renderer.immediateContext();
                                if (mapRenderer_ != nullptr) {
                                    static_cast<void>(
                                        openbus::app::uploadDiligentMapLightsInViewForEnvironment(
                                            reflectionMeshes, reflectionContext, *mapRenderer_,
                                            reflectionView, reflectionCameraPosition,
                                            mapLightBrightness, sceneryLightLimit));
                                }
                                const Matrix4 reflectionViewProjection =
                                    openbus::rendering::multiplyMatrix4(reflectionProjection,
                                                                        reflectionView);
                                const std::array<openbus::rendering::DiligentSceneryPass, 3>
                                    reflectionMapSceneryPasses = {
                                        openbus::rendering::DiligentSceneryPass::Opaque,
                                        openbus::rendering::DiligentSceneryPass::
                                            TransmapDepthPrepass,
                                        openbus::rendering::DiligentSceneryPass::Transparent};
                                const auto preparedReflectionMapScenery =
                                    openbus::app::prepareDiligentMapSceneryPlacements(
                                        renderer, sceneryUpdate.placements,
                                        reflectionMapSceneryPasses, reflectionView, {},
                                        std::nullopt, reflectionMinimumObjectViewportFraction_,
                                        sceneryUpdate.resolvedAssets, &reflectionProjection,
                                        dayOfWeek, false);
                                static_cast<void>(renderer.drawWeatherCloudsInReflection(
                                    reflectionView, reflectionProjection, reflectionEnvironment,
                                    sharedVariables.weatherCloudType(),
                                    sharedVariables.weatherCloudBaseAboveGroundMeters(),
                                    sharedVariables.weatherWindDirectionDegrees(),
                                    sharedVariables.weatherWindSpeedMetersPerSecond(),
                                    weatherBrightness, reflectionGroundHeight,
                                    simulation.simulationTime()));
                                const auto drawMapTilePass =
                                    [&](openbus::app::DiligentMapTileViewPass pass) {
                                        static_cast<void>(openbus::app::drawDiligentMapTilesInView(
                                            renderer.mapTiles(), reflectionMeshes,
                                            reflectionContext, fallbackTexture,
                                            reflectionViewProjection, pass, nullptr,
                                            reflectionEnvironment.lighting, &mapWeather));
                                    };
                                drawMapTilePass(openbus::app::DiligentMapTileViewPass::Terrain);
                                drawMapTilePass(openbus::app::DiligentMapTileViewPass::OpaqueRoads);
                                drawMapTilePass(openbus::app::DiligentMapTileViewPass::CutoutRoads);
                                std::size_t instancedSceneryDraws = 0;
                                static_cast<void>(
                                    openbus::app::drawDiligentMapSceneryPreparedPlacementsInView(
                                        preparedReflectionMapScenery,
                                        openbus::rendering::DiligentSceneryPass::Opaque,
                                        reflectionMeshes, reflectionContext, fallbackTexture,
                                        reflectionEnvironment.lighting, mirrorSceneryInstancing,
                                        mirrorSceneryInstancingDiagnostics ? &instancedSceneryDraws
                                                                           : nullptr));
                                if (mirrorSceneryInstancingDiagnostics) {
                                    Logger::Marker(
                                        "MIRROR_SCENERY_INSTANCING frame=" +
                                        std::to_string(frameId) +
                                        " enabled=" + (mirrorSceneryInstancing ? "true" : "false") +
                                        " draws=" + std::to_string(instancedSceneryDraws));
                                }
                                openbus::rendering::TraceScope reflectionVehiclePreparationTrace(
                                    "render",
                                    "RenderLoop::drawDiligentScene.reflections.prepareVehicles");
                                std::vector<openbus::app::vehicle::DiligentVehicleSceneDrawState>
                                    reflectionVehicleDrawStates;
                                reflectionVehicleDrawStates.reserve(vehicles_.size());
                                for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
                                    if (vehicle->mapTrafficRouteFinished ||
                                        (vehicle->followsMapTrafficRoute &&
                                         !vehicle->mapTrafficTileActive) ||
                                        !vehicle->loaded || vehicle->displayLists.empty() ||
                                        !renderer.vehicleAssetCurrent(
                                            vehicle->motionObjectId,
                                            vehicle->diligentAssetGeneration)) {
                                        continue;
                                    }
                                    const auto viewpoint =
                                        vehicle.get() == playerVehicle_
                                            ? openbus::rendering::ViewpointContext::PlayerReflection
                                            : openbus::rendering::ViewpointContext::NonPlayer;
                                    const Matrix4 worldTransform = vehicleWorldTransform(*vehicle);
                                    const auto groundShadowState = std::find_if(
                                        vehicleDrawStates.begin(), vehicleDrawStates.end(),
                                        [&vehicle](const auto& state) {
                                            return state.vehicleObjectId == vehicle->motionObjectId;
                                        });
                                    const Matrix4 groundShadowTransform =
                                        groundShadowState != vehicleDrawStates.end()
                                            ? groundShadowState->groundShadowTransform
                                            : vehicleGroundShadowTransform(*vehicle,
                                                                           worldTransform);
                                    auto preparation =
                                        openbus::app::vehicle::prepareDiligentVehicleViewDraw(
                                            *vehicle, renderer,
                                            openbus::rendering::multiplyMatrix4(reflectionView,
                                                                                worldTransform),
                                            reflectionProjection, viewpoint,
                                            reflectionEnvironment.lighting, &groundShadowTransform);
                                    if (preparation.drawState.has_value()) {
                                        reflectionVehicleDrawStates.push_back(
                                            std::move(*preparation.drawState));
                                    }
                                }
                                const auto reflectionVehiclePlans =
                                    openbus::app::vehicle::prepareDiligentVehicleScenePasses(
                                        reflectionVehicleDrawStates, renderer);
                                reflectionVehiclePreparationTrace.finish();
                                const auto drawReflectionVehiclePass = [&](auto pass) {
                                    using Pass = openbus::rendering::DiligentVehicleRenderPass;
                                    const char* traceName =
                                        pass == Pass::Opaque ? "RenderLoop::drawDiligentScene."
                                                               "reflections.vehiclesOpaque"
                                        : pass == Pass::NearOpaqueDepth
                                            ? "RenderLoop::drawDiligentScene.reflections."
                                              "vehiclesNearOpaqueDepth"
                                            : "RenderLoop::drawDiligentScene.reflections."
                                              "vehiclesTransparent";
                                    openbus::rendering::TraceScope trace("render", traceName);
                                    static_cast<void>(
                                        openbus::app::vehicle::drawDiligentVehicleScenePassInView(
                                            reflectionVehicleDrawStates, renderer, reflectionMeshes,
                                            fallbackTexture, pass, reflectionVehiclePlans));
                                };
                                drawReflectionVehiclePass(
                                    openbus::rendering::DiligentVehicleRenderPass::Opaque);

                                const auto drawReflectionHumanPass = [&](auto pass) {
                                    std::vector<std::size_t> order;
                                    order.reserve(humanDrawStates.size());
                                    for (std::size_t index = 0; index < humanDrawStates.size();
                                         ++index) {
                                        if (humanDrawStates[index].visible &&
                                            humanDrawStates[index].asset != nullptr) {
                                            order.push_back(index);
                                        }
                                    }
                                    if (pass ==
                                        openbus::rendering::DiligentHumanRenderPass::Transparent) {
                                        std::stable_sort(
                                            order.begin(), order.end(),
                                            [&reflectionView, &humanDrawStates](
                                                std::size_t first, std::size_t second) {
                                                return openbus::rendering::multiplyMatrix4(
                                                           reflectionView,
                                                           humanDrawStates[first]
                                                               .worldTransform)[14] <
                                                       openbus::rendering::multiplyMatrix4(
                                                           reflectionView, humanDrawStates[second]
                                                                               .worldTransform)[14];
                                            });
                                    }
                                    for (const std::size_t index : order) {
                                        const auto& actor = humanDrawStates[index];
                                        static_cast<void>(
                                            openbus::rendering::drawDiligentHumanAssetInView(
                                                *actor.asset, reflectionMeshes, reflectionContext,
                                                fallbackTexture, actor.worldTransform,
                                                actor.boundingRadius, reflectionView,
                                                reflectionProjection, actor.currentPose,
                                                actor.seated, reflectionEnvironment.lighting,
                                                actor.visible, pass));
                                    }
                                };
                                drawReflectionHumanPass(
                                    openbus::rendering::DiligentHumanRenderPass::Opaque);
                                drawReflectionVehiclePass(
                                    openbus::rendering::DiligentVehicleRenderPass::NearOpaqueDepth);
                                static_cast<void>(
                                    openbus::app::drawDiligentMapSceneryPreparedPlacementsInView(
                                        preparedReflectionMapScenery,
                                        openbus::rendering::DiligentSceneryPass::
                                            TransmapDepthPrepass,
                                        reflectionMeshes, reflectionContext, fallbackTexture,
                                        reflectionEnvironment.lighting));
                                drawMapTilePass(openbus::app::DiligentMapTileViewPass::Water);
                                drawMapTilePass(
                                    openbus::app::DiligentMapTileViewPass::TransparentRoads);
                                static_cast<void>(
                                    openbus::app::drawDiligentMapSceneryPreparedPlacementsInView(
                                        preparedReflectionMapScenery,
                                        openbus::rendering::DiligentSceneryPass::Transparent,
                                        reflectionMeshes, reflectionContext, fallbackTexture,
                                        reflectionEnvironment.lighting));
                                drawReflectionVehiclePass(
                                    openbus::rendering::DiligentVehicleRenderPass::Transparent);
                                drawReflectionHumanPass(
                                    openbus::rendering::DiligentHumanRenderPass::Transparent);
                            } catch (...) {
                                restoreCameraState();
                                throw;
                            }
                            restoreCameraState();
                        },
                        environment.clearColor, mirrorDebugView_, becameNeeded));
                }
                ++reflectionIndex;
            }
            reflectionTrace.finish();
            reflectionGpuTiming.finish();
            openbus::rendering::TraceScope compositionTrace(
                "render", "RenderLoop::drawDiligentScene.mainComposition");
            openbus::rendering::TraceScope reflectionBindingTrace(
                "render", "RenderLoop::drawDiligentScene.bindReflectionsAndLights");
            std::vector<Diligent::ITextureView*> reflectionTextures;
            reflectionTextures.reserve(reflectionTargetSizes.size());
            for (std::size_t index = 0; index < reflectionTargetSizes.size(); ++index) {
                reflectionTextures.push_back(&renderer.reflectionTarget(index).colorTexture());
            }
            std::vector<Diligent::ITextureView*> visibleReflectionTextures(
                reflectionTextures.size());
            for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
                const auto drawState =
                    std::find_if(vehicleDrawStates.begin(), vehicleDrawStates.end(),
                                 [&vehicle](const auto& state) {
                                     return state.vehicleObjectId == vehicle->motionObjectId;
                                 });
                if (drawState != vehicleDrawStates.end()) {
                    std::copy(reflectionTextures.begin(), reflectionTextures.end(),
                              visibleReflectionTextures.begin());
                    for (std::size_t index = 0; index < visibleReflectionTextures.size(); ++index) {
                        if (!vehicle->needsReflectionTexture(index)) {
                            visibleReflectionTextures[index] = nullptr;
                        }
                    }
                    openbus::app::vehicle::bindDiligentVehicleReflectionTextures(
                        vehicle->displayLists, drawState->materialOverrides,
                        visibleReflectionTextures);
                }
            }
            renderer.setVehicleSpotLightsWithShadows(vehicleSpotlights, spotlightShadowBindings,
                                                     view, vehicleSpotlights.size(), minimumNdcZ);
            reflectionBindingTrace.finish();
            const std::array<openbus::rendering::DiligentSceneryPass, 3> mainMapSceneryPasses = {
                openbus::rendering::DiligentSceneryPass::Opaque,
                openbus::rendering::DiligentSceneryPass::TransmapDepthPrepass,
                openbus::rendering::DiligentSceneryPass::Transparent};
            auto preparedMainMapScenery = openbus::app::prepareDiligentMapSceneryPlacements(
                renderer, sceneryUpdate.placements, mainMapSceneryPasses, view, {},
                weatherBrightness, mainViewMinimumObjectViewportFraction_,
                sceneryUpdate.resolvedAssets, nullptr, dayOfWeek, false);
            const auto mainVehiclePlans = openbus::app::vehicle::prepareDiligentVehicleScenePasses(
                vehicleDrawStates, renderer);
            BenchmarkGpuPassTimingScope opaqueGpuTiming(*this, BenchmarkGpuPass::MainOpaque);
            openbus::rendering::TraceScope opaquePassTrace(
                "render", "RenderLoop::drawDiligentScene.opaquePasses");
            openbus::rendering::TraceScope opaqueMapTilesTrace(
                "render", "RenderLoop::drawDiligentScene.opaque.mapTiles");
            static_cast<void>(openbus::app::drawDiligentMapMainView(
                renderer, fallbackTexture, environment.lighting,
                openbus::app::DiligentMapMainViewPass::Opaque, &mapWeather));
            opaqueMapTilesTrace.finish();
            openbus::rendering::TraceScope opaqueMapSceneryTrace(
                "render", "RenderLoop::drawDiligentScene.opaque.mapScenery");
            static_cast<void>(openbus::app::drawDiligentMapSceneryPreparedPlacements(
                renderer, preparedMainMapScenery, openbus::rendering::DiligentSceneryPass::Opaque,
                fallbackTexture, 0, true, environment.lighting, false));
            opaqueMapSceneryTrace.finish();
            openbus::rendering::TraceScope opaqueVehiclesTrace(
                "render", "RenderLoop::drawDiligentScene.opaque.vehicles");
            static_cast<void>(openbus::app::vehicle::drawDiligentVehicleScenePass(
                vehicleDrawStates, renderer, fallbackTexture,
                openbus::rendering::DiligentVehicleRenderPass::Opaque, mainVehiclePlans));
            opaqueVehiclesTrace.finish();
            openbus::rendering::TraceScope opaqueHumansTrace(
                "render", "RenderLoop::drawDiligentScene.opaque.humans");
            static_cast<void>(openbus::rendering::drawDiligentHumanPlacementScenePass(
                renderer, fallbackTexture, humanDrawStates,
                openbus::rendering::DiligentHumanRenderPass::Opaque));
            opaqueHumansTrace.finish();
            openbus::rendering::TraceScope vehicleNearOpaqueDepthTrace(
                "render", "RenderLoop::drawDiligentScene.opaque.vehicleNearOpaqueDepth");
            static_cast<void>(openbus::app::vehicle::drawDiligentVehicleScenePass(
                vehicleDrawStates, renderer, fallbackTexture,
                openbus::rendering::DiligentVehicleRenderPass::NearOpaqueDepth, mainVehiclePlans));
            vehicleNearOpaqueDepthTrace.finish();
            openbus::app::prepareDiligentMapSceneryIndirectArguments(renderer,
                                                                     preparedMainMapScenery);
            openbus::rendering::TraceScope transmapDepthTrace(
                "render", "RenderLoop::drawDiligentScene.opaque.transmapDepth");
            static_cast<void>(openbus::app::drawDiligentMapSceneryPreparedPlacements(
                renderer, preparedMainMapScenery,
                openbus::rendering::DiligentSceneryPass::TransmapDepthPrepass, fallbackTexture, 0,
                true, environment.lighting, false));
            transmapDepthTrace.finish();
            opaquePassTrace.finish();
            opaqueGpuTiming.finish();
            BenchmarkGpuPassTimingScope transparentGpuTiming(*this,
                                                             BenchmarkGpuPass::MainTransparent);
            openbus::rendering::TraceScope transparentPassTrace(
                "render", "RenderLoop::drawDiligentScene.transparentPasses");
            openbus::rendering::TraceScope transparentMapTilesTrace(
                "render", "RenderLoop::drawDiligentScene.transparent.mapTiles");
            static_cast<void>(openbus::app::drawDiligentMapMainView(
                renderer, fallbackTexture, environment.lighting,
                openbus::app::DiligentMapMainViewPass::Transparent, &mapWeather));
            transparentMapTilesTrace.finish();
            openbus::rendering::TraceScope transparentMapSceneryTrace(
                "render", "RenderLoop::drawDiligentScene.transparent.mapScenery");
            static_cast<void>(openbus::app::drawDiligentMapSceneryPreparedPlacements(
                renderer, preparedMainMapScenery,
                openbus::rendering::DiligentSceneryPass::Transparent, fallbackTexture, 0, true,
                environment.lighting, false));
            transparentMapSceneryTrace.finish();
            openbus::rendering::TraceScope transparentVehiclesTrace(
                "render", "RenderLoop::drawDiligentScene.transparent.vehicles");
            static_cast<void>(openbus::app::vehicle::drawDiligentVehicleScenePass(
                vehicleDrawStates, renderer, fallbackTexture,
                openbus::rendering::DiligentVehicleRenderPass::Transparent, mainVehiclePlans));
            transparentVehiclesTrace.finish();
            openbus::rendering::TraceScope transparentHumansTrace(
                "render", "RenderLoop::drawDiligentScene.transparent.humans");
            static_cast<void>(openbus::rendering::drawDiligentHumanPlacementScenePass(
                renderer, fallbackTexture, humanDrawStates,
                openbus::rendering::DiligentHumanRenderPass::Transparent));
            transparentHumansTrace.finish();
            transparentPassTrace.finish();
            transparentGpuTiming.finish();
            openbus::rendering::TraceScope overlayTrace(
                "render", "RenderLoop::drawDiligentScene.screenOverlaysAndUi");
            if (!diligentTicketVertices.empty()) {
                const auto viewProjection = openbus::rendering::multiplyMatrix4(projection, view);
                renderer.drawPrimitives(diligentTicketVertices, viewProjection, view);
            }
            if (!passengerCoinAnimations_.empty()) {
                constexpr std::size_t verticesPerCoin = 144;
                const double simulationTime = simulation.simulationTime();
                std::vector<openbus::rendering::PrimitiveVertex> coinVertices;
                coinVertices.reserve(passengerCoinAnimations_.size() * verticesPerCoin);
                for (const PassengerCoinAnimation& animation : passengerCoinAnimations_) {
                    const double age =
                        std::clamp(simulationTime - animation.startedAtSeconds, 0.0, 0.8);
                    const std::array<float, 3> color =
                        animation.coinIndex < passengerCurrency_.coins.size() &&
                                passengerCurrency_.coins[animation.coinIndex].value < 0.1
                            ? std::array<float, 3>{0.82F, 0.47F, 0.20F}
                            : std::array<float, 3>{0.92F, 0.76F, 0.28F};
                    std::vector<openbus::rendering::PrimitiveVertex> discVertices;
                    discVertices.reserve(verticesPerCoin);
                    openbus::app::appendPassengerCoinDisc(discVertices, 0.014, 0.0025, color);

                    const double angle = animation.headingRadians + age * 2.0 * std::numbers::pi;
                    const double cosine = std::cos(angle);
                    const double sine = std::sin(angle);
                    const double centerZ =
                        animation.position[2] + 0.025 + 0.035 * std::sin(age * 11.0) - 0.12 * age;
                    for (const auto& vertex : discVertices) {
                        coinVertices.push_back(
                            {static_cast<float>(animation.position[0] + cosine * vertex.x -
                                                sine * vertex.y),
                             static_cast<float>(animation.position[1] + sine * vertex.x +
                                                cosine * vertex.y),
                             static_cast<float>(centerZ + vertex.z), vertex.r, vertex.g, vertex.b});
                    }
                }
                const auto viewProjection = openbus::rendering::multiplyMatrix4(projection, view);
                renderer.drawPrimitives(coinVertices, viewProjection, view);
            }
            if (cameraView_ == 0 || freeCameraEnabled_) {
                const double precipitationType = sharedVariables.get("preciptype");
                if (!std::isfinite(precipitationType) || precipitationType < 0.0 ||
                    precipitationType > 2.0 || std::floor(precipitationType) != precipitationType) {
                    throw std::runtime_error("Weather system variable PrecipType is invalid");
                }
                static_cast<void>(renderer.drawWeatherPrecipitation(
                    static_cast<int>(precipitationType), sharedVariables.get("preciprate"),
                    simulation.simulationTime(), sharedVariables.weatherWindDirectionDegrees(),
                    sharedVariables.weatherWindSpeedMetersPerSecond(), weatherBrightness));
            }
            const auto sunDirection =
                sharedVariables.sunDirection().value_or(std::array<double, 3>{-0.35, 0.5, 0.8});
            drawDiligentDebugOverlays(
                simulation, world, view, openbus::rendering::multiplyMatrix4(projection, view),
                lightDebugSources, sunDirection, environment.lighting.ambientIntensity,
                environment.lighting.diffuseIntensity,
                paniniProjection ? &*paniniProjection : nullptr);
            if (imguiEnabled_) {
                drawOnFootUi();
                drawPlayerTimetableUi();
                drawPauseMenuUi();
                drawBusOverridesUi(simulation,
                                   openbus::rendering::multiplyMatrix4(projection, view),
                                   paniniProjection ? &*paniniProjection : nullptr);
                drawDebugMenuUi();
                drawMirrorDebugUi();
            }
            overlayTrace.finish();
            compositionTrace.finish();
        },
        diligentRenderer->defaultColorFilter(), diligentDebugView_,
        diligentDebugView_ == openbus::rendering::DiligentDebugView::None ? paniniProjection
                                                                          : std::nullopt);
    renderFrameCallerTrace.finish();
    if (rendered && mapRenderer_ != nullptr) {
        passengerRenderedQueuePositions_.clear();
        for (const auto& [key, pose] : diligentWaitingPassengerRenderedPoses) {
            passengerRenderedQueuePositions_.insert_or_assign(key, pose);
        }
    }
#else
    static_cast<void>(simulation);
    throw std::logic_error("Diligent renderer support is not available in this build");
#endif
}
