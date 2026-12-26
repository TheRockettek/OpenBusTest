#include "app/runtime/RenderLoopInternal.h"
#include "app/traffic/MapTrafficWorker.h"
#include "app/traffic/PassengerCoinGeometry.h"
#include "app/vehicle/VehicleSpotlight.h"
#include "app/vehicle/VehicleDefinition.h"
#include "app/vehicle/SpotlightShadowScheduling.h"
#include "app/traffic/PassengerMotionKeys.h"
#include "config/HumanConfigLoader.h"
#include "core/AssetPath.h"
#include "core/PerfTrace.h"
#include "render/LightSelectionSettings.h"
#include "render/ReflectionSettings.h"
#include "render/map/MapRenderer.h"
#include "map/geometry/MapSplineProfile.h"
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/camera/DiligentCameraBridge.h"
#include "app/render/DiligentFrameRenderer.h"
#include "app/human/DiligentHumanBridge.h"
#include "app/map/DiligentMapBridge.h"
#include "app/window/DiligentWindowBridge.h"
#include "app/vehicle/DiligentVehicleBridge.h"
#include "app/vehicle/DiligentVehicleSceneBridge.h"
#include "render/diligent/DiligentMapTileAsset.h"
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <numbers>
namespace {
double positiveEnvironmentRate(const char* name, double defaultValue) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr) {
        return defaultValue;
    }
    try {
        std::size_t parsed = 0;
        const double rate = std::stod(value, &parsed);
        if (value[parsed] != '\0' || !std::isfinite(rate) || rate <= 0.0) {
            throw std::invalid_argument("Rate must be finite and positive");
        }
        return std::clamp(rate, 0.01, 1000.0);
    } catch (const std::exception&) {
        gameLog.Warning(std::string("Invalid ") + name + "; ignoring the setting");
        return defaultValue;
    }
}

double graphicsFpsCap(double defaultValue) {
    const char* value = openbus::getEnvironment("OPENBUS_FPS_CAP");
    if (value == nullptr)
        return defaultValue;
    try {
        return openbus::core::parseGraphicsFpsCapOverride(value);
    } catch (const std::exception&) {
        gameLog.Warning("Invalid OPENBUS_FPS_CAP; ignoring the setting");
        return defaultValue;
    }
}

int positiveEnvironmentFrameInterval(const char* name, int defaultValue) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr) {
        return defaultValue;
    }
    try {
        std::size_t parsed = 0;
        const long interval = std::stol(value, &parsed);
        if (value[parsed] != '\0' || interval < 1 || interval > 32) {
            throw std::invalid_argument("Expected an integer from 1 to 32");
        }
        return static_cast<int>(interval);
    } catch (const std::exception&) {
        gameLog.Warning(std::string("Invalid ") + name +
                        "; using the default AI spotlight interval");
        return defaultValue;
    }
}

double minimumObjectViewportFraction(const char* name, double defaultPercent) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr || *value == '\0') {
        return defaultPercent / 100.0;
    }
    try {
        std::size_t parsed = 0;
        const double percentage = std::stod(value, &parsed);
        if (value[parsed] != '\0' || !std::isfinite(percentage) || percentage < 0.0 ||
            percentage > 100.0) {
            throw std::invalid_argument("Expected a percentage from 0 to 100");
        }
        return percentage / 100.0;
    } catch (const std::exception&) {
        gameLog.Warning(std::string("Invalid ") + name +
                        "; minimum object size culling is disabled for this view");
        return 0.0;
    }
}

} // namespace

RenderLoop::RenderLoop(int width, int height, const char* title,
                       openbus::app::SteamPresence& steamPresence)
    : steamPresence_(steamPresence), window_(nullptr),
      assetRequestManager_(std::make_unique<AssetRequestManager>()) {
    TraceScope trace("startup", "RenderLoop::RenderLoop");
    try {
        graphicsPreferencesPath_ = openbus::core::graphicsPreferencesPath();
        graphicsPreferences_ = openbus::core::loadGraphicsPreferences(graphicsPreferencesPath_);
        graphicsPreferencesBaseline_ = graphicsPreferences_.values;
        activeGraphicsPreferences_ = graphicsPreferences_.values;
        graphicsPreferencesLoaded_ = true;
    } catch (const std::exception& error) {
        graphicsPreferencesError_ = error.what();
        gameLog.Warning("Graphics preferences were not loaded: " + graphicsPreferencesError_);
        activeGraphicsPreferences_ = graphicsPreferences_.values;
    }
    if (const char* sceneryLightLimit = openbus::getEnvironment("OPENBUS_MAP_LIGHT_LIMIT");
        sceneryLightLimit != nullptr) {
        try {
            sceneryLightLimitOverride_ =
                openbus::core::parseSceneryLightLimitOverride(sceneryLightLimit);
            if (*sceneryLightLimitOverride_ == 0) {
                gameLog.Log("OPENBUS_MAP_LIGHT_LIMIT disables all scenery lights");
            } else {
                gameLog.Log("OPENBUS_MAP_LIGHT_LIMIT set to " +
                            std::to_string(*sceneryLightLimitOverride_));
            }
        } catch (const std::exception&) {
            gameLog.Warning("Invalid OPENBUS_MAP_LIGHT_LIMIT; ignoring the setting");
        }
    }
    const char* odometerMode = openbus::getEnvironment("OPENBUS_ODOMETER_MODE");
    vehicleOdometerMode_ = odometerMode ? openbus::app::parseVehicleOdometerMode(odometerMode)
                                        : openbus::app::parseVehicleOdometerMode();
    try {
        vehicleRegistrationPreferences_ =
            openbus::app::loadVehicleRegistrationPreferences(vehicleRegistrationPreferencesPath_);
    } catch (const std::exception& error) {
        vehicleRegistrationPreferencesLoaded_ = false;
        vehicleRegistrationPreferencesError_ = error.what();
        gameLog.Warning("Vehicle registration preferences were not loaded: " +
                        vehicleRegistrationPreferencesError_);
    }
    try {
        vehicleOdometerPreferences_ =
            openbus::app::loadVehicleOdometerPreferences(vehicleOdometerPreferencesPath_);
    } catch (const std::exception& error) {
        vehicleOdometerPreferencesLoaded_ = false;
        vehicleOdometerPreferencesError_ = error.what();
        gameLog.Warning("Vehicle odometer preferences were not loaded: " +
                        vehicleOdometerPreferencesError_);
    }
    try {
        busOverridesPath_ = openbus::app::busOverridesPreferencesPath();
        busOverrides_ = openbus::app::loadBusOverrides(busOverridesPath_);
        savedBusOverrides_ = busOverrides_;
    } catch (const std::exception& error) {
        busOverridesLoaded_ = false;
        busOverridesStatus_ = error.what();
        busOverridesStatusIsError_ = true;
        gameLog.Warning("Bus Overrides were not loaded: " + busOverridesStatus_);
    }
    simulationState_.sharedVariables().setSoundAvailable(soundEngine_.isAvailable());
    if (const char* diagnostics = openbus::getEnvironment("OPENBUS_SCRIPT_DIAGNOSTICS")) {
        drivetrainDiagnosticsEnabled_ = std::string(diagnostics) == "1";
    }
    if (const char* diagnostics = openbus::getEnvironment("OPENBUS_MAP_AI_SPAWN_DIAGNOSTICS")) {
        trafficFleet_.trafficSpawnDiagnosticsEnabled = std::string(diagnostics) == "1";
    }
    if (trafficFleet_.trafficSpawnDiagnosticsEnabled) {
        gameLog.Log("Map AI spawn-admission diagnostics enabled (1 Hz)");
    }
    if (drivetrainDiagnosticsEnabled_) {
        gameLog.Log("Native drivetrain variable diagnostics enabled (1 Hz)");
    }
    trafficFleet_.aiSimulationRateHz = positiveEnvironmentRate("OPENBUS_AI_HZ", 0.0);
    trafficFleet_.aiMaximumRateHz = positiveEnvironmentRate("OPENBUS_MAX_FPS", 0.0);
    trafficFleet_.aiRateDivisor = positiveEnvironmentRate("OPENBUS_AI_HZ_DIVISOR", 1.0);
    aiSpotlightScheduleConfig_.nearDistanceMeters =
        positiveEnvironmentRate("OPENBUS_AI_SPOTLIGHT_NEAR_METERS", 60.0);
    aiSpotlightScheduleConfig_.mediumDistanceMeters =
        positiveEnvironmentRate("OPENBUS_AI_SPOTLIGHT_MEDIUM_METERS", 180.0);
    aiSpotlightScheduleConfig_.nearIntervalFrames =
        positiveEnvironmentFrameInterval("OPENBUS_AI_SPOTLIGHT_NEAR_FRAMES", 2);
    aiSpotlightScheduleConfig_.mediumIntervalFrames =
        positiveEnvironmentFrameInterval("OPENBUS_AI_SPOTLIGHT_MEDIUM_FRAMES", 6);
    aiSpotlightScheduleConfig_.farIntervalFrames =
        positiveEnvironmentFrameInterval("OPENBUS_AI_SPOTLIGHT_FAR_FRAMES", 20);
    aiSpotlightScheduleConfig_.approachingSpeedMetersPerSecond =
        positiveEnvironmentRate("OPENBUS_AI_SPOTLIGHT_APPROACH_MPS", 5.0);
    aiSpotlightScheduleConfig_.highSpeedMetersPerSecond =
        positiveEnvironmentRate("OPENBUS_AI_SPOTLIGHT_HIGH_SPEED_MPS", 18.0);
    if (aiSpotlightScheduleConfig_.nearDistanceMeters >=
        aiSpotlightScheduleConfig_.mediumDistanceMeters) {
        gameLog.Warning("AI spotlight near distance must be less than medium distance; "
                        "using 60 m and 180 m defaults");
        aiSpotlightScheduleConfig_.nearDistanceMeters = 60.0;
        aiSpotlightScheduleConfig_.mediumDistanceMeters = 180.0;
    }
    if (aiSpotlightScheduleConfig_.nearIntervalFrames >
            aiSpotlightScheduleConfig_.mediumIntervalFrames ||
        aiSpotlightScheduleConfig_.mediumIntervalFrames >
            aiSpotlightScheduleConfig_.farIntervalFrames) {
        gameLog.Warning("AI spotlight intervals must increase with distance; "
                        "using 2/6/20 frame defaults");
        aiSpotlightScheduleConfig_.nearIntervalFrames = 2;
        aiSpotlightScheduleConfig_.mediumIntervalFrames = 6;
        aiSpotlightScheduleConfig_.farIntervalFrames = 20;
    }
    gameLog.Log("AI spotlight scheduling intervals are " +
                std::to_string(aiSpotlightScheduleConfig_.nearIntervalFrames) + "/" +
                std::to_string(aiSpotlightScheduleConfig_.mediumIntervalFrames) + "/" +
                std::to_string(aiSpotlightScheduleConfig_.farIntervalFrames) +
                " frames at <= " + std::to_string(aiSpotlightScheduleConfig_.nearDistanceMeters) +
                " m, <= " + std::to_string(aiSpotlightScheduleConfig_.mediumDistanceMeters) +
                " m and farther (approaching/high-speed lights update twice as often).");
    const double renderFpsCapHz = graphicsFpsCap(graphicsPreferences_.values.fpsCap);
    frameTiming_.setFrameRateCap(renderFpsCapHz);
    mainViewMinimumObjectViewportFraction_ =
        minimumObjectViewportFraction("OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT",
                                      graphicsPreferences_.values.minimumObjectSizeMainPercent);
    reflectionMinimumObjectViewportFraction_ =
        minimumObjectViewportFraction("OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT",
                                      graphicsPreferences_.values.minimumObjectSizeMirrorsPercent);
    if (mainViewMinimumObjectViewportFraction_ > 0.0) {
        gameLog.Log("Main-view minimum object size culling set to " +
                    std::to_string(mainViewMinimumObjectViewportFraction_ * 100.0) + "%");
    }
    if (reflectionMinimumObjectViewportFraction_ > 0.0) {
        gameLog.Log("Mirror/camera minimum object size culling set to " +
                    std::to_string(reflectionMinimumObjectViewportFraction_ * 100.0) + "%");
    }
    gameLog.Log(trafficFleet_.aiSimulationRateHz > 0.0
                    ? "AI traffic simulation rate set to " +
                          std::to_string(trafficFleet_.aiSimulationRateHz) + " Hz"
                    : "AI traffic simulation rate follows average FPS divided by " +
                          std::to_string(trafficFleet_.aiRateDivisor) +
                          " (60 Hz until an FPS average is available)");
    if (trafficFleet_.aiMaximumRateHz > 0.0) {
        gameLog.Log("AI traffic rate capped at " + std::to_string(trafficFleet_.aiMaximumRateHz) +
                    " Hz");
    }
    if (renderFpsCapHz > 0.0) {
        gameLog.Log("Render frame rate capped at " + std::to_string(renderFpsCapHz) + " FPS");
    } else {
        gameLog.Log("Render frame rate is not capped");
    }
    mouseLookEnabled_ = parseEnabledFlag(openbus::getEnvironment("OPENBUS_MOUSE_LOOK"));
    if (mouseLookEnabled_) {
        gameLog.Log("Mouse camera look enabled (F4 toggles; move the mouse to look around)");
    }
    if (const char* scriptRate = openbus::getEnvironment("OPENBUS_SCRIPT_HZ")) {
        try {
            std::size_t parsed = 0;
            const double requestedRate = std::stod(scriptRate, &parsed);
            if (!std::isfinite(requestedRate) || scriptRate[parsed] != '\0') {
                throw std::invalid_argument("Invalid OPENBUS_SCRIPT_HZ");
            }
            const double rate = std::clamp(requestedRate, 0.0, 1000.0);
            if (rate > 0.0 && !std::isfinite(1.0 / rate)) {
                throw std::invalid_argument("OPENBUS_SCRIPT_HZ is too small");
            }
            scriptRateHz_ = rate;
        } catch (const std::exception&) {
            scriptRateHz_ = 0.0;
            gameLog.Warning("Invalid OPENBUS_SCRIPT_HZ; scripts will follow the render rate");
        }
    }
    sceneryScriptRateHz_ =
        positiveEnvironmentRate("OPENBUS_SCENERY_HZ", openbus::app::DEFAULT_SCENERY_SCRIPT_RATE_HZ);
    if (const char* hoverRate = openbus::getEnvironment("OPENBUS_HOVER_HZ")) {
        try {
            std::size_t parsed = 0;
            const double rate = std::stod(hoverRate, &parsed);
            if (!std::isfinite(rate) || hoverRate[parsed] != '\0') {
                throw std::invalid_argument("Invalid hover rate");
            }
            const double rateHz = std::clamp(rate, 0.0, 1000.0);
            clickableHoverRefreshInterval_ = rateHz > 0.0 ? 1.0 / rateHz : 0.0;
        } catch (const std::invalid_argument&) {
            gameLog.Warning("Invalid OPENBUS_HOVER_HZ; using the default 75 ms hover interval");
        } catch (const std::out_of_range&) {
            gameLog.Warning(
                "OPENBUS_HOVER_HZ out of range; using the default 75 ms hover interval");
        }
    }
    if (clickableHoverRefreshInterval_ > 0.0) {
        gameLog.Log("Stationary-pointer hover refresh limited to " +
                    std::to_string(1.0 / clickableHoverRefreshInterval_) + " Hz");
    } else {
        gameLog.Log("Hover refresh follows the render rate");
    }
    if (const char* steeringSmoothing = openbus::getEnvironment("OPENBUS_STEERING_SMOOTHING")) {
        try {
            steeringSmoothingRate_ = std::clamp(std::stod(steeringSmoothing), 0.0, 1000.0);
        } catch (const std::exception&) {
            steeringSmoothingRate_ = 0.0;
        }
    }
    gameLog.Log("Mouse steering smoothing: " +
                std::to_string(openbus::input::DEFAULT_MOUSE_STEERING_SMOOTHING_RATE) +
                " input units/s; keyboard steering remains unsmoothed");
    if (scriptRateHz_ > 0.0) {
        gameLog.Log("Script rate limited to " + std::to_string(scriptRateHz_) + " Hz");
    } else {
        gameLog.Log("Scripts follow the render rate");
    }
    gameLog.Log("Scenery-object frame scripts limited to " + std::to_string(sceneryScriptRateHz_) +
                " Hz");
#if defined(__linux__)
    glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
#endif
    if (!glfwInit()) {
        gameLog.Error("Failed to initialize GLFW");
        throw std::runtime_error("Failed to initialize GLFW");
    }
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    const bool benchmarkMode = parseEnabledFlag(openbus::getEnvironment("OPENBUS_BENCHMARK"));
    int windowWidth = benchmarkMode ? width : graphicsPreferences_.values.width;
    int windowHeight = benchmarkMode ? height : graphicsPreferences_.values.height;
    GLFWmonitor* windowMonitor = nullptr;
    GLFWmonitor* selectedMonitor = nullptr;
    bool centerWindowOnMonitor = false;
    int refreshRate = GLFW_DONT_CARE;
    const auto windowMode = graphicsPreferences_.values.windowMode;
    if (!benchmarkMode) {
        int monitorCount = 0;
        GLFWmonitor** monitors = glfwGetMonitors(&monitorCount);
        const int monitorIndex = graphicsPreferences_.values.monitor;
        if (monitors == nullptr || monitorCount == 0) {
            gameLog.Warning("No display monitor is available; starting windowed.");
        } else {
            selectedMonitor = monitors[monitorIndex < monitorCount ? std::max(monitorIndex, 0) : 0];
            if (monitorIndex >= monitorCount) {
                gameLog.Warning("Configured monitor is unavailable; using the primary display.");
            }
            if (windowMode == "exclusive") {
                const GLFWvidmode* requestedMode = nullptr;
                int modeCount = 0;
                const GLFWvidmode* modes = glfwGetVideoModes(selectedMonitor, &modeCount);
                for (int index = 0; modes != nullptr && index < modeCount; ++index) {
                    if (modes[index].width == windowWidth && modes[index].height == windowHeight &&
                        modes[index].refreshRate == graphicsPreferences_.values.refreshRate) {
                        requestedMode = &modes[index];
                        break;
                    }
                }
                if (requestedMode == nullptr) {
                    requestedMode = glfwGetVideoMode(selectedMonitor);
                    if (requestedMode != nullptr) {
                        windowWidth = requestedMode->width;
                        windowHeight = requestedMode->height;
                        gameLog.Warning("Configured exclusive display mode is unavailable; using "
                                        "the monitor's current mode.");
                    }
                }
                if (requestedMode != nullptr) {
                    windowMonitor = selectedMonitor;
                    refreshRate = requestedMode->refreshRate;
                }
            } else if (windowMode == "borderless") {
                const GLFWvidmode* desktopMode = glfwGetVideoMode(selectedMonitor);
                if (desktopMode != nullptr) {
                    windowWidth = desktopMode->width;
                    windowHeight = desktopMode->height;
                    windowMonitor = nullptr;
                    glfwWindowHint(GLFW_REFRESH_RATE, GLFW_DONT_CARE);
                }
            } else {
                centerWindowOnMonitor = glfwGetVideoMode(selectedMonitor) != nullptr;
            }
        }
    }
    if (benchmarkMode) {
        glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
    } else {
        glfwWindowHint(GLFW_DECORATED, windowMode == "borderless" ? GLFW_FALSE : GLFW_TRUE);
    }
    glfwWindowHint(GLFW_VISIBLE, GLFW_TRUE);
    glfwWindowHint(GLFW_REFRESH_RATE, refreshRate);
    window_ = glfwCreateWindow(windowWidth, windowHeight, title, windowMonitor, nullptr);
    glfwWindowHint(GLFW_REFRESH_RATE, GLFW_DONT_CARE);
    if (!window_) {
        gameLog.Error("Failed to create Diligent no-API window");
        glfwTerminate();
        throw std::runtime_error("Failed to create Diligent no-API window");
    }
    if (benchmarkMode) {
        gameLog.Log(
            std::string("Benchmark window is ") +
            (glfwGetWindowAttrib(window_, GLFW_VISIBLE) == GLFW_TRUE ? "visible" : "hidden"));
    }
    if (!benchmarkMode && selectedMonitor != nullptr &&
        (windowMode == "borderless" || centerWindowOnMonitor)) {
        int monitorX = 0;
        int monitorY = 0;
        glfwGetMonitorPos(selectedMonitor, &monitorX, &monitorY);
        if (centerWindowOnMonitor) {
            const GLFWvidmode* desktopMode = glfwGetVideoMode(selectedMonitor);
            if (desktopMode != nullptr) {
                monitorX += (desktopMode->width - windowWidth) / 2;
                monitorY += (desktopMode->height - windowHeight) / 2;
            }
        }
        glfwSetWindowPos(window_, monitorX, monitorY);
    }
    glfwSetWindowUserPointer(window_, this);
    glfwSetScrollCallback(window_, &RenderLoop::scrollCallback);
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    try {
        initializeDiligentBackend();
    } catch (...) {
        glfwDestroyWindow(window_);
        window_ = nullptr;
        glfwTerminate();
        throw;
    }
#else
    glfwDestroyWindow(window_);
    window_ = nullptr;
    glfwTerminate();
    throw std::runtime_error("OpenBus requires the Diligent Vulkan renderer");
#endif
    clickableCursor_ = glfwCreateStandardCursor(GLFW_HAND_CURSOR);
    mouseSteeringCursor_ = glfwCreateStandardCursor(GLFW_CROSSHAIR_CURSOR);
    if (mouseLookEnabled_) {
        glfwSetInputMode(window_, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
        glfwGetCursorPos(window_, &previousCursorX_, &previousCursorY_);
    }
    gameLog.Log("RenderLoop initialized");
}

#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
void RenderLoop::initializeDiligentBackend() {
    if (window_ == nullptr) {
        throw std::logic_error("Diligent initialization requires a valid GLFW window");
    }
    diligentDebugView_ =
        openbus::app::diligentDebugViewForPreference(graphicsPreferences_.values.temporalDebugView);
    framePresenter_ =
        openbus::app::createDiligentFrameRenderer(*window_, graphicsPreferences_.values);
    glfwGetFramebufferSize(window_, &framebufferWidth_, &framebufferHeight_);
    const char* vsyncSetting = openbus::getEnvironment("OPENBUS_VSYNC");
    std::string normalizedVsyncSetting =
        vsyncSetting == nullptr ? std::string{} : std::string(vsyncSetting);
    const auto isWhitespace = [](unsigned char character) { return std::isspace(character) != 0; };
    while (!normalizedVsyncSetting.empty() &&
           isWhitespace(static_cast<unsigned char>(normalizedVsyncSetting.front()))) {
        normalizedVsyncSetting.erase(normalizedVsyncSetting.begin());
    }
    while (!normalizedVsyncSetting.empty() &&
           isWhitespace(static_cast<unsigned char>(normalizedVsyncSetting.back()))) {
        normalizedVsyncSetting.pop_back();
    }
    if (normalizedVsyncSetting.size() >= 2 &&
        ((normalizedVsyncSetting.front() == '"' && normalizedVsyncSetting.back() == '"') ||
         (normalizedVsyncSetting.front() == '\'' && normalizedVsyncSetting.back() == '\''))) {
        normalizedVsyncSetting =
            normalizedVsyncSetting.substr(1, normalizedVsyncSetting.size() - 2);
    }
    std::transform(normalizedVsyncSetting.begin(), normalizedVsyncSetting.end(),
                   normalizedVsyncSetting.begin(), [](unsigned char character) {
                       return static_cast<char>(std::tolower(character));
                   });
    vsyncEnabled_ = vsyncSetting == nullptr
                        ? graphicsPreferences_.values.vsync
                        : (normalizedVsyncSetting != "0" && normalizedVsyncSetting != "off" &&
                           normalizedVsyncSetting != "false");
    framePresenter_->setVerticalSync(vsyncEnabled_);
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("Diligent initialization did not create a Diligent frame renderer");
    }
    const auto maximumAnisotropy = diligentRenderer->maximumAnisotropy();
    textureAnisotropySupported_ = maximumAnisotropy > 1;
    maximumTextureAnisotropy_ = static_cast<float>(maximumAnisotropy);
    appliedTextureAnisotropy_ = static_cast<float>(
        std::min(static_cast<Diligent::Uint32>(graphicsPreferences_.values.anisotropicFiltering),
                 maximumAnisotropy));
    if (graphicsPreferences_.values.anisotropicFiltering > 1 && !textureAnisotropySupported_) {
        gameLog.Warning("Anisotropic filtering was requested but is not supported by this "
                        "Diligent device.");
    } else {
        gameLog.Log("Diligent material texture anisotropic filtering: " +
                    std::to_string(appliedTextureAnisotropy_) + "x (device maximum " +
                    std::to_string(maximumTextureAnisotropy_) + "x)");
    }
    gameLog.Log("Diligent Vulkan renderer initialized; VSync " +
                std::string(vsyncEnabled_ ? "enabled" : "disabled"));
}
#endif

void RenderLoop::shutdownRendererBackend() {
    framePresenter_.reset();
}

RenderLoop::~RenderLoop() {
    gameLog.Log("RenderLoop shutting down");
    persistPlayerOdometer(true);
    if (framePresenter_ != nullptr) {
        try {
            framePresenter_->waitForIdle();
        } catch (const std::exception& error) {
            gameLog.Error("Renderer shutdown wait failed: " + std::string(error.what()));
        } catch (...) {
            gameLog.Error("Renderer shutdown wait failed with an unknown error");
        }
    }
    trafficFleet_.worker.reset();
    for (TrafficVehicleState& state : trafficFleet_.vehicles) {
        if (!state.pendingVehicle.valid()) {
            continue;
        }
        try {
            std::unique_ptr<Vehicle> pendingVehicle = state.pendingVehicle.get();
        } catch (const std::exception& error) {
            gameLog.Warning("Map traffic vehicle loader failed during shutdown: " +
                            std::string(error.what()));
        } catch (...) {
            gameLog.Warning(
                "Map traffic vehicle loader failed during shutdown with an unknown error");
        }
    }
    if (window_ != nullptr && mouseLookEnabled_) {
        glfwSetInputMode(window_, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    }
    diligentMapSceneryUpdateCache_.reset();
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    diligentDirectionalShadowCameras_.reset();
    diligentDirectionalShadowActiveCameras_.reset();
    diligentDirectionalShadowRefresh_.reset();
    diligentDirectionalShadowUsesMoon_ = false;
    diligentDirectionalShadowLastUpdateFrame_ = 0;
#endif
    mapRenderer_.reset();
    playerVehicle_ = nullptr;
    assetRequestManager_->join();
    vehicles_.clear();
    Vehicle::clearSharedDisplayCache();
    shutdownRendererBackend();
    assetRequestManager_.reset();

    if (clickableCursor_ != nullptr) {
        glfwDestroyCursor(clickableCursor_);
        clickableCursor_ = nullptr;
    }
    if (mouseSteeringCursor_ != nullptr) {
        glfwDestroyCursor(mouseSteeringCursor_);
        mouseSteeringCursor_ = nullptr;
    }

    if (window_) {
        glfwDestroyWindow(window_);
    }

    glfwTerminate();
}
