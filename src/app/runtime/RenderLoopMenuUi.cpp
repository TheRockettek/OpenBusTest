#include "app/runtime/RenderLoopInternal.h"
#include "app/weather/CustomWeatherUi.h"
#include "app/ImGuiScale.h"
#include "app/runtime/ScopedSwapInterval.h"
#include "app/SteamPresence.h"
#include "app/traffic/PlayerTimetableDiagnostics.h"
#include "config/VehicleCatalog.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "map/validation/MapAssetValidation.h"
#include "physics/BusConfiguration.h"
#include "render/AssetRequestManager.h"

#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/render/DiligentFrameRenderer.h"
#include "app/window/DiligentGraphicsPreferences.h"
#endif

#include <imgui.h>

#include <algorithm>
#include <array>

#include <cctype>
#include <cmath>
#include <chrono>
#include <ctime>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <string>
#include <system_error>
namespace {
using openbus::pathToUtf8;

std::string spawnLabel(std::size_t index, const openbus::map::MapEntryPoint& entryPoint) {
    return "[" + std::to_string(index) + "] " +
           (entryPoint.name.empty() ? std::string("(unnamed)") : entryPoint.name);
}

void drawMapEntryPointCombo(const std::vector<openbus::map::MapEntryPoint>& entryPoints,
                            std::size_t& selectedIndex, const char* label) {
    if (entryPoints.empty()) {
        ImGui::TextUnformatted("This map has no spawn locations.");
        return;
    }
    selectedIndex = std::min(selectedIndex, entryPoints.size() - 1);
    const std::string current = spawnLabel(selectedIndex, entryPoints[selectedIndex]);
    if (ImGui::BeginCombo(label, current.c_str())) {
        for (std::size_t index = 0; index < entryPoints.size(); ++index) {
            const std::string option = spawnLabel(index, entryPoints[index]);
            const bool selected = index == selectedIndex;
            if (ImGui::Selectable(option.c_str(), selected)) {
                selectedIndex = index;
            }
            if (selected) {
                ImGui::SetItemDefaultFocus();
            }
        }
        ImGui::EndCombo();
    }
}

} // namespace

void RenderLoop::previewDisplaySettings() {
    if (displayPreviewPending_)
        return;

    int windowX = 0;
    int windowY = 0;
    glfwGetWindowPos(window_, &windowX, &windowY);
    glfwGetWindowSize(window_, &displayPreviewPreviousWidth_, &displayPreviewPreviousHeight_);
    displayPreviewPreviousX_ = windowX;
    displayPreviewPreviousY_ = windowY;
    displayPreviewPreviousDecorated_ = glfwGetWindowAttrib(window_, GLFW_DECORATED) == GLFW_TRUE;
    displayPreviewPreviousMonitor_ = glfwGetWindowMonitor(window_);
    displayPreviewPreviousRefreshRate_ = GLFW_DONT_CARE;
    if (displayPreviewPreviousMonitor_ != nullptr) {
        const GLFWvidmode* currentMode = glfwGetVideoMode(displayPreviewPreviousMonitor_);
        if (currentMode != nullptr) {
            displayPreviewPreviousRefreshRate_ = currentMode->refreshRate;
        }
    }
    displayPreviewPreviousPreferences_ = activeGraphicsPreferences_;

    GLFWmonitor* targetMonitor = nullptr;
    int targetX = displayPreviewPreviousX_;
    int targetY = displayPreviewPreviousY_;
    int targetWidth = graphicsPreferences_.values.width;
    int targetHeight = graphicsPreferences_.values.height;
    int targetRefreshRate = GLFW_DONT_CARE;
    const auto& preferences = graphicsPreferences_.values;
    int monitorCount = 0;
    GLFWmonitor** monitors = glfwGetMonitors(&monitorCount);
    GLFWmonitor* selectedMonitor = nullptr;
    if (monitors != nullptr && monitorCount > 0) {
        const int monitorIndex =
            preferences.monitor < monitorCount ? std::max(preferences.monitor, 0) : 0;
        selectedMonitor = monitors[monitorIndex];
    }

    if (preferences.windowMode != "windowed") {
        if (selectedMonitor == nullptr) {
            displayPreviewError_ = "No display monitor is available for fullscreen modes.";
            return;
        }
        if (preferences.windowMode == "borderless") {
            const GLFWvidmode* desktopMode = glfwGetVideoMode(selectedMonitor);
            if (desktopMode == nullptr) {
                displayPreviewError_ = "The selected monitor has no available display mode.";
                return;
            }
            targetWidth = desktopMode->width;
            targetHeight = desktopMode->height;
            glfwGetMonitorPos(selectedMonitor, &targetX, &targetY);
        } else {
            targetMonitor = selectedMonitor;
            int modeCount = 0;
            const GLFWvidmode* modes = glfwGetVideoModes(targetMonitor, &modeCount);
            const GLFWvidmode* selectedMode = nullptr;
            for (int index = 0; modes != nullptr && index < modeCount; ++index) {
                if (modes[index].width == preferences.width &&
                    modes[index].height == preferences.height &&
                    modes[index].refreshRate == preferences.refreshRate) {
                    selectedMode = &modes[index];
                    break;
                }
            }
            if (selectedMode == nullptr) {
                displayPreviewError_ = "The selected resolution and refresh rate are not "
                                       "available on this monitor.";
                return;
            }
            targetWidth = selectedMode->width;
            targetHeight = selectedMode->height;
            targetRefreshRate = selectedMode->refreshRate;
            targetX = 0;
            targetY = 0;
        }
    } else if (selectedMonitor != nullptr) {
        const GLFWvidmode* desktopMode = glfwGetVideoMode(selectedMonitor);
        if (desktopMode != nullptr) {
            int monitorX = 0;
            int monitorY = 0;
            glfwGetMonitorPos(selectedMonitor, &monitorX, &monitorY);
            targetX = monitorX + (desktopMode->width - targetWidth) / 2;
            targetY = monitorY + (desktopMode->height - targetHeight) / 2;
        }
    }

    glfwSetWindowAttrib(window_, GLFW_DECORATED,
                        preferences.windowMode == "borderless" ? GLFW_FALSE : GLFW_TRUE);
    glfwSetWindowMonitor(window_, targetMonitor, targetX, targetY, targetWidth, targetHeight,
                         targetRefreshRate);

    int actualWidth = 0;
    int actualHeight = 0;
    glfwGetWindowSize(window_, &actualWidth, &actualHeight);
    const bool isExclusive = preferences.windowMode == "exclusive";
    if ((isExclusive && glfwGetWindowMonitor(window_) == nullptr) ||
        (!isExclusive && glfwGetWindowMonitor(window_) != nullptr) || actualWidth != targetWidth ||
        actualHeight != targetHeight) {
        revertDisplaySettingsPreview();
        displayPreviewError_ = "The display mode could not be applied; the previous mode was "
                               "restored.";
        return;
    }

    displayPreviewError_.clear();
    displayPreviewDeadline_ = glfwGetTime() + 15.0;
    displayPreviewPending_ = true;
    ImGui::OpenPopup("Confirm display settings");
}

void RenderLoop::revertDisplaySettingsPreview() {
    GLFWmonitor* restoreMonitor = displayPreviewPreviousMonitor_;
    if (restoreMonitor != nullptr) {
        int monitorCount = 0;
        GLFWmonitor** monitors = glfwGetMonitors(&monitorCount);
        const bool stillConnected =
            monitors != nullptr &&
            std::find(monitors, monitors + monitorCount, restoreMonitor) != monitors + monitorCount;
        if (!stillConnected)
            restoreMonitor = nullptr;
    }
    glfwSetWindowAttrib(window_, GLFW_DECORATED,
                        displayPreviewPreviousDecorated_ ? GLFW_TRUE : GLFW_FALSE);
    glfwSetWindowMonitor(
        window_, restoreMonitor, displayPreviewPreviousX_, displayPreviewPreviousY_,
        displayPreviewPreviousWidth_, displayPreviewPreviousHeight_,
        restoreMonitor == nullptr ? GLFW_DONT_CARE : displayPreviewPreviousRefreshRate_);
    auto& preferences = graphicsPreferences_.values;
    preferences.windowMode = displayPreviewPreviousPreferences_.windowMode;
    preferences.width = displayPreviewPreviousPreferences_.width;
    preferences.height = displayPreviewPreviousPreferences_.height;
    preferences.refreshRate = displayPreviewPreviousPreferences_.refreshRate;
    preferences.monitor = displayPreviewPreviousPreferences_.monitor;
    displayPreviewPending_ = false;
}

void RenderLoop::drawPauseMenuUi() {
    if (displayPreviewPending_ && !pauseMenuOpen_ && !mainMenuGraphicsOpen_) {
        pauseMenuOpen_ = true;
        setPausedState(true);
    }
    if (!imguiEnabled_ || renderingReflection_ || captureMode_ ||
        (!pauseMenuOpen_ && !displayPreviewPending_ && !mainMenuGraphicsOpen_)) {
        return;
    }

    const bool graphicsSettingsOnly = mainMenuGraphicsOpen_;
    if (!pauseMenuOpen_ && !graphicsSettingsOnly)
        return;

    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x * 0.5F,
                                   viewport->WorkPos.y + viewport->WorkSize.y * 0.5F),
                            ImGuiCond_Always, ImVec2(0.5F, 0.5F));
    ImGui::SetNextWindowBgAlpha(0.95F);
    if (!ImGui::Begin(graphicsSettingsOnly ? "Graphics settings" : "Pause Menu", nullptr,
                      ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse |
                          ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings)) {
        ImGui::End();
        return;
    }

    if (displayPreviewPending_ && ImGui::BeginPopupModal("Confirm display settings", nullptr,
                                                         ImGuiWindowFlags_AlwaysAutoResize)) {
        if (glfwGetTime() >= displayPreviewDeadline_) {
            revertDisplaySettingsPreview();
            displayPreviewError_ = "Display settings were reverted because they were not "
                                   "confirmed in time.";
            ImGui::CloseCurrentPopup();
        } else {
            const double secondsRemaining = std::max(0.0, displayPreviewDeadline_ - glfwGetTime());
            ImGui::TextWrapped("Keep these display settings? They will revert automatically "
                               "unless confirmed.");
            ImGui::Text("Reverting in %.0f seconds.", secondsRemaining);
            if (ImGui::Button("Keep settings")) {
                activeGraphicsPreferences_.windowMode = graphicsPreferences_.values.windowMode;
                activeGraphicsPreferences_.width = graphicsPreferences_.values.width;
                activeGraphicsPreferences_.height = graphicsPreferences_.values.height;
                activeGraphicsPreferences_.refreshRate = graphicsPreferences_.values.refreshRate;
                activeGraphicsPreferences_.monitor = graphicsPreferences_.values.monitor;
                displayPreviewPending_ = false;
                displayPreviewError_.clear();
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button("Revert now")) {
                revertDisplaySettingsPreview();
                displayPreviewError_ = "Display settings were reverted.";
                ImGui::CloseCurrentPopup();
            }
        }
        ImGui::EndPopup();
    }

    if (graphicsSettingsOnly) {
        ImGui::BeginDisabled(displayPreviewPending_);
        if (ImGui::Button("Back to startup menu", openbus::ui::px(260.0F, 36.0F))) {
            mainMenuGraphicsOpen_ = false;
        }
        ImGui::EndDisabled();
    } else {
        if (ImGui::Button("Resume", openbus::ui::px(260.0F, 36.0F))) {
            pauseMenuOpen_ = false;
            busOverridesEditorOpen_ = false;
            setPausedState(false);
        }
    }
    ImGui::Separator();
    drawGraphicsSettingsUi(graphicsSettingsOnly);
    if (graphicsSettingsOnly) {
        ImGui::End();
        return;
    }

    ImGui::BeginDisabled(!graphicsPreferencesLoaded_);
    if (ImGui::Checkbox("Show help arrows", &graphicsPreferences_.values.showHelpArrows)) {
        try {
            auto diskPreferences = openbus::core::loadGraphicsPreferences(graphicsPreferencesPath_);
            auto edited = graphicsPreferencesBaseline_;
            edited.showHelpArrows = graphicsPreferences_.values.showHelpArrows;
            diskPreferences.values = openbus::core::mergeGraphicsPreferences(
                graphicsPreferencesBaseline_, edited, diskPreferences.values);
            openbus::core::saveGraphicsPreferences(graphicsPreferencesPath_, diskPreferences);
            graphicsPreferences_.values.showHelpArrows = diskPreferences.values.showHelpArrows;
            graphicsPreferencesBaseline_.showHelpArrows = diskPreferences.values.showHelpArrows;
            graphicsPreferences_.lines = std::move(diskPreferences.lines);
            pendingGraphicsPreferencesApply_ = true;
            graphicsPreferencesError_.clear();
        } catch (const std::exception& error) {
            graphicsPreferences_.values.showHelpArrows = activeGraphicsPreferences_.showHelpArrows;
            graphicsPreferencesError_ = error.what();
            gameLog.Error("Could not save help-arrow preference: " + graphicsPreferencesError_);
        }
    }
    ImGui::EndDisabled();
    if (!graphicsPreferencesLoaded_) {
        ImGui::TextDisabled("Help-arrow visibility cannot be saved until graphics settings load.");
    }
    if (!graphicsPreferencesError_.empty()) {
        ImGui::TextWrapped("Graphics settings error: %s", graphicsPreferencesError_.c_str());
    }

    drawWeatherMenuUi();
    ImGui::Separator();
    if (playerTimetable_.state) {
        if (playerTimetable_.state->stopAfterCurrentTrip) {
            ImGui::TextUnformatted("Driving will stop at this trip's terminus.");
        } else if (ImGui::Button("Stop driving after this trip", openbus::ui::px(260.0F, 0.0F))) {
            playerTimetable_.state->stopAfterCurrentTrip = true;
        }
        if (ImGui::Button("Stop driving immediately", openbus::ui::px(260.0F, 0.0F))) {
            SetPlayerTimetableSelection(std::nullopt);
            selectedPlayerTimetableSelection_.reset();
        }
    } else if (playerVehicle_ != nullptr) {
        if (ImGui::Button("Start scheduled trip", openbus::ui::px(260.0F, 36.0F))) {
            openPlayerTimetablePopup_ = true;
            pauseMenuOpen_ = false;
            busOverridesEditorOpen_ = false;
            setPausedState(false);
        }
        if (ImGui::Button("Leave Bus", openbus::ui::px(260.0F, 36.0F))) {
            leaveMapBusRequestPending_ = true;
            pauseMenuOpen_ = false;
            busOverridesEditorOpen_ = false;
            setPausedState(false);
        }
        if (ImGui::Button("Remove Bus", openbus::ui::px(260.0F, 36.0F))) {
            removePlayerBusRequestPending_ = true;
            pauseMenuOpen_ = false;
            busOverridesEditorOpen_ = false;
        }
    } else if (mapBusVehicle_ != nullptr) {
        if (mapBusIsNearby()) {
            if (ImGui::Button("Enter Bus", openbus::ui::px(260.0F, 36.0F))) {
                enterMapBusRequestPending_ = true;
                pauseMenuOpen_ = false;
                busOverridesEditorOpen_ = false;
                setPausedState(false);
            }
        } else {
            ImGui::TextUnformatted("Walk closer to the parked bus to enter.");
        }
        if (ImGui::Button("Remove Bus", openbus::ui::px(260.0F, 36.0F))) {
            removePlayerBusRequestPending_ = true;
            pauseMenuOpen_ = false;
            busOverridesEditorOpen_ = false;
        }
    } else if (ImGui::Button("Spawn Bus", openbus::ui::px(260.0F, 36.0F))) {
        openSpawnPopup_ = true;
        pauseMenuOpen_ = false;
        busOverridesEditorOpen_ = false;
        setPausedState(false);
    }

    if (!playerTimetable_.state) {
        ImGui::Separator();
        drawMapEntryPointCombo(mapEntryPoints_, selectedMapSpawnEntryPointIndex_, "Bus location");
        if (mapBusVehicle_ != nullptr) {
            if (ImGui::Button("Teleport Bus to selected location",
                              openbus::ui::px(260.0F, 36.0F))) {
                if (selectedMapSpawnEntryPointIndex_ < mapEntryPoints_.size()) {
                    mapBusTeleportRequestPending_ =
                        mapEntryPoints_[selectedMapSpawnEntryPointIndex_].placement;
                }
            }
        } else {
            ImGui::TextUnformatted("This location will be used next time you spawn a bus.");
        }
    }

    ImGui::Separator();
    if (ImGui::Button("Debug Menu", openbus::ui::px(260.0F, 0.0F))) {
        debugMenuOpen_ = !debugMenuOpen_;
        debugCalendarInitialized_ = false;
    }
    if (playerVehicle_ != nullptr || mapBusVehicle_ != nullptr) {
        if (ImGui::Button("Bus Overrides", openbus::ui::px(260.0F, 0.0F))) {
            openBusOverridesEditor();
            ImGui::End();
            return;
        }
    }
    if (ImGui::Button("Quit to Menu", openbus::ui::px(260.0F, 0.0F))) {
        quitToMenuRequested_ = true;
        pauseMenuOpen_ = false;
        busOverridesEditorOpen_ = false;
    }
    if (ImGui::Button("Quit Game", openbus::ui::px(260.0F, 0.0F))) {
        requestClose();
    }
    ImGui::TextUnformatted("Esc: resume or open/close this menu | P: pause/resume");
    ImGui::End();
}

void RenderLoop::drawDebugMenuUi() {
    if (!imguiEnabled_ || !debugMenuOpen_ || renderingReflection_ || captureMode_) {
        return;
    }

    SystemVariables& calendar = simulationState_.sharedVariables();
    if (!debugCalendarInitialized_) {
        debugCalendarYear_ = static_cast<int>(calendar.get("year"));
        debugCalendarMonth_ = static_cast<int>(calendar.get("month"));
        debugCalendarDay_ = static_cast<int>(calendar.get("day"));
        const int timeSeconds = static_cast<int>(calendar.get("time"));
        debugCalendarHour_ = timeSeconds / 3600;
        debugCalendarMinute_ = (timeSeconds % 3600) / 60;
        debugCalendarInitialized_ = true;
    }

    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(
        ImVec2(viewport->WorkPos.x + viewport->WorkSize.x - openbus::ui::px(20.0F),
               viewport->WorkPos.y + openbus::ui::px(20.0F)),
        ImGuiCond_FirstUseEver, ImVec2(1.0F, 0.0F));
    ImGui::SetNextWindowBgAlpha(0.95F);
    if (!ImGui::Begin("OpenBus Debug Menu", &debugMenuOpen_,
                      ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse |
                          ImGuiWindowFlags_NoSavedSettings)) {
        ImGui::End();
        return;
    }

    const int currentTime = static_cast<int>(calendar.get("time"));
    ImGui::Text("Current map time: %04d-%02d-%02d %02d:%02d",
                static_cast<int>(calendar.get("year")), static_cast<int>(calendar.get("month")),
                static_cast<int>(calendar.get("day")), currentTime / 3600,
                (currentTime % 3600) / 60);
    ImGui::Separator();
    ImGui::TextUnformatted("Set map date and time");
    ImGui::SetNextItemWidth(openbus::ui::px(100.0F));
    ImGui::InputInt("Year", &debugCalendarYear_, 1, 1);
    ImGui::SetNextItemWidth(openbus::ui::px(100.0F));
    ImGui::InputInt("Month", &debugCalendarMonth_, 1, 1);
    ImGui::SetNextItemWidth(openbus::ui::px(100.0F));
    ImGui::InputInt("Day", &debugCalendarDay_, 1, 1);
    ImGui::SetNextItemWidth(openbus::ui::px(100.0F));
    ImGui::InputInt("Hour", &debugCalendarHour_, 1, 1);
    ImGui::SetNextItemWidth(openbus::ui::px(100.0F));
    ImGui::InputInt("Minute", &debugCalendarMinute_, 1, 1);

    const std::chrono::year_month_day selectedDate{
        std::chrono::year{std::clamp(debugCalendarYear_, 1, 9999)},
        std::chrono::month{static_cast<unsigned>(std::clamp(debugCalendarMonth_, 1, 12))},
        std::chrono::day{static_cast<unsigned>(std::clamp(debugCalendarDay_, 1, 31))}};
    const bool validDateTime =
        debugCalendarYear_ >= 1 && debugCalendarYear_ <= 9999 && debugCalendarMonth_ >= 1 &&
        debugCalendarMonth_ <= 12 && debugCalendarDay_ >= 1 && debugCalendarDay_ <= 31 &&
        selectedDate.ok() && debugCalendarHour_ >= 0 && debugCalendarHour_ < 24 &&
        debugCalendarMinute_ >= 0 && debugCalendarMinute_ < 60;
    if (!validDateTime) {
        ImGui::TextColored(ImVec4(1.0F, 0.45F, 0.35F, 1.0F), "Enter a valid date and time.");
    }
    ImGui::BeginDisabled(!validDateTime);
    if (ImGui::Button("Apply date and time")) {
        mapCalendarRequestPending_ = MapCalendarRequest{
            debugCalendarYear_, debugCalendarMonth_, debugCalendarDay_,
            static_cast<double>(debugCalendarHour_ * 3600 + debugCalendarMinute_ * 60)};
    }
    ImGui::EndDisabled();
    ImGui::TextWrapped("Changing the date updates the simulation clock and traffic population, "
                       "but does not reload Chrono tile or timetable overlays. Reload the map "
                       "to apply a different Chrono scenario.");
    ImGui::Checkbox("Fast-forward map clock (60x)", &debugFastMapClock_);
    ImGui::TextDisabled(
        "Only the map clock and sun cycle are accelerated; physics and traffic are unchanged.");
    ImGui::Checkbox("Show traffic route helpers (F2)", &trafficSplineDebugOverlay_);

#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    if (framePresenter_ != nullptr) {
        ImGui::Checkbox("Show all light sources", &lightSourceDebugOverlay_);
        ImGui::Checkbox("Show mirror render targets", &mirrorDebugView_);
        ImGui::TextDisabled(
            "Markers and cones are overlaid on the scene; only active lights are shown.");
        if (playerVehicle_ != nullptr && playerVehicle_->odeSimulation != nullptr) {
            const BusSimulation& simulation = *playerVehicle_->odeSimulation;
            const BodyPose chassis = simulation.chassisPose();
            const double pitch = std::asin(std::clamp(-chassis.rotation[6], -1.0, 1.0));
            const double roll = std::atan2(chassis.rotation[7], chassis.rotation[8]);
            ImGui::Separator();
            ImGui::Text("Idle physics: %.3f m/s; pitch %.3f deg; roll %.3f deg", simulation.speed(),
                        pitch * 180.0 / std::numbers::pi, roll * 180.0 / std::numbers::pi);
            const std::vector<double> springFactors =
                physicsAxleSpringFactors(*playerVehicle_, simulation.axleCount());
            for (std::size_t wheel = 0; wheel < simulation.wheelCount(); ++wheel) {
                const double springFactor =
                    wheel < springFactors.size() ? springFactors[wheel] : 1.0;
                ImGui::Text("Wheel %zu (%s): travel %.3f m, compression %.3f m, spring %.2f", wheel,
                            wheel % 2 == 0 ? "L" : "R",
                            simulation.wheelSuspensionSliderTravel(wheel),
                            simulation.wheelSuspensionCompression(wheel), springFactor);
            }
        }
        static constexpr const char* debugViews[] = {
            "Scene color", "Motion vectors", "Motion magnitude", "Motion validity", "Linear depth"};
        int selectedView = static_cast<int>(diligentDebugView_);
        if (ImGui::Combo("Temporal debug view", &selectedView, debugViews,
                         static_cast<int>(std::size(debugViews)))) {
            diligentDebugView_ = static_cast<openbus::rendering::DiligentDebugView>(selectedView);
            try {
                auto diskPreferences =
                    openbus::core::loadGraphicsPreferences(graphicsPreferencesPath_);
                diskPreferences.values.temporalDebugView =
                    std::string(openbus::app::preferenceForDiligentDebugView(diligentDebugView_));
                openbus::core::saveGraphicsPreferences(graphicsPreferencesPath_, diskPreferences);
                graphicsPreferences_.values.temporalDebugView =
                    diskPreferences.values.temporalDebugView;
                graphicsPreferencesBaseline_.temporalDebugView =
                    diskPreferences.values.temporalDebugView;
                graphicsPreferences_.lines = std::move(diskPreferences.lines);
                graphicsPreferencesError_.clear();
            } catch (const std::exception& error) {
                graphicsPreferencesError_ = error.what();
                gameLog.Error("Could not save graphics preferences: " + graphicsPreferencesError_);
            }
        }
    }
#endif

    if (playerTimetable_.state &&
        playerTimetable_.state->selection.courseIndex < passengerTimetableCourses_.size()) {
        const auto& trips =
            passengerTimetableCourses_[playerTimetable_.state->selection.courseIndex].trips;
        const std::size_t tripIndex = playerTimetable_.state->selection.courseTripIndex;
        if (tripIndex < trips.size()) {
            const double departureSeconds = trips[tripIndex].departureMinutes * 60.0;
            if (std::isfinite(departureSeconds) && departureSeconds >= 0.0 &&
                departureSeconds < 86400.0 && departureSeconds > calendar.get("time")) {
                const int departureMinute = static_cast<int>(std::floor(departureSeconds / 60.0));
                if (ImGui::Button("Skip to scheduled departure")) {
                    mapCalendarRequestPending_ =
                        MapCalendarRequest{static_cast<int>(calendar.get("year")),
                                           static_cast<int>(calendar.get("month")),
                                           static_cast<int>(calendar.get("day")),
                                           static_cast<double>(departureMinute * 60)};
                    debugCalendarInitialized_ = false;
                }
            }
        }
    }
    ImGui::End();
}

void RenderLoop::drawMirrorDebugUi() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    if (!imguiEnabled_ || !mirrorDebugView_ || renderingReflection_ || captureMode_) {
        return;
    }
    auto* renderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (renderer == nullptr) {
        return;
    }

    bool showWindow = mirrorDebugView_;
    ImGui::SetNextWindowSize(openbus::ui::windowSize(700.0F, 440.0F), ImGuiCond_FirstUseEver);
    const bool contentsVisible =
        ImGui::Begin("Mirror render targets", &showWindow, ImGuiWindowFlags_NoCollapse);
    mirrorDebugView_ = showWindow;
    if (contentsVisible) {
        ImGui::TextUnformatted("Targets refresh every frame while this view is enabled.");
        const std::size_t targetCount = renderer->reflectionTargetCount();
        if (targetCount == 0) {
            ImGui::TextUnformatted("No reflection targets are configured.");
        } else {
            const int columnCount = static_cast<int>(std::min<std::size_t>(targetCount, 2));
            if (ImGui::BeginTable("MirrorTargets", columnCount, ImGuiTableFlags_BordersInnerV)) {
                for (std::size_t index = 0; index < targetCount; ++index) {
                    ImGui::TableNextColumn();
                    ImGui::Text("Mirror %zu", index + 1);
                    std::size_t mirrorIndex = 0;
                    const VehicleCamera* reflectionCamera = nullptr;
                    for (const VehicleCamera& camera : vehicleCameras_) {
                        if (camera.kind != VehicleCameraKind::Reflexion &&
                            camera.kind != VehicleCameraKind::Reflexion2) {
                            continue;
                        }
                        if (mirrorIndex++ == index) {
                            reflectionCamera = &camera;
                            break;
                        }
                    }
                    if (reflectionCamera != nullptr) {
                        ImGui::Text("%s, %s; authored xyz %.2f, %.2f, %.2f",
                                    reflectionCamera->kind == VehicleCameraKind::Reflexion2
                                        ? "mirror2"
                                        : "mirror",
                                    reflectionCamera->followsViewer ? "follows viewer" : "static",
                                    reflectionCamera->position[0], reflectionCamera->position[1],
                                    reflectionCamera->position[2]);
                        ImGui::Text("Pan %.1f deg, tilt %.1f deg, FOV %.1f deg, offset %.2f m",
                                    reflectionCamera->pan, reflectionCamera->tilt,
                                    reflectionCamera->fieldOfView, reflectionCamera->orbitDistance);
                    }
                    const auto& target = renderer->reflectionTarget(index);
                    const float imageSize =
                        std::max(1.0F, std::min(ImGui::GetContentRegionAvail().x, 320.0F));
                    ImGui::Image(renderer->reflectionDebugTextureId(index),
                                 ImVec2(imageSize, imageSize));
                    ImGui::Text("Resolution: %u x %u", static_cast<unsigned>(target.size()),
                                static_cast<unsigned>(target.size()));
                }
                ImGui::EndTable();
            }
        }
    }
    ImGui::End();
#endif
}
