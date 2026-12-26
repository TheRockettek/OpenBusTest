#include "app/RenderLoopInternal.h"
#include "app/CustomWeatherUi.h"
#include "app/ImGuiScale.h"
#include "app/ScopedSwapInterval.h"
#include "app/SteamPresence.h"
#include "app/traffic/PlayerTimetableDiagnostics.h"
#include "config/VehicleCatalog.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "map/MapAssetValidation.h"
#include "physics/BusConfiguration.h"
#include "render/AssetRequestManager.h"

#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/DiligentFrameRenderer.h"
#include "app/DiligentGraphicsPreferences.h"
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
    if (graphicsSettingsOnly || ImGui::CollapsingHeader("Graphics")) {
        if (!graphicsPreferencesError_.empty()) {
            ImGui::TextWrapped("Graphics settings error: %s", graphicsPreferencesError_.c_str());
        }
        if (!graphicsPreferencesLoaded_) {
            ImGui::TextWrapped("Settings cannot be saved until the INI file can be loaded.");
        } else {
            auto& preferences = graphicsPreferences_.values;
            struct QualityPreset {
                const char* name;
                int reflectionSize;
                int reflectionInterval;
                double reflectionMaxFps;
                double mainCullPercent;
                double mirrorCullPercent;
                double renderScale;
                double vehicleTextureScale;
                double mapTextureScale;
                int sceneryLightLimit;
                bool directionalShadows;
                openbus::core::DirectionalShadowQuality directionalShadowQuality;
                openbus::core::WeatherEffectsQuality weatherEffectsQuality;
            };
            constexpr std::array<QualityPreset, 3> qualityPresets = {{
                {"Low", 256, 3, 30.0, 5.0, 0.5, 0.5, 0.5, 0.5, 128, false,
                 openbus::core::DirectionalShadowQuality::Low,
                 openbus::core::WeatherEffectsQuality::Low},
                {"Medium", 512, 2, 45.0, 3.0, 0.2, 0.75, 0.75, 0.75, 512, true,
                 openbus::core::DirectionalShadowQuality::Medium,
                 openbus::core::WeatherEffectsQuality::Medium},
                {"High", 1024, 1, 0.0, 2.0, 0.0, 1.0, 1.0, 1.0, 0, true,
                 openbus::core::DirectionalShadowQuality::High,
                 openbus::core::WeatherEffectsQuality::High},
            }};
            const bool sceneryLightLimitOverridden = sceneryLightLimitOverride_.has_value();
            const auto matchesPreset = [&preferences,
                                        sceneryLightLimitOverridden](const QualityPreset& preset) {
                return preferences.reflectionSize == preset.reflectionSize &&
                       preferences.reflectionInterval == preset.reflectionInterval &&
                       preferences.reflectionMaxFps == preset.reflectionMaxFps &&
                       preferences.minimumObjectSizeMainPercent == preset.mainCullPercent &&
                       preferences.minimumObjectSizeMirrorsPercent == preset.mirrorCullPercent &&
                       preferences.renderScale == preset.renderScale &&
                       preferences.vehicleTextureScale == preset.vehicleTextureScale &&
                       preferences.mapTextureScale == preset.mapTextureScale &&
                       preferences.directionalShadows == preset.directionalShadows &&
                       preferences.directionalShadowQuality == preset.directionalShadowQuality &&
                       preferences.weatherEffectsQuality == preset.weatherEffectsQuality &&
                       (sceneryLightLimitOverridden ||
                        preferences.sceneryLightLimit == preset.sceneryLightLimit);
            };
            const QualityPreset* matchedPreset = nullptr;
            for (const auto& preset : qualityPresets) {
                if (matchesPreset(preset)) {
                    matchedPreset = &preset;
                    break;
                }
            }
            const char* presetLabel = matchedPreset == nullptr ? "Custom" : matchedPreset->name;
            if (ImGui::BeginCombo("Quality preset", presetLabel)) {
                for (const auto& preset : qualityPresets) {
                    if (ImGui::Selectable(preset.name, matchedPreset == &preset)) {
                        if (!openbus::rendering::reflectionSizeOverride())
                            preferences.reflectionSize = preset.reflectionSize;
                        if (!openbus::rendering::reflectionIntervalOverride())
                            preferences.reflectionInterval = preset.reflectionInterval;
                        if (!openbus::rendering::reflectionMaxFpsOverride())
                            preferences.reflectionMaxFps = preset.reflectionMaxFps;
                        if (openbus::getEnvironment("OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT") ==
                            nullptr)
                            preferences.minimumObjectSizeMainPercent = preset.mainCullPercent;
                        if (openbus::getEnvironment("OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT") ==
                            nullptr)
                            preferences.minimumObjectSizeMirrorsPercent = preset.mirrorCullPercent;
                        preferences.renderScale = preset.renderScale;
                        if (openbus::getEnvironment("OPENBUS_TEXTURE_SCALE") == nullptr)
                            preferences.vehicleTextureScale = preset.vehicleTextureScale;
                        preferences.mapTextureScale = preset.mapTextureScale;
                        if (!sceneryLightLimitOverridden)
                            preferences.sceneryLightLimit = preset.sceneryLightLimit;
                        preferences.directionalShadows = preset.directionalShadows;
                        preferences.directionalShadowQuality = preset.directionalShadowQuality;
                        preferences.weatherEffectsQuality = preset.weatherEffectsQuality;
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::TextWrapped("Presets adjust implemented world render scale, map/vehicle "
                               "texture quality, reflection, visibility, scenery-light limits, "
                               "directional shadow enablement, shadow quality and weather effects. "
                               "Edit individual "
                               "values for a custom configuration.");
            const auto beginOverride = [](const char* name) {
                const bool overridden = openbus::getEnvironment(name) != nullptr;
                ImGui::BeginDisabled(overridden);
                return overridden;
            };
            const auto beginValidatedOverride = [](bool overridden) {
                ImGui::BeginDisabled(overridden);
                return overridden;
            };
            const auto endOverride = [](bool overridden, const char* name) {
                ImGui::EndDisabled();
                if (overridden) {
                    ImGui::SameLine();
                    ImGui::TextDisabled("Overridden by %s", name);
                }
            };

            ImGui::TextUnformatted("Display");
            const char* modeLabel = preferences.windowMode == "borderless" ? "Borderless fullscreen"
                                    : preferences.windowMode == "exclusive" ? "Exclusive fullscreen"
                                                                            : "Windowed";
            if (ImGui::BeginCombo("Window mode", modeLabel)) {
                constexpr std::array<std::pair<const char*, const char*>, 3> modes = {{
                    {"Windowed", "windowed"},
                    {"Borderless fullscreen", "borderless"},
                    {"Exclusive fullscreen", "exclusive"},
                }};
                for (const auto& [label, value] : modes) {
                    if (ImGui::Selectable(label, preferences.windowMode == value)) {
                        preferences.windowMode = value;
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Preview");
            int monitorCount = 0;
            GLFWmonitor** monitors = glfwGetMonitors(&monitorCount);
            if (monitorCount > 0) {
                const int maximumMonitorIndex = std::min(monitorCount - 1, 16);
                preferences.monitor = std::clamp(preferences.monitor, 0, maximumMonitorIndex);
                ImGui::SliderInt("Monitor", &preferences.monitor, 0, maximumMonitorIndex);
            } else {
                ImGui::TextDisabled("No display monitor detected");
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Preview");
            if (preferences.windowMode == "windowed") {
                ImGui::InputInt("Window width", &preferences.width, 16, 64);
                preferences.width = std::clamp(preferences.width, 640, 16384);
                ImGui::SameLine();
                ImGui::TextDisabled("Preview");
                ImGui::InputInt("Window height", &preferences.height, 16, 64);
                preferences.height = std::clamp(preferences.height, 640, 16384);
                ImGui::SameLine();
                ImGui::TextDisabled("Preview");
                ImGui::TextDisabled("Refresh rate selection applies to exclusive fullscreen.");
            } else if (preferences.windowMode == "exclusive" && monitorCount > 0 &&
                       monitors != nullptr) {
                const int monitorIndex = std::clamp(preferences.monitor, 0, monitorCount - 1);
                int modeCount = 0;
                const GLFWvidmode* availableModes =
                    glfwGetVideoModes(monitors[monitorIndex], &modeCount);
                const bool currentModeAvailable =
                    availableModes != nullptr &&
                    std::any_of(availableModes, availableModes + modeCount,
                                [&preferences](const GLFWvidmode& mode) {
                                    return mode.width == preferences.width &&
                                           mode.height == preferences.height &&
                                           mode.refreshRate == preferences.refreshRate;
                                });
                bool hasSupportedMode = false;
                for (int index = 0; availableModes != nullptr && index < modeCount; ++index) {
                    const auto& mode = availableModes[index];
                    if (mode.width >= 640 && mode.width <= 16384 && mode.height >= 640 &&
                        mode.height <= 16384 && mode.refreshRate >= 24 &&
                        mode.refreshRate <= 1000) {
                        hasSupportedMode = true;
                        break;
                    }
                }
                const std::string selectedModeLabel =
                    currentModeAvailable ? std::to_string(preferences.width) + " x " +
                                               std::to_string(preferences.height) + " @ " +
                                               std::to_string(preferences.refreshRate) + " Hz"
                                         : "Choose a supported mode";
                if (ImGui::BeginCombo("Fullscreen resolution / refresh",
                                      selectedModeLabel.c_str())) {
                    std::vector<GLFWvidmode> uniqueModes;
                    for (int index = 0; availableModes != nullptr && index < modeCount; ++index) {
                        const auto& mode = availableModes[index];
                        if (mode.width < 640 || mode.width > 16384 || mode.height < 640 ||
                            mode.height > 16384 || mode.refreshRate < 24 ||
                            mode.refreshRate > 1000) {
                            continue;
                        }
                        const bool alreadyListed =
                            std::any_of(uniqueModes.begin(), uniqueModes.end(),
                                        [&mode](const GLFWvidmode& listed) {
                                            return listed.width == mode.width &&
                                                   listed.height == mode.height &&
                                                   listed.refreshRate == mode.refreshRate;
                                        });
                        if (alreadyListed)
                            continue;
                        uniqueModes.push_back(mode);
                        const std::string label = std::to_string(mode.width) + " x " +
                                                  std::to_string(mode.height) + " @ " +
                                                  std::to_string(mode.refreshRate) + " Hz";
                        const bool selected = mode.width == preferences.width &&
                                              mode.height == preferences.height &&
                                              mode.refreshRate == preferences.refreshRate;
                        if (ImGui::Selectable(label.c_str(), selected)) {
                            preferences.width = mode.width;
                            preferences.height = mode.height;
                            preferences.refreshRate = mode.refreshRate;
                        }
                    }
                    ImGui::EndCombo();
                }
                ImGui::SameLine();
                ImGui::TextDisabled("Preview");
                if (modeCount == 0 || availableModes == nullptr) {
                    ImGui::TextDisabled("No exclusive display modes are available.");
                } else if (!hasSupportedMode) {
                    ImGui::TextDisabled("No supported exclusive display modes are available.");
                }
            } else if (preferences.windowMode == "borderless") {
                ImGui::TextWrapped("Borderless fullscreen uses the selected monitor's desktop "
                                   "resolution.");
            } else {
                ImGui::TextDisabled("No display monitor is available for fullscreen modes.");
            }
            {
                const bool uiScaleOverridden =
                    openbus::getEnvironment("OPENBUS_UI_SCALE") != nullptr;
                double appliedUiScale = openbus::ui::scale();
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
                if (const auto* diligentRenderer =
                        dynamic_cast<const openbus::rendering::DiligentFrameRenderer*>(
                            framePresenter_.get())) {
                    appliedUiScale = diligentRenderer->uiScale();
                }
#endif
                const auto percentLabel = [](double scale) {
                    return std::to_string(static_cast<int>(std::lround(scale * 100.0))) + "%";
                };
                const std::string automaticLabel =
                    preferences.uiScale.has_value() || uiScaleOverridden
                        ? std::string("Automatic")
                        : "Automatic (" + percentLabel(appliedUiScale) + ")";
                const std::string currentLabel = preferences.uiScale.has_value()
                                                     ? percentLabel(*preferences.uiScale)
                                                     : automaticLabel;
                const bool overridden = beginValidatedOverride(uiScaleOverridden);
                if (ImGui::BeginCombo("Interface scale", currentLabel.c_str())) {
                    if (ImGui::Selectable(automaticLabel.c_str(),
                                          !preferences.uiScale.has_value())) {
                        preferences.uiScale.reset();
                    }
                    constexpr std::array<double, 10> uiScales = {0.75, 1.0,  1.25, 1.5,  1.75,
                                                                 2.0,  2.25, 2.5,  2.75, 3.0};
                    for (const double scale : uiScales) {
                        const bool selected = preferences.uiScale.has_value() &&
                                              std::abs(*preferences.uiScale - scale) < 1.0e-6;
                        if (ImGui::Selectable(percentLabel(scale).c_str(), selected)) {
                            preferences.uiScale = scale;
                        }
                    }
                    ImGui::EndCombo();
                }
                endOverride(overridden, "OPENBUS_UI_SCALE");
                if (!overridden) {
                    ImGui::SameLine();
                    ImGui::TextDisabled("Live on save");
                }
                ImGui::TextWrapped("Automatic follows the desktop scaling factor, or grows the "
                                   "menus with the window height on high-resolution displays.");
            }
            const bool displayPreferencesChanged =
                preferences.windowMode != activeGraphicsPreferences_.windowMode ||
                preferences.width != activeGraphicsPreferences_.width ||
                preferences.height != activeGraphicsPreferences_.height ||
                preferences.refreshRate != activeGraphicsPreferences_.refreshRate ||
                preferences.monitor != activeGraphicsPreferences_.monitor;
            if (displayPreferencesChanged && !displayPreviewPending_) {
                if (ImGui::Button("Preview display mode (15-second confirm)")) {
                    previewDisplaySettings();
                }
                ImGui::TextWrapped("If you do not preview the saved display changes, they will "
                                   "apply the next time OpenBus starts.");
            } else if (displayPreviewPending_) {
                ImGui::TextUnformatted("Display mode preview is active; confirm it in the "
                                       "countdown dialog.");
            }
            if (!displayPreviewError_.empty()) {
                ImGui::TextWrapped("Display preview: %s", displayPreviewError_.c_str());
            }
            bool overridden = beginOverride("OPENBUS_VSYNC");
            bool displayedVsync = overridden ? vsyncEnabled_ : preferences.vsync;
            if (ImGui::Checkbox("VSync", &displayedVsync) && !overridden) {
                preferences.vsync = displayedVsync;
            }
            endOverride(overridden, "OPENBUS_VSYNC");
            if (overridden) {
                ImGui::SameLine();
                ImGui::TextDisabled("Effective: %s", vsyncEnabled_ ? "On" : "Off");
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Live");
            overridden = beginOverride("OPENBUS_FPS_CAP");
            ImGui::InputDouble("FPS cap (0 = unlimited)", &preferences.fpsCap, 1.0, 10.0, "%.2f");
            endOverride(overridden, "OPENBUS_FPS_CAP");
            ImGui::SameLine();
            ImGui::TextDisabled("Live");

            ImGui::Separator();
            ImGui::TextUnformatted("Anti-aliasing");
            const char* antiAliasingLabel = preferences.antiAliasingMode == "fxaa"   ? "FXAA"
                                            : preferences.antiAliasingMode == "msaa" ? "MSAA 4x"
                                            : preferences.antiAliasingMode == "smaa" ? "SMAA"
                                                                                     : "Off";
            if (ImGui::BeginCombo("Anti-aliasing mode", antiAliasingLabel)) {
                if (ImGui::Selectable("Off", preferences.antiAliasingMode == "off")) {
                    preferences.antiAliasingMode = "off";
                }
                if (ImGui::Selectable("FXAA", preferences.antiAliasingMode == "fxaa")) {
                    preferences.antiAliasingMode = "fxaa";
                }
                if (ImGui::Selectable("MSAA 4x", preferences.antiAliasingMode == "msaa")) {
                    preferences.antiAliasingMode = "msaa";
                }
                if (ImGui::Selectable("SMAA", preferences.antiAliasingMode == "smaa")) {
                    preferences.antiAliasingMode = "smaa";
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Filter and MSAA sample count apply live on save");
            ImGui::TextWrapped("MSAA resolves color by coverage while motion, validity, and depth "
                               "come from the nearest covered sample. Diligent selects its sample "
                               "count when applied; unsupported requests fall back to FXAA. "
                               "Changing the sample count rebuilds scene targets and pipelines. "
                               "FXAA is the lighter choice for slower scenes.");

            ImGui::Separator();
            ImGui::TextUnformatted("World render scale");
            float renderScalePercent = static_cast<float>(preferences.renderScale * 100.0);
            if (ImGui::SliderFloat("Render resolution", &renderScalePercent, 50.0F, 200.0F,
                                   "%.0f%%")) {
                preferences.renderScale = static_cast<double>(renderScalePercent) / 100.0;
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped(
                "The 3D world renders at this scale and is resolved to the "
                "native-resolution interface. Below 100%% it is upscaled; above "
                "100%% it is downsampled. Higher values increase GPU and memory use.");

#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
            ImGui::Separator();
            ImGui::TextUnformatted("Temporal upscaling");
            {
                using openbus::rendering::TemporalUpscalerProvider;
                using openbus::rendering::TemporalUpscalerQuality;
                const auto selectedProvider = openbus::rendering::parseTemporalUpscalerProvider(
                    preferences.upscalingProvider);
                if (ImGui::BeginCombo("Upscaler",
                                      std::string(openbus::rendering::temporalUpscalerProviderLabel(
                                                      selectedProvider))
                                          .c_str())) {
                    for (const auto provider :
                         {TemporalUpscalerProvider::Off, TemporalUpscalerProvider::Fsr,
                          TemporalUpscalerProvider::Dlss}) {
                        const std::string label(
                            openbus::rendering::temporalUpscalerProviderLabel(provider));
                        if (ImGui::Selectable(label.c_str(), provider == selectedProvider)) {
                            preferences.upscalingProvider =
                                openbus::rendering::temporalUpscalerProviderName(provider);
                        }
                    }
                    ImGui::EndCombo();
                }
                ImGui::SameLine();
                ImGui::TextDisabled("Live on save");
                const auto selectedQuality =
                    openbus::rendering::parseTemporalUpscalerQuality(preferences.upscalingQuality);
                if (ImGui::BeginCombo("Upscaler quality",
                                      std::string(openbus::rendering::temporalUpscalerQualityLabel(
                                                      selectedQuality))
                                          .c_str())) {
                    for (const auto quality :
                         {TemporalUpscalerQuality::NativeAa, TemporalUpscalerQuality::Quality,
                          TemporalUpscalerQuality::Balanced, TemporalUpscalerQuality::Performance,
                          TemporalUpscalerQuality::UltraPerformance}) {
                        const std::string label =
                            std::string(openbus::rendering::temporalUpscalerQualityLabel(quality)) +
                            " (" +
                            std::to_string(static_cast<int>(std::lround(
                                openbus::rendering::temporalUpscalerRenderScale(quality) *
                                100.0))) +
                            "%)";
                        if (ImGui::Selectable(label.c_str(), quality == selectedQuality)) {
                            preferences.upscalingQuality =
                                openbus::rendering::temporalUpscalerQualityName(quality);
                        }
                    }
                    ImGui::EndCombo();
                }
                ImGui::Checkbox("Frame generation", &preferences.frameGeneration);
                if (auto* diligentRenderer =
                        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(
                            framePresenter_.get())) {
                    const auto status = diligentRenderer->temporalUpscalerStatus();
                    const std::string effective(
                        openbus::rendering::temporalUpscalerProviderLabel(status.effective));
                    if (status.effective == TemporalUpscalerProvider::Off) {
                        ImGui::Text("Effective: %s", effective.c_str());
                    } else {
                        ImGui::Text("Effective: %s, %ux%u -> %ux%u", effective.c_str(),
                                    status.renderWidth, status.renderHeight, status.outputWidth,
                                    status.outputHeight);
                    }
                    if (!status.fallbackReason.empty()) {
                        ImGui::TextWrapped("Fallback: %s", status.fallbackReason.c_str());
                    }
                    if (status.frameGenerationRequested) {
                        ImGui::TextWrapped("Frame generation: %s%s%s",
                                           status.frameGenerationActive ? "On" : "Off",
                                           status.frameGenerationReason.empty() ? "" : " - ",
                                           status.frameGenerationReason.c_str());
                    }
                }
                ImGui::TextWrapped(
                    "FidelityFX Super Resolution 2 runs on any Vulkan GPU; NVIDIA DLSS needs an "
                    "RTX GPU. If the selected upscaler is unavailable the other one is used. "
                    "While an upscaler is active it sets the world render scale from the quality "
                    "preset and replaces MSAA, FXAA, and SMAA.");
            }
#endif

            ImGui::Separator();
            ImGui::TextUnformatted("Main-view projection");
            ImGui::Checkbox("Panini projection", &preferences.paniniProjection);
            float paniniStrength = static_cast<float>(preferences.paniniStrength);
            if (ImGui::SliderFloat("Panini strength", &paniniStrength, 0.0F, 1.0F, "%.2f")) {
                preferences.paniniStrength = static_cast<double>(paniniStrength);
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped(
                "Applies to the main player view, including exterior and free camera, but not "
                "mirrors or reflections. Strength 0 is rectilinear; 1 is standard Panini. The "
                "image fills the screen with some field of view cropped. To reduce center blur, "
                "Panini can increase world resolution up to 200%%, using more GPU time and memory. "
                "Temporal debug views remain rectilinear.");

            ImGui::Separator();
            ImGui::TextUnformatted("Reflections");
            overridden = beginValidatedOverride(
                openbus::rendering::adaptiveReflectionQualityOverride().has_value());
            ImGui::Checkbox("Adaptive reflection quality", &preferences.adaptiveReflectionQuality);
            endOverride(overridden, "OPENBUS_REFLECTION_ADAPTIVE");
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            if (reflectionQualityDecision_) {
                ImGui::Text("Effective: %d pixels, every %llu frame(s)%s",
                            reflectionQualityDecision_->size,
                            static_cast<unsigned long long>(reflectionQualityDecision_->interval),
                            reflectionQualityDecision_->stagger ? ", staggered" : "");
            }
            overridden =
                beginValidatedOverride(openbus::rendering::reflectionSizeOverride().has_value());
            const char* sizeLabel = preferences.reflectionSize == 256   ? "256"
                                    : preferences.reflectionSize == 512 ? "512"
                                                                        : "1024";
            if (ImGui::BeginCombo("Maximum reflection resolution", sizeLabel)) {
                for (const int size : {256, 512, 1024}) {
                    const std::string label = std::to_string(size);
                    if (ImGui::Selectable(label.c_str(), preferences.reflectionSize == size)) {
                        preferences.reflectionSize = size;
                    }
                }
                ImGui::EndCombo();
            }
            endOverride(overridden, "OPENBUS_REFLECTION_SIZE");
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            overridden = beginValidatedOverride(
                openbus::rendering::reflectionIntervalOverride().has_value());
            ImGui::InputInt("Reflection update interval", &preferences.reflectionInterval);
            endOverride(overridden, "OPENBUS_REFLECTION_INTERVAL");
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            overridden =
                beginValidatedOverride(openbus::rendering::reflectionMaxFpsOverride().has_value());
            ImGui::InputDouble("Reflection FPS cap (0 = unlimited)", &preferences.reflectionMaxFps,
                               1.0, 10.0, "%.2f");
            endOverride(overridden, "OPENBUS_REFLECTION_MAX_FPS");
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");

            ImGui::Separator();
            ImGui::TextUnformatted("Visibility");
            overridden = beginOverride("OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT");
            ImGui::InputDouble("Main minimum object size (%)",
                               &preferences.minimumObjectSizeMainPercent, 0.1, 1.0, "%.2f");
            endOverride(overridden, "OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT");
            ImGui::SameLine();
            ImGui::TextDisabled("Live");
            overridden = beginOverride("OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT");
            ImGui::InputDouble("Mirror minimum object size (%)",
                               &preferences.minimumObjectSizeMirrorsPercent, 0.1, 1.0, "%.2f");
            endOverride(overridden, "OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT");
            ImGui::SameLine();
            ImGui::TextDisabled("Live");
            ImGui::TextWrapped(
                "Nonzero values fade small/distant scenery; set 0 to disable this culling.");

            ImGui::Separator();
            ImGui::TextUnformatted("Advanced rendering");
            overridden = beginOverride("OPENBUS_FRUSTUM_CULLING");
            ImGui::Checkbox("Vehicle part frustum culling", &preferences.vehicleFrustumCulling);
            endOverride(overridden, "OPENBUS_FRUSTUM_CULLING");
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped("Disable only for troubleshooting missing vehicle parts; "
                               "rendering parts outside the view can increase CPU and GPU work.");

            ImGui::Separator();
            ImGui::TextUnformatted("Lighting performance");
            ImGui::Checkbox("Directional sun shadows", &preferences.directionalShadows);
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            constexpr std::array<const char*, 3> directionalShadowQualityLabels = {"Low", "Medium",
                                                                                   "High"};
            const auto shadowQualityIndex =
                static_cast<std::size_t>(preferences.directionalShadowQuality);
            const char* shadowQualityLabel =
                shadowQualityIndex < directionalShadowQualityLabels.size()
                    ? directionalShadowQualityLabels[shadowQualityIndex]
                    : "Invalid";
            if (ImGui::BeginCombo("Directional shadow quality", shadowQualityLabel)) {
                for (std::size_t index = 0; index < directionalShadowQualityLabels.size();
                     ++index) {
                    if (ImGui::Selectable(directionalShadowQualityLabels[index],
                                          shadowQualityIndex == index)) {
                        preferences.directionalShadowQuality =
                            static_cast<openbus::core::DirectionalShadowQuality>(index);
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped(
                "Cascaded shadows from the current sun direction affect map "
                "geometry and scenery while the sun is above the horizon. Higher "
                "quality uses sharper maps, a longer range, and smoother filtering.");
            const auto weatherQualityIndex =
                static_cast<std::size_t>(preferences.weatherEffectsQuality);
            const char* weatherQualityLabel =
                weatherQualityIndex < directionalShadowQualityLabels.size()
                    ? directionalShadowQualityLabels[weatherQualityIndex]
                    : "Invalid";
            if (ImGui::BeginCombo("Weather effects quality", weatherQualityLabel)) {
                for (std::size_t index = 0; index < directionalShadowQualityLabels.size();
                     ++index) {
                    if (ImGui::Selectable(directionalShadowQualityLabels[index],
                                          weatherQualityIndex == index)) {
                        preferences.weatherEffectsQuality =
                            static_cast<openbus::core::WeatherEffectsQuality>(index);
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped(
                "Low draws flat cloud layers and simple rain lines. Medium and High ray-march "
                "sunlit cloud layers, add sun-scattered fog and motion-stretched precipitation; "
                "High uses more samples.");
            overridden = beginValidatedOverride(sceneryLightLimitOverridden);
            constexpr std::array<const char*, 8> sceneryLightLimitOptions = {
                "Unlimited", "64", "128", "256", "512", "1024", "2048", "4096"};
            constexpr std::array<int, 8> sceneryLightLimits = {0,   64,   128,  256,
                                                               512, 1024, 2048, 4096};
            const int effectiveSceneryLightLimit =
                sceneryLightLimitOverride_.value_or(preferences.sceneryLightLimit);
            std::string sceneryLightLimitLabel =
                sceneryLightLimitOverride_ == 0   ? "Disabled (environment)"
                : effectiveSceneryLightLimit == 0 ? "Unlimited"
                                                  : std::to_string(effectiveSceneryLightLimit);
            if (ImGui::BeginCombo("Scenery lights per view", sceneryLightLimitLabel.c_str())) {
                for (std::size_t index = 0; index < sceneryLightLimits.size(); ++index) {
                    if (ImGui::Selectable(sceneryLightLimitOptions[index],
                                          effectiveSceneryLightLimit == sceneryLightLimits[index] &&
                                              sceneryLightLimitOverride_ != 0)) {
                        preferences.sceneryLightLimit = sceneryLightLimits[index];
                    }
                }
                ImGui::EndCombo();
            }
            endOverride(overridden, "OPENBUS_MAP_LIGHT_LIMIT");
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped("Limits map lights evaluated in each view, prioritizing the "
                               "nearest sources. Lower limits can remove distant lights but "
                               "substantially reduce GPU work in dense night scenes. INI value 0 "
                               "is unlimited; OPENBUS_MAP_LIGHT_LIMIT=0 disables all scenery "
                               "lights. The selection is limited to lights affecting the "
                               "currently active map tiles.");

            ImGui::Separator();
            ImGui::TextUnformatted("Texture filtering and quality");
            overridden = beginOverride("OPENBUS_TEXTURE_SCALE");
            float vehicleTextureScalePercent =
                static_cast<float>(preferences.vehicleTextureScale * 100.0);
            if (ImGui::SliderFloat("Vehicle texture resolution", &vehicleTextureScalePercent, 25.0F,
                                   100.0F, "%.0f%%")) {
                preferences.vehicleTextureScale =
                    static_cast<double>(vehicleTextureScalePercent) / 100.0;
            }
            endOverride(overridden, "OPENBUS_TEXTURE_SCALE");
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped("Scales decoded textures and selects an authored mip for "
                               "precompressed textures when available. Map textures and "
                               "precompressed textures without mip chains are unchanged.");
            float mapTextureScalePercent = static_cast<float>(preferences.mapTextureScale * 100.0);
            if (ImGui::SliderFloat("Map texture resolution", &mapTextureScalePercent, 25.0F, 100.0F,
                                   "%.0f%%")) {
                preferences.mapTextureScale = static_cast<double>(mapTextureScalePercent) / 100.0;
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped("Scales decoded map textures at upload. GPU texture storage falls "
                               "with pixel count, but decoded source images remain cached in CPU "
                               "memory.");
            ImGui::SliderInt("Map chunk radius", &preferences.mapChunkRadius, 0, 5);
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped(
                "Loads map tiles within this many tile rows and columns around the player. "
                "Radius 2 means up to a 5x5 tile window; increasing it uses more memory.");
            const std::string complexityLabel =
                preferences.sceneryComplexityLimit.has_value()
                    ? std::to_string(*preferences.sceneryComplexityLimit)
                    : "All";
            if (ImGui::BeginCombo("Scenery complexity", complexityLabel.c_str())) {
                if (ImGui::Selectable("All", !preferences.sceneryComplexityLimit.has_value())) {
                    preferences.sceneryComplexityLimit.reset();
                }
                for (int level = 0; level <= 10; ++level) {
                    const std::string label = std::to_string(level);
                    if (ImGui::Selectable(label.c_str(), preferences.sceneryComplexityLimit ==
                                                             std::optional<int>(level))) {
                        preferences.sceneryComplexityLimit = level;
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Restart OpenBus");
            ImGui::TextWrapped(
                "Hides scenery whose [complexity] value is above this level. Traffic paths and "
                "other map simulation data remain available. All shows every authored level.");
            ImGui::Checkbox("Generate mipmaps for decoded textures",
                            &preferences.generateTextureMipmaps);
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            ImGui::TextWrapped("Adds smoother minification for decoded vehicle and map textures "
                               "at roughly one-third more texture storage. Active anisotropic "
                               "filtering enables mipmaps automatically.");
            const std::string anisotropyLabel =
                preferences.anisotropicFiltering == 1
                    ? "Off"
                    : std::to_string(preferences.anisotropicFiltering) + "x";
            ImGui::BeginDisabled(!textureAnisotropySupported_);
            if (ImGui::BeginCombo("Anisotropic filtering", anisotropyLabel.c_str())) {
                for (const int factor : {1, 2, 4, 8, 16}) {
                    const std::string label = factor == 1 ? "Off" : std::to_string(factor) + "x";
                    if (ImGui::Selectable(label.c_str(),
                                          preferences.anisotropicFiltering == factor)) {
                        preferences.anisotropicFiltering = factor;
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
            ImGui::TextDisabled("Live on save");
            if (!textureAnisotropySupported_) {
                ImGui::TextWrapped(
                    "Anisotropic filtering is not supported by this Diligent device; the "
                    "requested setting will be ignored.");
            } else {
                ImGui::Text("Device maximum: %.0fx; active: %.0fx", maximumTextureAnisotropy_,
                            appliedTextureAnisotropy_);
                if (preferences.anisotropicFiltering > maximumTextureAnisotropy_) {
                    ImGui::TextWrapped("The requested level exceeds this device's limit and will "
                                       "be clamped.");
                }
            }

            ImGui::BeginDisabled(displayPreferencesChanged || displayPreviewPending_);
            if (ImGui::Button("Save graphics settings")) {
                try {
                    auto diskPreferences =
                        openbus::core::loadGraphicsPreferences(graphicsPreferencesPath_);
                    auto edited = preferences;
                    if (openbus::getEnvironment("OPENBUS_VSYNC") != nullptr)
                        edited.vsync = graphicsPreferencesBaseline_.vsync;
                    if (openbus::getEnvironment("OPENBUS_FPS_CAP") != nullptr)
                        edited.fpsCap = graphicsPreferencesBaseline_.fpsCap;
                    if (openbus::rendering::reflectionSizeOverride())
                        edited.reflectionSize = graphicsPreferencesBaseline_.reflectionSize;
                    if (openbus::rendering::reflectionIntervalOverride())
                        edited.reflectionInterval = graphicsPreferencesBaseline_.reflectionInterval;
                    if (openbus::rendering::reflectionMaxFpsOverride())
                        edited.reflectionMaxFps = graphicsPreferencesBaseline_.reflectionMaxFps;
                    if (openbus::rendering::adaptiveReflectionQualityOverride())
                        edited.adaptiveReflectionQuality =
                            graphicsPreferencesBaseline_.adaptiveReflectionQuality;
                    if (openbus::getEnvironment("OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT") !=
                        nullptr)
                        edited.minimumObjectSizeMainPercent =
                            graphicsPreferencesBaseline_.minimumObjectSizeMainPercent;
                    if (openbus::getEnvironment("OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT") !=
                        nullptr)
                        edited.minimumObjectSizeMirrorsPercent =
                            graphicsPreferencesBaseline_.minimumObjectSizeMirrorsPercent;
                    if (openbus::getEnvironment("OPENBUS_TEXTURE_SCALE") != nullptr)
                        edited.vehicleTextureScale =
                            graphicsPreferencesBaseline_.vehicleTextureScale;
                    if (openbus::getEnvironment("OPENBUS_FRUSTUM_CULLING") != nullptr)
                        edited.vehicleFrustumCulling =
                            graphicsPreferencesBaseline_.vehicleFrustumCulling;
                    if (sceneryLightLimitOverridden)
                        edited.sceneryLightLimit = graphicsPreferencesBaseline_.sceneryLightLimit;
                    if (openbus::getEnvironment("OPENBUS_UI_SCALE") != nullptr)
                        edited.uiScale = graphicsPreferencesBaseline_.uiScale;
                    diskPreferences.values = openbus::core::mergeGraphicsPreferences(
                        graphicsPreferencesBaseline_, edited, diskPreferences.values);
                    openbus::core::saveGraphicsPreferences(graphicsPreferencesPath_,
                                                           diskPreferences);
                    graphicsPreferences_.values = diskPreferences.values;
                    graphicsPreferencesBaseline_ = diskPreferences.values;
                    graphicsPreferences_.lines = std::move(diskPreferences.lines);
                    pendingGraphicsPreferencesApply_ = true;
                    if (openbus::getEnvironment("OPENBUS_VSYNC") == nullptr) {
                        vsyncEnabled_ = preferences.vsync;
                        framePresenter_->setVerticalSync(vsyncEnabled_);
                    }
                    if (openbus::getEnvironment("OPENBUS_FPS_CAP") == nullptr) {
                        frameTiming_.setFrameRateCap(preferences.fpsCap);
                    }
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
                    if (auto* diligentRenderer =
                            dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(
                                framePresenter_.get())) {
                        const auto options = openbus::app::makeDiligentGraphicsOptions(preferences);
                        diligentRenderer->setDefaultColorFilter(options.colorFilter,
                                                                options.multisampling.samples > 1);
                    }
#endif
                    if (openbus::getEnvironment("OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT") ==
                        nullptr) {
                        mainViewMinimumObjectViewportFraction_ =
                            preferences.minimumObjectSizeMainPercent / 100.0;
                    }
                    if (openbus::getEnvironment("OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT") ==
                        nullptr) {
                        reflectionMinimumObjectViewportFraction_ =
                            preferences.minimumObjectSizeMirrorsPercent / 100.0;
                    }
                    graphicsPreferencesError_.clear();
                } catch (const std::exception& error) {
                    graphicsPreferencesError_ = error.what();
                    gameLog.Error("Could not save graphics preferences: " +
                                  graphicsPreferencesError_);
                }
            }
            ImGui::EndDisabled();
            if (displayPreferencesChanged || displayPreviewPending_) {
                ImGui::TextDisabled("Preview and confirm or revert display changes before saving.");
            }
            ImGui::TextWrapped("Saved beside the OpenBus executable. Display changes use a "
                               "15-second confirmation. Other graphics settings apply when "
                               "saved; texture resources are refreshed without restarting "
                               "OpenBus.");
        }
    }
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

    ImGui::Separator();
    if (ImGui::CollapsingHeader("Weather")) {
        if (!weatherPresetsLoaded_) {
            try {
                weatherPresets_ =
                    openbus::config::discoverWeatherPresets(weatherPresetRoot_ / "Weather");
                weatherPresetError_.clear();
                selectedWeatherPreset_ = 0;
            } catch (const std::exception& error) {
                weatherPresets_.clear();
                weatherPresetError_ =
                    "Could not load weather presets: " + std::string(error.what());
                gameLog.Error(weatherPresetError_);
            }
            weatherPresetsLoaded_ = true;
        }
        if (!weatherPresetError_.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.4F, 0.4F, 1.0F));
            ImGui::TextWrapped("%s", weatherPresetError_.c_str());
            ImGui::PopStyleColor();
        }
        ImGui::TextDisabled(
            "Numeric weather values blend over 30 seconds; precipitation and cloud types switch "
            "at the end.");
        if (ImGui::Button("Reload presets"))
            weatherPresetsLoaded_ = false;
        if (!weatherPresets_.empty()) {
            selectedWeatherPreset_ = std::min(selectedWeatherPreset_, weatherPresets_.size() - 1);
        }
        const char* selectedPreset = weatherPresets_.empty()
                                         ? "No presets available"
                                         : weatherPresets_[selectedWeatherPreset_].name.c_str();
        if (ImGui::BeginCombo("Preset to apply", selectedPreset)) {
            for (std::size_t i = 0; i < weatherPresets_.size(); ++i) {
                ImGui::PushID(static_cast<int>(i));
                if (ImGui::Selectable(weatherPresets_[i].name.c_str(),
                                      i == selectedWeatherPreset_)) {
                    selectedWeatherPreset_ = i;
                }
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        ImGui::BeginDisabled(weatherPresets_.empty());
        if (ImGui::Button("Apply preset")) {
            try {
                const auto loaded = openbus::config::loadWeatherPreset(
                    weatherPresets_[selectedWeatherPreset_].path);
                TransitionWeather(loaded.weather);
                simulationState_.sharedVariables().seedRoadWeatherFromPreset();
                weatherSelection_.discardPending();
                weatherUiMessage_ =
                    "Applied preset: " + weatherPresets_[selectedWeatherPreset_].name + ".";
                if (!loaded.warnings.empty()) {
                    weatherUiMessage_ += " Some fields are approximate or unsupported; see log.";
                    for (const auto& warning : loaded.warnings)
                        gameLog.Warning(warning);
                }
                weatherUiError_ = false;
                gameLog.Log(weatherUiMessage_);
            } catch (const std::exception& error) {
                weatherUiMessage_ = "Could not apply weather preset: " + std::string(error.what());
                weatherUiError_ = true;
                gameLog.Error(weatherUiMessage_);
            }
        }
        ImGui::EndDisabled();
        ImGui::SeparatorText("Custom weather");
        if (ImGui::Button("Configure custom weather")) {
            try {
                customWeatherDraft_ = simulationState_.sharedVariables().weather();
                customWeatherError_.clear();
                ImGui::OpenPopup("Custom weather");
            } catch (const std::exception& error) {
                weatherUiMessage_ = "Could not read current weather: " + std::string(error.what());
                weatherUiError_ = true;
                gameLog.Error(weatherUiMessage_);
            }
        }
        ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x * 0.5F,
                                       viewport->WorkPos.y + viewport->WorkSize.y * 0.5F),
                                ImGuiCond_Appearing, ImVec2(0.5F, 0.5F));
        ImGui::SetNextWindowSize(
            ImVec2(std::min(openbus::ui::px(650.0F), viewport->WorkSize.x * 0.9F),
                   std::min(openbus::ui::px(700.0F), viewport->WorkSize.y * 0.9F)),
            ImGuiCond_Appearing);
        if (ImGui::BeginPopupModal("Custom weather", nullptr,
                                   ImGuiWindowFlags_NoCollapse |
                                       ImGuiWindowFlags_NoSavedSettings)) {
            const auto action =
                openbus::drawCustomWeatherEditor(customWeatherDraft_, customWeatherError_);
            if (action == openbus::CustomWeatherAction::Apply) {
                try {
                    TransitionWeather(openbus::customWeatherFromDraft(customWeatherDraft_));
                    weatherSelection_.discardPending();
                    weatherUiMessage_ = "Applied custom weather.";
                    weatherUiError_ = false;
                    gameLog.Log(weatherUiMessage_);
                    ImGui::CloseCurrentPopup();
                } catch (const std::exception& error) {
                    customWeatherError_ =
                        "Could not apply custom weather: " + std::string(error.what());
                    gameLog.Error(customWeatherError_);
                }
            }
            if (action == openbus::CustomWeatherAction::Cancel)
                ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
        if (ImGui::Button("Manage accumulated surface conditions"))
            ImGui::OpenPopup("Surface conditions");
        ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x * 0.5F,
                                       viewport->WorkPos.y + viewport->WorkSize.y * 0.5F),
                                ImGuiCond_Appearing, ImVec2(0.5F, 0.5F));
        ImGui::SetNextWindowSize(
            ImVec2(std::min(openbus::ui::px(550.0F), viewport->WorkSize.x * 0.9F),
                   std::min(openbus::ui::px(350.0F), viewport->WorkSize.y * 0.9F)),
            ImGuiCond_Appearing);
        if (ImGui::BeginPopupModal("Surface conditions", nullptr,
                                   ImGuiWindowFlags_NoCollapse |
                                       ImGuiWindowFlags_NoSavedSettings)) {
            auto& system = simulationState_.sharedVariables();
            if (const auto action = openbus::drawSurfaceWeatherControls(system.roadWeather()))
                system.applySurfaceWeatherAction(*action);
            if (ImGui::Button("Close"))
                ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
        ImGui::SeparatorText("Fog layer");
        const auto currentFogHeight =
            simulationState_.sharedVariables().weatherFogTopAboveGroundMeters();
        bool useFogHeight = currentFogHeight.has_value();
        double fogHeight = currentFogHeight.value_or(100.0);
        ImGui::BeginDisabled(weatherSelection_.pending());
        const bool fogEnabledChanged = ImGui::Checkbox("Limit fog by height", &useFogHeight);
        ImGui::BeginDisabled(!useFogHeight);
        const bool fogHeightChanged =
            ImGui::InputDouble("Fog layer height (m)", &fogHeight, 0.0, 0.0, "%.1f",
                               ImGuiInputTextFlags_EnterReturnsTrue);
        ImGui::EndDisabled();
        ImGui::EndDisabled();
        if (fogEnabledChanged || fogHeightChanged) {
            try {
                auto weather = simulationState_.sharedVariables().weather();
                weather.fogTopAboveGroundMeters =
                    useFogHeight ? std::optional<double>{fogHeight} : std::nullopt;
                TransitionWeather(weather);
                weatherUiMessage_ = "Fog layer updated for the current weather.";
                weatherUiError_ = false;
                gameLog.Log(weatherUiMessage_);
            } catch (const std::exception& error) {
                weatherUiMessage_ = "Could not update fog layer: " + std::string(error.what());
                weatherUiError_ = true;
                gameLog.Error(weatherUiMessage_);
            }
        }
        ImGui::TextDisabled("New presets and METAR reports replace this override.");
        ImGui::SeparatorText("NOAA METAR");
        if (!weatherStationsLoaded_) {
            try {
                weatherStations_ = openbus::metarStations();
                weatherStationError_.clear();
            } catch (const std::exception& error) {
                weatherStationError_ =
                    "Could not load METAR stations: " + std::string(error.what());
                gameLog.Error(weatherStationError_);
            }
            weatherStationsLoaded_ = true;
            if (!activeMetarStations_.pending()) {
                try {
                    activeMetarStations_.request();
                } catch (const std::exception& error) {
                    weatherStationError_ += " Could not start NOAA station directory request: " +
                                            std::string(error.what());
                    gameLog.Error(weatherStationError_);
                }
            }
        }
        if (!weatherStationError_.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.4F, 0.4F, 1.0F));
            ImGui::TextWrapped("%s", weatherStationError_.c_str());
            ImGui::PopStyleColor();
            if (ImGui::Button("Retry station catalogue"))
                weatherStationsLoaded_ = false;
        }
        if (activeMetarStations_.pending())
            ImGui::TextDisabled("Refreshing recently updated NOAA stations...");
        else if (activeMetarStations_.failed()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.4F, 0.4F, 1.0F));
            ImGui::TextWrapped("%s", activeMetarStations_.status().c_str());
            ImGui::PopStyleColor();
            if (recentWeatherStationsAvailable_)
                ImGui::TextWrapped("The previous activity list is retained.");
        } else if (recentWeatherStationsAvailable_)
            ImGui::TextWrapped("%s", activeMetarStations_.status().c_str());
        if (!recentWeatherStationsAvailable_)
            ImGui::TextWrapped("The full catalogue, if available, is shown until NOAA activity "
                               "is loaded.");
        ImGui::BeginDisabled(activeMetarStations_.pending());
        if (ImGui::Button("Refresh active stations")) {
            try {
                activeMetarStations_.request();
            } catch (const std::exception& error) {
                weatherStationError_ =
                    "Could not start NOAA station directory request: " + std::string(error.what());
                gameLog.Error(weatherStationError_);
            }
        }
        ImGui::EndDisabled();
        openbus::drawMetarStationPicker(weatherStationPicker_, recentWeatherStationsAvailable_
                                                                   ? recentWeatherStations_
                                                                   : weatherStations_);
        ImGui::BeginDisabled(weatherStationPicker_.code[0] == '\0' || weatherSelection_.pending());
        if (ImGui::Button("Fetch and apply METAR")) {
            try {
                weatherSelection_.requestMetar(weatherStationPicker_.code.data());
                weatherUiMessage_ = weatherSelection_.status();
                weatherUiError_ = false;
            } catch (const std::exception& error) {
                weatherUiMessage_ = "Could not start METAR request: " + std::string(error.what());
                weatherUiError_ = true;
                gameLog.Error(weatherUiMessage_);
            }
        }
        ImGui::EndDisabled();
        if (weatherSelection_.pending()) {
            ImGui::TextDisabled("A METAR request is in progress.");
        }
        if (!weatherUiMessage_.empty()) {
            if (weatherUiError_) {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.4F, 0.4F, 1.0F));
                ImGui::TextWrapped("%s", weatherUiMessage_.c_str());
                ImGui::PopStyleColor();
            } else {
                ImGui::TextWrapped("%s", weatherUiMessage_.c_str());
            }
        }
        if (weatherSelection_.activeStation()) {
            ImGui::Text("Automatic refresh: %s every 10 minutes",
                        weatherSelection_.activeStation()->c_str());
            if (ImGui::Button("Stop automatic METAR updates")) {
                weatherSelection_.discardPending();
                weatherUiMessage_ = "Automatic METAR updates stopped; current weather retained.";
                weatherUiError_ = false;
                gameLog.Log(weatherUiMessage_);
            }
        }
    }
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

void RenderLoop::drawBusOverridesUi(const BusSimulation& simulation,
                                    const openbus::rendering::Matrix4& viewProjection,
                                    const openbus::rendering::PaniniProjection* panini) {
    if (!imguiEnabled_ || !busOverridesEditorOpen_ || renderingReflection_ || captureMode_) {
        return;
    }

    Vehicle* const vehicle = playerVehicle_ != nullptr ? playerVehicle_ : mapBusVehicle_;
    if (vehicle == nullptr || !vehicle->sharedDefinition) {
        closeBusOverridesEditor(false);
        return;
    }

    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + openbus::ui::px(20.0F),
                                   viewport->WorkPos.y + openbus::ui::px(20.0F)),
                            ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(openbus::ui::windowSize(520.0F, 720.0F), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Bus Overrides", &busOverridesEditorOpen_,
                      ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings)) {
        ImGui::End();
        if (!busOverridesEditorOpen_) {
            closeBusOverridesEditor(false);
        }
        return;
    }

    if (ImGui::Button("Back to pause menu")) {
        closeBusOverridesEditor(false);
        ImGui::End();
        return;
    }
    ImGui::SameLine();
    if (ImGui::Button("Resume game")) {
        closeBusOverridesEditor(true);
        ImGui::End();
        return;
    }
    ImGui::Separator();

    if (!busOverridesLoaded_) {
        ImGui::TextWrapped("Bus Overrides could not be loaded from %s.",
                           pathToUtf8(busOverridesPath_).c_str());
        ImGui::TextWrapped("%s", busOverridesStatus_.c_str());
        ImGui::End();
        if (!busOverridesEditorOpen_) {
            closeBusOverridesEditor(false);
        }
        return;
    }

    const openbus::app::BusOverrideIdentity identity = busOverrideIdentity(*vehicle);
    static constexpr std::array<const char*, 3> scopeNames = {"Model", "Bus configuration",
                                                              "Appearance"};
    busOverridesScopeSelection_ = std::clamp(busOverridesScopeSelection_, 0, 2);
    for (std::size_t index = 0; index < scopeNames.size(); ++index) {
        const auto scope = static_cast<openbus::app::BusOverrideScope>(index);
        const bool available = !openbus::app::busOverrideTargetKey(scope, identity).empty();
        const bool selected = static_cast<int>(index) == busOverridesScopeSelection_;
        ImGui::BeginDisabled(!available);
        if (selected) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18F, 0.38F, 0.62F, 1.0F));
        }
        if (ImGui::Button(scopeNames[index]) && available) {
            busOverridesScopeSelection_ = static_cast<int>(index);
        }
        if (selected) {
            ImGui::PopStyleColor();
        }
        ImGui::EndDisabled();
        if (index + 1 < scopeNames.size()) {
            ImGui::SameLine();
        }
    }
    const auto selectedScope =
        static_cast<openbus::app::BusOverrideScope>(busOverridesScopeSelection_);
    const std::string targetKey = openbus::app::busOverrideTargetKey(selectedScope, identity);
    if (targetKey.empty()) {
        ImGui::TextWrapped("This vehicle does not have an identity for the selected scope.");
        ImGui::End();
        if (!busOverridesEditorOpen_) {
            closeBusOverridesEditor(false);
        }
        return;
    }
    ImGui::TextWrapped("Target: %s", targetKey.c_str());
    const auto* effectiveRecord = openbus::app::findBusOverride(busOverrides_, identity);
    if (effectiveRecord != nullptr) {
        static constexpr std::array<const char*, 3> effectiveScopeNames = {
            "Model", "Bus configuration", "Appearance"};
        ImGui::Text("Effective scope: %s",
                    effectiveScopeNames[static_cast<std::size_t>(effectiveRecord->scope)]);
        if (selectedScope < effectiveRecord->scope) {
            ImGui::TextDisabled(
                "The selected scope is not active; its edits will not affect this vehicle until "
                "the effective override is removed.");
        } else if (selectedScope > effectiveRecord->scope) {
            ImGui::TextDisabled(
                "This more-specific scope will take effect when its first override is created.");
        }
    } else {
        ImGui::TextUnformatted("Effective scope: none");
    }
    ImGui::TextDisabled("One matching scope is applied at a time: Appearance, then Bus "
                        "configuration, then Model. Records do not merge.");

    const auto findSelectedRecord = [&]() -> const openbus::app::BusOverrideRecord* {
        const auto found =
            std::find_if(busOverrides_.records.begin(), busOverrides_.records.end(),
                         [&](const openbus::app::BusOverrideRecord& record) {
                             return record.scope == selectedScope && record.targetKey == targetKey;
                         });
        return found == busOverrides_.records.end() ? nullptr : &*found;
    };
    const auto ensureSelectedRecord = [&]() -> openbus::app::BusOverrideRecord& {
        return openbus::app::getOrCreateBusOverride(busOverrides_, selectedScope, identity);
    };
    const auto applySelectedOverridesToVehicle = [&]() {
        if (vehicle == playerVehicle_) {
            applyCurrentBusOverrides();
            return;
        }
        const openbus::app::BusOverrideRecord* record =
            openbus::app::findBusOverride(busOverrides_, identity);
        if (record != nullptr) {
            vehicle->applyBusOverrides(*record);
            vehicle->setupOptions.busOverride =
                std::make_shared<const openbus::app::BusOverrideRecord>(*record);
        } else {
            vehicle->applyBusOverrides({});
            vehicle->setupOptions.busOverride.reset();
        }
    };
    std::vector<VehicleCamera> cameraEntries;
    for (const VehicleCamera& camera : vehicle->sharedDefinition->vehicleConfiguration.cameras) {
        if (camera.kind == VehicleCameraKind::Driver ||
            camera.kind == VehicleCameraKind::Passenger ||
            camera.kind == VehicleCameraKind::Reflexion ||
            camera.kind == VehicleCameraKind::Reflexion2) {
            cameraEntries.push_back(camera);
        }
    }
    if (const auto* effectiveRecord = openbus::app::findBusOverride(busOverrides_, identity)) {
        for (std::size_t index = 0; index < cameraEntries.size(); ++index) {
            const std::string id =
                openbus::app::busOverrideCameraId(cameraEntries[index], index, cameraEntries);
            const auto found = effectiveRecord->cameras.find(id);
            if (found == effectiveRecord->cameras.end()) {
                continue;
            }
            auto& camera = cameraEntries[index];
            for (std::size_t axis = 0; axis < camera.position.size(); ++axis) {
                camera.position[axis] += found->second.positionOffset[axis];
            }
            camera.pan += found->second.panOffsetDegrees;
            camera.tilt += found->second.tiltOffsetDegrees;
            camera.orbitDistance =
                std::max(0.0, camera.orbitDistance + found->second.orbitDistanceOffset);
            if (found->second.fieldOfView) {
                camera.fieldOfView = *found->second.fieldOfView;
            }
        }
    }
    const auto vehicleFocusTransform = [&]() {
        if (vehicle == playerVehicle_) {
            return openbus::rendering::multiplyMatrix4(
                openbus::rendering::poseMatrix(simulation.chassisPose()),
                openbus::rendering::translationMatrix({0.0, 0.0, vehicle->modelOffsetZ}));
        }
        if (vehicle->odeSimulation != nullptr) {
            return openbus::rendering::multiplyMatrix4(
                openbus::rendering::poseMatrix(vehicle->odeSimulation->chassisPose()),
                openbus::rendering::translationMatrix({0.0, 0.0, vehicle->modelOffsetZ}));
        }
        VehiclePlacement placement = vehicle->trafficRenderPlacement.value_or(vehicle->placement);
        if (mapRenderer_ != nullptr && !vehicle->followsMapTrafficRoute) {
            placement.position[2] =
                mapRenderer_->terrainHeightAt(placement.position[0], placement.position[1])
                    .value_or(placement.position[2]);
        }
        const VehiclePlacement modelRoot =
            openbus::rendering::makeModelRootPlacement(placement, vehicle->modelOffsetZ);
        auto transform = openbus::rendering::translationMatrix(modelRoot.position);
        transform = openbus::rendering::multiplyMatrix4(
            transform, openbus::rendering::rotationMatrix(placement.yawDegrees, 0.0, 0.0, 1.0));
        transform = openbus::rendering::multiplyMatrix4(
            transform, openbus::rendering::rotationMatrix(-placement.pitchDegrees, 0.0, 1.0, 0.0));
        transform = openbus::rendering::multiplyMatrix4(
            transform, openbus::rendering::rotationMatrix(placement.rollDegrees, 1.0, 0.0, 0.0));
        return openbus::rendering::multiplyMatrix4(
            transform, openbus::rendering::translationMatrix({0.0, 0.0, vehicle->modelOffsetZ}));
    };
    const auto focusItem = [&](const std::string& id) {
        std::array<double, 3> localPosition = {};
        std::array<double, 3> localDirection = {1.0, 0.0, 0.0};
        auto sourceTransform = vehicleFocusTransform();
        bool foundSource = false;
        if (id.rfind("camera:", 0) == 0) {
            const std::string cameraId = id.substr(7);
            for (std::size_t index = 0; index < cameraEntries.size(); ++index) {
                if (openbus::app::busOverrideCameraId(cameraEntries[index], index, cameraEntries) !=
                    cameraId) {
                    continue;
                }
                const VehicleCamera& camera = cameraEntries[index];
                const bool mirror = camera.kind == VehicleCameraKind::Reflexion ||
                                    camera.kind == VehicleCameraKind::Reflexion2;
                constexpr double degreesToRadians = std::numbers::pi / 180.0;
                const double pan = (mirror ? 1.0 : -1.0) * camera.pan * degreesToRadians;
                const double tilt = camera.tilt * degreesToRadians;
                localPosition = {camera.position[1], -camera.position[0], camera.position[2]};
                localDirection = {std::cos(tilt) * std::cos(pan), std::cos(tilt) * std::sin(pan),
                                  std::sin(tilt)};
                foundSource = true;
                break;
            }
        } else if (id.rfind("interior:", 0) == 0) {
            const auto found = std::find_if(
                vehicle->interiorLightCopies.begin(), vehicle->interiorLightCopies.end(),
                [&](const Vehicle::InteriorLightCopy& copy) { return copy.id == id; });
            if (found != vehicle->interiorLightCopies.end()) {
                localPosition = {found->light.position[1], -found->light.position[0],
                                 found->light.position[2]};
                foundSource = true;
            } else {
                std::size_t index = 0;
                const auto [end, error] =
                    std::from_chars(id.data() + 9, id.data() + id.size(), index);
                if (error == std::errc{} && end == id.data() + id.size() &&
                    index < vehicle->interiorLights.size()) {
                    const auto& light = vehicle->interiorLights[index];
                    localPosition = {light.position[1], -light.position[0], light.position[2]};
                    foundSource = true;
                }
            }
        } else if (id.rfind("spotlight:", 0) == 0) {
            const auto found = std::find(vehicle->spotlightSourceIds.begin(),
                                         vehicle->spotlightSourceIds.end(), id);
            if (found != vehicle->spotlightSourceIds.end()) {
                const std::size_t index =
                    static_cast<std::size_t>(found - vehicle->spotlightSourceIds.begin());
                if (index < vehicle->spotlights.size()) {
                    const auto& parameters = vehicle->spotlights[index].parameters;
                    localPosition = {parameters[1], -parameters[0], parameters[2]};
                    localDirection = {parameters[4], -parameters[3], parameters[5]};
                    foundSource = true;
                }
            }
        } else if (id.rfind("enhanced:", 0) == 0) {
            std::size_t index = 0;
            const auto [end, error] = std::from_chars(id.data() + 9, id.data() + id.size(), index);
            if (error == std::errc{} && end == id.data() + id.size() &&
                index < vehicle->enhancedLights.size()) {
                const auto& light = vehicle->enhancedLights[index];
                if (light.parameters.size() >= 3) {
                    localPosition = {light.parameters[1], -light.parameters[0],
                                     light.parameters[2]};
                    if (light.enhanced && light.parameters.size() >= 6) {
                        localDirection = {light.parameters[4], -light.parameters[3],
                                          light.parameters[5]};
                    }
                    foundSource = true;
                }
            }
            if (foundSource) {
                for (const auto& part : vehicle->displayLists) {
                    const auto batch = std::find_if(
                        part.enhancedLightBatches.begin(), part.enhancedLightBatches.end(),
                        [&](const auto& candidate) { return candidate.sourceId == id; });
                    if (batch != part.enhancedLightBatches.end()) {
                        sourceTransform = openbus::rendering::multiplyMatrix4(
                            sourceTransform, vehicle->animationTransformForPart(part));
                        break;
                    }
                }
            }
        } else if (id.rfind("copy:", 0) == 0) {
            const auto interiorCopy = std::find_if(
                vehicle->interiorLightCopies.begin(), vehicle->interiorLightCopies.end(),
                [&](const Vehicle::InteriorLightCopy& copy) { return copy.id == id; });
            if (interiorCopy != vehicle->interiorLightCopies.end()) {
                localPosition = {interiorCopy->light.position[1], -interiorCopy->light.position[0],
                                 interiorCopy->light.position[2]};
                foundSource = true;
            } else {
                const auto spotlightCopy = std::find(vehicle->spotlightSourceIds.begin(),
                                                     vehicle->spotlightSourceIds.end(), id);
                if (spotlightCopy != vehicle->spotlightSourceIds.end()) {
                    const std::size_t index = static_cast<std::size_t>(
                        spotlightCopy - vehicle->spotlightSourceIds.begin());
                    if (index < vehicle->spotlights.size()) {
                        const auto& parameters = vehicle->spotlights[index].parameters;
                        localPosition = {parameters[1], -parameters[0], parameters[2]};
                        localDirection = {parameters[4], -parameters[3], parameters[5]};
                        foundSource = true;
                    }
                }
                if (!foundSource) {
                    for (const auto& part : vehicle->displayLists) {
                        const auto batch = std::find_if(
                            part.enhancedLightBatches.begin(), part.enhancedLightBatches.end(),
                            [&](const auto& candidate) { return candidate.sourceId == id; });
                        if (batch == part.enhancedLightBatches.end() ||
                            batch->lightIndex >= vehicle->enhancedLights.size()) {
                            continue;
                        }
                        const auto& light = vehicle->enhancedLights[batch->lightIndex];
                        if (light.parameters.size() >= 3) {
                            localPosition = {light.parameters[1], -light.parameters[0],
                                             light.parameters[2]};
                            if (light.enhanced && light.parameters.size() >= 6) {
                                localDirection = {light.parameters[4], -light.parameters[3],
                                                  light.parameters[5]};
                            }
                            sourceTransform = openbus::rendering::multiplyMatrix4(
                                sourceTransform, vehicle->animationTransformForPart(part));
                            foundSource = true;
                        }
                        break;
                    }
                }
            }
        }
        if (!foundSource) {
            return;
        }
        const auto worldPosition = openbus::rendering::transformPoint(
            sourceTransform, {localPosition[0], localPosition[1], localPosition[2], 1.0});
        auto worldDirection = openbus::rendering::transformPoint(
            sourceTransform, {localDirection[0], localDirection[1], localDirection[2], 0.0});
        const double directionLength =
            std::hypot(worldDirection[0], worldDirection[1], worldDirection[2]);
        if (directionLength <= 1.0e-9) {
            return;
        }
        for (std::size_t axis = 0; axis < 3; ++axis) {
            worldDirection[axis] /= directionLength;
        }
        freeCameraPose_.position = {worldPosition[0] + worldDirection[0],
                                    worldPosition[1] + worldDirection[1],
                                    worldPosition[2] + worldDirection[2]};
        freeCameraPose_.yawRadians = std::atan2(-worldDirection[1], -worldDirection[0]);
        freeCameraPose_.pitchRadians =
            std::atan2(-worldDirection[2], std::hypot(worldDirection[0], worldDirection[1]));
        busOverridesWorldGizmoPosition_ = {worldPosition[0], worldPosition[1], worldPosition[2]};
        busOverridesWorldGizmoItem_ = id;
        busOverridesWorldGizmoPositionValid_ = true;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            std::array<double, 4> axisDirection = {};
            axisDirection[axis] = 1.0;
            const auto transformedAxis = openbus::rendering::transformPoint(
                sourceTransform, {axisDirection[0], axisDirection[1], axisDirection[2], 0.0});
            const double axisLength =
                std::hypot(transformedAxis[0], transformedAxis[1], transformedAxis[2]);
            if (axisLength > 1.0e-9) {
                busOverridesWorldGizmoAxes_[axis] = {transformedAxis[0] / axisLength,
                                                     transformedAxis[1] / axisLength,
                                                     transformedAxis[2] / axisLength};
            }
        }
        freeCameraEnabled_ = true;
    };
    const auto editVector3 = [](const char* label, std::array<double, 3>& value, float speed,
                                float minimum, float maximum) {
        float edited[3] = {static_cast<float>(value[0]), static_cast<float>(value[1]),
                           static_cast<float>(value[2])};
        if (!ImGui::DragFloat3(label, edited, speed, minimum, maximum, "%.3f")) {
            return false;
        }
        for (std::size_t axis = 0; axis < value.size(); ++axis) {
            value[axis] = edited[axis];
        }
        return true;
    };
    const auto positionOffsetToLocal = [](const std::array<double, 3>& offset) {
        return std::array<double, 3>{offset[1], -offset[0], offset[2]};
    };
    const auto localPositionToOffset = [](const std::array<double, 3>& position) {
        return std::array<double, 3>{-position[1], position[0], position[2]};
    };
    const auto shiftWorldGizmoAnchor = [&](const std::array<double, 3>& localDelta) {
        if (!busOverridesWorldGizmoPositionValid_ ||
            busOverridesWorldGizmoItem_ != busOverridesSelectedItem_ ||
            (effectiveRecord != nullptr && selectedScope < effectiveRecord->scope)) {
            return;
        }
        for (std::size_t axis = 0; axis < localDelta.size(); ++axis) {
            for (std::size_t component = 0; component < localDelta.size(); ++component) {
                busOverridesWorldGizmoPosition_[component] +=
                    busOverridesWorldGizmoAxes_[axis][component] * localDelta[axis];
            }
        }
    };
    const auto editOmsiPositionOffset = [&](const char* label, std::array<double, 3>& omsiOffset) {
        auto localOffset = positionOffsetToLocal(omsiOffset);
        const auto previousOffset = localOffset;
        if (!editVector3(label, localOffset, 0.01F, -1000.0F, 1000.0F)) {
            return false;
        }
        omsiOffset = localPositionToOffset(localOffset);
        std::array<double, 3> delta = {};
        for (std::size_t axis = 0; axis < delta.size(); ++axis) {
            delta[axis] = localOffset[axis] - previousOffset[axis];
        }
        shiftWorldGizmoAnchor(delta);
        return true;
    };
    const auto setTemporaryEnabled = [&](const std::string& id) {
        const std::string key = std::to_string(vehicle->motionObjectId) + "|" + id;
        const auto found = temporaryBusLightEnabled_.find(key);
        const bool hasTemporaryValue = found != temporaryBusLightEnabled_.end();
        bool enabled = hasTemporaryValue && found->second;
        if (ImGui::Checkbox("Force enabled temporarily", &enabled)) {
            temporaryBusLightEnabled_.insert_or_assign(key, enabled);
            vehicle->temporaryBusLightEnabled.insert_or_assign(id, enabled);
        }
        if (hasTemporaryValue) {
            ImGui::SameLine();
            if (ImGui::SmallButton("Clear temporary")) {
                temporaryBusLightEnabled_.erase(key);
                vehicle->temporaryBusLightEnabled.erase(id);
            }
        }
    };

    struct EditorItem {
        std::string id;
        std::string label;
        std::string category;
    };
    const auto& model = vehicle->sharedDefinition->modelConfiguration;
    std::vector<EditorItem> items;
    const auto addLightItems = [&](const char* category, const char* kind, std::size_t count) {
        for (std::size_t index = 0; index < count; ++index) {
            items.push_back({openbus::app::busOverrideLightId(kind, index),
                             std::string(category) + " " + std::to_string(index), category});
        }
    };
    addLightItems("Interior", "interior", model.interiorLights.size());
    addLightItems("Enhanced", "enhanced", model.enhancedLights.size());
    addLightItems("Spotlight", "spotlight", model.spotlights.size());
    if (const auto* record = findSelectedRecord()) {
        for (const auto& copy : record->copies) {
            items.push_back({copy.id, "Copy " + copy.id, "Light copies"});
        }
    }
    for (std::size_t index = 0; index < cameraEntries.size(); ++index) {
        const std::string id =
            openbus::app::busOverrideCameraId(cameraEntries[index], index, cameraEntries);
        const bool mirror = cameraEntries[index].kind == VehicleCameraKind::Reflexion ||
                            cameraEntries[index].kind == VehicleCameraKind::Reflexion2;
        items.push_back({"camera:" + id, std::string(mirror ? "Mirror " : "Camera ") + id,
                         "Cameras and mirrors"});
    }
    if (!busOverridesSelectedItem_.empty() &&
        std::none_of(items.begin(), items.end(), [&](const EditorItem& item) {
            return item.id == busOverridesSelectedItem_;
        })) {
        busOverridesSelectedItem_.clear();
    }

    const auto drawItemButtons = [&](std::string_view category) {
        bool first = true;
        for (const auto& item : items) {
            if (item.category != category) {
                continue;
            }
            first = false;
            const bool selected = item.id == busOverridesSelectedItem_;
            ImGui::PushID(item.id.c_str());
            if (selected) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18F, 0.38F, 0.62F, 1.0F));
            }
            if (ImGui::Button(item.label.c_str(), openbus::ui::px(260.0F, 0.0F))) {
                busOverridesSelectedItem_ = item.id;
                focusItem(item.id);
            }
            if (selected) {
                ImGui::PopStyleColor();
            }
            ImGui::PopID();
        }
        if (first) {
            ImGui::TextDisabled("None");
        }
    };

    ImGui::Separator();
    if (ImGui::CollapsingHeader("Vehicle lights", ImGuiTreeNodeFlags_DefaultOpen)) {
        drawItemButtons("Interior");
        drawItemButtons("Enhanced");
        drawItemButtons("Spotlight");
        drawItemButtons("Light copies");
    }
    if (ImGui::CollapsingHeader("Cameras and mirrors", ImGuiTreeNodeFlags_DefaultOpen)) {
        drawItemButtons("Cameras and mirrors");
    }

    bool persistentChanged = false;
    const auto selectedItem = std::find_if(items.begin(), items.end(), [&](const EditorItem& item) {
        return item.id == busOverridesSelectedItem_;
    });
    if (selectedItem != items.end()) {
        ImGui::Separator();
        ImGui::TextWrapped("Selected: %s", selectedItem->label.c_str());
        bool selectedItemIsInterior = selectedItem->id.rfind("interior:", 0) == 0;
        if (selectedItem->id.rfind("copy:", 0) == 0) {
            if (const auto* record = findSelectedRecord()) {
                const auto copy = std::find_if(
                    record->copies.begin(), record->copies.end(),
                    [&](const auto& candidate) { return candidate.id == selectedItem->id; });
                selectedItemIsInterior =
                    copy != record->copies.end() && copy->sourceId.rfind("interior:", 0) == 0;
            }
        }
        if (selectedItemIsInterior) {
            busOverridesWorldGizmoMode_ = 0;
        }
        if (ImGui::Button("Move gizmo")) {
            busOverridesWorldGizmoMode_ = 0;
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(selectedItemIsInterior);
        if (ImGui::Button("Rotate gizmo")) {
            busOverridesWorldGizmoMode_ = 1;
        }
        ImGui::EndDisabled();
        ImGui::TextDisabled(
            "World gizmo: drag red X, green Y, blue Z axes or rings. Numeric fields remain "
            "available below.");
        const auto applyWorldTranslation = [&](std::array<double, 3>& positionOffset,
                                               const std::array<double, 3>& delta) {
            auto localOffset = positionOffsetToLocal(positionOffset);
            for (std::size_t axis = 0; axis < localOffset.size(); ++axis) {
                localOffset[axis] += delta[axis];
            }
            positionOffset = localPositionToOffset(localOffset);
            shiftWorldGizmoAnchor(delta);
        };
        const bool selectedScopeCanEditWorld =
            effectiveRecord == nullptr || selectedScope >= effectiveRecord->scope;
        const auto drawWorldGizmo =
            [&](std::array<bool, 3> rotationAxes) -> BusOverrideWorldGizmoDelta {
            if (!busOverridesWorldGizmoPositionValid_ ||
                busOverridesWorldGizmoItem_ != selectedItem->id) {
                ImGui::TextDisabled("Select this source button to focus it and show its world "
                                    "gizmo.");
                return {};
            }
            return drawBusOverrideWorldGizmo(
                viewProjection, selectedItem->id, busOverridesWorldGizmoPosition_,
                busOverridesWorldGizmoAxes_, busOverridesWorldGizmoMode_, rotationAxes,
                selectedScopeCanEditWorld, panini);
        };
        if (selectedItem->id.rfind("camera:", 0) == 0) {
            const std::string cameraId = selectedItem->id.substr(7);
            const auto cameraIndex = std::find_if(
                cameraEntries.begin(), cameraEntries.end(), [&](const VehicleCamera& camera) {
                    const std::size_t index =
                        static_cast<std::size_t>(&camera - cameraEntries.data());
                    return openbus::app::busOverrideCameraId(camera, index, cameraEntries) ==
                           cameraId;
                });
            if (cameraIndex != cameraEntries.end()) {
                openbus::app::BusCameraOverride cameraOverride;
                if (const auto* currentRecord = findSelectedRecord()) {
                    const auto found = currentRecord->cameras.find(cameraId);
                    if (found != currentRecord->cameras.end()) {
                        cameraOverride = found->second;
                    }
                }
                const std::array<double, 3> effectivePosition = {
                    cameraIndex->position[1], -cameraIndex->position[0], cameraIndex->position[2]};
                ImGui::Text("Effective local position: X %.3f  Y %.3f  Z %.3f",
                            effectivePosition[0], effectivePosition[1], effectivePosition[2]);
                bool changed = editOmsiPositionOffset("Position offset (local X / Y / Z)",
                                                      cameraOverride.positionOffset);
                constexpr double minimumAngleOffset = -36000.0;
                constexpr double maximumAngleOffset = 36000.0;
                constexpr double minimumOrbitOffset = -1000.0;
                constexpr double maximumOrbitOffset = 1000.0;
                changed |= ImGui::DragScalar("Pan / local Z (degrees)", ImGuiDataType_Double,
                                             &cameraOverride.panOffsetDegrees, 0.1F,
                                             &minimumAngleOffset, &maximumAngleOffset, "%.2f");
                changed |= ImGui::DragScalar("Tilt / local Y (degrees)", ImGuiDataType_Double,
                                             &cameraOverride.tiltOffsetDegrees, 0.1F,
                                             &minimumAngleOffset, &maximumAngleOffset, "%.2f");
                changed |= ImGui::DragScalar("Orbit distance offset", ImGuiDataType_Double,
                                             &cameraOverride.orbitDistanceOffset, 0.01F,
                                             &minimumOrbitOffset, &maximumOrbitOffset, "%.3f");
                bool overrideFieldOfView = cameraOverride.fieldOfView.has_value();
                if (ImGui::Checkbox("Override camera FOV", &overrideFieldOfView)) {
                    cameraOverride.fieldOfView =
                        overrideFieldOfView ? std::optional<double>(
                                                  std::clamp(cameraIndex->fieldOfView, 1.0, 179.0))
                                            : std::nullopt;
                    changed = true;
                }
                if (cameraOverride.fieldOfView) {
                    double fieldOfView = *cameraOverride.fieldOfView;
                    if (ImGui::InputDouble("Camera FOV", &fieldOfView, 1.0, 5.0, "%.2f")) {
                        cameraOverride.fieldOfView = std::clamp(fieldOfView, 1.0, 179.0);
                        changed = true;
                    }
                }
                const BusOverrideWorldGizmoDelta gizmoDelta = drawWorldGizmo({false, true, true});
                if (busOverridesWorldGizmoMode_ == 0 &&
                    std::any_of(gizmoDelta.translation.begin(), gizmoDelta.translation.end(),
                                [](double delta) { return delta != 0.0; })) {
                    applyWorldTranslation(cameraOverride.positionOffset, gizmoDelta.translation);
                    changed = true;
                } else if (busOverridesWorldGizmoMode_ == 1) {
                    const bool reflectionCamera =
                        cameraIndex->kind == VehicleCameraKind::Reflexion ||
                        cameraIndex->kind == VehicleCameraKind::Reflexion2;
                    const double panSign = reflectionCamera ? 1.0 : -1.0;
                    cameraOverride.tiltOffsetDegrees -= gizmoDelta.rotationDegrees[1];
                    cameraOverride.panOffsetDegrees += panSign * gizmoDelta.rotationDegrees[2];
                    changed |= gizmoDelta.rotationDegrees[1] != 0.0 ||
                               gizmoDelta.rotationDegrees[2] != 0.0;
                }
                if (changed) {
                    ensureSelectedRecord().cameras.insert_or_assign(cameraId, cameraOverride);
                    persistentChanged = true;
                }
            }
        } else {
            const bool isCopy = selectedItem->id.rfind("copy:", 0) == 0;
            const auto* currentRecord = findSelectedRecord();
            openbus::app::BusLightPoseOverride pose;
            std::string sourceId = selectedItem->id;
            bool hasPose = false;
            if (isCopy && currentRecord != nullptr) {
                const auto copy = std::find_if(
                    currentRecord->copies.begin(), currentRecord->copies.end(),
                    [&](const auto& candidate) { return candidate.id == selectedItem->id; });
                if (copy != currentRecord->copies.end()) {
                    sourceId = copy->sourceId;
                    pose = copy->pose;
                    hasPose = true;
                }
            } else if (currentRecord != nullptr) {
                const auto found = currentRecord->lights.find(selectedItem->id);
                if (found != currentRecord->lights.end()) {
                    pose = found->second;
                    hasPose = true;
                }
            }
            bool changed = ImGui::Checkbox("Persistently enabled", &pose.enabled);
            changed |=
                editOmsiPositionOffset("Position offset (local X / Y / Z)", pose.positionOffset);
            if (sourceId.rfind("interior:", 0) != 0) {
                changed |= editVector3("Rotation X / Y / Z (degrees)", pose.rotationDegrees, 0.1F,
                                       -36000.0F, 36000.0F);
            }
            std::array<bool, 3> rotationAxes = {false, false, false};
            if (sourceId.rfind("interior:", 0) != 0) {
                rotationAxes = {true, true, true};
            }
            const BusOverrideWorldGizmoDelta gizmoDelta = drawWorldGizmo(rotationAxes);
            if (busOverridesWorldGizmoMode_ == 0 &&
                std::any_of(gizmoDelta.translation.begin(), gizmoDelta.translation.end(),
                            [](double delta) { return delta != 0.0; })) {
                applyWorldTranslation(pose.positionOffset, gizmoDelta.translation);
                changed = true;
            } else if (busOverridesWorldGizmoMode_ == 1) {
                for (std::size_t axis = 0; axis < pose.rotationDegrees.size(); ++axis) {
                    pose.rotationDegrees[axis] += gizmoDelta.rotationDegrees[axis];
                }
                changed |= std::any_of(gizmoDelta.rotationDegrees.begin(),
                                       gizmoDelta.rotationDegrees.end(),
                                       [](double delta) { return delta != 0.0; });
            }
            if (changed) {
                auto& record = ensureSelectedRecord();
                if (isCopy) {
                    const auto copy = std::find_if(
                        record.copies.begin(), record.copies.end(),
                        [&](const auto& candidate) { return candidate.id == selectedItem->id; });
                    if (copy != record.copies.end()) {
                        copy->pose = pose;
                    }
                } else {
                    record.lights.insert_or_assign(selectedItem->id, pose);
                }
                persistentChanged = true;
            }
            setTemporaryEnabled(selectedItem->id);
            if (!isCopy && ImGui::Button("Duplicate light")) {
                auto& record = ensureSelectedRecord();
                record.lights.try_emplace(selectedItem->id, pose);
                std::size_t duplicateIndex = 1;
                std::string copyId;
                do {
                    copyId = "copy:" + selectedItem->id + ":" + std::to_string(duplicateIndex++);
                } while (std::any_of(record.copies.begin(), record.copies.end(),
                                     [&](const auto& copy) { return copy.id == copyId; }));
                record.copies.push_back({copyId, selectedItem->id, {}});
                busOverridesSelectedItem_ = copyId;
                persistentChanged = true;
            }
            if (isCopy && ImGui::Button("Remove copy")) {
                auto& record = ensureSelectedRecord();
                const std::string key =
                    std::to_string(vehicle->motionObjectId) + "|" + selectedItem->id;
                temporaryBusLightEnabled_.erase(key);
                vehicle->temporaryBusLightEnabled.erase(selectedItem->id);
                record.copies.erase(
                    std::remove_if(record.copies.begin(), record.copies.end(),
                                   [&](const auto& copy) { return copy.id == selectedItem->id; }),
                    record.copies.end());
                busOverridesSelectedItem_.clear();
                persistentChanged = true;
            }
            if (!isCopy && hasPose && ImGui::Button("Reset light override and its copies")) {
                auto& record = ensureSelectedRecord();
                record.lights.erase(selectedItem->id);
                for (const auto& copy : record.copies) {
                    if (copy.sourceId == selectedItem->id) {
                        const std::string key =
                            std::to_string(vehicle->motionObjectId) + "|" + copy.id;
                        temporaryBusLightEnabled_.erase(key);
                        vehicle->temporaryBusLightEnabled.erase(copy.id);
                    }
                }
                record.copies.erase(std::remove_if(record.copies.begin(), record.copies.end(),
                                                   [&](const auto& copy) {
                                                       return copy.sourceId == selectedItem->id;
                                                   }),
                                    record.copies.end());
                persistentChanged = true;
            }
        }
    } else {
        ImGui::TextDisabled("Select a light or mirror to edit it and focus the camera.");
    }

    auto fov = openbus::app::BusFieldOfViewOverride{};
    if (const auto* currentRecord = findSelectedRecord()) {
        fov = currentRecord->fieldOfView;
    }
    const auto editOptionalFov = [&](const char* label, std::optional<double>& value,
                                     double fallback) {
        ImGui::PushID(label);
        bool overrideValue = value.has_value();
        if (ImGui::Checkbox(label, &overrideValue)) {
            value = overrideValue ? std::optional<double>(fallback) : std::nullopt;
            persistentChanged = true;
        }
        if (value) {
            double edited = *value;
            ImGui::SameLine();
            if (ImGui::InputDouble("##fov", &edited, 1.0, 5.0, "%.1f")) {
                value = std::clamp(edited, 1.0, 179.0);
                persistentChanged = true;
            }
        }
        ImGui::PopID();
    };
    ImGui::Separator();
    ImGui::TextUnformatted("Driver field of view");
    editOptionalFov("Override default FOV", fov.defaultDegrees,
                    openbus::app::DEFAULT_FIELD_OF_VIEW);
    editOptionalFov("Override minimum FOV", fov.minimumDegrees, openbus::app::MIN_FIELD_OF_VIEW);
    editOptionalFov("Override maximum FOV", fov.maximumDegrees, openbus::app::MAX_FIELD_OF_VIEW);
    if (persistentChanged) {
        ensureSelectedRecord().fieldOfView = fov;
    }

    if (persistentChanged) {
        busOverridesDirty_ = true;
        busOverridesStatus_.clear();
        applySelectedOverridesToVehicle();
    }

    ImGui::Separator();
    ImGui::TextWrapped("Settings file: %s", pathToUtf8(busOverridesPath_).c_str());
    ImGui::BeginDisabled(!busOverridesDirty_);
    if (ImGui::Button("Save overrides")) {
        try {
            saveBusOverridesDraft();
            applySelectedOverridesToVehicle();
        } catch (const std::exception& error) {
            busOverridesStatus_ = error.what();
            busOverridesStatusIsError_ = true;
            gameLog.Error("Bus Overrides could not be saved: " + busOverridesStatus_);
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Revert unsaved changes")) {
        try {
            revertBusOverridesDraft();
            applySelectedOverridesToVehicle();
        } catch (const std::exception& error) {
            busOverridesStatus_ = error.what();
            busOverridesStatusIsError_ = true;
            gameLog.Error("Bus Overrides could not be reverted: " + busOverridesStatus_);
        }
    }
    ImGui::EndDisabled();
    const bool hasSelectedScopeRecord = findSelectedRecord() != nullptr;
    ImGui::BeginDisabled(!hasSelectedScopeRecord);
    if (ImGui::Button("Reset selected scope")) {
        busOverridesResetAllRequested_ = false;
        busOverridesResetConfirmationOpen_ = true;
        ImGui::OpenPopup("Confirm Bus Overrides reset");
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(busOverrides_.records.empty());
    if (ImGui::Button("Reset all overrides")) {
        busOverridesResetAllRequested_ = true;
        busOverridesResetConfirmationOpen_ = true;
        ImGui::OpenPopup("Confirm Bus Overrides reset");
    }
    ImGui::EndDisabled();
    if (ImGui::BeginPopupModal("Confirm Bus Overrides reset", nullptr,
                               ImGuiWindowFlags_AlwaysAutoResize)) {
        if (busOverridesResetAllRequested_) {
            ImGui::TextWrapped("Delete all saved Bus Overrides? This cannot be undone.");
        } else {
            ImGui::TextWrapped(
                "Delete the saved override for this scope? Unsaved edits in this scope will "
                "also be discarded.");
        }
        if (ImGui::Button("Confirm reset")) {
            const auto previousOverrides = busOverrides_;
            const bool previousDirty = busOverridesDirty_;
            if (busOverridesResetAllRequested_) {
                busOverrides_.records.clear();
            } else {
                busOverrides_.records.erase(
                    std::remove_if(busOverrides_.records.begin(), busOverrides_.records.end(),
                                   [&](const openbus::app::BusOverrideRecord& record) {
                                       return record.scope == selectedScope &&
                                              record.targetKey == targetKey;
                                   }),
                    busOverrides_.records.end());
            }
            busOverridesDirty_ = true;
            try {
                saveBusOverridesDraft();
                if (busOverridesResetAllRequested_) {
                    temporaryBusLightEnabled_.clear();
                    vehicle->temporaryBusLightEnabled.clear();
                }
                busOverridesSelectedItem_.clear();
                busOverridesStatus_ = "Overrides reset and saved.";
                busOverridesStatusIsError_ = false;
                applySelectedOverridesToVehicle();
            } catch (const std::exception& error) {
                busOverrides_ = previousOverrides;
                busOverridesDirty_ = previousDirty;
                applySelectedOverridesToVehicle();
                busOverridesStatus_ = error.what();
                busOverridesStatusIsError_ = true;
                gameLog.Error("Bus Overrides could not be reset: " + busOverridesStatus_);
            }
            busOverridesResetConfirmationOpen_ = false;
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            busOverridesResetConfirmationOpen_ = false;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
    if (!busOverridesStatus_.empty()) {
        if (busOverridesStatusIsError_) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.4F, 0.4F, 1.0F));
            ImGui::TextWrapped("%s", busOverridesStatus_.c_str());
            ImGui::PopStyleColor();
        } else {
            ImGui::TextWrapped("%s", busOverridesStatus_.c_str());
        }
    }
    ImGui::End();
    if (!busOverridesEditorOpen_) {
        closeBusOverridesEditor(false);
    }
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
