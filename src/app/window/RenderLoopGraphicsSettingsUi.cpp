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

void RenderLoop::drawGraphicsSettingsUi(bool graphicsSettingsOnly) {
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
}
