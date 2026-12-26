#include "app/runtime/RenderLoopInternal.h"
#include "app/ImGuiScale.h"
#include "app/weather/CustomWeatherUi.h"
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

void copyToInputBuffer(std::array<char, 256>& buffer, const std::string& value) {
    const std::size_t count = std::min(value.size(), buffer.size() - 1);
    std::copy_n(value.data(), count, buffer.data());
    buffer[count] = '\0';
}

std::string lowercase(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return value;
}

bool matchesVehicleSearch(const openbus::config::VehicleCatalogEntry& vehicle,
                          const std::string& search) {
    if (search.empty()) {
        return true;
    }
    const std::string searchable = lowercase(vehicle.manufacturer + " " + vehicle.type + " " +
                                             pathToUtf8(vehicle.configurationPath.filename()));
    return searchable.find(search) != std::string::npos;
}

} // namespace

void RenderLoop::drawOnFootUi() {
    if (!imguiEnabled_ || playerVehicle_ != nullptr || renderingReflection_ || captureMode_) {
        return;
    }
    if (mapBusVehicle_ != nullptr && !pauseMenuOpen_) {
        ImGui::SetNextWindowPos(openbus::ui::px(20.0F, 80.0F), ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.82F);
        ImGui::Begin("Parked bus", nullptr,
                     ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse |
                         ImGuiWindowFlags_NoNav);
        if (mapBusIsNearby()) {
            if (ImGui::Button("Enter bus")) {
                enterMapBusRequestPending_ = true;
            }
        } else {
            ImGui::TextUnformatted("Walk closer to the parked bus to enter.");
        }
        ImGui::End();
    }
    if (playerTramVehicle_ != nullptr && !pauseMenuOpen_) {
        ImGui::SetNextWindowPos(openbus::ui::px(20.0F, 150.0F), ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.82F);
        ImGui::Begin("Player tram", nullptr,
                     ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse |
                         ImGuiWindowFlags_NoNav);
        ImGui::TextUnformatted("W: accelerate | S: brake");
        if (playerTramMotion_) {
            ImGui::Text("Speed: %.1f km/h", playerTramMotion_->speedMetersPerSecond * 3.6);
            ImGui::Text("Route: %.0f / %.0f m", playerTramMotion_->distanceMeters,
                        playerTramMotion_->route.totalLength);
        }
        if (playerTramDriving_) {
            if (ImGui::Button("Stop tram")) {
                SetPlayerTramDriving(false);
            }
        } else {
            const bool routeFinished = !playerTramMotion_ || playerTramMotion_->finished;
            ImGui::BeginDisabled(routeFinished);
            if (ImGui::Button("Drive tram")) {
                SetPlayerTramDriving(true);
            }
            ImGui::EndDisabled();
            if (routeFinished) {
                ImGui::TextUnformatted("The selected rail route has ended.");
            }
        }
        ImGui::End();
    }
    if (openSpawnPopup_) {
        ImGui::OpenPopup("Spawn a bus or tram");
        openSpawnPopup_ = false;
    }
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    const float popupWidth =
        std::min(openbus::ui::px(640.0F), std::max(1.0F, viewport->WorkSize.x - 32.0F));
    const float popupHeight =
        std::min(openbus::ui::px(560.0F), std::max(1.0F, viewport->WorkSize.y - 32.0F));
    const float overrideInputWidth =
        std::min(openbus::ui::px(360.0F), std::max(1.0F, popupWidth - openbus::ui::px(40.0F)));
    ImGui::SetNextWindowSize(ImVec2(popupWidth, popupHeight), ImGuiCond_Appearing);
    ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x * 0.5F,
                                   viewport->WorkPos.y + viewport->WorkSize.y * 0.5F),
                            ImGuiCond_Appearing, ImVec2(0.5F, 0.5F));
    ImGui::SetNextWindowBgAlpha(0.9F);
    if (!ImGui::BeginPopupModal("Spawn a bus or tram", nullptr,
                                ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoNav |
                                    ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings)) {
        return;
    }
    ImGui::TextUnformatted("You are not in a bus.");
    drawMapEntryPointCombo(mapEntryPoints_, selectedMapSpawnEntryPointIndex_, "Bus spawn location");
    ImGui::Checkbox("Spawn in bus", &mapSpawnInBus_);
    if (vehicleCatalog_.empty()) {
        ImGui::TextUnformatted("No bus configurations are available.");
    } else {
        selectedMapVehicleIndex_ = std::min(selectedMapVehicleIndex_, vehicleCatalog_.size() - 1);
        if (!loadedMapVehicleIndex_ || *loadedMapVehicleIndex_ != selectedMapVehicleIndex_) {
            loadMapVehicleOptions();
        }
        ImGui::InputTextWithHint("Search buses", "Model, type, or file name",
                                 mapVehicleSearchInput_.data(), mapVehicleSearchInput_.size());
        ImGui::SameLine();
        if (ImGui::SmallButton("Clear")) {
            mapVehicleSearchInput_.fill('\0');
        }
        const std::string search = lowercase(mapVehicleSearchInput_.data());
        struct ModelChoice {
            std::string name;
        };
        std::vector<ModelChoice> matchingModels;
        for (const openbus::config::VehicleCatalogEntry& vehicle : vehicleCatalog_) {
            if (!matchesVehicleSearch(vehicle, search)) {
                continue;
            }
            const auto existing = std::find_if(
                matchingModels.begin(), matchingModels.end(),
                [&](const ModelChoice& model) { return model.name == vehicle.manufacturer; });
            if (existing == matchingModels.end()) {
                matchingModels.push_back({vehicle.manufacturer});
            }
        }
        std::string selectedModel = vehicleCatalog_[selectedMapVehicleIndex_].manufacturer;
        if (ImGui::BeginCombo("Model", selectedModel.c_str())) {
            if (matchingModels.empty()) {
                ImGui::TextDisabled("No matching models");
            }
            for (const ModelChoice& model : matchingModels) {
                const bool selected = model.name == selectedModel;
                if (ImGui::Selectable(model.name.c_str(), selected)) {
                    const auto matchingVehicle =
                        std::find_if(vehicleCatalog_.begin(), vehicleCatalog_.end(),
                                     [&](const openbus::config::VehicleCatalogEntry& vehicle) {
                                         return vehicle.manufacturer == model.name &&
                                                matchesVehicleSearch(vehicle, search);
                                     });
                    if (matchingVehicle != vehicleCatalog_.end()) {
                        selectedMapVehicleIndex_ =
                            static_cast<std::size_t>(matchingVehicle - vehicleCatalog_.begin());
                        selectedModel = model.name;
                        loadMapVehicleOptions();
                    }
                }
                if (selected) {
                    ImGui::SetItemDefaultFocus();
                }
            }
            ImGui::EndCombo();
        }
        const auto vehicleTypeLabel = [](const openbus::config::VehicleCatalogEntry& vehicle) {
            return vehicle.type + " (" + pathToUtf8(vehicle.configurationPath.filename()) + ")";
        };
        const std::string selectedTypeLabel =
            vehicleTypeLabel(vehicleCatalog_[selectedMapVehicleIndex_]);
        if (ImGui::BeginCombo("Bus type", selectedTypeLabel.c_str())) {
            bool hasMatchingType = false;
            for (std::size_t index = 0; index < vehicleCatalog_.size(); ++index) {
                const openbus::config::VehicleCatalogEntry& vehicle = vehicleCatalog_[index];
                if (vehicle.manufacturer != selectedModel ||
                    !matchesVehicleSearch(vehicle, search)) {
                    continue;
                }
                hasMatchingType = true;
                const std::string label = vehicleTypeLabel(vehicle);
                const bool selected = index == selectedMapVehicleIndex_;
                if (ImGui::Selectable(label.c_str(), selected)) {
                    selectedMapVehicleIndex_ = index;
                    loadMapVehicleOptions();
                }
                if (selected) {
                    ImGui::SetItemDefaultFocus();
                }
            }
            if (!hasMatchingType) {
                ImGui::TextDisabled("No matching bus types");
            }
            ImGui::EndCombo();
        }
        if (mapVehicleConfig_) {
            std::string defaultAppearance =
                mapVehicleConfig_->friendlyDefaultPaint.empty()
                    ? vehicleCatalog_[selectedMapVehicleIndex_].defaultAppearance
                    : mapVehicleConfig_->friendlyDefaultPaint;
            if (defaultAppearance.empty()) {
                defaultAppearance = "Default";
            }
            const std::string currentAppearance =
                selectedMapAppearanceIndex_ == 0
                    ? defaultAppearance
                    : mapVehicleAppearances_[selectedMapAppearanceIndex_ - 1].name;
            if (ImGui::BeginCombo("Appearance", currentAppearance.c_str())) {
                const bool defaultSelected = selectedMapAppearanceIndex_ == 0;
                if (ImGui::Selectable(defaultAppearance.c_str(), defaultSelected)) {
                    selectedMapAppearanceIndex_ = 0;
                }
                if (defaultSelected) {
                    ImGui::SetItemDefaultFocus();
                }
                for (std::size_t index = 0; index < mapVehicleAppearances_.size(); ++index) {
                    const bool selected = selectedMapAppearanceIndex_ == index + 1;
                    if (ImGui::Selectable(mapVehicleAppearances_[index].name.c_str(), selected)) {
                        selectedMapAppearanceIndex_ = index + 1;
                    }
                    if (selected) {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }

            const auto depotLabel = [&](const openbus::config::VehicleDepot& depot) {
                std::filesystem::path relativePath =
                    depot.path.lexically_relative(vehiclesDirectory_);
                if (relativePath.empty()) {
                    relativePath = depot.path;
                }
                return depot.name + " (" + pathToUtf8(relativePath) + ")";
            };
            std::string currentDepot = "Auto-match selected bus and map";
            if (mapHofSelectionMode_ == MapHofSelectionMode::None) {
                currentDepot = "No HOF";
            } else if (mapHofSelectionMode_ == MapHofSelectionMode::Manual &&
                       selectedMapDepotIndex_ < vehicleDepotCatalog_.size()) {
                currentDepot = depotLabel(vehicleDepotCatalog_[selectedMapDepotIndex_]);
            } else if (autoMapDepotStandardMatch_ && autoMapDepotIndex_ &&
                       *autoMapDepotIndex_ < vehicleDepotCatalog_.size()) {
                currentDepot =
                    "Map default: " + depotLabel(vehicleDepotCatalog_[*autoMapDepotIndex_]);
            } else if (autoMapDepotIndex_ && *autoMapDepotIndex_ < vehicleDepotCatalog_.size()) {
                currentDepot = "Auto: " + depotLabel(vehicleDepotCatalog_[*autoMapDepotIndex_]);
            } else if (autoMapDepotEvaluated_) {
                currentDepot = "Auto: no matching HOF found";
            }
            if (ImGui::BeginCombo("Timetable HOF", currentDepot.c_str())) {
                const bool automaticSelected =
                    mapHofSelectionMode_ == MapHofSelectionMode::Automatic;
                if (ImGui::Selectable("Auto-match selected bus and map", automaticSelected)) {
                    mapHofSelectionMode_ = MapHofSelectionMode::Automatic;
                }
                if (automaticSelected) {
                    ImGui::SetItemDefaultFocus();
                }
                const bool noHofSelected = mapHofSelectionMode_ == MapHofSelectionMode::None;
                if (ImGui::Selectable("None (drive without a HOF)", noHofSelected)) {
                    mapHofSelectionMode_ = MapHofSelectionMode::None;
                }
                if (noHofSelected) {
                    ImGui::SetItemDefaultFocus();
                }
                if (!vehicleDepotCatalog_.empty()) {
                    ImGui::Separator();
                    ImGui::TextDisabled("Choose an HOF from any installed bus");
                }
                for (std::size_t index = 0; index < vehicleDepotCatalog_.size(); ++index) {
                    const bool selected = mapHofSelectionMode_ == MapHofSelectionMode::Manual &&
                                          selectedMapDepotIndex_ == index;
                    const std::string label = depotLabel(vehicleDepotCatalog_[index]);
                    if (ImGui::Selectable(label.c_str(), selected)) {
                        mapHofSelectionMode_ = MapHofSelectionMode::Manual;
                        selectedMapDepotIndex_ = index;
                    }
                    if (selected) {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }
            if (mapHofSelectionMode_ == MapHofSelectionMode::Automatic) {
                if (autoMapDepotIndex_ && *autoMapDepotIndex_ < vehicleDepotCatalog_.size()) {
                    const std::string label = depotLabel(vehicleDepotCatalog_[*autoMapDepotIndex_]);
                    if (autoMapDepotStandardMatch_) {
                        if (passengerNetwork_.routes.empty()) {
                            ImGui::TextWrapped(
                                "Selected %s from the map's [standarddepot] setting; this map "
                                "has no timetable routes to compare.",
                                label.c_str());
                        } else if (autoMapDepotMatchedRouteCount_ == 0) {
                            ImGui::TextWrapped(
                                "Selected %s from the map's [standarddepot] setting, but it "
                                "matches no map timetable routes.",
                                label.c_str());
                        } else {
                            ImGui::TextWrapped(
                                "Selected %s from the map's [standarddepot] setting; it matches "
                                "%zu map timetable routes.",
                                label.c_str(), autoMapDepotMatchedRouteCount_);
                        }
                    } else if (autoMapDepotVehicleMatch_) {
                        if (passengerNetwork_.routes.empty()) {
                            ImGui::TextWrapped(
                                "Auto-selected %s from the selected bus folder; this map has no "
                                "timetable routes to compare.",
                                label.c_str());
                        } else {
                            ImGui::TextWrapped(
                                "Auto-selected %s from the selected bus folder; it matches %zu map "
                                "timetable routes.",
                                label.c_str(), autoMapDepotMatchedRouteCount_);
                        }
                    } else {
                        ImGui::TextWrapped("Auto-selected %s; it matches %zu map timetable routes.",
                                           label.c_str(), autoMapDepotMatchedRouteCount_);
                    }
                } else if (passengerNetwork_.routes.empty()) {
                    ImGui::TextWrapped(
                        "This map has no timetable routes for matching. A unique HOF in the "
                        "selected bus folder is selected automatically; otherwise choose one "
                        "manually.");
                } else if (autoMapDepotEvaluated_) {
                    ImGui::TextWrapped(
                        "No automatic HOF match was found. You can still spawn and drive; select "
                        "an HOF manually if you want scheduled trips.");
                } else {
                    ImGui::TextUnformatted("HOF matching will run after map timetables load.");
                }
            } else if (mapHofSelectionMode_ == MapHofSelectionMode::Manual) {
                ImGui::TextUnformatted("This HOF is used regardless of which bus model you spawn.");
            }

            const std::size_t registrationCount = registrationOptionCount(*mapVehicleConfig_);
            if (registrationCount > 0) {
                selectedMapRegistrationIndex_ =
                    std::min(selectedMapRegistrationIndex_, registrationCount - 1);
                const bool registrationAutomatic = mapVehicleConfig_->registrationAutomatic &&
                                                   !mapVehicleConfig_->registrationFree;
                VehicleConfig registration = *mapVehicleConfig_;
                selectRegistrationAtIndex(registration, selectedMapRegistrationIndex_);
                const auto registrationLabel =
                    [registrationAutomatic](const VehicleConfig& config) {
                        std::string label = config.selectedVehicleNumber;
                        if (!registrationAutomatic && !label.empty() &&
                            !config.selectedRegistration.empty()) {
                            label += " - ";
                        }
                        if (!registrationAutomatic) {
                            label += config.selectedRegistration;
                        }
                        return label.empty() ? std::string("(unnumbered)") : label;
                    };
                const std::string currentRegistration = registrationLabel(registration);
                if (ImGui::BeginCombo(registrationAutomatic ? "Vehicle number"
                                                            : "Number / registration",
                                      currentRegistration.c_str())) {
                    for (std::size_t index = 0; index < registrationCount; ++index) {
                        VehicleConfig option = *mapVehicleConfig_;
                        selectRegistrationAtIndex(option, index);
                        const std::string label = registrationLabel(option);
                        const bool selected = index == selectedMapRegistrationIndex_;
                        if (ImGui::Selectable(label.c_str(), selected)) {
                            selectedMapRegistrationIndex_ = index;
                            copyToInputBuffer(mapRegistrationInput_, option.selectedRegistration);
                            copyToInputBuffer(mapVehicleNumberInput_, option.selectedVehicleNumber);
                            persistMapVehiclePreference();
                        }
                        if (selected) {
                            ImGui::SetItemDefaultFocus();
                        }
                    }
                    ImGui::EndCombo();
                }
            }
            if (mapVehicleConfig_->registrationFree) {
                ImGui::SetNextItemWidth(overrideInputWidth);
                if (ImGui::InputText("Vehicle number override", mapVehicleNumberInput_.data(),
                                     mapVehicleNumberInput_.size())) {
                    persistMapVehiclePreference();
                }
                ImGui::SetNextItemWidth(overrideInputWidth);
                if (ImGui::InputText(registrationCount > 0 ? "Registration override"
                                                           : "Registration",
                                     mapRegistrationInput_.data(), mapRegistrationInput_.size())) {
                    persistMapVehiclePreference();
                }
            } else if (mapVehicleConfig_->registrationAutomatic &&
                       !mapVehicleConfig_->registrationFree) {
                ImGui::Text("Registration: automatic (%s)",
                            mapVehicleConfig_->registrationPrefix.c_str());
            } else if (!mapVehicleConfig_->registrationFree) {
                ImGui::TextUnformatted("Registration: not configured");
            }
        }
        if (!mapVehicleLoadError_.empty()) {
            ImGui::TextWrapped("Unable to load bus options: %s", mapVehicleLoadError_.c_str());
        }
        if (!vehicleRegistrationPreferencesError_.empty()) {
            ImGui::TextWrapped("Vehicle preferences: %s",
                               vehicleRegistrationPreferencesError_.c_str());
        }
        if (!vehicleOdometerPreferencesError_.empty()) {
            ImGui::TextWrapped("Odometer preferences: %s",
                               vehicleOdometerPreferencesError_.c_str());
        }
    }
    ImGui::BeginDisabled(vehicleCatalog_.empty() || !mapVehicleConfig_ ||
                         mapBusVehicle_ != nullptr || playerTramVehicle_ != nullptr ||
                         mapEntryPoints_.empty());
    if (ImGui::Button(mapSpawnInBus_ ? "Spawn and enter bus" : "Spawn bus on foot",
                      openbus::ui::px(220.0F, 36.0F))) {
        spawnBusRequestPending_ = true;
    }
    ImGui::EndDisabled();
    if (!spawnBusError_.empty()) {
        ImGui::TextWrapped("Unable to spawn bus: %s", spawnBusError_.c_str());
    }
    ImGui::Separator();
    ImGui::TextUnformatted("Player tram route operation");
    ImGui::SetNextItemWidth(overrideInputWidth);
    ImGui::InputTextWithHint(
        "Vehicle configuration (.ovh)", "Relative to Vehicles, e.g. Tram\\Model\\vehicle.ovh",
        tramConfigurationPathInput_.data(), tramConfigurationPathInput_.size());
    const bool railNetworkReady =
        mapRenderer_ != nullptr && mapRenderer_->railTrafficLaneNetworkReady();
    if (!railNetworkReady) {
        ImGui::TextUnformatted("This map has no ready rail route network.");
    }
    ImGui::BeginDisabled(!railNetworkReady || playerTramVehicle_ != nullptr ||
                         mapBusVehicle_ != nullptr || playerVehicle_ != nullptr ||
                         tramConfigurationPathInput_[0] == '\0');
    if (ImGui::Button("Spawn tram on rail")) {
        spawnTramRequestPending_ = true;
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndDisabled();
    if (!playerTramError_.empty()) {
        ImGui::TextWrapped("Unable to spawn tram: %s", playerTramError_.c_str());
    }
    ImGui::TextUnformatted(
        "OpenBus route control only; tram drivetrain and OMSI parity are not implemented.");
    ImGui::TextUnformatted(
        "Use the trip panel at the top of the screen to start a scheduled trip.");
    ImGui::TextUnformatted("WASD: walk | Space: jump | F4: toggle mouse look");
    ImGui::TextUnformatted("Press F4 to release the cursor and use this panel.");
    if (ImGui::Button("Close")) {
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}
