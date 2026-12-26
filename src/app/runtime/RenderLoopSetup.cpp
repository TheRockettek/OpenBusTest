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
#include "render/map/MapRenderer.h"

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

void copyToInputBuffer(std::array<char, 256>& buffer, const std::string& value) {
    const std::size_t count = std::min(value.size(), buffer.size() - 1);
    std::copy_n(value.data(), count, buffer.data());
    buffer[count] = '\0';
}

bool pathIsWithinDirectory(const std::filesystem::path& path,
                           const std::filesystem::path& directory) {
    const std::filesystem::path relative =
        path.lexically_normal().lexically_relative(directory.lexically_normal());
    if (relative.empty() || relative.is_absolute()) {
        return false;
    }
    const auto firstComponent = relative.begin();
    return firstComponent != relative.end() && *firstComponent != "..";
}

} // namespace

void RenderLoop::SetNoBusSpawnPoint(const VehiclePlacement& placement) {
    onFootState_ = {placement.position, 0.0, false};
    freeCameraPose_.position = {placement.position[0], placement.position[1],
                                placement.position[2] + 1.7};
    freeCameraPose_.yawRadians = placement.yawDegrees * std::numbers::pi / 180.0;
    freeCameraPose_.pitchRadians = 0.0;
    cameraView_ = 0;
    freeCameraEnabled_ = true;
}

bool RenderLoop::mapBusIsNearby() const {
    if (mapBusVehicle_ == nullptr) {
        return false;
    }
    const double deltaX = onFootState_.feetPosition[0] - mapBusVehicle_->placement.position[0];
    const double deltaY = onFootState_.feetPosition[1] - mapBusVehicle_->placement.position[1];
    return deltaX * deltaX + deltaY * deltaY <= 25.0;
}

void RenderLoop::updateOnFoot(const World& world, double elapsedSeconds) {
    if (playerVehicle_ != nullptr) {
        return;
    }
    const bool focused = glfwGetWindowAttrib(window_, GLFW_FOCUSED) == GLFW_TRUE;
    const bool acceptInput =
        focused && (mouseLookEnabled_ || !imguiEnabled_ || !ImGui::GetIO().WantCaptureKeyboard);
    const auto pressed = [&](int key) {
        return acceptInput && glfwGetKey(window_, key) == GLFW_PRESS;
    };
    if (playerTramVehicle_ != nullptr) {
        const auto control = openbus::map::makeMapRailVehicleControl(
            playerTramDriving_, acceptInput && !pauseMenuOpen_, pressed(GLFW_KEY_W),
            pressed(GLFW_KEY_S));
        updatePlayerTram(control, std::clamp(elapsedSeconds, 0.0, 0.25));
        if (playerTramMotion_) {
            const auto pose = openbus::map::sampleMapRailVehicleMotion(*playerTramMotion_);
            if (pose) {
                constexpr double followDistanceMeters = 4.0;
                onFootState_.feetPosition = pose->position;
                freeCameraPose_.position = {
                    pose->position[0] - std::cos(pose->headingRadians) * followDistanceMeters,
                    pose->position[1] - std::sin(pose->headingRadians) * followDistanceMeters,
                    pose->position[2] + 2.5};
                freeCameraPose_.yawRadians = pose->headingRadians;
            }
        }
        previousJumpKeyState_ = false;
        return;
    }
    const bool jump = pressed(GLFW_KEY_SPACE);
    const double movementSpeedMultiplier =
        pressed(GLFW_KEY_LEFT_SHIFT) || pressed(GLFW_KEY_RIGHT_SHIFT) ? 2.0 : 1.0;
    world.updateOnFoot(
        onFootState_, elapsedSeconds, freeCameraPose_.yawRadians,
        static_cast<double>(pressed(GLFW_KEY_W)) - static_cast<double>(pressed(GLFW_KEY_S)),
        static_cast<double>(pressed(GLFW_KEY_D)) - static_cast<double>(pressed(GLFW_KEY_A)),
        jump && !previousJumpKeyState_, movementSpeedMultiplier);
    previousJumpKeyState_ = jump;
    freeCameraPose_.position = {onFootState_.feetPosition[0], onFootState_.feetPosition[1],
                                onFootState_.feetPosition[2] + 1.7};
}

std::array<double, 3> RenderLoop::streamingPosition(const BusSimulation& simulation) const {
    return playerVehicle_ == nullptr ? onFootState_.feetPosition
                                     : simulation.chassisPose().position;
}

std::optional<SpawnBusRequest> RenderLoop::consumeSpawnBusRequest() {
    if (!spawnBusRequestPending_ || vehicleCatalog_.empty() || !mapVehicleConfig_ ||
        mapBusVehicle_ != nullptr || playerTramVehicle_ != nullptr || mapEntryPoints_.empty()) {
        spawnBusRequestPending_ = false;
        return std::nullopt;
    }
    spawnBusRequestPending_ = false;
    spawnBusError_.clear();
    selectedMapVehicleIndex_ = std::min(selectedMapVehicleIndex_, vehicleCatalog_.size() - 1);
    SpawnBusRequest request;
    request.configurationPath = vehicleCatalog_[selectedMapVehicleIndex_].configurationPath;
    selectedMapSpawnEntryPointIndex_ =
        std::min(selectedMapSpawnEntryPointIndex_, mapEntryPoints_.size() - 1);
    request.placement = mapEntryPoints_[selectedMapSpawnEntryPointIndex_].placement;
    request.spawnInBus = mapSpawnInBus_;
    const auto applyAppearance = [&](const openbus::config::VehicleAppearance& appearance) {
        request.setupOptions.ctcTextureReplacements = appearance.textureReplacements;
        request.setupOptions.appearanceVariableReplacements = appearance.variableReplacements;
        request.setupOptions.appearanceKey =
            appearance.sourcePath.generic_string() + "|" + appearance.name;
    };
    if (selectedMapAppearanceIndex_ > 0) {
        applyAppearance(mapVehicleAppearances_[selectedMapAppearanceIndex_ - 1]);
    } else {
        const std::string defaultAppearance =
            !mapVehicleConfig_->friendlyDefaultPaint.empty()
                ? mapVehicleConfig_->friendlyDefaultPaint
                : vehicleCatalog_[selectedMapVehicleIndex_].defaultAppearance;
        const openbus::config::VehicleAppearance* appearance =
            openbus::config::findVehicleAppearance(mapVehicleAppearances_, defaultAppearance);
        if (appearance != nullptr) {
            applyAppearance(*appearance);
        } else {
            request.setupOptions.appearanceKey = "default";
        }
    }
    const openbus::config::VehicleDepot* depot = nullptr;
    if (mapHofSelectionMode_ == MapHofSelectionMode::Automatic && autoMapDepotIndex_ &&
        *autoMapDepotIndex_ < vehicleDepotCatalog_.size()) {
        depot = &vehicleDepotCatalog_[*autoMapDepotIndex_];
    } else if (mapHofSelectionMode_ == MapHofSelectionMode::Manual &&
               selectedMapDepotIndex_ < vehicleDepotCatalog_.size()) {
        depot = &vehicleDepotCatalog_[selectedMapDepotIndex_];
    }
    if (depot != nullptr) {
        request.setupOptions.depotPath = depot->path;
        request.setupOptions.depotName = depot->name;
    }
    const auto registration = vehicleRegistrationSelectionAtIndex(
        *mapVehicleConfig_, selectedMapRegistrationIndex_, mapVehicleNumberInput_.data(),
        mapRegistrationInput_.data());
    request.setupOptions.vehicleNumber = registration.vehicleNumber;
    request.setupOptions.registration = registration.registration;
    return request;
}

bool RenderLoop::consumeEnterMapBusRequest() {
    const bool requested = enterMapBusRequestPending_;
    enterMapBusRequestPending_ = false;
    return requested;
}

bool RenderLoop::consumeLeaveMapBusRequest() {
    const bool requested = leaveMapBusRequestPending_;
    leaveMapBusRequestPending_ = false;
    if (requested && playerTimetable_.state) {
        gameLog.Warning("Cannot leave the player bus during an active timetable trip.");
        return false;
    }
    return requested;
}

std::optional<VehiclePlacement> RenderLoop::consumeMapBusTeleportRequest() {
    std::optional<VehiclePlacement> request = mapBusTeleportRequestPending_;
    mapBusTeleportRequestPending_.reset();
    if (request && playerTimetable_.state) {
        gameLog.Warning("Cannot teleport the player bus during an active timetable trip.");
        return std::nullopt;
    }
    return request;
}

bool RenderLoop::consumeRemovePlayerBusRequest() {
    const bool requested = removePlayerBusRequestPending_;
    removePlayerBusRequestPending_ = false;
    return requested;
}

std::optional<MapCalendarRequest> RenderLoop::consumeMapCalendarRequest() {
    std::optional<MapCalendarRequest> request = mapCalendarRequestPending_;
    mapCalendarRequestPending_.reset();
    return request;
}

bool RenderLoop::consumeQuitToMenuRequest() {
    const bool requested = quitToMenuRequested_;
    quitToMenuRequested_ = false;
    return requested;
}

void RenderLoop::SetSpawnBusError(std::string error) {
    spawnBusError_ = std::move(error);
}

void RenderLoop::showStartupStatus(const std::string& status) {
    if (shouldClose()) {
        return;
    }
    glfwPollEvents();
    const auto [framebufferWidth, framebufferHeight] = framebufferSize();
    const auto [windowWidth, windowHeight] = windowSize();
    clearUiOnlyFrame(framebufferWidth, framebufferHeight);
    beginUiFrame();
    ImGui::SetNextWindowSize(openbus::ui::windowSize(520.0F, 145.0F), ImGuiCond_Always);
    ImGui::SetNextWindowPos(
        ImVec2(static_cast<float>(windowWidth) * 0.5F, static_cast<float>(windowHeight) * 0.5F),
        ImGuiCond_Always, ImVec2(0.5F, 0.5F));
    ImGui::Begin("OpenBus startup", nullptr,
                 ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove);
    ImGui::TextUnformatted("Preparing your session");
    ImGui::Separator();
    ImGui::TextWrapped("%s", status.c_str());
    ImGui::TextUnformatted("Please wait...");
    ImGui::End();
    presentUiOnlyFrame();
}

void RenderLoop::loadMapVehicleOptions() {
    loadedMapVehicleIndex_ = selectedMapVehicleIndex_;
    mapVehicleConfig_.reset();
    mapVehicleAppearances_.clear();
    mapVehicleLoadError_.clear();
    selectedMapAppearanceIndex_ = 0;
    selectedMapRegistrationIndex_ = 0;
    mapRegistrationInput_.fill('\0');
    mapVehicleNumberInput_.fill('\0');
    try {
        TraceScope vehicleTrace("startup", "startup.loadMapSelectedVehicleConfig");
        const auto& configPath = vehicleCatalog_[selectedMapVehicleIndex_].configurationPath;
        mapVehicleConfig_ = loadVehicleConfig(configPath, VehicleFileKind::Bus, false);
        const ModelConfig modelConfiguration = loadBusModelConfiguration(configPath);
        mapVehicleAppearances_ = openbus::config::discoverVehicleAppearances(
            configPath, vehiclesDirectory_, modelConfiguration.ctcTemplates);
        copyToInputBuffer(mapRegistrationInput_, mapVehicleConfig_->selectedRegistration);
        copyToInputBuffer(mapVehicleNumberInput_, mapVehicleConfig_->selectedVehicleNumber);
        restoreMapVehiclePreference();
    } catch (const std::exception& error) {
        mapVehicleConfig_.reset();
        mapVehicleLoadError_ = error.what();
        gameLog.Error("Unable to load bus '" +
                      pathToUtf8(vehicleCatalog_[selectedMapVehicleIndex_].configurationPath) +
                      "': " + error.what());
    }
    updateAutomaticMapHofSelection();
}

void RenderLoop::updateAutomaticMapHofSelection() {
    TraceScope hofTrace("startup", "startup.autoMatchMapHof");
    autoMapDepotEvaluated_ = true;
    autoMapDepotIndex_.reset();
    autoMapDepotMatchedRouteCount_ = 0;
    autoMapDepotVehicleMatch_ = false;
    autoMapDepotStandardMatch_ = false;
    const std::string standardDepotName =
        mapRenderer_ == nullptr ? std::string{}
                                : mapRenderer_->mapDefinition().metadata.standardDepot;
    if (vehicleDepotCatalog_.empty()) {
        if (!standardDepotName.empty()) {
            gameLog.Warning("Map [standarddepot] '" + standardDepotName +
                            "' cannot be selected because no installed HOF files were found.");
        }
        return;
    }

    std::vector<std::size_t> vehicleDepotIndices;
    if (selectedMapVehicleIndex_ < vehicleCatalog_.size()) {
        const std::filesystem::path vehicleDirectory =
            vehicleCatalog_[selectedMapVehicleIndex_].configurationPath.parent_path();
        for (std::size_t index = 0; index < vehicleDepotCatalog_.size(); ++index) {
            if (pathIsWithinDirectory(vehicleDepotCatalog_[index].path, vehicleDirectory)) {
                vehicleDepotIndices.push_back(index);
            }
        }
    }

    const auto setSelection = [this](const openbus::app::AutomaticVehicleHofSelection& selection) {
        autoMapDepotIndex_ = selection.depotIndex;
        autoMapDepotMatchedRouteCount_ = selection.matchingRouteCount;
        autoMapDepotVehicleMatch_ = selection.selectedForVehicle;
    };

    if (!standardDepotName.empty()) {
        std::vector<openbus::app::MapStandardDepotCandidate> standardDepotCandidates;
        for (std::size_t index = 0; index < vehicleDepotCatalog_.size(); ++index) {
            const openbus::config::VehicleDepot& depot = vehicleDepotCatalog_[index];
            if (!openbus::app::mapStandardDepotNameMatchesHof(standardDepotName, depot.name)) {
                continue;
            }
            try {
                const openbus::config::HofData hof = openbus::config::loadHofData(depot.path);
                const std::size_t matchedRoutes =
                    passengerNetwork_.routes.empty()
                        ? 0
                        : openbus::app::matchingPlayerTimetableRouteCount(passengerNetwork_.routes,
                                                                          hof);
                const bool selectedForVehicle =
                    std::find(vehicleDepotIndices.begin(), vehicleDepotIndices.end(), index) !=
                    vehicleDepotIndices.end();
                standardDepotCandidates.push_back(
                    {index, depot.name, matchedRoutes, selectedForVehicle});
            } catch (const std::exception& error) {
                gameLog.Warning("Skipping configured standard-depot HOF '" +
                                pathToUtf8(depot.path) + "': " + error.what());
            }
        }
        const openbus::app::MapStandardDepotSelection standardSelection =
            openbus::app::selectMapStandardDepotHof(standardDepotName, standardDepotCandidates);
        if (standardSelection.depotIndex) {
            autoMapDepotIndex_ = standardSelection.depotIndex;
            autoMapDepotMatchedRouteCount_ = standardSelection.matchingRouteCount;
            autoMapDepotVehicleMatch_ = standardSelection.selectedForVehicle;
            autoMapDepotStandardMatch_ = true;
            gameLog.Log("Selected HOF '" +
                        vehicleDepotCatalog_[*standardSelection.depotIndex].name +
                        "' from map [standarddepot] '" + standardDepotName +
                        "'; matching timetable routes=" +
                        std::to_string(standardSelection.matchingRouteCount) + ".");
            return;
        }
        if (standardDepotCandidates.empty()) {
            gameLog.Warning(
                "Map [standarddepot] '" + standardDepotName +
                "' did not match a usable installed HOF; using automatic HOF matching.");
        } else if (standardSelection.ambiguous) {
            gameLog.Warning("Map [standarddepot] '" + standardDepotName +
                            "' matches multiple installed HOFs without a unique selection; "
                            "using automatic HOF matching.");
        }
    }

    std::optional<std::size_t> failedVehicleDepotIndex;
    if (vehicleDepotIndices.size() == 1) {
        const std::size_t index = vehicleDepotIndices.front();
        try {
            openbus::config::HofData hof;
            {
                TraceScope loadTrace("startup", "startup.autoMatchMapHof.loadHof");
                hof = openbus::config::loadHofData(vehicleDepotCatalog_[index].path);
            }
            const std::size_t matchedRoutes = passengerNetwork_.routes.empty()
                                                  ? 0
                                                  : openbus::app::matchingPlayerTimetableRouteCount(
                                                        passengerNetwork_.routes, hof);
            setSelection(
                openbus::app::selectAutomaticVehicleHof({{index, matchedRoutes}}, std::nullopt));
            return;
        } catch (const std::exception& error) {
            gameLog.Warning("Skipping HOF during map auto-matching '" +
                            pathToUtf8(vehicleDepotCatalog_[index].path) + "': " + error.what());
            failedVehicleDepotIndex = index;
            if (passengerNetwork_.routes.empty()) {
                return;
            }
        }
    }

    if (passengerNetwork_.routes.empty()) {
        return;
    }

    std::vector<openbus::app::AutomaticVehicleHofCandidate> vehicleCandidates;
    std::optional<openbus::app::AutomaticVehicleHofCandidate> mapCandidate;
    for (std::size_t index = 0; index < vehicleDepotCatalog_.size(); ++index) {
        if (failedVehicleDepotIndex == index) {
            continue;
        }
        const openbus::config::VehicleDepot& depot = vehicleDepotCatalog_[index];
        try {
            openbus::config::HofData hof;
            {
                TraceScope loadTrace("startup", "startup.autoMatchMapHof.loadHof");
                hof = openbus::config::loadHofData(depot.path);
            }
            TraceScope matchTrace("startup", "startup.autoMatchMapHof.matchRoutes");
            const std::size_t matchedRoutes =
                openbus::app::matchingPlayerTimetableRouteCount(passengerNetwork_.routes, hof);
            if (matchedRoutes > 0 &&
                (!mapCandidate || matchedRoutes > mapCandidate->matchingRouteCount)) {
                mapCandidate = openbus::app::AutomaticVehicleHofCandidate{index, matchedRoutes};
            }
            if (std::find(vehicleDepotIndices.begin(), vehicleDepotIndices.end(), index) !=
                vehicleDepotIndices.end()) {
                vehicleCandidates.push_back({index, matchedRoutes});
            }
        } catch (const std::exception& error) {
            gameLog.Warning("Skipping HOF during map auto-matching '" + pathToUtf8(depot.path) +
                            "': " + error.what());
        }
    }
    setSelection(openbus::app::selectAutomaticVehicleHof(vehicleCandidates, mapCandidate));
}

void RenderLoop::restoreMapVehiclePreference() {
    const std::string key = openbus::app::vehicleRegistrationPreferenceKey(
        vehicleCatalog_[selectedMapVehicleIndex_].configurationPath);
    const auto saved = vehicleRegistrationPreferences_.find(key);
    if (saved == vehicleRegistrationPreferences_.end()) {
        return;
    }

    const std::size_t count = registrationOptionCount(*mapVehicleConfig_);
    for (std::size_t index = 0; index < count; ++index) {
        VehicleConfig option = *mapVehicleConfig_;
        selectRegistrationAtIndex(option, index);
        if (option.selectedVehicleNumber == saved->second.vehicleNumber &&
            option.selectedRegistration == saved->second.registration) {
            selectedMapRegistrationIndex_ = index;
            break;
        }
    }
    if (mapVehicleConfig_->registrationFree) {
        copyToInputBuffer(mapVehicleNumberInput_, saved->second.vehicleNumber);
        copyToInputBuffer(mapRegistrationInput_, saved->second.registration);
    }
}

void RenderLoop::persistMapVehiclePreference() {
    if (!vehicleRegistrationPreferencesLoaded_ || !mapVehicleConfig_) {
        return;
    }

    openbus::app::VehicleRegistrationPreference preference;
    const std::size_t count = registrationOptionCount(*mapVehicleConfig_);
    if (count > 0) {
        VehicleConfig selected = *mapVehicleConfig_;
        selectRegistrationAtIndex(selected, std::min(selectedMapRegistrationIndex_, count - 1));
        preference.vehicleNumber = selected.selectedVehicleNumber;
        preference.registration = selected.selectedRegistration;
    }
    if (mapVehicleConfig_->registrationFree) {
        preference.vehicleNumber = mapVehicleNumberInput_.data();
        preference.registration = mapRegistrationInput_.data();
    } else if (count == 0) {
        return;
    }

    const std::string key = openbus::app::vehicleRegistrationPreferenceKey(
        vehicleCatalog_[selectedMapVehicleIndex_].configurationPath);
    vehicleRegistrationPreferences_[key] = std::move(preference);
    try {
        openbus::app::saveVehicleRegistrationPreferences(vehicleRegistrationPreferencesPath_,
                                                         vehicleRegistrationPreferences_);
        vehicleRegistrationPreferencesError_.clear();
    } catch (const std::exception& error) {
        vehicleRegistrationPreferencesError_ = error.what();
        gameLog.Error("Vehicle registration preferences were not saved: " +
                      vehicleRegistrationPreferencesError_);
    }
}
