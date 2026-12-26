// Vehicle/map coordination and frame accessors.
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

void RenderLoop::persistPlayerOdometer(bool force) {
    if (playerVehicle_ == nullptr || !vehicleOdometerPreferencesLoaded_ ||
        playerVehicle_->setupOptions.vehicleConfigurationPath.empty()) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    if (!force && now - lastOdometerPreferenceSave_ < std::chrono::seconds(30)) {
        return;
    }
    lastOdometerPreferenceSave_ = now;

    try {
        openbus::app::setVehicleOdometerReading(
            vehicleOdometerPreferences_, vehicleOdometerMode_,
            playerVehicle_->setupOptions.vehicleConfigurationPath,
            playerVehicle_->odometerInitialKilometres, playerVehicle_->odometerMetres);
        openbus::app::saveVehicleOdometerPreferences(vehicleOdometerPreferencesPath_,
                                                     vehicleOdometerPreferences_);
        vehicleOdometerPreferencesError_.clear();
    } catch (const std::exception& error) {
        vehicleOdometerPreferencesError_ = error.what();
        gameLog.Warning("Vehicle odometer preferences were not saved: " +
                        vehicleOdometerPreferencesError_);
    }
}

openbus::app::BusOverrideIdentity RenderLoop::busOverrideIdentity(const Vehicle& vehicle) const {
    openbus::app::BusOverrideIdentity identity;
    if (vehicle.sharedDefinition) {
        if (!vehicle.sharedDefinition->modelConfigPath.empty()) {
            identity.modelKey =
                openbus::app::busOverridePathKey(vehicle.sharedDefinition->modelConfigPath);
        }
        if (!vehicle.sharedDefinition->vehicleConfiguration.sourcePath.empty()) {
            identity.busConfigurationKey = openbus::app::busOverridePathKey(
                vehicle.sharedDefinition->vehicleConfiguration.sourcePath);
        }
    }
    identity.appearanceKey = vehicle.setupOptions.appearanceKey;
    return identity;
}

void RenderLoop::applyBusOverrideCameras(const openbus::app::BusOverrideRecord& record) {
    defaultFieldOfViewDegrees_ = openbus::app::DEFAULT_FIELD_OF_VIEW;
    minimumFieldOfViewDegrees_ = openbus::app::MIN_FIELD_OF_VIEW;
    maximumFieldOfViewDegrees_ = openbus::app::MAX_FIELD_OF_VIEW;
    if (record.fieldOfView.defaultDegrees) {
        defaultFieldOfViewDegrees_ = *record.fieldOfView.defaultDegrees;
    }
    if (record.fieldOfView.minimumDegrees) {
        minimumFieldOfViewDegrees_ = *record.fieldOfView.minimumDegrees;
    }
    if (record.fieldOfView.maximumDegrees) {
        maximumFieldOfViewDegrees_ = *record.fieldOfView.maximumDegrees;
    }
    for (std::size_t index = 0; index < vehicleCameras_.size(); ++index) {
        const VehicleCamera& baseCamera = vehicleCameras_[index];
        const auto found = record.cameras.find(
            openbus::app::busOverrideCameraId(baseCamera, index, vehicleCameras_));
        if (found == record.cameras.end()) {
            continue;
        }
        VehicleCamera& camera = vehicleCameras_[index];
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

void RenderLoop::applyCurrentBusOverrides() {
    if (playerVehicle_ == nullptr || !playerVehicle_->sharedDefinition) {
        return;
    }
    const openbus::app::BusOverrideIdentity identity = busOverrideIdentity(*playerVehicle_);
    const openbus::app::BusOverrideRecord* record =
        openbus::app::findBusOverride(busOverrides_, identity);
    if (record != nullptr) {
        playerVehicle_->applyBusOverrides(*record);
        playerVehicle_->setupOptions.busOverride =
            std::make_shared<const openbus::app::BusOverrideRecord>(*record);
    } else {
        playerVehicle_->applyBusOverrides({});
        playerVehicle_->setupOptions.busOverride.reset();
    }

    playerVehicle_->temporaryBusLightEnabled.clear();
    const std::string previewPrefix = std::to_string(playerVehicle_->motionObjectId) + "|";
    for (const auto& [key, enabled] : temporaryBusLightEnabled_) {
        if (key.rfind(previewPrefix, 0) == 0) {
            playerVehicle_->temporaryBusLightEnabled.emplace(key.substr(previewPrefix.size()),
                                                             enabled);
        }
    }

    vehicleCameras_.clear();
    const auto& cameras = playerVehicle_->sharedDefinition->vehicleConfiguration.cameras;
    for (const VehicleCamera& camera : cameras) {
        if (camera.kind == VehicleCameraKind::Driver ||
            camera.kind == VehicleCameraKind::Passenger ||
            camera.kind == VehicleCameraKind::Reflexion ||
            camera.kind == VehicleCameraKind::Reflexion2) {
            vehicleCameras_.push_back(camera);
        }
    }
    defaultFieldOfViewDegrees_ = openbus::app::DEFAULT_FIELD_OF_VIEW;
    minimumFieldOfViewDegrees_ = openbus::app::MIN_FIELD_OF_VIEW;
    maximumFieldOfViewDegrees_ = openbus::app::MAX_FIELD_OF_VIEW;
    if (record != nullptr) {
        applyBusOverrideCameras(*record);
    }
}

void RenderLoop::saveBusOverridesDraft() {
    if (!busOverridesLoaded_) {
        throw std::runtime_error(
            "Bus Overrides cannot be saved because the settings file did not load");
    }
    openbus::app::saveBusOverrides(busOverridesPath_, busOverrides_);
    savedBusOverrides_ = busOverrides_;
    busOverridesDirty_ = false;
    busOverridesStatus_ = "Bus Overrides saved.";
    busOverridesStatusIsError_ = false;
}

void RenderLoop::revertBusOverridesDraft() {
    if (!busOverridesLoaded_) {
        throw std::runtime_error(
            "Bus Overrides cannot be reverted because the settings file did not load");
    }
    busOverrides_ = savedBusOverrides_;
    busOverridesDirty_ = false;
    applyCurrentBusOverrides();
    busOverridesStatus_ = "Unsaved Bus Overrides reverted.";
    busOverridesStatusIsError_ = false;
}

void RenderLoop::openBusOverridesEditor() {
    if (!busOverridesEditorOpen_) {
        busOverridesPreviousFreeCameraEnabled_ = freeCameraEnabled_;
        busOverridesPreviousFreeCameraPose_ = freeCameraPose_;
        busOverridesPreviousCameraView_ = cameraView_;
        busOverridesCameraStateSaved_ = true;
    }
    busOverridesEditorOpen_ = true;
    pauseMenuOpen_ = false;
    setPausedState(true);
}

void RenderLoop::closeBusOverridesEditor(bool resumeGame) {
    busOverridesEditorOpen_ = false;
    busOverridesWorldGizmoPositionValid_ = false;
    busOverridesWorldGizmoDragging_ = false;
    busOverridesWorldGizmoDragMode_ = -1;
    busOverridesWorldGizmoDragAxis_ = -1;
    busOverridesWorldGizmoItem_.clear();
    if (busOverridesCameraStateSaved_) {
        freeCameraEnabled_ = busOverridesPreviousFreeCameraEnabled_;
        freeCameraPose_ = busOverridesPreviousFreeCameraPose_;
        cameraView_ = busOverridesPreviousCameraView_;
        busOverridesCameraStateSaved_ = false;
    }
    pauseMenuOpen_ = !resumeGame;
    setPausedState(!resumeGame);
}
void RenderLoop::SetWeather(int precipitationType, double precipitationRate) {
    simulationState_.sharedVariables().setPrecipitation(precipitationType, precipitationRate);
}

void RenderLoop::SetWeather(int precipitationType, double precipitationRate,
                            double temperatureCelsius, double absoluteHumidityGramsPerCubicMeter) {
    simulationState_.sharedVariables().setWeather(precipitationType, precipitationRate,
                                                  temperatureCelsius,
                                                  absoluteHumidityGramsPerCubicMeter);
}

void RenderLoop::SetWeather(const openbus::WeatherState& weather) {
    simulationState_.sharedVariables().setWeather(weather);
}

void RenderLoop::TransitionWeather(const openbus::WeatherState& weather) {
    simulationState_.sharedVariables().transitionWeather(weather);
}

openbus::WeatherState RenderLoop::currentWeather() const {
    return simulationState_.sharedVariables().weather();
}

std::size_t RenderLoop::passengerRouteCount() const noexcept {
    return passengerNetwork_.routes.size();
}

std::size_t RenderLoop::waitingPassengerCount() const noexcept {
    std::size_t count = 0;
    for (const auto& [stopId, waitingCount] : passengerNetwork_.queues) {
        static_cast<void>(stopId);
        count += waitingCount;
    }
    return count;
}

std::size_t RenderLoop::playerTimetableLineCount() const noexcept {
    return playerTimetableCatalog_.lines.size();
}

std::size_t RenderLoop::playerTimetableCourseCount() const noexcept {
    std::size_t count = 0;
    for (const auto& line : playerTimetableCatalog_.lines) {
        count += line.courses.size();
    }
    return count;
}

std::size_t RenderLoop::playerTimetableTripCount() const noexcept {
    std::size_t count = 0;
    for (const auto& line : playerTimetableCatalog_.lines) {
        for (const auto& course : line.courses) {
            count += course.trips.size();
        }
    }
    return count;
}

std::string RenderLoop::selectedPlayerTimetableLine() const {
    return selectedPlayerLineName_;
}

std::vector<openbus::app::PlayerTimetableCatalogLine> RenderLoop::playerTimetableCatalog() const {
    return playerTimetableCatalog_.lines;
}

bool RenderLoop::selectDriverViewForControl(int driverViewIndex) {
    return selectDriverCameraView(driverViewIndex);
}

void RenderLoop::setPausedForControl(bool paused) {
    setPausedState(paused);
}

void RenderLoop::setPlayerControlsForControl(double steering, double throttle, double brake) {
    if (playerVehicle_ == nullptr) {
        throw std::runtime_error("player controls require an occupied player bus");
    }
    if (!std::isfinite(steering) || steering < -1.0 || steering > 1.0 || !std::isfinite(throttle) ||
        throttle < 0.0 || throttle > 1.0 || !std::isfinite(brake) || brake < 0.0 || brake > 1.0) {
        throw std::invalid_argument(
            "player controls require steering in [-1, 1] and throttle/brake in [0, 1]");
    }
    playerControlInputOverride_ = RenderBenchmarkInput{throttle, steering, brake};
}

void RenderLoop::releasePlayerControlsForControl() {
    playerControlInputOverride_.reset();
}

void RenderLoop::setPlayerEngineKeyForControl(bool pressed) {
    if (playerVehicle_ == nullptr || !playerVehicle_->scripts) {
        throw std::runtime_error("player engine key requires an occupied player bus");
    }
    if (playerEngineKeyPressedForControl_ == pressed) {
        return;
    }
    if (pressed && paused_) {
        throw std::runtime_error("player engine key cannot be pressed while simulation is paused");
    }
    playerVehicle_->scripts->invokeKeyBinding("kw_m_enginestart", pressed, false);
    playerEngineKeyPressedForControl_ = pressed;
}

void RenderLoop::togglePlayerCockpitKeyForControl() {
    if (playerVehicle_ == nullptr || !playerVehicle_->scripts) {
        throw std::runtime_error("player cockpit key requires an occupied player bus");
    }
    if (paused_) {
        throw std::runtime_error("player cockpit key cannot be toggled while simulation is paused");
    }
    constexpr char eventName[] = "cp_batterietrennschalter_toggle";
    if (!playerVehicle_->scripts->hasScriptEntryPoint("trigger_cp_batterietrennschalter_toggle")) {
        throw std::runtime_error("player bus does not define the fixed cockpit-key toggle event");
    }
    playerVehicle_->scripts->invokeMouseEvent(eventName);
}

void RenderLoop::selectPlayerTimetableForControl(const std::string& line, std::size_t courseIndex,
                                                 std::size_t tripIndex) {
    if (playerVehicle_ == nullptr || !playerVehicle_->scripts) {
        throw std::runtime_error("player timetable selection requires an occupied player bus");
    }
    RefreshPlayerTimetableCatalog();
    const auto matchingLines = std::ranges::count_if(
        playerTimetableCatalog_.lines, [&](const openbus::app::PlayerTimetableCatalogLine& option) {
            return option.name == line;
        });
    if (matchingLines != 1) {
        throw std::runtime_error(
            "requested line is unavailable or ambiguous for the current map schedules and bus HOF");
    }
    const auto lineIt = std::ranges::find(playerTimetableCatalog_.lines, line,
                                          &openbus::app::PlayerTimetableCatalogLine::name);
    if (lineIt == playerTimetableCatalog_.lines.end())
        throw std::logic_error("validated player timetable line disappeared");
    const auto matchingCourses = std::ranges::count_if(
        lineIt->courses, [courseIndex](const openbus::app::PlayerTimetableCatalogCourse& option) {
            return option.courseIndex == courseIndex;
        });
    if (matchingCourses != 1) {
        throw std::runtime_error(
            "requested course is unavailable or ambiguous for the selected timetable line");
    }
    const auto courseIt = std::ranges::find(
        lineIt->courses, courseIndex, &openbus::app::PlayerTimetableCatalogCourse::courseIndex);
    if (courseIt == lineIt->courses.end())
        throw std::logic_error("validated player timetable course disappeared");
    const auto tripIt = std::ranges::find(courseIt->trips, tripIndex,
                                          &openbus::app::PlayerTimetableCatalogTrip::tripIndex);
    if (tripIt == courseIt->trips.end()) {
        throw std::runtime_error("requested trip is unavailable for the selected timetable course");
    }
    const auto matchingTrips = std::ranges::count_if(
        courseIt->trips, [tripIndex](const openbus::app::PlayerTimetableCatalogTrip& trip) {
            return trip.tripIndex == tripIndex;
        });
    if (matchingTrips != 1) {
        throw std::runtime_error("requested timetable trip selection is ambiguous");
    }
    SetPlayerTimetableSelection(
        SpawnBusRequest::TimetableSelection{tripIt->routeIndex, courseIndex, tripIndex, 0, false});
}

void RenderLoop::EnableMetarRefresh(const std::string& station,
                                    const openbus::WeatherState& initialWeather) {
    weatherSelection_.enableMetarRefresh(station, initialWeather);
}

void RenderLoop::SetAutoClutch(bool enabled) {
    simulationState_.sharedVariables().setAutoClutch(enabled);
}

void RenderLoop::SetSunAltitude(double altitudeDegrees) {
    simulationState_.sharedVariables().setSunAltitude(altitudeDegrees);
}

void RenderLoop::ConfigureDayNight(double latitudeDegrees) {
    simulationState_.sharedVariables().configureDayNight(latitudeDegrees);
}

void RenderLoop::SetMapGeoAnchor(const std::optional<openbus::MapGeoAnchor>& anchor) {
    weatherStationPicker_.autoLocation =
        anchor ? std::optional<openbus::GeoCoordinate>(anchor->coordinate) : std::nullopt;
    weatherStationPicker_.autoLocationSource = anchor ? anchor->source : std::string{};
    weatherStationPicker_.autoDistanceKilometres.reset();
}

void RenderLoop::SetPlayerVehicle(Vehicle* model) {
    const bool changedVehicle = model != playerVehicle_;
    if (changedVehicle) {
        if (playerEngineKeyPressedForControl_ && playerVehicle_ != nullptr &&
            playerVehicle_->scripts) {
            playerVehicle_->scripts->invokeKeyBinding("kw_m_enginestart", false, false);
        }
        playerEngineKeyPressedForControl_ = false;
        playerControlInputOverride_.reset();
        persistPlayerOdometer(true);
        if (model != nullptr) {
            if (!model->setupOptions.vehicleConfigurationPath.empty()) {
                model->odometerMetres = openbus::app::vehicleOdometerReading(
                    vehicleOdometerPreferences_, vehicleOdometerMode_,
                    model->setupOptions.vehicleConfigurationPath, model->odometerInitialKilometres);
            }
            model->odometerPositionInitialized = false;
        }
    }
    playerTimetableCatalog_.invalidate();
    playerVehicle_ = model;
    if (playerVehicle_ != nullptr) {
        if (changedVehicle) {
            applyCurrentBusOverrides();
            const int standardDriverCamera =
                playerVehicle_->sharedDefinition->vehicleConfiguration.standardDriverCamera;
            int driverIndex = 0;
            int selectedCamera = -1;
            for (std::size_t index = 0; index < vehicleCameras_.size(); ++index) {
                if (vehicleCameras_[index].kind != VehicleCameraKind::Driver) {
                    continue;
                }
                if (driverIndex == standardDriverCamera) {
                    selectedCamera = static_cast<int>(index);
                    break;
                }
                ++driverIndex;
            }
            cameraView_ =
                selectedCamera >= 0 ? selectedCamera + 1 : (vehicleCameras_.empty() ? 0 : 1);
            reflectionReferenceCamera_ = selectedCamera;
            for (std::size_t index = 0;
                 reflectionReferenceCamera_ < 0 && index < vehicleCameras_.size(); ++index) {
                if (vehicleCameras_[index].kind == VehicleCameraKind::Driver) {
                    reflectionReferenceCamera_ = static_cast<int>(index);
                }
            }
        }
        mapBusVehicle_ = playerVehicle_;
        playerPassengerServiceEnabled_ = true;
        freeCameraEnabled_ = false;
        if (mouseLookEnabled_) {
            glfwSetInputMode(window_, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
            glfwGetCursorPos(window_, &previousCursorX_, &previousCursorY_);
        }
        playerVehicle_->initializePlayerSystems();
    } else if (changedVehicle) {
        vehicleCameras_.clear();
        defaultFieldOfViewDegrees_ = openbus::app::DEFAULT_FIELD_OF_VIEW;
        minimumFieldOfViewDegrees_ = openbus::app::MIN_FIELD_OF_VIEW;
        maximumFieldOfViewDegrees_ = openbus::app::MAX_FIELD_OF_VIEW;
    }
}

void RenderLoop::SetParkedPlayerBus(Vehicle* vehicle) {
    if (vehicle == nullptr || playerVehicle_ != nullptr) {
        throw std::invalid_argument("A parked player bus requires an unoccupied vehicle");
    }
    mapBusVehicle_ = vehicle;
}

void RenderLoop::RemovePlayerVehicle() {
    Vehicle* removedVehicle = mapBusVehicle_ != nullptr ? mapBusVehicle_ : playerVehicle_;
    if (removedVehicle == nullptr) {
        return;
    }

    SetPlayerTimetableSelection(std::nullopt);
    SetPlayerVehicle(nullptr);
    mapBusVehicle_ = nullptr;
    mouseControlEnabled_ = false;
    mouseLookEnabled_ = false;
    glfwSetInputMode(window_, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    glfwSetCursor(window_, nullptr);
    vehicles_.erase(std::remove_if(vehicles_.begin(), vehicles_.end(),
                                   [removedVehicle](const std::unique_ptr<Vehicle>& vehicle) {
                                       return vehicle.get() == removedVehicle;
                                   }),
                    vehicles_.end());
    vehicleCameras_.clear();
    trafficReflectionViewsByIndex_.clear();
    trafficReflectionCameraViews_.clear();
    vehicleScheduleViews_.clear();
    vehicleTicketSellingViews_.clear();
    cameraView_ = 0;
    pauseMenuOpen_ = false;
    setPausedState(false);
}

void RenderLoop::ResetForStartupMenu() {
    invalidateTemporalHistory();
    weatherSelection_.discardPending();
    weatherUiMessage_.clear();
    weatherUiError_ = false;
    if (playerTimetable_.state) {
        SetPlayerTimetableSelection(std::nullopt);
    }
    clearPlayerTripAiPolicy();
    trafficFleet_.worker.reset();
    trafficFleet_.vehicles.clear();
    trafficFleet_ = {};
    controlCablePairingWarningsLogged_.clear();
    mapTrafficDriverWarningsLogged_.clear();
    SetPlayerVehicle(nullptr);
    playerTramVehicle_ = nullptr;
    playerTramMotion_.reset();
    playerTramConfiguration_.reset();
    playerTramDriving_ = false;
    playerTramError_.clear();
    tramConfigurationPathInput_.fill('\0');
    railTrafficTrains_.clear();
    pendingRailTrainAssetPaths_.clear();
    railTrafficRegistrationPending_ = false;
    vehicles_.clear();
    humanTrafficActors_.clear();
    alightedPassengers_.clear();
    scheduledPassengerHumanModels_.clear();
    scheduledPassengerHumanAges_.clear();
    scheduledPassengerHumanMassesKg_.clear();
    passengerTicketPack_ = {};
    passengerCurrency_ = {};
    passengerCoinAnimations_.clear();
    observedPassengerCoinCounts_.clear();
    diligentHumanRenderSources_.clear();
    diligentHumanBoundingRadii_.clear();
    passengerNetwork_ = {};
    passengerTimetableCourses_.clear();
    playerTimetableCatalog_.invalidate();
    playerTimetableMapKeys_.clear();
    playerTimetableMapPath_.clear();
    playerTimetable_.state.reset();
    authoredPassengerPositions_.clear();
    authoredPassengerQueueCounts_.clear();
    reportedPassengerAreaStops_.clear();
    reportedPassengerJourneyStops_.clear();
    reportedPassengerPedestrianStops_.clear();
    reportedPassengerHandoffStops_.clear();
    reportedPassengerDriftStops_.clear();
    passengerPedestrianPaths_.clear();
    passengerApproachProgress_.clear();
    passengerQueueApproachProgress_.clear();
    passengerPedestrianQueuePositions_.clear();
    passengerPedestrianQueuePositionsPrepared_ = false;
    passengerHeldQueuePositions_.clear();
    passengerRenderedQueuePositions_.clear();
    reportedPassengerTicketStops_.clear();
    playerPassengerStopLatch_.reset();
    playerPassengerStopLatchRouteIndex_.reset();
    playerPassengerStopLatchIndex_.reset();
    activePlayerPassengerStop_.reset();
    activePlayerPassengerStopRouteIndex_.reset();
    activePlayerPassengerStopIndex_.reset();
    playerPassengerServiceRouteIndex_.reset();
    playerPassengerServiceNextStopIndex_ = 0;
    playerTimetableStopVisitLatch_.reset();
    ++playerPassengerServiceGeneration_;
    diligentMapSceneryUpdateCache_.reset();
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    diligentDirectionalShadowCameras_.reset();
    diligentDirectionalShadowActiveCameras_.reset();
    diligentDirectionalShadowRefresh_.reset();
    diligentDirectionalShadowUsesMoon_ = false;
    diligentDirectionalShadowLastUpdateFrame_ = 0;
#endif
    mapRenderer_.reset();
    initialSceneryLoadingScreenPending_ = false;
    diligentHumanRenderSources_.clear();
    diligentHumanBoundingRadii_.clear();
    vehicleCameras_.clear();
    trafficReflectionViewsByIndex_.clear();
    trafficReflectionCameraViews_.clear();
    vehicleScheduleViews_.clear();
    vehicleTicketSellingViews_.clear();
    mouseControlEnabled_ = false;
    mouseLookEnabled_ = false;
    freeCameraEnabled_ = false;
    collisionDebugOverlay_ = false;
    tileBoundaryDebugOverlay_ = false;
    trafficSplineDebugOverlay_ = false;
    clickableHoverCacheValid_ = false;
    targetHumanTrafficCount_ = 0;
    authoredPassengerObjectCount_ = 0;
    playerPassengerServiceEnabled_ = true;
    spawnBusRequestPending_ = false;
    spawnTramRequestPending_ = false;
    enterMapBusRequestPending_ = false;
    leaveMapBusRequestPending_ = false;
    mapBusTeleportRequestPending_.reset();
    removePlayerBusRequestPending_ = false;
    openSpawnPopup_ = false;
    openPlayerTimetablePopup_ = false;
    pauseMenuOpen_ = false;
    debugMenuOpen_ = false;
    debugCalendarInitialized_ = false;
    mapCalendarRequestPending_.reset();
    quitToMenuRequested_ = false;
    calendarElapsedSeconds_ = 0.0;
    hasPreviousCalendarSimulationTime_ = false;
    paused_ = false;
    simulationState_ = SimulationState{};
    mapEntryPoints_.clear();
    selectedMapSpawnEntryPointIndex_ = 0;
    mapSpawnInBus_ = true;
    mapBusVehicle_ = nullptr;
    onFootState_ = {};
    freeCameraPose_ = {};
    glfwSetInputMode(window_, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    glfwSetCursor(window_, nullptr);
}

void RenderLoop::SetMap(const openbus::map::MapDefinition& map, std::size_t spawnEntryPointIndex,
                        std::size_t groundTextureIndex, const std::filesystem::path& omsiRoot,
                        bool prepareInitialWindowAsync) {
    TraceScope trace("map", "RenderLoop::SetMap");
    auto& previousMapVariables = simulationState_.sharedVariables();
    for (std::size_t index = 0; index < passengerTicketPack_.tickets.size(); ++index) {
        previousMapVariables.setString("ticket_name_" + std::to_string(index), "");
        previousMapVariables.set("ticket_value_" + std::to_string(index), 0.0F);
    }
    for (std::size_t index = 0; index < passengerCurrency_.coins.size(); ++index) {
        previousMapVariables.set("cash_coin_value_" + std::to_string(index), 0.0F);
        previousMapVariables.setString("cash_coin_model_" + std::to_string(index), "");
    }
    passengerTicketPack_ = {};
    passengerCurrency_ = {};
    passengerCoinAnimations_.clear();
    observedPassengerCoinCounts_.clear();
    passengerApproachProgress_.clear();
    passengerQueueApproachProgress_.clear();
    passengerPedestrianQueuePositions_.clear();
    passengerPedestrianQueuePositionsPrepared_ = false;
    passengerHeldQueuePositions_.clear();
    passengerRenderedQueuePositions_.clear();
    reportedPassengerTicketStops_.clear();
    if (spawnEntryPointIndex >= map.entryPoints.size()) {
        throw std::out_of_range("Selected map spawn entrypoint is outside [entrypoints]");
    }
    weatherPresetRoot_ = omsiRoot;
    weatherPresets_.clear();
    weatherPresetsLoaded_ = false;
    weatherPresetError_.clear();
    mapEntryPoints_ = map.entryPoints;
    selectedMapSpawnEntryPointIndex_ = spawnEntryPointIndex;
    passengerTimetableCourses_.clear();
    playerTimetableCatalog_.invalidate();
    playerTimetableMapPath_ = openbus::pathToUtf8(map.rootPath);
    playerTimetableMapKeys_.clear();
    if (prepareInitialWindowAsync) {
        diligentMapSceneryUpdateCache_.reset();
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
        diligentDirectionalShadowCameras_.reset();
        diligentDirectionalShadowActiveCameras_.reset();
        diligentDirectionalShadowRefresh_.reset();
        diligentDirectionalShadowUsesMoon_ = false;
        diligentDirectionalShadowLastUpdateFrame_ = 0;
#endif
        mapRenderer_.reset();
    }
    if (!mapRenderer_) {
        TraceScope rendererTrace("map", "RenderLoop::SetMap.createMapRenderer");
        authoredPassengerPositions_.clear();
        authoredPassengerQueueCounts_.clear();
        authoredPassengerObjectCount_ = 0;
        reportedPassengerAreaStops_.clear();
        reportedPassengerPedestrianStops_.clear();
        reportedPassengerHandoffStops_.clear();
        reportedPassengerDriftStops_.clear();
        passengerPedestrianPaths_.clear();
        mapRenderer_ = std::make_unique<openbus::rendering::MapRenderer>(
            map, static_cast<std::size_t>(map.entryPoints[spawnEntryPointIndex].tileIndex),
            map.entryPoints[spawnEntryPointIndex].placement.position[0],
            map.entryPoints[spawnEntryPointIndex].placement.position[1], groundTextureIndex,
            omsiRoot, simulationState_, *assetRequestManager_, prepareInitialWindowAsync,
            activeGraphicsPreferences_.mapChunkRadius,
            activeGraphicsPreferences_.sceneryComplexityLimit);
    } else if (!prepareInitialWindowAsync) {
        mapRenderer_->enableScripts();
    }
    mapRenderer_->setActiveTileRadius(activeGraphicsPreferences_.mapChunkRadius);
    mapRenderer_->setShowHelpArrows(activeGraphicsPreferences_.showHelpArrows);
    const auto resolveMapAsset =
        [&](const std::string& configuredPath,
            std::string_view assetName) -> std::optional<std::filesystem::path> {
        if (configuredPath.empty()) {
            return std::nullopt;
        }
        std::string normalizedPath = configuredPath;
        std::replace(normalizedPath.begin(), normalizedPath.end(), '\\', '/');
        const std::filesystem::path resolvedPath =
            openbus::assets::resolveCaseInsensitivePath(omsiRoot / normalizedPath);
        if (!std::filesystem::is_regular_file(resolvedPath)) {
            gameLog.Warning("Map " + std::string(assetName) +
                            " configuration is missing: " + resolvedPath.generic_string());
            return std::nullopt;
        }
        return resolvedPath;
    };
    auto& globalVariables = simulationState_.sharedVariables();
    if (const auto ticketPackPath = resolveMapAsset(map.metadata.ticketPack, "ticket pack")) {
        TraceScope ticketTrace("map", "RenderLoop::SetMap.loadTicketPack");
        const auto ticketPack = openbus::map::loadMapTicketPackDefinition(*ticketPackPath);
        passengerTicketPack_ = ticketPack;
        for (std::size_t index = 0; index < ticketPack.tickets.size(); ++index) {
            const openbus::map::MapTicketDefinition& ticket = ticketPack.tickets[index];
            globalVariables.setString("ticket_name_" + std::to_string(index), ticket.name);
            globalVariables.set("ticket_value_" + std::to_string(index),
                                static_cast<float>(ticket.value));
        }
        for (const ConfigurationDiagnostic& diagnostic : ticketPack.diagnostics.entries) {
            const bool unsupportedTicketSection =
                diagnostic.message.starts_with("unsupported ticket-pack section");
            gameLog.Log(diagnostic.severity == ConfigurationDiagnostic::Severity::Error
                            ? LogLevel::Error
                            : (unsupportedTicketSection ? LogLevel::Info : LogLevel::Warning),
                        "Map ticket-pack diagnostic line=" + std::to_string(diagnostic.line) +
                            " [" + diagnostic.keyword + "] " + diagnostic.message);
        }
    }
    if (const auto currencyPath = resolveMapAsset(map.metadata.moneySystem, "currency")) {
        const auto currency = openbus::map::loadMapCurrencyDefinition(*currencyPath);
        passengerCurrency_ = currency;
        globalVariables.setString("cash_currency_name", currency.name);
        for (std::size_t index = 0; index < currency.coins.size(); ++index) {
            globalVariables.set("cash_coin_value_" + std::to_string(index),
                                static_cast<float>(currency.coins[index].value));
            globalVariables.setString("cash_coin_model_" + std::to_string(index),
                                      currency.coins[index].modelPath);
        }
        for (const ConfigurationDiagnostic& diagnostic : currency.diagnostics.entries) {
            const bool unsupportedCurrencySection =
                diagnostic.message.starts_with("unsupported currency section");
            gameLog.Log(diagnostic.severity == ConfigurationDiagnostic::Severity::Error
                            ? LogLevel::Error
                            : (unsupportedCurrencySection ? LogLevel::Info : LogLevel::Warning),
                        "Map currency diagnostic line=" + std::to_string(diagnostic.line) + " [" +
                            diagnostic.keyword + "] " + diagnostic.message);
        }
    }
    trafficSplineDebugBuilt_ = false;
    trafficSplineDebugMapRevision_ = 0;
    trafficSplineDebugTiles_.clear();
    ++trafficSplineDebugRevision_;
    initialSceneryLoadingScreenPending_ = true;
}

void RenderLoop::updateMapStreaming(double worldX, double worldY) {
    if (mapRenderer_ != nullptr) {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
        if (auto* diligentRenderer =
                dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get())) {
            mapRenderer_->updateStreaming(worldX, worldY);
            static_cast<void>(openbus::app::updateDiligentMapTiles(*diligentRenderer, *mapRenderer_,
                                                                   worldX, worldY));
            return;
        }
#endif
        mapRenderer_->updateStreaming(worldX, worldY);
    }
}

int RenderLoop::activeMapTileRadius() const noexcept {
    return mapRenderer_ == nullptr ? activeGraphicsPreferences_.mapChunkRadius
                                   : mapRenderer_->activeTileRadius();
}
void RenderLoop::invalidateTemporalHistory() {
    if (framePresenter_ == nullptr) {
        return;
    }
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    diligentMotionHistory_.invalidate();
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error(
            "Diligent temporal invalidation requires the Diligent frame presenter");
    }
    diligentRenderer->invalidateHistory();
#else
    throw std::logic_error("Diligent renderer support is not available in this build");
#endif
}

void RenderLoop::beginUiFrame(bool manageMouseCursor) {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("UI frame requires the Diligent frame presenter");
    }
    diligentRenderer->beginUiFrame(manageMouseCursor);
#else
    static_cast<void>(manageMouseCursor);
    throw std::logic_error("Diligent renderer support is not available in this build");
#endif
}

void RenderLoop::clearUiOnlyFrame(int framebufferWidth, int framebufferHeight) {
    static_cast<void>(framebufferWidth);
    static_cast<void>(framebufferHeight);
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    if (framePresenter_ == nullptr || dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(
                                          framePresenter_.get()) == nullptr) {
        throw std::logic_error("UI clearing requires the Diligent frame presenter");
    }
#else
    throw std::logic_error("Diligent renderer support is not available in this build");
#endif
}

void RenderLoop::presentUiOnlyFrame() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("UI presentation requires the Diligent frame presenter");
    }
    diligentRenderer->endUiOnlyFrame();
#else
    throw std::logic_error("Diligent renderer support is not available in this build");
#endif
}

bool RenderLoop::initialMapWindowReady() const noexcept {
    return mapRenderer_ != nullptr && mapRenderer_->initialWindowReady();
}

void RenderLoop::updateMapPoleStates(const std::vector<MapPoleState>& states) {
    if (mapRenderer_ != nullptr) {
        mapRenderer_->updatePoleStates(states);
    }
}

std::vector<std::pair<int, int>> RenderLoop::activeMapTiles() const {
    if (mapRenderer_ == nullptr) {
        return {};
    }
    return mapRenderer_->activeTileCoordinates();
}

std::vector<std::pair<int, int>> RenderLoop::loadedMapTiles() const {
    return activeMapTiles();
}

bool RenderLoop::shouldClose() const {
    return glfwWindowShouldClose(window_) != 0;
}

void RenderLoop::requestClose() {
    if (window_ != nullptr) {
        glfwSetWindowShouldClose(window_, GLFW_TRUE);
    }
}

std::array<int, 2> RenderLoop::windowSize() const {
    int width = 1;
    int height = 1;
    glfwGetWindowSize(window_, &width, &height);
    return {width, height};
}

std::array<int, 2> RenderLoop::framebufferSize() const {
    return {framebufferWidth_, framebufferHeight_};
}
