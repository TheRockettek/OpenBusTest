// Script ticking and player/physics variable synchronisation.

#include "app/runtime/RenderLoopInternal.h"
#include "app/traffic/MapTrafficWorker.h"
#include "app/vehicle/VehicleControlCables.h"
#include "app/vehicle/PassengerRequestVariables.h"
#include "app/vehicle/VehicleSoundViewpoint.h"
#include "core/Environment.h"
#include "core/PassengerVariables.h"
#include "core/PerfTrace.h"
#include "render/map/MapRenderer.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace {

void logVariableSet(const std::string& scope, const Variables& variables) {
    std::vector<std::string> numericNames;
    numericNames.reserve(variables.numericValues().size());
    for (const auto& [name, value] : variables.numericValues()) {
        (void)value;
        numericNames.push_back(name);
    }
    std::sort(numericNames.begin(), numericNames.end());
    gameLog.Debug(scope + " numeric variables: " + std::to_string(numericNames.size()));
    for (const std::string& name : numericNames) {
        std::ostringstream line;
        line << scope << '.' << name << " = " << std::setprecision(12)
             << variables.numericValues().at(name);
        gameLog.Debug(line.str());
    }

    std::vector<std::string> stringNames;
    stringNames.reserve(variables.stringValues().size());
    for (const auto& [name, value] : variables.stringValues()) {
        (void)value;
        stringNames.push_back(name);
    }
    std::sort(stringNames.begin(), stringNames.end());
    gameLog.Debug(scope + " string variables: " + std::to_string(stringNames.size()));
    for (const std::string& name : stringNames) {
        gameLog.Debug(scope + "." + name + " = " + variables.stringValues().at(name));
    }
}

} // namespace

void RenderLoop::logDiagnosticVariables() const {
    gameLog.Log("Variable dump requested (F9)");
    if (playerVehicle_ != nullptr) {
        logVariableSet("vehicle", playerVehicle_->variables);
    } else {
        gameLog.Log("No player vehicle is available for the variable dump");
    }
    logVariableSet("system", simulationState_.sharedVariables());
}

void RenderLoop::logDrivetrainDiagnosticVariables() const {
    if (playerVehicle_ == nullptr) {
        return;
    }
    static constexpr const char* variableNames[] = {"throttle",
                                                    "steering",
                                                    "steeringangle",
                                                    "brake",
                                                    "velocity",
                                                    "engine_on",
                                                    "engine_injection_on",
                                                    "engine_n",
                                                    "engine_internal_throttle",
                                                    "engine_throttle_injection",
                                                    "engine_m",
                                                    "engine_m_restriction",
                                                    "antrieb_getr_gangwahl",
                                                    "antrieb_getr_aktugang",
                                                    "antrieb_getr_ratio",
                                                    "antrieb_getr_m_an",
                                                    "antrieb_gear_engaged_timer",
                                                    "m_wheel",
                                                    "n_wheel",
                                                    "bremse_feststell",
                                                    "bremse_feststell_sw",
                                                    "bremse_luft",
                                                    "bremse_kompressor",
                                                    "bremse_p_leitung01",
                                                    "bremse_p_leitung02",
                                                    "bremse_p_tank01",
                                                    "bremse_p_tank02",
                                                    "bremse_p_tank03",
                                                    "bremse_ueventil_3",
                                                    "bremse_a_ueventil_3",
                                                    "bremse_a_ueventil_1",
                                                    "bremse_a_ueventil_2",
                                                    "bremse_zieldruck_fba",
                                                    "bremse_p_brzyl_fba",
                                                    "bremse_a_brventil_fba",
                                                    "bremse_p_brzyl_ha",
                                                    "bremse_zieldruck_ha",
                                                    "axle_brakeforce_0_l",
                                                    "axle_brakeforce_0_r",
                                                    "axle_brakeforce_1_l",
                                                    "axle_brakeforce_1_r",
                                                    "axle_brakeforce_actual_0_l",
                                                    "axle_brakeforce_actual_0_r",
                                                    "axle_brakeforce_actual_1_l",
                                                    "axle_brakeforce_actual_1_r"};
    std::ostringstream line;
    line << "Native drivetrain variables" << std::setprecision(7);
    line << " input_steering=" << steering() << " physics_steering=" << physicsSteering();
    for (const char* name : variableNames) {
        line << ' ' << name << '=' << playerVehicle_->variables.get(name);
    }
    gameLog.Debug(line.str());
}

void RenderLoop::updatePlayerVariables(BusSimulation& simulation, double throttle, double steering,
                                       double brake) {
    TraceScope trace("frame", "RenderLoop::updatePlayerVariables");
    soundViewpoint_ =
        isExteriorView() ? RenderViewContext::PlayerExterior : RenderViewContext::PlayerInterior;
    const auto listenerPose = openbus::rendering::cameraPoseFromViewMatrix(
        buildCameraViewMatrix(simulation, simulation.chassisPose()));
    soundEngine_.setListenerPose(listenerPose.position, listenerPose.forward, listenerPose.up);
    const double steeringSmoothingRate = (mouseControlEnabled_ ? steeringSmoothingRate_ : 0.0);
    smoothedSteering_ = openbus::input::smoothSteeringInput(
        smoothedSteering_, steering, std::clamp(frameTimeStep_, 0.0, 0.25), steeringSmoothingRate);
    if (playerVehicle_ != nullptr) {
        playerVehicle_->updateSimulationVariables(simulation, throttle, smoothedSteering_, brake);
    }
    {
        TraceScope soundTrace("audio", "RenderLoop::updatePlayerVariables.listenerGain");
        updateNonPlayerSoundListenerGain();
    }
    if (mapRenderer_ != nullptr) {
        TraceScope trafficActorTrace("traffic", "MapRenderer::updateTrafficActors");
        mapRenderer_->updateTrafficActors(std::clamp(frameTimeStep_, 0.0, 0.25));
    }
    updateTrafficDriving(simulation, std::clamp(frameTimeStep_, 0.0, 0.25));
    updateRailTraffic(std::clamp(frameTimeStep_, 0.0, 0.25));
    {
        TraceScope passengerTrace(
            "passenger", "RenderLoop::updatePlayerVariables.refreshPassengerWaitingPositions");
        refreshPassengerWaitingPositions();
    }
    cancelMovingPlayerPassengerService(simulation);
    TraceScope vehicleSoundTrace("audio", "RenderLoop::updatePlayerVariables.vehicleSounds");
    for (const auto& vehicle : vehicles_) {
        vehicle->soundViewContext = openbus::app::vehicle::resolveVehicleSoundViewpoint(
            vehicle.get() == playerVehicle_, vehicle->usePlayerSoundViewpoint, soundViewpoint_);
        if (vehicle->mapTrafficRouteFinished ||
            (vehicle->followsMapTrafficRoute && !vehicle->mapTrafficTileActive)) {
            vehicle->soundBank.stopAll(soundEngine_);
            vehicle->passengerStepSoundRuntime.reset();
            continue;
        }
        BodyPose pose;
        if (vehicle.get() == playerVehicle_) {
            pose = simulation.chassisPose();
            pose.position = transformLocalPoint(pose, {0.0, 0.0, vehicle->modelOffsetZ});
        } else if (vehicle->odeSimulation != nullptr) {
            pose = vehicle->odeSimulation->chassisPose();
            pose.position = transformLocalPoint(pose, {0.0, 0.0, vehicle->modelOffsetZ});
        } else {
            VehiclePlacement placement =
                vehicle->trafficRenderPlacement.value_or(vehicle->placement);
            if (mapRenderer_ != nullptr && !vehicle->followsMapTrafficRoute) {
                placement.position[2] =
                    mapRenderer_->terrainHeightAt(placement.position[0], placement.position[1])
                        .value_or(placement.position[2]);
            }
            const auto rotation = multiplyMatrix4(
                rotationMatrix(placement.yawDegrees, 0.0, 0.0, 1.0),
                multiplyMatrix4(rotationMatrix(-placement.pitchDegrees, 0.0, 1.0, 0.0),
                                rotationMatrix(placement.rollDegrees, 1.0, 0.0, 0.0)));
            pose.position = makeModelRootPlacement(placement, vehicle->modelOffsetZ).position;
            pose.rotation = {rotation[0], rotation[4], rotation[8], rotation[1], rotation[5],
                             rotation[9], rotation[2], rotation[6], rotation[10]};
            pose.position = transformLocalPoint(pose, {0.0, 0.0, vehicle->modelOffsetZ});
        }
        vehicle->soundBank.setPose(pose);
        if (vehicle->passengers && vehicle->passengerCabinSectionIndex == 0) {
            const auto& passengerState = *vehicle->passengers;
            const auto& service = passengerState.service;
            std::vector<openbus::app::PassengerStepSoundMotion> motions;
            for (const auto& passenger : service.boardingPassengers()) {
                const auto linkIndex = service.boardingPathLinkIndexForSeat(passenger.seatIndex);
                motions.push_back(
                    {passenger.seatIndex, passenger.progress,
                     linkIndex ? passengerState.stepSoundPackForPathLink(*linkIndex) : nullptr});
            }
            if (const auto seatIndex = service.alightingSeatIndex()) {
                const auto linkIndex = service.alightingPathLinkIndex();
                motions.push_back(
                    {*seatIndex, service.alightingProgressForSeat(*seatIndex),
                     linkIndex ? passengerState.stepSoundPackForPathLink(*linkIndex) : nullptr});
            }
            vehicle->passengerStepSoundRuntime.update(soundEngine_, motions, pose.position,
                                                      std::clamp(frameTimeStep_, 0.0, 0.25));
        } else {
            vehicle->passengerStepSoundRuntime.reset();
        }
        vehicle->soundBank.updateActiveSounds(soundEngine_, vehicle->variables,
                                              vehicle->soundViewContext);
    }
    vehicleSoundTrace.finish();
    updatePassengerServiceTraffic(simulation);
    updatePassengerMass(simulation);
    updateScripts();
    simulation.setRoadWeather(simulationState_.sharedVariables().roadWeather());
    updatePassengerCoinAnimations(simulation);
    updateTrafficWheelAnimations();
    if (drivetrainDiagnosticsEnabled_) {
        const double now = glfwGetTime();
        if (lastDrivetrainDiagnosticTime_ < 0.0 || now - lastDrivetrainDiagnosticTime_ >= 1.0) {
            lastDrivetrainDiagnosticTime_ = now;
            logDrivetrainDiagnosticVariables();
        }
    }
}

void RenderLoop::updateNonPlayerSoundListenerGain() {
    const float outsideGain =
        playerVehicle_ != nullptr &&
                soundViewpoint_ == openbus::rendering::ViewpointContext::PlayerInterior
            ? std::clamp(playerVehicle_->variables.get("snd_outsidevol"), 0.0F, 1.0F)
            : 1.0F;
    for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
        if (vehicle.get() != playerVehicle_) {
            vehicle->soundBank.setListenerOutsideGain(outsideGain);
        }
    }
}

void RenderLoop::updatePostPhysicsVariables(BusSimulation& simulation) {
    const double simulationTime = simulation.simulationTime();
    if (hasPreviousCalendarSimulationTime_ && simulationTime >= previousCalendarSimulationTime_) {
        const double elapsed = simulationTime - previousCalendarSimulationTime_;
        calendarElapsedSeconds_ += elapsed * (debugFastMapClock_ ? 60.0 : 1.0);
        simulationState_.sharedVariables().advanceRoadWeather(elapsed);
    }
    previousCalendarSimulationTime_ = simulationTime;
    hasPreviousCalendarSimulationTime_ = true;
    simulationState_.sharedVariables().updateSimulationClock(calendarElapsedSeconds_);
    if (playerVehicle_ != nullptr) {
        playerVehicle_->updateSimulationVariables(
            simulation, playerVehicle_->variables.get("throttle"),
            playerVehicle_->variables.get("steering"), playerVehicle_->variables.get("brake"));
        persistPlayerOdometer();
        if (const std::optional<BusCollisionEvent> collision = simulation.consumeCollisionEvent()) {
            playerVehicle_->variables.set("coll_pos_x", static_cast<float>(collision->position[0]));
            playerVehicle_->variables.set("coll_pos_y", static_cast<float>(collision->position[1]));
            playerVehicle_->variables.set("coll_pos_z", static_cast<float>(collision->position[2]));
            playerVehicle_->variables.set("coll_energy", static_cast<float>(collision->energy));
            if (playerVehicle_->scripts) {
                playerVehicle_->scripts->invokeSystemTrigger("collision");
            }
        }
        updatePlayerPassengerService(simulation);
        playerVehicle_->soundBank.updateAmbient(soundEngine_, playerVehicle_->variables,
                                                soundViewpoint_);
    }

    static const bool forceBenchmarkVehicleSpotlights =
        openbus::rendering::parseEnabledFlag(openbus::getEnvironment("OPENBUS_BENCHMARK")) &&
        openbus::rendering::parseEnabledFlag(
            openbus::getEnvironment("OPENBUS_BENCHMARK_FORCE_VEHICLE_SPOTLIGHTS"));
    if (forceBenchmarkVehicleSpotlights) {
        if (playerVehicle_ == nullptr || playerVehicle_->spotlights.empty()) {
            throw std::runtime_error(
                "Vehicle spotlight benchmark requires spotlight definitions on the player bus");
        }
        std::size_t selectedVehicles = 0;
        for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
            if (vehicle->spotlights.empty() || vehicle->mapTrafficRouteFinished ||
                (vehicle->followsMapTrafficRoute && !vehicle->mapTrafficTileActive)) {
                continue;
            }
            vehicle->variables.set("spot_select", 0.0F);
            ++selectedVehicles;
        }
        static bool overrideLogged = false;
        if (!overrideLogged) {
            gameLog.Log("Benchmark forcing spotlight definition 0 for " +
                        std::to_string(selectedVehicles) + " loaded vehicles");
            overrideLogged = true;
        }
    }
}
