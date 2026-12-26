#include "app/runtime/RenderLoopInternal.h"

#include "app/vehicle/VehicleControlCables.h"
#include "core/Environment.h"
#include "core/PerfTrace.h"
#include "render/map/MapRenderer.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

std::string normalizedVehicleConfigPath(const std::filesystem::path& path) {
    if (path.empty()) {
        return {};
    }
    std::string key = std::filesystem::absolute(path).lexically_normal().generic_string();
    std::transform(key.begin(), key.end(), key.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return key;
}

std::vector<std::pair<Vehicle*, Vehicle*>>
coupledVehiclePairs(const std::vector<std::unique_ptr<Vehicle>>& vehicles,
                    std::vector<std::string>& pairingWarnings) {
    std::vector<std::string> vehiclePaths;
    vehiclePaths.reserve(vehicles.size());
    for (const std::unique_ptr<Vehicle>& vehicle : vehicles) {
        vehiclePaths.push_back(
            normalizedVehicleConfigPath(vehicle->setupOptions.vehicleConfigurationPath));
    }

    std::vector<std::vector<std::size_t>> targetsByLead(vehicles.size());
    std::vector<std::size_t> referencesToTarget(vehicles.size(), 0);
    for (std::size_t lead = 0; lead < vehicles.size(); ++lead) {
        const std::optional<VehicleCouplingReference>& coupling =
            vehicles[lead]->rearCouplingReference;
        if (!coupling) {
            continue;
        }
        const std::string targetPath = normalizedVehicleConfigPath(coupling->vehicleConfigPath);
        if (targetPath.empty()) {
            continue;
        }
        for (std::size_t target = 0; target < vehicles.size(); ++target) {
            if (target != lead && vehiclePaths[target] == targetPath) {
                targetsByLead[lead].push_back(target);
                ++referencesToTarget[target];
            }
        }
        if (targetsByLead[lead].size() > 1) {
            pairingWarnings.push_back(
                "Control-cable synchronization skipped: [couple_back] target '" + targetPath +
                "' matches multiple loaded vehicles");
        }
    }

    std::vector<std::pair<Vehicle*, Vehicle*>> pairs;
    for (std::size_t lead = 0; lead < targetsByLead.size(); ++lead) {
        if (targetsByLead[lead].size() != 1) {
            continue;
        }
        const std::size_t target = targetsByLead[lead].front();
        if (referencesToTarget[target] != 1) {
            pairingWarnings.push_back("Control-cable synchronization skipped: loaded target '" +
                                      vehiclePaths[target] +
                                      "' is referenced by multiple lead vehicles");
            continue;
        }
        pairs.emplace_back(vehicles[lead].get(), vehicles[target].get());
    }
    return pairs;
}

} // namespace

void RenderLoop::updateScripts() {
    TraceScope trace("script", "RenderLoop::updateScripts");
    std::vector<std::string> pairingWarnings;
    const std::vector<std::pair<Vehicle*, Vehicle*>> cablePairs =
        coupledVehiclePairs(vehicles_, pairingWarnings);
    for (const std::string& warning : pairingWarnings) {
        if (controlCablePairingWarningsLogged_.insert(warning).second) {
            gameLog.Warning(warning);
        }
    }
    const auto synchronizeCoupledVehicleCables = [&] {
        for (const auto& [rearVehicle, frontVehicle] : cablePairs) {
            openbus::app::vehicle::synchronizeControlCables(
                rearVehicle->variables, rearVehicle->rearControlCables, frontVehicle->variables,
                frontVehicle->frontControlCables);
        }
    };
    const auto updatePlayerScripts = [&] {
        synchronizeCoupledVehicleCables();
        {
            TraceScope playerTrace("script", "RenderLoop::updateScripts.playerVehicle");
            for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
                if (vehicle.get() == playerVehicle_ && !vehicle->mapTrafficRouteFinished &&
                    (!vehicle->followsMapTrafficRoute || vehicle->mapTrafficTileActive)) {
                    vehicle->updateScripts(false);
                }
            }
        }
    };
    if (scriptRateHz_ <= 0.0) {
        simulationState_.sharedVariables().set(
            "timegap", std::clamp(frameTimeStep_, 0.0, MAX_SCRIPT_FRAME_DELTA_SECONDS));
        updatePlayerScripts();
    } else {
        const double scriptTimeStep = 1.0 / scriptRateHz_;
        const ScriptTickSchedule schedule =
            scheduleScriptTicks(scriptAccumulator_, frameTimeStep_, scriptTimeStep);
        scriptAccumulator_ = schedule.remainderSeconds;
        scriptTicksSinceDiagnostic_ += schedule.ticks;
        droppedScriptTicksSinceDiagnostic_ += schedule.droppedTicks;
        droppedScriptTimeSinceDiagnostic_ += schedule.droppedSeconds;
        for (int tick = 0; tick < schedule.ticks; ++tick) {
            simulationState_.sharedVariables().set("timegap", scriptTimeStep);
            updatePlayerScripts();
        }

        const double diagnosticTime = glfwGetTime();
        if (lastScriptDiagnosticTime_ < 0.0) {
            lastScriptDiagnosticTime_ = diagnosticTime;
        } else if (diagnosticTime - lastScriptDiagnosticTime_ >= 1.0) {
            if (droppedScriptTicksSinceDiagnostic_ > 0) {
                gameLog.Debug("Script scheduler executed " +
                              std::to_string(scriptTicksSinceDiagnostic_) + " ticks and dropped " +
                              std::to_string(droppedScriptTicksSinceDiagnostic_) + " ticks (" +
                              std::to_string(droppedScriptTimeSinceDiagnostic_) +
                              " s) during the last second");
            }
            lastScriptDiagnosticTime_ = diagnosticTime;
            scriptTicksSinceDiagnostic_ = 0;
            droppedScriptTicksSinceDiagnostic_ = 0;
            droppedScriptTimeSinceDiagnostic_ = 0.0;
        }
    }

    if (mapRenderer_ != nullptr) {
        std::vector<openbus::rendering::MapSceneryArrival> sceneryArrivals;
        for (const auto& trafficVehicle : trafficFleet_.vehicles) {
            if (!trafficVehicle.isBus() || !trafficVehicle.bus ||
                !trafficVehicle.bus->scheduledTripActive ||
                trafficVehicle.bus->scheduledServiceCancelled) {
                continue;
            }
            const auto& bus = *trafficVehicle.bus;
            const auto& stops = bus.passengerStops;
            if (bus.nextPassengerStopIndex >= stops.size()) {
                continue;
            }

            const auto& actor = trafficVehicle.actor;
            double speed = actor.speedMetersPerSecond;
            if (!std::isfinite(speed) || speed <= 0.1) {
                speed = actor.targetSpeedMetersPerSecond;
            }
            if (!std::isfinite(speed) || speed <= 0.1) {
                speed = actor.cruiseSpeedMetersPerSecond;
            }
            if (!std::isfinite(speed) || speed <= 0.1 || !std::isfinite(actor.distanceMeters)) {
                continue;
            }

            double dwellBeforeArrival = 0.0;
            std::size_t firstStopIndex = bus.nextPassengerStopIndex;
            if (bus.passengerStopArrived) {
                const double dwell =
                    trafficVehicle.vehicle != nullptr && trafficVehicle.vehicle->passengers
                        ? trafficVehicle.vehicle->passengers->service.remainingDwellSeconds()
                        : stops[firstStopIndex].dwellSeconds;
                if (std::isfinite(dwell) && dwell > 0.0) {
                    dwellBeforeArrival = dwell;
                }
                ++firstStopIndex;
            }
            for (std::size_t stopIndex = firstStopIndex; stopIndex < stops.size(); ++stopIndex) {
                const auto& stop = stops[stopIndex];
                if (stop.stopId <= 0 || !std::isfinite(stop.routeDistanceMeters) ||
                    stop.routeDistanceMeters + 0.05 < actor.distanceMeters) {
                    continue;
                }
                const double secondsUntilArrival =
                    dwellBeforeArrival +
                    std::max(0.0, stop.routeDistanceMeters - actor.distanceMeters) / speed;
                if (std::isfinite(secondsUntilArrival)) {
                    sceneryArrivals.push_back({stop.stopId, bus.timetableLineName,
                                               bus.timetableDestinationName, secondsUntilArrival});
                }
                if (std::isfinite(stop.dwellSeconds) && stop.dwellSeconds > 0.0) {
                    dwellBeforeArrival += stop.dwellSeconds;
                }
            }
        }
        mapRenderer_->updateSceneryArrivals(sceneryArrivals);
        mapRenderer_->initializeScriptsForFrame();
        const double sceneryScriptTimeStep = 1.0 / sceneryScriptRateHz_;
        const ScriptTickSchedule scenerySchedule =
            scheduleScriptTicks(sceneryScriptAccumulator_, frameTimeStep_, sceneryScriptTimeStep);
        sceneryScriptAccumulator_ = scenerySchedule.remainderSeconds;
        if (scenerySchedule.ticks > 0) {
            auto& sharedVariables = simulationState_.sharedVariables();
            const double previousTimeGap = sharedVariables.get("timegap");
            for (int tick = 0; tick < scenerySchedule.ticks; ++tick) {
                sharedVariables.set("timegap", sceneryScriptTimeStep);
                TraceScope mapTrace("script", "RenderLoop::updateScripts.map");
                mapRenderer_->updateScripts();
            }
            sharedVariables.set("timegap", previousTimeGap);
        }
    }

    updateNonPlayerSoundListenerGain();

    const double aiScriptTimeStep = 1.0 / AI_VEHICLE_SCRIPT_RATE_HZ;
    const ScriptTickSchedule aiSchedule =
        scheduleScriptTicks(aiScriptAccumulator_, frameTimeStep_, aiScriptTimeStep);
    aiScriptAccumulator_ = aiSchedule.remainderSeconds;
    for (int tick = 0; tick < aiSchedule.ticks; ++tick) {
        synchronizeCoupledVehicleCables();
        simulationState_.sharedVariables().set("timegap", aiScriptTimeStep);
        TraceScope aiTrace("script", "RenderLoop::updateAiVehicleScripts");
        {
            TraceScope aiVehiclesTrace("script", "RenderLoop::updateScripts.activeAiVehicles");
            for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
                if (vehicle.get() != playerVehicle_ && !vehicle->mapTrafficRouteFinished &&
                    (!vehicle->followsMapTrafficRoute || vehicle->mapTrafficTileActive)) {
                    vehicle->updateScripts(true);
                    vehicle->soundBank.updateAmbient(soundEngine_, vehicle->variables,
                                                     vehicle->soundViewContext);
                }
            }
        }
    }
    // Script ticks must not leak their timestep into later mouse handlers.
    simulationState_.sharedVariables().set(
        "timegap", scriptRateHz_ > 0.0
                       ? frameTimeStep_
                       : std::clamp(frameTimeStep_, 0.0, MAX_SCRIPT_FRAME_DELTA_SECONDS));
}
