#include "app/runtime/RenderLoopInternal.h"
#include "app/traffic/ScheduledBusTiming.h"
#include "core/Environment.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>
#include <string>
#include <utility>

void RenderLoop::publishTrafficTimetableData(Vehicle& vehicle, const TrafficVehicleState& state,
                                             std::size_t departureIndex) const {
    const openbus::app::ScheduledBusState emptyBus;
    const auto& bus = state.bus ? *state.bus : emptyBus;
    vehicle.variables.setString("setlineto", bus.timetableLineName);
    vehicle.variables.set("ai_target_index", static_cast<float>(bus.timetableTerminusIndex));
    vehicle.variables.set("target_index_int", static_cast<float>(bus.timetableTerminusIndex));
    vehicle.variables.set("schedule_active", bus.scheduledTripActive ? 1.0F : 0.0F);
    vehicle.variables.setString("act_busstop",
                                bus.nextPassengerStopIndex < bus.passengerStops.size()
                                    ? bus.passengerStops[bus.nextPassengerStopIndex].name
                                    : std::string{});
    vehicle.variables.set("tt_terminus_index", static_cast<float>(bus.timetableTerminusIndex));
    vehicle.variables.set("tt_delay", 0.0F);
    vehicle.variables.set("tt_busstop_count", static_cast<float>(bus.passengerStops.size()));
    const std::size_t currentStopIndex =
        bus.passengerStops.empty()
            ? 0
            : std::min(bus.nextPassengerStopIndex, bus.passengerStops.size() - 1);
    vehicle.variables.set("tt_busstop_index", static_cast<float>(currentStopIndex));
    const openbus::map::MapAiTimetableProfile* profile =
        openbus::app::scheduledBusProfileForDeparture(bus, departureIndex);
    const double departureSeconds = departureIndex < bus.scheduledDepartureMinutes.size()
                                        ? bus.scheduledDepartureMinutes[departureIndex] * 60.0
                                        : 0.0;
    constexpr double secondsPerDay = 24.0 * 60.0 * 60.0;
    for (std::size_t stopIndex = 0; stopIndex < bus.passengerStops.size(); ++stopIndex) {
        const openbus::map::MapTrafficPassengerStop& stop = bus.passengerStops[stopIndex];
        vehicle.variables.setString("tt_busstop_name_" + std::to_string(stopIndex), stop.name);
        double arrivalSeconds = 0.0;
        double departureAtStopSeconds = 0.0;
        if (profile != nullptr &&
            stop.timetableStationIndex < profile->arrivalOffsetSeconds.size() &&
            stop.timetableStationIndex < profile->departureOffsetSeconds.size()) {
            arrivalSeconds = std::fmod(
                departureSeconds + profile->arrivalOffsetSeconds[stop.timetableStationIndex],
                secondsPerDay);
            departureAtStopSeconds = std::fmod(
                departureSeconds + profile->departureOffsetSeconds[stop.timetableStationIndex],
                secondsPerDay);
        }
        vehicle.variables.set("tt_busstop_arr_" + std::to_string(stopIndex),
                              static_cast<float>(arrivalSeconds));
        vehicle.variables.set("tt_busstop_dep_" + std::to_string(stopIndex),
                              static_cast<float>(departureAtStopSeconds));
    }
}

void RenderLoop::finishPendingTrafficVehicleLoads() {
    TraceScope trace("traffic", "RenderLoop::finishPendingTrafficVehicleLoads");
    using DeferredStep = Vehicle::DeferredTrafficInitializationStep;
    const bool textureScaleOverridden = openbus::getEnvironment("OPENBUS_TEXTURE_SCALE") != nullptr;
    const bool frustumCullingOverridden =
        openbus::getEnvironment("OPENBUS_FRUSTUM_CULLING") != nullptr;
    const auto applyGraphicsPreferences = [this, textureScaleOverridden,
                                           frustumCullingOverridden](Vehicle& vehicle) {
        if (!textureScaleOverridden) {
            vehicle.textureScale = activeGraphicsPreferences_.vehicleTextureScale;
        }
        if (!frustumCullingOverridden) {
            vehicle.frustumCulling = activeGraphicsPreferences_.vehicleFrustumCulling;
        }
    };
    for (TrafficVehicleState& state : trafficFleet_.vehicles) {
        if (state.vehicle != nullptr || state.vehicleLoadFailed) {
            continue;
        }
        try {
            if (!state.pendingInitializationVehicle) {
                bool vehicleLoadReady = false;
                {
                    TraceScope pollTrace("traffic", "finishPendingTrafficVehicleLoads.poll");
                    vehicleLoadReady = state.pendingVehicle.valid() &&
                                       state.pendingVehicle.wait_for(std::chrono::seconds(0)) ==
                                           std::future_status::ready;
                }
                if (!vehicleLoadReady) {
                    continue;
                }
                {
                    TraceScope getTrace("traffic", "finishPendingTrafficVehicleLoads.get");
                    state.pendingInitializationVehicle = state.pendingVehicle.get();
                }
                if (!state.pendingInitializationVehicle) {
                    throw std::runtime_error("Traffic vehicle loader returned no vehicle");
                }
                applyGraphicsPreferences(*state.pendingInitializationVehicle);
                {
                    TraceScope metadataTrace("traffic",
                                             "finishPendingTrafficVehicleLoads.metadata");
                    const openbus::app::ScheduledBusState emptyBus;
                    const auto& bus = state.bus ? *state.bus : emptyBus;
                    state.pendingInitializationVehicle->variables.setString("tt_line_string",
                                                                            bus.timetableLineName);
                    state.pendingInitializationVehicle->variables.setString(
                        "tt_busstop_name", bus.timetableDestinationName);
                    state.pendingInitializationVehicle->variables.set(
                        "tt_busstop_count", static_cast<float>(bus.passengerStops.size()));
                    state.pendingInitializationVehicle->variables.set("tt_busstop_index", 0.0F);
                    for (std::size_t stopIndex = 0; stopIndex < bus.passengerStops.size();
                         ++stopIndex) {
                        state.pendingInitializationVehicle->variables.setString(
                            "tt_busstop_name_" + std::to_string(stopIndex),
                            bus.passengerStops[stopIndex].name);
                    }
                    publishTrafficTimetableData(*state.pendingInitializationVehicle, state,
                                                bus.nextScheduledDepartureIndex);
                }
            }
            applyGraphicsPreferences(*state.pendingInitializationVehicle);
            state.pendingInitializationVehicle->variables.updateEnvironment(
                simulationState_.sharedVariables());
            DeferredStep step;
            {
                TraceScope initializeTrace("traffic",
                                           "finishPendingTrafficVehicleLoads.initialize");
                step = state.pendingInitializationVehicle->finishDeferredTrafficInitialization();
            }
            if (step == DeferredStep::Complete) {
                {
                    TraceScope attachTrace("traffic", "finishPendingTrafficVehicleLoads.attach");
                    state.pendingInitializationVehicle->followsMapTrafficRoute = true;
                    state.pendingInitializationVehicle->mapTrafficRouteFinished = true;
                    state.pendingInitializationVehicle->mapTrafficTileActive = false;
                    Vehicle* const loadedVehicle = state.pendingInitializationVehicle.get();
                    vehicles_.push_back(std::move(state.pendingInitializationVehicle));
                    state.vehicle = loadedVehicle;
                    if (state.isBus() && !state.bus->passengerStops.empty() &&
                        loadedVehicle->scripts) {
                        loadedVehicle->scripts->invokeSystemTrigger("ai_scheduled_settarget");
                        if (state.bus->nextPassengerStopIndex < state.bus->passengerStops.size()) {
                            loadedVehicle->scripts->invokeSystemTrigger("ai_scheduled_setbusstop");
                        }
                    }
                }
                break;
            }
            if (step == DeferredStep::Progressed) {
                break;
            }
        } catch (const std::exception& error) {
            state.pendingInitializationVehicle.reset();
            state.vehicleLoadFailed = true;
            gameLog.Warning("Could not asynchronously load map traffic vehicle '" +
                            state.actor.modelPath + "': " + error.what());
        }
    }
    for (TrafficVehicleState& state : trafficFleet_.vehicles) {
        if (state.vehicle == nullptr || !state.hasCoupledVehicle ||
            state.coupledVehicle != nullptr || state.coupledVehicleLoadFailed ||
            state.vehicleLoadFailed) {
            continue;
        }
        try {
            if (!state.pendingCoupledInitializationVehicle) {
                if (!state.pendingCoupledVehicle.valid() ||
                    state.pendingCoupledVehicle.wait_for(std::chrono::seconds(0)) !=
                        std::future_status::ready) {
                    continue;
                }
                state.pendingCoupledInitializationVehicle = state.pendingCoupledVehicle.get();
                if (!state.pendingCoupledInitializationVehicle) {
                    throw std::runtime_error("Coupled traffic vehicle loader returned no vehicle");
                }
                applyGraphicsPreferences(*state.pendingCoupledInitializationVehicle);
                if (state.bus) {
                    state.pendingCoupledInitializationVehicle->variables.setString(
                        "tt_line_string", state.bus->timetableLineName);
                    state.pendingCoupledInitializationVehicle->variables.setString(
                        "tt_busstop_name", state.bus->timetableDestinationName);
                    state.pendingCoupledInitializationVehicle->variables.set(
                        "tt_busstop_count", static_cast<float>(state.bus->passengerStops.size()));
                    state.pendingCoupledInitializationVehicle->variables.set("tt_busstop_index",
                                                                             0.0F);
                    for (std::size_t stopIndex = 0; stopIndex < state.bus->passengerStops.size();
                         ++stopIndex) {
                        state.pendingCoupledInitializationVehicle->variables.setString(
                            "tt_busstop_name_" + std::to_string(stopIndex),
                            state.bus->passengerStops[stopIndex].name);
                    }
                    publishTrafficTimetableData(*state.pendingCoupledInitializationVehicle, state,
                                                state.bus->scheduledTripActive
                                                    ? state.bus->activeTimetableDepartureIndex
                                                    : state.bus->nextScheduledDepartureIndex);
                }
            }
            applyGraphicsPreferences(*state.pendingCoupledInitializationVehicle);
            state.pendingCoupledInitializationVehicle->variables.updateEnvironment(
                simulationState_.sharedVariables());
            const DeferredStep step =
                state.pendingCoupledInitializationVehicle->finishDeferredTrafficInitialization();
            if (step == DeferredStep::Complete) {
                if (state.bus) {
                    publishTrafficTimetableData(*state.pendingCoupledInitializationVehicle, state,
                                                state.bus->scheduledTripActive
                                                    ? state.bus->activeTimetableDepartureIndex
                                                    : state.bus->nextScheduledDepartureIndex);
                }
                state.pendingCoupledInitializationVehicle->followsMapTrafficRoute = true;
                state.pendingCoupledInitializationVehicle->mapTrafficRouteFinished = true;
                state.pendingCoupledInitializationVehicle->mapTrafficTileActive = false;
                Vehicle* const loadedVehicle = state.pendingCoupledInitializationVehicle.get();
                if (state.vehicle == nullptr) {
                    throw std::logic_error("Scheduled articulated bus lost its lead vehicle");
                }
                state.vehicle->attachPassengerServiceSection(*loadedVehicle);
                vehicles_.push_back(std::move(state.pendingCoupledInitializationVehicle));
                state.coupledVehicle = loadedVehicle;
                gameLog.Log("Loaded scheduled map AI bus rear section for " +
                            state.actor.modelPath + ": " +
                            loadedVehicle->setupOptions.vehicleConfigurationPath.string());
                break;
            }
            if (step == DeferredStep::Progressed) {
                break;
            }
        } catch (const std::exception& error) {
            state.pendingCoupledInitializationVehicle.reset();
            state.coupledVehicleLoadFailed = true;
            gameLog.Warning("Could not asynchronously load scheduled map AI bus "
                            "rear section '" +
                            state.actor.modelPath + "': " + error.what());
        }
    }
}
