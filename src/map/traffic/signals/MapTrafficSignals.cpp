#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"
#include "map/traffic/signals/MapTrafficSignalsInternal.h"

#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <unordered_set>
#include <vector>

namespace openbus::map {
using detail::nextTrafficSignalApproach;
using detail::trafficInputError;
using detail::TrafficSignalApproach;
using detail::trafficSignalBlocksActor;

bool mapTrafficActorWaitingAtSignal(const MapTrafficActor& actor, double signalClockSeconds) {
    if (!std::isfinite(signalClockSeconds) || signalClockSeconds < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Traffic signal clock must be finite and non-negative",
                              "signalClockSeconds=", signalClockSeconds));
    }
    const std::optional<TrafficSignalApproach> approach = nextTrafficSignalApproach(actor);
    if (!approach.has_value() || approach->distanceToStopMeters > 1.0) {
        return false;
    }
    return trafficSignalBlocksActor(actor, *approach, signalClockSeconds);
}

std::optional<MapTrafficSignalStopDebugInfo>
mapTrafficNextSignalStopDebugInfo(const MapTrafficActor& actor, double signalClockSeconds) {
    if (!std::isfinite(signalClockSeconds) || signalClockSeconds < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Traffic signal clock must be finite and non-negative",
                              "signalClockSeconds=", signalClockSeconds));
    }
    const std::optional<TrafficSignalApproach> approach = nextTrafficSignalApproach(actor);
    if (!approach.has_value()) {
        return std::nullopt;
    }
    const std::optional<MapTrafficPose> pose = sampleMapTrafficRoute(
        actor.route,
        actor.distanceMeters + approach->distanceToStopMeters + actor.lengthMeters * 0.5,
        actor.lateralOffsetMeters);
    if (!pose.has_value()) {
        return std::nullopt;
    }
    return MapTrafficSignalStopDebugInfo{
        *pose, approach->distanceToStopMeters,
        trafficSignalBlocksActor(actor, *approach, signalClockSeconds)};
}

void advanceMapTrafficSignalControllers(
    const std::vector<std::shared_ptr<MapTrafficSignalController>>& controllers,
    const std::vector<MapTrafficActor*>& actors, double elapsedSeconds, double initialClockSeconds,
    const std::vector<MapTrafficSignalRequest>& signalRequests) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::isfinite(initialClockSeconds) || initialClockSeconds < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic signal controller update is invalid", "elapsedSeconds=", elapsedSeconds,
            "initialClockSeconds=", initialClockSeconds, "controllerCount=", controllers.size(),
            "actorCount=", actors.size()));
    }
    std::unordered_set<MapTrafficSignalController*> uniqueControllers;
    for (std::size_t index = 0; index < controllers.size(); ++index) {
        const auto& controller = controllers[index];
        if (controller == nullptr) {
            throw std::invalid_argument(
                trafficInputError("Traffic signal controller is null", "controllerIndex=", index,
                                  "controllerIsNull=", controller == nullptr));
        }
        if (uniqueControllers.insert(controller.get()).second) {
            controller->clearRequests();
        }
    }
    for (std::size_t index = 0; index < actors.size(); ++index) {
        const MapTrafficActor* actor = actors[index];
        if (actor == nullptr) {
            throw std::invalid_argument(trafficInputError("Traffic signal actor is null",
                                                          "actorIndex=", index,
                                                          "actorIsNull=", actor == nullptr));
        }
        const std::optional<TrafficSignalApproach> approach = nextTrafficSignalApproach(*actor);
        if (!approach.has_value() || approach->schedule->controller == nullptr) {
            continue;
        }
        const double approachDistance = approach->schedule->approachDistanceMeters.value_or(50.0);
        const bool stoppedAtLine =
            actor->speedMetersPerSecond < 0.5 && approach->distanceToStopMeters <= 3.0;
        if (stoppedAtLine ||
            (approachDistance > 0.0 && approach->distanceToStopMeters <= approachDistance)) {
            approach->schedule->controller->request(approach->schedule->lightIndex);
        }
    }
    for (const MapTrafficSignalRequest& request : signalRequests) {
        if (request.controller != nullptr) {
            request.controller->request(request.lightIndex);
        }
    }
    for (const auto& controller : controllers) {
        if (uniqueControllers.erase(controller.get()) > 0) {
            controller->advance(elapsedSeconds, initialClockSeconds);
        }
    }
}

} // namespace openbus::map
