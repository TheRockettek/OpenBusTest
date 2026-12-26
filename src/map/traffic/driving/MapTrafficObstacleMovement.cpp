#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"
#include "map/traffic/signals/MapTrafficSignalsInternal.h"
#include "map/traffic/geometry/MapTrafficFootprintsInternal.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::map {
using detail::trafficInputError;

using detail::nextTrafficSignalApproach;
using detail::TrafficSignalApproach;
using detail::trafficSignalStateAtTime;
using detail::validateFootprint;

bool advanceMapTrafficActorLoopingAvoidingObstacles(
    MapTrafficActor& actor, const std::vector<MapTrafficObstacle>& obstacles, double lengthMeters,
    double widthMeters, double elapsedSeconds, double signalClockSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::isfinite(signalClockSeconds) || signalClockSeconds < 0.0 ||
        !std::isfinite(lengthMeters) || lengthMeters <= 0.0 || !std::isfinite(widthMeters) ||
        widthMeters <= 0.0 || !std::isfinite(actor.speedMetersPerSecond) ||
        actor.speedMetersPerSecond < 0.0 || !std::isfinite(actor.cruiseSpeedMetersPerSecond) ||
        actor.cruiseSpeedMetersPerSecond < 0.0 || !std::isfinite(actor.distanceMeters) ||
        actor.distanceMeters < 0.0 || !std::isfinite(actor.speedMetersPerSecond * elapsedSeconds) ||
        actor.speedMetersPerSecond * elapsedSeconds > 10000.0) {
        throw std::invalid_argument(trafficInputError(
            "Obstacle-aware actor movement inputs are invalid", "lengthMeters=", lengthMeters,
            "widthMeters=", widthMeters, "elapsedSeconds=", elapsedSeconds, "signalClockSeconds=",
            signalClockSeconds, "speedMetersPerSecond=", actor.speedMetersPerSecond,
            "cruiseSpeedMetersPerSecond=", actor.cruiseSpeedMetersPerSecond,
            "distanceMeters=", actor.distanceMeters,
            "requestedTravelMeters=", actor.speedMetersPerSecond * elapsedSeconds));
    }
    for (const MapTrafficObstacle& obstacle : obstacles) {
        validateFootprint(obstacle);
    }
    double remaining = elapsedSeconds;
    while (remaining > 1.0e-9) {
        const double currentSignalClockSeconds = signalClockSeconds + elapsedSeconds - remaining;
        const double step =
            std::min({remaining, 0.05, 0.1 / std::max(actor.speedMetersPerSecond, 0.1)});
        const std::optional<TrafficSignalApproach> signalApproach =
            nextTrafficSignalApproach(actor);
        const std::optional<int> signalState =
            signalApproach.has_value()
                ? trafficSignalStateAtTime(*signalApproach->schedule, currentSignalClockSeconds)
                : std::nullopt;
        const bool blockedBySignal =
            signalApproach.has_value() &&
            (!signalState.has_value() || *signalState < 6 || *signalState > 8);
        // Only distance and speed change, so move the actor in place and restore them if the
        // step is rejected, instead of copying the whole route each substep.
        const double previousDistanceMeters = actor.distanceMeters;
        const double previousSpeedMetersPerSecond = actor.speedMetersPerSecond;
        const auto restore = [&] {
            actor.distanceMeters = previousDistanceMeters;
            actor.speedMetersPerSecond = previousSpeedMetersPerSecond;
        };
        try {
            actor.speedMetersPerSecond = actor.cruiseSpeedMetersPerSecond;
            const double requestedTravel = actor.speedMetersPerSecond * step;
            const bool reachesSignalStop =
                blockedBySignal && signalApproach->distanceToStopMeters <= requestedTravel + 1.0e-9;
            if (reachesSignalStop) {
                actor.distanceMeters =
                    previousDistanceMeters + signalApproach->distanceToStopMeters;
                if (actor.route.closed) {
                    actor.distanceMeters = std::fmod(actor.distanceMeters, actor.route.totalLength);
                } else if (actor.route.loopStartDistance &&
                           actor.distanceMeters >= actor.route.totalLength) {
                    const double loopStart = *actor.route.loopStartDistance;
                    const double loopLength = actor.route.totalLength - loopStart;
                    actor.distanceMeters =
                        loopStart + std::fmod(actor.distanceMeters - loopStart, loopLength);
                } else {
                    actor.distanceMeters = std::min(actor.distanceMeters, actor.route.totalLength);
                }
                actor.speedMetersPerSecond = 0.0;
            } else {
                advanceMapTrafficActorLooping(actor, step);
            }
            const auto pose = sampleMapTrafficActorPose(actor, actor.distanceMeters);
            if (!pose) {
                throw std::runtime_error(
                    trafficInputError("Cannot sample an obstacle-aware traffic actor",
                                      "distanceMeters=", actor.distanceMeters,
                                      "lateralOffsetMeters=", actor.lateralOffsetMeters,
                                      "routeTotalLength=", actor.route.totalLength));
            }
            if (!mapTrafficHasClearance({*pose, lengthMeters, widthMeters}, obstacles, 0.05)) {
                restore();
                return false;
            }
        } catch (...) {
            restore();
            throw;
        }
        remaining -= step;
    }
    return true;
}

} // namespace openbus::map
