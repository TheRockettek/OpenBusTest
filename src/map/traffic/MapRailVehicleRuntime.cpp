#include "map/traffic/MapRailVehicleRuntime.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace openbus::map {
namespace {

double wrapClosedRouteDistance(double distanceMeters, double routeLengthMeters) {
    double wrappedDistance = std::fmod(distanceMeters, routeLengthMeters);
    if (wrappedDistance < 0.0) {
        wrappedDistance += routeLengthMeters;
    }
    const double seamTolerance = std::max(1.0, routeLengthMeters) * 1.0e-12;
    if (wrappedDistance < seamTolerance || routeLengthMeters - wrappedDistance < seamTolerance) {
        return 0.0;
    }
    return wrappedDistance;
}

void validateRoute(const MapTrafficRoute& route) {
    if (route.segments.empty() || route.cumulativeEndDistances.size() != route.segments.size() ||
        !std::isfinite(route.totalLength) || route.totalLength <= 0.0) {
        throw std::invalid_argument("Rail vehicle route is empty or malformed");
    }

    double previousEnd = 0.0;
    for (double endDistance : route.cumulativeEndDistances) {
        if (!std::isfinite(endDistance) || endDistance <= previousEnd) {
            throw std::invalid_argument("Rail vehicle route distances are not increasing");
        }
        previousEnd = endDistance;
    }
    const double lengthTolerance = std::max(1.0, route.totalLength) * 1.0e-8;
    if (std::abs(previousEnd - route.totalLength) > lengthTolerance ||
        !sampleMapTrafficRoute(route, 0.0, 0.0) ||
        !sampleMapTrafficRoute(route, route.totalLength, 0.0)) {
        throw std::invalid_argument("Rail vehicle route cannot be sampled");
    }
}

void validateMotion(const MapRailVehicleMotion& motion) {
    validateRoute(motion.route);
    const double terminalDistance = motion.route.closed
                                        ? motion.route.totalLength
                                        : motion.route.totalLength - motion.endpointMarginMeters;
    if (!std::isfinite(motion.distanceMeters) || motion.distanceMeters < 0.0 ||
        !std::isfinite(motion.endpointMarginMeters) || motion.endpointMarginMeters < 0.0 ||
        (!motion.route.closed && motion.endpointMarginMeters >= motion.route.totalLength) ||
        (motion.route.closed && motion.endpointMarginMeters != 0.0) ||
        motion.distanceMeters > terminalDistance || !std::isfinite(motion.speedMetersPerSecond) ||
        motion.speedMetersPerSecond < 0.0 || !std::isfinite(motion.maximumSpeedMetersPerSecond) ||
        motion.maximumSpeedMetersPerSecond <= 0.0 ||
        motion.speedMetersPerSecond > motion.maximumSpeedMetersPerSecond ||
        !std::isfinite(motion.accelerationMetersPerSecondSquared) ||
        motion.accelerationMetersPerSecondSquared <= 0.0 ||
        !std::isfinite(motion.serviceBrakeMetersPerSecondSquared) ||
        motion.serviceBrakeMetersPerSecondSquared <= 0.0 ||
        (motion.finished && (motion.route.closed || motion.distanceMeters != terminalDistance ||
                             motion.speedMetersPerSecond != 0.0))) {
        throw std::invalid_argument("Rail vehicle motion state is invalid");
    }
}

} // namespace

MapRailVehicleMotion makeMapRailVehicleMotion(MapTrafficRoute route,
                                              double maximumSpeedMetersPerSecond,
                                              double accelerationMetersPerSecondSquared,
                                              double serviceBrakeMetersPerSecondSquared,
                                              double endpointMarginMeters) {
    validateRoute(route);
    MapRailVehicleMotion motion;
    motion.route = std::move(route);
    motion.maximumSpeedMetersPerSecond = maximumSpeedMetersPerSecond;
    motion.accelerationMetersPerSecondSquared = accelerationMetersPerSecondSquared;
    motion.serviceBrakeMetersPerSecondSquared = serviceBrakeMetersPerSecondSquared;
    motion.endpointMarginMeters = endpointMarginMeters;
    validateMotion(motion);
    return motion;
}

double advanceMapRailVehicleMotion(MapRailVehicleMotion& motion, MapRailVehicleControl control,
                                   double elapsedSeconds) {
    validateMotion(motion);
    if (!std::isfinite(control.throttle) || control.throttle < 0.0 || control.throttle > 1.0 ||
        !std::isfinite(control.brake) || control.brake < 0.0 || control.brake > 1.0 ||
        !std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 || elapsedSeconds > 1.0) {
        throw std::invalid_argument("Rail vehicle control input or elapsed time is invalid");
    }
    if (motion.finished || elapsedSeconds == 0.0) {
        return 0.0;
    }

    constexpr double maximumSubstepSeconds = 0.02;
    double remainingTime = elapsedSeconds;
    double distanceTraveledMeters = 0.0;
    while (remainingTime > 0.0 && !motion.finished) {
        const double step = std::min(maximumSubstepSeconds, remainingTime);
        const double terminalDistance =
            motion.route.closed ? motion.route.totalLength
                                : motion.route.totalLength - motion.endpointMarginMeters;
        const double remainingRouteMeters = terminalDistance - motion.distanceMeters;
        if (!motion.route.closed && remainingRouteMeters <= 0.0) {
            motion.distanceMeters = terminalDistance;
            motion.speedMetersPerSecond = 0.0;
            motion.finished = true;
            break;
        }

        double acceleration = control.throttle * motion.accelerationMetersPerSecondSquared -
                              control.brake * motion.serviceBrakeMetersPerSecondSquared;
        if (!motion.route.closed && motion.speedMetersPerSecond > 0.0) {
            const double stoppingDistance = motion.speedMetersPerSecond *
                                            motion.speedMetersPerSecond /
                                            (2.0 * motion.serviceBrakeMetersPerSecondSquared);
            if (remainingRouteMeters <= stoppingDistance + motion.speedMetersPerSecond * step) {
                acceleration = std::min(acceleration, -motion.serviceBrakeMetersPerSecondSquared);
            }
        }

        const double nextSpeed = std::clamp(motion.speedMetersPerSecond + acceleration * step, 0.0,
                                            motion.maximumSpeedMetersPerSecond);
        const double distanceDelta = (motion.speedMetersPerSecond + nextSpeed) * 0.5 * step;
        if (!motion.route.closed && distanceDelta >= remainingRouteMeters) {
            distanceTraveledMeters += remainingRouteMeters;
            motion.distanceMeters = terminalDistance;
            motion.speedMetersPerSecond = 0.0;
            motion.finished = true;
        } else {
            distanceTraveledMeters += distanceDelta;
            motion.distanceMeters += distanceDelta;
            if (motion.route.closed) {
                motion.distanceMeters =
                    wrapClosedRouteDistance(motion.distanceMeters, motion.route.totalLength);
            }
            motion.speedMetersPerSecond = nextSpeed;
        }
        remainingTime -= step;
    }
    return distanceTraveledMeters;
}

MapRailVehicleControl makeMapRailVehicleControl(bool drivingEnabled, bool inputAvailable,
                                                bool throttlePressed, bool brakePressed) noexcept {
    if (!drivingEnabled || !inputAvailable || brakePressed) {
        return {0.0, 1.0};
    }
    return {throttlePressed ? 1.0 : 0.0, 0.0};
}

std::optional<MapTrafficPose> sampleMapRailVehicleMotion(const MapRailVehicleMotion& motion) {
    validateMotion(motion);
    return sampleMapTrafficRoute(motion.route, motion.distanceMeters, 0.0);
}

} // namespace openbus::map
