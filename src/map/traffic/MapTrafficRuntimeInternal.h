#pragma once

#include "map/traffic/MapTrafficRuntime.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace openbus::map::detail {

inline constexpr double trafficBrakingDeceleration = 3.0;

template <typename... Values>
std::string trafficInputError(std::string_view message, Values&&... values) {
    std::ostringstream error;
    error << message << " (got " << std::setprecision(std::numeric_limits<double>::max_digits10);
    bool first = true;
    bool awaitingValue = false;
    const auto append = [&](const auto& value) {
        if (!first && !awaitingValue) {
            error << ", ";
        }
        error << value;
        first = false;
        if constexpr (std::is_convertible_v<decltype(value), std::string_view>) {
            const std::string_view text(value);
            awaitingValue = !text.empty() && text.back() == '=';
        } else {
            awaitingValue = false;
        }
    };
    (append(std::forward<Values>(values)), ...);
    error << ')';
    return error.str();
}

inline const MapTrafficRouteSegment& routeSegmentAtDistance(const MapTrafficRoute& route,
                                                            double distanceMeters) {
    double routeDistance = distanceMeters;
    if (route.closed) {
        routeDistance = std::fmod(routeDistance, route.totalLength);
        if (routeDistance < 0.0) {
            routeDistance += route.totalLength;
        }
    } else if (route.loopStartDistance && routeDistance >= route.totalLength) {
        const double start = *route.loopStartDistance;
        routeDistance = start + std::fmod(routeDistance - start, route.totalLength - start);
    } else {
        routeDistance = std::clamp(routeDistance, 0.0, route.totalLength);
    }
    const auto segmentEnd = std::lower_bound(route.cumulativeEndDistances.begin(),
                                             route.cumulativeEndDistances.end(), routeDistance);
    const std::size_t segmentIndex =
        segmentEnd == route.cumulativeEndDistances.end()
            ? route.segments.size() - 1
            : static_cast<std::size_t>(segmentEnd - route.cumulativeEndDistances.begin());
    return route.segments[segmentIndex];
}

bool segmentsAreContinuousOnSameSpline(const MapTrafficRouteSegment& incoming,
                                       double incomingLength,
                                       const MapTrafficRouteSegment& outgoing);
void detectRoundaboutLanes(std::vector<MapTrafficRouteSegment>& segments,
                           const std::vector<double>& lengths,
                           const std::vector<std::vector<std::size_t>>& next,
                           const std::vector<MapTrafficPose>& starts,
                           const std::vector<MapTrafficPose>& ends);

inline double mapTrafficRouteCurvatureFromPoses(const MapTrafficPose& from,
                                                const MapTrafficPose& to) {
    const double span =
        std::hypot(to.position[0] - from.position[0], to.position[1] - from.position[1]);
    const double angle =
        std::abs(std::remainder(to.headingRadians - from.headingRadians, 2.0 * std::numbers::pi));
    return angle / std::max(span, 0.01);
}

inline double mapTrafficRouteCurvatureAt(const MapTrafficRoute& route, double distanceMeters) {
    const double fromDistance = std::max(0.0, distanceMeters - 1.0);
    const double toDistance = route.closed || route.loopStartDistance
                                  ? distanceMeters + 1.0
                                  : std::min(route.totalLength, distanceMeters + 1.0);
    const auto from = sampleMapTrafficRoute(route, fromDistance, 0.0);
    const auto to = sampleMapTrafficRoute(route, toDistance, 0.0);
    if (!from || !to) {
        throw std::invalid_argument(
            trafficInputError("Cannot sample traffic curve", "distanceMeters=", distanceMeters,
                              "fromDistance=", fromDistance, "toDistance=", toDistance,
                              "totalLength=", route.totalLength, "fromSampled=", from.has_value(),
                              "toSampled=", to.has_value()));
    }
    return mapTrafficRouteCurvatureFromPoses(*from, *to);
}

inline double mapTrafficCurveSpeedLimitFromCurvature(double curvature,
                                                     double cruiseSpeedMetersPerSecond,
                                                     double vehicleLengthMeters) {
    constexpr double regularVehicleLengthMeters = 6.0;
    constexpr double largeVehicleLengthMeters = 12.0;
    constexpr double regularVehicleLateralAcceleration = 4.0;
    constexpr double largeVehicleLateralAcceleration = 3.2;
    constexpr double minimumCurveSpeedMetersPerSecond = 2.0;
    const double sizeBlend = std::clamp((vehicleLengthMeters - regularVehicleLengthMeters) /
                                            (largeVehicleLengthMeters - regularVehicleLengthMeters),
                                        0.0, 1.0);
    const double lateralAcceleration =
        std::lerp(regularVehicleLateralAcceleration, largeVehicleLateralAcceleration, sizeBlend);
    const double curveSpeed = curvature < 1.0e-6
                                  ? cruiseSpeedMetersPerSecond
                                  : std::max(minimumCurveSpeedMetersPerSecond,
                                             std::sqrt(lateralAcceleration / curvature));
    return std::min(cruiseSpeedMetersPerSecond, curveSpeed);
}

inline bool mapTrafficCurveFitsMinimumTurnRadius(const MapTrafficRoute& route,
                                                 double distanceMeters,
                                                 double minimumTurnRadiusMeters) {
    return minimumTurnRadiusMeters <= 0.0 ||
           mapTrafficRouteCurvatureAt(route, distanceMeters) * minimumTurnRadiusMeters <= 1.05;
}

double splineDistanceAtRouteStart(const MapTrafficRouteSegment& segment);
std::optional<MapTrafficPose> sampleMapTrafficRouteRaw(const MapTrafficRoute& route,
                                                       double distanceMeters,
                                                       double lateralOffsetMeters);

} // namespace openbus::map::detail
