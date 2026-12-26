#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace openbus::map {
using detail::trafficInputError;

bool mapTrafficSegmentMatchesTimetablePath(const MapTrafficRouteSegment& segment, int splineId,
                                           std::size_t pathIndex) noexcept {
    return segment.spline.placement.splineId == splineId &&
           (!segment.sceneryPathIndex || *segment.sceneryPathIndex == pathIndex);
}

std::optional<MapTrafficRoutePosition>
mapTrafficRoutePositionOnSpline(const MapTrafficRoute& route, int splineId,
                                std::size_t sceneryPathIndex, double splinePositionMeters,
                                std::size_t firstSegmentIndex) {
    if (splineId == 0 || !std::isfinite(splinePositionMeters) || splinePositionMeters < 0.0 ||
        firstSegmentIndex > route.segments.size() ||
        route.cumulativeEndDistances.size() != route.segments.size()) {
        throw std::invalid_argument(trafficInputError(
            "Map traffic spline-position inputs are invalid", "splineId=", splineId,
            "sceneryPathIndex=", sceneryPathIndex, "splinePositionMeters=", splinePositionMeters,
            "firstSegmentIndex=", firstSegmentIndex, "segments=", route.segments.size(),
            "cumulativeEndDistances=", route.cumulativeEndDistances.size()));
    }
    constexpr double positionToleranceMeters = 1.0e-6;
    for (std::size_t segmentIndex = firstSegmentIndex; segmentIndex < route.segments.size();
         ++segmentIndex) {
        const MapTrafficRouteSegment& segment = route.segments[segmentIndex];
        if (!mapTrafficSegmentMatchesTimetablePath(segment, splineId, sceneryPathIndex)) {
            continue;
        }
        const double routeSegmentStartMeters =
            segmentIndex == 0 ? 0.0 : route.cumulativeEndDistances[segmentIndex - 1];
        const double routeSegmentEndMeters = route.cumulativeEndDistances[segmentIndex];
        const double routeSegmentLengthMeters = routeSegmentEndMeters - routeSegmentStartMeters;
        const double splinePositionAtRouteStartMeters =
            segment.splineDistanceAtRouteStartMeters.value_or(
                segment.reversed ? segment.spline.placement.length : 0.0);
        const double routeOffsetMeters =
            segment.reversed ? splinePositionAtRouteStartMeters - splinePositionMeters
                             : splinePositionMeters - splinePositionAtRouteStartMeters;
        if (routeSegmentLengthMeters < 0.0 || !std::isfinite(routeSegmentLengthMeters) ||
            !std::isfinite(splinePositionAtRouteStartMeters) ||
            routeOffsetMeters < -positionToleranceMeters ||
            routeOffsetMeters > routeSegmentLengthMeters + positionToleranceMeters) {
            continue;
        }
        return MapTrafficRoutePosition{
            segmentIndex,
            routeSegmentStartMeters + std::clamp(routeOffsetMeters, 0.0, routeSegmentLengthMeters)};
    }
    return std::nullopt;
}

} // namespace openbus::map
