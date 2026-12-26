#include "map/traffic/MapTrafficRuntime.h"

#include "map/geometry/MapSplineGeometry.h"
#include "map/MapTileWindow.h"
#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::routeSegmentAtDistance;
using detail::sampleMapTrafficRouteRaw;
using detail::segmentsAreContinuousOnSameSpline;
using detail::splineDistanceAtRouteStart;
using detail::trafficInputError;

namespace {

double splineDistanceAtRouteStartImpl(const MapTrafficRouteSegment& segment) {
    return segment.splineDistanceAtRouteStartMeters.value_or(
        segment.reversed ? segment.spline.placement.length : 0.0);
}

} // namespace

bool detail::segmentsAreContinuousOnSameSpline(const MapTrafficRouteSegment& incoming,
                                               double incomingLength,
                                               const MapTrafficRouteSegment& outgoing) {
    if (!incoming.points.empty() || !outgoing.points.empty() ||
        incoming.spline.placement.splineId != outgoing.spline.placement.splineId ||
        incoming.spline.tileX != outgoing.spline.tileX ||
        incoming.spline.tileY != outgoing.spline.tileY || incoming.reversed != outgoing.reversed) {
        return false;
    }

    const double expectedStart = splineDistanceAtRouteStart(incoming) +
                                 (incoming.reversed ? -incomingLength : incomingLength);
    return std::abs(expectedStart - detail::splineDistanceAtRouteStart(outgoing)) <= 1.0e-6;
}

namespace {

std::optional<MapTrafficPose> sampleMapTrafficRouteRawImpl(const MapTrafficRoute& route,
                                                           double distanceMeters,
                                                           double lateralOffsetMeters) {
    if (route.segments.empty() || route.segments.size() != route.cumulativeEndDistances.size() ||
        !std::isfinite(route.totalLength) || route.totalLength <= 0.0 ||
        !std::isfinite(distanceMeters) || !std::isfinite(lateralOffsetMeters)) {
        return std::nullopt;
    }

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
    const double segmentStart =
        segmentIndex == 0 ? 0.0 : route.cumulativeEndDistances[segmentIndex - 1];
    const double routeSegmentLength = route.cumulativeEndDistances[segmentIndex] - segmentStart;
    const MapTrafficRouteSegment& routeSegment = route.segments[segmentIndex];
    const MapSplinePlacement& spline = routeSegment.spline.placement;
    if (!routeSegment.points.empty()) {
        const auto edgeHeading = [&](std::size_t edge) {
            const auto& from = routeSegment.points[edge];
            const auto& to = routeSegment.points[edge + 1];
            return std::atan2(to[0] - from[0], to[1] - from[1]);
        };
        const auto vertexHeading = [&](std::size_t vertex) {
            const std::size_t count = routeSegment.points.size();
            if (count == 2) {
                return edgeHeading(0);
            }
            // Recover smooth tangents from tessellated arcs, including both endpoints.
            const std::size_t before = vertex == 0 ? 0 : vertex - 1;
            const std::size_t after = vertex + 1 >= count ? count - 2 : vertex;
            if (before == after) {
                const bool first = vertex == 0;
                const double heading = edgeHeading(before);
                const double difference =
                    first ? edgeHeading(1) - heading : heading - edgeHeading(before - 1);
                return heading +
                       (first ? -0.5 : 0.5) * std::remainder(difference, 2.0 * std::numbers::pi);
            }
            const double heading = edgeHeading(before);
            return heading +
                   0.5 * std::remainder(edgeHeading(after) - heading, 2.0 * std::numbers::pi);
        };
        double remaining = routeDistance - segmentStart;
        for (std::size_t index = 1; index < routeSegment.points.size(); ++index) {
            const auto& from = routeSegment.points[index - 1];
            const auto& to = routeSegment.points[index];
            const double dx = to[0] - from[0];
            const double dy = to[1] - from[1];
            const double dz = to[2] - from[2];
            const double length = std::hypot(dx, dy, dz);
            if (length <= 0.0) {
                continue;
            }
            if (remaining <= length || index + 1 == routeSegment.points.size()) {
                const double fraction = std::clamp(remaining / length, 0.0, 1.0);
                const double fromHeading = vertexHeading(index - 1);
                const double heading =
                    fromHeading + fraction * std::remainder(vertexHeading(index) - fromHeading,
                                                            2.0 * std::numbers::pi);
                const auto offset = mapSplineRightOffset(heading, lateralOffsetMeters);
                const double horizontalLength = std::hypot(dx, dy);
                const double pitch =
                    std::atan2(dz, horizontalLength > 1.0e-9 ? horizontalLength : length);
                return MapTrafficPose{{from[0] + dx * fraction + offset[0],
                                       from[1] + dy * fraction + offset[1],
                                       from[2] + dz * fraction},
                                      heading,
                                      spline.splineId,
                                      pitch,
                                      0.0};
            }
            remaining -= length;
        }
        return std::nullopt;
    }
    if (!spline.geometryValid || spline.length <= 0.0) {
        return std::nullopt;
    }

    const double segmentDistance =
        std::clamp(routeDistance - segmentStart, 0.0, routeSegmentLength);
    const double splineDistance = splineDistanceAtRouteStart(routeSegment) +
                                  (routeSegment.reversed ? -segmentDistance : segmentDistance);
    if (splineDistance < -1.0e-6 || splineDistance > spline.length + 1.0e-6) {
        return std::nullopt;
    }
    const double boundedSplineDistance = std::clamp(splineDistance, 0.0, spline.length);
    const auto transform =
        routeSegment.spline.coordinates.tile(routeSegment.spline.tileX, routeSegment.spline.tileY);
    const double tileOriginX = transform.originX;
    const double tileOriginY = transform.originY;
    const auto center = sampleMapSpline(tileOriginX + spline.localX, tileOriginY + spline.localY,
                                        spline.rotationDegrees, spline.length, spline.radius,
                                        boundedSplineDistance);
    if (!center.has_value()) {
        return std::nullopt;
    }

    const double heading =
        center->headingRadians + (routeSegment.reversed ? std::numbers::pi : 0.0);
    const double splineLateral =
        routeSegment.pathLateralMeters +
        (routeSegment.reversed ? -lateralOffsetMeters : lateralOffsetMeters);
    const std::array<double, 2> offset =
        mapSplineRightOffset(center->headingRadians, splineLateral);
    const double progress = boundedSplineDistance / spline.length;
    const double cant = spline.cantStart + (spline.cantEnd - spline.cantStart) * progress;
    const double skew = spline.skewStart + (spline.skewEnd - spline.skewStart) * progress;
    const double skewShift = splineLateral * skew;
    const double elevation = mapSplineElevation(
        spline.elevation, spline.length, spline.gradientStart, spline.gradientEnd,
        spline.elevated ? std::optional<double>(spline.heightDelta) : std::nullopt,
        boundedSplineDistance + skewShift);

    const auto sampleSurface = [&](double distance) -> std::optional<std::array<double, 3>> {
        const auto surfaceCenter =
            sampleMapSpline(tileOriginX + spline.localX, tileOriginY + spline.localY,
                            spline.rotationDegrees, spline.length, spline.radius, distance);
        if (!surfaceCenter.has_value()) {
            return std::nullopt;
        }
        const double surfaceProgress = distance / spline.length;
        const double surfaceCant =
            spline.cantStart + (spline.cantEnd - spline.cantStart) * surfaceProgress;
        const double surfaceSkew =
            spline.skewStart + (spline.skewEnd - spline.skewStart) * surfaceProgress;
        const double surfaceSkewShift = splineLateral * surfaceSkew;
        const double surfaceElevation = mapSplineElevation(
            spline.elevation, spline.length, spline.gradientStart, spline.gradientEnd,
            spline.elevated ? std::optional<double>(spline.heightDelta) : std::nullopt,
            distance + surfaceSkewShift);
        const auto surfaceOffset =
            mapSplineRightOffset(surfaceCenter->headingRadians, splineLateral);
        std::array<double, 3> point{surfaceCenter->x + surfaceOffset[0] +
                                        std::sin(surfaceCenter->headingRadians) * surfaceSkewShift,
                                    surfaceCenter->y + surfaceOffset[1] +
                                        std::cos(surfaceCenter->headingRadians) * surfaceSkewShift,
                                    surfaceElevation +
                                        mapSplineCantHeightOffset(splineLateral, surfaceCant) +
                                        routeSegment.pathHeightMeters};
        point[0] = tileOriginX + (point[0] - tileOriginX) * transform.scaleX;
        point[1] = tileOriginY + (point[1] - tileOriginY) * transform.scaleY;
        return point;
    };
    const double routeDirection = routeSegment.reversed ? -1.0 : 1.0;
    const double beforeDistance =
        std::clamp(boundedSplineDistance - routeDirection * 0.5, 0.0, spline.length);
    const double afterDistance =
        std::clamp(boundedSplineDistance + routeDirection * 0.5, 0.0, spline.length);
    const auto beforeSurface = sampleSurface(beforeDistance);
    const auto afterSurface = sampleSurface(afterDistance);
    double pitch = 0.0;
    if (beforeSurface.has_value() && afterSurface.has_value()) {
        const double horizontal = std::hypot((*afterSurface)[0] - (*beforeSurface)[0],
                                             (*afterSurface)[1] - (*beforeSurface)[1]);
        pitch = std::atan2((*afterSurface)[2] - (*beforeSurface)[2], horizontal);
    }
    const double bank = mapSplineCantBankRadians(splineLateral, cant);
    const double roll = routeSegment.reversed ? bank : -bank;

    return MapTrafficPose{
        {tileOriginX +
             (center->x - tileOriginX + offset[0] + std::sin(center->headingRadians) * skewShift) *
                 transform.scaleX,
         tileOriginY +
             (center->y - tileOriginY + offset[1] + std::cos(center->headingRadians) * skewShift) *
                 transform.scaleY,
         elevation + mapSplineCantHeightOffset(splineLateral, cant) +
             routeSegment.pathHeightMeters},
        std::atan2(std::sin(heading) * transform.scaleX, std::cos(heading) * transform.scaleY),
        spline.splineId,
        pitch,
        roll};
}

} // namespace

double detail::splineDistanceAtRouteStart(const MapTrafficRouteSegment& segment) {
    return splineDistanceAtRouteStartImpl(segment);
}

std::optional<MapTrafficPose> detail::sampleMapTrafficRouteRaw(const MapTrafficRoute& route,
                                                               double distanceMeters,
                                                               double lateralOffsetMeters) {
    return sampleMapTrafficRouteRawImpl(route, distanceMeters, lateralOffsetMeters);
}

bool mapTrafficRouteSegmentClearsWater(const MapTrafficRouteSegment& segment,
                                       const WaterData& water, double tileSize,
                                       double clearanceMeters) {
    if (!std::isfinite(tileSize) || tileSize <= 0.0 || !std::isfinite(clearanceMeters) ||
        clearanceMeters < 0.0) {
        throw std::invalid_argument(trafficInputError("Water clearance inputs are invalid",
                                                      "tileSize=", tileSize,
                                                      "clearanceMeters=", clearanceMeters));
    }
    if (water.surfaces.empty()) {
        return true;
    }

    const double segmentLength = [&] {
        if (segment.points.empty()) {
            return segment.spline.placement.length;
        }
        double length = 0.0;
        for (std::size_t index = 1; index < segment.points.size(); ++index) {
            const auto& previous = segment.points[index - 1];
            const auto& current = segment.points[index];
            length += std::hypot(current[0] - previous[0], current[1] - previous[1],
                                 current[2] - previous[2]);
        }
        return length;
    }();
    if (!std::isfinite(segmentLength) || segmentLength <= 0.0) {
        return false;
    }

    MapTrafficRoute route;
    route.segments.push_back(segment);
    route.totalLength = segmentLength;
    route.cumulativeEndDistances.push_back(segmentLength);
    const MapTileTransform tile =
        segment.spline.coordinates.tile(segment.spline.tileX, segment.spline.tileY);
    const double tileWidth = tileSize * tile.scaleX;
    const double tileHeight = tileSize * tile.scaleY;
    constexpr double sampleSpacingMeters = 2.0;

    const auto clearsAt = [&](double distance) {
        const std::optional<MapTrafficPose> pose = sampleMapTrafficRouteRaw(route, distance, 0.0);
        if (!pose) {
            return false;
        }
        const double x = (pose->position[0] - tile.originX) / tileWidth;
        const double y = (pose->position[1] - tile.originY) / tileHeight;
        if (x < 0.0 || x > 1.0 || y < 0.0 || y > 1.0) {
            return true;
        }

        double waterHeight = -std::numeric_limits<double>::infinity();
        for (const WaterSurface& surface : water.surfaces) {
            const auto& h = surface.heights;
            if (std::any_of(h.begin(), h.end(),
                            [](float height) { return !std::isfinite(height); })) {
                throw std::invalid_argument("Water surface has a non-finite corner height");
            }
            const double height = x >= y ? h[0] * (1.0 - x) + h[1] * (x - y) + h[3] * y
                                         : h[0] * (1.0 - y) + h[3] * x + h[2] * (y - x);
            waterHeight = (std::max)(waterHeight, height);
        }
        return pose->position[2] >= waterHeight + clearanceMeters;
    };

    for (double distance = 0.0; distance < segmentLength; distance += sampleSpacingMeters) {
        if (!clearsAt(distance)) {
            return false;
        }
    }
    return clearsAt(segmentLength);
}

std::optional<MapTrafficPose> sampleMapTrafficRoute(const MapTrafficRoute& route,
                                                    double distanceMeters,
                                                    double lateralOffsetMeters) {
    const std::optional<MapTrafficPose> rawPose =
        sampleMapTrafficRouteRaw(route, distanceMeters, lateralOffsetMeters);
    if (!rawPose || route.segments.size() < 2) {
        return rawPose;
    }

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

    struct Transition {
        double distance = 0.0;
        double incomingLength = 0.0;
        double outgoingLength = 0.0;
        bool loopSeam = false;
    };
    const auto segmentLength = [&](std::size_t index) {
        const double start = index == 0 ? 0.0 : route.cumulativeEndDistances[index - 1];
        return route.cumulativeEndDistances[index] - start;
    };
    std::optional<Transition> selected;
    double selectedHalfWindow = 0.0;
    double transitionDistance = std::numeric_limits<double>::infinity();
    double queryDistance = routeDistance;
    const auto considerTransition = [&](const Transition& transition) {
        const double halfWindow =
            std::min({2.0, transition.incomingLength * 0.25, transition.outgoingLength * 0.25});
        if (halfWindow < 0.1) {
            return;
        }
        double unwrappedDistance = routeDistance;
        if (transition.loopSeam) {
            if (route.closed) {
                if (unwrappedDistance < halfWindow) {
                    unwrappedDistance += route.totalLength;
                }
            } else if (route.loopStartDistance &&
                       unwrappedDistance < *route.loopStartDistance + halfWindow) {
                unwrappedDistance += route.totalLength - *route.loopStartDistance;
            }
        }
        const double distanceToTransition = std::abs(unwrappedDistance - transition.distance);
        if (distanceToTransition <= halfWindow && distanceToTransition < transitionDistance) {
            selected = transition;
            selectedHalfWindow = halfWindow;
            transitionDistance = distanceToTransition;
            queryDistance = unwrappedDistance;
        }
    };

    const double transitionSearchStart = std::max(0.0, routeDistance - 2.0);
    const double transitionSearchEnd = routeDistance + 2.0;
    auto boundary = std::lower_bound(route.cumulativeEndDistances.begin(),
                                     route.cumulativeEndDistances.end(), transitionSearchStart);
    for (std::size_t index =
             static_cast<std::size_t>(boundary - route.cumulativeEndDistances.begin());
         index + 1 < route.segments.size() &&
         route.cumulativeEndDistances[index] <= transitionSearchEnd;
         ++index) {
        if (route.segments[index].points.empty() && route.segments[index + 1].points.empty() &&
            !segmentsAreContinuousOnSameSpline(route.segments[index], segmentLength(index),
                                               route.segments[index + 1])) {
            considerTransition({route.cumulativeEndDistances[index], segmentLength(index),
                                segmentLength(index + 1), false});
        }
    }
    if ((route.closed || route.loopStartDistance.has_value()) &&
        route.segments.back().points.empty()) {
        std::size_t loopSegment = 0;
        if (route.loopStartDistance) {
            const auto end =
                std::lower_bound(route.cumulativeEndDistances.begin(),
                                 route.cumulativeEndDistances.end(), *route.loopStartDistance);
            loopSegment =
                end == route.cumulativeEndDistances.end()
                    ? route.segments.size() - 1
                    : static_cast<std::size_t>(end - route.cumulativeEndDistances.begin());
        }
        if (route.segments[loopSegment].points.empty()) {
            considerTransition({route.totalLength, segmentLength(route.segments.size() - 1),
                                segmentLength(loopSegment), true});
        }
    }
    if (!selected.has_value()) {
        return rawPose;
    }

    const double beginDistance = selected->distance - selectedHalfWindow;
    const double endDistance = selected->distance + selectedHalfWindow;
    const auto beginPose = sampleMapTrafficRouteRaw(route, beginDistance, lateralOffsetMeters);
    const auto endPose = sampleMapTrafficRouteRaw(route, endDistance, lateralOffsetMeters);
    const auto beforeJoin =
        sampleMapTrafficRouteRaw(route, selected->distance - 1.0e-4, lateralOffsetMeters);
    const auto afterJoin =
        sampleMapTrafficRouteRaw(route, selected->distance + 1.0e-4, lateralOffsetMeters);
    if (!beginPose || !endPose || !beforeJoin || !afterJoin ||
        std::hypot(beforeJoin->position[0] - afterJoin->position[0],
                   beforeJoin->position[1] - afterJoin->position[1],
                   beforeJoin->position[2] - afterJoin->position[2]) > 0.75) {
        return rawPose;
    }

    const double t =
        std::clamp((queryDistance - beginDistance) / (endDistance - beginDistance), 0.0, 1.0);
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
    const double h10 = t3 - 2.0 * t2 + t;
    const double h01 = -2.0 * t3 + 3.0 * t2;
    const double h11 = t3 - t2;
    const double tangentLength = endDistance - beginDistance;
    MapTrafficPose result = *rawPose;
    result.position[0] =
        h00 * beginPose->position[0] + h10 * tangentLength * std::sin(beginPose->headingRadians) +
        h01 * endPose->position[0] + h11 * tangentLength * std::sin(endPose->headingRadians);
    result.position[1] =
        h00 * beginPose->position[1] + h10 * tangentLength * std::cos(beginPose->headingRadians) +
        h01 * endPose->position[1] + h11 * tangentLength * std::cos(endPose->headingRadians);
    result.position[2] =
        beginPose->position[2] + (endPose->position[2] - beginPose->position[2]) * t;

    const double dh00 = 6.0 * t2 - 6.0 * t;
    const double dh10 = 3.0 * t2 - 4.0 * t + 1.0;
    const double dh01 = -6.0 * t2 + 6.0 * t;
    const double dh11 = 3.0 * t2 - 2.0 * t;
    const double tangentX =
        dh00 * beginPose->position[0] + dh10 * tangentLength * std::sin(beginPose->headingRadians) +
        dh01 * endPose->position[0] + dh11 * tangentLength * std::sin(endPose->headingRadians);
    const double tangentY =
        dh00 * beginPose->position[1] + dh10 * tangentLength * std::cos(beginPose->headingRadians) +
        dh01 * endPose->position[1] + dh11 * tangentLength * std::cos(endPose->headingRadians);
    if (std::hypot(tangentX, tangentY) > 1.0e-6) {
        result.headingRadians = std::atan2(tangentX, tangentY);
    } else {
        result.headingRadians =
            beginPose->headingRadians +
            t * std::remainder(endPose->headingRadians - beginPose->headingRadians,
                               2.0 * std::numbers::pi);
    }
    return result;
}

} // namespace openbus::map
