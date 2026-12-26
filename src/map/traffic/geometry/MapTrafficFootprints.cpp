#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"
#include "map/traffic/geometry/MapTrafficFootprintsInternal.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <cstddef>
#include <limits>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::actorFootprint;
using detail::actorFootprintsAt;
using detail::ActorFootprintSet;
using detail::articulatedRearCenterRouteDistance;
using detail::footprintsOverlapWithBroadPhase;
using detail::mapTrafficRouteSamplingCannotFail;
using detail::routeSegmentAtDistance;
using detail::splineDistanceAtRouteStart;
using detail::trafficInputError;
using detail::validateFootprint;

bool mapTrafficRoutePositionOnJunctionPath(const MapTrafficRoute& route, double distanceMeters) {
    if (route.segments.empty() || route.segments.size() != route.cumulativeEndDistances.size() ||
        !std::isfinite(distanceMeters) || !std::isfinite(route.totalLength) ||
        route.totalLength <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic junction-path query inputs are invalid", "segments=", route.segments.size(),
            "cumulativeEndDistances=", route.cumulativeEndDistances.size(),
            "distanceMeters=", distanceMeters, "totalLength=", route.totalLength));
    }
    const MapTrafficRouteSegment& segment = routeSegmentAtDistance(route, distanceMeters);
    return !segment.points.empty() || segment.pathRules.roundabout;
}

bool mapTrafficActorOnJunctionPath(const MapTrafficActor& actor, double distanceMeters) {
    if (!std::isfinite(distanceMeters) || !std::isfinite(actor.lengthMeters) ||
        actor.lengthMeters <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic junction actor query inputs are invalid", "distanceMeters=", distanceMeters,
            "lengthMeters=", actor.lengthMeters));
    }
    const auto bodyOnJunction = [&](double bodyCenter, double bodyLength) {
        const double halfLength = bodyLength * 0.5;
        return mapTrafficRoutePositionOnJunctionPath(actor.route, bodyCenter) ||
               mapTrafficRoutePositionOnJunctionPath(actor.route, bodyCenter - halfLength) ||
               mapTrafficRoutePositionOnJunctionPath(actor.route, bodyCenter + halfLength);
    };
    if (bodyOnJunction(distanceMeters, actor.lengthMeters)) {
        return true;
    }
    if (!actor.articulatedRear) {
        return false;
    }
    const double rearSearchLength =
        std::hypot(actor.articulatedRear->lengthMeters, actor.articulatedRear->widthMeters);
    return bodyOnJunction(articulatedRearCenterRouteDistance(actor, distanceMeters),
                          rearSearchLength);
}
namespace detail {

void validateFootprint(const MapTrafficObstacle& obstacle) {
    if (!std::all_of(obstacle.pose.position.begin(), obstacle.pose.position.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::isfinite(obstacle.pose.headingRadians) || !std::isfinite(obstacle.lengthMeters) ||
        obstacle.lengthMeters <= 0.0 || !std::isfinite(obstacle.widthMeters) ||
        obstacle.widthMeters <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic obstacle footprint is invalid", "x=", obstacle.pose.position[0],
            "y=", obstacle.pose.position[1], "z=", obstacle.pose.position[2],
            "headingRadians=", obstacle.pose.headingRadians, "lengthMeters=", obstacle.lengthMeters,
            "widthMeters=", obstacle.widthMeters));
    }
}

bool footprintsOverlap(const MapTrafficObstacle& a, const MapTrafficObstacle& b, double clearance) {
    if (std::abs(a.pose.position[2] - b.pose.position[2]) > 3.0) {
        return false;
    }
    const auto axes = [](double heading) {
        return std::array<std::array<double, 2>, 2>{
            std::array<double, 2>{std::sin(heading), std::cos(heading)},
            std::array<double, 2>{std::cos(heading), -std::sin(heading)}};
    };
    const auto aa = axes(a.pose.headingRadians);
    const auto ba = axes(b.pose.headingRadians);
    const double dx = b.pose.position[0] - a.pose.position[0];
    const double dy = b.pose.position[1] - a.pose.position[1];
    const auto dot = [](const auto& u, const auto& v) { return u[0] * v[0] + u[1] * v[1]; };
    for (const auto& axis : {aa[0], aa[1], ba[0], ba[1]}) {
        const double extent = (a.lengthMeters * std::abs(dot(axis, aa[0])) +
                               a.widthMeters * std::abs(dot(axis, aa[1])) +
                               b.lengthMeters * std::abs(dot(axis, ba[0])) +
                               b.widthMeters * std::abs(dot(axis, ba[1]))) *
                                  0.5 +
                              clearance;
        if (std::abs(dx * axis[0] + dy * axis[1]) >= extent) {
            return false;
        }
    }
    return true;
}

// Exact: rejects only pairs whose centres are too far apart for any SAT axis to overlap.
bool footprintsOverlapWithDiameters(const MapTrafficObstacle& first,
                                    const MapTrafficObstacle& second, double clearanceMeters,
                                    double firstDiameter, double secondDiameter) {
    if (std::abs(first.pose.position[2] - second.pose.position[2]) > 3.0) {
        return false;
    }
    const double deltaX = second.pose.position[0] - first.pose.position[0];
    const double deltaY = second.pose.position[1] - first.pose.position[1];
    // Clearance inflates both rectangles' sides, so their corners grow by sqrt(2).
    const double maximumCenterDistance = (firstDiameter + secondDiameter) * 0.5 +
                                         std::numbers::sqrt2 * std::max(0.0, clearanceMeters);
    if (deltaX * deltaX + deltaY * deltaY >= maximumCenterDistance * maximumCenterDistance) {
        return false;
    }
    return footprintsOverlap(first, second, clearanceMeters);
}

bool footprintsOverlapWithBroadPhase(const MapTrafficObstacle& first,
                                     const MapTrafficObstacle& second, double clearanceMeters) {
    if (std::abs(first.pose.position[2] - second.pose.position[2]) > 3.0) {
        return false;
    }
    return footprintsOverlapWithDiameters(first, second, clearanceMeters,
                                          std::hypot(first.lengthMeters, first.widthMeters),
                                          std::hypot(second.lengthMeters, second.widthMeters));
}

double footprintSeparation(const MapTrafficObstacle& a, const MapTrafficObstacle& b,
                           double clearance) {
    if (std::abs(a.pose.position[2] - b.pose.position[2]) > 3.0) {
        return std::numeric_limits<double>::infinity();
    }
    const auto axes = [](double heading) {
        return std::array<std::array<double, 2>, 2>{
            std::array<double, 2>{std::sin(heading), std::cos(heading)},
            std::array<double, 2>{std::cos(heading), -std::sin(heading)}};
    };
    const auto aa = axes(a.pose.headingRadians);
    const auto ba = axes(b.pose.headingRadians);
    const double dx = b.pose.position[0] - a.pose.position[0];
    const double dy = b.pose.position[1] - a.pose.position[1];
    const auto dot = [](const auto& u, const auto& v) { return u[0] * v[0] + u[1] * v[1]; };
    double separation = -std::numeric_limits<double>::infinity();
    for (const auto& axis : {aa[0], aa[1], ba[0], ba[1]}) {
        const double extent = (a.lengthMeters * std::abs(dot(axis, aa[0])) +
                               a.widthMeters * std::abs(dot(axis, aa[1])) +
                               b.lengthMeters * std::abs(dot(axis, ba[0])) +
                               b.widthMeters * std::abs(dot(axis, ba[1]))) *
                                  0.5 +
                              clearance;
        separation = std::max(separation, std::abs(dx * axis[0] + dy * axis[1]) - extent);
    }
    return separation;
}

MapTrafficObstacle actorFootprint(const MapTrafficActor& actor, double distance) {
    const auto pose = sampleMapTrafficActorPose(actor, distance);
    if (!pose) {
        throw std::invalid_argument(trafficInputError(
            "Cannot sample traffic driving route", "distanceMeters=", distance,
            "lateralOffsetMeters=", actor.lateralOffsetMeters,
            "routeTotalLength=", actor.route.totalLength, "segments=", actor.route.segments.size(),
            "cumulativeEndDistances=", actor.route.cumulativeEndDistances.size()));
    }
    return {*pose, actor.lengthMeters, actor.widthMeters};
}

MapTrafficObstacle articulatedRearFootprint(const MapTrafficActor& actor, double distance,
                                            const MapTrafficPose& frontPose) {
    const MapTrafficActor::ArticulatedRear& rear = *actor.articulatedRear;
    if (!std::isfinite(rear.lengthMeters) || rear.lengthMeters <= 0.0 ||
        !std::isfinite(rear.widthMeters) || rear.widthMeters <= 0.0) {
        throw std::invalid_argument("Articulated traffic rear footprint is invalid");
    }
    const MapTrafficPose rearPose =
        mapTrafficArticulatedRearPose(actor.route, distance, actor.lateralOffsetMeters, frontPose,
                                      rear.frontRearCouplingPoint, rear.rearFrontCouplingPoint);
    return {rearPose, rear.lengthMeters, rear.widthMeters};
}

double actorFootprintSearchDiameter(const MapTrafficActor& actor) {
    const double leadDiameter = std::hypot(actor.lengthMeters, actor.widthMeters);
    if (!actor.articulatedRear) {
        return leadDiameter;
    }
    const auto anchorRadius = [](const std::array<double, 3>& point) {
        return std::hypot(point[0], point[1]);
    };
    const double rearRadius =
        anchorRadius(actor.articulatedRear->frontRearCouplingPoint) +
        anchorRadius(actor.articulatedRear->rearFrontCouplingPoint) +
        std::hypot(actor.articulatedRear->lengthMeters, actor.articulatedRear->widthMeters) * 0.5;
    return std::max(leadDiameter, rearRadius * 2.0);
}

double actorRearExtentMeters(const MapTrafficActor& actor) {
    const double leadRearExtent = actor.lengthMeters * 0.5;
    if (!actor.articulatedRear) {
        return leadRearExtent;
    }
    const auto anchorRadius = [](const std::array<double, 3>& point) {
        return std::hypot(point[0], point[1]);
    };
    const MapTrafficActor::ArticulatedRear& rear = *actor.articulatedRear;
    return std::max(leadRearExtent, anchorRadius(rear.frontRearCouplingPoint) +
                                        anchorRadius(rear.rearFrontCouplingPoint) +
                                        std::hypot(rear.lengthMeters, rear.widthMeters) * 0.5);
}

double actorMaximumWidthMeters(const MapTrafficActor& actor) {
    return actor.articulatedRear ? std::max(actor.widthMeters, actor.articulatedRear->widthMeters)
                                 : actor.widthMeters;
}

ActorFootprintSet actorFootprintsAt(const MapTrafficActor& actor, double distance) {
    ActorFootprintSet result;
    result.values[result.count++] = actorFootprint(actor, distance);
    if (actor.articulatedRear) {
        const auto frontPose = sampleMapTrafficActorPose(actor, distance);
        if (!frontPose) {
            throw std::invalid_argument(trafficInputError(
                "Cannot sample articulated traffic lead route", "distanceMeters=", distance));
        }
        result.values[result.count++] = articulatedRearFootprint(actor, distance, *frontPose);
    }
    for (std::size_t index = 0; index < result.count; ++index) {
        validateFootprint(result.values[index]);
    }
    return result;
}

ActorLongitudinalExtents actorLongitudinalExtents(const MapTrafficActor& actor,
                                                  double distanceMeters) {
    const auto leadPose = sampleMapTrafficActorPose(actor, distanceMeters);
    if (!leadPose) {
        throw std::invalid_argument(trafficInputError(
            "Cannot sample traffic route for longitudinal footprint extents",
            "distanceMeters=", distanceMeters, "routeTotalLength=", actor.route.totalLength));
    }
    const double forwardX = std::sin(leadPose->headingRadians);
    const double forwardY = std::cos(leadPose->headingRadians);
    double minimum = std::numeric_limits<double>::infinity();
    double maximum = -std::numeric_limits<double>::infinity();
    const ActorFootprintSet footprints = actorFootprintsAt(actor, distanceMeters);
    for (std::size_t index = 0; index < footprints.count; ++index) {
        const MapTrafficObstacle& footprint = footprints.values[index];
        const double centerOffset =
            (footprint.pose.position[0] - leadPose->position[0]) * forwardX +
            (footprint.pose.position[1] - leadPose->position[1]) * forwardY;
        const double headingDifference = footprint.pose.headingRadians - leadPose->headingRadians;
        const double halfExtent = (footprint.lengthMeters * std::abs(std::cos(headingDifference)) +
                                   footprint.widthMeters * std::abs(std::sin(headingDifference))) *
                                  0.5;
        minimum = std::min(minimum, centerOffset - halfExtent);
        maximum = std::max(maximum, centerOffset + halfExtent);
    }
    return {std::max(0.0, maximum), std::max(0.0, -minimum)};
}

// Conservative: true only when sampleMapTrafficRoute cannot return nullopt for any finite
// distance, so footprint and curve-limit queries on this route can never throw.
bool mapTrafficRouteSamplingCannotFail(const MapTrafficRoute& route, double lateralOffsetMeters) {
    if (route.segments.empty() || route.segments.size() != route.cumulativeEndDistances.size() ||
        !std::isfinite(route.totalLength) || route.totalLength <= 0.0 ||
        !std::isfinite(lateralOffsetMeters)) {
        return false;
    }
    if (route.loopStartDistance &&
        (!std::isfinite(*route.loopStartDistance) || *route.loopStartDistance < 0.0 ||
         *route.loopStartDistance >= route.totalLength)) {
        return false;
    }
    double segmentStart = 0.0;
    for (std::size_t index = 0; index < route.segments.size(); ++index) {
        const double segmentEnd = route.cumulativeEndDistances[index];
        if (!std::isfinite(segmentEnd) || !(segmentEnd > segmentStart)) {
            return false;
        }
        const MapTrafficRouteSegment& segment = route.segments[index];
        if (!segment.points.empty()) {
            if (segment.points.size() < 2) {
                return false;
            }
            for (const auto& point : segment.points) {
                if (!std::all_of(point.begin(), point.end(),
                                 [](double value) { return std::isfinite(value); })) {
                    return false;
                }
            }
            // Sampling always resolves on the last edge when it has a positive length.
            const auto& from = segment.points[segment.points.size() - 2];
            const auto& to = segment.points.back();
            if (!(std::hypot(to[0] - from[0], to[1] - from[1], to[2] - from[2]) > 0.0)) {
                return false;
            }
        } else {
            const MapSplinePlacement& spline = segment.spline.placement;
            const double startX =
                static_cast<double>(segment.spline.tileX) * segment.spline.coordinates.tileSize +
                spline.localX;
            const double startY =
                static_cast<double>(segment.spline.tileY) * segment.spline.coordinates.tileSize +
                spline.localY;
            // Magnitudes this small keep every intermediate in sampleMapSpline finite
            // (distance / radius <= 1e23 because curved radii exceed 1e-8).
            constexpr double safeMagnitude = 1.0e15;
            if (!spline.geometryValid || !std::isfinite(spline.length) || spline.length <= 0.0 ||
                spline.length > safeMagnitude || !(std::abs(startX) <= safeMagnitude) ||
                !(std::abs(startY) <= safeMagnitude) ||
                !(std::abs(spline.rotationDegrees) <= safeMagnitude) ||
                !(std::abs(spline.radius) <= safeMagnitude)) {
                return false;
            }
            // Spline distance is monotonic in the clamped segment distance, so checking both
            // ends covers every sample in this segment.
            const double segmentLength = segmentEnd - segmentStart;
            const double startDistance = splineDistanceAtRouteStart(segment);
            const double endDistance =
                startDistance + (segment.reversed ? -segmentLength : segmentLength);
            const auto withinSpline = [&](double splineDistance) {
                return std::isfinite(splineDistance) && splineDistance >= -1.0e-6 &&
                       splineDistance <= spline.length + 1.0e-6;
            };
            if (!withinSpline(startDistance) || !withinSpline(endDistance)) {
                return false;
            }
        }
        segmentStart = segmentEnd;
    }
    return true;
}

} // namespace detail

MapTrafficPose mapTrafficArticulatedRearPose(const MapTrafficRoute& route,
                                             double frontRouteDistanceMeters,
                                             double lateralOffsetMeters,
                                             const MapTrafficPose& frontPose,
                                             const std::array<double, 3>& frontRearCouplingPoint,
                                             const std::array<double, 3>& rearFrontCouplingPoint) {
    const auto finitePoint = [](const std::array<double, 3>& point) {
        return std::all_of(point.begin(), point.end(),
                           [](double value) { return std::isfinite(value); });
    };
    if (!std::isfinite(frontRouteDistanceMeters) || !std::isfinite(lateralOffsetMeters) ||
        !std::all_of(frontPose.position.begin(), frontPose.position.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::isfinite(frontPose.headingRadians) || !std::isfinite(frontPose.pitchRadians) ||
        !std::isfinite(frontPose.rollRadians) || !finitePoint(frontRearCouplingPoint) ||
        !finitePoint(rearFrontCouplingPoint)) {
        throw std::invalid_argument("Articulated traffic placement values must be finite");
    }
    const auto rotate = [](const std::array<double, 3>& point, double yawDegrees) {
        const double yaw = std::remainder(yawDegrees, 360.0) * std::numbers::pi / 180.0;
        const double cosine = std::cos(yaw);
        const double sine = std::sin(yaw);
        return std::array<double, 3>{cosine * point[0] - sine * point[1],
                                     sine * point[0] + cosine * point[1], point[2]};
    };
    const std::array<double, 3> frontAnchorOffset = rotate(
        frontRearCouplingPoint, mapTrafficHeadingToVehicleYawDegrees(frontPose.headingRadians));
    MapTrafficPose rearPose = frontPose;
    std::array<double, 3> jointPosition = frontPose.position;
    for (std::size_t axis = 0; axis < jointPosition.size(); ++axis) {
        jointPosition[axis] += frontAnchorOffset[axis];
    }
    const double forwardOffsetMeters = frontAnchorOffset[0] * std::sin(frontPose.headingRadians) +
                                       frontAnchorOffset[1] * std::cos(frontPose.headingRadians);
    if (const auto jointPose = sampleMapTrafficRoute(
            route, frontRouteDistanceMeters + forwardOffsetMeters, lateralOffsetMeters)) {
        rearPose.headingRadians = jointPose->headingRadians;
        rearPose.splineId = jointPose->splineId;
        rearPose.pitchRadians = jointPose->pitchRadians;
        rearPose.rollRadians = jointPose->rollRadians;
    }
    const std::array<double, 3> rearAnchorOffset = rotate(
        rearFrontCouplingPoint, mapTrafficHeadingToVehicleYawDegrees(rearPose.headingRadians));
    for (std::size_t axis = 0; axis < rearPose.position.size(); ++axis) {
        rearPose.position[axis] = jointPosition[axis] - rearAnchorOffset[axis];
        if (!std::isfinite(rearPose.position[axis])) {
            throw std::overflow_error("Articulated traffic placement is outside finite range");
        }
    }
    return rearPose;
}

namespace detail {

double articulatedRearCenterRouteDistance(const MapTrafficActor& actor, double distanceMeters) {
    if (!actor.articulatedRear) {
        return distanceMeters;
    }
    const MapTrafficActor::ArticulatedRear& rear = *actor.articulatedRear;
    const auto finitePoint = [](const std::array<double, 3>& point) {
        return std::all_of(point.begin(), point.end(),
                           [](double value) { return std::isfinite(value); });
    };
    if (!std::isfinite(rear.lengthMeters) || rear.lengthMeters <= 0.0 ||
        !std::isfinite(rear.widthMeters) || rear.widthMeters <= 0.0 ||
        !finitePoint(rear.frontRearCouplingPoint) || !finitePoint(rear.rearFrontCouplingPoint)) {
        throw std::invalid_argument("Articulated traffic rear footprint is invalid");
    }
    const auto leadPose = sampleMapTrafficActorPose(actor, distanceMeters);
    if (!leadPose) {
        throw std::invalid_argument(trafficInputError(
            "Cannot sample articulated traffic lead route", "distanceMeters=", distanceMeters));
    }
    const auto rotate = [](const std::array<double, 3>& point, double yawDegrees) {
        const double yaw = std::remainder(yawDegrees, 360.0) * std::numbers::pi / 180.0;
        const double cosine = std::cos(yaw);
        const double sine = std::sin(yaw);
        return std::array<double, 3>{cosine * point[0] - sine * point[1],
                                     sine * point[0] + cosine * point[1], point[2]};
    };
    const auto frontAnchor = rotate(rear.frontRearCouplingPoint,
                                    mapTrafficHeadingToVehicleYawDegrees(leadPose->headingRadians));
    const double frontAnchorDistance = frontAnchor[0] * std::sin(leadPose->headingRadians) +
                                       frontAnchor[1] * std::cos(leadPose->headingRadians);
    const double jointDistance = distanceMeters + frontAnchorDistance;
    const auto jointPose =
        sampleMapTrafficRoute(actor.route, jointDistance, actor.lateralOffsetMeters);
    const double rearHeading = jointPose ? jointPose->headingRadians : leadPose->headingRadians;
    const auto rearAnchor =
        rotate(rear.rearFrontCouplingPoint, mapTrafficHeadingToVehicleYawDegrees(rearHeading));
    const double rearAnchorDistance =
        rearAnchor[0] * std::sin(rearHeading) + rearAnchor[1] * std::cos(rearHeading);
    return jointDistance - rearAnchorDistance;
}

} // namespace detail

std::vector<MapTrafficObstacle> mapTrafficActorFootprints(const MapTrafficActor& actor,
                                                          double distanceMeters) {
    const ActorFootprintSet footprints = actorFootprintsAt(actor, distanceMeters);
    std::vector<MapTrafficObstacle> result;
    result.assign(footprints.values.begin(),
                  footprints.values.begin() + static_cast<std::ptrdiff_t>(footprints.count));
    return result;
}

bool mapTrafficActorHasClearance(const MapTrafficActor& actor, double distanceMeters,
                                 const std::vector<MapTrafficObstacle>& obstacles,
                                 double clearanceMeters) {
    for (const MapTrafficObstacle& footprint : mapTrafficActorFootprints(actor, distanceMeters)) {
        if (!mapTrafficHasClearance(footprint, obstacles, clearanceMeters)) {
            return false;
        }
    }
    return true;
}

MapTrafficDrivingRouteMetadata analyzeMapTrafficDrivingRoute(const MapTrafficRoute& route) {
    std::size_t routeHash = 0;
    const auto combineRouteHash = [&](std::size_t value) {
        routeHash ^= value + std::size_t{0x9e3779b9} + (routeHash << 6) + (routeHash >> 2);
    };
    combineRouteHash(std::hash<bool>{}(route.closed));
    combineRouteHash(std::hash<bool>{}(route.loopStartDistance.has_value()));
    if (route.loopStartDistance.has_value()) {
        combineRouteHash(std::hash<double>{}(*route.loopStartDistance));
    }
    combineRouteHash(std::hash<double>{}(route.totalLength));
    for (const double endDistance : route.cumulativeEndDistances) {
        combineRouteHash(std::hash<double>{}(endDistance));
    }
    combineRouteHash(route.segments.size());
    for (const MapTrafficRouteSegment& segment : route.segments) {
        combineRouteHash(std::hash<bool>{}(segment.reversed));
        combineRouteHash(std::hash<double>{}(segment.pathLateralMeters));
        combineRouteHash(std::hash<double>{}(segment.pathHeightMeters));
        combineRouteHash(segment.points.empty() ? 0U : 1U);
        if (segment.points.empty()) {
            combineRouteHash(std::hash<int>{}(segment.spline.placement.splineId));
            combineRouteHash(std::hash<int>{}(segment.spline.tileX));
            combineRouteHash(std::hash<int>{}(segment.spline.tileY));
            combineRouteHash(std::hash<double>{}(splineDistanceAtRouteStart(segment)));
        } else {
            for (const auto& point : segment.points) {
                for (const double coordinate : point) {
                    combineRouteHash(std::hash<double>{}(coordinate));
                }
            }
        }
    }
    return {routeHash, mapTrafficRouteSamplingCannotFail(route, 0.0)};
}

bool mapTrafficActorBehindObstacle(const MapTrafficActor& actor, const MapTrafficObstacle& obstacle,
                                   double maximumGapMeters) {
    if (!std::isfinite(maximumGapMeters) || maximumGapMeters < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Maximum traffic following gap must be finite and non-negative",
                              "maximumGapMeters=", maximumGapMeters));
    }
    validateFootprint(obstacle);
    const MapTrafficObstacle actorPosition = actorFootprint(actor, actor.distanceMeters);
    validateFootprint(actorPosition);
    const double heading = actorPosition.pose.headingRadians;
    if (std::cos(heading - obstacle.pose.headingRadians) < 0.7) {
        return false;
    }
    const double deltaX = obstacle.pose.position[0] - actorPosition.pose.position[0];
    const double deltaY = obstacle.pose.position[1] - actorPosition.pose.position[1];
    const double bumperGap = deltaX * std::sin(heading) + deltaY * std::cos(heading) -
                             (actor.lengthMeters + obstacle.lengthMeters) * 0.5;
    const double lateralGap = std::abs(deltaX * std::cos(heading) - deltaY * std::sin(heading)) -
                              (actor.widthMeters + obstacle.widthMeters) * 0.5;
    return bumperGap >= 0.0 && bumperGap <= maximumGapMeters && lateralGap <= 0.75;
}

bool mapTrafficHasClearance(const MapTrafficObstacle& vehicle,
                            const std::vector<MapTrafficObstacle>& obstacles,
                            double clearanceMeters) {
    validateFootprint(vehicle);
    if (!std::isfinite(clearanceMeters) || clearanceMeters < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Traffic clearance must be finite and non-negative",
                              "clearanceMeters=", clearanceMeters));
    }
    for (const auto& obstacle : obstacles) {
        validateFootprint(obstacle);
        if (footprintsOverlapWithBroadPhase(vehicle, obstacle, clearanceMeters)) {
            return false;
        }
    }
    return true;
}

} // namespace openbus::map
