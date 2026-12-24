#include "map/MapTrafficRuntime.h"

#include "core/Environment.h"
#include "core/PerfTrace.h"
#include "map/MapSplineGeometry.h"
#include "map/MapTileWindow.h"

#include <algorithm>
#include <atomic>
#include <charconv>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <numbers>
#include <map>
#include <limits>
#include <numeric>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "map/MapTrafficRuntimeInternal.h"

namespace openbus::map {
using detail::mapTrafficCurveFitsMinimumTurnRadius;
using detail::mapTrafficCurveSpeedLimitFromCurvature;
using detail::mapTrafficRouteCurvatureAt;
using detail::mapTrafficRouteCurvatureFromPoses;
using detail::routeSegmentAtDistance;
using detail::sampleMapTrafficRouteRaw;
using detail::splineDistanceAtRouteStart;
using detail::trafficBrakingDeceleration;
using detail::trafficInputError;

namespace {
double articulatedRearCenterRouteDistance(const MapTrafficActor& actor, double distanceMeters);
}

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
namespace {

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

struct ActorFootprintSet {
    std::array<MapTrafficObstacle, 2> values = {};
    std::size_t count = 0;
};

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

struct ActorLongitudinalExtents {
    double frontMeters = 0.0;
    double rearMeters = 0.0;
};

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

} // namespace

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

namespace {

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

} // namespace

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

namespace {

struct TrafficSignalApproach {
    const MapTrafficSignalSchedule* schedule = nullptr;
    double distanceToStopMeters = 0.0;
    std::size_t segmentIndex = 0;
    double distanceToEntryMeters = 0.0;
};

std::optional<TrafficSignalApproach> nextTrafficSignalApproach(const MapTrafficActor& actor) {
    const MapTrafficRoute& route = actor.route;
    if (route.segments.size() != route.cumulativeEndDistances.size() ||
        !std::isfinite(actor.distanceMeters) || actor.distanceMeters < 0.0) {
        return std::nullopt;
    }

    std::optional<TrafficSignalApproach> nearest;
    double segmentStart = 0.0;
    for (std::size_t index = 0; index < route.segments.size(); ++index) {
        const MapTrafficRouteSegment& segment = route.segments[index];
        const double segmentEnd = route.cumulativeEndDistances[index];
        if (!segment.trafficSignal.has_value() || !std::isfinite(segmentEnd) ||
            segmentEnd <= segmentStart) {
            segmentStart = segmentEnd;
            continue;
        }

        double distanceToSegmentStart = 0.0;
        if (segmentStart <= 1.0e-9 && actor.distanceMeters <= 1.0e-9) {
            distanceToSegmentStart = 0.0;
        } else if (actor.distanceMeters < segmentStart) {
            distanceToSegmentStart = segmentStart - actor.distanceMeters;
        } else if (actor.distanceMeters <= segmentEnd) {
            if (route.closed) {
                distanceToSegmentStart = route.totalLength - actor.distanceMeters + segmentStart;
            } else if (route.loopStartDistance.has_value() &&
                       segmentStart >= *route.loopStartDistance) {
                distanceToSegmentStart = route.totalLength - actor.distanceMeters + segmentStart -
                                         *route.loopStartDistance;
            } else {
                segmentStart = segmentEnd;
                continue;
            }
        } else if (route.closed) {
            distanceToSegmentStart = route.totalLength - actor.distanceMeters + segmentStart;
        } else if (route.loopStartDistance.has_value() &&
                   segmentStart >= *route.loopStartDistance) {
            distanceToSegmentStart =
                route.totalLength - actor.distanceMeters + segmentStart - *route.loopStartDistance;
        } else {
            segmentStart = segmentEnd;
            continue;
        }

        const double stopOffset = actor.lengthMeters * 0.5 + 0.75;
        const double distanceToStop = std::max(0.0, distanceToSegmentStart - stopOffset);
        if (!nearest.has_value() || distanceToStop < nearest->distanceToStopMeters) {
            nearest = TrafficSignalApproach{&*segment.trafficSignal, distanceToStop, index,
                                            distanceToSegmentStart};
        }
        segmentStart = segmentEnd;
    }
    return nearest;
}

std::optional<int> trafficSignalStateAtTime(const MapTrafficSignalSchedule& schedule,
                                            double elapsedSeconds) {
    return mapTrafficSignalStateAtTime(schedule, elapsedSeconds);
}

bool trafficSignalBlocksActor(const MapTrafficActor& actor, const TrafficSignalApproach& approach,
                              double signalClockSeconds) {
    const auto state = trafficSignalStateAtTime(*approach.schedule, signalClockSeconds);
    if (!state.has_value()) {
        return true;
    }
    return !mapTrafficSignalPhasePermissive(*state) &&
           actor.committedSignalSegmentIndex != approach.segmentIndex;
}

bool updateTrafficSignalStopDecision(MapTrafficActor& actor,
                                     const std::optional<TrafficSignalApproach>& approach,
                                     double signalClockSeconds) {
    if (!approach.has_value()) {
        actor.committedSignalSegmentIndex.reset();
        return false;
    }
    if (actor.committedSignalSegmentIndex != approach->segmentIndex) {
        actor.committedSignalSegmentIndex.reset();
    }
    const auto state = trafficSignalStateAtTime(*approach->schedule, signalClockSeconds);
    if (!state.has_value()) {
        return true;
    }
    if (mapTrafficSignalPhasePermissive(*state)) {
        actor.committedSignalSegmentIndex.reset();
        return false;
    }
    const double stoppingDistance = actor.speedMetersPerSecond * actor.speedMetersPerSecond /
                                    (2.0 * trafficBrakingDeceleration);
    // Do not hard-clamp a moving vehicle at a newly blocking signal it cannot brake for.
    // Once committed, slowing for another vehicle must not revoke the entry decision.
    if (approach->distanceToEntryMeters > 0.0 && actor.speedMetersPerSecond > 0.5 &&
        approach->distanceToStopMeters + 1.0e-9 < stoppingDistance) {
        actor.committedSignalSegmentIndex = approach->segmentIndex;
    }
    return actor.committedSignalSegmentIndex != approach->segmentIndex;
}

} // namespace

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

bool canSpawnMapTrafficEntry(const MapTrafficActor& actor, bool entryHidden,
                             const std::vector<MapTrafficObstacle>& obstacles) {
    return entryHidden && mapTrafficActorHasClearance(actor, 0.0, obstacles, 2.0);
}

bool mapTrafficRouteEndReadyForUnload(const MapTrafficActor& actor) {
    if (!std::isfinite(actor.distanceMeters) || actor.distanceMeters < 0.0 ||
        !std::isfinite(actor.route.totalLength) || actor.route.totalLength < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic route-end state is invalid", "distanceMeters=", actor.distanceMeters,
            "routeTotalLength=", actor.route.totalLength, "closed=", actor.route.closed,
            "hasLoopStart=", actor.route.loopStartDistance.has_value(),
            "loopStart=", actor.route.loopStartDistance.value_or(0.0)));
    }
    return !actor.route.closed && !actor.route.loopStartDistance &&
           actor.distanceMeters >= actor.route.totalLength;
}

bool mapTrafficEntryHiddenFromCamera(const std::array<double, 3>& position, double radiusMeters,
                                     const std::array<double, 3>& cameraPosition,
                                     const std::array<double, 16>& viewProjection,
                                     double minimumDistanceMeters) {
    if (!std::isfinite(radiusMeters) || radiusMeters < 0.0 ||
        !std::isfinite(minimumDistanceMeters) || minimumDistanceMeters < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic entry visibility inputs are invalid", "radiusMeters=", radiusMeters,
            "minimumDistanceMeters=", minimumDistanceMeters, "positionX=", position[0],
            "positionY=", position[1], "positionZ=", position[2], "cameraX=", cameraPosition[0],
            "cameraY=", cameraPosition[1], "cameraZ=", cameraPosition[2]));
    }
    if (std::hypot(position[0] - cameraPosition[0], position[1] - cameraPosition[1]) <=
        minimumDistanceMeters + radiusMeters) {
        return false;
    }
    const auto row = [&](int index) {
        return std::array<double, 4>{viewProjection[index], viewProjection[index + 4],
                                     viewProjection[index + 8], viewProjection[index + 12]};
    };
    const auto w = row(3);
    for (int axis = 0; axis < 3; ++axis) {
        const auto r = row(axis);
        for (const double sign : {1.0, -1.0}) {
            const std::array<double, 4> plane = {w[0] + sign * r[0], w[1] + sign * r[1],
                                                 w[2] + sign * r[2], w[3] + sign * r[3]};
            const double length = std::hypot(plane[0], plane[1], plane[2]);
            const double distance =
                plane[0] * position[0] + plane[1] * position[1] + plane[2] * position[2] + plane[3];
            if (distance < -radiusMeters * length) {
                return true;
            }
        }
    }
    return false;
}

bool mapTrafficEntryHiddenFromCameras(const std::array<double, 3>& position, double radiusMeters,
                                      const MapTrafficCameraView& mainCamera,
                                      const std::vector<MapTrafficCameraView>& additionalCameras,
                                      double minimumDistanceMeters) {
    const auto hiddenFromCamera = [&](const MapTrafficCameraView& camera) {
        return mapTrafficEntryHiddenFromCamera(position, radiusMeters, camera.position,
                                               camera.viewProjection, minimumDistanceMeters);
    };
    return hiddenFromCamera(mainCamera) &&
           std::all_of(additionalCameras.begin(), additionalCameras.end(), hiddenFromCamera);
}

double mapTrafficCurveSpeedLimit(const MapTrafficRoute& route, double distanceMeters,
                                 double cruiseSpeedMetersPerSecond, double minimumTurnRadiusMeters,
                                 double vehicleLengthMeters) {
    if (!std::isfinite(distanceMeters) || !std::isfinite(cruiseSpeedMetersPerSecond) ||
        cruiseSpeedMetersPerSecond < 0.0 || !std::isfinite(minimumTurnRadiusMeters) ||
        minimumTurnRadiusMeters < 0.0 || !std::isfinite(vehicleLengthMeters) ||
        vehicleLengthMeters <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic curve speed inputs are invalid", "distanceMeters=", distanceMeters,
            "cruiseSpeedMetersPerSecond=", cruiseSpeedMetersPerSecond, "minimumTurnRadiusMeters=",
            minimumTurnRadiusMeters, "vehicleLengthMeters=", vehicleLengthMeters));
    }
    return mapTrafficCurveSpeedLimitFromCurvature(mapTrafficRouteCurvatureAt(route, distanceMeters),
                                                  cruiseSpeedMetersPerSecond, vehicleLengthMeters);
}

void advanceMapTrafficDriving(const std::vector<MapTrafficActor*>& actors,
                              const std::vector<MapTrafficObstacle>& obstacles,
                              double elapsedSeconds, double signalClockSeconds,
                              std::span<const MapTrafficDrivingRouteMetadata> routeMetadata) {
    openbus::rendering::TraceScope trace("traffic", "MapTrafficRuntime::advanceMapTrafficDriving");
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::isfinite(signalClockSeconds) || signalClockSeconds < 0.0) {
        throw std::invalid_argument(trafficInputError("Traffic driving timestep is invalid",
                                                      "elapsedSeconds=", elapsedSeconds,
                                                      "signalClockSeconds=", signalClockSeconds));
    }
    std::unordered_set<MapTrafficActor*> unique;
    for (std::size_t index = 0; index < actors.size(); ++index) {
        auto* actor = actors[index];
        if (actor == nullptr) {
            throw std::invalid_argument(trafficInputError("Traffic driving actor state is invalid",
                                                          "actorIndex=", index,
                                                          "actorIsNull=", true));
        }
        if (!unique.insert(actor).second) {
            throw std::invalid_argument(
                trafficInputError("Traffic driving actor state is invalid", "actorIndex=", index,
                                  "duplicateActor=", static_cast<const void*>(actor)));
        }
        if (!std::isfinite(actor->distanceMeters) || actor->distanceMeters < 0.0 ||
            !std::isfinite(actor->speedMetersPerSecond) || actor->speedMetersPerSecond < 0.0 ||
            !std::isfinite(actor->targetSpeedMetersPerSecond) ||
            actor->targetSpeedMetersPerSecond < 0.0 ||
            !std::isfinite(actor->cruiseSpeedMetersPerSecond) ||
            actor->cruiseSpeedMetersPerSecond < 0.0 ||
            !std::isfinite(actor->minimumTurnRadiusMeters) ||
            actor->minimumTurnRadiusMeters < 0.0 || !std::isfinite(actor->junctionWaitSeconds) ||
            actor->junctionWaitSeconds < 0.0 ||
            (actor->scheduledStopDistanceMeters.has_value() &&
             !std::isfinite(*actor->scheduledStopDistanceMeters))) {
            throw std::invalid_argument(trafficInputError(
                "Traffic driving actor state is invalid", "actorIndex=", index, "distanceMeters=",
                actor->distanceMeters, "speedMetersPerSecond=", actor->speedMetersPerSecond,
                "targetSpeedMetersPerSecond=", actor->targetSpeedMetersPerSecond,
                "cruiseSpeedMetersPerSecond=", actor->cruiseSpeedMetersPerSecond,
                "minimumTurnRadiusMeters=", actor->minimumTurnRadiusMeters,
                "junctionWaitSeconds=", actor->junctionWaitSeconds,
                "hasScheduledStopDistance=", actor->scheduledStopDistanceMeters.has_value(),
                "scheduledStopDistanceMeters=", actor->scheduledStopDistanceMeters.value_or(0.0)));
        }
        for (const MapTrafficObstacle& footprint :
             mapTrafficActorFootprints(*actor, actor->distanceMeters)) {
            validateFootprint(footprint);
        }
    }
    if (!routeMetadata.empty() && routeMetadata.size() != actors.size()) {
        throw std::invalid_argument(trafficInputError(
            "Traffic route metadata does not match the actor snapshot",
            "actorCount=", actors.size(), "metadataCount=", routeMetadata.size()));
    }
    std::unordered_map<const MapTrafficActor*, std::size_t> actorIndexByPointer;
    actorIndexByPointer.reserve(actors.size());
    for (std::size_t index = 0; index < actors.size(); ++index) {
        actorIndexByPointer.emplace(actors[index], index);
    }
    // Some optimizations below skip or defer route-sampling queries that throw on malformed
    // routes. They are only enabled when no such query can fail; otherwise the queries run
    // eagerly in their original order so the same exception is raised at the same point.
    bool deferrableSamplingQueries = true;
    if (routeMetadata.empty()) {
        deferrableSamplingQueries =
            std::all_of(actors.begin(), actors.end(), [](const MapTrafficActor* actor) {
                return mapTrafficRouteSamplingCannotFail(actor->route, actor->lateralOffsetMeters);
            });
    } else {
        for (std::size_t index = 0; index < actors.size(); ++index) {
            deferrableSamplingQueries = deferrableSamplingQueries &&
                                        routeMetadata[index].samplingCannotFail &&
                                        std::isfinite(actors[index]->lateralOffsetMeters);
        }
    }
    for (const auto& obstacle : obstacles) {
        validateFootprint(obstacle);
    }
    constexpr double acceleration = 1.6;
    constexpr double braking = trafficBrakingDeceleration;
    constexpr double headwaySeconds = 1.5;
    // Drivers keep a shorter time gap at crawling speeds, reaching the full headway at
    // urban cruising speed.
    const auto followingHeadwaySeconds = [&](double speedMetersPerSecond) {
        return std::clamp(0.5 + 0.075 * speedMetersPerSecond, 0.5, headwaySeconds);
    };
    constexpr double signalApproachDeceleration = 1.6;
    constexpr double followingResponseSeconds = 2.5;
    constexpr double standstillFollowingGapMeters = 2.0;
    constexpr double parkedVehicleFollowingGapMeters = 1.0;
    constexpr double junctionCheckSectionLengthMeters = 10.0;
    constexpr double trafficVerticalClearanceMeters = 3.0;
    constexpr double turningObstacleClearanceMeters = 0.15;
    // A short margin beyond the vehicles' predicted physical occupancy at a conflict.
    constexpr double priorityGapSeconds = 0.75;
    struct MovementReservation {
        MapTrafficObstacle footprint;
        const MapTrafficActor* actor = nullptr;
        std::size_t actorIndex = 0;
        double distanceMeters = 0.0;
        // Computed on first use; the reserving actor does not change again this substep.
        std::optional<double> arrivalSeconds;
    };
    const auto sameDirectedSegment = [](const MapTrafficRouteSegment& first,
                                        const MapTrafficRouteSegment& second) {
        if (first.reversed != second.reversed ||
            first.pathLateralMeters != second.pathLateralMeters ||
            first.pathHeightMeters != second.pathHeightMeters) {
            return false;
        }
        if (first.points.empty() && second.points.empty()) {
            return first.spline.placement.splineId != 0 &&
                   first.spline.placement.splineId == second.spline.placement.splineId &&
                   first.spline.tileX == second.spline.tileX &&
                   first.spline.tileY == second.spline.tileY;
        }
        return first.points == second.points;
    };
    const auto sameDirectedRouteValue = [&](const MapTrafficActor& first,
                                            const MapTrafficActor& second) {
        if (first.lateralOffsetMeters != second.lateralOffsetMeters ||
            first.route.closed != second.route.closed ||
            first.route.loopStartDistance != second.route.loopStartDistance ||
            first.route.totalLength != second.route.totalLength ||
            first.route.cumulativeEndDistances != second.route.cumulativeEndDistances ||
            first.route.segments.size() != second.route.segments.size()) {
            return false;
        }
        for (std::size_t index = 0; index < first.route.segments.size(); ++index) {
            const auto& firstSegment = first.route.segments[index];
            const auto& secondSegment = second.route.segments[index];
            if (!sameDirectedSegment(firstSegment, secondSegment) ||
                (firstSegment.points.empty() && splineDistanceAtRouteStart(firstSegment) !=
                                                    splineDistanceAtRouteStart(secondSegment))) {
                return false;
            }
        }
        return true;
    };
    const auto combineRouteHash = [](std::size_t& seed, std::size_t value) {
        seed ^= value + std::size_t{0x9e3779b9} + (seed << 6) + (seed >> 2);
    };
    // Arbitration revisits actor pairs across several passes; compare full routes once per pair.
    std::unordered_map<std::size_t, std::vector<std::size_t>> routeClassesByHash;
    std::vector<std::size_t> routeClassByActor(actors.size());
    routeClassesByHash.reserve(actors.size());
    openbus::rendering::TraceScope routeTrace(
        "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.routeClassification");
    for (std::size_t actorIndex = 0; actorIndex < actors.size(); ++actorIndex) {
        const MapTrafficActor& actor = *actors[actorIndex];
        std::size_t routeHash = std::hash<double>{}(actor.lateralOffsetMeters);
        if (routeMetadata.empty()) {
            combineRouteHash(routeHash, std::hash<bool>{}(actor.route.closed));
            combineRouteHash(routeHash,
                             std::hash<bool>{}(actor.route.loopStartDistance.has_value()));
            if (actor.route.loopStartDistance.has_value()) {
                combineRouteHash(routeHash, std::hash<double>{}(*actor.route.loopStartDistance));
            }
            combineRouteHash(routeHash, std::hash<double>{}(actor.route.totalLength));
            for (const double endDistance : actor.route.cumulativeEndDistances) {
                combineRouteHash(routeHash, std::hash<double>{}(endDistance));
            }
            combineRouteHash(routeHash, actor.route.segments.size());
            for (const MapTrafficRouteSegment& segment : actor.route.segments) {
                combineRouteHash(routeHash, std::hash<bool>{}(segment.reversed));
                combineRouteHash(routeHash, std::hash<double>{}(segment.pathLateralMeters));
                combineRouteHash(routeHash, std::hash<double>{}(segment.pathHeightMeters));
                combineRouteHash(routeHash, segment.points.empty() ? 0U : 1U);
                if (segment.points.empty()) {
                    combineRouteHash(routeHash,
                                     std::hash<int>{}(segment.spline.placement.splineId));
                    combineRouteHash(routeHash, std::hash<int>{}(segment.spline.tileX));
                    combineRouteHash(routeHash, std::hash<int>{}(segment.spline.tileY));
                    combineRouteHash(routeHash,
                                     std::hash<double>{}(splineDistanceAtRouteStart(segment)));
                } else {
                    for (const auto& point : segment.points) {
                        for (const double coordinate : point) {
                            combineRouteHash(routeHash, std::hash<double>{}(coordinate));
                        }
                    }
                }
            }
        } else {
            combineRouteHash(routeHash, routeMetadata[actorIndex].routeHash);
        }
        auto& matchingClasses = routeClassesByHash[routeHash];
        bool matchedExistingClass = false;
        for (const std::size_t representative : matchingClasses) {
            if (sameDirectedRouteValue(actor, *actors[representative])) {
                routeClassByActor[actorIndex] = routeClassByActor[representative];
                matchedExistingClass = true;
                break;
            }
        }
        if (!matchedExistingClass) {
            routeClassByActor[actorIndex] = actorIndex;
            matchingClasses.push_back(actorIndex);
        }
    }
    routeTrace.finish();
    std::vector<std::vector<std::size_t>> actorsByRouteClass(actors.size());
    for (std::size_t index = 0; index < actors.size(); ++index) {
        actorsByRouteClass[routeClassByActor[index]].push_back(index);
    }
    const auto sameDirectedFlow = [&](const MapTrafficActor& firstActor, double firstDistance,
                                      const MapTrafficRouteSegment& firstSegment,
                                      const MapTrafficPose& firstPose,
                                      const MapTrafficActor& secondActor, double secondDistance,
                                      const MapTrafficRouteSegment& secondSegment,
                                      const MapTrafficPose& secondPose) {
        if (firstActor.lateralOffsetMeters == secondActor.lateralOffsetMeters &&
            sameDirectedSegment(firstSegment, secondSegment)) {
            return true;
        }
        const auto projectsToSameFlow = [&](const MapTrafficActor& pathActor, double pathDistance,
                                            const MapTrafficPose& pathOrigin,
                                            const MapTrafficActor& targetActor,
                                            double targetDistance,
                                            const MapTrafficPose& targetPose) {
            if (std::abs(pathOrigin.position[2] - targetPose.position[2]) >
                trafficVerticalClearanceMeters) {
                return false;
            }
            double along = (targetPose.position[0] - pathOrigin.position[0]) *
                               std::sin(pathOrigin.headingRadians) +
                           (targetPose.position[1] - pathOrigin.position[1]) *
                               std::cos(pathOrigin.headingRadians);
            if (std::abs(along) > 30.0) {
                return false;
            }
            std::optional<MapTrafficPose> projected;
            for (int refinement = 0; refinement < 4; ++refinement) {
                const double projectedDistance = pathDistance + along;
                if ((!pathActor.route.closed && projectedDistance < 0.0) ||
                    (!pathActor.route.closed && !pathActor.route.loopStartDistance.has_value() &&
                     projectedDistance > pathActor.route.totalLength)) {
                    return false;
                }
                projected = sampleMapTrafficActorPose(pathActor, projectedDistance);
                if (!projected.has_value()) {
                    return false;
                }
                const double dx = targetPose.position[0] - projected->position[0];
                const double dy = targetPose.position[1] - projected->position[1];
                along += dx * std::sin(projected->headingRadians) +
                         dy * std::cos(projected->headingRadians);
            }
            const double finalDistance = pathDistance + along;
            if (std::abs(along) > 30.0 || (!pathActor.route.closed && finalDistance < 0.0) ||
                (!pathActor.route.closed && !pathActor.route.loopStartDistance.has_value() &&
                 finalDistance > pathActor.route.totalLength)) {
                return false;
            }
            projected = sampleMapTrafficActorPose(pathActor, finalDistance);
            if (!projected.has_value() ||
                std::cos(projected->headingRadians - targetPose.headingRadians) < 0.7) {
                return false;
            }
            const double dx = targetPose.position[0] - projected->position[0];
            const double dy = targetPose.position[1] - projected->position[1];
            const double lateral = std::abs(dx * std::cos(projected->headingRadians) -
                                            dy * std::sin(projected->headingRadians));
            if (lateral > (pathActor.widthMeters + targetActor.widthMeters) * 0.5 - 0.3) {
                return false;
            }
            if (firstSegment.points.empty() && secondSegment.points.empty()) {
                return true;
            }
            if (pathActor.articulatedRear || targetActor.articulatedRear) {
                return false;
            }
            // A single overlapping pose cannot distinguish a shared curved lane from a merge.
            // Compare the centerlines across both vehicle bodies.
            const auto targetCenter = sampleMapTrafficRoute(targetActor.route, targetDistance,
                                                            targetActor.lateralOffsetMeters);
            if (!targetCenter) {
                return false;
            }
            double centerDistance = finalDistance;
            for (int refinement = 0; refinement < 4; ++refinement) {
                const auto center = sampleMapTrafficRoute(pathActor.route, centerDistance,
                                                          pathActor.lateralOffsetMeters);
                if (!center) {
                    return false;
                }
                centerDistance += (targetCenter->position[0] - center->position[0]) *
                                      std::sin(center->headingRadians) +
                                  (targetCenter->position[1] - center->position[1]) *
                                      std::cos(center->headingRadians);
            }
            const double halfLength =
                std::max(actorRearExtentMeters(pathActor), actorRearExtentMeters(targetActor)) +
                2.0;
            const double originalOffset = pathDistance - centerDistance;
            const double beginOffset = std::min(-halfLength, originalOffset - halfLength);
            const double endOffset = std::max(halfLength, originalOffset + halfLength);
            if (endOffset - beginOffset > 40.0) {
                return false;
            }
            const int sampleCount = static_cast<int>(std::ceil(endOffset - beginOffset));
            for (int sample = 0; sample <= sampleCount; ++sample) {
                const double offset = beginOffset + (endOffset - beginOffset) *
                                                        static_cast<double>(sample) / sampleCount;
                const double pathSample = centerDistance + offset;
                const double targetSample = targetDistance + offset;
                const auto inRoute = [](const MapTrafficRoute& route, double distance) {
                    return route.closed || (distance >= 0.0 && (route.loopStartDistance ||
                                                                distance <= route.totalLength));
                };
                if (!inRoute(pathActor.route, pathSample) ||
                    !inRoute(targetActor.route, targetSample)) {
                    return false;
                }
                const auto first = sampleMapTrafficRoute(pathActor.route, pathSample,
                                                         pathActor.lateralOffsetMeters);
                const auto second = sampleMapTrafficRoute(targetActor.route, targetSample,
                                                          targetActor.lateralOffsetMeters);
                if (!first || !second ||
                    std::hypot(first->position[0] - second->position[0],
                               first->position[1] - second->position[1]) > 0.25 ||
                    std::abs(first->position[2] - second->position[2]) > 0.25 ||
                    std::cos(first->headingRadians - second->headingRadians) < 0.985) {
                    return false;
                }
            }
            return true;
        };
        return projectsToSameFlow(firstActor, firstDistance, firstPose, secondActor, secondDistance,
                                  secondPose) ||
               projectsToSameFlow(secondActor, secondDistance, secondPose, firstActor,
                                  firstDistance, firstPose);
    };
    const auto isBehindOnRoute = [](const MapTrafficActor& candidate,
                                    const MapTrafficActor& other) {
        double cycleStart = 0.0;
        double cycleLength = candidate.route.totalLength;
        if (candidate.route.closed) {
            cycleStart = 0.0;
        } else if (candidate.route.loopStartDistance.has_value() &&
                   candidate.distanceMeters >= *candidate.route.loopStartDistance &&
                   other.distanceMeters >= *candidate.route.loopStartDistance) {
            cycleStart = *candidate.route.loopStartDistance;
            cycleLength -= cycleStart;
        } else {
            return other.distanceMeters < candidate.distanceMeters - 1.0e-6;
        }
        double gap = std::fmod(candidate.distanceMeters - other.distanceMeters, cycleLength);
        if (gap < 0.0) {
            gap += cycleLength;
        }
        return gap > 1.0e-6 && gap <= cycleLength * 0.5;
    };
    // Last segment of the junction group starting at segmentIndex. Junction objects linked by a
    // connector too short to hold this vehicle are one group, so nobody stops across the link.
    const auto junctionGroupEndIndex = [](const MapTrafficActor& candidate,
                                          std::size_t segmentIndex) {
        const auto& segments = candidate.route.segments;
        const auto& ends = candidate.route.cumulativeEndDistances;
        const auto isJunctionPath = [](const MapTrafficRouteSegment& segment) {
            return !segment.points.empty() || segment.pathRules.roundabout;
        };
        std::size_t endIndex = segmentIndex;
        while (true) {
            std::size_t next = endIndex + 1;
            while (next < segments.size() && !isJunctionPath(segments[next]) &&
                   ends[next] - ends[endIndex] <
                       candidate.lengthMeters * 0.5 + actorRearExtentMeters(candidate) + 4.0) {
                ++next;
            }
            if (next == segments.size() || !isJunctionPath(segments[next])) {
                return endIndex;
            }
            endIndex = next;
        }
    };
    const auto junctionClaimEnd = [&](const MapTrafficActor& candidate, std::size_t endIndex) {
        constexpr double junctionExitClearanceMeters = 1.0;
        return candidate.route.cumulativeEndDistances[endIndex] + actorRearExtentMeters(candidate) +
               junctionExitClearanceMeters;
    };
    // Queue order is based on the vehicles' current poses so source-spline boundaries do not
    // determine whether a junction path can be claimed.
    const auto queuedBehindInLane =
        [&](const MapTrafficActor& candidate, const MapTrafficObstacle& candidateFootprint,
            const MapTrafficActor& other, const MapTrafficObstacle& otherFootprint,
            std::optional<std::array<double, 2>>* cachedHeading = nullptr) {
            const double headingDifference =
                candidateFootprint.pose.headingRadians - otherFootprint.pose.headingRadians;
            if (std::cos(headingDifference) < 0.7 ||
                std::abs(candidateFootprint.pose.position[2] - otherFootprint.pose.position[2]) >
                    3.0) {
                return false;
            }
            const double dx = otherFootprint.pose.position[0] - candidateFootprint.pose.position[0];
            const double dy = otherFootprint.pose.position[1] - candidateFootprint.pose.position[1];
            const double heading = candidateFootprint.pose.headingRadians;
            if (cachedHeading != nullptr && !cachedHeading->has_value()) {
                *cachedHeading = std::array{std::sin(heading), std::cos(heading)};
            }
            const double headingSin =
                cachedHeading != nullptr ? (**cachedHeading)[0] : std::sin(heading);
            const double headingCos =
                cachedHeading != nullptr ? (**cachedHeading)[1] : std::cos(heading);
            const double longitudinal = dx * headingSin + dy * headingCos;
            const double lateral = std::abs(dx * headingCos - dy * headingSin);
            const double laneHalfWidth =
                (actorMaximumWidthMeters(candidate) + actorMaximumWidthMeters(other)) * 0.5 + 0.5;
            return longitudinal < -1.0e-6 && longitudinal >= -100.0 && lateral <= laneHalfWidth;
        };
    const auto currentSegmentIndex = [](const MapTrafficActor& candidate) {
        return static_cast<std::size_t>(
            &routeSegmentAtDistance(candidate.route, candidate.distanceMeters) -
            candidate.route.segments.data());
    };
    // Use the lowest authored priority in the vehicle's nearby route so a short connector
    // cannot hide a lower-priority merge from traffic arbitration.
    const auto approachPriority = [&](const MapTrafficActor& candidate) {
        const auto& segments = candidate.route.segments;
        const MapTrafficVehicleFilter vehicle{candidate.vehicleType,
                                              candidate.unscheduledGroupIndex, candidate.scheduled,
                                              candidate.trafficRuleGroupIndex};
        const std::size_t current = currentSegmentIndex(candidate);
        if (segments[current].pathRules.roundabout) {
            return 256.0;
        }
        constexpr double approachPriorityLookaheadMeters = 150.0;
        const auto priorityForSegment = [&](std::size_t index) -> std::optional<double> {
            const MapTrafficPathRules& rules = segments[index].pathRules;
            if (!segments[index].points.empty() || rules.roundabout) {
                return std::nullopt;
            }
            return mapTrafficPathPriorityForVehicle(rules, vehicle);
        };
        double priority = mapTrafficPathPriorityForVehicle(segments[current].pathRules, vehicle);
        for (std::size_t back = 1; back <= current; ++back) {
            const std::size_t index = current - back;
            if (!segments[index].points.empty() ||
                candidate.distanceMeters - candidate.route.cumulativeEndDistances[index] >
                    approachPriorityLookaheadMeters) {
                break;
            }
            if (const auto nearbyPriority = priorityForSegment(index)) {
                priority = std::min(priority, *nearbyPriority);
            }
        }
        for (std::size_t index = current + 1; index < segments.size(); ++index) {
            if (!segments[index].points.empty() ||
                candidate.route.cumulativeEndDistances[index - 1] - candidate.distanceMeters >
                    approachPriorityLookaheadMeters) {
                break;
            }
            if (const auto nearbyPriority = priorityForSegment(index)) {
                priority = std::min(priority, *nearbyPriority);
            }
        }
        return priority;
    };
    // Seconds to cover a distance accelerating towards cruise speed from the current speed.
    const auto travelSeconds = [&](double distance, double speed, double cruise) {
        distance = std::max(0.0, distance);
        speed = std::max(0.0, speed);
        cruise = std::max(cruise, 0.1);
        if (speed > cruise) {
            const double brakingDistance = (speed * speed - cruise * cruise) / (2.0 * braking);
            if (distance <= brakingDistance) {
                const double endingSpeed =
                    std::sqrt(std::max(0.0, speed * speed - 2.0 * braking * distance));
                return (speed - endingSpeed) / braking;
            }
            return (speed - cruise) / braking + (distance - brakingDistance) / cruise;
        }
        const double accelerationDistance =
            (cruise * cruise - speed * speed) / (2.0 * acceleration);
        if (distance <= accelerationDistance) {
            return (std::sqrt(speed * speed + 2.0 * acceleration * distance) - speed) /
                   acceleration;
        }
        return (cruise - speed) / acceleration + (distance - accelerationDistance) / cruise;
    };
    const auto actorArrivalSeconds = [&](const MapTrafficActor& candidate, double distance) {
        const double travelDistance = std::max(0.0, distance - candidate.distanceMeters);
        const double curveSpeed = mapTrafficCurveSpeedLimit(
            candidate.route, distance, candidate.cruiseSpeedMetersPerSecond,
            candidate.minimumTurnRadiusMeters, candidate.lengthMeters);
        return travelSeconds(travelDistance, candidate.speedMetersPerSecond,
                             std::min(candidate.cruiseSpeedMetersPerSecond, curveSpeed));
    };
    const auto previewDistance = [&](const MapTrafficActor& candidate) {
        const bool physicallyHeld = candidate.speedMetersPerSecond < 0.3 &&
                                    (candidate.blockReason == MapTrafficBlockReason::Signal ||
                                     candidate.blockReason == MapTrafficBlockReason::Obstacle ||
                                     candidate.blockReason == MapTrafficBlockReason::Leader ||
                                     candidate.blockReason == MapTrafficBlockReason::Vehicle ||
                                     candidate.blockReason == MapTrafficBlockReason::Collision);
        if (physicallyHeld || candidate.cruiseSpeedMetersPerSecond == 0.0) {
            return 0.0;
        }
        // A rolling conflict window, independent of authored spline/junction length.
        return std::max(
            {15.0,
             candidate.speedMetersPerSecond * 3.0 + candidate.lengthMeters * 0.5 +
                 actorRearExtentMeters(candidate),
             candidate.speedMetersPerSecond * candidate.speedMetersPerSecond / (2.0 * braking) +
                 candidate.lengthMeters * 0.5 + actorRearExtentMeters(candidate) + 2.0});
    };
    using JunctionEdge = std::pair<std::array<double, 3>, std::array<double, 3>>;
    // Remaining junction edges depend only on the route and these actor fields, so they are
    // reused across the many arbitration and admission pairs while the actor is unchanged.
    struct JunctionEdgeCache {
        bool valid = false;
        double distanceMeters = 0.0;
        double speedMetersPerSecond = 0.0;
        double cruiseSpeedMetersPerSecond = 0.0;
        double lengthMeters = 0.0;
        double lateralOffsetMeters = 0.0;
        double rearAxleOffsetMeters = 0.0;
        MapTrafficBlockReason blockReason = MapTrafficBlockReason::None;
        std::vector<JunctionEdge> edges;
        std::array<double, 4> bounds = {}; // minX, minY, maxX, maxY of the edge endpoints
        double positionUncertaintyMeters = 0.0;
        bool exactStraightPaths = true;
    };
    std::vector<JunctionEdgeCache> junctionEdgeCaches(actors.size());
    struct StraightActorRouteCache {
        std::size_t firstPath;
        std::size_t endPath;
        bool straight;
    };
    std::vector<std::optional<StraightActorRouteCache>> straightActorRoutes(actors.size());
    const auto remainingJunctionEdges =
        [&](const MapTrafficActor& candidate,
            JunctionEdgeCache& scratch) -> const JunctionEdgeCache& {
        const auto indexed = actorIndexByPointer.find(&candidate);
        JunctionEdgeCache& cache =
            indexed != actorIndexByPointer.end() ? junctionEdgeCaches[indexed->second] : scratch;
        if (cache.valid && cache.distanceMeters == candidate.distanceMeters &&
            cache.speedMetersPerSecond == candidate.speedMetersPerSecond &&
            cache.cruiseSpeedMetersPerSecond == candidate.cruiseSpeedMetersPerSecond &&
            cache.lengthMeters == candidate.lengthMeters &&
            cache.lateralOffsetMeters == candidate.lateralOffsetMeters &&
            cache.rearAxleOffsetMeters == candidate.rearAxleOffsetMeters &&
            cache.blockReason == candidate.blockReason) {
            return cache;
        }
        cache.valid = true;
        cache.distanceMeters = candidate.distanceMeters;
        cache.speedMetersPerSecond = candidate.speedMetersPerSecond;
        cache.cruiseSpeedMetersPerSecond = candidate.cruiseSpeedMetersPerSecond;
        cache.lengthMeters = candidate.lengthMeters;
        cache.lateralOffsetMeters = candidate.lateralOffsetMeters;
        cache.rearAxleOffsetMeters = candidate.rearAxleOffsetMeters;
        cache.blockReason = candidate.blockReason;
        auto& edges = cache.edges;
        edges.clear();
        cache.bounds = {
            std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
        cache.positionUncertaintyMeters = 0.0;
        cache.exactStraightPaths = true;
        const auto& route = candidate.route;
        const double tail =
            std::max(0.0, candidate.distanceMeters - actorRearExtentMeters(candidate) - 0.5);
        const double previewEnd =
            candidate.distanceMeters + std::max(15.0, previewDistance(candidate));
        std::size_t firstPath = 0;
        while (firstPath < route.segments.size()) {
            const double start = firstPath == 0 ? 0.0 : route.cumulativeEndDistances[firstPath - 1];
            if (start > previewEnd) {
                return cache;
            }
            if (!route.segments[firstPath].points.empty() &&
                route.cumulativeEndDistances[firstPath] >= tail) {
                break;
            }
            ++firstPath;
        }
        if (firstPath == route.segments.size()) {
            return cache;
        }
        const std::size_t endPath = junctionGroupEndIndex(candidate, firstPath);
        const auto routeIsStraight = [&]() {
            if (candidate.rearAxleOffsetMeters == 0.0) {
                return true;
            }
            if (route.closed || route.loopStartDistance.has_value()) {
                return false;
            }
            const double corridorStart =
                firstPath == 0 ? 0.0 : route.cumulativeEndDistances[firstPath - 1];
            const double padding = std::abs(candidate.rearAxleOffsetMeters) + 2.0;
            const double rangeStart = std::max(0.0, corridorStart - padding);
            const double rangeEnd =
                std::min(route.totalLength, route.cumulativeEndDistances[endPath] + padding);
            const auto first = std::lower_bound(route.cumulativeEndDistances.begin(),
                                                route.cumulativeEndDistances.end(), rangeStart);
            const std::size_t firstSegment =
                static_cast<std::size_t>(first - route.cumulativeEndDistances.begin());
            const double firstStart =
                firstSegment == 0 ? 0.0 : route.cumulativeEndDistances[firstSegment - 1];
            const double firstEnd = route.cumulativeEndDistances[firstSegment];
            const double originDistance =
                firstStart + std::min(1.0e-4, (firstEnd - firstStart) * 0.25);
            const auto origin =
                sampleMapTrafficRouteRaw(route, originDistance, candidate.lateralOffsetMeters);
            if (!origin || std::abs(origin->pitchRadians) > 1.0e-8) {
                return false;
            }
            const double dx = std::sin(origin->headingRadians);
            const double dy = std::cos(origin->headingRadians);
            for (std::size_t index = firstSegment; index < route.segments.size(); ++index) {
                const auto& segment = route.segments[index];
                const auto& spline = segment.spline.placement;
                if ((!segment.points.empty() && segment.points.size() != 2) ||
                    (segment.points.empty() &&
                     (spline.radius != 0.0 || spline.gradientStart != 0.0 ||
                      spline.gradientEnd != 0.0 || spline.heightDelta != 0.0 ||
                      spline.skewStart != spline.skewEnd || spline.cantStart != spline.cantEnd))) {
                    return false;
                }
                const double start = index == 0 ? 0.0 : route.cumulativeEndDistances[index - 1];
                const double end = route.cumulativeEndDistances[index];
                if (start > rangeEnd) {
                    break;
                }
                const double inset = std::min(1.0e-4, (end - start) * 0.25);
                for (const double distance : {start + inset, (start + end) * 0.5, end - inset}) {
                    const auto pose =
                        sampleMapTrafficRouteRaw(route, distance, candidate.lateralOffsetMeters);
                    if (!pose || std::abs(pose->pitchRadians) > 1.0e-8 ||
                        std::abs(std::remainder(pose->headingRadians - origin->headingRadians,
                                                2.0 * std::numbers::pi)) > 1.0e-8 ||
                        std::hypot(pose->position[0] - origin->position[0] -
                                       dx * (distance - originDistance),
                                   pose->position[1] - origin->position[1] -
                                       dy * (distance - originDistance)) > 1.0e-5 ||
                        std::abs(pose->position[2] - origin->position[2]) > 1.0e-5) {
                        return false;
                    }
                }
            }
            return true;
        };
        bool straightActorRoute = candidate.rearAxleOffsetMeters == 0.0;
        if (!straightActorRoute) {
            if (indexed != actorIndexByPointer.end()) {
                auto& cached = straightActorRoutes[indexed->second];
                if (!cached.has_value() || cached->firstPath != firstPath ||
                    cached->endPath != endPath) {
                    cached = StraightActorRouteCache{firstPath, endPath, routeIsStraight()};
                }
                straightActorRoute = cached->straight;
            } else {
                straightActorRoute = routeIsStraight();
            }
        }
        for (std::size_t index = firstPath; index <= endPath; ++index) {
            const auto& points = route.segments[index].points;
            const bool exactStraight = points.size() == 2 && straightActorRoute;
            if (!exactStraight) {
                cache.exactStraightPaths = false;
                cache.positionUncertaintyMeters = std::abs(candidate.lateralOffsetMeters) +
                                                  2.0 * std::abs(candidate.rearAxleOffsetMeters);
            }
            double distance = index == 0 ? 0.0 : route.cumulativeEndDistances[index - 1];
            for (std::size_t point = 1; point < points.size(); ++point) {
                const auto& from = points[point - 1];
                const auto& to = points[point];
                const double length = std::hypot(to[0] - from[0], to[1] - from[1], to[2] - from[2]);
                if (length > 1.0e-6 && distance + length > tail) {
                    auto clipped = from;
                    auto adjustedTo = to;
                    const double fraction = std::clamp((tail - distance) / length, 0.0, 1.0);
                    for (std::size_t axis = 0; axis < clipped.size(); ++axis) {
                        clipped[axis] += (to[axis] - from[axis]) * fraction;
                    }
                    if (exactStraight) {
                        const double heading = std::atan2(to[0] - from[0], to[1] - from[1]);
                        const auto offset =
                            mapSplineRightOffset(heading, candidate.lateralOffsetMeters);
                        for (std::size_t axis = 0; axis < 2; ++axis) {
                            clipped[axis] += offset[axis];
                            adjustedTo[axis] += offset[axis];
                        }
                    }
                    edges.emplace_back(clipped, adjustedTo);
                    const auto& clippedFrom = clipped;
                    const auto& clippedTo = adjustedTo;
                    for (const auto* endpoint : {&clippedFrom, &clippedTo}) {
                        cache.bounds[0] = std::min(cache.bounds[0], (*endpoint)[0]);
                        cache.bounds[1] = std::min(cache.bounds[1], (*endpoint)[1]);
                        cache.bounds[2] = std::max(cache.bounds[2], (*endpoint)[0]);
                        cache.bounds[3] = std::max(cache.bounds[3], (*endpoint)[1]);
                    }
                }
                distance += length;
            }
        }
        return cache;
    };
    const auto opposingJunctionMovements = [&](const MapTrafficActor& first,
                                               const MapTrafficActor& second) {
        JunctionEdgeCache firstScratch;
        JunctionEdgeCache secondScratch;
        const JunctionEdgeCache& firstCache = remainingJunctionEdges(first, firstScratch);
        if (firstCache.edges.empty()) {
            return false;
        }
        const JunctionEdgeCache& secondCache = remainingJunctionEdges(second, secondScratch);
        if (secondCache.edges.empty()) {
            return false;
        }
        const double nonPassingWidth =
            (actorMaximumWidthMeters(first) + actorMaximumWidthMeters(second)) * 0.5 + 0.5 +
            firstCache.positionUncertaintyMeters + secondCache.positionUncertaintyMeters;
        // A shared corridor keeps both edges within nonPassingWidth of each other.
        if (firstCache.bounds[0] - nonPassingWidth > secondCache.bounds[2] ||
            secondCache.bounds[0] - nonPassingWidth > firstCache.bounds[2] ||
            firstCache.bounds[1] - nonPassingWidth > secondCache.bounds[3] ||
            secondCache.bounds[1] - nonPassingWidth > firstCache.bounds[3]) {
            return false;
        }
        const auto& firstEdges = firstCache.edges;
        const auto& secondEdges = secondCache.edges;
        for (const auto& [firstFrom, firstTo] : firstEdges) {
            const double dx = firstTo[0] - firstFrom[0];
            const double dy = firstTo[1] - firstFrom[1];
            const double length = std::hypot(dx, dy);
            if (length < 0.5) {
                continue;
            }
            const double ux = dx / length;
            const double uy = dy / length;
            for (const auto& [secondFrom, secondTo] : secondEdges) {
                const double sx = secondTo[0] - secondFrom[0];
                const double sy = secondTo[1] - secondFrom[1];
                const double secondLength = std::hypot(sx, sy);
                if (secondLength < 0.5) {
                    continue;
                }
                const double directionDot = (ux * sx + uy * sy) / secondLength;
                if (directionDot > -0.98) {
                    continue;
                }
                const double edgeWidth =
                    firstCache.exactStraightPaths && secondCache.exactStraightPaths &&
                            std::abs((ux * sy - uy * sx) / secondLength) < 1.0e-12
                        ? nonPassingWidth - 0.25
                        : nonPassingWidth;
                const auto lateral = [&](const auto& point) {
                    return std::abs((point[0] - firstFrom[0]) * uy -
                                    (point[1] - firstFrom[1]) * ux);
                };
                if (lateral(secondFrom) > edgeWidth || lateral(secondTo) > edgeWidth) {
                    continue;
                }
                const double from =
                    (secondFrom[0] - firstFrom[0]) * ux + (secondFrom[1] - firstFrom[1]) * uy;
                const double to =
                    (secondTo[0] - firstFrom[0]) * ux + (secondTo[1] - firstFrom[1]) * uy;
                const double overlapStart = std::max(0.0, std::min(from, to));
                const double overlapEnd = std::min(length, std::max(from, to));
                if (overlapEnd - overlapStart < 0.5) {
                    continue;
                }
                const double overlapMiddle = (overlapStart + overlapEnd) * 0.5;
                const double firstHeight =
                    firstFrom[2] + (firstTo[2] - firstFrom[2]) * overlapMiddle / length;
                const double secondHeight = secondFrom[2] + (secondTo[2] - secondFrom[2]) *
                                                                (overlapMiddle - from) /
                                                                (to - from);
                if (std::abs(firstHeight - secondHeight) <= trafficVerticalClearanceMeters) {
                    return true;
                }
            }
        }
        return false;
    };
    // Distances remain unwrapped while planning across a loop seam.
    const auto nextJunctionRange =
        [&](const MapTrafficActor& candidate) -> std::optional<std::pair<double, double>> {
        const bool loops = candidate.route.closed || candidate.route.loopStartDistance.has_value();
        const double loopStart = candidate.route.loopStartDistance.value_or(0.0);
        const double cycleLength = candidate.route.totalLength - loopStart;
        for (int cycle = 0; cycle < (loops ? 2 : 1); ++cycle) {
            const double base = cycle * cycleLength;
            for (std::size_t segmentIndex = 0; segmentIndex < candidate.route.segments.size();
                 ++segmentIndex) {
                const double segmentStart =
                    segmentIndex == 0 ? 0.0
                                      : candidate.route.cumulativeEndDistances[segmentIndex - 1];
                if ((candidate.route.segments[segmentIndex].points.empty() &&
                     !candidate.route.segments[segmentIndex].pathRules.roundabout) ||
                    (cycle > 0 && segmentStart < loopStart) ||
                    base + candidate.route.cumulativeEndDistances[segmentIndex] <
                        candidate.distanceMeters) {
                    continue;
                }
                return std::pair{base + segmentStart,
                                 base + junctionClaimEnd(candidate, junctionGroupEndIndex(
                                                                        candidate, segmentIndex))};
            }
        }
        return std::nullopt;
    };
    // Remaining junction path of an actor that is inside, or admitted into, a junction.
    const auto activeJunctionClaimRange =
        [&](const MapTrafficActor& candidate) -> std::optional<std::pair<double, double>> {
        if (mapTrafficActorOnJunctionPath(candidate, candidate.distanceMeters)) {
            std::array<double, 6> referenceDistances{
                candidate.distanceMeters,
                candidate.distanceMeters + candidate.lengthMeters * 0.5,
                candidate.distanceMeters - candidate.lengthMeters * 0.5,
                candidate.distanceMeters,
                candidate.distanceMeters,
                candidate.distanceMeters};
            std::size_t referenceCount = 3;
            if (candidate.articulatedRear) {
                const double rearCenter =
                    articulatedRearCenterRouteDistance(candidate, candidate.distanceMeters);
                referenceDistances[referenceCount++] = rearCenter;
                referenceDistances[referenceCount++] =
                    rearCenter + std::hypot(candidate.articulatedRear->lengthMeters,
                                            candidate.articulatedRear->widthMeters) *
                                     0.5;
                referenceDistances[referenceCount++] =
                    rearCenter - std::hypot(candidate.articulatedRear->lengthMeters,
                                            candidate.articulatedRear->widthMeters) *
                                     0.5;
            }
            for (std::size_t referenceIndex = 0; referenceIndex < referenceCount;
                 ++referenceIndex) {
                const double referenceDistance = referenceDistances[referenceIndex];
                const auto& segment = routeSegmentAtDistance(candidate.route, referenceDistance);
                if (segment.points.empty() && !segment.pathRules.roundabout) {
                    continue;
                }
                const std::size_t index =
                    static_cast<std::size_t>(&segment - candidate.route.segments.data());
                double cycleBase = 0.0;
                if (candidate.route.closed) {
                    cycleBase = std::floor(referenceDistance / candidate.route.totalLength) *
                                candidate.route.totalLength;
                } else if (candidate.route.loopStartDistance &&
                           referenceDistance >= candidate.route.totalLength) {
                    const double cycleLength =
                        candidate.route.totalLength - *candidate.route.loopStartDistance;
                    cycleBase =
                        std::floor((referenceDistance - *candidate.route.loopStartDistance) /
                                   cycleLength) *
                        cycleLength;
                }
                const double end =
                    std::min(cycleBase + junctionClaimEnd(candidate,
                                                          junctionGroupEndIndex(candidate, index)),
                             candidate.distanceMeters + previewDistance(candidate));
                return std::pair{candidate.distanceMeters, std::max(candidate.distanceMeters, end)};
            }
        }
        if (candidate.junctionClaimEndMeters.has_value() &&
            candidate.distanceMeters < *candidate.junctionClaimEndMeters) {
            return std::pair{candidate.distanceMeters,
                             std::min(*candidate.junctionClaimEndMeters,
                                      candidate.distanceMeters + previewDistance(candidate))};
        }
        return std::nullopt;
    };
    struct JunctionClaim {
        struct Section {
            std::size_t firstSample = 0;
            std::size_t sampleCount = 0;
            double startDistance = 0.0;
            std::array<double, 4> bounds = {};
        };

        const MapTrafficActor* actor = nullptr;
        std::size_t actorIndex = 0;
        std::vector<double> distances;
        std::vector<MapTrafficObstacle> footprints;
        std::vector<std::optional<MapTrafficObstacle>> rearFootprints;
        std::vector<const MapTrafficRouteSegment*> segments;
        std::vector<Section> sections;
        std::array<double, 4> bounds = {}; // minX, minY, maxX, maxY including body extents
        double footprintDiameter = 0.0;
        // Lazily computed arrival time and half-body occupancy time for each sample.
        mutable std::vector<char> arrivalComputed;
        mutable std::vector<std::pair<double, double>> arrival;
    };
    const auto cachedClaimFootprint = [](const JunctionClaim* claim,
                                         double distance) -> const MapTrafficObstacle* {
        if (claim == nullptr) {
            return nullptr;
        }
        const auto found =
            std::lower_bound(claim->distances.begin(), claim->distances.end(), distance);
        if (found == claim->distances.end() || *found != distance) {
            return nullptr;
        }
        return &claim->footprints[static_cast<std::size_t>(found - claim->distances.begin())];
    };
    const auto cachedClaimRearFootprint =
        [](const JunctionClaim* claim,
           double distance) -> const std::optional<MapTrafficObstacle>* {
        if (claim == nullptr || claim->rearFootprints.empty()) {
            return nullptr;
        }
        const auto found =
            std::lower_bound(claim->distances.begin(), claim->distances.end(), distance);
        if (found == claim->distances.end() || *found != distance) {
            return nullptr;
        }
        return &claim->rearFootprints[static_cast<std::size_t>(found - claim->distances.begin())];
    };
    const auto makeJunctionClaim = [&](const MapTrafficActor& candidate, double from, double to,
                                       double clockSeconds, const JunctionClaim* cached = nullptr,
                                       const MapTrafficObstacle* currentFootprint = nullptr) {
        JunctionClaim claim;
        claim.actor = &candidate;
        if (!candidate.route.closed && !candidate.route.loopStartDistance) {
            to = std::min(to, candidate.route.totalLength);
        }
        if (const auto signal = nextTrafficSignalApproach(candidate)) {
            const auto state = trafficSignalStateAtTime(*signal->schedule, clockSeconds);
            if (!state.has_value() || !mapTrafficSignalPhasePermissive(*state)) {
                to = std::min(to, candidate.distanceMeters + signal->distanceToStopMeters);
            }
        }
        from = std::min(from, to);
        const double rangeLength = to - from;
        if (std::isfinite(rangeLength) && rangeLength <= 4096.0) {
            const auto sampleCount = static_cast<std::size_t>(std::ceil(rangeLength)) + 1;
            claim.distances.reserve(sampleCount);
            claim.footprints.reserve(sampleCount);
            if (candidate.articulatedRear) {
                claim.rearFootprints.reserve(sampleCount);
            }
            claim.segments.reserve(sampleCount);
            claim.sections.reserve(static_cast<std::size_t>(
                                       std::ceil(rangeLength / junctionCheckSectionLengthMeters)) +
                                   1);
        }
        claim.bounds = {
            std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
        claim.footprintDiameter = actorFootprintSearchDiameter(candidate);
        const double radius = claim.footprintDiameter * 0.5;
        for (double distance = from;; distance = std::min(distance + 1.0, to)) {
            if (claim.sections.empty() || distance - claim.sections.back().startDistance >=
                                              junctionCheckSectionLengthMeters) {
                JunctionClaim::Section section;
                section.firstSample = claim.footprints.size();
                section.startDistance = distance;
                section.bounds = {std::numeric_limits<double>::infinity(),
                                  std::numeric_limits<double>::infinity(),
                                  -std::numeric_limits<double>::infinity(),
                                  -std::numeric_limits<double>::infinity()};
                claim.sections.push_back(section);
            }
            JunctionClaim::Section& section = claim.sections.back();
            const auto* cachedFootprint = cached != nullptr && cached->actor == &candidate
                                              ? cachedClaimFootprint(cached, distance)
                                              : nullptr;
            if (cachedFootprint == nullptr && currentFootprint != nullptr &&
                distance == candidate.distanceMeters) {
                cachedFootprint = currentFootprint;
            }
            claim.footprints.push_back(cachedFootprint != nullptr
                                           ? *cachedFootprint
                                           : actorFootprint(candidate, distance));
            if (candidate.articulatedRear) {
                const auto* cachedRear = cached != nullptr && cached->actor == &candidate
                                             ? cachedClaimRearFootprint(cached, distance)
                                             : nullptr;
                claim.rearFootprints.push_back(
                    cachedRear != nullptr && cachedRear->has_value()
                        ? **cachedRear
                        : articulatedRearFootprint(candidate, distance,
                                                   claim.footprints.back().pose));
                validateFootprint(*claim.rearFootprints.back());
            }
            claim.distances.push_back(distance);
            claim.segments.push_back(&routeSegmentAtDistance(candidate.route, distance));
            ++section.sampleCount;
            const auto& position = claim.footprints.back().pose.position;
            for (auto* bounds : {&claim.bounds, &section.bounds}) {
                (*bounds)[0] = std::min((*bounds)[0], position[0] - radius);
                (*bounds)[1] = std::min((*bounds)[1], position[1] - radius);
                (*bounds)[2] = std::max((*bounds)[2], position[0] + radius);
                (*bounds)[3] = std::max((*bounds)[3], position[1] + radius);
            }
            if (distance >= to) {
                break;
            }
        }
        return claim;
    };
    const auto boundsOverlap = [](const std::array<double, 4>& first,
                                  const std::array<double, 4>& second) {
        return first[0] <= second[2] && second[0] <= first[2] && first[1] <= second[3] &&
               second[1] <= first[3];
    };
    const auto claimSamplesConflict = [&](const JunctionClaim& first, std::size_t mine,
                                          const JunctionClaim& second, std::size_t theirs,
                                          const MapTrafficActor& firstActor,
                                          const MapTrafficActor& secondActor) {
        std::array<const MapTrafficObstacle*, 2> firstBodies{&first.footprints[mine], nullptr};
        std::array<const MapTrafficObstacle*, 2> secondBodies{&second.footprints[theirs], nullptr};
        std::size_t firstBodyCount = 1;
        std::size_t secondBodyCount = 1;
        if (!first.rearFootprints.empty() && first.rearFootprints[mine].has_value()) {
            firstBodies[firstBodyCount++] = &*first.rearFootprints[mine];
        }
        if (!second.rearFootprints.empty() && second.rearFootprints[theirs].has_value()) {
            secondBodies[secondBodyCount++] = &*second.rearFootprints[theirs];
        }
        for (std::size_t firstBody = 0; firstBody < firstBodyCount; ++firstBody) {
            for (std::size_t secondBody = 0; secondBody < secondBodyCount; ++secondBody) {
                if (footprintsOverlapWithDiameters(
                        *firstBodies[firstBody], *secondBodies[secondBody], 0.25,
                        first.footprintDiameter, second.footprintDiameter) &&
                    !sameDirectedFlow(firstActor, first.distances[mine], *first.segments[mine],
                                      first.footprints[mine].pose, secondActor,
                                      second.distances[theirs], *second.segments[theirs],
                                      second.footprints[theirs].pose)) {
                    return true;
                }
            }
        }
        return false;
    };
    struct OccupancyCell {
        std::int64_t x = 0;
        std::int64_t y = 0;

        bool operator==(const OccupancyCell&) const = default;
    };
    struct OccupancyCellHash {
        std::size_t operator()(const OccupancyCell& cell) const noexcept {
            std::size_t seed = std::hash<std::int64_t>{}(cell.x);
            seed ^= std::hash<std::int64_t>{}(cell.y) + std::size_t{0x9e3779b9} + (seed << 6) +
                    (seed >> 2);
            return seed;
        }
    };
    constexpr double occupancyCellSizeMeters = 12.0;
    constexpr std::size_t routeDistanceIndexThreshold = 8;
    std::vector<std::vector<std::size_t>> routeActorsByDistance(actors.size());
    const auto cellForPosition = [](double x, double y,
                                    double cellSizeMeters) -> std::optional<OccupancyCell> {
        const double cellX = std::floor(x / cellSizeMeters);
        const double cellY = std::floor(y / cellSizeMeters);
        constexpr double minimumCell = -9.0e18;
        constexpr double maximumCell = 9.0e18;
        if (!std::isfinite(cellX) || !std::isfinite(cellY) || cellX < minimumCell ||
            cellX > maximumCell || cellY < minimumCell || cellY > maximumCell) {
            return std::nullopt;
        }
        return OccupancyCell{static_cast<std::int64_t>(cellX), static_cast<std::int64_t>(cellY)};
    };
    const auto occupancyCellForPosition = [&](double x, double y) {
        return cellForPosition(x, y, occupancyCellSizeMeters);
    };
    for (double remaining = elapsedSeconds; remaining > 1.0e-9;) {
        openbus::rendering::TraceScope stepTrace(
            "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.substep");
        const double step = std::min(remaining, 0.05);
        remaining -= step;
        const double currentSignalClockSeconds = signalClockSeconds + elapsedSeconds - remaining;
        std::vector<MapTrafficObstacle> occupied = obstacles;
        std::vector<MovementReservation> reservations;
        std::vector<JunctionClaim> junctionClaims;
        std::vector<std::optional<std::size_t>> activeClaimByActor(actors.size());
        openbus::rendering::TraceScope occupancyTrace(
            "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.substepOccupancyAndClaims");
        openbus::rendering::TraceScope footprintTrace(
            "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.substepFootprintBuild");
        for (const auto* actor : actors) {
            occupied.push_back(actorFootprint(*actor, actor->distanceMeters));
        }
        footprintTrace.finish();
        double maximumActorTravelMeters = 0.0;
        for (const MapTrafficActor* actor : actors) {
            maximumActorTravelMeters =
                std::max(maximumActorTravelMeters,
                         (actor->speedMetersPerSecond + acceleration * step) * step);
        }
        for (std::size_t routeClass = 0; routeClass < actorsByRouteClass.size(); ++routeClass) {
            auto& sortedActors = routeActorsByDistance[routeClass];
            sortedActors.clear();
            const auto& routeClassActors = actorsByRouteClass[routeClass];
            if (routeClassActors.size() < routeDistanceIndexThreshold) {
                continue;
            }
            const MapTrafficRoute& route = actors[routeClassActors.front()]->route;
            if (route.closed || route.loopStartDistance.has_value()) {
                continue;
            }
            sortedActors = routeClassActors;
            std::sort(sortedActors.begin(), sortedActors.end(),
                      [&](std::size_t first, std::size_t second) {
                          const double firstDistance = actors[first]->distanceMeters;
                          const double secondDistance = actors[second]->distanceMeters;
                          return firstDistance == secondDistance ? first < second
                                                                 : firstDistance < secondDistance;
                      });
        }
        openbus::rendering::TraceScope activeClaimsTrace(
            "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.substepActiveClaims");
        for (std::size_t candidateIndex = 0; candidateIndex < actors.size(); ++candidateIndex) {
            const MapTrafficActor& candidate = *actors[candidateIndex];
            if (const auto range = activeJunctionClaimRange(candidate)) {
                activeClaimByActor[candidateIndex] = junctionClaims.size();
                junctionClaims.push_back(makeJunctionClaim(
                    candidate, range->first, range->second, currentSignalClockSeconds, nullptr,
                    deferrableSamplingQueries ? &occupied[obstacles.size() + candidateIndex]
                                              : nullptr));
                junctionClaims.back().actorIndex = candidateIndex;
            }
        }
        activeClaimsTrace.finish();
        occupancyTrace.finish();
        std::unordered_map<OccupancyCell, std::vector<std::size_t>, OccupancyCellHash>
            occupancyCells;
        std::unordered_map<OccupancyCell, std::vector<std::size_t>, OccupancyCellHash>
            reservationCells;
        double largestReservationRadiusMeters = 0.0;
        bool reservationIndexValid = true;
        occupancyCells.reserve(occupied.size());
        std::vector<OccupancyCell> occupancyCellByIndex(occupied.size());
        std::vector<std::size_t> occupancySlotByIndex(occupied.size());
        // Actor dimensions and obstacle dimensions do not change during this substep.
        std::vector<double> occupiedDiameters;
        occupiedDiameters.reserve(occupied.size());
        for (std::size_t index = 0; index < occupied.size(); ++index) {
            const MapTrafficObstacle& footprint = occupied[index];
            occupiedDiameters.push_back(
                index < obstacles.size()
                    ? std::hypot(footprint.lengthMeters, footprint.widthMeters)
                    : actorFootprintSearchDiameter(*actors[index - obstacles.size()]));
        }
        double largestFootprintRadiusMeters = 0.0;
        bool occupancyIndexValid = true;
        {
            openbus::rendering::TraceScope occupancyIndexTrace(
                "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.substepOccupancyIndex");
            for (std::size_t index = 0; index < occupied.size(); ++index) {
                const MapTrafficObstacle& footprint = occupied[index];
                largestFootprintRadiusMeters =
                    std::max(largestFootprintRadiusMeters, occupiedDiameters[index] * 0.5);
                const auto cell = occupancyCellForPosition(footprint.pose.position[0],
                                                           footprint.pose.position[1]);
                if (!cell) {
                    occupancyIndexValid = false;
                    break;
                }
                auto& members = occupancyCells[*cell];
                occupancyCellByIndex[index] = *cell;
                occupancySlotByIndex[index] = members.size();
                members.push_back(index);
            }
        }
        // Candidates are returned in index order so the first conflict, and any diagnostics
        // recorded while scanning, match a full linear scan.
        const auto collectNearbyIndexed =
            [&](const MapTrafficObstacle& footprint, double footprintDiameter,
                double clearanceMeters, const auto& cells, double largestRadiusMeters,
                bool indexValid, std::size_t count, std::vector<std::size_t>& out,
                bool radialClearance = false,
                std::optional<std::size_t> excludedReservationRoute = std::nullopt) {
                out.clear();
                const auto collectAll = [&] {
                    if (excludedReservationRoute) {
                        for (std::size_t index = 0; index < count; ++index) {
                            if (routeClassByActor[reservations[index].actorIndex] !=
                                *excludedReservationRoute) {
                                out.push_back(index);
                            }
                        }
                    } else {
                        out.resize(count);
                        std::iota(out.begin(), out.end(), 0);
                    }
                };
                if (!indexValid) {
                    collectAll();
                    return;
                }
                double radius =
                    footprintDiameter * 0.5 + largestRadiusMeters +
                    (radialClearance ? 1.0 : std::numbers::sqrt2) * std::max(0.0, clearanceMeters);
                if (radialClearance) {
                    radius *= 1.0 + 8.0 * std::numeric_limits<double>::epsilon();
                }
                const double x = footprint.pose.position[0];
                const double y = footprint.pose.position[1];
                const auto minimum = occupancyCellForPosition(x - radius, y - radius);
                const auto maximum = occupancyCellForPosition(x + radius, y + radius);
                if (!minimum || !maximum ||
                    static_cast<long double>(maximum->x) - minimum->x > 256.0L ||
                    static_cast<long double>(maximum->y) - minimum->y > 256.0L) {
                    collectAll();
                    return;
                }
                for (std::int64_t cellX = minimum->x; cellX <= maximum->x; ++cellX) {
                    for (std::int64_t cellY = minimum->y; cellY <= maximum->y; ++cellY) {
                        const auto cell = cells.find({cellX, cellY});
                        if (cell != cells.end()) {
                            if (excludedReservationRoute) {
                                for (const std::size_t index : cell->second) {
                                    if (routeClassByActor[reservations[index].actorIndex] !=
                                        *excludedReservationRoute) {
                                        out.push_back(index);
                                    }
                                }
                            } else {
                                out.insert(out.end(), cell->second.begin(), cell->second.end());
                            }
                        }
                    }
                }
                std::sort(out.begin(), out.end());
            };
        const auto updateOccupiedFootprint = [&](std::size_t index,
                                                 const MapTrafficObstacle& footprint) {
            const auto cell =
                occupancyCellForPosition(footprint.pose.position[0], footprint.pose.position[1]);
            if (!cell) {
                occupancyIndexValid = false;
                occupied[index] = footprint;
                return;
            }
            if (!occupancyIndexValid || *cell == occupancyCellByIndex[index]) {
                occupied[index] = footprint;
                return;
            }
            const auto oldCell = occupancyCells.find(occupancyCellByIndex[index]);
            if (oldCell == occupancyCells.end()) {
                throw std::logic_error(trafficInputError(
                    "Traffic occupancy index lost a footprint cell", "footprintIndex=", index,
                    "oldCellX=", occupancyCellByIndex[index].x,
                    "oldCellY=", occupancyCellByIndex[index].y, "newCellX=", cell->x,
                    "newCellY=", cell->y, "occupancyCellCount=", occupancyCells.size()));
            }
            auto& oldMembers = oldCell->second;
            const std::size_t slot = occupancySlotByIndex[index];
            const std::size_t lastIndex = oldMembers.back();
            oldMembers[slot] = lastIndex;
            occupancySlotByIndex[lastIndex] = slot;
            oldMembers.pop_back();
            if (oldMembers.empty()) {
                occupancyCells.erase(oldCell);
            }
            auto& newMembers = occupancyCells[*cell];
            occupancyCellByIndex[index] = *cell;
            occupancySlotByIndex[index] = newMembers.size();
            newMembers.push_back(index);
            occupied[index] = footprint;
        };
        // First overlapping footprint in the local windows, not an authored path endpoint.
        // Samples are in ascending distance order, so the first conflict found is the nearest.
        std::vector<const JunctionClaim::Section*> overlappingClaimSections;
        const auto collectOverlappingSections = [&](const JunctionClaim::Section& firstSection,
                                                    const JunctionClaim& second) {
            overlappingClaimSections.clear();
            for (const JunctionClaim::Section& secondSection : second.sections) {
                if (boundsOverlap(firstSection.bounds, secondSection.bounds)) {
                    overlappingClaimSections.push_back(&secondSection);
                }
            }
        };
        const auto claimsConflict = [&](const JunctionClaim& first,
                                        const JunctionClaim& second) -> std::optional<double> {
            if (!boundsOverlap(first.bounds, second.bounds)) {
                return std::nullopt;
            }
            for (const JunctionClaim::Section& firstSection : first.sections) {
                collectOverlappingSections(firstSection, second);
                const std::size_t firstEndSample =
                    firstSection.firstSample + firstSection.sampleCount;
                for (std::size_t mine = firstSection.firstSample; mine < firstEndSample; ++mine) {
                    for (const JunctionClaim::Section* secondSectionPtr :
                         overlappingClaimSections) {
                        const auto& secondSection = *secondSectionPtr;
                        const std::size_t secondEndSample =
                            secondSection.firstSample + secondSection.sampleCount;
                        for (std::size_t theirs = secondSection.firstSample;
                             theirs < secondEndSample; ++theirs) {
                            if (claimSamplesConflict(first, mine, second, theirs, *first.actor,
                                                     *second.actor)) {
                                return first.distances[mine];
                            }
                        }
                    }
                }
            }
            return std::nullopt;
        };
        // Arrival estimates are cached on the claim; claims passed here are built and used
        // while their actors' states are unchanged.
        const auto claimArrival = [&](const JunctionClaim& claim, const MapTrafficActor& claimActor,
                                      std::size_t sample) -> const std::pair<double, double>& {
            if (claim.arrivalComputed.empty()) {
                claim.arrivalComputed.assign(claim.distances.size(), 0);
                claim.arrival.resize(claim.distances.size());
            }
            if (!claim.arrivalComputed[sample]) {
                const double distance = claim.distances[sample];
                const double travelDistance = std::max(0.0, distance - claimActor.distanceMeters);
                const double curveSpeed = mapTrafficCurveSpeedLimit(
                    claimActor.route, distance, claimActor.cruiseSpeedMetersPerSecond,
                    claimActor.minimumTurnRadiusMeters, claimActor.lengthMeters);
                const double targetSpeed =
                    std::min(claimActor.cruiseSpeedMetersPerSecond, curveSpeed);
                const double arrivalSeconds =
                    travelSeconds(travelDistance, claimActor.speedMetersPerSecond, targetSpeed);
                const double speedAtArrival =
                    std::max(2.0, std::min(targetSpeed, claimActor.speedMetersPerSecond +
                                                            acceleration * arrivalSeconds));
                claim.arrival[sample] = {arrivalSeconds, (claimActor.lengthMeters * 0.5 +
                                                          actorRearExtentMeters(claimActor)) *
                                                             0.5 / speedAtArrival};
                claim.arrivalComputed[sample] = 1;
            }
            return claim.arrival[sample];
        };
        const auto firstConflictOnArrival =
            [&](const JunctionClaim& first, const MapTrafficActor& firstActor,
                const JunctionClaim& second,
                const MapTrafficActor& secondActor) -> std::optional<double> {
            if (!boundsOverlap(first.bounds, second.bounds)) {
                return std::nullopt;
            }
            if (!deferrableSamplingQueries) {
                // Original evaluation order: every arrival query runs, so a malformed route
                // throws exactly where it did before the lazy/early-exit search below.
                std::optional<double> nearestConflict;
                for (const JunctionClaim::Section& firstSection : first.sections) {
                    for (const JunctionClaim::Section& secondSection : second.sections) {
                        if (!boundsOverlap(firstSection.bounds, secondSection.bounds)) {
                            continue;
                        }
                        const std::size_t firstEndSample =
                            firstSection.firstSample + firstSection.sampleCount;
                        const std::size_t secondEndSample =
                            secondSection.firstSample + secondSection.sampleCount;
                        for (std::size_t mine = firstSection.firstSample; mine < firstEndSample;
                             ++mine) {
                            const auto [firstArrivalSeconds, firstOccupancySeconds] =
                                claimArrival(first, firstActor, mine);
                            for (std::size_t theirs = secondSection.firstSample;
                                 theirs < secondEndSample; ++theirs) {
                                if (!claimSamplesConflict(first, mine, second, theirs, firstActor,
                                                          secondActor)) {
                                    continue;
                                }
                                const auto [secondArrivalSeconds, secondOccupancySeconds] =
                                    claimArrival(second, secondActor, theirs);
                                if (std::abs(firstArrivalSeconds - secondArrivalSeconds) <=
                                    priorityGapSeconds + firstOccupancySeconds +
                                        secondOccupancySeconds) {
                                    nearestConflict =
                                        std::min(nearestConflict.value_or(
                                                     std::numeric_limits<double>::infinity()),
                                                 first.distances[mine]);
                                }
                            }
                        }
                    }
                }
                return nearestConflict;
            }
            // Samples are in ascending distance order, so the first conflict is the nearest.
            for (const JunctionClaim::Section& firstSection : first.sections) {
                collectOverlappingSections(firstSection, second);
                const std::size_t firstEndSample =
                    firstSection.firstSample + firstSection.sampleCount;
                for (std::size_t mine = firstSection.firstSample; mine < firstEndSample; ++mine) {
                    for (const JunctionClaim::Section* secondSectionPtr :
                         overlappingClaimSections) {
                        const auto& secondSection = *secondSectionPtr;
                        const std::size_t secondEndSample =
                            secondSection.firstSample + secondSection.sampleCount;
                        for (std::size_t theirs = secondSection.firstSample;
                             theirs < secondEndSample; ++theirs) {
                            if (!claimSamplesConflict(first, mine, second, theirs, firstActor,
                                                      secondActor)) {
                                continue;
                            }
                            const auto [firstArrivalSeconds, firstOccupancySeconds] =
                                claimArrival(first, firstActor, mine);
                            const auto [secondArrivalSeconds, secondOccupancySeconds] =
                                claimArrival(second, secondActor, theirs);
                            const double safeArrivalGap =
                                priorityGapSeconds + firstOccupancySeconds + secondOccupancySeconds;
                            if (std::abs(firstArrivalSeconds - secondArrivalSeconds) <=
                                safeArrivalGap) {
                                return first.distances[mine];
                            }
                        }
                    }
                }
            }
            return std::nullopt;
        };
        std::vector<double> priorities(actors.size());
        std::vector<double> junctionArrivals(actors.size(),
                                             std::numeric_limits<double>::infinity());
        std::vector<std::optional<std::pair<double, double>>> upcomingJunctions(actors.size());
        // A committed turn must not yield to traffic that has not entered the junction.
        std::vector<char> committedTurningInJunction(actors.size(), 0);
        // Track center occupancy separately so a front-edge commitment cannot steal priority
        // from higher-priority traffic already established on the junction path.
        std::vector<char> actorCenterInJunction(actors.size(), 0);
        std::vector<char> actorCommittedInJunction(actors.size(), 0);
        // Equal-priority fallback: straight movements precede bends and turns; faster vehicles
        // precede slower ones that can more easily give way. A separate right-of-way rule applies
        // to straight crossing approaches and gives way to wait-age arbitration after 3 seconds.
        std::vector<int> movementTurnClass(actors.size(), 0);
        std::vector<int> movementSpeedClass(actors.size(), 0);
        for (std::size_t candidateIndex = 0; candidateIndex < actors.size(); ++candidateIndex) {
            const MapTrafficActor& candidate = *actors[candidateIndex];
            priorities[candidateIndex] = approachPriority(candidate);
            const double prioritySpeedMetersPerSecond = deferrableSamplingQueries
                                                            ? candidate.cruiseSpeedMetersPerSecond
                                                            : candidate.speedMetersPerSecond;
            movementSpeedClass[candidateIndex] = prioritySpeedMetersPerSecond < 3.0   ? 0
                                                 : prioritySpeedMetersPerSecond < 8.0 ? 1
                                                                                      : 2;
            const auto range = nextJunctionRange(candidate);
            upcomingJunctions[candidateIndex] = range;
            if (range) {
                junctionArrivals[candidateIndex] = actorArrivalSeconds(candidate, range->first);
                const auto entry = sampleMapTrafficRoute(candidate.route, range->first, 0.0);
                const auto exit = sampleMapTrafficRoute(candidate.route, range->second, 0.0);
                if (entry && exit) {
                    const double turnRadians = std::abs(std::remainder(
                        exit->headingRadians - entry->headingRadians, 2.0 * std::numbers::pi));
                    constexpr double straightTurnRadians = 45.0 * std::numbers::pi / 180.0;
                    constexpr double bendTurnRadians = 100.0 * std::numbers::pi / 180.0;
                    movementTurnClass[candidateIndex] = turnRadians < straightTurnRadians ? 0
                                                        : turnRadians < bendTurnRadians   ? 1
                                                                                          : 2;
                }
            }
            actorCenterInJunction[candidateIndex] =
                mapTrafficRoutePositionOnJunctionPath(candidate.route, candidate.distanceMeters);
            actorCommittedInJunction[candidateIndex] =
                mapTrafficActorOnJunctionPath(candidate, candidate.distanceMeters);
            committedTurningInJunction[candidateIndex] =
                movementTurnClass[candidateIndex] > 0 && actorCommittedInJunction[candidateIndex];
        }
        // Compare local arrival windows even inside a long junction spline. A vehicle that
        // can still stop before the conflict yields; occupying a distant part of that spline
        // does not confer right of way at every later crossing.
        std::vector<char> canStillYield(actors.size(), 0);
        std::vector<double> priorityStopDistances(actors.size(),
                                                  std::numeric_limits<double>::infinity());
        std::vector<std::vector<std::size_t>> yieldsTo(actors.size());
        const auto recordPriorityYield = [&](std::size_t lowIndex, std::size_t highIndex,
                                             double stopDistance) {
            canStillYield[lowIndex] = 1;
            auto& higherPriority = yieldsTo[lowIndex];
            if (stopDistance < priorityStopDistances[lowIndex]) {
                priorityStopDistances[lowIndex] = stopDistance;
                higherPriority.insert(higherPriority.begin(), highIndex);
            } else {
                higherPriority.push_back(highIndex);
            }
        };
        const double priorityYieldClearanceMeters = deferrableSamplingQueries ? 2.0 : 1.0;
        const double junctionYieldBufferMeters = deferrableSamplingQueries ? 1.5 : 0.0;
        std::vector<std::optional<JunctionClaim>> previewClaims(actors.size());
        const auto previewClaim = [&](std::size_t actorIndex) -> const JunctionClaim& {
            if (!previewClaims[actorIndex].has_value()) {
                const MapTrafficActor& candidate = *actors[actorIndex];
                const JunctionClaim* cachedActive =
                    deferrableSamplingQueries && activeClaimByActor[actorIndex]
                        ? &junctionClaims[*activeClaimByActor[actorIndex]]
                        : nullptr;
                previewClaims[actorIndex] = makeJunctionClaim(
                    candidate, candidate.distanceMeters,
                    candidate.distanceMeters + std::max(15.0, previewDistance(candidate)),
                    currentSignalClockSeconds, cachedActive,
                    deferrableSamplingQueries ? &occupied[obstacles.size() + actorIndex] : nullptr);
            }
            return *previewClaims[actorIndex];
        };
        openbus::rendering::TraceScope priorityTrace(
            "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.priorityPairArbitration");
        std::vector<char> priorityHeld(actors.size(), 0);
        std::vector<char> yieldingOnJunction(actors.size(), 0);
        for (std::size_t index = 0; index < actors.size(); ++index) {
            const MapTrafficActor& candidate = *actors[index];
            const bool junctionYielder =
                candidate.speedMetersPerSecond < 0.3 &&
                (candidate.blockReason == MapTrafficBlockReason::CrossingReservation ||
                 candidate.blockReason == MapTrafficBlockReason::JunctionTraffic);
            yieldingOnJunction[index] = actorCommittedInJunction[index] && junctionYielder;
            priorityHeld[index] = candidate.blockReason == MapTrafficBlockReason::Signal ||
                                  (candidate.speedMetersPerSecond < 0.3 &&
                                   (candidate.blockReason == MapTrafficBlockReason::Leader ||
                                    candidate.blockReason == MapTrafficBlockReason::Vehicle ||
                                    candidate.blockReason == MapTrafficBlockReason::Obstacle ||
                                    candidate.blockReason == MapTrafficBlockReason::Collision)) ||
                                  (!actorCommittedInJunction[index] && junctionYielder);
        }
        // The front-only turn check runs before the normal 250 m distance rejection.
        // Only move the rejection earlier when no pair can pass that check at 250 m.
        const bool canRejectDistantPriorityPairs =
            occupancyIndexValid && largestFootprintRadiusMeters * 2.0 + 4.0 < 249.0;
        // Same-route pairs are excluded from priority arbitration below.
        const bool singleRoutePriorityQueue =
            deferrableSamplingQueries && !actors.empty() &&
            actorsByRouteClass[routeClassByActor.front()].size() == actors.size();
        constexpr double priorityCellSizeMeters = 256.0;
        std::unordered_map<OccupancyCell, std::vector<std::size_t>, OccupancyCellHash>
            priorityCells;
        std::vector<OccupancyCell> priorityCellByActor(actors.size());
        bool priorityIndexValid = canRejectDistantPriorityPairs && !singleRoutePriorityQueue;
        if (priorityIndexValid) {
            priorityCells.reserve(actors.size());
            for (std::size_t index = 0; index < actors.size(); ++index) {
                const auto& position = occupied[obstacles.size() + index].pose.position;
                const auto cell = cellForPosition(position[0], position[1], priorityCellSizeMeters);
                if (!cell) {
                    priorityIndexValid = false;
                    break;
                }
                priorityCellByActor[index] = *cell;
                priorityCells[*cell].push_back(index);
            }
        }
        priorityIndexValid = priorityIndexValid && priorityCells.size() > 1;
        std::vector<std::size_t> priorityCandidates;
        std::vector<std::optional<std::array<double, 2>>> priorityHeadingByActor(actors.size());
        std::vector<std::array<double, 2>> travelDirectionByActor(actors.size());
        for (std::size_t index = 0; index < actors.size(); ++index) {
            const double heading = occupied[obstacles.size() + index].pose.headingRadians;
            travelDirectionByActor[index] = {std::sin(heading), std::cos(heading)};
        }
        const auto approachingFromRight = [&](std::size_t observerIndex, std::size_t otherIndex) {
            const MapTrafficActor& observer = *actors[observerIndex];
            const MapTrafficActor& other = *actors[otherIndex];
            const auto& observerPosition = occupied[obstacles.size() + observerIndex].pose.position;
            const auto& otherPosition = occupied[obstacles.size() + otherIndex].pose.position;
            const auto& observerDirection = travelDirectionByActor[observerIndex];
            const auto& otherDirection = travelDirectionByActor[otherIndex];
            const double determinant =
                observerDirection[0] * otherDirection[1] - observerDirection[1] * otherDirection[0];
            if (std::abs(determinant) < 0.5) {
                return false;
            }
            const double dx = otherPosition[0] - observerPosition[0];
            const double dy = otherPosition[1] - observerPosition[1];
            const double observerDistance =
                (dx * otherDirection[1] - dy * otherDirection[0]) / determinant;
            const double otherDistance =
                (dx * observerDirection[1] - dy * observerDirection[0]) / determinant;
            constexpr double maximumApproachDistanceMeters = 250.0;
            if (observerDistance < -observer.lengthMeters * 0.5 ||
                otherDistance < -other.lengthMeters * 0.5 ||
                observerDistance > maximumApproachDistanceMeters ||
                otherDistance > maximumApproachDistanceMeters) {
                return false;
            }
            const double lateralOffset = dx * observerDirection[1] - dy * observerDirection[0];
            return lateralOffset > 0.5;
        };
        for (std::size_t lowIndex = 0; !singleRoutePriorityQueue && lowIndex < actors.size();
             ++lowIndex) {
            const MapTrafficActor& low = *actors[lowIndex];
            const auto& lowPosition = occupied[obstacles.size() + lowIndex].pose.position;
            priorityCandidates.clear();
            if (priorityIndexValid) {
                const auto cell = priorityCellByActor[lowIndex];
                for (std::int64_t x = cell.x - 1; x <= cell.x + 1; ++x) {
                    for (std::int64_t y = cell.y - 1; y <= cell.y + 1; ++y) {
                        const auto found = priorityCells.find({x, y});
                        if (found != priorityCells.end()) {
                            if (deferrableSamplingQueries) {
                                for (const std::size_t highIndex : found->second) {
                                    if (highIndex != lowIndex && !priorityHeld[highIndex] &&
                                        routeClassByActor[lowIndex] !=
                                            routeClassByActor[highIndex]) {
                                        priorityCandidates.push_back(highIndex);
                                    }
                                }
                            } else {
                                priorityCandidates.insert(priorityCandidates.end(),
                                                          found->second.begin(),
                                                          found->second.end());
                            }
                        }
                    }
                }
                std::sort(priorityCandidates.begin(), priorityCandidates.end());
            }
            const std::size_t candidateCount =
                priorityIndexValid ? priorityCandidates.size() : actors.size();
            for (std::size_t candidateIndex = 0; candidateIndex < candidateCount;
                 ++candidateIndex) {
                const std::size_t highIndex =
                    priorityIndexValid ? priorityCandidates[candidateIndex] : candidateIndex;
                if (deferrableSamplingQueries &&
                    (highIndex == lowIndex || priorityHeld[highIndex] ||
                     routeClassByActor[lowIndex] == routeClassByActor[highIndex])) {
                    continue;
                }
                const auto& highPosition = occupied[obstacles.size() + highIndex].pose.position;
                if (canRejectDistantPriorityPairs &&
                    std::hypot(highPosition[0] - lowPosition[0], highPosition[1] - lowPosition[1]) >
                        250.0) {
                    continue;
                }
                const MapTrafficActor& high = *actors[highIndex];
                const bool equalPathPriority = priorities[highIndex] == priorities[lowIndex];
                const bool rightOfWayApplies =
                    equalPathPriority && movementTurnClass[highIndex] == 0 &&
                    movementTurnClass[lowIndex] == 0 && !actorCommittedInJunction[highIndex] &&
                    !actorCommittedInJunction[lowIndex] &&
                    (low.junctionWaitSeconds < 3.0 && high.junctionWaitSeconds < 3.0) &&
                    approachingFromRight(lowIndex, highIndex) !=
                        approachingFromRight(highIndex, lowIndex);
                bool legacyTieBreaksInFavorOfHigh = false;
                const bool lowYieldedToHigh =
                    low.blockReason == MapTrafficBlockReason::JunctionTraffic &&
                    low.blockingActor == &high;
                if (movementTurnClass[highIndex] != movementTurnClass[lowIndex]) {
                    legacyTieBreaksInFavorOfHigh =
                        movementTurnClass[highIndex] < movementTurnClass[lowIndex];
                } else if (actorCenterInJunction[lowIndex] && actorCenterInJunction[highIndex]) {
                    // A fixed order prevents braking from reversing precedence or forming
                    // cycles between vehicles already on junction paths.
                    legacyTieBreaksInFavorOfHigh = highIndex < lowIndex;
                } else if (movementSpeedClass[highIndex] != movementSpeedClass[lowIndex]) {
                    legacyTieBreaksInFavorOfHigh =
                        movementSpeedClass[highIndex] > movementSpeedClass[lowIndex];
                } else if (junctionArrivals[highIndex] != junctionArrivals[lowIndex]) {
                    legacyTieBreaksInFavorOfHigh =
                        junctionArrivals[highIndex] < junctionArrivals[lowIndex];
                } else if (high.junctionWaitSeconds > low.junctionWaitSeconds + 1.0e-6) {
                    legacyTieBreaksInFavorOfHigh = true;
                } else if (low.junctionWaitSeconds > high.junctionWaitSeconds + 1.0e-6) {
                    legacyTieBreaksInFavorOfHigh = false;
                } else {
                    legacyTieBreaksInFavorOfHigh = highIndex < lowIndex;
                }
                const bool tieBreaksInFavorOfHigh =
                    equalPathPriority &&
                    (rightOfWayApplies ? approachingFromRight(lowIndex, highIndex)
                                       : legacyTieBreaksInFavorOfHigh);
                const bool highHasPrecedence =
                    priorities[highIndex] > priorities[lowIndex] || tieBreaksInFavorOfHigh;
                // A long vehicle's nose can enter the junction while it is still alongside
                // through traffic on the approach. Treat that as a yieldable turn only if
                // its sampled footprint can stop before the conflict.
                const auto adjacentFrontOnlyTurn = [&](std::size_t turnIndex,
                                                       std::size_t throughIndex) {
                    if (!committedTurningInJunction[turnIndex] ||
                        actorCenterInJunction[turnIndex] || movementTurnClass[throughIndex] != 0) {
                        return false;
                    }
                    const auto& turn = occupied[obstacles.size() + turnIndex];
                    const auto& through = occupied[obstacles.size() + throughIndex];
                    const double heading = through.pose.headingRadians;
                    if (std::cos(turn.pose.headingRadians - heading) < 0.95) {
                        return false;
                    }
                    const double dx = turn.pose.position[0] - through.pose.position[0];
                    const double dy = turn.pose.position[1] - through.pose.position[1];
                    const double along = std::abs(dx * std::sin(heading) + dy * std::cos(heading));
                    const double across = std::abs(dx * std::cos(heading) - dy * std::sin(heading));
                    if (along > (turn.lengthMeters + through.lengthMeters) * 0.5 ||
                        across > (turn.widthMeters + through.widthMeters) * 0.5 + 4.0) {
                        return false;
                    }
                    const MapTrafficActor& turningActor = *actors[turnIndex];
                    const auto conflict =
                        firstConflictOnArrival(previewClaim(turnIndex), turningActor,
                                               previewClaim(throughIndex), *actors[throughIndex]);
                    return conflict.has_value() && *conflict - turningActor.distanceMeters >=
                                                       turningActor.speedMetersPerSecond *
                                                               turningActor.speedMetersPerSecond /
                                                               (2.0 * braking) +
                                                           priorityYieldClearanceMeters;
                };
                const bool lowIsAdjacentFrontOnlyTurn = adjacentFrontOnlyTurn(lowIndex, highIndex);
                const bool highIsAdjacentFrontOnlyTurn = adjacentFrontOnlyTurn(highIndex, lowIndex);
                const bool committedTurnPrecedenceDiffers =
                    committedTurningInJunction[highIndex] != committedTurningInJunction[lowIndex];
                const bool highPrecedesJunctionYielder =
                    actorCommittedInJunction[highIndex] && yieldingOnJunction[lowIndex];
                const bool highIsEstablishedInJunction =
                    actorCenterInJunction[highIndex] && !actorCenterInJunction[lowIndex] &&
                    movementTurnClass[lowIndex] > 0 && highHasPrecedence;
                const bool highHasPriority =
                    lowIsAdjacentFrontOnlyTurn || highIsAdjacentFrontOnlyTurn ? highHasPrecedence
                    : highPrecedesJunctionYielder
                        ? highHasPrecedence
                        : highIsEstablishedInJunction ||
                              (committedTurnPrecedenceDiffers
                                   ? committedTurningInJunction[highIndex] != 0
                                   : highHasPrecedence);
                if (highIndex == lowIndex || !highHasPriority || priorityHeld[highIndex]) {
                    continue;
                }
                if (!canRejectDistantPriorityPairs &&
                    std::hypot(highPosition[0] - lowPosition[0], highPosition[1] - lowPosition[1]) >
                        250.0) {
                    continue;
                }
                // Same as sameDirectedRoute(low, high) without the pointer lookups.
                if (routeClassByActor[lowIndex] == routeClassByActor[highIndex] ||
                    queuedBehindInLane(low, occupied[obstacles.size() + lowIndex], high,
                                       occupied[obstacles.size() + highIndex],
                                       &priorityHeadingByActor[lowIndex]) ||
                    queuedBehindInLane(high, occupied[obstacles.size() + highIndex], low,
                                       occupied[obstacles.size() + lowIndex],
                                       &priorityHeadingByActor[highIndex])) {
                    continue;
                }
                // Opposing turns that share a non-passing connector need a single winner,
                // even when their local arrival windows initially appear time-separated.
                if (!mapTrafficActorOnJunctionPath(low, low.distanceMeters) &&
                    opposingJunctionMovements(low, high)) {
                    const auto lowJunction = deferrableSamplingQueries ? upcomingJunctions[lowIndex]
                                                                       : nextJunctionRange(low);
                    if (lowJunction.has_value()) {
                        const double stopDistance = lowJunction->first - low.lengthMeters * 0.5 -
                                                    0.5 - junctionYieldBufferMeters;
                        if (stopDistance - low.distanceMeters >=
                            low.speedMetersPerSecond * low.speedMetersPerSecond / (2.0 * braking)) {
                            recordPriorityYield(lowIndex, highIndex, stopDistance);
                            continue;
                        }
                    }
                }
                const auto conflict = [&] {
                    // Build in a fixed order so a failing claim throws deterministically.
                    const JunctionClaim& lowPreview = previewClaim(lowIndex);
                    const JunctionClaim& highPreview = previewClaim(highIndex);
                    return firstConflictOnArrival(lowPreview, low, highPreview, high);
                }();
                // Once a turn has entered, do not assign it a priority stop inside the
                // junction; it must clear while physical collision checks remain active.
                if (conflict.has_value() && !committedTurningInJunction[lowIndex] &&
                    highIsEstablishedInJunction && movementTurnClass[lowIndex] > 0) {
                    const auto lowJunction = deferrableSamplingQueries ? upcomingJunctions[lowIndex]
                                                                       : nextJunctionRange(low);
                    if (lowJunction.has_value()) {
                        const double stopDistance = lowJunction->first - low.lengthMeters * 0.5 -
                                                    priorityYieldClearanceMeters -
                                                    junctionYieldBufferMeters;
                        if (stopDistance - low.distanceMeters >=
                            low.speedMetersPerSecond * low.speedMetersPerSecond / (2.0 * braking)) {
                            recordPriorityYield(lowIndex, highIndex, stopDistance);
                            continue;
                        }
                    }
                }
                const double conflictStopBuffer =
                    lowIsAdjacentFrontOnlyTurn
                        ? priorityYieldClearanceMeters
                        : low.lengthMeters * 0.5 + priorityYieldClearanceMeters;
                std::optional<bool> footprintBlocksHigh;
                const auto currentFootprintBlocksHigh = [&] {
                    if (footprintBlocksHigh) {
                        return *footprintBlocksHigh;
                    }
                    const JunctionClaim& lowPreview = previewClaim(lowIndex);
                    const JunctionClaim& highPreview = previewClaim(highIndex);
                    for (std::size_t sample = 0; sample < highPreview.distances.size(); ++sample) {
                        if (claimSamplesConflict(lowPreview, 0, highPreview, sample, low, high)) {
                            footprintBlocksHigh = true;
                            return true;
                        }
                    }
                    footprintBlocksHigh = false;
                    return false;
                };
                if (conflict.has_value() &&
                    (!committedTurningInJunction[lowIndex] || highPrecedesJunctionYielder ||
                     lowIsAdjacentFrontOnlyTurn) &&
                    (!actorCenterInJunction[lowIndex] || !actorCenterInJunction[highIndex] ||
                     low.speedMetersPerSecond >= 0.3 || !currentFootprintBlocksHigh()) &&
                    (*conflict - low.distanceMeters >=
                         low.speedMetersPerSecond * low.speedMetersPerSecond / (2.0 * braking) +
                             conflictStopBuffer ||
                     (actorCenterInJunction[lowIndex] && actorCenterInJunction[highIndex] &&
                      (lowYieldedToHigh || low.speedMetersPerSecond < 0.3) &&
                      *conflict - low.distanceMeters >= low.lengthMeters * 0.5 &&
                      !currentFootprintBlocksHigh()))) {
                    recordPriorityYield(lowIndex, highIndex, *conflict - conflictStopBuffer);
                }
            }
        }
        priorityTrace.finish();
        const auto yieldsForPriority = [&](std::size_t lowIndex, std::size_t highIndex) {
            return canStillYield[lowIndex] &&
                   std::ranges::find(yieldsTo[lowIndex], highIndex) != yieldsTo[lowIndex].end();
        };
        std::vector<std::size_t> priorityOrder(actors.size());
        std::iota(priorityOrder.begin(), priorityOrder.end(), 0);
        std::stable_sort(
            priorityOrder.begin(), priorityOrder.end(), [&](std::size_t first, std::size_t second) {
                if (actorCenterInJunction[first] != actorCenterInJunction[second]) {
                    return actorCenterInJunction[first] != 0;
                }
                if (actorCommittedInJunction[first] != actorCommittedInJunction[second]) {
                    return actorCommittedInJunction[first] != 0;
                }
                if (priorities[first] != priorities[second]) {
                    return priorities[first] > priorities[second];
                }
                if (deferrableSamplingQueries) {
                    if (movementTurnClass[first] != movementTurnClass[second]) {
                        return movementTurnClass[first] < movementTurnClass[second];
                    }
                    if (movementSpeedClass[first] != movementSpeedClass[second]) {
                        return movementSpeedClass[first] > movementSpeedClass[second];
                    }
                    if (junctionArrivals[first] != junctionArrivals[second]) {
                        return junctionArrivals[first] < junctionArrivals[second];
                    }
                }
                // Waiting time breaks ties only after established occupancy and authored priority.
                return actors[first]->junctionWaitSeconds > actors[second]->junctionWaitSeconds;
            });
        openbus::rendering::TraceScope movementTrace(
            "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.actorMovementPass");
        // Reused across actors to avoid per-actor allocations.
        std::vector<std::size_t> nearbyOccupied;
        std::vector<std::size_t> nearbyReservations;
        const auto onJunctionPath = [](const MapTrafficActor& candidate, double distance) {
            return mapTrafficActorOnJunctionPath(candidate, distance);
        };
        // Other actors can move during this pass; invalidate their cached state on movement.
        std::vector<std::optional<bool>> currentJunctionOccupancy(actors.size());
        if (deferrableSamplingQueries) {
            for (std::size_t actorIndex = 0; actorIndex < actors.size(); ++actorIndex) {
                currentJunctionOccupancy[actorIndex] = actorCommittedInJunction[actorIndex] != 0;
            }
        }
        const auto actorCurrentlyOnJunction = [&](std::size_t actorIndex) {
            const MapTrafficActor& candidate = *actors[actorIndex];
            if (!deferrableSamplingQueries) {
                return onJunctionPath(candidate, candidate.distanceMeters);
            }
            auto& cached = currentJunctionOccupancy[actorIndex];
            if (!cached.has_value()) {
                cached = onJunctionPath(candidate, candidate.distanceMeters);
            }
            return *cached;
        };
        for (const std::size_t index : priorityOrder) {
            openbus::rendering::TraceScope actorTrace(
                "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.actorMovement");
            auto& actor = *actors[index];
            const std::size_t own = obstacles.size() + index;
            const double physicalFootprintDiameter = occupiedDiameters[own];
            std::optional<double> lookaheadFootprintDiameter;
            bool blockedByCrossingReservation = false;
            bool blockedByJunctionTraffic = false;
            const bool committedToJunction = deferrableSamplingQueries
                                                 ? actorCommittedInJunction[index] != 0
                                                 : onJunctionPath(actor, actor.distanceMeters);
            bool junctionInLookahead = committedToJunction;
            std::optional<std::pair<double, double>> upcomingJunctionRange;
            if (!committedToJunction) {
                upcomingJunctionRange =
                    deferrableSamplingQueries ? upcomingJunctions[index] : nextJunctionRange(actor);
            }
            const MapTrafficActor* priorityTraffic =
                canStillYield[index] && !yieldsTo[index].empty() ? actors[yieldsTo[index].front()]
                                                                 : nullptr;
            MapTrafficBlockReason clearBlockReason = MapTrafficBlockReason::None;
            // In-lane leaders, moving or queued. The following model already controls the gap
            // to them, so the lookahead must not add its larger obstacle clearance on top.
            std::vector<const MapTrafficActor*> laneLeaders;
            std::vector<bool> followingObstacleLookahead(obstacles.size(), false);
            const MapTrafficActor* clearBlockingActor = nullptr;
            std::optional<std::size_t> clearBlockingObstacle;
            const auto clearAt = [&](double distance, double clearance,
                                     bool allowFollowingVehicleLookahead,
                                     std::optional<bool> knownJunctionAtDistance = std::nullopt) {
                const auto* cachedFootprint =
                    distance == actor.distanceMeters
                        ? &occupied[own]
                        : cachedClaimFootprint(
                              previewClaims[index] ? &*previewClaims[index] : nullptr, distance);
                auto footprint =
                    cachedFootprint != nullptr ? *cachedFootprint : actorFootprint(actor, distance);
                const MapTrafficObstacle physicalFootprint = footprint;
                double footprintDiameter = physicalFootprintDiameter;
                const auto actorOnJunctionAtDistance = [&] {
                    if (!deferrableSamplingQueries) {
                        return onJunctionPath(actor, distance);
                    }
                    if (!knownJunctionAtDistance.has_value()) {
                        knownJunctionAtDistance = onJunctionPath(actor, distance);
                    }
                    return *knownJunctionAtDistance;
                };
                const bool committedJunctionMovement =
                    committedTurningInJunction[index] && actorOnJunctionAtDistance();
                if (clearance > 0.5 && !committedJunctionMovement) {
                    // Headway is ahead of the nose, not behind the tail of the leader.
                    const double extension = clearance - 0.25;
                    footprint.lengthMeters += extension;
                    footprint.pose.position[0] +=
                        std::sin(footprint.pose.headingRadians) * extension * 0.5;
                    footprint.pose.position[1] +=
                        std::cos(footprint.pose.headingRadians) * extension * 0.5;
                    if (clearance == 2.0) {
                        if (!lookaheadFootprintDiameter.has_value()) {
                            lookaheadFootprintDiameter =
                                std::max(physicalFootprintDiameter,
                                         std::hypot(footprint.lengthMeters, footprint.widthMeters));
                        }
                        footprintDiameter = *lookaheadFootprintDiameter;
                    } else {
                        footprintDiameter =
                            std::max(physicalFootprintDiameter,
                                     std::hypot(footprint.lengthMeters, footprint.widthMeters));
                    }
                    clearance = 0.25;
                }
                const auto blocksAt = [&](std::size_t other) {
                    if (other == own) {
                        return false;
                    }
                    const bool otherIsActor = other >= obstacles.size();
                    const MapTrafficActor* otherActor =
                        otherIsActor ? actors[other - obstacles.size()] : nullptr;
                    const bool bothOnJunction = otherActor != nullptr && clearance <= 0.5 &&
                                                actorOnJunctionAtDistance() &&
                                                actorCurrentlyOnJunction(other - obstacles.size());
                    const bool otherYieldsToCommittedActor =
                        otherActor != nullptr && committedJunctionMovement &&
                        !actorCurrentlyOnJunction(other - obstacles.size()) &&
                        yieldsForPriority(other - obstacles.size(), index);
                    const double pairClearance =
                        bothOnJunction || otherYieldsToCommittedActor ? 0.1 : clearance;
                    const MapTrafficObstacle& candidateFootprint =
                        otherActor == nullptr ? physicalFootprint : footprint;
                    const double candidateClearance =
                        otherActor == nullptr
                            ? (committedJunctionMovement ? turningObstacleClearanceMeters : 0.5)
                            : pairClearance;
                    const ActorFootprintSet currentActorBodies =
                        actorFootprintsAt(actor, actor.distanceMeters);
                    ActorFootprintSet candidateActorBodies = actorFootprintsAt(actor, distance);
                    candidateActorBodies.values[0] = physicalFootprint;
                    ActorFootprintSet otherBodies;
                    if (otherActor != nullptr) {
                        otherBodies = actorFootprintsAt(*otherActor, otherActor->distanceMeters);
                    } else {
                        otherBodies.values[0] = occupied[other];
                        otherBodies.count = 1;
                    }
                    for (std::size_t candidateBody = 0; candidateBody < candidateActorBodies.count;
                         ++candidateBody) {
                        for (std::size_t otherBody = 0; otherBody < otherBodies.count;
                             ++otherBody) {
                            if (candidateBody == 0 && otherBody == 0) {
                                continue;
                            }
                            const double proposedSeparation = footprintSeparation(
                                candidateActorBodies.values[candidateBody],
                                otherBodies.values[otherBody], candidateClearance);
                            const double currentSeparation = footprintSeparation(
                                currentActorBodies.values[candidateBody],
                                otherBodies.values[otherBody], candidateClearance);
                            if (proposedSeparation <= 0.0 &&
                                proposedSeparation + 1.0e-6 < currentSeparation) {
                                clearBlockReason = otherActor == nullptr
                                                       ? MapTrafficBlockReason::Obstacle
                                                       : MapTrafficBlockReason::Vehicle;
                                clearBlockingActor = otherActor;
                                clearBlockingObstacle.reset();
                                if (otherActor == nullptr) {
                                    clearBlockingObstacle = other;
                                }
                                return true;
                            }
                        }
                    }
                    if (!footprintsOverlapWithDiameters(
                            candidateFootprint, occupied[other], candidateClearance,
                            otherActor == nullptr ? physicalFootprintDiameter : footprintDiameter,
                            occupiedDiameters[other])) {
                        return false;
                    }
                    if (allowFollowingVehicleLookahead && other < obstacles.size() &&
                        followingObstacleLookahead[other]) {
                        return false;
                    }
                    if (other < obstacles.size() &&
                        footprintSeparation(physicalFootprint, occupied[other], 0.5) + 1.0e-6 >=
                            footprintSeparation(occupied[own], occupied[other], 0.5)) {
                        return false;
                    }
                    if (otherActor != nullptr &&
                        queuedBehindInLane(actor, occupied[own], *otherActor, occupied[other])) {
                        const double currentSeparation =
                            footprintSeparation(occupied[own], occupied[other], 0.0);
                        const double proposedSeparation =
                            footprintSeparation(physicalFootprint, occupied[other], 0.0);
                        if (distance == actor.distanceMeters
                                ? proposedSeparation + 1.0e-9 >= currentSeparation
                                : proposedSeparation > currentSeparation + 1.0e-9) {
                            return false;
                        }
                    }
                    clearBlockReason = MapTrafficBlockReason::Obstacle;
                    clearBlockingActor = nullptr;
                    clearBlockingObstacle.reset();
                    if (other < obstacles.size()) {
                        clearBlockingObstacle = other;
                    }
                    if (other >= obstacles.size()) {
                        // Sustained junction blocks may move only when separation improves.
                        const bool collisionDeadlockRecovery =
                            actor.junctionWaitSeconds >= 1.0 &&
                            (actorCurrentlyOnJunction(index) ||
                             actorCurrentlyOnJunction(other - obstacles.size()));
                        if (collisionDeadlockRecovery &&
                            footprintSeparation(physicalFootprint, occupied[other], pairClearance) +
                                    1.0e-6 >=
                                footprintSeparation(occupied[own], occupied[other],
                                                    pairClearance)) {
                            return false;
                        }
                        if (allowFollowingVehicleLookahead &&
                            ((routeClassByActor[index] ==
                                  routeClassByActor[other - obstacles.size()] &&
                              isBehindOnRoute(actor, *otherActor)) ||
                             std::ranges::find(laneLeaders, otherActor) != laneLeaders.end())) {
                            return false;
                        }
                        clearBlockingActor = otherActor;
                        const bool crossing =
                            std::abs(std::cos(footprint.pose.headingRadians -
                                              occupied[other].pose.headingRadians)) < 0.7;
                        const bool otherOnJunction =
                            actorCurrentlyOnJunction(other - obstacles.size());
                        if ((actorOnJunctionAtDistance() && crossing) || otherOnJunction) {
                            blockedByJunctionTraffic = true;
                            clearBlockReason = MapTrafficBlockReason::JunctionTraffic;
                        } else {
                            clearBlockReason = MapTrafficBlockReason::Vehicle;
                        }
                    }
                    return true;
                };
                collectNearbyIndexed(footprint, footprintDiameter, clearance, occupancyCells,
                                     largestFootprintRadiusMeters, occupancyIndexValid,
                                     occupied.size(), nearbyOccupied);
                for (const std::size_t other : nearbyOccupied) {
                    if (blocksAt(other)) {
                        return false;
                    }
                }
                // Crossing reservations on the same route are ignored by the narrow phase.
                collectNearbyIndexed(footprint, footprintDiameter, clearance, reservationCells,
                                     largestReservationRadiusMeters, reservationIndexValid,
                                     reservations.size(), nearbyReservations, false,
                                     deferrableSamplingQueries
                                         ? std::optional<std::size_t>(routeClassByActor[index])
                                         : std::nullopt);
                for (const std::size_t reservationIndex : nearbyReservations) {
                    auto& reservation = reservations[reservationIndex];
                    // Most reserved samples are far away; reject them before route comparisons.
                    if (!footprintsOverlapWithDiameters(
                            footprint, reservation.footprint, clearance, footprintDiameter,
                            occupiedDiameters[obstacles.size() + reservation.actorIndex])) {
                        continue;
                    }
                    if (yieldsForPriority(reservation.actorIndex, index)) {
                        continue;
                    }
                    const MapTrafficRouteSegment& candidateSegment =
                        routeSegmentAtDistance(actor.route, distance);
                    const MapTrafficRouteSegment& reservedSegment = routeSegmentAtDistance(
                        reservation.actor->route, reservation.distanceMeters);
                    const bool samePathGeometry =
                        candidateSegment.points.empty() && reservedSegment.points.empty()
                            ? candidateSegment.spline.placement.splineId != 0 &&
                                  candidateSegment.spline.placement.splineId ==
                                      reservedSegment.spline.placement.splineId
                            : candidateSegment.points == reservedSegment.points;
                    const bool sameDirectedPath =
                        candidateSegment.reversed == reservedSegment.reversed &&
                        candidateSegment.pathLateralMeters == reservedSegment.pathLateralMeters &&
                        candidateSegment.pathHeightMeters == reservedSegment.pathHeightMeters &&
                        actor.lateralOffsetMeters == reservation.actor->lateralOffsetMeters &&
                        samePathGeometry;
                    if (sameDirectedPath) {
                        continue;
                    }
                    if (routeClassByActor[index] == routeClassByActor[reservation.actorIndex]) {
                        continue;
                    }
                    const bool sameFlow = sameDirectedFlow(
                        actor, distance, candidateSegment, footprint.pose, *reservation.actor,
                        reservation.distanceMeters, reservedSegment, reservation.footprint.pose);
                    // Following is handled separately; reserve crossing movements only.
                    if (!sameFlow &&
                        std::abs(std::cos(footprint.pose.headingRadians -
                                          reservation.footprint.pose.headingRadians)) < 0.7) {
                        if (!reservation.arrivalSeconds.has_value()) {
                            reservation.arrivalSeconds =
                                step +
                                actorArrivalSeconds(*reservation.actor, reservation.distanceMeters);
                        }
                        const double reservationArrivalSeconds = *reservation.arrivalSeconds;
                        const double candidateArrivalSeconds = actorArrivalSeconds(actor, distance);
                        const double candidateTargetSpeed =
                            std::min(actor.cruiseSpeedMetersPerSecond,
                                     mapTrafficCurveSpeedLimit(
                                         actor.route, distance, actor.cruiseSpeedMetersPerSecond,
                                         actor.minimumTurnRadiusMeters, actor.lengthMeters));
                        const double candidateArrivalSpeed =
                            std::max(2.0, std::min(candidateTargetSpeed,
                                                   actor.speedMetersPerSecond +
                                                       acceleration * candidateArrivalSeconds));
                        const double reservationArrivalSpeed =
                            std::max(2.0, std::min(reservation.actor->cruiseSpeedMetersPerSecond,
                                                   reservation.actor->speedMetersPerSecond +
                                                       acceleration * reservationArrivalSeconds));
                        const double safeArrivalGap =
                            0.25 +
                            (actor.lengthMeters * 0.5 + actorRearExtentMeters(actor)) * 0.5 /
                                candidateArrivalSpeed +
                            (reservation.actor->lengthMeters * 0.5 +
                             actorRearExtentMeters(*reservation.actor)) *
                                0.5 / reservationArrivalSpeed;
                        if (std::abs(candidateArrivalSeconds - reservationArrivalSeconds) <=
                            safeArrivalGap) {
                            blockedByCrossingReservation = true;
                            clearBlockReason = MapTrafficBlockReason::CrossingReservation;
                            clearBlockingActor = reservation.actor;
                            clearBlockingObstacle.reset();
                            return false;
                        }
                    }
                }
                return true;
            };
            double target = actor.cruiseSpeedMetersPerSecond;
            MapTrafficBlockReason targetReason = MapTrafficBlockReason::None;
            const MapTrafficActor* targetBlockingActor = nullptr;
            std::optional<std::size_t> targetBlockingObstacle;
            const auto limitTarget = [&](double limit, MapTrafficBlockReason reason,
                                         const MapTrafficActor* blockingActor = nullptr,
                                         std::optional<std::size_t> blockingObstacle = {}) {
                if (limit < target) {
                    target = limit;
                    targetReason = reason;
                    targetBlockingActor = blockingActor;
                    targetBlockingObstacle = blockingObstacle;
                }
            };
            const auto limitTargetFromSquaredSpeed = [&](double limitSquared) {
                if (limitSquared < target * target) {
                    limitTarget(std::sqrt(std::max(0.0, limitSquared)),
                                MapTrafficBlockReason::None);
                }
            };
            double nearestFollowingGapMeters = std::numeric_limits<double>::infinity();
            double nearestFollowingSpeedMetersPerSecond = 0.0;
            const MapTrafficActor* nearestFollowingActor = nullptr;
            const MapTrafficObstacle& actorFootprintNow = occupied[own];
            const double actorHeading = actorFootprintNow.pose.headingRadians;
            const double actorHeadingSin = std::sin(actorHeading);
            const double actorHeadingCos = std::cos(actorHeading);
            const ActorLongitudinalExtents actorExtents =
                actorLongitudinalExtents(actor, actor.distanceMeters);
            const bool openRoute = !actor.route.closed && !actor.route.loopStartDistance;
            // Beyond this gap even a stopped leader cannot lower the following target.
            const double followingRangeMeters =
                standstillFollowingGapMeters + actor.speedMetersPerSecond * headwaySeconds +
                actor.speedMetersPerSecond * actor.speedMetersPerSecond / (2.0 * braking) +
                actor.cruiseSpeedMetersPerSecond * followingResponseSeconds + 5.0 +
                actorFootprintSearchDiameter(actor);
            openbus::rendering::TraceScope followingTrace(
                "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.actorFollowingSearch");
            openbus::rendering::TraceScope candidateTrace(
                "traffic",
                "MapTrafficRuntime::advanceMapTrafficDriving.actorFollowingCandidateCollection");
            collectNearbyIndexed(actorFootprintNow, physicalFootprintDiameter, followingRangeMeters,
                                 occupancyCells, largestFootprintRadiusMeters, occupancyIndexValid,
                                 occupied.size(), nearbyOccupied, true);
            // Same-route leaders are considered regardless of spatial distance, including
            // across loop seams and on routes that double back.
            const auto& routeActors = actorsByRouteClass[routeClassByActor[index]];
            if (routeActors.size() > 1) {
                const auto& sortedRouteActors = routeActorsByDistance[routeClassByActor[index]];
                if (sortedRouteActors.empty()) {
                    for (const std::size_t routeActor : routeActors) {
                        nearbyOccupied.push_back(obstacles.size() + routeActor);
                    }
                } else {
                    const double maximumFollowingGapMeters =
                        standstillFollowingGapMeters + actor.speedMetersPerSecond * headwaySeconds +
                        actor.speedMetersPerSecond * actor.speedMetersPerSecond / (2.0 * braking) +
                        actor.cruiseSpeedMetersPerSecond * (followingResponseSeconds + 1.0) + 1.0 +
                        actorFootprintSearchDiameter(actor);
                    const double substepMovementMarginMeters = 2.0 * maximumActorTravelMeters;
                    const double minimumDistance =
                        actor.distanceMeters - substepMovementMarginMeters;
                    const double maximumDistance = actor.distanceMeters +
                                                   maximumFollowingGapMeters +
                                                   substepMovementMarginMeters;
                    const auto first = std::lower_bound(
                        sortedRouteActors.begin(), sortedRouteActors.end(), minimumDistance,
                        [&](std::size_t routeActor, double distance) {
                            return actors[routeActor]->distanceMeters < distance;
                        });
                    const auto last =
                        std::upper_bound(first, sortedRouteActors.end(), maximumDistance,
                                         [&](double distance, std::size_t routeActor) {
                                             return distance < actors[routeActor]->distanceMeters;
                                         });
                    for (auto routeActor = first; routeActor != last; ++routeActor) {
                        nearbyOccupied.push_back(obstacles.size() + *routeActor);
                    }
                }
                std::sort(nearbyOccupied.begin(), nearbyOccupied.end());
                nearbyOccupied.erase(std::unique(nearbyOccupied.begin(), nearbyOccupied.end()),
                                     nearbyOccupied.end());
            }
            candidateTrace.finish();
            openbus::rendering::TraceScope evaluationTrace(
                "traffic",
                "MapTrafficRuntime::advanceMapTrafficDriving.actorFollowingCandidateEvaluation");
            for (const std::size_t occupiedIndex : nearbyOccupied) {
                if (occupiedIndex < obstacles.size()) {
                    continue;
                }
                const std::size_t otherIndex = occupiedIndex - obstacles.size();
                if (otherIndex == index) {
                    continue;
                }
                const auto& otherActor = *actors[otherIndex];
                const MapTrafficObstacle& otherFootprint = occupied[obstacles.size() + otherIndex];
                const ActorLongitudinalExtents otherExtents =
                    actorLongitudinalExtents(otherActor, otherActor.distanceMeters);
                const double searchRadii = (actorFootprintSearchDiameter(actor) +
                                            actorFootprintSearchDiameter(otherActor)) *
                                           0.5;
                double alongRouteMeters = 0.0;
                if (routeClassByActor[index] == routeClassByActor[otherIndex]) {
                    if (!isBehindOnRoute(otherActor, actor)) {
                        continue;
                    }
                    alongRouteMeters = otherActor.distanceMeters - actor.distanceMeters;
                    if (alongRouteMeters < 0.0) {
                        const double cycleStart = actor.route.loopStartDistance.value_or(0.0);
                        alongRouteMeters += actor.route.totalLength - cycleStart;
                    }
                } else {
                    // A leader must sit on this actor's own path, not merely straight
                    // ahead: project it onto the route so curves, adjacent lanes, side
                    // roads, and over/underpasses are not mistaken for the vehicle in
                    // front.
                    const double deltaX =
                        otherFootprint.pose.position[0] - actorFootprintNow.pose.position[0];
                    const double deltaY =
                        otherFootprint.pose.position[1] - actorFootprintNow.pose.position[1];
                    alongRouteMeters = deltaX * actorHeadingSin + deltaY * actorHeadingCos;
                    if (alongRouteMeters <= 0.0 ||
                        std::hypot(deltaX, deltaY) - searchRadii > followingRangeMeters ||
                        std::cos(actorHeading - otherFootprint.pose.headingRadians) < 0.0) {
                        continue;
                    }
                    std::optional<MapTrafficPose> pathPose;
                    double pathHeadingSin = 0.0;
                    double pathHeadingCos = 0.0;
                    for (int refinement = 0; refinement < 3 && alongRouteMeters > 0.0;
                         ++refinement) {
                        const double pathDistance = actor.distanceMeters + alongRouteMeters;
                        if (openRoute && pathDistance > actor.route.totalLength) {
                            pathPose.reset();
                            break;
                        }
                        pathPose = sampleMapTrafficActorPose(actor, pathDistance);
                        if (!pathPose) {
                            break;
                        }
                        pathHeadingSin = std::sin(pathPose->headingRadians);
                        pathHeadingCos = std::cos(pathPose->headingRadians);
                        alongRouteMeters +=
                            (otherFootprint.pose.position[0] - pathPose->position[0]) *
                                pathHeadingSin +
                            (otherFootprint.pose.position[1] - pathPose->position[1]) *
                                pathHeadingCos;
                    }
                    if (!pathPose || alongRouteMeters <= 0.0 ||
                        std::cos(pathPose->headingRadians - otherFootprint.pose.headingRadians) <
                            0.7 ||
                        std::abs(otherFootprint.pose.position[2] - pathPose->position[2]) > 3.0) {
                        continue;
                    }
                    const double pathLateralOffset = std::abs(
                        (otherFootprint.pose.position[0] - pathPose->position[0]) * pathHeadingCos -
                        (otherFootprint.pose.position[1] - pathPose->position[1]) * pathHeadingSin);
                    // Bodies must overlap laterally by a margin to share this lane.
                    if (pathLateralOffset >
                        (actorMaximumWidthMeters(actor) + actorMaximumWidthMeters(otherActor)) *
                                0.5 -
                            0.3) {
                        continue;
                    }
                }
                const double longitudinalGap =
                    alongRouteMeters - actorExtents.frontMeters - otherExtents.rearMeters;
                if (longitudinalGap >= 0.0) {
                    laneLeaders.push_back(&otherActor);
                }
                if (longitudinalGap < 0.0 || longitudinalGap >= nearestFollowingGapMeters) {
                    continue;
                }
                nearestFollowingGapMeters = longitudinalGap;
                nearestFollowingSpeedMetersPerSecond = otherActor.speedMetersPerSecond;
                nearestFollowingActor = &otherActor;
            }
            evaluationTrace.finish();
            followingTrace.finish();
            openbus::rendering::TraceScope obstacleTrace(
                "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.actorObstacleProjection");
            for (std::size_t obstacleIndex = 0; obstacleIndex < obstacles.size(); ++obstacleIndex) {
                const MapTrafficObstacle& obstacle = obstacles[obstacleIndex];
                const double obstacleHalfLength =
                    (obstacle.lengthMeters *
                         std::abs(std::cos(actorHeading - obstacle.pose.headingRadians)) +
                     obstacle.widthMeters *
                         std::abs(std::sin(actorHeading - obstacle.pose.headingRadians))) *
                    0.5;
                const double searchRadius =
                    (actorFootprintSearchDiameter(actor) +
                     std::hypot(obstacle.lengthMeters, obstacle.widthMeters)) *
                    0.5;
                const double deltaX =
                    obstacle.pose.position[0] - actorFootprintNow.pose.position[0];
                const double deltaY =
                    obstacle.pose.position[1] - actorFootprintNow.pose.position[1];
                double alongRouteMeters = deltaX * actorHeadingSin + deltaY * actorHeadingCos;
                if (alongRouteMeters <= 0.0 ||
                    std::hypot(deltaX, deltaY) - searchRadius > followingRangeMeters ||
                    std::cos(actorHeading - obstacle.pose.headingRadians) < 0.0) {
                    continue;
                }
                std::optional<MapTrafficPose> pathPose;
                for (int refinement = 0; refinement < 3 && alongRouteMeters > 0.0; ++refinement) {
                    const double pathDistance = actor.distanceMeters + alongRouteMeters;
                    if (openRoute && pathDistance > actor.route.totalLength) {
                        pathPose.reset();
                        break;
                    }
                    pathPose = sampleMapTrafficActorPose(actor, pathDistance);
                    if (!pathPose) {
                        break;
                    }
                    alongRouteMeters += (obstacle.pose.position[0] - pathPose->position[0]) *
                                            std::sin(pathPose->headingRadians) +
                                        (obstacle.pose.position[1] - pathPose->position[1]) *
                                            std::cos(pathPose->headingRadians);
                }
                if (!pathPose || alongRouteMeters <= 0.0 ||
                    std::cos(pathPose->headingRadians - obstacle.pose.headingRadians) < 0.7 ||
                    std::abs(obstacle.pose.position[2] - pathPose->position[2]) > 3.0) {
                    continue;
                }
                const double pathLateralOffset =
                    std::abs((obstacle.pose.position[0] - pathPose->position[0]) *
                                 std::cos(pathPose->headingRadians) -
                             (obstacle.pose.position[1] - pathPose->position[1]) *
                                 std::sin(pathPose->headingRadians));
                if (pathLateralOffset >
                    (actorMaximumWidthMeters(actor) + obstacle.widthMeters) * 0.5 - 0.3) {
                    continue;
                }
                const double longitudinalGap =
                    alongRouteMeters - actorExtents.frontMeters - obstacleHalfLength;
                if (longitudinalGap < 0.0) {
                    continue;
                }
                const double safeQueueDistance =
                    actor.distanceMeters + longitudinalGap - parkedVehicleFollowingGapMeters;
                if (!committedToJunction && upcomingJunctionRange.has_value() &&
                    safeQueueDistance + 1.0e-6 < upcomingJunctionRange->second) {
                    continue;
                }
                followingObstacleLookahead[obstacleIndex] = true;
                const double availableStoppingDistance =
                    std::max(0.0, longitudinalGap - parkedVehicleFollowingGapMeters);
                limitTarget(std::sqrt(2.0 * braking * availableStoppingDistance),
                            MapTrafficBlockReason::Obstacle, nullptr, obstacleIndex);
            }
            obstacleTrace.finish();
            if (std::isfinite(nearestFollowingGapMeters)) {
                const double closingDistance =
                    std::max(0.0, (actor.speedMetersPerSecond * actor.speedMetersPerSecond -
                                   nearestFollowingSpeedMetersPerSecond *
                                       nearestFollowingSpeedMetersPerSecond) /
                                      (2.0 * braking));
                const double desiredFollowingGap =
                    standstillFollowingGapMeters +
                    actor.speedMetersPerSecond *
                        followingHeadwaySeconds(actor.speedMetersPerSecond) +
                    closingDistance;
                const double excessGap = nearestFollowingGapMeters - desiredFollowingGap;
                // Behind a stopped or crawling leader, close the last of the gap at a gentle
                // walking pace and settle within a small band, instead of creeping forever.
                constexpr double settleBandMeters = 0.2;
                const bool leaderNearlyStopped = nearestFollowingSpeedMetersPerSecond < 0.5;
                const double responseSeconds =
                    followingResponseSeconds +
                    std::clamp((actor.speedMetersPerSecond - 6.0) / 6.0, 0.0, 1.0);
                double closingSpeed = excessGap / responseSeconds;
                if (leaderNearlyStopped && excessGap > 0.0) {
                    closingSpeed =
                        excessGap > settleBandMeters
                            ? std::max(closingSpeed,
                                       std::min(0.5, std::sqrt(2.0 * 1.5 *
                                                               (excessGap - settleBandMeters))))
                            : 0.0;
                }
                const double followingSpeed =
                    std::max(0.0, nearestFollowingSpeedMetersPerSecond + closingSpeed);
                limitTarget(followingSpeed, MapTrafficBlockReason::Leader, nearestFollowingActor);
            }
            double signalStopDistance = std::numeric_limits<double>::infinity();
            const std::optional<TrafficSignalApproach> signalApproach =
                nextTrafficSignalApproach(actor);
            if (updateTrafficSignalStopDecision(actor, signalApproach, currentSignalClockSeconds)) {
                signalStopDistance = signalApproach->distanceToStopMeters;
            }
            if (std::isfinite(signalStopDistance)) {
                limitTarget(std::sqrt(2.0 * signalApproachDeceleration * signalStopDistance),
                            MapTrafficBlockReason::Signal);
            }
            double junctionAdmissionStopDistance = std::numeric_limits<double>::infinity();
            const double lookahead = std::max(
                15.0, actor.speedMetersPerSecond * actor.speedMetersPerSecond / (2.0 * braking) +
                          actor.speedMetersPerSecond * headwaySeconds + actor.lengthMeters * 0.5 +
                          actorRearExtentMeters(actor));
            const double junctionEntryStopDistance =
                upcomingJunctionRange.has_value()
                    ? upcomingJunctionRange->first - actor.lengthMeters * 0.5 - 0.5
                    : std::numeric_limits<double>::infinity();
            bool yieldingTurnAcrossStraightTraffic =
                priorityTraffic != nullptr && !yieldsTo[index].empty() &&
                movementTurnClass[index] > movementTurnClass[yieldsTo[index].front()] &&
                std::isfinite(junctionArrivals[yieldsTo[index].front()]);
            if (!yieldingTurnAcrossStraightTraffic && deferrableSamplingQueries &&
                movementTurnClass[index] > 0 && upcomingJunctionRange.has_value()) {
                const JunctionClaim* approach = nullptr;
                for (const JunctionClaim& claim : junctionClaims) {
                    if (movementTurnClass[claim.actorIndex] >= movementTurnClass[index] ||
                        !mapTrafficActorOnJunctionPath(*claim.actor, claim.actor->distanceMeters)) {
                        continue;
                    }
                    if (approach == nullptr) {
                        approach = &previewClaim(index);
                    }
                    if (claimsConflict(*approach, claim).has_value()) {
                        yieldingTurnAcrossStraightTraffic = true;
                        break;
                    }
                }
            }
            const double actorJunctionYieldBufferMeters =
                deferrableSamplingQueries
                    ? (yieldingTurnAcrossStraightTraffic ? 4.0 : junctionYieldBufferMeters)
                    : 0.0;
            const double junctionYieldStopDistance =
                junctionEntryStopDistance - actorJunctionYieldBufferMeters;
            const double junctionEntryStopGap =
                std::max(0.0, junctionEntryStopDistance - actor.distanceMeters);
            const auto junctionApproachSpeed = [&](double gap) {
                constexpr double settleBandMeters = 0.25;
                constexpr double settleSpeedMetersPerSecond = 2.0 / 3.6;
                if (gap <= settleBandMeters &&
                    actor.speedMetersPerSecond <= settleSpeedMetersPerSecond) {
                    return 0.0;
                }
                return std::min(gap / headwaySeconds, std::sqrt(2.0 * braking * gap));
            };
            const bool compactJunction =
                upcomingJunctionRange.has_value() &&
                upcomingJunctionRange->second - upcomingJunctionRange->first <=
                    (actor.lengthMeters * 0.5 + actorRearExtentMeters(actor)) * 2.0 + 15.0;
            if (priorityTraffic != nullptr) {
                const double stopDistance = compactJunction ? std::min(junctionYieldStopDistance,
                                                                       priorityStopDistances[index])
                                                            : priorityStopDistances[index];
                junctionAdmissionStopDistance =
                    std::min(junctionAdmissionStopDistance, stopDistance);
                const double gap = std::max(0.0, stopDistance - actor.distanceMeters);
                limitTarget(junctionApproachSpeed(gap), MapTrafficBlockReason::JunctionTraffic,
                            priorityTraffic);
            }
            const double movementLookahead =
                compactJunction && junctionEntryStopGap <= lookahead
                    ? std::max(lookahead, upcomingJunctionRange->second - actor.distanceMeters)
                    : lookahead;
            double clearedThroughDistance = -std::numeric_limits<double>::infinity();
            std::array<double, 4> cachedCurveSampleDistances;
            cachedCurveSampleDistances.fill(std::numeric_limits<double>::quiet_NaN());
            std::array<std::optional<MapTrafficPose>, 4> cachedCurveSamples;
            std::size_t nextCurveSampleCacheSlot = 0;
            const auto sampleCurvePose =
                [&](double sampleDistance) -> const std::optional<MapTrafficPose>& {
                for (std::size_t slot = 0; slot < cachedCurveSamples.size(); ++slot) {
                    if (cachedCurveSampleDistances[slot] == sampleDistance) {
                        return cachedCurveSamples[slot];
                    }
                }
                const std::size_t slot = nextCurveSampleCacheSlot;
                nextCurveSampleCacheSlot =
                    (nextCurveSampleCacheSlot + 1) % cachedCurveSamples.size();
                cachedCurveSampleDistances[slot] = sampleDistance;
                cachedCurveSamples[slot] = sampleMapTrafficRoute(actor.route, sampleDistance, 0.0);
                return cachedCurveSamples[slot];
            };
            const auto curveSpeedLimitAt = [&](double distance) {
                if (!deferrableSamplingQueries || !std::isfinite(distance)) {
                    return mapTrafficCurveSpeedLimit(
                        actor.route, distance, actor.cruiseSpeedMetersPerSecond,
                        actor.minimumTurnRadiusMeters, actor.lengthMeters);
                }
                const double fromDistance = std::max(0.0, distance - 1.0);
                const double toDistance = actor.route.closed || actor.route.loopStartDistance
                                              ? distance + 1.0
                                              : std::min(actor.route.totalLength, distance + 1.0);
                const auto from = sampleCurvePose(fromDistance);
                const auto to = sampleCurvePose(toDistance);
                if (!from || !to) {
                    throw std::invalid_argument(trafficInputError(
                        "Cannot sample traffic curve", "distanceMeters=", distance,
                        "fromDistance=", fromDistance, "toDistance=", toDistance,
                        "totalLength=", actor.route.totalLength, "fromSampled=", from.has_value(),
                        "toSampled=", to.has_value()));
                }
                return mapTrafficCurveSpeedLimitFromCurvature(
                    mapTrafficRouteCurvatureFromPoses(*from, *to), actor.cruiseSpeedMetersPerSecond,
                    actor.lengthMeters);
            };
            {
                openbus::rendering::TraceScope lookaheadTrace(
                    "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.actorRouteLookahead");
#if OPENBUS_ENABLE_PERF_TRACE
                static const bool detailEnabled = openbus::rendering::parseEnabledFlag(
                    openbus::getEnvironment("OPENBUS_TRACE_TRAFFIC_DETAIL"));
                const bool traceDetail = detailEnabled && openbus::rendering::IsRecording();
#endif
                const MapTrafficRouteSegment* speedLimitSegment = nullptr;
                double speedLimitSegmentEnd = -std::numeric_limits<double>::infinity();
                std::optional<double> segmentSpeedLimit;
                const MapTrafficVehicleFilter vehicle{actor.vehicleType,
                                                      actor.unscheduledGroupIndex, actor.scheduled,
                                                      actor.trafficRuleGroupIndex};
                std::size_t lookaheadSampleIndex = 0;
                for (double ahead = 0.0; ahead <= movementLookahead;
                     ahead += 1.0, ++lookaheadSampleIndex) {
                    if (ahead > signalStopDistance) {
                        break;
                    }
                    const double distance = actor.distanceMeters + ahead;
                    if (!actor.route.closed && !actor.route.loopStartDistance &&
                        distance > actor.route.totalLength) {
                        break;
                    }
                    const bool junctionAtDistance = onJunctionPath(actor, distance);
                    junctionInLookahead = junctionInLookahead || junctionAtDistance;
#if OPENBUS_ENABLE_PERF_TRACE
                    std::optional<openbus::rendering::TraceScope> speedTrace;
                    if (traceDetail) {
                        speedTrace.emplace(
                            "traffic",
                            "MapTrafficRuntime::advanceMapTrafficDriving.lookaheadSpeed");
                    }
#endif
                    // Curve limits never fall below this floor; skip route sampling when even
                    // the floor cannot lower the current target.
                    const double curveLimitFloor = std::min(actor.cruiseSpeedMetersPerSecond, 2.0);
                    const bool sampleCurveSpeed = !actor.reducedSpeedLookahead ||
                                                  !deferrableSamplingQueries ||
                                                  lookaheadSampleIndex % 2 == 0;
                    const double curveBrakingDistance =
                        std::max(0.0, ahead - 2.0 - (actor.reducedSpeedLookahead ? 1.0 : 0.0));
                    const double curveFloorSquared =
                        curveLimitFloor * curveLimitFloor + 2.0 * braking * curveBrakingDistance;
                    if (sampleCurveSpeed &&
                        (!deferrableSamplingQueries || curveFloorSquared < target * target)) {
                        const double curveLimit = curveSpeedLimitAt(distance);
                        limitTargetFromSquaredSpeed(curveLimit * curveLimit +
                                                    2.0 * braking * curveBrakingDistance);
                    }
                    if (!deferrableSamplingQueries || target > 0.0) {
                        const auto& segment = deferrableSamplingQueries && openRoute &&
                                                      speedLimitSegment != nullptr &&
                                                      distance <= speedLimitSegmentEnd
                                                  ? *speedLimitSegment
                                                  : routeSegmentAtDistance(actor.route, distance);
                        if (&segment != speedLimitSegment) {
                            speedLimitSegment = &segment;
                            const std::size_t segmentIndex =
                                static_cast<std::size_t>(&segment - actor.route.segments.data());
                            speedLimitSegmentEnd =
                                segmentIndex + 1 == actor.route.segments.size()
                                    ? std::numeric_limits<double>::infinity()
                                    : actor.route.cumulativeEndDistances[segmentIndex];
                            segmentSpeedLimit =
                                mapTrafficPathSpeedLimitForVehicle(segment.pathRules, vehicle);
                        }
                        if (segmentSpeedLimit.has_value()) {
                            const double limitMetersPerSecond = *segmentSpeedLimit / 3.6;
                            limitTargetFromSquaredSpeed(limitMetersPerSecond *
                                                            limitMetersPerSecond +
                                                        2.0 * braking * std::max(0.0, ahead - 2.0));
                        }
                    }
#if OPENBUS_ENABLE_PERF_TRACE
                    speedTrace.reset();
                    std::optional<openbus::rendering::TraceScope> clearanceTrace;
                    if (traceDetail) {
                        clearanceTrace.emplace(
                            "traffic",
                            "MapTrafficRuntime::advanceMapTrafficDriving.lookaheadClearance");
                    }
#endif
                    constexpr double clearance = 2.0;
                    if (!clearAt(distance, clearance, true,
                                 deferrableSamplingQueries ? std::optional<bool>(junctionAtDistance)
                                                           : std::nullopt)) {
                        const double approachBuffer =
                            committedToJunction && junctionAtDistance ? 0.0 : 1.0;
                        double availableGapMeters = std::max(0.0, ahead - approachBuffer);
                        if (upcomingJunctionRange.has_value() &&
                            distance >= upcomingJunctionRange->first - actor.lengthMeters * 0.5 -
                                            clearance &&
                            (compactJunction
                                 ? distance <= upcomingJunctionRange->second
                                 : distance <= upcomingJunctionRange->first +
                                                   actor.lengthMeters * 0.5 +
                                                   actorRearExtentMeters(actor) + 4.0)) {
                            availableGapMeters = std::min(availableGapMeters, junctionEntryStopGap);
                        }
                        // A time headway makes the required following distance grow with
                        // speed.
                        limitTarget(std::min(availableGapMeters / headwaySeconds,
                                             std::sqrt(2.0 * braking * availableGapMeters)),
                                    clearBlockReason, clearBlockingActor, clearBlockingObstacle);
                        break;
                    }
                    clearedThroughDistance = distance;
                }
            }
            {
                openbus::rendering::TraceScope admissionTrace(
                    "traffic",
                    "MapTrafficRuntime::advanceMapTrafficDriving.actorJunctionAdmission");
                bool junctionClaimHeld = actor.junctionClaimEndMeters.has_value() &&
                                         actor.distanceMeters < *actor.junctionClaimEndMeters;
                if (!committedToJunction && junctionClaimHeld &&
                    (std::isfinite(signalStopDistance) || priorityTraffic != nullptr)) {
                    // Signals and local priority constraints supersede unused admission.
                    actor.junctionClaimEndMeters.reset();
                    junctionClaimHeld = false;
                }
                if (!committedToJunction && !junctionClaimHeld &&
                    upcomingJunctionRange.has_value() && junctionEntryStopGap <= lookahead &&
                    (!std::isfinite(signalStopDistance) ||
                     actor.distanceMeters + signalStopDistance >=
                         upcomingJunctionRange->first - actor.lengthMeters * 0.5)) {
                    // Enter only if no actor inside or admitted to a junction will cross
                    // this path, so two vehicles never meet head-on or side-on inside the
                    // junction box.
                    JunctionClaim wanted = makeJunctionClaim(
                        actor,
                        std::max(actor.distanceMeters,
                                 upcomingJunctionRange->first - actor.lengthMeters * 0.5),
                        std::min(upcomingJunctionRange->second,
                                 actor.distanceMeters + std::max(15.0, previewDistance(actor))),
                        currentSignalClockSeconds,
                        previewClaims[index] ? &*previewClaims[index] : nullptr,
                        deferrableSamplingQueries ? &occupied[own] : nullptr);
                    wanted.actorIndex = index;
                    const MapTrafficActor* conflictingActor = nullptr;
                    double conflictStopDistance = std::numeric_limits<double>::infinity();
                    for (const JunctionClaim& claim : junctionClaims) {
                        // A lower-priority claimant that can still stop gives way to this
                        // vehicle.
                        const std::size_t claimActorIndex = actorIndexByPointer.at(claim.actor);
                        if (claim.actor == &actor ||
                            routeClassByActor[index] == routeClassByActor[claim.actorIndex] ||
                            queuedBehindInLane(actor, occupied[own], *claim.actor,
                                               occupied[obstacles.size() + claimActorIndex]) ||
                            queuedBehindInLane(*claim.actor,
                                               occupied[obstacles.size() + claimActorIndex], actor,
                                               occupied[own])) {
                            continue;
                        }
                        // Opposing vehicles cannot share a non-passable corridor,
                        // regardless of its length. Hold only until the leader's tail
                        // clears the shared portion.
                        if (opposingJunctionMovements(actor, *claim.actor)) {
                            conflictingActor = claim.actor;
                            conflictStopDistance = junctionEntryStopDistance;
                            break;
                        }
                        if (yieldsForPriority(claim.actorIndex, index)) {
                            continue;
                        }
                        const auto& claimSegment =
                            routeSegmentAtDistance(claim.actor->route, claim.actor->distanceMeters);
                        const auto nextSignal = nextTrafficSignalApproach(*claim.actor);
                        const double predictionSpeed =
                            std::max(claim.actor->speedMetersPerSecond,
                                     claim.actor->cruiseSpeedMetersPerSecond);
                        const double claimStopLimit =
                            claim.distances.back() + actorRearExtentMeters(*claim.actor) +
                            actorFootprintSearchDiameter(actor) +
                            predictionSpeed * predictionSpeed /
                                (2.0 * std::min(braking, signalApproachDeceleration));
                        const bool movingRoundaboutTraffic =
                            claimSegment.pathRules.roundabout &&
                            claim.actor->speedMetersPerSecond > 0.3 &&
                            claim.actor->blockReason == MapTrafficBlockReason::None &&
                            (!nextSignal ||
                             claim.actor->distanceMeters + nextSignal->distanceToStopMeters >
                                 claimStopLimit) &&
                            (!claim.actor->scheduledStopDistanceMeters ||
                             *claim.actor->scheduledStopDistanceMeters > claimStopLimit);
                        // A moving circulating claim may have passed before entry; a held
                        // claim remains a spatial obstacle rather than a predicted arrival.
                        const auto conflict =
                            movingRoundaboutTraffic
                                ? firstConflictOnArrival(wanted, actor, claim, *claim.actor)
                                : claimsConflict(wanted, claim);
                        if (conflict.has_value() &&
                            *conflict - priorityYieldClearanceMeters < conflictStopDistance) {
                            conflictingActor = claim.actor;
                            conflictStopDistance = *conflict - priorityYieldClearanceMeters;
                        }
                    }
                    if (conflictingActor == nullptr) {
                        conflictingActor = priorityTraffic;
                        conflictStopDistance = priorityStopDistances[index];
                    }
                    if (conflictingActor != nullptr) {
                        blockedByJunctionTraffic = true;
                        junctionAdmissionStopDistance =
                            std::min(junctionAdmissionStopDistance,
                                     compactJunction
                                         ? std::min(junctionYieldStopDistance, conflictStopDistance)
                                         : conflictStopDistance);
                        const double conflictGap =
                            std::max(0.0, (compactJunction ? std::min(junctionYieldStopDistance,
                                                                      conflictStopDistance)
                                                           : conflictStopDistance) -
                                              actor.distanceMeters);
                        limitTarget(junctionApproachSpeed(conflictGap),
                                    MapTrafficBlockReason::JunctionTraffic, conflictingActor);
                    } else {
                        const double admissionWindow = actor.speedMetersPerSecond *
                                                           actor.speedMetersPerSecond /
                                                           (2.0 * braking) +
                                                       actor.speedMetersPerSecond * 0.5 + 2.0;
                        const double junctionPathEnd =
                            compactJunction ? (actor.route.closed || actor.route.loopStartDistance
                                                   ? upcomingJunctionRange->second
                                                   : std::min(upcomingJunctionRange->second,
                                                              actor.route.totalLength))
                                            : std::min(wanted.distances.back(),
                                                       actor.distanceMeters + movementLookahead);
                        // Claims follow queue order: a leader still short of the entry
                        // claims first.
                        const bool leaderStillQueuedAhead =
                            nearestFollowingActor != nullptr &&
                            nearestFollowingGapMeters < junctionEntryStopGap &&
                            !activeJunctionClaimRange(*nearestFollowingActor).has_value();
                        if (junctionEntryStopGap <= admissionWindow &&
                            clearedThroughDistance >= junctionPathEnd - 1.0 &&
                            !leaderStillQueuedAhead) {
                            actor.junctionClaimEndMeters = wanted.distances.back();
                            junctionClaims.push_back(std::move(wanted));
                        }
                    }
                }
            }
            const double scheduledStopGap =
                actor.scheduledStopDistanceMeters.has_value()
                    ? std::max(0.0, *actor.scheduledStopDistanceMeters - actor.distanceMeters)
                    : std::numeric_limits<double>::infinity();
            if (std::isfinite(scheduledStopGap)) {
                target = std::min(target, std::sqrt(2.0 * braking * scheduledStopGap));
            }
            actor.targetSpeedMetersPerSecond = target;
            const double oldSpeed = actor.speedMetersPerSecond;
            const double newSpeed = target < oldSpeed
                                        ? std::max(target, oldSpeed - braking * step)
                                        : std::min(target, oldSpeed + acceleration * step);
            const double requestedTravel = (oldSpeed + newSpeed) * 0.5 * step;
            const double junctionStopGap =
                !committedToJunction && std::isfinite(junctionAdmissionStopDistance)
                    ? std::max(0.0, junctionAdmissionStopDistance - actor.distanceMeters)
                    : std::numeric_limits<double>::infinity();
            const double travel =
                std::min({requestedTravel, signalStopDistance, junctionStopGap, scheduledStopGap});
            double admitted = 0.0;
            bool blockedDuringMovement = false;
            // Sweep rather than testing just the final pose, including at low frame rates.
            {
                openbus::rendering::TraceScope sweepTrace(
                    "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.actorSweptMovement");
                for (double offset = std::min(0.2, travel); offset <= travel && travel > 0.0;
                     offset = std::min(offset + 0.2, travel)) {
                    if (!clearAt(actor.distanceMeters + offset, 0.5, false)) {
                        blockedDuringMovement = true;
                        break;
                    }
                    admitted = offset;
                    if (offset == travel) {
                        break;
                    }
                }
            }
            actor.speedMetersPerSecond =
                admitted + 1.0e-9 < travel || travel + 1.0e-9 < requestedTravel ? 0.0 : newSpeed;
            actor.blockReason = blockedDuringMovement
                                    ? clearBlockReason == MapTrafficBlockReason::Obstacle
                                          ? MapTrafficBlockReason::Obstacle
                                          : MapTrafficBlockReason::Collision
                                    : targetReason;
            actor.blockingActor = blockedDuringMovement ? clearBlockingActor : targetBlockingActor;
            actor.blockingObstacleIndex =
                blockedDuringMovement ? clearBlockingObstacle : targetBlockingObstacle;
            const bool inJunctionAfterMovement =
                onJunctionPath(actor, actor.distanceMeters + admitted);
            const bool junctionConstraintSlowedVehicle =
                (actor.blockReason == MapTrafficBlockReason::CrossingReservation ||
                 actor.blockReason == MapTrafficBlockReason::JunctionTraffic) &&
                newSpeed + 1.0e-9 < oldSpeed;
            const bool junctionConstraintStoppedVehicle =
                blockedDuringMovement &&
                (inJunctionAfterMovement ||
                 clearBlockReason == MapTrafficBlockReason::CrossingReservation ||
                 clearBlockReason == MapTrafficBlockReason::JunctionTraffic);
            if (junctionConstraintSlowedVehicle || junctionConstraintStoppedVehicle) {
                actor.junctionWaitSeconds += step;
            } else if (admitted > 1.0e-9 && !inJunctionAfterMovement && !junctionInLookahead) {
                actor.junctionWaitSeconds = 0.0;
            }
            const double distanceBeforeMovement = actor.distanceMeters;
            actor.distanceMeters += admitted;
            if (actor.route.closed) {
                actor.distanceMeters = std::fmod(actor.distanceMeters, actor.route.totalLength);
            } else if (actor.route.loopStartDistance &&
                       actor.distanceMeters >= actor.route.totalLength) {
                const double start = *actor.route.loopStartDistance;
                actor.distanceMeters = start + std::fmod(actor.distanceMeters - start,
                                                         actor.route.totalLength - start);
            } else {
                actor.distanceMeters = std::min(actor.distanceMeters, actor.route.totalLength);
            }
            if (actor.distanceMeters != distanceBeforeMovement) {
                updateOccupiedFootprint(own, actorFootprint(actor, actor.distanceMeters));
                currentJunctionOccupancy[index].reset();
            }
            if (actor.distanceMeters < distanceBeforeMovement) {
                actor.junctionClaimEndMeters.reset();
            }
            if (signalApproach.has_value() &&
                actor.committedSignalSegmentIndex == signalApproach->segmentIndex &&
                admitted + 1.0e-9 >= signalApproach->distanceToEntryMeters) {
                actor.committedSignalSegmentIndex.reset();
            }
            if (const auto claimRange = activeJunctionClaimRange(actor)) {
                // Hold the claim until the tail has cleared the junction group.
                actor.junctionClaimEndMeters = claimRange->second;
            } else {
                actor.junctionClaimEndMeters.reset();
            }
            if (actor.speedMetersPerSecond > 0.1) {
                openbus::rendering::TraceScope reservationTrace(
                    "traffic", "MapTrafficRuntime::advanceMapTrafficDriving.actorReservations");
                for (double ahead = 1.0; ahead < actor.speedMetersPerSecond * 3.0 &&
                                         ahead <= signalStopDistance - admitted;
                     ahead += 1.0) {
                    const double reservationDistance = actor.distanceMeters + ahead;
                    reservations.push_back(
                        {actorFootprint(actor, reservationDistance), &actor, index,
                         reservationDistance,
                         deferrableSamplingQueries
                             ? std::nullopt
                             : std::optional<double>(
                                   step + actorArrivalSeconds(actor, reservationDistance))});
                    const auto& footprint = reservations.back().footprint;
                    largestReservationRadiusMeters =
                        std::max(largestReservationRadiusMeters, physicalFootprintDiameter * 0.5);
                    if (const auto cell = occupancyCellForPosition(footprint.pose.position[0],
                                                                   footprint.pose.position[1])) {
                        reservationCells[*cell].push_back(reservations.size() - 1);
                    } else {
                        reservationIndexValid = false;
                    }
                }
            }
        }
        movementTrace.finish();
    }
}

} // namespace openbus::map
