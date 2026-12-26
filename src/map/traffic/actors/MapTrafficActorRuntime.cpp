#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace openbus::map {
using detail::trafficInputError;

using detail::routeSegmentAtDistance;
using detail::sampleMapTrafficRouteRaw;
using detail::segmentsAreContinuousOnSameSpline;
using detail::splineDistanceAtRouteStart;
using detail::trafficBrakingDeceleration;

void resetMapTrafficActorForEntry(MapTrafficActor& actor) noexcept {
    actor.distanceMeters = 0.0;
    actor.speedMetersPerSecond = 0.0;
    actor.targetSpeedMetersPerSecond = 0.0;
    actor.junctionWaitSeconds = 0.0;
    actor.scheduledStopDistanceMeters.reset();
    actor.blockReason = MapTrafficBlockReason::None;
    actor.blockingActor = nullptr;
    actor.blockingObstacleIndex.reset();
    actor.junctionClaimEndMeters.reset();
    actor.committedSignalSegmentIndex.reset();
}

const char* mapTrafficBlockReasonName(MapTrafficBlockReason reason) noexcept {
    switch (reason) {
    case MapTrafficBlockReason::None:
        return "none";
    case MapTrafficBlockReason::Leader:
        return "following leader";
    case MapTrafficBlockReason::Vehicle:
        return "AI vehicle ahead";
    case MapTrafficBlockReason::Obstacle:
        return "external obstacle";
    case MapTrafficBlockReason::CrossingReservation:
        return "crossing reservation";
    case MapTrafficBlockReason::JunctionTraffic:
        return "junction traffic";
    case MapTrafficBlockReason::Signal:
        return "traffic signal";
    case MapTrafficBlockReason::Collision:
        return "collision sweep";
    }
    return "unknown";
}

namespace {

bool placeMapTrafficActorNear(MapTrafficActor& actor, double startDistanceMeters, double centerX,
                              double centerY, double maximumDistanceMeters,
                              double endpointMarginMeters, bool loopOpenRoute) {
    if (!std::isfinite(startDistanceMeters) || startDistanceMeters < 0.0 ||
        !std::isfinite(centerX) || !std::isfinite(centerY) ||
        !std::isfinite(maximumDistanceMeters) || maximumDistanceMeters < 0.0 ||
        !std::isfinite(endpointMarginMeters) || endpointMarginMeters < 0.0 ||
        !std::isfinite(actor.route.totalLength) || actor.route.totalLength <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Map traffic spawn position or route is invalid",
            "startDistanceMeters=", startDistanceMeters, "centerX=", centerX, "centerY=", centerY,
            "maximumDistanceMeters=", maximumDistanceMeters,
            "endpointMarginMeters=", endpointMarginMeters,
            "routeTotalLength=", actor.route.totalLength, "segments=", actor.route.segments.size(),
            "cumulativeEndDistances=", actor.route.cumulativeEndDistances.size()));
    }

    const double usableLength = std::max(0.0, actor.route.totalLength - endpointMarginMeters);
    if (loopOpenRoute && !actor.route.closed && usableLength <= 0.0) {
        return false;
    }
    const double distance =
        actor.route.closed ? std::fmod(startDistanceMeters, actor.route.totalLength)
        : loopOpenRoute && usableLength > 0.0 ? std::fmod(startDistanceMeters, usableLength)
                                              : std::min(startDistanceMeters, usableLength);
    const std::optional<MapTrafficPose> pose =
        sampleMapTrafficRoute(actor.route, distance, actor.lateralOffsetMeters);
    if (!pose.has_value()) {
        throw std::runtime_error(trafficInputError(
            "Could not sample the map traffic spawn route pose", "distanceMeters=", distance,
            "lateralOffsetMeters=", actor.lateralOffsetMeters,
            "routeTotalLength=", actor.route.totalLength));
    }
    const double dx = pose->position[0] - centerX;
    const double dy = pose->position[1] - centerY;
    if (std::hypot(dx, dy) > maximumDistanceMeters) {
        return false;
    }
    actor.distanceMeters = distance;
    return true;
}

} // namespace

bool placeMapTrafficActorNear(MapTrafficActor& actor, double startDistanceMeters, double centerX,
                              double centerY, double maximumDistanceMeters,
                              double endpointMarginMeters) {
    return placeMapTrafficActorNear(actor, startDistanceMeters, centerX, centerY,
                                    maximumDistanceMeters, endpointMarginMeters, false);
}

bool placeMapTrafficActorNearLooping(MapTrafficActor& actor, double startDistanceMeters,
                                     double centerX, double centerY, double maximumDistanceMeters,
                                     double endpointMarginMeters) {
    return placeMapTrafficActorNear(actor, startDistanceMeters, centerX, centerY,
                                    maximumDistanceMeters, endpointMarginMeters, true);
}

bool advanceMapTrafficActor(MapTrafficActor& actor, double elapsedSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::isfinite(actor.speedMetersPerSecond) || actor.speedMetersPerSecond < 0.0 ||
        !std::isfinite(actor.distanceMeters) || !std::isfinite(actor.route.totalLength) ||
        actor.route.totalLength <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Map traffic actor has invalid time, speed, or route state",
            "elapsedSeconds=", elapsedSeconds, "speedMetersPerSecond=", actor.speedMetersPerSecond,
            "distanceMeters=", actor.distanceMeters, "totalLength=", actor.route.totalLength));
    }

    const double nextDistance = actor.distanceMeters + actor.speedMetersPerSecond * elapsedSeconds;
    if (!std::isfinite(nextDistance)) {
        throw std::invalid_argument(trafficInputError(
            "Map traffic actor distance overflowed", "distanceMeters=", actor.distanceMeters,
            "speedMetersPerSecond=", actor.speedMetersPerSecond, "elapsedSeconds=", elapsedSeconds,
            "nextDistance=", nextDistance));
    }
    if (actor.route.closed) {
        actor.distanceMeters = std::fmod(nextDistance, actor.route.totalLength);
        return true;
    }
    if (actor.route.loopStartDistance && nextDistance >= actor.route.totalLength) {
        const double loopStart = *actor.route.loopStartDistance;
        const double loopLength = actor.route.totalLength - loopStart;
        if (!std::isfinite(loopStart) || loopStart < 0.0 || loopLength <= 0.0) {
            throw std::invalid_argument(trafficInputError(
                "Map traffic route has an invalid loop start", "loopStart=", loopStart,
                "totalLength=", actor.route.totalLength, "loopLength=", loopLength));
        }
        actor.distanceMeters = loopStart + std::fmod(nextDistance - loopStart, loopLength);
        return true;
    }
    if (nextDistance >= actor.route.totalLength) {
        actor.distanceMeters = actor.route.totalLength;
        return false;
    }
    actor.distanceMeters = nextDistance;
    return true;
}

bool advanceMapTrafficActorLooping(MapTrafficActor& actor, double elapsedSeconds) {
    const double previousDistance = actor.distanceMeters;
    if (advanceMapTrafficActor(actor, elapsedSeconds)) {
        return true;
    }
    const double overflowDistance =
        previousDistance + actor.speedMetersPerSecond * elapsedSeconds - actor.route.totalLength;
    actor.distanceMeters = std::fmod(std::max(0.0, overflowDistance), actor.route.totalLength);
    return true;
}

std::size_t advanceMapTrafficActors(std::vector<MapTrafficActor>& actors, double elapsedSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Map traffic update time must be finite and non-negative",
                              "elapsedSeconds=", elapsedSeconds));
    }
    std::vector<MapTrafficActor> remaining;
    remaining.reserve(actors.size());
    std::size_t removedActors = 0;
    for (const MapTrafficActor& actor : actors) {
        MapTrafficActor advancedActor = actor;
        if (advanceMapTrafficActor(advancedActor, elapsedSeconds)) {
            remaining.push_back(std::move(advancedActor));
        } else {
            ++removedActors;
        }
    }
    actors.swap(remaining);
    return removedActors;
}

double mapTrafficRouteTravelHeadingRadians(const MapTrafficRoute& route, double distanceMeters,
                                           double lateralOffsetMeters) {
    if (!std::isfinite(distanceMeters) || !std::isfinite(lateralOffsetMeters) ||
        route.segments.empty() || !std::isfinite(route.totalLength) || route.totalLength <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Map traffic travel heading inputs are invalid", "distanceMeters=", distanceMeters,
            "lateralOffsetMeters=", lateralOffsetMeters, "segments=", route.segments.size(),
            "totalLength=", route.totalLength));
    }
    const auto current = sampleMapTrafficRoute(route, distanceMeters, lateralOffsetMeters);
    if (!current.has_value()) {
        throw std::invalid_argument(trafficInputError(
            "Cannot sample map traffic travel heading", "distanceMeters=", distanceMeters,
            "lateralOffsetMeters=", lateralOffsetMeters, "totalLength=", route.totalLength));
    }
    constexpr double sampleOffsetMeters = 0.5;
    double fromDistance = distanceMeters - sampleOffsetMeters;
    double toDistance = distanceMeters + sampleOffsetMeters;
    if (!route.closed && !route.loopStartDistance.has_value()) {
        fromDistance = std::max(0.0, fromDistance);
        toDistance = std::min(route.totalLength, toDistance);
    }
    const auto from = sampleMapTrafficRoute(route, fromDistance, lateralOffsetMeters);
    const auto to = sampleMapTrafficRoute(route, toDistance, lateralOffsetMeters);
    if (!from.has_value() || !to.has_value()) {
        return current->headingRadians;
    }
    const double dx = to->position[0] - from->position[0];
    const double dy = to->position[1] - from->position[1];
    if (std::hypot(dx, dy) <= 1.0e-6) {
        return current->headingRadians;
    }
    return std::atan2(dx, dy);
}

std::optional<MapTrafficPose> sampleMapTrafficActorPose(const MapTrafficActor& actor,
                                                        double distanceMeters) {
    return sampleMapTrafficActorPose(actor.route, distanceMeters, actor.lateralOffsetMeters,
                                     actor.rearAxleOffsetMeters);
}

std::optional<MapTrafficPose> sampleMapTrafficActorPose(const MapTrafficRoute& route,
                                                        double distanceMeters,
                                                        double lateralOffsetMeters,
                                                        double rearAxleOffsetMeters) {
    if (!std::isfinite(distanceMeters) || !std::isfinite(rearAxleOffsetMeters)) {
        throw std::invalid_argument(trafficInputError(
            "Traffic actor pose inputs are invalid", "distanceMeters=", distanceMeters,
            "rearAxleOffsetMeters=", rearAxleOffsetMeters));
    }
    const double axleDistance = distanceMeters + rearAxleOffsetMeters;
    if (!std::isfinite(axleDistance)) {
        throw std::invalid_argument("Traffic rear axle route distance is not finite");
    }
    auto pose = sampleMapTrafficRoute(route, axleDistance, lateralOffsetMeters);
    if (!pose) {
        return std::nullopt;
    }
    if (rearAxleOffsetMeters == 0.0) {
        return pose;
    }
    const double sampledDistance =
        !route.closed && axleDistance < 0.0 ? 0.0
        : !route.closed && !route.loopStartDistance && axleDistance > route.totalLength
            ? route.totalLength
            : axleDistance;
    pose->headingRadians =
        mapTrafficRouteTravelHeadingRadians(route, sampledDistance, lateralOffsetMeters);
    const double extrapolation = axleDistance - sampledDistance;
    const double forwardOffset = extrapolation - rearAxleOffsetMeters;
    const double horizontalOffset = forwardOffset * std::cos(pose->pitchRadians);
    pose->position[0] += horizontalOffset * std::sin(pose->headingRadians);
    pose->position[1] += horizontalOffset * std::cos(pose->headingRadians);
    pose->position[2] += forwardOffset * std::sin(pose->pitchRadians);
    return pose;
}

MapTrafficTurnSignal mapTrafficActorTurnSignal(const MapTrafficActor& actor,
                                               double activationDistanceMeters) {
    if (!std::isfinite(activationDistanceMeters) || activationDistanceMeters < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Traffic turn-signal lookahead must be finite and non-negative",
                              "activationDistanceMeters=", activationDistanceMeters));
    }
    const MapTrafficRoute& route = actor.route;
    if (route.segments.empty() || route.segments.size() != route.cumulativeEndDistances.size() ||
        !std::isfinite(route.totalLength) || route.totalLength <= 0.0 ||
        !std::isfinite(actor.distanceMeters) || actor.distanceMeters < 0.0 ||
        (route.loopStartDistance.has_value() &&
         (!std::isfinite(*route.loopStartDistance) || *route.loopStartDistance < 0.0 ||
          *route.loopStartDistance >= route.totalLength))) {
        return MapTrafficTurnSignal::None;
    }
    double previousEnd = 0.0;
    for (const double segmentEnd : route.cumulativeEndDistances) {
        if (!std::isfinite(segmentEnd) || segmentEnd <= previousEnd ||
            segmentEnd > route.totalLength) {
            return MapTrafficTurnSignal::None;
        }
        previousEnd = segmentEnd;
    }
    if (std::abs(previousEnd - route.totalLength) > 1.0e-6) {
        return MapTrafficTurnSignal::None;
    }

    double currentDistance = actor.distanceMeters;
    const double loopStart = route.loopStartDistance.value_or(0.0);
    const double loopLength = route.totalLength - loopStart;
    if (route.closed) {
        currentDistance = std::fmod(currentDistance, route.totalLength);
    } else if (route.loopStartDistance.has_value() && currentDistance >= route.totalLength) {
        currentDistance = loopStart + std::fmod(currentDistance - loopStart, loopLength);
    } else if (currentDistance > route.totalLength) {
        return MapTrafficTurnSignal::None;
    }

    double nearestDistanceAhead = std::numeric_limits<double>::infinity();
    MapTrafficTurnSignal nearestSignal = MapTrafficTurnSignal::None;
    const auto decisionDistanceAhead = [&](double decisionStart,
                                           double decisionEnd) -> std::optional<double> {
        double distanceAhead = decisionStart - currentDistance;
        const double clearDistance = std::max(0.0, actor.lengthMeters * 0.5);
        if (distanceAhead < 0.0 && currentDistance <= decisionEnd + clearDistance) {
            distanceAhead = 0.0;
        } else if (distanceAhead < 0.0 && (route.closed || route.loopStartDistance)) {
            distanceAhead += route.closed ? route.totalLength : loopLength;
        }
        if (distanceAhead >= 0.0 && distanceAhead <= activationDistanceMeters &&
            distanceAhead < nearestDistanceAhead) {
            return distanceAhead;
        }
        return std::nullopt;
    };
    const auto considerDecision = [&](double decisionStart, double decisionEnd,
                                      MapTrafficTurnSignal signal) {
        if (signal == MapTrafficTurnSignal::None) {
            return;
        }
        if (const auto distanceAhead = decisionDistanceAhead(decisionStart, decisionEnd)) {
            nearestDistanceAhead = *distanceAhead;
            nearestSignal = signal;
        }
    };
    const auto turnForHeadingChange = [](double from, double to, double minimumAngle) {
        const double difference = std::remainder(to - from, 2.0 * std::numbers::pi);
        if (std::abs(difference) < minimumAngle) {
            return MapTrafficTurnSignal::None;
        }
        return difference > 0.0 ? MapTrafficTurnSignal::Right : MapTrafficTurnSignal::Left;
    };
    const auto segmentStart = [&](std::size_t index) {
        return index == 0 ? 0.0 : route.cumulativeEndDistances[index - 1];
    };
    const auto directionAt = [&](double distance) -> std::optional<MapTrafficPose> {
        return sampleMapTrafficRouteRaw(route, distance, actor.lateralOffsetMeters);
    };
    constexpr double junctionMinimumTurnRadians = 5.0 * std::numbers::pi / 180.0;
    constexpr double roadTurnThresholdRadians = 30.0 * std::numbers::pi / 180.0;
    constexpr double sampleOffsetMeters = 0.01;

    for (std::size_t index = 0; index < route.segments.size();) {
        if (route.segments[index].points.empty()) {
            ++index;
            continue;
        }
        std::size_t lastJunctionSegment = index;
        while (lastJunctionSegment + 1 < route.segments.size() &&
               !route.segments[lastJunctionSegment + 1].points.empty()) {
            ++lastJunctionSegment;
        }
        if (index > 0 && lastJunctionSegment + 1 < route.segments.size()) {
            const double junctionStart = segmentStart(index);
            const double junctionEnd = route.cumulativeEndDistances[lastJunctionSegment];
            if (decisionDistanceAhead(junctionStart, junctionEnd)) {
                const auto incoming = directionAt(junctionStart - sampleOffsetMeters);
                const auto outgoing = directionAt(junctionEnd + sampleOffsetMeters);
                if (incoming && outgoing) {
                    considerDecision(junctionStart, junctionEnd,
                                     turnForHeadingChange(incoming->headingRadians,
                                                          outgoing->headingRadians,
                                                          junctionMinimumTurnRadians));
                }
            }
        }
        index = lastJunctionSegment + 1;
    }

    for (std::size_t index = 0; index + 1 < route.segments.size(); ++index) {
        const MapTrafficRouteSegment& incomingSegment = route.segments[index];
        const MapTrafficRouteSegment& outgoingSegment = route.segments[index + 1];
        if (!incomingSegment.points.empty() || !outgoingSegment.points.empty()) {
            continue;
        }
        const double boundary = route.cumulativeEndDistances[index];
        if (!decisionDistanceAhead(boundary, boundary)) {
            continue;
        }
        const double lateralChange =
            outgoingSegment.pathLateralMeters - incomingSegment.pathLateralMeters;
        if (incomingSegment.spline.placement.splineId ==
                outgoingSegment.spline.placement.splineId &&
            incomingSegment.spline.tileX == outgoingSegment.spline.tileX &&
            incomingSegment.spline.tileY == outgoingSegment.spline.tileY &&
            incomingSegment.reversed == outgoingSegment.reversed &&
            std::abs(lateralChange) >= 1.0) {
            const double travelRelativeLateralChange =
                incomingSegment.reversed ? -lateralChange : lateralChange;
            considerDecision(boundary, boundary,
                             travelRelativeLateralChange > 0.0 ? MapTrafficTurnSignal::Right
                                                               : MapTrafficTurnSignal::Left);
            continue;
        }
        const double incomingLength = route.cumulativeEndDistances[index] - segmentStart(index);
        if (segmentsAreContinuousOnSameSpline(incomingSegment, incomingLength, outgoingSegment)) {
            continue;
        }
        const auto incoming = directionAt(boundary - sampleOffsetMeters);
        const auto outgoing = directionAt(boundary + sampleOffsetMeters);
        if (incoming && outgoing) {
            considerDecision(boundary, boundary,
                             turnForHeadingChange(incoming->headingRadians,
                                                  outgoing->headingRadians,
                                                  roadTurnThresholdRadians));
        }
    }
    return nearestSignal;
}

double mapTrafficLaneOffsetMeters(bool leftHandTraffic, double distanceMeters) {
    if (!std::isfinite(distanceMeters) || distanceMeters < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Map traffic lane offset must be a finite, non-negative distance",
                              "distanceMeters=", distanceMeters));
    }
    return leftHandTraffic ? -distanceMeters : distanceMeters;
}

double mapTrafficPassengerSideSign(bool leftHandTraffic) noexcept {
    return leftHandTraffic ? -1.0 : 1.0;
}

double mapTrafficPassengerCurbOffsetMeters(bool leftHandTraffic, double laneOffsetMeters,
                                           double vehicleWidthMeters, double clearanceMeters) {
    if (!std::isfinite(laneOffsetMeters) || !std::isfinite(vehicleWidthMeters) ||
        vehicleWidthMeters <= 0.0 || !std::isfinite(clearanceMeters) || clearanceMeters < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Passenger curb offset inputs are invalid", "laneOffsetMeters=", laneOffsetMeters,
            "vehicleWidthMeters=", vehicleWidthMeters, "clearanceMeters=", clearanceMeters));
    }
    return laneOffsetMeters + mapTrafficPassengerSideSign(leftHandTraffic) *
                                  (vehicleWidthMeters * 0.5 + clearanceMeters);
}

double mapTrafficHeadingToVehicleYawDegrees(double headingRadians) {
    if (!std::isfinite(headingRadians)) {
        throw std::invalid_argument(trafficInputError("Map traffic heading must be finite",
                                                      "headingRadians=", headingRadians));
    }
    return std::remainder(90.0 - headingRadians * 180.0 / std::numbers::pi, 360.0);
}

double mapTrafficSpawnSpeedMetersPerSecond(const MapTrafficActor& actor, double distanceMeters) {
    if (!std::isfinite(distanceMeters) || !std::isfinite(actor.cruiseSpeedMetersPerSecond) ||
        actor.cruiseSpeedMetersPerSecond < 0.0 || actor.route.segments.empty() ||
        actor.route.cumulativeEndDistances.size() != actor.route.segments.size()) {
        throw std::invalid_argument(trafficInputError(
            "Traffic spawn speed requires a valid actor and route position", "distanceMeters=",
            distanceMeters, "cruiseSpeedMetersPerSecond=", actor.cruiseSpeedMetersPerSecond,
            "segments=", actor.route.segments.size(),
            "cumulativeEndDistances=", actor.route.cumulativeEndDistances.size()));
    }
    const MapTrafficVehicleFilter vehicle{actor.vehicleType, actor.unscheduledGroupIndex,
                                          actor.scheduled, actor.trafficRuleGroupIndex};
    const auto speedLimitKmh = mapTrafficPathSpeedLimitForVehicle(
        routeSegmentAtDistance(actor.route, distanceMeters).pathRules, vehicle);
    if (!speedLimitKmh.has_value()) {
        return actor.cruiseSpeedMetersPerSecond;
    }
    return std::min(actor.cruiseSpeedMetersPerSecond, std::max(0.0, *speedLimitKmh / 3.6));
}

MapTrafficActor makeMapTrafficActor(MapTrafficRoute route, std::string modelPath,
                                    double speedMetersPerSecond, double laneOffsetMagnitudeMeters,
                                    bool leftHandTraffic,
                                    std::optional<std::string> driverModelPath) {
    if (modelPath.empty() || (driverModelPath.has_value() && driverModelPath->empty()) ||
        !std::isfinite(speedMetersPerSecond) || speedMetersPerSecond < 0.0 ||
        route.segments.empty() || route.cumulativeEndDistances.size() != route.segments.size() ||
        !std::isfinite(route.totalLength) || route.totalLength <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Map traffic actor has invalid route, model path, or speed",
            "modelPathEmpty=", modelPath.empty(),
            "driverModelPathEmpty=", driverModelPath.has_value() && driverModelPath->empty(),
            "speedMetersPerSecond=", speedMetersPerSecond, "segments=", route.segments.size(),
            "cumulativeEndDistances=", route.cumulativeEndDistances.size(),
            "totalLength=", route.totalLength));
    }
    MapTrafficActor actor;
    actor.modelPath = std::move(modelPath);
    actor.driverModelPath = std::move(driverModelPath);
    actor.route = std::move(route);
    actor.speedMetersPerSecond = speedMetersPerSecond;
    actor.targetSpeedMetersPerSecond = speedMetersPerSecond;
    actor.cruiseSpeedMetersPerSecond = speedMetersPerSecond;
    actor.lateralOffsetMeters =
        mapTrafficLaneOffsetMeters(leftHandTraffic, laneOffsetMagnitudeMeters);
    return actor;
}

} // namespace openbus::map
