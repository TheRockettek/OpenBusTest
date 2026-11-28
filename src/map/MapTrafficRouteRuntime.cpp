#include "map/MapTrafficRuntime.h"

#include "core/Environment.h"
#include "core/PerfTrace.h"
#include "map/MapSplineGeometry.h"
#include "map/MapTileWindow.h"

#include <algorithm>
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

MapTrafficRouteSegment reverseMapTrafficRouteSegment(MapTrafficRouteSegment segment,
                                                     double segmentLengthMeters) {
    if (!std::isfinite(segmentLengthMeters) || segmentLengthMeters <= 0.0) {
        throw std::invalid_argument(
            trafficInputError("Reversed traffic segment length must be positive and finite",
                              "segmentLengthMeters=", segmentLengthMeters));
    }
    if (!segment.points.empty()) {
        std::reverse(segment.points.begin(), segment.points.end());
    } else {
        const double startDistance = segment.splineDistanceAtRouteStartMeters.value_or(
            segment.reversed ? segment.spline.placement.length : 0.0);
        segment.splineDistanceAtRouteStartMeters =
            startDistance + (segment.reversed ? -segmentLengthMeters : segmentLengthMeters);
        segment.reversed = !segment.reversed;
    }
    return segment;
}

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

bool mapTrafficRoutesShareCompleteOrderedPath(const std::vector<int>& firstSplineIds,
                                              const std::vector<int>& secondSplineIds) {
    if (firstSplineIds.size() < 2 || secondSplineIds.size() < 2) {
        return false;
    }
    const auto contains = [](const std::vector<int>& route, const std::vector<int>& path) {
        return std::search(route.begin(), route.end(), path.begin(), path.end()) != route.end();
    };
    return contains(firstSplineIds, secondSplineIds) || contains(secondSplineIds, firstSplineIds);
}

std::vector<int> mapTrafficRoutePrefixMatchingTimetable(const std::vector<int>& timetableSplineIds,
                                                        const std::vector<int>& routeSplineIds) {
    std::vector<int> longestPrefix;
    if (timetableSplineIds.size() < 2 || routeSplineIds.size() < 2) {
        return longestPrefix;
    }
    for (std::size_t timetableStart = 0; timetableStart + 1 < timetableSplineIds.size();
         ++timetableStart) {
        std::size_t matchingLength = 0;
        while (matchingLength < routeSplineIds.size() &&
               timetableStart + matchingLength < timetableSplineIds.size() &&
               routeSplineIds[matchingLength] ==
                   timetableSplineIds[timetableStart + matchingLength]) {
            ++matchingLength;
        }
        if (matchingLength > longestPrefix.size()) {
            longestPrefix.assign(routeSplineIds.begin(),
                                 routeSplineIds.begin() +
                                     static_cast<std::ptrdiff_t>(matchingLength));
        }
    }
    return longestPrefix.size() >= 2 ? longestPrefix : std::vector<int>{};
}

namespace {

struct TimetableRoutePrefixMatch {
    std::size_t routeSegments = 0;
    std::size_t timetableEntries = 0;
};

TimetableRoutePrefixMatch matchedTimetablePathLength(
    const std::vector<MapTrafficRouteRequirement>& timetablePath, std::size_t timetableStart,
    const std::vector<MapTrafficRouteRequirement>& route, std::size_t routeStart) {
    std::size_t timetableIndex = timetableStart;
    std::size_t routeIndex = routeStart;
    while (timetableIndex < timetablePath.size() && routeIndex < route.size()) {
        const MapTrafficRouteRequirement& timetableEntry = timetablePath[timetableIndex];
        const MapTrafficRouteRequirement& routeEntry = route[routeIndex];
        if (timetableEntry.splineId != routeEntry.splineId ||
            (routeEntry.sceneryPathIndex.has_value() &&
             timetableEntry.sceneryPathIndex != routeEntry.sceneryPathIndex)) {
            break;
        }
        const int matchedSplineId = timetableEntry.splineId;
        const std::optional<std::size_t> matchedPathIndex =
            routeEntry.sceneryPathIndex ? timetableEntry.sceneryPathIndex : std::nullopt;
        ++timetableIndex;
        while (timetableIndex < timetablePath.size() &&
               timetablePath[timetableIndex].splineId == matchedSplineId &&
               (!matchedPathIndex ||
                timetablePath[timetableIndex].sceneryPathIndex == matchedPathIndex)) {
            ++timetableIndex;
        }
        ++routeIndex;
    }
    return {routeIndex - routeStart, timetableIndex - timetableStart};
}

} // namespace

bool mapTrafficTimetablePathContainedInRoute(
    const std::vector<MapTrafficRouteRequirement>& timetablePath,
    const std::vector<MapTrafficRouteRequirement>& route) {
    if (timetablePath.size() < 2 || route.size() < 2) {
        return false;
    }
    for (std::size_t routeStart = 0; routeStart < route.size(); ++routeStart) {
        const TimetableRoutePrefixMatch match =
            matchedTimetablePathLength(timetablePath, 0, route, routeStart);
        if (match.timetableEntries == timetablePath.size() && match.routeSegments >= 2) {
            return true;
        }
    }
    return false;
}

bool mapTrafficTimetablePathContainedInRouteInOrder(
    const std::vector<MapTrafficRouteRequirement>& timetablePath,
    const std::vector<MapTrafficRouteRequirement>& route) {
    if (timetablePath.size() < 2 || route.size() < 2) {
        return false;
    }
    std::size_t timetableIndex = 0;
    for (const MapTrafficRouteRequirement& routeEntry : route) {
        if (timetableIndex >= timetablePath.size()) {
            break;
        }
        const MapTrafficRouteRequirement& timetableEntry = timetablePath[timetableIndex];
        if (timetableEntry.splineId != routeEntry.splineId ||
            (routeEntry.sceneryPathIndex.has_value() &&
             timetableEntry.sceneryPathIndex != routeEntry.sceneryPathIndex)) {
            continue;
        }
        const int matchedSplineId = timetableEntry.splineId;
        const std::optional<std::size_t> matchedPathIndex =
            routeEntry.sceneryPathIndex ? timetableEntry.sceneryPathIndex : std::nullopt;
        ++timetableIndex;
        while (timetableIndex < timetablePath.size() &&
               timetablePath[timetableIndex].splineId == matchedSplineId &&
               (!matchedPathIndex ||
                timetablePath[timetableIndex].sceneryPathIndex == matchedPathIndex)) {
            ++timetableIndex;
        }
    }
    return timetableIndex == timetablePath.size();
}

std::vector<MapTrafficRouteRequirement>
mapTrafficRoutePrefixMatchingTimetable(const std::vector<MapTrafficRouteRequirement>& timetablePath,
                                       const std::vector<MapTrafficRouteRequirement>& route) {
    return mapTrafficRoutePrefixMatch(timetablePath, route).routePrefix;
}

MapTrafficRoutePrefixMatch
mapTrafficRoutePrefixMatch(const std::vector<MapTrafficRouteRequirement>& timetablePath,
                           const std::vector<MapTrafficRouteRequirement>& route) {
    MapTrafficRoutePrefixMatch bestMatch;
    if (timetablePath.size() < 2 || route.size() < 2) {
        return bestMatch;
    }
    for (std::size_t timetableStart = 0; timetableStart < timetablePath.size(); ++timetableStart) {
        const TimetableRoutePrefixMatch match =
            matchedTimetablePathLength(timetablePath, timetableStart, route, 0);
        if (match.routeSegments > bestMatch.routePrefix.size()) {
            bestMatch.routePrefix.assign(
                route.begin(), route.begin() + static_cast<std::ptrdiff_t>(match.routeSegments));
            bestMatch.timetableStartIndex = timetableStart;
            bestMatch.timetableEntriesMatched = match.timetableEntries;
        }
    }
    if (bestMatch.routePrefix.size() < 2) {
        return {};
    }
    return bestMatch;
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

namespace {

bool trafficRouteLooksLikeRoundabout(const MapTrafficRoute& route) {
    constexpr double minimumLengthMeters = 20.0;
    constexpr double maximumLengthMeters = 600.0;
    constexpr double minimumTurnRadians = 5.1;
    constexpr double maximumTurnRadians = 7.5;
    if (!route.closed || route.segments.empty() ||
        route.segments.size() != route.cumulativeEndDistances.size() ||
        !std::isfinite(route.totalLength) || route.totalLength < minimumLengthMeters ||
        route.totalLength > maximumLengthMeters) {
        return false;
    }

    const auto first = sampleMapTrafficRoute(route, 0.0, 0.0);
    if (!first) {
        return false;
    }
    double minX = first->position[0];
    double maxX = first->position[0];
    double minY = first->position[1];
    double maxY = first->position[1];
    double signedTurn = 0.0;
    double absoluteTurn = 0.0;
    double previousHeading = first->headingRadians;
    for (double distance = 1.0; distance < route.totalLength; distance += 1.0) {
        const auto sample = sampleMapTrafficRoute(route, distance, 0.0);
        if (!sample) {
            return false;
        }
        const double turn =
            std::remainder(sample->headingRadians - previousHeading, 2.0 * std::numbers::pi);
        signedTurn += turn;
        absoluteTurn += std::abs(turn);
        previousHeading = sample->headingRadians;
        minX = std::min(minX, sample->position[0]);
        maxX = std::max(maxX, sample->position[0]);
        minY = std::min(minY, sample->position[1]);
        maxY = std::max(maxY, sample->position[1]);
    }
    const auto last = sampleMapTrafficRoute(route, route.totalLength - 1.0e-4, 0.0);
    if (!last) {
        return false;
    }
    const double closingTurn =
        std::remainder(first->headingRadians - last->headingRadians, 2.0 * std::numbers::pi);
    signedTurn += closingTurn;
    absoluteTurn += std::abs(closingTurn);

    const double width = maxX - minX;
    const double height = maxY - minY;
    const double diagonal = std::hypot(width, height);
    const double smallerExtent = std::min(width, height);
    const double largerExtent = std::max(width, height);
    const double perimeterToDiagonal = route.totalLength / std::max(diagonal, 1.0e-6);
    return absoluteTurn > 1.0e-6 && std::abs(signedTurn) >= minimumTurnRadians &&
           std::abs(signedTurn) <= maximumTurnRadians &&
           std::abs(signedTurn) / absoluteTurn >= 0.8 && smallerExtent >= 5.0 &&
           largerExtent <= 200.0 && smallerExtent / largerExtent >= 0.55 &&
           perimeterToDiagonal >= 1.8 && perimeterToDiagonal <= 2.6;
}

void markRoundaboutRoute(MapTrafficRoute& route) {
    if (!trafficRouteLooksLikeRoundabout(route)) {
        return;
    }
    for (MapTrafficRouteSegment& segment : route.segments) {
        segment.pathRules.roundabout = true;
    }
}

void detectRoundaboutLanes(std::vector<MapTrafficRouteSegment>& segments,
                           const std::vector<double>& lengths,
                           const std::vector<std::vector<std::size_t>>& next,
                           const std::vector<MapTrafficPose>& starts,
                           const std::vector<MapTrafficPose>& ends) {
    constexpr std::size_t maximumCycleSegments = 64;
    constexpr double maximumCycleLengthMeters = 600.0;
    constexpr double minimumContinuationAlignment = 0.5;
    for (std::size_t start = 0; start < segments.size(); ++start) {
        if (segments[start].pathRules.roundabout) {
            continue;
        }
        std::vector<std::size_t> cycle;
        std::unordered_set<std::size_t> visited;
        std::size_t current = start;
        double cycleLength = 0.0;
        bool closed = false;
        for (std::size_t count = 0; count < maximumCycleSegments; ++count) {
            if (!visited.insert(current).second) {
                break;
            }
            cycle.push_back(current);
            cycleLength += lengths[current];
            if (cycleLength > maximumCycleLengthMeters || next[current].empty()) {
                break;
            }
            std::optional<std::size_t> continuation;
            double bestAlignment = minimumContinuationAlignment;
            for (const std::size_t candidate : next[current]) {
                const double alignment =
                    std::cos(ends[current].headingRadians - starts[candidate].headingRadians);
                if (alignment < bestAlignment ||
                    (visited.contains(candidate) && candidate != start)) {
                    continue;
                }
                if (!continuation.has_value() || alignment > bestAlignment) {
                    continuation = candidate;
                    bestAlignment = alignment;
                }
            }
            if (!continuation.has_value()) {
                break;
            }
            if (*continuation == start) {
                closed = true;
                break;
            }
            current = *continuation;
        }
        if (!closed) {
            continue;
        }

        MapTrafficRoute route;
        route.closed = true;
        route.segments.reserve(cycle.size());
        route.cumulativeEndDistances.reserve(cycle.size());
        for (const std::size_t lane : cycle) {
            route.segments.push_back(segments[lane]);
            route.totalLength += lengths[lane];
            route.cumulativeEndDistances.push_back(route.totalLength);
        }
        if (trafficRouteLooksLikeRoundabout(route)) {
            for (const std::size_t lane : cycle) {
                segments[lane].pathRules.roundabout = true;
            }
        }
    }
}

} // namespace

std::optional<MapTrafficRoute> buildMapTrafficRoute(const MapSplinePlacementReference& start,
                                                    const MapSplineChainResolver& chainResolver,
                                                    std::size_t segmentLimit) {
    if (!start.placement.geometryValid || start.placement.length <= 0.0 || segmentLimit == 0) {
        return std::nullopt;
    }

    MapTrafficRoute route;
    std::unordered_set<int> visited;
    MapSplinePlacementReference current = start;
    bool reversed = false;
    visited.insert(current.placement.splineId);

    for (std::size_t index = 0; index < segmentLimit; ++index) {
        const MapSplinePlacement& spline = current.placement;
        if (!spline.geometryValid || !std::isfinite(spline.length) || spline.length <= 0.0) {
            break;
        }
        route.segments.push_back({current, reversed, 0.0, 0.0, {}, {}, {}, {}, {}, std::nullopt});
        route.totalLength += spline.length;
        if (!std::isfinite(route.totalLength)) {
            return std::nullopt;
        }
        route.cumulativeEndDistances.push_back(route.totalLength);

        const int nextId = reversed ? spline.previousSplineId : spline.nextSplineId;
        if (nextId == 0 || !chainResolver) {
            break;
        }
        if (visited.contains(nextId)) {
            if (nextId == start.placement.splineId &&
                ((!reversed && start.placement.previousSplineId == spline.splineId) ||
                 (reversed && start.placement.nextSplineId == spline.splineId))) {
                route.closed = true;
            }
            break;
        }
        const std::optional<MapSplinePlacementReference> next = chainResolver(nextId);
        if (!next.has_value()) {
            break;
        }
        if (next->placement.previousSplineId == spline.splineId) {
            reversed = false;
        } else if (next->placement.nextSplineId == spline.splineId) {
            reversed = true;
        } else {
            break;
        }
        visited.insert(nextId);
        current = *next;
    }

    if (route.segments.empty() || route.totalLength <= 0.0) {
        return std::nullopt;
    }
    markRoundaboutRoute(route);
    return route;
}

MapTrafficRoute subdivideMapTrafficRoute(const MapTrafficRoute& route) {
    constexpr double maximumPieceLengthMeters = 10.0;
    constexpr double mergeClearanceMeters = 5.0;
    constexpr double straightRadiusEpsilon = 1.0e-8;
    if (route.segments.size() != route.cumulativeEndDistances.size()) {
        throw std::invalid_argument(
            trafficInputError("Map traffic route segment distances are inconsistent",
                              "segments=", route.segments.size(),
                              "cumulativeEndDistances=", route.cumulativeEndDistances.size(),
                              "totalLength=", route.totalLength));
    }

    MapTrafficRoute subdivided = route;
    subdivided.segments.clear();
    subdivided.cumulativeEndDistances.clear();

    double segmentStart = 0.0;
    for (std::size_t segmentIndex = 0; segmentIndex < route.segments.size(); ++segmentIndex) {
        const double segmentEnd = route.cumulativeEndDistances[segmentIndex];
        const double segmentLength = segmentEnd - segmentStart;
        if (!std::isfinite(segmentEnd) || !std::isfinite(segmentLength) || segmentLength <= 0.0) {
            throw std::invalid_argument(
                trafficInputError("Map traffic route has an invalid segment distance",
                                  "segmentIndex=", segmentIndex, "segmentStart=", segmentStart,
                                  "segmentEnd=", segmentEnd, "segmentLength=", segmentLength));
        }

        const MapTrafficRouteSegment& source = route.segments[segmentIndex];
        const bool eligibleForSubdivision =
            source.points.empty() && !source.spline.placement.elevated &&
            std::isfinite(source.spline.placement.radius) &&
            std::abs(source.spline.placement.radius) <= straightRadiusEpsilon;
        std::vector<double> splitOffsets;
        if (eligibleForSubdivision) {
            for (double offset = maximumPieceLengthMeters;
                 offset + mergeClearanceMeters < segmentLength;
                 offset += maximumPieceLengthMeters) {
                splitOffsets.push_back(offset);
            }
        }

        const double sourceDistanceAtStart = source.splineDistanceAtRouteStartMeters.value_or(
            source.reversed ? source.spline.placement.length : 0.0);
        double pieceStartOffset = 0.0;
        for (std::size_t pieceIndex = 0; pieceIndex <= splitOffsets.size(); ++pieceIndex) {
            const double pieceEndOffset =
                pieceIndex == splitOffsets.size() ? segmentLength : splitOffsets[pieceIndex];
            MapTrafficRouteSegment piece = source;
            if (pieceIndex > 0) {
                piece.splineDistanceAtRouteStartMeters =
                    sourceDistanceAtStart +
                    (source.reversed ? -pieceStartOffset : pieceStartOffset);
                piece.trafficSignal.reset();
            }
            subdivided.segments.push_back(std::move(piece));
            subdivided.cumulativeEndDistances.push_back(segmentStart + pieceEndOffset);
            pieceStartOffset = pieceEndOffset;
        }
        segmentStart = segmentEnd;
    }
    return subdivided;
}

namespace {

double splineDistanceAtRouteStartImpl(const MapTrafficRouteSegment& segment) {
    return segment.splineDistanceAtRouteStartMeters.value_or(
        segment.reversed ? segment.spline.placement.length : 0.0);
}

bool segmentsAreContinuousOnSameSpline(const MapTrafficRouteSegment& incoming,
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
    return std::abs(expectedStart - splineDistanceAtRouteStart(outgoing)) <= 1.0e-6;
}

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

std::vector<MapTrafficSpawnCandidate> mapTrafficRouteSpawnCandidates(const MapTrafficRoute& route,
                                                                     double vehicleLengthMeters) {
    if (!std::isfinite(vehicleLengthMeters) || vehicleLengthMeters <= 0.0) {
        throw std::invalid_argument(
            trafficInputError("Traffic spawn vehicle length must be positive and finite",
                              "vehicleLengthMeters=", vehicleLengthMeters));
    }
    if (route.segments.size() != route.cumulativeEndDistances.size()) {
        throw std::invalid_argument(
            trafficInputError("Traffic spawn route has inconsistent segment distances",
                              "segments=", route.segments.size(),
                              "cumulativeEndDistances=", route.cumulativeEndDistances.size(),
                              "totalLength=", route.totalLength));
    }
    const double endpointMargin = std::max(8.0, vehicleLengthMeters * 0.5 + 4.0);
    const double spacing = std::max(12.0, vehicleLengthMeters + 6.0);
    constexpr double junctionPenaltyMeters = 20.0;
    constexpr double signalApproachDistanceMeters = 25.0;
    const double loopStart = route.loopStartDistance.value_or(0.0);
    double wrappedSignal = std::numeric_limits<double>::infinity();
    if (route.closed || route.loopStartDistance.has_value()) {
        for (std::size_t index = 0; index < route.segments.size(); ++index) {
            const double start = index == 0 ? 0.0 : route.cumulativeEndDistances[index - 1];
            if (start >= loopStart && route.segments[index].trafficSignal.has_value()) {
                wrappedSignal = start + route.totalLength - loopStart;
                break;
            }
        }
    }
    std::vector<double> nextSignalEntry(route.segments.size(),
                                        std::numeric_limits<double>::infinity());
    double nextSignal = wrappedSignal;
    for (std::size_t index = route.segments.size(); index > 0; --index) {
        const std::size_t segmentIndex = index - 1;
        if (route.segments[segmentIndex].trafficSignal.has_value()) {
            nextSignal = segmentIndex == 0 ? 0.0 : route.cumulativeEndDistances[segmentIndex - 1];
        }
        nextSignalEntry[segmentIndex] = nextSignal;
    }
    std::vector<MapTrafficSpawnCandidate> candidates;
    const auto appendSpanCandidates = [&](std::size_t segmentIndex, double spanStart,
                                          double spanEnd) {
        if (!std::isfinite(spanStart) || !std::isfinite(spanEnd) || spanEnd <= spanStart) {
            throw std::invalid_argument(trafficInputError(
                "Traffic spawn route has invalid segment distances", "segmentIndex=", segmentIndex,
                "spanStart=", spanStart, "spanEnd=", spanEnd));
        }
        for (double distance = spanStart + endpointMargin; distance <= spanEnd - endpointMargin;
             distance += spacing) {
            const auto pose = sampleMapTrafficRoute(route, distance, 0.0);
            if (!pose) {
                throw std::runtime_error("Could not sample a map traffic spawn candidate position");
            }
            const double tileSize = route.segments[segmentIndex].spline.coordinates.tileSize;
            const auto actualSegment = std::lower_bound(
                route.cumulativeEndDistances.begin(), route.cumulativeEndDistances.end(), distance);
            const std::size_t actualIndex = static_cast<std::size_t>(
                std::distance(route.cumulativeEndDistances.begin(), actualSegment));
            const auto& actualRouteSegment = route.segments[actualIndex];
            const double signalDistance = nextSignalEntry[actualIndex] - distance;
            const double signalPenalty = std::clamp(signalApproachDistanceMeters - signalDistance,
                                                    0.0, signalApproachDistanceMeters);
            const double locationPenalty =
                (actualRouteSegment.sceneryPathIndex.has_value() ? junctionPenaltyMeters : 0.0) +
                signalPenalty;
            const double entryPreference =
                route.startsAtEntryLane ? std::clamp((30.0 - distance) * 0.5, 0.0, 10.0) : 0.0;
            candidates.push_back({distance, mapWorldTile(pose->position[0], tileSize),
                                  mapWorldTile(pose->position[1], tileSize), locationPenalty,
                                  entryPreference});
        }
    };
    for (std::size_t index = 0; index < route.segments.size();) {
        const MapTrafficRouteSegment& segment = route.segments[index];
        if (segment.spline.placement.splineId == 0) {
            ++index;
            continue;
        }

        const double segmentStart = index == 0 ? 0.0 : route.cumulativeEndDistances[index - 1];
        const double segmentEnd = route.cumulativeEndDistances[index];
        if (!segment.points.empty()) {
            const bool isOpenRouteEnd =
                index + 1 == route.segments.size() && !route.closed && !route.loopStartDistance;
            if (!isOpenRouteEnd && !segment.trafficSignal.has_value()) {
                appendSpanCandidates(index, segmentStart, segmentEnd);
            }
            ++index;
            continue;
        }

        std::size_t spanEndIndex = index;
        while (spanEndIndex + 1 < route.segments.size()) {
            const double currentStart =
                spanEndIndex == 0 ? 0.0 : route.cumulativeEndDistances[spanEndIndex - 1];
            const double currentLength = route.cumulativeEndDistances[spanEndIndex] - currentStart;
            if (!segmentsAreContinuousOnSameSpline(route.segments[spanEndIndex], currentLength,
                                                   route.segments[spanEndIndex + 1])) {
                break;
            }
            ++spanEndIndex;
        }

        const bool isOpenRouteEnd =
            spanEndIndex + 1 == route.segments.size() && !route.closed && !route.loopStartDistance;
        const bool signalizedSpan =
            std::any_of(route.segments.begin() + static_cast<std::ptrdiff_t>(index),
                        route.segments.begin() + static_cast<std::ptrdiff_t>(spanEndIndex + 1),
                        [](const MapTrafficRouteSegment& spanSegment) {
                            return spanSegment.trafficSignal.has_value();
                        });
        if (!isOpenRouteEnd && !signalizedSpan) {
            const double spanStart = index == 0 ? 0.0 : route.cumulativeEndDistances[index - 1];
            const double spanEnd = route.cumulativeEndDistances[spanEndIndex];
            appendSpanCandidates(index, spanStart, spanEnd);
        }
        index = spanEndIndex + 1;
    }
    return candidates;
}

bool mapTrafficSpawnCandidatesOverlapActiveTiles(
    const std::vector<MapTrafficSpawnCandidate>& candidates,
    const std::vector<std::pair<int, int>>& activeTiles) {
    return std::any_of(
        candidates.begin(), candidates.end(), [&](const MapTrafficSpawnCandidate& candidate) {
            return std::find(activeTiles.begin(), activeTiles.end(),
                             std::pair{candidate.tileX, candidate.tileY}) != activeTiles.end();
        });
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

void MapTrafficRouteNetwork::addTileSplines(const std::vector<MapSplinePlacement>& splines,
                                            int tileX, int tileY,
                                            const MapCoordinates& coordinates) {
    if (finalized_) {
        throw std::logic_error(trafficInputError(
            "Cannot add splines to a finalized traffic route network", "finalized=", finalized_,
            "splineCount=", splines.size(), "tileX=", tileX, "tileY=", tileY));
    }
    for (const MapSplinePlacement& spline : splines) {
        if (spline.splineId == 0 || ambiguousSplineIds_.contains(spline.splineId)) {
            continue;
        }
        const auto [entry, inserted] = splinesById_.emplace(
            spline.splineId, MapSplinePlacementReference{spline, tileX, tileY, coordinates});
        if (!inserted) {
            splinesById_.erase(entry);
            ambiguousSplineIds_.insert(spline.splineId);
        }
    }
}

void MapTrafficRouteNetwork::finalize() {
    finalized_ = true;
}

std::optional<MapTrafficRoute> MapTrafficRouteNetwork::buildRoute(int splineId,
                                                                  std::size_t segmentLimit) const {
    if (!finalized_) {
        throw std::logic_error(trafficInputError(
            "Traffic route network must be finalized before route lookup", "finalized=", finalized_,
            "splineId=", splineId, "segmentLimit=", segmentLimit));
    }
    if (ambiguousSplineIds_.contains(splineId)) {
        return std::nullopt;
    }
    const auto start = splinesById_.find(splineId);
    if (start == splinesById_.end()) {
        return std::nullopt;
    }
    const MapSplineChainResolver resolver =
        [this](int linkedSplineId) -> std::optional<MapSplinePlacementReference> {
        if (ambiguousSplineIds_.contains(linkedSplineId)) {
            return std::nullopt;
        }
        const auto linked = splinesById_.find(linkedSplineId);
        return linked == splinesById_.end()
                   ? std::nullopt
                   : std::optional<MapSplinePlacementReference>(linked->second);
    };
    return buildMapTrafficRoute(start->second, resolver, segmentLimit);
}

std::vector<int> MapTrafficRouteNetwork::splineIds() const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic route network must be finalized before listing splines",
                              "finalized=", finalized_));
    }
    std::vector<int> ids;
    ids.reserve(splinesById_.size());
    for (const auto& [splineId, spline] : splinesById_) {
        (void)spline;
        ids.push_back(splineId);
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

std::vector<int>
MapTrafficRouteNetwork::splineIdsInTiles(const std::vector<std::pair<int, int>>& tiles) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic route network must be finalized before listing splines",
                              "finalized=", finalized_));
    }
    std::vector<int> ids;
    for (const auto& [splineId, spline] : splinesById_) {
        if (std::find(tiles.begin(), tiles.end(), std::pair{spline.tileX, spline.tileY}) !=
            tiles.end()) {
            ids.push_back(splineId);
        }
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

std::vector<int> MapTrafficRouteNetwork::routeStartSplineIds() const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic route network must be finalized before listing route starts",
                              "finalized=", finalized_));
    }

    const std::vector<int> ids = splineIds();
    std::vector<int> routeStarts;
    std::unordered_set<int> coveredSplineIds;
    const auto addRoute = [&](int splineId) {
        if (coveredSplineIds.contains(splineId)) {
            return;
        }
        const std::optional<MapTrafficRoute> route = buildRoute(splineId);
        if (!route.has_value()) {
            return;
        }
        routeStarts.push_back(splineId);
        for (const MapTrafficRouteSegment& segment : route->segments) {
            coveredSplineIds.insert(segment.spline.placement.splineId);
        }
    };

    for (const int splineId : ids) {
        const MapSplinePlacement& spline = splinesById_.at(splineId).placement;
        const auto previous = splinesById_.find(spline.previousSplineId);
        const bool hasLinkedPrevious = spline.previousSplineId != 0 &&
                                       !ambiguousSplineIds_.contains(spline.previousSplineId) &&
                                       previous != splinesById_.end() &&
                                       previous->second.placement.nextSplineId == splineId;
        if (!hasLinkedPrevious) {
            addRoute(splineId);
        }
    }

    // A fully linked cycle has no open start. Pick its lowest remaining spline ID so
    // route assignment stays stable across runs.
    for (const int splineId : ids) {
        addRoute(splineId);
    }
    std::sort(routeStarts.begin(), routeStarts.end());
    return routeStarts;
}

std::optional<MapTrafficSplineEndpointStatus>
MapTrafficRouteNetwork::endpointStatus(int splineId) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic route network must be finalized before endpoint lookup",
                              "finalized=", finalized_, "splineId=", splineId));
    }
    if (ambiguousSplineIds_.contains(splineId)) {
        return std::nullopt;
    }
    const auto spline = splinesById_.find(splineId);
    if (spline == splinesById_.end()) {
        return std::nullopt;
    }

    const auto isConnected = [&](int linkedSplineId) {
        if (linkedSplineId == 0 || ambiguousSplineIds_.contains(linkedSplineId)) {
            return false;
        }
        const auto linked = splinesById_.find(linkedSplineId);
        return linked != splinesById_.end() && linked->second.placement.geometryValid &&
               std::isfinite(linked->second.placement.length) &&
               linked->second.placement.length > 0.0 &&
               (linked->second.placement.previousSplineId == splineId ||
                linked->second.placement.nextSplineId == splineId);
    };
    return MapTrafficSplineEndpointStatus{isConnected(spline->second.placement.previousSplineId),
                                          isConnected(spline->second.placement.nextSplineId)};
}

void MapTrafficLaneNetwork::addSegment(MapTrafficRouteSegment segment) {
    const std::pair tile{segment.spline.tileX, segment.spline.tileY};
    const int splineId = segment.spline.placement.splineId;
    double length = segment.spline.placement.length;
    if (segment.points.empty() && !segment.spline.placement.geometryValid) {
        throw std::invalid_argument(trafficInputError(
            "Traffic lane has invalid spline geometry",
            "splineId=", segment.spline.placement.splineId,
            "geometryValid=", segment.spline.placement.geometryValid, "length=", length));
    }
    if (!segment.points.empty()) {
        length = 0.0;
        for (std::size_t pointIndex = 0; pointIndex < segment.points.size(); ++pointIndex) {
            const auto& point = segment.points[pointIndex];
            if (!std::all_of(point.begin(), point.end(),
                             [](double value) { return std::isfinite(value); })) {
                throw std::invalid_argument(trafficInputError(
                    "Traffic lane has non-finite points", "pointIndex=", pointIndex, "x=", point[0],
                    "y=", point[1], "z=", point[2]));
            }
        }
        for (std::size_t index = 1; index < segment.points.size(); ++index) {
            const auto& from = segment.points[index - 1];
            const auto& to = segment.points[index];
            length += std::hypot(to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        }
    }
    if (!std::isfinite(length) || length <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic lane has invalid geometry", "splineId=", segment.spline.placement.splineId,
            "length=", length, "pointCount=", segment.points.size()));
    }
    lengths_.push_back(length);
    segments_.push_back(std::move(segment));
    splineIdsByTile_[tile].insert(splineId);
    finalized_ = false;
    spawnLaneSelectionCache_ = std::make_shared<SpawnLaneSelectionCache>();
}

std::vector<int>
MapTrafficLaneNetwork::splineIdsInTiles(const std::vector<std::pair<int, int>>& tiles) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before listing splines",
                              "finalized=", finalized_));
    }
    std::set<int> ids;
    for (const auto& tile : tiles) {
        const auto found = splineIdsByTile_.find(tile);
        if (found != splineIdsByTile_.end()) {
            ids.insert(found->second.begin(), found->second.end());
        }
    }
    return {ids.begin(), ids.end()};
}

void MapTrafficLaneNetwork::finalize() {
    if (finalized_) {
        throw std::logic_error(trafficInputError(
            "Traffic lane network is already finalized", "finalized=", finalized_,
            "segmentCount=", segments_.size(), "finalizedSegmentCount=", finalizedSegmentCount_));
    }
    if (finalizedSegmentCount_ != 0) {
        finalizeAppendedSegments();
        return;
    }
    constexpr double tolerance = 0.5;
    const auto cellFor = [](const std::array<double, 3>& position) -> Cell {
        return {static_cast<long long>(std::floor(position[0] / tolerance)),
                static_cast<long long>(std::floor(position[1] / tolerance))};
    };
    std::map<Cell, std::vector<std::size_t>> starts;
    for (std::size_t index = 0; index < segments_.size(); ++index) {
        MapTrafficRoute single;
        single.segments.push_back(segments_[index]);
        single.totalLength = lengths_[index];
        single.cumulativeEndDistances.push_back(single.totalLength);
        const auto start = sampleMapTrafficRoute(single, 0.0, 0.0);
        const auto end = sampleMapTrafficRoute(single, single.totalLength, 0.0);
        if (!start || !end) {
            throw std::runtime_error(trafficInputError(
                "Cannot sample traffic lane endpoints", "segmentIndex=", index,
                "totalLength=", single.totalLength, "startSampled=", start.has_value(),
                "endSampled=", end.has_value()));
        }
        laneStarts_.push_back(*start);
        laneEnds_.push_back(*end);
        double maximumCurvature = 0.0;
        for (double distance = 0.0; distance < single.totalLength; distance += 1.0) {
            const double endDistance = std::min(distance + 2.0, single.totalLength);
            const auto from = sampleMapTrafficRoute(single, distance, 0.0);
            const auto to = sampleMapTrafficRoute(single, endDistance, 0.0);
            const double span = std::hypot(to->position[0] - from->position[0],
                                           to->position[1] - from->position[1]);
            if (span > 1.0e-6) {
                maximumCurvature =
                    std::max(maximumCurvature,
                             std::abs(std::remainder(to->headingRadians - from->headingRadians,
                                                     2.0 * std::numbers::pi)) /
                                 span);
            }
        }
        maximumCurvatures_.push_back(maximumCurvature);
        starts[cellFor(start->position)].push_back(index);
        if (segments_[index].spline.placement.splineId != 0) {
            lanesBySpline_[segments_[index].spline.placement.splineId].push_back(index);
        }
    }
    laneStartCells_ = starts;
    for (std::size_t index = 0; index < laneEnds_.size(); ++index) {
        laneEndCells_[cellFor(laneEnds_[index].position)].push_back(index);
    }
    next_.resize(segments_.size());
    incoming_.resize(segments_.size());
    for (std::size_t index = 0; index < segments_.size(); ++index) {
        const auto& end = laneEnds_[index];
        const Cell cell = cellFor(end.position);
        for (long long x = -1; x <= 1; ++x) {
            for (long long y = -1; y <= 1; ++y) {
                const auto bucket = starts.find({cell.first + x, cell.second + y});
                if (bucket == starts.end()) {
                    continue;
                }
                for (const std::size_t candidate : bucket->second) {
                    const auto& start = laneStarts_[candidate];
                    const double distance = std::hypot(end.position[0] - start.position[0],
                                                       end.position[1] - start.position[1]);
                    if (candidate == index &&
                        (distance > 1.0e-6 ||
                         std::abs(end.position[2] - start.position[2]) > 1.0e-6)) {
                        continue;
                    }
                    if (distance > tolerance ||
                        std::abs(end.position[2] - start.position[2]) > tolerance) {
                        continue;
                    }
                    const double alignment = std::cos(end.headingRadians - start.headingRadians);
                    if (alignment >= -0.01) {
                        next_[index].push_back(candidate);
                        ++incoming_[candidate];
                    }
                }
            }
        }
        std::stable_sort(next_[index].begin(), next_[index].end(),
                         [&](std::size_t a, std::size_t b) {
                             return std::cos(end.headingRadians - laneStarts_[a].headingRadians) >
                                    std::cos(end.headingRadians - laneStarts_[b].headingRadians);
                         });
    }
    const std::size_t laneCount = segments_.size();
    const auto orientedStart = [&](std::size_t orientedLane) {
        if (orientedLane < laneCount) {
            return laneStarts_[orientedLane];
        }
        MapTrafficPose pose = laneEnds_[orientedLane - laneCount];
        pose.headingRadians += std::numbers::pi;
        return pose;
    };
    const auto orientedEnd = [&](std::size_t orientedLane) {
        if (orientedLane < laneCount) {
            return laneEnds_[orientedLane];
        }
        MapTrafficPose pose = laneStarts_[orientedLane - laneCount];
        pose.headingRadians += std::numbers::pi;
        return pose;
    };
    std::map<Cell, std::vector<std::size_t>> timetableStarts;
    timetableNext_.resize(laneCount * 2);
    for (std::size_t orientedLane = 0; orientedLane < laneCount * 2; ++orientedLane) {
        timetableStarts[cellFor(orientedStart(orientedLane).position)].push_back(orientedLane);
    }
    timetableStartCells_ = timetableStarts;
    for (std::size_t orientedLane = 0; orientedLane < laneCount * 2; ++orientedLane) {
        const MapTrafficPose end = orientedEnd(orientedLane);
        const Cell cell = cellFor(end.position);
        for (long long x = -1; x <= 1; ++x) {
            for (long long y = -1; y <= 1; ++y) {
                const auto bucket = timetableStarts.find({cell.first + x, cell.second + y});
                if (bucket == timetableStarts.end()) {
                    continue;
                }
                for (const std::size_t candidate : bucket->second) {
                    const MapTrafficPose start = orientedStart(candidate);
                    const double horizontal = std::hypot(end.position[0] - start.position[0],
                                                         end.position[1] - start.position[1]);
                    if (horizontal > tolerance ||
                        std::abs(end.position[2] - start.position[2]) > tolerance ||
                        std::cos(end.headingRadians - start.headingRadians) < -0.01) {
                        continue;
                    }
                    timetableNext_[orientedLane].push_back(candidate);
                }
            }
        }
        std::stable_sort(timetableNext_[orientedLane].begin(), timetableNext_[orientedLane].end(),
                         [&](std::size_t a, std::size_t b) {
                             return std::cos(end.headingRadians - orientedStart(a).headingRadians) >
                                    std::cos(end.headingRadians - orientedStart(b).headingRadians);
                         });
    }
    // Report open ends that nearly meet an aligned lane start. These usually indicate
    // authoring gaps or height mismatches rather than intentional dead ends.
    constexpr double nearMissMeters = 3.0;
    stats_ = {segments_.size(), 0, 0};
    nearMissByLane_.assign(segments_.size(), false);
    for (std::size_t index = 0; index < segments_.size(); ++index) {
        if (!next_[index].empty()) {
            continue;
        }
        ++stats_.deadEnds;
        const auto& end = laneEnds_[index];
        const Cell cell = cellFor(end.position);
        bool hasNearMiss = false;
        constexpr long long searchCells = static_cast<long long>(nearMissMeters / tolerance) + 1;
        for (long long x = -searchCells; x <= searchCells && !hasNearMiss; ++x) {
            for (long long y = -searchCells; y <= searchCells && !hasNearMiss; ++y) {
                const auto bucket = laneStartCells_.find({cell.first + x, cell.second + y});
                if (bucket == laneStartCells_.end()) {
                    continue;
                }
                for (const std::size_t candidate : bucket->second) {
                    const auto& start = laneStarts_[candidate];
                    if (candidate != index &&
                        std::hypot(end.position[0] - start.position[0],
                                   end.position[1] - start.position[1]) <= nearMissMeters &&
                        std::abs(end.position[2] - start.position[2]) <= nearMissMeters &&
                        std::cos(end.headingRadians - start.headingRadians) > 0.5) {
                        hasNearMiss = true;
                        break;
                    }
                }
            }
        }
        if (hasNearMiss) {
            nearMissByLane_[index] = true;
            ++stats_.nearMissDeadEnds;
        }
    }
    for (const auto& [splineId, indexes] : lanesBySpline_) {
        for (std::size_t laneSelector = 0; laneSelector < indexes.size(); ++laneSelector) {
            const std::size_t index = indexes[laneSelector];
            if (!next_[index].empty()) {
                spawnLanes_.push_back({splineId, laneSelector});
            }
        }
    }
    std::sort(spawnLanes_.begin(), spawnLanes_.end(), [](const auto& a, const auto& b) {
        return std::pair{a.splineId, a.laneSelector} < std::pair{b.splineId, b.laneSelector};
    });
    detectRoundaboutLanes(segments_, lengths_, next_, laneStarts_, laneEnds_);
    finalizedSegmentCount_ = segments_.size();
    finalized_ = true;
}

void MapTrafficLaneNetwork::finalizeAppendedSegments() {
    constexpr double tolerance = 0.5;
    constexpr double nearMissMeters = 3.0;
    constexpr long long nearMissSearchCells =
        static_cast<long long>(nearMissMeters / tolerance) + 1;
    const auto cellFor = [](const std::array<double, 3>& position) -> Cell {
        return {static_cast<long long>(std::floor(position[0] / tolerance)),
                static_cast<long long>(std::floor(position[1] / tolerance))};
    };
    const std::size_t firstNewSegment = finalizedSegmentCount_;
    const std::size_t segmentCount = segments_.size();
    const std::size_t orientedLaneCount = segmentCount * 2;
    next_.resize(segmentCount);
    incoming_.resize(segmentCount, 0);
    timetableNext_.assign(orientedLaneCount, {});
    std::vector<bool> touchedOutgoing(segmentCount, false);
    std::vector<bool> touchedTimetableOutgoing(orientedLaneCount, false);

    for (std::size_t index = firstNewSegment; index < segmentCount; ++index) {
        MapTrafficRoute single;
        single.segments.push_back(segments_[index]);
        single.totalLength = lengths_[index];
        single.cumulativeEndDistances.push_back(single.totalLength);
        const auto start = sampleMapTrafficRoute(single, 0.0, 0.0);
        const auto end = sampleMapTrafficRoute(single, single.totalLength, 0.0);
        if (!start || !end) {
            throw std::runtime_error(trafficInputError(
                "Cannot sample traffic lane endpoints", "segmentIndex=", index,
                "totalLength=", single.totalLength, "startSampled=", start.has_value(),
                "endSampled=", end.has_value()));
        }
        laneStarts_.push_back(*start);
        laneEnds_.push_back(*end);
        double maximumCurvature = 0.0;
        for (double distance = 0.0; distance < single.totalLength; distance += 1.0) {
            const double endDistance = std::min(distance + 2.0, single.totalLength);
            const auto from = sampleMapTrafficRoute(single, distance, 0.0);
            const auto to = sampleMapTrafficRoute(single, endDistance, 0.0);
            const double span = std::hypot(to->position[0] - from->position[0],
                                           to->position[1] - from->position[1]);
            if (span > 1.0e-6) {
                maximumCurvature =
                    std::max(maximumCurvature,
                             std::abs(std::remainder(to->headingRadians - from->headingRadians,
                                                     2.0 * std::numbers::pi)) /
                                 span);
            }
        }
        maximumCurvatures_.push_back(maximumCurvature);
        laneStartCells_[cellFor(start->position)].push_back(index);
        laneEndCells_[cellFor(end->position)].push_back(index);
        if (segments_[index].spline.placement.splineId != 0) {
            lanesBySpline_[segments_[index].spline.placement.splineId].push_back(index);
        }
    }

    const auto addConnection = [&](std::size_t from, std::size_t to) {
        const MapTrafficPose& end = laneEnds_[from];
        const MapTrafficPose& start = laneStarts_[to];
        const double horizontal =
            std::hypot(end.position[0] - start.position[0], end.position[1] - start.position[1]);
        if ((from == to &&
             (horizontal > 1.0e-6 || std::abs(end.position[2] - start.position[2]) > 1.0e-6)) ||
            horizontal > tolerance || std::abs(end.position[2] - start.position[2]) > tolerance ||
            std::cos(end.headingRadians - start.headingRadians) < -0.01) {
            return;
        }
        next_[from].push_back(to);
        ++incoming_[to];
        touchedOutgoing[from] = true;
    };
    const auto forNearbyCells = [](const Cell& cell, long long radius, const auto& callback) {
        for (long long x = -radius; x <= radius; ++x) {
            for (long long y = -radius; y <= radius; ++y) {
                callback(Cell{cell.first + x, cell.second + y});
            }
        }
    };
    for (std::size_t from = firstNewSegment; from < segmentCount; ++from) {
        forNearbyCells(cellFor(laneEnds_[from].position), 1, [&](const Cell& cell) {
            const auto bucket = laneStartCells_.find(cell);
            if (bucket == laneStartCells_.end()) {
                return;
            }
            for (const std::size_t to : bucket->second) {
                addConnection(from, to);
            }
        });
    }
    for (std::size_t to = firstNewSegment; to < segmentCount; ++to) {
        forNearbyCells(cellFor(laneStarts_[to].position), 1, [&](const Cell& cell) {
            const auto bucket = laneEndCells_.find(cell);
            if (bucket == laneEndCells_.end()) {
                return;
            }
            for (const std::size_t from : bucket->second) {
                if (from < firstNewSegment) {
                    addConnection(from, to);
                }
            }
        });
    }
    for (std::size_t from = 0; from < segmentCount; ++from) {
        if (!touchedOutgoing[from]) {
            continue;
        }
        const MapTrafficPose& end = laneEnds_[from];
        std::stable_sort(
            next_[from].begin(), next_[from].end(), [&](std::size_t first, std::size_t second) {
                return std::cos(end.headingRadians - laneStarts_[first].headingRadians) >
                       std::cos(end.headingRadians - laneStarts_[second].headingRadians);
            });
    }

    const auto orientedStart = [&](std::size_t orientedLane) {
        if (orientedLane < segmentCount) {
            return laneStarts_[orientedLane];
        }
        MapTrafficPose pose = laneEnds_[orientedLane - segmentCount];
        pose.headingRadians += std::numbers::pi;
        return pose;
    };
    const auto orientedEnd = [&](std::size_t orientedLane) {
        if (orientedLane < segmentCount) {
            return laneEnds_[orientedLane];
        }
        MapTrafficPose pose = laneStarts_[orientedLane - segmentCount];
        pose.headingRadians += std::numbers::pi;
        return pose;
    };
    timetableStartCells_.clear();
    for (std::size_t orientedLane = 0; orientedLane < orientedLaneCount; ++orientedLane) {
        timetableStartCells_[cellFor(orientedStart(orientedLane).position)].push_back(orientedLane);
    }
    const auto addTimetableConnection = [&](std::size_t from, std::size_t to) {
        const MapTrafficPose end = orientedEnd(from);
        const MapTrafficPose start = orientedStart(to);
        const double horizontal =
            std::hypot(end.position[0] - start.position[0], end.position[1] - start.position[1]);
        if (horizontal > tolerance || std::abs(end.position[2] - start.position[2]) > tolerance ||
            std::cos(end.headingRadians - start.headingRadians) < -0.01) {
            return;
        }
        timetableNext_[from].push_back(to);
        touchedTimetableOutgoing[from] = true;
    };
    for (std::size_t from = 0; from < orientedLaneCount; ++from) {
        const MapTrafficPose end = orientedEnd(from);
        forNearbyCells(cellFor(end.position), 1, [&](const Cell& cell) {
            const auto bucket = timetableStartCells_.find(cell);
            if (bucket == timetableStartCells_.end()) {
                return;
            }
            for (const std::size_t to : bucket->second) {
                addTimetableConnection(from, to);
            }
        });
    }
    for (std::size_t from = 0; from < orientedLaneCount; ++from) {
        if (!touchedTimetableOutgoing[from]) {
            continue;
        }
        const MapTrafficPose end = orientedEnd(from);
        std::stable_sort(
            timetableNext_[from].begin(), timetableNext_[from].end(),
            [&](std::size_t first, std::size_t second) {
                return std::cos(end.headingRadians - orientedStart(first).headingRadians) >
                       std::cos(end.headingRadians - orientedStart(second).headingRadians);
            });
    }

    std::vector<bool> nearMissCandidates(segmentCount, false);
    for (std::size_t index = firstNewSegment; index < segmentCount; ++index) {
        nearMissCandidates[index] = true;
        forNearbyCells(cellFor(laneStarts_[index].position), nearMissSearchCells,
                       [&](const Cell& cell) {
                           const auto bucket = laneEndCells_.find(cell);
                           if (bucket == laneEndCells_.end()) {
                               return;
                           }
                           for (const std::size_t from : bucket->second) {
                               if (from < firstNewSegment) {
                                   nearMissCandidates[from] = true;
                               }
                           }
                       });
    }
    for (std::size_t index = 0; index < segmentCount; ++index) {
        if (touchedOutgoing[index]) {
            nearMissCandidates[index] = true;
        }
    }
    nearMissByLane_.resize(segmentCount, false);
    for (std::size_t index = 0; index < segmentCount; ++index) {
        if (!nearMissCandidates[index]) {
            continue;
        }
        nearMissByLane_[index] = false;
        if (!next_[index].empty()) {
            continue;
        }
        const MapTrafficPose& end = laneEnds_[index];
        forNearbyCells(cellFor(end.position), nearMissSearchCells, [&](const Cell& cell) {
            if (nearMissByLane_[index]) {
                return;
            }
            const auto bucket = laneStartCells_.find(cell);
            if (bucket == laneStartCells_.end()) {
                return;
            }
            for (const std::size_t candidate : bucket->second) {
                const MapTrafficPose& start = laneStarts_[candidate];
                if (candidate != index &&
                    std::hypot(end.position[0] - start.position[0],
                               end.position[1] - start.position[1]) <= nearMissMeters &&
                    std::abs(end.position[2] - start.position[2]) <= nearMissMeters &&
                    std::cos(end.headingRadians - start.headingRadians) > 0.5) {
                    nearMissByLane_[index] = true;
                    break;
                }
            }
        });
    }
    stats_ = {segmentCount, 0, 0};
    for (std::size_t index = 0; index < segmentCount; ++index) {
        if (next_[index].empty()) {
            ++stats_.deadEnds;
            stats_.nearMissDeadEnds += nearMissByLane_[index] ? 1U : 0U;
        }
    }
    spawnLanes_.clear();
    for (const auto& [splineId, indexes] : lanesBySpline_) {
        for (std::size_t laneSelector = 0; laneSelector < indexes.size(); ++laneSelector) {
            const std::size_t index = indexes[laneSelector];
            if (!next_[index].empty()) {
                spawnLanes_.push_back({splineId, laneSelector});
            }
        }
    }
    std::sort(spawnLanes_.begin(), spawnLanes_.end(), [](const auto& a, const auto& b) {
        return std::pair{a.splineId, a.laneSelector} < std::pair{b.splineId, b.laneSelector};
    });
    detectRoundaboutLanes(segments_, lengths_, next_, laneStarts_, laneEnds_);
    finalizedSegmentCount_ = segmentCount;
    finalized_ = true;
}

MapTrafficLaneNetworkStats MapTrafficLaneNetwork::stats() const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before reading stats",
                              "finalized=", finalized_, "segmentCount=", segments_.size()));
    }
    return stats_;
}

std::size_t MapTrafficLaneNetwork::laneCount(int splineId) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before lane lookup",
                              "finalized=", finalized_, "splineId=", splineId));
    }
    const auto lanes = lanesBySpline_.find(splineId);
    return lanes == lanesBySpline_.end() ? 0 : lanes->second.size();
}

std::optional<MapPassengerPedestrianJourney>
MapTrafficLaneNetwork::passengerJourneyNear(const std::vector<int>& splineIds,
                                            const std::array<double, 3>& stopPosition,
                                            std::size_t seed, double maximumDistanceMeters) const {
    return passengerJourney(splineIds, stopPosition, seed, maximumDistanceMeters, std::nullopt, 0.0,
                            0.0);
}

double mapTrafficPedestrianLateralOffset(const MapTrafficRoute& route, std::size_t seed) {
    if (route.segments.empty()) {
        return 0.0;
    }
    double halfWidth = std::numeric_limits<double>::infinity();
    for (const MapTrafficRouteSegment& segment : route.segments) {
        if (!std::isfinite(segment.pathWidthMeters) || segment.pathWidthMeters <= 0.0) {
            return 0.0;
        }
        halfWidth = std::min(halfWidth, segment.pathWidthMeters * 0.5);
    }
    if (!std::isfinite(halfWidth) || halfWidth <= 0.0) {
        return 0.0;
    }
    constexpr std::size_t bucketCount = 1001;
    const std::size_t bucket = (seed * 2654435761ULL + 1013904223ULL) % bucketCount;
    const double position = static_cast<double>(bucket) / static_cast<double>(bucketCount - 1);
    return (position * 2.0 - 1.0) * halfWidth;
}

std::optional<MapPassengerPedestrianJourney> MapTrafficLaneNetwork::passengerJourneyBetween(
    const std::vector<int>& splineIds, const std::array<double, 3>& startPosition,
    const std::array<double, 3>& destinationPosition, std::size_t seed,
    double maximumConnectorMeters, double maximumRouteMeters) const {
    return passengerJourney(splineIds, startPosition, seed, maximumConnectorMeters,
                            destinationPosition, maximumConnectorMeters, maximumRouteMeters);
}

std::optional<MapPassengerPedestrianJourney> MapTrafficLaneNetwork::passengerJourney(
    const std::vector<int>& splineIds, const std::array<double, 3>& startPosition, std::size_t seed,
    double maximumStartDistanceMeters,
    const std::optional<std::array<double, 3>>& destinationPosition, double maximumConnectorMeters,
    double maximumRouteMeters) const {
    if (!finalized_) {
        throw std::logic_error("Pedestrian journey requires a finalized lane network");
    }
    if (!std::isfinite(maximumStartDistanceMeters) || maximumStartDistanceMeters < 0.0 ||
        !std::ranges::all_of(
            startPosition, [](double value) { return std::isfinite(value); }) ||
        (destinationPosition &&
         (!std::ranges::all_of(
              *destinationPosition, [](double value) { return std::isfinite(value); }) ||
          !std::isfinite(maximumConnectorMeters) || maximumConnectorMeters < 0.0 ||
          !std::isfinite(maximumRouteMeters) || maximumRouteMeters <= 0.0))) {
        throw std::invalid_argument("Pedestrian journey position or search radius is invalid");
    }
    struct Candidate {
        int splineId;
        std::size_t laneSelector;
        double distanceAlongLane;
        double distanceToStop;
    };
    std::vector<Candidate> candidates;
    for (const int splineId : splineIds) {
        const auto lanes = lanesBySpline_.find(splineId);
        if (lanes == lanesBySpline_.end()) {
            continue;
        }
        for (std::size_t selector = 0; selector < lanes->second.size(); ++selector) {
            const auto lane = lanes->second[selector];
            const double length = lengths_[lane];
            MapTrafficRoute single;
            single.segments.push_back(segments_[lane]);
            single.cumulativeEndDistances.push_back(length);
            single.totalLength = length;
            double bestDistance = std::numeric_limits<double>::infinity();
            double bestAlong = 0.0;
            const std::size_t samples = std::max<std::size_t>(
                1, static_cast<std::size_t>(std::ceil(length / (destinationPosition ? 1.0 : 2.0))));
            for (std::size_t sample = 0; sample <= samples; ++sample) {
                const double along = length * static_cast<double>(sample) / samples;
                const auto pose = sampleMapTrafficRoute(single, along, 0.0);
                if (!pose) {
                    throw std::runtime_error("Cannot sample a pedestrian lane");
                }
                if (std::abs(pose->position[2] - startPosition[2]) >
                    (destinationPosition ? 0.5 : 2.0)) {
                    continue;
                }
                const double distance = std::hypot(pose->position[0] - startPosition[0],
                                                   pose->position[1] - startPosition[1]);
                if (distance < bestDistance) {
                    bestDistance = distance;
                    bestAlong = along;
                }
            }
            if (bestDistance <= maximumStartDistanceMeters) {
                candidates.push_back({splineId, selector, bestAlong, bestDistance});
            }
        }
    }
    std::ranges::sort(candidates, [](const auto& first, const auto& second) {
        return std::tie(first.distanceToStop, first.splineId, first.laneSelector) <
               std::tie(second.distanceToStop, second.splineId, second.laneSelector);
    });
    std::optional<MapPassengerPedestrianJourney> bestJourney;
    double bestWalkingDistance = std::numeric_limits<double>::infinity();
    for (const auto& candidate : candidates) {
        const std::size_t routeVariantCount = destinationPosition ? 16 : 1;
        for (std::size_t routeVariant = 0; routeVariant < routeVariantCount; ++routeVariant) {
            const std::size_t routeSeed = destinationPosition ? seed + routeVariant : 0;
            auto route = buildRoute(candidate.splineId, candidate.laneSelector, routeSeed);
            if (!route) {
                continue;
            }
            const double lateralOffsetMeters = mapTrafficPedestrianLateralOffset(*route, seed);
            if (!destinationPosition) {
                if (route->totalLength - candidate.distanceAlongLane < 5.0) {
                    continue;
                }
                const double destinationDistance =
                    std::min(route->totalLength - 0.01,
                             candidate.distanceAlongLane + 15.0 + static_cast<double>(seed % 31));
                const auto destination =
                    sampleMapTrafficRoute(*route, destinationDistance, lateralOffsetMeters);
                if (!destination) {
                    throw std::runtime_error("Cannot sample a pedestrian destination");
                }
                return MapPassengerPedestrianJourney{
                    std::make_shared<const MapTrafficRoute>(std::move(*route)),
                    candidate.distanceAlongLane, destinationDistance, destination->position,
                    lateralOffsetMeters};
            }

            const double lastRouteDistance = std::min(
                route->totalLength - 0.01, candidate.distanceAlongLane + maximumRouteMeters);
            if (lastRouteDistance < candidate.distanceAlongLane) {
                continue;
            }
            const auto routeView = std::make_shared<const MapTrafficRoute>(*route);
            const double routeSpan = lastRouteDistance - candidate.distanceAlongLane;
            const std::size_t sampleCount =
                std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(routeSpan / 0.5)));
            for (std::size_t sample = 0; sample <= sampleCount; ++sample) {
                const double destinationDistance =
                    candidate.distanceAlongLane +
                    routeSpan * static_cast<double>(sample) / static_cast<double>(sampleCount);
                const auto destination =
                    sampleMapTrafficRoute(*route, destinationDistance, lateralOffsetMeters);
                if (!destination) {
                    throw std::runtime_error("Cannot sample a pedestrian destination");
                }
                if (std::abs(destination->position[2] - (*destinationPosition)[2]) > 0.5) {
                    continue;
                }
                const double connectorDistance =
                    std::hypot(destination->position[0] - (*destinationPosition)[0],
                               destination->position[1] - (*destinationPosition)[1]);
                if (connectorDistance > maximumConnectorMeters) {
                    continue;
                }
                const double walkingDistance = candidate.distanceToStop + destinationDistance -
                                               candidate.distanceAlongLane + connectorDistance;
                if (walkingDistance < bestWalkingDistance) {
                    bestWalkingDistance = walkingDistance;
                    bestJourney = MapPassengerPedestrianJourney{
                        routeView, candidate.distanceAlongLane, destinationDistance,
                        destination->position, lateralOffsetMeters};
                }
            }
        }
    }
    return bestJourney;
}

std::optional<MapTrafficRoute> MapTrafficLaneNetwork::buildRoute(
    int splineId, std::size_t laneSelector, std::size_t routeSeed, double minimumTurnRadiusMeters,
    MapTrafficVehicleFilter vehicle, const std::vector<int>& requiredSplineSequence,
    const std::vector<std::optional<std::size_t>>& requiredSceneryPathSequence,
    bool stopAtRequiredSequenceEnd, bool allowIntermediarySegmentsBetweenRequired,
    bool allowReverseTraversalForRequired) const {
    if (!finalized_) {
        throw std::logic_error(trafficInputError(
            "Traffic lane network must be finalized before route lookup", "finalized=", finalized_,
            "splineId=", splineId, "laneSelector=", laneSelector, "routeSeed=", routeSeed));
    }
    if (!std::isfinite(minimumTurnRadiusMeters) || minimumTurnRadiusMeters < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Traffic route minimum turn radius is invalid",
                              "minimumTurnRadiusMeters=", minimumTurnRadiusMeters));
    }
    const auto lanes = lanesBySpline_.find(splineId);
    if (lanes == lanesBySpline_.end() || lanes->second.empty()) {
        return std::nullopt;
    }
    std::size_t current = lanes->second[laneSelector % lanes->second.size()];
    if (!requiredSceneryPathSequence.empty() &&
        requiredSceneryPathSequence.size() != requiredSplineSequence.size()) {
        throw std::invalid_argument(trafficInputError(
            "Traffic route path-selector sequence has the wrong size",
            "requiredSceneryPathSequenceSize=", requiredSceneryPathSequence.size(),
            "requiredSplineSequenceSize=", requiredSplineSequence.size()));
    }
    std::vector<int> effectiveRequiredSplineSequence;
    std::vector<std::optional<std::size_t>> effectiveRequiredSceneryPathSequence;
    effectiveRequiredSplineSequence.reserve(requiredSplineSequence.size());
    effectiveRequiredSceneryPathSequence.reserve(requiredSplineSequence.size());
    for (std::size_t index = 0; index < requiredSplineSequence.size(); ++index) {
        const int requiredSplineId = requiredSplineSequence[index];
        const auto requiredLanes = lanesBySpline_.find(requiredSplineId);
        const bool hasSceneryPath =
            requiredLanes != lanesBySpline_.end() &&
            std::any_of(
                requiredLanes->second.begin(), requiredLanes->second.end(),
                [&](std::size_t lane) { return segments_[lane].sceneryPathIndex.has_value(); });
        if (!hasSceneryPath && !effectiveRequiredSplineSequence.empty() &&
            effectiveRequiredSplineSequence.back() == requiredSplineId) {
            continue;
        }
        effectiveRequiredSplineSequence.push_back(requiredSplineId);
        effectiveRequiredSceneryPathSequence.push_back(requiredSceneryPathSequence.empty()
                                                           ? std::nullopt
                                                           : requiredSceneryPathSequence[index]);
    }
    if (!effectiveRequiredSplineSequence.empty() &&
        segments_[current].spline.placement.splineId != effectiveRequiredSplineSequence.front()) {
        return std::nullopt;
    }
    if (!effectiveRequiredSceneryPathSequence.empty() &&
        effectiveRequiredSceneryPathSequence.front().has_value() &&
        segments_[current].sceneryPathIndex.has_value() &&
        segments_[current].sceneryPathIndex != effectiveRequiredSceneryPathSequence.front()) {
        return std::nullopt;
    }
    if (!mapTrafficPathAllowsVehicle(segments_[current].pathRules, vehicle)) {
        return std::nullopt;
    }
    if (minimumTurnRadiusMeters > 0.0 &&
        maximumCurvatures_[current] > 1.05 / minimumTurnRadiusMeters) {
        return std::nullopt;
    }
    MapTrafficRoute route;
    route.startsAtEntryLane = incoming_[current] == 0;
    const auto matchesRequiredLane = [&](std::size_t lane, std::size_t requiredIndex) {
        return requiredIndex < effectiveRequiredSplineSequence.size() &&
               segments_[lane].spline.placement.splineId ==
                   effectiveRequiredSplineSequence[requiredIndex] &&
               (!effectiveRequiredSceneryPathSequence[requiredIndex].has_value() ||
                !segments_[lane].sceneryPathIndex.has_value() ||
                segments_[lane].sceneryPathIndex ==
                    effectiveRequiredSceneryPathSequence[requiredIndex]);
    };
    const auto advanceRequiredIndex = [&](std::size_t lane, std::size_t requiredIndex) {
        while (matchesRequiredLane(lane, requiredIndex)) {
            ++requiredIndex;
        }
        return requiredIndex;
    };
    const auto choicesFor = [&](std::size_t currentLane, std::size_t nextRequiredIndex) {
        std::vector<std::size_t> choices;
        const bool followingRequiredSequence =
            nextRequiredIndex < effectiveRequiredSplineSequence.size();
        const int requiredSplineId =
            followingRequiredSequence ? effectiveRequiredSplineSequence[nextRequiredIndex] : 0;
        const std::optional<std::size_t> requiredPathIndex =
            followingRequiredSequence && !effectiveRequiredSceneryPathSequence.empty()
                ? effectiveRequiredSceneryPathSequence[nextRequiredIndex]
                : std::nullopt;
        std::vector<std::size_t> possibleCandidates = next_[currentLane];
        if (followingRequiredSequence && requiredPathIndex.has_value()) {
            const auto requiredLanes = lanesBySpline_.find(requiredSplineId);
            if (requiredLanes != lanesBySpline_.end()) {
                constexpr double horizontalToleranceMeters = 0.5;
                constexpr double verticalToleranceMeters = 2.5;
                for (const std::size_t candidate : requiredLanes->second) {
                    if (segments_[candidate].sceneryPathIndex != requiredPathIndex ||
                        std::find(possibleCandidates.begin(), possibleCandidates.end(),
                                  candidate) != possibleCandidates.end()) {
                        continue;
                    }
                    const MapTrafficPose& from = laneEnds_[currentLane];
                    const MapTrafficPose& to = laneStarts_[candidate];
                    const double horizontalGap = std::hypot(from.position[0] - to.position[0],
                                                            from.position[1] - to.position[1]);
                    const double verticalGap = std::abs(from.position[2] - to.position[2]);
                    if (horizontalGap <= horizontalToleranceMeters &&
                        verticalGap <= verticalToleranceMeters &&
                        std::cos(from.headingRadians - to.headingRadians) >= -0.01) {
                        possibleCandidates.push_back(candidate);
                    }
                }
            }
        }
        for (const auto candidate : possibleCandidates) {
            if (!allowIntermediarySegmentsBetweenRequired && followingRequiredSequence &&
                segments_[candidate].spline.placement.splineId != requiredSplineId) {
                continue;
            }
            if (allowIntermediarySegmentsBetweenRequired && followingRequiredSequence &&
                segments_[candidate].spline.placement.splineId == requiredSplineId &&
                !matchesRequiredLane(candidate, nextRequiredIndex)) {
                continue;
            }
            if ((!allowIntermediarySegmentsBetweenRequired ||
                 (followingRequiredSequence &&
                  segments_[candidate].spline.placement.splineId == requiredSplineId)) &&
                requiredPathIndex.has_value() &&
                segments_[candidate].sceneryPathIndex.has_value() &&
                segments_[candidate].sceneryPathIndex != requiredPathIndex) {
                continue;
            }
            if (!mapTrafficPathAllowsVehicle(segments_[candidate].pathRules, vehicle)) {
                continue;
            }
            if (minimumTurnRadiusMeters > 0.0) {
                if (maximumCurvatures_[candidate] > 1.05 / minimumTurnRadiusMeters) {
                    continue;
                }
                MapTrafficRoute join;
                join.segments = {segments_[currentLane], segments_[candidate]};
                join.cumulativeEndDistances = {lengths_[currentLane],
                                               lengths_[currentLane] + lengths_[candidate]};
                join.totalLength = join.cumulativeEndDistances.back();
                const MapTrafficRoute subdividedJoin = subdivideMapTrafficRoute(join);
                if (!mapTrafficCurveFitsMinimumTurnRadius(subdividedJoin, lengths_[currentLane],
                                                          minimumTurnRadiusMeters)) {
                    continue;
                }
            }
            choices.push_back(candidate);
        }
        // Seed zero retains straight-first routing for route inspection and timetable matching.
        if (!choices.empty() && routeSeed != 0) {
            // A low-discrepancy sequence avoids lopsided branch counts in small fixed pools.
            std::uint64_t lanePhase =
                0x9e3779b97f4a7c15ULL * (static_cast<std::uint64_t>(currentLane) + 1U);
            lanePhase = (lanePhase ^ (lanePhase >> 30U)) * 0xbf58476d1ce4e5b9ULL;
            lanePhase = (lanePhase ^ (lanePhase >> 27U)) * 0x94d049bb133111ebULL;
            lanePhase ^= lanePhase >> 31U;
            const long double laneOffset =
                static_cast<long double>(lanePhase >> 11U) / 9007199254740992.0L;
            constexpr long double routeSeedStep = 0.61803398874989484820458683436563811772L;
            const long double selectionFraction = std::fmod(
                static_cast<long double>(routeSeed - 1U) * routeSeedStep + laneOffset, 1.0L);
            constexpr double straightHeadingToleranceRadians = std::numbers::pi / 12.0;
            constexpr double straightRouteWeight = 2;
            double maximumDensity = 0.0;
            for (const std::size_t choice : choices) {
                maximumDensity =
                    std::max(maximumDensity,
                             mapTrafficPathDensityForVehicle(segments_[choice].pathRules, vehicle));
            }
            const auto choiceWeight = [&](std::size_t candidate) {
                const double densityWeight =
                    maximumDensity > 0.0
                        ? mapTrafficPathDensityForVehicle(segments_[candidate].pathRules, vehicle) /
                              maximumDensity
                        : 1.0;
                const double headingDifference = std::abs(std::remainder(
                    laneEnds_[currentLane].headingRadians - laneEnds_[candidate].headingRadians,
                    2.0 * std::numbers::pi));
                return densityWeight * (headingDifference <= straightHeadingToleranceRadians
                                            ? straightRouteWeight
                                            : 1.0);
            };
            double totalWeight = 0.0;
            for (const std::size_t choice : choices) {
                totalWeight += choiceWeight(choice);
            }
            double selection =
                static_cast<double>(selectionFraction * static_cast<long double>(totalWeight));
            std::size_t choice = choices.size() - 1;
            for (std::size_t index = 0; index < choices.size(); ++index) {
                const double weight = choiceWeight(choices[index]);
                if (selection < weight) {
                    choice = index;
                    break;
                }
                selection -= weight;
            }
            std::rotate(choices.begin(), choices.begin() + choice, choices.end());
        }
        return choices;
    };
    struct Frame {
        std::size_t lane;
        std::size_t nextRequiredIndex;
        std::vector<std::size_t> choices;
        std::size_t nextChoice = 0;
    };
    struct SearchState {
        std::size_t lane;
        std::size_t nextRequiredIndex;
        bool operator==(const SearchState&) const = default;
    };
    struct SearchStateHash {
        std::size_t operator()(const SearchState& state) const noexcept {
            const std::size_t laneHash = std::hash<std::size_t>{}(state.lane);
            const std::size_t progressHash = std::hash<std::size_t>{}(state.nextRequiredIndex);
            return laneHash ^ (progressHash + 0x9e3779b9U + (laneHash << 6U) + (laneHash >> 2U));
        }
    };
    if (allowIntermediarySegmentsBetweenRequired && !effectiveRequiredSplineSequence.empty()) {
        const std::size_t laneCount = segments_.size();
        const auto baseLaneFor = [&](std::size_t orientedLane) {
            return orientedLane < laneCount ? orientedLane : orientedLane - laneCount;
        };
        const auto orientedSegment = [&](std::size_t orientedLane) {
            MapTrafficRouteSegment segment = segments_[baseLaneFor(orientedLane)];
            if (orientedLane >= laneCount) {
                segment = reverseMapTrafficRouteSegment(std::move(segment),
                                                        lengths_[baseLaneFor(orientedLane)]);
            }
            return segment;
        };
        const auto timetableChoicesFor = [&](const SearchState& state) {
            if (!allowReverseTraversalForRequired) {
                return choicesFor(state.lane, state.nextRequiredIndex);
            }
            std::vector<std::size_t> possibleCandidates = timetableNext_[state.lane];
            if (state.nextRequiredIndex < effectiveRequiredSplineSequence.size() &&
                !effectiveRequiredSceneryPathSequence.empty() &&
                effectiveRequiredSceneryPathSequence[state.nextRequiredIndex].has_value()) {
                const int requiredSplineId =
                    effectiveRequiredSplineSequence[state.nextRequiredIndex];
                const std::optional<std::size_t> requiredPathIndex =
                    effectiveRequiredSceneryPathSequence[state.nextRequiredIndex];
                const auto requiredLanes = lanesBySpline_.find(requiredSplineId);
                if (requiredLanes != lanesBySpline_.end()) {
                    const auto directedStart = [&](std::size_t orientedLane) {
                        if (orientedLane < laneCount) {
                            return laneStarts_[orientedLane];
                        }
                        MapTrafficPose pose = laneEnds_[orientedLane - laneCount];
                        pose.headingRadians += std::numbers::pi;
                        return pose;
                    };
                    const auto directedEnd = [&](std::size_t orientedLane) {
                        if (orientedLane < laneCount) {
                            return laneEnds_[orientedLane];
                        }
                        MapTrafficPose pose = laneStarts_[orientedLane - laneCount];
                        pose.headingRadians += std::numbers::pi;
                        return pose;
                    };
                    const MapTrafficPose from = directedEnd(state.lane);
                    for (const std::size_t requiredLane : requiredLanes->second) {
                        if (segments_[requiredLane].sceneryPathIndex != requiredPathIndex) {
                            continue;
                        }
                        for (const std::size_t candidate :
                             {requiredLane, requiredLane + laneCount}) {
                            if (std::find(possibleCandidates.begin(), possibleCandidates.end(),
                                          candidate) != possibleCandidates.end()) {
                                continue;
                            }
                            const MapTrafficPose to = directedStart(candidate);
                            if (std::hypot(from.position[0] - to.position[0],
                                           from.position[1] - to.position[1]) <= 0.5 &&
                                std::abs(from.position[2] - to.position[2]) <= 2.5 &&
                                std::cos(from.headingRadians - to.headingRadians) >= -0.01) {
                                possibleCandidates.push_back(candidate);
                            }
                        }
                    }
                }
            }
            std::vector<std::size_t> choices;
            for (const std::size_t candidate : possibleCandidates) {
                const std::size_t candidateLane = baseLaneFor(candidate);
                const int candidateSplineId = segments_[candidateLane].spline.placement.splineId;
                if (state.nextRequiredIndex < effectiveRequiredSplineSequence.size() &&
                    candidateSplineId == effectiveRequiredSplineSequence[state.nextRequiredIndex] &&
                    !matchesRequiredLane(candidateLane, state.nextRequiredIndex)) {
                    continue;
                }
                if (!mapTrafficPathAllowsVehicle(segments_[candidateLane].pathRules, vehicle)) {
                    continue;
                }
                if (minimumTurnRadiusMeters > 0.0) {
                    if (maximumCurvatures_[candidateLane] > 1.05 / minimumTurnRadiusMeters) {
                        continue;
                    }
                    MapTrafficRoute join;
                    join.segments = {orientedSegment(state.lane), orientedSegment(candidate)};
                    join.cumulativeEndDistances = {lengths_[baseLaneFor(state.lane)],
                                                   lengths_[baseLaneFor(state.lane)] +
                                                       lengths_[candidateLane]};
                    join.totalLength = join.cumulativeEndDistances.back();
                    if (!mapTrafficCurveFitsMinimumTurnRadius(subdivideMapTrafficRoute(join),
                                                              lengths_[baseLaneFor(state.lane)],
                                                              minimumTurnRadiusMeters)) {
                        continue;
                    }
                }
                choices.push_back(candidate);
            }
            return choices;
        };
        const SearchState startState{current, advanceRequiredIndex(current, 0)};
        std::queue<SearchState> pending;
        std::unordered_map<SearchState, SearchState, SearchStateHash> predecessors;
        pending.push(startState);
        predecessors.emplace(startState, startState);
        std::optional<SearchState> completedState;
        while (!pending.empty()) {
            const SearchState state = pending.front();
            pending.pop();
            if (state.nextRequiredIndex >= effectiveRequiredSplineSequence.size()) {
                completedState = state;
                break;
            }
            for (const std::size_t candidate : timetableChoicesFor(state)) {
                const std::size_t candidateLane = baseLaneFor(candidate);
                const std::size_t nextRequiredIndex =
                    advanceRequiredIndex(candidateLane, state.nextRequiredIndex);
                const SearchState nextState{candidate, nextRequiredIndex};
                if (predecessors.contains(nextState)) {
                    continue;
                }
                predecessors.emplace(nextState, state);
                pending.push(nextState);
            }
        }
        if (!completedState.has_value()) {
            return std::nullopt;
        }
        std::vector<std::size_t> routeLaneIndexes;
        for (SearchState state = *completedState;; state = predecessors.at(state)) {
            routeLaneIndexes.push_back(state.lane);
            if (state == startState) {
                break;
            }
        }
        std::reverse(routeLaneIndexes.begin(), routeLaneIndexes.end());
        for (const std::size_t orientedLane : routeLaneIndexes) {
            const std::size_t lane = baseLaneFor(orientedLane);
            MapTrafficRouteSegment segment = orientedSegment(orientedLane);
            if (!route.segments.empty() && !route.segments.back().points.empty() &&
                !segment.points.empty()) {
                const std::array<double, 3>& previousEnd = route.segments.back().points.back();
                std::array<double, 3>& currentStart = segment.points.front();
                const double horizontalGap =
                    std::hypot(previousEnd[0] - currentStart[0], previousEnd[1] - currentStart[1]);
                const double verticalGap = std::abs(previousEnd[2] - currentStart[2]);
                if (horizontalGap <= 0.5 && verticalGap <= 2.5) {
                    const double verticalOffset = previousEnd[2] - currentStart[2];
                    for (auto& point : segment.points) {
                        point[2] += verticalOffset;
                    }
                    segment.points.front() = previousEnd;
                }
            }
            route.segments.push_back(std::move(segment));
            route.totalLength += lengths_[lane];
            route.cumulativeEndDistances.push_back(route.totalLength);
        }
        return route;
    }
    std::vector<Frame> stack;
    std::unordered_map<std::size_t, double> visitedLanes;
    std::unordered_set<std::size_t> blockedLanes;
    std::unordered_map<SearchState, double, SearchStateHash> visitedStates;
    std::unordered_set<SearchState, SearchStateHash> blockedStates;
    const auto append = [&](std::size_t lane, std::size_t nextRequiredIndex) {
        const double laneStartDistance = route.totalLength;
        MapTrafficRouteSegment segment = segments_[lane];
        if (!effectiveRequiredSplineSequence.empty() && !route.segments.empty() &&
            !route.segments.back().points.empty() && !segment.points.empty()) {
            const std::array<double, 3>& previousEnd = route.segments.back().points.back();
            std::array<double, 3>& currentStart = segment.points.front();
            const double horizontalGap =
                std::hypot(previousEnd[0] - currentStart[0], previousEnd[1] - currentStart[1]);
            const double verticalGap = std::abs(previousEnd[2] - currentStart[2]);
            if (horizontalGap <= 0.5 && verticalGap <= 2.5) {
                const double verticalOffset = previousEnd[2] - currentStart[2];
                for (auto& point : segment.points) {
                    point[2] += verticalOffset;
                }
                segment.points.front() = previousEnd;
            }
        }
        route.segments.push_back(std::move(segment));
        route.totalLength += lengths_[lane];
        route.cumulativeEndDistances.push_back(route.totalLength);
        nextRequiredIndex = advanceRequiredIndex(lane, nextRequiredIndex);
        const SearchState state{lane, nextRequiredIndex};
        if (allowIntermediarySegmentsBetweenRequired) {
            visitedStates.emplace(state, laneStartDistance);
        } else {
            visitedLanes.emplace(lane, laneStartDistance);
        }
        stack.push_back({lane, nextRequiredIndex, choicesFor(lane, nextRequiredIndex)});
    };
    append(current, 0);
    while (!stack.empty()) {
        if (stopAtRequiredSequenceEnd && !effectiveRequiredSplineSequence.empty() &&
            stack.back().nextRequiredIndex >= effectiveRequiredSplineSequence.size()) {
            return route;
        }
        auto& frame = stack.back();
        if (next_[frame.lane].empty() &&
            (effectiveRequiredSplineSequence.empty() ||
             frame.nextRequiredIndex >= effectiveRequiredSplineSequence.size())) {
            return route;
        }
        if (frame.nextChoice == frame.choices.size()) {
            // Do not invent an exit where geometry continues but the vehicle cannot turn.
            const SearchState state{frame.lane, frame.nextRequiredIndex};
            if (allowIntermediarySegmentsBetweenRequired) {
                blockedStates.insert(state);
                visitedStates.erase(state);
            } else {
                blockedLanes.insert(frame.lane);
                visitedLanes.erase(frame.lane);
            }
            stack.pop_back();
            route.segments.pop_back();
            route.cumulativeEndDistances.pop_back();
            route.totalLength =
                route.cumulativeEndDistances.empty() ? 0.0 : route.cumulativeEndDistances.back();
            continue;
        }
        current = frame.choices[frame.nextChoice++];
        const std::size_t candidateRequiredIndex =
            advanceRequiredIndex(current, frame.nextRequiredIndex);
        const SearchState candidateState{current, candidateRequiredIndex};
        if (allowIntermediarySegmentsBetweenRequired) {
            if (blockedStates.contains(candidateState)) {
                continue;
            }
            const auto visitedState = visitedStates.find(candidateState);
            if (visitedState != visitedStates.end()) {
                if (!effectiveRequiredSplineSequence.empty() &&
                    candidateRequiredIndex < effectiveRequiredSplineSequence.size()) {
                    continue;
                }
                route.loopStartDistance = visitedState->second;
                route.closed = *route.loopStartDistance == 0.0;
                return route;
            }
        } else {
            if (blockedLanes.contains(current)) {
                continue;
            }
            const auto visitedLane = visitedLanes.find(current);
            if (visitedLane != visitedLanes.end()) {
                if (!effectiveRequiredSplineSequence.empty() &&
                    route.segments.size() < effectiveRequiredSplineSequence.size()) {
                    continue;
                }
                route.loopStartDistance = visitedLane->second;
                route.closed = *route.loopStartDistance == 0.0;
                return route;
            }
        }
        append(current, frame.nextRequiredIndex);
    }
    return std::nullopt;
}

std::vector<MapTrafficLaneStart> MapTrafficLaneNetwork::entryLanes() const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before entry lookup",
                              "finalized=", finalized_));
    }
    std::vector<MapTrafficLaneStart> entries;
    for (const auto& [splineId, lanes] : lanesBySpline_) {
        for (std::size_t lane = 0; lane < lanes.size(); ++lane) {
            if (incoming_[lanes[lane]] == 0 && !next_[lanes[lane]].empty()) {
                entries.push_back({splineId, lane});
            }
        }
    }
    std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) {
        return std::pair{a.splineId, a.laneSelector} < std::pair{b.splineId, b.laneSelector};
    });
    return entries;
}

std::vector<MapTrafficLaneStart>
MapTrafficLaneNetwork::lanesForTimetableEntry(int splineId,
                                              std::optional<std::size_t> sceneryPathIndex) const {
    if (!finalized_) {
        throw std::logic_error(trafficInputError(
            "Traffic lane network must be finalized before lane lookup", "finalized=", finalized_,
            "splineId=", splineId, "hasSceneryPathIndex=", sceneryPathIndex.has_value(),
            "sceneryPathIndex=", sceneryPathIndex.value_or(0)));
    }
    const auto lanes = lanesBySpline_.find(splineId);
    if (lanes == lanesBySpline_.end()) {
        return {};
    }
    std::vector<MapTrafficLaneStart> starts;
    starts.reserve(lanes->second.size());
    for (std::size_t selector = 0; selector < lanes->second.size(); ++selector) {
        const MapTrafficRouteSegment& segment = segments_[lanes->second[selector]];
        if (sceneryPathIndex.has_value() && segment.sceneryPathIndex.has_value() &&
            segment.sceneryPathIndex != sceneryPathIndex) {
            continue;
        }
        starts.push_back({splineId, selector});
    }
    return starts;
}

std::optional<MapTrafficPose> MapTrafficLaneNetwork::timetableStopPose(int splineId,
                                                                       std::size_t pathIndex,
                                                                       double offsetMeters) const {
    if (!std::isfinite(offsetMeters) || offsetMeters < 0.0) {
        throw std::invalid_argument("Timetable stop offset must be finite and non-negative");
    }
    const auto starts = lanesForTimetableEntry(splineId, pathIndex);
    const auto lanes = lanesBySpline_.find(splineId);
    if (lanes == lanesBySpline_.end()) {
        return std::nullopt;
    }
    for (const auto& start : starts) {
        const std::size_t index = lanes->second[start.laneSelector];
        MapTrafficRoute route;
        route.segments.push_back(segments_[index]);
        route.totalLength = lengths_[index];
        route.cumulativeEndDistances.push_back(route.totalLength);
        const auto& segment = route.segments.front();
        const double splineEnd =
            segment.reversed ? segment.spline.placement.length : route.totalLength;
        const double sampleOffset =
            offsetMeters > splineEnd && offsetMeters - splineEnd <= 0.01 ? splineEnd : offsetMeters;
        const auto position =
            mapTrafficRoutePositionOnSpline(route, splineId, pathIndex, sampleOffset);
        if (position) {
            return sampleMapTrafficRoute(route, position->distanceMeters, 0.0);
        }
    }
    return std::nullopt;
}

std::optional<MapTrafficLaneConnectionGap> MapTrafficLaneNetwork::nearestConnectionGap(
    int fromSplineId, std::optional<std::size_t> fromPathIndex, int toSplineId,
    std::optional<std::size_t> toPathIndex) const {
    if (!finalized_) {
        throw std::logic_error(trafficInputError(
            "Traffic lane network must be finalized before lane lookup", "finalized=", finalized_,
            "fromSplineId=", fromSplineId, "toSplineId=", toSplineId, "hasFromPathIndex=",
            fromPathIndex.has_value(), "fromPathIndex=", fromPathIndex.value_or(0),
            "hasToPathIndex=", toPathIndex.has_value(), "toPathIndex=", toPathIndex.value_or(0)));
    }
    const auto fromLanes = lanesBySpline_.find(fromSplineId);
    const auto toLanes = lanesBySpline_.find(toSplineId);
    if (fromLanes == lanesBySpline_.end() || toLanes == lanesBySpline_.end()) {
        return std::nullopt;
    }
    std::optional<MapTrafficLaneConnectionGap> nearest;
    double nearestDistanceSquared = std::numeric_limits<double>::infinity();
    for (const std::size_t fromLane : fromLanes->second) {
        if (fromPathIndex.has_value() && segments_[fromLane].sceneryPathIndex.has_value() &&
            segments_[fromLane].sceneryPathIndex != fromPathIndex) {
            continue;
        }
        for (const std::size_t toLane : toLanes->second) {
            if (toPathIndex.has_value() && segments_[toLane].sceneryPathIndex.has_value() &&
                segments_[toLane].sceneryPathIndex != toPathIndex) {
                continue;
            }
            const MapTrafficPose& from = laneEnds_[fromLane];
            const MapTrafficPose& to = laneStarts_[toLane];
            const double horizontal =
                std::hypot(from.position[0] - to.position[0], from.position[1] - to.position[1]);
            const double vertical = std::abs(from.position[2] - to.position[2]);
            const double distanceSquared = horizontal * horizontal + vertical * vertical;
            if (distanceSquared < nearestDistanceSquared) {
                nearestDistanceSquared = distanceSquared;
                nearest = MapTrafficLaneConnectionGap{
                    horizontal, vertical, std::cos(from.headingRadians - to.headingRadians)};
            }
        }
    }
    return nearest;
}

std::optional<MapTrafficLaneStart>
MapTrafficLaneNetwork::selectEntryLane(MapTrafficVehicleFilter vehicle,
                                       std::size_t selectionSeed) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before entry lookup",
                              "finalized=", finalized_, "selectionSeed=", selectionSeed));
    }
    if (selectionSeed == 0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic entry selection seed must be nonzero", "selectionSeed=", selectionSeed));
    }
    return selectLane(vehicle, selectionSeed, entryLanes());
}

std::vector<MapTrafficLaneStart> MapTrafficLaneNetwork::spawnLanes() const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before spawn lookup",
                              "finalized=", finalized_));
    }
    return spawnLanes_;
}

std::optional<MapTrafficLaneStart>
MapTrafficLaneNetwork::selectSpawnLane(MapTrafficVehicleFilter vehicle,
                                       std::size_t selectionSeed) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before spawn lookup",
                              "finalized=", finalized_, "selectionSeed=", selectionSeed));
    }
    if (selectionSeed == 0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic spawn selection seed must be nonzero", "selectionSeed=", selectionSeed));
    }
    const auto& cache = spawnLaneSelectionCache_;

    const SpawnLaneFilterKey key =
        std::make_tuple(vehicle.vehicleType, vehicle.unscheduledGroupIndex, vehicle.scheduled,
                        vehicle.trafficRuleGroupIndex);
    std::shared_ptr<const SpawnLaneSelection> selection;
    {
        std::lock_guard<std::mutex> lock(cache->mutex);
        auto found = cache->selections.find(key);
        if (found == cache->selections.end()) {
            auto filtered = std::make_shared<SpawnLaneSelection>();
            std::vector<std::pair<std::size_t, double>> eligible;
            eligible.reserve(spawnLanes_.size());
            double maximumDensity = 0.0;
            for (std::size_t laneIndex = 0; laneIndex < spawnLanes_.size(); ++laneIndex) {
                const MapTrafficLaneStart& entry = spawnLanes_[laneIndex];
                const auto laneGroup = lanesBySpline_.find(entry.splineId);
                if (laneGroup == lanesBySpline_.end() || laneGroup->second.empty()) {
                    continue;
                }
                const MapTrafficRouteSegment& segment =
                    segments_[laneGroup->second[entry.laneSelector % laneGroup->second.size()]];
                const double density = mapTrafficPathDensityForVehicle(segment.pathRules, vehicle);
                if (!mapTrafficPathAllowsVehicle(segment.pathRules, vehicle)) {
                    continue;
                }
                maximumDensity = std::max(maximumDensity, density);
                eligible.emplace_back(laneIndex, density);
            }
            filtered->candidates.reserve(eligible.size());
            for (const auto& [laneIndex, density] : eligible) {
                const double weight = density / maximumDensity;
                filtered->totalWeight += weight;
                filtered->candidates.push_back({laneIndex, weight});
            }
            if (cache->selections.size() >= 128) {
                cache->selections.clear();
            }
            found = cache->selections.emplace(key, std::move(filtered)).first;
        }
        selection = found->second;
    }
    if (selection->candidates.empty()) {
        return std::nullopt;
    }

    std::uint64_t mixedSeed = static_cast<std::uint64_t>(selectionSeed);
    mixedSeed += 0x9e3779b97f4a7c15ULL;
    mixedSeed = (mixedSeed ^ (mixedSeed >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    mixedSeed = (mixedSeed ^ (mixedSeed >> 27U)) * 0x94d049bb133111ebULL;
    mixedSeed ^= mixedSeed >> 31U;
    double weightedSelection =
        static_cast<double>(static_cast<long double>(mixedSeed) /
                            static_cast<long double>(std::numeric_limits<std::uint64_t>::max()) *
                            static_cast<long double>(selection->totalWeight));
    for (const WeightedSpawnLane& candidate : selection->candidates) {
        if (weightedSelection < candidate.weight) {
            return spawnLanes_[candidate.laneIndex];
        }
        weightedSelection -= candidate.weight;
    }
    return spawnLanes_[selection->candidates.back().laneIndex];
}

std::optional<MapTrafficLaneStart> MapTrafficLaneNetwork::selectSpawnLaneInTiles(
    MapTrafficVehicleFilter vehicle, std::size_t selectionSeed,
    const std::vector<std::pair<int, int>>& activeTiles) const {
    if (!finalized_) {
        throw std::logic_error("Traffic lane network must be finalized before spawn lookup");
    }
    if (selectionSeed == 0) {
        throw std::invalid_argument("Traffic spawn selection seed must be nonzero");
    }
    std::vector<MapTrafficLaneStart> candidates;
    for (const MapTrafficLaneStart& entry : spawnLanes_) {
        const auto& lanes = lanesBySpline_.at(entry.splineId);
        const std::size_t laneIndex = lanes[entry.laneSelector];
        const auto& segment = segments_[laneIndex];
        const double tileSize = segment.spline.coordinates.tileSize;
        const auto& start = laneStarts_[laneIndex].position;
        if (std::any_of(activeTiles.begin(), activeTiles.end(), [&](const auto& tile) {
                if (tile.first == segment.spline.tileX && tile.second == segment.spline.tileY) {
                    return true;
                }
                const double minX = static_cast<double>(tile.first) * tileSize;
                const double minY = static_cast<double>(tile.second) * tileSize;
                const double dx = std::max({minX - start[0], 0.0, start[0] - minX - tileSize});
                const double dy = std::max({minY - start[1], 0.0, start[1] - minY - tileSize});
                return std::hypot(dx, dy) <= lengths_[laneIndex] + 0.01;
            })) {
            candidates.push_back(entry);
        }
    }
    return selectLane(vehicle, selectionSeed, candidates);
}

std::optional<MapTrafficLaneStart>
MapTrafficLaneNetwork::selectLane(MapTrafficVehicleFilter vehicle, std::size_t selectionSeed,
                                  const std::vector<MapTrafficLaneStart>& laneStarts) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before lane selection",
                              "finalized=", finalized_, "selectionSeed=", selectionSeed,
                              "laneStartCount=", laneStarts.size()));
    }
    struct WeightedEntry {
        MapTrafficLaneStart entry;
        double density;
    };
    std::vector<WeightedEntry> candidates;
    double maximumDensity = 0.0;
    for (const MapTrafficLaneStart& entry : laneStarts) {
        const auto laneGroup = lanesBySpline_.find(entry.splineId);
        if (laneGroup == lanesBySpline_.end() || laneGroup->second.empty()) {
            continue;
        }
        const MapTrafficRouteSegment& segment =
            segments_[laneGroup->second[entry.laneSelector % laneGroup->second.size()]];
        const double density = mapTrafficPathDensityForVehicle(segment.pathRules, vehicle);
        if (!mapTrafficPathAllowsVehicle(segment.pathRules, vehicle)) {
            continue;
        }
        maximumDensity = std::max(maximumDensity, density);
        candidates.push_back({entry, density});
    }
    if (candidates.empty()) {
        return std::nullopt;
    }
    double totalWeight = 0.0;
    for (const WeightedEntry& candidate : candidates) {
        totalWeight += candidate.density / maximumDensity;
    }
    std::uint64_t mixedSeed = static_cast<std::uint64_t>(selectionSeed);
    mixedSeed += 0x9e3779b97f4a7c15ULL;
    mixedSeed = (mixedSeed ^ (mixedSeed >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    mixedSeed = (mixedSeed ^ (mixedSeed >> 27U)) * 0x94d049bb133111ebULL;
    mixedSeed ^= mixedSeed >> 31U;
    double selection =
        static_cast<double>(static_cast<long double>(mixedSeed) /
                            static_cast<long double>(std::numeric_limits<std::uint64_t>::max()) *
                            static_cast<long double>(totalWeight));
    for (const WeightedEntry& candidate : candidates) {
        const double weight = candidate.density / maximumDensity;
        if (selection < weight) {
            return candidate.entry;
        }
        selection -= weight;
    }
    return candidates.back().entry;
}

} // namespace openbus::map
