#include "map/traffic/MapTrafficRuntime.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "map/traffic/MapTrafficRuntimeInternal.h"

namespace openbus::map {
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

} // namespace

namespace detail {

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

} // namespace detail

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

} // namespace openbus::map
