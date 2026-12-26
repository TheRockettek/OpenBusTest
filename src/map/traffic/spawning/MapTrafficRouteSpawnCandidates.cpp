#include "map/traffic/MapTrafficRuntime.h"

#include "map/MapTileWindow.h"
#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace openbus::map {
using detail::segmentsAreContinuousOnSameSpline;
using detail::trafficInputError;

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

} // namespace openbus::map
