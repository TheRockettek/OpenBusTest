#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::map {
using detail::trafficInputError;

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

} // namespace openbus::map
