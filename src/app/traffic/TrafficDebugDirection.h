#pragma once

#include "map/geometry/MapSplineProfile.h"
#include "map/traffic/MapTrafficRuntime.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

namespace openbus::app {

struct TrafficSplineDebugVertex {
    std::array<double, 3> position = {};
    std::array<float, 3> color = {};
    bool directionArrow = false;
};

inline void appendTrafficSplineDebugLine(std::vector<TrafficSplineDebugVertex>& vertices,
                                         const std::array<double, 3>& start,
                                         const std::array<double, 3>& end,
                                         const std::array<float, 3>& color,
                                         std::size_t pathSegmentIndex) {
    if (!std::all_of(start.begin(), start.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::all_of(end.begin(), end.end(), [](double value) { return std::isfinite(value); })) {
        return;
    }
    vertices.push_back({start, color, pathSegmentIndex % 8 == 0});
    vertices.push_back({end, color});
}

inline bool trafficDebugHasBidirectionalPath(const std::vector<map::MapSplinePathOffset>& paths) {
    return std::any_of(paths.begin(), paths.end(),
                       [](const auto& path) { return path.bidirectional; });
}

inline map::MapTrafficRoute trafficDebugSplineRoute(const map::MapTrafficRouteSegment& source,
                                                    const map::MapSplinePathOffset& path) {
    map::MapTrafficRouteSegment segment = source;
    segment.reversed = path.reversed;
    segment.pathLateralMeters = path.lateralMeters;
    segment.pathHeightMeters = path.heightMeters;
    segment.splineDistanceAtRouteStartMeters.reset();
    map::MapTrafficRoute route;
    route.segments.push_back(std::move(segment));
    route.totalLength = source.spline.placement.length;
    route.cumulativeEndDistances.push_back(route.totalLength);
    return route;
}

inline std::size_t trafficDebugSplineSampleCount(double splineLength) noexcept {
    if (!std::isfinite(splineLength) || splineLength <= 0.0) {
        return 0;
    }
    constexpr double sampleSpacingMeters = 0.5;
    constexpr double maximumSamples = 8192.0;
    return static_cast<std::size_t>(
        std::clamp(std::ceil(splineLength / sampleSpacingMeters), 1.0, maximumSamples));
}

inline std::optional<std::array<std::array<double, 3>, 6>>
trafficDirectionArrow(const std::array<double, 3>& center, double headingRadians, double length) {
    if (!std::isfinite(center[0]) || !std::isfinite(center[1]) || !std::isfinite(center[2]) ||
        !std::isfinite(headingRadians) || !std::isfinite(length) || length <= 0.0) {
        return std::nullopt;
    }
    const double forwardX = std::sin(headingRadians);
    const double forwardY = std::cos(headingRadians);
    const double rightX = forwardY;
    const double rightY = -forwardX;
    const std::array<double, 3> tip = {center[0] + forwardX * length * 0.5,
                                       center[1] + forwardY * length * 0.5, center[2]};
    const std::array<double, 3> tail = {center[0] - forwardX * length * 0.5,
                                        center[1] - forwardY * length * 0.5, center[2]};
    const auto wing = [&](double side) {
        return std::array<double, 3>{
            tip[0] - forwardX * length * 0.35 + rightX * length * 0.22 * side,
            tip[1] - forwardY * length * 0.35 + rightY * length * 0.22 * side, center[2]};
    };
    return std::array<std::array<double, 3>, 6>{tail, tip, wing(-1.0), tip, wing(1.0), tip};
}

} // namespace openbus::app
