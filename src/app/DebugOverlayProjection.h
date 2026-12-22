#pragma once

#include "render/PaniniProjection.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

namespace openbus::app {

using DebugOverlayPoint = std::array<double, 2>;

[[nodiscard]] inline std::optional<DebugOverlayPoint>
debugOverlayClipPointToNdc(const std::array<double, 4>& clip) {
    if (!std::all_of(clip.begin(), clip.end(), [](double value) { return std::isfinite(value); }) ||
        clip[3] <= 1.0e-6) {
        return std::nullopt;
    }
    const double tolerance = 16.0 * std::numeric_limits<double>::epsilon() *
                             std::max(1.0, std::abs(clip[3]));
    for (std::size_t component = 0; component < 3; ++component) {
        if (clip[component] < -clip[3] - tolerance ||
            clip[component] > clip[3] + tolerance) {
            return std::nullopt;
        }
    }
    return DebugOverlayPoint{std::clamp(clip[0] / clip[3], -1.0, 1.0),
                             std::clamp(clip[1] / clip[3], -1.0, 1.0)};
}

[[nodiscard]] inline DebugOverlayPoint
mapDebugOverlayPoint(const rendering::PaniniProjection& projection, const DebugOverlayPoint& point,
                     double width, double height) {
    const auto mapped =
        projection.fromPerspective(point[0] / width * 2.0 - 1.0, 1.0 - point[1] / height * 2.0);
    return {(mapped[0] + 1.0) * width * 0.5, (1.0 - mapped[1]) * height * 0.5};
}

// The input endpoints are already clipped to the perspective source viewport.
// Emit a bounded polyline whose samples follow the same warp as scene composition.
template <typename Emit>
void forEachPaniniDebugOverlaySegment(const rendering::PaniniProjection& projection,
                                      const DebugOverlayPoint& start, const DebugOverlayPoint& end,
                                      double width, double height, Emit&& emit) {
    const auto interpolate = [](const DebugOverlayPoint& a, const DebugOverlayPoint& b, double t) {
        return DebugOverlayPoint{a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t};
    };
    const auto distanceToChord = [](const DebugOverlayPoint& point, const DebugOverlayPoint& a,
                                    const DebugOverlayPoint& b) {
        const double dx = b[0] - a[0];
        const double dy = b[1] - a[1];
        const double length = std::hypot(dx, dy);
        return length > 1.0e-9 ? std::abs(dx * (a[1] - point[1]) - (a[0] - point[0]) * dy) / length
                               : std::hypot(point[0] - a[0], point[1] - a[1]);
    };
    const auto subdivide = [&](const auto& self, const DebugOverlayPoint& a,
                               const DebugOverlayPoint& b, const DebugOverlayPoint& mappedA,
                               const DebugOverlayPoint& mappedB, int depth) -> void {
        const auto middle = interpolate(a, b, 0.5);
        const auto mappedMiddle = mapDebugOverlayPoint(projection, middle, width, height);
        const auto mappedQuarter =
            mapDebugOverlayPoint(projection, interpolate(a, b, 0.25), width, height);
        const auto mappedThreeQuarter =
            mapDebugOverlayPoint(projection, interpolate(a, b, 0.75), width, height);
        constexpr double maxErrorPixels = 0.5;
        constexpr int maxDepth = 8;
        if (depth < maxDepth &&
            std::max({distanceToChord(mappedQuarter, mappedA, mappedB),
                      distanceToChord(mappedMiddle, mappedA, mappedB),
                      distanceToChord(mappedThreeQuarter, mappedA, mappedB)}) > maxErrorPixels) {
            self(self, a, middle, mappedA, mappedMiddle, depth + 1);
            self(self, middle, b, mappedMiddle, mappedB, depth + 1);
        } else {
            emit(mappedA, mappedB);
        }
    };
    subdivide(subdivide, start, end, mapDebugOverlayPoint(projection, start, width, height),
              mapDebugOverlayPoint(projection, end, width, height), 0);
}

} // namespace openbus::app
