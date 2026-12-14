#include "input/MousePickGeometry.h"

#include <cmath>

namespace openbus::input {

std::optional<double>
screenSpaceTriangleHitDepth(double cursorX, double cursorY,
                            const std::array<ScreenSpacePickVertex, 3>& triangle,
                            bool cullBackFaces) {
    const ScreenSpacePickVertex& first = triangle[0];
    const ScreenSpacePickVertex& second = triangle[1];
    const ScreenSpacePickVertex& third = triangle[2];
    const double denominator =
        (second.x - first.x) * (third.y - first.y) - (second.y - first.y) * (third.x - first.x);
    if (!std::isfinite(denominator) || std::abs(denominator) <= 1.0e-12 ||
        (cullBackFaces && denominator >= 0.0)) {
        return std::nullopt;
    }

    const double firstWeight =
        ((second.x - cursorX) * (third.y - cursorY) - (second.y - cursorY) * (third.x - cursorX)) /
        denominator;
    const double secondWeight =
        ((third.x - cursorX) * (first.y - cursorY) - (third.y - cursorY) * (first.x - cursorX)) /
        denominator;
    const double thirdWeight = 1.0 - firstWeight - secondWeight;
    if (firstWeight < -1.0e-7 || secondWeight < -1.0e-7 || thirdWeight < -1.0e-7) {
        return std::nullopt;
    }

    const double depth =
        firstWeight * first.depth + secondWeight * second.depth + thirdWeight * third.depth;
    return std::isfinite(depth) && depth >= 0.0 ? std::optional<double>(depth) : std::nullopt;
}

} // namespace openbus::input
