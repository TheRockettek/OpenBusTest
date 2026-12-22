#include "input/MousePickGeometry.h"

#include <algorithm>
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

    if (!std::isfinite(first.clipW) || !std::isfinite(second.clipW) ||
        !std::isfinite(third.clipW) || first.clipW <= 0.0 || second.clipW <= 0.0 ||
        third.clipW <= 0.0) {
        return std::nullopt;
    }
    const double a = std::max(0.0, firstWeight) / first.clipW;
    const double b = std::max(0.0, secondWeight) / second.clipW;
    const double c = std::max(0.0, thirdWeight) / third.clipW;
    const double denominatorW = a + b + c;
    if (!std::isfinite(denominatorW) || denominatorW <= 0.0) {
        return std::nullopt;
    }
    const double depth = (a * first.depth + b * second.depth + c * third.depth) / denominatorW;
    return std::isfinite(depth) && depth >= 0.0 ? std::optional<double>(depth) : std::nullopt;
}

std::optional<double> clippedTriangleHitDepth(double cursorX, double cursorY,
                                              const std::array<ClipSpacePickVertex, 3>& triangle,
                                              bool cullBackFaces) {
    std::array<ClipSpacePickVertex, 4> clipped;
    std::size_t count = 0;
    for (const auto& vertex : triangle) {
        if (!std::isfinite(vertex.depth)) {
            return std::nullopt;
        }
        for (const double value : vertex.clip) {
            if (!std::isfinite(value)) {
                return std::nullopt;
            }
        }
    }
    for (std::size_t index = 0; index < triangle.size(); ++index) {
        const auto& first = triangle[index];
        const auto& second = triangle[(index + 1) % triangle.size()];
        const double firstDistance = first.clip[2] + first.clip[3];
        const double secondDistance = second.clip[2] + second.clip[3];
        if (firstDistance >= 0.0) {
            clipped[count++] = first;
        }
        if ((firstDistance < 0.0) != (secondDistance < 0.0)) {
            const double fraction = firstDistance / (firstDistance - secondDistance);
            ClipSpacePickVertex intersection;
            for (std::size_t component = 0; component < intersection.clip.size(); ++component) {
                intersection.clip[component] =
                    first.clip[component] +
                    fraction * (second.clip[component] - first.clip[component]);
            }
            intersection.depth = first.depth + fraction * (second.depth - first.depth);
            clipped[count++] = intersection;
        }
    }
    if (count < 3) {
        return std::nullopt;
    }
    std::array<ScreenSpacePickVertex, 4> projected;
    for (std::size_t index = 0; index < count; ++index) {
        const auto& vertex = clipped[index];
        const double w = vertex.clip[3];
        if (!std::isfinite(w) || w <= 1.0e-8) {
            return std::nullopt;
        }
        projected[index] = {vertex.clip[0] / w, vertex.clip[1] / w, vertex.depth, w};
    }
    for (std::size_t index = 1; index + 1 < count; ++index) {
        const auto hit = screenSpaceTriangleHitDepth(
            cursorX, cursorY, {projected[0], projected[index], projected[index + 1]},
            cullBackFaces);
        if (hit) {
            return hit;
        }
    }
    return std::nullopt;
}

} // namespace openbus::input
