#pragma once

#include <array>
#include <optional>

namespace openbus::input {

struct ScreenSpacePickVertex {
    double x = 0.0;
    double y = 0.0;
    double depth = 0.0;
};

[[nodiscard]] std::optional<double>
screenSpaceTriangleHitDepth(double cursorX, double cursorY,
                            const std::array<ScreenSpacePickVertex, 3>& triangle,
                            bool cullBackFaces);

} // namespace openbus::input
