#pragma once

#include <array>
#include <optional>

namespace openbus::input {

struct ScreenSpacePickVertex {
    double x = 0.0;
    double y = 0.0;
    double depth = 0.0;
    double clipW = 1.0;
};

struct ClipSpacePickVertex {
    std::array<double, 4> clip{};
    double depth = 0.0;
};

[[nodiscard]] std::optional<double>
screenSpaceTriangleHitDepth(double cursorX, double cursorY,
                            const std::array<ScreenSpacePickVertex, 3>& triangle,
                            bool cullBackFaces);

// Clips against the projection's OpenGL-style near plane before hit testing.
[[nodiscard]] std::optional<double>
clippedTriangleHitDepth(double cursorX, double cursorY,
                        const std::array<ClipSpacePickVertex, 3>& triangle,
                        bool cullBackFaces);

} // namespace openbus::input
