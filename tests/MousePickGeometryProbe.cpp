#include "input/MousePickGeometry.h"

#include <array>
#include <cmath>
#include <iostream>

int main() {
    int failures = 0;
    const auto expect = [&](bool condition, const char* message) {
        if (!condition) {
            std::cerr << "FAIL: " << message << '\n';
            ++failures;
        }
    };

    using openbus::input::ScreenSpacePickVertex;
    using openbus::input::screenSpaceTriangleHitDepth;
    const std::array<ScreenSpacePickVertex, 3> front = {
        ScreenSpacePickVertex{-1.0, -1.0, 2.0},
        ScreenSpacePickVertex{1.0, -1.0, 4.0},
        ScreenSpacePickVertex{0.0, 1.0, 6.0}};
    const auto centerDepth = screenSpaceTriangleHitDepth(0.0, 0.0, front, false);
    expect(centerDepth.has_value() && std::abs(*centerDepth - 4.5) <= 1.0e-9,
           "interpolates depth at an interior cursor point");
    expect(!screenSpaceTriangleHitDepth(0.0, 1.1, front, false).has_value(),
           "rejects a cursor outside the triangle");
    expect(screenSpaceTriangleHitDepth(0.0, -1.0, front, false).has_value(),
           "accepts a cursor on a triangle edge");
    expect(!screenSpaceTriangleHitDepth(0.0, 0.0, front, true).has_value(),
           "honors back-face culling");

    const std::array<ScreenSpacePickVertex, 3> back = {front[0], front[2], front[1]};
    const auto backFaceDepth = screenSpaceTriangleHitDepth(0.0, 0.0, back, true);
    expect(backFaceDepth.has_value() && std::abs(*backFaceDepth - 4.5) <= 1.0e-9,
           "accepts the visible winding when back-face culling is enabled");

    const std::array<ScreenSpacePickVertex, 3> degenerate = {
        ScreenSpacePickVertex{0.0, 0.0, 1.0},
        ScreenSpacePickVertex{1.0, 1.0, 2.0},
        ScreenSpacePickVertex{2.0, 2.0, 3.0}};
    expect(!screenSpaceTriangleHitDepth(1.0, 1.0, degenerate, false).has_value(),
           "rejects degenerate geometry");
    return failures == 0 ? 0 : 1;
}
