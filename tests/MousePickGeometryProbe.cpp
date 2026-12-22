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
        ScreenSpacePickVertex{-1.0, -1.0, 2.0, 2.0},
        ScreenSpacePickVertex{1.0, -1.0, 4.0, 4.0},
        ScreenSpacePickVertex{0.0, 1.0, 6.0, 6.0}};
    const auto centerDepth = screenSpaceTriangleHitDepth(0.0, 0.0, front, false);
    expect(centerDepth.has_value() && std::abs(*centerDepth - 48.0 / 13.0) <= 1.0e-9,
           "interpolates perspective-correct depth at an interior cursor point");
    const std::array<ScreenSpacePickVertex, 3> flat = {
        ScreenSpacePickVertex{-1.0, -1.0, 4.0, 4.0},
        ScreenSpacePickVertex{1.0, -1.0, 4.0, 4.0},
        ScreenSpacePickVertex{0.0, 1.0, 4.0, 4.0}};
    const auto flatDepth = screenSpaceTriangleHitDepth(0.0, 0.0, flat, false);
    expect(centerDepth && flatDepth && *centerDepth < *flatDepth,
           "perspective depth selects the correct triangle when projections overlap");
    expect(!screenSpaceTriangleHitDepth(0.0, 1.1, front, false).has_value(),
           "rejects a cursor outside the triangle");
    expect(screenSpaceTriangleHitDepth(0.0, -1.0, front, false).has_value(),
           "accepts a cursor on a triangle edge");
    expect(!screenSpaceTriangleHitDepth(0.0, 0.0, front, true).has_value(),
           "honors back-face culling");

    const std::array<ScreenSpacePickVertex, 3> back = {front[0], front[2], front[1]};
    const auto backFaceDepth = screenSpaceTriangleHitDepth(0.0, 0.0, back, true);
    expect(backFaceDepth.has_value() && std::abs(*backFaceDepth - 48.0 / 13.0) <= 1.0e-9,
           "accepts the visible winding when back-face culling is enabled");

    const std::array<ScreenSpacePickVertex, 3> degenerate = {
        ScreenSpacePickVertex{0.0, 0.0, 1.0},
        ScreenSpacePickVertex{1.0, 1.0, 2.0},
        ScreenSpacePickVertex{2.0, 2.0, 3.0}};
    expect(!screenSpaceTriangleHitDepth(1.0, 1.0, degenerate, false).has_value(),
           "rejects degenerate geometry");
    using openbus::input::ClipSpacePickVertex;
    using openbus::input::clippedTriangleHitDepth;
    const std::array<ClipSpacePickVertex, 3> crossing = {
        ClipSpacePickVertex{{-0.8, -0.8, 0.0, 1.0}, 1.0},
        ClipSpacePickVertex{{0.8, -0.8, 0.0, 1.0}, 1.0},
        ClipSpacePickVertex{{0.0, 0.8, -2.0, 1.0}, 1.0}};
    expect(clippedTriangleHitDepth(0.0, -0.4, crossing, false).has_value(),
           "picks the visible portion of a triangle crossing the near plane");
    expect(!clippedTriangleHitDepth(0.0, 0.6, crossing, false).has_value(),
           "does not pick the clipped portion of a near-plane crossing triangle");
    const std::array<ClipSpacePickVertex, 3> eyeCrossing = {
        ClipSpacePickVertex{{-1.6, -1.6, 0.0, 2.0}, 2.0},
        ClipSpacePickVertex{{1.6, -1.6, 0.0, 2.0}, 2.0},
        ClipSpacePickVertex{{0.0, 2.0, -3.0, -1.0}, -1.0}};
    expect(clippedTriangleHitDepth(0.0, -0.6, eyeCrossing, false).has_value(),
           "picks visible triangles with a vertex behind the eye");
    return failures == 0 ? 0 : 1;
}
