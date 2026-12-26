#include "app/DebugOverlayProjection.h"
#include "render/camera/PaniniProjection.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

int main() {
    using openbus::rendering::makePaniniProjection;
    using openbus::rendering::paniniRenderScale;
    for (double aspect : {0.25, 1.0, 16.0 / 9.0, 4.0}) {
        for (double fov : {20.0, 60.0, 120.0}) {
            for (double strength : {0.0, 0.5, 1.0}) {
                const auto projection = makePaniniProjection(aspect, 1.0, fov, strength);
                for (int ix = -20; ix <= 20; ++ix) {
                    for (int iy = -20; iy <= 20; ++iy) {
                        const double x = ix / 20.0;
                        const double y = iy / 20.0;
                        const auto source = projection.toPerspective(x, y);
                        const auto output = projection.fromPerspective(source[0], source[1]);
                        if (!std::isfinite(source[0]) || !std::isfinite(source[1]) ||
                            std::abs(source[0]) > 1.0 + 1.0e-9 ||
                            std::abs(source[1]) > 1.0 + 1.0e-9 ||
                            std::abs(output[0] - x) > 1.0e-9 || std::abs(output[1] - y) > 1.0e-9 ||
                            (strength == 0.0 && (std::abs(source[0] - x) > 1.0e-9 ||
                                                 std::abs(source[1] - y) > 1.0e-9))) {
                            std::cerr << "Panini projection mapping is invalid\n";
                            return 1;
                        }
                    }
                }
            }
        }
    }
    const auto projection = makePaniniProjection(1.0, 1.0, 90.0, 1.0);
    const auto output = projection.fromPerspective(1.0, 0.0);
    const double cosine = std::sqrt(0.5);
    const double expected = 2.0 * cosine / (1.0 + cosine) / projection.crop;
    if (std::abs(output[0] - expected) > 1.0e-9 || output[1] != 0.0) {
        std::cerr << "Panini projection does not match the expected 45-degree mapping\n";
        return 1;
    }
    const auto wideProjection = makePaniniProjection(16.0, 9.0, 120.0, 0.5);
    for (double baseScale : {0.5, 1.0}) {
        const double scale = paniniRenderScale(baseScale, wideProjection);
        if (scale * wideProjection.crop < baseScale || scale > 2.0) {
            std::cerr << "Panini render scale does not preserve center resolution\n";
            return 1;
        }
    }
    const auto extremeProjection = makePaniniProjection(16.0, 9.0, 160.0, 0.5);
    const auto identityProjection = makePaniniProjection(16.0, 9.0, 120.0, 0.0);
    if (paniniRenderScale(1.0, extremeProjection) != 2.0 ||
        paniniRenderScale(2.0, wideProjection) != 2.0 ||
        paniniRenderScale(0.75, identityProjection) != 0.75) {
        std::cerr << "Panini render scale cap or identity is invalid\n";
        return 1;
    }
    for (double x : {0.0, 4.0, 8.0}) {
        for (double y : {0.0, 4.0, 8.0}) {
            const auto mapped =
                openbus::rendering::paniniScreenToPerspectivePixels(projection, x, y, 8.0, 8.0);
            const auto expectedPixel = projection.toPerspective(x / 4.0 - 1.0, 1.0 - y / 4.0);
            if (std::abs(mapped[0] - (expectedPixel[0] + 1.0) * 4.0) > 1.0e-9 ||
                std::abs(mapped[1] - (1.0 - expectedPixel[1]) * 4.0) > 1.0e-9 ||
                mapped[0] < -1.0e-9 || mapped[0] > 8.0 + 1.0e-9 || mapped[1] < -1.0e-9 ||
                mapped[1] > 8.0 + 1.0e-9) {
                std::cerr << "Panini screen picking map is invalid\n";
                return 1;
            }
        }
    }
    for (double strength : {-1.0, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
        try {
            static_cast<void>(makePaniniProjection(1.0, 1.0, 60.0, strength));
            std::cerr << "Invalid Panini strength was accepted\n";
            return 1;
        } catch (const std::invalid_argument&) {
        }
    }

    using openbus::app::DebugOverlayPoint;
    const auto edgePoint = openbus::app::debugOverlayClipPointToNdc(
        {1.0000000000000002, 0.0, 0.8000180001800019, 1.0});
    if (!edgePoint || (*edgePoint)[0] != 1.0 ||
        openbus::app::debugOverlayClipPointToNdc({1.000001, 0.0, 0.8, 1.0})) {
        std::cerr << "Debug overlay clipping did not handle edge rounding correctly\n";
        return 1;
    }
    constexpr double width = 1920.0;
    constexpr double height = 1080.0;
    const auto overlayProjection = makePaniniProjection(width, height, 120.0, 1.0);
    for (const auto& endpoints : {
             std::array<DebugOverlayPoint, 2>{{{0.0, 100.0}, {1920.0, 900.0}}},
             std::array<DebugOverlayPoint, 2>{{{0.0, 100.0}, {1920.0, 100.0}}},
             std::array<DebugOverlayPoint, 2>{{{200.0, 200.0}, {1700.0, 800.0}}},
         }) {
        std::vector<std::array<DebugOverlayPoint, 2>> segments;
        openbus::app::forEachPaniniDebugOverlaySegment(
            overlayProjection, endpoints[0], endpoints[1], width, height,
            [&](const auto& a, const auto& b) { segments.push_back({a, b}); });
        if (segments.size() <= 1 || segments.size() > 256) {
            std::cerr << "Panini overlay curve was not subdivided as expected\n";
            return 1;
        }
        for (int i = 0; i <= 1000; ++i) {
            const double t = i / 1000.0;
            const DebugOverlayPoint source = {
                endpoints[0][0] + (endpoints[1][0] - endpoints[0][0]) * t,
                endpoints[0][1] + (endpoints[1][1] - endpoints[0][1]) * t};
            const auto mapped =
                openbus::app::mapDebugOverlayPoint(overlayProjection, source, width, height);
            double nearest = std::numeric_limits<double>::infinity();
            for (const auto& segment : segments) {
                const double dx = segment[1][0] - segment[0][0];
                const double dy = segment[1][1] - segment[0][1];
                const double lengthSquared = dx * dx + dy * dy;
                const double fraction = lengthSquared > 0.0
                                            ? std::clamp(((mapped[0] - segment[0][0]) * dx +
                                                          (mapped[1] - segment[0][1]) * dy) /
                                                             lengthSquared,
                                                         0.0, 1.0)
                                            : 0.0;
                nearest = std::min(nearest, std::hypot(mapped[0] - segment[0][0] - fraction * dx,
                                                       mapped[1] - segment[0][1] - fraction * dy));
            }
            if (nearest > 0.55) {
                std::cerr << "Panini overlay polyline deviates from the scene mapping\n";
                return 1;
            }
        }
    }
    const auto identity = makePaniniProjection(width, height, 90.0, 0.0);
    int identitySegments = 0;
    openbus::app::forEachPaniniDebugOverlaySegment(
        identity, {0.0, 0.0}, {width, height}, width, height, [&](const auto& a, const auto& b) {
            ++identitySegments;
            if (std::hypot(a[0], a[1]) > 1.0e-9 ||
                std::hypot(b[0] - width, b[1] - height) > 1.0e-9) {
                identitySegments = -100;
            }
        });
    if (identitySegments != 1) {
        std::cerr << "Identity overlay mapping changed a straight line\n";
        return 1;
    }
}
