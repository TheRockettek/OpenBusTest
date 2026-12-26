#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace openbus::rendering {

// Coordinates are normalized to [-1, 1], with positive Y upwards.
struct PaniniProjection {
    double horizontalExtent = 1.0;
    double verticalExtent = 1.0;
    double strength = 0.0;
    double crop = 1.0;

    [[nodiscard]] std::array<double, 2> toPerspective(double x, double y) const {
        const double u = x * horizontalExtent * crop / (1.0 + strength);
        const double angle =
            std::atan(u) + std::asin(std::clamp(u * strength / std::hypot(1.0, u), -1.0, 1.0));
        const double cosine = std::cos(angle);
        return {std::tan(angle) / horizontalExtent,
                y * crop * (strength + cosine) / ((1.0 + strength) * cosine)};
    }

    [[nodiscard]] std::array<double, 2> fromPerspective(double x, double y) const {
        const double tangent = x * horizontalExtent;
        const double cosine = 1.0 / std::hypot(1.0, tangent);
        const double factor = (1.0 + strength) * cosine / (strength + cosine);
        return {x * factor / crop, y * factor / crop};
    }
};

// The inscribed rectangle keeps every output pixel inside the perspective source.
[[nodiscard]] inline PaniniProjection
makePaniniProjection(double width, double height, double verticalFovDegrees, double strength) {
    if (!std::isfinite(width) || !std::isfinite(height) || width <= 0.0 || height <= 0.0 ||
        !std::isfinite(verticalFovDegrees) || verticalFovDegrees <= 0.0 ||
        verticalFovDegrees >= 180.0 || !std::isfinite(strength) || strength < 0.0 ||
        strength > 1.0) {
        throw std::invalid_argument("Invalid Panini projection parameters");
    }
    PaniniProjection result;
    result.verticalExtent = std::tan(verticalFovDegrees * std::numbers::pi / 360.0);
    result.horizontalExtent = result.verticalExtent * width / height;
    result.strength = strength;
    if (!std::isfinite(result.horizontalExtent) || result.horizontalExtent <= 0.0 ||
        !std::isfinite(result.verticalExtent) || result.verticalExtent <= 0.0) {
        throw std::invalid_argument("Invalid Panini projection extents");
    }
    if (strength == 0.0) {
        return result;
    }
    double low = 0.0;
    double high = 1.0;
    for (int i = 0; i < 60; ++i) {
        result.crop = (low + high) * 0.5;
        const auto corner = result.toPerspective(1.0, 1.0);
        if (std::isfinite(corner[0]) && std::isfinite(corner[1]) && corner[0] <= 1.0 &&
            corner[1] <= 1.0 && corner[0] >= 0.0) {
            low = result.crop;
        } else {
            high = result.crop;
        }
    }
    result.crop = low;
    if (result.crop <= 0.0) {
        throw std::invalid_argument("Panini projection cannot fit the viewport");
    }
    return result;
}

// Compensate for center magnification without exceeding the supported 200% render scale.
// Quantized increments avoid reallocating scene targets for every small FOV change.
[[nodiscard]] inline double paniniRenderScale(double baseScale,
                                              const PaniniProjection& projection) {
    if (!std::isfinite(baseScale) || baseScale < 0.25 || baseScale > 2.0 ||
        !std::isfinite(projection.strength) || projection.strength < 0.0 ||
        projection.strength > 1.0 || !std::isfinite(projection.crop) || projection.crop <= 0.0 ||
        projection.crop > 1.0) {
        throw std::invalid_argument("Invalid Panini render scale parameters");
    }
    if (projection.strength == 0.0) {
        return baseScale;
    }
    const double multiplier = (std::min)(1.0 / projection.crop, 2.0 / baseScale);
    return (std::min)(2.0, baseScale * std::ceil(multiplier * 8.0) / 8.0);
}

[[nodiscard]] inline std::array<double, 2>
paniniScreenToPerspectivePixels(const PaniniProjection& projection, double x, double y,
                                double width, double height) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(width) || !std::isfinite(height) ||
        width <= 0.0 || height <= 0.0) {
        throw std::invalid_argument("Invalid Panini screen coordinate or viewport");
    }
    const auto mapped = projection.toPerspective(x / width * 2.0 - 1.0, 1.0 - y / height * 2.0);
    return {(mapped[0] + 1.0) * width * 0.5, (1.0 - mapped[1]) * height * 0.5};
}

} // namespace openbus::rendering
