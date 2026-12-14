#include "config/VehicleConfigLoader.h"

#include <cmath>

std::optional<double>
vehicleLongitudinalFootprintMeters(const VehicleConfig& configuration) noexcept {
    if (!configuration.hasBoundingBox || configuration.boundingBox[1] <= 0.0) {
        return std::nullopt;
    }

    const double footprint =
        configuration.boundingBox[1] + 2.0 * std::abs(configuration.boundingBox[4]);
    if (!std::isfinite(footprint) || footprint <= 0.0) {
        return std::nullopt;
    }
    return footprint;
}
