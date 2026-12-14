#include "config/VehicleConfigLoader.h"

#include <cmath>

std::optional<double>
vehicleLongitudinalFootprintMeters(const VehicleConfig& configuration) noexcept {
    if (configuration.hasBoundingBox && configuration.boundingBox[1] > 0.0) {
        const double footprint =
            configuration.boundingBox[1] + 2.0 * std::abs(configuration.boundingBox[4]);
        if (std::isfinite(footprint) && footprint > 0.0) {
            return footprint;
        }
    }

    if (!configuration.frontCouplingPoint || !configuration.rearCouplingPoint) {
        return std::nullopt;
    }
    const double frontPosition = (*configuration.frontCouplingPoint)[1];
    const double rearPosition = (*configuration.rearCouplingPoint)[1];
    const double couplingSpan = std::abs(frontPosition - rearPosition);
    if (!std::isfinite(frontPosition) || !std::isfinite(rearPosition) ||
        !std::isfinite(couplingSpan) || couplingSpan <= 0.0) {
        return std::nullopt;
    }
    return couplingSpan;
}
