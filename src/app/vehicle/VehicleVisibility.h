#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::app::vehicle {

inline double vehicleReflectionMinimumViewportFraction(double configuredFraction,
                                                       double detailFactor) {
    if (!std::isfinite(configuredFraction) || configuredFraction < 0.0 ||
        configuredFraction > 1.0 || !std::isfinite(detailFactor) || detailFactor <= 0.0) {
        throw std::invalid_argument("Vehicle detail visibility settings are invalid");
    }
    return std::min(1.0, configuredFraction * detailFactor);
}

} // namespace openbus::app::vehicle
