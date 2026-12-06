#include "render/SkyTextureStages.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::rendering {

std::array<double, 3> skyTextureStageWeights(double sunAltitudeDegrees,
                                             double twilightStartDegrees,
                                             double twilightEndDegrees) {
    if (!std::isfinite(sunAltitudeDegrees) || sunAltitudeDegrees < -90.0 ||
        sunAltitudeDegrees > 90.0 || !std::isfinite(twilightStartDegrees) ||
        !std::isfinite(twilightEndDegrees) || twilightStartDegrees < -90.0 ||
        twilightStartDegrees >= 0.0 || twilightEndDegrees <= 0.0 || twilightEndDegrees > 90.0) {
        throw std::invalid_argument("Sky stage altitude and twilight bounds are invalid");
    }

    if (sunAltitudeDegrees <= twilightStartDegrees) {
        return {0.0, 0.0, 1.0};
    }
    if (sunAltitudeDegrees < 0.0) {
        const double twilight =
            (sunAltitudeDegrees - twilightStartDegrees) / -twilightStartDegrees;
        return {0.0, twilight, 1.0 - twilight};
    }
    if (sunAltitudeDegrees < twilightEndDegrees) {
        const double day = sunAltitudeDegrees / twilightEndDegrees;
        return {day, 1.0 - day, 0.0};
    }
    return {1.0, 0.0, 0.0};
}

} // namespace openbus::rendering
