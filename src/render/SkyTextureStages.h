#pragma once

#include <array>

namespace openbus::rendering {

// Approximates OMSI's ordered day/twilight/night stages with linear transitions.
// The stage draw consumer and exact native interpolation have not been verified.
[[nodiscard]] std::array<double, 3> skyTextureStageWeights(double sunAltitudeDegrees,
                                                           double twilightStartDegrees,
                                                           double twilightEndDegrees);

} // namespace openbus::rendering
