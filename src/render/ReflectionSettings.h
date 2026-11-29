#pragma once

namespace openbus::rendering {

inline constexpr double kReflectionNearPlane = 0.1;

bool reflectionTransparentEnabled();
float configuredReflectionAmbientFloor();

} // namespace openbus::rendering
