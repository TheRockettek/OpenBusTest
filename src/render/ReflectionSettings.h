#pragma once

#include <optional>

namespace openbus::rendering {

inline constexpr double kReflectionNearPlane = 0.1;

bool reflectionTransparentEnabled();
float configuredReflectionAmbientFloor();

// Environment overrides are read once and fall back to the supplied graphics preference.
std::optional<int> reflectionSizeOverride();
std::optional<int> reflectionIntervalOverride();
std::optional<double> reflectionMaxFpsOverride();
std::optional<bool> adaptiveReflectionQualityOverride();
int configuredReflectionSize(int preference);
int configuredReflectionInterval(int preference);
double configuredReflectionMaxFps(double preference);
bool configuredAdaptiveReflectionQuality(bool preference);

} // namespace openbus::rendering
