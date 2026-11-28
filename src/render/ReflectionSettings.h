#pragma once

namespace openbus::rendering {

inline constexpr int kMinReflectionTargetSize = 64;
inline constexpr double kReflectionNearPlane = 0.1;

constexpr int reflectionTargetSizeForRequirement(int requiredSize, int maximumSize) noexcept {
    const int maximum =
        maximumSize < kMinReflectionTargetSize ? kMinReflectionTargetSize : maximumSize;
    const int required =
        requiredSize < kMinReflectionTargetSize ? kMinReflectionTargetSize : requiredSize;
    int targetSize = kMinReflectionTargetSize;
    while (targetSize < required && targetSize < maximum) {
        targetSize = targetSize > maximum / 2 ? maximum : targetSize * 2;
    }
    return targetSize;
}

bool reflectionTransparentEnabled();
float configuredReflectionAmbientFloor();

} // namespace openbus::rendering
