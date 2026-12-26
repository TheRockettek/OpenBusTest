#pragma once

#include "render/camera/CameraMath.h"

#include <array>

namespace openbus::rendering {

inline constexpr std::size_t DIRECTIONAL_SHADOW_CASCADE_COUNT = 3;

// Receiver bias is expressed in the corrected 0..1 device-depth range.
inline constexpr float DIRECTIONAL_SHADOW_RECEIVER_DEPTH_BIAS = 0.00075F;

struct DirectionalShadowCascadeCamera {
    Matrix4 view;
    Matrix4 projection;
    Matrix4 clipFromWorld;
    double splitDepth;
};

// Fits stable, practical-split cascades around a perspective camera frustum.
// The direction points from a shaded surface toward the sun.
[[nodiscard]] std::array<DirectionalShadowCascadeCamera, DIRECTIONAL_SHADOW_CASCADE_COUNT>
makeDirectionalShadowCascadeCameras(const Matrix4& cameraView, const Matrix4& cameraProjection,
                                    double cameraNearPlane, double shadowDistance,
                                    const std::array<double, 3>& sunDirection,
                                    unsigned int shadowResolution, float minimumNdcZ);

// Starts the transition into the next cascade, ending exactly at splitDepth.
[[nodiscard]] double directionalShadowCascadeBlendStart(double splitDepth) noexcept;
// Smooth transition weight for the next cascade in [blendStart, splitDepth].
[[nodiscard]] double directionalShadowCascadeBlendWeight(double viewDepth,
                                                         double splitDepth) noexcept;

} // namespace openbus::rendering
