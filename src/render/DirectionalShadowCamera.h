#pragma once

#include "render/CameraMath.h"

#include <array>

namespace openbus::rendering {

inline constexpr std::size_t DIRECTIONAL_SHADOW_CASCADE_COUNT = 3;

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

} // namespace openbus::rendering
