#pragma once

// Column-major 4x4 matrix helpers shared by the vehicle renderer and render loop.

#include "core/BusTypes.h"
#include "render/CameraMath.h"

#include <array>

struct ModelAnimation;

namespace openbus::rendering {

[[nodiscard]] Matrix4 identityMatrix();

[[nodiscard]] Matrix4 multiplyMatrix4(const Matrix4& left, const Matrix4& right);

// Converts clip-space depth from [-1, 1] to the device's NDC depth interval.
[[nodiscard]] Matrix4 deviceNdcDepthTransform(const Matrix4& clipFromWorld,
                                               double minimumNdcZ);

[[nodiscard]] std::array<double, 4> transformPoint(const Matrix4& matrix,
                                                   const std::array<double, 4>& point);

[[nodiscard]] double maximumLinearTransformScale(const Matrix4& matrix);

using FrustumPlanes = std::array<std::array<double, 4>, 6>;
using FrustumPlaneLengths = std::array<double, 6>;

struct ViewFrustum {
    FrustumPlanes planes = {};
    FrustumPlaneLengths planeLengths = {};
};

[[nodiscard]] ViewFrustum buildViewFrustum(const Matrix4& projection);

[[nodiscard]] ViewFrustum buildReversedZViewFrustum(const Matrix4& projection);

[[nodiscard]] bool sphereOutsideFrustum(const ViewFrustum& frustum,
                                        const std::array<double, 4>& eye, double radius);

[[nodiscard]] bool sphereBelowMinimumViewportFraction(const Matrix4& modelView,
                                                      const Matrix4& projection,
                                                      const std::array<double, 3>& center,
                                                      double radius, double minimumFraction);

[[nodiscard]] double projectedSizeFadeStart(double minimumFraction);

[[nodiscard]] double projectedSizeFadeAlpha(const Matrix4& modelView, const Matrix4& projection,
                                            const std::array<double, 3>& center, double radius,
                                            double minimumFraction);

[[nodiscard]] bool boxFullyBeyondNearPlane(const ViewFrustum& frustum, const Matrix4& modelView,
                                           const std::array<double, 3>& center, double halfExtent);

[[nodiscard]] Matrix4 translationMatrix(const std::array<double, 3>& value);

[[nodiscard]] Matrix4 poseMatrix(const BodyPose& pose);

[[nodiscard]] Matrix4 makeOdeWheelAnimationTransform(const BodyPose& chassis, const BodyPose& wheel,
                                                     const std::array<double, 3>& modelCenter,
                                                     double modelOffsetZ);

[[nodiscard]] Matrix4 rotationMatrix(double angleDegrees, double x, double y, double z);

[[nodiscard]] bool invertAffineMatrix(const Matrix4& matrix, Matrix4& inverse);

[[nodiscard]] Matrix4 makeMeshTransform(const std::array<double, 9>& meshRotation,
                                        const std::array<double, 3>& origin);

[[nodiscard]] Matrix4 modelAnimationOriginMatrix(const ModelAnimation& animation);

[[nodiscard]] Matrix4 modelAnimationTransform(const ModelAnimation& animation, double amount);

class ModelAnimationTransformBuilder final {
  public:
    ModelAnimationTransformBuilder();

    void append(const ModelAnimation& animation, double amount);

    [[nodiscard]] const Matrix4& matrix() const noexcept;

  private:
    Matrix4 matrix_;
};

} // namespace openbus::rendering
