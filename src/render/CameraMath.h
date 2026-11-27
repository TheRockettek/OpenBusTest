#pragma once

#include "core/BusTypes.h"

#include <array>

namespace openbus::rendering {

using Matrix4 = std::array<double, 16>;

inline constexpr double CAMERA_NEAR_PLANE_METERS = 0.1;
inline constexpr double EXTERIOR_CAMERA_NEAR_PLANE_METERS = 0.2;

struct FreeCameraPose {
    std::array<double, 3> position = {};
    double yawRadians = 0.0;
    double pitchRadians = 0.0;
};

struct CameraViewPose {
    std::array<double, 3> position = {};
    std::array<double, 3> forward = {0.0, 1.0, 0.0};
    std::array<double, 3> up = {0.0, 0.0, 1.0};
};

void setPerspective(double width, double height, double fieldOfView);
[[nodiscard]] Matrix4 makePerspectiveMatrix(double width, double height, double fieldOfView,
                                            double nearPlane = CAMERA_NEAR_PLANE_METERS);
void lookAt(double eyeX, double eyeY, double eyeZ, double targetX, double targetY, double targetZ);
void lookAt(double eyeX, double eyeY, double eyeZ, double targetX, double targetY, double targetZ,
            double upX, double upY, double upZ);
[[nodiscard]] Matrix4 makeLookDirectionMatrix(const std::array<double, 3>& eye,
                                              const std::array<double, 3>& direction,
                                              const std::array<double, 3>& up);
[[nodiscard]] CameraViewPose cameraPoseFromViewMatrix(const Matrix4& view);
void applyPose(const BodyPose& pose);
VehiclePlacement makeYawPlacementFromPose(const BodyPose& pose);
// Converts a ground-referenced static placement to the model root height
// required before Vehicle::draw applies modelOffsetZ.
VehiclePlacement makeModelRootPlacement(const VehiclePlacement& groundPlacement,
                                        double modelOffsetZ);
// Returns a local Z translation for a yaw-only vehicle's fake shadow after
// modelOffsetZ has been applied.
Matrix4 makeGroundShadowTransform(const VehiclePlacement& modelRootPlacement, double modelOffsetZ,
                                  double groundPlaneZ);
// Returns a model-local transform that moves a vehicle's fake shadow vertically in world space
// until its origin lies on the ground plane, without changing its orientation.
Matrix4 makeGroundShadowTransform(const Matrix4& modelToWorld, double groundPlaneZ);
void pushMatrix();
void popMatrix();
void translate(double x, double y, double z);
void rotate(double angleDegrees, double x, double y, double z);
void multiplyMatrix(const Matrix4& matrix);
void scale(double x, double y, double z);
const Matrix4& modelViewMatrix();
const Matrix4& projectionMatrix();
void setModelViewMatrix(const Matrix4& matrix);
void setProjectionMatrix(const Matrix4& matrix);
std::array<double, 3> transformLocalPoint(const BodyPose& pose, const std::array<double, 3>& local);
// Treats a reflection camera as a planar mirror at `mirror` that shows `authoredDirection` to
// `referenceEye`, and returns the direction it shows to `viewerEye`. Returns the normalized
// authored direction when the mirror plane is undefined or the viewer is behind it.
std::array<double, 3> mirrorReflectionDirection(const std::array<double, 3>& mirror,
                                                const std::array<double, 3>& authoredDirection,
                                                const std::array<double, 3>& referenceEye,
                                                const std::array<double, 3>& viewerEye);
std::array<double, 3> freeCameraForward(double yawRadians, double pitchRadians);
FreeCameraPose moveFreeCamera(const FreeCameraPose& pose, double forwardInput, double rightInput,
                              double verticalInput, double deltaSeconds,
                              double speedMetersPerSecond);

} // namespace openbus::rendering
