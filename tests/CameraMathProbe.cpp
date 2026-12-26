#include "app/camera/DiligentCameraBridge.h"
#include "render/camera/CameraMath.h"
#include "render/math/MatrixMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

std::array<double, 3> rotateZ(const std::array<double, 3>& value, double angle) {
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    return {cosine * value[0] - sine * value[1], sine * value[0] + cosine * value[1],
            value[2]};
}

double dot(const std::array<double, 3>& left, const std::array<double, 3>& right) {
    return left[0] * right[0] + left[1] * right[1] + left[2] * right[2];
}

std::array<double, 3> rotatePoint(const std::array<double, 9>& rotation,
                                  const std::array<double, 3>& point) {
    return {rotation[0] * point[0] + rotation[1] * point[1] + rotation[2] * point[2],
            rotation[3] * point[0] + rotation[4] * point[1] + rotation[5] * point[2],
            rotation[6] * point[0] + rotation[7] * point[1] + rotation[8] * point[2]};
}

} // namespace

int main() {
    constexpr double pi = 3.14159265358979323846;
    for (const double yawDegrees : {0.0, 37.0, 90.0, -90.0, 179.0}) {
        const double yaw = yawDegrees * pi / 180.0;
        const double cosine = std::cos(yaw);
        const double sine = std::sin(yaw);
        const BodyPose pose{{4.0, -7.0, 3.0},
                            {cosine, -sine, 0.0, sine, cosine, 0.0, 0.0, 0.0, 1.0}};
        const VehiclePlacement placement = openbus::rendering::makeYawPlacementFromPose(pose);
        if (placement.position != pose.position ||
            std::abs(placement.yawDegrees - yawDegrees) > 1.0e-9) {
            std::cerr << "Parked vehicle placement did not preserve chassis yaw\n";
            return 1;
        }
    }
    openbus::rendering::setPerspective(1280.0, 720.0, 60.0);
    const openbus::rendering::Matrix4& projection = openbus::rendering::projectionMatrix();
    const openbus::rendering::Matrix4 standaloneProjection =
        openbus::rendering::makePerspectiveMatrix(1280.0, 720.0, 60.0);
    if (projection != standaloneProjection ||
        !std::all_of(projection.begin(), projection.end(), [](double value) {
            return std::isfinite(value);
        }) || projection[10] <= -1.0001 || projection[10] >= -1.0) {
        std::cerr << "Standalone camera projection differs from the active perspective matrix\n";
        return 1;
    }
    const auto ndcDepth = [&](double viewSpaceZ) {
        const double clipZ = projection[10] * viewSpaceZ + projection[14];
        const double clipW = projection[11] * viewSpaceZ;
        return clipZ / clipW;
    };
    if (std::abs(ndcDepth(-0.1) + 1.0) > 1.0e-9 ||
        std::abs(ndcDepth(-10000.0) - 1.0) > 1.0e-9) {
        std::cerr << "Camera projection does not preserve the source near/far depth convention\n";
        return 1;
    }
    const auto diligentProjection =
        openbus::app::convertSourceProjectionToDiligent(projection);
    const auto diligentNearClip =
        openbus::rendering::transformPoint(diligentProjection, {0.0, 0.0, -0.1, 1.0});
    const auto diligentFarClip =
        openbus::rendering::transformPoint(diligentProjection, {0.0, 0.0, -10000.0, 1.0});
    const auto reversedFrustum =
        openbus::rendering::buildReversedZViewFrustum(diligentProjection);
    if (std::abs(diligentNearClip[2] / diligentNearClip[3] - 1.0) > 1.0e-9 ||
        std::abs(diligentFarClip[2] / diligentFarClip[3]) > 1.0e-9 ||
        openbus::rendering::sphereOutsideFrustum(reversedFrustum, {0.0, 0.0, -10.0, 1.0}, 0.0) ||
        !openbus::rendering::sphereOutsideFrustum(reversedFrustum, {0.0, 0.0, -0.05, 1.0},
                                                  0.0) ||
        !openbus::rendering::sphereOutsideFrustum(reversedFrustum, {0.0, 0.0, -10001.0, 1.0},
                                                  0.0)) {
        std::cerr << "Diligent reversed-Z projection or frustum is inconsistent\n";
        return 1;
    }
    const auto exteriorProjection =
        openbus::rendering::makePerspectiveMatrix(1280.0, 720.0, 60.0,
                                                  openbus::rendering::EXTERIOR_CAMERA_NEAR_PLANE_METERS);
    const auto exteriorNdcDepth = [&](double viewSpaceZ) {
        const double clipZ = exteriorProjection[10] * viewSpaceZ + exteriorProjection[14];
        const double clipW = exteriorProjection[11] * viewSpaceZ;
        return clipZ / clipW;
    };
    const double defaultDepthSpan =
        std::abs(ndcDepth(-1000.0) - ndcDepth(-1001.0));
    const double exteriorDepthSpan =
        std::abs(exteriorNdcDepth(-1000.0) - exteriorNdcDepth(-1001.0));
    if (std::abs(exteriorNdcDepth(-0.2) + 1.0) > 1.0e-9 ||
        std::abs(exteriorNdcDepth(-10000.0) - 1.0) > 1.0e-9 ||
        exteriorDepthSpan < defaultDepthSpan * 1.99) {
        std::cerr << "Exterior camera projection did not improve distant depth precision\n";
        return 1;
    }
    const auto cameraView = openbus::rendering::makeLookDirectionMatrix(
        {4.0, -7.0, 3.0}, {0.3, 0.8, -0.5}, {0.2, 0.1, 1.0});
    const auto recoveredCamera =
        openbus::rendering::cameraPoseFromViewMatrix(cameraView);
    const auto reconstructedView = openbus::rendering::makeLookDirectionMatrix(
        recoveredCamera.position, recoveredCamera.forward, recoveredCamera.up);
    if (!std::equal(cameraView.begin(), cameraView.end(), reconstructedView.begin(),
                    [](double left, double right) {
                        return std::abs(left - right) <= 1.0e-10;
                    })) {
        std::cerr << "Camera pose extraction did not preserve the view matrix\n";
        return 1;
    }
    try {
        static_cast<void>(openbus::rendering::makePerspectiveMatrix(1280.0, 0.0, 60.0));
        std::cerr << "Standalone camera projection accepted an invalid viewport height\n";
        return 1;
    } catch (const std::invalid_argument&) {
    }
    const auto frustum = openbus::rendering::buildViewFrustum(projection);
    if (!openbus::rendering::sphereOutsideFrustum(frustum, {40.0, 0.0, -10.0, 1.0}, 4.0) ||
        openbus::rendering::sphereOutsideFrustum(frustum, {12.0, 0.0, -10.0, 1.0}, 2.0)) {
        std::cerr << "Spotlight influence-sphere frustum test was not conservative\n";
        return 1;
    }
    const auto rotatedView = openbus::rendering::rotationMatrix(45.0, 0.0, 1.0, 0.0);
    const auto inverseView = openbus::rendering::rotationMatrix(-45.0, 0.0, 1.0, 0.0);
    const auto rotatedCenter = [&](double depth) {
        const auto point = openbus::rendering::transformPoint(inverseView, {0.0, 0.0, -depth, 1.0});
        return std::array<double, 3>{point[0], point[1], point[2]};
    };
    if (openbus::rendering::boxFullyBeyondNearPlane(frustum, rotatedView, rotatedCenter(1.3), 1.0) ||
        !openbus::rendering::boxFullyBeyondNearPlane(frustum, rotatedView, rotatedCenter(2.0), 1.0) ||
        openbus::rendering::boxFullyBeyondNearPlane(frustum, rotatedView, rotatedCenter(2.0), 0.0)) {
        std::cerr << "Occlusion proxy near-plane test is not conservative for rotated views\n";
        return 1;
    }
    const VehiclePlacement groundPlacement{{4.0, -7.0, 0.0}, 37.0};
    constexpr double modelOffsetZ = -0.4;
    constexpr double groundPlaneZ = 0.015;
    const VehiclePlacement modelRootPlacement =
        openbus::rendering::makeModelRootPlacement(groundPlacement, modelOffsetZ);
    const openbus::rendering::Matrix4 shadowTransform =
        openbus::rendering::makeGroundShadowTransform(modelRootPlacement, modelOffsetZ,
                                                       groundPlaneZ);
    const double shadowOriginWorldZ = modelRootPlacement.position[2] + modelOffsetZ +
                                      shadowTransform[14];
    if (std::abs(modelRootPlacement.position[2] - 0.4) > 1.0e-12 ||
        std::abs(shadowOriginWorldZ - groundPlaneZ) > 1.0e-12 ||
        shadowTransform[12] != 0.0 || shadowTransform[13] != 0.0) {
        std::cerr << "Static vehicle root or shadow was not aligned with its ground plane\n";
        return 1;
    }
    openbus::rendering::Matrix4 rotatedModelToWorld =
        openbus::rendering::translationMatrix({4.0, -7.0, 2.0});
    rotatedModelToWorld = openbus::rendering::multiplyMatrix4(
        rotatedModelToWorld, openbus::rendering::rotationMatrix(31.0, 0.0, 1.0, 0.0));
    const openbus::rendering::Matrix4 projectedShadowTransform =
        openbus::rendering::makeGroundShadowTransform(rotatedModelToWorld, groundPlaneZ);
    const openbus::rendering::Matrix4 projectedShadowWorld = openbus::rendering::multiplyMatrix4(
        rotatedModelToWorld, projectedShadowTransform);
    const auto projectedShadowOrigin =
        openbus::rendering::transformPoint(projectedShadowWorld, {0.0, 0.0, 0.0, 1.0});
    if (std::abs(projectedShadowOrigin[0] - rotatedModelToWorld[12]) > 1.0e-12 ||
        std::abs(projectedShadowOrigin[1] - rotatedModelToWorld[13]) > 1.0e-12 ||
        std::abs(projectedShadowOrigin[2] - groundPlaneZ) > 1.0e-12) {
        std::cerr << "Diligent vehicle fake shadow was not projected onto the ground plane\n";
        return 1;
    }

    const std::array<std::array<double, 9>, 4> chassisRotations = {{
        {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0},
        {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0},
        {0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0},
        {0.0, -1.0, 0.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0},
    }};
    const std::array<std::array<double, 3>, 4> wheelCenters = {{
        {3.2, 1.05, 0.48},
        {3.2, -1.05, 0.48},
        {-2.9, 1.1, 0.46},
        {-2.9, -1.1, 0.46},
    }};
    for (std::size_t index = 0; index < wheelCenters.size(); ++index) {
        BodyPose chassis;
        chassis.position = {12.0, -7.0, 4.0};
        chassis.rotation = chassisRotations[index];
        BodyPose wheel;
        const std::array<double, 3> wheelOffset =
            rotatePoint(chassis.rotation, wheelCenters[index]);
        for (std::size_t axis = 0; axis < wheel.position.size(); ++axis) {
            wheel.position[axis] = chassis.position[axis] + wheelOffset[axis];
        }
        wheel.rotation = chassis.rotation;
        const std::array<double, 3> modelCenter = {
            wheelCenters[index][0] + 0.07, wheelCenters[index][1] - 0.03,
            wheelCenters[index][2] + 0.02};
        constexpr double modelOffset = -0.35;
        const openbus::rendering::Matrix4 transform =
            openbus::rendering::makeOdeWheelAnimationTransform(chassis, wheel, modelCenter,
                                                                modelOffset);
        const std::array<double, 4> renderedCenter = openbus::rendering::transformPoint(
            transform, {modelCenter[0], modelCenter[1], modelCenter[2], 1.0});
        const std::array<double, 3> expectedCenter = {
            wheelCenters[index][0], wheelCenters[index][1],
            wheelCenters[index][2] - modelOffset};
        for (std::size_t axis = 0; axis < expectedCenter.size(); ++axis) {
            if (std::abs(renderedCenter[axis] - expectedCenter[axis]) > 1.0e-9) {
                std::cerr << "ODE wheel render transform moved the wheel center off its chassis "
                             "mount\n";
                return 1;
            }
        }
    }

    const double pan = 180.0 * pi / 180.0;
    const double tilt = -89.5 * pi / 180.0;
    const std::array<double, 3> direction = {
        std::cos(tilt) * std::cos(pan), std::cos(tilt) * std::sin(pan), std::sin(tilt)};
    const std::array<double, 3> up = {
        -std::sin(tilt) * std::cos(pan), -std::sin(tilt) * std::sin(pan), std::cos(tilt)};

    for (int step = 0; step < 32; ++step) {
        const double yaw = 2.0 * pi * step / 32.0;
        const std::array<double, 3> worldDirection = rotateZ(direction, yaw);
        const std::array<double, 3> worldUp = rotateZ(up, yaw);
        openbus::rendering::lookAt(0.0, 0.0, 0.0, worldDirection[0], worldDirection[1],
                                   worldDirection[2], worldUp[0], worldUp[1], worldUp[2]);
        const openbus::rendering::Matrix4& matrix = openbus::rendering::modelViewMatrix();
        const std::array<double, 3> actualUp = {matrix[1], matrix[5], matrix[9]};
        if (!std::all_of(matrix.begin(), matrix.end(), [](double value) {
                return std::isfinite(value);
            }) || dot(actualUp, worldUp) < 0.999999) {
            std::cerr << "Near-vertical camera basis changed during vehicle yaw\n";
            return 1;
        }
    }
    openbus::rendering::lookAt(4.0, -2.0, 7.0, 4.0, -2.0, 7.0);
    const openbus::rendering::Matrix4& coincidentView =
        openbus::rendering::modelViewMatrix();
    if (!std::all_of(coincidentView.begin(), coincidentView.end(), [](double value) {
            return std::isfinite(value);
        })) {
        std::cerr << "Coincident camera eye and target produced a non-finite view matrix\n";
        return 1;
    }

    using openbus::rendering::FreeCameraPose;
    const std::array<double, 3> forward = openbus::rendering::freeCameraForward(0.0, 0.0);
    if (std::abs(forward[0] - 1.0) > 1.0e-12 || std::abs(forward[1]) > 1.0e-12 ||
        std::abs(forward[2]) > 1.0e-12) {
        std::cerr << "Free camera yaw zero must face world +X\n";
        return 1;
    }
    const FreeCameraPose start{{1.0, 2.0, 3.0}, pi / 2.0, 0.0};
    const FreeCameraPose forwardStep =
        openbus::rendering::moveFreeCamera(start, 1.0, 0.0, 0.0, 0.1, 12.0);
    if (std::abs(forwardStep.position[0] - 1.0) > 1.0e-12 ||
        std::abs(forwardStep.position[1] - 3.2) > 1.0e-12 ||
        std::abs(forwardStep.position[2] - 3.0) > 1.0e-12) {
        std::cerr << "Free camera forward movement did not follow its world-space heading\n";
        return 1;
    }
    const FreeCameraPose strafeRight =
        openbus::rendering::moveFreeCamera(FreeCameraPose{{}, 0.0, 0.0}, 0.0, 1.0, 0.0,
                                           0.1, 12.0);
    const FreeCameraPose strafeLeft =
        openbus::rendering::moveFreeCamera(FreeCameraPose{{}, 0.0, 0.0}, 0.0, -1.0, 0.0,
                                           0.1, 12.0);
    if (std::abs(strafeRight.position[1] + 1.2) > 1.0e-12 ||
        std::abs(strafeLeft.position[1] - 1.2) > 1.0e-12) {
        std::cerr << "Free camera left/right strafe direction is reversed\n";
        return 1;
    }
    const FreeCameraPose diagonalStep =
        openbus::rendering::moveFreeCamera(start, 1.0, 1.0, 0.0, 0.1, 12.0);
    const double diagonalDistance = std::sqrt(
        std::pow(diagonalStep.position[0] - start.position[0], 2.0) +
        std::pow(diagonalStep.position[1] - start.position[1], 2.0) +
        std::pow(diagonalStep.position[2] - start.position[2], 2.0));
    if (std::abs(diagonalDistance - 1.2) > 1.0e-12) {
        std::cerr << "Free camera diagonal movement exceeded normal movement speed\n";
        return 1;
    }
    const FreeCameraPose clampedStep =
        openbus::rendering::moveFreeCamera(start, 0.0, 0.0, 1.0, 4.0, 12.0);
    if (std::abs(clampedStep.position[2] - 6.0) > 1.0e-12) {
        std::cerr << "Free camera movement did not cap long frame-time steps\n";
        return 1;
    }
    {
        using openbus::rendering::mirrorReflectionDirection;
        const auto near = [](const std::array<double, 3>& left,
                             const std::array<double, 3>& right) {
            return std::abs(left[0] - right[0]) < 1.0e-9 && std::abs(left[1] - right[1]) < 1.0e-9 &&
                   std::abs(left[2] - right[2]) < 1.0e-9;
        };
        // Mirror at the origin seen head-on from -X, so it shows straight back toward -X.
        const std::array<double, 3> mirror = {0.0, 0.0, 0.0};
        const std::array<double, 3> authored = {-1.0, 0.0, 0.0};
        const std::array<double, 3> referenceEye = {-1.0, 0.0, 0.0};
        if (!near(mirrorReflectionDirection(mirror, authored, referenceEye, referenceEye),
                  authored)) {
            std::cerr << "Mirror direction changed for the reference viewer\n";
            return 1;
        }
        // Moving the viewer to +Y swings the reflected view to -Y (angle of incidence equals
        // angle of reflection).
        const std::array<double, 3> shifted =
            mirrorReflectionDirection(mirror, authored, referenceEye, {-1.0, 1.0, 0.0});
        const double inverseRoot2 = 1.0 / std::sqrt(2.0);
        if (!near(shifted, {-inverseRoot2, -inverseRoot2, 0.0})) {
            std::cerr << "Mirror direction did not follow the viewer position\n";
            return 1;
        }
        // A viewer behind the mirror plane keeps the authored direction.
        if (!near(mirrorReflectionDirection(mirror, authored, referenceEye, {1.0, 0.5, 0.0}),
                  authored) ||
            !near(mirrorReflectionDirection(mirror, authored, mirror, {-1.0, 1.0, 0.0}),
                  authored)) {
            std::cerr << "Degenerate mirror inputs did not fall back to the authored direction\n";
            return 1;
        }
    }
    return 0;
}