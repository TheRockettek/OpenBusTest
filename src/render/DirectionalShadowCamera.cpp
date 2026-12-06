#include "render/DirectionalShadowCamera.h"

#include "render/MatrixMath.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace openbus::rendering {
namespace {

constexpr double splitBlend = 0.65;
constexpr double depthPadding = 200.0;

bool finiteMatrix(const Matrix4& matrix) {
    return std::all_of(matrix.begin(), matrix.end(),
                       [](double value) { return std::isfinite(value); });
}

Matrix4 directionalOrthographicProjection(double radius, double nearPlane, double farPlane) {
    const double extent = 2.0 * radius;
    return {2.0 / extent,
            0.0,
            0.0,
            0.0,
            0.0,
            2.0 / extent,
            0.0,
            0.0,
            0.0,
            0.0,
            -2.0 / (farPlane - nearPlane),
            0.0,
            0.0,
            0.0,
            -(farPlane + nearPlane) / (farPlane - nearPlane),
            1.0};
}

} // namespace

std::array<DirectionalShadowCascadeCamera, DIRECTIONAL_SHADOW_CASCADE_COUNT>
makeDirectionalShadowCascadeCameras(const Matrix4& cameraView, const Matrix4& cameraProjection,
                                    double cameraNearPlane, double shadowDistance,
                                    const std::array<double, 3>& sunDirection,
                                    unsigned int shadowResolution, float minimumNdcZ) {
    if (!finiteMatrix(cameraView) || !finiteMatrix(cameraProjection) ||
        !std::isfinite(cameraNearPlane) || cameraNearPlane <= 0.0 ||
        !std::isfinite(shadowDistance) || shadowDistance <= cameraNearPlane ||
        !std::all_of(sunDirection.begin(), sunDirection.end(),
                     [](double value) { return std::isfinite(value); }) ||
        std::hypot(sunDirection[0], sunDirection[1], sunDirection[2]) <= 1.0e-12 ||
        shadowResolution < 64 || shadowResolution > 8192 || !std::isfinite(minimumNdcZ) ||
        minimumNdcZ < 0.0F || minimumNdcZ >= 1.0F || !std::isfinite(cameraProjection[0]) ||
        !std::isfinite(cameraProjection[5]) || std::abs(cameraProjection[0]) <= 1.0e-12 ||
        std::abs(cameraProjection[5]) <= 1.0e-12) {
        throw std::invalid_argument("Invalid directional shadow camera parameters");
    }

    Matrix4 worldFromView;
    if (!invertAffineMatrix(cameraView, worldFromView)) {
        throw std::invalid_argument("Directional shadows require an invertible camera view");
    }
    const double directionLength = std::hypot(sunDirection[0], sunDirection[1], sunDirection[2]);
    const std::array<double, 3> lightForward = {-sunDirection[0] / directionLength,
                                                -sunDirection[1] / directionLength,
                                                -sunDirection[2] / directionLength};
    const std::array<double, 3> up = std::abs(lightForward[2]) > 0.95
                                         ? std::array<double, 3>{0.0, 1.0, 0.0}
                                         : std::array<double, 3>{0.0, 0.0, 1.0};

    std::array<DirectionalShadowCascadeCamera, DIRECTIONAL_SHADOW_CASCADE_COUNT> cascades;
    double cascadeNear = cameraNearPlane;
    const double projectionX = std::abs(cameraProjection[0]);
    const double projectionY = std::abs(cameraProjection[5]);
    for (std::size_t cascadeIndex = 0; cascadeIndex < cascades.size(); ++cascadeIndex) {
        const double normalizedEnd =
            static_cast<double>(cascadeIndex + 1) / static_cast<double>(cascades.size());
        const double logarithmicEnd =
            cameraNearPlane * std::pow(shadowDistance / cameraNearPlane, normalizedEnd);
        const double linearEnd =
            cameraNearPlane + (shadowDistance - cameraNearPlane) * normalizedEnd;
        const double cascadeFar = splitBlend * logarithmicEnd + (1.0 - splitBlend) * linearEnd;

        std::array<std::array<double, 3>, 8> corners = {};
        std::size_t cornerIndex = 0;
        for (const double depth : {cascadeNear, cascadeFar}) {
            const double halfWidth = depth / projectionX;
            const double halfHeight = depth / projectionY;
            for (const double xSign : {-1.0, 1.0}) {
                for (const double ySign : {-1.0, 1.0}) {
                    const auto world = transformPoint(
                        worldFromView, {xSign * halfWidth, ySign * halfHeight, -depth, 1.0});
                    corners[cornerIndex++] = {world[0], world[1], world[2]};
                }
            }
        }

        std::array<double, 3> center = {};
        for (const auto& corner : corners) {
            for (std::size_t component = 0; component < center.size(); ++component) {
                center[component] += corner[component] / static_cast<double>(corners.size());
            }
        }
        const double radius =
            std::max(1.0, std::sqrt(std::accumulate(corners.begin(), corners.end(), 0.0,
                                                    [&center](double maximum, const auto& corner) {
                                                        const double dx = corner[0] - center[0];
                                                        const double dy = corner[1] - center[1];
                                                        const double dz = corner[2] - center[2];
                                                        return std::max(maximum, dx * dx + dy * dy +
                                                                                     dz * dz);
                                                    })));

        auto lightView =
            makeLookDirectionMatrix({center[0] - lightForward[0] * (radius + depthPadding),
                                     center[1] - lightForward[1] * (radius + depthPadding),
                                     center[2] - lightForward[2] * (radius + depthPadding)},
                                    lightForward, up);
        const auto centerInLight =
            transformPoint(lightView, {center[0], center[1], center[2], 1.0});
        const double texelSize = 2.0 * radius / static_cast<double>(shadowResolution);
        const double snappedX = std::round(centerInLight[0] / texelSize) * texelSize;
        const double snappedY = std::round(centerInLight[1] / texelSize) * texelSize;
        lightView[12] += snappedX - centerInLight[0];
        lightView[13] += snappedY - centerInLight[1];

        double minimumLightZ = std::numeric_limits<double>::infinity();
        double maximumLightZ = -std::numeric_limits<double>::infinity();
        for (const auto& corner : corners) {
            const auto lightPosition =
                transformPoint(lightView, {corner[0], corner[1], corner[2], 1.0});
            minimumLightZ = std::min(minimumLightZ, lightPosition[2]);
            maximumLightZ = std::max(maximumLightZ, lightPosition[2]);
        }
        const double nearPlane = std::max(0.1, -maximumLightZ - depthPadding);
        const double farPlane = -minimumLightZ + depthPadding;
        if (!std::isfinite(nearPlane) || !std::isfinite(farPlane) || farPlane <= nearPlane) {
            throw std::invalid_argument("Directional shadow cascade has invalid depth bounds");
        }
        const Matrix4 projection = directionalOrthographicProjection(radius, nearPlane, farPlane);
        const Matrix4 zAdjustment = {1.0,
                                     0.0,
                                     0.0,
                                     0.0,
                                     0.0,
                                     1.0,
                                     0.0,
                                     0.0,
                                     0.0,
                                     0.0,
                                     (1.0 - minimumNdcZ) * 0.5,
                                     0.0,
                                     0.0,
                                     0.0,
                                     (1.0 + minimumNdcZ) * 0.5,
                                     1.0};
        const Matrix4 clipFromWorld =
            multiplyMatrix4(zAdjustment, multiplyMatrix4(projection, lightView));
        if (!finiteMatrix(lightView) || !finiteMatrix(projection) || !finiteMatrix(clipFromWorld)) {
            throw std::invalid_argument("Directional shadow cascade matrix is not finite");
        }
        cascades[cascadeIndex] = {lightView, projection, clipFromWorld, cascadeFar};
        cascadeNear = cascadeFar;
    }
    return cascades;
}

} // namespace openbus::rendering
