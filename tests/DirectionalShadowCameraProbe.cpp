#include "render/camera/DirectionalShadowCamera.h"

#include "render/math/MatrixMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template <typename Operation>
void requireInvalidArgument(Operation operation, const char* message) {
    try {
        operation();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error(message);
}

void requireCascadeFrustumCoverage(
    const openbus::rendering::Matrix4& cameraView,
    const openbus::rendering::Matrix4& cameraProjection, double cameraNearPlane,
    const std::array<openbus::rendering::DirectionalShadowCascadeCamera,
                     openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT>& cascades,
    double minimumNdcZ) {
    using namespace openbus::rendering;
    Matrix4 worldFromView;
    require(invertAffineMatrix(cameraView, worldFromView),
            "camera view must be invertible for cascade coverage checks");

    double cascadeNear = cameraNearPlane;
    for (const auto& cascade : cascades) {
        const double halfWidthScale = 1.0 / std::abs(cameraProjection[0]);
        const double halfHeightScale = 1.0 / std::abs(cameraProjection[5]);
        for (const double depth : {cascadeNear, cascade.splitDepth}) {
            const double halfWidth = depth * halfWidthScale;
            const double halfHeight = depth * halfHeightScale;
            for (const double xSign : {-1.0, 1.0}) {
                for (const double ySign : {-1.0, 1.0}) {
                    const auto world = transformPoint(
                        worldFromView, {xSign * halfWidth, ySign * halfHeight, -depth, 1.0});
                    const auto clip = transformPoint(cascade.clipFromWorld, world);
                    require(std::abs(clip[3]) > 1.0e-12,
                            "cascade frustum corner has invalid homogeneous depth");
                    const double ndcX = clip[0] / clip[3];
                    const double ndcY = clip[1] / clip[3];
                    const double ndcZ = clip[2] / clip[3];
                    require(ndcX >= -1.0 - 1.0e-8 && ndcX <= 1.0 + 1.0e-8 &&
                                ndcY >= -1.0 - 1.0e-8 && ndcY <= 1.0 + 1.0e-8 &&
                                ndcZ >= minimumNdcZ - 1.0e-8 && ndcZ <= 1.0 + 1.0e-8,
                            "shadow cascade must contain every camera-frustum corner");
                }
            }
        }
        cascadeNear = cascade.splitDepth;
    }
}

} // namespace

int main() {
    try {
        using namespace openbus::rendering;
        const Matrix4 view =
            makeLookDirectionMatrix({0.0, -8.0, 2.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0});
        const Matrix4 projection = makePerspectiveMatrix(1920.0, 1080.0, 70.0, 0.2);
        const auto cascades = makeDirectionalShadowCascadeCameras(view, projection, 0.2, 1200.0,
                                                                  {-0.3, 0.4, 0.8}, 1024, 0.0F);

        require(cascades.size() == DIRECTIONAL_SHADOW_CASCADE_COUNT,
                "directional shadows must produce all cascades");
        double previousSplit = 0.2;
        for (const auto& cascade : cascades) {
            require(cascade.splitDepth > previousSplit && cascade.splitDepth <= 1200.0,
                    "cascade split depths must increase within the shadow distance");
            require(std::all_of(cascade.clipFromWorld.begin(), cascade.clipFromWorld.end(),
                                [](double value) { return std::isfinite(value); }),
                    "cascade clip matrix must be finite");
            previousSplit = cascade.splitDepth;
        }
        require(std::abs(cascades.back().splitDepth - 1200.0) < 1.0e-8,
                "the final cascade must reach the requested shadow distance");

        for (const double splitDepth : {cascades[0].splitDepth, cascades[1].splitDepth}) {
            const double blendStart = directionalShadowCascadeBlendStart(splitDepth);
            const double midpoint = (blendStart + splitDepth) * 0.5;
            require(blendStart < splitDepth &&
                        directionalShadowCascadeBlendWeight(blendStart, splitDepth) == 0.0 &&
                        directionalShadowCascadeBlendWeight(blendStart - 1.0, splitDepth) == 0.0,
                    "cascade blending must start smoothly before each split");
            require(std::abs(directionalShadowCascadeBlendWeight(midpoint, splitDepth) - 0.5) <
                            1.0e-12 &&
                        directionalShadowCascadeBlendWeight(splitDepth, splitDepth) == 1.0 &&
                        directionalShadowCascadeBlendWeight(splitDepth + 1.0, splitDepth) == 1.0,
                    "cascade blending must reach the adjacent cascade at the split boundary");
        }
        require(std::abs(directionalShadowCascadeBlendStart(20.0) - 18.0) < 1.0e-12,
                "cascade blending must retain its minimum transition width");
        require(DIRECTIONAL_SHADOW_RECEIVER_DEPTH_BIAS == 0.00075F,
                "receiver bias must use the tuned corrected-depth value");

        for (const float minimumNdcZ : {-1.0F, 0.0F}) {
            const auto conventionCascades = makeDirectionalShadowCascadeCameras(
                view, projection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024, minimumNdcZ);
            for (const auto& cascade : conventionCascades) {
                Matrix4 worldFromLight;
                require(invertAffineMatrix(cascade.view, worldFromLight),
                        "directional shadow view must be invertible");
                const double depthRange = -2.0 / cascade.projection[10];
                const double depthSum = -cascade.projection[14] * depthRange;
                const double nearDepth = (depthSum - depthRange) * 0.5;
                const double farDepth = (depthSum + depthRange) * 0.5;
                const auto nearWorld = transformPoint(worldFromLight, {0.0, 0.0, -nearDepth, 1.0});
                const auto farWorld = transformPoint(worldFromLight, {0.0, 0.0, -farDepth, 1.0});
                const auto nearNdc = transformPoint(cascade.clipFromWorld, nearWorld);
                const auto farNdc = transformPoint(cascade.clipFromWorld, farWorld);
                require(std::abs(nearNdc[2] / nearNdc[3] - minimumNdcZ) < 1.0e-8 &&
                            std::abs(farNdc[2] / farNdc[3] - 1.0) < 1.0e-8,
                        "cascade depth endpoints must map to the device NDC convention");
            }
            requireCascadeFrustumCoverage(view, projection, 0.2, conventionCascades, minimumNdcZ);
        }

        const std::array<std::array<double, 3>, 5> sunDirections{{
            {-0.3, 0.4, 0.8},
            {0.0, 0.0, 1.0},
            {0.0, 0.0, -1.0},
            {1.0, 0.0, 0.0},
            {0.2, -0.3, 0.929},
        }};
        for (const auto& sunDirection : sunDirections) {
            for (const unsigned int resolution : {64U, 1024U, 4096U, 8192U}) {
                for (const float minimumNdcZ : {-1.0F, 0.0F}) {
                    const auto variedCascades = makeDirectionalShadowCascadeCameras(
                        view, projection, 0.2, 1200.0, sunDirection, resolution, minimumNdcZ);
                    requireCascadeFrustumCoverage(view, projection, 0.2, variedCascades,
                                                  minimumNdcZ);
                }
            }
        }

        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, projection, 0.2, 0.2, {-0.3, 0.4, 0.8}, 1024, 0.0F));
            },
            "shadow distance must exceed the camera near plane");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(view, projection, 0.2, 1200.0,
                                                                      {0.0, 0.0, 0.0}, 1024, 0.0F));
            },
            "zero sun direction must be rejected");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    Matrix4{}, projection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024, 0.0F));
            },
            "singular camera views must be rejected");

        auto zeroWidthProjection = projection;
        zeroWidthProjection[0] = 0.0;
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, zeroWidthProjection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024, 0.0F));
            },
            "zero-width camera projections must be rejected");
        auto zeroHeightProjection = projection;
        zeroHeightProjection[5] = 0.0;
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, zeroHeightProjection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024, 0.0F));
            },
            "zero-height camera projections must be rejected");

        auto nonFiniteView = view;
        nonFiniteView[12] = std::numeric_limits<double>::quiet_NaN();
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    nonFiniteView, projection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024, 0.0F));
            },
            "non-finite camera views must be rejected");
        auto nonFiniteProjection = projection;
        nonFiniteProjection[14] = std::numeric_limits<double>::infinity();
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, nonFiniteProjection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024, 0.0F));
            },
            "non-finite camera projections must be rejected");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, projection, std::numeric_limits<double>::quiet_NaN(), 1200.0,
                    {-0.3, 0.4, 0.8}, 1024, 0.0F));
            },
            "non-finite camera near planes must be rejected");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, projection, 0.2, std::numeric_limits<double>::infinity(),
                    {-0.3, 0.4, 0.8}, 1024, 0.0F));
            },
            "non-finite shadow distances must be rejected");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, projection, 0.2, 1200.0,
                    {std::numeric_limits<double>::infinity(), 0.4, 0.8}, 1024, 0.0F));
            },
            "non-finite sun directions must be rejected");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(view, projection, 0.2, 1200.0,
                                                                      {-0.3, 0.4, 0.8}, 63, 0.0F));
            },
            "shadow resolutions below the supported range must be rejected");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, projection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 8193, 0.0F));
            },
            "shadow resolutions above the supported range must be rejected");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, projection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024, -0.5F));
            },
            "unsupported NDC depth conventions must be rejected");
        requireInvalidArgument(
            [&] {
                static_cast<void>(makeDirectionalShadowCascadeCameras(
                    view, projection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024,
                    std::numeric_limits<float>::quiet_NaN()));
            },
            "non-finite NDC depth conventions must be rejected");

        require(directionalShadowCascadeBlendWeight(std::numeric_limits<double>::quiet_NaN(),
                                                    cascades[0].splitDepth) == 0.0 &&
                    directionalShadowCascadeBlendWeight(
                        cascades[0].splitDepth, std::numeric_limits<double>::infinity()) == 0.0,
                "cascade blending must reject non-finite depth inputs");

        std::cout << "Directional shadow camera checks passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Directional shadow camera probe failed: " << error.what() << '\n';
        return 1;
    }
}
