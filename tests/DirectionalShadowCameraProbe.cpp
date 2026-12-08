#include "render/DirectionalShadowCamera.h"

#include "render/MatrixMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

} // namespace

int main() {
    try {
        using namespace openbus::rendering;
        const Matrix4 view = makeLookDirectionMatrix({0.0, -8.0, 2.0}, {0.0, 1.0, 0.0},
                                                     {0.0, 0.0, 1.0});
        const Matrix4 projection = makePerspectiveMatrix(1920.0, 1080.0, 70.0, 0.2);
        const auto cascades = makeDirectionalShadowCascadeCameras(
            view, projection, 0.2, 1200.0, {-0.3, 0.4, 0.8}, 1024, 0.0F);

        require(cascades.size() == DIRECTIONAL_SHADOW_CASCADE_COUNT,
                "directional shadows must produce all cascades");
        double previousSplit = 0.2;
        for (const auto& cascade : cascades) {
            require(cascade.splitDepth > previousSplit &&
                        cascade.splitDepth <= 1200.0,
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
                const auto nearWorld =
                    transformPoint(worldFromLight, {0.0, 0.0, -nearDepth, 1.0});
                const auto farWorld =
                    transformPoint(worldFromLight, {0.0, 0.0, -farDepth, 1.0});
                const auto nearNdc = transformPoint(cascade.clipFromWorld, nearWorld);
                const auto farNdc = transformPoint(cascade.clipFromWorld, farWorld);
                require(std::abs(nearNdc[2] / nearNdc[3] - minimumNdcZ) < 1.0e-8 &&
                            std::abs(farNdc[2] / farNdc[3] - 1.0) < 1.0e-8,
                        "cascade depth endpoints must map to the device NDC convention");
            }
        }

        bool rejected = false;
        try {
            static_cast<void>(makeDirectionalShadowCascadeCameras(
                view, projection, 0.2, 0.2, {-0.3, 0.4, 0.8}, 1024, 0.0F));
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "shadow distance must exceed the camera near plane");

        rejected = false;
        try {
            static_cast<void>(makeDirectionalShadowCascadeCameras(
                view, projection, 0.2, 1200.0, {0.0, 0.0, 0.0}, 1024, 0.0F));
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "zero sun direction must be rejected");

        std::cout << "Directional shadow camera checks passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Directional shadow camera probe failed: " << error.what() << '\n';
        return 1;
    }
}
