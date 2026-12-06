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
