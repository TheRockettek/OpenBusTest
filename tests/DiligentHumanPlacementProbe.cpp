#include "app/traffic/PassengerApproach.h"
#include "app/render/DiligentFrameRenderer.h"
#include "app/human/DiligentHumanBridge.h"
#include "app/window/DiligentWindowBridge.h"

#include <GLFW/glfw3.h>

#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool approximatelyEqual(double actual, double expected) {
    return std::abs(actual - expected) < 1.0e-6;
}

} // namespace

int main() {
    if (glfwInit() != GLFW_TRUE || glfwVulkanSupported() != GLFW_TRUE) {
        std::cerr << "Diligent human placement probe skipped: Vulkan is unavailable\n";
        glfwTerminate();
        return 77;
    }
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    GLFWwindow* const window = glfwCreateWindow(64, 64, "Human placement probe", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "Diligent human placement probe skipped: hidden window unavailable\n";
        glfwTerminate();
        return 77;
    }

    int result = 0;
    try {
        using namespace openbus::rendering;
        const auto configuration = openbus::app::makeDiligentWindowConfiguration(*window, 64, 64);
        DiligentFrameRenderer renderer(*window, configuration.nativeWindow,
                                       configuration.swapChainDesc);
        HumanTrafficRenderSource source;
        source.joints.hip = {0.1, 0.0, 0.9};
        source.joints.knee = {0.1, 0.0, 0.5};
        source.seatHeight = 0.8;
        source.geometry.verticesByMaterial[0] = {
            {0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F}, {0.0F, 1.0F, 0.0F}};
        require(prepareDiligentHumanAsset(renderer, "passenger", source),
                "human asset preparation failed");

        openbus::map::MapTrafficPose trafficPose;
        trafficPose.position = {2.0, 3.0, 4.0};
        const auto prepare = [&](const DiligentPassengerAnimation& animation) {
            return prepareDiligentHumanTrafficPlacement(
                renderer, "passenger", source, trafficPose, 0.0, animation.gaitWeight,
                animation.seat, 1.0, {1, 0, 0}, {1, 0});
        };
        const auto walking = makeDiligentPassengerAnimation(
            0.45, openbus::app::passengerSeatTransition(0.4, true, true));
        const auto sitting = makeDiligentPassengerAnimation(
            0.45, openbus::app::passengerSeatTransition(0.9, true, true));
        const auto standingUp = makeDiligentPassengerAnimation(
            0.45, openbus::app::passengerSeatTransition(0.1, false, true));
        const auto occupied = makeDiligentPassengerAnimation(0.45, {1.0, 1.0});
        require(approximatelyEqual(walking.pathProgress, 0.5) &&
                    approximatelyEqual(walking.gaitWeight, 1.0) &&
                    approximatelyEqual(sitting.pathProgress, 1.0) &&
                    approximatelyEqual(sitting.gaitWeight, 0.5) &&
                    approximatelyEqual(standingUp.gaitWeight, 0.5) &&
                    approximatelyEqual(occupied.gaitWeight, 0.0),
                "passenger walking and sitting state is not passed to the renderer");
        const auto standing = prepare(walking);
        const auto halfway = prepare(sitting);
        const auto alighting = prepare(standingUp);
        const auto seated = prepare(occupied);
        const auto standingPosition = prepare(makeDiligentPassengerAnimation(0.0, {1.0, 1.0}));
        require(standing && halfway && alighting && seated && standingPosition,
                "human placement is missing");
        require(!standing->seated && halfway->seated && seated->seated &&
                    alighting->seated && !standingPosition->seated,
                "seated and standing positions select the wrong human skin");
        require(approximatelyEqual(standing->worldTransform[14], 4.0) &&
                    approximatelyEqual(halfway->worldTransform[14], 4.0 + (0.45 - 0.8) * 0.5) &&
                    approximatelyEqual(seated->worldTransform[14], 4.0 + 0.45 - 0.8) &&
                    approximatelyEqual(standingPosition->worldTransform[14], 4.0),
                "sitting height does not follow the configured seat transition");
        const auto leg = humanBoneSlotIndex(HumanBoneSlot::LeftUpperLeg);
        require(approximatelyEqual(standing->currentPose[leg][5], 1.0) &&
                    approximatelyEqual(halfway->currentPose[leg][5], std::sqrt(0.5)) &&
                    approximatelyEqual(seated->currentPose[leg][5], 0.0) &&
                    approximatelyEqual(standingPosition->currentPose[leg][5], 1.0),
                "the passenger's thigh does not bend during the seated transition");
        renderer.waitForIdle();
        std::cout << "Diligent human placement checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "Diligent human placement probe failed: " << error.what() << '\n';
        result = 1;
    }
    glfwDestroyWindow(window);
    glfwTerminate();
    return result;
}
