#include "app/traffic/AiDriverPlacement.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool near(double actual, double expected) {
    return std::abs(actual - expected) <= 1.0e-9;
}

} // namespace

int main() {
    try {
        PassengerCabinPosition driverPosition;
        driverPosition.position = {1.0, 2.0, 3.0};
        driverPosition.seatHeight = 0.7;
        driverPosition.rotationDegrees = 25.0;
        driverPosition.driver = true;

        openbus::map::MapTrafficPose vehiclePose;
        vehiclePose.position = {10.0, 20.0, 30.0};
        vehiclePose.headingRadians = std::acos(-1.0) / 2.0;

        const auto placement = openbus::app::makeAiDriverPlacement("Humans/Driver.hum",
                                                                   driverPosition, vehiclePose, 42);
        require(placement.has_value(), "valid AI driver placement was rejected");
        require(placement->modelPath == std::filesystem::path("Humans/Driver.hum"),
                "AI driver model path changed");
        require(near(placement->pose.position[0], 12.0) &&
                    near(placement->pose.position[1], 19.0) &&
                    near(placement->pose.position[2], 32.3),
                "AI driver was not placed at the configured driver seat");
        require(near(placement->pose.headingRadians,
                     vehiclePose.headingRadians +
                         driverPosition.rotationDegrees * std::acos(-1.0) / 180.0),
                "AI driver seat rotation was not applied");
        require(near(placement->seatHeightMeters, driverPosition.seatHeight),
                "AI driver seated posture lost the configured seat height");
        require(placement->motionKey == openbus::app::aiDriverMotionObjectKey(42) &&
                    placement->motionKey != openbus::app::seatedPassengerMotionObjectKey(42, 0),
                "AI driver motion history key is unstable or collides with a passenger");
        require(
            !openbus::app::makeAiDriverPlacement({}, driverPosition, vehiclePose, 42).has_value(),
            "AI driver placement accepted an empty model path");
        require(
            !openbus::app::makeAiDriverPlacement("Humans/Driver.hum", std::nullopt, vehiclePose, 42)
                 .has_value(),
            "AI driver placement accepted a missing driver seat");
        driverPosition.driver = false;
        require(!openbus::app::makeAiDriverPlacement("Humans/Driver.hum", driverPosition,
                                                     vehiclePose, 42)
                     .has_value(),
                "AI driver placement accepted a passenger seat");

        std::cout << "AI driver placement probe passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "AI driver placement probe failed: " << error.what() << '\n';
        return 1;
    }
}
