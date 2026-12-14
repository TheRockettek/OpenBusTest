#pragma once

#include "app/traffic/PassengerCabinPath.h"
#include "app/traffic/PassengerMotionKeys.h"

#include <cmath>
#include <filesystem>
#include <optional>

namespace openbus::app {

struct AiDriverPlacement {
    std::filesystem::path modelPath;
    openbus::map::MapTrafficPose pose;
    double seatHeightMeters = 0.0;
    openbus::rendering::MotionObjectKey motionKey;
};

[[nodiscard]] inline std::optional<AiDriverPlacement>
makeAiDriverPlacement(const std::filesystem::path& modelPath,
                      const std::optional<PassengerCabinPosition>& driverPosition,
                      const openbus::map::MapTrafficPose& vehiclePose,
                      std::uint64_t vehicleMotionObjectId) {
    if (modelPath.empty() || !driverPosition || !driverPosition->driver ||
        !std::isfinite(driverPosition->seatHeight) || driverPosition->seatHeight <= 0.0) {
        return std::nullopt;
    }

    return AiDriverPlacement{modelPath, passengerCabinSeatPose(vehiclePose, *driverPosition),
                             driverPosition->seatHeight,
                             aiDriverMotionObjectKey(vehicleMotionObjectId)};
}

} // namespace openbus::app
