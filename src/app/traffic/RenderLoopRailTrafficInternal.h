#pragma once

#include "app/vehicle/VehicleDefinition.h"
#include "map/traffic/MapTrafficRuntime.h"

#include <algorithm>
#include <cctype>
#include <numbers>
#include <string>

namespace openbus::app::rail_internal {

inline std::string lowercaseRailPath(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return value;
}

inline VehiclePlacement placementForRailPose(const openbus::map::MapTrafficPose& pose) {
    return {pose.position, openbus::map::mapTrafficHeadingToVehicleYawDegrees(pose.headingRadians),
            pose.pitchRadians * 180.0 / std::numbers::pi,
            pose.rollRadians * 180.0 / std::numbers::pi};
}

} // namespace openbus::app::rail_internal
