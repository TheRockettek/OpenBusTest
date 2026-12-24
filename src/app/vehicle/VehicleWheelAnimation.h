#pragma once

#include <charconv>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string_view>
#include <system_error>

namespace openbus::app::vehicle {

inline std::optional<std::size_t> wheelAnimationAxleIndex(std::string_view variable,
                                                          std::string_view prefix) noexcept {
    if (prefix.empty() || !variable.starts_with(prefix)) {
        return std::nullopt;
    }

    const std::size_t sideSeparator = variable.find('_', prefix.size());
    if (sideSeparator == std::string_view::npos ||
        (variable.substr(sideSeparator + 1) != "l" && variable.substr(sideSeparator + 1) != "r")) {
        return std::nullopt;
    }

    std::size_t axleIndex = 0;
    const char* const begin = variable.data() + prefix.size();
    const char* const end = variable.data() + sideSeparator;
    const auto [parsedEnd, error] = std::from_chars(begin, end, axleIndex);
    if (error != std::errc{} || parsedEnd != end) {
        return std::nullopt;
    }
    return axleIndex;
}

inline bool wheelAnimationSteersAxle(std::string_view variable, std::size_t axleIndex) noexcept {
    const auto variableAxle = wheelAnimationAxleIndex(variable, "axle_steering_");
    return variableAxle.has_value() && *variableAxle == axleIndex;
}

inline double trafficWheelSteeringAngle(double routeCurvaturePerMeter, double wheelbaseMeters,
                                        double sideOffsetMeters) noexcept {
    const double physicalCurvaturePerMeter = -routeCurvaturePerMeter;
    // The usual +90-degree steering origin rotates opposite world yaw.
    return -std::atan2(wheelbaseMeters * physicalCurvaturePerMeter,
                       1.0 - physicalCurvaturePerMeter * sideOffsetMeters);
}

} // namespace openbus::app::vehicle
