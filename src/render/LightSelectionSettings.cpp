#include "render/LightSelectionSettings.h"

#include "core/Environment.h"
#include "core/Logger.h"

#include <charconv>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

namespace openbus::rendering {
namespace {

std::size_t readVehicleSpotlightLimit() {
    constexpr std::size_t maximum =
        static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max()) / 3;
    const char* setting = openbus::getEnvironment("OPENBUS_VEHICLE_SPOTLIGHT_LIMIT");
    if (setting == nullptr) {
        return maximum;
    }

    const std::string_view value(setting);
    std::uint32_t parsed = 0;
    const auto [end, error] = std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (error != std::errc{} || end != value.data() + value.size() || parsed > maximum) {
        gameLog.Warning("OPENBUS_VEHICLE_SPOTLIGHT_LIMIT must be an integer from 0 to " +
                        std::to_string(maximum) + "; using default limit " +
                        std::to_string(maximum));
        return maximum;
    }
    gameLog.Log("OPENBUS_VEHICLE_SPOTLIGHT_LIMIT set to " + std::to_string(parsed));
    return parsed;
}

} // namespace

std::size_t vehicleSpotlightSelectionLimit() {
    static const std::size_t limit = readVehicleSpotlightLimit();
    return limit;
}

} // namespace openbus::rendering
