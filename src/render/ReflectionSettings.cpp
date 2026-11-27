#include "render/ReflectionSettings.h"

#include "core/Environment.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"

#include <charconv>
#include <cmath>
#include <string_view>

namespace openbus::rendering {

bool reflectionTransparentEnabled() {
    static const bool enabled = [] {
        const char* value = openbus::getEnvironment("OPENBUS_REFLECTION_TRANSPARENT");
        return value == nullptr || parseEnabledFlag(value);
    }();
    return enabled;
}

float configuredReflectionAmbientFloor() {
    static const float floor = [] {
        constexpr float defaultFloor = 0.25F;
        const char* setting = openbus::getEnvironment("OPENBUS_REFLECTION_AMBIENT_FLOOR");
        if (setting == nullptr) {
            return defaultFloor;
        }

        const std::string_view value(setting);
        float parsed = 0.0F;
        const auto [end, error] =
            std::from_chars(value.data(), value.data() + value.size(), parsed);
        if (error != std::errc{} || end != value.data() + value.size() || !std::isfinite(parsed) ||
            parsed < 0.0F || parsed > 1.0F) {
            gameLog.Warning("OPENBUS_REFLECTION_AMBIENT_FLOOR must be a number from 0 to 1; "
                            "using default 0.25");
            return defaultFloor;
        }
        gameLog.Log("OPENBUS_REFLECTION_AMBIENT_FLOOR set to " + std::to_string(parsed));
        return parsed;
    }();
    return floor;
}

} // namespace openbus::rendering
