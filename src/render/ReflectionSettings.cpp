#include "render/ReflectionSettings.h"

#include "core/Environment.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"

#include <charconv>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>

namespace openbus::rendering {
namespace {

template <typename T, typename Validator>
std::optional<T> readReflectionOverride(const char* name, Validator valid) {
    const char* setting = openbus::getEnvironment(name);
    if (setting == nullptr) {
        return std::nullopt;
    }
    const std::string_view value(setting);
    T parsed{};
    const auto [end, error] = std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (error != std::errc{} || end != value.data() + value.size() || !valid(parsed)) {
        gameLog.Warning(std::string("Invalid ") + name + "; using the graphics preference");
        return std::nullopt;
    }
    return parsed;
}

} // namespace

std::optional<int> reflectionSizeOverride() {
    static const auto override =
        readReflectionOverride<int>("OPENBUS_REFLECTION_SIZE", [](int size) {
            return size == 256 || size == 512 || size == 1024;
        });
    return override;
}

std::optional<int> reflectionIntervalOverride() {
    static const auto override =
        readReflectionOverride<int>("OPENBUS_REFLECTION_INTERVAL", [](int interval) {
            return interval >= 1 && interval <= 10000;
        });
    return override;
}

std::optional<double> reflectionMaxFpsOverride() {
    static const auto override =
        readReflectionOverride<double>("OPENBUS_REFLECTION_MAX_FPS", [](double rate) {
            return std::isfinite(rate) && (rate == 0.0 || (rate >= 1.0 && rate <= 1000.0));
        });
    return override;
}

std::optional<bool> adaptiveReflectionQualityOverride() {
    static const std::optional<bool> override = []() -> std::optional<bool> {
        const char* setting = openbus::getEnvironment("OPENBUS_REFLECTION_ADAPTIVE");
        if (setting == nullptr) {
            return std::nullopt;
        }
        const std::string_view value(setting);
        if (value == "1" || value == "true" || value == "on") {
            return true;
        }
        if (value == "0" || value == "false" || value == "off") {
            return false;
        }
        gameLog.Warning("Invalid OPENBUS_REFLECTION_ADAPTIVE; using the graphics preference");
        return std::nullopt;
    }();
    return override;
}

int configuredReflectionSize(int preference) {
    return reflectionSizeOverride().value_or(preference);
}

int configuredReflectionInterval(int preference) {
    return reflectionIntervalOverride().value_or(preference);
}

double configuredReflectionMaxFps(double preference) {
    return reflectionMaxFpsOverride().value_or(preference);
}

bool configuredAdaptiveReflectionQuality(bool preference) {
    return adaptiveReflectionQualityOverride().value_or(preference);
}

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
