#include "scripting/VehicleWeatherFallback.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string_view>

namespace openbus::scripting {
namespace {

constexpr float MaximumWetness = 1.0F;
constexpr float IntermittentIntervalSeconds = 6.0F;
constexpr float NormalWiperRadiansPerSecond = 2.5F;
constexpr float FastWiperRadiansPerSecond = 3.5F;
constexpr float WiperEffectiveness = 1.0F;
constexpr float WasherFrontWetnessPerSecond = 0.5F;
constexpr float WasherWipedWetnessPerSecond = 1.0F;
constexpr float FullWiperSweepRadians = 2.0F * std::numbers::pi_v<float>;

float wetnessAfter(float wetness, float increment) {
    if (!std::isfinite(wetness)) {
        wetness = 0.0F;
    }
    if (!std::isfinite(increment)) {
        increment = increment > 0.0F ? MaximumWetness : 0.0F;
    }
    return std::clamp(wetness + increment, 0.0F, MaximumWetness);
}

float positionForPhase(float phase) {
    return (std::sin(phase + 1.5F * std::numbers::pi_v<float>) + 1.0F) * 0.5F;
}

int wiperMode(const Variables& variables) {
    const float value = variables.get("cockpit_wischer_drehschalter_mode");
    if (!std::isfinite(value)) {
        return 0;
    }
    return static_cast<int>(std::clamp(value, 0.0F, 3.0F));
}

void setWiperMode(Variables& variables, int mode) {
    const float value = static_cast<float>(std::clamp(mode, 0, 3));
    variables.set("cockpit_wischer_drehschalter_mode", value);
    variables.set("cockpit_wischer_drehschalter", value);
}

} // namespace

void dispatchScriptlessVehicleWeatherKey(Variables& variables, std::string_view bindingName,
                                         bool pressed) {
    if (bindingName == "cp_wischer_wascher_button") {
        variables.set("wiper_wascher_sw", pressed ? 1.0F : 0.0F);
        return;
    }
    if (!pressed) {
        return;
    }
    if (bindingName == "kw_wipermode_up") {
        setWiperMode(variables, wiperMode(variables) + 1);
    } else if (bindingName == "kw_wipermode_down" || bindingName == "cp_wischer_intervall_toggle") {
        setWiperMode(variables, wiperMode(variables) - 1);
    }
}

void updateScriptlessVehicleWeather(Variables& variables, float timegap) {
    if (!std::isfinite(timegap) || timegap <= 0.0F) {
        return;
    }

    const float precipitationRate = variables.get("preciprate");
    const float wetnessIncrement = std::isfinite(precipitationRate)
                                       ? timegap * std::clamp(precipitationRate, 0.0F, 1.0F)
                                       : 0.0F;
    variables.set("rain_window_front_wetness",
                  wetnessAfter(variables.get("rain_window_front_wetness"), wetnessIncrement));
    variables.set("rain_window_norm_wetness",
                  wetnessAfter(variables.get("rain_window_norm_wetness"), wetnessIncrement));
    float wipedWetness = wetnessAfter(variables.get("rain_window_wiped_wetness"), wetnessIncrement);

    const bool washerActive = variables.get("wiper_wascher_sw") > 0.0F;
    if (washerActive) {
        variables.set("rain_window_front_wetness",
                      wetnessAfter(variables.get("rain_window_front_wetness"),
                                   timegap * WasherFrontWetnessPerSecond));
        wipedWetness = wetnessAfter(wipedWetness, timegap * WasherWipedWetnessPerSecond);
    }

    const int mode = wiperMode(variables);
    const float previousPhase =
        std::isfinite(variables.get("wiperrun")) ? std::max(variables.get("wiperrun"), 0.0F) : 0.0F;
    const bool wasRunning = variables.get("wiperrunning") > 0.0F;
    float intervalTime = variables.get("wiper_intervall_time");
    if (!std::isfinite(intervalTime) || intervalTime < 0.0F) {
        intervalTime = 0.0F;
    }

    bool running = wasRunning;
    if (mode >= 2 || washerActive) {
        running = true;
    } else if (mode == 1 && !running) {
        intervalTime += timegap;
        if (intervalTime >= IntermittentIntervalSeconds) {
            running = true;
            intervalTime = 0.0F;
        }
    } else if (mode != 1) {
        intervalTime = 0.0F;
    }

    float phase = previousPhase;
    if (running) {
        const float radiansPerSecond =
            mode == 3 ? FastWiperRadiansPerSecond : NormalWiperRadiansPerSecond;
        phase += timegap * radiansPerSecond;
        if (phase >= FullWiperSweepRadians) {
            phase = std::fmod(phase, FullWiperSweepRadians);
            if (mode < 2 && !washerActive) {
                phase = 0.0F;
                running = false;
                intervalTime = 0.0F;
            }
        }
    } else {
        phase = 0.0F;
    }

    const float previousPosition = positionForPhase(previousPhase);
    const float position = positionForPhase(phase);
    wipedWetness =
        std::max(0.0F, wipedWetness - std::abs(position - previousPosition) * WiperEffectiveness);
    variables.set("rain_window_wiped_wetness", wipedWetness);
    variables.set("wiperrun", phase);
    variables.set("wiperrunning", running ? 1.0F : 0.0F);
    variables.set("wiper_intervall_time", intervalTime);
    variables.set("wiperpos", position);
    variables.set("wiperpos_2xspeed", positionForPhase(2.0F * phase));
    variables.set("rain_wiper_pos", position);
    variables.set("dirt_wiper_pos", position);
    variables.set("rain_wiper_pos_prev", position);
    variables.set("dirt_wiper_pos_prev", position);
}

} // namespace openbus::scripting
