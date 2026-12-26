#include "scripting/VehicleCabinThermalFallback.h"

#include "core/CabinClimate.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace openbus::scripting {
namespace {

constexpr const char* InitializedVariable = "openbus_cabin_thermal_initialized";
constexpr int DoorSlots = 8;

float finiteOr(float value, float fallback) {
    return std::isfinite(value) ? value : fallback;
}

} // namespace

void updateVehicleCabinClimate(Variables& variables, const VehicleCabinClimateAmbient& ambient,
                               bool scriptsOwnCabinAir) {
    if (!std::isfinite(ambient.temperatureCelsius) || ambient.temperatureCelsius <= -273.15F)
        throw std::invalid_argument(
            "Cabin climate requires a finite ambient temperature above absolute zero");
    if (!std::isfinite(ambient.timegap) || ambient.timegap < 0.0F)
        throw std::invalid_argument("Cabin climate requires a finite non-negative timegap");

    CabinClimateInputs inputs;
    inputs.ambientTemperatureCelsius = std::clamp(ambient.temperatureCelsius, -80.0F, 70.0F);
    inputs.ambientAbsoluteHumidity =
        std::clamp(finiteOr(ambient.absoluteHumidity, 0.0F), 0.0F, 200.0F);
    inputs.speedKilometresPerHour = finiteOr(variables.get("velocity"), 0.0F);
    double doors = 0.0;
    for (int index = 0; index < DoorSlots; ++index)
        doors +=
            std::clamp(finiteOr(variables.get("door_" + std::to_string(index)), 0.0F), 0.0F, 1.0F);
    inputs.openDoorEquivalents = doors;
    inputs.openWindowFraction =
        std::clamp(finiteOr(variables.get("openbus_cabin_window_open"), 0.0F), 0.0F, 1.0F);
    inputs.passengers = std::clamp(finiteOr(variables.get("humans_count"), 0.0F), 0.0F, 1000.0F);
    inputs.precipitationRate =
        variables.get("preciptype") != 0.0F
            ? std::clamp(finiteOr(variables.get("preciprate"), 0.0F), 0.0F, 10.0F)
            : 0.0F;
    inputs.simulateAir = !scriptsOwnCabinAir;

    const bool initialized = variables.get(InitializedVariable) != 0.0F;
    CabinClimateState state;
    if (!initialized) {
        state = initialCabinClimate(inputs);
        if (scriptsOwnCabinAir) {
            state.airTemperatureCelsius =
                finiteOr(variables.get("cabinair_temp"), ambient.temperatureCelsius);
            state.absoluteHumidity =
                std::max(0.0F, finiteOr(variables.get("cabinair_abshum"), 0.0F));
        }
        state.windscreenTemperatureCelsius =
            0.5 * (state.airTemperatureCelsius + inputs.ambientTemperatureCelsius);
    } else {
        state.airTemperatureCelsius = variables.get("cabinair_temp");
        state.absoluteHumidity = std::max(0.0F, variables.get("cabinair_abshum"));
        state.interiorTemperatureCelsius = scriptsOwnCabinAir
                                               ? state.airTemperatureCelsius
                                               : variables.get("openbus_cabin_interior_temp");
        state.windscreenTemperatureCelsius = variables.get("openbus_windscreen_temp");
        state.windscreenFilmGramsPerSquareMetre = variables.get("openbus_windscreen_fog_film");
    }
    state.airTemperatureCelsius = std::clamp(state.airTemperatureCelsius, -100.0, 100.0);
    state.interiorTemperatureCelsius = std::clamp(state.interiorTemperatureCelsius, -100.0, 100.0);
    state.windscreenTemperatureCelsius =
        std::clamp(state.windscreenTemperatureCelsius, -100.0, 100.0);
    state.absoluteHumidity = std::clamp(state.absoluteHumidity, 0.0, 400.0);
    state.windscreenFilmGramsPerSquareMetre =
        std::clamp(state.windscreenFilmGramsPerSquareMetre, 0.0, 30.0);

    const bool hvacOn = variables.get("openbus_hvac_mode") != 0.0F;
    if (!scriptsOwnCabinAir && hvacOn) {
        CabinClimateController controller;
        controller.setpointCelsius =
            std::clamp(finiteOr(variables.get("openbus_hvac_setpoint"), 20.0F), 5.0F, 35.0F);
        applyCabinClimateController(controller, state, inputs);
    } else if (scriptsOwnCabinAir && hvacOn) {
        // Authored heating scripts do not expose a standard demister signal, so the windscreen
        // node uses the same automatic demist policy as the native controller.
        CabinClimateInputs automatic = inputs;
        applyCabinClimateController({}, state, automatic);
        inputs.defrostFraction = automatic.defrostFraction;
    }
    const float manualDefrost = variables.get("openbus_hvac_defrost");
    if (std::isfinite(manualDefrost) && manualDefrost >= 0.0F)
        inputs.defrostFraction = std::clamp(manualDefrost, 0.0F, 1.0F);

    const CabinClimateReport report = stepCabinClimate(state, CabinClimateParameters{}, inputs,
                                                       initialized ? ambient.timegap : 0.0F);

    if (!scriptsOwnCabinAir) {
        variables.set("cabinair_temp", static_cast<float>(state.airTemperatureCelsius));
        variables.set("cabinair_abshum", static_cast<float>(state.absoluteHumidity));
        variables.set("openbus_cabin_interior_temp",
                      static_cast<float>(state.interiorTemperatureCelsius));
        variables.set("openbus_hvac_heat_w", static_cast<float>(report.heaterWatts));
        variables.set("openbus_hvac_cool_w", static_cast<float>(report.coolingWatts));
    }
    variables.set("cabinair_relhum", static_cast<float>(report.relativeHumidityPercent));
    variables.set("openbus_cabin_dewpoint", static_cast<float>(report.dewPointCelsius));
    variables.set("openbus_cabin_exchange_flow",
                  static_cast<float>(report.exchangeFlowCubicMetresPerSecond));
    variables.set("openbus_windscreen_temp",
                  static_cast<float>(state.windscreenTemperatureCelsius));
    variables.set("openbus_windscreen_fog_film",
                  static_cast<float>(state.windscreenFilmGramsPerSquareMetre));
    variables.set("openbus_windscreen_fog", static_cast<float>(report.windscreenFogIntensity));
    variables.set("openbus_hvac_defrost_level", static_cast<float>(inputs.defrostFraction));
    variables.set(InitializedVariable, 1.0F);
}

} // namespace openbus::scripting
