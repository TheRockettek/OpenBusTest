#include "scripting/VehicleCabinThermalFallback.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::scripting {
namespace {

constexpr float CabinAmbientExchangeTimeSeconds = 1800.0F;
constexpr float AbsoluteZeroCelsius = -273.15F;
constexpr const char* CabinInitializedVariable = "openbus_cabin_thermal_initialized";

} // namespace

void updateScriptlessVehicleCabinTemperature(Variables& variables, float ambientTemperature,
                                             float timegap) {
    if (!std::isfinite(ambientTemperature) || ambientTemperature <= AbsoluteZeroCelsius) {
        throw std::invalid_argument(
            "Scriptless cabin fallback requires a finite ambient temperature above absolute zero");
    }
    if (!std::isfinite(timegap) || timegap < 0.0F) {
        throw std::invalid_argument(
            "Scriptless cabin fallback requires a finite non-negative timegap");
    }

    if (variables.get(CabinInitializedVariable) == 0.0F) {
        variables.set("cabinair_temp", ambientTemperature);
        variables.set(CabinInitializedVariable, 1.0F);
        return;
    }
    if (timegap == 0.0F) {
        return;
    }

    const float cabinTemperature = variables.get("cabinair_temp");
    if (!std::isfinite(cabinTemperature) || cabinTemperature <= AbsoluteZeroCelsius) {
        throw std::invalid_argument("Scriptless cabin temperature is invalid");
    }
    const float exchange = std::clamp(timegap / CabinAmbientExchangeTimeSeconds, 0.0F, 1.0F);
    variables.set("cabinair_temp",
                  cabinTemperature + (ambientTemperature - cabinTemperature) * exchange);
}

} // namespace openbus::scripting
