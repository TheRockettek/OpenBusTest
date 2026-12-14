#pragma once

#include "core/Variables.h"

#include <string_view>

namespace openbus::scripting {

void dispatchScriptlessVehicleWeatherKey(Variables& variables, std::string_view bindingName,
                                         bool pressed);
void updateScriptlessVehicleWeather(Variables& variables, float timegap);

} // namespace openbus::scripting
