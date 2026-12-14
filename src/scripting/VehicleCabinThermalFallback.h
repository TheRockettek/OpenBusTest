#pragma once

#include "core/Variables.h"

namespace openbus::scripting {

// Applies an ambient-only 30-minute exchange approximation for scriptless vehicles.
void updateScriptlessVehicleCabinTemperature(Variables& variables, float ambientTemperature,
                                             float timegap);

} // namespace openbus::scripting
