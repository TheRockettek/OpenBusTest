#pragma once

#include "core/Variables.h"

namespace openbus::scripting {

struct VehicleCabinClimateAmbient {
    float temperatureCelsius = 20.0F;
    float absoluteHumidity = 10.0F;
    float timegap = 0.0F;
};

// Native cabin climate (core/CabinClimate). For scriptless vehicles it owns cabinair_temp/abshum
// with an automatic HVAC controller; for scripted vehicles the authored cabin air is read-only and
// only the windscreen glass/condensation node is simulated. Both derive cabinair_relhum (an
// engine-provided input in OMSI scripts) and publish openbus_cabin_dewpoint,
// openbus_windscreen_temp, openbus_windscreen_fog_film and openbus_windscreen_fog (0..1).
void updateVehicleCabinClimate(Variables& variables, const VehicleCabinClimateAmbient& ambient,
                               bool scriptsOwnCabinAir);

} // namespace openbus::scripting
