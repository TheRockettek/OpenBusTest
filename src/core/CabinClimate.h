#pragma once

namespace openbus {

// Lumped bus-cabin climate model.
//
// Air is treated as a single well-mixed zone exchanging heat and water vapour with the ambient
// air (infiltration, open doors/windows, ventilation), the interior thermal mass (seats, panels,
// floor) and the glazing. The windscreen is a separate thin-glass node whose inner surface collects
// a condensation film when it falls below the cabin dew point. Defaults approximate a 12 m city
// bus; values are engineering estimates, not OMSI 2 measurements.
struct CabinClimateParameters {
    double cabinVolumeCubicMetres = 75.0;
    double interiorHeatCapacityJoulesPerKelvin = 6.0e5;
    double interiorCouplingWattsPerKelvin = 750.0;
    double bodyConductanceWattsPerKelvin = 140.0;
    double sideGlassAreaSquareMetres = 22.0;
    double sideGlassUValueWattsPerSquareMetreKelvin = 5.6;
    double windscreenAreaSquareMetres = 4.5;
    double glassHeatCapacityJoulesPerSquareMetreKelvin = 12600.0; // 6 mm soda-lime glass
    double doorWidthMetres = 1.2;
    double doorHeightMetres = 2.0;
    double doorDischargeCoefficient = 0.6;
    double windowOpeningAreaSquareMetres = 1.2;
    double baseInfiltrationAirChangesPerHour = 0.5;
    double speedInfiltrationAirChangesPerHourPerKmh = 0.05;
    double heaterMaximumWatts = 24000.0;
    double coolingMaximumWatts = 12000.0;
    double ventilationMaximumCubicMetresPerSecond = 0.8;
    double coolingCoilTemperatureCelsius = 8.0;
    double passengerSensibleWatts = 75.0;
    double passengerMoistureGramsPerHour = 50.0;
    double wetClothingMoistureGramsPerHour = 35.0;
};

struct CabinClimateInputs {
    double ambientTemperatureCelsius = 15.0;
    double ambientAbsoluteHumidity = 8.0; // g/m3
    double speedKilometresPerHour = 0.0;
    double openDoorEquivalents = 0.0; // sum of door opening fractions
    double openWindowFraction = 0.0;  // 0..1 of all openable windows
    double passengers = 0.0;
    double precipitationRate = 0.0; // OMSI 0..1 rate; wets clothing and glass exterior
    double heaterFraction = 0.0;    // 0..1 of heaterMaximumWatts
    double coolingFraction = 0.0;   // 0..1 of coolingMaximumWatts (also dehumidifies)
    double freshAirFraction = 0.0;  // 0..1 of ventilationMaximumCubicMetresPerSecond
    double defrostFraction = 0.0;   // 0..1 windscreen blower intensity
    bool simulateAir = true;        // false: air temperature/humidity are authored by scripts
};

struct CabinClimateState {
    double airTemperatureCelsius = 15.0;
    double interiorTemperatureCelsius = 15.0;
    double absoluteHumidity = 8.0; // g/m3
    double windscreenTemperatureCelsius = 15.0;
    double windscreenFilmGramsPerSquareMetre = 0.0;
};

struct CabinClimateReport {
    double relativeHumidityPercent = 0.0;
    double dewPointCelsius = 0.0;
    double windscreenFogIntensity = 0.0; // 0..1 visual haze
    double exchangeFlowCubicMetresPerSecond = 0.0;
    double heaterWatts = 0.0;
    double coolingWatts = 0.0;
};

// Saturation vapour density over liquid water (Magnus), defined for any finite temperature by
// clamping to -60..80 C.
double saturationVapourDensity(double temperatureCelsius);
double dewPointFromVapourDensity(double temperatureCelsius, double absoluteHumidity);

// Two-way buoyancy-driven flow through one open doorway (m3/s each way).
double doorwayExchangeFlow(const CabinClimateParameters& parameters, double insideCelsius,
                           double outsideCelsius, double openFraction);

// Simple auto-climate controller: proportional heater/cooler around the setpoint, minimum fresh
// air, and automatic demisting once the windscreen begins to fog.
struct CabinClimateController {
    double setpointCelsius = 20.0;
    double minimumFreshAirFraction = 0.3;
};
void applyCabinClimateController(const CabinClimateController& controller,
                                 const CabinClimateState& state, CabinClimateInputs& inputs);

CabinClimateState initialCabinClimate(const CabinClimateInputs& inputs);

// Advances the model by seconds (>= 0) using semi-implicit sub-steps of at most 0.5 s (bounded to
// 2400 sub-steps per call). Throws std::invalid_argument for non-finite or invalid inputs.
CabinClimateReport stepCabinClimate(CabinClimateState& state,
                                    const CabinClimateParameters& parameters,
                                    const CabinClimateInputs& inputs, double seconds);

CabinClimateReport describeCabinClimate(const CabinClimateState& state);

} // namespace openbus
