#include "core/CabinClimate.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace openbus {
namespace {

constexpr double AirDensity = 1.2;         // kg/m3
constexpr double AirHeatCapacity = 1005.0; // J/(kg K)
constexpr double LatentHeat = 2450.0;      // J/g
constexpr double Gravity = 9.81;
constexpr double FogFilmScale = 0.6; // g/m2 for ~63 % visual haze
constexpr double MaximumFilm = 30.0; // g/m2; thicker films run off
constexpr double MaximumSubStep = 0.5;
constexpr int MaximumSubSteps = 2400;

void requireFinite(double value, const char* name) {
    if (!std::isfinite(value))
        throw std::invalid_argument(std::string("Cabin climate ") + name + " must be finite");
}

void requireRange(double value, double low, double high, const char* name) {
    requireFinite(value, name);
    if (value < low || value > high)
        throw std::invalid_argument(std::string("Cabin climate ") + name + " is out of range");
}

double clamp01(double value) {
    return std::clamp(value, 0.0, 1.0);
}

// Mass-transfer coefficient (m/s) from the convective coefficient via the Lewis analogy.
double massTransfer(double convective) {
    return convective / (AirDensity * AirHeatCapacity) * 0.9;
}

void validate(const CabinClimateInputs& inputs) {
    requireRange(inputs.ambientTemperatureCelsius, -80.0, 70.0, "ambient temperature");
    requireRange(inputs.ambientAbsoluteHumidity, 0.0, 200.0, "ambient humidity");
    requireFinite(inputs.speedKilometresPerHour, "speed");
    requireRange(inputs.openDoorEquivalents, 0.0, 16.0, "open doors");
    requireRange(inputs.openWindowFraction, 0.0, 1.0, "window opening");
    requireRange(inputs.passengers, 0.0, 1000.0, "passenger count");
    requireRange(inputs.precipitationRate, 0.0, 10.0, "precipitation rate");
    requireRange(inputs.heaterFraction, 0.0, 1.0, "heater fraction");
    requireRange(inputs.coolingFraction, 0.0, 1.0, "cooling fraction");
    requireRange(inputs.freshAirFraction, 0.0, 1.0, "fresh-air fraction");
    requireRange(inputs.defrostFraction, 0.0, 1.0, "defrost fraction");
}

void validate(const CabinClimateState& state) {
    requireRange(state.airTemperatureCelsius, -100.0, 100.0, "air temperature");
    requireRange(state.interiorTemperatureCelsius, -100.0, 100.0, "interior temperature");
    requireRange(state.absoluteHumidity, 0.0, 400.0, "absolute humidity");
    requireRange(state.windscreenTemperatureCelsius, -100.0, 100.0, "windscreen temperature");
    requireRange(state.windscreenFilmGramsPerSquareMetre, 0.0, MaximumFilm, "windscreen film");
}

} // namespace

double saturationVapourDensity(double temperatureCelsius) {
    requireFinite(temperatureCelsius, "temperature");
    const double t = std::clamp(temperatureCelsius, -60.0, 80.0);
    const double pressure = 6.112 * std::exp(17.67 * t / (t + 243.5)); // hPa
    return 216.7 * pressure / (t + 273.15);
}

double dewPointFromVapourDensity(double temperatureCelsius, double absoluteHumidity) {
    requireFinite(temperatureCelsius, "temperature");
    requireFinite(absoluteHumidity, "humidity");
    const double density = std::max(absoluteHumidity, 1.0e-4);
    const double pressure = density * (temperatureCelsius + 273.15) / 216.7;
    const double logarithm = std::log(pressure / 6.112);
    return 243.5 * logarithm / (17.67 - logarithm);
}

double doorwayExchangeFlow(const CabinClimateParameters& parameters, double insideCelsius,
                           double outsideCelsius, double openFraction) {
    const double fraction = clamp01(openFraction);
    if (fraction <= 0.0)
        return 0.0;
    const double meanKelvin = 0.5 * (insideCelsius + outsideCelsius) + 273.15;
    const double deltaT = std::abs(insideCelsius - outsideCelsius);
    const double height = parameters.doorHeightMetres;
    const double width = parameters.doorWidthMetres * fraction;
    // Kiel & Wilson two-way stack flow plus a small wind/turbulence term so isothermal doorways
    // still exchange air (about 0.15 m/s through half the opening).
    const double buoyant = parameters.doorDischargeCoefficient / 3.0 * width *
                           std::sqrt(Gravity * height * height * height * deltaT / meanKelvin);
    const double turbulent = 0.5 * width * height * 0.15;
    return buoyant + turbulent;
}

void applyCabinClimateController(const CabinClimateController& controller,
                                 const CabinClimateState& state, CabinClimateInputs& inputs) {
    const double error = controller.setpointCelsius - state.airTemperatureCelsius;
    inputs.heaterFraction = clamp01(error / 2.5);
    inputs.coolingFraction = clamp01((-error - 1.5) / 3.0);
    const auto report = describeCabinClimate(state);
    // Auto-climate units run the compressor to dry the air for demisting above ~3 C ambient.
    if (report.relativeHumidityPercent > 70.0 && inputs.ambientTemperatureCelsius > 3.0)
        inputs.coolingFraction = std::max(inputs.coolingFraction, 0.3);
    inputs.freshAirFraction =
        std::max(clamp01(controller.minimumFreshAirFraction), 0.3 + 0.7 * inputs.coolingFraction);
    const double margin = state.windscreenTemperatureCelsius - report.dewPointCelsius;
    inputs.defrostFraction =
        std::max(clamp01((report.windscreenFogIntensity - 0.05) / 0.2), clamp01(1.0 - margin));
}

CabinClimateState initialCabinClimate(const CabinClimateInputs& inputs) {
    validate(inputs);
    CabinClimateState state;
    state.airTemperatureCelsius = inputs.ambientTemperatureCelsius;
    state.interiorTemperatureCelsius = inputs.ambientTemperatureCelsius;
    state.windscreenTemperatureCelsius = inputs.ambientTemperatureCelsius;
    state.absoluteHumidity = std::min(inputs.ambientAbsoluteHumidity,
                                      saturationVapourDensity(inputs.ambientTemperatureCelsius));
    return state;
}

CabinClimateReport describeCabinClimate(const CabinClimateState& state) {
    CabinClimateReport report;
    const double saturation = saturationVapourDensity(state.airTemperatureCelsius);
    report.relativeHumidityPercent =
        std::clamp(100.0 * state.absoluteHumidity / saturation, 0.0, 100.0);
    report.dewPointCelsius =
        dewPointFromVapourDensity(state.airTemperatureCelsius, state.absoluteHumidity);
    report.windscreenFogIntensity =
        1.0 - std::exp(-state.windscreenFilmGramsPerSquareMetre / FogFilmScale);
    return report;
}

CabinClimateReport stepCabinClimate(CabinClimateState& state,
                                    const CabinClimateParameters& parameters,
                                    const CabinClimateInputs& inputs, double seconds) {
    validate(inputs);
    validate(state);
    requireFinite(seconds, "timestep");
    if (seconds < 0.0)
        throw std::invalid_argument("Cabin climate timestep must be non-negative");
    if (parameters.cabinVolumeCubicMetres <= 0.0 ||
        parameters.interiorHeatCapacityJoulesPerKelvin <= 0.0 ||
        parameters.glassHeatCapacityJoulesPerSquareMetreKelvin <= 0.0)
        throw std::invalid_argument("Cabin climate parameters must be positive");

    const double volume = parameters.cabinVolumeCubicMetres;
    const double airCapacity = AirDensity * AirHeatCapacity * volume;
    const double ambient = inputs.ambientTemperatureCelsius;
    const double ambientHumidity = inputs.ambientAbsoluteHumidity;
    const double speedMs = std::abs(inputs.speedKilometresPerHour) / 3.6;
    const double wetness = clamp01(inputs.precipitationRate * 2.0);

    CabinClimateReport report;
    int steps = seconds > 0.0 ? static_cast<int>(std::ceil(seconds / MaximumSubStep)) : 0;
    steps = std::min(steps, MaximumSubSteps);
    const double h = steps > 0 ? seconds / steps : 0.0;
    for (int step = 0; step < steps; ++step) {
        const double air = state.airTemperatureCelsius;
        const double doorFlow =
            inputs.openDoorEquivalents *
            (doorwayExchangeFlow(parameters, air, ambient, 1.0) +
             0.02 * speedMs * parameters.doorWidthMetres * parameters.doorHeightMetres);
        const double windowFlow = inputs.openWindowFraction *
                                  parameters.windowOpeningAreaSquareMetres *
                                  (0.08 + 0.04 * speedMs);
        const double infiltration =
            volume *
            (parameters.baseInfiltrationAirChangesPerHour +
             parameters.speedInfiltrationAirChangesPerHourPerKmh * speedMs * 3.6) /
            3600.0;
        const double ventilation =
            inputs.freshAirFraction * parameters.ventilationMaximumCubicMetresPerSecond;
        const double exchangeFlow = doorFlow + windowFlow + infiltration + ventilation;
        const double exchangeConductance = AirDensity * AirHeatCapacity * exchangeFlow;

        const double outsideFilm = 12.0 + 4.0 * speedMs + 10.0 * wetness;
        const double naturalInside = 8.0;
        const double insideFilm = naturalInside + 22.0 * inputs.defrostFraction;
        const double windscreenArea = parameters.windscreenAreaSquareMetres;
        // The demister blows its own heated air across the glass (front heater box).
        const double demisterAir = air + 18.0 * inputs.defrostFraction;

        const double heater = inputs.heaterFraction * parameters.heaterMaximumWatts;
        const double cooling = inputs.coolingFraction * parameters.coolingMaximumWatts;
        const double passengers = inputs.passengers * parameters.passengerSensibleWatts;
        const double sideConductance = parameters.bodyConductanceWattsPerKelvin +
                                       parameters.sideGlassUValueWattsPerSquareMetreKelvin *
                                           parameters.sideGlassAreaSquareMetres;
        const double windscreenConductance = naturalInside * windscreenArea;

        // Windscreen condensation/evaporation from the previous state (g/(m2 s)).
        const double glassSaturation = saturationVapourDensity(state.windscreenTemperatureCelsius);
        double condensation = massTransfer(insideFilm) * (state.absoluteHumidity - glassSaturation);
        if (condensation < 0.0)
            condensation = std::max(condensation, -state.windscreenFilmGramsPerSquareMetre / h);
        // Side glazing streams condensate away instead of accumulating a film.
        const double sideGlassTemperature =
            air -
            parameters.sideGlassUValueWattsPerSquareMetreKelvin / naturalInside * (air - ambient);
        const double sideCondensation = std::max(
            0.0, massTransfer(naturalInside) *
                     (state.absoluteHumidity - saturationVapourDensity(sideGlassTemperature)));

        if (inputs.simulateAir) {
            const double numerator =
                airCapacity * air +
                h * (heater - cooling + passengers +
                     (sideConductance + exchangeConductance) * ambient +
                     parameters.interiorCouplingWattsPerKelvin * state.interiorTemperatureCelsius +
                     windscreenConductance * state.windscreenTemperatureCelsius);
            const double denominator =
                airCapacity +
                h * (sideConductance + exchangeConductance +
                     parameters.interiorCouplingWattsPerKelvin + windscreenConductance);
            state.airTemperatureCelsius = numerator / denominator;
            const double interiorCapacity = parameters.interiorHeatCapacityJoulesPerKelvin;
            state.interiorTemperatureCelsius =
                (interiorCapacity * state.interiorTemperatureCelsius +
                 h * parameters.interiorCouplingWattsPerKelvin * state.airTemperatureCelsius) /
                (interiorCapacity + h * parameters.interiorCouplingWattsPerKelvin);

            const double coilFlow =
                cooling > 0.0
                    ? std::min(parameters.ventilationMaximumCubicMetresPerSecond,
                               cooling /
                                   (AirDensity * AirHeatCapacity *
                                    std::max(1.0, air - parameters.coolingCoilTemperatureCelsius)))
                    : 0.0;
            const double coilRemoval =
                coilFlow * std::max(0.0, state.absoluteHumidity -
                                             saturationVapourDensity(
                                                 parameters.coolingCoilTemperatureCelsius));
            const double moistureSource = inputs.passengers *
                                          (parameters.passengerMoistureGramsPerHour +
                                           wetness * parameters.wetClothingMoistureGramsPerHour) /
                                          3600.0;
            const double sinks = coilRemoval + condensation * windscreenArea +
                                 sideCondensation * parameters.sideGlassAreaSquareMetres;
            double humidity = (volume * state.absoluteHumidity +
                               h * (moistureSource - sinks + exchangeFlow * ambientHumidity)) /
                              (volume + h * exchangeFlow);
            humidity =
                std::clamp(humidity, 0.0, saturationVapourDensity(state.airTemperatureCelsius));
            state.absoluteHumidity = humidity;
        }

        const double glassCapacity = parameters.glassHeatCapacityJoulesPerSquareMetreKelvin;
        const double demisterBoost = insideFilm - naturalInside;
        state.windscreenTemperatureCelsius =
            (glassCapacity * state.windscreenTemperatureCelsius +
             h * (naturalInside * state.airTemperatureCelsius + demisterBoost * demisterAir +
                  outsideFilm * ambient + LatentHeat * condensation)) /
            (glassCapacity + h * (insideFilm + outsideFilm));
        state.windscreenFilmGramsPerSquareMetre = std::clamp(
            state.windscreenFilmGramsPerSquareMetre + h * condensation, 0.0, MaximumFilm);

        report.exchangeFlowCubicMetresPerSecond = exchangeFlow;
        report.heaterWatts = inputs.simulateAir ? heater : 0.0;
        report.coolingWatts = inputs.simulateAir ? cooling : 0.0;
    }
    const auto description = describeCabinClimate(state);
    report.relativeHumidityPercent = description.relativeHumidityPercent;
    report.dewPointCelsius = description.dewPointCelsius;
    report.windscreenFogIntensity = description.windscreenFogIntensity;
    return report;
}

} // namespace openbus
