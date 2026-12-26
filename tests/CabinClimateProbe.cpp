#include "core/CabinClimate.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

bool passed = true;

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        passed = false;
    }
}

openbus::CabinClimateInputs closedInputs(double ambient, double humidity) {
    openbus::CabinClimateInputs inputs;
    inputs.ambientTemperatureCelsius = ambient;
    inputs.ambientAbsoluteHumidity = humidity;
    return inputs;
}

} // namespace

int main() {
    using namespace openbus;
    const CabinClimateParameters parameters;

    check(std::abs(saturationVapourDensity(20.0) - 17.3) < 0.3,
          "saturation vapour density at 20 C is wrong");
    check(std::abs(dewPointFromVapourDensity(20.0, saturationVapourDensity(10.0)) - 10.0) < 0.8,
          "dew point inversion is wrong");

    {
        auto inputs = closedInputs(10.0, 6.0);
        auto state = initialCabinClimate(inputs);
        state.airTemperatureCelsius = 22.0;
        const auto before = state;
        stepCabinClimate(state, parameters, inputs, 0.0);
        check(state.airTemperatureCelsius == before.airTemperatureCelsius &&
                  state.absoluteHumidity == before.absoluteHumidity,
              "zero timestep changed the cabin state");
    }

    {
        auto inputs = closedInputs(5.0, 5.0);
        auto state = initialCabinClimate(inputs);
        state.airTemperatureCelsius = state.interiorTemperatureCelsius = 25.0;
        for (int hour = 0; hour < 12; ++hour)
            stepCabinClimate(state, parameters, inputs, 3600.0);
        check(std::abs(state.airTemperatureCelsius - 5.0) < 0.3,
              "closed unheated cabin did not converge to ambient");
    }

    {
        auto inputs = closedInputs(0.0, 4.0);
        inputs.heaterFraction = 5000.0 / parameters.heaterMaximumWatts;
        auto state = initialCabinClimate(inputs);
        for (int hour = 0; hour < 24; ++hour)
            stepCabinClimate(state, parameters, inputs, 3600.0);
        check(state.airTemperatureCelsius > 12.0 && state.airTemperatureCelsius < 22.0,
              "5 kW heater steady state does not match the envelope conductance");
        auto stepped = initialCabinClimate(inputs);
        auto single = stepped;
        for (int i = 0; i < 3600; ++i)
            stepCabinClimate(stepped, parameters, inputs, 1.0 / 60.0);
        stepCabinClimate(single, parameters, inputs, 60.0);
        check(std::abs(stepped.airTemperatureCelsius - single.airTemperatureCelsius) < 0.05,
              "frame-sized and coarse steps diverge");
        auto huge = initialCabinClimate(inputs);
        stepCabinClimate(huge, parameters, inputs, 1.0e6);
        check(std::isfinite(huge.airTemperatureCelsius) && huge.airTemperatureCelsius < 40.0,
              "very large timestep was unstable");
    }

    {
        auto closed = closedInputs(-5.0, 3.0);
        auto open = closed;
        open.openDoorEquivalents = 2.0;
        auto a = initialCabinClimate(closed);
        a.airTemperatureCelsius = a.interiorTemperatureCelsius = 20.0;
        auto b = a;
        stepCabinClimate(a, parameters, closed, 60.0);
        const auto report = stepCabinClimate(b, parameters, open, 60.0);
        check(b.airTemperatureCelsius < a.airTemperatureCelsius - 2.0,
              "open doors did not cool the cabin much faster than closed doors");
        check(report.exchangeFlowCubicMetresPerSecond > 1.0 &&
                  report.exchangeFlowCubicMetresPerSecond < 3.0,
              "two-door exchange flow is implausible");
        check(doorwayExchangeFlow(parameters, 20.0, -5.0, 1.0) >
                  doorwayExchangeFlow(parameters, 20.0, 15.0, 1.0),
              "buoyant door exchange does not grow with temperature difference");
    }

    {
        auto inputs = closedInputs(10.0, 6.0);
        auto state = initialCabinClimate(inputs);
        inputs.passengers = 80.0;
        stepCabinClimate(state, parameters, inputs, 1800.0);
        check(state.airTemperatureCelsius > 13.0, "passengers did not warm the cabin");
        check(state.absoluteHumidity > 7.0, "passengers did not humidify the cabin");
    }

    {
        auto inputs = closedInputs(12.0, 8.0);
        auto state = initialCabinClimate(inputs);
        state.absoluteHumidity = 8.0;
        state.windscreenTemperatureCelsius = 12.0;
        stepCabinClimate(state, parameters, inputs, 600.0);
        check(std::abs(state.absoluteHumidity - 8.0) < 1.0e-6,
              "moisture was not conserved without sources or condensation");
    }

    {
        auto inputs = closedInputs(-5.0, 3.0);
        inputs.passengers = 60.0;
        inputs.precipitationRate = 0.5;
        auto state = initialCabinClimate(inputs);
        state.airTemperatureCelsius = state.interiorTemperatureCelsius = 18.0;
        state.absoluteHumidity = 12.0;
        state.windscreenTemperatureCelsius = -2.0;
        inputs.heaterFraction = 0.4;
        auto report = stepCabinClimate(state, parameters, inputs, 300.0);
        check(report.windscreenFogIntensity > 0.3,
              "warm humid cabin did not fog a cold windscreen");
        const double fogged = report.windscreenFogIntensity;
        inputs.defrostFraction = 1.0;
        inputs.heaterFraction = 1.0;
        inputs.freshAirFraction = 1.0;
        report = stepCabinClimate(state, parameters, inputs, 600.0);
        check(report.windscreenFogIntensity < fogged * 0.5,
              "defrost did not clear the windscreen fog");
    }

    {
        auto inputs = closedInputs(-5.0, 3.0);
        auto state = initialCabinClimate(inputs);
        for (int i = 0; i < 3600; ++i) {
            applyCabinClimateController({}, state, inputs);
            stepCabinClimate(state, parameters, inputs, 1.0);
        }
        check(std::abs(state.airTemperatureCelsius - 20.0) < 1.5,
              "automatic climate did not reach the setpoint within an hour");
        auto hot = closedInputs(32.0, 18.0);
        auto hotState = initialCabinClimate(hot);
        for (int i = 0; i < 3600; ++i) {
            applyCabinClimateController({}, hotState, hot);
            stepCabinClimate(hotState, parameters, hot, 1.0);
        }
        check(hotState.airTemperatureCelsius < 28.0 && hotState.absoluteHumidity < 18.0,
              "air conditioning did not cool and dry a hot cabin");
    }

    {
        auto inputs = closedInputs(0.0, 4.0);
        inputs.simulateAir = false;
        auto state = initialCabinClimate(inputs);
        state.airTemperatureCelsius = 21.0;
        state.absoluteHumidity = 12.0;
        stepCabinClimate(state, parameters, inputs, 600.0);
        check(state.airTemperatureCelsius == 21.0 && state.absoluteHumidity == 12.0,
              "authored cabin air was modified when air simulation is disabled");
    }

    for (int variant = 0; variant < 3; ++variant) {
        auto inputs = closedInputs(0.0, 4.0);
        auto state = initialCabinClimate(inputs);
        double seconds = 1.0;
        if (variant == 0)
            inputs.heaterFraction = 2.0;
        else if (variant == 1)
            inputs.ambientTemperatureCelsius = std::nan("");
        else
            seconds = -1.0;
        bool rejected = false;
        try {
            stepCabinClimate(state, parameters, inputs, seconds);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        check(rejected, "invalid cabin climate input was accepted");
    }

    return passed ? 0 : 1;
}
