#include "core/SolarLighting.h"
#include "core/Variables.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

int main() {
    bool passed = true;
    const auto check = [&](bool condition, const char* message) {
        if (!condition) {
            std::cerr << message << '\n';
            passed = false;
        }
    };
    const auto noon = openbus::solarLighting(80, 43200, 0);
    const auto midnight = openbus::solarLighting(80, 0, 0);
    const auto morning = openbus::solarLighting(80, 21600, 0);
    const auto evening = openbus::solarLighting(80, 64800, 0);
    const auto berlinWinterMorning = openbus::solarLighting(355, 10 * 3600 + 19 * 60, 52.52);
    check(noon.altitudeDegrees > 89.9 && midnight.altitudeDegrees < -89.9,
          "equatorial equinox altitudes are incorrect");
    check(morning.direction[0] > 0.99 && evening.direction[0] < -0.99,
          "solar direction does not move east to west");
    check(berlinWinterMorning.altitudeDegrees > 10.0 && berlinWinterMorning.brightness > 0.99,
          "Berlin winter sunlight at 10:19 was not classified as daylight");
    check(openbus::solarLighting(172, 43200, 52.52).altitudeDegrees >
              openbus::solarLighting(355, 43200, 52.52).altitudeDegrees + 40,
          "seasonal sun altitude does not vary");
    check(openbus::solarLighting(172, 0, 80).altitudeDegrees > 0 &&
              openbus::solarLighting(355, 43200, 80).altitudeDegrees < 0,
          "polar day and night are incorrect");
    const auto fullMoon = openbus::lunarLighting(2024, 85, 7 * 3600.0, 0.0);
    const auto newMoon = openbus::lunarLighting(2024, 99, 18 * 3600.0, 0.0);
    check(fullMoon.illuminatedFraction > 0.97 && newMoon.illuminatedFraction < 0.03,
          "lunar illumination does not follow the simulation calendar");
    const double moonDirectionLength =
        std::hypot(fullMoon.direction[0], fullMoon.direction[1], fullMoon.direction[2]);
    check(std::abs(moonDirectionLength - 1.0) < 1.0e-10 &&
              fullMoon.altitudeDegrees >= -90.0 && fullMoon.altitudeDegrees <= 90.0,
          "lunar direction is not a normalized local direction");
    bool invalid = false;
    try {
        static_cast<void>(openbus::lunarLighting(2023, 366, 0.0, 0.0));
    } catch (const std::invalid_argument&) {
        invalid = true;
    }
    check(invalid, "non-leap-year lunar date was accepted");
    invalid = false;
    try {
        static_cast<void>(openbus::solarLighting(1, 0, std::numeric_limits<double>::quiet_NaN()));
    } catch (const std::invalid_argument&) {
        invalid = true;
    }
    check(invalid, "invalid latitude was accepted");

    SystemVariables system;
    system.configureSimulationClock(2024, 3, 20, 43200);
    system.configureDayNight(0);
    check(system.get("sunalt") > 89 && system.environmentBrightness().value() > 0.99,
          "clock did not publish midday sunlight");
    const auto moonAtNoon = system.moonLighting();
    check(moonAtNoon && moonAtNoon->illuminatedFraction >= 0.0 &&
              moonAtNoon->illuminatedFraction <= 1.0,
          "simulation clock did not publish lunar position");
    const auto dayDirection = system.sunDirection();
    system.updateSimulationClock(43200);
    check(system.get("sunalt") < -89 && system.environmentBrightness().value() < 0.07 &&
              system.sunDirection() != dayDirection,
          "simulation clock did not advance to night");
    const auto moonAtMidnight = system.moonLighting();
    check(moonAtMidnight && moonAtNoon &&
              moonAtMidnight->direction != moonAtNoon->direction,
          "lunar direction did not advance with the simulation clock");
    const auto frozenBrightness = system.environmentBrightness();
    system.updateSimulationClock(43200);
    check(system.environmentBrightness() == frozenBrightness, "unchanged clock advanced daylight");
    system.configureSimulationClock(2024, 3, 20, 43200);
    openbus::WeatherState weather;
    weather.brightness = 0.5;
    system.setWeather(weather);
    check(std::abs(*system.environmentBrightness() - 0.5) < 0.001,
          "weather brightness did not scale daylight");
    openbus::scripting::Vehicle vehicle;
    vehicle.updateEnvironment(system);
    check(std::abs(vehicle.get("envir_brightness") - 0.5F) < 0.001F,
          "vehicle scripts did not receive daylight");
    system.setSunAltitude(-15);
    system.updateSimulationClock(20);
    check(system.get("sunalt") == -15 && *system.environmentBrightness() < 0.04,
          "manual sun altitude was not preserved");
    system.configureDayNight(0);
    check(system.get("sunalt") > 89, "reconfiguring daylight did not clear the altitude override");
    return passed ? 0 : 1;
}
