#include "core/Variables.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace {

bool require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
    }
    return condition;
}

bool near(double actual, double expected) {
    return std::abs(actual - expected) < 1.0e-5;
}

} // namespace

int main() {
    bool passed = true;
    SystemVariables system;
    openbus::WeatherState initial;
    initial.temperatureCelsius = 20.0;
    initial.absoluteHumidityGramsPerCubicMeter = 10.0;
    initial.visibilityMeters = 8000.0;
    initial.brightness = 0.2;
    initial.windDirectionDegrees = 350.0;
    initial.windSpeedMetersPerSecond = 2.0;
    initial.cloudBaseAboveGroundMeters = 1000.0;
    initial.fogTopAboveGroundMeters = 60.0;
    initial.cloudType = openbus::WeatherCloudType::Overcast1;
    system.setWeather(initial);

    auto target = initial;
    target.precipitationType = 1;
    target.precipitationRate = 0.8;
    target.temperatureCelsius = -10.0;
    target.absoluteHumidityGramsPerCubicMeter = 4.0;
    target.visibilityMeters = 2000.0;
    target.brightness = 0.8;
    target.windDirectionDegrees = 10.0;
    target.windSpeedMetersPerSecond = 10.0;
    target.cloudBaseAboveGroundMeters = 2000.0;
    target.fogTopAboveGroundMeters.reset();
    target.cloudType = openbus::WeatherCloudType::Cumulus3;
    target.atmosphericPressureHectopascals = 995.0;
    target.omsiSnow = true;
    target.omsiPrecipitationParameters = std::array<double, 3>{1.0, 2.0, 3.0};
    system.transitionWeather(target);
    auto weather = system.weather();
    passed &= require(weather.precipitationType == 0 && near(weather.temperatureCelsius, 20.0),
                      "starting a transition changed weather before simulation time advanced");

    system.advanceRoadWeather(15.0);
    weather = system.weather();
    passed &=
        require(weather.precipitationType == 0 && near(weather.precipitationRate, 0.4) &&
                    near(weather.temperatureCelsius, 5.0) &&
                    near(weather.absoluteHumidityGramsPerCubicMeter, 7.0) &&
                    near(*weather.visibilityMeters, 5000.0) && near(*weather.brightness, 0.5) &&
                    near(*weather.windDirectionDegrees, 0.0) &&
                    near(*weather.windSpeedMetersPerSecond, 6.0) &&
                    near(*weather.cloudBaseAboveGroundMeters, 1500.0) &&
                    weather.fogTopAboveGroundMeters == initial.fogTopAboveGroundMeters &&
                    weather.cloudType == openbus::WeatherCloudType::Overcast1 &&
                    !weather.atmosphericPressureHectopascals && !weather.omsiSnow &&
                    !weather.omsiPrecipitationParameters,
                "numeric observations did not blend or discrete/unknown fields changed early");

    system.advanceRoadWeather(15.0);
    weather = system.weather();
    passed &= require(weather.precipitationType == target.precipitationType &&
                          near(weather.precipitationRate, target.precipitationRate) &&
                          near(weather.temperatureCelsius, target.temperatureCelsius) &&
                          near(weather.absoluteHumidityGramsPerCubicMeter,
                               target.absoluteHumidityGramsPerCubicMeter) &&
                          weather.visibilityMeters == target.visibilityMeters &&
                          weather.brightness == target.brightness &&
                          weather.windDirectionDegrees == target.windDirectionDegrees &&
                          weather.cloudType == target.cloudType &&
                          weather.fogTopAboveGroundMeters == target.fogTopAboveGroundMeters &&
                          weather.atmosphericPressureHectopascals ==
                              target.atmosphericPressureHectopascals &&
                          weather.omsiSnow == target.omsiSnow &&
                          weather.omsiPrecipitationParameters == target.omsiPrecipitationParameters,
                      "weather transition did not finish at its target state");

    SystemVariables unknownObservations;
    auto newlyObserved = initial;
    newlyObserved.precipitationType = 2;
    newlyObserved.precipitationRate = 0.6;
    unknownObservations.transitionWeather(newlyObserved);
    unknownObservations.advanceRoadWeather(0.0);
    weather = unknownObservations.weather();
    passed &= require(weather.precipitationType == 0 && !weather.visibilityMeters &&
                          !weather.brightness && !weather.windDirectionDegrees,
                      "zero elapsed time advanced unknown weather observations");
    unknownObservations.advanceRoadWeather(29.0);
    weather = unknownObservations.weather();
    passed &= require(weather.precipitationType == 0 && !weather.visibilityMeters &&
                          !weather.brightness && !weather.windDirectionDegrees &&
                          !weather.windSpeedMetersPerSecond &&
                          !weather.cloudBaseAboveGroundMeters && !weather.fogTopAboveGroundMeters,
                      "unknown observations or precipitation type changed before completion");
    unknownObservations.advanceRoadWeather(1.0);
    weather = unknownObservations.weather();
    passed &= require(weather.precipitationType == newlyObserved.precipitationType &&
                          near(weather.precipitationRate, newlyObserved.precipitationRate) &&
                          weather.visibilityMeters == newlyObserved.visibilityMeters &&
                          weather.brightness == newlyObserved.brightness &&
                          weather.windDirectionDegrees == newlyObserved.windDirectionDegrees &&
                          weather.windSpeedMetersPerSecond ==
                              newlyObserved.windSpeedMetersPerSecond &&
                          weather.cloudBaseAboveGroundMeters ==
                              newlyObserved.cloudBaseAboveGroundMeters &&
                          weather.fogTopAboveGroundMeters == newlyObserved.fogTopAboveGroundMeters,
                      "newly known observations did not appear at transition completion");

    auto retarget = target;
    retarget.precipitationType = 2;
    retarget.temperatureCelsius = 20.0;
    system.transitionWeather(retarget);
    system.advanceRoadWeather(15.0);
    weather = system.weather();
    passed &= require(weather.precipitationType == target.precipitationType &&
                          near(weather.temperatureCelsius, 5.0),
                      "retargeting did not start from the current weather state");

    system.setWeather(initial);
    weather = system.weather();
    passed &= require(weather.precipitationType == initial.precipitationType &&
                          near(weather.temperatureCelsius, initial.temperatureCelsius) &&
                          weather.brightness == initial.brightness,
                      "immediate weather assignment did not cancel an active transition");

    auto immediate = target;
    immediate.temperatureCelsius = 12.0;
    system.transitionWeather(immediate, 0.0);
    passed &= require(near(system.weather().temperatureCelsius, 12.0) &&
                          system.weather().precipitationType == immediate.precipitationType,
                      "zero-duration transition was not applied immediately");

    const auto beforeInvalid = system.weather();
    bool invalidDurationRejected = false;
    try {
        system.transitionWeather(target, std::numeric_limits<double>::quiet_NaN());
    } catch (const std::invalid_argument&) {
        invalidDurationRejected = true;
    }
    passed &= require(invalidDurationRejected && near(system.weather().temperatureCelsius,
                                                      beforeInvalid.temperatureCelsius),
                      "invalid transition duration was accepted or changed weather");

    auto invalid = target;
    invalid.temperatureCelsius = -273.15;
    bool invalidTargetRejected = false;
    try {
        system.transitionWeather(invalid);
    } catch (const std::invalid_argument&) {
        invalidTargetRejected = true;
    }
    passed &= require(invalidTargetRejected && near(system.weather().temperatureCelsius,
                                                    beforeInvalid.temperatureCelsius),
                      "invalid target weather was accepted or changed active weather");

    bool invalidElapsedRejected = false;
    try {
        system.advanceRoadWeather(std::numeric_limits<double>::infinity());
    } catch (const std::invalid_argument&) {
        invalidElapsedRejected = true;
    }
    passed &= require(invalidElapsedRejected && near(system.weather().temperatureCelsius,
                                                     beforeInvalid.temperatureCelsius),
                      "invalid elapsed time was accepted or advanced weather");

    SystemVariables presetTransition;
    auto preset = presetTransition.weather();
    preset.precipitationType = 2;
    preset.precipitationRate = 0.5;
    preset.temperatureCelsius = -5.0;
    preset.omsiGroundWetness = std::array<double, 3>{79.0, 0.0, 0.0};
    preset.omsiSnow = true;
    preset.omsiSnowOnRoad = true;
    presetTransition.transitionWeather(preset);
    presetTransition.seedRoadWeatherFromPreset();
    presetTransition.advanceRoadWeather(15.0);
    passed &= require(presetTransition.roadWeather().water == 0.0 &&
                          presetTransition.roadWeather().snow == 0.0 &&
                          presetTransition.roadWeather().groundSnow == 0.0,
                      "preset surface conditions were seeded before transition completion");
    presetTransition.advanceRoadWeather(15.0);
    passed &= require(presetTransition.roadWeather().water == 1.0 &&
                          presetTransition.roadWeather().snow == 1.0 &&
                          presetTransition.roadWeather().groundSnow == 1.0 &&
                          presetTransition.roadWeather().freezeFactor == 1.0,
                      "preset surface conditions were not seeded at transition completion");

    SystemVariables interruptedPreset;
    interruptedPreset.transitionWeather(preset);
    interruptedPreset.seedRoadWeatherFromPreset();
    interruptedPreset.transitionWeather(openbus::WeatherState{});
    interruptedPreset.advanceRoadWeather(30.0);
    passed &= require(interruptedPreset.roadWeather().water == 0.0 &&
                          interruptedPreset.roadWeather().snow == 0.0 &&
                          interruptedPreset.roadWeather().groundSnow == 0.0,
                      "superseded preset transition still seeded its surface conditions");
    return passed ? 0 : 1;
}
