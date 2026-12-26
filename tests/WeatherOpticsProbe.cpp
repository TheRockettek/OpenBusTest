#include "core/WeatherOptics.h"

#include <cmath>
#include <iostream>

namespace {

bool passed = true;

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        passed = false;
    }
}

} // namespace

int main() {
    using namespace openbus;

    const auto zenith = weatherSunTransmittance(90.0, 30000.0);
    const auto sunset = weatherSunTransmittance(1.0, 30000.0);
    check(zenith[0] > 0.8 && zenith[2] > 0.6 && zenith[2] < zenith[0],
          "high sun should be bright with slight blue loss");
    check(sunset[0] > 4.0 * sunset[2] && sunset[1] < 0.5 * zenith[1],
          "low sun should be dimmer and reddened");
    const auto hazy = weatherSunTransmittance(30.0, 2000.0);
    const auto clear = weatherSunTransmittance(30.0, 40000.0);
    check(hazy[1] < 0.5 * clear[1], "haze should attenuate the direct sun");
    const auto shallowFog = weatherSunTransmittance(30.0, 200.0, 20.0);
    const auto deepFog = weatherSunTransmittance(30.0, 200.0);
    check(shallowFog[1] > deepFog[1], "a shallow fog layer should attenuate less than deep fog");

    double previousCoverage = 0.0;
    for (const auto type : {WeatherCloudType::Cumulus1, WeatherCloudType::Cumulus2,
                            WeatherCloudType::Cumulus3, WeatherCloudType::Overcast1}) {
        const auto shape = weatherCloudLayerShape(type);
        check(shape.coverage > previousCoverage, "cloud coverage should grow with type");
        check(shape.thicknessMeters > 0.0 && shape.extinctionPerMeter > 0.0,
              "cloud layer must have thickness and extinction");
        previousCoverage = shape.coverage;
    }
    check(weatherCloudLayerShape(WeatherCloudType::Overcast1).stratiform &&
              weatherCloudLayerShape(WeatherCloudType::Overcast1).cirrusAmount == 0.0,
          "overcast is a stratiform deck without visible cirrus");

    const std::array<double, 3> highSun = {0.0, 0.5, 0.866};
    const auto day = buildWeatherAtmosphereLighting(highSun, 1.0, 30000.0, std::nullopt);
    const auto overcast =
        buildWeatherAtmosphereLighting(highSun, 1.0, 30000.0, WeatherCloudType::Overcast1);
    const auto foggy = buildWeatherAtmosphereLighting(highSun, 1.0, 300.0, std::nullopt);
    const auto night =
        buildWeatherAtmosphereLighting(std::array<double, 3>{0.0, 0.5, -0.5}, 0.05, 30000.0,
                                       std::nullopt);
    check(day.sunVisibility > 0.9 && overcast.sunVisibility < 0.2,
          "overcast should hide the sun from the fog lobe");
    check(day.ambientColor[2] > day.ambientColor[0] &&
              std::abs(overcast.ambientColor[2] - overcast.ambientColor[0]) <
                  day.ambientColor[2] - day.ambientColor[0],
          "clear ambient should be bluish and overcast ambient neutral");
    check(foggy.fogColor[2] - foggy.fogColor[0] < day.fogColor[2] - day.fogColor[0],
          "dense fog should look greyer than clear-air haze");
    check(night.sunColor[0] == 0.0 && night.fogSunInscatter == 0.0 && night.fogColor[1] < 0.06,
          "night should have no sun and dark fog");
    const auto lowSun =
        buildWeatherAtmosphereLighting(std::array<double, 3>{0.0, 1.0, 0.05}, 0.7, 30000.0,
                                       std::nullopt);
    check(lowSun.fogColor[0] / lowSun.fogColor[2] > day.fogColor[0] / day.fogColor[2],
          "low sun should warm the haze");

    const auto drizzle = weatherPrecipitationParticles(1, 0.2, 1);
    const auto downpour = weatherPrecipitationParticles(1, 1.0, 1);
    check(drizzle.rateMillimetresPerHour < downpour.rateMillimetresPerHour,
          "rain rate should grow with intensity");
    check(downpour.maximumDiameterMeters > drizzle.maximumDiameterMeters &&
              downpour.fallSpeedMetersPerSecond > drizzle.fallSpeedMetersPerSecond,
          "heavier rain should have larger and faster drops");
    check(downpour.fallSpeedMetersPerSecond > 4.0 && downpour.fallSpeedMetersPerSecond < 9.0,
          "heavy rain terminal velocity is implausible");
    const auto snow = weatherPrecipitationParticles(2, 0.6, 1);
    check(snow.fallSpeedMetersPerSecond > 0.7 && snow.fallSpeedMetersPerSecond < 1.5,
          "snow fall speed is implausible");
    check(weatherPrecipitationParticles(1, 0.5, 0).particleCount == 6000 &&
              weatherPrecipitationParticles(2, 0.5, 0).particleCount == 3000,
          "low quality must keep the original particle budget");
    check(weatherPrecipitationParticles(1, 0.5, 2).particleCount >
              weatherPrecipitationParticles(1, 0.5, 1).particleCount,
          "high quality should draw more particles");
    check(weatherPrecipitationParticles(0, 1.0, 2).particleCount == 0,
          "clear weather draws no particles");

    if (!passed) {
        return 1;
    }
    std::cout << "Weather optics checks passed\n";
    return 0;
}
