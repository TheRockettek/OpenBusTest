#include "core/WeatherOptics.h"

#include "core/WindshieldWater.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus {
namespace {

constexpr double pi = 3.14159265358979323846;

double smoothstep(double edge0, double edge1, double value) {
    const double t = std::clamp((value - edge0) / (edge1 - edge0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

std::array<double, 3> mix(const std::array<double, 3>& a, const std::array<double, 3>& b,
                          double amount) {
    return {a[0] + (b[0] - a[0]) * amount, a[1] + (b[1] - a[1]) * amount,
            a[2] + (b[2] - a[2]) * amount};
}

std::array<double, 3> scaled(const std::array<double, 3>& value, double scale) {
    return {value[0] * scale, value[1] * scale, value[2] * scale};
}

double validatedBrightness(std::optional<double> brightness) {
    const double value = brightness.value_or(1.0);
    if (!std::isfinite(value) || value < 0.0 || value > 1.0) {
        throw std::invalid_argument("Weather brightness must be between zero and one");
    }
    return value;
}

// Fraction of aerosol extinction above the molecular (Rayleigh) part of Koschmieder's relation.
double aerosolExtinctionPerMeter(std::optional<double> visibilityMeters) {
    if (!visibilityMeters) {
        return 0.1 / 1200.0; // Continental background, aerosol optical depth ~0.1.
    }
    if (!std::isfinite(*visibilityMeters) || *visibilityMeters < 0.0) {
        throw std::invalid_argument("Weather visibility must be finite and non-negative");
    }
    constexpr double rayleighExtinction = 1.16e-5;
    return std::max(3.912023005428146 / std::max(*visibilityMeters, 1.0) - rayleighExtinction, 0.0);
}

// Gloomy grey for low visibility; 1 below ~1 km, 0 above ~12 km.
double fogginess(std::optional<double> visibilityMeters) {
    if (!visibilityMeters) {
        return 0.0;
    }
    return 1.0 - smoothstep(std::log(1000.0), std::log(12000.0),
                            std::log(std::max(*visibilityMeters, 1.0)));
}

} // namespace

std::array<double, 3> weatherSunTransmittance(double sunAltitudeDegrees,
                                              std::optional<double> visibilityMeters,
                                              std::optional<double> fogTopAboveGroundMeters) {
    if (!std::isfinite(sunAltitudeDegrees)) {
        throw std::invalid_argument("Sun altitude must be finite");
    }
    if (fogTopAboveGroundMeters &&
        (!std::isfinite(*fogTopAboveGroundMeters) || *fogTopAboveGroundMeters < 0.0)) {
        throw std::invalid_argument("Fog top must be finite and non-negative");
    }
    // Kasten & Young (1989); the sun's light still reaches clouds slightly after sunset.
    const double altitude = std::clamp(sunAltitudeDegrees, -5.0, 90.0);
    const double airMass = 1.0 / (std::sin(std::max(altitude, -1.0) * pi / 180.0) +
                                  0.50572 * std::pow(std::max(altitude, -1.0) + 6.07995, -1.6364));
    constexpr std::array<double, 3> rayleigh = {0.0464, 0.1085, 0.2648};
    constexpr std::array<double, 3> ozone = {0.0210, 0.0320, 0.0013};
    constexpr std::array<double, 3> angstrom = {0.758, 1.0, 1.336}; // (lambda/550)^-1.3
    const double aerosolHeight = fogTopAboveGroundMeters
                                     ? std::min(1200.0, std::max(*fogTopAboveGroundMeters, 1.0))
                                     : 1200.0;
    const double aerosolDepth =
        std::min(aerosolExtinctionPerMeter(visibilityMeters) * aerosolHeight, 12.0);
    std::array<double, 3> transmittance{};
    for (std::size_t channel = 0; channel < transmittance.size(); ++channel) {
        const double depth = rayleigh[channel] + ozone[channel] + aerosolDepth * angstrom[channel];
        transmittance[channel] = std::exp(-depth * airMass);
    }
    return transmittance;
}

WeatherCloudLayerShape weatherCloudLayerShape(WeatherCloudType type) {
    switch (type) {
    case WeatherCloudType::Cumulus1:
        return {0.22, 700.0, 0.020, 0.35, false};
    case WeatherCloudType::Cumulus2:
        return {0.45, 1000.0, 0.025, 0.30, false};
    case WeatherCloudType::Cumulus3:
        return {0.72, 1300.0, 0.030, 0.20, false};
    case WeatherCloudType::Overcast1:
        return {0.98, 900.0, 0.020, 0.0, true};
    }
    throw std::invalid_argument("Unknown weather cloud type");
}

WeatherAtmosphereLighting buildWeatherAtmosphereLighting(
    std::optional<std::array<double, 3>> sunDirection, std::optional<double> brightness,
    std::optional<double> visibilityMeters, std::optional<WeatherCloudType> cloudType,
    std::optional<double> fogTopAboveGroundMeters) {
    const double sceneBrightness = validatedBrightness(brightness);
    const std::array<double, 3> direction =
        sunDirection.value_or(std::array<double, 3>{-0.35, 0.5, 0.8});
    const double length = std::hypot(direction[0], direction[1], direction[2]);
    if (!std::isfinite(length) || length <= 1.0e-8) {
        throw std::invalid_argument("Sun direction must be finite and non-zero");
    }
    const double altitude = std::asin(std::clamp(direction[2] / length, -1.0, 1.0)) * 180.0 / pi;
    const double overcast =
        cloudType ? smoothstep(0.6, 0.95, weatherCloudLayerShape(*cloudType).coverage) : 0.0;
    const double fog = fogginess(visibilityMeters);
    const double sunUp = smoothstep(-4.0, 1.0, altitude);
    const auto transmittance =
        weatherSunTransmittance(altitude, visibilityMeters, fogTopAboveGroundMeters);

    WeatherAtmosphereLighting lighting;
    lighting.sunColor = scaled(transmittance, 1.25 * sceneBrightness * sunUp);
    lighting.sunVisibility =
        sunUp * (1.0 - 0.9 * overcast) * std::clamp(transmittance[1] / 0.6, 0.0, 1.0);

    constexpr std::array<double, 3> clearSky = {0.46, 0.56, 0.74};
    constexpr std::array<double, 3> greySky = {0.64, 0.66, 0.70};
    lighting.ambientColor =
        scaled(mix(clearSky, greySky, std::max(overcast, fog)), sceneBrightness);

    // Low sun reddens the haze; the tint uses the hue (not magnitude) of the direct beam.
    const double maximum = std::max({transmittance[0], transmittance[1], transmittance[2], 1e-6});
    const std::array<double, 3> sunHue = scaled(transmittance, 1.0 / maximum);
    const double twilight =
        0.35 * sunUp * (1.0 - smoothstep(2.0, 15.0, altitude)) * (1.0 - overcast);
    constexpr std::array<double, 3> haze = {0.60, 0.69, 0.82};
    constexpr std::array<double, 3> mist = {0.72, 0.74, 0.77};
    const auto fogBase = mix(haze, mist, std::max(fog, 0.7 * overcast));
    const auto tint = mix({1.0, 1.0, 1.0}, sunHue, twilight);
    lighting.fogColor = {fogBase[0] * tint[0] * sceneBrightness,
                         fogBase[1] * tint[1] * sceneBrightness,
                         fogBase[2] * tint[2] * sceneBrightness};
    lighting.fogSunInscatter = 0.04 * lighting.sunVisibility;
    return lighting;
}

WeatherPrecipitationParticles weatherPrecipitationParticles(int type, double intensity,
                                                            int quality) {
    if (type < 0 || type > 2 || !std::isfinite(intensity) || intensity < 0.0 || intensity > 1.0 ||
        quality < 0 || quality > 2) {
        throw std::invalid_argument("Precipitation particle inputs are invalid");
    }
    WeatherPrecipitationParticles particles;
    if (type == 0 || intensity == 0.0) {
        return particles;
    }
    particles.rateMillimetresPerHour =
        WindshieldWater::precipitationRateMillimetresPerHour(intensity);
    const double rate = std::max(particles.rateMillimetresPerHour, 0.05);
    if (type == 1) {
        // Marshall & Palmer (1948) median-volume diameter; Atlas et al. (1973) fall speed.
        const double medianMillimetres = 0.89 * std::pow(rate, 0.21);
        particles.minimumDiameterMeters = 0.5e-3 * medianMillimetres;
        particles.maximumDiameterMeters = 1.6e-3 * medianMillimetres;
        particles.fallSpeedMetersPerSecond =
            std::max(9.65 - 10.3 * std::exp(-0.6 * medianMillimetres), 0.5);
        particles.opacity = 0.55;
    } else {
        // Unrimed aggregates (Locatelli & Hobbs 1974): v = 0.8 D^0.16 m/s with D in mm.
        const double maximumMillimetres = 4.0 + 6.0 * intensity;
        particles.minimumDiameterMeters = 2.0e-3;
        particles.maximumDiameterMeters = maximumMillimetres * 1.0e-3;
        particles.fallSpeedMetersPerSecond = 0.8 * std::pow(0.5 * (2.0 + maximumMillimetres), 0.16);
        particles.opacity = 0.85;
    }
    if (quality == 0) {
        particles.particleCount =
            static_cast<std::uint32_t>(std::lround(intensity * (type == 1 ? 12000.0 : 6000.0)));
    } else {
        const double budget =
            type == 1 ? (quality == 1 ? 20000.0 : 40000.0) : (quality == 1 ? 12000.0 : 24000.0);
        particles.particleCount =
            static_cast<std::uint32_t>(std::lround(budget * std::pow(intensity, 0.7)));
    }
    return particles;
}

} // namespace openbus
