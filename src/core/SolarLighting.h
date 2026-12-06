#pragma once

#include <array>

namespace openbus {

struct SolarLighting {
    double altitudeDegrees;
    std::array<double, 3> direction;
    double brightness;
};

struct LunarLighting {
    double altitudeDegrees;
    std::array<double, 3> direction;
    double illuminatedFraction;
};

// Approximate local solar time, with east/north/up world axes.
SolarLighting solarLighting(int dayOfYear, double timeSeconds, double latitudeDegrees);
SolarLighting solarLightingWithAltitude(const SolarLighting& solar, double altitudeDegrees);

// Approximate the Moon's local position and illuminated fraction for the simulation clock.
LunarLighting lunarLighting(int year, int dayOfYear, double timeSeconds, double latitudeDegrees);

} // namespace openbus
