#pragma once

#include "core/WeatherState.h"

#include <array>
#include <cstdint>
#include <optional>

namespace openbus {

// Renderer-independent optical models used to drive sky, cloud, fog and precipitation
// rendering from the simulated weather. Colours are linear RGB at roughly 680/550/440 nm.

// Direct-sun transmittance through a plane-parallel atmosphere with Rayleigh, ozone and
// aerosol extinction (Kasten-Young air mass). Aerosol optical depth follows Koschmieder's
// visibility relation with a 1.2 km aerosol scale height, capped by a known fog top.
[[nodiscard]] std::array<double, 3>
weatherSunTransmittance(double sunAltitudeDegrees, std::optional<double> visibilityMeters,
                        std::optional<double> fogTopAboveGroundMeters = std::nullopt);

// Simplified per-layer description of an OMSI cloud preset (FEW/SCT/BKN/OVC).
struct WeatherCloudLayerShape {
    double coverage = 0.0;           // Sky fraction covered, 0 to 1.
    double thicknessMeters = 0.0;    // Vertical extent of the layer.
    double extinctionPerMeter = 0.0; // Extinction at unit normalised density.
    double cirrusAmount = 0.0;       // Opacity of a thin high cirrus veil above the layer.
    bool stratiform = false;         // Flat slab instead of domed cumulus cells.
};

[[nodiscard]] WeatherCloudLayerShape weatherCloudLayerShape(WeatherCloudType type);

struct WeatherAtmosphereLighting {
    std::array<double, 3> sunColor = {0.0, 0.0, 0.0};     // Direct light incl. brightness.
    std::array<double, 3> ambientColor = {0.0, 0.0, 0.0}; // Diffuse sky light.
    std::array<double, 3> fogColor = {0.0, 0.0, 0.0};     // Horizon/in-scattered fog radiance.
    double fogSunInscatter = 0.0; // Forward-scattering lobe strength around the sun.
    double sunVisibility = 0.0;   // 0 when the sun is set or hidden by overcast.
};

// brightness is the combined solar and weather brightness used by scene lighting (0 to 1).
[[nodiscard]] WeatherAtmosphereLighting buildWeatherAtmosphereLighting(
    std::optional<std::array<double, 3>> sunDirection, std::optional<double> brightness,
    std::optional<double> visibilityMeters, std::optional<WeatherCloudType> cloudType,
    std::optional<double> fogTopAboveGroundMeters = std::nullopt);

struct WeatherPrecipitationParticles {
    double rateMillimetresPerHour = 0.0;
    double minimumDiameterMeters = 0.0;
    double maximumDiameterMeters = 0.0;
    double fallSpeedMetersPerSecond = 0.0;
    double opacity = 0.0; // Per rendered particle, each standing in for many real drops.
    std::uint32_t particleCount = 0;
};

// type follows OMSI (1 rain, 2 snow). Rain uses the Marshall-Palmer median-volume diameter and
// Atlas et al. terminal velocity; snow uses Locatelli-Hobbs aggregate fall speeds. quality is
// 0 (low), 1 (medium) or 2 (high) and only scales the rendered particle budget.
[[nodiscard]] WeatherPrecipitationParticles
weatherPrecipitationParticles(int type, double intensity, int quality);

} // namespace openbus
