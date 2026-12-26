#pragma once

#include "core/WeatherState.h"
#include "render/camera/CameraMath.h"
#include "render/camera/DirectionalShadowCamera.h"
#include "render/diligent/DiligentTexturedMesh.h"

#include <array>
#include <optional>

namespace openbus::rendering {

// Matches the production directional-light policy for the selected weather and view.
// The caller supplies the configured reflection ambient floor (0.25 by default).
[[nodiscard]] DiligentLightingParameters
buildDiligentSceneLighting(const Matrix4& view, std::optional<std::array<double, 3>> sunDirection,
                           std::optional<double> weatherBrightness, bool reflectionPass,
                           double reflectionAmbientFloor = 0.25);

// Returns lighting inputs whose object-space positions and normals use this draw's view transform.
[[nodiscard]] DiligentLightingParameters
diligentLightingForObject(const DiligentLightingParameters& lighting, const Matrix4& objectToView);

// Builds the production exponential weather fog parameters for one view.
[[nodiscard]] DiligentWeatherFog buildDiligentWeatherFog(const Matrix4& view,
                                                         double cameraHeightAboveGround,
                                                         std::optional<double> weatherBrightness,
                                                         std::optional<double> visibilityMeters,
                                                         std::optional<double> layerHeightMeters);

// Weather-derived radiance used by the procedural cloud and precipitation passes.
struct DiligentWeatherAtmosphere {
    std::array<float, 3> sunColor{0.0F, 0.0F, 0.0F};
    std::array<float, 3> ambientColor{0.45F, 0.55F, 0.72F};
    std::optional<double> visibilityMeters;
};

struct DiligentSceneEnvironment {
    DiligentLightingParameters lighting{};
    DiligentWeatherFog fog{};
    DiligentWeatherAtmosphere atmosphere{};
    std::array<float, 4> clearColor{0.45F, 0.65F, 0.88F, 1.0F};
    std::array<double, 3> sunDirection{-0.35, 0.5, 0.8};
    std::array<double, 3> moonDirection{0.0, 0.0, 0.0};
    double moonIlluminatedFraction = 0.0;
    double sunAltitudeDegrees = 0.0;
};

// Builds coherent lighting, fog, and background inputs for one scene view.
[[nodiscard]] DiligentSceneEnvironment buildDiligentSceneEnvironment(
    const Matrix4& view, std::optional<std::array<double, 3>> sunDirection,
    std::optional<double> weatherBrightness, bool reflectionPass, double cameraHeightAboveGround,
    std::optional<double> visibilityMeters, std::optional<double> layerHeightMeters,
    double reflectionAmbientFloor = 0.25);

// Replaces the flat fog colour with a physically based haze/mist colour, enables the sun's
// forward-scattering fog lobe when sunScattering is true, and fills the cloud/precipitation
// radiance inputs. Call after buildDiligentSceneEnvironment with the same view and weather.
void applyDiligentWeatherAtmosphere(DiligentSceneEnvironment& environment, const Matrix4& view,
                                    std::optional<std::array<double, 3>> sunDirection,
                                    std::optional<double> weatherBrightness,
                                    std::optional<double> visibilityMeters,
                                    std::optional<double> fogTopAboveGroundMeters,
                                    std::optional<WeatherCloudType> cloudType, bool sunScattering);

} // namespace openbus::rendering
