#include "render/diligent/DiligentSceneLighting.h"

#include "core/WeatherOptics.h"

#include "render/math/MatrixMath.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace openbus::rendering {

DiligentLightingParameters diligentLightingForObject(const DiligentLightingParameters& lighting,
                                                     const Matrix4& objectToView) {
    const auto isFinite = [](double value) { return std::isfinite(value); };
    if (!std::all_of(objectToView.begin(), objectToView.end(), isFinite) ||
        std::abs(objectToView[3]) > 1.0e-10 || std::abs(objectToView[7]) > 1.0e-10 ||
        std::abs(objectToView[11]) > 1.0e-10 || std::abs(objectToView[15] - 1.0) > 1.0e-10) {
        throw std::invalid_argument("Diligent object-to-view transform must be finite and affine");
    }

    Matrix4 inverse;
    if (!invertAffineMatrix(objectToView, inverse) ||
        !std::all_of(inverse.begin(), inverse.end(), isFinite)) {
        throw std::invalid_argument("Diligent object-to-view transform must be invertible");
    }

    DiligentLightingParameters result = lighting;
    result.objectToView = objectToView;
    result.normalTransform = identityMatrix();
    for (std::size_t column = 0; column < 3; ++column) {
        for (std::size_t row = 0; row < 3; ++row) {
            result.normalTransform[column * 4 + row] = inverse[row * 4 + column];
        }
    }
    return result;
}

DiligentLightingParameters
buildDiligentSceneLighting(const Matrix4& view, std::optional<std::array<double, 3>> sunDirection,
                           std::optional<double> weatherBrightness, bool reflectionPass,
                           double reflectionAmbientFloor) {
    const auto isFinite = [](double value) { return std::isfinite(value); };
    if (!std::all_of(view.begin(), view.end(), isFinite)) {
        throw std::invalid_argument("Diligent scene-light view matrix must be finite");
    }

    const std::array<double, 3> worldDirection =
        sunDirection.value_or(std::array<double, 3>{-0.35, 0.5, 0.8});
    if (!std::all_of(worldDirection.begin(), worldDirection.end(), isFinite) ||
        std::hypot(worldDirection[0], worldDirection[1], worldDirection[2]) < 1.0e-12) {
        throw std::invalid_argument("Diligent scene sun direction must be finite and non-zero");
    }
    if (weatherBrightness &&
        (!isFinite(*weatherBrightness) || *weatherBrightness < 0.0 || *weatherBrightness > 1.0)) {
        throw std::invalid_argument("Diligent weather brightness must be between zero and one");
    }
    if (!isFinite(reflectionAmbientFloor) || reflectionAmbientFloor < 0.0 ||
        reflectionAmbientFloor > 1.0) {
        throw std::invalid_argument(
            "Diligent reflection ambient floor must be between zero and one");
    }

    const double brightness = weatherBrightness.value_or(1.0);
    DiligentLightingParameters lighting;
    lighting.directionalEnabled = true;
    lighting = diligentLightingForObject(lighting, view);
    constexpr double moonAmbientIntensity = 0.12;
    constexpr double daylightAmbientIntensity = 0.68;
    constexpr double daylightDiffuseIntensity = 0.32;
    const double ambientIntensity =
        moonAmbientIntensity + (daylightAmbientIntensity - moonAmbientIntensity) * brightness;
    lighting.ambientIntensity = static_cast<float>(
        std::max(ambientIntensity, reflectionPass ? reflectionAmbientFloor : 0.0));
    lighting.diffuseIntensity = static_cast<float>(daylightDiffuseIntensity * brightness);
    lighting.skyLightIntensity = static_cast<float>(0.12 * brightness);
    lighting.weatherBrightness = static_cast<float>(brightness);
    std::array<double, 3> worldUpView = {};
    for (std::size_t row = 0; row < worldUpView.size(); ++row) {
        worldUpView[row] = view[row + 8];
    }
    const double worldUpLength = std::hypot(worldUpView[0], worldUpView[1], worldUpView[2]);
    if (!isFinite(worldUpLength) || worldUpLength < 1.0e-12) {
        throw std::invalid_argument("Diligent view-space world-up direction is invalid");
    }
    for (std::size_t row = 0; row < lighting.skyLightDirectionView.size(); ++row) {
        const double component = worldUpView[row] / worldUpLength;
        if (!isFinite(component) ||
            std::abs(component) > static_cast<double>(std::numeric_limits<float>::max())) {
            throw std::invalid_argument(
                "Diligent view-space world-up direction exceeds float range");
        }
        lighting.skyLightDirectionView[row] = static_cast<float>(component);
    }
    for (std::size_t row = 0; row < lighting.lightDirectionView.size(); ++row) {
        const double component = view[row] * worldDirection[0] + view[row + 4] * worldDirection[1] +
                                 view[row + 8] * worldDirection[2];
        if (!isFinite(component) ||
            std::abs(component) > static_cast<double>(std::numeric_limits<float>::max())) {
            throw std::invalid_argument("Diligent view-space sun direction exceeds float range");
        }
        lighting.lightDirectionView[row] = static_cast<float>(component);
    }
    if (!std::all_of(lighting.lightDirectionView.begin(), lighting.lightDirectionView.end(),
                     [](float value) { return std::isfinite(value); }) ||
        std::hypot(lighting.lightDirectionView[0], lighting.lightDirectionView[1],
                   lighting.lightDirectionView[2]) < 1.0e-12F) {
        throw std::invalid_argument("Diligent view-space sun direction is invalid");
    }
    return lighting;
}

DiligentWeatherFog buildDiligentWeatherFog(const Matrix4& view, double cameraHeightAboveGround,
                                           std::optional<double> weatherBrightness,
                                           std::optional<double> visibilityMeters,
                                           std::optional<double> layerHeightMeters) {
    const auto isFinite = [](double value) { return std::isfinite(value); };
    const double brightness = weatherBrightness.value_or(1.0);
    if (!std::all_of(view.begin(), view.end(), isFinite) || !isFinite(cameraHeightAboveGround) ||
        std::abs(cameraHeightAboveGround) >
            static_cast<double>(std::numeric_limits<float>::max())) {
        throw std::invalid_argument("Diligent weather-fog view or camera height is invalid");
    }
    if (weatherBrightness && (!isFinite(brightness) || brightness < 0.0 || brightness > 1.0)) {
        throw std::invalid_argument("Diligent weather brightness must be between zero and one");
    }
    if (visibilityMeters && (!isFinite(*visibilityMeters) || *visibilityMeters < 0.0)) {
        throw std::invalid_argument("Diligent weather visibility must be finite and non-negative");
    }
    if (layerHeightMeters &&
        (!isFinite(*layerHeightMeters) || *layerHeightMeters < 0.0 ||
         *layerHeightMeters > static_cast<double>(std::numeric_limits<float>::max()))) {
        throw std::invalid_argument("Diligent weather-fog layer height is invalid");
    }

    DiligentWeatherFog fog;
    fog.color = {static_cast<float>(0.45 * brightness), static_cast<float>(0.65 * brightness),
                 static_cast<float>(0.88 * brightness)};
    fog.density = visibilityMeters
                      ? static_cast<float>(3.912023005428146 / std::max(*visibilityMeters, 1.0))
                      : 0.0F;
    fog.layerHeight = layerHeightMeters ? static_cast<float>(*layerHeightMeters) : -1.0F;
    fog.cameraHeight = static_cast<float>(cameraHeightAboveGround);
    for (std::size_t component = 0; component < fog.worldUpView.size(); ++component) {
        const double value = view[component + 8];
        if (std::abs(value) > static_cast<double>(std::numeric_limits<float>::max())) {
            throw std::invalid_argument("Diligent weather-fog up vector exceeds float range");
        }
        fog.worldUpView[component] = static_cast<float>(value);
    }
    return fog;
}

DiligentSceneEnvironment buildDiligentSceneEnvironment(
    const Matrix4& view, std::optional<std::array<double, 3>> sunDirection,
    std::optional<double> weatherBrightness, bool reflectionPass, double cameraHeightAboveGround,
    std::optional<double> visibilityMeters, std::optional<double> layerHeightMeters,
    double reflectionAmbientFloor) {
    DiligentSceneEnvironment environment;
    environment.lighting = buildDiligentSceneLighting(view, sunDirection, weatherBrightness,
                                                      reflectionPass, reflectionAmbientFloor);
    environment.fog = buildDiligentWeatherFog(view, cameraHeightAboveGround, weatherBrightness,
                                              visibilityMeters, layerHeightMeters);
    environment.lighting.weatherFog = environment.fog;
    environment.clearColor = {environment.fog.color[0], environment.fog.color[1],
                              environment.fog.color[2], 1.0F};
    const std::array<double, 3> worldDirection =
        sunDirection.value_or(std::array<double, 3>{-0.35, 0.5, 0.8});
    const double directionLength =
        std::hypot(worldDirection[0], worldDirection[1], worldDirection[2]);
    if (!std::isfinite(directionLength) || directionLength <= 1.0e-8) {
        throw std::invalid_argument("Diligent scene sun direction must be finite and non-zero");
    }
    environment.sunDirection = {worldDirection[0] / directionLength,
                                worldDirection[1] / directionLength,
                                worldDirection[2] / directionLength};
    environment.sunAltitudeDegrees = std::asin(std::clamp(environment.sunDirection[2], -1.0, 1.0)) *
                                     (180.0 / 3.14159265358979323846);
    return environment;
}

void applyDiligentWeatherAtmosphere(DiligentSceneEnvironment& environment, const Matrix4& view,
                                    std::optional<std::array<double, 3>> sunDirection,
                                    std::optional<double> weatherBrightness,
                                    std::optional<double> visibilityMeters,
                                    std::optional<double> fogTopAboveGroundMeters,
                                    std::optional<WeatherCloudType> cloudType, bool sunScattering) {
    const auto lighting = buildWeatherAtmosphereLighting(
        sunDirection, weatherBrightness, visibilityMeters, cloudType, fogTopAboveGroundMeters);
    const auto toFloat = [](const std::array<double, 3>& value) {
        return std::array<float, 3>{static_cast<float>(value[0]), static_cast<float>(value[1]),
                                    static_cast<float>(value[2])};
    };
    environment.fog.color = toFloat(lighting.fogColor);
    environment.fog.sunInscatterView = {0.0F, 0.0F, 0.0F};
    if (sunScattering && lighting.fogSunInscatter > 0.0) {
        const auto& sun = environment.sunDirection;
        for (std::size_t row = 0; row < 3; ++row) {
            environment.fog.sunInscatterView[row] = static_cast<float>(
                (view[row] * sun[0] + view[row + 4] * sun[1] + view[row + 8] * sun[2]) *
                lighting.fogSunInscatter);
        }
    }
    environment.lighting.weatherFog = environment.fog;
    environment.clearColor = {environment.fog.color[0], environment.fog.color[1],
                              environment.fog.color[2], 1.0F};
    environment.atmosphere.sunColor = toFloat(lighting.sunColor);
    environment.atmosphere.ambientColor = toFloat(lighting.ambientColor);
    environment.atmosphere.visibilityMeters = visibilityMeters;
}

} // namespace openbus::rendering
