#include "app/window/DiligentGraphicsPreferences.h"
#include "render/diligent/DiligentMapLighting.h"
#include "render/diligent/DiligentSceneLighting.h"
#include "render/diligent/DiligentMapTileAsset.h"
#include "render/diligent/DiligentRenderUtils.h"
#include "render/math/MatrixMath.h"
#include "render/MapLighting.h"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

double dot(const std::array<float, 3>& lhs, const std::array<float, 3>& rhs) {
    return static_cast<double>(lhs[0]) * rhs[0] + static_cast<double>(lhs[1]) * rhs[1] +
           static_cast<double>(lhs[2]) * rhs[2];
}

std::array<float, 3> normalized(const std::array<float, 3>& vector) {
    const float length = std::hypot(vector[0], vector[1], vector[2]);
    return {vector[0] / length, vector[1] / length, vector[2] / length};
}

std::array<float, 3> transformedUp(const openbus::rendering::Matrix4& transform) {
    return {static_cast<float>(transform[8]), static_cast<float>(transform[9]),
            static_cast<float>(transform[10])};
}

} // namespace

int main() {
    using namespace openbus::rendering;
    try {
        const Matrix4 identity = identityMatrix();
        for (const float minimumNdcZ : {-1.0F, 0.0F}) {
            const Matrix4 deviceAdjustedMatrix =
                deviceNdcDepthTransform(identity, minimumNdcZ);
            const auto rasterRows = diligent_detail::clipTransformRows(identity, minimumNdcZ);
            const auto receiverRows = diligent_detail::shadowClipTransformRows(
                deviceAdjustedMatrix, minimumNdcZ, true);
            require(rasterRows == receiverRows,
                    "directional-shadow raster and receiver transforms must match");
            if (minimumNdcZ == -1.0F) {
                require(rasterRows == diligent_detail::matrixRows(identity),
                        "negative-one-to-one NDC depth must not be remapped");
            }
        }

        openbus::core::GraphicsPreferences shadowPreferences;
        auto shadowOptions = openbus::app::makeDiligentGraphicsOptions(shadowPreferences);
        require(shadowOptions.directionalShadows &&
                    shadowOptions.directionalShadowResolution == 2048 &&
                    shadowOptions.directionalShadowDistance == 650.0 &&
                    shadowOptions.directionalShadowUpdateInterval == 6 &&
                    shadowOptions.directionalShadowPcfTaps == 4,
                "medium directional-shadow quality must use balanced defaults");
        shadowPreferences.directionalShadowQuality =
            openbus::core::DirectionalShadowQuality::Low;
        shadowOptions = openbus::app::makeDiligentGraphicsOptions(shadowPreferences);
        require(shadowOptions.directionalShadowResolution == 1024 &&
                    shadowOptions.directionalShadowDistance == 350.0 &&
                    shadowOptions.directionalShadowUpdateInterval == 8 &&
                    shadowOptions.directionalShadowPcfTaps == 1,
                "low directional-shadow quality must reduce rendering cost");
        shadowPreferences.directionalShadowQuality =
            openbus::core::DirectionalShadowQuality::High;
        shadowOptions = openbus::app::makeDiligentGraphicsOptions(shadowPreferences);
        require(shadowOptions.directionalShadowResolution == 4096 &&
                    shadowOptions.directionalShadowDistance == 1200.0 &&
                    shadowOptions.directionalShadowUpdateInterval == 4 &&
                    shadowOptions.directionalShadowPcfTaps == 9,
                "high directional-shadow quality must retain full settings");

        const std::array<double, 3> eye = {0.0, 0.0, 0.0};
        const std::array<double, 3> up = {0.0, 0.0, 1.0};
        const std::array<double, 3> sun = {-0.3, 0.5, 0.8};
        const Matrix4 firstView = makeLookDirectionMatrix(eye, {0.0, 1.0, 0.0}, up);
        const Matrix4 secondView = makeLookDirectionMatrix(eye, {1.0, 0.0, 0.0}, up);
        const DiligentSceneEnvironment environment = buildDiligentSceneEnvironment(
            firstView, sun, 1.0, false, 0.0, std::nullopt, std::nullopt);
        {
            openbus::core::GraphicsPreferences weatherPreferences;
            require(openbus::app::makeDiligentGraphicsOptions(weatherPreferences).weatherQuality ==
                        DiligentWeatherQuality::Medium,
                    "weather effects must default to medium quality");
            weatherPreferences.weatherEffectsQuality = openbus::core::WeatherEffectsQuality::Low;
            require(openbus::app::makeDiligentGraphicsOptions(weatherPreferences).weatherQuality ==
                        DiligentWeatherQuality::Low,
                    "low weather effects preference must select the flat renderer");
            weatherPreferences.weatherEffectsQuality = openbus::core::WeatherEffectsQuality::High;
            require(openbus::app::makeDiligentGraphicsOptions(weatherPreferences).weatherQuality ==
                        DiligentWeatherQuality::High,
                    "high weather effects preference must select the high renderer");

            // The weather atmosphere replaces the fixed fog tint with a physical haze colour and
            // only adds the sun's forward-scattering lobe when requested.
            auto hazy = buildDiligentSceneEnvironment(firstView, sun, 1.0, false, 2.0, 4000.0,
                                                      std::nullopt);
            applyDiligentWeatherAtmosphere(hazy, firstView, sun, 1.0, 4000.0, std::nullopt,
                                           openbus::WeatherCloudType::Cumulus1, true);
            const auto lobe = hazy.fog.sunInscatterView;
            const double lobeLength = std::hypot(lobe[0], lobe[1], lobe[2]);
            std::array<double, 3> expectedSun{};
            for (std::size_t row = 0; row < 3; ++row) {
                expectedSun[row] = firstView[row] * sun[0] + firstView[row + 4] * sun[1] +
                                   firstView[row + 8] * sun[2];
            }
            const double expectedLength =
                std::hypot(expectedSun[0], expectedSun[1], expectedSun[2]);
            require(lobeLength > 0.0 &&
                        std::abs((lobe[0] * expectedSun[0] + lobe[1] * expectedSun[1] +
                                  lobe[2] * expectedSun[2]) /
                                     (lobeLength * expectedLength) -
                                 1.0) < 1.0e-4,
                    "fog sun lobe must point at the view-space sun");
            require(hazy.fog.color[2] > hazy.fog.color[0] &&
                        hazy.lighting.weatherFog.color == hazy.fog.color &&
                        hazy.clearColor[0] == hazy.fog.color[0],
                    "daylight haze must be bluish and shared by lighting and the clear colour");
            require(hazy.atmosphere.sunColor[0] > hazy.atmosphere.sunColor[2] &&
                        hazy.atmosphere.ambientColor[2] > hazy.atmosphere.ambientColor[0],
                    "hazy sunlight must be reddened and skylight bluish");
            applyDiligentWeatherAtmosphere(hazy, firstView, sun, 1.0, 4000.0, std::nullopt,
                                           openbus::WeatherCloudType::Cumulus1, false);
            require(hazy.fog.sunInscatterView == std::array<float, 3>{0.0F, 0.0F, 0.0F} &&
                        hazy.lighting.weatherFog.sunInscatterView == hazy.fog.sunInscatterView,
                    "low weather quality must disable the fog sun lobe");
        }

        const DiligentLightingParameters first =
            buildDiligentSceneLighting(firstView, sun, 1.0, false);
        const DiligentLightingParameters second =
            buildDiligentSceneLighting(secondView, sun, 1.0, false);
        const DiligentLightingParameters night =
            buildDiligentSceneLighting(firstView, sun, 0.06, false);
        const DiligentLightingParameters dawn =
            buildDiligentSceneLighting(firstView, sun, 0.5, false);

        const double firstDiffuse =
            dot(transformedUp(first.normalTransform), normalized(first.lightDirectionView));
        const double secondDiffuse =
            dot(transformedUp(second.normalTransform), normalized(second.lightDirectionView));
        const double expected =
            sun[2] / std::hypot(sun[0], sun[1], sun[2]);
        const auto expectedSkyDirection =
            normalized({static_cast<float>(firstView[8]), static_cast<float>(firstView[9]),
                        static_cast<float>(firstView[10])});
        const double expectedAltitude =
            std::asin(expected) * (180.0 / 3.14159265358979323846);
        require(std::abs(firstDiffuse - expected) < 1.0e-5 &&
                    std::abs(secondDiffuse - expected) < 1.0e-5,
                "directional lighting changed when the camera rotated");
        require(std::abs(environment.sunAltitudeDegrees - expectedAltitude) < 1.0e-10,
                "scene environment did not preserve sun altitude for sky stage selection");
        require(first.objectToView == firstView && second.objectToView == secondView,
                "scene lighting did not retain the view transform for world-space geometry");
        require(std::abs(dot(first.skyLightDirectionView, expectedSkyDirection) - 1.0) < 1.0e-5 &&
                    first.skyLightIntensity > dawn.skyLightIntensity &&
                    dawn.skyLightIntensity > night.skyLightIntensity &&
                    std::abs(first.skyLightIntensity - 0.12F) < 1.0e-6F,
                "upper-sky diffuse fill did not follow world-up and daylight brightness");
        require(night.ambientIntensity > 0.1F && night.ambientIntensity < dawn.ambientIntensity &&
                    dawn.ambientIntensity < first.ambientIntensity,
                "ambient moonlight was missing or did not transition smoothly into daylight");
        const std::array<double, 3> lowMorningSunDirection = {0.9816271834, 0.0, 0.1908089954};
        const DiligentLightingParameters lowMorningSun =
            buildDiligentSceneLighting(firstView, lowMorningSunDirection, 1.0, false);
        require(
            std::abs(first.ambientIntensity - 0.68F) < 1.0e-6F &&
                std::abs(first.diffuseIntensity - 0.32F) < 1.0e-6F &&
                std::abs(first.ambientIntensity + first.diffuseIntensity - 1.0F) < 1.0e-6F &&
                std::abs(dawn.ambientIntensity + dawn.diffuseIntensity - 0.56F) < 1.0e-6F &&
                std::abs(lowMorningSun.ambientIntensity - first.ambientIntensity) < 1.0e-6F,
            "daylight ambient fill did not reduce direct contrast while preserving light energy");
        require(mapLightStrengthForEnvironmentBrightness(1.0) == 0.0 &&
                    mapLightStrengthForEnvironmentBrightness(0.0) == 1.0 &&
                    mapLightStrengthForEnvironmentBrightness(0.25) == 0.75 &&
                    mapLightStrengthForEnvironmentBrightness(std::nullopt) == 0.0,
                "terrain lightmap strength did not follow environment brightness");
        const std::array<MapPointLight, 1> mapLights = {
            MapPointLight{{1.0, 2.0, 3.0}, {1.0, 0.75, 0.5}, 10.0}};
        const double nightLightStrength = mapLightStrengthForEnvironmentBrightness(0.0);
        const auto nightLights =
            buildDiligentMapPointLights(mapLights, firstView, eye, nightLightStrength, 32);
        const auto unlimitedNightLights =
            buildDiligentMapPointLights(mapLights, firstView, eye, nightLightStrength, 0);
        const auto expectedLightPosition =
            transformPoint(firstView, {1.0, 2.0, 3.0, 1.0});
        require(nightLights.size() == 1 && nightLights.front().intensity == 1.0F &&
                    std::abs(nightLights.front().positionView[0] -
                             expectedLightPosition[0] / expectedLightPosition[3]) < 1.0e-5 &&
                    std::abs(nightLights.front().positionView[1] -
                             expectedLightPosition[1] / expectedLightPosition[3]) < 1.0e-5 &&
                    std::abs(nightLights.front().positionView[2] -
                             expectedLightPosition[2] / expectedLightPosition[3]) < 1.0e-5,
                "night map lights were not enabled or transformed into view space");
        require(unlimitedNightLights.size() == mapLights.size(),
                "zero map-light limit did not select all lights as documented");
        const auto dayLights = buildDiligentMapPointLights(
            mapLights, firstView, eye, mapLightStrengthForEnvironmentBrightness(1.0), 32);
        require(dayLights.empty(), "map point lights remained enabled at full daylight");
        require(diligentMapRoadTextureSeasonIndex(DiligentMapWeather{0.0F, 0.5F, 0.0F, 2}) == 5 &&
                    diligentMapRoadTextureSeasonIndex(DiligentMapWeather{0.0F, 0.0F, 0.0F, 4}) ==
                        4,
                "road texture selection did not prioritize WinterSnowfall only when road snow exists");

        const Matrix4 singular = {0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                                  0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
        bool rejectedSingular = false;
        try {
            static_cast<void>(diligentLightingForObject(first, singular));
        } catch (const std::invalid_argument&) {
            rejectedSingular = true;
        }
        require(rejectedSingular, "singular object-to-view transform was accepted");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
