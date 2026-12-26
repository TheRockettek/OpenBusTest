#include "core/GraphicsPreferences.h"
#include "ProbeTempDirectory.h"

#include <array>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

void write(const std::filesystem::path& path, const std::string& value) {
    std::ofstream output(path);
    output << value;
    if (!output)
        throw std::runtime_error("Unable to write test INI");
}

std::string read(const std::filesystem::path& path) {
    std::ifstream input(path);
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

} // namespace

int main() {
    const auto root = openbus::probe::makeProbeDirectory("openbus_graphics_preferences", false);
    try {
        using namespace openbus::core;
        require(parseGraphicsFpsCapOverride("0") == 0.0 &&
                    parseGraphicsFpsCapOverride("60") == 60.0 &&
                    parseGraphicsFpsCapOverride("2000") == 1000.0,
                "FPS environment override parsing is incorrect");
        bool invalidOverride = false;
        try {
            static_cast<void>(parseGraphicsFpsCapOverride("-1"));
        } catch (const std::invalid_argument&) {
            invalidOverride = true;
        }
        require(invalidOverride, "negative FPS override must be rejected");
        require(parseSceneryLightLimitOverride("0") == 0 &&
                    parseSceneryLightLimitOverride("64") == 64 &&
                    parseSceneryLightLimitOverride("16384") == 16384,
                "scenery-light environment override parsing is incorrect");
        for (const std::string invalidLimit : {"", "-1", "1.5", "16385", "unlimited"}) {
            bool invalidSceneryLightLimit = false;
            try {
                static_cast<void>(parseSceneryLightLimitOverride(invalidLimit));
            } catch (const std::invalid_argument&) {
                invalidSceneryLightLimit = true;
            }
            require(invalidSceneryLightLimit,
                    "invalid scenery-light environment override must be rejected");
        }
        const auto path = root / "graphics.ini";
        const auto empty = loadGraphicsPreferences(path);
        require(empty.values == GraphicsPreferences{}, "missing INI must use defaults");
        require(empty.values.sceneryLightLimit == 0,
                "scenery lights must remain unlimited by default");
        require(empty.values.directionalShadows,
                "directional sun shadows must be enabled by default");
        require(empty.values.adaptiveReflectionQuality,
                "adaptive reflection quality must be enabled by default");
        require(empty.values.directionalShadowQuality == DirectionalShadowQuality::Medium,
                "directional shadows must default to medium quality");
        require(empty.values.weatherEffectsQuality == WeatherEffectsQuality::Medium,
                "weather effects must default to medium quality");
        require(empty.values.mapChunkRadius == 2,
                "map streaming must default to a two-tile radius");
        require(!empty.values.showHelpArrows, "help arrows must be hidden by default");
        require(!empty.values.sceneryComplexityLimit.has_value(),
                "scenery complexity must show all objects by default");
        require(empty.values.minimumObjectSizeMainPercent == 2.0,
                "main-view scenery fading must default to two percent");
        require(!empty.values.paniniProjection && empty.values.paniniStrength == 1.0,
                "Panini projection must default off at standard strength");
        write(path, "[visibility]\nscenery_complexity_limit = all\n");
        require(!loadGraphicsPreferences(path).values.sceneryComplexityLimit.has_value(),
                "the all-complexity setting must disable filtering");
        write(path, "\xEF\xBB\xBF; retained comment\n[display]\nmode = exclusive\nwidth = 2560\n"
                    "height = 1440\nrefresh_rate = 144\nmonitor = 1\nvsync = false\nfps_cap = 60\n"
                    "future_option = keep\n[unknown]\nkey = value\n"
                    "[textures]\nanisotropic_filtering = 8\ngenerate_mipmaps = true\n"
                    "vehicle_texture_scale = 0.5\nmap_texture_scale = 0.75\n"
                    "[lighting]\nscenery_light_limit = 128\ndirectional_shadows = false\n"
                    "directional_shadow_quality = high\n"
                    "[antialiasing]\nmode = smaa\n"
                    "[rendering]\nscale = 2.0\npanini = true\npanini_strength = 0.4\n"
                    "[streaming]\nmap_chunk_radius = 3\n"
                    "[visibility]\nscenery_complexity_limit = 2\nshow_help_arrows = true\n"
                    "[advanced]\nvehicle_frustum_culling = false\n"
                    "[debug]\ntemporal_view = motion_magnitude\n"
                    "[upscaling]\nprovider = dlss\nquality = performance\n"
                    "frame_generation = true\n");
        auto file = loadGraphicsPreferences(path);
        require(
            file.values.windowMode == "exclusive" && file.values.width == 2560 &&
                file.values.height == 1440 && file.values.refreshRate == 144 &&
                file.values.monitor == 1 && file.values.anisotropicFiltering == 8 &&
                file.values.generateTextureMipmaps && file.values.mapTextureScale == 0.75 &&
                file.values.sceneryLightLimit == 128 && !file.values.directionalShadows &&
                file.values.directionalShadowQuality == DirectionalShadowQuality::High &&
                file.values.vehicleTextureScale == 0.5 && file.values.antiAliasingMode == "smaa" &&
                file.values.renderScale == 2.0 && file.values.paniniProjection &&
                file.values.paniniStrength == 0.4 && file.values.mapChunkRadius == 3 &&
                file.values.showHelpArrows && !file.values.vehicleFrustumCulling &&
                file.values.sceneryComplexityLimit == std::optional<int>(2) && !file.values.vsync &&
                file.values.fpsCap == 60.0 && file.values.temporalDebugView == "motion_magnitude" &&
                file.values.upscalingProvider == "dlss" &&
                file.values.upscalingQuality == "performance" && file.values.frameGeneration,
            "known settings were not loaded");
        auto allComplexity = file;
        allComplexity.values.sceneryComplexityLimit.reset();
        saveGraphicsPreferences(path, allComplexity);
        require(!loadGraphicsPreferences(path).values.sceneryComplexityLimit.has_value() &&
                    read(path).find("scenery_complexity_limit = all") != std::string::npos,
                "the all-complexity setting must serialize and round-trip");
        saveGraphicsPreferences(path, file);
        file.values.reflectionSize = 512;
        file.values.reflectionInterval = 2;
        file.values.reflectionMaxFps = 30.0;
        file.values.adaptiveReflectionQuality = false;
        file.values.minimumObjectSizeMainPercent = 0.25;
        file.values.minimumObjectSizeMirrorsPercent = 0.5;
        saveGraphicsPreferences(path, file);
        const auto saved = read(path);
        require(saved.starts_with("\xEF\xBB\xBF; retained comment") &&
                    saved.find("future_option = keep") != std::string::npos &&
                    saved.find("[unknown]\nkey = value") != std::string::npos,
                "unknown keys and comments must survive saving");
        require(loadGraphicsPreferences(path).values == file.values,
                "graphics INI settings did not round-trip");
        constexpr std::array shadowQualities = {DirectionalShadowQuality::Low,
                                                DirectionalShadowQuality::Medium,
                                                DirectionalShadowQuality::High};
        constexpr std::array shadowQualityNames = {"low", "medium", "high"};
        const auto shadowQualityPath = root / "shadow-quality.ini";
        for (std::size_t index = 0; index < shadowQualities.size(); ++index) {
            GraphicsPreferences shadowPreferences;
            shadowPreferences.directionalShadowQuality = shadowQualities[index];
            saveGraphicsPreferences(shadowQualityPath, {shadowPreferences, {}});
            const auto serialized = read(shadowQualityPath);
            require(loadGraphicsPreferences(shadowQualityPath).values == shadowPreferences &&
                        serialized.find(std::string("directional_shadow_quality = ") +
                                        shadowQualityNames[index]) != std::string::npos,
                    "directional shadow quality presets must serialize and round-trip");
        }
        constexpr std::array weatherQualities = {WeatherEffectsQuality::Low,
                                                 WeatherEffectsQuality::Medium,
                                                 WeatherEffectsQuality::High};
        for (std::size_t index = 0; index < weatherQualities.size(); ++index) {
            GraphicsPreferences weatherPreferences;
            weatherPreferences.weatherEffectsQuality = weatherQualities[index];
            saveGraphicsPreferences(shadowQualityPath, {weatherPreferences, {}});
            const auto serialized = read(shadowQualityPath);
            require(loadGraphicsPreferences(shadowQualityPath).values == weatherPreferences &&
                        serialized.find(std::string("[rendering]")) != std::string::npos &&
                        serialized.find(std::string("weather_quality = ") +
                                        shadowQualityNames[index]) != std::string::npos,
                    "weather effects quality must serialize and round-trip");
        }
        require(!GraphicsPreferences{}.uiScale.has_value(), "UI scale must default to auto");
        for (const std::optional<double> uiScale :
             {std::optional<double>{}, std::optional<double>{1.5}, std::optional<double>{0.75}}) {
            GraphicsPreferences uiPreferences;
            uiPreferences.uiScale = uiScale;
            saveGraphicsPreferences(shadowQualityPath, {uiPreferences, {}});
            const auto serialized = read(shadowQualityPath);
            require(loadGraphicsPreferences(shadowQualityPath).values == uiPreferences &&
                        serialized.find("[ui]\nscale = " +
                                        std::string(uiScale ? (*uiScale == 1.5 ? "1.5" : "0.75")
                                                            : "auto")) != std::string::npos,
                    "UI scale must serialize and round-trip");
        }
        write(path, "[ui]\nscale = 125%\n");
        require(loadGraphicsPreferences(path).values.uiScale == std::optional<double>(1.25),
                "UI scale must accept percentages");
        for (const std::string mode : {"off", "fxaa", "msaa", "smaa"}) {
            write(path, "[antialiasing]\nmode = " + mode + "\n");
            require(loadGraphicsPreferences(path).values.antiAliasingMode == mode,
                    "supported anti-aliasing mode did not parse");
        }
        write(path, saved);
        auto externalValues = file.values;
        auto editedValues = file.values;
        externalValues.reflectionSize = 256;
        externalValues.windowMode = "borderless";
        externalValues.anisotropicFiltering = 4;
        externalValues.generateTextureMipmaps = false;
        externalValues.mapTextureScale = 1.0;
        externalValues.sceneryLightLimit = 0;
        externalValues.directionalShadows = true;
        externalValues.directionalShadowQuality = DirectionalShadowQuality::Low;
        externalValues.vehicleTextureScale = 1.0;
        externalValues.antiAliasingMode = "off";
        externalValues.renderScale = 0.5;
        externalValues.vehicleFrustumCulling = false;
        externalValues.temporalDebugView = "linear_depth";
        externalValues.mapChunkRadius = 4;
        externalValues.sceneryComplexityLimit = 3;
        externalValues.showHelpArrows = true;
        editedValues.width = 1280;
        editedValues.fpsCap = 75.0;
        editedValues.vehicleTextureScale = 0.75;
        editedValues.renderScale = 0.85;
        editedValues.paniniProjection = true;
        editedValues.paniniStrength = 0.75;
        editedValues.vehicleFrustumCulling = true;
        editedValues.temporalDebugView = "motion_vectors";
        editedValues.mapChunkRadius = 1;
        editedValues.sceneryComplexityLimit = 4;
        editedValues.showHelpArrows = false;
        editedValues.directionalShadows = true;
        editedValues.directionalShadowQuality = DirectionalShadowQuality::Medium;
        externalValues.upscalingQuality = "balanced";
        editedValues.upscalingProvider = "fsr";
        editedValues.uiScale = 2.0;
        const auto merged = mergeGraphicsPreferences(file.values, editedValues, externalValues);
        require(merged.reflectionSize == 256 && merged.windowMode == "borderless" &&
                    merged.anisotropicFiltering == 4 && !merged.generateTextureMipmaps &&
                    merged.mapTextureScale == 1.0 && merged.sceneryLightLimit == 0 &&
                    merged.width == 1280 && merged.vehicleTextureScale == 0.75 &&
                    merged.antiAliasingMode == "off" && merged.fpsCap == 75.0 &&
                    merged.renderScale == 0.85 && merged.vehicleFrustumCulling &&
                    merged.paniniProjection && merged.paniniStrength == 0.75 &&
                    merged.mapChunkRadius == 1 &&
                    merged.sceneryComplexityLimit == std::optional<int>(4) &&
                    !merged.showHelpArrows && merged.directionalShadows &&
                    merged.directionalShadowQuality == DirectionalShadowQuality::Medium &&
                    merged.temporalDebugView == "motion_vectors" &&
                    merged.upscalingProvider == "fsr" && merged.upscalingQuality == "balanced" &&
                    merged.uiScale == std::optional<double>(2.0),
                "saving an edit must retain unrelated external changes");
        auto changedValues = file.values;
        changedValues.generateTextureMipmaps = false;
        changedValues.mapTextureScale = 0.5;
        changedValues.sceneryLightLimit = 1024;
        changedValues.directionalShadows = true;
        changedValues.directionalShadowQuality = DirectionalShadowQuality::Low;
        changedValues.mapChunkRadius = 0;
        changedValues.sceneryComplexityLimit = 1;
        const auto editedMerge = mergeGraphicsPreferences(file.values, changedValues, file.values);
        require(!editedMerge.generateTextureMipmaps && editedMerge.mapTextureScale == 0.5 &&
                    editedMerge.sceneryLightLimit == 1024 && editedMerge.mapChunkRadius == 0 &&
                    editedMerge.sceneryComplexityLimit == std::optional<int>(1) &&
                    editedMerge.directionalShadows &&
                    editedMerge.directionalShadowQuality == DirectionalShadowQuality::Low,
                "edited texture, lighting and visibility preferences must be saved");
        file.values.fpsCap = std::numeric_limits<double>::quiet_NaN();
        bool rejected = false;
        try {
            saveGraphicsPreferences(path, file);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected && read(path) == saved,
                "invalid settings must not replace the original INI");
        for (const std::string invalid : {"[display]\nvsync = maybe\n",
                                          "[display]\nfps_cap = -1\n",
                                          "[display]\nmode = fake\n",
                                          "[ui]\nscale = 0.25\n",
                                          "[ui]\nscale = 4\n",
                                          "[ui]\nscale = big\n",
                                          "[display]\nwidth = 320\n",
                                          "[display]\nrefresh_rate = 60.5\n",
                                          "[display]\nmonitor = -1\n",
                                          "[textures]\nanisotropic_filtering = 3\n",
                                          "[textures]\ngenerate_mipmaps = perhaps\n",
                                          "[textures]\nmap_texture_scale = 0.1\n",
                                          "[lighting]\nscenery_light_limit = -1\n",
                                          "[lighting]\nscenery_light_limit = 1.5\n",
                                          "[lighting]\nscenery_light_limit = 16385\n",
                                          "[lighting]\ndirectional_shadows = maybe\n",
                                          "[lighting]\ndirectional_shadow_quality = ultra\n",
                                          "[textures]\nvehicle_texture_scale = 0.1\n",
                                          "[advanced]\nvehicle_frustum_culling = maybe\n",
                                          "[antialiasing]\nmode = dlss\n",
                                          "[rendering]\nscale = 2.01\n",
                                          "[rendering]\npanini = maybe\n",
                                          "[rendering]\nweather_quality = ultra\n",
                                          "[rendering]\npanini_strength = -0.01\n",
                                          "[rendering]\npanini_strength = 1.01\n",
                                          "[display]\nvsync = true\nvsync = false\n",
                                          "[reflections]\nsize = 400\n",
                                          "[reflections]\nadaptive_quality = maybe\n",
                                          "[debug]\ntemporal_view = unknown\n",
                                          "[upscaling]\nprovider = taa\n",
                                          "[upscaling]\nquality = ultra\n",
                                          "[upscaling]\nframe_generation = maybe\n",
                                          "[streaming]\nmap_chunk_radius = -1\n",
                                          "[streaming]\nmap_chunk_radius = 2.5\n",
                                          "[streaming]\nmap_chunk_radius = 6\n",
                                          "[visibility]\nscenery_complexity_limit = -1\n",
                                          "[visibility]\nscenery_complexity_limit = 101\n",
                                          "[visibility]\nscenery_complexity_limit = 2.5\n",
                                          "[visibility]\nscenery_complexity_limit = invalid\n",
                                          "[visibility]\nmain_minimum_object_percent = 101\n",
                                          "[display\nfps_cap = 60\n"}) {
            write(path, invalid);
            rejected = false;
            try {
                static_cast<void>(loadGraphicsPreferences(path));
            } catch (const std::runtime_error&) {
                rejected = true;
            }
            require(rejected && read(path) == invalid,
                    "malformed settings must be reported without modifying the INI");
        }
        openbus::probe::removeProbeDirectory(root);
        std::cout << "Graphics preferences checks passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Graphics preferences probe failed: " << error.what() << '\n';
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }
}
