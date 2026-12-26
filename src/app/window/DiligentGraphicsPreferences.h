#pragma once

#include "core/GraphicsPreferences.h"
#include "render/diligent/DiligentColorPresent.h"
#include "render/motion/TemporalUpscaling.h"
#include "render/diligent/DiligentMultisampling.h"
#include "render/diligent/DiligentWeatherClouds.h"

#include <cstdint>
#include <optional>
#include <cmath>
#include <stdexcept>
#include <string_view>

namespace openbus::app {

[[nodiscard]] inline openbus::rendering::DiligentDebugView
diligentDebugViewForPreference(std::string_view preference) {
    if (preference == "off")
        return openbus::rendering::DiligentDebugView::None;
    if (preference == "motion_vectors")
        return openbus::rendering::DiligentDebugView::MotionVectors;
    if (preference == "motion_magnitude")
        return openbus::rendering::DiligentDebugView::MotionMagnitude;
    if (preference == "motion_validity")
        return openbus::rendering::DiligentDebugView::MotionValidity;
    if (preference == "linear_depth")
        return openbus::rendering::DiligentDebugView::LinearDepth;
    throw std::invalid_argument("Unsupported Diligent temporal debug-view preference");
}

[[nodiscard]] inline std::string_view
preferenceForDiligentDebugView(openbus::rendering::DiligentDebugView view) {
    switch (view) {
    case openbus::rendering::DiligentDebugView::None:
        return "off";
    case openbus::rendering::DiligentDebugView::MotionVectors:
        return "motion_vectors";
    case openbus::rendering::DiligentDebugView::MotionMagnitude:
        return "motion_magnitude";
    case openbus::rendering::DiligentDebugView::MotionValidity:
        return "motion_validity";
    case openbus::rendering::DiligentDebugView::LinearDepth:
        return "linear_depth";
    }
    throw std::invalid_argument("Unsupported Diligent temporal debug view");
}

struct DiligentGraphicsOptions {
    openbus::rendering::DiligentMultisampling multisampling;
    openbus::rendering::DiligentColorFilter colorFilter =
        openbus::rendering::DiligentColorFilter::None;
    Diligent::Uint32 anisotropy = 1;
    bool generateTextureMipmaps = false;
    bool directionalShadows = true;
    Diligent::Uint32 directionalShadowResolution = 2048;
    double directionalShadowDistance = 650.0;
    std::uint64_t directionalShadowUpdateInterval = 6;
    Diligent::Uint32 directionalShadowPcfTaps = 4;
    double mapTextureScale = 1.0;
    double renderScale = 1.0;
    bool paniniProjection = false;
    double paniniStrength = 1.0;
    bool verticalSync = true;
    openbus::rendering::TemporalUpscalerProvider upscaler =
        openbus::rendering::TemporalUpscalerProvider::Off;
    openbus::rendering::TemporalUpscalerQuality upscalerQuality =
        openbus::rendering::TemporalUpscalerQuality::Quality;
    bool frameGeneration = false;
    openbus::rendering::DiligentWeatherQuality weatherQuality =
        openbus::rendering::DiligentWeatherQuality::Medium;
    // Empty selects the automatic interface scale.
    std::optional<double> uiScale;
};

[[nodiscard]] inline DiligentGraphicsOptions
makeDiligentGraphicsOptions(const openbus::core::GraphicsPreferences& preferences) {
    if (!std::isfinite(preferences.paniniStrength) || preferences.paniniStrength < 0.0 ||
        preferences.paniniStrength > 1.0) {
        throw std::invalid_argument("Panini strength must be between 0 and 1");
    }
    DiligentGraphicsOptions options;
    options.generateTextureMipmaps = preferences.generateTextureMipmaps;
    options.directionalShadows = preferences.directionalShadows;
    switch (preferences.directionalShadowQuality) {
    case openbus::core::DirectionalShadowQuality::Low:
        options.directionalShadowResolution = 1024;
        options.directionalShadowDistance = 350.0;
        options.directionalShadowUpdateInterval = 8;
        options.directionalShadowPcfTaps = 1;
        break;
    case openbus::core::DirectionalShadowQuality::Medium:
        options.directionalShadowResolution = 2048;
        options.directionalShadowDistance = 650.0;
        options.directionalShadowUpdateInterval = 6;
        options.directionalShadowPcfTaps = 4;
        break;
    case openbus::core::DirectionalShadowQuality::High:
        options.directionalShadowResolution = 4096;
        options.directionalShadowDistance = 1200.0;
        options.directionalShadowUpdateInterval = 4;
        options.directionalShadowPcfTaps = 9;
        break;
    }
    options.mapTextureScale = preferences.mapTextureScale;
    options.renderScale = preferences.renderScale;
    options.paniniProjection = preferences.paniniProjection;
    options.paniniStrength = preferences.paniniStrength;
    options.verticalSync = preferences.vsync;
    options.upscaler =
        openbus::rendering::parseTemporalUpscalerProvider(preferences.upscalingProvider);
    options.upscalerQuality =
        openbus::rendering::parseTemporalUpscalerQuality(preferences.upscalingQuality);
    options.frameGeneration = preferences.frameGeneration;
    options.uiScale = preferences.uiScale;
    switch (preferences.weatherEffectsQuality) {
    case openbus::core::WeatherEffectsQuality::Low:
        options.weatherQuality = openbus::rendering::DiligentWeatherQuality::Low;
        break;
    case openbus::core::WeatherEffectsQuality::Medium:
        options.weatherQuality = openbus::rendering::DiligentWeatherQuality::Medium;
        break;
    case openbus::core::WeatherEffectsQuality::High:
        options.weatherQuality = openbus::rendering::DiligentWeatherQuality::High;
        break;
    }

    if (preferences.antiAliasingMode == "off") {
        options.colorFilter = openbus::rendering::DiligentColorFilter::None;
    } else if (preferences.antiAliasingMode == "fxaa") {
        options.colorFilter = openbus::rendering::DiligentColorFilter::Fxaa;
    } else if (preferences.antiAliasingMode == "smaa") {
        options.colorFilter = openbus::rendering::DiligentColorFilter::Smaa;
    } else if (preferences.antiAliasingMode == "msaa") {
        options.multisampling.samples = 4;
    } else {
        throw std::invalid_argument("Unsupported Diligent anti-aliasing preference");
    }

    switch (preferences.anisotropicFiltering) {
    case 1:
    case 2:
    case 4:
    case 8:
    case 16:
        options.anisotropy = static_cast<Diligent::Uint32>(preferences.anisotropicFiltering);
        break;
    default:
        throw std::invalid_argument("Unsupported Diligent anisotropic filtering preference");
    }

    return options;
}

} // namespace openbus::app
