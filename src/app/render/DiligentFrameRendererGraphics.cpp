#include "app/render/detail/DiligentFrameRendererImpl.h"

namespace openbus::rendering {

double DiligentFrameRenderer::uiScale() const noexcept {
    return impl_->gui.uiScale();
}

void DiligentFrameRenderer::applyGraphicsOptions(
    const openbus::app::DiligentGraphicsOptions& options) {
    if (options.anisotropy != 1 && options.anisotropy != 2 && options.anisotropy != 4 &&
        options.anisotropy != 8 && options.anisotropy != 16) {
        throw std::invalid_argument("Invalid Diligent graphics anisotropy option");
    }
    validateTextureScale(options.mapTextureScale, "Diligent map texture scale");
    if (!std::isfinite(options.renderScale) || options.renderScale < 0.5 ||
        options.renderScale > 2.0) {
        throw std::invalid_argument("Diligent render scale must be between 0.5 and 2.0");
    }

    impl_->gui.setUiScale(options.uiScale);
    auto& upscaling = impl_->upscaling;
    impl_->weatherQuality = options.weatherQuality;
    upscaling.userRenderScale = options.renderScale;
    upscaling.userMultisampling = options.multisampling;
    upscaling.userColorFilter = options.colorFilter;
    upscaling.userMultisamplingRequested = options.multisampling.samples > 1;
    if (upscaling.requested != options.upscaler) {
        // A new explicit choice gets a fresh attempt at providers that failed earlier.
        upscaling.fsrRuntimeFailure.reset();
        upscaling.dlssRuntimeFailure.reset();
    }
    upscaling.requested = options.upscaler;
    upscaling.quality = options.upscalerQuality;
    upscaling.frameGenerationRequested = options.frameGeneration;
    configureTemporalUpscaling();
    setTextureQuality(options.generateTextureMipmaps, options.mapTextureScale);
    impl_->directionalShadowsEnabled = options.directionalShadows;
    if (!options.directionalShadows) {
        impl_->directionalShadowMaps.reset();
    }
    impl_->defaultAnisotropy = (std::min)(options.anisotropy, maximumAnisotropy());
    setVerticalSync(options.verticalSync);
}

void DiligentFrameRenderer::configureTemporalUpscaling() {
    auto& upscaling = impl_->upscaling;
    upscaling.reconfigurePending = false;
    const TemporalUpscalerProvider previous = upscaling.resolution.effective;
    if (upscaling.requested == TemporalUpscalerProvider::Off) {
        upscaling.resolution = {};
    } else {
        TemporalUpscalerAvailability availability;
        availability.fsrUnavailableReason = impl_->fsrUnavailableReason();
        // Probing DLSS initializes NGX, so only do it when DLSS could actually be selected.
        if (upscaling.requested == TemporalUpscalerProvider::Dlss ||
            availability.fsrUnavailableReason) {
            availability.dlssUnavailableReason = impl_->dlssUnavailableReason();
        }
        upscaling.resolution = resolveTemporalUpscaler(upscaling.requested, availability);
    }
    const bool active = impl_->temporalUpscalerActive();
    if (!active || upscaling.resolution.effective != previous) {
        upscaling.instance.reset();
        upscaling.output.Release();
        upscaling.resetPending = true;
    }
    upscaling.jitter = {};

    // Temporal upscalers replace MSAA and post-process anti-aliasing and own the render scale.
    setRenderingScale(active ? temporalUpscalerRenderScale(upscaling.quality)
                             : upscaling.userRenderScale);
    setMultisampling(active ? DiligentMultisampling{} : upscaling.userMultisampling);
    setDefaultColorFilter(upscaling.userColorFilter, upscaling.userMultisamplingRequested);

    const DiligentTemporalUpscalerStatus status = temporalUpscalerStatus();
    std::string description =
        "requested " + std::string(temporalUpscalerProviderLabel(status.requested)) + ", using " +
        std::string(temporalUpscalerProviderLabel(status.effective));
    if (status.effective != TemporalUpscalerProvider::Off) {
        description += " (" + std::string(temporalUpscalerQualityLabel(status.quality)) + ")";
    }
    if (!status.fallbackReason.empty()) {
        description += "; " + status.fallbackReason;
    }
    if (status.frameGenerationRequested) {
        description += "; frame generation " +
                       std::string(status.frameGenerationActive ? "on" : "off") +
                       (status.frameGenerationReason.empty() ? std::string()
                                                             : ": " + status.frameGenerationReason);
    }
    if (description != upscaling.loggedState) {
        Logger("TemporalUpscaling").Info(description);
        upscaling.loggedState = description;
    }
}

DiligentTemporalUpscalerStatus DiligentFrameRenderer::temporalUpscalerStatus() const {
    const auto& upscaling = impl_->upscaling;
    DiligentTemporalUpscalerStatus status;
    status.requested = upscaling.requested;
    status.effective = upscaling.resolution.effective;
    status.quality = upscaling.quality;
    status.fallbackReason = upscaling.resolution.fallbackReason;
    status.frameGenerationRequested = upscaling.frameGenerationRequested;
    status.renderWidth = impl_->scene.targets().width();
    status.renderHeight = impl_->scene.targets().height();
    if (status.effective != TemporalUpscalerProvider::Off) {
        status.outputWidth = impl_->upscaledDimension(status.renderWidth);
        status.outputHeight = impl_->upscaledDimension(status.renderHeight);
    }
    if (upscaling.frameGenerationRequested) {
        // Frame generation stays off until a provider path is verified on real hardware;
        // super resolution keeps running either way.
        switch (status.effective) {
        case TemporalUpscalerProvider::Off:
            status.frameGenerationReason = "requires an active temporal upscaler";
            break;
        case TemporalUpscalerProvider::Dlss:
            status.frameGenerationReason = "DLSS Frame Generation is not yet verified with OpenBus";
            break;
        case TemporalUpscalerProvider::Fsr:
            status.frameGenerationReason =
                "FidelityFX Super Resolution 2 does not include frame generation";
            break;
        }
    }
    return status;
}

void DiligentFrameRenderer::setRenderingScale(double scale) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot change Diligent render scale during scene drawing");
    }
    if (!std::isfinite(scale) || scale < minimumInternalRenderScale || scale > 2.0) {
        throw std::invalid_argument("Diligent render scale must be between 0.25 and 2.0");
    }
    if (scale == impl_->renderScale) {
        return;
    }
    if (impl_->displayWidth > 0 && impl_->displayHeight > 0 && !impl_->frame.isSuspended()) {
        const Diligent::Uint32 width = scaledRenderDimension(impl_->displayWidth, scale);
        const Diligent::Uint32 height = scaledRenderDimension(impl_->displayHeight, scale);
        impl_->scene.resize(impl_->frame.immediateContext(), width, height);
    }
    impl_->renderScale = scale;
    impl_->sceneUsesPaniniScale = false;
    impl_->scene.invalidateHistory();
    impl_->humanPoseHistory.invalidate();
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

void DiligentFrameRenderer::setTextureQuality(bool generateMipmaps, double mapTextureScale) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot change Diligent texture quality during scene drawing");
    }
    validateTextureScale(mapTextureScale, "Diligent map texture scale");
    if (impl_->generateMipmaps == generateMipmaps && impl_->mapTextureScale == mapTextureScale) {
        return;
    }
    const bool mapQualityChanged =
        impl_->mapTextureScale != mapTextureScale || impl_->generateMipmaps != generateMipmaps;
    impl_->sceneryAssets.setTextureQuality(generateMipmaps, mapTextureScale);
    impl_->generateMipmaps = generateMipmaps;
    impl_->mapTextureScale = mapTextureScale;
    if (mapQualityChanged && impl_->mapTiles) {
        impl_->pendingMapTiles.reset();
        impl_->mapTileQualityRefreshPending = true;
    }
}

void DiligentFrameRenderer::setMultisampling(DiligentMultisampling multisampling) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot change Diligent multisampling during scene drawing");
    }
    const DiligentMultisamplingSelection selection = selectDiligentMultisampling(
        impl_->frame.device(), impl_->includeLinearDepth, multisampling);
    if (selection.multisampling.samples == impl_->scene.targets().samples()) {
        impl_->multisamplingSelection = selection;
        return;
    }

    auto primitives = std::make_unique<DiligentPrimitiveRenderer>(
        impl_->frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, Diligent::TEX_FORMAT_D32_FLOAT,
        selection.multisampling, impl_->includeLinearDepth);
    auto weatherClouds = std::make_unique<DiligentWeatherClouds>(
        impl_->frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, selection.multisampling,
        impl_->includeLinearDepth);
    auto weatherPrecipitation = std::make_unique<DiligentWeatherPrecipitation>(
        impl_->frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM, selection.multisampling,
        impl_->includeLinearDepth);

    impl_->frame.waitForIdle();
    impl_->scene.reconfigureMultisampling(impl_->frame.device(), selection.multisampling);
    impl_->primitives.swap(primitives);
    impl_->weatherClouds.swap(weatherClouds);
    impl_->weatherPrecipitation.swap(weatherPrecipitation);
    impl_->multisamplingSelection = selection;
    impl_->humanPoseHistory.invalidate();
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

void DiligentFrameRenderer::setDefaultColorFilter(DiligentColorFilter filter,
                                                  bool multisamplingRequested) {
    switch (filter) {
    case DiligentColorFilter::None:
    case DiligentColorFilter::Fxaa:
    case DiligentColorFilter::Smaa:
        break;
    default:
        throw std::invalid_argument("Invalid Diligent default color filter");
    }
    impl_->upscaling.userColorFilter = filter;
    impl_->upscaling.userMultisamplingRequested = multisamplingRequested;
    if (impl_->temporalUpscalerActive()) {
        impl_->defaultColorFilter = DiligentColorFilter::None;
        return;
    }
    const bool multisamplingUnavailable =
        multisamplingRequested && impl_->scene.targets().samples() == 1;
    impl_->defaultColorFilter = multisamplingUnavailable ? DiligentColorFilter::Fxaa : filter;
}

const MotionDataFrame& DiligentFrameRenderer::frameData() const {
    impl_->requireActiveScene("Frame metadata access");
    return impl_->scene.frameData();
}

const DiligentSceneEnvironment& DiligentFrameRenderer::sceneEnvironment() const {
    impl_->requireActiveScene("Scene environment access");
    if (!impl_->activeEnvironment.has_value()) {
        throw std::logic_error(
            "The active Diligent frame was not started with a scene environment");
    }
    return *impl_->activeEnvironment;
}

} // namespace openbus::rendering
