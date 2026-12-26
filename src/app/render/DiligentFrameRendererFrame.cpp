#include "app/render/detail/DiligentFrameRendererImpl.h"

namespace openbus::rendering {

bool DiligentFrameRenderer::isSuspended() const noexcept {
    return impl_->frame.isSuspended();
}

void DiligentFrameRenderer::resize(Diligent::Uint32 width, Diligent::Uint32 height) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot resize the Diligent frame renderer during scene drawing");
    }
    const bool wasSuspended = impl_->frame.isSuspended();
    const bool displayDimensionsChanged =
        width != impl_->displayWidth || height != impl_->displayHeight;
    impl_->frame.resize(width, height);
    impl_->displayWidth = width;
    impl_->displayHeight = height;
    bool renderDimensionsChanged = false;
    if (width > 0 && height > 0 &&
        (displayDimensionsChanged || wasSuspended || !impl_->sceneUsesPaniniScale)) {
        const Diligent::Uint32 renderWidth = scaledRenderDimension(width, impl_->renderScale);
        const Diligent::Uint32 renderHeight = scaledRenderDimension(height, impl_->renderScale);
        renderDimensionsChanged = renderWidth != impl_->scene.targets().width() ||
                                  renderHeight != impl_->scene.targets().height();
        if (renderDimensionsChanged) {
            impl_->scene.resize(impl_->frame.immediateContext(), renderWidth, renderHeight);
        }
        impl_->sceneUsesPaniniScale = false;
    }
    if (displayDimensionsChanged || renderDimensionsChanged || wasSuspended || width == 0 ||
        height == 0) {
        impl_->scene.invalidateHistory();
        impl_->humanPoseHistory.invalidate();
        impl_->invalidateMotionHistoryOnNextFrame = true;
    }
}

void DiligentFrameRenderer::invalidateHistory() {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot invalidate Diligent frame history during scene drawing");
    }
    impl_->scene.invalidateHistory();
    impl_->humanPoseHistory.invalidate();
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

void DiligentFrameRenderer::setVerticalSync(bool enabled) noexcept {
    impl_->frame.setVerticalSync(enabled);
}

void DiligentFrameRenderer::waitForIdle() {
    impl_->frame.waitForIdle();
}

bool DiligentFrameRenderer::beginFrame(const MotionDataFrame& frame,
                                       const std::array<float, 4>& clearColor) {
    if (impl_->sceneActive) {
        throw std::logic_error("The previous Diligent scene frame has not been completed");
    }
    if (impl_->frame.isSuspended()) {
        impl_->activeEnvironment.reset();
        impl_->humanPoseHistory.invalidate();
        impl_->invalidateMotionHistoryOnNextFrame = true;
        return false;
    }
    impl_->humanPoseHistory.beginFrame(frame);
    impl_->activeEnvironment.reset();
    try {
        Diligent::IDeviceContext& context = impl_->frame.immediateContext();
        impl_->scene.beginScene(context, frame, clearColor);
        if (impl_->defaultAnisotropy != 0) {
            impl_->scene.meshes().setDefaultAnisotropy(impl_->defaultAnisotropy);
        }
        impl_->scene.meshes().setSpotlightShadowMapView(
            impl_->spotlightShadowMaps != nullptr
                ? &impl_->spotlightShadowMaps->shaderResourceView()
                : nullptr);
        impl_->scene.meshes().setDirectionalShadowMapView(
            impl_->directionalShadowMaps != nullptr
                ? &impl_->directionalShadowMaps->shaderResourceView()
                : nullptr);
        impl_->scene.meshes().setPointLights(context, {});
        impl_->scene.meshes().setSpotLights(context, {});
    } catch (...) {
        impl_->humanPoseHistory.invalidate();
        throw;
    }
    impl_->sceneActive = true;
    return true;
}

bool DiligentFrameRenderer::beginFrame(const MotionDataFrame& frame,
                                       const DiligentSceneEnvironment& environment) {
    if (!beginFrame(frame, environment.clearColor)) {
        return false;
    }
    impl_->activeEnvironment = environment;
    impl_->drawMapSkyBackground();
    return true;
}

void DiligentFrameRenderer::resizeSceneTargetsForDisplay(int width, int height,
                                                         const PaniniProjection* panini) {
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("Diligent display dimensions must be positive");
    }
    if (impl_->frame.isSuspended()) {
        return;
    }
    if (impl_->upscaling.reconfigurePending) {
        configureTemporalUpscaling();
    }
    const double scale =
        panini != nullptr ? paniniRenderScale(impl_->renderScale, *panini) : impl_->renderScale;
    const Diligent::Uint32 renderWidth =
        scaledRenderDimension(static_cast<Diligent::Uint32>(width), scale);
    const Diligent::Uint32 renderHeight =
        scaledRenderDimension(static_cast<Diligent::Uint32>(height), scale);
    if (renderWidth == impl_->scene.targets().width() &&
        renderHeight == impl_->scene.targets().height()) {
        impl_->sceneUsesPaniniScale = scale != impl_->renderScale;
        return;
    }
    impl_->scene.resize(impl_->frame.immediateContext(), renderWidth, renderHeight);
    impl_->sceneUsesPaniniScale = scale != impl_->renderScale;
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

bool DiligentFrameRenderer::beginFrame(MotionHistory& history, std::uint64_t frameId,
                                       double timestampSeconds,
                                       const openbus::app::DiligentCameraView& camera,
                                       int displayWidth, int displayHeight,
                                       const std::array<float, 4>& clearColor) {
    if (impl_->frame.isSuspended()) {
        return beginFrame(history, frameId, timestampSeconds, camera.viewportWidth,
                          camera.viewportHeight, camera.view, camera.projection, displayWidth,
                          displayHeight, clearColor);
    }
    resizeSceneTargetsForDisplay(camera.viewportWidth, camera.viewportHeight);
    return beginFrame(history, frameId, timestampSeconds,
                      static_cast<int>(impl_->scene.targets().width()),
                      static_cast<int>(impl_->scene.targets().height()), camera.view,
                      camera.projection, displayWidth, displayHeight, clearColor);
}

bool DiligentFrameRenderer::beginFrame(MotionHistory& history, std::uint64_t frameId,
                                       double timestampSeconds,
                                       const openbus::app::DiligentCameraView& camera,
                                       int displayWidth, int displayHeight,
                                       const DiligentSceneEnvironment& environment,
                                       const PaniniProjection* panini) {
    if (impl_->frame.isSuspended()) {
        return beginFrame(history, frameId, timestampSeconds, camera.viewportWidth,
                          camera.viewportHeight, camera.view, camera.projection, displayWidth,
                          displayHeight, environment);
    }
    resizeSceneTargetsForDisplay(camera.viewportWidth, camera.viewportHeight, panini);
    return beginFrame(history, frameId, timestampSeconds,
                      static_cast<int>(impl_->scene.targets().width()),
                      static_cast<int>(impl_->scene.targets().height()), camera.view,
                      camera.projection, displayWidth, displayHeight, environment);
}

bool DiligentFrameRenderer::beginFrame(MotionHistory& history, std::uint64_t frameId,
                                       double timestampSeconds, int width, int height,
                                       const Matrix4& view, const Matrix4& projection,
                                       int displayWidth, int displayHeight,
                                       const std::array<float, 4>& clearColor) {
    if (impl_->sceneActive) {
        throw std::logic_error("The previous Diligent scene frame has not been completed");
    }
    if (impl_->frame.isSuspended()) {
        history.invalidate();
        impl_->invalidateMotionHistoryOnNextFrame = true;
        return false;
    }
    if (impl_->invalidateMotionHistoryOnNextFrame) {
        history.invalidate();
    }
    Matrix4 renderProjection = projection;
    auto& upscaling = impl_->upscaling;
    if (impl_->temporalUpscalerActive() && width > 0 && height > 0) {
        // Sub-pixel jitter lets the upscaler accumulate detail between render pixels.
        const int outputWidth =
            static_cast<int>(impl_->upscaledDimension(static_cast<Diligent::Uint32>(width)));
        const int phases = temporalJitterPhaseCount(width, outputWidth);
        const auto offset = temporalJitterOffset(upscaling.jitterIndex++, phases);
        renderProjection = applyProjectionJitter(projection, offset, width, height);
        upscaling.jitter = {static_cast<float>(offset[0]), static_cast<float>(offset[1])};
    } else {
        upscaling.jitter = {};
    }
    history.beginFrame(frameId, timestampSeconds, width, height, view, renderProjection,
                       displayWidth, displayHeight);
    try {
        if (!beginFrame(history.frame(), clearColor)) {
            history.invalidate();
            impl_->invalidateMotionHistoryOnNextFrame = true;
            return false;
        }
    } catch (...) {
        history.invalidate();
        impl_->invalidateMotionHistoryOnNextFrame = true;
        throw;
    }
    impl_->activeMotionHistory = &history;
    impl_->invalidateMotionHistoryOnNextFrame = false;
    return true;
}

bool DiligentFrameRenderer::beginFrame(MotionHistory& history, std::uint64_t frameId,
                                       double timestampSeconds, int width, int height,
                                       const Matrix4& view, const Matrix4& projection,
                                       int displayWidth, int displayHeight,
                                       const DiligentSceneEnvironment& environment) {
    if (!beginFrame(history, frameId, timestampSeconds, width, height, view, projection,
                    displayWidth, displayHeight, environment.clearColor)) {
        return false;
    }
    impl_->activeEnvironment = environment;
    impl_->drawMapSkyBackground();
    return true;
}

void DiligentFrameRenderer::beginUiFrame(bool manageMouseCursor) {
    if (impl_->uiActive) {
        throw std::logic_error("Diligent UI frame has already started");
    }
    impl_->gui.beginFrame(manageMouseCursor);
    impl_->uiActive = true;
}

void DiligentFrameRenderer::endUiOnlyFrame(const std::array<float, 4>& clearColor) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot present a UI-only frame during scene drawing");
    }
    if (!impl_->uiActive) {
        throw std::logic_error("Diligent UI-only frame has not been started");
    }
    if (impl_->frame.isSuspended()) {
        cancelUiFrame();
        return;
    }
    if (!std::all_of(clearColor.begin(), clearColor.end(),
                     [](float value) { return std::isfinite(value); })) {
        cancelUiFrame();
        throw std::invalid_argument("Diligent UI clear color must be finite");
    }

    try {
        Diligent::IDeviceContext& context = impl_->frame.immediateContext();
        auto& target = impl_->frame.backBufferRenderTarget();
        context.ClearRenderTarget(&target, clearColor.data(),
                                  Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        impl_->gui.render(context, target);
        impl_->frame.present();
    } catch (...) {
        cancelUiFrame();
        throw;
    }
    impl_->uiActive = false;
}

void DiligentFrameRenderer::cancelUiFrame() noexcept {
    if (impl_ && impl_->uiActive) {
        impl_->gui.finishFrameWithoutRendering();
        impl_->uiActive = false;
    }
}

void DiligentFrameRenderer::captureNextFrame(const std::filesystem::path& path) {
    if (path.empty()) {
        throw std::invalid_argument("Diligent screenshot path must not be empty");
    }
    if (impl_->sceneActive || impl_->reflectionPassActive) {
        throw std::logic_error("Diligent screenshots must be requested before scene submission");
    }
    if (impl_->capturePath.has_value()) {
        throw std::logic_error("A Diligent screenshot is already pending");
    }
    impl_->capturePath = path;
}

bool DiligentFrameRenderer::hasPendingCapture() const noexcept {
    return impl_ != nullptr && impl_->capturePath.has_value();
}

void DiligentFrameRenderer::cancelPendingCapture() noexcept {
    if (impl_) {
        impl_->capturePath.reset();
    }
}

void DiligentFrameRenderer::present() {
    endFrame();
}

void DiligentFrameRenderer::abortFrame() noexcept {
    if (!impl_) {
        return;
    }
    cancelAsyncGpuFrameTiming();
    if (!impl_->sceneActive) {
        cancelUiFrame();
        return;
    }
    if (impl_->uiActive) {
        impl_->gui.finishFrameWithoutRendering();
    }
    impl_->scene.abortFrame();
    impl_->sceneActive = false;
    impl_->reflectionPassActive = false;
    impl_->uiActive = false;
    impl_->activeEnvironment.reset();
    impl_->capturePath.reset();
    impl_->humanPoseHistory.invalidate();
    if (impl_->activeMotionHistory != nullptr) {
        impl_->activeMotionHistory->invalidate();
        impl_->activeMotionHistory = nullptr;
    }
    impl_->invalidateMotionHistoryOnNextFrame = true;
}

void DiligentFrameRenderer::endFrame() {
    endFrame(impl_->defaultColorFilter);
}

void DiligentFrameRenderer::endFrame(DiligentColorFilter filter) {
    endFrame(filter, DiligentDebugView::None);
}

void DiligentFrameRenderer::endFrame(DiligentColorFilter filter, DiligentDebugView debugView,
                                     std::optional<openbus::rendering::PaniniProjection> panini) {
    openbus::rendering::TraceScope frameTrace("render", "DiligentFrameRenderer::endFrame");
    impl_->requireActiveScene("Frame completion");
    std::optional<std::size_t> completedAsyncSlot;
    try {
        Diligent::IDeviceContext& context = impl_->frame.immediateContext();
        const bool compositionGpuTiming = tryBeginAsyncGpuPassTiming(
            static_cast<std::size_t>(openbus::app::BenchmarkGpuPass::Composition));
        openbus::rendering::TraceScope composeTrace("render",
                                                    "DiligentFrameRenderer::endFrame.composeScene");
        DiligentSceneColorUpscale upscale;
        if (impl_->temporalUpscalerActive()) {
            upscale = [this](Diligent::IDeviceContext& upscaleContext,
                             DiligentMotionRenderTargets& targets, const MotionDataFrame& data) {
                openbus::rendering::TraceScope upscaleTrace(
                    "render", "DiligentFrameRenderer::endFrame.temporalUpscale");
                return impl_->runTemporalUpscaler(upscaleContext, targets, data);
            };
        }
        impl_->scene.finishScene(context, impl_->frame.backBufferRenderTarget(), filter, debugView,
                                 panini.has_value() ? &*panini : nullptr,
                                 upscale ? &upscale : nullptr);
        composeTrace.finish();
        if (impl_->uiActive) {
            openbus::rendering::TraceScope uiTrace("render",
                                                   "DiligentFrameRenderer::endFrame.renderUi");
            impl_->gui.render(context, impl_->frame.backBufferRenderTarget());
            uiTrace.finish();
        }
        if (compositionGpuTiming) {
            endAsyncGpuPassTiming();
        }
        if (impl_->capturePath.has_value()) {
            openbus::rendering::TraceScope captureTrace(
                "capture", "DiligentFrameRenderer::endFrame.captureBackBuffer");
            const std::filesystem::path path = std::move(*impl_->capturePath);
            impl_->capturePath.reset();
            impl_->captureBackBuffer(path);
            captureTrace.finish();
        }
        impl_->scene.completeFrame();
        if (impl_->activeAsyncDurationSlot && impl_->endAsyncDurationBeforePresent) {
            completedAsyncSlot = impl_->activeAsyncDurationSlot;
            endAsyncGpuFrameTiming();
        }
        openbus::rendering::TraceScope presentTrace("render",
                                                    "DiligentFrameRenderer::endFrame.present");
        impl_->frame.present();
        impl_->humanPoseHistory.completeFrame();
        if (impl_->activeMotionHistory != nullptr) {
            impl_->activeMotionHistory->completeFrame();
            impl_->activeMotionHistory = nullptr;
        }
        presentTrace.finish();
    } catch (...) {
        if (completedAsyncSlot) {
            impl_->asyncDurationSlots[*completedAsyncSlot].discard = true;
            impl_->lastAsyncDurationCancelled = true;
        }
        abortFrame();
        throw;
    }
    impl_->uiActive = false;
    impl_->sceneActive = false;
    impl_->activeEnvironment.reset();
}

} // namespace openbus::rendering
