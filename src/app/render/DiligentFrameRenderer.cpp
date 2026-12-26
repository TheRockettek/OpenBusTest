#include "app/render/detail/DiligentFrameRendererImpl.h"

namespace openbus::rendering {

DiligentFrameRenderer::DiligentFrameRenderer(GLFWwindow& window,
                                             const Diligent::NativeWindow& nativeWindow,
                                             const Diligent::SwapChainDesc& swapChainDesc,
                                             bool includeLinearDepth,
                                             DiligentMultisampling multisampling,
                                             bool generateTextureMipmaps)
    : impl_(std::make_unique<Impl>(window, nativeWindow, swapChainDesc, includeLinearDepth,
                                   multisampling, generateTextureMipmaps)) {}

DiligentFrameRenderer::DiligentFrameRenderer(
    GLFWwindow& window, const Diligent::NativeWindow& nativeWindow,
    const Diligent::SwapChainDesc& swapChainDesc,
    const openbus::app::DiligentGraphicsOptions& graphicsOptions, bool includeLinearDepth)
    : DiligentFrameRenderer(window, nativeWindow, swapChainDesc, includeLinearDepth,
                            graphicsOptions.multisampling, graphicsOptions.generateTextureMipmaps) {
    applyGraphicsOptions(graphicsOptions);
}

DiligentFrameRenderer::~DiligentFrameRenderer() {
    if (impl_ && impl_->activeMotionHistory != nullptr) {
        impl_->activeMotionHistory->invalidate();
    }
}

Diligent::IRenderDevice& DiligentFrameRenderer::device() const noexcept {
    return impl_->frame.device();
}

Diligent::IDeviceContext& DiligentFrameRenderer::immediateContext() const noexcept {
    return impl_->frame.immediateContext();
}

bool DiligentFrameRenderer::supportsGpuFrameTiming() const noexcept {
    return device().GetDeviceInfo().Features.DurationQueries ==
           Diligent::DEVICE_FEATURE_STATE_ENABLED;
}

void DiligentFrameRenderer::setAsyncGpuPassTimingEnabled(bool enabled) {
    if (impl_->activeAsyncDurationSlot) {
        throw std::logic_error("Cannot change GPU pass timing while a query is active");
    }
    impl_->asyncGpuPassTimingEnabled = enabled;
    if (enabled) {
        impl_->asyncGpuPassAttempts.fill(0);
        impl_->asyncGpuPassDropped.fill(0);
    }
}

bool DiligentFrameRenderer::tryBeginAsyncGpuPassTiming(std::size_t tag) {
    if (tag >= openbus::app::benchmarkGpuPassCount) {
        throw std::out_of_range("Diligent GPU pass timing tag is invalid");
    }
    if (!impl_->asyncGpuPassTimingEnabled || !supportsGpuFrameTiming()) {
        return false;
    }
    ++impl_->asyncGpuPassAttempts[tag];
    const bool started = tryBeginAsyncGpuFrameTiming(tag, false);
    impl_->asyncGpuPassDropped[tag] += started ? 0 : 1;
    return started;
}

void DiligentFrameRenderer::endAsyncGpuPassTiming() {
    endAsyncGpuFrameTiming();
}

bool DiligentFrameRenderer::cancelAsyncGpuPassTiming() noexcept {
    return cancelAsyncGpuFrameTiming();
}

openbus::app::BenchmarkGpuPassTimingCounts
DiligentFrameRenderer::asyncGpuPassTimingCounts(openbus::app::BenchmarkGpuPass pass) const {
    const std::size_t tag = static_cast<std::size_t>(pass);
    if (tag >= openbus::app::benchmarkGpuPassCount) {
        throw std::out_of_range("Diligent GPU pass timing tag is invalid");
    }
    const std::size_t pending = static_cast<std::size_t>(
        std::count_if(impl_->asyncDurationSlots.begin(), impl_->asyncDurationSlots.end(),
                      [tag](const auto& slot) { return slot.pending && slot.tag == tag; }));
    return {impl_->asyncGpuPassAttempts[tag], impl_->asyncGpuPassDropped[tag], pending};
}

void DiligentFrameRenderer::beginGpuFrameTiming() {
    if (!supportsGpuFrameTiming()) {
        throw std::runtime_error("Diligent duration queries are unavailable on this device");
    }
    if (impl_->benchmarkDurationQueryActive || impl_->benchmarkDurationQueryPending ||
        impl_->activeAsyncDurationSlot || pendingAsyncGpuFrameTimings() != 0) {
        throw std::logic_error("A Diligent GPU frame-timing query is already active or pending");
    }
    if (!impl_->benchmarkDurationQuery) {
        const Diligent::QueryDesc description{Diligent::QUERY_TYPE_DURATION};
        device().CreateQuery(description, &impl_->benchmarkDurationQuery);
        if (!impl_->benchmarkDurationQuery) {
            throw std::runtime_error("Could not create a Diligent GPU duration query");
        }
    }
    immediateContext().BeginQuery(impl_->benchmarkDurationQuery);
    impl_->benchmarkDurationQueryActive = true;
}

void DiligentFrameRenderer::endGpuFrameTiming() {
    if (!impl_->benchmarkDurationQueryActive) {
        throw std::logic_error("No Diligent GPU frame-timing query is active");
    }
    immediateContext().EndQuery(impl_->benchmarkDurationQuery);
    impl_->benchmarkDurationQueryActive = false;
    impl_->benchmarkDurationQueryPending = true;
}

double DiligentFrameRenderer::consumeGpuFrameTimeMilliseconds() {
    if (!impl_->benchmarkDurationQueryPending) {
        throw std::logic_error("No Diligent GPU frame-timing result is pending");
    }
    immediateContext().WaitForIdle();
    Diligent::QueryDataDuration result{};
    if (!impl_->benchmarkDurationQuery->GetData(&result, sizeof(result), true)) {
        throw std::runtime_error("Diligent GPU duration query did not produce a result");
    }
    if (result.Frequency == 0) {
        throw std::runtime_error("Diligent GPU duration query returned a zero frequency");
    }
    impl_->benchmarkDurationQueryPending = false;
    return static_cast<double>(result.Duration) * 1000.0 / static_cast<double>(result.Frequency);
}

bool DiligentFrameRenderer::tryBeginAsyncGpuFrameTiming(std::size_t tag, bool endBeforePresent) {
    if (!supportsGpuFrameTiming()) {
        throw std::runtime_error("Diligent duration queries are unavailable on this device");
    }
    if (impl_->benchmarkDurationQueryActive || impl_->benchmarkDurationQueryPending ||
        impl_->activeAsyncDurationSlot) {
        throw std::logic_error("A Diligent GPU frame-timing query is already active or pending");
    }
    auto& slots = impl_->asyncDurationSlots;
    for (std::size_t offset = 0; offset < slots.size(); ++offset) {
        const std::size_t index = (impl_->nextAsyncDurationSlot + offset) % slots.size();
        auto& slot = slots[index];
        if (slot.pending) {
            continue;
        }
        if (!slot.query) {
            const Diligent::QueryDesc description{Diligent::QUERY_TYPE_DURATION};
            device().CreateQuery(description, &slot.query);
            if (!slot.query) {
                throw std::runtime_error("Could not create a Diligent GPU duration query");
            }
        }
        slot.tag = tag;
        slot.discard = false;
        impl_->lastAsyncDurationCancelled = false;
        immediateContext().BeginQuery(slot.query);
        impl_->activeAsyncDurationSlot = index;
        impl_->endAsyncDurationBeforePresent = endBeforePresent;
        impl_->nextAsyncDurationSlot = (index + 1) % slots.size();
        return true;
    }
    return false;
}

void DiligentFrameRenderer::endAsyncGpuFrameTiming() {
    if (!impl_->activeAsyncDurationSlot) {
        throw std::logic_error("No asynchronous Diligent GPU frame-timing query is active");
    }
    auto& slot = impl_->asyncDurationSlots[*impl_->activeAsyncDurationSlot];
    immediateContext().EndQuery(slot.query);
    slot.pending = true;
    impl_->activeAsyncDurationSlot.reset();
    impl_->endAsyncDurationBeforePresent = false;
}

bool DiligentFrameRenderer::cancelAsyncGpuFrameTiming() noexcept {
    if (!impl_ || !impl_->activeAsyncDurationSlot) {
        return false;
    }
    auto& slot = impl_->asyncDurationSlots[*impl_->activeAsyncDurationSlot];
    immediateContext().EndQuery(slot.query);
    slot.pending = true;
    slot.discard = true;
    impl_->lastAsyncDurationCancelled = true;
    impl_->activeAsyncDurationSlot.reset();
    impl_->endAsyncDurationBeforePresent = false;
    immediateContext().Flush();
    return true;
}

bool DiligentFrameRenderer::finishAsyncGpuFrameTiming() noexcept {
    cancelAsyncGpuFrameTiming();
    return !impl_->lastAsyncDurationCancelled;
}

std::vector<std::pair<std::size_t, double>> DiligentFrameRenderer::collectAsyncGpuFrameTimings() {
    std::vector<std::pair<std::size_t, double>> samples;
    for (auto& slot : impl_->asyncDurationSlots) {
        if (!slot.pending) {
            continue;
        }
        Diligent::QueryDataDuration result{};
        if (!slot.query->GetData(&result, sizeof(result), true)) {
            continue;
        }
        slot.pending = false;
        if (slot.discard) {
            slot.discard = false;
            continue;
        }
        if (result.Frequency == 0) {
            throw std::runtime_error("Diligent GPU duration query returned a zero frequency");
        }
        samples.emplace_back(slot.tag, static_cast<double>(result.Duration) * 1000.0 /
                                           static_cast<double>(result.Frequency));
    }
    return samples;
}

std::size_t DiligentFrameRenderer::pendingAsyncGpuFrameTimings() const noexcept {
    return static_cast<std::size_t>(std::count_if(impl_->asyncDurationSlots.begin(),
                                                  impl_->asyncDurationSlots.end(),
                                                  [](const auto& slot) { return slot.pending; }));
}

Diligent::Uint32 DiligentFrameRenderer::maximumAnisotropy() const noexcept {
    return impl_->scene.maximumAnisotropy();
}

Diligent::ITextureView& DiligentFrameRenderer::fallbackTexture() const {
    return impl_->fallbackTexture->shaderResourceView();
}

DiligentShadowMapArray&
DiligentFrameRenderer::configureSpotlightShadowMaps(Diligent::Uint32 resolution,
                                                    Diligent::Uint32 capacity) {
    if (impl_->sceneActive) {
        throw std::logic_error(
            "Cannot configure Diligent spotlight shadow maps during scene drawing");
    }
    if (impl_->spotlightShadowMaps && impl_->spotlightShadowMaps->resolution() == resolution &&
        impl_->spotlightShadowMaps->capacity() == capacity) {
        return *impl_->spotlightShadowMaps;
    }
    auto shadowMaps =
        std::make_unique<DiligentShadowMapArray>(impl_->frame.device(), resolution, capacity);
    impl_->spotlightShadowMaps = std::move(shadowMaps);
    return *impl_->spotlightShadowMaps;
}

DiligentShadowMapArray&
DiligentFrameRenderer::configureDirectionalShadowMaps(Diligent::Uint32 resolution) {
    if (impl_->sceneActive) {
        throw std::logic_error(
            "Cannot configure Diligent directional shadow maps during scene drawing");
    }
    if (impl_->directionalShadowMaps && impl_->directionalShadowBuildMaps &&
        impl_->directionalShadowMaps->resolution() == resolution &&
        impl_->directionalShadowBuildMaps->resolution() == resolution &&
        impl_->directionalShadowMaps->capacity() == DIRECTIONAL_SHADOW_CASCADE_COUNT &&
        impl_->directionalShadowBuildMaps->capacity() == DIRECTIONAL_SHADOW_CASCADE_COUNT) {
        return *impl_->directionalShadowMaps;
    }
    auto activeShadowMaps = std::make_unique<DiligentShadowMapArray>(
        impl_->frame.device(), resolution,
        static_cast<Diligent::Uint32>(DIRECTIONAL_SHADOW_CASCADE_COUNT));
    auto buildShadowMaps = std::make_unique<DiligentShadowMapArray>(
        impl_->frame.device(), resolution,
        static_cast<Diligent::Uint32>(DIRECTIONAL_SHADOW_CASCADE_COUNT));
    impl_->directionalShadowMaps = std::move(activeShadowMaps);
    impl_->directionalShadowBuildMaps = std::move(buildShadowMaps);
    return *impl_->directionalShadowMaps;
}

void DiligentFrameRenderer::publishDirectionalShadowMaps() {
    if (impl_->sceneActive) {
        throw std::logic_error(
            "Cannot publish Diligent directional shadow maps during scene drawing");
    }
    if (!impl_->directionalShadowMaps || !impl_->directionalShadowBuildMaps) {
        throw std::logic_error("Diligent directional shadow maps are not configured");
    }
    std::swap(impl_->directionalShadowMaps, impl_->directionalShadowBuildMaps);
}

bool DiligentFrameRenderer::directionalShadowsEnabled() const noexcept {
    return impl_->directionalShadowsEnabled;
}

DiligentShadowMapArray* DiligentFrameRenderer::spotlightShadowMaps() noexcept {
    return impl_->spotlightShadowMaps.get();
}

const DiligentShadowMapArray* DiligentFrameRenderer::spotlightShadowMaps() const noexcept {
    return impl_->spotlightShadowMaps.get();
}

DiligentShadowMapArray* DiligentFrameRenderer::directionalShadowMaps() noexcept {
    return impl_->directionalShadowMaps.get();
}

const DiligentShadowMapArray* DiligentFrameRenderer::directionalShadowMaps() const noexcept {
    return impl_->directionalShadowMaps.get();
}

void DiligentFrameRenderer::configureReflectionTargets(std::span<const Diligent::Uint32> sizes,
                                                       std::uint64_t frameInterval,
                                                       double maximumFrameRate, bool stagger) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot configure Diligent reflection targets during scene drawing");
    }
    if (frameInterval == 0 || (stagger && frameInterval != 2) || !std::isfinite(maximumFrameRate) ||
        maximumFrameRate < 0.0 || maximumFrameRate > 1000.0) {
        throw std::invalid_argument("Diligent reflection scheduling options are invalid");
    }
    impl_->reflectionFrameInterval = frameInterval;
    impl_->reflectionMaximumFrameRate = maximumFrameRate;
    impl_->staggerReflectionUpdates = stagger;
    openbus::rendering::TraceScope comparisonTrace(
        "render", "DiligentFrameRenderer.configureReflectionTargets.compareSizes");
    const bool sizesUnchanged =
        sizes.size() == impl_->reflectionPasses.size() &&
        std::equal(sizes.begin(), sizes.end(), impl_->reflectionPasses.begin(),
                   [](Diligent::Uint32 size, const Impl::ReflectionPassResources& resources) {
                       return size == resources.target->size();
                   });
    comparisonTrace.finish();
    const bool hasRetiredTargets =
        std::any_of(impl_->reflectionPasses.begin(), impl_->reflectionPasses.end(),
                    [](const Impl::ReflectionPassResources& resources) {
                        return resources.targetHasRendered && resources.previousTarget != nullptr;
                    });
    if (sizesUnchanged && !hasRetiredTargets) {
        return;
    }
    if (sizesUnchanged) {
        impl_->frame.immediateContext().WaitForIdle();
        for (auto& resources : impl_->reflectionPasses) {
            if (resources.targetHasRendered) {
                resources.previousTarget.reset();
            }
        }
        return;
    }

    openbus::rendering::TraceScope preparationTrace(
        "render", "DiligentFrameRenderer.configureReflectionTargets.prepareReplacements");
    std::vector<bool> unchanged(sizes.size(), false);
    for (std::size_t index = 0; index < std::min(sizes.size(), impl_->reflectionPasses.size());
         ++index) {
        unchanged[index] = sizes[index] == impl_->reflectionPasses[index].target->size();
    }

    std::vector<Impl::ReflectionPassResources> replacement(sizes.size());
    openbus::rendering::TraceScope allocationTrace(
        "render", "DiligentFrameRenderer.configureReflectionTargets.allocateChangedTargets");
    for (std::size_t index = 0; index < sizes.size(); ++index) {
        if (unchanged[index]) {
            continue;
        }
        openbus::rendering::TraceScope targetAllocationTrace(
            "render", "DiligentFrameRenderer.configureReflectionTargets.allocateChangedTarget");
        Impl::ReflectionPassResources& resources = replacement[index];
        resources.target = std::make_unique<DiligentReflectionTarget>(
            impl_->frame.device(), sizes[index], Diligent::TEX_FORMAT_RGBA8_UNORM,
            Diligent::TEX_FORMAT_D32_FLOAT);
        resources.meshes = std::make_unique<DiligentTexturedMeshRenderer>(
            impl_->frame.device(), Diligent::TEX_FORMAT_RGBA8_UNORM,
            Diligent::TEX_FORMAT_D32_FLOAT);
    }
    allocationTrace.finish();
    preparationTrace.finish();

    bool releasesExistingResources = false;
    for (std::size_t index = 0; index < impl_->reflectionPasses.size(); ++index) {
        if (index >= unchanged.size() || !unchanged[index]) {
            releasesExistingResources = true;
            break;
        }
    }
    if (releasesExistingResources || hasRetiredTargets) {
        openbus::rendering::TraceScope waitTrace(
            "render", "DiligentFrameRenderer.configureReflectionTargets.waitForIdle");
        impl_->frame.immediateContext().WaitForIdle();
        waitTrace.finish();
    }
    for (std::size_t index = 0; index < impl_->reflectionPasses.size(); ++index) {
        if (index >= unchanged.size() || !unchanged[index]) {
            const Impl::ReflectionPassResources& resources = impl_->reflectionPasses[index];
            if (resources.debugTextureId.has_value()) {
                impl_->gui.unregisterTexture(*resources.debugTextureId);
            }
        }
    }
    for (std::size_t index = 0; index < unchanged.size(); ++index) {
        if (index < impl_->reflectionPasses.size() &&
            impl_->reflectionPasses[index].targetHasRendered) {
            impl_->reflectionPasses[index].previousTarget.reset();
        }
        if (unchanged[index]) {
            replacement[index] = std::move(impl_->reflectionPasses[index]);
        } else if (index < impl_->reflectionPasses.size()) {
            auto& previous = impl_->reflectionPasses[index];
            auto& next = replacement[index];
            next.lastRenderedFrame = previous.lastRenderedFrame;
            next.lastRenderedTime = previous.lastRenderedTime;
            next.hasRendered = previous.hasRendered;
            next.previousTarget = previous.targetHasRendered ? std::move(previous.target)
                                                             : std::move(previous.previousTarget);
        }
    }
    impl_->reflectionPasses = std::move(replacement);
}

const DiligentReflectionTarget& DiligentFrameRenderer::reflectionTarget(std::size_t index) const {
    if (index >= impl_->reflectionPasses.size()) {
        throw std::out_of_range("Diligent reflection target index is not configured");
    }
    const auto& resources = impl_->reflectionPasses[index];
    return !resources.targetHasRendered && resources.previousTarget ? *resources.previousTarget
                                                                    : *resources.target;
}

std::size_t DiligentFrameRenderer::reflectionTargetCount() const noexcept {
    return impl_->reflectionPasses.size();
}

ImTextureID DiligentFrameRenderer::reflectionDebugTextureId(std::size_t index) {
    if (index >= impl_->reflectionPasses.size()) {
        throw std::out_of_range("Diligent reflection target index is not configured");
    }
    Impl::ReflectionPassResources& resources = impl_->reflectionPasses[index];
    if (!resources.debugTextureId.has_value()) {
        resources.debugTextureId =
            impl_->gui.registerTexture(reflectionTarget(index).colorTexture());
    }
    return *resources.debugTextureId;
}

bool DiligentFrameRenderer::renderReflectionTarget(std::size_t index, std::uint64_t frameId,
                                                   bool needed, const ReflectionDrawCallback& draw,
                                                   const std::array<float, 4>& clearColor,
                                                   bool forceRefresh, bool prioritizeRefresh) {
    impl_->requireActiveScene("Reflection pass");
    if (impl_->reflectionPassActive) {
        throw std::logic_error("Diligent reflection passes cannot be nested");
    }
    if (index >= impl_->reflectionPasses.size()) {
        throw std::out_of_range("Diligent reflection target index is not configured");
    }
    if (!draw) {
        throw std::invalid_argument("Diligent reflection pass requires a draw callback");
    }
    if (frameId != impl_->scene.frameData().frameId ||
        !std::all_of(clearColor.begin(), clearColor.end(),
                     [](float value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent reflection frame or clear color is invalid");
    }

    auto& resources = impl_->reflectionPasses[index];
    if (resources.hasRendered && frameId < resources.lastRenderedFrame) {
        throw std::invalid_argument("Diligent reflection frame identifier moved backwards");
    }
    if (!needed) {
        return false;
    }
    const auto renderStart = std::chrono::steady_clock::now();
    if (resources.hasRendered && !forceRefresh) {
        if (impl_->staggerReflectionUpdates && !prioritizeRefresh && frameId % 2 != index % 2) {
            return false;
        }
        if (frameId - resources.lastRenderedFrame < impl_->reflectionFrameInterval) {
            return false;
        }
        if (impl_->reflectionMaximumFrameRate > 0.0 &&
            std::chrono::duration<double>(renderStart - resources.lastRenderedTime).count() <
                1.0 / impl_->reflectionMaximumFrameRate) {
            return false;
        }
    }

    Diligent::IDeviceContext& context = impl_->frame.immediateContext();
    DiligentTexturedMeshRenderer& meshes = *resources.meshes;
    meshes.setPointLights(context, {});
    meshes.setSpotLights(context, {});
    meshes.setSpotlightShadowMapView(nullptr);
    if (impl_->defaultAnisotropy != 0) {
        meshes.setDefaultAnisotropy(impl_->defaultAnisotropy);
    }

    resources.target->clear(context, clearColor);
    impl_->reflectionPassActive = true;
    const auto restoreSceneTarget = [&] {
        try {
            impl_->scene.targets().bind(context);
            const auto width = impl_->scene.targets().width();
            const auto height = impl_->scene.targets().height();
            const Diligent::Viewport viewport{
                0.0F, 0.0F, static_cast<float>(width), static_cast<float>(height), 0.0F, 1.0F};
            context.SetViewports(1, &viewport, width, height);
        } catch (...) {
            impl_->reflectionPassActive = false;
            throw;
        }
        impl_->reflectionPassActive = false;
    };
    try {
        draw(*resources.target, meshes);
    } catch (...) {
        const std::exception_ptr drawError = std::current_exception();
        restoreSceneTarget();
        std::rethrow_exception(drawError);
    }
    restoreSceneTarget();
    if (!resources.targetHasRendered) {
        if (resources.debugTextureId.has_value()) {
            impl_->gui.unregisterTexture(*resources.debugTextureId);
            resources.debugTextureId.reset();
        }
        static const bool benchmark =
            parseEnabledFlag(openbus::getEnvironment("OPENBUS_BENCHMARK"));
        if (benchmark) {
            Logger::Marker("BENCHMARK_REFLECTION_PUBLISHED frame=" + std::to_string(frameId) +
                           " index=" + std::to_string(index) +
                           " size=" + std::to_string(resources.target->size()));
        }
    }
    resources.lastRenderedFrame = frameId;
    resources.lastRenderedTime = renderStart;
    resources.hasRendered = true;
    resources.targetHasRendered = true;
    return true;
}

DiligentTexturedMeshRenderer& DiligentFrameRenderer::meshes() {
    impl_->requireActiveScene("Mesh access");
    return impl_->scene.meshes();
}

void DiligentFrameRenderer::drawPrimitives(std::span<const PrimitiveVertex> vertices,
                                           const Matrix4& modelViewProjection,
                                           const Matrix4& modelView) {
    impl_->requireActiveScene("Primitive draw");
    impl_->primitives->draw(impl_->frame.immediateContext(), vertices, modelViewProjection,
                            modelView);
}

std::size_t DiligentFrameRenderer::drawOpaqueSpotlightShadowLayer(
    Diligent::Uint32 lightIndex, std::span<const DiligentShadowCaster> casters) {
    impl_->requireActiveScene("Spotlight shadow pass");
    if (!impl_->spotlightShadowMaps) {
        throw std::logic_error("Diligent spotlight shadow maps are not configured");
    }
    return impl_->scene.meshes().drawOpaqueShadowLayer(
        impl_->frame.immediateContext(), impl_->scene.targets(), *impl_->spotlightShadowMaps,
        lightIndex, casters);
}

std::size_t DiligentFrameRenderer::drawOpaqueDirectionalShadowLayer(
    Diligent::Uint32 cascadeIndex, std::span<const DiligentShadowCaster> casters, bool clearLayer) {
    impl_->requireActiveScene("Directional shadow pass");
    if (!impl_->directionalShadowBuildMaps) {
        throw std::logic_error("Diligent directional shadow maps are not configured");
    }
    return impl_->scene.meshes().drawOpaqueShadowLayer(
        impl_->frame.immediateContext(), impl_->scene.targets(), *impl_->directionalShadowBuildMaps,
        cascadeIndex, casters, true, clearLayer);
}

} // namespace openbus::rendering
