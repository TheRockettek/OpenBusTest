#include "app/runtime/RenderLoopInternal.h"
#include "app/traffic/MapTrafficWorker.h"
#include "app/traffic/PassengerCoinGeometry.h"
#include "app/vehicle/VehicleSpotlight.h"
#include "app/vehicle/VehicleDefinition.h"
#include "app/vehicle/SpotlightShadowScheduling.h"
#include "app/traffic/PassengerMotionKeys.h"
#include "config/HumanConfigLoader.h"
#include "core/AssetPath.h"
#include "core/PerfTrace.h"
#include "render/LightSelectionSettings.h"
#include "render/ReflectionSettings.h"
#include "render/map/MapRenderer.h"
#include "map/geometry/MapSplineProfile.h"
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/camera/DiligentCameraBridge.h"
#include "app/render/DiligentFrameRenderer.h"
#include "app/human/DiligentHumanBridge.h"
#include "app/map/DiligentMapBridge.h"
#include "app/window/DiligentWindowBridge.h"
#include "app/vehicle/DiligentVehicleBridge.h"
#include "app/vehicle/DiligentVehicleSceneBridge.h"
#include "render/diligent/DiligentMapTileAsset.h"
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <algorithm>
#include <cmath>
#include <iterator>
RenderBenchmarkInput RenderLoop::setBenchmarkFrame(RenderBenchmarkPhase phase, int frameInPhase,
                                                   int phaseFrameCount) {
    setFreeCameraEnabled(false);
    const int frameCount = std::max(phaseFrameCount, 1);
    const int frame = std::clamp(frameInPhase, 0, frameCount - 1);
    const double progress = frameCount <= 1 ? 0.0 : static_cast<double>(frame) / (frameCount - 1);
    benchmarkClickDiscoveryPending_ = false;
    benchmarkClickQueued_ = false;

    RenderBenchmarkInput input;
    switch (phase) {
    case RenderBenchmarkPhase::Baseline:
        cameraView_ = 0;
        cameraYaw_ = -2.3;
        cameraPitch_ = 0.45;
        cameraDistance_ = 24.0;
        viewLookYaw_ = 0.0;
        viewLookPitch_ = 0.0;
        fieldOfViewOffset_ = 0.0;
        break;
    case RenderBenchmarkPhase::CameraCycle: {
        const auto isUserCamera = [](const VehicleCamera& camera) {
            return camera.kind == VehicleCameraKind::Driver ||
                   camera.kind == VehicleCameraKind::Passenger;
        };
        const std::size_t cameraCount = static_cast<std::size_t>(
            std::count_if(vehicleCameras_.begin(), vehicleCameras_.end(), isUserCamera));
        if (cameraCount == 0) {
            cameraView_ = 0;
            break;
        }
        const std::size_t selectedCamera =
            std::min(cameraCount - 1, static_cast<std::size_t>(frame) * cameraCount /
                                          static_cast<std::size_t>(frameCount));
        std::size_t userCameraIndex = 0;
        for (std::size_t index = 0; index < vehicleCameras_.size(); ++index) {
            if (!isUserCamera(vehicleCameras_[index])) {
                continue;
            }
            if (userCameraIndex == selectedCamera) {
                cameraView_ = static_cast<int>(index + 1);
                break;
            }
            ++userCameraIndex;
        }
        break;
    }
    case RenderBenchmarkPhase::ThirdPersonZoom: {
        cameraView_ = 0;
        const double zoomCycle = 0.5 - 0.5 * std::cos(progress * 2.0 * 3.141592653589793);
        cameraDistance_ = 7.0 + 60.0 * zoomCycle;
        cameraYaw_ = -2.3 + 0.25 * std::sin(progress * 2.0 * 3.141592653589793);
        cameraPitch_ = 0.40 + 0.10 * std::sin(progress * 4.0 * 3.141592653589793);
        break;
    }
    case RenderBenchmarkPhase::DrivingControls:
        cameraView_ = 0;
        cameraDistance_ = 24.0;
        input.throttle = 0.15;
        input.steering = std::sin(progress * 4.0 * 3.141592653589793);
        input.brake = progress >= 0.75 ? 0.25 : 0.0;
        break;
    case RenderBenchmarkPhase::DashboardInteraction: {
        const auto driverCamera = std::find_if(
            vehicleCameras_.begin(), vehicleCameras_.end(),
            [](const VehicleCamera& camera) { return camera.kind == VehicleCameraKind::Driver; });
        cameraView_ =
            driverCamera == vehicleCameras_.end()
                ? 0
                : static_cast<int>(std::distance(vehicleCameras_.begin(), driverCamera)) + 1;
        viewLookYaw_ = 0.35 * std::sin(progress * 2.0 * 3.141592653589793);
        viewLookPitch_ = 0.12 * std::sin(progress * 4.0 * 3.141592653589793);
        fieldOfViewOffset_ = 8.0 * std::sin(progress * 2.0 * 3.141592653589793);
        benchmarkClickDiscoveryPending_ = !benchmarkClickDiscoveryComplete_;
        const int clickInterval = std::max(frameCount / 5, 1);
        benchmarkClickQueued_ = benchmarkClickTargetFound_ && frame % clickInterval == 0;
        break;
    }
    }
    return input;
}

bool RenderLoop::benchmarkGpuTimingSupported() const noexcept {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    const auto* diligentRenderer =
        dynamic_cast<const openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    return diligentRenderer != nullptr && diligentRenderer->supportsGpuFrameTiming();
#else
    return false;
#endif
}

void RenderLoop::beginBenchmarkGpuFrameTiming() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU benchmark timing requires the Diligent frame renderer");
    }
    diligentRenderer->beginGpuFrameTiming();
#else
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

void RenderLoop::endBenchmarkGpuFrameTiming() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU benchmark timing requires the Diligent frame renderer");
    }
    diligentRenderer->endGpuFrameTiming();
#else
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

double RenderLoop::consumeBenchmarkGpuFrameTimeMilliseconds() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU benchmark timing requires the Diligent frame renderer");
    }
    return diligentRenderer->consumeGpuFrameTimeMilliseconds();
#else
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

void RenderLoop::setBenchmarkGpuPassTimingEnabled(bool enabled) {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU pass benchmark timing requires the Diligent frame renderer");
    }
    diligentRenderer->setAsyncGpuPassTimingEnabled(enabled);
    benchmarkGpuPassTimingEnabled_ = enabled;
#else
    (void)enabled;
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

bool RenderLoop::tryBeginBenchmarkGpuPassTiming(std::size_t tag) {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    if (!benchmarkGpuPassTimingEnabled_) {
        return false;
    }
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU pass benchmark timing requires the Diligent frame renderer");
    }
    if (diligentRenderer->isSuspended()) {
        return false;
    }
    return diligentRenderer->tryBeginAsyncGpuPassTiming(tag);
#else
    (void)tag;
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

void RenderLoop::endBenchmarkGpuPassTiming() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU pass benchmark timing requires the Diligent frame renderer");
    }
    diligentRenderer->endAsyncGpuPassTiming();
#else
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

bool RenderLoop::cancelBenchmarkGpuPassTiming() noexcept {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    return diligentRenderer != nullptr && diligentRenderer->cancelAsyncGpuPassTiming();
#else
    return false;
#endif
}

openbus::app::BenchmarkGpuPassTimingCounts
RenderLoop::benchmarkGpuPassTimingCounts(openbus::app::BenchmarkGpuPass pass) const {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    const auto* diligentRenderer =
        dynamic_cast<const openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU pass benchmark timing requires the Diligent frame renderer");
    }
    return diligentRenderer->asyncGpuPassTimingCounts(pass);
#else
    (void)pass;
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

bool RenderLoop::tryBeginAsyncBenchmarkGpuFrameTiming(std::size_t tag) {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU benchmark timing requires the Diligent frame renderer");
    }
    if (diligentRenderer->isSuspended()) {
        return false;
    }
    return diligentRenderer->tryBeginAsyncGpuFrameTiming(tag, true);
#else
    (void)tag;
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

bool RenderLoop::finishAsyncBenchmarkGpuFrameTiming() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU benchmark timing requires the Diligent frame renderer");
    }
    return diligentRenderer->finishAsyncGpuFrameTiming();
#else
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

std::vector<std::pair<std::size_t, double>> RenderLoop::collectAsyncBenchmarkGpuFrameTimings() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU benchmark timing requires the Diligent frame renderer");
    }
    return diligentRenderer->collectAsyncGpuFrameTimings();
#else
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

std::size_t RenderLoop::pendingAsyncBenchmarkGpuFrameTimings() const {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    const auto* diligentRenderer =
        dynamic_cast<const openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU benchmark timing requires the Diligent frame renderer");
    }
    return diligentRenderer->pendingAsyncGpuFrameTimings();
#else
    throw std::logic_error("Diligent GPU benchmark timing is not available in this build");
#endif
}

RenderBenchmarkCommandCounts RenderLoop::benchmarkCommandCounts() const {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    const auto* diligentRenderer =
        dynamic_cast<const openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("GPU benchmark counters require the Diligent frame renderer");
    }
    const auto& counts = diligentRenderer->immediateContext().GetStats().CommandCounters;
    return {{counts.Draw, counts.DrawIndexed, counts.DrawIndirect, counts.DrawIndexedIndirect,
             counts.MultiDraw, counts.MultiDrawIndexed, counts.DrawMesh, counts.DrawMeshIndirect},
            counts.SetPipelineState,
            counts.CommitShaderResources,
            counts.SetVertexBuffers};
#else
    throw std::logic_error("Diligent GPU benchmark counters are not available in this build");
#endif
}

bool RenderLoop::benchmarkClickTargetFound() const {
    return benchmarkClickTargetFound_;
}

bool RenderLoop::consumeCaptureRequest() {
    const bool requested = captureRequested_;
    captureRequested_ = false;
    return requested;
}

bool RenderLoop::isCaptureReady() const {
    return playerVehicle_ && playerVehicle_->isCaptureReady();
}

bool RenderLoop::consumeRaisePlayerRequest() {
    const bool requested = raisePlayerRequestPending_;
    raisePlayerRequestPending_ = false;
    return requested;
}
