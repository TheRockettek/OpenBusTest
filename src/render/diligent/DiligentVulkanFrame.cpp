#include "render/diligent/DiligentVulkanFrame.h"

#include "core/Logger.h"
#include "render/diligent/DiligentTemporalUpscaler.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/TextureView.h>
#include <Graphics/GraphicsEngineVulkan/interface/EngineFactoryVk.h>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace openbus::rendering {
namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::vector<Diligent::GraphicsAdapterInfo> enumerateAdapters(Diligent::IEngineFactoryVk& factory) {
    Diligent::Uint32 adapterCount = 0;
    factory.EnumerateAdapters(Diligent::Version{1, 0}, adapterCount, nullptr);
    std::vector<Diligent::GraphicsAdapterInfo> adapters(adapterCount);
    if (adapterCount > 0) {
        factory.EnumerateAdapters(Diligent::Version{1, 0}, adapterCount, adapters.data());
    }
    adapters.resize(adapterCount);
    return adapters;
}

} // namespace

struct DiligentVulkanFrame::Impl {
    Diligent::RefCntAutoPtr<Diligent::IRenderDevice> device;
    Diligent::RefCntAutoPtr<Diligent::IDeviceContext> immediateContext;
    Diligent::RefCntAutoPtr<Diligent::ISwapChain> swapChain;
    Diligent::Uint32 syncInterval = 1;
    bool suspended = false;

    Impl(const Diligent::NativeWindow& nativeWindow,
         const Diligent::SwapChainDesc& requestedSwapChainDesc, Diligent::Uint32 queueId) {
        using namespace Diligent;
        if (requestedSwapChainDesc.Width == 0 || requestedSwapChainDesc.Height == 0 ||
            requestedSwapChainDesc.ColorBufferFormat == TEX_FORMAT_UNKNOWN) {
            throw std::invalid_argument(
                "Diligent Vulkan frame requires a valid swap-chain size and format");
        }

        IEngineFactoryVk* factory = GetEngineFactoryVk();
        require(factory != nullptr, "Diligent Vulkan engine factory is unavailable");

        ImmediateContextCreateInfo contextInfo;
        contextInfo.QueueId = queueId;
        EngineVkCreateInfo engineInfo;
        engineInfo.pImmediateContextInfo = &contextInfo;
        engineInfo.NumImmediateContexts = 1;
        const auto adapters = enumerateAdapters(*factory);
        // Diligent's automatic Vulkan selection keeps the last suitable device
        // when no discrete GPU exists. Mesa can enumerate llvmpipe after an
        // integrated GPU, causing the entire scene to be rendered on the CPU.
        for (const auto preferredType : {ADAPTER_TYPE_DISCRETE, ADAPTER_TYPE_INTEGRATED}) {
            const auto preferred = std::find_if(
                adapters.begin(), adapters.end(),
                [preferredType](const auto& adapter) { return adapter.Type == preferredType; });
            if (preferred != adapters.end()) {
                engineInfo.AdapterId = static_cast<Uint32>(preferred - adapters.begin());
                break;
            }
        }
        require(engineInfo.AdapterId != DEFAULT_ADAPTER_ID,
                "OpenBus requires a hardware Vulkan GPU. No discrete or integrated GPU was "
                "found; CPU/software rendering (including llvmpipe) is not supported. "
                "Check your Vulkan driver installation and device-selection settings.");
        // Scenery and ImGui dynamic buffers share this heap across in-flight frames.
        engineInfo.DynamicHeapSize = 256U << 20;
        // FSR2's luminance pyramid uses quad subgroup operations when the device offers them.
        engineInfo.Features.WaveOp = DEVICE_FEATURE_STATE_OPTIONAL;

        // NGX needs extra extensions enabled at creation; only request them where DLSS can run.
        DlssVulkanExtensions dlssExtensions;
        std::vector<const char*> instanceExtensions;
        std::vector<const char*> deviceExtensions;
        constexpr Uint32 nvidiaVendorId = 0x10DE;
        if (std::any_of(adapters.begin(), adapters.end(),
                        [](const auto& adapter) { return adapter.VendorId == nvidiaVendorId; })) {
            dlssExtensions = dlssRequiredVulkanExtensions();
            for (const auto& name : dlssExtensions.instance) {
                instanceExtensions.push_back(name.c_str());
            }
            for (const auto& name : dlssExtensions.device) {
                deviceExtensions.push_back(name.c_str());
            }
        }
        if (!instanceExtensions.empty()) {
            engineInfo.InstanceExtensionCount = static_cast<Uint32>(instanceExtensions.size());
            engineInfo.ppInstanceExtensionNames = instanceExtensions.data();
        }
        if (!deviceExtensions.empty()) {
            engineInfo.DeviceExtensionCount = static_cast<Uint32>(deviceExtensions.size());
            engineInfo.ppDeviceExtensionNames = deviceExtensions.data();
        }

        IRenderDevice* rawDevice = nullptr;
        IDeviceContext* rawContexts[] = {nullptr};
        factory->CreateDeviceAndContextsVk(engineInfo, &rawDevice, rawContexts);
        device.Attach(rawDevice);
        immediateContext.Attach(rawContexts[0]);
        require(device && immediateContext,
                "Diligent failed to create a Vulkan device and immediate context");
        const auto& selectedAdapter = device->GetAdapterInfo();
        gameLog.Info("Diligent Vulkan adapter: " + std::string(selectedAdapter.Description));
        if (selectedAdapter.Type != ADAPTER_TYPE_DISCRETE &&
            selectedAdapter.Type != ADAPTER_TYPE_INTEGRATED) {
            throw std::runtime_error(
                "OpenBus requires a hardware Vulkan GPU, but the driver selected '" +
                std::string(selectedAdapter.Description) +
                "'. CPU/software rendering is not supported.");
        }

        ISwapChain* rawSwapChain = nullptr;
        factory->CreateSwapChainVk(device, immediateContext, requestedSwapChainDesc, nativeWindow,
                                   &rawSwapChain);
        swapChain.Attach(rawSwapChain);
        require(static_cast<bool>(swapChain), "Diligent failed to create a Vulkan swap chain");
    }
};

DiligentVulkanFrame::DiligentVulkanFrame(const Diligent::NativeWindow& nativeWindow,
                                         const Diligent::SwapChainDesc& swapChainDesc,
                                         Diligent::Uint32 queueId)
    : impl_(std::make_unique<Impl>(nativeWindow, swapChainDesc, queueId)) {}

DiligentVulkanFrame::~DiligentVulkanFrame() = default;

Diligent::IRenderDevice& DiligentVulkanFrame::device() const noexcept {
    return *impl_->device;
}

Diligent::IDeviceContext& DiligentVulkanFrame::immediateContext() const noexcept {
    return *impl_->immediateContext;
}

Diligent::ISwapChain& DiligentVulkanFrame::swapChain() const noexcept {
    return *impl_->swapChain;
}

Diligent::ITextureView& DiligentVulkanFrame::backBufferRenderTarget() const {
    if (impl_->suspended) {
        throw std::logic_error("Diligent Vulkan frame is suspended");
    }
    auto* renderTarget = impl_->swapChain->GetCurrentBackBufferRTV();
    require(renderTarget != nullptr, "Diligent Vulkan swap chain has no current back buffer");
    return *renderTarget;
}

bool DiligentVulkanFrame::isSuspended() const noexcept {
    return impl_->suspended;
}

void DiligentVulkanFrame::resize(Diligent::Uint32 width, Diligent::Uint32 height) {
    if (width == 0 || height == 0) {
        impl_->suspended = true;
        return;
    }
    const auto& currentDesc = impl_->swapChain->GetDesc();
    if (currentDesc.Width == width && currentDesc.Height == height) {
        impl_->suspended = false;
        return;
    }
    impl_->immediateContext->WaitForIdle();
    impl_->swapChain->Resize(width, height);
    impl_->suspended = false;
}

void DiligentVulkanFrame::setVerticalSync(bool enabled) noexcept {
    impl_->syncInterval = enabled ? 1 : 0;
}

void DiligentVulkanFrame::present() {
    if (impl_->suspended) {
        return;
    }
    impl_->immediateContext->Flush();
    impl_->immediateContext->FinishFrame();
    impl_->swapChain->Present(impl_->syncInterval);
}

void DiligentVulkanFrame::waitForIdle() {
    impl_->immediateContext->WaitForIdle();
}

} // namespace openbus::rendering
