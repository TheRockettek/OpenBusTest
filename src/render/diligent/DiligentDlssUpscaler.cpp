#include "render/diligent/DiligentTemporalUpscaler.h"

#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>

#if defined(OPENBUS_HAS_DLSS)

#ifndef VK_NO_PROTOTYPES
#define VK_NO_PROTOTYPES
#endif
#include <vulkan/vulkan.h>

#include "core/Logger.h"

#include <nvsdk_ngx_helpers_vk.h>
#include <nvsdk_ngx_vk.h>

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/Texture.h>
#include <Graphics/GraphicsEngine/interface/TextureView.h>
#include <Graphics/GraphicsEngineVulkan/interface/DeviceContextVk.h>
#include <Graphics/GraphicsEngineVulkan/interface/RenderDeviceVk.h>
#include <Graphics/GraphicsEngineVulkan/interface/TextureViewVk.h>
#include <Graphics/GraphicsEngineVulkan/interface/TextureVk.h>

#include <array>
#include <filesystem>
#include <memory>
#include <mutex>
#include <sstream>
#include <system_error>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace openbus::rendering {
namespace {

Logger dlssLog("DLSS");

// Identifies OpenBus to the NGX runtime; it is not an NVIDIA-issued application id.
constexpr char openBusNgxProjectId[] = "6f1b9d2e-4c7a-4e35-9a0b-8d3f2c1e5a77";
constexpr Diligent::Uint32 nvidiaVendorId = 0x10DE;

std::string resultText(NVSDK_NGX_Result result) {
    std::ostringstream stream;
    stream << "0x" << std::hex << static_cast<unsigned int>(result);
    return stream.str();
}

PFN_vkGetInstanceProcAddr loadInstanceProcAddr() {
#if defined(_WIN32)
    HMODULE library = GetModuleHandleW(L"vulkan-1.dll");
    if (library == nullptr) {
        library = LoadLibraryW(L"vulkan-1.dll");
    }
    if (library == nullptr) {
        return nullptr;
    }
    return reinterpret_cast<PFN_vkGetInstanceProcAddr>(
        reinterpret_cast<void*>(GetProcAddress(library, "vkGetInstanceProcAddr")));
#else
    void* library = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
    if (library == nullptr) {
        library = dlopen("libvulkan.so", RTLD_NOW | RTLD_LOCAL);
    }
    if (library == nullptr) {
        return nullptr;
    }
    return reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(library, "vkGetInstanceProcAddr"));
#endif
}

std::filesystem::path executableDirectory() {
    std::error_code error;
#if defined(_WIN32)
    std::wstring buffer(32768, L'\0');
    const DWORD length =
        GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
    if (length > 0 && length < buffer.size()) {
        buffer.resize(length);
        return std::filesystem::path(buffer).parent_path();
    }
#else
    const auto executable = std::filesystem::read_symlink("/proc/self/exe", error);
    if (!error) {
        return executable.parent_path();
    }
#endif
    return std::filesystem::current_path(error);
}

VkFormat toVkFormat(Diligent::TEXTURE_FORMAT format) {
    using namespace Diligent;
    switch (format) {
    case TEX_FORMAT_RGBA8_UNORM:
        return VK_FORMAT_R8G8B8A8_UNORM;
    case TEX_FORMAT_RGBA8_UNORM_SRGB:
        return VK_FORMAT_R8G8B8A8_SRGB;
    case TEX_FORMAT_BGRA8_UNORM:
        return VK_FORMAT_B8G8R8A8_UNORM;
    case TEX_FORMAT_RGBA16_FLOAT:
        return VK_FORMAT_R16G16B16A16_SFLOAT;
    case TEX_FORMAT_RG32_FLOAT:
        return VK_FORMAT_R32G32_SFLOAT;
    case TEX_FORMAT_RG16_FLOAT:
        return VK_FORMAT_R16G16_SFLOAT;
    case TEX_FORMAT_D32_FLOAT:
        return VK_FORMAT_D32_SFLOAT;
    case TEX_FORMAT_R32_FLOAT:
        return VK_FORMAT_R32_SFLOAT;
    default:
        return VK_FORMAT_UNDEFINED;
    }
}

// One NGX runtime per Vulkan device, shared by the availability probe and DLSS features.
class NgxRuntime {
  public:
    static std::shared_ptr<NgxRuntime> acquire(Diligent::IRenderDevice& device,
                                               std::string& reason) {
        static std::mutex mutex;
        static std::weak_ptr<NgxRuntime> current;
        const std::lock_guard lock(mutex);
        Diligent::RefCntAutoPtr<Diligent::IRenderDeviceVk> deviceVk(&device,
                                                                    Diligent::IID_RenderDeviceVk);
        if (!deviceVk) {
            reason = "DLSS requires the Vulkan renderer";
            return nullptr;
        }
        if (auto existing = current.lock()) {
            if (existing->device_ == deviceVk->GetVkDevice()) {
                if (!existing->unavailableReason_.empty()) {
                    reason = existing->unavailableReason_;
                    return nullptr;
                }
                return existing;
            }
        }
        auto runtime = std::shared_ptr<NgxRuntime>(new NgxRuntime(*deviceVk));
        if (!runtime->unavailableReason_.empty()) {
            reason = runtime->unavailableReason_;
            return nullptr;
        }
        current = runtime;
        return runtime;
    }

    ~NgxRuntime() {
        if (capabilities_ != nullptr) {
            NVSDK_NGX_VULKAN_DestroyParameters(capabilities_);
        }
        if (initialized_) {
            NVSDK_NGX_VULKAN_Shutdown1(device_);
        }
    }

    NgxRuntime(const NgxRuntime&) = delete;
    NgxRuntime& operator=(const NgxRuntime&) = delete;

    [[nodiscard]] NVSDK_NGX_Parameter* parameters() const noexcept {
        return capabilities_;
    }

  private:
    explicit NgxRuntime(Diligent::IRenderDeviceVk& device) : device_(device.GetVkDevice()) {
        const PFN_vkGetInstanceProcAddr getInstanceProcAddr = loadInstanceProcAddr();
        if (getInstanceProcAddr == nullptr) {
            unavailableReason_ = "DLSS could not load the Vulkan loader";
            return;
        }
        const auto getDeviceProcAddr = reinterpret_cast<PFN_vkGetDeviceProcAddr>(
            getInstanceProcAddr(device.GetVkInstance(), "vkGetDeviceProcAddr"));

        const std::wstring searchPath = executableDirectory().wstring();
        const wchar_t* searchPaths[] = {searchPath.c_str()};
        NVSDK_NGX_FeatureCommonInfo featureInfo{};
        featureInfo.PathListInfo.Path = searchPaths;
        featureInfo.PathListInfo.Length = 1;
        featureInfo.LoggingInfo.MinimumLoggingLevel = NVSDK_NGX_LOGGING_LEVEL_OFF;

        std::error_code error;
        const std::wstring dataPath = std::filesystem::temp_directory_path(error).wstring();
        const NVSDK_NGX_Result initResult = NVSDK_NGX_VULKAN_Init_with_ProjectID(
            openBusNgxProjectId, NVSDK_NGX_ENGINE_TYPE_CUSTOM, "1.0",
            dataPath.empty() ? L"." : dataPath.c_str(), device.GetVkInstance(),
            device.GetVkPhysicalDevice(), device_, getInstanceProcAddr, getDeviceProcAddr,
            &featureInfo, NVSDK_NGX_Version_API);
        if (NVSDK_NGX_FAILED(initResult)) {
            unavailableReason_ =
                initResult == NVSDK_NGX_Result_FAIL_FeatureNotSupported ||
                        initResult == NVSDK_NGX_Result_FAIL_PlatformError
                    ? "DLSS is not supported by this GPU or driver"
                    : "DLSS runtime initialization failed (" + resultText(initResult) + ")";
            return;
        }
        initialized_ = true;

        if (NVSDK_NGX_FAILED(NVSDK_NGX_VULKAN_GetCapabilityParameters(&capabilities_)) ||
            capabilities_ == nullptr) {
            unavailableReason_ = "DLSS capability query failed";
            return;
        }
        int needsUpdatedDriver = 0;
        if (NVSDK_NGX_SUCCEED(capabilities_->Get(
                NVSDK_NGX_Parameter_SuperSampling_NeedsUpdatedDriver, &needsUpdatedDriver)) &&
            needsUpdatedDriver != 0) {
            unsigned int major = 0;
            unsigned int minor = 0;
            capabilities_->Get(NVSDK_NGX_Parameter_SuperSampling_MinDriverVersionMajor, &major);
            capabilities_->Get(NVSDK_NGX_Parameter_SuperSampling_MinDriverVersionMinor, &minor);
            unavailableReason_ = "DLSS needs NVIDIA driver " + std::to_string(major) + "." +
                                 std::to_string(minor) + " or newer";
            return;
        }
        int available = 0;
        const NVSDK_NGX_Result availableResult =
            capabilities_->Get(NVSDK_NGX_Parameter_SuperSampling_Available, &available);
        if (NVSDK_NGX_FAILED(availableResult) || available == 0) {
            int featureResult = 0;
            capabilities_->Get(NVSDK_NGX_Parameter_SuperSampling_FeatureInitResult, &featureResult);
            unavailableReason_ = "DLSS Super Resolution is unavailable on this GPU (" +
                                 resultText(static_cast<NVSDK_NGX_Result>(featureResult)) + ")";
        }
    }

    VkDevice device_ = VK_NULL_HANDLE;
    NVSDK_NGX_Parameter* capabilities_ = nullptr;
    bool initialized_ = false;
    std::string unavailableReason_;
};

NVSDK_NGX_PerfQuality_Value toPerfQuality(TemporalUpscalerQuality quality) {
    switch (quality) {
    case TemporalUpscalerQuality::NativeAa:
        return NVSDK_NGX_PerfQuality_Value_DLAA;
    case TemporalUpscalerQuality::Quality:
        return NVSDK_NGX_PerfQuality_Value_MaxQuality;
    case TemporalUpscalerQuality::Balanced:
        return NVSDK_NGX_PerfQuality_Value_Balanced;
    case TemporalUpscalerQuality::Performance:
        return NVSDK_NGX_PerfQuality_Value_MaxPerf;
    case TemporalUpscalerQuality::UltraPerformance:
        return NVSDK_NGX_PerfQuality_Value_UltraPerformance;
    }
    return NVSDK_NGX_PerfQuality_Value_MaxQuality;
}

class DiligentDlssUpscaler final : public DiligentTemporalUpscaler {
  public:
    DiligentDlssUpscaler(Diligent::IRenderDevice& device, std::shared_ptr<NgxRuntime> runtime,
                         const DiligentTemporalUpscalerCreateInfo& createInfo)
        : device_(&device), runtime_(std::move(runtime)), createInfo_(createInfo) {}

    ~DiligentDlssUpscaler() override {
        if (feature_ != nullptr) {
            device_->IdleGPU();
            NVSDK_NGX_VULKAN_ReleaseFeature(feature_);
        }
    }

    [[nodiscard]] TemporalUpscalerProvider provider() const noexcept override {
        return TemporalUpscalerProvider::Dlss;
    }

    bool dispatch(Diligent::IDeviceContext& context, const DiligentTemporalUpscalerInputs& inputs,
                  std::string& error) override {
        using namespace Diligent;
        if (inputs.color == nullptr || inputs.depth == nullptr || inputs.motionVectors == nullptr ||
            inputs.output == nullptr) {
            error = "DLSS inputs are incomplete";
            return false;
        }
        RefCntAutoPtr<IDeviceContextVk> contextVk(&context, IID_DeviceContextVk);
        if (!contextVk) {
            error = "DLSS requires a Vulkan device context";
            return false;
        }

        const std::array<StateTransitionDesc, 4> barriers = {
            StateTransitionDesc{inputs.color->GetTexture(), RESOURCE_STATE_UNKNOWN,
                                RESOURCE_STATE_SHADER_RESOURCE, STATE_TRANSITION_FLAG_UPDATE_STATE},
            StateTransitionDesc{inputs.depth->GetTexture(), RESOURCE_STATE_UNKNOWN,
                                RESOURCE_STATE_SHADER_RESOURCE, STATE_TRANSITION_FLAG_UPDATE_STATE},
            StateTransitionDesc{inputs.motionVectors->GetTexture(), RESOURCE_STATE_UNKNOWN,
                                RESOURCE_STATE_SHADER_RESOURCE, STATE_TRANSITION_FLAG_UPDATE_STATE},
            StateTransitionDesc{inputs.output->GetTexture(), RESOURCE_STATE_UNKNOWN,
                                RESOURCE_STATE_UNORDERED_ACCESS,
                                STATE_TRANSITION_FLAG_UPDATE_STATE},
        };
        context.TransitionResourceStates(static_cast<Uint32>(barriers.size()), barriers.data());
        const VkCommandBuffer commandBuffer = contextVk->GetVkCommandBuffer();

        if (feature_ == nullptr) {
            NVSDK_NGX_DLSS_Create_Params create{};
            create.Feature.InWidth = createInfo_.maxRenderWidth;
            create.Feature.InHeight = createInfo_.maxRenderHeight;
            create.Feature.InTargetWidth = createInfo_.displayWidth;
            create.Feature.InTargetHeight = createInfo_.displayHeight;
            create.Feature.InPerfQualityValue = toPerfQuality(createInfo_.quality);
            create.InFeatureCreateFlags = NVSDK_NGX_DLSS_Feature_Flags_MVLowRes |
                                          NVSDK_NGX_DLSS_Feature_Flags_MVJittered |
                                          NVSDK_NGX_DLSS_Feature_Flags_DepthInverted |
                                          NVSDK_NGX_DLSS_Feature_Flags_AutoExposure;
            const NVSDK_NGX_Result result = NGX_VULKAN_CREATE_DLSS_EXT(
                commandBuffer, 1, 1, &feature_, runtime_->parameters(), &create);
            if (NVSDK_NGX_FAILED(result) || feature_ == nullptr) {
                feature_ = nullptr;
                context.InvalidateState();
                error = "DLSS feature creation failed (" + resultText(result) + ")";
                return false;
            }
        }

        auto color = makeResource(*inputs.color, false);
        auto depth = makeResource(*inputs.depth, false);
        auto motion = makeResource(*inputs.motionVectors, false);
        auto output = makeResource(*inputs.output, true);
        NVSDK_NGX_VK_DLSS_Eval_Params evaluate{};
        evaluate.Feature.pInColor = &color;
        evaluate.Feature.pInOutput = &output;
        evaluate.pInDepth = &depth;
        evaluate.pInMotionVectors = &motion;
        evaluate.InJitterOffsetX = inputs.jitter[0];
        evaluate.InJitterOffsetY = inputs.jitter[1];
        evaluate.InRenderSubrectDimensions = {inputs.renderWidth, inputs.renderHeight};
        evaluate.InReset = inputs.reset ? 1 : 0;
        evaluate.InMVScaleX = 1.0F;
        evaluate.InMVScaleY = -1.0F;
        evaluate.InPreExposure = 1.0F;
        evaluate.InExposureScale = 1.0F;
        evaluate.InFrameTimeDeltaInMsec = inputs.deltaSeconds * 1000.0F;
        const NVSDK_NGX_Result result = NGX_VULKAN_EVALUATE_DLSS_EXT(
            contextVk->GetVkCommandBuffer(), feature_, runtime_->parameters(), &evaluate);
        // NGX recorded raw Vulkan commands; Diligent must rebind its pipeline state.
        context.InvalidateState();
        if (NVSDK_NGX_FAILED(result)) {
            error = "DLSS evaluation failed (" + resultText(result) + ")";
            return false;
        }
        return true;
    }

  private:
    static NVSDK_NGX_Resource_VK makeResource(Diligent::ITextureView& view, bool readWrite) {
        using namespace Diligent;
        RefCntAutoPtr<ITextureViewVk> viewVk(&view, IID_TextureViewVk);
        RefCntAutoPtr<ITextureVk> textureVk(view.GetTexture(), IID_TextureVk);
        const auto& desc = view.GetTexture()->GetDesc();
        VkImageSubresourceRange range{};
        range.aspectMask = desc.Format == TEX_FORMAT_D32_FLOAT ? VK_IMAGE_ASPECT_DEPTH_BIT
                                                               : VK_IMAGE_ASPECT_COLOR_BIT;
        range.baseMipLevel = 0;
        range.levelCount = 1;
        range.baseArrayLayer = 0;
        range.layerCount = 1;
        return NVSDK_NGX_Create_ImageView_Resource_VK(
            viewVk ? viewVk->GetVulkanImageView() : VK_NULL_HANDLE,
            textureVk ? textureVk->GetVkImage() : VK_NULL_HANDLE, range, toVkFormat(desc.Format),
            desc.Width, desc.Height, readWrite);
    }

    Diligent::RefCntAutoPtr<Diligent::IRenderDevice> device_;
    std::shared_ptr<NgxRuntime> runtime_;
    DiligentTemporalUpscalerCreateInfo createInfo_;
    NVSDK_NGX_Handle* feature_ = nullptr;
};

std::optional<std::string> vendorUnavailableReason(Diligent::IRenderDevice& device) {
    if (device.GetDeviceInfo().Type != Diligent::RENDER_DEVICE_TYPE_VULKAN) {
        return "DLSS requires the Vulkan renderer";
    }
    if (device.GetAdapterInfo().VendorId != nvidiaVendorId) {
        return "DLSS requires an NVIDIA RTX GPU";
    }
    return std::nullopt;
}

} // namespace

std::unique_ptr<DiligentTemporalUpscaler>
createDiligentDlssUpscaler(Diligent::IRenderDevice& device, Diligent::IDeviceContext&,
                           const DiligentTemporalUpscalerCreateInfo& createInfo,
                           std::string& reason) {
    if (auto vendorReason = vendorUnavailableReason(device)) {
        reason = *vendorReason;
        return nullptr;
    }
    auto runtime = NgxRuntime::acquire(device, reason);
    if (!runtime) {
        return nullptr;
    }
    return std::make_unique<DiligentDlssUpscaler>(device, std::move(runtime), createInfo);
}

std::optional<std::string> diligentDlssUnavailableReason(Diligent::IRenderDevice& device) {
    if (auto vendorReason = vendorUnavailableReason(device)) {
        return vendorReason;
    }
    std::string reason;
    if (!NgxRuntime::acquire(device, reason)) {
        return reason;
    }
    return std::nullopt;
}

DlssVulkanExtensions dlssRequiredVulkanExtensions() {
    DlssVulkanExtensions extensions;
    unsigned int instanceCount = 0;
    const char** instanceNames = nullptr;
    unsigned int deviceCount = 0;
    const char** deviceNames = nullptr;
    if (NVSDK_NGX_FAILED(NVSDK_NGX_VULKAN_RequiredExtensions(&instanceCount, &instanceNames,
                                                             &deviceCount, &deviceNames))) {
        return extensions;
    }
    for (unsigned int index = 0; index < instanceCount; ++index) {
        extensions.instance.emplace_back(instanceNames[index]);
    }
    for (unsigned int index = 0; index < deviceCount; ++index) {
        extensions.device.emplace_back(deviceNames[index]);
    }
    return extensions;
}

} // namespace openbus::rendering

#else

namespace openbus::rendering {

std::unique_ptr<DiligentTemporalUpscaler>
createDiligentDlssUpscaler(Diligent::IRenderDevice&, Diligent::IDeviceContext&,
                           const DiligentTemporalUpscalerCreateInfo&, std::string& reason) {
    reason = "DLSS is not available for this platform";
    return nullptr;
}

std::optional<std::string> diligentDlssUnavailableReason(Diligent::IRenderDevice&) {
    return std::string("DLSS is not available for this platform");
}

DlssVulkanExtensions dlssRequiredVulkanExtensions() {
    return {};
}

} // namespace openbus::rendering

#endif
