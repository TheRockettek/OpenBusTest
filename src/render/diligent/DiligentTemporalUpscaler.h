#pragma once

#include "render/motion/TemporalUpscaling.h"

#include <Graphics/GraphicsEngine/interface/GraphicsTypes.h>

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace Diligent {
struct IDeviceContext;
struct IRenderDevice;
struct ITextureView;
} // namespace Diligent

namespace openbus::rendering {

// Per-frame inputs shared by the temporal upscaler backends. Texture views are shader-resource
// views of the render-resolution scene targets; the output is an unordered-access view at display
// resolution. Motion vectors are in render pixels, previous minus current position, with +Y up
// (NDC orientation); backends flip Y because FSR 2 and DLSS expect +Y down.
struct DiligentTemporalUpscalerInputs {
    Diligent::ITextureView* color = nullptr;
    Diligent::ITextureView* depth = nullptr;
    Diligent::ITextureView* motionVectors = nullptr;
    Diligent::ITextureView* output = nullptr;
    Diligent::Uint32 renderWidth = 0;
    Diligent::Uint32 renderHeight = 0;
    // The sub-pixel offset in render pixels passed to applyProjectionJitter for this frame.
    std::array<float, 2> jitter{};
    bool reset = false;
    float deltaSeconds = 0.0F;
    float nearPlane = 0.1F;
    float farPlane = 1000.0F;
    float verticalFovRadians = 1.0F;
    float sharpness = 0.0F;
};

class DiligentTemporalUpscaler {
  public:
    virtual ~DiligentTemporalUpscaler() = default;
    DiligentTemporalUpscaler(const DiligentTemporalUpscaler&) = delete;
    DiligentTemporalUpscaler& operator=(const DiligentTemporalUpscaler&) = delete;

    [[nodiscard]] virtual TemporalUpscalerProvider provider() const noexcept = 0;
    // Returns false when the upscaler could not produce output; the caller then falls back.
    virtual bool dispatch(Diligent::IDeviceContext& context,
                          const DiligentTemporalUpscalerInputs& inputs, std::string& error) = 0;

  protected:
    DiligentTemporalUpscaler() = default;
};

struct DiligentTemporalUpscalerCreateInfo {
    Diligent::Uint32 maxRenderWidth = 0;
    Diligent::Uint32 maxRenderHeight = 0;
    Diligent::Uint32 displayWidth = 0;
    Diligent::Uint32 displayHeight = 0;
    TemporalUpscalerQuality quality = TemporalUpscalerQuality::Quality;
};

// Each factory returns nullptr and fills reason when the provider cannot run on this device.
std::unique_ptr<DiligentTemporalUpscaler>
createDiligentFsr2Upscaler(Diligent::IRenderDevice& device, Diligent::IDeviceContext& context,
                           const DiligentTemporalUpscalerCreateInfo& createInfo,
                           std::string& reason);
std::unique_ptr<DiligentTemporalUpscaler>
createDiligentDlssUpscaler(Diligent::IRenderDevice& device, Diligent::IDeviceContext& context,
                           const DiligentTemporalUpscalerCreateInfo& createInfo,
                           std::string& reason);

// Lightweight availability probe for the DLSS runtime on the active device, used for fallback
// decisions before any feature is created.
std::optional<std::string> diligentDlssUnavailableReason(Diligent::IRenderDevice& device);

// Instance and device extensions NGX needs on an NVIDIA Vulkan device. Empty when DLSS is not
// built.
struct DlssVulkanExtensions {
    std::vector<std::string> instance;
    std::vector<std::string> device;
};
DlssVulkanExtensions dlssRequiredVulkanExtensions();

} // namespace openbus::rendering
