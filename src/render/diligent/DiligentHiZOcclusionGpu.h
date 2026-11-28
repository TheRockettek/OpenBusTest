#pragma once

#include "render/diligent/DiligentHiZOcclusion.h"

#include <Graphics/GraphicsEngine/interface/GraphicsTypes.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>

namespace Diligent {
struct IBuffer;
struct IDeviceContext;
struct IRenderDevice;
struct ITextureView;
} // namespace Diligent

namespace openbus::rendering {

// Indexed indirect arguments use five uints; non-indexed draws read the first four.
inline constexpr std::size_t DILIGENT_HIZ_INDIRECT_ARGUMENT_STRIDE_BYTES =
    5U * sizeof(std::uint32_t);

struct DiligentHiZCandidateDraws {
    DiligentHiZBounds bounds;
    std::uint32_t firstDraw = 0;
    std::uint32_t drawCount = 0;
    bool canCull = false;
};

struct DiligentHiZDraw {
    std::uint32_t elementCount = 0;
};

class DiligentHiZOcclusionGpu final {
  public:
    explicit DiligentHiZOcclusionGpu(Diligent::IRenderDevice& device);
    ~DiligentHiZOcclusionGpu();
    DiligentHiZOcclusionGpu(const DiligentHiZOcclusionGpu&) = delete;
    DiligentHiZOcclusionGpu& operator=(const DiligentHiZOcclusionGpu&) = delete;

    // Returns null when depth cannot be used conservatively (including MSAA resolves).
    // Draw arguments remain owned by this object and are valid through the next rebuild.
    [[nodiscard]] Diligent::IBuffer*
    buildIndirectArgs(Diligent::IDeviceContext& context, Diligent::ITextureView& depthTexture,
                      Diligent::Uint32 width, Diligent::Uint32 height, Diligent::Uint32 sampleCount,
                      std::span<const DiligentHiZCandidateDraws> candidates,
                      std::span<const DiligentHiZDraw> draws);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace openbus::rendering
