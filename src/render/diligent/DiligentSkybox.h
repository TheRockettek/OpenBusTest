#pragma once

#include "render/camera/CameraMath.h"

#include <array>
#include <filesystem>
#include <memory>

namespace Diligent {
struct IDeviceContext;
struct IRenderDevice;
struct ITextureView;
} // namespace Diligent

namespace openbus::rendering {

class DiligentSkybox final {
  public:
    explicit DiligentSkybox(Diligent::IRenderDevice& device);
    ~DiligentSkybox();
    DiligentSkybox(const DiligentSkybox&) = delete;
    DiligentSkybox& operator=(const DiligentSkybox&) = delete;

    // Load/clear the OMSI helper mesh on the render thread. Failed loads leave the caller's
    // screen-space fallback available.
    void loadNativeGeometry(const std::filesystem::path& path);
    void clearNativeGeometry() noexcept;

    // Stage slots are day, twilight, then night.
    void draw(Diligent::IDeviceContext& context, const Matrix4& view, const Matrix4& projection,
              const std::array<Diligent::ITextureView*, 3>& textures,
              const std::array<double, 3>& stageWeights, const std::array<double, 3>& sunDirection,
              const std::array<double, 3>& moonDirection, double moonIlluminatedFraction,
              Diligent::ITextureView* moonTexture, bool useStages, bool hasSkyTexture);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace openbus::rendering
