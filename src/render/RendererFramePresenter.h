#pragma once

#include <cstdint>

namespace openbus::rendering {

// Backend-neutral presentation lifecycle. Scene rendering and resource ownership
// remain with the Diligent renderer.
class RendererFramePresenter {
  public:
    virtual ~RendererFramePresenter() = default;

    virtual void resize(std::uint32_t width, std::uint32_t height) = 0;
    [[nodiscard]] virtual bool isSuspended() const noexcept = 0;
    virtual void setVerticalSync(bool enabled) noexcept = 0;
    virtual void present() = 0;
    virtual void waitForIdle() = 0;
};

} // namespace openbus::rendering
