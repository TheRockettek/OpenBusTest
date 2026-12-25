#pragma once

#ifndef GLFW_INCLUDE_NONE
#define GLFW_INCLUDE_NONE
#endif
#if defined(_WIN32) && !defined(GLFW_EXPOSE_NATIVE_WIN32)
#define GLFW_EXPOSE_NATIVE_WIN32
#elif defined(__linux__) && !defined(GLFW_EXPOSE_NATIVE_X11)
#define GLFW_EXPOSE_NATIVE_X11
#endif

#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#if defined(__linux__)
#undef Bool
#undef False
#undef None
#undef Status
#undef True
#endif
#include <Graphics/GraphicsEngine/interface/SwapChain.h>
#include <Graphics/GraphicsEngineVulkan/interface/EngineFactoryVk.h>

#include <memory>
#include <stdexcept>

namespace openbus::core {
struct GraphicsPreferences;
}

namespace openbus::rendering {
class DiligentFrameRenderer;
}

namespace openbus::app {

struct DiligentWindowConfiguration {
    Diligent::NativeWindow nativeWindow;
    Diligent::SwapChainDesc swapChainDesc;
};

inline DiligentWindowConfiguration
makeDiligentWindowConfiguration(GLFWwindow& window, Diligent::Uint32 drawableWidth,
                                Diligent::Uint32 drawableHeight) {
    if (glfwGetWindowAttrib(&window, GLFW_CLIENT_API) != GLFW_NO_API) {
        throw std::invalid_argument("Diligent Vulkan windows must not have a client API");
    }
    if (drawableWidth == 0 || drawableHeight == 0) {
        throw std::invalid_argument(
            "Diligent swap chains require nonzero drawable dimensions at creation");
    }

    DiligentWindowConfiguration configuration;
#if defined(_WIN32)
    configuration.nativeWindow.hWnd = glfwGetWin32Window(&window);
    if (configuration.nativeWindow.hWnd == nullptr) {
        throw std::runtime_error("GLFW did not provide a Win32 handle for the Diligent window");
    }
#elif defined(__linux__)
    if (glfwGetPlatform() != GLFW_PLATFORM_X11) {
        throw std::runtime_error("Diligent Vulkan currently requires GLFW's X11 platform on Linux");
    }
    configuration.nativeWindow.pDisplay = glfwGetX11Display();
    configuration.nativeWindow.WindowId = static_cast<Diligent::Uint32>(glfwGetX11Window(&window));
    if (configuration.nativeWindow.pDisplay == nullptr ||
        configuration.nativeWindow.WindowId == 0) {
        throw std::runtime_error("GLFW did not provide X11 handles for the Diligent window");
    }
#endif
    configuration.swapChainDesc.Width = drawableWidth;
    configuration.swapChainDesc.Height = drawableHeight;
    configuration.swapChainDesc.ColorBufferFormat = Diligent::TEX_FORMAT_RGBA8_UNORM;
    return configuration;
}

std::unique_ptr<openbus::rendering::DiligentFrameRenderer>
createDiligentFrameRenderer(GLFWwindow& window,
                            const openbus::core::GraphicsPreferences& graphicsPreferences,
                            bool includeLinearDepth = true);

} // namespace openbus::app
