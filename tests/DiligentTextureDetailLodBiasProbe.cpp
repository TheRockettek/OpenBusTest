#include "DiligentTextureDetailLodBiasRendering.h"

#include "app/DiligentWindowBridge.h"
#include "render/diligent/DiligentVulkanFrame.h"

#include <GLFW/glfw3.h>

#include <exception>
#include <iostream>

int main() {
    if (glfwInit() != GLFW_TRUE || glfwVulkanSupported() != GLFW_TRUE) {
        std::cerr << "Diligent texture-detail render probe skipped: Vulkan is unavailable\n";
        glfwTerminate();
        return 77;
    }

    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    GLFWwindow* const window = glfwCreateWindow(64, 64, "OpenBus LOD bias probe", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "Diligent texture-detail render probe skipped: hidden window unavailable\n";
        glfwTerminate();
        return 77;
    }

    int result = 0;
    try {
        const auto configuration = openbus::app::makeDiligentWindowConfiguration(*window, 64, 64);
        openbus::rendering::DiligentVulkanFrame frame(configuration.nativeWindow,
                                                      configuration.swapChainDesc);
        verifyDiligentTextureDetailLodBiasRendering(frame.device(), frame.immediateContext());
        std::cout << "Diligent texture-detail mip-bias rendering passed\n";
    } catch (const std::exception& error) {
        std::cerr << "Diligent texture-detail render probe failed: " << error.what() << '\n';
        result = 1;
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return result;
}
