#include "DiligentTextureDetailLodBiasRendering.h"
#include "DiligentColorPresent.h"

#include "app/camera/DiligentCameraBridge.h"
#include "app/render/DiligentFrameRenderer.h"
#include "app/window/DiligentWindowBridge.h"
#include "render/diligent/DiligentMotionRenderTargets.h"
#include "render/diligent/DiligentVulkanFrame.h"

#include <GLFW/glfw3.h>

#include <exception>
#include <iostream>
#include <stdexcept>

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
        {
            openbus::rendering::DiligentVulkanFrame frame(configuration.nativeWindow,
                                                          configuration.swapChainDesc);
            verifyDiligentTextureDetailLodBiasRendering(frame.device(), frame.immediateContext());
            verifyDiligentColorPresent(frame.device(), frame.immediateContext());
        }
        {
            using namespace openbus::rendering;
            DiligentFrameRenderer renderer(*window, configuration.nativeWindow,
                                           configuration.swapChainDesc);
            MotionHistory history;
            const auto camera = openbus::app::makeDiligentCameraViewFromPose(
                {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, 64, 64, 120.0);
            const auto panini = makePaniniProjection(64.0, 64.0, 120.0, 0.5);
            const auto render = [&](std::uint64_t frameId, DiligentDebugView debugView,
                                    std::optional<PaniniProjection> projection,
                                    Diligent::Uint32 expectedSize, bool expectedHistory) {
                const bool rendered = renderer.renderFrame(
                    history, frameId, static_cast<double>(frameId), camera, 64, 64,
                    DiligentSceneEnvironment{},
                    [&](DiligentFrameRenderer& active) {
                        if (active.targets().width() != expectedSize ||
                            active.targets().height() != expectedSize) {
                            throw std::runtime_error("Panini scene target size is incorrect");
                        }
                        if (active.frameData().historyValid != expectedHistory) {
                            throw std::runtime_error("Panini scene history is incorrect");
                        }
                    },
                    DiligentColorFilter::None, debugView, projection);
                if (!rendered) {
                    throw std::runtime_error("Panini scene frame was suspended");
                }
            };
            render(1, DiligentDebugView::None, std::nullopt, 64, false);
            render(2, DiligentDebugView::None, panini, 88, false);
            renderer.resize(64, 64);
            if (renderer.targets().width() != 88 || renderer.targets().height() != 88) {
                throw std::runtime_error("Unchanged display size discarded Panini resolution");
            }
            render(3, DiligentDebugView::None, panini, 88, true);
            render(4, DiligentDebugView::MotionValidity, panini, 64, false);
            render(5, DiligentDebugView::None, panini, 88, false);
            render(6, DiligentDebugView::None, std::nullopt, 64, false);
            renderer.waitForIdle();
        }
        std::cout << "Diligent texture-detail and color presentation checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "Diligent texture-detail render probe failed: " << error.what() << '\n';
        result = 1;
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return result;
}
