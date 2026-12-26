#include "app/render/DiligentImGuiLayer.h"
#include "app/window/DiligentWindowBridge.h"
#include "app/ImGuiScale.h"
#include "core/UiScale.h"
#include "render/diligent/DiligentVulkanFrame.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Texture.h>
#include <GLFW/glfw3.h>
#include <imgui.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

using namespace Diligent;
using openbus::rendering::DiligentVulkanFrame;

namespace {

constexpr int windowWidth = 1280;
constexpr int windowHeight = 800;

void require(bool condition, const std::string& message) {
    if (!condition)
        throw std::runtime_error(message);
}

bool near(double a, double b, double tolerance = 1.0e-4) {
    return std::abs(a - b) <= tolerance;
}

struct Readback {
    RefCntAutoPtr<ITexture> target;
    RefCntAutoPtr<ITexture> staging;

    Readback(IRenderDevice& device, Uint32 width, Uint32 height) {
        TextureDesc desc;
        desc.Name = "ImGui scale probe target";
        desc.Type = RESOURCE_DIM_TEX_2D;
        desc.Width = width;
        desc.Height = height;
        desc.MipLevels = 1;
        desc.Format = TEX_FORMAT_RGBA8_UNORM;
        desc.BindFlags = BIND_RENDER_TARGET;
        device.CreateTexture(desc, nullptr, &target);
        desc.Name = "ImGui scale probe readback";
        desc.BindFlags = BIND_NONE;
        desc.Usage = USAGE_STAGING;
        desc.CPUAccessFlags = CPU_ACCESS_READ;
        device.CreateTexture(desc, nullptr, &staging);
        require(target && staging, "Failed to create ImGui scale probe textures");
    }

    ITextureView& view() {
        return *target->GetDefaultView(TEXTURE_VIEW_RENDER_TARGET);
    }

    void clear(IDeviceContext& context) {
        ITextureView* rtv = &view();
        context.SetRenderTargets(1, &rtv, nullptr, RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        constexpr float black[4] = {0.0F, 0.0F, 0.0F, 1.0F};
        context.ClearRenderTarget(rtv, black, RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
    }

    std::vector<std::uint8_t> read(IDeviceContext& context) {
        CopyTextureAttribs copy;
        copy.pSrcTexture = target;
        copy.SrcTextureTransitionMode = RESOURCE_STATE_TRANSITION_MODE_TRANSITION;
        copy.pDstTexture = staging;
        copy.DstTextureTransitionMode = RESOURCE_STATE_TRANSITION_MODE_TRANSITION;
        context.CopyTexture(copy);
        context.WaitForIdle();
        MappedTextureSubresource mapped;
        context.MapTextureSubresource(staging, 0, 0, MAP_READ, MAP_FLAG_NONE, nullptr, mapped);
        require(mapped.pData != nullptr, "Failed to map ImGui scale readback");
        const auto& desc = target->GetDesc();
        std::vector<std::uint8_t> rgb(static_cast<std::size_t>(desc.Width) * desc.Height * 3);
        for (Uint32 y = 0; y < desc.Height; ++y) {
            const auto* row = static_cast<const std::uint8_t*>(mapped.pData) + y * mapped.Stride;
            for (Uint32 x = 0; x < desc.Width; ++x) {
                for (int channel = 0; channel < 3; ++channel)
                    rgb[(static_cast<std::size_t>(y) * desc.Width + x) * 3 + channel] =
                        row[x * 4 + channel];
            }
        }
        context.UnmapTextureSubresource(staging, 0, 0);
        return rgb;
    }
};

// Set OPENBUS_UI_SCALE_PROBE_DUMP to a directory to write each rendered scale as a PPM.
void dump(const std::vector<std::uint8_t>& rgb, Uint32 width, Uint32 height,
          const std::string& name) {
    const char* directory = std::getenv("OPENBUS_UI_SCALE_PROBE_DUMP");
    if (directory == nullptr)
        return;
    std::ofstream file(std::string(directory) + "/" + name + ".ppm", std::ios::binary);
    file << "P6\n" << width << ' ' << height << "\n255\n";
    file.write(reinterpret_cast<const char*>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
}

// Bounding box of pixels that differ from the black clear colour.
std::array<int, 4> coverage(const std::vector<std::uint8_t>& rgb, int width, int height) {
    std::array<int, 4> box = {width, height, -1, -1};
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const auto* pixel = &rgb[(static_cast<std::size_t>(y) * width + x) * 3];
            if (pixel[0] + pixel[1] + pixel[2] > 24) {
                box = {std::min(box[0], x), std::min(box[1], y), std::max(box[2], x),
                       std::max(box[3], y)};
            }
        }
    }
    return box;
}

void drawSettingsMock() {
    ImGui::SetNextWindowPos(openbus::ui::px(20.0F, 20.0F), ImGuiCond_Always);
    ImGui::SetNextWindowSize(openbus::ui::windowSize(360.0F, 220.0F), ImGuiCond_Always);
    ImGui::Begin("Graphics settings", nullptr, ImGuiWindowFlags_NoSavedSettings);
    ImGui::TextUnformatted("Display");
    static int mode = 0;
    ImGui::SetNextItemWidth(openbus::ui::px(160.0F));
    ImGui::Combo("Window mode", &mode, "Windowed\0Borderless\0Exclusive\0");
    static bool vsync = true;
    ImGui::Checkbox("Vertical sync", &vsync);
    static float renderScale = 1.0F;
    ImGui::SliderFloat("Render scale", &renderScale, 0.5F, 2.0F);
    ImGui::TextWrapped("Automatic follows the desktop scaling factor, or grows the menus "
                       "with the window height on high-resolution displays.");
    ImGui::Button("Save", openbus::ui::px(120.0F, 30.0F));
    ImGui::End();
}

void verifyScaling(GLFWwindow& window, IRenderDevice& device, IDeviceContext& context) {
    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetFramebufferSize(&window, &framebufferWidth, &framebufferHeight);
    Readback readback(device, static_cast<Uint32>(framebufferWidth),
                      static_cast<Uint32>(framebufferHeight));
    DiligentImGuiLayer gui(window, device, TEX_FORMAT_RGBA8_UNORM);

    const auto renderAt = [&](std::optional<double> requested, const std::string& name) {
        gui.setUiScale(requested);
        gui.beginFrame(false);
        const double applied = gui.uiScale();
        require(near(openbus::ui::scale(), applied), "ui::scale must match the applied scale");
        require(near(ImGui::GetFontSize(), std::round(openbus::ui::baseFontSize * applied)),
                "font size must follow the interface scale");
        ImGuiStyle reference;
        reference.ScaleAllSizes(static_cast<float>(applied));
        require(near(ImGui::GetStyle().FramePadding.x, reference.FramePadding.x) &&
                    near(ImGui::GetStyle().ScrollbarSize, reference.ScrollbarSize),
                "style metrics must follow the interface scale");
        drawSettingsMock();
        readback.clear(context);
        gui.render(context, readback.view());
        const auto rgb = readback.read(context);
        dump(rgb, static_cast<Uint32>(framebufferWidth), static_cast<Uint32>(framebufferHeight),
             name);
        return std::pair{applied, coverage(rgb, framebufferWidth, framebufferHeight)};
    };

    const auto [baseScale, baseBox] = renderAt(1.0, "ui-scale-100");
    require(near(baseScale, 1.0), "explicit 100% must apply exactly");
    require(baseBox[2] > baseBox[0] && baseBox[3] > baseBox[1], "UI must render at 100%");
    for (const double scale : {1.5, 2.0}) {
        const auto [applied, box] =
            renderAt(scale, "ui-scale-" + std::to_string(static_cast<int>(scale * 100.0)));
        require(near(applied, scale), "explicit scale must apply exactly");
        const double baseWidth = baseBox[2] - baseBox[0];
        const double width = box[2] - box[0];
        const double baseHeight = baseBox[3] - baseBox[1];
        const double height = box[3] - box[1];
        require(near(width / baseWidth, scale, 0.05 * scale) &&
                    near(height / baseHeight, scale, 0.05 * scale),
                "rendered window must grow with the interface scale");
        require(near(box[0], baseBox[0] * scale, 2.0 * scale),
                "scaled positions must follow the interface scale");
    }

    int logicalWidth = 0;
    int logicalHeight = 0;
    glfwGetWindowSize(&window, &logicalWidth, &logicalHeight);
    openbus::core::UiScaleMetrics metrics{logicalWidth, logicalHeight, framebufferWidth,
                                          framebufferHeight};
    glfwGetWindowContentScale(&window, &metrics.contentScaleX, &metrics.contentScaleY);
    const auto [automatic, automaticBox] = renderAt(std::nullopt, "ui-scale-auto");
    require(near(automatic, openbus::core::automaticUiScale(metrics)),
            "automatic scale must use the window metrics");
    require(automaticBox[2] > automaticBox[0], "UI must render at the automatic scale");

    bool rejected = false;
    try {
        gui.setUiScale(5.0);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "out-of-range UI scale must be rejected");
    openbus::ui::setScale(1.0F);
}

} // namespace

int main() {
    if (std::getenv("OPENBUS_UI_SCALE") != nullptr) {
        std::cerr << "ImGui scale probe skipped: OPENBUS_UI_SCALE overrides requested scales\n";
        return 77;
    }
    if (glfwInit() != GLFW_TRUE || glfwVulkanSupported() != GLFW_TRUE) {
        std::cerr << "ImGui scale probe skipped: Vulkan is unavailable\n";
        glfwTerminate();
        return 77;
    }
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    GLFWwindow* const window =
        glfwCreateWindow(windowWidth, windowHeight, "OpenBus UI scale probe", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "ImGui scale probe skipped: hidden window unavailable\n";
        glfwTerminate();
        return 77;
    }
    int result = 0;
    try {
        const auto configuration =
            openbus::app::makeDiligentWindowConfiguration(*window, windowWidth, windowHeight);
        DiligentVulkanFrame frame(configuration.nativeWindow, configuration.swapChainDesc);
        verifyScaling(*window, frame.device(), frame.immediateContext());
        std::cout << "ImGui interface scale checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "ImGui scale probe failed: " << error.what() << '\n';
        result = 1;
    }
    glfwDestroyWindow(window);
    glfwTerminate();
    return result;
}
