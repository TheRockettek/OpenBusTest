#include "app/render/DiligentImGuiLayer.h"

#include "app/ImGuiScale.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/UiScale.h"
#include "render/diligent/DiligentImGuiRenderer.h"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_internal.h>

#include <cmath>
#include <stdexcept>
#include <string>

namespace {

class ContextGuard {
  public:
    explicit ContextGuard(ImGuiContext& context) : previous_(ImGui::GetCurrentContext()) {
        ImGui::SetCurrentContext(&context);
    }
    ~ContextGuard() {
        ImGui::SetCurrentContext(previous_);
    }

  private:
    ImGuiContext* previous_;
};

struct ContextDeleter {
    void operator()(ImGuiContext* context) const {
        ImGui::DestroyContext(context);
    }
};

class GlfwPlatform {
  public:
    GlfwPlatform(GLFWwindow& window, ImGuiContext& gui) : gui_(gui) {
        ContextGuard guard(gui_);
        const int clientApi = glfwGetWindowAttrib(&window, GLFW_CLIENT_API);
        if (clientApi != GLFW_NO_API) {
            throw std::invalid_argument("Diligent Vulkan ImGui requires a GLFW no-API window");
        }
        if (!ImGui_ImplGlfw_InitForVulkan(&window, true)) {
            throw std::runtime_error("Failed to initialize the ImGui GLFW platform backend");
        }
    }
    ~GlfwPlatform() {
        ContextGuard guard(gui_);
        ImGui_ImplGlfw_Shutdown();
    }
    GlfwPlatform(const GlfwPlatform&) = delete;
    GlfwPlatform& operator=(const GlfwPlatform&) = delete;

  private:
    ImGuiContext& gui_;
};

std::unique_ptr<ImGuiContext, ContextDeleter> createContext() {
    IMGUI_CHECKVERSION();
    ImGuiContext* gui = ImGui::CreateContext();
    if (gui == nullptr) {
        throw std::runtime_error("Failed to create ImGui context");
    }
    {
        ContextGuard guard(*gui);
        ImGui::GetIO().IniFilename = nullptr;
        ImGui::StyleColorsDark();
    }
    return std::unique_ptr<ImGuiContext, ContextDeleter>(gui);
}

std::optional<std::optional<double>> uiScaleOverride() {
    const char* value = openbus::getEnvironment("OPENBUS_UI_SCALE");
    if (value == nullptr) {
        return std::nullopt;
    }
    try {
        return openbus::core::parseUiScale(value);
    } catch (const std::invalid_argument& error) {
        gameLog.Warning(std::string("Ignoring OPENBUS_UI_SCALE: ") + error.what());
        return std::nullopt;
    }
}

openbus::core::UiScaleMetrics windowMetrics(GLFWwindow& window) {
    openbus::core::UiScaleMetrics metrics;
    glfwGetWindowSize(&window, &metrics.windowWidth, &metrics.windowHeight);
    glfwGetFramebufferSize(&window, &metrics.framebufferWidth, &metrics.framebufferHeight);
    glfwGetWindowContentScale(&window, &metrics.contentScaleX, &metrics.contentScaleY);
    return metrics;
}

} // namespace

struct DiligentImGuiLayer::Impl {
    GLFWwindow& window;
    std::unique_ptr<ImGuiContext, ContextDeleter> gui;
    GlfwPlatform platform;
    openbus::rendering::DiligentImGuiRenderer renderer;
    std::optional<std::optional<double>> environmentScale = uiScaleOverride();
    std::optional<double> requestedScale;
    double appliedScale = 0.0;
    double appliedDensity = 0.0;
    bool frameActive = false;

    Impl(GLFWwindow& window, Diligent::IRenderDevice& device, Diligent::TEXTURE_FORMAT format)
        : window(window), gui(createContext()), platform(window, *gui),
          renderer(device, format, *gui) {}

    // Rebuilds the font atlas and style for the requested scale. Must run outside a frame.
    void updateScale() {
        const auto metrics = windowMetrics(window);
        // A minimised window reports zero sizes; keep the current scale until it is restored.
        if (appliedScale > 0.0 && (metrics.windowWidth <= 0 || metrics.windowHeight <= 0)) {
            openbus::ui::setScale(static_cast<float>(appliedScale));
            return;
        }
        const double scale = openbus::core::resolveUiScale(
            environmentScale.has_value() ? *environmentScale : requestedScale, metrics);
        const double density = openbus::core::uiFramebufferScale(metrics);
        if (scale == appliedScale && density == appliedDensity) {
            openbus::ui::setScale(static_cast<float>(appliedScale));
            return;
        }

        ImGuiIO& io = ImGui::GetIO();
        io.Fonts->Clear();
        ImFontConfig config;
        config.FontDataOwnedByAtlas = false;
        config.RasterizerDensity = static_cast<float>(density);
        // Latin-1 plus Latin Extended-A and common punctuation for European map and stop names.
        static constexpr ImWchar glyphRanges[] = {0x0020, 0x00FF, 0x0100, 0x017F, 0x2000,
                                                  0x206F, 0x20AC, 0x20AC, 0};
        const float fontSize = std::round(openbus::ui::baseFontSize * static_cast<float>(scale));
        // The atlas only reads the embedded data because it does not own it.
        if (io.Fonts->AddFontFromMemoryTTF(
                const_cast<unsigned char*>(openbus::ui::embeddedUiFontData()),
                static_cast<int>(openbus::ui::embeddedUiFontSize()), fontSize, &config,
                glyphRanges) == nullptr) {
            throw std::runtime_error("Failed to load the embedded ImGui font");
        }

        ImGuiStyle style;
        ImGui::StyleColorsDark(&style);
        style.ScaleAllSizes(static_cast<float>(scale));
        ImGui::GetStyle() = style;

        // Keep open windows proportionate to the new scale instead of clipping their contents.
        if (appliedScale > 0.0) {
            const float ratio = static_cast<float>(scale / appliedScale);
            for (ImGuiWindow* window : ImGui::GetCurrentContext()->Windows) {
                window->Pos = ImFloor(ImVec2(window->Pos.x * ratio, window->Pos.y * ratio));
                window->Size = ImFloor(ImVec2(window->Size.x * ratio, window->Size.y * ratio));
                window->SizeFull =
                    ImFloor(ImVec2(window->SizeFull.x * ratio, window->SizeFull.y * ratio));
            }
        }

        renderer.rebuildFontTexture();
        appliedScale = scale;
        appliedDensity = density;
        openbus::ui::setScale(static_cast<float>(scale));
    }
};

DiligentImGuiLayer::DiligentImGuiLayer(GLFWwindow& window, Diligent::IRenderDevice& device,
                                       Diligent::TEXTURE_FORMAT targetFormat)
    : impl_(std::make_unique<Impl>(window, device, targetFormat)) {}

DiligentImGuiLayer::~DiligentImGuiLayer() {
    finishFrameWithoutRendering();
}

void DiligentImGuiLayer::beginFrame(bool manageMouseCursor) {
    ImGui::SetCurrentContext(impl_->gui.get());
    if (impl_->frameActive) {
        throw std::logic_error("Diligent ImGui frame has already started");
    }
    ImGuiIO& io = ImGui::GetIO();
    if (manageMouseCursor) {
        io.ConfigFlags &= ~ImGuiConfigFlags_NoMouseCursorChange;
    } else {
        io.ConfigFlags |= ImGuiConfigFlags_NoMouseCursorChange;
    }
    impl_->updateScale();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    impl_->frameActive = true;
}

void DiligentImGuiLayer::render(Diligent::IDeviceContext& context,
                                Diligent::ITextureView& destination) {
    ImGui::SetCurrentContext(impl_->gui.get());
    if (!impl_->frameActive) {
        throw std::logic_error("Diligent ImGui frame has not started");
    }
    ImGui::Render();
    impl_->frameActive = false;
    impl_->renderer.render(context, *ImGui::GetDrawData(), destination);
}

void DiligentImGuiLayer::finishFrameWithoutRendering() noexcept {
    if (!impl_ || !impl_->frameActive) {
        return;
    }
    ImGui::SetCurrentContext(impl_->gui.get());
    ImGui::EndFrame();
    impl_->frameActive = false;
}

ImTextureID DiligentImGuiLayer::registerTexture(Diligent::ITextureView& view) {
    return impl_->renderer.registerTexture(view);
}

void DiligentImGuiLayer::unregisterTexture(ImTextureID id) {
    impl_->renderer.unregisterTexture(id);
}

void DiligentImGuiLayer::rebuildFontTexture() {
    impl_->renderer.rebuildFontTexture();
}

void DiligentImGuiLayer::setUiScale(std::optional<double> scale) {
    if (scale.has_value() && (!std::isfinite(*scale) || *scale < openbus::core::minimumUiScale ||
                              *scale > openbus::core::maximumUiScale)) {
        throw std::invalid_argument("UI scale must be between 0.5 and 3.0");
    }
    impl_->requestedScale = scale;
}

std::optional<double> DiligentImGuiLayer::requestedUiScale() const noexcept {
    return impl_->requestedScale;
}

double DiligentImGuiLayer::uiScale() const noexcept {
    return impl_->appliedScale > 0.0 ? impl_->appliedScale : 1.0;
}

bool DiligentImGuiLayer::uiScaleOverridden() noexcept {
    return openbus::getEnvironment("OPENBUS_UI_SCALE") != nullptr;
}
