#pragma once

#include <optional>
#include <string_view>

namespace openbus::core {

inline constexpr double minimumUiScale = 0.5;
inline constexpr double maximumUiScale = 3.0;

// Window metrics in GLFW terms: window sizes are logical screen coordinates, framebuffer sizes
// are pixels and the content scale is the platform DPI scale (Xft.dpi/96, Windows scaling, ...).
struct UiScaleMetrics {
    int windowWidth = 0;
    int windowHeight = 0;
    int framebufferWidth = 0;
    int framebufferHeight = 0;
    float contentScaleX = 1.0F;
    float contentScaleY = 1.0F;
};

// Pixel density of the framebuffer relative to logical window coordinates (2 on Retina or
// scaled Wayland outputs, 1 on X11 and Windows).
[[nodiscard]] double uiFramebufferScale(const UiScaleMetrics& metrics) noexcept;

// Automatic interface scale in logical window units. A desktop scaling factor above 100% is
// honoured as-is; otherwise the UI grows with the window height in 25% steps relative to 1080
// logical pixels so menus remain readable on 1440p and 4K displays.
[[nodiscard]] double automaticUiScale(const UiScaleMetrics& metrics) noexcept;

// Resolves a preference ("auto" when empty) to the scale applied to ImGui.
[[nodiscard]] double resolveUiScale(std::optional<double> preference,
                                    const UiScaleMetrics& metrics) noexcept;

// Parses "auto" (returns nullopt) or a finite number in [minimumUiScale, maximumUiScale]. A
// trailing '%' accepts percentages such as "150%".
[[nodiscard]] std::optional<double> parseUiScale(std::string_view value);

} // namespace openbus::core
