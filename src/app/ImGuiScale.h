#pragma once

#include <imgui.h>

#include <algorithm>
#include <cstddef>

namespace openbus::ui {

// Font size, in logical pixels, of the interface at 100% scale.
inline constexpr float baseFontSize = 15.0F;

const unsigned char* embeddedUiFontData() noexcept;
std::size_t embeddedUiFontSize() noexcept;

namespace detail {
inline float& currentScale() noexcept {
    static float scale = 1.0F;
    return scale;
}
} // namespace detail

// Interface scale of the ImGui frame being built (1 when no scaled layer is active).
[[nodiscard]] inline float scale() noexcept {
    return detail::currentScale();
}

inline void setScale(float value) noexcept {
    detail::currentScale() = value;
}

// Converts a size authored for 100% scale into the current interface's logical pixels.
[[nodiscard]] inline float px(float value) noexcept {
    return value * scale();
}

[[nodiscard]] inline ImVec2 px(float x, float y) noexcept {
    return {px(x), px(y)};
}

[[nodiscard]] inline ImVec2 px(ImVec2 value) noexcept {
    return px(value.x, value.y);
}

// Scales a window size authored for 100% and keeps it within the main viewport's work area so
// large interface scales on small windows do not push controls off-screen.
[[nodiscard]] inline ImVec2 windowSize(float width, float height) {
    const ImVec2 work = ImGui::GetMainViewport()->WorkSize;
    const auto fit = [](float wanted, float available) {
        return available > 0.0F ? std::min(wanted, std::max(1.0F, available * 0.95F)) : wanted;
    };
    return {fit(px(width), work.x), fit(px(height), work.y)};
}

} // namespace openbus::ui
