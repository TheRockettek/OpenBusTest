#include "core/UiScale.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <stdexcept>
#include <string>
#include <system_error>

namespace openbus::core {
namespace {

constexpr double referenceLogicalHeight = 1080.0;

double sanitized(float value) noexcept {
    return std::isfinite(value) && value > 0.0F ? static_cast<double>(value) : 1.0;
}

} // namespace

double uiFramebufferScale(const UiScaleMetrics& metrics) noexcept {
    if (metrics.windowWidth <= 0 || metrics.windowHeight <= 0 || metrics.framebufferWidth <= 0 ||
        metrics.framebufferHeight <= 0) {
        return 1.0;
    }
    const double x = static_cast<double>(metrics.framebufferWidth) / metrics.windowWidth;
    const double y = static_cast<double>(metrics.framebufferHeight) / metrics.windowHeight;
    return std::clamp(std::max(x, y), 1.0, 4.0);
}

double automaticUiScale(const UiScaleMetrics& metrics) noexcept {
    // Platforms that already report logical coordinates (macOS, scaled Wayland) fold the
    // desktop scale into the framebuffer scale, so only the remainder applies to UI units.
    const double contentScale =
        std::max(sanitized(metrics.contentScaleX), sanitized(metrics.contentScaleY));
    const double dpiScale = std::round(contentScale / uiFramebufferScale(metrics) * 20.0) / 20.0;
    if (dpiScale > 1.0) {
        return std::clamp(dpiScale, minimumUiScale, maximumUiScale);
    }
    if (metrics.windowHeight <= 0) {
        return 1.0;
    }
    const double heightScale =
        std::floor(metrics.windowHeight / referenceLogicalHeight * 4.0) / 4.0;
    return std::clamp(std::max(heightScale, 1.0), minimumUiScale, maximumUiScale);
}

double resolveUiScale(std::optional<double> preference, const UiScaleMetrics& metrics) noexcept {
    if (preference.has_value() && std::isfinite(*preference)) {
        return std::clamp(*preference, minimumUiScale, maximumUiScale);
    }
    return automaticUiScale(metrics);
}

std::optional<double> parseUiScale(std::string_view value) {
    if (value == "auto") {
        return std::nullopt;
    }
    const bool percent = !value.empty() && value.back() == '%';
    if (percent) {
        value.remove_suffix(1);
    }
    double number = 0.0;
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), number);
    if (value.empty() || parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
        !std::isfinite(number)) {
        throw std::invalid_argument("UI scale must be 'auto' or a number from 0.5 to 3.0");
    }
    if (percent) {
        number /= 100.0;
    }
    if (number < minimumUiScale || number > maximumUiScale) {
        throw std::invalid_argument("UI scale must be 'auto' or a number from 0.5 to 3.0");
    }
    return number;
}

} // namespace openbus::core
