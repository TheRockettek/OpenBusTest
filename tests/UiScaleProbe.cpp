#include "core/UiScale.h"

#include <cmath>
#include <iostream>
#include <optional>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

bool near(double a, double b) {
    return std::abs(a - b) < 1.0e-9;
}

openbus::core::UiScaleMetrics metrics(int width, int height, float contentScale,
                                      float framebufferScale = 1.0F) {
    return {width,
            height,
            static_cast<int>(width * framebufferScale),
            static_cast<int>(height * framebufferScale),
            contentScale,
            contentScale};
}

} // namespace

int main() {
    try {
        using namespace openbus::core;
        require(near(automaticUiScale(metrics(1920, 1080, 1.0F)), 1.0),
                "1080p at 100% desktop scaling must stay at 1x");
        require(near(automaticUiScale(metrics(1280, 720, 1.0F)), 1.0),
                "small windows must not shrink below 1x automatically");
        require(near(automaticUiScale(metrics(2560, 1440, 1.0F)), 1.25),
                "1440p must grow in 25% steps from the window height");
        require(near(automaticUiScale(metrics(3840, 2160, 1.0F)), 2.0),
                "4K must use 2x when the desktop is not scaled");
        require(near(automaticUiScale(metrics(3840, 2160, 1.5F)), 1.5),
                "an explicit desktop scale must take precedence over the height heuristic");
        require(near(automaticUiScale(metrics(1920, 1080, 1.25F)), 1.25),
                "Windows/X11 125% desktop scaling must be honoured");
        require(near(automaticUiScale(metrics(1512, 982, 2.0F, 2.0F)), 1.0),
                "Retina framebuffer density must not double logical UI units");
        require(near(uiFramebufferScale(metrics(1512, 982, 2.0F, 2.0F)), 2.0),
                "framebuffer density must be reported for crisp font rasterization");
        require(near(automaticUiScale(metrics(7680, 4320, 1.0F)), maximumUiScale),
                "automatic scale must be clamped");
        require(near(automaticUiScale(metrics(0, 0, std::nanf(""))), 1.0),
                "minimised or invalid metrics must fall back to 1x");

        require(near(resolveUiScale(1.75, metrics(1920, 1080, 1.0F)), 1.75),
                "manual scale must be absolute");
        require(near(resolveUiScale(std::nullopt, metrics(3840, 2160, 1.0F)), 2.0),
                "empty preference must select the automatic scale");
        require(near(resolveUiScale(10.0, metrics(1920, 1080, 1.0F)), maximumUiScale),
                "manual scale must be clamped");

        require(!parseUiScale("auto").has_value(), "auto must parse");
        require(parseUiScale("1.5") == std::optional<double>(1.5), "number must parse");
        require(parseUiScale("150%") == std::optional<double>(1.5), "percent must parse");
        for (const char* invalid : {"", "%", "0.25", "3.5", "fast", "1.5x", "nan"}) {
            bool rejected = false;
            try {
                (void)parseUiScale(invalid);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected, "invalid UI scale must be rejected");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    std::cout << "UI scale probe passed\n";
    return 0;
}
