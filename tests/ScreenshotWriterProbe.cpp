#include "ProbeTempDirectory.h"
#include "assets/ScreenshotWriter.h"
#include "assets/TextureLoader.h"

#include <array>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <span>
#include <stdexcept>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void checkImage(const std::filesystem::path& path, const std::vector<std::uint8_t>& expected) {
    openbus::rendering::Image image;
    require(openbus::rendering::TextureLoader::readImage(path, image),
            "The screenshot PNG could not be decoded");
    require(image.width == 2 && image.height == 2 && image.rgba == expected,
            "The screenshot PNG pixel order or RGBA channels changed");
}

void checkWriteAndFlip(const std::filesystem::path& root) {
    constexpr std::array<std::uint8_t, 24> pixels = {
        255, 0,   0,   255, 0,   255, 0,   255, 91, 92, 93, 94,
        0,   0,   255, 255, 255, 255, 255, 255, 81, 82, 83, 84,
    };
    const std::vector<std::uint8_t> topDown = {
        255, 0,   0,   255, 0,   255, 0,   255, 0,   0,   255, 255, 255, 255, 255, 255,
    };
    const std::vector<std::uint8_t> bottomUp = {
        0,   0,   255, 255, 255, 255, 255, 255, 255, 0,   0,   255, 0,   255, 0,   255,
    };

    const auto normalPath = root / "normal.png";
    require(openbus::rendering::saveRgbaPng(normalPath, 2, 2, pixels, 12),
            "Writing a padded-row PNG failed");
    checkImage(normalPath, topDown);

    const auto flippedPath = root / "flipped.png";
    require(openbus::rendering::saveRgbaPng(flippedPath, 2, 2, pixels, 12, true),
            "Writing a vertically flipped PNG failed");
    checkImage(flippedPath, bottomUp);
}

void checkInvalidInputs(const std::filesystem::path& root) {
    constexpr std::array<std::uint8_t, 16> pixels = {};
    const auto invalidPath = root / "invalid.png";
    const auto pixelSpan = std::span<const std::uint8_t>(pixels);

    require(!openbus::rendering::saveRgbaPng(invalidPath, 0, 2, pixelSpan, 8),
            "A zero-width image was accepted");
    require(!openbus::rendering::saveRgbaPng(invalidPath, 2, -1, pixelSpan, 8),
            "A negative-height image was accepted");
    require(!openbus::rendering::saveRgbaPng(invalidPath, 2, 2, pixelSpan.first(15), 8),
            "An undersized pixel buffer was accepted");
    require(!openbus::rendering::saveRgbaPng(invalidPath, 2, 2, pixelSpan, 7),
            "A row stride smaller than the RGBA row was accepted");
    require(!std::filesystem::exists(invalidPath),
            "Invalid image input created a PNG file");
}

} // namespace

int main() {
    const auto root = openbus::probe::makeProbeDirectory("openbus_screenshot_writer_probe", false);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() { openbus::probe::removeProbeDirectory(path); }
    } cleanup{root};

    try {
        checkWriteAndFlip(root);
        checkInvalidInputs(root);
    } catch (const std::exception& error) {
        std::cerr << "Screenshot writer probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
