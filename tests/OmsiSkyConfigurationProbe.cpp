#include "assets/TextureLoader.h"
#include "config/OmsiSkyConfigurationLoader.h"
#include "core/AssetPath.h"
#include "render/SkyTextureStages.h"

#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool near(double actual, double expected) {
    return std::abs(actual - expected) < 1.0e-9;
}

void requireWeights(const std::array<double, 3>& actual, const std::array<double, 3>& expected,
                    const char* message) {
    for (std::size_t index = 0; index < actual.size(); ++index) {
        if (!near(actual[index], expected[index])) {
            throw std::runtime_error(message);
        }
    }
    require(near(actual[0] + actual[1] + actual[2], 1.0),
            "sky stage weights must sum to one");
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 3) {
        std::cerr << "Expected the OMSI sky configuration fixture root and optional install root\n";
        return 2;
    }

    try {
        const std::filesystem::path fixtureRoot(argv[1]);
        const auto configuration =
            openbus::config::loadOmsiSkyConfiguration(fixtureRoot / "envir.cfg");
        require(configuration.texturePaths ==
                    std::array<std::string, 3>{"Texture\\day.bmp", "Texture\\twilight.bmp",
                                               "Texture\\night.bmp"},
                "sky texture order must be retained");
        require(near(configuration.twilightStartDegrees, -18.0) &&
                    near(configuration.twilightEndDegrees, 10.0),
                "twilight limits must be parsed as sun-elevation angles");

        using openbus::rendering::skyTextureStageWeights;
        requireWeights(skyTextureStageWeights(-90.0, -18.0, 10.0), {0.0, 0.0, 1.0},
                       "night stage must be selected below twilight start");
        requireWeights(skyTextureStageWeights(-9.0, -18.0, 10.0), {0.0, 0.5, 0.5},
                       "negative twilight must blend night and twilight");
        requireWeights(skyTextureStageWeights(0.0, -18.0, 10.0), {0.0, 1.0, 0.0},
                       "zero altitude must select the twilight stage");
        requireWeights(skyTextureStageWeights(5.0, -18.0, 10.0), {0.5, 0.5, 0.0},
                       "positive twilight must blend twilight and day");
        requireWeights(skyTextureStageWeights(90.0, -18.0, 10.0), {1.0, 0.0, 0.0},
                       "day stage must be selected above twilight end");

        bool rejectedInvalidConfig = false;
        try {
            static_cast<void>(
                openbus::config::loadOmsiSkyConfiguration(fixtureRoot / "invalid_envir.cfg"));
        } catch (const std::runtime_error&) {
            rejectedInvalidConfig = true;
        }
        require(rejectedInvalidConfig, "malformed native sky configuration must be rejected");

        bool rejectedInvalidWeights = false;
        try {
            static_cast<void>(skyTextureStageWeights(0.0, 1.0, 10.0));
        } catch (const std::invalid_argument&) {
            rejectedInvalidWeights = true;
        }
        require(rejectedInvalidWeights, "invalid twilight bounds must be rejected");

        if (argc == 3) {
            const std::filesystem::path omsiRoot(argv[2]);
            const auto installed =
                openbus::config::loadOmsiSkyConfiguration(omsiRoot / "envir.cfg");
            require(!installed.texturePaths[0].empty() && !installed.texturePaths[1].empty() &&
                        !installed.texturePaths[2].empty() &&
                        installed.twilightStartDegrees < 0.0 &&
                        installed.twilightEndDegrees > 0.0,
                    "installed OMSI envir.cfg should provide three paths and valid bounds");
            for (const std::string& texturePath : installed.texturePaths) {
                const std::filesystem::path resolved =
                    openbus::assets::findMapEnvironmentTexture(fixtureRoot, omsiRoot, texturePath);
                require(!resolved.empty(), "installed sky texture path should resolve");
                openbus::rendering::Image image;
                require(openbus::rendering::TextureLoader::readImage(resolved, image) &&
                            image.width > 0 && image.height > 0,
                        "installed sky texture should decode to a usable image");
            }
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
