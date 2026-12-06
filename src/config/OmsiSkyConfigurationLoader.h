#pragma once

#include <array>
#include <filesystem>
#include <string>

namespace openbus::config {

struct OmsiSkyConfiguration {
    std::array<std::string, 3> texturePaths;
    double twilightStartDegrees = 0.0;
    double twilightEndDegrees = 0.0;
};

// Reads the three ordered sky texture paths and twilight elevation bounds from envir.cfg.
OmsiSkyConfiguration loadOmsiSkyConfiguration(const std::filesystem::path& path);

} // namespace openbus::config
