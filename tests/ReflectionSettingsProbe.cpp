#include "render/ReflectionSettings.h"
#include "render/ReflectionTextureIndex.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>

namespace {

bool setEnvironment(const char* name, const std::string& value) {
#ifdef _WIN32
    return _putenv_s(name, value.c_str()) == 0;
#else
    return value.empty() ? unsetenv(name) == 0 : setenv(name, value.c_str(), 1) == 0;
#endif
}

bool setTransparency(const std::string& value) {
#ifdef _WIN32
    return _putenv_s("OPENBUS_REFLECTION_TRANSPARENT", value.c_str()) == 0;
#else
    return value.empty() ? unsetenv("OPENBUS_REFLECTION_TRANSPARENT") == 0
                         : setenv("OPENBUS_REFLECTION_TRANSPARENT", value.c_str(), 1) == 0;
#endif
}

bool setAmbientFloor(const std::string& value) {
#ifdef _WIN32
    return _putenv_s("OPENBUS_REFLECTION_AMBIENT_FLOOR", value.c_str()) == 0;
#else
    return value.empty() ? unsetenv("OPENBUS_REFLECTION_AMBIENT_FLOOR") == 0
                         : setenv("OPENBUS_REFLECTION_AMBIENT_FLOOR", value.c_str(), 1) == 0;
#endif
}

int runAmbientFloorProbe(const std::string& configuredValue, const std::string& expectedValue) {
    const bool unset = configuredValue == "unset";
    if (!setAmbientFloor(unset ? "" : configuredValue)) {
        std::cerr << "Could not configure reflection ambient floor environment\n";
        return 1;
    }

    const float expected = std::stof(expectedValue);
    const float actual = openbus::rendering::configuredReflectionAmbientFloor();
    if (std::abs(actual - expected) > 1.0e-6F) {
        std::cerr << "Unexpected reflection ambient floor for " << configuredValue << '\n';
        return 1;
    }

    const std::string changedValue = actual == 0.0F ? "1" : "0";
    if (!setAmbientFloor(changedValue) ||
        openbus::rendering::configuredReflectionAmbientFloor() != actual) {
        std::cerr << "Reflection ambient floor was not cached after its initial lookup\n";
        return 1;
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "overrides") {
        const std::string mode = argv[2];
        if (mode != "valid" && mode != "invalid" && mode != "unset") {
            std::cerr << "Unknown reflection override probe mode: " << mode << '\n';
            return 1;
        }
        const bool valid = mode == "valid";
        const bool invalid = mode == "invalid";
        if (!setEnvironment("OPENBUS_REFLECTION_SIZE", valid ? "512" : invalid ? "768" : "") ||
            !setEnvironment("OPENBUS_REFLECTION_INTERVAL", valid ? "3" : invalid ? "0" : "") ||
            !setEnvironment("OPENBUS_REFLECTION_MAX_FPS", valid ? "0" : invalid ? "nan" : "") ||
            !setEnvironment("OPENBUS_REFLECTION_ADAPTIVE", valid ? "off" : invalid ? "bad" : "")) {
            std::cerr << "Could not configure reflection overrides\n";
            return 1;
        }
        if (openbus::rendering::configuredReflectionSize(1024) != (valid ? 512 : 1024) ||
            openbus::rendering::configuredReflectionInterval(2) != (valid ? 3 : 2) ||
            openbus::rendering::configuredReflectionMaxFps(60.0) != (valid ? 0.0 : 60.0) ||
            openbus::rendering::configuredAdaptiveReflectionQuality(true) != !valid ||
            openbus::rendering::reflectionSizeOverride().has_value() != valid ||
            openbus::rendering::reflectionIntervalOverride().has_value() != valid ||
            openbus::rendering::reflectionMaxFpsOverride().has_value() != valid ||
            openbus::rendering::adaptiveReflectionQualityOverride().has_value() != valid ||
            openbus::rendering::configuredReflectionSize(256) != (valid ? 512 : 256)) {
            std::cerr << "Reflection environment overrides did not match their expected values\n";
            return 1;
        }
        return 0;
    }
    if (argc == 4 && std::string(argv[1]) == "ambient") {
        return runAmbientFloorProbe(argv[2], argv[3]);
    }
    if (argc != 2) {
        std::cerr << "Expected default, enabled, disabled, or ambient <value> <expected>\n";
        return 1;
    }
    const std::string mode = argv[1];
    if (mode != "default" && mode != "enabled" && mode != "disabled") {
        std::cerr << "Unknown reflection settings probe mode: " << mode << '\n';
        return 1;
    }
    const bool expected = mode != "disabled";
    for (const auto& [name, index] : {
             std::pair{"plain_texture.dds", -1},
             std::pair{"directory/reflexion12.dds", 12},
             std::pair{"directory/REFLEXION0002.PNG", 2},
             std::pair{"reflexion+7.dds", 7},
             std::pair{"reflexion12extra.dds", 12},
             std::pair{"prefixreflexion3.dds", -1},
             std::pair{"reflexion/name.dds", -1},
             std::pair{"reflexion.dds", -1},
             std::pair{"reflexion-1.dds", -1},
             std::pair{"reflexionxyz.dds", -1},
         }) {
        if (openbus::rendering::reflectionTextureIndex(name) != index) {
            std::cerr << "Unexpected reflection texture index for " << name << '\n';
            return 1;
        }
    }
    if (!setTransparency(mode == "default" ? "" : expected ? "1" : "0")) {
        std::cerr << "Could not configure mirror transparency environment\n";
        return 1;
    }
    if (openbus::rendering::reflectionTransparentEnabled() != expected) {
        std::cerr << "Mirror transparency did not match the initial environment\n";
        return 1;
    }
    if (!setTransparency(expected ? "0" : "1")) {
        std::cerr << "Could not change mirror transparency environment\n";
        return 1;
    }
    if (openbus::rendering::reflectionTransparentEnabled() != expected) {
        std::cerr << "Mirror transparency was not cached after the first lookup\n";
        return 1;
    }
    return 0;
}
