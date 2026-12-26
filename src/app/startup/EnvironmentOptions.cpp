#include "app/startup/EnvironmentOptions.h"

#include "core/Environment.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace openbus::app::startup {

std::filesystem::path captureDirectoryFromEnvironment() {
    const std::string configuredDirectory = environmentValue("OPENBUS_CAPTURE_DIR");
    const std::filesystem::path directory = configuredDirectory.empty()
                                                ? std::filesystem::path("screenshots")
                                                : openbus::pathFromUtf8(configuredDirectory);
    return std::filesystem::absolute(directory).lexically_normal();
}

std::filesystem::path gameControlCaptureRootFromEnvironment() {
    const std::string configuredDirectory = environmentValue("OPENBUS_CONTROL_CAPTURE_DIR");
    const std::filesystem::path directory = configuredDirectory.empty()
                                                ? std::filesystem::path("control-captures")
                                                : openbus::pathFromUtf8(configuredDirectory);
    return std::filesystem::absolute(directory).lexically_normal();
}

bool booleanEnvironmentValue(const char* name, bool fallback) {
    std::string value = environmentValue(name);
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    if (value.empty()) {
        return fallback;
    }
    if (value == "1" || value == "true" || value == "yes" || value == "on") {
        return true;
    }
    if (value == "0" || value == "false" || value == "no" || value == "off") {
        return false;
    }
    throw std::runtime_error(std::string(name) +
                             " must be one of 1/0, true/false, yes/no, or on/off");
}

int positiveEnvironmentInt(const char* name, int fallback, int maximum) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr || *value == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const long parsed = std::strtol(value, &end, 10);
    if (end == value || *end != '\0' || parsed <= 0) {
        return fallback;
    }
    return static_cast<int>(std::min(parsed, static_cast<long>(maximum)));
}

int nonnegativeEnvironmentInt(const char* name, int fallback, int maximum) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr || *value == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const long parsed = std::strtol(value, &end, 10);
    if (end == value || *end != '\0' || parsed < 0) {
        return fallback;
    }
    return static_cast<int>(std::min(parsed, static_cast<long>(maximum)));
}

double nonnegativeEnvironmentDouble(const char* name, double fallback, double maximum) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr || *value == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const double parsed = std::strtod(value, &end);
    if (end == value || *end != '\0' || !std::isfinite(parsed) || parsed < 0.0) {
        return fallback;
    }
    return std::min(parsed, maximum);
}

} // namespace openbus::app::startup
