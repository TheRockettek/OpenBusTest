#pragma once

#include <filesystem>

namespace openbus::app::startup {

std::filesystem::path captureDirectoryFromEnvironment();
std::filesystem::path gameControlCaptureRootFromEnvironment();
bool booleanEnvironmentValue(const char* name, bool fallback);
int positiveEnvironmentInt(const char* name, int fallback, int maximum);
int nonnegativeEnvironmentInt(const char* name, int fallback, int maximum);
double nonnegativeEnvironmentDouble(const char* name, double fallback, double maximum);

} // namespace openbus::app::startup
