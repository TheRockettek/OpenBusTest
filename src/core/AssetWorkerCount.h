#pragma once

#include "core/Environment.h"

#include <algorithm>
#include <charconv>
#include <cstddef>
#include <string_view>
#include <thread>

namespace openbus {

inline std::size_t assetWorkerCountFromEnvironment() {
    const std::size_t hardwareWorkers =
        std::max<std::size_t>(1, std::thread::hardware_concurrency());
    const std::size_t defaultWorkers = std::min<std::size_t>(4, hardwareWorkers);
    const char* configuredWorkers = getEnvironment("OPENBUS_ASSET_WORKERS");
    if (configuredWorkers == nullptr || *configuredWorkers == '\0') {
        configuredWorkers = getEnvironment("OPENBUS_OBJ_WORKERS");
        if (configuredWorkers == nullptr || *configuredWorkers == '\0') {
            return defaultWorkers;
        }
    }

    const std::string_view value(configuredWorkers);
    std::size_t requestedWorkers = 0;
    const auto parsed =
        std::from_chars(value.data(), value.data() + value.size(), requestedWorkers);
    if (parsed.ec != std::errc() || parsed.ptr != value.data() + value.size() ||
        requestedWorkers == 0) {
        return defaultWorkers;
    }
    return std::clamp(requestedWorkers, std::size_t{1}, hardwareWorkers);
}

} // namespace openbus
