#pragma once

#include "core/MetarNoaa.h"

#include <chrono>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>

namespace openbus {

class NoaaMetarCache {
  public:
    using Fetch = std::function<std::string(std::string_view)>;

    explicit NoaaMetarCache(std::filesystem::path directory);

    NoaaMetarReport getOrFetch(std::string_view station, std::chrono::system_clock::time_point now,
                               const Fetch& fetch) const;

  private:
    std::filesystem::path directory_;
};

std::filesystem::path defaultNoaaMetarCacheDirectory();
NoaaMetarReport fetchNoaaMetarReport(std::string_view station);

} // namespace openbus
