#include "core/MetarNoaaCache.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

class TemporaryDirectory {
  public:
    TemporaryDirectory() {
        const auto id = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
                ("openbus_metar_cache_probe_" + std::to_string(id));
    }

    ~TemporaryDirectory() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }

    const std::filesystem::path& path() const {
        return path_;
    }

  private:
    std::filesystem::path path_;
};

bool check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
    }
    return condition;
}

} // namespace

int main() {
    using namespace std::chrono;
    using namespace openbus;

    const sys_time<minutes> now = sys_days{year{2026} / 11 / 6} + hours{20} + minutes{5};
    const std::string body = "2026/11/06 19:51\r\n"
                             "KJFK 061951Z 34008KT 10SM BKN060 OVC120 18/16 A2979 RMK AO2\r\n";
    TemporaryDirectory temporary;
    NoaaMetarCache cache(temporary.path());
    int fetches = 0;
    const auto online = cache.getOrFetch("kjfk", now, [&](std::string_view station) {
        ++fetches;
        if (station != "KJFK") {
            throw std::runtime_error("station was not normalized");
        }
        return body;
    });
    bool passed = check(fetches == 1 && online.observation.station == "KJFK" &&
                            std::filesystem::exists(temporary.path() / "KJFK.txt"),
                        "valid online report was not cached");

    const auto offline = cache.getOrFetch("KJFK", now, [](std::string_view) -> std::string {
        throw std::runtime_error("network unavailable");
    });
    passed &= check(offline.observation.station == "KJFK" &&
                        offline.observedAtUtc == online.observedAtUtc,
                    "fresh cached report was not used after a network failure");

    bool staleRejected = false;
    try {
        static_cast<void>(
            cache.getOrFetch("KJFK", now + hours{3}, [](std::string_view) -> std::string {
                throw std::runtime_error("network unavailable");
            }));
    } catch (const std::runtime_error& error) {
        const std::string message = error.what();
        staleRejected = message.find("older than two hours") != std::string::npos &&
                        message.find("network unavailable") != std::string::npos;
    }
    passed &= check(staleRejected, "stale cached report bypassed freshness validation");

    TemporaryDirectory invalidTemporary;
    NoaaMetarCache invalidCache(invalidTemporary.path());
    bool invalidWasNotCached = false;
    try {
        static_cast<void>(
            invalidCache.getOrFetch("KSEA", now, [&](std::string_view) { return body; }));
    } catch (const std::runtime_error& error) {
        invalidWasNotCached =
            std::string_view(error.what()).find("station does not match") != std::string_view::npos;
    }
    passed &=
        check(invalidWasNotCached && !std::filesystem::exists(invalidTemporary.path() / "KSEA.txt"),
              "invalid online report was cached or accepted");

    TemporaryDirectory writeFailureTemporary;
    const auto nonDirectory = writeFailureTemporary.path() / "not-a-directory";
    {
        std::ofstream output(nonDirectory);
        output << "block cache directory creation";
    }
    NoaaMetarCache unwritableCache(nonDirectory);
    const auto appliedWithoutCache =
        unwritableCache.getOrFetch("KJFK", now, [&](std::string_view) { return body; });
    passed &= check(appliedWithoutCache.observation.station == "KJFK",
                    "cache write failure prevented a valid online report from applying");
    return passed ? 0 : 1;
}
