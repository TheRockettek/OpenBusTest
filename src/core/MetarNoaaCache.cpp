#include "core/MetarNoaaCache.h"

#include "core/Environment.h"
#include "core/Logger.h"

#include <atomic>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace openbus {
namespace {

constexpr std::size_t MaximumCachedReportBytes = 8192;

void validateApplicableReport(const NoaaMetarReport& report) {
    validateWeatherState(weatherFromMetar(report.observation));
}

std::filesystem::path cacheFile(const std::filesystem::path& directory,
                                const std::string& station) {
    return directory / (station + ".txt");
}

std::optional<std::string> readCachedReport(const std::filesystem::path& path) {
    std::error_code error;
    const bool exists = std::filesystem::exists(path, error);
    if (error) {
        throw std::runtime_error("could not inspect cached report: " + error.message());
    }
    if (!exists) {
        return std::nullopt;
    }

    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("could not open cached report " + path.string());
    }
    std::string body;
    char buffer[2048];
    while (input) {
        input.read(buffer, sizeof(buffer));
        const std::streamsize received = input.gcount();
        if (received > 0) {
            const auto bytes = static_cast<std::size_t>(received);
            if (bytes > MaximumCachedReportBytes - body.size()) {
                throw std::runtime_error("cached report exceeds 8192 bytes");
            }
            body.append(buffer, bytes);
        }
    }
    if (input.bad()) {
        throw std::runtime_error("could not read cached report " + path.string());
    }
    return body;
}

void replaceCachedReport(const std::filesystem::path& temporary,
                         const std::filesystem::path& destination) {
#ifdef _WIN32
    if (!MoveFileExW(temporary.c_str(), destination.c_str(),
                     MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "could not replace cached report");
    }
#else
    std::error_code error;
    std::filesystem::rename(temporary, destination, error);
    if (error) {
        throw std::system_error(error, "could not replace cached report");
    }
#endif
}

void writeCachedReport(const std::filesystem::path& directory, const std::string& station,
                       std::string_view body) {
    if (body.size() > MaximumCachedReportBytes) {
        throw std::runtime_error("NOAA METAR response exceeds 8192 bytes");
    }
    std::error_code error;
    std::filesystem::create_directories(directory, error);
    if (error) {
        throw std::system_error(error, "could not create METAR cache directory");
    }

    static std::atomic<std::uint64_t> nextTemporaryId{0};
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto threadId = std::hash<std::thread::id>{}(std::this_thread::get_id());
    const auto temporaryId = nextTemporaryId.fetch_add(1, std::memory_order_relaxed);
    const std::filesystem::path destination = cacheFile(directory, station);
    const std::filesystem::path temporary =
        directory / (station + ".tmp-" + std::to_string(timestamp) + "-" +
                     std::to_string(threadId) + "-" + std::to_string(temporaryId));

    try {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        if (!output) {
            throw std::runtime_error("could not create temporary METAR cache file " +
                                     temporary.string());
        }
        output.write(body.data(), static_cast<std::streamsize>(body.size()));
        output.flush();
        if (!output) {
            throw std::runtime_error("could not write temporary METAR cache file " +
                                     temporary.string());
        }
        output.close();
        if (!output) {
            throw std::runtime_error("could not close temporary METAR cache file " +
                                     temporary.string());
        }
        replaceCachedReport(temporary, destination);
    } catch (...) {
        std::filesystem::remove(temporary, error);
        throw;
    }
}

NoaaMetarReport parseAndValidate(std::string_view station, std::string_view body,
                                 std::chrono::system_clock::time_point now) {
    NoaaMetarReport report = parseNoaaMetar(station, body, now);
    validateApplicableReport(report);
    return report;
}

} // namespace

NoaaMetarCache::NoaaMetarCache(std::filesystem::path directory) : directory_(std::move(directory)) {
    if (directory_.empty()) {
        throw std::invalid_argument("METAR cache directory must not be empty");
    }
}

NoaaMetarReport NoaaMetarCache::getOrFetch(std::string_view station,
                                           std::chrono::system_clock::time_point now,
                                           const Fetch& fetch) const {
    const std::string normalized = noaaMetarStation(station);
    if (!fetch) {
        throw std::invalid_argument("METAR fetch callback must not be empty");
    }

    std::string fetchError;
    try {
        const std::string body = fetch(normalized);
        NoaaMetarReport report = parseAndValidate(normalized, body, now);
        try {
            writeCachedReport(directory_, normalized, body);
        } catch (const std::exception& error) {
            gameLog.Warning("NOAA METAR " + normalized +
                            " was applied, but its cache could not be updated: " + error.what());
        }
        return report;
    } catch (const std::exception& error) {
        fetchError = error.what();
    }

    try {
        const auto body = readCachedReport(cacheFile(directory_, normalized));
        if (!body) {
            throw std::runtime_error("no cached report exists");
        }
        NoaaMetarReport report = parseNoaaMetar(normalized, *body, now);
        validateApplicableReport(report);
        gameLog.Warning("NOAA METAR " + normalized + " network fetch failed (" + fetchError +
                        "); using its cached report within the two-hour freshness limit");
        return report;
    } catch (const std::exception& error) {
        throw std::runtime_error("NOAA METAR " + normalized + " request failed: " + fetchError +
                                 "; cached fallback failed: " + error.what());
    }
}

std::filesystem::path defaultNoaaMetarCacheDirectory() {
    const std::string configured = environmentValue("OPENBUS_METAR_CACHE_DIR");
    if (!configured.empty()) {
        return std::filesystem::path(configured);
    }
#ifdef _WIN32
    const std::string localAppData = environmentValue("LOCALAPPDATA");
    if (localAppData.empty()) {
        throw std::runtime_error(
            "LOCALAPPDATA is not set; configure OPENBUS_METAR_CACHE_DIR for offline METAR cache");
    }
    return std::filesystem::path(localAppData) / "OpenBus" / "Cache" / "METAR";
#elif defined(__APPLE__)
    const std::string home = environmentValue("HOME");
    if (home.empty()) {
        throw std::runtime_error(
            "HOME is not set; configure OPENBUS_METAR_CACHE_DIR for offline METAR cache");
    }
    return std::filesystem::path(home) / "Library" / "Caches" / "OpenBus" / "METAR";
#else
    const std::string xdgCache = environmentValue("XDG_CACHE_HOME");
    if (!xdgCache.empty()) {
        return std::filesystem::path(xdgCache) / "openbus" / "metar";
    }
    const std::string home = environmentValue("HOME");
    if (home.empty()) {
        throw std::runtime_error(
            "HOME is not set; configure OPENBUS_METAR_CACHE_DIR for offline METAR cache");
    }
    return std::filesystem::path(home) / ".cache" / "openbus" / "metar";
#endif
}

NoaaMetarReport fetchNoaaMetarReport(std::string_view station) {
    const std::string normalized = noaaMetarStation(station);
    const auto now = std::chrono::system_clock::now();
    const NoaaMetarCache::Fetch fetch = [](std::string_view code) { return fetchNoaaMetar(code); };
    std::filesystem::path cacheDirectory;
    try {
        cacheDirectory = defaultNoaaMetarCacheDirectory();
    } catch (const std::runtime_error& error) {
        gameLog.Warning("NOAA METAR cache is unavailable: " + std::string(error.what()));
        return parseAndValidate(normalized, fetch(normalized), now);
    }
    return NoaaMetarCache(std::move(cacheDirectory)).getOrFetch(normalized, now, fetch);
}

} // namespace openbus
