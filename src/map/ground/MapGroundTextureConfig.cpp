#include "map/MapConfigLoader.h"
#include "map/MapConfigLoaderInternal.h"

#include "core/Utf8Path.h"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <cmath>
#include <limits>
#include <system_error>
#include <stdexcept>
#include <string_view>

namespace openbus::map::detail {

MapGroundTextureSidecarsByTile
discoverGroundTextureSidecars(const std::filesystem::path& mapDirectory,
                              std::error_code* discoveryError,
                              std::vector<MapGroundTextureSidecarIssue>* nonRegularSidecars) {
    MapGroundTextureSidecarsByTile sidecarsByTile;
    if (discoveryError) {
        discoveryError->clear();
    }
    if (nonRegularSidecars) {
        nonRegularSidecars->clear();
    }
    const std::filesystem::path sidecarDirectory = mapDirectory / "texture" / "map";
    std::error_code error;
    const bool sidecarDirectoryExists = std::filesystem::exists(sidecarDirectory, error);
    if (error) {
        if (discoveryError && error != std::errc::no_such_file_or_directory) {
            *discoveryError = error;
        }
        return sidecarsByTile;
    }
    if (!sidecarDirectoryExists) {
        return sidecarsByTile;
    }
    const bool isDirectory = std::filesystem::is_directory(sidecarDirectory, error);
    if (error) {
        if (discoveryError) {
            *discoveryError = error;
        }
        return sidecarsByTile;
    }
    if (!isDirectory) {
        if (discoveryError) {
            *discoveryError = std::make_error_code(std::errc::not_a_directory);
        }
        return sidecarsByTile;
    }

    std::filesystem::directory_iterator iterator(sidecarDirectory, error);
    if (error) {
        if (discoveryError) {
            *discoveryError = error;
        }
        return sidecarsByTile;
    }
    const std::filesystem::directory_iterator end;
    for (; iterator != end; iterator.increment(error)) {
        if (error) {
            break;
        }
        const std::string candidate = pathToUtf8(iterator->path().filename());
        constexpr std::string_view extension = ".dds";
        if (!candidate.starts_with("tile_") || !candidate.ends_with(extension)) {
            continue;
        }
        const std::string stem = candidate.substr(0, candidate.size() - extension.size());
        const std::size_t separator = stem.rfind('.');
        if (separator == std::string::npos) {
            continue;
        }
        const std::string tileFilename = stem.substr(0, separator);
        const std::string suffix = stem.substr(separator + 1);
        if (!tileFilename.ends_with(".map")) {
            continue;
        }
        std::error_code statusError;
        const bool regularFile = iterator->is_regular_file(statusError);
        if (statusError) {
            if (discoveryError && statusError != std::errc::no_such_file_or_directory &&
                statusError != std::errc::not_a_directory) {
                *discoveryError = statusError;
            }
            continue;
        }
        if (!regularFile) {
            if (nonRegularSidecars) {
                nonRegularSidecars->push_back(
                    {lowerAscii(tileFilename), iterator->path(),
                     "Ground-texture sidecar path exists but is not a regular file"});
            }
            continue;
        }
        if (suffix.empty()) {
            if (nonRegularSidecars) {
                nonRegularSidecars->push_back({lowerAscii(tileFilename), iterator->path(),
                                               "Ground-texture sidecar suffix is empty"});
            }
            continue;
        }
        if (!std::all_of(suffix.begin(), suffix.end(),
                         [](unsigned char value) { return std::isdigit(value) != 0; })) {
            if (nonRegularSidecars) {
                nonRegularSidecars->push_back({lowerAscii(tileFilename), iterator->path(),
                                               "Ground-texture sidecar suffix is not numeric"});
            }
            continue;
        }
        sidecarsByTile[lowerAscii(tileFilename)].push_back({suffix, iterator->path()});
    }
    if (error && discoveryError) {
        *discoveryError = error;
    }
    for (auto& [tileFilename, sidecars] : sidecarsByTile) {
        static_cast<void>(tileFilename);
        std::sort(sidecars.begin(), sidecars.end(),
                  [](const MapGroundTextureSidecar& left, const MapGroundTextureSidecar& right) {
                      return left.ordinalSuffix < right.ordinalSuffix;
                  });
    }
    return sidecarsByTile;
}

} // namespace openbus::map::detail

namespace openbus::map {
using detail::parseInteger;
using detail::trim;

std::size_t selectMapGroundTextureIndex(const MapDefinition& map, std::string_view selector) {
    if (map.groundTextures.empty()) {
        throw std::runtime_error("Map has no [groundtex] records");
    }
    const std::string requested = trim(selector);
    if (requested.empty()) {
        return 0;
    }
    int index = 0;
    if (!parseInteger(requested, index) || index < 0 ||
        static_cast<std::size_t>(index) >= map.groundTextures.size()) {
        throw std::runtime_error("Map ground-texture preview index is outside the [groundtex] "
                                 "list: " +
                                 requested);
    }
    return static_cast<std::size_t>(index);
}

std::optional<std::size_t>
resolveMapGroundTextureSidecarIndex(std::string_view ordinalSuffix,
                                    std::size_t groundTextureCount) noexcept {
    if (ordinalSuffix.empty() || groundTextureCount == 0) {
        return std::nullopt;
    }
    std::size_t index = 0;
    const auto parsed =
        std::from_chars(ordinalSuffix.data(), ordinalSuffix.data() + ordinalSuffix.size(), index);
    if (parsed.ec != std::errc{} || parsed.ptr != ordinalSuffix.data() + ordinalSuffix.size() ||
        index > groundTextureCount || (index == groundTextureCount && groundTextureCount < 2)) {
        return std::nullopt;
    }
    // Suffixes are zero-based [groundtex] indices, including a base-layer mask
    // (e.g. HK West Kowloon). Keep that layer in the normal ordered blend stack.
    // Some maps also emit the terminal suffix N for their final record N-1.
    return index == groundTextureCount ? groundTextureCount - 1 : index;
}

MapGroundTextureTiling
mapGroundTextureTiling(const GroundTextureDefinition& groundTexture) noexcept {
    const auto parseRepeatCount = [](const std::string& text) {
        if (text.empty()) {
            return 1.0;
        }
        const char* begin = text.data();
        const char* end = begin + text.size();
        if (*begin == '+') {
            ++begin;
        }
        double value = 0.0;
        const auto parsed = std::from_chars(begin, end, value);
        if (begin == end || parsed.ec != std::errc{} || parsed.ptr != end ||
            !std::isfinite(value) || value <= 0.0 ||
            value > static_cast<double>((std::numeric_limits<float>::max)())) {
            return 1.0;
        }
        return value;
    };
    return {parseRepeatCount(groundTexture.parameters[1]),
            parseRepeatCount(groundTexture.parameters[2])};
}

} // namespace openbus::map
