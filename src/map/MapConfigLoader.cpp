#include "map/MapConfigLoader.h"

#include "config/ConfigurationParser.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <bit>
#include <charconv>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <unordered_map>
#include <unordered_set>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "map/MapConfigLoaderInternal.h"

namespace openbus::map {
using detail::appendUtf8;
using detail::checkedIndexToInt;
using detail::decodeActiveCodePageText;
using detail::decodeText;
using detail::parseEditorObjectNumber;
using detail::parseInteger;
using detail::parseReal;
using detail::parseSize;
using detail::pathFromUtf8;
using detail::pathWithSuffix;
using detail::readField;
using detail::readU32;
using detail::splitLines;
using detail::trim;
using openbus::pathToUtf8;

namespace detail {
using openbus::pathToUtf8;

std::filesystem::path pathFromUtf8(std::string_view value) {
    std::u8string utf8;
    utf8.reserve(value.size());
    for (const unsigned char character : value) {
        utf8.push_back(static_cast<char8_t>(character));
    }
    return std::filesystem::path(utf8);
}

std::filesystem::path pathWithSuffix(const std::filesystem::path& path, std::string_view suffix) {
    std::filesystem::path result = path;
    result += suffix;
    return result;
}

std::string trim(std::string_view value) {
    const std::size_t first = value.find_first_not_of(" \t\r\n");
    if (first == std::string_view::npos) {
        return {};
    }
    const std::size_t last = value.find_last_not_of(" \t\r\n");
    return std::string(value.substr(first, last - first + 1));
}

void appendUtf8(std::string& output, std::uint32_t codepoint) {
    if (codepoint <= 0x7fU) {
        output.push_back(static_cast<char>(codepoint));
    } else if (codepoint <= 0x7ffU) {
        output.push_back(static_cast<char>(0xc0U | (codepoint >> 6U)));
        output.push_back(static_cast<char>(0x80U | (codepoint & 0x3fU)));
    } else if (codepoint <= 0xffffU) {
        output.push_back(static_cast<char>(0xe0U | (codepoint >> 12U)));
        output.push_back(static_cast<char>(0x80U | ((codepoint >> 6U) & 0x3fU)));
        output.push_back(static_cast<char>(0x80U | (codepoint & 0x3fU)));
    } else {
        output.push_back(static_cast<char>(0xf0U | (codepoint >> 18U)));
        output.push_back(static_cast<char>(0x80U | ((codepoint >> 12U) & 0x3fU)));
        output.push_back(static_cast<char>(0x80U | ((codepoint >> 6U) & 0x3fU)));
        output.push_back(static_cast<char>(0x80U | (codepoint & 0x3fU)));
    }
}

std::string decodeActiveCodePageText(const std::string& value, const std::filesystem::path& path) {
#ifdef _WIN32
    if (value.empty()) {
        return value;
    }
    if (value.size() > static_cast<std::size_t>((std::numeric_limits<int>::max)())) {
        throw std::length_error("Map text file is too large to decode: " + pathToUtf8(path));
    }
    const int byteCount = static_cast<int>(value.size());
    if (MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, value.data(), byteCount, nullptr, 0) >
        0) {
        return value;
    }
    const int wideCount =
        MultiByteToWideChar(CP_ACP, MB_ERR_INVALID_CHARS, value.data(), byteCount, nullptr, 0);
    if (wideCount == 0) {
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "Could not decode map text file: " + pathToUtf8(path));
    }
    std::wstring wideValue(static_cast<std::size_t>(wideCount), L'\0');
    if (MultiByteToWideChar(CP_ACP, MB_ERR_INVALID_CHARS, value.data(), byteCount, wideValue.data(),
                            wideCount) == 0) {
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "Could not decode map text file: " + pathToUtf8(path));
    }
    const int utf8Count = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wideValue.data(),
                                              wideCount, nullptr, 0, nullptr, nullptr);
    if (utf8Count == 0) {
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "Could not encode map text as UTF-8: " + pathToUtf8(path));
    }
    std::string utf8Value(static_cast<std::size_t>(utf8Count), '\0');
    if (WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wideValue.data(), wideCount,
                            utf8Value.data(), utf8Count, nullptr, nullptr) == 0) {
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "Could not encode map text as UTF-8: " + pathToUtf8(path));
    }
    return utf8Value;
#else
    static_cast<void>(path);
    return value;
#endif
}

std::string decodeText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("Could not open map text file: " + pathToUtf8(path));
    }
    const std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(input)),
                                           std::istreambuf_iterator<char>());
    if (bytes.size() >= 2 && bytes[0] == 0xffU && bytes[1] == 0xfeU) {
        if ((bytes.size() - 2) % 2 != 0) {
            throw std::runtime_error("Odd-length UTF-16LE map text file: " + pathToUtf8(path));
        }
        std::string output;
        for (std::size_t offset = 2; offset < bytes.size(); offset += 2) {
            std::uint32_t codepoint = static_cast<std::uint32_t>(bytes[offset]) |
                                      (static_cast<std::uint32_t>(bytes[offset + 1]) << 8U);
            if (codepoint >= 0xd800U && codepoint <= 0xdbffU) {
                if (offset + 3 >= bytes.size()) {
                    throw std::runtime_error("Unpaired UTF-16 surrogate in: " + pathToUtf8(path));
                }
                const std::uint32_t low = static_cast<std::uint32_t>(bytes[offset + 2]) |
                                          (static_cast<std::uint32_t>(bytes[offset + 3]) << 8U);
                if (low < 0xdc00U || low > 0xdfffU) {
                    throw std::runtime_error("Unpaired UTF-16 surrogate in: " + pathToUtf8(path));
                }
                codepoint = 0x10000U + ((codepoint - 0xd800U) << 10U) + (low - 0xdc00U);
                offset += 2;
            } else if (codepoint >= 0xdc00U && codepoint <= 0xdfffU) {
                throw std::runtime_error("Unpaired UTF-16 surrogate in: " + pathToUtf8(path));
            }
            appendUtf8(output, codepoint);
        }
        return output;
    }
    if (bytes.size() >= 2 && bytes[0] == 0xfeU && bytes[1] == 0xffU) {
        throw std::runtime_error("UTF-16BE map text is not supported: " + pathToUtf8(path));
    }
    std::size_t offset =
        bytes.size() >= 3 && bytes[0] == 0xefU && bytes[1] == 0xbbU && bytes[2] == 0xbfU ? 3 : 0;
    return decodeActiveCodePageText(
        std::string(bytes.begin() + static_cast<std::ptrdiff_t>(offset), bytes.end()), path);
}

std::vector<std::string> splitLines(const std::string& text) {
    std::vector<std::string> lines;
    std::size_t begin = 0;
    while (begin < text.size()) {
        const std::size_t end = text.find('\n', begin);
        const std::size_t lineEnd = end == std::string::npos ? text.size() : end;
        std::string line = text.substr(begin, lineEnd - begin);
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        lines.push_back(std::move(line));
        if (end == std::string::npos) {
            return lines;
        }
        begin = end + 1;
    }
    if (!text.empty() && text.back() == '\n') {
        lines.emplace_back();
    }
    return lines;
}

std::string readField(const std::vector<std::string>& lines, std::size_t& cursor,
                      const std::filesystem::path& path, const std::string& section) {
    if (cursor >= lines.size()) {
        throw std::runtime_error("Truncated [" + section + "] record in " + pathToUtf8(path));
    }
    return trim(lines[cursor++]);
}

bool parseInteger(const std::string& value, int& result) {
    if (value.empty()) {
        return false;
    }
    const char* begin = value.data();
    const char* end = begin + value.size();
    if (*begin == '+') {
        ++begin;
    }
    const auto parsed = std::from_chars(begin, end, result);
    return begin != end && parsed.ec == std::errc{} && parsed.ptr == end;
}

std::optional<int> parseEditorObjectNumber(const std::string& label) {
    std::string normalized = trim(label);
    std::transform(
        normalized.begin(), normalized.end(), normalized.begin(),
        [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    constexpr std::string_view prefix = "object nr.";
    if (!normalized.starts_with(prefix)) {
        return std::nullopt;
    }
    int number = 0;
    if (!parseInteger(trim(normalized.substr(prefix.size())), number) || number < 0) {
        return std::nullopt;
    }
    return number;
}

bool parseSize(const std::string& value, std::size_t& result) {
    int parsed = 0;
    if (!parseInteger(value, parsed) || parsed < 0) {
        return false;
    }
    result = static_cast<std::size_t>(parsed);
    return true;
}

int checkedIndexToInt(std::size_t index, std::string_view description) {
    if (index > static_cast<std::size_t>((std::numeric_limits<int>::max)())) {
        throw std::overflow_error(std::string(description) +
                                  " exceeds the supported integer range");
    }
    return static_cast<int>(index);
}

bool parseReal(const std::string& value, double& result) {
    if (value.empty()) {
        return false;
    }
    const char* begin = value.data();
    const char* end = begin + value.size();
    const auto parsed = std::from_chars(begin, end, result);
    return parsed.ec == std::errc{} && parsed.ptr == end && std::isfinite(result);
}
} // namespace detail

namespace detail {

std::string lowerAscii(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return value;
}

std::string canonicalAiRoadGroupName(std::string name) {
    name = lowerAscii(std::move(name));
    if (name == "normal" || name == "normalcar") {
        return "normalcars";
    }
    if (name == "commercial") {
        return "commercials";
    }
    return name;
}

bool isLegacySupportedRoadAiGroup(std::string_view name) {
    const std::string normalized = canonicalAiRoadGroupName(std::string(name));
    return normalized == "normalcars" || normalized == "trucks" || normalized == "commercials" ||
           normalized == "ambulance";
}

} // namespace detail

using detail::canonicalAiRoadGroupName;
using detail::hasExtension;
using detail::isIgnoredAiListLine;
using detail::isLegacySupportedRoadAiGroup;
using detail::isSectionHeaderLine;
using detail::isSupportedRoadAiGroup;
using detail::lowerAscii;
using detail::parseAiBusTypeSection;
using detail::parseAiListFile;
using detail::parseAiTimetableRoutes;
using detail::parseAiTrainAssetPath;
using detail::parseAiVehicleAssetPath;
using detail::parseDriverListFile;
using detail::parseHumanListFile;
using detail::parseHumanModelListFile;
using detail::parseUnscheduledTrafficDensities;
using detail::parseUnscheduledVehicleGroups;
using detail::TimetableSource;

namespace detail {
std::uint32_t readU32(const std::vector<unsigned char>& bytes, std::size_t offset) {
    return static_cast<std::uint32_t>(bytes[offset]) |
           (static_cast<std::uint32_t>(bytes[offset + 1]) << 8U) |
           (static_cast<std::uint32_t>(bytes[offset + 2]) << 16U) |
           (static_cast<std::uint32_t>(bytes[offset + 3]) << 24U);
}
} // namespace detail

namespace {
void parseTileFilename(const std::string& filename, int& x, int& y) {
    constexpr std::string_view prefix = "tile_";
    constexpr std::string_view suffix = ".map";
    if (!filename.starts_with(prefix) || !filename.ends_with(suffix)) {
        throw std::runtime_error("Unexpected tile filename in [map]: " + filename);
    }
    const std::string_view coordinates(filename.data() + prefix.size(),
                                       filename.size() - prefix.size() - suffix.size());
    const std::size_t separator = coordinates.find('_');
    if (separator == std::string_view::npos ||
        !parseInteger(trim(coordinates.substr(0, separator)), x) ||
        !parseInteger(trim(coordinates.substr(separator + 1)), y)) {
        throw std::runtime_error("Invalid tile coordinates in [map] filename: " + filename);
    }
}

MapGroundTextureSidecarsByTile discoverGroundTextureSidecars(
    const std::filesystem::path& mapDirectory, std::error_code* discoveryError = nullptr,
    std::vector<MapGroundTextureSidecarIssue>* nonRegularSidecars = nullptr) {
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

struct MapChronoDateRange {
    std::chrono::year_month_day start;
    std::optional<std::chrono::year_month_day> end;
};

std::optional<std::chrono::year_month_day>
parseChronoDate(std::string_view value, const std::filesystem::path& configPath) {
    int date = 0;
    if (value.size() != 8 ||
        !std::all_of(value.begin(), value.end(),
                     [](unsigned char character) { return std::isdigit(character) != 0; }) ||
        !parseInteger(std::string(value), date)) {
        throw std::runtime_error("Invalid Chrono date in " + pathToUtf8(configPath) +
                                 "; expected YYYYMMDD");
    }
    const int year = date / 10000;
    const unsigned month = static_cast<unsigned>((date / 100) % 100);
    const unsigned day = static_cast<unsigned>(date % 100);
    const std::chrono::year_month_day parsed{std::chrono::year{year}, std::chrono::month{month},
                                             std::chrono::day{day}};
    if (!parsed.ok()) {
        throw std::runtime_error("Invalid Chrono calendar date in " + pathToUtf8(configPath));
    }
    return parsed;
}

void recordMapEnvironmentStartDate(MapDefinition& definition, const std::string& value,
                                   const std::filesystem::path& configPath, std::size_t line) {
    try {
        static_cast<void>(parseChronoDate(value, configPath));
    } catch (const std::exception&) {
        definition.diagnostics.warning(line, "startdate",
                                       "invalid environment date; expected a valid YYYYMMDD date");
        return;
    }
    if (!definition.environment.startDate.empty()) {
        if (definition.environment.startDate != value) {
            definition.diagnostics.warning(
                line, "startdate",
                "duplicate environment start date ignored; the first valid date is retained");
        }
        return;
    }
    int startDate = 0;
    if (!parseInteger(value, startDate)) {
        definition.diagnostics.warning(line, "startdate",
                                       "invalid environment date; expected a valid YYYYMMDD date");
        return;
    }
    definition.environment.startDate = value;
    definition.environment.startDateYyyyMmDd = startDate;
}

void loadMapEnvironmentConfigFile(MapDefinition& definition,
                                  const std::filesystem::path& configPath) {
    if (!std::filesystem::is_regular_file(configPath)) {
        return;
    }
    const std::string format = pathToUtf8(configPath.filename());
    const std::vector<std::string> lines = splitLines(decodeText(configPath));
    std::size_t cursor = 0;
    const auto readEnvironmentField = [&](const std::string& section) {
        while (cursor < lines.size() && trim(lines[cursor]).empty()) {
            ++cursor;
        }
        if (cursor >= lines.size() || isSectionHeaderLine(trim(lines[cursor]))) {
            throw std::runtime_error("Truncated [" + section + "] record in " +
                                     pathToUtf8(configPath));
        }
        return trim(lines[cursor++]);
    };
    while (cursor < lines.size()) {
        const std::size_t sectionLine = cursor;
        const std::string section = trim(lines[cursor++]);
        if (!isSectionHeaderLine(section)) {
            continue;
        }
        const std::string keyword = section.substr(1, section.size() - 2);
        if (section == "[sky_textures]" || section == "[cloudtype]" || section == "[startdate]") {
            openbus::config::logConfigurationTagStatus(
                format, configPath, sectionLine + 1, keyword,
                section == "[startdate]" || section == "[sky_textures]"
                    ? openbus::config::ConfigurationTagStatus::Active
                    : openbus::config::ConfigurationTagStatus::Ignored,
                section == "[startdate]"
                    ? "valid environment start date initializes the startup calendar"
                : section == "[sky_textures]"
                    ? "map-local sky textures are retained as a fallback behind the root "
                      "OMSI sky configuration"
                    : "cloud assets are retained but are not rendered by the runtime");
        } else {
            openbus::config::logConfigurationTagStatus(
                format, configPath, sectionLine + 1, keyword,
                openbus::config::ConfigurationTagStatus::Unknown,
                "unknown environment configuration section");
            definition.diagnostics.warning(sectionLine + 1, keyword,
                                           "environment configuration section is not implemented");
            MapOpaqueSection opaqueSection;
            opaqueSection.keyword = keyword;
            opaqueSection.sectionLine = sectionLine + 1;
            opaqueSection.sourcePath = configPath;
            while (cursor < lines.size() && !isSectionHeaderLine(trim(lines[cursor]))) {
                opaqueSection.payloadLines.push_back(lines[cursor++]);
            }
            definition.environment.unsupportedSections.push_back(std::move(opaqueSection));
            continue;
        }

        if (section == "[sky_textures]") {
            while (cursor < lines.size() && !isSectionHeaderLine(trim(lines[cursor]))) {
                std::string texturePath = trim(lines[cursor++]);
                if (!texturePath.empty()) {
                    definition.environment.skyTexturePaths.push_back(std::move(texturePath));
                }
            }
        } else if (section == "[cloudtype]") {
            MapCloudTypeDefinition cloudType;
            cloudType.name = readEnvironmentField("cloudtype");
            cloudType.texturePath = readEnvironmentField("cloudtype");
            cloudType.distanceScale = readEnvironmentField("cloudtype");
            cloudType.classification = readEnvironmentField("cloudtype");
            definition.environment.cloudTypes.push_back(std::move(cloudType));
        } else {
            recordMapEnvironmentStartDate(definition, readEnvironmentField("startdate"), configPath,
                                          sectionLine + 1);
        }
    }
}

std::optional<MapChronoDateRange> loadMapChronoDateRange(const std::filesystem::path& configPath,
                                                         ConfigurationDiagnostics& diagnostics) {
    const std::vector<std::string> lines = splitLines(decodeText(configPath));
    std::optional<std::chrono::year_month_day> start;
    std::optional<std::chrono::year_month_day> end;
    for (std::size_t index = 0; index < lines.size(); ++index) {
        const std::string section = lowerAscii(trim(lines[index]));
        if (section != "[startdate]" && section != "[enddate]") {
            continue;
        }
        std::size_t valueIndex = index + 1;
        while (valueIndex < lines.size() && trim(lines[valueIndex]).empty()) {
            ++valueIndex;
        }
        if (valueIndex >= lines.size() || isSectionHeaderLine(trim(lines[valueIndex]))) {
            diagnostics.warning(index + 1, section.substr(1, section.size() - 2),
                                "missing Chrono date; scenario is inactive");
            return std::nullopt;
        }
        try {
            const auto parsed = parseChronoDate(trim(lines[valueIndex]), configPath);
            if (section == "[startdate]") {
                start = parsed;
            } else {
                end = parsed;
            }
        } catch (const std::exception& error) {
            diagnostics.warning(index + 1, section.substr(1, section.size() - 2),
                                std::string(error.what()) + "; scenario is inactive");
            return std::nullopt;
        }
        index = valueIndex;
    }
    if (!start.has_value()) {
        diagnostics.warning(0, "startdate",
                            "Chrono scenario has no mandatory [startdate]; scenario is inactive");
        return std::nullopt;
    }
    if (end.has_value() && std::chrono::sys_days{*end} < std::chrono::sys_days{*start}) {
        diagnostics.warning(0, "enddate",
                            "Chrono [enddate] precedes [startdate]; scenario is inactive");
        return std::nullopt;
    }
    return MapChronoDateRange{*start, end};
}

bool mapChronoDateRangeContains(const MapChronoDateRange& range, std::chrono::year_month_day date) {
    const std::chrono::sys_days current{date};
    return current >= std::chrono::sys_days{range.start} &&
           (!range.end.has_value() || current <= std::chrono::sys_days{*range.end});
}

std::vector<std::filesystem::path> mapChronoConfigPaths(const std::filesystem::path& chronoRoot) {
    std::error_code error;
    const bool exists = std::filesystem::exists(chronoRoot, error);
    if (error)
        throw std::filesystem::filesystem_error("Could not inspect map Chrono directory",
                                                chronoRoot, error);
    if (!exists)
        return {};
    if (!std::filesystem::is_directory(chronoRoot, error) || error)
        throw std::filesystem::filesystem_error("Map Chrono path is not a readable directory",
                                                chronoRoot, error);
    std::vector<std::filesystem::path> paths;
    std::filesystem::recursive_directory_iterator iterator(chronoRoot, error);
    const std::filesystem::recursive_directory_iterator end;
    for (; iterator != end; iterator.increment(error)) {
        if (error)
            throw std::filesystem::filesystem_error("Could not enumerate map Chrono directory",
                                                    chronoRoot, error);
        std::error_code statusError;
        if (iterator->is_regular_file(statusError) && !statusError &&
            lowerAscii(pathToUtf8(iterator->path().filename())) == "chrono.cfg")
            paths.push_back(iterator->path());
    }
    if (error)
        throw std::filesystem::filesystem_error("Could not enumerate map Chrono directory",
                                                chronoRoot, error);
    std::sort(paths.begin(), paths.end(), [](const auto& left, const auto& right) {
        return lowerAscii(pathToUtf8(left)) < lowerAscii(pathToUtf8(right));
    });
    return paths;
}

std::chrono::year_month_day checkedChronoDate(int dateYyyyMmDd) {
    if (dateYyyyMmDd < 0 || dateYyyyMmDd > 99'999'999)
        throw std::invalid_argument("Map Chrono date must be a valid YYYYMMDD calendar date");
    const std::chrono::year_month_day date{
        std::chrono::year{dateYyyyMmDd / 10000},
        std::chrono::month{static_cast<unsigned>((dateYyyyMmDd / 100) % 100)},
        std::chrono::day{static_cast<unsigned>(dateYyyyMmDd % 100)}};
    if (!date.ok())
        throw std::invalid_argument("Map Chrono date must be a valid YYYYMMDD calendar date");
    return date;
}

std::vector<std::string> chronoDeactivatedLines(const std::filesystem::path& configPath) {
    const auto lines = splitLines(decodeText(configPath));
    std::vector<std::string> result;
    bool inSection = false;
    for (const auto& rawLine : lines) {
        const std::string line = trim(rawLine);
        if (isSectionHeaderLine(line)) {
            inSection = lowerAscii(line) == "[deactivate_lines]";
        } else if (inSection && !line.empty()) {
            result.push_back(lowerAscii(line));
        }
    }
    return result;
}

void applyChronoTileSidecars(
    MapTileReference& tile, const std::filesystem::path& variantPath,
    const std::unordered_map<std::string, std::vector<MapGroundTextureSidecar>>& sidecarsByTile) {
    const std::filesystem::path terrainPath = pathWithSuffix(variantPath, ".terrain");
    if (std::filesystem::is_regular_file(terrainPath)) {
        tile.terrainPath = terrainPath;
        tile.hasTerrainFile = true;
    }
    const std::filesystem::path waterPath = pathWithSuffix(variantPath, ".water");
    if (std::filesystem::is_regular_file(waterPath)) {
        tile.waterPath = waterPath;
        tile.hasWaterFile = true;
    }
    const std::filesystem::path lightmapPath = pathWithSuffix(variantPath, ".LM.bmp");
    if (std::filesystem::is_regular_file(lightmapPath)) {
        tile.lightmapPath = lightmapPath;
        tile.hasLightmapFile = true;
    }
    const auto sidecars = sidecarsByTile.find(lowerAscii(pathToUtf8(variantPath.filename())));
    if (sidecars != sidecarsByTile.end()) {
        tile.groundTextureSidecars = sidecars->second;
    }
}

struct MapChronoSelectorEdits {
    bool deleteTarget = false;
    std::optional<std::size_t> deleteLine;
    std::optional<std::string> assetPath;
    std::optional<std::vector<std::string>> labels;
    std::vector<MapTileRule> rules;
};

MapChronoSelectorEdits parseMapChronoSelectorEdits(const MapChronoSelector& selector,
                                                   const std::filesystem::path& path,
                                                   ConfigurationDiagnostics& diagnostics) {
    MapChronoSelectorEdits edits;
    const auto warn = [&](std::size_t line, const std::string& keyword,
                          const std::string& message) {
        openbus::config::logUnhandledConfigurationTag("Chrono map tile", path, line, keyword,
                                                      message);
        diagnostics.warning(line, keyword, message);
    };
    for (std::size_t index = 0; index < selector.followingLines.size(); ++index) {
        const std::string section = trim(selector.followingLines[index]);
        const std::size_t line = selector.idLine + index + 1;
        if (section.empty()) {
            continue;
        }
        if (isSectionHeaderLine(section)) {
            const std::string keyword = section.substr(1, section.size() - 2);
            openbus::config::ConfigurationTagStatus status =
                openbus::config::ConfigurationTagStatus::Unknown;
            std::string detail = "unknown Chrono selector operation";
            if (section == "[delete]") {
                status = openbus::config::ConfigurationTagStatus::Active;
                detail = "selector deletion is applied when target references permit it";
            } else if (section == "[typ]") {
                status = openbus::config::ConfigurationTagStatus::Active;
                detail = "selector asset-path override has runtime handling";
            } else if (section == "[relabel]" && selector.keyword == "selobject") {
                status = openbus::config::ConfigurationTagStatus::Active;
                detail = "object selector labels have runtime handling";
            } else if (section == "[relabel]") {
                status = openbus::config::ConfigurationTagStatus::Ignored;
                detail = "Chrono spline relabeling is not implemented";
            } else if ((section == "[rule]" || section == "[kill_rule]") &&
                       selector.keyword == "selspline") {
                status = openbus::config::ConfigurationTagStatus::Active;
                detail = "spline selector traffic rules have runtime handling";
            } else if (section == "[rule]" || section == "[kill_rule]") {
                status = openbus::config::ConfigurationTagStatus::Ignored;
                detail = "Chrono object selector rule edits are not implemented";
            }
            openbus::config::logConfigurationTagStatus("Chrono map tile", path, line, keyword,
                                                       status, detail);
        }
        if (section == "[delete]") {
            edits.deleteTarget = true;
            edits.deleteLine = line;
        } else if (section == "[typ]" || section == "[relabel]" || section == "[rule]" ||
                   section == "[kill_rule]") {
            std::size_t valueIndex = index + 1;
            while (valueIndex < selector.followingLines.size() &&
                   trim(selector.followingLines[valueIndex]).empty()) {
                ++valueIndex;
            }
            if (valueIndex >= selector.followingLines.size() ||
                isSectionHeaderLine(trim(selector.followingLines[valueIndex]))) {
                warn(line, section.substr(1, section.size() - 2),
                     "Chrono selector operation is missing its value");
                continue;
            }
            if (section == "[typ]") {
                const std::string assetPath = trim(selector.followingLines[valueIndex]);
                if (assetPath.empty()) {
                    warn(line, "typ", "Chrono object type path is empty");
                } else {
                    edits.assetPath = assetPath;
                }
            } else {
                if (section == "[rule]" || section == "[kill_rule]") {
                    if (selector.followingLines.size() - valueIndex < 4) {
                        warn(line, section.substr(1, section.size() - 2),
                             "Chrono rule is missing one or more of its four fields");
                        continue;
                    }
                    MapTileRule rule;
                    rule.kill = section == "[kill_rule]";
                    bool valid = true;
                    for (std::size_t fieldIndex = 0; fieldIndex < rule.fields.size();
                         ++fieldIndex) {
                        const std::string& field = selector.followingLines[valueIndex + fieldIndex];
                        if (isSectionHeaderLine(trim(field))) {
                            warn(line, section.substr(1, section.size() - 2),
                                 "Chrono rule is truncated before its four fields");
                            valid = false;
                            break;
                        }
                        rule.fields[fieldIndex] = field;
                    }
                    if (valid) {
                        if (selector.keyword == "selspline") {
                            edits.rules.push_back(std::move(rule));
                        } else {
                            warn(line, section.substr(1, section.size() - 2),
                                 "Chrono object selector rule edits are not implemented");
                        }
                        index = valueIndex + 3;
                    }
                    continue;
                }
                std::size_t labelCount = 0;
                const std::string countText = trim(selector.followingLines[valueIndex]);
                if (!parseSize(countText, labelCount) || labelCount > 4096 ||
                    labelCount > selector.followingLines.size() - valueIndex - 1) {
                    warn(line, "relabel", "Chrono relabel count is invalid or truncated");
                    index = valueIndex;
                    continue;
                }
                std::vector<std::string> labels;
                labels.reserve(labelCount);
                for (std::size_t labelIndex = 0; labelIndex < labelCount; ++labelIndex) {
                    labels.push_back(selector.followingLines[valueIndex + 1 + labelIndex]);
                }
                edits.labels = std::move(labels);
                index = valueIndex + labelCount;
                continue;
            }
            index = valueIndex;
        } else if (isSectionHeaderLine(section)) {
            warn(line, section.substr(1, section.size() - 2),
                 "Chrono selector operation is not implemented");
        }
    }
    return edits;
}

void applyMapChronoSelectorImpl(MapTileData& tile, const MapChronoSelector& selector,
                                const std::filesystem::path& path) {
    if (selector.keyword != "selobject" && selector.keyword != "selspline") {
        const std::string message = "Chrono selector operations are not implemented";
        openbus::config::logUnhandledConfigurationTag("Chrono map tile", path, selector.sectionLine,
                                                      selector.keyword, message);
        tile.diagnostics.warning(selector.sectionLine, selector.keyword, message);
        return;
    }
    if (!selector.id.has_value()) {
        return;
    }

    const MapChronoSelectorEdits edits =
        parseMapChronoSelectorEdits(selector, path, tile.diagnostics);
    const int id = *selector.id;
    if (selector.keyword == "selspline") {
        const auto matches = [id](const MapSplinePlacement& spline) {
            return spline.splineId == id;
        };
        const auto match = std::find_if(tile.splines.begin(), tile.splines.end(), matches);
        const std::size_t matchCount = static_cast<std::size_t>(
            std::count_if(tile.splines.begin(), tile.splines.end(), matches));
        if (matchCount != 1) {
            tile.diagnostics.warning(selector.sectionLine, selector.keyword,
                                     matchCount == 0 ? "selector ID did not match a tile spline"
                                                     : "selector ID matched multiple tile splines");
            return;
        }
        if (edits.deleteTarget) {
            const std::size_t splineIndex =
                static_cast<std::size_t>(std::distance(tile.splines.begin(), match));
            const bool hasLinkReferences =
                match->previousSplineId != 0 || match->nextSplineId != 0 ||
                std::any_of(tile.splines.begin(), tile.splines.end(),
                            [id](const MapSplinePlacement& spline) {
                                return spline.splineId != id &&
                                       (spline.previousSplineId == id || spline.nextSplineId == id);
                            });
            const bool hasAttachments = std::any_of(
                tile.splineAttachments.begin(), tile.splineAttachments.end(),
                [splineIndex](const MapSplineAttachment& attachment) {
                    return attachment.splineIndex >= 0 &&
                           static_cast<std::size_t>(attachment.splineIndex) == splineIndex;
                });
            if (hasLinkReferences || hasAttachments) {
                const std::size_t line = edits.deleteLine.value_or(selector.sectionLine);
                const std::string message =
                    "Chrono spline deletion is not applied because the spline has link "
                    "references or attached placements";
                openbus::config::logUnhandledConfigurationTag("Chrono map tile", path, line,
                                                              "delete", message);
                tile.diagnostics.warning(line, "delete", message);
            } else {
                tile.splines.erase(match);
                for (MapSplineAttachment& attachment : tile.splineAttachments) {
                    if (attachment.splineIndex >= 0 &&
                        static_cast<std::size_t>(attachment.splineIndex) > splineIndex) {
                        --attachment.splineIndex;
                    }
                }
                return;
            }
        }
        if (edits.labels.has_value()) {
            tile.diagnostics.warning(selector.sectionLine, "relabel",
                                     "Chrono spline relabeling is not implemented");
        }
        if (!edits.assetPath.has_value() && edits.rules.empty()) {
            if (!edits.deleteTarget && !edits.labels.has_value()) {
                tile.diagnostics.warning(selector.sectionLine, selector.keyword,
                                         "selector has no supported spline override");
            }
            return;
        }
        if (edits.assetPath.has_value()) {
            match->assetPath = *edits.assetPath;
        }
        match->rules.insert(match->rules.end(), edits.rules.begin(), edits.rules.end());
        return;
    }

    const auto matches = [id](const auto& placement) { return placement.id == id; };
    const std::size_t matchCount =
        static_cast<std::size_t>(
            std::count_if(tile.sceneryObjects.begin(), tile.sceneryObjects.end(), matches)) +
        static_cast<std::size_t>(
            std::count_if(tile.attachedObjects.begin(), tile.attachedObjects.end(), matches)) +
        static_cast<std::size_t>(
            std::count_if(tile.splineAttachments.begin(), tile.splineAttachments.end(), matches));
    if (matchCount != 1) {
        tile.diagnostics.warning(selector.sectionLine, selector.keyword,
                                 matchCount == 0
                                     ? "selector ID did not match a base tile object"
                                     : "selector ID matched multiple base tile objects");
        return;
    }
    if (!edits.deleteTarget && !edits.assetPath.has_value() && !edits.labels.has_value() &&
        edits.rules.empty()) {
        tile.diagnostics.warning(selector.sectionLine, selector.keyword,
                                 "selector has no supported object override");
        return;
    }
    if (edits.deleteTarget) {
        std::erase_if(tile.sceneryObjects, matches);
        std::erase_if(tile.attachedObjects, matches);
        std::erase_if(tile.splineAttachments, matches);
        return;
    }
    for (MapSceneryPlacement& object : tile.sceneryObjects) {
        if (!matches(object)) {
            continue;
        }
        if (edits.assetPath.has_value()) {
            object.assetPath = *edits.assetPath;
        }
        if (edits.labels.has_value()) {
            object.labels = *edits.labels;
            object.trailingField = std::to_string(object.labels.size());
        }
        object.rules.insert(object.rules.end(), edits.rules.begin(), edits.rules.end());
    }
    for (MapAttachedObject& object : tile.attachedObjects) {
        if (!matches(object)) {
            continue;
        }
        if (edits.assetPath.has_value()) {
            object.assetPath = *edits.assetPath;
        }
        if (edits.labels.has_value()) {
            object.labels = *edits.labels;
            object.labelCount = std::to_string(object.labels.size());
        }
        object.rules.insert(object.rules.end(), edits.rules.begin(), edits.rules.end());
    }
    for (MapSplineAttachment& attachment : tile.splineAttachments) {
        if (!matches(attachment)) {
            continue;
        }
        if (edits.assetPath.has_value()) {
            attachment.assetPath = *edits.assetPath;
        }
        if (edits.labels.has_value()) {
            attachment.labels = *edits.labels;
        }
        attachment.rules.insert(attachment.rules.end(), edits.rules.begin(), edits.rules.end());
    }
}

} // namespace

void applyMapChronoSelector(MapTileData& tile, const MapChronoSelector& selector,
                            const std::filesystem::path& path) {
    applyMapChronoSelectorImpl(tile, selector, path);
}

MapGroundTextureSidecarsByTile
discoverMapGroundTextureSidecars(const std::filesystem::path& mapDirectory, std::error_code& error,
                                 std::vector<MapGroundTextureSidecarIssue>* nonRegularSidecars) {
    return discoverGroundTextureSidecars(mapDirectory, &error, nonRegularSidecars);
}

std::vector<int> loadMapChronoTransitionDates(const std::filesystem::path& configPath,
                                              ConfigurationDiagnostics& diagnostics) {
    const auto range = loadMapChronoDateRange(configPath, diagnostics);
    if (!range) {
        return {};
    }
    const auto asInteger = [](std::chrono::year_month_day date) {
        return static_cast<int>(date.year()) * 10000 +
               static_cast<int>(static_cast<unsigned>(date.month())) * 100 +
               static_cast<int>(static_cast<unsigned>(date.day()));
    };
    std::vector<int> dates{asInteger(range->start)};
    if (range->end) {
        const std::chrono::year_month_day next{std::chrono::sys_days{*range->end} +
                                               std::chrono::days{1}};
        if (static_cast<int>(next.year()) <= 9999) {
            dates.push_back(asInteger(next));
        }
    }
    return dates;
}

MapChronoConfigData loadMapChronoConfigData(const std::filesystem::path& configPath,
                                            ConfigurationDiagnostics& diagnostics) {
    const auto lines = splitLines(decodeText(configPath));
    MapChronoConfigData result;
    for (std::size_t index = 0; index < lines.size(); ++index) {
        const std::string section = lowerAscii(trim(lines[index]));
        if (section == "[startdate]" || section == "[enddate]") {
            continue;
        }
        if (section != "[ticketpack]" && section != "[moneysystem]") {
            if (!isSectionHeaderLine(trim(lines[index]))) {
                continue;
            }
            MapOpaqueSection unsupported;
            const std::string originalSection = trim(lines[index]);
            unsupported.keyword = originalSection.substr(1, originalSection.size() - 2);
            unsupported.sectionLine = index + 1;
            unsupported.sourcePath = configPath;
            while (index + 1 < lines.size() && !isSectionHeaderLine(trim(lines[index + 1]))) {
                unsupported.payloadLines.push_back(lines[++index]);
            }
            result.unsupportedSections.push_back(std::move(unsupported));
            continue;
        }
        std::size_t valueIndex = index + 1;
        while (valueIndex < lines.size() && trim(lines[valueIndex]).empty()) {
            ++valueIndex;
        }
        if (valueIndex >= lines.size() || isSectionHeaderLine(trim(lines[valueIndex]))) {
            diagnostics.warning(index + 1, section.substr(1, section.size() - 2),
                                "Chrono asset reference is missing");
            continue;
        }
        const std::string reference = trim(lines[valueIndex]);
        if (reference.empty()) {
            diagnostics.warning(index + 1, section.substr(1, section.size() - 2),
                                "Chrono asset reference is empty");
        } else {
            result.assetReferences.push_back(
                {section.substr(1, section.size() - 2), reference, valueIndex + 1});
        }
        index = valueIndex;
    }
    return result;
}

MapAiTrafficData loadMapChronoAiTrafficData(const std::filesystem::path& updatePath) {
    MapAiTrafficData traffic;
    parseAiListFile(updatePath, traffic);
    return traffic;
}

std::vector<std::string> loadMapHumanModelAssetPaths(const std::filesystem::path& listPath) {
    return loadMapHumanModelList(listPath).assetPaths;
}

std::vector<std::string> loadMapDriverModelAssetPaths(const std::filesystem::path& listPath) {
    return loadMapHumanModelList(listPath).assetPaths;
}

MapHumanModelList loadMapHumanModelList(const std::filesystem::path& listPath) {
    return parseHumanModelListFile(listPath);
}

std::vector<std::string> loadMapChronoAiVehicleAssetPaths(const std::filesystem::path& updatePath) {
    const auto lines = splitLines(decodeText(updatePath));
    std::vector<std::string> paths;
    for (std::size_t sectionIndex = 0; sectionIndex < lines.size(); ++sectionIndex) {
        const std::string section = lowerAscii(trim(lines[sectionIndex]));
        if (section != "[ailist]" && section != "[aigroup_2]" && !parseAiBusTypeSection(section)) {
            continue;
        }
        for (std::size_t lineIndex = sectionIndex + 1; lineIndex < lines.size(); ++lineIndex) {
            const std::string line = trim(lines[lineIndex]);
            if (isSectionHeaderLine(line)) {
                break;
            }
            if (isIgnoredAiListLine(line)) {
                continue;
            }
            if (section == "[ailist]" || section == "[aigroup_2]") {
                if (const auto path = parseAiVehicleAssetPath(lines[lineIndex])) {
                    paths.push_back(*path);
                }
                continue;
            }
            if (const auto path = parseAiVehicleAssetPath(lines[lineIndex])) {
                paths.push_back(*path);
            }
            break;
        }
    }
    return paths;
}

std::vector<std::string> loadMapChronoAiTrainAssetPaths(const std::filesystem::path& updatePath) {
    const auto lines = splitLines(decodeText(updatePath));
    std::vector<std::string> paths;
    for (std::size_t sectionIndex = 0; sectionIndex < lines.size(); ++sectionIndex) {
        const std::string section = lowerAscii(trim(lines[sectionIndex]));
        if (section != "[ailist]" && section != "[aigroup_2]") {
            continue;
        }
        for (std::size_t lineIndex = sectionIndex + 1; lineIndex < lines.size(); ++lineIndex) {
            const std::string line = trim(lines[lineIndex]);
            if (isSectionHeaderLine(line)) {
                break;
            }
            if (const auto path = parseAiTrainAssetPath(lines[lineIndex])) {
                paths.push_back(*path);
            }
        }
    }
    return paths;
}

std::vector<std::string> loadMapTrainVehicleAssetPaths(const std::filesystem::path& trainPath) {
    std::vector<std::string> assetPaths;
    for (const auto& entry : loadMapTrainConsistDefinition(trainPath).entries) {
        if (entry.assetPath) {
            assetPaths.push_back(*entry.assetPath);
        }
    }
    return assetPaths;
}

MapTrainConsistDefinition loadMapTrainConsistDefinition(const std::filesystem::path& trainPath) {
    const auto lines = splitLines(decodeText(trainPath));
    MapTrainConsistDefinition definition;
    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        const std::string line = trim(lines[lineIndex]);
        if (line.empty()) {
            continue;
        }
        const std::string section = lowerAscii(line);
        if (isSectionHeaderLine(line)) {
            if (section != "[end]") {
                definition.unsupportedSections.push_back(
                    {section.substr(1, section.size() - 2), lineIndex + 1, {}, trainPath});
            }
            continue;
        }

        MapTrainConsistEntry entry;
        entry.reference = line;
        entry.assetPath = parseAiVehicleAssetPath(line);
        entry.sourceLine = lineIndex + 1;
        std::size_t flagLineIndex = lineIndex + 1;
        while (flagLineIndex < lines.size() && trim(lines[flagLineIndex]).empty()) {
            ++flagLineIndex;
        }
        if (flagLineIndex < lines.size()) {
            const std::string flag = trim(lines[flagLineIndex]);
            int parsedFlag = 0;
            if (detail::parseInteger(flag, parsedFlag)) {
                if (parsedFlag == 0 || parsedFlag == 1) {
                    entry.flagValue = parsedFlag;
                } else {
                    definition.diagnostics.warning(
                        flagLineIndex + 1, "train consist",
                        "expected a 0 or 1 value after the rolling-stock reference");
                }
                lineIndex = flagLineIndex;
            } else {
                definition.diagnostics.warning(
                    flagLineIndex + 1, "train consist",
                    "expected a 0 or 1 value after the rolling-stock reference");
            }
        } else {
            definition.diagnostics.warning(
                lineIndex + 1, "train consist",
                "missing 0 or 1 value after the rolling-stock reference");
        }
        definition.entries.push_back(std::move(entry));
    }
    return definition;
}

std::size_t applyMapChronoTimetables(MapDefinition& map, int dateYyyyMmDd) {
    const auto date = checkedChronoDate(dateYyyyMmDd);
    struct ActiveScenario {
        std::chrono::year_month_day start;
        std::filesystem::path config;
    };
    std::vector<ActiveScenario> scenarios;
    for (const auto& config : mapChronoConfigPaths(map.rootPath / "Chrono")) {
        const auto range = loadMapChronoDateRange(config, map.diagnostics);
        if (range && mapChronoDateRangeContains(*range, date))
            scenarios.push_back({range->start, config});
    }
    std::stable_sort(scenarios.begin(), scenarios.end(), [](const auto& left, const auto& right) {
        return std::chrono::sys_days{left.start} < std::chrono::sys_days{right.start};
    });
    std::vector<TimetableSource> sources{{map.rootPath / "TTData", {}}};
    std::size_t applied = 0;
    for (const auto& scenario : scenarios) {
        auto deactivated = chronoDeactivatedLines(scenario.config);
        const auto directory = scenario.config.parent_path() / "TTData";
        if (!deactivated.empty() || std::filesystem::is_directory(directory)) {
            sources.push_back({directory, std::move(deactivated)});
            ++applied;
        }
    }
    MapAiTrafficData timetables;
    parseAiTimetableRoutes(sources, timetables, map.diagnostics);
    map.aiTraffic.timetableRoutes = std::move(timetables.timetableRoutes);
    map.aiTraffic.timetableCourses = std::move(timetables.timetableCourses);
    map.aiTraffic.busStops = std::move(timetables.busStops);
    map.aiTraffic.stationLinks = std::move(timetables.stationLinks);
    map.aiTraffic.passengerTimetables = std::move(timetables.passengerTimetables);
    return applied;
}

std::size_t applyMapChronoTiles(MapDefinition& map, int dateYyyyMmDd) {
    const auto date = checkedChronoDate(dateYyyyMmDd);
    const std::filesystem::path chronoRoot = map.rootPath / "Chrono";
    const auto configPaths = mapChronoConfigPaths(chronoRoot);

    for (MapTileReference& tile : map.tiles) {
        if (!tile.chronoBaseAssets.has_value()) {
            continue;
        }
        const MapChronoBaseAssets& base = *tile.chronoBaseAssets;
        tile.textPath = base.textPath;
        tile.terrainPath = base.terrainPath;
        tile.hasTerrainFile = base.hasTerrainFile;
        tile.waterPath = base.waterPath;
        tile.hasWaterFile = base.hasWaterFile;
        tile.lightmapPath = base.lightmapPath;
        tile.hasLightmapFile = base.hasLightmapFile;
        tile.groundTextureSidecars = base.groundTextureSidecars;
        tile.chronoOverlayPaths.clear();
    }

    std::unordered_map<std::string, std::size_t> tileIndexByFilename;
    for (std::size_t index = 0; index < map.tiles.size(); ++index) {
        tileIndexByFilename.emplace(lowerAscii(pathToUtf8(map.tiles[index].textPath.filename())),
                                    index);
    }
    std::size_t appliedTileCount = 0;
    for (const std::filesystem::path& configPath : configPaths) {
        const std::optional<MapChronoDateRange> range =
            loadMapChronoDateRange(configPath, map.diagnostics);
        if (!range.has_value() || !mapChronoDateRangeContains(*range, date)) {
            continue;
        }
        const std::filesystem::path scenarioDirectory = configPath.parent_path();
        const auto scenarioSidecars = discoverGroundTextureSidecars(scenarioDirectory);
        std::error_code directoryError;
        for (std::filesystem::directory_iterator tileIterator(scenarioDirectory, directoryError),
             tileEnd;
             !directoryError && tileIterator != tileEnd; tileIterator.increment(directoryError)) {
            std::error_code statusError;
            if (!tileIterator->is_regular_file(statusError) || statusError ||
                lowerAscii(pathToUtf8(tileIterator->path().extension())) != ".map") {
                continue;
            }
            const std::string tileFilename =
                lowerAscii(pathToUtf8(tileIterator->path().filename()));
            const auto tileIndex = tileIndexByFilename.find(tileFilename);
            if (tileIndex == tileIndexByFilename.end()) {
                continue;
            }
            MapTileReference& tile = map.tiles[tileIndex->second];
            if (!tile.chronoBaseAssets.has_value()) {
                tile.chronoBaseAssets = MapChronoBaseAssets{
                    tile.textPath,        tile.terrainPath,          tile.hasTerrainFile,
                    tile.waterPath,       tile.hasWaterFile,         tile.lightmapPath,
                    tile.hasLightmapFile, tile.groundTextureSidecars};
            }
            tile.chronoOverlayPaths.push_back(tileIterator->path());
            tile.textPath = tileIterator->path();
            applyChronoTileSidecars(tile, tile.textPath, scenarioSidecars);
            ++appliedTileCount;
        }
        if (directoryError) {
            throw std::filesystem::filesystem_error("Could not enumerate Chrono scenario tiles",
                                                    scenarioDirectory, directoryError);
        }
    }
    return appliedTileCount;
}

MapDefinition loadMapDefinition(const std::filesystem::path& mapDirectory,
                                bool allowAllTilesMissing) {
    openbus::rendering::TraceScope trace("map", "MapConfigLoader::loadMapDefinition");
    const auto loadStart = std::chrono::steady_clock::now();
    Logger mapLog("Map");
    MapDefinition definition;
    definition.rootPath = mapDirectory;
    const std::filesystem::path globalPath = mapDirectory / "global.cfg";
    mapLog.Log("Reading manifest: " + pathToUtf8(globalPath));
    std::vector<std::string> lines;
    {
        openbus::rendering::TraceScope trace("map", "MapConfigLoader.readGlobalCfg");
        lines = splitLines(decodeText(globalPath));
    }
    mapLog.Log("Discovering ground-texture sidecars in " + pathToUtf8(mapDirectory));
    std::unordered_map<std::string, std::vector<MapGroundTextureSidecar>>
        groundTextureSidecarsByTile;
    {
        openbus::rendering::TraceScope trace("map",
                                             "MapConfigLoader.discoverGroundTextureSidecars");
        groundTextureSidecarsByTile = discoverGroundTextureSidecars(mapDirectory);
    }
    std::unordered_map<std::uint64_t, std::size_t> tileIndicesByCoordinates;
    constexpr std::size_t missingTileIndex = std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> tileOrdinalToUniqueIndex;
    std::size_t cursor = 0;
    const auto isSectionHeader = [](const std::string& value) {
        return value.size() > 2 && value.front() == '[' && value.back() == ']';
    };
    const auto readOptionalValue = [&]() {
        if (cursor >= lines.size() || isSectionHeader(trim(lines[cursor]))) {
            return std::string{};
        }
        return trim(lines[cursor++]);
    };
    const auto readMetadataFields = [&](auto& fields, const std::string& section) {
        for (std::string& field : fields) {
            field = readField(lines, cursor, globalPath, section);
        }
    };

    openbus::rendering::TraceScope manifestTrace("map", "MapConfigLoader.parseGlobalCfg");
    static const std::unordered_set<std::string> knownGlobalSections = {
        "[name]",
        "[friendlyname]",
        "[version]",
        "[NextIDCode]",
        "[description]",
        "[usrinfo]",
        "[worldcoordinates]",
        "[dynhelperactive]",
        "[realrail]",
        "[LHT]",
        "[useLowAIList]",
        "[AIPriorityScheduled]",
        "[backgroundimage]",
        "[mapcam]",
        "[moneysystem]",
        "[ticketpack]",
        "[repair_time_min]",
        "[years]",
        "[realyearoffset]",
        "[standarddepot]",
        "[addseason]",
        "[startdate]",
        "[trafficdensity_road]",
        "[trafficdensity_passenger]",
        "[groundtex]",
        "[entrypoints]",
        "[map]"};
    for (; cursor < lines.size();) {
        const std::size_t sectionLine = cursor;
        const std::string section = trim(lines[cursor]);
        ++cursor;
        if (isSectionHeader(section)) {
            const std::string keyword = section.substr(1, section.size() - 2);
            if (knownGlobalSections.contains(section)) {
                const char* ignoredReason = nullptr;
                if (section == "[version]") {
                    ignoredReason = "map version is retained but has no runtime behavior";
                } else if (section == "[NextIDCode]") {
                    ignoredReason = "next object ID is retained for editor use but not applied";
                } else if (section == "[dynhelperactive]") {
                    ignoredReason = "dynamic-helper activation is not implemented";
                } else if (section == "[realrail]") {
                    ignoredReason = "real-rail behavior is not implemented";
                } else if (section == "[backgroundimage]") {
                    ignoredReason = "background image settings are retained but not rendered";
                } else if (section == "[mapcam]") {
                    ignoredReason = "map-camera settings are retained but not applied";
                } else if (section == "[repair_time_min]") {
                    ignoredReason = "repair-time setting is retained but not applied";
                } else if (section == "[years]") {
                    ignoredReason = "map years are retained but not applied";
                } else if (section == "[realyearoffset]") {
                    ignoredReason = "real-year offset is retained but not applied";
                } else if (section == "[standarddepot]") {
                    ignoredReason = "standard depot is retained but not selected at runtime";
                } else if (section == "[usrinfo]") {
                    ignoredReason = "installation/user metadata is not consumed";
                }
                openbus::config::logConfigurationTagStatus(
                    "global.cfg", globalPath, sectionLine + 1, keyword,
                    ignoredReason == nullptr ? openbus::config::ConfigurationTagStatus::Active
                                             : openbus::config::ConfigurationTagStatus::Ignored,
                    ignoredReason == nullptr ? "global map record has runtime handling"
                                             : ignoredReason);
            } else {
                openbus::config::logConfigurationTagStatus(
                    "global.cfg", globalPath, sectionLine + 1, keyword,
                    openbus::config::ConfigurationTagStatus::Unknown, "unknown global.cfg section");
            }
        }
        if (section == "[name]") {
            definition.metadata.name = readOptionalValue();
        } else if (section == "[friendlyname]") {
            definition.metadata.friendlyName = readOptionalValue();
        } else if (section == "[version]") {
            definition.metadata.version = readOptionalValue();
        } else if (section == "[NextIDCode]") {
            definition.metadata.nextIdCode = readOptionalValue();
        } else if (section == "[description]") {
            bool firstLine = true;
            bool foundEnd = false;
            while (cursor < lines.size()) {
                if (trim(lines[cursor]) == "[end]") {
                    ++cursor;
                    foundEnd = true;
                    break;
                }
                if (!firstLine) {
                    definition.metadata.description.push_back('\n');
                }
                definition.metadata.description += lines[cursor++];
                firstLine = false;
            }
            if (!foundEnd) {
                throw std::runtime_error("Unterminated [description] in " + pathToUtf8(globalPath));
            }
        } else if (section == "[usrinfo]") {
            while (cursor < lines.size() && !isSectionHeader(trim(lines[cursor]))) {
                ++cursor;
            }
        } else if (section == "[worldcoordinates]") {
            definition.metadata.hasWorldCoordinates = true;
        } else if (section == "[dynhelperactive]") {
            definition.metadata.hasDynamicHelperActive = true;
        } else if (section == "[realrail]") {
            definition.metadata.hasRealRail = true;
        } else if (section == "[LHT]") {
            definition.metadata.hasLeftHandTraffic = true;
        } else if (section == "[useLowAIList]") {
            definition.metadata.useLowAiList = true;
        } else if (section == "[AIPriorityScheduled]") {
            const std::string value = readOptionalValue();
            int priorityLimit = 0;
            if (!parseInteger(value, priorityLimit) || priorityLimit < 0 || priorityLimit > 255) {
                definition.diagnostics.warning(
                    sectionLine + 1, "AIPriorityScheduled",
                    "expected an integer from 0 through 255; keeping the default of 1");
            } else {
                definition.metadata.aiPriorityScheduled = priorityLimit;
            }
        } else if (section == "[AIPassFactor]") {
            const std::string value = readOptionalValue();
            double factorPercent = 0.0;
            if (!parseReal(value, factorPercent) || !std::isfinite(factorPercent) ||
                factorPercent < 0.0) {
                definition.diagnostics.warning(
                    sectionLine + 1, "AIPassFactor",
                    "expected a finite non-negative percentage; keeping the current value");
            } else {
                definition.metadata.aiPassengerFactorPercent = factorPercent;
            }
        } else if (section == "[AIMaxCountRandom]") {
            const std::string value = readOptionalValue();
            double factorPercent = 0.0;
            if (!parseReal(value, factorPercent) || !std::isfinite(factorPercent) ||
                factorPercent < 0.0) {
                definition.diagnostics.warning(
                    sectionLine + 1, "AIMaxCountRandom",
                    "expected a finite non-negative percentage; keeping the current value");
            } else {
                definition.metadata.aiMaxCountRandomPercent = factorPercent;
            }
        } else if (section == "[backgroundimage]") {
            readMetadataFields(definition.metadata.backgroundImage, "backgroundimage");
            definition.metadata.hasBackgroundImage = true;
        } else if (section == "[mapcam]") {
            readMetadataFields(definition.metadata.mapCamera, "mapcam");
            definition.metadata.hasMapCamera = true;
        } else if (section == "[moneysystem]") {
            definition.metadata.moneySystem = readOptionalValue();
        } else if (section == "[ticketpack]") {
            definition.metadata.ticketPack = readOptionalValue();
        } else if (section == "[repair_time_min]") {
            definition.metadata.repairTimeMin = readOptionalValue();
        } else if (section == "[years]") {
            readMetadataFields(definition.metadata.years, "years");
        } else if (section == "[realyearoffset]") {
            definition.metadata.realYearOffset = readOptionalValue();
        } else if (section == "[standarddepot]") {
            definition.metadata.standardDepot = readOptionalValue();
        } else if (section == "[startdate]") {
            recordMapEnvironmentStartDate(definition, readOptionalValue(), globalPath,
                                          sectionLine + 1);
        } else if (section == "[addseason]") {
            MapSeasonDefinition season;
            if (sectionLine > 0) {
                season.label = trim(lines[sectionLine - 1]);
            }
            if (!season.label.ends_with(':')) {
                definition.diagnostics.warning(sectionLine + 1, "addseason",
                                               "expected a preceding season label ending in ':'");
            }
            readMetadataFields(season.fields, "addseason");
            definition.metadata.seasons.push_back(std::move(season));
        } else if (section == "[trafficdensity_road]") {
            std::array<std::string, 2> values;
            readMetadataFields(values, "trafficdensity_road");
            MapTrafficDensityPoint point;
            if (parseReal(values[0], point.hour) && point.hour >= 0.0 && point.hour <= 24.0 &&
                parseReal(values[1], point.density) && point.density >= 0.0) {
                definition.aiTraffic.roadDensity.push_back(point);
            } else {
                definition.diagnostics.warning(sectionLine + 1, "trafficdensity_road",
                                               "invalid time or density value");
            }
            definition.metadata.roadTrafficDensity.push_back(std::move(values));
        } else if (section == "[trafficdensity_passenger]") {
            std::array<std::string, 2> values;
            readMetadataFields(values, "trafficdensity_passenger");
            MapTrafficDensityPoint point;
            if (parseReal(values[0], point.hour) && point.hour >= 0.0 && point.hour <= 24.0 &&
                parseReal(values[1], point.density) && point.density >= 0.0) {
                definition.aiTraffic.passengerDensity.push_back(point);
            } else {
                definition.diagnostics.warning(sectionLine + 1, "trafficdensity_passenger",
                                               "invalid time or density value");
            }
            definition.metadata.passengerTrafficDensity.push_back(std::move(values));
        } else if (section == "[groundtex]") {
            GroundTextureDefinition groundTexture;
            groundTexture.texturePath = readField(lines, cursor, globalPath, "groundtex");
            groundTexture.detailTexturePath = readField(lines, cursor, globalPath, "groundtex");
            for (std::string& parameter : groundTexture.parameters) {
                parameter = readField(lines, cursor, globalPath, "groundtex");
            }
            if (groundTexture.texturePath.empty()) {
                throw std::runtime_error("Empty base texture in [groundtex] in " +
                                         pathToUtf8(globalPath));
            }
            definition.groundTextures.push_back(std::move(groundTexture));
        } else if (section == "[entrypoints]") {
            const std::string countText = readField(lines, cursor, globalPath, "entrypoints");
            int count = 0;
            if (!parseInteger(countText, count) || count < 0 || count > 100000) {
                throw std::runtime_error("Invalid [entrypoints] count in " +
                                         pathToUtf8(globalPath));
            }
            definition.entryPoints.reserve(static_cast<std::size_t>(count));
            for (int index = 0; index < count; ++index) {
                MapEntryPoint entryPoint;
                for (std::string& field : entryPoint.rawFields) {
                    field = readField(lines, cursor, globalPath, "entrypoints");
                }
                if (!parseInteger(entryPoint.rawFields[0], entryPoint.objectOnTileIndex) ||
                    !parseInteger(entryPoint.rawFields[1], entryPoint.id) ||
                    !parseInteger(entryPoint.rawFields[10], entryPoint.tileIndex)) {
                    throw std::runtime_error("Invalid integer in [entrypoints] record " +
                                             std::to_string(index) + " in " +
                                             pathToUtf8(globalPath));
                }
                entryPoint.name = entryPoint.rawFields[11];
                definition.entryPoints.push_back(std::move(entryPoint));
            }
        } else if (section == "[map]") {
            const std::string xText = readField(lines, cursor, globalPath, "map");
            const std::string yText = readField(lines, cursor, globalPath, "map");
            const std::string filename = readField(lines, cursor, globalPath, "map");
            MapTileReference tile;
            if (!parseInteger(xText, tile.x) || !parseInteger(yText, tile.y)) {
                throw std::runtime_error("Invalid tile coordinates in [map] in " +
                                         pathToUtf8(globalPath));
            }
            int filenameX = 0;
            int filenameY = 0;
            parseTileFilename(filename, filenameX, filenameY);
            if (filenameX != tile.x || filenameY != tile.y) {
                definition.diagnostics.warning(
                    sectionLine + 1, "map",
                    "[map] coordinates do not match tile filename; manifest coordinates used: " +
                        filename);
            }
            const std::uint64_t key =
                (static_cast<std::uint64_t>(static_cast<std::uint32_t>(tile.x)) << 32U) |
                static_cast<std::uint32_t>(tile.y);
            const auto existingTile = tileIndicesByCoordinates.find(key);
            if (existingTile != tileIndicesByCoordinates.end()) {
                definition.diagnostics.warning(
                    sectionLine + 1, "map",
                    "duplicate tile record ignored; tile index aliases the first occurrence: " +
                        filename);
                tileOrdinalToUniqueIndex.push_back(existingTile->second);
                continue;
            }
            tile.textPath = mapDirectory / pathFromUtf8(filename);
            if (!std::filesystem::is_regular_file(tile.textPath)) {
                definition.diagnostics.warning(sectionLine + 1, "map",
                                               "listed map tile does not exist: " +
                                                   pathToUtf8(tile.textPath));
                tileOrdinalToUniqueIndex.push_back(missingTileIndex);
                continue;
            }
            tile.terrainPath = pathWithSuffix(tile.textPath, ".terrain");
            tile.hasTerrainFile = std::filesystem::is_regular_file(tile.terrainPath);
            tile.waterPath = pathWithSuffix(tile.textPath, ".water");
            tile.hasWaterFile = std::filesystem::is_regular_file(tile.waterPath);
            tile.lightmapPath = pathWithSuffix(tile.textPath, ".LM.bmp");
            tile.hasLightmapFile = std::filesystem::is_regular_file(tile.lightmapPath);
            tile.terrainReadinessPath = pathWithSuffix(tile.textPath, ".terrain_0.rdy");
            tile.hasTerrainReadinessFile =
                std::filesystem::is_regular_file(tile.terrainReadinessPath);
            const auto sidecars = groundTextureSidecarsByTile.find(lowerAscii(filename));
            if (sidecars != groundTextureSidecarsByTile.end()) {
                tile.groundTextureSidecars = sidecars->second;
            }
            tileIndicesByCoordinates.emplace(key, definition.tiles.size());
            definition.tiles.push_back(std::move(tile));
            tileOrdinalToUniqueIndex.push_back(definition.tiles.size() - 1);
        } else if (isSectionHeader(section)) {
            openbus::config::logUnhandledConfigurationTag("global.cfg", globalPath, sectionLine + 1,
                                                          section.substr(1, section.size() - 2),
                                                          "section is not implemented");
            definition.diagnostics.warning(sectionLine + 1, section.substr(1, section.size() - 2),
                                           "global.cfg section is not implemented");
            MapOpaqueSection opaqueSection;
            opaqueSection.keyword = section.substr(1, section.size() - 2);
            opaqueSection.sectionLine = sectionLine + 1;
            opaqueSection.sourcePath = globalPath;
            while (cursor < lines.size() && !isSectionHeader(trim(lines[cursor]))) {
                opaqueSection.payloadLines.push_back(lines[cursor++]);
            }
            definition.unsupportedSections.push_back(std::move(opaqueSection));
        }
    }
    const std::filesystem::path environmentDirectory = mapDirectory / "environment";
    loadMapEnvironmentConfigFile(definition, environmentDirectory / "sky.cfg");
    loadMapEnvironmentConfigFile(definition, environmentDirectory / "clouds.cfg");
    manifestTrace.finish();

    if (definition.tiles.empty() && (!allowAllTilesMissing || tileOrdinalToUniqueIndex.empty())) {
        throw std::runtime_error("No [map] tile records found in " + pathToUtf8(globalPath));
    }
    std::vector<int> tileRows;
    tileRows.reserve(definition.tiles.size());
    for (const MapTileReference& tile : definition.tiles) {
        tileRows.push_back(tile.y);
    }
    if (!tileRows.empty()) {
        definition.coordinates =
            MapCoordinates::forRows(definition.metadata.hasWorldCoordinates, std::move(tileRows));
    }
    std::erase_if(definition.entryPoints, [&](const MapEntryPoint& entryPoint) {
        if (entryPoint.tileIndex >= 0 &&
            static_cast<std::size_t>(entryPoint.tileIndex) < tileOrdinalToUniqueIndex.size() &&
            tileOrdinalToUniqueIndex[static_cast<std::size_t>(entryPoint.tileIndex)] ==
                missingTileIndex) {
            definition.diagnostics.warning(0, "entrypoints",
                                           "entry point references a missing tile; ignored");
            return true;
        }
        return false;
    });
    openbus::rendering::TraceScope entryPointTrace("map", "MapConfigLoader.resolveEntryPoints");
    for (MapEntryPoint& entryPoint : definition.entryPoints) {
        if (entryPoint.tileIndex < 0 ||
            static_cast<std::size_t>(entryPoint.tileIndex) >= tileOrdinalToUniqueIndex.size()) {
            throw std::runtime_error("[entrypoints] tile index is outside the [map] list in " +
                                     pathToUtf8(globalPath));
        }
        entryPoint.tileIndex = static_cast<int>(
            tileOrdinalToUniqueIndex[static_cast<std::size_t>(entryPoint.tileIndex)]);
        double localX = 0.0;
        double elevation = 0.0;
        double localY = 0.0;
        double quaternionX = 0.0;
        double quaternionY = 0.0;
        double quaternionZ = 0.0;
        double quaternionW = 0.0;
        if (!parseReal(entryPoint.rawFields[3], localX) ||
            !parseReal(entryPoint.rawFields[4], elevation) ||
            !parseReal(entryPoint.rawFields[5], localY) ||
            !parseReal(entryPoint.rawFields[6], quaternionX) ||
            !parseReal(entryPoint.rawFields[7], quaternionY) ||
            !parseReal(entryPoint.rawFields[8], quaternionZ) ||
            !parseReal(entryPoint.rawFields[9], quaternionW)) {
            throw std::runtime_error("Invalid position or orientation in [entrypoints] record in " +
                                     pathToUtf8(globalPath));
        }
        const double quaternionNorm =
            std::hypot(std::hypot(quaternionX, quaternionY), std::hypot(quaternionZ, quaternionW));
        if (quaternionNorm <= std::numeric_limits<double>::epsilon()) {
            throw std::runtime_error("Zero orientation quaternion in [entrypoints] record in " +
                                     pathToUtf8(globalPath));
        }
        quaternionX /= quaternionNorm;
        quaternionY /= quaternionNorm;
        quaternionZ /= quaternionNorm;
        quaternionW /= quaternionNorm;
        // OMSI global.cfg quaternions are in the source basis (east, up, north),
        // where forward is +Z. Rotate that forward vector, then project it into
        // the simulation's (east, north) plane. Simulation yaw zero points east
        // and positive yaw turns counter-clockwise toward north.
        const double forwardEast = 2.0 * (quaternionX * quaternionZ + quaternionW * quaternionY);
        const double forwardNorth =
            1.0 - 2.0 * (quaternionX * quaternionX + quaternionY * quaternionY);
        if (std::hypot(forwardEast, forwardNorth) <= std::numeric_limits<double>::epsilon()) {
            throw std::runtime_error("Vertical orientation in [entrypoints] record in " +
                                     pathToUtf8(globalPath));
        }
        const MapTileReference& tile = definition.tiles[entryPoint.tileIndex];
        const auto transform = definition.coordinates.tile(tile.x, tile.y);
        const auto position = transform.toWorld(localX, localY);
        entryPoint.placement = {
            {position[0], position[1], elevation},
            std::atan2(forwardNorth * transform.scaleY, forwardEast * transform.scaleX) * 180.0 /
                3.14159265358979323846};
    }
    entryPointTrace.finish();
    static constexpr std::array<std::string_view, 4> standardAiListNames = {
        "ailists.cfg", "ailists_#upd.cfg", "ailists_#low.cfg", "ailists_#low_#upd.cfg"};
    static constexpr std::array<std::string_view, 4> lowAiListNames = {
        "ailists_#low.cfg", "ailists_#low_#upd.cfg", "ailists.cfg", "ailists_#upd.cfg"};
    const auto& aiListNames =
        definition.metadata.useLowAiList ? lowAiListNames : standardAiListNames;
    std::filesystem::path aiListPath;
    for (const std::string_view aiListName : aiListNames) {
        std::filesystem::path candidate = mapDirectory / std::string(aiListName);
        if (std::filesystem::is_regular_file(candidate)) {
            aiListPath = std::move(candidate);
            break;
        }
    }
    mapLog.Log("Manifest parsed: " + std::to_string(definition.tiles.size()) +
               " tiles; loading AI lists and population schedules.");
    openbus::rendering::TraceScope trafficTrace("map", "MapConfigLoader.loadTrafficSchedules");
    if (!aiListPath.empty()) {
        openbus::rendering::TraceScope aiListTrace("map",
                                                   "MapConfigLoader.loadTrafficSchedules.aiList");
        parseAiListFile(aiListPath, definition.aiTraffic);
    }
    const std::filesystem::path unscheduledGroupsPath = mapDirectory / "unsched_vehgroups.txt";
    if (std::filesystem::is_regular_file(unscheduledGroupsPath)) {
        openbus::rendering::TraceScope groupsTrace(
            "map", "MapConfigLoader.loadTrafficSchedules.unscheduledGroups");
        parseUnscheduledVehicleGroups(unscheduledGroupsPath, definition.aiTraffic);
        for (const MapAiVehicleGroup& group : definition.aiTraffic.vehicleGroups) {
            if (!isSupportedRoadAiGroup(group.name)) {
                continue;
            }
            const bool groupIndexFound = std::any_of(
                definition.aiTraffic.unscheduledVehicleGroupNames.begin(),
                definition.aiTraffic.unscheduledVehicleGroupNames.end(),
                [&](const std::string& name) {
                    return canonicalAiRoadGroupName(name) == canonicalAiRoadGroupName(group.name);
                });
            if (!groupIndexFound) {
                definition.diagnostics.warning(
                    0, "unsched_vehgroups.txt",
                    "no population group matches AI-list group '" + group.name +
                        "'; ailists.cfg order will be used for its density schedule");
            }
        }
    } else if (!definition.aiTraffic.vehicleGroups.empty()) {
        definition.diagnostics.warning(
            0, "unsched_vehgroups.txt",
            "dynamic unscheduled density targets use ailists.cfg order because the map's "
            "population group table is unavailable");
    }
    const std::filesystem::path unscheduledTrafficDensityPath =
        mapDirectory / "unsched_trafficdens.txt";
    if (std::filesystem::is_regular_file(unscheduledTrafficDensityPath)) {
        openbus::rendering::TraceScope densityTrace(
            "map", "MapConfigLoader.loadTrafficSchedules.unscheduledDensities");
        parseUnscheduledTrafficDensities(unscheduledTrafficDensityPath, definition.aiTraffic,
                                         definition.diagnostics);
    }
    const std::filesystem::path holidaysPath = mapDirectory / "Holidays.txt";
    if (std::filesystem::is_regular_file(holidaysPath)) {
        openbus::rendering::TraceScope holidaysTrace(
            "map", "MapConfigLoader.loadTrafficSchedules.holidays");
        detail::parseMapAiTrafficHolidays(holidaysPath, definition.aiTraffic,
                                          definition.diagnostics);
    }
    mapLog.Log("Loading AI timetables: " + pathToUtf8(mapDirectory / "TTData"));
    openbus::rendering::TraceScope timetablesTrace(
        "map", "MapConfigLoader.loadTrafficSchedules.timetables");
    parseAiTimetableRoutes({{mapDirectory / "TTData", {}}}, definition.aiTraffic,
                           definition.diagnostics);
    mapLog.Log("AI timetables loaded; loading driver and pedestrian lists.");
    const std::filesystem::path driverListPath = mapDirectory / "drivers.txt";
    if (std::filesystem::is_regular_file(driverListPath)) {
        openbus::rendering::TraceScope driversTrace("map",
                                                    "MapConfigLoader.loadTrafficSchedules.drivers");
        parseDriverListFile(driverListPath, definition.aiTraffic);
    }
    const std::filesystem::path humanListPath = mapDirectory / "humans.txt";
    if (std::filesystem::is_regular_file(humanListPath)) {
        openbus::rendering::TraceScope humansTrace("map",
                                                   "MapConfigLoader.loadTrafficSchedules.humans");
        parseHumanListFile(humanListPath, definition.aiTraffic);
    }
    trafficTrace.finish();
    mapLog.Log("Map manifest and traffic configuration loaded in " +
               std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - loadStart)
                                  .count()) +
               " ms.");
    return definition;
}

MapTicketPackDefinition loadMapTicketPackDefinition(const std::filesystem::path& ticketPackPath) {
    if (!std::filesystem::is_regular_file(ticketPackPath)) {
        throw std::runtime_error("Ticket pack is missing: " + pathToUtf8(ticketPackPath));
    }
    const std::vector<std::string> lines = splitLines(decodeText(ticketPackPath));
    MapTicketPackDefinition definition;
    const auto unquote = [](std::string field) {
        if (field.size() >= 2 && field.front() == '"' && field.back() == '"') {
            field = field.substr(1, field.size() - 2);
        }
        return field;
    };
    const auto readFields = [&](std::size_t lineIndex) {
        std::vector<std::string> fields;
        std::size_t next = lineIndex + 1;
        while (next < lines.size() && !isSectionHeaderLine(trim(lines[next]))) {
            const std::string field = trim(lines[next++]);
            if (field.empty() || field.starts_with("#") || field.starts_with(";") ||
                field.starts_with("//")) {
                continue;
            }
            fields.push_back(field);
        }
        return std::pair{std::move(fields), next};
    };
    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        const std::string section = lowerAscii(trim(lines[lineIndex]));
        if (section == "[ticketpack]") {
            auto [fields, next] = readFields(lineIndex);
            std::array<double, 4> values{};
            const std::size_t fieldCount = std::min(fields.size(), values.size());
            bool valid = !fields.empty();
            for (std::size_t field = 0; field < fieldCount; ++field) {
                valid = parseReal(fields[field], values[field]) && values[field] >= 0.0 &&
                        values[field] <= 1.0 && valid;
            }
            if (fields.size() == 1 && valid) {
                definition.ticketBuyProbability = values[0];
            } else if (fields.size() == values.size() && valid) {
                definition.stamperProbability = values[0];
                definition.ticketBuyProbability = values[1];
                definition.chattiness = values[2];
                definition.whingeProbability = values[3];
            } else {
                definition.diagnostics.warning(lineIndex + 1, "ticketpack",
                                               "invalid or incomplete ticket-pack properties in " +
                                                   pathToUtf8(ticketPackPath.filename()));
            }
            if (next > lineIndex + 1) {
                lineIndex = next - 1;
            }
        } else if (section == "[ticket]") {
            auto [fields, next] = readFields(lineIndex);
            MapTicketDefinition ticket;
            bool valid = false;
            if (fields.size() == 7) {
                valid = !fields[0].empty() && !fields[1].empty() &&
                        parseInteger(fields[2], ticket.maxStations) && ticket.maxStations >= 0 &&
                        parseReal(fields[3], ticket.ageMin) && ticket.ageMin >= 0.0 &&
                        parseReal(fields[4], ticket.ageMax) && ticket.ageMax >= ticket.ageMin &&
                        parseReal(fields[5], ticket.value) && ticket.value >= 0.0 &&
                        ticket.value <= static_cast<double>((std::numeric_limits<float>::max)());
                if (valid) {
                    ticket.name = unquote(std::move(fields[0]));
                    ticket.englishName = unquote(std::move(fields[1]));
                    ticket.displayString = unquote(std::move(fields[6]));
                    ticket.displayValue = ticket.displayString;
                }
            } else if (fields.size() == 4) {
                valid = !fields[0].empty() && parseReal(fields[2], ticket.value) &&
                        ticket.value >= 0.0 &&
                        ticket.value <= static_cast<double>((std::numeric_limits<float>::max)()) &&
                        parseInteger(fields[3], ticket.type) && ticket.type >= 0;
                if (valid) {
                    ticket.name = unquote(std::move(fields[0]));
                    ticket.displayValue = unquote(std::move(fields[1]));
                    ticket.displayString = ticket.displayValue;
                    ticket.englishName = ticket.name;
                }
            }
            if (valid) {
                definition.tickets.push_back(std::move(ticket));
            } else {
                definition.diagnostics.warning(lineIndex + 1, "ticket",
                                               "invalid or incomplete ticket entry in " +
                                                   pathToUtf8(ticketPackPath.filename()));
            }
            if (next > lineIndex + 1) {
                lineIndex = next - 1;
            }
        } else if (isSectionHeaderLine(section)) {
            definition.diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                           "unsupported ticket-pack section");
        } else {
            continue;
        }
    }
    return definition;
}

MapCurrencyDefinition loadMapCurrencyDefinition(const std::filesystem::path& currencyPath) {
    if (!std::filesystem::is_regular_file(currencyPath)) {
        throw std::runtime_error("Currency configuration is missing: " + pathToUtf8(currencyPath));
    }
    const std::vector<std::string> lines = splitLines(decodeText(currencyPath));
    const auto isTemplatePlaceholder = [](const std::string& value) {
        const std::string field = trim(value);
        return field.size() >= 2 && field.front() == '{' && field.back() == '}';
    };
    MapCurrencyDefinition definition;
    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        const std::string section = lowerAscii(trim(lines[lineIndex]));
        if (section == "[currency]") {
            std::size_t next = lineIndex + 1;
            while (next < lines.size() && trim(lines[next]).empty()) {
                ++next;
            }
            if (next + 1 < lines.size() && !isSectionHeaderLine(trim(lines[next])) &&
                !isSectionHeaderLine(trim(lines[next + 1]))) {
                const std::string name = trim(lines[next]);
                const std::string mode = trim(lines[next + 1]);
                if (!isTemplatePlaceholder(name) || !isTemplatePlaceholder(mode)) {
                    definition.name = name;
                    definition.mode = mode;
                }
                lineIndex = next + 1;
            } else {
                definition.diagnostics.warning(lineIndex + 1, "currency",
                                               "incomplete currency header in " +
                                                   pathToUtf8(currencyPath.filename()));
            }
        } else if (section == "[coin]" || section == "[bill]") {
            std::size_t next = lineIndex + 1;
            while (next < lines.size() && trim(lines[next]).empty()) {
                ++next;
            }
            double value = 0.0;
            if (next + 1 < lines.size() && !isSectionHeaderLine(trim(lines[next])) &&
                !isSectionHeaderLine(trim(lines[next + 1]))) {
                const std::string modelPath = trim(lines[next]);
                const std::string valueText = trim(lines[next + 1]);
                if (isTemplatePlaceholder(modelPath) && isTemplatePlaceholder(valueText)) {
                    lineIndex = next + 1;
                    continue;
                }
                if (parseReal(valueText, value) && value > 0.0 &&
                    value <= static_cast<double>((std::numeric_limits<float>::max)())) {
                    auto& items = section == "[coin]" ? definition.coins : definition.bills;
                    items.push_back({modelPath, value});
                    lineIndex = next + 1;
                    continue;
                }
            }
            const std::string keyword = section == "[coin]" ? "coin" : "bill";
            definition.diagnostics.warning(lineIndex + 1, keyword,
                                           "invalid or incomplete " + keyword + " entry in " +
                                               pathToUtf8(currencyPath.filename()));
        } else if (isSectionHeaderLine(section)) {
            definition.diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                           "unsupported currency section");
        }
    }
    return definition;
}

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
    if (ordinalSuffix.empty() || groundTextureCount < 2) {
        return std::nullopt;
    }
    std::size_t index = 0;
    const auto parsed =
        std::from_chars(ordinalSuffix.data(), ordinalSuffix.data() + ordinalSuffix.size(), index);
    if (parsed.ec != std::errc{} || parsed.ptr != ordinalSuffix.data() + ordinalSuffix.size() ||
        index == 0 || index > groundTextureCount) {
        return std::nullopt;
    }
    // Existing maps use the suffix directly for non-base records (1..N-1).
    // Some maps also emit the terminal suffix N for their final record N-1.
    return index == groundTextureCount ? groundTextureCount - 1 : index;
}

namespace {

std::optional<double>
evaluateTrafficDensityAtHour(const std::vector<MapTrafficDensityPoint>& schedule, double hour,
                             bool allowDuplicateTimes) {
    if (!std::isfinite(hour) || hour < 0.0 || hour > 24.0) {
        throw std::invalid_argument("Map traffic density lookup hour must be in [0, 24]");
    }

    if (schedule.empty()) {
        return std::nullopt;
    }
    for (std::size_t index = 0; index < schedule.size(); ++index) {
        const MapTrafficDensityPoint& point = schedule[index];
        if (!std::isfinite(point.hour) || point.hour < 0.0 || point.hour > 24.0 ||
            !std::isfinite(point.density) || point.density < 0.0 ||
            (index > 0 && (point.hour < schedule[index - 1].hour ||
                           (!allowDuplicateTimes && point.hour == schedule[index - 1].hour)))) {
            return std::nullopt;
        }
    }
    if (allowDuplicateTimes) {
        for (std::size_t index = 1; index < schedule.size(); ++index) {
            const MapTrafficDensityPoint& leftPoint = schedule[index - 1];
            const MapTrafficDensityPoint& rightPoint = schedule[index];
            if (leftPoint.hour == rightPoint.hour && hour == rightPoint.hour) {
                return std::midpoint(leftPoint.density, rightPoint.density);
            }
        }
    }
    if (hour <= schedule.front().hour) {
        return schedule.front().density;
    }
    if (hour >= schedule.back().hour) {
        return schedule.back().density;
    }
    const auto right = std::upper_bound(schedule.begin(), schedule.end(), hour,
                                        [](double targetHour, const MapTrafficDensityPoint& point) {
                                            return targetHour < point.hour;
                                        });
    const MapTrafficDensityPoint& leftPoint = *(right - 1);
    const MapTrafficDensityPoint& rightPoint = *right;
    const double fraction = (hour - leftPoint.hour) / (rightPoint.hour - leftPoint.hour);
    return leftPoint.density + (rightPoint.density - leftPoint.density) * fraction;
}

} // namespace

std::optional<double> mapTrafficDensityAtHour(const std::vector<MapTrafficDensityPoint>& schedule,
                                              double hour) {
    return evaluateTrafficDensityAtHour(schedule, hour, false);
}

std::optional<double>
mapGlobalTrafficDensityAtHour(const std::vector<MapTrafficDensityPoint>& schedule, double hour) {
    return evaluateTrafficDensityAtHour(schedule, hour, true);
}

std::size_t
mapMaximumTrafficPopulationForDensitySchedule(std::size_t basePopulation,
                                              const std::vector<MapTrafficDensityPoint>& schedule,
                                              double densityMultiplier, double factorPercent) {
    const auto populationForDensity = [&](std::optional<double> density) {
        const std::optional<double> scaledDensity =
            mapScaleTrafficDensityByPercent(density, factorPercent);
        return mapTrafficPopulationForDensity(basePopulation,
                                              scaledDensity.value_or(1.0) * densityMultiplier);
    };
    const std::size_t fallback = populationForDensity(std::nullopt);
    if (schedule.empty() || !std::isfinite(schedule.front().hour) || schedule.front().hour < 0.0 ||
        schedule.front().hour > 24.0) {
        return fallback;
    }

    const std::optional<double> firstDensity =
        mapGlobalTrafficDensityAtHour(schedule, schedule.front().hour);
    if (!firstDensity.has_value()) {
        return fallback;
    }

    std::size_t maximum = populationForDensity(firstDensity);
    for (const MapTrafficDensityPoint& point : schedule) {
        const std::optional<double> density = mapGlobalTrafficDensityAtHour(schedule, point.hour);
        if (!density.has_value()) {
            return maximum;
        }
        maximum = std::max(maximum, populationForDensity(density));
    }
    return maximum;
}

std::optional<double> mapScaleTrafficDensityByPercent(std::optional<double> density,
                                                      double factorPercent) {
    if (!std::isfinite(factorPercent) || factorPercent < 0.0) {
        throw std::invalid_argument("Map traffic density factor must be finite and non-negative");
    }
    if (!density.has_value()) {
        return std::nullopt;
    }
    if (!std::isfinite(*density) || *density < 0.0) {
        throw std::invalid_argument("Map traffic density must be finite and non-negative");
    }
    const double scaledDensity = *density * (factorPercent / 100.0);
    if (!std::isfinite(scaledDensity)) {
        throw std::overflow_error("Map traffic density factor exceeds the supported range");
    }
    return scaledDensity;
}

std::size_t mapTrafficPopulationForDensity(std::size_t basePopulation,
                                           std::optional<double> density) {
    if (basePopulation == 0) {
        return 0;
    }
    if (!density.has_value()) {
        return basePopulation;
    }
    if (!std::isfinite(*density) || *density < 0.0) {
        throw std::invalid_argument("Map traffic density must be finite and non-negative");
    }
    const long double scaled =
        static_cast<long double>(basePopulation) * static_cast<long double>(*density);
    const long double rounded = std::round(scaled);
    if (!std::isfinite(rounded) ||
        rounded >= std::ldexp(1.0L, std::numeric_limits<std::size_t>::digits)) {
        throw std::overflow_error("Map traffic population exceeds the supported integer range");
    }

    Logger mapLog("Map");
    mapLog.Log("Map traffic population for density: basePopulation = {}" +
               std::to_string(basePopulation));
    mapLog.Log("Map traffic population for density: density = {}" + std::to_string(*density));
    mapLog.Log("Map traffic population for density: scaled = {}" + std::to_string(scaled));
    mapLog.Log("Map traffic population for density: rounded = {}" + std::to_string(rounded));

    return static_cast<std::size_t>(rounded);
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
