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

#include "map/traffic/MapAiTrafficLoaderInternal.h"

namespace openbus::map {
using detail::appendUtf8;
using detail::checkedIndexToInt;
using detail::decodeActiveCodePageText;
using detail::decodeText;
using detail::discoverGroundTextureSidecars;
using detail::loadMapEnvironmentConfigFile;
using detail::parseChronoDate;
using detail::parseEditorObjectNumber;
using detail::parseInteger;
using detail::parseReal;
using detail::parseSize;
using detail::pathFromUtf8;
using detail::pathWithSuffix;
using detail::readField;
using detail::readU32;
using detail::recordMapEnvironmentStartDate;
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

} // namespace

MapGroundTextureSidecarsByTile
discoverMapGroundTextureSidecars(const std::filesystem::path& mapDirectory, std::error_code& error,
                                 std::vector<MapGroundTextureSidecarIssue>* nonRegularSidecars) {
    return detail::discoverGroundTextureSidecars(mapDirectory, &error, nonRegularSidecars);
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

} // namespace openbus::map
