#include "map/MapConfigLoader.h"
#include "config/ConfigurationParser.h"
#include "map/MapConfigLoaderInternal.h"
#include "map/traffic/MapAiTrafficLoaderInternal.h"

#include "core/Utf8Path.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::decodeText;
using detail::discoverGroundTextureSidecars;
using detail::isSectionHeaderLine;
using detail::lowerAscii;
using detail::parseAiTimetableRoutes;
using detail::parseChronoDate;
using detail::parseInteger;
using detail::parseReal;
using detail::parseSize;
using detail::pathWithSuffix;
using detail::splitLines;
using detail::TimetableSource;
using detail::trim;
using openbus::pathToUtf8;

namespace {
struct MapChronoDateRange {
    std::chrono::year_month_day start;
    std::optional<std::chrono::year_month_day> end;
};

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

} // namespace openbus::map
