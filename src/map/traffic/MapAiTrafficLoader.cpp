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
using detail::canonicalAiRoadGroupName;
using detail::checkedIndexToInt;
using detail::decodeActiveCodePageText;
using detail::decodeText;
using detail::isLegacySupportedRoadAiGroup;
using detail::lowerAscii;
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

bool isSupportedRoadAiGroup(std::string_view name) {
    const std::string normalized = canonicalAiRoadGroupName(std::string(name));
    return normalized == "normalcars" || normalized == "trucks" || normalized == "commercials" ||
           normalized == "ambulance" || normalized == "emergency" || normalized == "taxi";
}

bool isSectionHeaderLine(const std::string& value) {
    return value.size() > 2 && value.front() == '[' && value.back() == ']';
}

bool isIgnoredAiListLine(const std::string& value) {
    return value.empty() || value.starts_with("#") || value.starts_with(";") ||
           value.starts_with("//");
}

bool isAiListTemplateLine(const std::string& value) {
    return (value.starts_with("<") && value.find('>') != std::string::npos) ||
           value.starts_with("0 = all days");
}

bool hasExtension(const std::string& assetPath, std::string_view extension) {
    const std::string normalizedPath = lowerAscii(assetPath);
    const std::string normalizedExtension = lowerAscii(std::string(extension));
    return normalizedPath.size() >= normalizedExtension.size() &&
           normalizedPath.compare(normalizedPath.size() - normalizedExtension.size(),
                                  normalizedExtension.size(), normalizedExtension) == 0;
}

std::optional<std::string> parseAiVehicleAssetPath(const std::string& sourceLine, bool allowOvh) {
    const std::string line = trim(sourceLine);
    if (isIgnoredAiListLine(line)) {
        return std::nullopt;
    }
    const std::string normalizedLine = lowerAscii(line);
    std::size_t extensionPosition = normalizedLine.find(".bus");
    std::size_t extensionLength = 4;
    const std::size_t ovhPosition = allowOvh ? normalizedLine.find(".ovh") : std::string::npos;
    if (ovhPosition != std::string::npos &&
        (extensionPosition == std::string::npos || ovhPosition < extensionPosition)) {
        extensionPosition = ovhPosition;
        extensionLength = 4;
    }
    if (extensionPosition == std::string::npos) {
        return std::nullopt;
    }
    const std::size_t assetEnd = extensionPosition + extensionLength;
    if (assetEnd < line.size() && line[assetEnd] != ' ' && line[assetEnd] != '\t') {
        return std::nullopt;
    }
    return trim(line.substr(0, assetEnd));
}

std::optional<std::string> parseAiTrainAssetPath(const std::string& sourceLine) {
    const std::string line = trim(sourceLine);
    if (isIgnoredAiListLine(line)) {
        return std::nullopt;
    }
    const std::string normalizedLine = lowerAscii(line);
    const std::size_t extensionPosition = normalizedLine.find(".zug");
    if (extensionPosition == std::string::npos) {
        return std::nullopt;
    }
    const std::size_t assetEnd = extensionPosition + 4;
    if (assetEnd < line.size() && line[assetEnd] != ' ' && line[assetEnd] != '\t') {
        return std::nullopt;
    }
    return trim(line.substr(0, assetEnd));
}

std::optional<int> parseAiBusTypeSection(const std::string& section) {
    constexpr std::string_view prefix = "[aigroup_depot_typgroup_";
    const std::string normalized = lowerAscii(section);
    if (!normalized.starts_with(prefix) || !normalized.ends_with(']')) {
        return std::nullopt;
    }
    const std::string typeText =
        normalized.substr(prefix.size(), normalized.size() - prefix.size() - 1);
    int type = 0;
    if (!parseInteger(typeText, type)) {
        return std::nullopt;
    }
    return type;
}

MapAiVehicleGroup parseAiVehicleGroupSection(const std::vector<std::string>& lines,
                                             std::size_t& cursor,
                                             std::vector<std::string>* trainAssetPaths) {
    MapAiVehicleGroup group;
    while (cursor < lines.size()) {
        const std::string& sourceLine = lines[cursor];
        const std::string line = trim(sourceLine);
        if (isSectionHeaderLine(line)) {
            if (lowerAscii(line) == "[end]") {
                ++cursor;
            }
            break;
        }
        ++cursor;
        group.rawLines.push_back(sourceLine);
        if (isIgnoredAiListLine(line)) {
            continue;
        }
        if (const auto trainPath = parseAiTrainAssetPath(sourceLine)) {
            if (trainAssetPaths != nullptr) {
                trainAssetPaths->push_back(*trainPath);
            }
            continue;
        }
        const std::optional<std::string> assetPath = parseAiVehicleAssetPath(sourceLine);
        if (assetPath) {
            group.vehicles.push_back({*assetPath, sourceLine});
        } else if (group.name.empty()) {
            group.name = line;
        } else if (group.hofName.empty()) {
            group.hofName = line;
        }
    }
    return group;
}

void parseAiListFile(const std::filesystem::path& path, MapAiTrafficData& aiTraffic) {
    const std::vector<std::string> lines = splitLines(decodeText(path));
    std::vector<MapAiVehicleEntry> aiListVehicles;
    std::optional<MapAiVehicleGroup> standardRoadGroup;
    std::optional<std::size_t> currentDepotIndex;
    for (std::size_t cursor = 0; cursor < lines.size();) {
        const std::string section = lowerAscii(trim(lines[cursor]));
        ++cursor;
        if (section == "[ailist]") {
            MapAiVehicleGroup group;
            group.name = "NormalCars";
            while (cursor < lines.size()) {
                const std::string& sourceLine = lines[cursor];
                if (isSectionHeaderLine(trim(sourceLine))) {
                    break;
                }
                ++cursor;
                if (const auto trainPath = parseAiTrainAssetPath(sourceLine)) {
                    aiTraffic.trainAssetPaths.push_back(*trainPath);
                    continue;
                }
                const std::optional<std::string> assetPath = parseAiVehicleAssetPath(sourceLine);
                if (!assetPath) {
                    continue;
                }
                MapAiVehicleEntry entry{*assetPath, sourceLine};
                aiListVehicles.push_back(entry);
                group.rawLines.push_back(sourceLine);
                group.vehicles.push_back(std::move(entry));
            }
            if (!group.vehicles.empty()) {
                standardRoadGroup = std::move(group);
            }
            currentDepotIndex.reset();
            continue;
        }
        if (section == "[aigroup_2]") {
            currentDepotIndex.reset();
            MapAiVehicleGroup group =
                parseAiVehicleGroupSection(lines, cursor, &aiTraffic.trainAssetPaths);
            if (!group.vehicles.empty()) {
                aiTraffic.vehicleGroups.push_back(std::move(group));
            }
            continue;
        }

        if (section == "[aigroup_depot_typgroup]") {
            MapAiBusTypeDefinition definition;
            definition.depotIndex = currentDepotIndex;
            bool hasType = false;
            while (cursor < lines.size()) {
                const std::string& sourceLine = lines[cursor];
                const std::string line = trim(sourceLine);
                if (isSectionHeaderLine(line)) {
                    if (lowerAscii(line) == "[end]") {
                        ++cursor;
                    }
                    break;
                }
                ++cursor;
                definition.rawLines.push_back(sourceLine);
                if (isIgnoredAiListLine(line)) {
                    continue;
                }
                if (!hasType) {
                    hasType = parseInteger(line, definition.type);
                    if (hasType && definition.type >= 0 &&
                        static_cast<std::size_t>(definition.type) < aiListVehicles.size()) {
                        const std::string& assetPath =
                            aiListVehicles[static_cast<std::size_t>(definition.type)].assetPath;
                        if (hasExtension(assetPath, ".bus")) {
                            definition.assetPath = assetPath;
                        }
                    }
                }
            }
            if (!definition.assetPath.empty()) {
                const std::size_t definitionIndex = aiTraffic.busTypes.size();
                aiTraffic.busTypes.push_back(std::move(definition));
                if (currentDepotIndex.has_value()) {
                    aiTraffic.depots[*currentDepotIndex].busTypeDefinitionIndices.push_back(
                        definitionIndex);
                }
            }
            continue;
        }

        if (section == "[aigroup_depot]") {
            MapAiDepotDefinition depot;
            while (cursor < lines.size()) {
                const std::string& sourceLine = lines[cursor];
                const std::string line = trim(sourceLine);
                if (isSectionHeaderLine(line)) {
                    break;
                }
                ++cursor;
                depot.rawLines.push_back(sourceLine);
                if (isIgnoredAiListLine(line)) {
                    continue;
                }
                if (depot.name.empty()) {
                    depot.name = line;
                } else if (depot.hofName.empty()) {
                    depot.hofName = line;
                }
            }
            if (!depot.name.empty() || !depot.hofName.empty()) {
                aiTraffic.depots.push_back(std::move(depot));
                currentDepotIndex = aiTraffic.depots.size() - 1;
            } else {
                currentDepotIndex.reset();
            }
            continue;
        }

        const std::optional<int> busType = parseAiBusTypeSection(section);
        if (!busType) {
            currentDepotIndex.reset();
            if (section == "[end]") {
                continue;
            }
            if (isSectionHeaderLine(section)) {
                MapOpaqueSection unsupported;
                unsupported.keyword = section.substr(1, section.size() - 2);
                unsupported.sectionLine = cursor;
                unsupported.sourcePath = path;
                while (cursor < lines.size() && !isSectionHeaderLine(trim(lines[cursor]))) {
                    unsupported.payloadLines.push_back(lines[cursor++]);
                }
                aiTraffic.unsupportedSections.push_back(std::move(unsupported));
            }
            continue;
        }
        MapAiBusTypeDefinition definition;
        definition.type = *busType;
        definition.depotIndex = currentDepotIndex;
        while (cursor < lines.size()) {
            const std::string& sourceLine = lines[cursor];
            const std::string line = trim(sourceLine);
            if (isSectionHeaderLine(line)) {
                if (lowerAscii(line) == "[end]") {
                    ++cursor;
                }
                break;
            }
            ++cursor;
            definition.rawLines.push_back(sourceLine);
            if (!isIgnoredAiListLine(line)) {
                const std::optional<std::string> assetPath =
                    parseAiVehicleAssetPath(sourceLine, false);
                if (assetPath && definition.assetPath.empty()) {
                    definition.assetPath = *assetPath;
                }
            }
        }
        if (!definition.assetPath.empty()) {
            const std::size_t definitionIndex = aiTraffic.busTypes.size();
            aiTraffic.busTypes.push_back(std::move(definition));
            if (currentDepotIndex.has_value()) {
                aiTraffic.depots[*currentDepotIndex].busTypeDefinitionIndices.push_back(
                    definitionIndex);
            }
        }
    }
    if (aiTraffic.vehicleGroups.empty() && standardRoadGroup.has_value()) {
        aiTraffic.vehicleGroups.push_back(std::move(*standardRoadGroup));
    }
}

void parseUnscheduledVehicleGroups(const std::filesystem::path& path, MapAiTrafficData& aiTraffic) {
    const std::vector<std::string> lines = splitLines(decodeText(path));
    for (std::size_t cursor = 0; cursor < lines.size(); ++cursor) {
        if (lowerAscii(trim(lines[cursor])) != "[group]") {
            continue;
        }
        while (++cursor < lines.size()) {
            const std::string name = trim(lines[cursor]);
            if (name.empty() || isIgnoredAiListLine(name)) {
                continue;
            }
            if (isSectionHeaderLine(name)) {
                --cursor;
                break;
            }
            if (name.size() >= 2 && name.front() == '<' && name.back() == '>') {
                while (++cursor < lines.size() && !isSectionHeaderLine(trim(lines[cursor]))) {
                }
                if (cursor < lines.size()) {
                    --cursor;
                }
                break;
            }
            aiTraffic.unscheduledVehicleGroupNames.push_back(name);
            break;
        }
    }
}

void parseUnscheduledTrafficDensities(const std::filesystem::path& path,
                                      MapAiTrafficData& aiTraffic,
                                      ConfigurationDiagnostics& diagnostics) {
    aiTraffic.hasUnscheduledTrafficDensityFile = false;
    const std::vector<std::string> lines = splitLines(decodeText(path));
    std::optional<std::size_t> currentGroup;
    std::optional<std::size_t> currentSchedule;
    bool invalidDaySchedule = false;
    bool skippedTemplateLine = false;
    const auto readValue = [&](std::size_t& cursor) -> std::optional<std::string> {
        while (cursor < lines.size()) {
            const std::string value = trim(lines[cursor++]);
            if (isIgnoredAiListLine(value)) {
                continue;
            }
            if (isAiListTemplateLine(value)) {
                skippedTemplateLine = true;
                continue;
            }
            if (isSectionHeaderLine(value)) {
                --cursor;
                return std::nullopt;
            }
            return value;
        }
        return std::nullopt;
    };

    for (std::size_t cursor = 0; cursor < lines.size();) {
        const std::size_t sectionLine = cursor;
        const std::string section = lowerAscii(trim(lines[cursor++]));
        if (section == "[group]") {
            currentGroup.reset();
            currentSchedule.reset();
            invalidDaySchedule = false;
            skippedTemplateLine = false;
            const auto name = readValue(cursor);
            const auto factorText = readValue(cursor);
            double factor = 0.0;
            if (!name.has_value() || name->empty() || !factorText.has_value() ||
                !parseReal(*factorText, factor) || factor < 0.0) {
                if (!skippedTemplateLine) {
                    diagnostics.warning(sectionLine + 1, "group",
                                        "expected a group name and finite non-negative factor");
                }
                continue;
            }
            aiTraffic.unscheduledTrafficDensityGroups.push_back({*name, factor, {}});
            currentGroup = aiTraffic.unscheduledTrafficDensityGroups.size() - 1;
        } else if (section == "[set_day_of_week]") {
            currentSchedule.reset();
            invalidDaySchedule = true;
            skippedTemplateLine = false;
            const auto maskText = readValue(cursor);
            int mask = 0;
            if (!currentGroup.has_value() || !maskText.has_value() ||
                !parseInteger(*maskText, mask) || mask < 0 || (mask & ~7) != 0) {
                if (!skippedTemplateLine) {
                    diagnostics.warning(sectionLine + 1, "set_day_of_week",
                                        "expected a group and weekday mask from 0 through 7");
                }
                continue;
            }
            aiTraffic.unscheduledTrafficDensityGroups[*currentGroup].schedules.push_back(
                {mask, {}});
            currentSchedule =
                aiTraffic.unscheduledTrafficDensityGroups[*currentGroup].schedules.size() - 1;
            invalidDaySchedule = false;
        } else if (section == "[trafficdensity]") {
            skippedTemplateLine = false;
            const auto hourText = readValue(cursor);
            const auto densityText = readValue(cursor);
            double hour = 0.0;
            double density = 0.0;
            if (!currentGroup.has_value() || !hourText.has_value() || !densityText.has_value() ||
                !parseReal(*hourText, hour) || hour < 0.0 || hour > 24.0 ||
                !parseReal(*densityText, density)) {
                if (!skippedTemplateLine) {
                    diagnostics.warning(sectionLine + 1, "trafficdensity",
                                        "expected a group and finite hour/density values");
                }
                continue;
            }
            if (!currentSchedule.has_value()) {
                if (!invalidDaySchedule) {
                    diagnostics.warning(
                        sectionLine + 1, "trafficdensity",
                        "ignored density point without a preceding [set_day_of_week] record");
                } else {
                    diagnostics.warning(sectionLine + 1, "trafficdensity",
                                        "ignored density point after an invalid weekday mask");
                }
                continue;
            }
            aiTraffic.unscheduledTrafficDensityGroups[*currentGroup]
                .schedules[*currentSchedule]
                .points.push_back({hour, std::max(0.0, density)});
        }
    }

    for (const MapAiTrafficDensityGroup& group : aiTraffic.unscheduledTrafficDensityGroups) {
        for (const MapAiTrafficDensitySchedule& schedule : group.schedules) {
            if (!schedule.points.empty() &&
                !mapTrafficDensityAtHour(schedule.points, schedule.points.front().hour)
                     .has_value()) {
                diagnostics.warning(0, "trafficdensity",
                                    "ignored an invalid or unordered curve for group '" +
                                        group.name + "'");
            }
        }
    }
    aiTraffic.hasUnscheduledTrafficDensityFile = !aiTraffic.unscheduledTrafficDensityGroups.empty();
}

void parseAiTimetableRoutes(const std::vector<TimetableSource>& sources,
                            MapAiTrafficData& aiTraffic, ConfigurationDiagnostics& diagnostics) {
    openbus::rendering::TraceScope discoveryTrace("map",
                                                  "MapConfigLoader.timetables.discoverFiles");
    std::unordered_map<std::string, std::filesystem::path> trackFiles;
    std::unordered_map<std::string, std::filesystem::path> tripsByName;
    std::unordered_map<std::string, std::filesystem::path> linesByName;
    std::unordered_set<std::string> tripFilesWithoutStations;
    std::vector<std::filesystem::path> tripFiles;
    std::vector<std::filesystem::path> lineFiles;
    std::vector<std::filesystem::path> busStopsPaths;
    std::vector<std::filesystem::path> stationLinksPaths;
    for (const auto& source : sources) {
        for (const auto& line : source.deactivatedLines)
            linesByName.erase(lowerAscii(line));
        if (!std::filesystem::is_directory(source.directory))
            continue;
        for (const std::filesystem::directory_entry& entry :
             std::filesystem::directory_iterator(source.directory)) {
            if (!entry.is_regular_file())
                continue;
            const std::string extension = lowerAscii(pathToUtf8(entry.path().extension()));
            const std::string stem = lowerAscii(pathToUtf8(entry.path().stem()));
            if (extension == ".ttr") {
                trackFiles.insert_or_assign(stem, entry.path());
            } else if (extension == ".ttp") {
                tripsByName.insert_or_assign(stem, entry.path());
            } else if (extension == ".ttl") {
                linesByName.insert_or_assign(stem, entry.path());
            } else if (lowerAscii(pathToUtf8(entry.path().filename())) == "busstops.cfg") {
                busStopsPaths.push_back(entry.path());
            } else if (lowerAscii(pathToUtf8(entry.path().filename())) == "stnlinks.cfg") {
                stationLinksPaths.push_back(entry.path());
            }
        }
    }
    for (const auto& [name, path] : tripsByName)
        tripFiles.push_back(path);
    for (const auto& [name, path] : linesByName)
        lineFiles.push_back(path);
    std::sort(tripFiles.begin(), tripFiles.end());
    std::sort(lineFiles.begin(), lineFiles.end());
    discoveryTrace.finish();

    openbus::rendering::TraceScope busStopsTrace("map", "MapConfigLoader.timetables.parseBusStops");
    for (const auto& busStopsPath : busStopsPaths) {
        const std::size_t oldCount = aiTraffic.busStops.size();
        const std::vector<std::string> lines = splitLines(decodeText(busStopsPath));
        for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
            const std::string section = lowerAscii(trim(lines[lineIndex]));
            if (isSectionHeaderLine(section) && section != "[busstop]") {
                diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                    "unsupported timetable section in " +
                                        pathToUtf8(busStopsPath.filename()));
            }
            if (section != "[busstop]") {
                continue;
            }
            std::array<std::string, 7> fields;
            bool complete = true;
            for (std::size_t fieldIndex = 0; fieldIndex < 6; ++fieldIndex) {
                std::string& field = fields[fieldIndex];
                if (++lineIndex >= lines.size()) {
                    complete = false;
                    break;
                }
                if (isSectionHeaderLine(trim(lines[lineIndex]))) {
                    --lineIndex;
                    complete = false;
                    break;
                }
                field = trim(lines[lineIndex]);
            }
            if (complete && lineIndex + 1 < lines.size() &&
                !isSectionHeaderLine(trim(lines[lineIndex + 1]))) {
                fields[6] = trim(lines[++lineIndex]);
            }
            int tileIndex = 0;
            int id = 0;
            bool parametersValid = complete;
            for (std::size_t fieldIndex = 3; parametersValid && fieldIndex < 6; ++fieldIndex) {
                double value = 0.0;
                parametersValid = parseReal(fields[fieldIndex], value);
            }
            if (complete && parametersValid && parseInteger(fields[1], tileIndex) &&
                tileIndex >= 0 && parseInteger(fields[2], id) && id != 0 && !fields[0].empty()) {
                MapAiBusStop stop;
                stop.name = fields[0];
                stop.tileIndex = tileIndex;
                stop.id = id;
                std::copy_n(fields.begin() + 3, stop.remainingFields.size(),
                            stop.remainingFields.begin());
                aiTraffic.busStops.push_back(std::move(stop));
            } else {
                diagnostics.warning(lineIndex + 1, "busstop",
                                    "invalid or incomplete bus-stop record in " +
                                        pathToUtf8(busStopsPath.filename()));
            }
        }
        std::unordered_set<int> overriddenIds;
        for (auto it = aiTraffic.busStops.begin() + static_cast<std::ptrdiff_t>(oldCount);
             it != aiTraffic.busStops.end(); ++it)
            overriddenIds.insert(it->id);
        const auto oldEnd = aiTraffic.busStops.begin() + static_cast<std::ptrdiff_t>(oldCount);
        aiTraffic.busStops.erase(
            std::remove_if(aiTraffic.busStops.begin(), oldEnd,
                           [&](const auto& stop) { return overriddenIds.contains(stop.id); }),
            oldEnd);
    }
    busStopsTrace.finish();

    openbus::rendering::TraceScope stationLinksTrace(
        "map", "MapConfigLoader.timetables.parseStationLinks");
    for (const auto& stationLinksPath : stationLinksPaths) {
        const std::size_t oldCount = aiTraffic.stationLinks.size();
        const std::vector<std::string> lines = splitLines(decodeText(stationLinksPath));
        for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
            const std::string section = lowerAscii(trim(lines[lineIndex]));
            if (section == "[stnlink]") {
                std::array<std::string, 9> fields;
                bool complete = true;
                for (std::string& field : fields) {
                    if (++lineIndex >= lines.size()) {
                        complete = false;
                        break;
                    }
                    if (isSectionHeaderLine(trim(lines[lineIndex]))) {
                        --lineIndex;
                        complete = false;
                        break;
                    }
                    field = trim(lines[lineIndex]);
                }
                MapAiStationLink link;
                bool numericFieldsValid = complete;
                for (std::size_t fieldIndex = 0; numericFieldsValid && fieldIndex < fields.size();
                     ++fieldIndex) {
                    if (fieldIndex == 1 || fieldIndex == 2) {
                        continue;
                    }
                    double value = 0.0;
                    numericFieldsValid = parseReal(fields[fieldIndex], value);
                }
                if (complete && numericFieldsValid && parseInteger(fields[1], link.fromStopId) &&
                    link.fromStopId != 0 && parseInteger(fields[2], link.toStopId) &&
                    link.toStopId != 0) {
                    link.fields = fields;
                    aiTraffic.stationLinks.push_back(std::move(link));
                } else {
                    diagnostics.warning(lineIndex + 1, "StnLink",
                                        "invalid or incomplete station-link record in " +
                                            pathToUtf8(stationLinksPath.filename()));
                }
            } else if (section == "[stnlink_entry]") {
                std::array<std::string, 7> entryValues;
                bool complete = true;
                for (std::string& value : entryValues) {
                    if (++lineIndex >= lines.size()) {
                        complete = false;
                        break;
                    }
                    if (isSectionHeaderLine(trim(lines[lineIndex]))) {
                        --lineIndex;
                        complete = false;
                        break;
                    }
                    value = trim(lines[lineIndex]);
                }
                MapAiStationLink::Entry entry;
                bool numericEntryValid =
                    complete && parseInteger(entryValues[0], entry.splineId) &&
                    entry.splineId != 0 && parseInteger(entryValues[1], entry.pathIndex) &&
                    entry.pathIndex >= 0 && parseInteger(entryValues[2], entry.tileIndex) &&
                    entry.tileIndex >= 0 && parseReal(entryValues[3], entry.lengthMeters);
                for (std::size_t index = 4; numericEntryValid && index < entryValues.size();
                     ++index) {
                    double number = 0.0;
                    numericEntryValid = parseReal(entryValues[index], number);
                }
                if (complete && numericEntryValid && aiTraffic.stationLinks.size() > oldCount) {
                    std::copy(entryValues.begin() + 4, entryValues.end(),
                              entry.remainingFields.begin());
                    aiTraffic.stationLinks.back().entries.push_back(std::move(entry));
                } else {
                    diagnostics.warning(lineIndex + 1, "StnLink_entry",
                                        "invalid or orphaned station-link path entry in " +
                                            pathToUtf8(stationLinksPath.filename()));
                }
            } else if (isSectionHeaderLine(section)) {
                diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                    "unsupported timetable section in " +
                                        pathToUtf8(stationLinksPath.filename()));
            }
        }
        std::set<std::pair<int, int>> overriddenLinks;
        for (auto it = aiTraffic.stationLinks.begin() + static_cast<std::ptrdiff_t>(oldCount);
             it != aiTraffic.stationLinks.end(); ++it)
            overriddenLinks.emplace(it->fromStopId, it->toStopId);
        const auto oldEnd = aiTraffic.stationLinks.begin() + static_cast<std::ptrdiff_t>(oldCount);
        aiTraffic.stationLinks.erase(std::remove_if(aiTraffic.stationLinks.begin(), oldEnd,
                                                    [&](const auto& link) {
                                                        return overriddenLinks.contains(
                                                            {link.fromStopId, link.toStopId});
                                                    }),
                                     oldEnd);
    }
    stationLinksTrace.finish();

    openbus::rendering::TraceScope tripsTrace("map",
                                              "MapConfigLoader.timetables.parseTripsAndTracks");
    for (const std::filesystem::path& tripPath : tripFiles) {
        std::string tripTraceName;
        if (openbus::rendering::IsRecording()) {
            tripTraceName = "MapConfigLoader.timetables.trip." + pathToUtf8(tripPath.filename());
        }
        openbus::rendering::TraceScope tripTrace("map", tripTraceName.empty()
                                                            ? "MapConfigLoader.timetables.trip"
                                                            : tripTraceName.c_str());
        const std::vector<std::string> tripLines = splitLines(decodeText(tripPath));
        MapAiTimetableRoute route;
        MapAiPassengerTimetable passengerTimetable;
        route.timetableKey = lowerAscii(pathToUtf8(tripPath.stem()));
        passengerTimetable.timetableKey = route.timetableKey;
        std::size_t routeHeaderFields = 0;
        bool hasStationSection = false;
        for (std::size_t lineIndex = 0; lineIndex < tripLines.size(); ++lineIndex) {
            const std::string section = lowerAscii(trim(tripLines[lineIndex]));
            if (isSectionHeaderLine(section) && section != "[trip]" && section != "[station]" &&
                section != "[station_typ2]" && section != "[profile]" &&
                section != "[profile_man_arr_time]" && section != "[profile_man_dep_time]") {
                diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                    "unsupported timetable section in " +
                                        pathToUtf8(tripPath.filename()));
            }
            if (section == "[trip]") {
                std::array<std::string*, 3> fields = {&route.tripName, &route.destinationName,
                                                      &route.lineName};
                std::size_t next = lineIndex + 1;
                for (std::string* field : fields) {
                    if (next >= tripLines.size() || isSectionHeaderLine(trim(tripLines[next]))) {
                        break;
                    }
                    *field = trim(tripLines[next++]);
                    ++routeHeaderFields;
                }
                lineIndex = next > 0 ? next - 1 : lineIndex;
            } else if (section == "[station]") {
                hasStationSection = true;
                std::array<std::string, 8> stationFields;
                std::size_t next = lineIndex + 1;
                bool complete = true;
                for (std::string& field : stationFields) {
                    if (next >= tripLines.size() || isSectionHeaderLine(trim(tripLines[next]))) {
                        complete = false;
                        break;
                    }
                    field = trim(tripLines[next++]);
                }
                int stationId = 0;
                int trackEntryIndex = 0;
                int tileIndex = 0;
                if (complete && parseInteger(stationFields[0], stationId) && stationId != 0 &&
                    parseInteger(stationFields[1], trackEntryIndex) && trackEntryIndex >= 0 &&
                    !stationFields[2].empty() && parseInteger(stationFields[3], tileIndex) &&
                    tileIndex >= 0) {
                    ++route.stationCount;
                    MapAiTimetableRoute::Station station;
                    station.id = stationId;
                    station.trackEntryIndex = trackEntryIndex;
                    station.name = stationFields[2];
                    station.tileIndex = tileIndex;
                    std::copy_n(stationFields.begin() + 4, station.opaqueFields.size(),
                                station.opaqueFields.begin());
                    double positionOnTrackEntryMeters = 0.0;
                    if (parseReal(station.opaqueFields[2], positionOnTrackEntryMeters) &&
                        positionOnTrackEntryMeters >= 0.0) {
                        station.positionOnTrackEntryMeters = positionOnTrackEntryMeters;
                    }
                    route.stations.push_back(std::move(station));
                    route.stationIds.push_back(stationId);
                    passengerTimetable.stationIds.push_back(stationId);
                    passengerTimetable.stationRecords.push_back(route.stations.back());
                } else {
                    diagnostics.warning(lineIndex + 1, "station",
                                        "invalid or truncated timetable station record in " +
                                            pathToUtf8(tripPath.filename()));
                }
                lineIndex = next > 0 ? next - 1 : lineIndex;
            } else if (section == "[station_typ2]") {
                hasStationSection = true;
                const std::size_t valueLine = lineIndex + 1;
                int stationId = 0;
                if (valueLine < tripLines.size() &&
                    !isSectionHeaderLine(trim(tripLines[valueLine])) &&
                    parseInteger(trim(tripLines[valueLine]), stationId) && stationId != 0) {
                    ++route.stationCount;
                    route.stationIds.push_back(stationId);
                    passengerTimetable.stationIds.push_back(stationId);
                    passengerTimetable.stationRecords.push_back(std::nullopt);
                    lineIndex = valueLine;
                } else {
                    diagnostics.warning(lineIndex + 1, "station_typ2",
                                        "invalid or truncated timetable station ID in " +
                                            pathToUtf8(tripPath.filename()));
                }
            } else if (section == "[profile]") {
                std::size_t next = lineIndex + 1;
                while (next < tripLines.size() && trim(tripLines[next]).empty()) {
                    ++next;
                }
                const std::string profileName =
                    next < tripLines.size() && !isSectionHeaderLine(trim(tripLines[next]))
                        ? trim(tripLines[next++])
                        : std::string{};
                while (next < tripLines.size() && trim(tripLines[next]).empty()) {
                    ++next;
                }
                double durationMinutes = 0.0;
                if (next >= tripLines.size() || isSectionHeaderLine(trim(tripLines[next])) ||
                    !parseReal(trim(tripLines[next]), durationMinutes) ||
                    !std::isfinite(durationMinutes) || durationMinutes < 0.0) {
                    diagnostics.warning(lineIndex + 1, "profile",
                                        "invalid or truncated timetable profile in " +
                                            pathToUtf8(tripPath.filename()));
                } else {
                    route.profiles.push_back({profileName, durationMinutes, {}, {}, {}, {}});
                }
                if (next < tripLines.size() && !isSectionHeaderLine(trim(tripLines[next]))) {
                    lineIndex = next;
                } else if (next > 0) {
                    lineIndex = next - 1;
                }
            } else if (section == "[profile_man_arr_time]" || section == "[profile_man_dep_time]") {
                std::size_t next = lineIndex + 1;
                while (next < tripLines.size() && trim(tripLines[next]).empty()) {
                    ++next;
                }
                int stationIndex = -1;
                const bool validIndex = next < tripLines.size() &&
                                        !isSectionHeaderLine(trim(tripLines[next])) &&
                                        parseInteger(trim(tripLines[next]), stationIndex);
                if (validIndex) {
                    ++next;
                }
                while (next < tripLines.size() && trim(tripLines[next]).empty()) {
                    ++next;
                }
                double minutesAfterDeparture = 0.0;
                if (!validIndex || stationIndex < 0 || next >= tripLines.size() ||
                    isSectionHeaderLine(trim(tripLines[next])) ||
                    !parseReal(trim(tripLines[next]), minutesAfterDeparture) ||
                    !std::isfinite(minutesAfterDeparture) || minutesAfterDeparture < 0.0 ||
                    route.profiles.empty()) {
                    diagnostics.warning(
                        lineIndex + 1, section.substr(1, section.size() - 2),
                        "invalid, truncated, or orphaned timetable profile time in " +
                            pathToUtf8(tripPath.filename()));
                } else {
                    auto& times = section == "[profile_man_arr_time]"
                                      ? route.profiles.back().manualArrivalMinutes
                                      : route.profiles.back().manualDepartureMinutes;
                    times.emplace_back(stationIndex, minutesAfterDeparture);
                }
                if (next < tripLines.size() && !isSectionHeaderLine(trim(tripLines[next]))) {
                    lineIndex = next;
                } else if (next > 0) {
                    lineIndex = next - 1;
                }
            }
        }
        passengerTimetable.tripName = route.tripName;
        passengerTimetable.destinationName = route.destinationName;
        passengerTimetable.lineName = route.lineName;
        passengerTimetable.profiles = route.profiles;
        if (routeHeaderFields < 2) {
            continue;
        }
        if (route.stationCount == 0) {
            if (!hasStationSection && !route.tripName.empty()) {
                tripFilesWithoutStations.insert(route.timetableKey);
            }
            continue;
        }

        if (route.tripName.empty()) {
            if (!passengerTimetable.stationIds.empty()) {
                aiTraffic.passengerTimetables.push_back(std::move(passengerTimetable));
            }
            continue;
        }
        const auto trackFile = trackFiles.find(lowerAscii(route.tripName));
        if (trackFile == trackFiles.end()) {
            if (!passengerTimetable.stationIds.empty()) {
                aiTraffic.passengerTimetables.push_back(std::move(passengerTimetable));
            } else {
                diagnostics.warning(0, "trip",
                                    "no matching timetable track file for " + route.tripName +
                                        " in " + pathToUtf8(tripPath.filename()));
            }
            continue;
        }
        route.trackFilePath = trackFile->second;
        const std::vector<std::string> trackLines = splitLines(decodeText(trackFile->second));
        bool malformedTrackEntry = false;
        for (std::size_t lineIndex = 0; lineIndex < trackLines.size(); ++lineIndex) {
            const std::string section = lowerAscii(trim(trackLines[lineIndex]));
            if (isSectionHeaderLine(section) && section != "[track_entry]") {
                diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                    "unsupported timetable section in " +
                                        pathToUtf8(trackFile->second.filename()));
            }
            if (section != "[track_entry]") {
                continue;
            }
            std::size_t next = lineIndex + 1;
            while (next < trackLines.size() && trim(trackLines[next]).empty()) {
                ++next;
            }
            int splineId = 0;
            int pathIndex = 0;
            if (next >= trackLines.size() || isSectionHeaderLine(trim(trackLines[next])) ||
                !parseInteger(trim(trackLines[next]), splineId) || splineId == 0) {
                malformedTrackEntry = true;
                diagnostics.warning(lineIndex + 1, "track_entry",
                                    "invalid timetable spline ID in " +
                                        pathToUtf8(trackFile->second.filename()));
                continue;
            }
            std::array<std::string, 5> remainingFields;
            std::size_t selectorLine = next + 1;
            bool completeTrackEntry = true;
            for (std::string& field : remainingFields) {
                while (selectorLine < trackLines.size() && trim(trackLines[selectorLine]).empty()) {
                    ++selectorLine;
                }
                if (selectorLine >= trackLines.size() ||
                    isSectionHeaderLine(trim(trackLines[selectorLine]))) {
                    completeTrackEntry = false;
                    break;
                }
                field = trim(trackLines[selectorLine++]);
            }
            int tileIndex = 0;
            double lengthMeters = 0.0;
            if (!completeTrackEntry || !parseInteger(remainingFields[0], pathIndex) ||
                pathIndex < 0 || !parseInteger(remainingFields[1], tileIndex) || tileIndex < 0 ||
                !parseReal(remainingFields[3], lengthMeters) || lengthMeters < 0.0) {
                malformedTrackEntry = true;
                diagnostics.warning(lineIndex + 1, "track_entry",
                                    "invalid or truncated timetable path entry in " +
                                        pathToUtf8(trackFile->second.filename()));
                continue;
            }
            route.trackEntries.push_back({splineId, pathIndex, tileIndex, lengthMeters, next + 1});
            if (route.splineIds.empty() || route.splineIds.back() != splineId) {
                route.splineIds.push_back(splineId);
            }
            lineIndex = selectorLine - 1;
        }
        if (malformedTrackEntry || route.splineIds.size() < 2) {
            if (!passengerTimetable.stationIds.empty())
                aiTraffic.passengerTimetables.push_back(std::move(passengerTimetable));
            continue;
        }
        if (route.destinationName.empty()) {
            route.destinationName = route.timetableKey;
        }
        aiTraffic.timetableRoutes.push_back(std::move(route));
        if (!passengerTimetable.stationIds.empty()) {
            aiTraffic.passengerTimetables.push_back(std::move(passengerTimetable));
        }
    }
    tripsTrace.finish();

    openbus::rendering::TraceScope coursesTrace("map", "MapConfigLoader.timetables.parseCourses");
    for (const std::filesystem::path& linePath : lineFiles) {
        std::string courseTraceName;
        if (openbus::rendering::IsRecording()) {
            courseTraceName =
                "MapConfigLoader.timetables.course." + pathToUtf8(linePath.filename());
        }
        openbus::rendering::TraceScope courseTrace("map", courseTraceName.empty()
                                                              ? "MapConfigLoader.timetables.course"
                                                              : courseTraceName.c_str());
        const std::vector<std::string> lineLines = splitLines(decodeText(linePath));
        MapAiTimetableCourse course;
        course.name = pathToUtf8(linePath.stem());
        std::unordered_set<std::string> unsupportedTripWarnings;
        std::vector<std::pair<std::size_t, std::size_t>> routePriorityTargets;
        std::vector<std::pair<std::size_t, std::size_t>> passengerPriorityTargets;
        for (std::size_t lineIndex = 0; lineIndex < lineLines.size(); ++lineIndex) {
            const std::string section = lowerAscii(trim(lineLines[lineIndex]));
            if (section == "[priority]") {
                std::size_t valueLine = lineIndex + 1;
                while (valueLine < lineLines.size() && trim(lineLines[valueLine]).empty()) {
                    ++valueLine;
                }
                int priority = 0;
                if (valueLine < lineLines.size() &&
                    !isSectionHeaderLine(trim(lineLines[valueLine])) &&
                    parseInteger(trim(lineLines[valueLine]), priority) && priority >= 0 &&
                    priority <= 255) {
                    course.priorityValues.push_back(priority);
                    lineIndex = valueLine;
                } else {
                    diagnostics.warning(lineIndex + 1, "priority",
                                        "expected a timetable priority from 0 through 255 in " +
                                            pathToUtf8(linePath.filename()));
                }
                continue;
            }
            if (section == "[userallowed]") {
                course.userAllowed = true;
                continue;
            }
            if (section != "[addtrip]") {
                if (isSectionHeaderLine(section)) {
                    diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                        "unsupported timetable section in " +
                                            pathToUtf8(linePath.filename()));
                }
                continue;
            }
            std::array<std::string, 3> fields;
            std::size_t next = lineIndex + 1;
            bool complete = true;
            for (std::string& field : fields) {
                while (next < lineLines.size() && trim(lineLines[next]).empty()) {
                    ++next;
                }
                if (next >= lineLines.size() || isSectionHeaderLine(trim(lineLines[next]))) {
                    complete = false;
                    break;
                }
                field = trim(lineLines[next++]);
            }
            int tripIndex = 0;
            double departureMinutes = 0.0;
            if (!complete || fields[0].empty() || !parseInteger(fields[1], tripIndex) ||
                !parseReal(fields[2], departureMinutes) || departureMinutes < 0.0) {
                diagnostics.warning(lineIndex + 1, "addtrip",
                                    "invalid or truncated timetable departure in " +
                                        pathToUtf8(linePath.filename()));
                lineIndex = next > 0 ? next - 1 : lineIndex;
                continue;
            }
            const std::string timetableKey = lowerAscii(fields[0]);
            const auto route =
                std::find_if(aiTraffic.timetableRoutes.begin(), aiTraffic.timetableRoutes.end(),
                             [&](const MapAiTimetableRoute& candidate) {
                                 return candidate.timetableKey == timetableKey;
                             });
            auto passengerTimetable = std::find_if(
                aiTraffic.passengerTimetables.begin(), aiTraffic.passengerTimetables.end(),
                [&](const MapAiPassengerTimetable& candidate) {
                    return candidate.timetableKey == timetableKey;
                });
            if (route == aiTraffic.timetableRoutes.end() &&
                passengerTimetable == aiTraffic.passengerTimetables.end()) {
                const auto tripFile = tripsByName.find(timetableKey);
                if (tripFile == tripsByName.end()) {
                    diagnostics.warning(lineIndex + 1, "addtrip",
                                        "departure references missing trip " + fields[0] + " in " +
                                            pathToUtf8(linePath.filename()));
                } else if (unsupportedTripWarnings.insert(timetableKey).second) {
                    const std::string reason =
                        tripFilesWithoutStations.contains(timetableKey)
                            ? "trip file has no station records and does not define a supported "
                              "timetable route: "
                            : "trip file exists but does not contain a supported timetable route: ";
                    gameLog.Log(LogLevel::Info, "Map Unsupported trip file: " + reason +
                                                    pathToUtf8(tripFile->second.filename()));
                }
            } else {
                tripIndex = std::max(0, tripIndex);
                course.trips.push_back({timetableKey, tripIndex, departureMinutes});
                if (route != aiTraffic.timetableRoutes.end()) {
                    route->scheduledDepartureMinutes.push_back(departureMinutes);
                    route->scheduledDepartureProfileIndices.push_back(tripIndex);
                    route->scheduledDeparturePriorities.push_back(1);
                    routePriorityTargets.emplace_back(
                        static_cast<std::size_t>(route - aiTraffic.timetableRoutes.begin()),
                        route->scheduledDepartureMinutes.size() - 1);
                }
                if (passengerTimetable != aiTraffic.passengerTimetables.end()) {
                    passengerTimetable->scheduledDepartureMinutes.push_back(departureMinutes);
                    passengerTimetable->scheduledDepartureProfileIndices.push_back(tripIndex);
                    passengerTimetable->scheduledDeparturePriorities.push_back(1);
                    passengerPriorityTargets.emplace_back(
                        static_cast<std::size_t>(passengerTimetable -
                                                 aiTraffic.passengerTimetables.begin()),
                        passengerTimetable->scheduledDepartureMinutes.size() - 1);
                }
            }
            lineIndex = next > 0 ? next - 1 : lineIndex;
        }
        if (!course.trips.empty()) {
            const int coursePriority =
                course.priorityValues.empty() ? 1 : course.priorityValues.back();
            for (const auto& [routeIndex, departureIndex] : routePriorityTargets) {
                aiTraffic.timetableRoutes[routeIndex].scheduledDeparturePriorities[departureIndex] =
                    coursePriority;
            }
            for (const auto& [timetableIndex, departureIndex] : passengerPriorityTargets) {
                aiTraffic.passengerTimetables[timetableIndex]
                    .scheduledDeparturePriorities[departureIndex] = coursePriority;
            }
            aiTraffic.timetableCourses.push_back(std::move(course));
        }
    }
    coursesTrace.finish();
    const auto sortDepartures = [](std::vector<double>& minutes, std::vector<int>& profileIndices,
                                   std::vector<int>& priorities) {
        if (minutes.size() != profileIndices.size() || minutes.size() != priorities.size()) {
            throw std::logic_error("Timetable departures, profiles, and priorities lost alignment");
        }
        struct Departure {
            double minutes = 0.0;
            int profileIndex = 0;
            int priority = 1;
        };
        std::vector<Departure> departures;
        departures.reserve(minutes.size());
        for (std::size_t index = 0; index < minutes.size(); ++index) {
            departures.push_back({minutes[index], profileIndices[index], priorities[index]});
        }
        std::stable_sort(
            departures.begin(), departures.end(),
            [](const auto& left, const auto& right) { return left.minutes < right.minutes; });
        for (std::size_t index = 0; index < departures.size(); ++index) {
            minutes[index] = departures[index].minutes;
            profileIndices[index] = departures[index].profileIndex;
            priorities[index] = departures[index].priority;
        }
    };
    openbus::rendering::TraceScope departureSortTrace("map",
                                                      "MapConfigLoader.timetables.sortDepartures");
    for (MapAiTimetableRoute& route : aiTraffic.timetableRoutes) {
        sortDepartures(route.scheduledDepartureMinutes, route.scheduledDepartureProfileIndices,
                       route.scheduledDeparturePriorities);
    }
    for (MapAiPassengerTimetable& timetable : aiTraffic.passengerTimetables) {
        sortDepartures(timetable.scheduledDepartureMinutes,
                       timetable.scheduledDepartureProfileIndices,
                       timetable.scheduledDeparturePriorities);
    }
    departureSortTrace.finish();

    openbus::rendering::TraceScope passengerRoutesTrace(
        "map", "MapConfigLoader.timetables.resolvePassengerRoutes");
    for (MapAiPassengerTimetable& timetable : aiTraffic.passengerTimetables) {
        const auto drivingRoute =
            std::find_if(aiTraffic.timetableRoutes.begin(), aiTraffic.timetableRoutes.end(),
                         [&](const MapAiTimetableRoute& route) {
                             return route.timetableKey == timetable.timetableKey;
                         });
        const bool hasDrivingRoute = drivingRoute != aiTraffic.timetableRoutes.end();
        const bool hasCompleteAuthoredRoute =
            hasDrivingRoute && !timetable.stationIds.empty() &&
            drivingRoute->stationIds == timetable.stationIds &&
            drivingRoute->stations.size() == timetable.stationIds.size() &&
            !drivingRoute->trackEntries.empty();
        if (hasCompleteAuthoredRoute) {
            continue;
        }
        if (timetable.scheduledDepartureMinutes.empty()) {
            continue;
        }
        if (!mapAiPassengerTimetableHasResolvedLinks(aiTraffic, timetable)) {
            diagnostics.warning(
                0, "passenger_timetable",
                "timetable " + timetable.timetableKey +
                    " has stop IDs without unique Busstops.cfg matches or unambiguous directed "
                    "StnLinks.cfg paths");
            continue;
        }

        const std::vector<MapAiPassengerStopCall> calls =
            mapAiPassengerStopCalls(aiTraffic, timetable);
        if (hasDrivingRoute) {
            if (drivingRoute == aiTraffic.timetableRoutes.end() ||
                !drivingRoute->stations.empty()) {
                continue;
            }
            if (drivingRoute->stationIds != timetable.stationIds || calls.size() < 2 ||
                calls.size() != timetable.stationIds.size() || drivingRoute->trackEntries.empty()) {
                diagnostics.warning(
                    0, "passenger_timetable",
                    "timetable " + timetable.timetableKey +
                        " has passenger stop IDs that cannot be mapped to its driving route");
                continue;
            }

            std::vector<std::size_t> linkStartIndices;
            linkStartIndices.reserve(calls.size() - 1);
            std::size_t earliestTrackEntry = 0;
            bool completeRoute = true;
            for (std::size_t stationIndex = 0; stationIndex + 1 < calls.size(); ++stationIndex) {
                const std::optional<std::size_t> linkIndex =
                    calls[stationIndex].outgoingStationLinkIndex;
                if (!linkIndex || *linkIndex >= aiTraffic.stationLinks.size()) {
                    completeRoute = false;
                    break;
                }
                const MapAiStationLink& link = aiTraffic.stationLinks[*linkIndex];
                if (link.entries.empty()) {
                    completeRoute = false;
                    break;
                }
                std::optional<std::size_t> linkStartIndex;
                if (link.entries.size() <= drivingRoute->trackEntries.size()) {
                    const std::size_t lastStart =
                        drivingRoute->trackEntries.size() - link.entries.size();
                    for (std::size_t start = earliestTrackEntry; start <= lastStart; ++start) {
                        const auto trackEntry =
                            drivingRoute->trackEntries.begin() + static_cast<std::ptrdiff_t>(start);
                        if (std::equal(
                                link.entries.begin(), link.entries.end(), trackEntry,
                                [](const MapAiStationLink::Entry& stationEntry,
                                   const MapAiTimetableRoute::TrackEntry& timetableEntry) {
                                    return stationEntry.splineId == timetableEntry.splineId &&
                                           stationEntry.pathIndex == timetableEntry.pathIndex &&
                                           stationEntry.tileIndex == timetableEntry.tileIndex;
                                })) {
                            linkStartIndex = start;
                            break;
                        }
                    }
                }
                if (!linkStartIndex) {
                    completeRoute = false;
                    break;
                }
                linkStartIndices.push_back(*linkStartIndex);
                earliestTrackEntry = *linkStartIndex + link.entries.size() - 1;
            }
            if (!completeRoute || linkStartIndices.size() + 1 != calls.size()) {
                diagnostics.warning(
                    0, "passenger_timetable",
                    "timetable " + timetable.timetableKey +
                        " station links do not align with its driving route track entries");
                continue;
            }

            std::vector<MapAiTimetableRoute::Station> stations;
            stations.reserve(calls.size());
            for (std::size_t stationIndex = 0; stationIndex < calls.size(); ++stationIndex) {
                const MapAiPassengerStopCall& call = calls[stationIndex];
                const MapAiBusStop& busStop = aiTraffic.busStops[*call.busStopIndex];
                MapAiTimetableRoute::Station station;
                station.id = call.stationId;
                station.name = busStop.name;
                station.tileIndex = busStop.tileIndex;
                if (stationIndex + 1 < calls.size()) {
                    station.trackEntryIndex =
                        checkedIndexToInt(linkStartIndices[stationIndex], "Track-entry index");
                } else {
                    const MapAiStationLink& incomingLink =
                        aiTraffic.stationLinks[*calls[stationIndex - 1].outgoingStationLinkIndex];
                    const std::size_t previousEntryIndex =
                        linkStartIndices.back() + incomingLink.entries.size() - 1;
                    station.trackEntryIndex =
                        checkedIndexToInt(previousEntryIndex, "Track-entry index");
                    station.positionOnTrackEntryMeters =
                        drivingRoute->trackEntries[previousEntryIndex].lengthMeters;
                }
                stations.push_back(std::move(station));
            }
            drivingRoute->stations = std::move(stations);
            continue;
        }

        MapAiTimetableRoute route;
        route.timetableKey = timetable.timetableKey;
        route.tripName = timetable.tripName.empty() ? timetable.timetableKey : timetable.tripName;
        route.destinationName =
            timetable.destinationName.empty() ? timetable.timetableKey : timetable.destinationName;
        route.lineName = timetable.lineName.empty() ? timetable.timetableKey : timetable.lineName;
        route.stationCount = calls.size();
        route.stationIds = timetable.stationIds;
        route.scheduledDepartureMinutes = timetable.scheduledDepartureMinutes;
        route.scheduledDepartureProfileIndices = timetable.scheduledDepartureProfileIndices;
        route.scheduledDeparturePriorities = timetable.scheduledDeparturePriorities;
        route.profiles = timetable.profiles;
        bool completeRoute = true;
        for (std::size_t stationIndex = 0; stationIndex < calls.size(); ++stationIndex) {
            const MapAiPassengerStopCall& call = calls[stationIndex];
            const MapAiBusStop& busStop = aiTraffic.busStops[*call.busStopIndex];
            MapAiTimetableRoute::Station station;
            station.id = call.stationId;
            station.name = busStop.name;
            station.tileIndex = busStop.tileIndex;

            if (stationIndex + 1 < calls.size()) {
                const MapAiStationLink& link =
                    aiTraffic.stationLinks[*call.outgoingStationLinkIndex];
                if (link.entries.empty()) {
                    completeRoute = false;
                    break;
                }
                station.trackEntryIndex =
                    checkedIndexToInt(route.trackEntries.size(), "Track-entry index");
                for (const MapAiStationLink::Entry& entry : link.entries) {
                    route.trackEntries.push_back(
                        {entry.splineId, entry.pathIndex, entry.tileIndex, entry.lengthMeters});
                    if (route.splineIds.empty() || route.splineIds.back() != entry.splineId) {
                        route.splineIds.push_back(entry.splineId);
                    }
                }
            } else if (!route.trackEntries.empty()) {
                station.trackEntryIndex =
                    checkedIndexToInt(route.trackEntries.size() - 1, "Track-entry index");
                station.positionOnTrackEntryMeters = route.trackEntries.back().lengthMeters;
            } else {
                completeRoute = false;
                break;
            }
            route.stations.push_back(std::move(station));
        }
        if (!completeRoute || route.splineIds.size() < 2 || route.trackEntries.size() < 2) {
            diagnostics.warning(
                0, "passenger_timetable",
                "timetable " + timetable.timetableKey +
                    " has resolved stops but insufficient ordered station-link path entries "
                    "for a scheduled driving route");
            continue;
        }
        aiTraffic.timetableRoutes.push_back(std::move(route));
    }
    passengerRoutesTrace.finish();

    openbus::rendering::TraceScope profileTimingTrace(
        "map", "MapConfigLoader.timetables.generateRouteTimingProfiles");
    for (MapAiTimetableRoute& route : aiTraffic.timetableRoutes) {
        if (route.profiles.empty()) {
            route.profiles.emplace_back();
        }
        const std::size_t stationCount = route.stationCount;
        std::vector<double> alongRouteMeters(stationCount, 0.0);
        std::vector<double> trackEntryStarts(route.trackEntries.size(), 0.0);
        double accumulatedTrackMeters = 0.0;
        for (std::size_t trackIndex = 0; trackIndex < route.trackEntries.size(); ++trackIndex) {
            trackEntryStarts[trackIndex] = accumulatedTrackMeters;
            const double length = route.trackEntries[trackIndex].lengthMeters;
            if (std::isfinite(length) && length > 0.0) {
                accumulatedTrackMeters += length;
            }
        }
        for (std::size_t stationIndex = 0; stationIndex < stationCount; ++stationIndex) {
            bool hasRoutePosition = false;
            if (stationIndex < route.stations.size()) {
                const auto position =
                    mapAiTimetableStationPosition(route, route.stations[stationIndex]);
                if (position && position->trackEntryIndex < trackEntryStarts.size()) {
                    alongRouteMeters[stationIndex] =
                        trackEntryStarts[position->trackEntryIndex] + position->offsetMeters;
                    hasRoutePosition = true;
                }
            }
            if (stationIndex > 0 && (!hasRoutePosition || alongRouteMeters[stationIndex] <=
                                                              alongRouteMeters[stationIndex - 1])) {
                alongRouteMeters[stationIndex] = alongRouteMeters[stationIndex - 1] + 500.0;
            }
        }

        for (MapAiTimetableProfile& profile : route.profiles) {
            std::vector<std::optional<double>> arrivals(stationCount);
            std::vector<std::optional<double>> departures(stationCount);
            const auto collectTimes = [&](const std::vector<std::pair<int, double>>& source,
                                          std::vector<std::optional<double>>& destination,
                                          const char* section) {
                for (const auto& [stationIndex, minutesAfterDeparture] : source) {
                    if (stationIndex < 0 ||
                        static_cast<std::size_t>(stationIndex) >= stationCount) {
                        diagnostics.warning(0, section,
                                            "timetable profile stop index is outside " +
                                                route.timetableKey);
                        continue;
                    }
                    destination[static_cast<std::size_t>(stationIndex)] =
                        minutesAfterDeparture * 60.0;
                }
            };
            collectTimes(profile.manualArrivalMinutes, arrivals, "profile_man_arr_time");
            collectTimes(profile.manualDepartureMinutes, departures, "profile_man_dep_time");

            const double durationSeconds =
                profile.durationMinutes > 0.0 && std::isfinite(profile.durationMinutes)
                    ? profile.durationMinutes * 60.0
                    : 600.0;
            if (stationCount > 0 && !arrivals[0] && !departures[0]) {
                departures[0] = 0.0;
            }
            if (stationCount > 1 && !arrivals.back() && !departures.back()) {
                arrivals.back() = durationSeconds;
            }
            std::vector<std::size_t> timedStations;
            for (std::size_t index = 0; index < stationCount; ++index) {
                if (arrivals[index] || departures[index]) {
                    timedStations.push_back(index);
                }
            }
            profile.arrivalOffsetSeconds.resize(stationCount);
            profile.departureOffsetSeconds.resize(stationCount);
            double lastDepartureSeconds = 0.0;
            for (std::size_t index = 0; index < stationCount; ++index) {
                double arrivalSeconds = 0.0;
                double departureSeconds = 0.0;
                if (arrivals[index] && departures[index]) {
                    arrivalSeconds = *arrivals[index];
                    departureSeconds = std::max(*departures[index], arrivalSeconds);
                } else if (arrivals[index]) {
                    arrivalSeconds = departureSeconds = *arrivals[index];
                } else if (departures[index]) {
                    arrivalSeconds = departureSeconds = *departures[index];
                } else {
                    const auto previous =
                        std::find_if(timedStations.rbegin(), timedStations.rend(),
                                     [index](std::size_t station) { return station < index; });
                    const auto next =
                        std::find_if(timedStations.begin(), timedStations.end(),
                                     [index](std::size_t station) { return station > index; });
                    if (previous != timedStations.rend() && next != timedStations.end()) {
                        const std::size_t previousIndex = *previous;
                        const std::size_t nextIndex = *next;
                        const double startSeconds = departures[previousIndex]
                                                        ? *departures[previousIndex]
                                                        : arrivals[previousIndex].value_or(0.0);
                        const double endSeconds = arrivals[nextIndex]
                                                      ? *arrivals[nextIndex]
                                                      : departures[nextIndex].value_or(0.0);
                        const double distanceSpan =
                            alongRouteMeters[nextIndex] - alongRouteMeters[previousIndex];
                        const double fraction =
                            distanceSpan > 0.0
                                ? (alongRouteMeters[index] - alongRouteMeters[previousIndex]) /
                                      distanceSpan
                                : 0.0;
                        arrivalSeconds = startSeconds + (endSeconds - startSeconds) * fraction;
                        departureSeconds = arrivalSeconds;
                    } else if (previous != timedStations.rend()) {
                        const std::size_t previousIndex = *previous;
                        arrivalSeconds = departureSeconds =
                            departures[previousIndex] ? *departures[previousIndex]
                                                      : arrivals[previousIndex].value_or(0.0);
                    } else if (next != timedStations.end()) {
                        const std::size_t nextIndex = *next;
                        arrivalSeconds = departureSeconds =
                            arrivals[nextIndex] ? *arrivals[nextIndex]
                                                : departures[nextIndex].value_or(0.0);
                    }
                }
                arrivalSeconds = std::max(arrivalSeconds, lastDepartureSeconds);
                departureSeconds = std::max(departureSeconds, arrivalSeconds);
                profile.arrivalOffsetSeconds[index] = arrivalSeconds;
                profile.departureOffsetSeconds[index] = departureSeconds;
                lastDepartureSeconds = departureSeconds;
            }
        }
    }
    profileTimingTrace.finish();
}

MapHumanModelList parseHumanModelListFile(const std::filesystem::path& path) {
    const std::vector<std::string> lines = splitLines(decodeText(path));
    MapHumanModelList result;
    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        const std::string& sourceLine = lines[lineIndex];
        const std::string line = trim(sourceLine);
        if (isIgnoredAiListLine(line)) {
            continue;
        }
        if (hasExtension(line, ".hum")) {
            result.assetPaths.push_back(line);
        } else {
            result.unsupportedEntries.push_back({line, lineIndex + 1});
        }
    }
    return result;
}

void parseDriverListFile(const std::filesystem::path& path, MapAiTrafficData& aiTraffic) {
    const auto list = parseHumanModelListFile(path);
    for (const auto& assetPath : list.assetPaths) {
        aiTraffic.driverModelPaths.push_back(assetPath);
    }
}

void parseHumanListFile(const std::filesystem::path& path, MapAiTrafficData& aiTraffic) {
    const auto list = parseHumanModelListFile(path);
    for (const auto& assetPath : list.assetPaths) {
        aiTraffic.humanModelPaths.push_back(assetPath);
    }
}

} // namespace detail

} // namespace openbus::map
