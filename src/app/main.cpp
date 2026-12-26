#include "physics/BusConfiguration.h"
#include "physics/BusSimulation.h"
#include "app/CrashHandler.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/MapGeoAnchor.h"
#include "core/MetarNoaa.h"
#include "core/WeatherEnvironment.h"
#include "map/MapCollisionStreamer.h"
#include "map/MapConfigLoader.h"
#include "map/MapSplineProfile.h"
#include "config/ModelConfigLoader.h"
#include "config/HumanConfigLoader.h"
#include "core/AssetPath.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"
#include "app/RenderLoop.h"
#include "app/BenchmarkGpuPass.h"
#include "app/GameControlApi.h"
#include "app/RenderBenchmarkStats.h"
#include "app/SteamPresence.h"
#include "app/vehicle/Vehicle.h"
#include "render/CameraMath.h"

#include <GLFW/glfw3.h>
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

using openbus::environmentValue;
using openbus::pathToUtf8;

std::filesystem::path captureDirectoryFromEnvironment() {
    const std::string configuredDirectory = environmentValue("OPENBUS_CAPTURE_DIR");
    const std::filesystem::path directory = configuredDirectory.empty()
                                                ? std::filesystem::path("screenshots")
                                                : openbus::pathFromUtf8(configuredDirectory);
    return std::filesystem::absolute(directory).lexically_normal();
}

std::filesystem::path gameControlCaptureRootFromEnvironment() {
    const std::string configuredDirectory = environmentValue("OPENBUS_CONTROL_CAPTURE_DIR");
    const std::filesystem::path directory = configuredDirectory.empty()
                                                ? std::filesystem::path("control-captures")
                                                : openbus::pathFromUtf8(configuredDirectory);
    return std::filesystem::absolute(directory).lexically_normal();
}

bool booleanEnvironmentValue(const char* name, bool fallback) {
    std::string value = environmentValue(name);
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    if (value.empty()) {
        return fallback;
    }
    if (value == "1" || value == "true" || value == "yes" || value == "on") {
        return true;
    }
    if (value == "0" || value == "false" || value == "no" || value == "off") {
        return false;
    }
    throw std::runtime_error(std::string(name) +
                             " must be one of 1/0, true/false, yes/no, or on/off");
}

int positiveEnvironmentInt(const char* name, int fallback, int maximum) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr || *value == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const long parsed = std::strtol(value, &end, 10);
    if (end == value || *end != '\0' || parsed <= 0) {
        return fallback;
    }
    return static_cast<int>(std::min(parsed, static_cast<long>(maximum)));
}

int nonnegativeEnvironmentInt(const char* name, int fallback, int maximum) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr || *value == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const long parsed = std::strtol(value, &end, 10);
    if (end == value || *end != '\0' || parsed < 0) {
        return fallback;
    }
    return static_cast<int>(std::min(parsed, static_cast<long>(maximum)));
}

double nonnegativeEnvironmentDouble(const char* name, double fallback, double maximum) {
    const char* value = openbus::getEnvironment(name);
    if (value == nullptr || *value == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const double parsed = std::strtod(value, &end);
    if (end == value || *end != '\0' || !std::isfinite(parsed) || parsed < 0.0) {
        return fallback;
    }
    return std::min(parsed, maximum);
}

std::size_t mapTrafficPopulationForTestDensity(std::size_t basePopulation,
                                               std::optional<double> density,
                                               double densityMultiplier) {
    return openbus::map::mapTrafficPopulationForDensity(basePopulation,
                                                        density.value_or(1.0) * densityMultiplier);
}

struct MapBusLineRouteStart {
    openbus::map::MapTrafficLaneStart entry;
    std::size_t routeSeed = 0;
    std::size_t timetableRouteIndex = 0;
    std::size_t matchedTimetableEntryCount = 0;
    std::vector<int> requiredSplineSequence;
    std::vector<std::optional<std::size_t>> requiredSceneryPathSequence;
    bool stopAtRequiredSequenceEnd = false;
    bool allowIntermediarySegmentsBetweenRequired = false;
    bool allowReverseTraversalForRequired = false;
    bool itineraryInaccurateFallback = false;
};

struct MapBusLineRouteSearch {
    std::vector<MapBusLineRouteStart> starts;
    std::vector<std::string> timetableOriginDiagnostics;
    std::size_t feasibleRoutesExamined = 0;
    std::size_t sharedTimetableSplineIds = 0;
    std::size_t longestCommonOrderedRun = 0;
    std::string bestTimetableLineName;
    std::string bestTimetableDestinationName;
    openbus::map::MapTrafficLaneStart bestEntry;
    std::size_t bestRouteSeed = 0;
    std::size_t bestRouteSplineCount = 0;
    std::size_t bestTimetableSplineCount = 0;
    std::size_t bestTimetablePathOffset = 0;
    std::size_t bestRoutePathOffset = 0;
    std::optional<int> nextTimetableSplineId;
    std::optional<int> nextRouteSplineId;
    std::vector<int> bestCommonSplineIds;
};

struct OrderedSplineRun {
    std::size_t length = 0;
    std::size_t firstStartIndex = 0;
    std::size_t secondStartIndex = 0;
};

std::vector<openbus::map::MapTrafficRouteRequirement> timetableRouteRequirements(
    const std::vector<openbus::map::MapAiTimetableRoute::TrackEntry>& timetable) {
    std::vector<openbus::map::MapTrafficRouteRequirement> requirements;
    requirements.reserve(timetable.size());
    for (const auto& entry : timetable) {
        requirements.push_back({entry.splineId, entry.pathIndex >= 0
                                                    ? std::optional<std::size_t>(
                                                          static_cast<std::size_t>(entry.pathIndex))
                                                    : std::nullopt});
    }
    return requirements;
}

bool timetablePathContainedInRoute(
    const std::vector<openbus::map::MapAiTimetableRoute::TrackEntry>& timetable,
    const std::vector<openbus::map::MapTrafficRouteRequirement>& route) {
    return openbus::map::mapTrafficTimetablePathContainedInRoute(
        timetableRouteRequirements(timetable), route);
}

std::size_t orderedTimetableCheckpointCount(
    const std::vector<openbus::map::MapTrafficRouteRequirement>& timetable,
    const std::vector<openbus::map::MapTrafficRouteRequirement>& route) {
    std::size_t timetableIndex = 0;
    for (const auto& routeEntry : route) {
        if (timetableIndex >= timetable.size()) {
            break;
        }
        const auto& timetableEntry = timetable[timetableIndex];
        if (routeEntry.splineId != timetableEntry.splineId ||
            (routeEntry.sceneryPathIndex.has_value() &&
             routeEntry.sceneryPathIndex != timetableEntry.sceneryPathIndex)) {
            continue;
        }
        const int matchedSplineId = timetableEntry.splineId;
        const auto matchedPathIndex = routeEntry.sceneryPathIndex;
        ++timetableIndex;
        while (
            timetableIndex < timetable.size() &&
            timetable[timetableIndex].splineId == matchedSplineId &&
            (!matchedPathIndex || timetable[timetableIndex].sceneryPathIndex == matchedPathIndex)) {
            ++timetableIndex;
        }
    }
    return timetableIndex;
}

OrderedSplineRun longestCommonOrderedSplineRun(const std::vector<int>& first,
                                               const std::vector<int>& second) {
    std::vector<std::size_t> previous(second.size() + 1);
    std::vector<std::size_t> current(second.size() + 1);
    OrderedSplineRun longest;
    for (std::size_t firstIndex = 0; firstIndex < first.size(); ++firstIndex) {
        for (std::size_t index = 1; index <= second.size(); ++index) {
            current[index] = first[firstIndex] == second[index - 1] ? previous[index - 1] + 1 : 0;
            if (current[index] > longest.length) {
                longest = {current[index], firstIndex + 1 - current[index], index - current[index]};
            }
        }
        std::swap(previous, current);
        std::fill(current.begin(), current.end(), 0);
    }
    return longest;
}

MapBusLineRouteSearch mapBusLineRouteStarts(const RenderLoop& renderer,
                                            const openbus::map::MapAiTrafficData& traffic,
                                            double minimumTurnRadiusMeters) {
    constexpr std::size_t minimumLineSplineCount = 2;
    constexpr std::size_t routeSeedCount = 16;
    MapBusLineRouteSearch result;
    std::map<std::pair<int, std::optional<std::size_t>>,
             std::vector<openbus::map::MapTrafficLaneStart>>
        timetableEntryLanes;
    const auto lanesForTimetableEntry = [&](int splineId,
                                            std::optional<std::size_t> sceneryPathIndex)
        -> const std::vector<openbus::map::MapTrafficLaneStart>& {
        const auto key = std::make_pair(splineId, sceneryPathIndex);
        auto entry = timetableEntryLanes.find(key);
        if (entry == timetableEntryLanes.end()) {
            entry = timetableEntryLanes
                        .emplace(key,
                                 renderer.trafficLanesForTimetableEntry(splineId, sceneryPathIndex))
                        .first;
        }
        return entry->second;
    };
    std::unordered_set<int> timetableSplineIds;
    std::unordered_set<int> candidateSplineIds;
    std::size_t eligibleTimetableRouteCount = 0;
    for (const openbus::map::MapAiTimetableRoute& line : traffic.timetableRoutes) {
        if (line.stationCount > 0 && !line.destinationName.empty() && !line.lineName.empty() &&
            line.trackEntries.size() >= minimumLineSplineCount &&
            !line.scheduledDepartureMinutes.empty()) {
            timetableSplineIds.insert(line.splineIds.begin(), line.splineIds.end());
            ++eligibleTimetableRouteCount;
        }
    }
    std::unordered_set<std::size_t> matchedTimetableRoutes;
    const auto recordCommonRun = [&](const openbus::map::MapTrafficLaneStart& entry,
                                     std::size_t routeSeed, const std::vector<int>& routeSplineIds,
                                     const openbus::map::MapAiTimetableRoute& line,
                                     const OrderedSplineRun& commonRun) {
        if (commonRun.length <= result.longestCommonOrderedRun) {
            return;
        }
        result.longestCommonOrderedRun = commonRun.length;
        result.bestTimetableLineName = line.lineName;
        result.bestTimetableDestinationName = line.destinationName;
        result.bestEntry = entry;
        result.bestRouteSeed = routeSeed;
        result.bestRouteSplineCount = routeSplineIds.size();
        result.bestTimetableSplineCount = line.splineIds.size();
        result.bestTimetablePathOffset = commonRun.firstStartIndex;
        result.bestRoutePathOffset = commonRun.secondStartIndex;
        const std::size_t timetableNextIndex = commonRun.firstStartIndex + commonRun.length;
        const std::size_t routeNextIndex = commonRun.secondStartIndex + commonRun.length;
        result.nextTimetableSplineId = timetableNextIndex < line.splineIds.size()
                                           ? std::optional<int>(line.splineIds[timetableNextIndex])
                                           : std::nullopt;
        result.nextRouteSplineId = routeNextIndex < routeSplineIds.size()
                                       ? std::optional<int>(routeSplineIds[routeNextIndex])
                                       : std::nullopt;
        result.bestCommonSplineIds.assign(line.splineIds.begin() + commonRun.firstStartIndex,
                                          line.splineIds.begin() + timetableNextIndex);
    };
    openbus::rendering::TraceScope entriesTrace("startup",
                                                "main.searchScheduledBusRoutes.collectEntries");
    std::vector<openbus::map::MapTrafficLaneStart> candidateEntries = renderer.trafficEntryLanes();
    for (const openbus::map::MapAiTimetableRoute& line : traffic.timetableRoutes) {
        if (line.trackEntries.empty() || line.scheduledDepartureMinutes.empty()) {
            continue;
        }
        const auto& firstEntry = line.trackEntries.front();
        const std::optional<std::size_t> pathIndex =
            firstEntry.pathIndex >= 0
                ? std::optional<std::size_t>(static_cast<std::size_t>(firstEntry.pathIndex))
                : std::nullopt;
        for (const auto& lane : lanesForTimetableEntry(firstEntry.splineId, pathIndex)) {
            if (std::find(candidateEntries.begin(), candidateEntries.end(), lane) ==
                candidateEntries.end()) {
                candidateEntries.push_back(lane);
            }
        }
    }
    entriesTrace.finish();
    openbus::rendering::TraceScope completeTrace("startup",
                                                 "main.searchScheduledBusRoutes.completeRoutes");
    for (const auto& entry : candidateEntries) {
        if (matchedTimetableRoutes.size() == eligibleTimetableRouteCount) {
            break;
        }
        for (std::size_t lineIndex = 0; lineIndex < traffic.timetableRoutes.size(); ++lineIndex) {
            const openbus::map::MapAiTimetableRoute& line = traffic.timetableRoutes[lineIndex];
            if (line.stationCount == 0 || line.destinationName.empty() || line.lineName.empty() ||
                line.trackEntries.size() < minimumLineSplineCount ||
                line.scheduledDepartureMinutes.empty() ||
                matchedTimetableRoutes.contains(lineIndex)) {
                continue;
            }
            if (line.trackEntries.front().splineId != entry.splineId) {
                continue;
            }
            std::vector<int> requiredSplineSequence;
            std::vector<std::optional<std::size_t>> requiredSceneryPathSequence;
            for (const auto& trackEntry : line.trackEntries) {
                requiredSplineSequence.push_back(trackEntry.splineId);
                requiredSceneryPathSequence.push_back(
                    trackEntry.pathIndex >= 0
                        ? std::optional<std::size_t>(static_cast<std::size_t>(trackEntry.pathIndex))
                        : std::nullopt);
            }
            const auto routeSegments = renderer.trafficRouteSegments(
                entry.splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD, entry.laneSelector, 0.0, 0,
                requiredSplineSequence, {2, std::nullopt, true, std::nullopt},
                requiredSceneryPathSequence, true);
            if (routeSegments.size() < minimumLineSplineCount) {
                continue;
            }
            ++result.feasibleRoutesExamined;
            std::vector<int> routeSplineIds;
            routeSplineIds.reserve(routeSegments.size());
            for (const auto& segment : routeSegments) {
                routeSplineIds.push_back(segment.splineId);
                candidateSplineIds.insert(segment.splineId);
            }
            const OrderedSplineRun commonRun =
                longestCommonOrderedSplineRun(line.splineIds, routeSplineIds);
            recordCommonRun(entry, 0, routeSplineIds, line, commonRun);
            if (!timetablePathContainedInRoute(line.trackEntries, routeSegments)) {
                continue;
            }
            MapBusLineRouteStart routeStart;
            routeStart.entry = entry;
            routeStart.routeSeed = 0;
            routeStart.timetableRouteIndex = lineIndex;
            routeStart.matchedTimetableEntryCount = line.trackEntries.size();
            routeStart.requiredSplineSequence = std::move(requiredSplineSequence);
            routeStart.requiredSceneryPathSequence = std::move(requiredSceneryPathSequence);
            routeStart.stopAtRequiredSequenceEnd = true;
            result.starts.push_back(std::move(routeStart));
            matchedTimetableRoutes.insert(lineIndex);
            break;
        }
    }
    completeTrace.finish();
    openbus::rendering::TraceScope prefixTrace("startup",
                                               "main.searchScheduledBusRoutes.prefixFallback");
    for (std::size_t lineIndex = 0; lineIndex < traffic.timetableRoutes.size(); ++lineIndex) {
        if (matchedTimetableRoutes.contains(lineIndex)) {
            continue;
        }
        const auto& line = traffic.timetableRoutes[lineIndex];
        if (line.stationCount == 0 || line.destinationName.empty() || line.lineName.empty() ||
            line.trackEntries.size() < minimumLineSplineCount ||
            line.scheduledDepartureMinutes.empty()) {
            continue;
        }
        const auto requirements = timetableRouteRequirements(line.trackEntries);
        std::size_t availablePrefixLength = 0;
        while (availablePrefixLength < requirements.size() &&
               !lanesForTimetableEntry(requirements[availablePrefixLength].splineId,
                                       requirements[availablePrefixLength].sceneryPathIndex)
                    .empty()) {
            ++availablePrefixLength;
        }
        if (availablePrefixLength < minimumLineSplineCount) {
            continue;
        }
        const auto& origins = lanesForTimetableEntry(requirements.front().splineId,
                                                     requirements.front().sceneryPathIndex);
        std::optional<MapBusLineRouteStart> bestFallback;
        for (const auto& origin : origins) {
            for (std::size_t prefixLength = availablePrefixLength;
                 prefixLength >= minimumLineSplineCount; --prefixLength) {
                std::vector<int> requiredSplineSequence;
                std::vector<std::optional<std::size_t>> requiredSceneryPathSequence;
                requiredSplineSequence.reserve(prefixLength);
                requiredSceneryPathSequence.reserve(prefixLength);
                for (std::size_t index = 0; index < prefixLength; ++index) {
                    requiredSplineSequence.push_back(requirements[index].splineId);
                    requiredSceneryPathSequence.push_back(requirements[index].sceneryPathIndex);
                }
                const auto routeSegments = renderer.trafficRouteSegments(
                    origin.splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD, origin.laneSelector,
                    0.0, 0, requiredSplineSequence, {2, std::nullopt, true, std::nullopt},
                    requiredSceneryPathSequence, true);
                const std::vector<openbus::map::MapTrafficRouteRequirement> requiredPrefix(
                    requirements.begin(),
                    requirements.begin() + static_cast<std::ptrdiff_t>(prefixLength));
                if (!openbus::map::mapTrafficTimetablePathContainedInRoute(requiredPrefix,
                                                                           routeSegments)) {
                    continue;
                }
                MapBusLineRouteStart routeStart;
                routeStart.entry = origin;
                routeStart.timetableRouteIndex = lineIndex;
                routeStart.matchedTimetableEntryCount = prefixLength;
                routeStart.requiredSplineSequence = std::move(requiredSplineSequence);
                routeStart.requiredSceneryPathSequence = std::move(requiredSceneryPathSequence);
                routeStart.stopAtRequiredSequenceEnd = true;
                routeStart.itineraryInaccurateFallback = true;
                if (!bestFallback || routeStart.matchedTimetableEntryCount >
                                         bestFallback->matchedTimetableEntryCount) {
                    bestFallback = std::move(routeStart);
                }
                break;
            }
        }
        if (bestFallback) {
            result.starts.push_back(std::move(*bestFallback));
            matchedTimetableRoutes.insert(lineIndex);
        }
    }
    prefixTrace.finish();
    openbus::rendering::TraceScope coverageTrace(
        "startup", "main.searchScheduledBusRoutes.missingCheckpointCoverage");
    for (std::size_t lineIndex = 0; lineIndex < traffic.timetableRoutes.size(); ++lineIndex) {
        if (matchedTimetableRoutes.contains(lineIndex)) {
            continue;
        }
        const auto& line = traffic.timetableRoutes[lineIndex];
        if (line.trackEntries.size() < minimumLineSplineCount ||
            line.scheduledDepartureMinutes.empty()) {
            continue;
        }
        const auto requirements = timetableRouteRequirements(line.trackEntries);
        std::vector<openbus::map::MapTrafficRouteRequirement> representedRequirements;
        std::vector<int> requiredSplineSequence;
        std::vector<std::optional<std::size_t>> requiredPathSequence;
        std::size_t missingCheckpointCount = 0;
        for (const auto& requirement : requirements) {
            if (lanesForTimetableEntry(requirement.splineId, requirement.sceneryPathIndex)
                    .empty()) {
                ++missingCheckpointCount;
                continue;
            }
            representedRequirements.push_back(requirement);
            requiredSplineSequence.push_back(requirement.splineId);
            requiredPathSequence.push_back(requirement.sceneryPathIndex);
        }
        if (missingCheckpointCount == 0 ||
            representedRequirements.size() < minimumLineSplineCount) {
            continue;
        }
        const auto& origins = lanesForTimetableEntry(requirements.front().splineId,
                                                     requirements.front().sceneryPathIndex);
        std::size_t bestUnconstrainedCoverage = 0;
        std::optional<openbus::map::MapTrafficLaneStart> bestUnconstrainedOrigin;
        std::size_t bestUnconstrainedSeed = 0;
        for (const auto& origin : origins) {
            for (std::size_t routeSeed = 0; routeSeed < routeSeedCount; ++routeSeed) {
                const auto routeSegments = renderer.trafficRouteSegments(
                    origin.splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD, origin.laneSelector,
                    0.0, routeSeed, requiredSplineSequence, {2, std::nullopt, true, std::nullopt},
                    requiredPathSequence, true, true, true);
                if (!openbus::map::mapTrafficTimetablePathContainedInRouteInOrder(
                        representedRequirements, routeSegments)) {
                    continue;
                }
                matchedTimetableRoutes.insert(lineIndex);
                break;
            }
            if (!matchedTimetableRoutes.contains(lineIndex)) {
                for (std::size_t routeSeed = 0; routeSeed < routeSeedCount; ++routeSeed) {
                    const auto routeSegments = renderer.trafficRouteSegments(
                        origin.splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD,
                        origin.laneSelector, 0.0, routeSeed, {},
                        {2, std::nullopt, true, std::nullopt});
                    std::vector<openbus::map::MapTrafficRouteRequirement> routeRequirements;
                    routeRequirements.reserve(routeSegments.size());
                    for (const auto& segment : routeSegments) {
                        routeRequirements.push_back({segment.splineId, segment.sceneryPathIndex});
                    }
                    const std::size_t coverage =
                        orderedTimetableCheckpointCount(representedRequirements, routeRequirements);
                    if (coverage > bestUnconstrainedCoverage) {
                        bestUnconstrainedCoverage = coverage;
                        bestUnconstrainedOrigin = origin;
                        bestUnconstrainedSeed = routeSeed;
                    }
                }
            }
            if (matchedTimetableRoutes.contains(lineIndex)) {
                break;
            }
        }
        if (!matchedTimetableRoutes.contains(lineIndex) && bestUnconstrainedOrigin) {
            result.timetableOriginDiagnostics.push_back(
                "Scheduled timetable graph coverage " + line.lineName + " (" + line.tripName +
                ") from spline=" + std::to_string(bestUnconstrainedOrigin->splineId) +
                ", lane=" + std::to_string(bestUnconstrainedOrigin->laneSelector) +
                ", route seed=" + std::to_string(bestUnconstrainedSeed) +
                ": unconstrained "
                "route follows " +
                std::to_string(bestUnconstrainedCoverage) + " of " +
                std::to_string(representedRequirements.size()) +
                " represented checkpoints in order, including " +
                std::to_string(missingCheckpointCount) +
                " timetable checkpoint(s) with no lane data.");
        }
    }
    coverageTrace.finish();
    openbus::rendering::TraceScope diagnosticTrace("startup",
                                                   "main.searchScheduledBusRoutes.diagnostics");
    for (std::size_t lineIndex = 0; lineIndex < traffic.timetableRoutes.size(); ++lineIndex) {
        const auto& line = traffic.timetableRoutes[lineIndex];
        if (line.trackEntries.size() < minimumLineSplineCount ||
            line.scheduledDepartureMinutes.empty() || matchedTimetableRoutes.contains(lineIndex)) {
            continue;
        }
        const auto requirements = timetableRouteRequirements(line.trackEntries);
        std::vector<openbus::map::MapTrafficRouteRequirement> representedRequirements;
        representedRequirements.reserve(requirements.size());
        for (const auto& requirement : requirements) {
            if (!lanesForTimetableEntry(requirement.splineId, requirement.sceneryPathIndex)
                     .empty()) {
                representedRequirements.push_back(requirement);
            }
        }
        if (representedRequirements.size() < 2) {
            continue;
        }
        const auto& firstEntry = representedRequirements.front();
        const auto& origins =
            lanesForTimetableEntry(firstEntry.splineId, firstEntry.sceneryPathIndex);
        std::size_t bestMatchedEntries = 0;
        std::optional<openbus::map::MapTrafficLaneStart> bestOrigin;
        for (const auto& origin : origins) {
            std::size_t lower = 2;
            std::size_t upper = representedRequirements.size();
            std::size_t matchedEntries = 1;
            while (lower <= upper) {
                const std::size_t middle = lower + (upper - lower) / 2;
                std::vector<int> requiredSplineSequence;
                std::vector<std::optional<std::size_t>> requiredPathSequence;
                requiredSplineSequence.reserve(middle);
                requiredPathSequence.reserve(middle);
                for (std::size_t index = 0; index < middle; ++index) {
                    requiredSplineSequence.push_back(representedRequirements[index].splineId);
                    requiredPathSequence.push_back(representedRequirements[index].sceneryPathIndex);
                }
                const auto routeSegments = renderer.trafficRouteSegments(
                    origin.splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD, origin.laneSelector,
                    0.0, 0, requiredSplineSequence, {2, std::nullopt, true, std::nullopt},
                    requiredPathSequence, true, true, true);
                const std::vector<openbus::map::MapTrafficRouteRequirement> prefix(
                    representedRequirements.begin(),
                    representedRequirements.begin() + static_cast<std::ptrdiff_t>(middle));
                if (openbus::map::mapTrafficTimetablePathContainedInRouteInOrder(prefix,
                                                                                 routeSegments)) {
                    matchedEntries = middle;
                    lower = middle + 1;
                } else {
                    upper = middle - 1;
                }
            }
            if (matchedEntries > bestMatchedEntries) {
                bestMatchedEntries = matchedEntries;
                bestOrigin = origin;
            }
        }
        if (!bestOrigin) {
            result.timetableOriginDiagnostics.push_back(
                "Scheduled timetable origin diagnostic " + line.lineName + " (" + line.tripName +
                "): no lane matches first checkpoint spline=" +
                std::to_string(firstEntry.splineId) +
                ", path=" + std::to_string(firstEntry.sceneryPathIndex.value_or(0)) + ".");
            continue;
        }
        std::string diagnostic =
            "Scheduled timetable origin diagnostic " + line.lineName + " (" + line.tripName +
            ") at spline=" + std::to_string(firstEntry.splineId) +
            ", lane=" + std::to_string(bestOrigin->laneSelector) + ": graph matches " +
            std::to_string(bestMatchedEntries) + " of " +
            std::to_string(representedRequirements.size()) + " represented ordered checkpoints " +
            "from the authored origin (" +
            std::to_string(line.trackEntries.size() - representedRequirements.size()) +
            " checkpoint(s) have no lane data).";
        if (bestMatchedEntries < representedRequirements.size()) {
            const auto& previous = representedRequirements[bestMatchedEntries - 1];
            const auto& next = representedRequirements[bestMatchedEntries];
            const auto& previousLanes =
                lanesForTimetableEntry(previous.splineId, previous.sceneryPathIndex);
            const auto& nextLanes = lanesForTimetableEntry(next.splineId, next.sceneryPathIndex);
            const auto nearestConnectionGap = renderer.trafficLaneConnectionGap(
                previous.splineId, previous.sceneryPathIndex, next.splineId, next.sceneryPathIndex);
            bool pairConnectsWithoutTurnLimit = false;
            bool pairConnectsWithTurnLimit = false;
            const std::vector<int> pairSplineSequence = {previous.splineId, next.splineId};
            const std::vector<std::optional<std::size_t>> pairPathSequence = {
                previous.sceneryPathIndex, next.sceneryPathIndex};
            for (const auto& lane : previousLanes) {
                const auto connects = [&](double turnRadius) {
                    const auto routeSegments = renderer.trafficRouteSegments(
                        lane.splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD, lane.laneSelector,
                        turnRadius, 0, pairSplineSequence, {2, std::nullopt, true, std::nullopt},
                        pairPathSequence, true, true, true);
                    return openbus::map::mapTrafficTimetablePathContainedInRouteInOrder(
                        {previous, next}, routeSegments);
                };
                pairConnectsWithoutTurnLimit = pairConnectsWithoutTurnLimit || connects(0.0);
                pairConnectsWithTurnLimit =
                    pairConnectsWithTurnLimit || connects(minimumTurnRadiusMeters);
            }
            bool graphBridgesUnrepresentedCheckpoints = false;
            bool unconstrainedGraphReachesNextRepresented = false;
            if (bestMatchedEntries < representedRequirements.size()) {
                const auto& nextRepresented = representedRequirements[bestMatchedEntries];
                const std::vector<int> bridgeSplineSequence = {previous.splineId,
                                                               nextRepresented.splineId};
                const std::vector<std::optional<std::size_t>> bridgePathSequence = {
                    previous.sceneryPathIndex, nextRepresented.sceneryPathIndex};
                for (const auto& lane : previousLanes) {
                    const auto routeSegments = renderer.trafficRouteSegments(
                        lane.splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD, lane.laneSelector,
                        0.0, 0, bridgeSplineSequence, {2, std::nullopt, true, std::nullopt},
                        bridgePathSequence, true, true, true);
                    if (openbus::map::mapTrafficTimetablePathContainedInRouteInOrder(
                            {previous, nextRepresented}, routeSegments)) {
                        graphBridgesUnrepresentedCheckpoints = true;
                        break;
                    }
                }
                for (const auto& lane : previousLanes) {
                    for (std::size_t seed = 0; seed < routeSeedCount; ++seed) {
                        const auto routeSegments = renderer.trafficRouteSegments(
                            lane.splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD,
                            lane.laneSelector, 0.0, seed, {},
                            {2, std::nullopt, true, std::nullopt});
                        const auto reached = std::find_if(
                            routeSegments.begin() + std::min<std::size_t>(1, routeSegments.size()),
                            routeSegments.end(), [&](const auto& segment) {
                                return segment.splineId == nextRepresented.splineId &&
                                       (!segment.sceneryPathIndex.has_value() ||
                                        segment.sceneryPathIndex ==
                                            nextRepresented.sceneryPathIndex);
                            });
                        if (reached != routeSegments.end()) {
                            unconstrainedGraphReachesNextRepresented = true;
                            break;
                        }
                    }
                    if (unconstrainedGraphReachesNextRepresented) {
                        break;
                    }
                }
            }
            diagnostic +=
                " First unconnected checkpoint: spline=" + std::to_string(next.splineId) +
                ", path=" + std::to_string(next.sceneryPathIndex.value_or(0)) +
                " (previous spline=" + std::to_string(previous.splineId) + " has " +
                std::to_string(previousLanes.size()) + " lane(s); next has " +
                std::to_string(nextLanes.size()) + "; direct pair connects without turn limit=" +
                (pairConnectsWithoutTurnLimit ? "yes" : "no") +
                ", with bus turn limit=" + (pairConnectsWithTurnLimit ? "yes" : "no") +
                "; nearest lane-end gap=" +
                (nearestConnectionGap
                     ? std::to_string(nearestConnectionGap->horizontalMeters) + "m horizontal, " +
                           std::to_string(nearestConnectionGap->verticalMeters) +
                           "m vertical, heading alignment=" +
                           std::to_string(nearestConnectionGap->headingAlignment)
                     : std::string("unavailable")) +
                "; next represented checkpoint=" + std::to_string(next.splineId) +
                "; graph bridges to it=" + (graphBridgesUnrepresentedCheckpoints ? "yes" : "no") +
                "; unconstrained routes reach it=" +
                (unconstrainedGraphReachesNextRepresented ? "yes" : "no") + ").";
        }
        result.timetableOriginDiagnostics.push_back(std::move(diagnostic));
    }
    diagnosticTrace.finish();
    for (const int splineId : candidateSplineIds) {
        if (timetableSplineIds.contains(splineId)) {
            ++result.sharedTimetableSplineIds;
        }
    }
    return result;
}

std::string formatSplineIds(const std::vector<int>& splineIds) {
    std::ostringstream formatted;
    formatted << '[';
    for (std::size_t index = 0; index < splineIds.size(); ++index) {
        if (index > 0) {
            formatted << ", ";
        }
        formatted << splineIds[index];
    }
    formatted << ']';
    return formatted.str();
}

std::string formatPlacement(const VehiclePlacement& placement) {
    std::ostringstream formatted;
    formatted << std::fixed << std::setprecision(3) << '(' << placement.position[0] << ", "
              << placement.position[1] << ", " << placement.position[2] << ')';
    return formatted.str();
}

VehiclePlacement onFootExitPlacement(const VehiclePlacement& busPlacement, double busWidthMeters) {
    VehiclePlacement placement = busPlacement;
    const double yawRadians = busPlacement.yawDegrees * std::numbers::pi / 180.0;
    const double sideOffset = std::max(2.0, busWidthMeters * 0.5 + 0.75);
    placement.position[0] -= std::sin(yawRadians) * sideOffset;
    placement.position[1] += std::cos(yawRadians) * sideOffset;
    return placement;
}

VehiclePlacement aiVehiclePlacement(int index, int vehicleCount) {
    if (vehicleCount == 1) {
        return {{5.0, 5.0, 0.0}, 0.0};
    }
    constexpr int columns = 20;
    constexpr double columnSpacing = 5.5;
    constexpr double rowSpacing = 8.0;
    const int column = index % columns;
    const int row = index / columns;
    const double centeredColumn = static_cast<double>(column) - (columns - 1) / 2.0;
    return {{centeredColumn * columnSpacing, 12.0 + row * rowSpacing, 0.0}, 0.0};
}

const char* benchmarkPhaseName(RenderBenchmarkPhase phase) {
    switch (phase) {
    case RenderBenchmarkPhase::Baseline:
        return "Benchmark.phase.baseline";
    case RenderBenchmarkPhase::CameraCycle:
        return "Benchmark.phase.cameraCycle";
    case RenderBenchmarkPhase::ThirdPersonZoom:
        return "Benchmark.phase.thirdPersonZoom";
    case RenderBenchmarkPhase::DrivingControls:
        return "Benchmark.phase.drivingControls";
    case RenderBenchmarkPhase::DashboardInteraction:
        return "Benchmark.phase.dashboardInteraction";
    }
    return "Benchmark.phase.unknown";
}

} // namespace

int main() {
    installCrashHandler();
    Logger applicationLog("Application");
    try {
        openbus::app::SteamPresence steamPresence;
        steamPresence.initializeFromEnvironment();
        applicationLog.Log("Starting OpenBus");
#if OPENBUS_ENABLE_PERF_TRACE
        const std::string traceEnabled = environmentValue("OPENBUS_TRACE");
        const std::string tracePath = environmentValue("OPENBUS_TRACE_FILE");
        applicationLog.Log(
            "Performance tracing instrumentation is compiled in; runtime=" +
            (traceEnabled.empty() ? std::string("disabled") : traceEnabled) +
            ", output=" + (tracePath.empty() ? std::string("openbus_trace.json") : tracePath) +
            ". Press F10 to toggle recording.");
#else
        applicationLog.Log("Performance tracing instrumentation is not compiled in.");
#endif

        const bool benchmarkMode =
            openbus::rendering::parseEnabledFlag(openbus::getEnvironment("OPENBUS_BENCHMARK"));
        const int windowWidth =
            benchmarkMode ? positiveEnvironmentInt("OPENBUS_BENCHMARK_WIDTH", 1280, 16384) : 1920;
        const int windowHeight =
            benchmarkMode ? positiveEnvironmentInt("OPENBUS_BENCHMARK_HEIGHT", 720, 16384) : 1080;
        applicationLog.Log("Loading: initializing Diligent renderer and no-API window.");
        RenderLoop renderer(windowWidth, windowHeight, "OpenBus", steamPresence);

        const std::filesystem::path omsiRoot = omsiRootPath();
        openbus::app::GameControlApi controlApi(omsiRoot, gameControlCaptureRootFromEnvironment());
        const bool controlApiRequested =
            openbus::rendering::parseEnabledFlag(openbus::getEnvironment("OPENBUS_CONTROL_HTTP"));
        if (benchmarkMode && controlApiRequested) {
            applicationLog.Warning(
                "Game control HTTP API is unavailable while render benchmark mode is active.");
        } else if (controlApi.startFromEnvironment()) {
            applicationLog.Log("Game control HTTP API listening at http://127.0.0.1:" +
                               std::to_string(controlApi.port()) +
                               "/api/v1 (OPENBUS_CONTROL_HTTP=1; no token configured).");
        }
        while (!renderer.shouldClose()) {
            if (controlApi.enabled()) {
                openbus::app::ControlStateSnapshot state;
                state.phase = benchmarkMode ? "loading" : "menu";
                controlApi.publishState(std::move(state));
            }
            StartupSelection startupSelection;
            if (benchmarkMode) {
                const std::string configuredMap = environmentValue("OPENBUS_MAP_PATH");
                startupSelection.mapDirectory =
                    omsiRoot / "maps" / (configuredMap.empty() ? "Cotterell" : configuredMap);
                {
                    openbus::rendering::TraceScope mapTrace("startup", "main.loadMapDefinition");
                    startupSelection.mapDefinition =
                        openbus::map::loadMapDefinition(startupSelection.mapDirectory);
                }
                SystemVariables currentCalendar;
                startupSelection.year = static_cast<int>(currentCalendar.get("year"));
                startupSelection.month = static_cast<int>(currentCalendar.get("month"));
                startupSelection.day = static_cast<int>(currentCalendar.get("day"));
                if (startupSelection.mapDefinition.environment.startDateYyyyMmDd.has_value()) {
                    const int startDate =
                        *startupSelection.mapDefinition.environment.startDateYyyyMmDd;
                    startupSelection.year = startDate / 10000;
                    startupSelection.month = (startDate / 100) % 100;
                    startupSelection.day = startDate % 100;
                }
                const double configuredHour =
                    nonnegativeEnvironmentDouble("OPENBUS_MAP_AI_HOUR", 12.0, 24.0);
                const double normalizedHour = std::fmod(configuredHour, 24.0);
                startupSelection.timeSeconds = normalizedHour * 3600.0;
                const std::string configuredSpawn = environmentValue("OPENBUS_MAP_SPAWN");
                const std::string configuredEntryPoint = environmentValue("OPENBUS_MAP_ENTRY");
                startupSelection.spawnEntryPoint =
                    !configuredSpawn.empty()
                        ? openbus::map::selectMapSpawnPoint(startupSelection.mapDefinition,
                                                            configuredSpawn)
                        : (!configuredEntryPoint.empty()
                               ? openbus::map::selectMapEntryPoint(startupSelection.mapDefinition,
                                                                   configuredEntryPoint)
                               : openbus::map::selectMapSpawnPoint(startupSelection.mapDefinition,
                                                                   {}));
            } else if (!renderer.runStartupMenu(omsiRoot, startupSelection,
                                                controlApi.enabled() ? &controlApi : nullptr)) {
                applicationLog.Log("Startup menu cancelled.");
                break;
            }

            std::string controlScenarioJobId = std::move(startupSelection.controlJobId);
            bool returnToMenu = false;
            {
                renderer.showStartupStatus(
                    "Resolving the selected map, bus, and vehicle configurations.");
                // Resolve configuration paths for the bus and model.
                std::filesystem::path busConfigPath;
                std::filesystem::path modelConfigPath;
                std::filesystem::path aiBusConfigPath;
                std::filesystem::path aiModelConfigPath;
                std::filesystem::path mapDirectory;
                int aiVehicleCount = 0;
                {
                    applicationLog.Log("Loading: resolving bus and model configuration paths.");
                    openbus::rendering::TraceScope trace("config",
                                                         "main.resolveConfigurationPaths");
                    if (benchmarkMode) {
                        busConfigPath = busConfigurationPathFor();
                        modelConfigPath = modelConfigurationPathForBus(busConfigPath);
                    } else {
                        busConfigPath = startupSelection.initialSimulationBusConfigPath;
                    }
                    const std::string configuredAiBusPath =
                        environmentValue("OPENBUS_AI_BUS_CONFIG");
                    const std::string configuredAiModelPath =
                        environmentValue("OPENBUS_AI_MODEL_CONFIG");
                    const bool hasAiBusPath = !configuredAiBusPath.empty();
                    const bool hasAiModelPath = !configuredAiModelPath.empty();
                    if (hasAiBusPath != hasAiModelPath) {
                        throw std::runtime_error("OPENBUS_AI_BUS_CONFIG and "
                                                 "OPENBUS_AI_MODEL_CONFIG must be set together");
                    }
                    if (hasAiBusPath) {
                        aiBusConfigPath = busConfigurationPathFor(configuredAiBusPath);
                        aiModelConfigPath =
                            modelConfigurationPathForBus(aiBusConfigPath, configuredAiModelPath);
                        aiVehicleCount = positiveEnvironmentInt("OPENBUS_AI_COUNT", 1, 200);
                    }
                    mapDirectory = startupSelection.mapDirectory;
                }

                applicationLog.Log("Using selected map manifest: " + pathToUtf8(mapDirectory));
                openbus::map::MapDefinition mapDefinition =
                    std::move(startupSelection.mapDefinition);
                SystemVariables mapCalendar;
                double mapAiStartHour = startupSelection.timeSeconds / 3600.0;
                mapCalendar.configureSimulationClock(startupSelection.year, startupSelection.month,
                                                     startupSelection.day,
                                                     startupSelection.timeSeconds);
                int mapCalendarYear = static_cast<int>(mapCalendar.get("year"));
                int mapCalendarMonth = static_cast<int>(mapCalendar.get("month"));
                int mapCalendarDay = static_cast<int>(mapCalendar.get("day"));
                const std::chrono::year_month_day mapCalendarDate{
                    std::chrono::year{mapCalendarYear},
                    std::chrono::month{static_cast<unsigned>(mapCalendarMonth)},
                    std::chrono::day{static_cast<unsigned>(mapCalendarDay)}};
                if (!mapCalendarDate.ok()) {
                    throw std::runtime_error(
                        "Map calendar system variables contain an invalid date");
                }
                const auto chronoTimetableCount = openbus::map::applyMapChronoTimetables(
                    mapDefinition,
                    mapCalendarYear * 10000 + mapCalendarMonth * 100 + mapCalendarDay);
                applicationLog.Log("Active Chrono timetable scenarios: " +
                                   std::to_string(chronoTimetableCount));
                const auto chronoTileCount = openbus::map::applyMapChronoTiles(
                    mapDefinition,
                    mapCalendarYear * 10000 + mapCalendarMonth * 100 + mapCalendarDay);
                applicationLog.Log("Active Chrono map tile overrides: " +
                                   std::to_string(chronoTileCount));
                double mapAiStartSimulationTime = 0.0;
                const std::size_t terrainSidecars = static_cast<std::size_t>(
                    std::count_if(mapDefinition.tiles.begin(), mapDefinition.tiles.end(),
                                  [](const openbus::map::MapTileReference& tile) {
                                      return tile.hasTerrainFile;
                                  }));
                std::size_t groundTextureSidecars = 0;
                for (const openbus::map::MapTileReference& tile : mapDefinition.tiles) {
                    groundTextureSidecars += tile.groundTextureSidecars.size();
                }
                const std::string displayMapName = !mapDefinition.metadata.friendlyName.empty()
                                                       ? mapDefinition.metadata.friendlyName
                                                       : mapDefinition.metadata.name;
                const std::string mapNameSummary =
                    displayMapName.empty() ? std::string{} : ", name=" + displayMapName;
                applicationLog.Log(
                    "Map manifest loaded: tiles=" + std::to_string(mapDefinition.tiles.size()) +
                    ", terrain sidecars=" + std::to_string(terrainSidecars) +
                    ", ground-texture sidecars=" + std::to_string(groundTextureSidecars) +
                    ", ground textures=" + std::to_string(mapDefinition.groundTextures.size()) +
                    ", entrypoints=" + std::to_string(mapDefinition.entryPoints.size()) +
                    mapNameSummary + ".");
                for (const ConfigurationDiagnostic& diagnostic :
                     mapDefinition.diagnostics.entries) {
                    const bool unsupportedTimetableSection =
                        diagnostic.message.starts_with("unsupported timetable section in ");
                    applicationLog.Log(
                        diagnostic.severity == ConfigurationDiagnostic::Severity::Error
                            ? LogLevel::Error
                            : (unsupportedTimetableSection ? LogLevel::Info : LogLevel::Warning),
                        "Map global.cfg line " + std::to_string(diagnostic.line) + " [" +
                            diagnostic.keyword + "]: " + diagnostic.message);
                }
                const std::size_t spawnEntryPoint = startupSelection.spawnEntryPoint;
                const std::size_t groundTextureIndex = openbus::map::selectMapGroundTextureIndex(
                    mapDefinition, environmentValue("OPENBUS_MAP_GROUNDTEX"));
                const VehiclePlacement busPlacement =
                    mapDefinition.entryPoints[spawnEntryPoint].placement;
                if (!benchmarkMode) {
                    renderer.SetNoBusSpawnPoint(busPlacement);
                }
                applicationLog.Log("Map " + pathToUtf8(mapDirectory) + " spawn: [" +
                                   std::to_string(spawnEntryPoint) + "] " +
                                   mapDefinition.entryPoints[spawnEntryPoint].name + " at " +
                                   formatPlacement(busPlacement) + " m, yaw " +
                                   std::to_string(busPlacement.yawDegrees) + " deg");

                BusConfiguration configuration;
                ModelConfig modelConfiguration;
                {
                    renderer.showStartupStatus(
                        "Loading the initial bus physics and model configuration.");
                    openbus::rendering::TraceScope trace("config", "main.loadInitialSimulationBus");
                    std::vector<std::filesystem::path> candidates =
                        benchmarkMode ? std::vector<std::filesystem::path>{busConfigPath}
                                      : startupSelection.simulationBusConfigCandidates;
                    if (candidates.empty()) {
                        candidates.push_back(busConfigPath);
                    }
                    std::string lastLoadError;
                    bool loaded = false;
                    for (const std::filesystem::path& candidate : candidates) {
                        try {
                            const std::filesystem::path candidateModelConfig =
                                benchmarkMode ? modelConfigPath
                                              : modelConfigurationPathForBusFromConfig(candidate);
                            applicationLog.Log("Loading bus physics configuration: " +
                                               candidate.string());
                            BusConfiguration candidateConfiguration =
                                loadBusConfiguration(candidate, candidateModelConfig);
                            ModelConfig candidateModelConfiguration =
                                loadBusModelConfigurationFromModelConfig(candidateModelConfig);
                            busConfigPath = candidate;
                            modelConfigPath = candidateModelConfig;
                            configuration = std::move(candidateConfiguration);
                            modelConfiguration = std::move(candidateModelConfiguration);
                            loaded = true;
                            applicationLog.Log("Initial simulation bus configuration loaded.");
                            break;
                        } catch (const std::exception& error) {
                            lastLoadError = error.what();
                            applicationLog.Warning("Initial simulation bus unavailable '" +
                                                   candidate.string() + "': " + error.what());
                        }
                    }
                    if (!loaded) {
                        throw std::runtime_error(
                            "No usable bus configuration was found for the initial "
                            "on-foot simulation: " +
                            lastLoadError);
                    }
                }

                {
                    renderer.showStartupStatus("Writing configuration snapshots.");
                    applicationLog.Log("Loading: writing configuration snapshots.");
                    openbus::rendering::TraceScope trace("config",
                                                         "main.writeConfigurationSnapshots");
                    std::ofstream configurationOutput("OpenBus_configuration.json",
                                                      std::ios::trunc);
                    if (!configurationOutput) {
                        applicationLog.Error("Failed to open OpenBus_configuration.json");
                        throw std::runtime_error("Failed to open OpenBus_configuration.json");
                    }
                    writeBusConfigurationJson(configurationOutput, configuration);
                    configurationOutput.flush();
                    std::ofstream modelConfigurationOutput("OpenBus_model_configuration.json",
                                                           std::ios::trunc);
                    if (!modelConfigurationOutput) {
                        applicationLog.Error("Failed to open OpenBus_model_configuration.json");
                        throw std::runtime_error("Failed to open OpenBus_model_configuration.json");
                    }
                    writeModelConfigurationJson(modelConfigurationOutput, modelConfigPath,
                                                modelConfiguration);
                    modelConfigurationOutput.flush();
                }

                const auto loadSpawnTerrain = [&](const VehiclePlacement& placement) {
                    const int spawnTileX = static_cast<int>(
                        std::floor(placement.position[0] / mapDefinition.coordinates.tileSize));
                    const int spawnTileY = static_cast<int>(
                        std::floor(placement.position[1] / mapDefinition.coordinates.tileSize));
                    std::pair<std::vector<TerrainCollisionGrid>, std::vector<std::pair<int, int>>>
                        loaded;
                    for (const openbus::map::MapTileReference& tile : mapDefinition.tiles) {
                        if (!tile.hasTerrainFile || std::abs(tile.x - spawnTileX) > 2 ||
                            std::abs(tile.y - spawnTileY) > 2) {
                            continue;
                        }
                        try {
                            openbus::rendering::TraceScope tileTrace(
                                "startup", "main.loadSpawnTerrain.loadTerrainGrid");
                            const openbus::map::TerrainGrid grid =
                                openbus::map::loadTerrainGrid(tile.terrainPath);
                            loaded.first.push_back({tile.x, tile.y,
                                                    mapDefinition.coordinates.tileSize,
                                                    grid.intervals, grid.heights});
                            loaded.second.emplace_back(tile.x, tile.y);
                        } catch (const std::exception& error) {
                            applicationLog.Warning(
                                "Spawn terrain collision unavailable for tile (" +
                                std::to_string(tile.x) + "," + std::to_string(tile.y) +
                                "): " + error.what());
                        }
                    }
                    if (loaded.first.empty()) {
                        throw std::runtime_error(
                            "No terrain collision could be loaded around the spawn point");
                    }
                    return loaded;
                };
                renderer.showStartupStatus(
                    "Loading terrain collision around the selected spawn point.");
                applicationLog.Log("Loading spawn terrain collision.");
                openbus::rendering::TraceScope spawnTerrainTrace("startup",
                                                                 "main.loadSpawnCollisionTerrain");
                auto [spawnTerrain, preloadedTerrainTiles] = loadSpawnTerrain(busPlacement);
                spawnTerrainTrace.finish();
                applicationLog.Log("Spawn terrain collision preloaded: " +
                                   std::to_string(spawnTerrain.size()) + " tiles.");
                renderer.showStartupStatus(
                    "Initializing physics and starting map collision streaming.");
                applicationLog.Log("Loading: initializing bus simulation and collision streaming.");
                openbus::rendering::TraceScope simulationTrace(
                    "startup", "main.initializeSimulationAndCollision");
                auto world =
                    std::make_unique<World>(busPlacement.position[2], std::move(spawnTerrain),
                                            std::vector<StaticCollisionMesh>{}, false);
                auto collisionStreamer = std::make_unique<openbus::map::MapCollisionStreamer>(
                    mapDefinition, omsiRootPath(), *world, renderer.activeMapTileRadius(),
                    renderer.activeMapTileRadius(), std::move(preloadedTerrainTiles));
                const bool freezeInitialSimulation = !benchmarkMode && !startupSelection.spawnInBus;
                auto simulation =
                    std::make_unique<BusSimulation>(*world, configuration, busPlacement, 60.0, 8);
                simulation->setFrozen(freezeInitialSimulation);
                const auto updateCollisionStreaming =
                    [&renderer, &collisionStreamer](
                        double worldX, double worldY,
                        const std::vector<std::pair<int, int>>& loadedGeometryTiles) {
                        collisionStreamer->setRadius(renderer.activeMapTileRadius());
                        collisionStreamer->update(worldX, worldY, loadedGeometryTiles);
                    };
                simulationTrace.finish();

                const std::string metarStation = environmentValue("OPENBUS_METAR_STATION");
                if (!metarStation.empty()) {
                    applicationLog.Log("Fetching NOAA METAR for station " +
                                       openbus::noaaMetarStation(metarStation) + ".");
                    renderer.showStartupStatus("Fetching current NOAA weather report.");
                }
                const openbus::WeatherState weather = openbus::weatherFromEnvironment();
                renderer.SetWeather(weather);
                if (!metarStation.empty())
                    renderer.EnableMetarRefresh(metarStation, weather);
                const bool automaticClutchEnabled =
                    booleanEnvironmentValue("OPENBUS_AUTO_CLUTCH", false);
                renderer.SetAutoClutch(automaticClutchEnabled);
                std::optional<openbus::MapGeoAnchor> mapGeoAnchor;
                try {
                    mapGeoAnchor = openbus::resolveMapGeoAnchor(mapDirectory);
                } catch (const std::exception& error) {
                    applicationLog.Error("Ignoring map geo anchor: " + std::string(error.what()));
                }
                if (mapGeoAnchor) {
                    applicationLog.Log("Map geo anchor from " + mapGeoAnchor->source + ": " +
                                       std::to_string(mapGeoAnchor->coordinate.latitude) + ", " +
                                       std::to_string(mapGeoAnchor->coordinate.longitude));
                }
                renderer.SetMapGeoAnchor(mapGeoAnchor);
                renderer.ConfigureDayNight(openbus::finiteEnvironmentDouble(
                    "OPENBUS_SOLAR_LATITUDE",
                    mapGeoAnchor ? mapGeoAnchor->coordinate.latitude : 52.52));
                if (!environmentValue("OPENBUS_SUN_ALTITUDE").empty()) {
                    renderer.SetSunAltitude(
                        openbus::finiteEnvironmentDouble("OPENBUS_SUN_ALTITUDE", 60.0));
                }
                const char* weatherName = weather.precipitationType == 1   ? "rain"
                                          : weather.precipitationType == 2 ? "snow"
                                                                           : "clear";
                applicationLog.Log(
                    "Weather initialized: " + std::string(weatherName) +
                    ", precipitation rate=" + std::to_string(weather.precipitationRate) +
                    ", temperature C=" + std::to_string(weather.temperatureCelsius) +
                    ", absolute humidity g/m3=" +
                    std::to_string(weather.absoluteHumidityGramsPerCubicMeter) + ", visibility m=" +
                    (weather.visibilityMeters ? std::to_string(*weather.visibilityMeters)
                                              : std::string("unknown")) +
                    ", brightness=" +
                    (weather.brightness ? std::to_string(*weather.brightness)
                                        : std::string("unknown")) +
                    ", auto clutch=" +
                    std::string(automaticClutchEnabled ? "enabled" : "disabled") +
                    ", sun altitude=" +
                    (environmentValue("OPENBUS_SUN_ALTITUDE").empty()
                         ? std::string("automatic")
                         : environmentValue("OPENBUS_SUN_ALTITUDE") + " degrees") +
                    ".");
                applicationLog.Log("Loading map scene: terrain, tile index, scenery and roads.");
                renderer.showStartupStatus(
                    "Loading map assets and preparing the spawn-area render tiles.");
                openbus::rendering::TraceScope mapSceneTrace("startup", "main.initializeMapScene");
                {
                    openbus::rendering::TraceScope mapSetupTrace("startup",
                                                                 "main.startMapSceneLoading");
                    renderer.SetMap(mapDefinition, spawnEntryPoint, groundTextureIndex,
                                    omsiRootPath());
                }
                applicationLog.Log("Map scene loaded; initializing spawn render window.");
                {
                    openbus::rendering::TraceScope renderTileTrace("startup",
                                                                   "main.prepareSpawnRenderTiles");
                    renderer.updateMapStreaming(busPlacement.position[0], busPlacement.position[1]);
                }
                const std::vector<std::pair<int, int>> spawnLoadedGeometryTiles =
                    renderer.loadedMapTiles();
                std::vector<std::pair<int, int>> roadTrafficPoolLoadedTiles =
                    spawnLoadedGeometryTiles;
                renderer.showStartupStatus("Building collision for the spawn tile.");
                {
                    openbus::rendering::TraceScope scheduleCollisionTrace(
                        "startup", "main.scheduleSpawnCollision");
                    updateCollisionStreaming(busPlacement.position[0], busPlacement.position[1],
                                             spawnLoadedGeometryTiles);
                }
                applicationLog.Log(
                    "Map collision streaming scheduled with spawn terrain already active; "
                    "spawn tile collision will be ready before the first frame: resident "
                    "tiles=" +
                    std::to_string(collisionStreamer->loadedTileCount()) +
                    "; map manifest tiles=" + std::to_string(mapDefinition.tiles.size()) + ".");
                mapSceneTrace.finish();
                std::size_t reportedCollisionTileCount = collisionStreamer->loadedTileCount();
                Vehicle* playerVehicle = nullptr;
                Vehicle* mapBusVehicle = nullptr;
                std::filesystem::path playerBusConfigPath;
                struct ArticulatedRearRuntime {
                    std::unique_ptr<BusSimulation> simulation;
                    std::optional<ArticulatedBusCoupling> coupling;
                    Vehicle* vehicle = nullptr;
                    Vehicle* frontVehicle = nullptr;
                    double centerOfGravityHeight = 0.0;
                };
                ArticulatedRearRuntime articulatedRear;
                const auto createArticulatedRear = [&](Vehicle& frontVehicle,
                                                       const std::filesystem::path& frontConfigPath,
                                                       const VehiclePlacement& frontPlacement,
                                                       BusSimulation& frontSimulation, bool frozen,
                                                       ModelLoadingPolicy loadingPolicy) {
                    ArticulatedRearRuntime rear;
                    if (!frontVehicle.rearCouplingReference.has_value()) {
                        return rear;
                    }
                    const std::filesystem::path rearConfigPath =
                        frontVehicle.rearCouplingReference->vehicleConfigPath;
                    if (rearConfigPath.empty()) {
                        throw std::runtime_error(
                            "The front bus has an empty rear coupling configuration path");
                    }

                    BusConfiguration frontConfiguration = loadBusConfiguration(
                        frontConfigPath, modelConfigurationPathForBusFromConfig(frontConfigPath));
                    BusConfiguration rearConfiguration = loadBusConfiguration(
                        rearConfigPath, modelConfigurationPathForBusFromConfig(rearConfigPath));
                    const VehiclePlacement rearPlacement = articulatedRearPlacement(
                        frontConfiguration, frontPlacement, rearConfiguration);
                    rear.centerOfGravityHeight = rearConfiguration.centerOfGravityHeight;
                    rear.simulation = std::make_unique<BusSimulation>(
                        *world, std::move(rearConfiguration), rearPlacement,
                        frontSimulation.physicsHz(), 8);
                    rear.simulation->setFrozen(frozen);
                    rear.coupling.emplace(
                        BusSimulation::coupleRearSection(frontSimulation, *rear.simulation));
                    rear.vehicle = renderer.AddVehicle(
                        rearConfigPath, modelConfigurationPathForBusFromConfig(rearConfigPath),
                        rearPlacement, loadingPolicy, false, {}, false);
                    rear.frontVehicle = &frontVehicle;
                    rear.vehicle->usePlayerSoundViewpoint = rear.vehicle->coupleFrontOpenForSound;
                    rear.vehicle->setOdeSimulation(*rear.simulation);
                    rear.vehicle->setPassengerMassSimulation(*rear.simulation);
                    rear.vehicle->wheelsFromOde = true;
                    rear.vehicle->odeWheelIndexOffset = frontSimulation.wheelCount();
                    rear.vehicle->updateSimulationVariables(*rear.simulation, 0.0, 0.0, 0.0);
                    return rear;
                };
                const auto clearArticulatedRear = [&]() {
                    articulatedRear.coupling.reset();
                    if (articulatedRear.vehicle != nullptr) {
                        if (articulatedRear.frontVehicle != nullptr) {
                            articulatedRear.frontVehicle->detachPassengerServiceSection(
                                *articulatedRear.vehicle);
                        }
                        renderer.RemoveCoupledVehicle(articulatedRear.vehicle);
                        articulatedRear.vehicle = nullptr;
                        articulatedRear.frontVehicle = nullptr;
                    }
                    articulatedRear.simulation.reset();
                    articulatedRear.centerOfGravityHeight = 0.0;
                };
                const auto updateArticulatedRearPlacement = [&]() {
                    if (articulatedRear.simulation == nullptr ||
                        articulatedRear.vehicle == nullptr) {
                        return;
                    }
                    const BodyPose pose = articulatedRear.simulation->chassisPose();
                    const auto& rotation = pose.rotation;
                    const double pitch = std::asin(std::clamp(rotation[6], -1.0, 1.0));
                    const double cosinePitch = std::cos(pitch);
                    const double roll =
                        std::abs(cosinePitch) > 1.0e-8 ? std::atan2(rotation[7], rotation[8]) : 0.0;
                    const double yaw = std::atan2(rotation[3], rotation[0]);
                    articulatedRear.vehicle->placement = {
                        {pose.position[0] - articulatedRear.centerOfGravityHeight * rotation[2],
                         pose.position[1] - articulatedRear.centerOfGravityHeight * rotation[5],
                         pose.position[2] - articulatedRear.centerOfGravityHeight * rotation[8]},
                        yaw * 180.0 / std::numbers::pi,
                        pitch * 180.0 / std::numbers::pi,
                        roll * 180.0 / std::numbers::pi};
                };
                const auto updateArticulatedRearVariables = [&]() {
                    if (articulatedRear.simulation == nullptr ||
                        articulatedRear.vehicle == nullptr) {
                        return;
                    }
                    Vehicle& rearVehicle = *articulatedRear.vehicle;
                    BusSimulation& rearSimulation = *articulatedRear.simulation;
                    rearVehicle.updateSimulationVariables(
                        rearSimulation, rearVehicle.variables.get("throttle"),
                        rearVehicle.variables.get("steering"), rearVehicle.variables.get("brake"));
                    if (const std::optional<BusCollisionEvent> collision =
                            rearSimulation.consumeCollisionEvent();
                        collision.has_value()) {
                        rearVehicle.variables.set("coll_pos_x",
                                                  static_cast<float>(collision->position[0]));
                        rearVehicle.variables.set("coll_pos_y",
                                                  static_cast<float>(collision->position[1]));
                        rearVehicle.variables.set("coll_pos_z",
                                                  static_cast<float>(collision->position[2]));
                        rearVehicle.variables.set("coll_energy",
                                                  static_cast<float>(collision->energy));
                        if (rearVehicle.scripts) {
                            rearVehicle.scripts->invokeSystemTrigger("collision");
                        }
                    }
                };
                std::vector<double> frontBrakes;
                std::vector<double> frontSprings;
                std::vector<double> rearBrakes;
                std::vector<double> rearSprings;
                const auto updatePlayerPhysics = [&](double elapsedSeconds) {
                    renderer.physicsWheelBrakeForces(simulation->axleCount(), frontBrakes);
                    renderer.physicsAxleSpringFactors(simulation->axleCount(), frontSprings);
                    if (articulatedRear.simulation == nullptr) {
                        simulation->updateWithWheelTorqueAndBrakeForces(
                            elapsedSeconds, renderer.physicsWheelTorque(),
                            renderer.physicsSteering(), frontBrakes, frontSprings);
                        return;
                    }
                    const BusStepInput frontInput{renderer.physicsWheelTorque(),
                                                  renderer.physicsSteering(), frontBrakes,
                                                  frontSprings, true};
                    renderer.physicsWheelBrakeForces(*articulatedRear.vehicle,
                                                     articulatedRear.simulation->axleCount(),
                                                     rearBrakes);
                    renderer.physicsAxleSpringFactors(*articulatedRear.vehicle,
                                                      articulatedRear.simulation->axleCount(),
                                                      rearSprings);
                    const BusStepInput rearInput{0.0, 0.0, rearBrakes, rearSprings, true};
                    BusSimulation::updateTogether(*simulation, frontInput,
                                                  *articulatedRear.simulation, rearInput,
                                                  elapsedSeconds);
                };
                renderer.showStartupStatus("Preparing the player vehicle and map traffic.");
                openbus::rendering::TraceScope preFrameSetupTrace(
                    "startup", "main.prepareInitialVehiclesAndTraffic");
                if (benchmarkMode || startupSelection.spawnInBus) {
                    openbus::rendering::TraceScope playerVehicleTrace("startup",
                                                                      "main.createPlayerVehicle");
                    applicationLog.Log("Loading player vehicle: " + busConfigPath.string());
                    playerVehicle =
                        renderer.AddVehicle(busConfigPath, modelConfigPath, busPlacement,
                                            {AssetLoadingMode::Deferred, AssetLoadingMode::Eager},
                                            false, startupSelection.vehicleSetup);
                    mapBusVehicle = playerVehicle;
                    playerBusConfigPath = busConfigPath;
                    articulatedRear = createArticulatedRear(
                        *playerVehicle, playerBusConfigPath, busPlacement, *simulation,
                        freezeInitialSimulation,
                        {AssetLoadingMode::Deferred, AssetLoadingMode::Eager});
                    if (articulatedRear.vehicle != nullptr) {
                        playerVehicle->attachPassengerServiceSection(*articulatedRear.vehicle);
                    }
                    renderer.SetPlayerVehicle(playerVehicle);
                    applicationLog.Log(
                        "Player vehicle initialized; preparing AI traffic and pedestrians.");
                } else {
                    applicationLog.Log("Starting on foot; use the in-game panel to spawn a bus.");
                }
                if (!aiBusConfigPath.empty()) {
                    openbus::rendering::TraceScope aiVehiclePoolTrace(
                        "startup", "main.createConfiguredAiVehiclePool");
                    std::cout << "AI_VEHICLES=" << aiVehicleCount << '\n';
                    for (int index = 0; index < aiVehicleCount; ++index) {
                        renderer.AddVehicle(
                            aiBusConfigPath, aiModelConfigPath,
                            aiVehiclePlacement(index, aiVehicleCount),
                            {AssetLoadingMode::Deferred, AssetLoadingMode::Deferred}, true);
                    }
                }
                const int mapAiBaseCount =
                    nonnegativeEnvironmentInt("OPENBUS_MAP_AI_COUNT", 200, 1000);
                const int mapAiBusCount =
                    nonnegativeEnvironmentInt("OPENBUS_MAP_BUS_COUNT", 20, 200);
                const int mapHumanBaseCount =
                    nonnegativeEnvironmentInt("OPENBUS_MAP_HUMAN_COUNT", 8, 200);
                const double scheduledHumanScale =
                    nonnegativeEnvironmentDouble("OPENBUS_MAP_SCHEDULED_HUMAN_SCALE", 1.0, 100.0);
                const double mapTrafficDensityMultiplier = nonnegativeEnvironmentDouble(
                    "OPENBUS_MAP_TRAFFIC_DENSITY_MULTIPLIER", 1.0, 1000.0);
                const std::size_t mapAiBusPoolCount = mapTrafficPopulationForTestDensity(
                    static_cast<std::size_t>(mapAiBusCount), 1.0, mapTrafficDensityMultiplier);
                if (mapTrafficDensityMultiplier != 1.0) {
                    applicationLog.Log("Map traffic density multiplier is " +
                                       std::to_string(mapTrafficDensityMultiplier) +
                                       "x (OPENBUS_MAP_TRAFFIC_DENSITY_MULTIPLIER; no fixed active "
                                       "population cap).");
                }
                const bool mapTrafficSpawnInView =
                    booleanEnvironmentValue("OPENBUS_MAP_AI_SPAWN_VISIBLE", false);
                const std::vector<openbus::map::MapAiRoadVehicle> availableAiRoadVehicles =
                    openbus::map::mapAiRoadVehicles(mapDefinition.aiTraffic);
                std::unordered_set<std::string> uniqueAiRoadVehiclePaths;
                for (const openbus::map::MapAiRoadVehicle& vehicle : availableAiRoadVehicles) {
                    uniqueAiRoadVehiclePaths.insert(vehicle.assetPath);
                }
                applicationLog.Log("Map road AI model candidates: " +
                                   std::to_string(uniqueAiRoadVehiclePaths.size()) +
                                   " unique configuration(s) across " +
                                   std::to_string(availableAiRoadVehicles.size()) +
                                   " group entries.");
                std::function<void()> queueAdditionalMapRoadTraffic;
                renderer.SetMapCalendar(mapCalendarYear, mapCalendarMonth, mapCalendarDay,
                                        mapAiStartHour * 3600.0);
                renderer.SetMapTrafficSpawnInView(mapTrafficSpawnInView);
                if (mapTrafficSpawnInView) {
                    applicationLog.Log("Map AI traffic may spawn in camera view "
                                       "(OPENBUS_MAP_AI_SPAWN_VISIBLE=1); active-tile and "
                                       "collision-clearance checks "
                                       "remain enabled.");
                }
                openbus::rendering::TraceScope roadTrafficTrace("startup",
                                                                "main.prepareMapRoadTrafficPool");
                if (mapAiBaseCount == 0) {
                    applicationLog.Log(
                        "Map-driven AI traffic is disabled by OPENBUS_MAP_AI_COUNT=0.");
                } else {
                    const int startDensityDayClassMask =
                        openbus::map::mapAiTrafficDensityDayClassMaskAtElapsedSeconds(
                            mapDefinition.aiTraffic, mapCalendarYear, mapCalendarMonth,
                            mapCalendarDay, mapAiStartHour, 0.0);
                    const std::optional<double> groupDensity =
                        openbus::map::mapAiRoadTrafficDensityAtHour(
                            mapDefinition.aiTraffic, availableAiRoadVehicles, mapAiStartHour,
                            startDensityDayClassMask);
                    const std::optional<double> sampledDensity =
                        groupDensity.has_value()
                            ? groupDensity
                            : openbus::map::mapGlobalTrafficDensityAtHour(
                                  mapDefinition.aiTraffic.roadDensity, mapAiStartHour);
                    const std::optional<double> configuredDensity =
                        openbus::map::mapScaleTrafficDensityByPercent(
                            sampledDensity, mapDefinition.metadata.aiMaxCountRandomPercent);
                    const double roadDensity =
                        configuredDensity.value_or(1.0) * mapTrafficDensityMultiplier;
                    const std::size_t targetRoadVehicleCount = mapTrafficPopulationForTestDensity(
                        static_cast<std::size_t>(mapAiBaseCount), configuredDensity,
                        mapTrafficDensityMultiplier);
                    const bool hasGroupDensitySchedule =
                        mapDefinition.aiTraffic.hasUnscheduledTrafficDensityFile;
                    const std::vector<openbus::map::MapAiRoadTrafficGroupPopulation>
                        roadVehiclePoolByGroup =
                            hasGroupDensitySchedule
                                ? openbus::map::mapAiMaximumRoadTrafficPoolByGroup(
                                      mapDefinition.aiTraffic, availableAiRoadVehicles,
                                      static_cast<std::size_t>(mapAiBaseCount),
                                      mapTrafficDensityMultiplier *
                                          (mapDefinition.metadata.aiMaxCountRandomPercent / 100.0))
                                : std::vector<openbus::map::MapAiRoadTrafficGroupPopulation>{};
                    std::size_t roadVehiclePoolCount = 0;
                    if (hasGroupDensitySchedule) {
                        for (const auto& groupPopulation : roadVehiclePoolByGroup) {
                            roadVehiclePoolCount += groupPopulation.populationCount;
                        }
                    } else {
                        roadVehiclePoolCount =
                            openbus::map::mapMaximumTrafficPopulationForDensitySchedule(
                                static_cast<std::size_t>(mapAiBaseCount),
                                mapDefinition.aiTraffic.roadDensity, mapTrafficDensityMultiplier,
                                mapDefinition.metadata.aiMaxCountRandomPercent);
                    }
                    const std::vector<openbus::map::MapAiRoadVehicle> aiRoadVehicles =
                        openbus::map::mapAiRoadVehiclesForPool(mapDefinition.aiTraffic);
                    std::unordered_map<std::size_t, std::vector<openbus::map::MapAiRoadVehicle>>
                        poolVehiclesByGroup;
                    for (const auto& vehicle : aiRoadVehicles) {
                        if (vehicle.selectionWeight > 0.0) {
                            poolVehiclesByGroup[vehicle.groupIndex].push_back(vehicle);
                        }
                    }
                    if (!configuredDensity.has_value()) {
                        applicationLog.Warning("Map road traffic density is unavailable at " +
                                               std::to_string(mapAiStartHour) +
                                               "h; using density factor 1.0.");
                    }
                    if (aiRoadVehicles.empty()) {
                        applicationLog.Warning(
                            "Map road traffic not spawned: supported NormalCar(s), Trucks, "
                            "Commercial(s), "
                            "and Ambulance groups have no loadable .ovh/.bus entries.");
                    } else if (!hasGroupDensitySchedule &&
                               !openbus::map::selectMapAiRoadVehicle(aiRoadVehicles, 1)
                                    .has_value()) {
                        applicationLog.Log(
                            "Map road traffic not spawned: unsched_trafficdens.txt has no positive "
                            "density for a supported group at the selected weekday and hour.");
                    } else if (roadVehiclePoolCount == 0) {
                        applicationLog.Log("Map road traffic schedule has no positive population.");
                    } else {
                        queueAdditionalMapRoadTraffic = [&, roadVehiclePoolCount,
                                                         targetRoadVehicleCount, roadDensity,
                                                         hasGroupDensitySchedule,
                                                         roadVehiclePoolByGroup, aiRoadVehicles,
                                                         poolVehiclesByGroup,
                                                         addedTrafficVehicles = std::size_t{0},
                                                         activeTileQueuedVehicles = std::size_t{0},
                                                         noCompatibleSpawnLaneCount =
                                                             std::size_t{0},
                                                         rejectedTrafficRouteCount = std::size_t{0},
                                                         poolGroupCursor = std::size_t{0},
                                                         nextCandidateSeed = std::size_t{0},
                                                         lastSpawnLanes = std::vector<
                                                             openbus::map::MapTrafficLaneStart>{},
                                                         hasObservedSpawnLanes = false,
                                                         hasLoggedPoolState = false,
                                                         ungroupedVehicleSelectionOrdinal =
                                                             std::size_t{0},
                                                         vehicleSelectionOrdinals =
                                                             std::unordered_map<std::size_t,
                                                                                std::size_t>{},
                                                         vehicleTypes = std::unordered_map<
                                                             std::string,
                                                             std::unordered_map<int, int>>{},
                                                         unavailableAiVehicles =
                                                             std::unordered_set<std::string>{},
                                                         queuedTrafficByGroup = std::unordered_map<
                                                             std::size_t,
                                                             std::size_t>{}]() mutable {
                            constexpr double trafficSpeedMetersPerSecond = 12.0;
                            if (addedTrafficVehicles >= roadVehiclePoolCount) {
                                return;
                            }
                            const auto roadSpawnLanes = renderer.trafficSpawnLanes();
                            if (hasObservedSpawnLanes && roadSpawnLanes == lastSpawnLanes) {
                                return;
                            }
                            hasObservedSpawnLanes = true;
                            lastSpawnLanes = roadSpawnLanes;
                            if (roadSpawnLanes.empty()) {
                                applicationLog.Log(
                                    "Map road traffic not queued: no connected road lane with a "
                                    "forward continuation is available yet.");
                                return;
                            }

                            const std::size_t previouslyAdded = addedTrafficVehicles;
                            const std::size_t remainingReservations =
                                roadVehiclePoolCount - addedTrafficVehicles;
                            const std::size_t activeTileAttemptBudget = std::min(
                                remainingReservations * 4,
                                targetRoadVehicleCount > activeTileQueuedVehicles
                                    ? (targetRoadVehicleCount - activeTileQueuedVehicles) * 4
                                    : std::size_t{0});
                            for (std::size_t attempt = 0;
                                 attempt < remainingReservations * 4 &&
                                 addedTrafficVehicles < roadVehiclePoolCount;
                                 ++attempt) {
                                const std::size_t candidateSeed = ++nextCandidateSeed;
                                const std::vector<openbus::map::MapAiRoadVehicle>* selectionPool =
                                    &aiRoadVehicles;
                                std::optional<std::size_t> requiredGroupIndex;
                                if (hasGroupDensitySchedule) {
                                    for (std::size_t offset = 0;
                                         offset < roadVehiclePoolByGroup.size(); ++offset) {
                                        const std::size_t index = (poolGroupCursor + offset) %
                                                                  roadVehiclePoolByGroup.size();
                                        const auto& groupTarget = roadVehiclePoolByGroup[index];
                                        if (queuedTrafficByGroup[groupTarget.groupIndex] <
                                            groupTarget.populationCount) {
                                            requiredGroupIndex = groupTarget.groupIndex;
                                            poolGroupCursor =
                                                (index + 1) % roadVehiclePoolByGroup.size();
                                            break;
                                        }
                                    }
                                    if (!requiredGroupIndex.has_value()) {
                                        break;
                                    }
                                    const auto groupVehicles =
                                        poolVehiclesByGroup.find(*requiredGroupIndex);
                                    if (groupVehicles == poolVehiclesByGroup.end()) {
                                        continue;
                                    }
                                    selectionPool = &groupVehicles->second;
                                }
                                const std::size_t selectionOrdinal =
                                    requiredGroupIndex.has_value()
                                        ? vehicleSelectionOrdinals[*requiredGroupIndex]++
                                        : ungroupedVehicleSelectionOrdinal++;
                                const std::optional<std::size_t> selectedVehicle =
                                    openbus::map::selectMapAiRoadVehicleForPopulation(
                                        *selectionPool, selectionOrdinal);
                                if (!selectedVehicle.has_value()) {
                                    if (!hasGroupDensitySchedule) {
                                        break;
                                    }
                                    continue;
                                }
                                const openbus::map::MapAiRoadVehicle& roadVehicle =
                                    (*selectionPool)[*selectedVehicle];
                                const std::string& vehiclePath = roadVehicle.assetPath;
                                if (unavailableAiVehicles.contains(vehiclePath)) {
                                    continue;
                                }
                                const std::optional<std::string> driverPath =
                                    mapDefinition.aiTraffic.driverModelPaths.empty()
                                        ? std::nullopt
                                        : std::optional<std::string>(
                                              mapDefinition.aiTraffic
                                                  .driverModelPaths[addedTrafficVehicles %
                                                                    mapDefinition.aiTraffic
                                                                        .driverModelPaths.size()]);
                                try {
                                    auto& vehicleTypesByFallback = vehicleTypes[vehiclePath];
                                    auto vehicleTypeEntry =
                                        vehicleTypesByFallback.find(roadVehicle.defaultVehicleType);
                                    if (vehicleTypeEntry == vehicleTypesByFallback.end()) {
                                        vehicleTypeEntry =
                                            vehicleTypesByFallback
                                                .emplace(roadVehicle.defaultVehicleType,
                                                         renderer.trafficVehicleType(
                                                             vehiclePath,
                                                             roadVehicle.defaultVehicleType))
                                                .first;
                                    }
                                    const int vehicleType = vehicleTypeEntry->second;
                                    const bool requireActiveTileCandidate =
                                        activeTileQueuedVehicles < targetRoadVehicleCount &&
                                        attempt < activeTileAttemptBudget;
                                    const auto vehicleFilter =
                                        openbus::map::MapTrafficVehicleFilter{
                                            vehicleType, roadVehicle.groupIndex, false,
                                            roadVehicle.trafficRuleGroupIndex};
                                    const auto lane = renderer.selectTrafficSpawnLane(
                                        vehicleFilter, candidateSeed);
                                    if (!lane.has_value()) {
                                        ++noCompatibleSpawnLaneCount;
                                        continue;
                                    }
                                    if (renderer.AddTrafficVehicle(
                                            lane->splineId, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD,
                                            vehiclePath, driverPath, trafficSpeedMetersPerSecond,
                                            {AssetLoadingMode::Deferred,
                                             AssetLoadingMode::Deferred},
                                            false, lane->laneSelector, candidateSeed, {},
                                            roadVehicle.groupIndex, roadVehicle.defaultVehicleType,
                                            {}, {}, false, false, false, {}, {}, {},
                                            roadVehicle.trafficRuleGroupIndex, false, std::nullopt,
                                            nullptr, requireActiveTileCandidate)) {
                                        ++addedTrafficVehicles;
                                        if (requireActiveTileCandidate) {
                                            ++activeTileQueuedVehicles;
                                        }
                                        ++queuedTrafficByGroup[roadVehicle.groupIndex];
                                    } else {
                                        ++rejectedTrafficRouteCount;
                                    }
                                } catch (const std::exception& error) {
                                    unavailableAiVehicles.insert(vehiclePath);
                                    applicationLog.Warning("Skipping map road vehicle '" +
                                                           vehiclePath + "': " + error.what());
                                }
                            }
                            if (previouslyAdded == addedTrafficVehicles && hasLoggedPoolState) {
                                return;
                            }
                            hasLoggedPoolState = true;
                            applicationLog.Log(
                                "Map road AI vehicle pool queued: " +
                                std::to_string(addedTrafficVehicles) + " of " +
                                std::to_string(roadVehiclePoolCount) +
                                " reserved, initial target active=" +
                                std::to_string(targetRoadVehicleCount) +
                                ", density=" + std::to_string(roadDensity) +
                                ", connected spawn lanes=" + std::to_string(roadSpawnLanes.size()) +
                                ", vehicles queued with active-tile candidates=" +
                                std::to_string(activeTileQueuedVehicles) +
                                ", attempts without a compatible lane=" +
                                std::to_string(noCompatibleSpawnLaneCount) +
                                ", selected lanes with rejected routes=" +
                                std::to_string(rejectedTrafficRouteCount) +
                                ". Models and scripts load asynchronously; road vehicles wait for "
                                "a "
                                "clear, off-screen position in a currently active tile. Scheduled "
                                "buses retain endpoint-only admission.");
                        };
                        queueAdditionalMapRoadTraffic();
                    }
                }
                roadTrafficTrace.finish();

                if (mapAiBusPoolCount == 0) {
                    applicationLog.Log("Map AI buses have no active population.");
                }
                {
                    openbus::rendering::TraceScope busTrafficTrace(
                        "startup", "main.prepareScheduledBusTraffic");
                    renderer.RegisterPlayerTimetableRoutes(mapDefinition.aiTraffic,
                                                           scheduledHumanScale);
                    renderer.RegisterAiRailTraffic(mapDefinition.aiTraffic);
                    if (mapAiBusPoolCount != 0) {
                        std::vector<std::string> aiBusConfigurations =
                            openbus::map::mapAiBusAssetPaths(mapDefinition.aiTraffic);
                        if (aiBusConfigurations.empty()) {
                            applicationLog.Warning(
                                "Map AI buses not spawned: ailists.cfg has no loadable depot bus "
                                "configurations.");
                        }
                        constexpr double busTrafficSpeedMetersPerSecond = 11.0;
                        std::size_t addedBuses = 0;
                        std::size_t eligibleTimetableRoutes = 0;
                        std::size_t feasibleRoutesExamined = 0;
                        std::size_t sharedTimetableSplineIds = 0;
                        std::size_t longestCommonOrderedRun = 0;
                        std::string bestOverlapTimetableLine;
                        std::string bestOverlapDestination;
                        openbus::map::MapTrafficLaneStart bestOverlapEntry;
                        std::size_t bestOverlapRouteSeed = 0;
                        std::size_t bestOverlapRouteSplineCount = 0;
                        std::size_t bestOverlapTimetableSplineCount = 0;
                        std::size_t bestOverlapTimetablePathOffset = 0;
                        std::size_t bestOverlapRoutePathOffset = 0;
                        std::optional<int> nextOverlapTimetableSplineId;
                        std::optional<int> nextOverlapRouteSplineId;
                        std::vector<int> bestOverlapSplineIds;
                        std::unordered_set<std::string> unavailableAiBuses;
                        std::unordered_set<std::string> loggedTimetableOriginDiagnostics;
                        std::map<double, MapBusLineRouteSearch> busRouteSearches;
                        std::unordered_set<std::string> validatedAiBuses;
                        struct MatchedBusRoute {
                            std::string busPath;
                            MapBusLineRouteStart routeStart;
                        };
                        std::vector<MatchedBusRoute> matchedBusRoutes;
                        std::unordered_set<std::size_t> assignedTimetableRoutes;
                        openbus::rendering::TraceScope routeSearchTrace(
                            "startup", "main.searchScheduledBusRoutes");
                        for (const std::string& busPath : aiBusConfigurations) {
                            if (unavailableAiBuses.contains(busPath)) {
                                continue;
                            }
                            if (!validatedAiBuses.insert(busPath).second) {
                                continue;
                            }
                            const MapBusLineRouteSearch* busRouteSearch = nullptr;
                            try {
                                const double turnRadius =
                                    renderer.trafficMinimumTurnRadius(busPath, true);
                                auto searchEntry = busRouteSearches.find(turnRadius);
                                if (searchEntry == busRouteSearches.end()) {
                                    auto search = mapBusLineRouteStarts(
                                        renderer, mapDefinition.aiTraffic, turnRadius);
                                    for (const std::string& diagnostic :
                                         search.timetableOriginDiagnostics) {
                                        if (loggedTimetableOriginDiagnostics.insert(diagnostic)
                                                .second) {
                                            applicationLog.Warning(diagnostic);
                                        }
                                    }
                                    searchEntry =
                                        busRouteSearches.emplace(turnRadius, std::move(search))
                                            .first;
                                }
                                busRouteSearch = &searchEntry->second;
                                feasibleRoutesExamined += busRouteSearch->feasibleRoutesExamined;
                                sharedTimetableSplineIds +=
                                    busRouteSearch->sharedTimetableSplineIds;
                                if (busRouteSearch->longestCommonOrderedRun >
                                    longestCommonOrderedRun) {
                                    longestCommonOrderedRun =
                                        busRouteSearch->longestCommonOrderedRun;
                                    bestOverlapTimetableLine =
                                        busRouteSearch->bestTimetableLineName;
                                    bestOverlapDestination =
                                        busRouteSearch->bestTimetableDestinationName;
                                    bestOverlapEntry = busRouteSearch->bestEntry;
                                    bestOverlapRouteSeed = busRouteSearch->bestRouteSeed;
                                    bestOverlapRouteSplineCount =
                                        busRouteSearch->bestRouteSplineCount;
                                    bestOverlapTimetableSplineCount =
                                        busRouteSearch->bestTimetableSplineCount;
                                    bestOverlapTimetablePathOffset =
                                        busRouteSearch->bestTimetablePathOffset;
                                    bestOverlapRoutePathOffset =
                                        busRouteSearch->bestRoutePathOffset;
                                    nextOverlapTimetableSplineId =
                                        busRouteSearch->nextTimetableSplineId;
                                    nextOverlapRouteSplineId = busRouteSearch->nextRouteSplineId;
                                    bestOverlapSplineIds = busRouteSearch->bestCommonSplineIds;
                                }
                            } catch (const std::exception& error) {
                                unavailableAiBuses.insert(busPath);
                                applicationLog.Warning("Skipping map AI bus '" + busPath +
                                                       "': " + error.what());
                                continue;
                            }
                            if (busRouteSearch == nullptr || busRouteSearch->starts.empty()) {
                                continue;
                            }
                            for (const MapBusLineRouteStart& routeStart : busRouteSearch->starts) {
                                if (assignedTimetableRoutes.insert(routeStart.timetableRouteIndex)
                                        .second) {
                                    matchedBusRoutes.push_back({busPath, routeStart});
                                }
                            }
                        }
                        routeSearchTrace.finish();
                        if (!matchedBusRoutes.empty()) {
                            const std::size_t fallbackCount =
                                static_cast<std::size_t>(std::count_if(
                                    matchedBusRoutes.begin(), matchedBusRoutes.end(),
                                    [](const MatchedBusRoute& route) {
                                        return route.routeStart.itineraryInaccurateFallback;
                                    }));
                            applicationLog.Log(
                                "Scheduled bus route search found " +
                                std::to_string(matchedBusRoutes.size() - fallbackCount) +
                                " complete timetable route(s) and " +
                                std::to_string(fallbackCount) + " partial prefix fallback(s).");
                        }
                        for (const MatchedBusRoute& matchedRoute : matchedBusRoutes) {
                            const auto& timetable =
                                mapDefinition.aiTraffic
                                    .timetableRoutes[matchedRoute.routeStart.timetableRouteIndex];
                            if (matchedRoute.routeStart.itineraryInaccurateFallback) {
                                applicationLog.Warning(
                                    "Scheduled bus route " + timetable.lineName + " to " +
                                    timetable.destinationName + " (" + timetable.tripName +
                                    ") starts at timetable spline " +
                                    std::to_string(matchedRoute.routeStart.entry.splineId) +
                                    " using an itinerary-inaccurate prefix fallback: matched " +
                                    std::to_string(
                                        matchedRoute.routeStart.matchedTimetableEntryCount) +
                                    " of " + std::to_string(timetable.trackEntries.size()) +
                                    " consecutive timetable entries; the bus will stop at the "
                                    "matched "
                                    "prefix end.");
                            } else {
                                applicationLog.Log(
                                    "Scheduled bus route " + timetable.lineName + " to " +
                                    timetable.destinationName + " (" + timetable.tripName +
                                    ") starts at " +
                                    std::to_string(matchedRoute.routeStart.entry.splineId) +
                                    " with a complete timetable match.");
                            }
                        }
                        const std::size_t busPoolLimit = mapAiBusPoolCount;
                        std::vector<std::size_t> departureCounts;
                        std::vector<int> routePriorities;
                        std::vector<std::vector<double>> eligibleDeparturesByRoute;
                        std::vector<std::vector<int>> eligibleProfilesByRoute;
                        departureCounts.reserve(matchedBusRoutes.size());
                        routePriorities.reserve(matchedBusRoutes.size());
                        eligibleDeparturesByRoute.reserve(matchedBusRoutes.size());
                        eligibleProfilesByRoute.reserve(matchedBusRoutes.size());
                        for (const MatchedBusRoute& matchedRoute : matchedBusRoutes) {
                            const auto& timetable =
                                mapDefinition.aiTraffic
                                    .timetableRoutes[matchedRoute.routeStart.timetableRouteIndex];
                            if (timetable.scheduledDepartureProfileIndices.size() !=
                                    timetable.scheduledDepartureMinutes.size() ||
                                timetable.scheduledDeparturePriorities.size() !=
                                    timetable.scheduledDepartureMinutes.size()) {
                                throw std::logic_error("Timetable departures, profiles, and "
                                                       "priorities are not aligned");
                            }
                            const std::vector<std::size_t> eligibleDepartureIndices =
                                openbus::map::mapTrafficScheduledDepartureIndices(
                                    timetable.scheduledDeparturePriorities,
                                    mapDefinition.metadata.aiPriorityScheduled);
                            std::vector<double> eligibleDepartures;
                            std::vector<int> eligibleProfiles;
                            int routePriority = 0;
                            eligibleDepartures.reserve(eligibleDepartureIndices.size());
                            eligibleProfiles.reserve(eligibleDepartureIndices.size());
                            for (const std::size_t departureIndex : eligibleDepartureIndices) {
                                eligibleDepartures.push_back(
                                    timetable.scheduledDepartureMinutes[departureIndex]);
                                eligibleProfiles.push_back(
                                    timetable.scheduledDepartureProfileIndices[departureIndex]);
                                if (routePriority == 0 ||
                                    timetable.scheduledDeparturePriorities[departureIndex] <
                                        routePriority) {
                                    routePriority =
                                        timetable.scheduledDeparturePriorities[departureIndex];
                                }
                            }
                            departureCounts.push_back(eligibleDepartures.size());
                            routePriorities.push_back(routePriority);
                            eligibleDeparturesByRoute.push_back(std::move(eligibleDepartures));
                            eligibleProfilesByRoute.push_back(std::move(eligibleProfiles));
                        }
                        eligibleTimetableRoutes = static_cast<std::size_t>(std::count_if(
                            departureCounts.begin(), departureCounts.end(),
                            [](std::size_t departureCount) { return departureCount > 0; }));
                        const std::vector<std::size_t> busesPerRoute =
                            openbus::map::mapTrafficAllocateScheduledBuses(
                                departureCounts, routePriorities, busPoolLimit);
                        const std::vector<openbus::map::MapTrafficPassengerStop> noPassengerStops;
                        for (std::size_t routeIndex = 0; routeIndex < matchedBusRoutes.size();
                             ++routeIndex) {
                            const MatchedBusRoute& matchedRoute = matchedBusRoutes[routeIndex];
                            const auto& timetable =
                                mapDefinition.aiTraffic
                                    .timetableRoutes[matchedRoute.routeStart.timetableRouteIndex];
                            std::vector<openbus::map::MapTrafficPassengerStop> passengerStops;
                            passengerStops.reserve(timetable.stations.size());
                            for (std::size_t stationIndex = 0;
                                 stationIndex < timetable.stations.size(); ++stationIndex) {
                                const openbus::map::MapAiTimetableRoute::Station& station =
                                    timetable.stations[stationIndex];
                                const auto stationPosition =
                                    openbus::map::mapAiTimetableStationPosition(timetable, station);
                                if (!stationPosition) {
                                    applicationLog.Warning(
                                        "Skipping passenger stop with an invalid timetable "
                                        "track position: " +
                                        station.name + " in " + timetable.timetableKey);
                                    continue;
                                }
                                const auto& trackEntry =
                                    timetable.trackEntries[stationPosition->trackEntryIndex];
                                if (trackEntry.pathIndex < 0) {
                                    continue;
                                }
                                passengerStops.push_back(
                                    {station.id, trackEntry.splineId,
                                     static_cast<std::size_t>(trackEntry.pathIndex),
                                     stationPosition->trackEntryIndex,
                                     openbus::map::mapScheduledPassengerQueueSize(
                                         4, scheduledHumanScale),
                                     0, 8.0, 0.0,
                                     station.positionOnTrackEntryMeters
                                         ? std::optional<double>(stationPosition->offsetMeters)
                                         : std::nullopt,
                                     station.name, stationIndex});
                            }
                            const auto passengerRouteIndex =
                                renderer.playerTimetableRouteIndex(timetable.timetableKey);
                            if (busesPerRoute[routeIndex] == 0) {
                                continue;
                            }
                            const auto& busPassengerStops =
                                matchedRoute.routeStart.itineraryInaccurateFallback
                                    ? noPassengerStops
                                    : passengerStops;
                            const auto departurePartitions =
                                openbus::map::mapTrafficPartitionScheduledDepartures(
                                    eligibleDeparturesByRoute[routeIndex],
                                    busesPerRoute[routeIndex]);
                            std::vector<std::vector<int>> profilePartitions(
                                departurePartitions.size());
                            for (std::size_t departureIndex = 0;
                                 departureIndex < eligibleProfilesByRoute[routeIndex].size();
                                 ++departureIndex) {
                                profilePartitions[departureIndex % profilePartitions.size()]
                                    .push_back(eligibleProfilesByRoute[routeIndex][departureIndex]);
                            }
                            const auto sharedTimetableProfiles = std::make_shared<
                                const std::vector<openbus::map::MapAiTimetableProfile>>(
                                timetable.profiles);
                            for (std::size_t partitionIndex = 0;
                                 partitionIndex < departurePartitions.size(); ++partitionIndex) {
                                const auto& departures = departurePartitions[partitionIndex];
                                if (addedBuses >= busPoolLimit) {
                                    break;
                                }
                                const std::optional<std::string> driverPath =
                                    mapDefinition.aiTraffic.driverModelPaths.empty()
                                        ? std::nullopt
                                        : std::optional<std::string>(
                                              mapDefinition.aiTraffic
                                                  .driverModelPaths[addedBuses %
                                                                    mapDefinition.aiTraffic
                                                                        .driverModelPaths.size()]);
                                try {
                                    if (renderer.AddTrafficVehicle(
                                            matchedRoute.routeStart.entry.splineId,
                                            openbus::map::MAP_SPLINE_PATH_TYPE_ROAD,
                                            matchedRoute.busPath, driverPath,
                                            busTrafficSpeedMetersPerSecond,
                                            {AssetLoadingMode::Deferred,
                                             AssetLoadingMode::Deferred},
                                            true, matchedRoute.routeStart.entry.laneSelector,
                                            matchedRoute.routeStart.routeSeed, departures,
                                            std::nullopt, 0,
                                            matchedRoute.routeStart.requiredSplineSequence,
                                            matchedRoute.routeStart.requiredSceneryPathSequence,
                                            matchedRoute.routeStart.stopAtRequiredSequenceEnd,
                                            matchedRoute.routeStart
                                                .allowIntermediarySegmentsBetweenRequired,
                                            matchedRoute.routeStart
                                                .allowReverseTraversalForRequired,
                                            busPassengerStops, timetable.lineName,
                                            timetable.destinationName, std::nullopt, false,
                                            passengerRouteIndex, nullptr, false,
                                            profilePartitions[partitionIndex],
                                            sharedTimetableProfiles, timetable.timetableKey,
                                            timetable.tripName)) {
                                        ++addedBuses;
                                    } else {
                                        applicationLog.Warning(
                                            "Skipping scheduled map AI bus: matched timetable "
                                            "route could "
                                            "not be rebuilt from its scheduled route start.");
                                    }
                                } catch (const std::exception& error) {
                                    applicationLog.Warning("Skipping map AI bus '" +
                                                           matchedRoute.busPath +
                                                           "': " + error.what());
                                    break;
                                }
                            }
                        }
                        if (eligibleTimetableRoutes == 0) {
                            std::string routeSearchSummary;
                            if (!matchedBusRoutes.empty()) {
                                routeSearchSummary =
                                    "Map AI buses not spawned: no scheduled departures on "
                                    "matched routes have a priority from 1 through " +
                                    std::to_string(mapDefinition.metadata.aiPriorityScheduled) +
                                    ".";
                            } else {
                                routeSearchSummary =
                                    "Map AI buses not spawned: no timetable trip with station "
                                    "data maps to a feasible route of at least two road splines "
                                    "from an endpoint. Searched " +
                                    std::to_string(feasibleRoutesExamined) +
                                    " feasible endpoint routes; " +
                                    std::to_string(sharedTimetableSplineIds) +
                                    " distinct spline IDs overlap with timetable paths; the "
                                    "longest ordered contiguous match was " +
                                    std::to_string(longestCommonOrderedRun) + " spline IDs.";
                            }
                            if (!bestOverlapTimetableLine.empty()) {
                                routeSearchSummary +=
                                    " Best overlap: line '" + bestOverlapTimetableLine + "' to '" +
                                    bestOverlapDestination + "', endpoint spline=" +
                                    std::to_string(bestOverlapEntry.splineId) +
                                    ", lane=" + std::to_string(bestOverlapEntry.laneSelector) +
                                    ", route seed=" + std::to_string(bestOverlapRouteSeed) +
                                    ", timetable/route lengths=" +
                                    std::to_string(bestOverlapTimetableSplineCount) + "/" +
                                    std::to_string(bestOverlapRouteSplineCount) +
                                    ", common-path offsets=" +
                                    std::to_string(bestOverlapTimetablePathOffset) + "/" +
                                    std::to_string(bestOverlapRoutePathOffset) +
                                    ", common splines=" + formatSplineIds(bestOverlapSplineIds) +
                                    ".";
                                if (nextOverlapTimetableSplineId.has_value() ||
                                    nextOverlapRouteSplineId.has_value()) {
                                    routeSearchSummary +=
                                        " Next spline after overlap (timetable/route)=" +
                                        (nextOverlapTimetableSplineId.has_value()
                                             ? std::to_string(*nextOverlapTimetableSplineId)
                                             : std::string("end")) +
                                        "/" +
                                        (nextOverlapRouteSplineId.has_value()
                                             ? std::to_string(*nextOverlapRouteSplineId)
                                             : std::string("end")) +
                                        ".";
                                }
                            }
                            applicationLog.Warning(routeSearchSummary);
                        } else {
                            applicationLog.Log(
                                "Map AI buses queued at endpoint entries: " +
                                std::to_string(addedBuses) + " of " +
                                std::to_string(mapAiBusPoolCount) + " requested across " +
                                std::to_string(eligibleTimetableRoutes) +
                                " matched timetable routes with departures. Multiple buses on a "
                                "route "
                                "receive disjoint departure subsets; models and scripts load "
                                "asynchronously.");
                        }
                    }
                    busTrafficTrace.finish();
                }
                openbus::rendering::TraceScope humanTrafficTrace("startup",
                                                                 "main.prepareHumanTrafficPool");
                const std::vector<std::string>& configuredHumanModelPaths =
                    mapDefinition.aiTraffic.humanModelPaths;
                std::vector<std::filesystem::path> scheduledPassengerHumanModels;
                for (const std::string& configuredPath : configuredHumanModelPaths) {
                    std::string normalizedPath = configuredPath;
                    std::replace(normalizedPath.begin(), normalizedPath.end(), '\\', '/');
                    const std::filesystem::path humanConfigPath =
                        openbus::assets::resolveCaseInsensitivePath(omsiRootPath() /
                                                                    normalizedPath);
                    if (std::filesystem::is_regular_file(humanConfigPath)) {
                        scheduledPassengerHumanModels.push_back(humanConfigPath);
                    } else {
                        applicationLog.Warning("Skipping missing scheduled passenger human model "
                                               "configuration '" +
                                               humanConfigPath.generic_string() + "'.");
                    }
                }
                renderer.SetScheduledPassengerHumanModels(std::move(scheduledPassengerHumanModels));
                if (mapHumanBaseCount == 0) {
                    applicationLog.Log(
                        "Map human traffic is disabled by OPENBUS_MAP_HUMAN_COUNT=0.");
                } else if (configuredHumanModelPaths.empty()) {
                    applicationLog.Warning(
                        "Map human traffic not spawned: humans.txt contains no .hum model paths.");
                } else {
                    const std::optional<double> configuredDensity =
                        openbus::map::mapGlobalTrafficDensityAtHour(
                            mapDefinition.aiTraffic.passengerDensity, mapAiStartHour);
                    const std::optional<double> passengerDensity =
                        openbus::map::mapScaleTrafficDensityByPercent(
                            configuredDensity, mapDefinition.metadata.aiPassengerFactorPercent);
                    const std::size_t targetHumanCount = mapTrafficPopulationForTestDensity(
                        static_cast<std::size_t>(mapHumanBaseCount), passengerDensity,
                        mapTrafficDensityMultiplier);
                    const std::size_t humanPoolCount =
                        openbus::map::mapMaximumTrafficPopulationForDensitySchedule(
                            static_cast<std::size_t>(mapHumanBaseCount),
                            mapDefinition.aiTraffic.passengerDensity, mapTrafficDensityMultiplier,
                            mapDefinition.metadata.aiPassengerFactorPercent);
                    const std::vector<int> humanSplineIds =
                        renderer.trafficSplineIds(openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN);
                    struct HumanModel {
                        std::filesystem::path configPath;
                        double feetDistanceMeters = 0.0;
                        double heightMeters = 0.0;
                        double walkStrideLengthMeters = 1.4;
                    };
                    std::vector<HumanModel> humanModels;
                    openbus::rendering::TraceScope humanConfigTrace(
                        "startup", "main.loadHumanTrafficConfigurations");
                    for (const std::string& configuredPath : configuredHumanModelPaths) {
                        std::string normalizedPath = configuredPath;
                        std::replace(normalizedPath.begin(), normalizedPath.end(), '\\', '/');
                        const std::filesystem::path humanConfigPath =
                            openbus::assets::resolveCaseInsensitivePath(omsiRootPath() /
                                                                        normalizedPath);
                        if (!std::filesystem::is_regular_file(humanConfigPath)) {
                            applicationLog.Warning("Skipping missing human model configuration '" +
                                                   configuredPath + "'.");
                            continue;
                        }
                        try {
                            const openbus::config::HumanConfig humanConfig =
                                openbus::config::loadHumanConfig(humanConfigPath);
                            if (humanConfig.diagnostics.hasErrors()) {
                                applicationLog.Warning("Skipping invalid human configuration '" +
                                                       humanConfigPath.generic_string() + "'.");
                                continue;
                            }
                            const auto geometry =
                                std::find_if(humanConfig.numericRecords.begin(),
                                             humanConfig.numericRecords.end(),
                                             [](const openbus::config::HumanNumericRecord& record) {
                                                 return record.keyword == "humangeom" &&
                                                        record.valid && record.values.size() == 2;
                                             });
                            if (geometry == humanConfig.numericRecords.end() ||
                                !std::isfinite(geometry->values[0]) || geometry->values[0] <= 0.0 ||
                                !std::isfinite(geometry->values[1]) || geometry->values[1] <= 0.0) {
                                applicationLog.Warning("Skipping human configuration without valid "
                                                       "[humangeom] dimensions: " +
                                                       humanConfigPath.generic_string() + ".");
                                continue;
                            }
                            humanModels.push_back({humanConfigPath, geometry->values[0],
                                                   geometry->values[1],
                                                   humanConfig.walkStrideLengthMeters});
                        } catch (const std::exception& error) {
                            applicationLog.Warning("Skipping human configuration '" +
                                                   humanConfigPath.generic_string() +
                                                   "': " + error.what());
                        }
                    }
                    humanConfigTrace.finish();
                    if (!configuredDensity.has_value()) {
                        applicationLog.Warning("Map passenger traffic density is unavailable at " +
                                               std::to_string(mapAiStartHour) +
                                               "h; using density factor 1.0.");
                    }
                    if (humanSplineIds.empty()) {
                        applicationLog.Warning(
                            "Map human traffic not spawned: no usable human-path splines "
                            "([path] type 1) were found.");
                    } else if (humanModels.empty()) {
                        applicationLog.Warning(
                            "Map human traffic not spawned: no valid .hum configurations "
                            "were available.");
                    } else if (humanPoolCount == 0) {
                        applicationLog.Log(
                            "Map passenger traffic schedule has no positive population.");
                    } else {
                        openbus::rendering::TraceScope humanActorTrace(
                            "startup", "main.queueHumanTrafficActors");
                        constexpr double humanSpeedMetersPerSecond = 1.2;
                        constexpr double humanSpacingMeters = 8.0;
                        constexpr double trafficRadiusMeters = 750.0;
                        std::size_t addedHumans = 0;
                        for (std::size_t candidate = 0;
                             candidate < humanPoolCount * 4 && addedHumans < humanPoolCount;
                             ++candidate) {
                            const HumanModel& humanModel =
                                humanModels[addedHumans % humanModels.size()];
                            try {
                                if (renderer.AddHumanTrafficActor(
                                        humanSplineIds[candidate % humanSplineIds.size()],
                                        humanModel.configPath, humanModel.feetDistanceMeters,
                                        humanModel.heightMeters, humanModel.walkStrideLengthMeters,
                                        humanSpeedMetersPerSecond,
                                        static_cast<double>(candidate) * humanSpacingMeters,
                                        busPlacement.position[0], busPlacement.position[1],
                                        trafficRadiusMeters)) {
                                    ++addedHumans;
                                }
                            } catch (const std::exception& error) {
                                applicationLog.Warning("Skipping human traffic actor '" +
                                                       humanModel.configPath.generic_string() +
                                                       "': " + error.what());
                            }
                        }
                        applicationLog.Log(
                            "Map human traffic pool queued: " + std::to_string(addedHumans) +
                            " of " + std::to_string(humanPoolCount) +
                            " maximum scheduled, active at startup=" +
                            std::to_string(targetHumanCount) + ", density=" +
                            std::to_string(configuredDensity.value_or(1.0) *
                                           mapTrafficDensityMultiplier) +
                            ", human paths=" + std::to_string(humanSplineIds.size()) +
                            ", model roster=humans.txt" +
                            ". Model meshes parse asynchronously; graphics upload occurs on the "
                            "render "
                            "thread.");
                    }
                }
                humanTrafficTrace.finish();

                std::optional<int> lastTrafficPopulationMinute;
                std::optional<int> lastTrafficPopulationDayClassMask;
                const auto updateMapTrafficPopulation = [&] {
                    const double elapsedSinceMapClockChange =
                        std::max(0.0, simulation->simulationTime() - mapAiStartSimulationTime);
                    const double trafficHour = openbus::map::mapTrafficHourAtElapsedSeconds(
                        mapAiStartHour, elapsedSinceMapClockChange);
                    const int trafficDayClassMask =
                        openbus::map::mapAiTrafficDensityDayClassMaskAtElapsedSeconds(
                            mapDefinition.aiTraffic, mapCalendarYear, mapCalendarMonth,
                            mapCalendarDay, mapAiStartHour, elapsedSinceMapClockChange);
                    const int trafficMinute = static_cast<int>(std::floor(trafficHour * 60.0));
                    if (lastTrafficPopulationMinute == trafficMinute &&
                        lastTrafficPopulationDayClassMask == trafficDayClassMask) {
                        return;
                    }
                    const std::optional<double> groupDensity =
                        openbus::map::mapAiRoadTrafficDensityAtHour(
                            mapDefinition.aiTraffic, availableAiRoadVehicles, trafficHour,
                            trafficDayClassMask);
                    const std::optional<double> sampledRoadDensity =
                        groupDensity.has_value()
                            ? groupDensity
                            : openbus::map::mapGlobalTrafficDensityAtHour(
                                  mapDefinition.aiTraffic.roadDensity, trafficHour);
                    const std::optional<double> roadDensity =
                        openbus::map::mapScaleTrafficDensityByPercent(
                            sampledRoadDensity, mapDefinition.metadata.aiMaxCountRandomPercent);
                    const std::optional<double> passengerDensity =
                        openbus::map::mapScaleTrafficDensityByPercent(
                            openbus::map::mapGlobalTrafficDensityAtHour(
                                mapDefinition.aiTraffic.passengerDensity, trafficHour),
                            mapDefinition.metadata.aiPassengerFactorPercent);
                    const std::size_t targetRoadVehicleCount = mapTrafficPopulationForTestDensity(
                        static_cast<std::size_t>(mapAiBaseCount), roadDensity,
                        mapTrafficDensityMultiplier);
                    renderer.SetMapTrafficPopulation(
                        targetRoadVehicleCount, mapAiBusPoolCount,
                        groupDensity.has_value()
                            ? openbus::map::mapAiRoadTrafficPopulationByGroup(
                                  mapDefinition.aiTraffic, targetRoadVehicleCount, trafficHour,
                                  trafficDayClassMask)
                            : std::vector<openbus::map::MapAiRoadTrafficGroupPopulation>{},
                        groupDensity.has_value());
                    renderer.SetHumanTrafficPopulation(mapTrafficPopulationForTestDensity(
                        static_cast<std::size_t>(mapHumanBaseCount), passengerDensity,
                        mapTrafficDensityMultiplier));
                    lastTrafficPopulationMinute = trafficMinute;
                    lastTrafficPopulationDayClassMask = trafficDayClassMask;
                };
                const auto applyMapCalendarRequest = [&](const MapCalendarRequest& request) {
                    const double simulationTime = simulation->simulationTime();
                    renderer.SetMapCalendar(request.year, request.month, request.day,
                                            request.timeSeconds, simulationTime);
                    mapCalendar.configureSimulationClock(request.year, request.month, request.day,
                                                         request.timeSeconds);
                    mapCalendarYear = static_cast<int>(mapCalendar.get("year"));
                    mapCalendarMonth = static_cast<int>(mapCalendar.get("month"));
                    mapCalendarDay = static_cast<int>(mapCalendar.get("day"));
                    mapAiStartHour = request.timeSeconds / 3600.0;
                    mapAiStartSimulationTime = simulationTime;
                    lastTrafficPopulationMinute.reset();
                    lastTrafficPopulationDayClassMask.reset();
                    updateMapTrafficPopulation();
                };
                const auto rebaseMapClockAfterSimulationReplacement =
                    [&](double previousSimulationTime) {
                        const double simulationTime = simulation->simulationTime();
                        renderer.ResetMapClockEpoch(previousSimulationTime, simulationTime);
                        const MapCalendarRequest current = renderer.currentMapCalendar();
                        mapAiStartHour = current.timeSeconds / 3600.0;
                        mapAiStartSimulationTime = simulationTime;
                        lastTrafficPopulationMinute.reset();
                        lastTrafficPopulationDayClassMask.reset();
                        updateMapTrafficPopulation();
                    };
                applicationLog.Log("Map traffic clock starts at " + std::to_string(mapAiStartHour) +
                                   "h on " + std::to_string(mapCalendarYear) + "-" +
                                   std::to_string(mapCalendarMonth) + "-" +
                                   std::to_string(mapCalendarDay) +
                                   "; time and weekday advance from the map system calendar.");
                openbus::rendering::TraceScope populationTrace("startup",
                                                               "main.setInitialTrafficPopulation");
                updateMapTrafficPopulation();
                populationTrace.finish();
                preFrameSetupTrace.finish();

                renderer.showStartupStatus("Finishing spawn-area collision.");
                {
                    openbus::rendering::TraceScope waitCollisionTrace("startup",
                                                                      "main.waitForSpawnCollision");
                    collisionStreamer->waitForTileCollision(busPlacement.position[0],
                                                            busPlacement.position[1],
                                                            spawnLoadedGeometryTiles);
                }
                if (benchmarkMode) {
                    simulation->setFrozen(false);
                    if (articulatedRear.simulation != nullptr) {
                        articulatedRear.simulation->setFrozen(false);
                    }
                }
                reportedCollisionTileCount = collisionStreamer->loadedTileCount();

                double previousTime = glfwGetTime();
                if (benchmarkMode) {
                    constexpr double benchmarkTimeStep = 1.0 / 60.0;
                    constexpr std::array<RenderBenchmarkPhase, 5> phases = {
                        RenderBenchmarkPhase::Baseline, RenderBenchmarkPhase::CameraCycle,
                        RenderBenchmarkPhase::ThirdPersonZoom,
                        RenderBenchmarkPhase::DrivingControls,
                        RenderBenchmarkPhase::DashboardInteraction};
                    const int warmupFrames =
                        positiveEnvironmentInt("OPENBUS_BENCHMARK_WARMUP_FRAMES", 60, 10000);
                    const int phaseFrames =
                        positiveEnvironmentInt("OPENBUS_BENCHMARK_PHASE_FRAMES", 120, 100000);
                    const int phaseRepeats =
                        positiveEnvironmentInt("OPENBUS_BENCHMARK_PHASE_REPEATS", 5, 100);
                    const int readyTimeoutSeconds =
                        positiveEnvironmentInt("OPENBUS_BENCHMARK_READY_TIMEOUT", 180, 3600);
                    bool captureGpuFrameTime = false;
                    std::optional<std::size_t> asyncGpuPhase;
                    bool asyncGpuSampleDropped = false;
                    const auto renderBenchmarkFrame = [&](RenderBenchmarkPhase phase,
                                                          int frameInPhase, int framesInPhase) {
                        openbus::rendering::TraceScope frameTrace("frame", "main");
                        renderer.beginFrame(benchmarkTimeStep);
                        const RenderBenchmarkInput input =
                            renderer.setBenchmarkFrame(phase, frameInPhase, framesInPhase);
                        renderer.updatePlayerVariables(*simulation, input.throttle, input.steering,
                                                       input.brake);
                        updatePlayerPhysics(benchmarkTimeStep);
                        updateMapTrafficPopulation();
                        renderer.updatePostPhysicsVariables(*simulation);
                        updateArticulatedRearVariables();
                        renderer.updateMapStreaming(simulation->positionX(),
                                                    simulation->positionY());
                        const auto loadedTiles = renderer.loadedMapTiles();
                        if (loadedTiles != roadTrafficPoolLoadedTiles) {
                            roadTrafficPoolLoadedTiles = loadedTiles;
                            if (queueAdditionalMapRoadTraffic) {
                                queueAdditionalMapRoadTraffic();
                            }
                        }
                        updateCollisionStreaming(simulation->positionX(), simulation->positionY(),
                                                 loadedTiles);
                        updateArticulatedRearPlacement();
                        renderer.updateMapPoleStates(world->mapPoleStates());
                        const std::size_t collisionTileCount = collisionStreamer->loadedTileCount();
                        if (collisionTileCount != reportedCollisionTileCount) {
                            applicationLog.Log("Map collision streaming progress: resident tiles=" +
                                               std::to_string(collisionTileCount) + ".");
                            reportedCollisionTileCount = collisionTileCount;
                        }
                        if (captureGpuFrameTime) {
                            renderer.beginBenchmarkGpuFrameTiming();
                        }
                        bool asyncGpuActive = false;
                        if (asyncGpuPhase) {
                            asyncGpuActive =
                                renderer.tryBeginAsyncBenchmarkGpuFrameTiming(*asyncGpuPhase);
                            asyncGpuSampleDropped = !asyncGpuActive;
                        }
                        try {
                            renderer.draw(*simulation, *world);
                        } catch (...) {
                            if (asyncGpuActive) {
                                static_cast<void>(renderer.finishAsyncBenchmarkGpuFrameTiming());
                            }
                            throw;
                        }
                        if (asyncGpuActive) {
                            asyncGpuSampleDropped = !renderer.finishAsyncBenchmarkGpuFrameTiming();
                        }
                        if (captureGpuFrameTime) {
                            renderer.endBenchmarkGpuFrameTiming();
                        }
                        renderer.endFrame();
                    };

                    const auto readyDeadline = std::chrono::steady_clock::now() +
                                               std::chrono::seconds(readyTimeoutSeconds);
                    int readinessFrames = 0;
                    while (!renderer.isCaptureReady() && !renderer.shouldClose() &&
                           std::chrono::steady_clock::now() < readyDeadline) {
                        renderBenchmarkFrame(RenderBenchmarkPhase::Baseline, 0, 1);
                        ++readinessFrames;
                    }
                    if (!renderer.isCaptureReady()) {
                        throw std::runtime_error("Benchmark timed out waiting for vehicle assets");
                    }

                    const auto windowDimensions = renderer.windowSize();
                    const auto framebufferDimensions = renderer.framebufferSize();
                    Logger::Marker("BENCHMARK_REQUESTED=" + std::to_string(windowWidth) + "x" +
                                   std::to_string(windowHeight));
                    Logger::Marker("BENCHMARK_WINDOW=" + std::to_string(windowDimensions[0]) + "x" +
                                   std::to_string(windowDimensions[1]));
                    Logger::Marker(
                        "BENCHMARK_FRAMEBUFFER=" + std::to_string(framebufferDimensions[0]) + "x" +
                        std::to_string(framebufferDimensions[1]));
                    Logger::Marker("BENCHMARK_PHASE_REPEATS=" + std::to_string(phaseRepeats));
                    Logger::Marker("BENCHMARK_READINESS_FRAMES=" + std::to_string(readinessFrames));

                    const bool requireExactResolution = openbus::rendering::parseEnabledFlag(
                        openbus::getEnvironment("OPENBUS_BENCHMARK_REQUIRE_EXACT_RESOLUTION"));
                    if (requireExactResolution && (framebufferDimensions[0] != windowWidth ||
                                                   framebufferDimensions[1] != windowHeight)) {
                        Logger::Marker("BENCHMARK_SKIPPED=resolution_mismatch");
                        Logger::Marker("BENCHMARK_COMPLETE=1");
                        applicationLog.Warning(
                            "Benchmark skipped because the requested framebuffer size "
                            "is unavailable");
                        Logger::Flush();
                        openbus::rendering::Flush();
                        return 0;
                    }

                    const int warmupFramesPerPhase = warmupFrames / static_cast<int>(phases.size());
                    const int extraWarmupFrames = warmupFrames % static_cast<int>(phases.size());
                    for (std::size_t phaseIndex = 0; phaseIndex < phases.size(); ++phaseIndex) {
                        const int framesThisPhase =
                            warmupFramesPerPhase +
                            (static_cast<int>(phaseIndex) < extraWarmupFrames ? 1 : 0);
                        for (int frame = 0; frame < framesThisPhase; ++frame) {
                            renderBenchmarkFrame(phases[phaseIndex], frame, framesThisPhase);
                        }
                    }

                    int settleFrames = 0;
                    const std::string settleValue =
                        environmentValue("OPENBUS_BENCHMARK_SETTLE_FRAMES");
                    if (!settleValue.empty()) {
                        const auto [end, error] =
                            std::from_chars(settleValue.data(),
                                            settleValue.data() + settleValue.size(), settleFrames);
                        if (error != std::errc{} ||
                            end != settleValue.data() + settleValue.size() || settleFrames < 0 ||
                            settleFrames > 100000) {
                            throw std::invalid_argument("OPENBUS_BENCHMARK_SETTLE_FRAMES must be "
                                                        "an integer from 0 to 100000");
                        }
                    }
                    for (int frame = 0; frame < settleFrames; ++frame) {
                        if (renderer.shouldClose()) {
                            throw std::runtime_error(
                                "Benchmark window closed during render-only settling");
                        }
                        renderer.beginFrame(0.0);
                        static_cast<void>(
                            renderer.setBenchmarkFrame(RenderBenchmarkPhase::Baseline, 0, 1));
                        renderer.draw(*simulation, *world);
                        renderer.endFrame();
                    }
                    if (settleFrames > 0) {
                        Logger::Marker("BENCHMARK_SETTLE_FRAMES=" + std::to_string(settleFrames));
                    }

                    const std::string benchmarkCaptureDirectory =
                        environmentValue("OPENBUS_BENCHMARK_CAPTURE_DIR");
                    if (!benchmarkCaptureDirectory.empty()) {
                        renderer.captureViews(*simulation, *world,
                                              openbus::pathFromUtf8(benchmarkCaptureDirectory));
                    }

                    const std::uint64_t benchmarkFirstFrame = renderer.benchmarkLastFrameId() + 1;
                    const bool asyncGpuRequested = openbus::rendering::parseEnabledFlag(
                        openbus::getEnvironment("OPENBUS_BENCHMARK_ASYNC_GPU_TIMING"));
                    const bool gpuPassTimingRequested = openbus::rendering::parseEnabledFlag(
                        openbus::getEnvironment("OPENBUS_BENCHMARK_GPU_PASS_TIMING"));
                    const bool gpuTimingSupported = renderer.benchmarkGpuTimingSupported();
                    const bool gpuPassTimingEnabled = gpuPassTimingRequested && gpuTimingSupported;
                    const bool asyncGpuEnabled =
                        asyncGpuRequested && !gpuPassTimingEnabled && gpuTimingSupported;
                    if (asyncGpuRequested && !asyncGpuEnabled) {
                        applicationLog.Warning(
                            gpuPassTimingEnabled
                                ? "Asynchronous full-frame GPU timing is disabled while GPU pass "
                                  "timing is enabled"
                                : "Asynchronous GPU benchmark timing was requested, but duration "
                                  "queries are unavailable on this device");
                    }
                    Logger::Marker(std::string("BENCHMARK_ASYNC_GPU_TIMING=") +
                                   (asyncGpuEnabled        ? "duration_query"
                                    : gpuPassTimingEnabled ? "disabled_by_pass_timing"
                                    : asyncGpuRequested    ? "unsupported"
                                                           : "disabled"));
                    Logger::Marker(std::string("BENCHMARK_GPU_PASS_TIMING=") +
                                   (gpuPassTimingEnabled     ? "duration_query"
                                    : gpuPassTimingRequested ? "unsupported"
                                                             : "disabled"));
                    renderer.setBenchmarkGpuPassTimingEnabled(gpuPassTimingEnabled);
                    const bool commandCountsEnabled = openbus::rendering::parseEnabledFlag(
                        openbus::getEnvironment("OPENBUS_BENCHMARK_COMMAND_COUNTS"));
                    Logger::Marker(std::string("BENCHMARK_COMMAND_COUNTS=") +
                                   (commandCountsEnabled ? "enabled" : "disabled"));
                    {
                        openbus::rendering::TraceScope measurement("benchmark",
                                                                   "Benchmark.measure");
                        std::vector<openbus::app::RenderBenchmarkStats> phaseFrameStats(
                            phases.size());
                        std::vector<openbus::app::RenderBenchmarkStats> phaseGpuStats(
                            phases.size());
                        std::vector<openbus::app::RenderBenchmarkStats> gpuPassStats(
                            openbus::app::benchmarkGpuPassCount);
                        std::vector<std::size_t> gpuAttempts(phases.size(), 0);
                        std::vector<std::size_t> gpuDropped(phases.size(), 0);
                        struct CommandTotals {
                            std::uint64_t draws = 0;
                            std::uint64_t pipelineSets = 0;
                            std::uint64_t shaderCommits = 0;
                            std::uint64_t vertexBufferSets = 0;
                        };
                        std::vector<CommandTotals> phaseCommands(phases.size());
                        const auto collectGpuSamples = [&] {
                            for (const auto& [phaseIndex, milliseconds] :
                                 renderer.collectAsyncBenchmarkGpuFrameTimings()) {
                                if (gpuPassTimingEnabled) {
                                    if (phaseIndex >= gpuPassStats.size()) {
                                        throw std::logic_error(
                                            "Invalid asynchronous GPU pass timing tag");
                                    }
                                    gpuPassStats[phaseIndex].addFrame(milliseconds);
                                } else {
                                    if (phaseIndex >= phaseGpuStats.size()) {
                                        throw std::logic_error(
                                            "Invalid asynchronous GPU timing phase");
                                    }
                                    phaseGpuStats[phaseIndex].addFrame(milliseconds);
                                }
                            }
                        };
                        for (auto& stats : phaseFrameStats) {
                            stats.reserve(static_cast<std::size_t>(phaseFrames) *
                                          static_cast<std::size_t>(phaseRepeats));
                        }
                        for (int repeat = 0; repeat < phaseRepeats; ++repeat) {
                            for (std::size_t phaseIndex = 0; phaseIndex < phases.size();
                                 ++phaseIndex) {
                                const RenderBenchmarkPhase phase = phases[phaseIndex];
                                openbus::rendering::TraceScope phaseTrace(
                                    "benchmark", benchmarkPhaseName(phase));
                                for (int frame = 0; frame < phaseFrames; ++frame) {
                                    if (asyncGpuEnabled) {
                                        asyncGpuPhase = phaseIndex;
                                        asyncGpuSampleDropped = false;
                                        ++gpuAttempts[phaseIndex];
                                    }
                                    const auto frameStart = std::chrono::steady_clock::now();
                                    RenderBenchmarkCommandCounts commandBefore;
                                    if (commandCountsEnabled) {
                                        commandBefore = renderer.benchmarkCommandCounts();
                                    }
                                    renderBenchmarkFrame(phase, frame, phaseFrames);
                                    if (commandCountsEnabled) {
                                        const auto commandAfter = renderer.benchmarkCommandCounts();
                                        auto& total = phaseCommands[phaseIndex];
                                        for (std::size_t index = 0;
                                             index < commandBefore.drawCalls.size(); ++index) {
                                            total.draws += static_cast<std::uint32_t>(
                                                commandAfter.drawCalls[index] -
                                                commandBefore.drawCalls[index]);
                                        }
                                        total.pipelineSets += static_cast<std::uint32_t>(
                                            commandAfter.pipelineSets - commandBefore.pipelineSets);
                                        total.shaderCommits +=
                                            static_cast<std::uint32_t>(commandAfter.shaderCommits -
                                                                       commandBefore.shaderCommits);
                                        total.vertexBufferSets += static_cast<std::uint32_t>(
                                            commandAfter.vertexBufferSets -
                                            commandBefore.vertexBufferSets);
                                    }
                                    if (asyncGpuEnabled) {
                                        asyncGpuPhase.reset();
                                        gpuDropped[phaseIndex] += asyncGpuSampleDropped ? 1 : 0;
                                    }
                                    if (asyncGpuEnabled || gpuPassTimingEnabled) {
                                        collectGpuSamples();
                                    }
                                    phaseFrameStats[phaseIndex].addFrame(
                                        std::chrono::duration<double, std::milli>(
                                            std::chrono::steady_clock::now() - frameStart)
                                            .count());
                                }
                            }
                        }
                        if (asyncGpuEnabled || gpuPassTimingEnabled) {
                            const auto deadline =
                                std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
                            while (renderer.pendingAsyncBenchmarkGpuFrameTimings() != 0 &&
                                   std::chrono::steady_clock::now() < deadline) {
                                collectGpuSamples();
                                if (renderer.pendingAsyncBenchmarkGpuFrameTimings() != 0) {
                                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                                }
                            }
                            collectGpuSamples();
                        }
                        for (std::size_t phaseIndex = 0; phaseIndex < phases.size(); ++phaseIndex) {
                            const auto frameSummary = phaseFrameStats[phaseIndex].summary();
                            std::ostringstream marker;
                            marker << "BENCHMARK_FRAME_STATS phase="
                                   << benchmarkPhaseName(phases[phaseIndex])
                                   << " frames=" << frameSummary.frameCount
                                   << " p50_ms=" << frameSummary.p50Milliseconds
                                   << " p95_ms=" << frameSummary.p95Milliseconds
                                   << " p99_ms=" << frameSummary.p99Milliseconds;
                            Logger::Marker(marker.str());
                            if (commandCountsEnabled) {
                                const auto& counts = phaseCommands[phaseIndex];
                                std::ostringstream commandMarker;
                                commandMarker << "BENCHMARK_COMMAND_STATS phase="
                                              << benchmarkPhaseName(phases[phaseIndex])
                                              << " frames=" << frameSummary.frameCount
                                              << " draw_calls=" << counts.draws
                                              << " pipeline_sets=" << counts.pipelineSets
                                              << " shader_commits=" << counts.shaderCommits
                                              << " vertex_buffer_sets=" << counts.vertexBufferSets;
                                Logger::Marker(commandMarker.str());
                            }
                            if (asyncGpuEnabled) {
                                const auto gpuSummary = phaseGpuStats[phaseIndex].summary();
                                const std::size_t pending = gpuAttempts[phaseIndex] -
                                                            gpuDropped[phaseIndex] -
                                                            gpuSummary.frameCount;
                                std::ostringstream gpuMarker;
                                gpuMarker << "BENCHMARK_ASYNC_GPU_FRAME_STATS phase="
                                          << benchmarkPhaseName(phases[phaseIndex])
                                          << " attempted=" << gpuAttempts[phaseIndex]
                                          << " samples=" << gpuSummary.frameCount
                                          << " dropped=" << gpuDropped[phaseIndex]
                                          << " pending=" << pending;
                                if (gpuSummary.frameCount != 0) {
                                    gpuMarker << " p50_ms=" << gpuSummary.p50Milliseconds
                                              << " p95_ms=" << gpuSummary.p95Milliseconds
                                              << " p99_ms=" << gpuSummary.p99Milliseconds;
                                }
                                Logger::Marker(gpuMarker.str());
                            }
                        }
                        if (gpuPassTimingEnabled) {
                            for (std::size_t passIndex = 0;
                                 passIndex < openbus::app::benchmarkGpuPassCount; ++passIndex) {
                                const auto pass =
                                    static_cast<openbus::app::BenchmarkGpuPass>(passIndex);
                                const auto summary = gpuPassStats[passIndex].summary();
                                const auto counts = renderer.benchmarkGpuPassTimingCounts(pass);
                                std::ostringstream marker;
                                marker << "BENCHMARK_ASYNC_GPU_PASS_STATS pass="
                                       << openbus::app::benchmarkGpuPassName(pass)
                                       << " attempted=" << counts.attempted
                                       << " samples=" << summary.frameCount
                                       << " dropped=" << counts.dropped
                                       << " pending=" << counts.pending;
                                if (summary.frameCount != 0) {
                                    marker << " p50_ms=" << summary.p50Milliseconds
                                           << " p95_ms=" << summary.p95Milliseconds
                                           << " p99_ms=" << summary.p99Milliseconds;
                                }
                                Logger::Marker(marker.str());
                            }
                            Logger::Marker(
                                "BENCHMARK_ASYNC_GPU_PASS_PENDING=" +
                                std::to_string(renderer.pendingAsyncBenchmarkGpuFrameTimings()));
                        }
                    }
                    renderer.setBenchmarkGpuPassTimingEnabled(false);
                    Logger::Marker("BENCHMARK_MEASUREMENT_FRAMES first=" +
                                   std::to_string(benchmarkFirstFrame) +
                                   " last=" + std::to_string(renderer.benchmarkLastFrameId()));
                    const bool gpuTimingRequested = openbus::rendering::parseEnabledFlag(
                        openbus::getEnvironment("OPENBUS_BENCHMARK_GPU_TIMING"));
                    if (!gpuTimingRequested) {
                        Logger::Marker("BENCHMARK_GPU_TIMING=disabled");
                    } else if ((asyncGpuEnabled || gpuPassTimingEnabled) &&
                               renderer.pendingAsyncBenchmarkGpuFrameTimings() != 0) {
                        Logger::Marker("BENCHMARK_GPU_TIMING=skipped_pending_async_queries");
                        applicationLog.Warning(
                            "Blocking GPU benchmark timing skipped because asynchronous frame "
                            "or pass samples are still pending");
                    } else if (!renderer.benchmarkGpuTimingSupported()) {
                        Logger::Marker("BENCHMARK_GPU_TIMING=unsupported");
                        applicationLog.Warning(
                            "GPU benchmark timing was requested, but duration queries are "
                            "unavailable on this device");
                    } else {
                        const int gpuSamples =
                            positiveEnvironmentInt("OPENBUS_BENCHMARK_GPU_SAMPLES", 30, 1000);
                        Logger::Marker("BENCHMARK_GPU_TIMING=duration_query");
                        Logger::Marker("BENCHMARK_GPU_SAMPLES_PER_PHASE=" +
                                       std::to_string(gpuSamples));
                        for (const RenderBenchmarkPhase phase : phases) {
                            openbus::app::RenderBenchmarkStats gpuFrameStats;
                            gpuFrameStats.reserve(static_cast<std::size_t>(gpuSamples));
                            for (int sample = 0; sample < gpuSamples; ++sample) {
                                captureGpuFrameTime = true;
                                renderBenchmarkFrame(phase, sample, gpuSamples);
                                captureGpuFrameTime = false;
                                gpuFrameStats.addFrame(
                                    renderer.consumeBenchmarkGpuFrameTimeMilliseconds());
                            }
                            const auto gpuSummary = gpuFrameStats.summary();
                            std::ostringstream marker;
                            marker
                                << "BENCHMARK_GPU_FRAME_STATS phase=" << benchmarkPhaseName(phase)
                                << " samples=" << gpuSummary.frameCount
                                << " p50_ms=" << gpuSummary.p50Milliseconds
                                << " p95_ms=" << gpuSummary.p95Milliseconds
                                << " p99_ms=" << gpuSummary.p99Milliseconds;
                            Logger::Marker(marker.str());
                        }
                    }
                    Logger::Marker(std::string("BENCHMARK_CLICK_TARGET=") +
                                   (renderer.benchmarkClickTargetFound() ? "found" : "none"));
                    Logger::Marker("BENCHMARK_COMPLETE=1");
                } else {
                    bool captureOnStartup = openbus::rendering::parseEnabledFlag(
                        openbus::getEnvironment("OPENBUS_CAPTURE_VIEWS"));
                    bool pendingCaptureRequest = captureOnStartup;
                    std::optional<std::string> pendingControlCaptureJobId;
                    const auto publishControlState = [&] {
                        if (!controlApi.enabled()) {
                            return;
                        }
                        const MapCalendarRequest calendar = renderer.currentMapCalendar();
                        openbus::app::ControlStateSnapshot state;
                        state.ready = true;
                        state.phase = "running";
                        state.mapName = pathToUtf8(mapDirectory.filename());
                        state.mapYearMetadataStart = mapDefinition.metadata.years[0];
                        state.mapYearMetadataEnd = mapDefinition.metadata.years[1];
                        const std::filesystem::path& stateBusConfig =
                            playerBusConfigPath.empty() ? busConfigPath : playerBusConfigPath;
                        state.busConfiguration =
                            pathToUtf8(stateBusConfig.lexically_relative(omsiRoot));
                        if (playerVehicle != nullptr) {
                            const std::string selectedHof =
                                playerVehicle->variables.getString("hof_file");
                            if (!selectedHof.empty()) {
                                std::filesystem::path hofPath(selectedHof);
                                if (hofPath.is_absolute()) {
                                    hofPath = hofPath.lexically_relative(omsiRoot);
                                }
                                state.hofConfiguration = pathToUtf8(hofPath);
                            }
                        }
                        state.captureReady = renderer.isCaptureReady();
                        state.year = calendar.year;
                        state.month = calendar.month;
                        state.day = calendar.day;
                        state.timeSeconds = calendar.timeSeconds;
                        state.simulationTimeSeconds = simulation->simulationTime();
                        state.paused = renderer.isPaused();
                        state.trafficVehicleCount = renderer.trafficVehicleCount();
                        state.passengerRouteCount = renderer.passengerRouteCount();
                        state.waitingPassengerCount = renderer.waitingPassengerCount();
                        renderer.RefreshPlayerTimetableCatalog();
                        state.timetableLineCount = renderer.playerTimetableLineCount();
                        state.timetableCourseCount = renderer.playerTimetableCourseCount();
                        state.timetableTripCount = renderer.playerTimetableTripCount();
                        state.selectedTimetableLine = renderer.selectedPlayerTimetableLine();
                        for (const auto& line : renderer.playerTimetableCatalog()) {
                            for (const auto& course : line.courses) {
                                for (const auto& trip : course.trips) {
                                    state.selectableTimetableTrips.push_back(
                                        {line.name, course.courseIndex, trip.tripIndex});
                                }
                            }
                        }
                        if (playerVehicle != nullptr && simulation != nullptr) {
                            const auto isFinite = [](const auto& values) {
                                return std::all_of(values.begin(), values.end(), [](double value) {
                                    return std::isfinite(value);
                                });
                            };
                            openbus::app::ControlPlayerBusTelemetrySnapshot bus;
                            bus.physicsFrozen = simulation->isFrozen();
                            const BodyPose chassisPose = simulation->chassisPose();
                            if (isFinite(chassisPose.position)) {
                                bus.positionMeters = chassisPose.position;
                            }
                            if (isFinite(chassisPose.rotation)) {
                                bus.orientationMatrixRowMajor = chassisPose.rotation;
                            }
                            const double speed = simulation->speed();
                            if (std::isfinite(speed)) {
                                bus.speedMetersPerSecond = speed;
                            }
                            const auto velocity = simulation->linearVelocity();
                            if (isFinite(velocity)) {
                                bus.velocityMetersPerSecond = velocity;
                            }
                            const double steeringTargetAngle = simulation->steeringAngle();
                            if (std::isfinite(steeringTargetAngle)) {
                                bus.steeringTargetAngleRadians = steeringTargetAngle;
                            }
                            const std::size_t wheelCount = simulation->wheelCount();
                            bus.wheels.reserve(wheelCount);
                            for (std::size_t index = 0; index < wheelCount; ++index) {
                                openbus::app::ControlWheelTelemetrySnapshot wheel;
                                const BodyPose wheelPose = simulation->wheelPose(index);
                                if (isFinite(wheelPose.position)) {
                                    wheel.positionMeters = wheelPose.position;
                                }
                                if (isFinite(wheelPose.rotation)) {
                                    wheel.orientationMatrixRowMajor = wheelPose.rotation;
                                }
                                const double steeringAngle = simulation->wheelSteeringAngle(index);
                                if (std::isfinite(steeringAngle)) {
                                    wheel.steeringAngleRadians = steeringAngle;
                                }
                                const double rotationAngle = simulation->wheelRotation(index);
                                if (std::isfinite(rotationAngle)) {
                                    wheel.rotationAngleRadians = rotationAngle;
                                }
                                const double suspensionTravel =
                                    simulation->wheelSuspensionSliderTravel(index);
                                if (std::isfinite(suspensionTravel)) {
                                    wheel.suspensionSliderTravelMeters = suspensionTravel;
                                }
                                bus.wheels.push_back(std::move(wheel));
                            }
                            state.playerBus = std::move(bus);
                        }
                        constexpr const char* mainDisplayPowerVariable = "elec_busbar_main";
                        if (playerVehicle != nullptr &&
                            playerVehicle->variables.has(mainDisplayPowerVariable)) {
                            const float mainDisplayPower =
                                playerVehicle->variables.get(mainDisplayPowerVariable);
                            if (std::isfinite(mainDisplayPower)) {
                                state.mainDisplayPowered = mainDisplayPower > 0.5F;
                            }
                        }
                        state.weather = renderer.currentWeather();
                        controlApi.publishState(std::move(state));
                        if (!controlScenarioJobId.empty()) {
                            controlApi.complete(controlScenarioJobId, true,
                                                "scenario loaded and runtime state is ready");
                            controlScenarioJobId.clear();
                        }
                    };
                    publishControlState();
                    auto nextControlStateUpdate = std::chrono::steady_clock::now();
                    const auto waitForMapGeometry = [&](double worldX, double worldY) {
                        const int tileX =
                            openbus::map::mapWorldTile(worldX, mapDefinition.coordinates.tileSize);
                        const int tileY =
                            openbus::map::mapWorldTile(worldY, mapDefinition.coordinates.tileSize);
                        const std::pair<int, int> targetTile{tileX, tileY};
                        const auto deadline =
                            std::chrono::steady_clock::now() + std::chrono::seconds(60);
                        while (std::chrono::steady_clock::now() < deadline) {
                            renderer.updateMapStreaming(worldX, worldY);
                            auto loadedTiles = renderer.loadedMapTiles();
                            if (std::find(loadedTiles.begin(), loadedTiles.end(), targetTile) !=
                                loadedTiles.end()) {
                                return loadedTiles;
                            }
                            std::this_thread::sleep_for(std::chrono::milliseconds(10));
                        }
                        throw std::runtime_error("Map geometry did not become resident for tile (" +
                                                 std::to_string(tileX) + "," +
                                                 std::to_string(tileY) + ")");
                    };

                    while (!renderer.shouldClose()) {
                        if (controlApi.enabled() && controlApi.hasPendingScenario()) {
                            if (pendingControlCaptureJobId.has_value()) {
                                controlApi.complete(
                                    *pendingControlCaptureJobId, false,
                                    "capture cancelled because a scenario change was requested");
                                pendingControlCaptureJobId.reset();
                            }
                            returnToMenu = true;
                            break;
                        }
                        openbus::rendering::TraceScope frameTrace("frame", "main");

                        // Each frame updates input-backed variables first, advances physics,
                        // then renders using the resulting simulation and variable state.
                        const double currentTime = glfwGetTime();
                        const double elapsed = currentTime - previousTime;
                        previousTime = currentTime;

                        renderer.beginFrame();
                        openbus::rendering::TraceScope controlTrace("frame",
                                                                    "main.frameControlAndRequests");
                        if (controlApi.enabled()) {
                            while (const auto command = controlApi.takeRuntimeCommand()) {
                                try {
                                    std::visit(
                                        [&](const auto& request) {
                                            using Request = std::decay_t<decltype(request)>;
                                            if constexpr (std::is_same_v<
                                                              Request,
                                                              openbus::app::
                                                                  ControlCalendarRequest>) {
                                                applyMapCalendarRequest({request.year,
                                                                         request.month, request.day,
                                                                         request.timeSeconds});
                                            } else if constexpr (
                                                std::is_same_v<
                                                    Request, openbus::app::ControlWeatherRequest>) {
                                                renderer.TransitionWeather(request.weather);
                                                if (request.sunAltitudeDegrees.has_value()) {
                                                    renderer.SetSunAltitude(
                                                        *request.sunAltitudeDegrees);
                                                }
                                            } else if constexpr (
                                                std::is_same_v<
                                                    Request, openbus::app::ControlCameraRequest>) {
                                                if (!renderer.selectDriverViewForControl(
                                                        request.driverViewIndex)) {
                                                    throw std::runtime_error(
                                                        "requested driver camera view is "
                                                        "unavailable");
                                                }
                                            } else if constexpr (
                                                std::is_same_v<Request,
                                                               openbus::app::ControlPauseRequest>) {
                                                renderer.setPausedForControl(request.paused);
                                            } else if constexpr (
                                                std::is_same_v<
                                                    Request,
                                                    openbus::app::ControlPlayerInputRequest>) {
                                                renderer.setPlayerControlsForControl(
                                                    request.steering, request.throttle,
                                                    request.brake);
                                            } else if constexpr (
                                                std::is_same_v<
                                                    Request,
                                                    openbus::app::
                                                        ControlPlayerInputReleaseRequest>) {
                                                renderer.releasePlayerControlsForControl();
                                            } else if constexpr (
                                                std::is_same_v<
                                                    Request,
                                                    openbus::app::ControlPlayerEngineKeyRequest>) {
                                                renderer.setPlayerEngineKeyForControl(
                                                    request.pressed);
                                            } else if constexpr (
                                                std::is_same_v<
                                                    Request,
                                                    openbus::app::
                                                        ControlPlayerCockpitKeyToggleRequest>) {
                                                renderer.togglePlayerCockpitKeyForControl();
                                            } else if constexpr (
                                                std::is_same_v<
                                                    Request,
                                                    openbus::app::ControlPlayerTimetableRequest>) {
                                                renderer.selectPlayerTimetableForControl(
                                                    request.line, request.courseIndex,
                                                    request.tripIndex);
                                            } else if constexpr (
                                                std::is_same_v<
                                                    Request, openbus::app::ControlCaptureRequest>) {
                                                if (pendingControlCaptureJobId.has_value()) {
                                                    throw std::runtime_error(
                                                        "a control screenshot is already pending");
                                                }
                                                if (!renderer.isCaptureReady()) {
                                                    throw std::runtime_error(
                                                        "capture requires a ready player bus");
                                                }
                                                pendingControlCaptureJobId = command->jobId;
                                            } else {
                                                throw std::logic_error(
                                                    "scenario requests must be handled by the "
                                                    "startup menu");
                                            }
                                        },
                                        command->payload);
                                    if (!std::holds_alternative<
                                            openbus::app::ControlCaptureRequest>(
                                            command->payload)) {
                                        controlApi.complete(command->jobId, true,
                                                            "command applied on the game thread");
                                    }
                                } catch (const std::exception& error) {
                                    controlApi.complete(command->jobId, false, error.what());
                                }
                            }
                            const auto now = std::chrono::steady_clock::now();
                            if (now >= nextControlStateUpdate) {
                                publishControlState();
                                nextControlStateUpdate = now + std::chrono::milliseconds(250);
                            }
                        }
                        if (!renderer.isPaused()) {
                            renderer.updateOnFoot(*world, elapsed);
                        }
                        if (const std::optional<MapCalendarRequest> calendarRequest =
                                renderer.consumeMapCalendarRequest();
                            calendarRequest.has_value()) {
                            applyMapCalendarRequest(*calendarRequest);
                        }
                        if (const std::optional<VehiclePlacement> teleportRequest =
                                renderer.consumeMapBusTeleportRequest();
                            teleportRequest.has_value() && mapBusVehicle != nullptr) {
                            try {
                                const std::filesystem::path busModelConfig =
                                    modelConfigurationPathForBusFromConfig(playerBusConfigPath);
                                BusConfiguration replacementConfiguration =
                                    loadBusConfiguration(playerBusConfigPath, busModelConfig);
                                const std::vector<std::pair<int, int>> teleportGeometryTiles =
                                    waitForMapGeometry(teleportRequest->position[0],
                                                       teleportRequest->position[1]);
                                updateCollisionStreaming(teleportRequest->position[0],
                                                         teleportRequest->position[1],
                                                         teleportGeometryTiles);
                                collisionStreamer->waitForTileCollision(
                                    teleportRequest->position[0], teleportRequest->position[1],
                                    teleportGeometryTiles);
                                auto replacementSimulation = std::make_unique<BusSimulation>(
                                    *world, std::move(replacementConfiguration), *teleportRequest,
                                    60.0, 8);
                                const double previousSimulationTime = simulation->simulationTime();
                                const bool busIsOccupied = playerVehicle != nullptr;
                                replacementSimulation->setFrozen(!busIsOccupied);
                                ArticulatedRearRuntime replacementRear = createArticulatedRear(
                                    *mapBusVehicle, playerBusConfigPath, *teleportRequest,
                                    *replacementSimulation, !busIsOccupied,
                                    {AssetLoadingMode::Deferred, AssetLoadingMode::Eager});
                                mapBusVehicle->placement = *teleportRequest;
                                if (!busIsOccupied) {
                                    mapBusVehicle->odeSimulation = nullptr;
                                }
                                auto previousSimulation = std::move(simulation);
                                clearArticulatedRear();
                                simulation = std::move(replacementSimulation);
                                articulatedRear = std::move(replacementRear);
                                if (articulatedRear.vehicle != nullptr) {
                                    mapBusVehicle->attachPassengerServiceSection(
                                        *articulatedRear.vehicle);
                                }
                                if (busIsOccupied) {
                                    mapBusVehicle->setOdeSimulation(*simulation);
                                }
                                previousSimulation.reset();
                                updateArticulatedRearPlacement();
                                rebaseMapClockAfterSimulationReplacement(previousSimulationTime);
                                renderer.invalidateTemporalHistory();
                                reportedCollisionTileCount = collisionStreamer->loadedTileCount();
                                applicationLog.Log("Player bus teleported to " +
                                                   formatPlacement(*teleportRequest) + ".");
                            } catch (const std::exception& error) {
                                applicationLog.Error("Unable to teleport player bus: " +
                                                     std::string(error.what()));
                            }
                        }
                        if (renderer.consumeEnterMapBusRequest() && playerVehicle == nullptr &&
                            mapBusVehicle != nullptr) {
                            renderer.SetPlayerVehicle(mapBusVehicle);
                            playerVehicle = mapBusVehicle;
                            simulation->setFrozen(false);
                            if (articulatedRear.simulation != nullptr) {
                                articulatedRear.simulation->setFrozen(false);
                            }
                            applicationLog.Log("Entered the parked player bus.");
                        }
                        if (renderer.consumeLeaveMapBusRequest() && playerVehicle != nullptr) {
                            const VehiclePlacement busPlacement =
                                openbus::rendering::makeYawPlacementFromPose(
                                    simulation->chassisPose());
                            mapBusVehicle->placement = busPlacement;
                            mapBusVehicle->odeSimulation = nullptr;
                            simulation->setFrozen(true);
                            if (articulatedRear.simulation != nullptr) {
                                articulatedRear.simulation->setFrozen(true);
                            }
                            updateArticulatedRearPlacement();
                            renderer.SetPlayerVehicle(nullptr);
                            playerVehicle = nullptr;
                            renderer.SetNoBusSpawnPoint(onFootExitPlacement(
                                busPlacement, mapBusVehicle->trafficWidthMeters));
                            applicationLog.Log("Left the player bus; it remains parked.");
                        }
                        if (renderer.consumeRemovePlayerBusRequest() && mapBusVehicle != nullptr) {
                            const double previousSimulationTime = simulation->simulationTime();
                            const bool wasDriving = playerVehicle != nullptr;
                            const VehiclePlacement busPlacement =
                                wasDriving ? openbus::rendering::makeYawPlacementFromPose(
                                                 simulation->chassisPose())
                                           : mapBusVehicle->placement;
                            const std::array<double, 3> currentPosition =
                                renderer.streamingPosition(*simulation);
                            const VehiclePlacement placement =
                                wasDriving
                                    ? busPlacement
                                    : VehiclePlacement{currentPosition, busPlacement.yawDegrees};
                            const std::filesystem::path playerModelConfig =
                                modelConfigurationPathForBusFromConfig(playerBusConfigPath);
                            BusConfiguration replacementConfiguration =
                                loadBusConfiguration(playerBusConfigPath, playerModelConfig);
                            const std::vector<std::pair<int, int>> removalGeometryTiles =
                                waitForMapGeometry(placement.position[0], placement.position[1]);
                            updateCollisionStreaming(placement.position[0], placement.position[1],
                                                     removalGeometryTiles);
                            collisionStreamer->waitForTileCollision(
                                placement.position[0], placement.position[1], removalGeometryTiles);

                            clearArticulatedRear();
                            renderer.RemovePlayerVehicle();
                            playerVehicle = nullptr;
                            mapBusVehicle = nullptr;
                            playerBusConfigPath.clear();
                            if (wasDriving) {
                                renderer.SetNoBusSpawnPoint(busPlacement);
                            }
                            auto previousSimulation = std::move(simulation);
                            previousSimulation.reset();
                            simulation = std::make_unique<BusSimulation>(
                                *world, std::move(replacementConfiguration), placement, 60.0, 8);
                            simulation->setFrozen(true);
                            rebaseMapClockAfterSimulationReplacement(previousSimulationTime);
                            reportedCollisionTileCount = collisionStreamer->loadedTileCount();
                            applicationLog.Log("Player bus removed; returned to on-foot mode.");
                        }
                        if (const std::optional<SpawnTramRequest> tramRequest =
                                renderer.consumeSpawnTramRequest();
                            tramRequest.has_value() && playerVehicle == nullptr &&
                            mapBusVehicle == nullptr) {
                            try {
                                renderer.SpawnPlayerTram(tramRequest->configurationPath);
                                applicationLog.Log("Spawned player tram from " +
                                                   tramRequest->configurationPath);
                            } catch (const std::exception& error) {
                                applicationLog.Error("Unable to spawn player tram: " +
                                                     std::string(error.what()));
                            }
                        }
                        if (const std::optional<SpawnBusRequest> spawnRequest =
                                renderer.consumeSpawnBusRequest();
                            spawnRequest.has_value() && playerVehicle == nullptr &&
                            mapBusVehicle == nullptr) {
                            openbus::rendering::TraceScope spawnTrace("startup",
                                                                      "main.spawnSelectedMapBus");
                            Vehicle* selectedPlayerVehicle = nullptr;
                            ArticulatedRearRuntime replacementRear;
                            try {
                                const std::vector<std::pair<int, int>> spawnGeometryTiles =
                                    waitForMapGeometry(spawnRequest->placement.position[0],
                                                       spawnRequest->placement.position[1]);
                                updateCollisionStreaming(spawnRequest->placement.position[0],
                                                         spawnRequest->placement.position[1],
                                                         spawnGeometryTiles);
                                collisionStreamer->waitForTileCollision(
                                    spawnRequest->placement.position[0],
                                    spawnRequest->placement.position[1], spawnGeometryTiles);
                                std::filesystem::path selectedBusConfig;
                                std::filesystem::path selectedModelConfig;
                                {
                                    openbus::rendering::TraceScope pathTrace(
                                        "startup", "spawnSelectedMapBus.resolveConfigurationPaths");
                                    selectedBusConfig =
                                        busConfigurationPathFor(spawnRequest->configurationPath);
                                    selectedModelConfig =
                                        modelConfigurationPathForBusFromConfig(selectedBusConfig);
                                }
                                applicationLog.Log("Spawning player bus: " +
                                                   selectedBusConfig.string());
                                BusConfiguration selectedConfiguration;
                                {
                                    openbus::rendering::TraceScope configTrace(
                                        "startup", "spawnSelectedMapBus.loadBusConfiguration");
                                    selectedConfiguration = loadBusConfiguration(
                                        selectedBusConfig, selectedModelConfig);
                                }
                                std::unique_ptr<BusSimulation> replacementSimulation;
                                {
                                    openbus::rendering::TraceScope simulationTrace(
                                        "startup", "spawnSelectedMapBus.constructSimulation");
                                    replacementSimulation = std::make_unique<BusSimulation>(
                                        *world, std::move(selectedConfiguration),
                                        spawnRequest->placement, 60.0, 8);
                                }
                                const double previousSimulationTime = simulation->simulationTime();
                                replacementSimulation->setFrozen(!spawnRequest->spawnInBus);
                                {
                                    openbus::rendering::TraceScope vehicleTrace(
                                        "startup", "spawnSelectedMapBus.addPlayerVehicle");
                                    selectedPlayerVehicle = renderer.AddVehicle(
                                        selectedBusConfig, selectedModelConfig,
                                        spawnRequest->placement,
                                        {AssetLoadingMode::Deferred, AssetLoadingMode::Eager},
                                        false, spawnRequest->setupOptions);
                                }
                                replacementRear = createArticulatedRear(
                                    *selectedPlayerVehicle, selectedBusConfig,
                                    spawnRequest->placement, *replacementSimulation,
                                    !spawnRequest->spawnInBus,
                                    {AssetLoadingMode::Deferred, AssetLoadingMode::Eager});
                                {
                                    openbus::rendering::TraceScope replaceTrace(
                                        "startup", "spawnSelectedMapBus.replaceSimulation");
                                    auto previousSimulation = std::move(simulation);
                                    clearArticulatedRear();
                                    simulation = std::move(replacementSimulation);
                                    articulatedRear = std::move(replacementRear);
                                    if (articulatedRear.vehicle != nullptr) {
                                        selectedPlayerVehicle->attachPassengerServiceSection(
                                            *articulatedRear.vehicle);
                                    }
                                    if (spawnRequest->spawnInBus) {
                                        selectedPlayerVehicle->setOdeSimulation(*simulation);
                                    }
                                    previousSimulation.reset();
                                }
                                mapBusVehicle = selectedPlayerVehicle;
                                playerBusConfigPath = selectedBusConfig;
                                if (spawnRequest->spawnInBus) {
                                    playerVehicle = selectedPlayerVehicle;
                                    openbus::rendering::TraceScope playerTrace(
                                        "startup", "spawnSelectedMapBus.initializePlayerVehicle");
                                    renderer.SetPlayerVehicle(playerVehicle);
                                } else {
                                    playerVehicle = nullptr;
                                    renderer.SetParkedPlayerBus(selectedPlayerVehicle);
                                }
                                updateArticulatedRearPlacement();
                                rebaseMapClockAfterSimulationReplacement(previousSimulationTime);
                                reportedCollisionTileCount = collisionStreamer->loadedTileCount();
                                applicationLog.Log(
                                    spawnRequest->spawnInBus
                                        ? "Selected bus physics initialized; player entered the "
                                          "bus."
                                        : "Selected bus spawned parked; player remains on foot.");
                            } catch (const std::exception& error) {
                                replacementRear.coupling.reset();
                                if (replacementRear.vehicle != nullptr) {
                                    if (replacementRear.frontVehicle != nullptr) {
                                        replacementRear.frontVehicle->detachPassengerServiceSection(
                                            *replacementRear.vehicle);
                                    }
                                    renderer.RemoveCoupledVehicle(replacementRear.vehicle);
                                }
                                if (selectedPlayerVehicle != nullptr &&
                                    selectedPlayerVehicle != mapBusVehicle) {
                                    renderer.RemoveCoupledVehicle(selectedPlayerVehicle);
                                }
                                const std::string message = error.what();
                                applicationLog.Error("Unable to spawn selected bus: " + message);
                                renderer.SetSpawnBusError(message);
                            }
                        }
                        if (!renderer.isPaused() && renderer.consumeRaisePlayerRequest()) {
                            simulation->translateVertically(5.0);
                            if (articulatedRear.simulation != nullptr) {
                                articulatedRear.simulation->translateVertically(5.0);
                            }
                            applicationLog.Log(
                                "Raised player vehicle 5 m above its current location");
                        }
                        controlTrace.finish();

                        openbus::rendering::TraceScope simulationTrace(
                            "frame", "main.simulationAndWorldUpdate");
                        if (!renderer.isPaused()) {
                            renderer.updatePlayerVariables(*simulation, renderer.throttle(),
                                                           renderer.steering(), renderer.brake());
                            openbus::rendering::TraceScope physicsTrace("physics",
                                                                        "main.updatePlayerPhysics");
                            updatePlayerPhysics(elapsed);
                            physicsTrace.finish();
                            openbus::rendering::TraceScope trafficTrace(
                                "traffic", "main.updateTrafficPopulation");
                            updateMapTrafficPopulation();
                            trafficTrace.finish();
                            renderer.updatePostPhysicsVariables(*simulation);
                            updateArticulatedRearVariables();
                            openbus::rendering::TraceScope streamingTrace(
                                "map", "main.updateMapAndCollisionStreaming");
                            const auto streamingPosition = renderer.streamingPosition(*simulation);
                            renderer.updateMapStreaming(streamingPosition[0], streamingPosition[1]);
                            const auto loadedTiles = renderer.loadedMapTiles();
                            if (loadedTiles != roadTrafficPoolLoadedTiles) {
                                roadTrafficPoolLoadedTiles = loadedTiles;
                                if (queueAdditionalMapRoadTraffic) {
                                    queueAdditionalMapRoadTraffic();
                                }
                            }
                            updateCollisionStreaming(streamingPosition[0], streamingPosition[1],
                                                     loadedTiles);
                            updateArticulatedRearPlacement();
                            renderer.updateMapPoleStates(world->mapPoleStates());
                            const std::size_t collisionTileCount =
                                collisionStreamer->loadedTileCount();
                            if (collisionTileCount != reportedCollisionTileCount) {
                                applicationLog.Log(
                                    "Map collision streaming progress: resident tiles=" +
                                    std::to_string(collisionTileCount) + ".");
                                reportedCollisionTileCount = collisionTileCount;
                            }
                        }
                        simulationTrace.finish();
                        updateArticulatedRearPlacement();
                        openbus::rendering::TraceScope drawTrace("render", "main.drawAndCapture");
                        renderer.draw(*simulation, *world);

                        if (renderer.consumeCaptureRequest()) {
                            pendingCaptureRequest = true;
                        }

                        if (pendingCaptureRequest && renderer.isCaptureReady()) {
                            pendingCaptureRequest = false;
                            captureOnStartup = false;
                            openbus::rendering::TraceScope captureTrace("capture",
                                                                        "main.captureViews");
                            renderer.captureViews(*simulation, *world,
                                                  captureDirectoryFromEnvironment());
                            renderer.requestClose();
                        }
                        if (pendingControlCaptureJobId.has_value() && renderer.isCaptureReady()) {
                            const std::string jobId = *pendingControlCaptureJobId;
                            pendingControlCaptureJobId.reset();
                            try {
                                const std::filesystem::path captureDirectory =
                                    controlApi.captureDirectoryForJob(jobId);
                                renderer.captureViews(*simulation, *world, captureDirectory);
                                publishControlState();
                                controlApi.writeCaptureManifest(jobId);
                                controlApi.complete(jobId, true,
                                                    "views and manifest were captured to " +
                                                        pathToUtf8(captureDirectory));
                            } catch (const std::exception& error) {
                                controlApi.complete(jobId, false, error.what());
                            }
                        }
                        drawTrace.finish();

                        openbus::rendering::TraceScope presentTrace("frame",
                                                                    "main.endFrameAndPacing");
                        renderer.endFrame();
                        if (renderer.consumeQuitToMenuRequest()) {
                            returnToMenu = true;
                            break;
                        }
                        presentTrace.finish();
                    }
                }
            }
            if (returnToMenu) {
                renderer.ResetForStartupMenu();
                continue;
            }
            break;
        }
        applicationLog.Log("OpenBus shut down cleanly");
    } catch (const std::exception& error) {
        applicationLog.Error(std::string("OpenBus failed: ") + error.what());
        std::cerr << "OpenBus failed: " << error.what() << '\n';
        Logger::Flush();
        openbus::rendering::Flush();
        return 1;
    }
    Logger::Flush();
    openbus::rendering::Flush();
    return 0;
}
