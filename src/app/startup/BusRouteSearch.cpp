#include "app/startup/BusRouteSearch.h"

#include "app/runtime/RenderLoop.h"
#include "core/PerfTrace.h"
#include "map/MapConfigLoader.h"

#include <algorithm>
#include <map>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace openbus::app::startup {
namespace {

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

} // namespace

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

} // namespace openbus::app::startup
