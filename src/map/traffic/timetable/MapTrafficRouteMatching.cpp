#include "map/traffic/MapTrafficRuntime.h"

#include <algorithm>
#include <cstddef>
#include <optional>
#include <vector>

namespace openbus::map {

bool mapTrafficRoutesShareCompleteOrderedPath(const std::vector<int>& firstSplineIds,
                                              const std::vector<int>& secondSplineIds) {
    if (firstSplineIds.size() < 2 || secondSplineIds.size() < 2) {
        return false;
    }
    const auto contains = [](const std::vector<int>& route, const std::vector<int>& path) {
        return std::search(route.begin(), route.end(), path.begin(), path.end()) != route.end();
    };
    return contains(firstSplineIds, secondSplineIds) || contains(secondSplineIds, firstSplineIds);
}

std::vector<int> mapTrafficRoutePrefixMatchingTimetable(const std::vector<int>& timetableSplineIds,
                                                        const std::vector<int>& routeSplineIds) {
    std::vector<int> longestPrefix;
    if (timetableSplineIds.size() < 2 || routeSplineIds.size() < 2) {
        return longestPrefix;
    }
    for (std::size_t timetableStart = 0; timetableStart + 1 < timetableSplineIds.size();
         ++timetableStart) {
        std::size_t matchingLength = 0;
        while (matchingLength < routeSplineIds.size() &&
               timetableStart + matchingLength < timetableSplineIds.size() &&
               routeSplineIds[matchingLength] ==
                   timetableSplineIds[timetableStart + matchingLength]) {
            ++matchingLength;
        }
        if (matchingLength > longestPrefix.size()) {
            longestPrefix.assign(routeSplineIds.begin(),
                                 routeSplineIds.begin() +
                                     static_cast<std::ptrdiff_t>(matchingLength));
        }
    }
    return longestPrefix.size() >= 2 ? longestPrefix : std::vector<int>{};
}

namespace {

struct TimetableRoutePrefixMatch {
    std::size_t routeSegments = 0;
    std::size_t timetableEntries = 0;
};

TimetableRoutePrefixMatch matchedTimetablePathLength(
    const std::vector<MapTrafficRouteRequirement>& timetablePath, std::size_t timetableStart,
    const std::vector<MapTrafficRouteRequirement>& route, std::size_t routeStart) {
    std::size_t timetableIndex = timetableStart;
    std::size_t routeIndex = routeStart;
    while (timetableIndex < timetablePath.size() && routeIndex < route.size()) {
        const MapTrafficRouteRequirement& timetableEntry = timetablePath[timetableIndex];
        const MapTrafficRouteRequirement& routeEntry = route[routeIndex];
        if (timetableEntry.splineId != routeEntry.splineId ||
            (routeEntry.sceneryPathIndex.has_value() &&
             timetableEntry.sceneryPathIndex != routeEntry.sceneryPathIndex)) {
            break;
        }
        const int matchedSplineId = timetableEntry.splineId;
        const std::optional<std::size_t> matchedPathIndex =
            routeEntry.sceneryPathIndex ? timetableEntry.sceneryPathIndex : std::nullopt;
        ++timetableIndex;
        while (timetableIndex < timetablePath.size() &&
               timetablePath[timetableIndex].splineId == matchedSplineId &&
               (!matchedPathIndex ||
                timetablePath[timetableIndex].sceneryPathIndex == matchedPathIndex)) {
            ++timetableIndex;
        }
        ++routeIndex;
    }
    return {routeIndex - routeStart, timetableIndex - timetableStart};
}

} // namespace

bool mapTrafficTimetablePathContainedInRoute(
    const std::vector<MapTrafficRouteRequirement>& timetablePath,
    const std::vector<MapTrafficRouteRequirement>& route) {
    if (timetablePath.size() < 2 || route.size() < 2) {
        return false;
    }
    for (std::size_t routeStart = 0; routeStart < route.size(); ++routeStart) {
        const TimetableRoutePrefixMatch match =
            matchedTimetablePathLength(timetablePath, 0, route, routeStart);
        if (match.timetableEntries == timetablePath.size() && match.routeSegments >= 2) {
            return true;
        }
    }
    return false;
}

bool mapTrafficTimetablePathContainedInRouteInOrder(
    const std::vector<MapTrafficRouteRequirement>& timetablePath,
    const std::vector<MapTrafficRouteRequirement>& route) {
    if (timetablePath.size() < 2 || route.size() < 2) {
        return false;
    }
    std::size_t timetableIndex = 0;
    for (const MapTrafficRouteRequirement& routeEntry : route) {
        if (timetableIndex >= timetablePath.size()) {
            break;
        }
        const MapTrafficRouteRequirement& timetableEntry = timetablePath[timetableIndex];
        if (timetableEntry.splineId != routeEntry.splineId ||
            (routeEntry.sceneryPathIndex.has_value() &&
             timetableEntry.sceneryPathIndex != routeEntry.sceneryPathIndex)) {
            continue;
        }
        const int matchedSplineId = timetableEntry.splineId;
        const std::optional<std::size_t> matchedPathIndex =
            routeEntry.sceneryPathIndex ? timetableEntry.sceneryPathIndex : std::nullopt;
        ++timetableIndex;
        while (timetableIndex < timetablePath.size() &&
               timetablePath[timetableIndex].splineId == matchedSplineId &&
               (!matchedPathIndex ||
                timetablePath[timetableIndex].sceneryPathIndex == matchedPathIndex)) {
            ++timetableIndex;
        }
    }
    return timetableIndex == timetablePath.size();
}

std::vector<MapTrafficRouteRequirement>
mapTrafficRoutePrefixMatchingTimetable(const std::vector<MapTrafficRouteRequirement>& timetablePath,
                                       const std::vector<MapTrafficRouteRequirement>& route) {
    return mapTrafficRoutePrefixMatch(timetablePath, route).routePrefix;
}

MapTrafficRoutePrefixMatch
mapTrafficRoutePrefixMatch(const std::vector<MapTrafficRouteRequirement>& timetablePath,
                           const std::vector<MapTrafficRouteRequirement>& route) {
    MapTrafficRoutePrefixMatch bestMatch;
    if (timetablePath.size() < 2 || route.size() < 2) {
        return bestMatch;
    }
    for (std::size_t timetableStart = 0; timetableStart < timetablePath.size(); ++timetableStart) {
        const TimetableRoutePrefixMatch match =
            matchedTimetablePathLength(timetablePath, timetableStart, route, 0);
        if (match.routeSegments > bestMatch.routePrefix.size()) {
            bestMatch.routePrefix.assign(
                route.begin(), route.begin() + static_cast<std::ptrdiff_t>(match.routeSegments));
            bestMatch.timetableStartIndex = timetableStart;
            bestMatch.timetableEntriesMatched = match.timetableEntries;
        }
    }
    if (bestMatch.routePrefix.size() < 2) {
        return {};
    }
    return bestMatch;
}

} // namespace openbus::map
