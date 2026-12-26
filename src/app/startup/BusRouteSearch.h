#pragma once

#include "map/traffic/MapTrafficRuntime.h"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

class RenderLoop;
namespace openbus::map {
struct MapAiTrafficData;
}

namespace openbus::app::startup {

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

MapBusLineRouteSearch mapBusLineRouteStarts(const RenderLoop& renderer,
                                            const openbus::map::MapAiTrafficData& traffic,
                                            double minimumTurnRadiusMeters);

} // namespace openbus::app::startup
