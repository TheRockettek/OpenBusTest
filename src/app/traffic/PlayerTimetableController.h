#pragma once

#include "app/traffic/PassengerNetwork.h"
#include "map/MapConfigLoader.h"
#include "config/HofData.h"

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace openbus::app {

bool passengerRouteMatchesHof(const PassengerStopRouteState& route,
                              const openbus::config::HofData& hof);
std::size_t matchingPlayerTimetableRouteCount(const std::vector<PassengerStopRouteState>& routes,
                                              const openbus::config::HofData& hof);
struct AutomaticVehicleHofCandidate {
    std::size_t depotIndex = 0;
    std::size_t matchingRouteCount = 0;
};

struct AutomaticVehicleHofSelection {
    std::optional<std::size_t> depotIndex;
    std::size_t matchingRouteCount = 0;
    bool selectedForVehicle = false;
};

struct MapStandardDepotCandidate {
    std::size_t depotIndex = 0;
    std::string depotName;
    std::size_t matchingRouteCount = 0;
    bool selectedForVehicle = false;
};

struct MapStandardDepotSelection {
    std::optional<std::size_t> depotIndex;
    std::size_t matchingRouteCount = 0;
    bool selectedForVehicle = false;
    bool ambiguous = false;
};

AutomaticVehicleHofSelection
selectAutomaticVehicleHof(const std::vector<AutomaticVehicleHofCandidate>& vehicleCandidates,
                          const std::optional<AutomaticVehicleHofCandidate>& mapCandidate);
bool mapStandardDepotNameMatchesHof(std::string_view standardDepotName, std::string_view hofName);
// Prefers a unique selected-bus HOF, then a unique route-matched HOF among
// matching names. Ambiguous names must fall back to ordinary auto-matching.
MapStandardDepotSelection
selectMapStandardDepotHof(std::string_view standardDepotName,
                          const std::vector<MapStandardDepotCandidate>& candidates);
const openbus::config::HofRoute* passengerRouteHofRoute(const PassengerStopRouteState& route,
                                                        const openbus::config::HofData& hof);
std::string passengerRouteDisplayLine(const PassengerStopRouteState& route,
                                      const openbus::config::HofRoute& hofRoute);

enum class PassengerHofMatchStatus { Matched, TooFewStops, NoMatchingSequence, AmbiguousLines };

struct PassengerHofMatch {
    const openbus::config::HofRoute* route = nullptr;
    PassengerHofMatchStatus status = PassengerHofMatchStatus::NoMatchingSequence;
    std::size_t matchingSequences = 0;
    std::size_t sameLineCandidates = 0;
    std::optional<std::size_t> exampleSameLineRoute;
};

PassengerHofMatch analyzePassengerRouteHof(const PassengerStopRouteState& route,
                                           const openbus::config::HofData& hof);

struct PlayerTimetableCatalogTrip {
    std::size_t tripIndex = 0;
    std::size_t routeIndex = 0;
};

struct PlayerTimetableCatalogCourse {
    std::size_t courseIndex = 0;
    std::vector<PlayerTimetableCatalogTrip> trips;
};

struct PlayerTimetableCatalogLine {
    std::string name;
    std::vector<PlayerTimetableCatalogCourse> courses;
};

struct PlayerTimetableCatalogRoute {
    PassengerHofMatchStatus status = PassengerHofMatchStatus::NoMatchingSequence;
    std::size_t matchingSequences = 0;
    std::size_t sameLineCandidates = 0;
    std::optional<std::size_t> exampleSameLineRoute;
    std::string hofLine;
    std::string hofCode;
};

class PlayerTimetableCatalog {
  public:
    void invalidate() noexcept {
        valid_ = false;
    }
    bool update(const std::vector<PassengerStopRouteState>& routes,
                const std::vector<openbus::map::MapAiTimetableCourse>& courses,
                const openbus::config::HofData& hof);

    std::vector<PlayerTimetableCatalogRoute> routes;
    std::vector<PlayerTimetableCatalogLine> lines;

  private:
    bool valid_ = false;
};

struct PlayerTimetableSelection {
    std::size_t passengerRouteIndex = 0;
    std::size_t courseIndex = 0;
    std::size_t courseTripIndex = 0;
    std::size_t firstStopIndex = 0;
    bool driveAsAdditionalBus = false;
};

struct PlayerTimetableState {
    PlayerTimetableSelection selection;
    std::size_t nextStopIndex = 0;
    std::string lineName;
    bool stopAfterCurrentTrip = false;
};

struct PlayerTimetableStopVisitLatch {
    std::size_t stopIndex = 0;
    std::array<double, 2> position{};
};

// Returns the visited stop only after the bus leaves its arrival-radius latch.
std::optional<std::size_t>
releasePlayerTimetableStopVisit(std::optional<PlayerTimetableStopVisitLatch>& latch,
                                std::size_t nextStopIndex, const std::array<double, 3>& busPosition,
                                double releaseRadiusMeters);

class PlayerTimetableController {
  public:
    std::optional<PlayerTimetableState> state;

    const openbus::map::MapAiTimetableCourseTrip*
    select(std::optional<PlayerTimetableSelection> selection,
           const std::vector<PassengerStopRouteState>& routes,
           const std::vector<openbus::map::MapAiTimetableCourse>& courses);

    const openbus::map::MapAiTimetableCourseTrip*
    advance(const std::vector<PassengerStopRouteState>& routes,
            const std::vector<openbus::map::MapAiTimetableCourse>& courses,
            const openbus::config::HofData* hof = nullptr);
};

} // namespace openbus::app
