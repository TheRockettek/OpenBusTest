#include "app/traffic/PlayerTripPolicy.h"

#include <limits>

namespace openbus::app {

void clearPlayerTripPolicy(std::span<const PlayerTripPolicyTarget> targets) {
    for (const PlayerTripPolicyTarget& target : targets) {
        ScheduledBusState& bus = target.bus.get();
        if (bus.suppressedDeparture) {
            bus.suppressedDeparture.reset();
            ++target.generation.get();
        }
    }
}

void applyPlayerTripPolicy(std::span<const PlayerTripPolicyTarget> targets,
                           const openbus::map::MapAiTimetableCourseTrip& trip, bool additionalBus) {
    if (additionalBus) {
        return;
    }
    const auto matches = [&](const ScheduledBusState& bus) {
        return openbus::map::mapTrafficPlayerTripMatchesScheduledRoute(
            trip.timetableKey, bus.timetableKey, additionalBus);
    };
    const auto matchesDeparture = [&](const ScheduledBusState& bus, std::size_t index) {
        return index < bus.scheduledDepartureMinutes.size() &&
               index < bus.scheduledDepartureProfileIndices.size() &&
               bus.scheduledDepartureMinutes[index] == trip.departureMinutes &&
               bus.scheduledDepartureProfileIndices[index] == trip.profileIndex;
    };
    for (const PlayerTripPolicyTarget& target : targets) {
        ScheduledBusState& bus = target.bus.get();
        if (bus.scheduledTripActive && matches(bus) &&
            matchesDeparture(bus, bus.activeTimetableDepartureIndex)) {
            if (!bus.scheduledServiceCancelled) {
                bus.scheduledServiceCancelled = true;
                ++target.generation.get();
            }
            return;
        }
    }
    const PlayerTripPolicyTarget* selectedTarget = nullptr;
    double selectedTime = std::numeric_limits<double>::infinity();
    std::size_t selectedIndex = 0;
    for (const PlayerTripPolicyTarget& target : targets) {
        ScheduledBusState& bus = target.bus.get();
        if (!matches(bus) ||
            bus.nextScheduledDepartureIndex >= bus.scheduledDepartureMinutes.size()) {
            continue;
        }
        const double nextMinutes = bus.scheduledDepartureMinutes[bus.nextScheduledDepartureIndex];
        for (std::size_t index = 0; index < bus.scheduledDepartureMinutes.size(); ++index) {
            if (!matchesDeparture(bus, index)) {
                continue;
            }
            const double minutesUntilDeparture =
                scheduledDepartureMinutesAfter(nextMinutes, bus.scheduledDepartureMinutes[index]);
            if (minutesUntilDeparture < 0.0) {
                continue;
            }
            const double departureTime =
                bus.nextScheduledDepartureElapsedSeconds + minutesUntilDeparture * 60.0;
            if (departureTime < selectedTime) {
                selectedTarget = &target;
                selectedTime = departureTime;
                selectedIndex = index;
            }
        }
    }
    if (selectedTarget != nullptr) {
        selectedTarget->bus.get().suppressedDeparture =
            ScheduledDepartureSuppression{selectedIndex, selectedTime};
        ++selectedTarget->generation.get();
    }
}

} // namespace openbus::app
