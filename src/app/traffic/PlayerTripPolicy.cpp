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
    for (const PlayerTripPolicyTarget& target : targets) {
        ScheduledBusState& bus = target.bus.get();
        if (!bus.scheduledTripActive && matches(bus) &&
            matchesDeparture(bus, bus.nextScheduledDepartureIndex) &&
            bus.nextScheduledDepartureElapsedSeconds < selectedTime) {
            selectedTarget = &target;
            selectedTime = bus.nextScheduledDepartureElapsedSeconds;
        }
    }
    if (selectedTarget != nullptr) {
        selectedTarget->bus.get().suppressedDeparture = ScheduledDepartureSuppression{
            selectedTarget->bus.get().nextScheduledDepartureIndex, selectedTime};
        ++selectedTarget->generation.get();
    }
}

} // namespace openbus::app
