#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::trafficInputError;

bool mapTrafficPlayerTripMatchesScheduledRoute(std::string_view playerTimetableKey,
                                               std::string_view scheduledTimetableKey,
                                               bool driveAsAdditionalBus) noexcept {
    return !driveAsAdditionalBus && !playerTimetableKey.empty() &&
           playerTimetableKey == scheduledTimetableKey;
}

double mapTrafficHourAtElapsedSeconds(double startHour, double elapsedSeconds) {
    if (!std::isfinite(startHour) || !std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Map traffic clock requires a finite start hour and elapsed time",
                              "startHour=", startHour, "elapsedSeconds=", elapsedSeconds));
    }
    constexpr double hoursPerDay = 24.0;
    const double elapsedHours = std::fmod(elapsedSeconds / 3600.0, hoursPerDay);
    const double hour = std::fmod(std::fmod(startHour, hoursPerDay) + elapsedHours, hoursPerDay);
    return hour < 0.0 ? hour + hoursPerDay : hour;
}

int mapTrafficWeekdayMaskAtElapsedSeconds(int startWeekday, double startHour,
                                          double elapsedSeconds) {
    if (startWeekday < 0 || startWeekday > 6 || !std::isfinite(startHour) || startHour < 0.0 ||
        startHour >= 24.0 || !std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Map AI weekday clock is invalid", "startWeekday=", startWeekday,
                              "startHour=", startHour, "elapsedSeconds=", elapsedSeconds));
    }
    constexpr double secondsPerDay = 86400.0;
    int elapsedDays = static_cast<int>(std::fmod(std::floor(elapsedSeconds / secondsPerDay), 7.0));
    if (std::fmod(elapsedSeconds, secondsPerDay) >= secondsPerDay - startHour * 3600.0) {
        ++elapsedDays;
    }
    const int weekday = (startWeekday + elapsedDays) % 7;
    if (weekday == 0) {
        return 4;
    }
    return weekday == 6 ? 2 : 1;
}

double mapTrafficNextDepartureElapsedSeconds(double startHour, double elapsedSeconds,
                                             double departureMinutes) {
    if (!std::isfinite(startHour) || startHour < 0.0 || startHour >= 24.0 ||
        !std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::isfinite(departureMinutes) || departureMinutes < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Timetable departure clock inputs are invalid", "startHour=", startHour,
            "elapsedSeconds=", elapsedSeconds, "departureMinutes=", departureMinutes));
    }
    constexpr double secondsPerDay = 24.0 * 60.0 * 60.0;
    const double startSeconds = startHour * 60.0 * 60.0;
    const double currentSeconds = startSeconds + elapsedSeconds;
    const double dailyDepartureSeconds = std::fmod(departureMinutes * 60.0, secondsPerDay);
    double nextDepartureSeconds =
        std::floor(currentSeconds / secondsPerDay) * secondsPerDay + dailyDepartureSeconds;
    if (nextDepartureSeconds + 1.0e-9 < currentSeconds) {
        nextDepartureSeconds += secondsPerDay;
    }
    return std::max(0.0, nextDepartureSeconds - startSeconds);
}

std::size_t mapTrafficNextDepartureIndex(double startHour, double elapsedSeconds,
                                         const std::vector<double>& departureMinutes) {
    if (departureMinutes.empty()) {
        throw std::invalid_argument(trafficInputError("Timetable departure list cannot be empty",
                                                      "departureCount=", departureMinutes.size()));
    }
    std::size_t nextIndex = 0;
    double nextElapsedSeconds =
        mapTrafficNextDepartureElapsedSeconds(startHour, elapsedSeconds, departureMinutes.front());
    for (std::size_t index = 1; index < departureMinutes.size(); ++index) {
        const double candidateElapsedSeconds = mapTrafficNextDepartureElapsedSeconds(
            startHour, elapsedSeconds, departureMinutes[index]);
        if (candidateElapsedSeconds < nextElapsedSeconds) {
            nextIndex = index;
            nextElapsedSeconds = candidateElapsedSeconds;
        }
    }
    return nextIndex;
}

bool mapTrafficScheduledDepartureDue(double elapsedSeconds, double departureElapsedSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::isfinite(departureElapsedSeconds) || departureElapsedSeconds < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Scheduled departure comparison inputs are invalid", "elapsedSeconds=", elapsedSeconds,
            "departureElapsedSeconds=", departureElapsedSeconds));
    }
    return elapsedSeconds + 1.0e-9 >= departureElapsedSeconds;
}

std::vector<std::vector<double>>
mapTrafficPartitionScheduledDepartures(const std::vector<double>& departureMinutes,
                                       std::size_t partitionCount) {
    if (departureMinutes.empty() || partitionCount == 0 ||
        partitionCount > departureMinutes.size() ||
        std::any_of(departureMinutes.begin(), departureMinutes.end(),
                    [](double minute) { return !std::isfinite(minute) || minute < 0.0; })) {
        const auto invalidDeparture =
            std::find_if(departureMinutes.begin(), departureMinutes.end(),
                         [](double minute) { return !std::isfinite(minute) || minute < 0.0; });
        const std::size_t invalidIndex =
            static_cast<std::size_t>(invalidDeparture - departureMinutes.begin());
        throw std::invalid_argument(trafficInputError(
            "Timetable departure partition is invalid", "departureCount=", departureMinutes.size(),
            "partitionCount=", partitionCount, "invalidDepartureIndex=",
            invalidDeparture == departureMinutes.end() ? (std::numeric_limits<std::size_t>::max)()
                                                       : invalidIndex,
            "invalidDepartureMinutes=",
            invalidDeparture == departureMinutes.end() ? 0.0 : *invalidDeparture));
    }
    std::vector<std::vector<double>> partitions(partitionCount);
    for (std::size_t index = 0; index < departureMinutes.size(); ++index) {
        partitions[index % partitionCount].push_back(departureMinutes[index]);
    }
    return partitions;
}

std::vector<std::size_t>
mapTrafficAllocateScheduledBuses(const std::vector<std::size_t>& departureCounts,
                                 std::size_t busPoolLimit) {
    return mapTrafficAllocateScheduledBuses(
        departureCounts, std::vector<int>(departureCounts.size(), 1), busPoolLimit);
}

std::vector<std::size_t>
mapTrafficAllocateScheduledBuses(const std::vector<std::size_t>& departureCounts,
                                 const std::vector<int>& routePriorities,
                                 std::size_t busPoolLimit) {
    if (departureCounts.size() != routePriorities.size()) {
        throw std::invalid_argument(trafficInputError(
            "Scheduled bus route priorities are not aligned with departure counts",
            "departureCounts=", departureCounts.size(),
            "routePriorities=", routePriorities.size()));
    }
    if (std::any_of(routePriorities.begin(), routePriorities.end(),
                    [](int priority) { return priority < 0 || priority > 255; })) {
        throw std::invalid_argument(trafficInputError(
            "Scheduled bus route priority is outside the supported range", "priorityRange=0..255"));
    }

    std::vector<std::size_t> busesPerRoute(departureCounts.size(), 0);
    std::vector<std::size_t> routeOrder;
    routeOrder.reserve(departureCounts.size());
    for (std::size_t routeIndex = 0; routeIndex < departureCounts.size(); ++routeIndex) {
        routeOrder.push_back(routeIndex);
    }
    std::stable_sort(routeOrder.begin(), routeOrder.end(),
                     [&](std::size_t left, std::size_t right) {
                         return routePriorities[left] < routePriorities[right];
                     });

    std::size_t allocatedBuses = 0;
    for (const std::size_t routeIndex : routeOrder) {
        if (allocatedBuses >= busPoolLimit) {
            break;
        }
        if (departureCounts[routeIndex] == 0) {
            continue;
        }
        busesPerRoute[routeIndex] = 1;
        ++allocatedBuses;
    }
    while (allocatedBuses < busPoolLimit) {
        std::size_t bestRoute = departureCounts.size();
        double bestDepartureLoad = 0.0;
        for (const std::size_t routeIndex : routeOrder) {
            if (busesPerRoute[routeIndex] >= departureCounts[routeIndex]) {
                continue;
            }
            const double departureLoad = static_cast<double>(departureCounts[routeIndex]) /
                                         static_cast<double>(busesPerRoute[routeIndex] + 1);
            if (departureLoad > bestDepartureLoad) {
                bestDepartureLoad = departureLoad;
                bestRoute = routeIndex;
            }
        }
        if (bestRoute == departureCounts.size()) {
            break;
        }
        ++busesPerRoute[bestRoute];
        ++allocatedBuses;
    }
    return busesPerRoute;
}

std::vector<std::size_t>
mapTrafficScheduledDepartureIndices(const std::vector<int>& departurePriorities,
                                    int maximumPriority) {
    if (maximumPriority < 0 || maximumPriority > 255) {
        throw std::invalid_argument(
            trafficInputError("Scheduled AI priority limit is outside the supported range",
                              "maximumPriority=", maximumPriority, "priorityRange=0..255"));
    }
    if (std::any_of(departurePriorities.begin(), departurePriorities.end(),
                    [](int priority) { return priority < 0 || priority > 255; })) {
        throw std::invalid_argument(trafficInputError(
            "Scheduled departure priority is outside the supported range", "priorityRange=0..255"));
    }

    std::vector<std::size_t> indices;
    for (std::size_t index = 0; index < departurePriorities.size(); ++index) {
        const int priority = departurePriorities[index];
        if (priority != 0 && priority <= maximumPriority) {
            indices.push_back(index);
        }
    }
    return indices;
}

} // namespace openbus::map
