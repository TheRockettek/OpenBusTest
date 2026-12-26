#include "map/MapConfigLoader.h"

#include "config/ConfigurationParser.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"

#include <algorithm>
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

std::optional<MapAiTimetableStationPosition>
mapAiTimetableStationPosition(const MapAiTimetableRoute& route,
                              const MapAiTimetableRoute::Station& station) {
    if (station.trackEntryIndex < 0 || route.trackEntries.empty()) {
        return std::nullopt;
    }
    const std::size_t trackEntryIndex = static_cast<std::size_t>(station.trackEntryIndex);
    if (trackEntryIndex >= route.trackEntries.size()) {
        return std::nullopt;
    }
    if (station.positionOnTrackEntryMeters) {
        const double offsetMeters = *station.positionOnTrackEntryMeters;
        const double trackEntryLength = route.trackEntries[trackEntryIndex].lengthMeters;
        if (!std::isfinite(offsetMeters) || offsetMeters < 0.0 ||
            !std::isfinite(trackEntryLength) || offsetMeters > trackEntryLength) {
            return std::nullopt;
        }
        return MapAiTimetableStationPosition{trackEntryIndex, offsetMeters};
    }
    return MapAiTimetableStationPosition{trackEntryIndex, 0.0};
}

std::optional<std::size_t>
mapAiTimetableNextCourseTripIndex(const MapAiTimetableCourse& course, std::size_t currentTripIndex,
                                  std::span<const std::string> availableTimetableKeys) {
    if (currentTripIndex >= course.trips.size()) {
        return std::nullopt;
    }
    for (std::size_t tripIndex = currentTripIndex + 1; tripIndex < course.trips.size();
         ++tripIndex) {
        const auto& trip = course.trips[tripIndex];
        if (std::ranges::find(availableTimetableKeys, trip.timetableKey) !=
            availableTimetableKeys.end()) {
            return tripIndex;
        }
    }
    return std::nullopt;
}

std::vector<MapAiPassengerStopCall>
mapAiPassengerStopCalls(const MapAiTrafficData& traffic, const MapAiPassengerTimetable& timetable) {
    std::vector<MapAiPassengerStopCall> calls;
    calls.reserve(timetable.stationIds.size());
    for (std::size_t stationIndex = 0; stationIndex < timetable.stationIds.size(); ++stationIndex) {
        MapAiPassengerStopCall call;
        call.stationId = timetable.stationIds[stationIndex];
        std::optional<std::size_t> matchingStop;
        bool duplicateStop = false;
        for (std::size_t stopIndex = 0; stopIndex < traffic.busStops.size(); ++stopIndex) {
            if (traffic.busStops[stopIndex].id != call.stationId) {
                continue;
            }
            if (matchingStop) {
                duplicateStop = true;
                break;
            }
            matchingStop = stopIndex;
        }
        if (!duplicateStop) {
            call.busStopIndex = matchingStop;
        }
        if (stationIndex + 1 < timetable.stationIds.size()) {
            std::optional<std::size_t> matchingLink;
            bool ambiguousLink = false;
            for (std::size_t linkIndex = 0; linkIndex < traffic.stationLinks.size(); ++linkIndex) {
                const MapAiStationLink& link = traffic.stationLinks[linkIndex];
                if (link.fromStopId != call.stationId ||
                    link.toStopId != timetable.stationIds[stationIndex + 1]) {
                    continue;
                }
                if (matchingLink) {
                    if (traffic.stationLinks[*matchingLink].entries != link.entries) {
                        ambiguousLink = true;
                        break;
                    }
                    continue;
                }
                matchingLink = linkIndex;
            }
            if (!ambiguousLink) {
                call.outgoingStationLinkIndex = matchingLink;
            }
        }
        calls.push_back(call);
    }
    return calls;
}

bool mapAiPassengerTimetableHasResolvedLinks(const MapAiTrafficData& traffic,
                                             const MapAiPassengerTimetable& timetable) {
    if (timetable.stationIds.empty()) {
        return false;
    }
    const std::vector<MapAiPassengerStopCall> calls = mapAiPassengerStopCalls(traffic, timetable);
    return std::all_of(
               calls.begin(), calls.end(),
               [](const MapAiPassengerStopCall& call) { return call.busStopIndex.has_value(); }) &&
           std::all_of(calls.begin(), calls.end() - 1, [](const MapAiPassengerStopCall& call) {
               return call.outgoingStationLinkIndex.has_value();
           });
}

std::vector<MapAiRoadVehicle> mapAiRoadVehicles(const MapAiTrafficData& traffic) {
    std::vector<MapAiRoadVehicle> vehicles;
    std::unordered_set<std::string> seen;
    for (std::size_t groupIndex = 0; groupIndex < traffic.vehicleGroups.size(); ++groupIndex) {
        const MapAiVehicleGroup& group = traffic.vehicleGroups[groupIndex];
        std::size_t unscheduledGroupIndex = groupIndex;
        bool groupIsConfigured = false;
        for (std::size_t index = 0; index < traffic.unscheduledVehicleGroupNames.size(); ++index) {
            if (canonicalAiRoadGroupName(traffic.unscheduledVehicleGroupNames[index]) ==
                canonicalAiRoadGroupName(group.name)) {
                unscheduledGroupIndex = index;
                groupIsConfigured = true;
                break;
            }
        }
        if (!groupIsConfigured && (!traffic.unscheduledVehicleGroupNames.empty() ||
                                   !isLegacySupportedRoadAiGroup(group.name))) {
            continue;
        }
        for (const MapAiVehicleEntry& vehicle : group.vehicles) {
            const std::string extension =
                lowerAscii(std::filesystem::path(vehicle.assetPath).extension().string());
            if (extension != ".ovh" && extension != ".bus") {
                continue;
            }
            const std::string key =
                lowerAscii(vehicle.assetPath) + "\n" + std::to_string(unscheduledGroupIndex);
            if (seen.insert(key).second) {
                vehicles.push_back({vehicle.assetPath, unscheduledGroupIndex, unscheduledGroupIndex,
                                    lowerAscii(group.name) == "trucks" ? 3 : 0,
                                    canonicalAiRoadGroupName(group.name), 1.0});
            }
        }
    }
    return vehicles;
}

namespace {

const MapAiTrafficDensityGroup* findAiTrafficDensityGroup(const MapAiTrafficData& traffic,
                                                          std::string_view groupName) {
    const std::string normalized = canonicalAiRoadGroupName(std::string(groupName));
    const auto found = std::find_if(traffic.unscheduledTrafficDensityGroups.begin(),
                                    traffic.unscheduledTrafficDensityGroups.end(),
                                    [&](const MapAiTrafficDensityGroup& group) {
                                        return canonicalAiRoadGroupName(group.name) == normalized;
                                    });
    return found == traffic.unscheduledTrafficDensityGroups.end() ? nullptr : &*found;
}

double aiTrafficGroupDensityAtHour(const MapAiTrafficDensityGroup& group, double hour,
                                   int dayOfWeekMask) {
    for (const MapAiTrafficDensitySchedule& schedule : group.schedules) {
        if (schedule.dayOfWeekMask != 0 && (schedule.dayOfWeekMask & dayOfWeekMask) == 0) {
            continue;
        }
        if (schedule.points.empty()) {
            continue;
        }
        const std::optional<double> density = mapTrafficDensityAtHour(schedule.points, hour);
        return density.has_value() ? group.factor * std::max(0.0, *density) : 0.0;
    }
    return 0.0;
}

} // namespace

std::vector<MapAiRoadVehicle> mapAiRoadVehicles(const MapAiTrafficData& traffic, double hour,
                                                int dayOfWeekMask) {
    if (!std::isfinite(hour) || hour < 0.0 || hour > 24.0 || dayOfWeekMask < 0) {
        throw std::invalid_argument("AI traffic group density lookup inputs are invalid");
    }
    std::vector<MapAiRoadVehicle> vehicles = mapAiRoadVehicles(traffic);
    if (!traffic.hasUnscheduledTrafficDensityFile) {
        return vehicles;
    }

    std::unordered_map<std::string, std::size_t> entriesPerGroup;
    std::unordered_map<std::string, double> densityPerGroup;
    for (const MapAiRoadVehicle& vehicle : vehicles) {
        ++entriesPerGroup[vehicle.groupName];
        const MapAiTrafficDensityGroup* group =
            findAiTrafficDensityGroup(traffic, vehicle.groupName);
        densityPerGroup.emplace(
            vehicle.groupName,
            group == nullptr ? 0.0 : aiTrafficGroupDensityAtHour(*group, hour, dayOfWeekMask));
    }
    for (MapAiRoadVehicle& vehicle : vehicles) {
        const double density = densityPerGroup.at(vehicle.groupName);
        const std::size_t entryCount = entriesPerGroup.at(vehicle.groupName);
        vehicle.selectionWeight = entryCount == 0 ? 0.0 : density / static_cast<double>(entryCount);
    }
    return vehicles;
}

std::vector<MapAiRoadVehicle> mapAiRoadVehiclesForPool(const MapAiTrafficData& traffic) {
    std::vector<MapAiRoadVehicle> vehicles = mapAiRoadVehicles(traffic);
    if (!traffic.hasUnscheduledTrafficDensityFile) {
        return vehicles;
    }

    std::vector<double> candidateHours{0.0, 24.0};
    for (const MapAiTrafficDensityGroup& group : traffic.unscheduledTrafficDensityGroups) {
        for (const MapAiTrafficDensitySchedule& schedule : group.schedules) {
            for (const MapTrafficDensityPoint& point : schedule.points) {
                candidateHours.push_back(point.hour);
            }
        }
    }
    std::sort(candidateHours.begin(), candidateHours.end());
    candidateHours.erase(std::unique(candidateHours.begin(), candidateHours.end()),
                         candidateHours.end());

    std::unordered_map<std::string, std::size_t> entriesPerGroup;
    std::unordered_map<std::string, double> maximumDensityPerGroup;
    for (const MapAiRoadVehicle& vehicle : vehicles) {
        ++entriesPerGroup[vehicle.groupName];
        maximumDensityPerGroup.emplace(vehicle.groupName, 0.0);
    }
    for (const int dayOfWeekMask : {1, 2, 4}) {
        for (const double hour : candidateHours) {
            const std::vector<MapAiRoadVehicle> scheduledVehicles =
                mapAiRoadVehicles(traffic, hour, dayOfWeekMask);
            for (const MapAiRoadVehicle& vehicle : scheduledVehicles) {
                maximumDensityPerGroup[vehicle.groupName] =
                    std::max(maximumDensityPerGroup[vehicle.groupName],
                             vehicle.selectionWeight *
                                 static_cast<double>(entriesPerGroup[vehicle.groupName]));
            }
        }
    }
    for (MapAiRoadVehicle& vehicle : vehicles) {
        const std::size_t entryCount = entriesPerGroup.at(vehicle.groupName);
        vehicle.selectionWeight = entryCount == 0 ? 0.0
                                                  : maximumDensityPerGroup.at(vehicle.groupName) /
                                                        static_cast<double>(entryCount);
    }
    return vehicles;
}

std::optional<std::size_t> selectMapAiRoadVehicle(const std::vector<MapAiRoadVehicle>& vehicles,
                                                  std::size_t selectionSeed) {
    long double totalWeight = 0.0L;
    for (const MapAiRoadVehicle& vehicle : vehicles) {
        if (!std::isfinite(vehicle.selectionWeight) || vehicle.selectionWeight < 0.0) {
            throw std::invalid_argument("AI road vehicle selection weight is invalid");
        }
        totalWeight += static_cast<long double>(vehicle.selectionWeight);
    }
    if (totalWeight <= 0.0L) {
        return std::nullopt;
    }

    std::uint64_t random = static_cast<std::uint64_t>(selectionSeed) + 0x9e3779b97f4a7c15ULL;
    random = (random ^ (random >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    random = (random ^ (random >> 27U)) * 0x94d049bb133111ebULL;
    random ^= random >> 31U;
    const long double unit =
        (static_cast<long double>(random) + 0.5L) /
        (static_cast<long double>(std::numeric_limits<std::uint64_t>::max()) + 1.0L);
    const long double target = unit * totalWeight;
    long double cumulativeWeight = 0.0L;
    for (std::size_t index = 0; index < vehicles.size(); ++index) {
        cumulativeWeight += static_cast<long double>(vehicles[index].selectionWeight);
        if (target < cumulativeWeight) {
            return index;
        }
    }
    return std::nullopt;
}

std::optional<std::size_t>
selectMapAiRoadVehicleForPopulation(const std::vector<MapAiRoadVehicle>& vehicles,
                                    std::size_t populationOrdinal) {
    std::vector<std::size_t> eligibleVehicles;
    eligibleVehicles.reserve(vehicles.size());
    std::optional<double> commonWeight;
    bool hasEqualWeights = true;
    for (std::size_t index = 0; index < vehicles.size(); ++index) {
        const double weight = vehicles[index].selectionWeight;
        if (!std::isfinite(weight) || weight < 0.0) {
            throw std::invalid_argument("AI road vehicle selection weight is invalid");
        }
        if (weight <= 0.0) {
            continue;
        }
        eligibleVehicles.push_back(index);
        if (!commonWeight.has_value()) {
            commonWeight = weight;
        } else if (weight != *commonWeight) {
            hasEqualWeights = false;
        }
    }
    if (eligibleVehicles.empty()) {
        return std::nullopt;
    }
    if (!hasEqualWeights) {
        return selectMapAiRoadVehicle(vehicles, populationOrdinal);
    }
    return eligibleVehicles[populationOrdinal % eligibleVehicles.size()];
}

std::vector<MapAiRoadTrafficGroupPopulation>
mapAiRoadTrafficPopulationByGroup(const MapAiTrafficData& traffic, std::size_t populationCount,
                                  double hour, int dayOfWeekMask) {
    const std::vector<MapAiRoadVehicle> vehicles = mapAiRoadVehicles(traffic, hour, dayOfWeekMask);
    std::unordered_map<std::size_t, long double> weightByGroup;
    long double totalWeight = 0.0L;
    for (const MapAiRoadVehicle& vehicle : vehicles) {
        if (!std::isfinite(vehicle.selectionWeight) || vehicle.selectionWeight < 0.0) {
            throw std::invalid_argument("AI road vehicle selection weight is invalid");
        }
        weightByGroup[vehicle.groupIndex] += static_cast<long double>(vehicle.selectionWeight);
        totalWeight += static_cast<long double>(vehicle.selectionWeight);
    }
    if (populationCount == 0 || totalWeight <= 0.0L) {
        return {};
    }

    struct GroupRemainder {
        std::size_t groupIndex = 0;
        long double remainder = 0.0L;
    };
    std::vector<MapAiRoadTrafficGroupPopulation> populations;
    std::vector<GroupRemainder> remainders;
    populations.reserve(weightByGroup.size());
    remainders.reserve(weightByGroup.size());
    std::size_t assignedCount = 0;
    for (const auto& [groupIndex, weight] : weightByGroup) {
        if (weight <= 0.0L) {
            continue;
        }
        const long double exactCount =
            static_cast<long double>(populationCount) * weight / totalWeight;
        const std::size_t groupCount = static_cast<std::size_t>(std::floor(exactCount));
        populations.push_back({groupIndex, groupCount});
        remainders.push_back({groupIndex, exactCount - groupCount});
        assignedCount += groupCount;
    }
    std::sort(populations.begin(), populations.end(),
              [](const MapAiRoadTrafficGroupPopulation& left,
                 const MapAiRoadTrafficGroupPopulation& right) {
                  return left.groupIndex < right.groupIndex;
              });
    std::sort(remainders.begin(), remainders.end(),
              [](const GroupRemainder& left, const GroupRemainder& right) {
                  if (left.remainder != right.remainder) {
                      return left.remainder > right.remainder;
                  }
                  return left.groupIndex < right.groupIndex;
              });
    for (std::size_t index = 0; assignedCount < populationCount && index < remainders.size();
         ++index) {
        const auto population =
            std::find_if(populations.begin(), populations.end(),
                         [&](const MapAiRoadTrafficGroupPopulation& candidate) {
                             return candidate.groupIndex == remainders[index].groupIndex;
                         });
        ++population->populationCount;
        ++assignedCount;
    }
    return populations;
}

std::vector<MapAiRoadTrafficGroupPopulation>
mapAiMaximumRoadTrafficPoolByGroup(const MapAiTrafficData& traffic,
                                   const std::vector<MapAiRoadVehicle>& vehicles,
                                   std::size_t basePopulation, double densityMultiplier) {
    if (!std::isfinite(densityMultiplier) || densityMultiplier < 0.0) {
        throw std::invalid_argument("AI road traffic pool density multiplier is invalid");
    }
    if (!traffic.hasUnscheduledTrafficDensityFile || basePopulation == 0 ||
        densityMultiplier == 0.0) {
        return {};
    }

    std::vector<double> candidateHours{0.0, 24.0};
    for (const MapAiTrafficDensityGroup& group : traffic.unscheduledTrafficDensityGroups) {
        for (const MapAiTrafficDensitySchedule& schedule : group.schedules) {
            for (const MapTrafficDensityPoint& point : schedule.points) {
                candidateHours.push_back(point.hour);
            }
        }
    }
    std::sort(candidateHours.begin(), candidateHours.end());
    candidateHours.erase(std::unique(candidateHours.begin(), candidateHours.end()),
                         candidateHours.end());

    std::unordered_set<std::string> countedGroups;
    long double totalGroupFactors = 0.0L;
    for (const MapAiRoadVehicle& vehicle : vehicles) {
        if (!countedGroups.insert(vehicle.groupName).second) {
            continue;
        }
        const MapAiTrafficDensityGroup* group =
            findAiTrafficDensityGroup(traffic, vehicle.groupName);
        if (group != nullptr) {
            totalGroupFactors += static_cast<long double>(group->factor);
        }
    }
    if (totalGroupFactors <= 0.0L) {
        return {};
    }

    // Bound each group's maximum across curve knots, including rounding between knots.
    std::unordered_map<std::size_t, std::size_t> maximumByGroup;
    std::unordered_map<std::size_t, long double> maximumExpectedByGroup;
    for (const int dayOfWeekMask : {1, 2, 4}) {
        for (const double hour : candidateHours) {
            const double density =
                mapAiRoadTrafficDensityAtHour(traffic, vehicles, hour, dayOfWeekMask).value_or(0.0);
            const std::size_t targetPopulation =
                mapTrafficPopulationForDensity(basePopulation, density * densityMultiplier);
            for (const MapAiRoadTrafficGroupPopulation& population :
                 mapAiRoadTrafficPopulationByGroup(traffic, targetPopulation, hour,
                                                   dayOfWeekMask)) {
                maximumByGroup[population.groupIndex] =
                    std::max(maximumByGroup[population.groupIndex], population.populationCount);
            }

            std::unordered_map<std::size_t, long double> groupWeightByIndex;
            long double totalWeight = 0.0L;
            for (const MapAiRoadVehicle& vehicle :
                 mapAiRoadVehicles(traffic, hour, dayOfWeekMask)) {
                const long double weight = static_cast<long double>(vehicle.selectionWeight);
                groupWeightByIndex[vehicle.groupIndex] += weight;
                totalWeight += weight;
            }
            if (totalWeight <= 0.0L) {
                continue;
            }
            for (const auto& [groupIndex, groupWeight] : groupWeightByIndex) {
                if (groupWeight <= 0.0L) {
                    continue;
                }
                maximumExpectedByGroup[groupIndex] =
                    std::max(maximumExpectedByGroup[groupIndex],
                             static_cast<long double>(basePopulation) * densityMultiplier *
                                 groupWeight / totalGroupFactors);
            }
        }
    }

    for (const auto& expectedMaximum : maximumExpectedByGroup) {
        maximumByGroup.try_emplace(expectedMaximum.first, 0);
    }

    std::vector<MapAiRoadTrafficGroupPopulation> pool;
    pool.reserve(maximumByGroup.size());
    for (const auto& [groupIndex, sampledMaximum] : maximumByGroup) {
        const long double densityBound = std::ceil(maximumExpectedByGroup[groupIndex] + 0.5L);
        if (!std::isfinite(densityBound) ||
            densityBound >= std::ldexp(1.0L, std::numeric_limits<std::size_t>::digits)) {
            throw std::overflow_error("AI road traffic pool exceeds the supported integer range");
        }
        const std::size_t boundedMaximum = static_cast<std::size_t>(densityBound);
        const std::size_t populationCount = std::max(sampledMaximum, boundedMaximum);
        if (populationCount == 0) {
            continue;
        }
        pool.push_back({groupIndex, populationCount});
    }
    std::sort(pool.begin(), pool.end(),
              [](const MapAiRoadTrafficGroupPopulation& left,
                 const MapAiRoadTrafficGroupPopulation& right) {
                  return left.groupIndex < right.groupIndex;
              });
    return pool;
}

std::optional<double> mapAiRoadTrafficDensityAtHour(const MapAiTrafficData& traffic,
                                                    const std::vector<MapAiRoadVehicle>& vehicles,
                                                    double hour, int dayOfWeekMask) {
    if (!traffic.hasUnscheduledTrafficDensityFile) {
        return std::nullopt;
    }
    if (!std::isfinite(hour) || hour < 0.0 || hour > 24.0 || dayOfWeekMask < 0) {
        throw std::invalid_argument("AI traffic group density lookup inputs are invalid");
    }
    std::unordered_set<std::string> countedGroups;
    long double totalFactors = 0.0L;
    long double totalDensity = 0.0L;
    for (const MapAiRoadVehicle& vehicle : vehicles) {
        if (!countedGroups.insert(vehicle.groupName).second) {
            continue;
        }
        const MapAiTrafficDensityGroup* group =
            findAiTrafficDensityGroup(traffic, vehicle.groupName);
        if (group == nullptr) {
            continue;
        }
        totalFactors += static_cast<long double>(group->factor);
        totalDensity +=
            static_cast<long double>(aiTrafficGroupDensityAtHour(*group, hour, dayOfWeekMask));
    }
    if (totalFactors <= 0.0L) {
        return 0.0;
    }
    const long double averageDensity = totalDensity / totalFactors;
    return static_cast<double>(std::clamp(averageDensity, 0.0L, 2.0L));
}

int mapAiTrafficDensityDayClassMaskAtElapsedSeconds(const MapAiTrafficData& traffic, int startYear,
                                                    int startMonth, int startDay, double startHour,
                                                    double elapsedSeconds) {
    const std::chrono::year_month_day startDate{
        std::chrono::year{startYear}, std::chrono::month{static_cast<unsigned>(startMonth)},
        std::chrono::day{static_cast<unsigned>(startDay)}};
    if (!startDate.ok() || !std::isfinite(startHour) || startHour < 0.0 || startHour > 24.0 ||
        !std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0) {
        throw std::invalid_argument("AI traffic density calendar inputs are invalid");
    }

    const double secondsFromMidnight = startHour * 3600.0 + elapsedSeconds;
    if (!std::isfinite(secondsFromMidnight)) {
        throw std::out_of_range("AI traffic density calendar elapsed time is out of range");
    }
    const double elapsedDaysValue = std::floor(secondsFromMidnight / 86400.0);
    const std::chrono::sys_days startDays{startDate};
    const std::chrono::sys_days maximumDays{std::chrono::year{32767} / std::chrono::month{12} /
                                            std::chrono::day{31}};
    if (elapsedDaysValue > static_cast<double>((maximumDays - startDays).count())) {
        throw std::out_of_range("AI traffic density calendar date is out of range");
    }
    const auto elapsedDays =
        std::chrono::days{static_cast<std::chrono::days::rep>(elapsedDaysValue)};
    const std::chrono::sys_days currentDays = startDays + elapsedDays;
    const std::chrono::year_month_day currentDate{currentDays};
    const int currentDateCode = static_cast<int>(currentDate.year()) * 10000 +
                                static_cast<int>(static_cast<unsigned>(currentDate.month())) * 100 +
                                static_cast<int>(static_cast<unsigned>(currentDate.day()));
    const bool isHoliday = std::any_of(traffic.holidayDates.begin(), traffic.holidayDates.end(),
                                       [currentDateCode](const MapAiTrafficHolidayDate& holiday) {
                                           return holiday.dateCode == currentDateCode;
                                       });
    if (isHoliday) {
        return 4;
    }

    const unsigned weekday = std::chrono::weekday{currentDays}.c_encoding();
    if (weekday == 0) {
        return 4;
    }
    return weekday == 6 ? 2 : 1;
}

std::optional<double>
mapAiMaximumRoadTrafficDensity(const MapAiTrafficData& traffic,
                               const std::vector<MapAiRoadVehicle>& vehicles) {
    if (!traffic.hasUnscheduledTrafficDensityFile) {
        return std::nullopt;
    }
    std::vector<double> candidateHours{0.0, 24.0};
    for (const MapAiTrafficDensityGroup& group : traffic.unscheduledTrafficDensityGroups) {
        for (const MapAiTrafficDensitySchedule& schedule : group.schedules) {
            for (const MapTrafficDensityPoint& point : schedule.points) {
                candidateHours.push_back(point.hour);
            }
        }
    }
    std::sort(candidateHours.begin(), candidateHours.end());
    candidateHours.erase(std::unique(candidateHours.begin(), candidateHours.end()),
                         candidateHours.end());

    double maximumDensity = 0.0;
    for (const int dayOfWeekMask : {1, 2, 4}) {
        for (const double hour : candidateHours) {
            maximumDensity =
                std::max(maximumDensity,
                         mapAiRoadTrafficDensityAtHour(traffic, vehicles, hour, dayOfWeekMask)
                             .value_or(0.0));
        }
    }
    return maximumDensity;
}

std::vector<std::string> mapAiRoadVehicleAssetPaths(const MapAiTrafficData& traffic) {
    std::vector<std::string> paths;
    std::unordered_set<std::string> seen;
    for (const MapAiRoadVehicle& vehicle : mapAiRoadVehicles(traffic)) {
        if (seen.insert(lowerAscii(vehicle.assetPath)).second) {
            paths.push_back(vehicle.assetPath);
        }
    }
    return paths;
}

std::vector<std::string> mapAiBusAssetPaths(const MapAiTrafficData& traffic) {
    std::vector<std::string> paths;
    std::unordered_set<std::string> seen;
    for (const MapAiBusTypeDefinition& busType : traffic.busTypes) {
        if (lowerAscii(std::filesystem::path(busType.assetPath).extension().string()) != ".bus") {
            continue;
        }
        if (seen.insert(lowerAscii(busType.assetPath)).second) {
            paths.push_back(busType.assetPath);
        }
    }
    return paths;
}

std::size_t selectMapSpawnPoint(const MapDefinition& map, std::string_view selector) {
    if (map.entryPoints.empty()) {
        throw std::runtime_error("Map has no [entrypoints]");
    }
    const std::string requested = trim(selector);
    if (requested.empty()) {
        return 0;
    }

    int index = 0;
    if (!parseInteger(requested, index) || index < 0 ||
        static_cast<std::size_t>(index) >= map.entryPoints.size()) {
        throw std::runtime_error("Map spawn index is outside the [entrypoints] list: " + requested);
    }
    return static_cast<std::size_t>(index);
}

std::size_t selectMapEntryPoint(const MapDefinition& map, std::string_view selector) {
    if (map.entryPoints.empty()) {
        throw std::runtime_error("Map has no [entrypoints]");
    }
    const std::string requested = trim(selector);
    if (requested.empty()) {
        return 0;
    }

    int index = 0;
    if (parseInteger(requested, index)) {
        if (index < 0 || static_cast<std::size_t>(index) >= map.entryPoints.size()) {
            throw std::runtime_error("Map entrypoint index is outside the [entrypoints] list: " +
                                     requested);
        }
        return static_cast<std::size_t>(index);
    }

    const auto equalsIgnoringAsciiCase = [](std::string_view left, std::string_view right) {
        if (left.size() != right.size()) {
            return false;
        }
        for (std::size_t position = 0; position < left.size(); ++position) {
            const auto leftChar = static_cast<unsigned char>(left[position]);
            const auto rightChar = static_cast<unsigned char>(right[position]);
            if (std::tolower(leftChar) != std::tolower(rightChar)) {
                return false;
            }
        }
        return true;
    };
    for (std::size_t candidate = 0; candidate < map.entryPoints.size(); ++candidate) {
        if (equalsIgnoringAsciiCase(map.entryPoints[candidate].name, requested)) {
            return candidate;
        }
    }
    throw std::runtime_error("No map entrypoint matches [" + requested + "]");
}

} // namespace openbus::map
