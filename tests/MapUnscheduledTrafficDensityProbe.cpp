#include "map/MapConfigLoader.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {

void require(bool condition, const char* description) {
    if (!condition) {
        throw std::runtime_error(description);
    }
}

void requireNear(double actual, double expected, const char* description) {
    if (std::abs(actual - expected) > 1.0e-9) {
        throw std::runtime_error(description);
    }
}

void writeUtf16Le(const std::filesystem::path& path, std::string_view text) {
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("could not create unscheduled density fixture");
    }
    output.put(static_cast<char>(0xff));
    output.put(static_cast<char>(0xfe));
    for (const unsigned char character : text) {
        output.put(static_cast<char>(character));
        output.put('\0');
    }
}

openbus::map::MapDefinition loadDensityFixture(const std::filesystem::path& root,
                                               std::string_view densityText) {
    writeUtf16Le(root / "unsched_trafficdens.txt", densityText);
    return openbus::map::loadMapDefinition(root);
}

double densityAt(const openbus::map::MapDefinition& map, int dayOfWeekMask) {
    openbus::map::MapAiRoadVehicle taxi;
    taxi.groupName = "Taxi";
    const auto density =
        openbus::map::mapAiRoadTrafficDensityAtHour(map.aiTraffic, {taxi}, 0.0, dayOfWeekMask);
    require(density.has_value(), "a parsed unscheduled-density file reports a density result");
    return *density;
}

void runInstalledMapProbe(const std::filesystem::path& mapDirectory) {
    const openbus::map::MapDefinition map = openbus::map::loadMapDefinition(mapDirectory);
    const auto group = std::find_if(map.aiTraffic.unscheduledTrafficDensityGroups.begin(),
                                    map.aiTraffic.unscheduledTrafficDensityGroups.end(),
                                    [](const openbus::map::MapAiTrafficDensityGroup& candidate) {
                                        return candidate.name == "Taxi";
                                    });
    require(group != map.aiTraffic.unscheduledTrafficDensityGroups.end() && group->factor > 0.0,
            "the installed map has a usable Taxi density group");

    const auto allDays =
        std::find_if(group->schedules.begin(), group->schedules.end(),
                     [](const openbus::map::MapAiTrafficDensitySchedule& schedule) {
                         return schedule.dayOfWeekMask == 0 && !schedule.points.empty();
                     });
    const auto saturday =
        std::find_if(group->schedules.begin(), group->schedules.end(),
                     [](const openbus::map::MapAiTrafficDensitySchedule& schedule) {
                         return schedule.dayOfWeekMask == 2 && !schedule.points.empty();
                     });
    require(allDays != group->schedules.end() && saturday != group->schedules.end() &&
                allDays < saturday,
            "the installed Taxi group has a populated all-days curve before its Saturday curve");

    openbus::map::MapAiRoadVehicle taxi;
    taxi.groupName = group->name;
    const double sampleHour = allDays->points.front().hour;
    const auto expected = openbus::map::mapTrafficDensityAtHour(allDays->points, sampleHour);
    const auto actual =
        openbus::map::mapAiRoadTrafficDensityAtHour(map.aiTraffic, {taxi}, sampleHour, 2);
    require(expected.has_value() && actual.has_value(),
            "the installed Taxi curves provide a Saturday density sample");
    requireNear(*actual, *expected,
                "the installed Taxi Saturday value follows the earlier all-days curve");
    std::cout << "Installed map Taxi Saturday density follows its first all-days curve at hour "
              << sampleHour << ": " << *actual << '\n';
}

void runInstalledHolidayProbe(const std::filesystem::path& mapDirectory) {
    const openbus::map::MapDefinition map = openbus::map::loadMapDefinition(mapDirectory);
    require(!map.aiTraffic.holidayDates.empty(),
            "the installed map has at least one exact-date holiday");

    const openbus::map::MapAiTrafficDensityGroup* selectedGroup = nullptr;
    const openbus::map::MapAiTrafficDensitySchedule* sundaySchedule = nullptr;
    for (const openbus::map::MapAiTrafficDensityGroup& group :
         map.aiTraffic.unscheduledTrafficDensityGroups) {
        if (group.factor <= 0.0) {
            continue;
        }
        const auto schedule = std::find_if(
            group.schedules.begin(), group.schedules.end(),
            [](const openbus::map::MapAiTrafficDensitySchedule& candidate) {
                return !candidate.points.empty() &&
                       (candidate.dayOfWeekMask == 0 || (candidate.dayOfWeekMask & 4) != 0);
            });
        if (schedule != group.schedules.end()) {
            selectedGroup = &group;
            sundaySchedule = &*schedule;
            break;
        }
    }
    require(selectedGroup != nullptr && sundaySchedule != nullptr,
            "the installed map has a populated Sunday density curve");

    const int holidayDateCode = map.aiTraffic.holidayDates.front().dateCode;
    const int year = holidayDateCode / 10000;
    const int month = (holidayDateCode / 100) % 100;
    const int day = holidayDateCode % 100;
    const int dayClassMask = openbus::map::mapAiTrafficDensityDayClassMaskAtElapsedSeconds(
        map.aiTraffic, year, month, day, 0.0, 0.0);
    require(dayClassMask == 4, "an installed exact-date holiday selects the Sunday class");

    openbus::map::MapAiRoadVehicle vehicle;
    vehicle.groupName = selectedGroup->name;
    const double sampleHour = sundaySchedule->points.front().hour;
    const auto expected = openbus::map::mapTrafficDensityAtHour(sundaySchedule->points, sampleHour);
    const auto actual = openbus::map::mapAiRoadTrafficDensityAtHour(map.aiTraffic, {vehicle},
                                                                    sampleHour, dayClassMask);
    require(expected.has_value() && actual.has_value(),
            "the installed Sunday curve provides a holiday density sample");
    requireNear(*actual, std::max(0.0, *expected),
                "the installed holiday density follows its Sunday curve");
    std::cout << "Installed map holiday " << holidayDateCode << " selects group '"
              << selectedGroup->name << "' Sunday density " << *actual << " at hour " << sampleHour
              << '\n';
}

void runProbe() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus-unscheduled-density-probe");
    struct DirectoryCleanup {
        std::filesystem::path path;
        ~DirectoryCleanup() {
            openbus::probe::removeProbeDirectory(path);
        }
    } cleanup{root};

    writeUtf16Le(root / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n");
    writeUtf16Le(root / "tile_0_0.map", "");

    const openbus::map::MapDefinition omittedMask =
        loadDensityFixture(root, "[group]\nTaxi\n1\n[trafficdensity]\n0\n0.5\n");
    require(omittedMask.aiTraffic.unscheduledTrafficDensityGroups.size() == 1 &&
                omittedMask.aiTraffic.unscheduledTrafficDensityGroups[0].schedules.empty(),
            "density points without a weekday-mask section do not create an all-days curve");
    requireNear(densityAt(omittedMask, 2), 0.0,
                "omitted weekday masks leave all density classes closed");

    const openbus::map::MapDefinition allDaysFirst =
        loadDensityFixture(root, "[group]\nTaxi\n1\n"
                                 "[set_day_of_week]\n0\n[trafficdensity]\n0\n0.25\n"
                                 "[set_day_of_week]\n2\n[trafficdensity]\n0\n0.75\n");
    const auto& allDaysSchedules =
        allDaysFirst.aiTraffic.unscheduledTrafficDensityGroups[0].schedules;
    require(allDaysSchedules.size() == 2 && allDaysSchedules[0].dayOfWeekMask == 0 &&
                allDaysSchedules[1].dayOfWeekMask == 2,
            "density mask records retain their authored order");
    requireNear(densityAt(allDaysFirst, 1), 0.25,
                "the first all-days curve populates the weekday class");
    requireNear(densityAt(allDaysFirst, 2), 0.25,
                "an earlier all-days curve wins over a later Saturday curve");
    requireNear(densityAt(allDaysFirst, 4), 0.25,
                "the first all-days curve populates the Sunday class");

    const openbus::map::MapDefinition classSpecificFirst =
        loadDensityFixture(root, "[group]\nTaxi\n1\n"
                                 "[set_day_of_week]\n1\n[trafficdensity]\n0\n0.3\n"
                                 "[set_day_of_week]\n3\n[trafficdensity]\n0\n0.7\n"
                                 "[set_day_of_week]\n4\n[trafficdensity]\n0\n0.5\n");
    requireNear(densityAt(classSpecificFirst, 1), 0.3,
                "the first curve that contributes to weekdays remains selected");
    requireNear(densityAt(classSpecificFirst, 2), 0.7,
                "a later overlapping mask can populate an unfilled Saturday class");
    requireNear(densityAt(classSpecificFirst, 4), 0.5,
                "a later Sunday curve populates the still-empty Sunday class");

    const openbus::map::MapDefinition emptyFirst =
        loadDensityFixture(root, "[group]\nTaxi\n1\n"
                                 "[set_day_of_week]\n0\n"
                                 "[set_day_of_week]\n2\n[trafficdensity]\n0\n0.8\n");
    requireNear(densityAt(emptyFirst, 2), 0.8,
                "an empty earlier curve does not prevent a later curve from filling Saturday");
    requireNear(densityAt(emptyFirst, 1), 0.0,
                "unpopulated classes remain empty when no curve contributes to them");

    const openbus::map::MapDefinition invalidFirst =
        loadDensityFixture(root, "[group]\nTaxi\n1\n"
                                 "[set_day_of_week]\n0\n"
                                 "[trafficdensity]\n12\n0.3\n[trafficdensity]\n0\n0.4\n"
                                 "[set_day_of_week]\n2\n[trafficdensity]\n0\n0.8\n");
    requireNear(densityAt(invalidFirst, 2), 0.0,
                "a populated but invalid earlier curve still blocks later class curves");

    writeUtf16Le(root / "Holidays.txt", "[holiday]\n20260105\nMonday holiday\n"
                                        "[holidays]\n20260106\n20260108\nRange-only holiday\n"
                                        "[holiday]\n20260230\nInvalid date\n");
    const openbus::map::MapDefinition holidaySchedule =
        loadDensityFixture(root, "[group]\nTaxi\n1\n"
                                 "[set_day_of_week]\n1\n[trafficdensity]\n0\n0.25\n"
                                 "[set_day_of_week]\n4\n[trafficdensity]\n0\n0.75\n");
    require(holidaySchedule.aiTraffic.holidayDates.size() == 1 &&
                holidaySchedule.aiTraffic.holidayDates.front().dateCode == 20260105,
            "only valid exact-date holiday records are retained");
    const int mondayHolidayMask = openbus::map::mapAiTrafficDensityDayClassMaskAtElapsedSeconds(
        holidaySchedule.aiTraffic, 2026, 1, 5, 8.0, 0.0);
    require(mondayHolidayMask == 4,
            "a weekday exact-date holiday selects the Sunday density class");
    requireNear(densityAt(holidaySchedule, mondayHolidayMask), 0.75,
                "an exact-date holiday uses the Sunday density curve");
    const int rangeOnlyDateMask = openbus::map::mapAiTrafficDensityDayClassMaskAtElapsedSeconds(
        holidaySchedule.aiTraffic, 2026, 1, 6, 8.0, 0.0);
    require(rangeOnlyDateMask == 1, "date-range holiday records do not change density classes");
    requireNear(densityAt(holidaySchedule, rangeOnlyDateMask), 0.25,
                "a date-range-only date keeps the normal weekday curve");
    require(openbus::map::mapAiTrafficDensityDayClassMaskAtElapsedSeconds(
                holidaySchedule.aiTraffic, 2026, 1, 4, 23.5, 1800.0) == 4,
            "date rollover into an exact-date holiday selects the Sunday class");
    require(openbus::map::mapAiTrafficDensityDayClassMaskAtElapsedSeconds(
                holidaySchedule.aiTraffic, 2026, 1, 5, 23.0, 3600.0) == 1,
            "the holiday override ends at the next calendar date");

    bool invalidDateRejected = false;
    try {
        static_cast<void>(openbus::map::mapAiTrafficDensityDayClassMaskAtElapsedSeconds(
            holidaySchedule.aiTraffic, 2026, 2, 30, 0.0, 0.0));
    } catch (const std::invalid_argument&) {
        invalidDateRejected = true;
    }
    require(invalidDateRejected, "invalid calendar dates are rejected");
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 1) {
            runProbe();
            std::cout << "Unscheduled traffic density probe passed.\n";
        } else if (argc == 3 && std::string_view(argv[1]) == "--map") {
            runInstalledMapProbe(std::filesystem::path(argv[2]));
        } else if (argc == 3 && std::string_view(argv[1]) == "--map-holidays") {
            runInstalledHolidayProbe(std::filesystem::path(argv[2]));
        } else {
            throw std::invalid_argument(
                "expected no arguments, --map <map-directory>, or --map-holidays <map-directory>");
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Unscheduled traffic density probe failed: " << error.what() << '\n';
        return 1;
    }
}
