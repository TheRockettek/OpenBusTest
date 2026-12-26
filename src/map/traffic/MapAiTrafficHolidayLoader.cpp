#include "map/traffic/MapAiTrafficLoaderInternal.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <string_view>

namespace openbus::map::detail {
namespace {

std::optional<std::string> readHolidayField(const std::vector<std::string>& lines,
                                            std::size_t& cursor) {
    while (cursor < lines.size()) {
        const std::string value = trim(lines[cursor]);
        if (value.empty() || isIgnoredAiListLine(value)) {
            ++cursor;
            continue;
        }
        if (isSectionHeaderLine(value)) {
            return std::nullopt;
        }
        ++cursor;
        return value;
    }
    return std::nullopt;
}

bool parseHolidayDateCode(std::string_view text, int& dateCode) {
    if (text.size() != 8 || !std::all_of(text.begin(), text.end(), [](unsigned char character) {
            return std::isdigit(character) != 0;
        })) {
        return false;
    }

    int parsedDateCode = 0;
    if (!parseInteger(std::string(text), parsedDateCode)) {
        return false;
    }
    const int year = parsedDateCode / 10000;
    const unsigned month = static_cast<unsigned>((parsedDateCode / 100) % 100);
    const unsigned day = static_cast<unsigned>(parsedDateCode % 100);
    if (!std::chrono::year_month_day{std::chrono::year{year}, std::chrono::month{month},
                                     std::chrono::day{day}}
             .ok()) {
        return false;
    }
    dateCode = parsedDateCode;
    return true;
}

} // namespace

void parseMapAiTrafficHolidays(const std::filesystem::path& path, MapAiTrafficData& aiTraffic,
                               ConfigurationDiagnostics& diagnostics) {
    const std::vector<std::string> lines = splitLines(decodeText(path));
    bool warnedAboutDateRanges = false;
    for (std::size_t cursor = 0; cursor < lines.size();) {
        const std::size_t sectionLine = cursor;
        const std::string section = lowerAscii(trim(lines[cursor++]));
        if (section == "[holiday]") {
            const auto dateText = readHolidayField(lines, cursor);
            const auto label = readHolidayField(lines, cursor);
            int dateCode = 0;
            if (!dateText.has_value() || !label.has_value() || label->empty() ||
                !parseHolidayDateCode(*dateText, dateCode)) {
                diagnostics.warning(sectionLine + 1, "holiday",
                                    "expected a valid YYYYMMDD date and non-empty label");
                continue;
            }
            const auto duplicate =
                std::find_if(aiTraffic.holidayDates.begin(), aiTraffic.holidayDates.end(),
                             [dateCode](const MapAiTrafficHolidayDate& holiday) {
                                 return holiday.dateCode == dateCode;
                             });
            if (duplicate == aiTraffic.holidayDates.end()) {
                aiTraffic.holidayDates.push_back({dateCode, *label});
            }
        } else if (section == "[holidays]") {
            const auto startText = readHolidayField(lines, cursor);
            const auto endText = readHolidayField(lines, cursor);
            const auto label = readHolidayField(lines, cursor);
            int startDateCode = 0;
            int endDateCode = 0;
            if (!startText.has_value() || !endText.has_value() || !label.has_value() ||
                label->empty() || !parseHolidayDateCode(*startText, startDateCode) ||
                !parseHolidayDateCode(*endText, endDateCode) || startDateCode > endDateCode) {
                diagnostics.warning(sectionLine + 1, "holidays",
                                    "expected a valid start date, end date, and non-empty label");
                continue;
            }
            if (!warnedAboutDateRanges) {
                diagnostics.warning(
                    sectionLine + 1, "holidays",
                    "date-range records are not applied to unscheduled traffic density because "
                    "their native density effect is unverified");
                warnedAboutDateRanges = true;
            }
        }
    }
}

} // namespace openbus::map::detail
