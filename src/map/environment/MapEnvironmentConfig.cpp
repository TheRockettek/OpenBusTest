#include "map/MapConfigLoaderInternal.h"

#include "config/ConfigurationParser.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <stdexcept>
#include <string_view>

namespace openbus::map::detail {
namespace {

bool isEnvironmentSectionHeader(const std::string& value) {
    return value.size() > 2 && value.front() == '[' && value.back() == ']';
}

} // namespace

std::chrono::year_month_day parseChronoDate(std::string_view value,
                                            const std::filesystem::path& configPath) {
    int date = 0;
    if (value.size() != 8 ||
        !std::all_of(value.begin(), value.end(),
                     [](unsigned char character) { return std::isdigit(character) != 0; }) ||
        !parseInteger(std::string(value), date)) {
        throw std::runtime_error("Invalid Chrono date in " + pathToUtf8(configPath) +
                                 "; expected YYYYMMDD");
    }
    const int year = date / 10000;
    const unsigned month = static_cast<unsigned>((date / 100) % 100);
    const unsigned day = static_cast<unsigned>(date % 100);
    const std::chrono::year_month_day parsed{std::chrono::year{year}, std::chrono::month{month},
                                             std::chrono::day{day}};
    if (!parsed.ok()) {
        throw std::runtime_error("Invalid Chrono calendar date in " + pathToUtf8(configPath));
    }
    return parsed;
}

void recordMapEnvironmentStartDate(MapDefinition& definition, const std::string& value,
                                   const std::filesystem::path& configPath, std::size_t line) {
    try {
        static_cast<void>(parseChronoDate(value, configPath));
    } catch (const std::exception&) {
        definition.diagnostics.warning(line, "startdate",
                                       "invalid environment date; expected a valid YYYYMMDD date");
        return;
    }
    if (!definition.environment.startDate.empty()) {
        if (definition.environment.startDate != value) {
            definition.diagnostics.warning(
                line, "startdate",
                "duplicate environment start date ignored; the first valid date is retained");
        }
        return;
    }
    int startDate = 0;
    if (!parseInteger(value, startDate)) {
        definition.diagnostics.warning(line, "startdate",
                                       "invalid environment date; expected a valid YYYYMMDD date");
        return;
    }
    definition.environment.startDate = value;
    definition.environment.startDateYyyyMmDd = startDate;
}

void loadMapEnvironmentConfigFile(MapDefinition& definition,
                                  const std::filesystem::path& configPath) {
    if (!std::filesystem::is_regular_file(configPath)) {
        return;
    }
    const std::string format = pathToUtf8(configPath.filename());
    const std::vector<std::string> lines = splitLines(decodeText(configPath));
    std::size_t cursor = 0;
    const auto readEnvironmentField = [&](const std::string& section) {
        while (cursor < lines.size() && trim(lines[cursor]).empty()) {
            ++cursor;
        }
        if (cursor >= lines.size() || isEnvironmentSectionHeader(trim(lines[cursor]))) {
            throw std::runtime_error("Truncated [" + section + "] record in " +
                                     pathToUtf8(configPath));
        }
        return trim(lines[cursor++]);
    };
    while (cursor < lines.size()) {
        const std::size_t sectionLine = cursor;
        const std::string section = trim(lines[cursor++]);
        if (!isEnvironmentSectionHeader(section)) {
            continue;
        }
        const std::string keyword = section.substr(1, section.size() - 2);
        if (section == "[sky_textures]" || section == "[cloudtype]" || section == "[startdate]") {
            openbus::config::logConfigurationTagStatus(
                format, configPath, sectionLine + 1, keyword,
                section == "[startdate]" || section == "[sky_textures]"
                    ? openbus::config::ConfigurationTagStatus::Active
                    : openbus::config::ConfigurationTagStatus::Ignored,
                section == "[startdate]"
                    ? "valid environment start date initializes the startup calendar"
                : section == "[sky_textures]"
                    ? "map-local sky textures are retained as a fallback behind the root "
                      "OMSI sky configuration"
                    : "cloud assets are retained but are not rendered by the runtime");
        } else {
            openbus::config::logConfigurationTagStatus(
                format, configPath, sectionLine + 1, keyword,
                openbus::config::ConfigurationTagStatus::Unknown,
                "unknown environment configuration section");
            definition.diagnostics.warning(sectionLine + 1, keyword,
                                           "environment configuration section is not implemented");
            MapOpaqueSection opaqueSection;
            opaqueSection.keyword = keyword;
            opaqueSection.sectionLine = sectionLine + 1;
            opaqueSection.sourcePath = configPath;
            while (cursor < lines.size() && !isEnvironmentSectionHeader(trim(lines[cursor]))) {
                opaqueSection.payloadLines.push_back(lines[cursor++]);
            }
            definition.environment.unsupportedSections.push_back(std::move(opaqueSection));
            continue;
        }

        if (section == "[sky_textures]") {
            while (cursor < lines.size() && !isEnvironmentSectionHeader(trim(lines[cursor]))) {
                std::string texturePath = trim(lines[cursor++]);
                if (!texturePath.empty()) {
                    definition.environment.skyTexturePaths.push_back(std::move(texturePath));
                }
            }
        } else if (section == "[cloudtype]") {
            MapCloudTypeDefinition cloudType;
            cloudType.name = readEnvironmentField("cloudtype");
            cloudType.texturePath = readEnvironmentField("cloudtype");
            cloudType.distanceScale = readEnvironmentField("cloudtype");
            cloudType.classification = readEnvironmentField("cloudtype");
            definition.environment.cloudTypes.push_back(std::move(cloudType));
        } else {
            recordMapEnvironmentStartDate(definition, readEnvironmentField("startdate"), configPath,
                                          sectionLine + 1);
        }
    }
}

} // namespace openbus::map::detail
