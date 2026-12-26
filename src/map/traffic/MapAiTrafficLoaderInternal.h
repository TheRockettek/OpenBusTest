#pragma once

#include "map/MapConfigLoaderInternal.h"

namespace openbus::map::detail {

std::string canonicalAiRoadGroupName(std::string name);
bool isLegacySupportedRoadAiGroup(std::string_view name);
bool isSupportedRoadAiGroup(std::string_view name);
bool isSectionHeaderLine(const std::string& value);
bool isIgnoredAiListLine(const std::string& value);
bool hasExtension(const std::string& assetPath, std::string_view extension);

struct TimetableSource {
    std::filesystem::path directory;
    std::vector<std::string> deactivatedLines;
};

std::optional<std::string> parseAiVehicleAssetPath(const std::string& sourceLine,
                                                   bool allowOvh = true);
std::optional<std::string> parseAiTrainAssetPath(const std::string& sourceLine);
std::optional<int> parseAiBusTypeSection(const std::string& section);
MapAiVehicleGroup parseAiVehicleGroupSection(const std::vector<std::string>& lines,
                                             std::size_t& cursor,
                                             std::vector<std::string>* trainAssetPaths = nullptr);
void parseAiListFile(const std::filesystem::path& path, MapAiTrafficData& aiTraffic);
void parseUnscheduledVehicleGroups(const std::filesystem::path& path, MapAiTrafficData& aiTraffic);
void parseUnscheduledTrafficDensities(const std::filesystem::path& path,
                                      MapAiTrafficData& aiTraffic,
                                      ConfigurationDiagnostics& diagnostics);
void parseMapAiTrafficHolidays(const std::filesystem::path& path, MapAiTrafficData& aiTraffic,
                               ConfigurationDiagnostics& diagnostics);
void parseAiTimetableRoutes(const std::vector<TimetableSource>& sources,
                            MapAiTrafficData& aiTraffic, ConfigurationDiagnostics& diagnostics);
void parseDriverListFile(const std::filesystem::path& path, MapAiTrafficData& aiTraffic);
void parseHumanListFile(const std::filesystem::path& path, MapAiTrafficData& aiTraffic);

} // namespace openbus::map::detail
