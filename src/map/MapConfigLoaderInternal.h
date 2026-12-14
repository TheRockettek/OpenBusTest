#pragma once

#include "map/MapConfigLoader.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace openbus::map::detail {

std::filesystem::path pathFromUtf8(std::string_view value);
std::filesystem::path pathWithSuffix(const std::filesystem::path& path, std::string_view suffix);
std::string trim(std::string_view value);
void appendUtf8(std::string& output, std::uint32_t codepoint);
std::string decodeActiveCodePageText(const std::string& value, const std::filesystem::path& path);
std::string decodeText(const std::filesystem::path& path);
std::vector<std::string> splitLines(const std::string& text);
std::string readField(const std::vector<std::string>& lines, std::size_t& cursor,
                      const std::filesystem::path& path, const std::string& section);
bool parseInteger(const std::string& value, int& result);
std::optional<int> parseEditorObjectNumber(const std::string& label);
bool parseSize(const std::string& value, std::size_t& result);
int checkedIndexToInt(std::size_t index, std::string_view description);
bool parseReal(const std::string& value, double& result);
std::uint32_t readU32(const std::vector<unsigned char>& bytes, std::size_t offset);
std::string lowerAscii(std::string value);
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
MapHumanModelList parseHumanModelListFile(const std::filesystem::path& path);
void parseDriverListFile(const std::filesystem::path& path, MapAiTrafficData& aiTraffic);
void parseHumanListFile(const std::filesystem::path& path, MapAiTrafficData& aiTraffic);

} // namespace openbus::map::detail

namespace openbus::map {

void applyMapChronoSelector(MapTileData& tile, const MapChronoSelector& selector,
                            const std::filesystem::path& path);

}
