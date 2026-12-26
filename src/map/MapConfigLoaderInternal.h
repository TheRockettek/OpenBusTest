#pragma once

#include "map/MapConfigLoader.h"

#include <cstddef>
#include <chrono>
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
MapHumanModelList parseHumanModelListFile(const std::filesystem::path& path);
std::chrono::year_month_day parseChronoDate(std::string_view value,
                                            const std::filesystem::path& configPath);
void recordMapEnvironmentStartDate(MapDefinition& definition, const std::string& value,
                                   const std::filesystem::path& configPath, std::size_t line);
void loadMapEnvironmentConfigFile(MapDefinition& definition,
                                  const std::filesystem::path& configPath);
MapGroundTextureSidecarsByTile discoverGroundTextureSidecars(
    const std::filesystem::path& mapDirectory, std::error_code* discoveryError = nullptr,
    std::vector<MapGroundTextureSidecarIssue>* nonRegularSidecars = nullptr);

} // namespace openbus::map::detail

namespace openbus::map {

void applyMapChronoSelector(MapTileData& tile, const MapChronoSelector& selector,
                            const std::filesystem::path& path);

}
