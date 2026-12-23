#pragma once

#include "assets/ObjLoader.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace openbus::rendering {

// O3D vertices are right/up/forward; map geometry is east/north/up.
std::array<double, 3> convertO3DPositionToMapAxes(double x, double y, double z);
// O3D map-axis vertices are converted again by the vehicle renderer to its local frame.
std::array<double, 3> convertO3DMapPositionToVehicleAxes(double east, double north, double up);

class O3DLoader {
  public:
    static constexpr std::size_t vehicleCacheMaxSourceBytes = 8U * 1024 * 1024;
    static std::shared_ptr<ParsedObj> parse(const std::filesystem::path& path);
    // Parses an owned snapshot using the same validation as the path-based loader.
    static std::shared_ptr<ParsedObj> parseBytes(std::vector<std::uint8_t> data);
    // Restricts cache-miss parsing work; unsupported inputs must use the normal loader.
    static std::shared_ptr<ParsedObj> parseBytesForVehicleCache(std::vector<std::uint8_t> data,
                                                                std::string& diagnostic);

  private:
    static std::shared_ptr<ParsedObj> parseBytesImpl(std::vector<std::uint8_t> data,
                                                     std::string* cacheDiagnostic);
};

} // namespace openbus::rendering