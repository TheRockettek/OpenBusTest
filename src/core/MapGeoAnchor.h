#pragma once

#include "core/WeatherSelection.h"

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace openbus {

// Explicit geographic anchor for a map. OMSI global.cfg files carry no latitude/longitude and
// tile [worldcoordinates] use an unverified projection, so OpenBus only trusts explicit sources:
// OPENBUS_MAP_LATITUDE/OPENBUS_MAP_LONGITUDE, then an `openbus_geo.cfg` sidecar in the map folder.
struct MapGeoAnchor {
    GeoCoordinate coordinate;
    std::string source;
};

inline constexpr const char* mapGeoAnchorFileName = "openbus_geo.cfg";

// Parses `latitude = 52.52` / `longitude = 13.40` lines ('#' or ';' start comments; OMSI-style
// `[latitude]` followed by a value line is also accepted). Throws std::invalid_argument for
// malformed, incomplete or out-of-range data.
GeoCoordinate parseMapGeoAnchor(std::string_view text);

// Returns nullopt when no explicit anchor exists. Throws when a present anchor is invalid.
std::optional<MapGeoAnchor> resolveMapGeoAnchor(const std::filesystem::path& mapDirectory);

} // namespace openbus
