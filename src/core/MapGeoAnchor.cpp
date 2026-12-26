#include "core/MapGeoAnchor.h"

#include "core/Environment.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace openbus {
namespace {

std::string trim(std::string_view value) {
    std::size_t first = 0;
    std::size_t last = value.size();
    while (first < last && std::isspace(static_cast<unsigned char>(value[first])))
        ++first;
    while (last > first && std::isspace(static_cast<unsigned char>(value[last - 1])))
        --last;
    return std::string(value.substr(first, last - first));
}

std::string lowercase(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

double parseCoordinate(const std::string& text, double limit, const char* name) {
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (text.empty() || end == text.c_str() || *end != '\0' || !std::isfinite(value) ||
        std::abs(value) > limit)
        throw std::invalid_argument(std::string("Map geo anchor has an invalid ") + name);
    return value;
}

} // namespace

GeoCoordinate parseMapGeoAnchor(std::string_view text) {
    if (text.size() >= 3 && static_cast<unsigned char>(text[0]) == 0xEF &&
        static_cast<unsigned char>(text[1]) == 0xBB && static_cast<unsigned char>(text[2]) == 0xBF)
        text.remove_prefix(3);
    std::optional<double> latitude;
    std::optional<double> longitude;
    std::string pendingKey;
    std::size_t start = 0;
    while (start <= text.size()) {
        const std::size_t end = std::min(text.find('\n', start), text.size());
        std::string line = trim(text.substr(start, end - start));
        start = end + 1;
        if (const auto comment = line.find_first_of("#;"); comment != std::string::npos)
            line = trim(line.substr(0, comment));
        if (line.empty())
            continue;
        std::string key;
        std::string value;
        if (line.front() == '[' && line.back() == ']') {
            pendingKey = lowercase(trim(std::string_view(line).substr(1, line.size() - 2)));
            continue;
        }
        if (const auto equals = line.find('='); equals != std::string::npos) {
            key = lowercase(trim(std::string_view(line).substr(0, equals)));
            value = trim(std::string_view(line).substr(equals + 1));
        } else if (!pendingKey.empty()) {
            key = pendingKey;
            value = line;
        } else {
            throw std::invalid_argument("Map geo anchor has an unrecognised line: " + line);
        }
        pendingKey.clear();
        if (key == "latitude" || key == "lat")
            latitude = parseCoordinate(value, 90.0, "latitude");
        else if (key == "longitude" || key == "lon" || key == "lng")
            longitude = parseCoordinate(value, 180.0, "longitude");
    }
    if (!latitude || !longitude)
        throw std::invalid_argument("Map geo anchor requires both latitude and longitude");
    return {*latitude, *longitude};
}

std::optional<MapGeoAnchor> resolveMapGeoAnchor(const std::filesystem::path& mapDirectory) {
    const std::string latitude = environmentValue("OPENBUS_MAP_LATITUDE");
    const std::string longitude = environmentValue("OPENBUS_MAP_LONGITUDE");
    if (!latitude.empty() || !longitude.empty()) {
        if (latitude.empty() || longitude.empty())
            throw std::invalid_argument(
                "OPENBUS_MAP_LATITUDE and OPENBUS_MAP_LONGITUDE must be set together");
        return MapGeoAnchor{{parseCoordinate(trim(latitude), 90.0, "latitude"),
                             parseCoordinate(trim(longitude), 180.0, "longitude")},
                            "environment"};
    }
    if (mapDirectory.empty())
        return std::nullopt;
    const auto path = mapDirectory / mapGeoAnchorFileName;
    std::error_code error;
    if (!std::filesystem::is_regular_file(path, error))
        return std::nullopt;
    std::ifstream file(path, std::ios::binary);
    if (!file)
        throw std::runtime_error("Could not read map geo anchor " + path.string());
    std::ostringstream contents;
    contents << file.rdbuf();
    return MapGeoAnchor{parseMapGeoAnchor(contents.str()), path.filename().string()};
}

} // namespace openbus
