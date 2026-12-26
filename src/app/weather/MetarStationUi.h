#pragma once

#include "core/WeatherSelection.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace openbus {

struct MetarStationPicker {
    std::array<char, 128> search{};
    std::array<char, 32> code{};
    std::optional<std::size_t> selected;
    // Auto preselects the nearest station to autoLocation; any user pick or typed ICAO switches to
    // manual until "Use nearest station" is pressed. Auto never fetches weather by itself.
    bool manual = false;
    std::optional<GeoCoordinate> autoLocation;
    std::string autoLocationSource;
    std::optional<double> autoDistanceKilometres;
};

// Applies the Auto default for the given list; returns true when the selection changed.
bool applyMetarAutoDefault(MetarStationPicker& picker, const std::vector<MetarStation>& stations);

void drawMetarStationPicker(MetarStationPicker& picker, const std::vector<MetarStation>& stations);
void remapMetarStationSelection(MetarStationPicker& picker,
                                const std::vector<MetarStation>& previous,
                                const std::vector<MetarStation>& updated);

} // namespace openbus
