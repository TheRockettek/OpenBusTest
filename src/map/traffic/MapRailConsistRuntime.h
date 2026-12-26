#pragma once

#include "map/traffic/MapRailVehicleRuntime.h"

#include <vector>

namespace openbus::map {

struct MapRailConsistMotion {
    MapRailVehicleMotion leadMotion;
    std::vector<double> unitDistancesBehindLeadMeters;
    double wheelTravelDistanceMeters = 0.0;
};

// Builds a fixed-spacing OpenBus consist; spacing is not native coupling behavior.
MapRailConsistMotion makeMapRailConsistMotion(MapTrafficRoute route,
                                              const std::vector<double>& unitLengthsMeters,
                                              double spacingGapMeters,
                                              double maximumSpeedMetersPerSecond,
                                              double accelerationMetersPerSecondSquared,
                                              double serviceBrakeMetersPerSecondSquared);

// Advances the lead and accumulates actual distance for shared wheel animation.
void advanceMapRailConsistMotion(MapRailConsistMotion& motion, MapRailVehicleControl control,
                                 double elapsedSeconds);

// Samples one unit in authored consist order, wrapping its distance on closed routes.
std::optional<MapTrafficPose> sampleMapRailConsistUnitMotion(const MapRailConsistMotion& motion,
                                                             std::size_t unitIndex);

} // namespace openbus::map
