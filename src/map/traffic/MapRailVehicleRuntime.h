#pragma once

#include "map/traffic/MapTrafficRuntime.h"

namespace openbus::map {

struct MapRailVehicleControl {
    double throttle = 0.0;
    double brake = 0.0;
};

struct MapRailVehicleMotion {
    MapTrafficRoute route;
    double distanceMeters = 0.0;
    double speedMetersPerSecond = 0.0;
    double maximumSpeedMetersPerSecond = 0.0;
    double accelerationMetersPerSecondSquared = 0.0;
    double serviceBrakeMetersPerSecondSquared = 0.0;
    double endpointMarginMeters = 0.0;
    bool finished = false;
};

// Creates OpenBus route-following motion state; it does not model native OMSI train physics.
// On open routes, endpointMarginMeters limits travel to totalLength minus that margin.
MapRailVehicleMotion makeMapRailVehicleMotion(MapTrafficRoute route,
                                              double maximumSpeedMetersPerSecond,
                                              double accelerationMetersPerSecondSquared,
                                              double serviceBrakeMetersPerSecondSquared,
                                              double endpointMarginMeters = 0.0);

// Advances along the route and returns actual distance traveled in this step.
double advanceMapRailVehicleMotion(MapRailVehicleMotion& motion, MapRailVehicleControl control,
                                   double elapsedSeconds);

// Applies service braking when disabled, input is unavailable, or brake is pressed.
MapRailVehicleControl makeMapRailVehicleControl(bool drivingEnabled, bool inputAvailable,
                                                bool throttlePressed, bool brakePressed) noexcept;

std::optional<MapTrafficPose> sampleMapRailVehicleMotion(const MapRailVehicleMotion& motion);

} // namespace openbus::map
