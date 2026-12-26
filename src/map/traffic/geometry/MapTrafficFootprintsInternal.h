#pragma once

#include "map/traffic/MapTrafficRuntimeInternal.h"

namespace openbus::map::detail {

struct ActorFootprintSet {
    std::array<MapTrafficObstacle, 2> values = {};
    std::size_t count = 0;
};

struct ActorLongitudinalExtents {
    double frontMeters = 0.0;
    double rearMeters = 0.0;
};

void validateFootprint(const MapTrafficObstacle& obstacle);
bool footprintsOverlapWithBroadPhase(const MapTrafficObstacle& first,
                                     const MapTrafficObstacle& second, double clearanceMeters);
bool footprintsOverlapWithDiameters(const MapTrafficObstacle& first,
                                    const MapTrafficObstacle& second, double clearanceMeters,
                                    double firstDiameter, double secondDiameter);
double footprintSeparation(const MapTrafficObstacle& a, const MapTrafficObstacle& b,
                           double clearance);
MapTrafficObstacle actorFootprint(const MapTrafficActor& actor, double distance);
MapTrafficObstacle articulatedRearFootprint(const MapTrafficActor& actor, double distance,
                                            const MapTrafficPose& frontPose);
double actorFootprintSearchDiameter(const MapTrafficActor& actor);
double actorRearExtentMeters(const MapTrafficActor& actor);
double actorMaximumWidthMeters(const MapTrafficActor& actor);
ActorFootprintSet actorFootprintsAt(const MapTrafficActor& actor, double distance);
ActorLongitudinalExtents actorLongitudinalExtents(const MapTrafficActor& actor,
                                                  double distanceMeters);
bool mapTrafficRouteSamplingCannotFail(const MapTrafficRoute& route, double lateralOffsetMeters);
double articulatedRearCenterRouteDistance(const MapTrafficActor& actor, double distanceMeters);

} // namespace openbus::map::detail
