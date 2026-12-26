#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"
#include "map/traffic/geometry/MapTrafficFootprintsInternal.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::map {
using detail::trafficInputError;

bool canSpawnMapTrafficEntry(const MapTrafficActor& actor, bool entryHidden,
                             const std::vector<MapTrafficObstacle>& obstacles) {
    return entryHidden && mapTrafficActorHasClearance(actor, 0.0, obstacles, 2.0);
}

bool mapTrafficRouteEndReadyForUnload(const MapTrafficActor& actor) {
    if (!std::isfinite(actor.distanceMeters) || actor.distanceMeters < 0.0 ||
        !std::isfinite(actor.route.totalLength) || actor.route.totalLength < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic route-end state is invalid", "distanceMeters=", actor.distanceMeters,
            "routeTotalLength=", actor.route.totalLength, "closed=", actor.route.closed,
            "hasLoopStart=", actor.route.loopStartDistance.has_value(),
            "loopStart=", actor.route.loopStartDistance.value_or(0.0)));
    }
    return !actor.route.closed && !actor.route.loopStartDistance &&
           actor.distanceMeters >= actor.route.totalLength;
}

bool mapTrafficEntryHiddenFromCamera(const std::array<double, 3>& position, double radiusMeters,
                                     const std::array<double, 3>& cameraPosition,
                                     const std::array<double, 16>& viewProjection,
                                     double minimumDistanceMeters) {
    if (!std::isfinite(radiusMeters) || radiusMeters < 0.0 ||
        !std::isfinite(minimumDistanceMeters) || minimumDistanceMeters < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic entry visibility inputs are invalid", "radiusMeters=", radiusMeters,
            "minimumDistanceMeters=", minimumDistanceMeters, "positionX=", position[0],
            "positionY=", position[1], "positionZ=", position[2], "cameraX=", cameraPosition[0],
            "cameraY=", cameraPosition[1], "cameraZ=", cameraPosition[2]));
    }
    if (std::hypot(position[0] - cameraPosition[0], position[1] - cameraPosition[1]) <=
        minimumDistanceMeters + radiusMeters) {
        return false;
    }
    const auto row = [&](int index) {
        return std::array<double, 4>{viewProjection[index], viewProjection[index + 4],
                                     viewProjection[index + 8], viewProjection[index + 12]};
    };
    const auto w = row(3);
    for (int axis = 0; axis < 3; ++axis) {
        const auto r = row(axis);
        for (const double sign : {1.0, -1.0}) {
            const std::array<double, 4> plane = {w[0] + sign * r[0], w[1] + sign * r[1],
                                                 w[2] + sign * r[2], w[3] + sign * r[3]};
            const double length = std::hypot(plane[0], plane[1], plane[2]);
            const double distance =
                plane[0] * position[0] + plane[1] * position[1] + plane[2] * position[2] + plane[3];
            if (distance < -radiusMeters * length) {
                return true;
            }
        }
    }
    return false;
}

bool mapTrafficEntryHiddenFromCameras(const std::array<double, 3>& position, double radiusMeters,
                                      const MapTrafficCameraView& mainCamera,
                                      const std::vector<MapTrafficCameraView>& additionalCameras,
                                      double minimumDistanceMeters) {
    const auto hiddenFromCamera = [&](const MapTrafficCameraView& camera) {
        return mapTrafficEntryHiddenFromCamera(position, radiusMeters, camera.position,
                                               camera.viewProjection, minimumDistanceMeters);
    };
    return hiddenFromCamera(mainCamera) &&
           std::all_of(additionalCameras.begin(), additionalCameras.end(), hiddenFromCamera);
}

} // namespace openbus::map
