#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::map {
using detail::trafficInputError;

using detail::mapTrafficCurveSpeedLimitFromCurvature;
using detail::mapTrafficRouteCurvatureAt;

double mapTrafficCurveSpeedLimit(const MapTrafficRoute& route, double distanceMeters,
                                 double cruiseSpeedMetersPerSecond, double minimumTurnRadiusMeters,
                                 double vehicleLengthMeters) {
    if (!std::isfinite(distanceMeters) || !std::isfinite(cruiseSpeedMetersPerSecond) ||
        cruiseSpeedMetersPerSecond < 0.0 || !std::isfinite(minimumTurnRadiusMeters) ||
        minimumTurnRadiusMeters < 0.0 || !std::isfinite(vehicleLengthMeters) ||
        vehicleLengthMeters <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic curve speed inputs are invalid", "distanceMeters=", distanceMeters,
            "cruiseSpeedMetersPerSecond=", cruiseSpeedMetersPerSecond, "minimumTurnRadiusMeters=",
            minimumTurnRadiusMeters, "vehicleLengthMeters=", vehicleLengthMeters));
    }
    return mapTrafficCurveSpeedLimitFromCurvature(mapTrafficRouteCurvatureAt(route, distanceMeters),
                                                  cruiseSpeedMetersPerSecond, vehicleLengthMeters);
}

} // namespace openbus::map
