#include "map/traffic/MapRailConsistRuntime.h"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace openbus::map {
namespace {

void validateConsistMotion(const MapRailConsistMotion& motion) {
    if (motion.unitDistancesBehindLeadMeters.empty() ||
        motion.unitDistancesBehindLeadMeters.front() != 0.0 ||
        !std::isfinite(motion.wheelTravelDistanceMeters) ||
        motion.wheelTravelDistanceMeters < 0.0) {
        throw std::invalid_argument("Rail consist motion state is invalid");
    }
    double previousDistance = -1.0;
    for (double distance : motion.unitDistancesBehindLeadMeters) {
        if (!std::isfinite(distance) || distance < 0.0 || distance < previousDistance) {
            throw std::invalid_argument("Rail consist unit spacing is invalid");
        }
        previousDistance = distance;
    }
}

double wrapUnitDistance(double distanceMeters, double routeLengthMeters) {
    double wrappedDistance = std::fmod(distanceMeters, routeLengthMeters);
    if (wrappedDistance < 0.0) {
        wrappedDistance += routeLengthMeters;
    }
    const double seamTolerance = std::max(1.0, routeLengthMeters) * 1.0e-12;
    return wrappedDistance < seamTolerance || routeLengthMeters - wrappedDistance < seamTolerance
               ? 0.0
               : wrappedDistance;
}

} // namespace

MapRailConsistMotion makeMapRailConsistMotion(MapTrafficRoute route,
                                              const std::vector<double>& unitLengthsMeters,
                                              double spacingGapMeters,
                                              double maximumSpeedMetersPerSecond,
                                              double accelerationMetersPerSecondSquared,
                                              double serviceBrakeMetersPerSecondSquared) {
    if (unitLengthsMeters.empty() || !std::isfinite(spacingGapMeters) || spacingGapMeters < 0.0) {
        throw std::invalid_argument("Rail consist layout is empty or invalid");
    }

    MapRailConsistMotion motion;
    motion.unitDistancesBehindLeadMeters.reserve(unitLengthsMeters.size());
    motion.unitDistancesBehindLeadMeters.push_back(0.0);
    for (std::size_t index = 0; index < unitLengthsMeters.size(); ++index) {
        const double length = unitLengthsMeters[index];
        if (!std::isfinite(length) || length <= 0.0) {
            throw std::invalid_argument("Rail consist unit length is invalid");
        }
        if (index == 0) {
            continue;
        }
        const double previousLength = unitLengthsMeters[index - 1];
        const double distanceBehindLead = motion.unitDistancesBehindLeadMeters.back() +
                                          previousLength * 0.5 + spacingGapMeters + length * 0.5;
        if (!std::isfinite(distanceBehindLead)) {
            throw std::invalid_argument("Rail consist span is invalid");
        }
        motion.unitDistancesBehindLeadMeters.push_back(distanceBehindLead);
    }

    const double leadHalfLength = unitLengthsMeters.front() * 0.5;
    const double consistSpan = motion.unitDistancesBehindLeadMeters.back() + leadHalfLength +
                               unitLengthsMeters.back() * 0.5;
    if (!std::isfinite(consistSpan) || route.totalLength <= consistSpan) {
        throw std::invalid_argument("Rail route is too short for the consist");
    }

    const double endpointMargin = route.closed ? 0.0 : leadHalfLength;
    motion.leadMotion = makeMapRailVehicleMotion(
        std::move(route), maximumSpeedMetersPerSecond, accelerationMetersPerSecondSquared,
        serviceBrakeMetersPerSecondSquared, endpointMargin);
    motion.leadMotion.distanceMeters = consistSpan - leadHalfLength;
    validateConsistMotion(motion);
    return motion;
}

void advanceMapRailConsistMotion(MapRailConsistMotion& motion, MapRailVehicleControl control,
                                 double elapsedSeconds) {
    validateConsistMotion(motion);
    motion.wheelTravelDistanceMeters +=
        advanceMapRailVehicleMotion(motion.leadMotion, control, elapsedSeconds);
    if (!std::isfinite(motion.wheelTravelDistanceMeters)) {
        throw std::overflow_error("Rail consist wheel travel distance overflowed");
    }
}

std::optional<MapTrafficPose> sampleMapRailConsistUnitMotion(const MapRailConsistMotion& motion,
                                                             std::size_t unitIndex) {
    validateConsistMotion(motion);
    if (unitIndex >= motion.unitDistancesBehindLeadMeters.size()) {
        throw std::out_of_range("Rail consist unit index is out of range");
    }
    if (!sampleMapRailVehicleMotion(motion.leadMotion)) {
        return std::nullopt;
    }

    double unitDistance =
        motion.leadMotion.distanceMeters - motion.unitDistancesBehindLeadMeters[unitIndex];
    if (motion.leadMotion.route.closed) {
        unitDistance = wrapUnitDistance(unitDistance, motion.leadMotion.route.totalLength);
    } else if (unitDistance < 0.0 || unitDistance > motion.leadMotion.route.totalLength) {
        return std::nullopt;
    }
    return sampleMapTrafficRoute(motion.leadMotion.route, unitDistance, 0.0);
}

} // namespace openbus::map
