#include "app/runtime/RenderLoopInternal.h"

#include "core/PerfTrace.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {

double mapTrafficRouteCurvatureAtRearAxle(const openbus::map::MapTrafficActor& actor,
                                          double distanceMeters, double lateralOffsetMeters,
                                          double wheelbaseMeters, double rearAxleOffsetMeters) {
    const auto& route = actor.route;
    const double sampleSpan = std::max(1.0, wheelbaseMeters);
    const double rearAxleDistance = distanceMeters + rearAxleOffsetMeters;
    double fromDistance = rearAxleDistance - sampleSpan * 0.5;
    double toDistance = rearAxleDistance + sampleSpan * 0.5;
    if (!route.closed && !route.loopStartDistance) {
        fromDistance = std::max(0.0, fromDistance);
        toDistance = std::min(route.totalLength, toDistance);
    }
    const double distanceSpan = toDistance - fromDistance;
    if (distanceSpan <= 1.0e-6) {
        return 0.0;
    }
    const double fromHeading =
        openbus::map::mapTrafficRouteTravelHeadingRadians(route, fromDistance, lateralOffsetMeters);
    const double toHeading =
        openbus::map::mapTrafficRouteTravelHeadingRadians(route, toDistance, lateralOffsetMeters);
    return std::remainder(toHeading - fromHeading, 2.0 * std::numbers::pi) / distanceSpan;
}

} // namespace

void RenderLoop::updateTrafficWheelAnimations() {
    TraceScope wheelTrace("traffic", "RenderLoop::updatePlayerVariables.trafficWheelAnimations");
    for (TrafficVehicleState& trafficVehicle : trafficFleet_.vehicles) {
        if (!trafficVehicle.populationEnabled || trafficVehicle.vehicle == nullptr) {
            continue;
        }
        const auto presentation = trafficVehicle.presentation.sample();
        trafficVehicle.vehicle->updateTrafficWheelAnimations(
            trafficVehicle.wheelTravelDistanceMeters,
            mapTrafficRouteCurvatureAtRearAxle(trafficVehicle.actor, presentation.distanceMeters,
                                               presentation.lateralOffsetMeters,
                                               trafficVehicle.vehicle->trafficWheelbaseMeters,
                                               trafficVehicle.actor.rearAxleOffsetMeters),
            trafficVehicle.actor.speedMetersPerSecond);
    }
    wheelTrace.finish();
}
