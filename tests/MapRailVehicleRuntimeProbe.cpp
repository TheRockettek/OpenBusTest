#include "map/traffic/MapRailConsistRuntime.h"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void requireNear(double actual, double expected, const char* message) {
    if (std::abs(actual - expected) > 1.0e-6) {
        throw std::runtime_error(message);
    }
}

openbus::map::MapTrafficRoute straightRoute(double lengthMeters) {
    using namespace openbus::map;
    MapTrafficRouteSegment segment;
    segment.spline.placement.splineId = 1;
    segment.spline.placement.length = lengthMeters;
    segment.spline.placement.geometryValid = true;
    MapTrafficRoute route;
    route.segments.push_back(std::move(segment));
    route.cumulativeEndDistances.push_back(lengthMeters);
    route.totalLength = lengthMeters;
    return route;
}

void verifyThrottleAndBraking() {
    using namespace openbus::map;
    auto motion = makeMapRailVehicleMotion(straightRoute(100.0), 10.0, 2.0, 4.0);
    requireNear(advanceMapRailVehicleMotion(motion, {1.0, 0.0}, 1.0), 1.0,
                "motion reports actual distance traveled");
    requireNear(motion.speedMetersPerSecond, 2.0, "throttle applies configured acceleration");
    requireNear(motion.distanceMeters, 1.0, "route distance uses average step speed");

    requireNear(advanceMapRailVehicleMotion(motion, {0.0, 1.0}, 0.25), 0.375,
                "motion reports distance traveled while braking");
    requireNear(motion.speedMetersPerSecond, 1.0, "brake applies configured deceleration");
    requireNear(motion.distanceMeters, 1.375, "braking integrates traveled route distance");
}

void verifyOpenRouteEndStop() {
    using namespace openbus::map;
    auto motion = makeMapRailVehicleMotion(straightRoute(20.0), 10.0, 2.0, 4.0);
    motion.distanceMeters = 18.0;
    motion.speedMetersPerSecond = 4.0;
    for (int step = 0; step < 20 && !motion.finished; ++step) {
        advanceMapRailVehicleMotion(motion, {1.0, 0.0}, 0.25);
    }
    require(motion.finished, "open route finishes after controlled stopping at its end");
    requireNear(motion.distanceMeters, 20.0, "open route clamps to its endpoint");
    requireNear(motion.speedMetersPerSecond, 0.0, "open route endpoint has zero speed");
    const auto pose = sampleMapRailVehicleMotion(motion);
    require(pose.has_value(), "finished rail motion still has a sampleable endpoint pose");
    advanceMapRailVehicleMotion(motion, {1.0, 0.0}, 0.25);
    requireNear(motion.distanceMeters, 20.0, "finished motion does not restart");
}

void verifyOpenRouteEndpointMargin() {
    using namespace openbus::map;
    auto motion = makeMapRailVehicleMotion(straightRoute(20.0), 10.0, 2.0, 4.0, 2.0);
    motion.distanceMeters = 16.0;
    motion.speedMetersPerSecond = 4.0;
    for (int step = 0; step < 20 && !motion.finished; ++step) {
        advanceMapRailVehicleMotion(motion, {1.0, 0.0}, 0.25);
    }
    require(motion.finished, "open route finishes before its endpoint margin");
    requireNear(motion.distanceMeters, 18.0, "open route preserves its endpoint margin");
    require(sampleMapRailVehicleMotion(motion).has_value(),
            "endpoint-margin stop remains sampleable");

    bool rejectedInvalidMargin = false;
    try {
        makeMapRailVehicleMotion(straightRoute(20.0), 10.0, 2.0, 4.0, 20.0);
    } catch (const std::invalid_argument&) {
        rejectedInvalidMargin = true;
    }
    require(rejectedInvalidMargin, "endpoint margin cannot consume the full route");
}

void verifyPlayerControlFailSafe() {
    using namespace openbus::map;
    const MapRailVehicleControl idle = makeMapRailVehicleControl(true, true, false, false);
    requireNear(idle.throttle, 0.0, "idle control does not apply throttle");
    requireNear(idle.brake, 0.0, "idle control coasts while input is available");

    const MapRailVehicleControl lostInput = makeMapRailVehicleControl(true, false, true, false);
    requireNear(lostInput.throttle, 0.0, "lost input disables throttle");
    requireNear(lostInput.brake, 1.0, "lost input applies the service brake");

    const MapRailVehicleControl stopped = makeMapRailVehicleControl(false, true, true, false);
    requireNear(stopped.throttle, 0.0, "disabled driving overrides throttle");
    requireNear(stopped.brake, 1.0, "disabled driving applies the service brake");

    const MapRailVehicleControl simultaneous = makeMapRailVehicleControl(true, true, true, true);
    requireNear(simultaneous.throttle, 0.0, "brake overrides simultaneous throttle");
    requireNear(simultaneous.brake, 1.0, "brake input applies full service braking");
}

void verifyConsistLayoutAndEndpointLifecycle() {
    using namespace openbus::map;
    auto motion =
        makeMapRailConsistMotion(straightRoute(80.0), {10.0, 6.0, 8.0}, 0.25, 10.0, 2.0, 4.0);
    require(motion.unitDistancesBehindLeadMeters.size() == 3,
            "consist preserves each unit in authored order");
    requireNear(motion.unitDistancesBehindLeadMeters[0], 0.0, "lead unit starts at zero offset");
    requireNear(motion.unitDistancesBehindLeadMeters[1], 8.25,
                "second unit offset includes half lengths and spacing gap");
    requireNear(motion.unitDistancesBehindLeadMeters[2], 15.5,
                "third unit offset accumulates ordered spacing");
    requireNear(motion.leadMotion.distanceMeters, 19.5,
                "initial lead position keeps the whole consist on route");
    require(sampleMapRailConsistUnitMotion(motion, 2).has_value(),
            "tail unit has an initial route pose");

    motion.leadMotion.distanceMeters = 72.0;
    motion.leadMotion.speedMetersPerSecond = 4.0;
    for (int step = 0; step < 20 && !motion.leadMotion.finished; ++step) {
        advanceMapRailConsistMotion(motion, {1.0, 0.0}, 0.25);
    }
    require(motion.leadMotion.finished, "consist completes at its open-route endpoint");
    requireNear(motion.leadMotion.distanceMeters, 75.0,
                "lead endpoint keeps its half-length clearance");
    require(sampleMapRailConsistUnitMotion(motion, 2).has_value(),
            "tail unit remains sampleable when the consist finishes");

    bool rejectedShortRoute = false;
    try {
        makeMapRailConsistMotion(straightRoute(10.0), {4.0, 6.0}, 0.25, 10.0, 2.0, 4.0);
    } catch (const std::invalid_argument&) {
        rejectedShortRoute = true;
    }
    require(rejectedShortRoute, "route shorter than the consist is rejected");

    bool rejectedInvalidUnitIndex = false;
    try {
        sampleMapRailConsistUnitMotion(motion, 3);
    } catch (const std::out_of_range&) {
        rejectedInvalidUnitIndex = true;
    }
    require(rejectedInvalidUnitIndex, "invalid consist unit indexes are rejected");
}

void verifyClosedConsistWrapAndWheelTravel() {
    using namespace openbus::map;
    MapTrafficRoute route = straightRoute(40.0);
    route.closed = true;
    auto motion = makeMapRailConsistMotion(std::move(route), {8.0, 6.0}, 0.25, 10.0, 2.0, 4.0);
    motion.leadMotion.distanceMeters = 1.0;
    require(sampleMapRailConsistUnitMotion(motion, 1).has_value(),
            "closed-route tail sampling wraps behind the lead");

    MapTrafficRoute shortRoute = straightRoute(5.0);
    shortRoute.closed = true;
    auto multipleWraps =
        makeMapRailConsistMotion(std::move(shortRoute), {1.0}, 0.0, 10.0, 2.0, 4.0);
    multipleWraps.leadMotion.speedMetersPerSecond = 10.0;
    advanceMapRailConsistMotion(multipleWraps, {0.0, 0.0}, 1.0);
    requireNear(multipleWraps.wheelTravelDistanceMeters, 10.0,
                "wheel travel retains distance across multiple closed-route laps");
    requireNear(multipleWraps.leadMotion.distanceMeters, 0.5,
                "lead position retains its initial offset after multiple laps");
}

void verifyClosedRouteWrapAndValidation() {
    using namespace openbus::map;
    MapTrafficRoute route = straightRoute(20.0);
    route.closed = true;
    auto motion = makeMapRailVehicleMotion(std::move(route), 10.0, 2.0, 4.0);
    motion.distanceMeters = 19.0;
    motion.speedMetersPerSecond = 10.0;
    requireNear(advanceMapRailVehicleMotion(motion, {0.0, 0.0}, 0.2), 2.0,
                "closed route reports distance traveled across its seam");
    requireNear(motion.distanceMeters, 1.0, "closed rail route wraps at its seam");

    MapTrafficRoute shortClosedRoute = straightRoute(5.0);
    shortClosedRoute.closed = true;
    auto multipleWraps = makeMapRailVehicleMotion(std::move(shortClosedRoute), 10.0, 2.0, 4.0);
    multipleWraps.speedMetersPerSecond = 10.0;
    requireNear(advanceMapRailVehicleMotion(multipleWraps, {0.0, 0.0}, 1.0), 10.0,
                "closed route reports full travel across multiple wraps");
    requireNear(multipleWraps.distanceMeters, 0.0,
                "closed route wraps distance over multiple laps");

    bool rejectedInvalidInput = false;
    try {
        advanceMapRailVehicleMotion(motion, {1.1, 0.0}, 0.1);
    } catch (const std::invalid_argument&) {
        rejectedInvalidInput = true;
    }
    require(rejectedInvalidInput, "out-of-range rail controls are rejected");
}

} // namespace

int main() {
    try {
        verifyThrottleAndBraking();
        verifyOpenRouteEndStop();
        verifyOpenRouteEndpointMargin();
        verifyPlayerControlFailSafe();
        verifyConsistLayoutAndEndpointLifecycle();
        verifyClosedConsistWrapAndWheelTravel();
        verifyClosedRouteWrapAndValidation();
        std::cout << "Rail vehicle route motion probe passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Rail vehicle route motion probe failed: " << error.what() << '\n';
        return 1;
    }
}
