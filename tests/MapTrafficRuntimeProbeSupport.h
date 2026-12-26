#pragma once

#include "map/traffic/MapTrafficRuntime.h"
#include "map/geometry/MapSplineGeometry.h"
#include "app/traffic/ScheduledBusState.h"
#include "app/traffic/PlayerTripPolicy.h"
#include "app/traffic/PassengerNetwork.h"
#include "app/traffic/PassengerApproach.h"
#include "app/traffic/PassengerCabinPath.h"
#include "app/traffic/ScheduledBusTiming.h"
#include "app/traffic/PlayerTimetableController.h"
#include "app/vehicle/PassengerState.h"
#include "app/vehicle/PassengerRequestVariables.h"
#include "app/traffic/PassengerCoinGeometry.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace openbus::traffic_probe {

inline void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

inline openbus::map::MapSplinePlacement makeSpline(int id, int previousId, int nextId,
                                                    double startY) {
    openbus::map::MapSplinePlacement spline;
    spline.splineId = id;
    spline.previousSplineId = previousId;
    spline.nextSplineId = nextId;
    spline.localX = 5.0;
    spline.localY = startY;
    spline.rotationDegrees = 0.0;
    spline.length = 10.0;
    spline.elevation = 2.0;
    spline.geometryValid = true;
    return spline;
}

inline void requireNear(double actual, double expected, const char* message) {
    if (std::abs(actual - expected) > 1.0e-8) {
        throw std::runtime_error(message);
    }
}

void verifyPlayerPassengerApproachSpeedLimit();
void verifyRearAxleTrafficPose();
void verifyPassengerSideOffsets();
void verifyPassengerDoorGating();
void verifyPassengerServiceRetirement();
void verifyPassengerStopDepartureHandshake();
void verifyPassengerComponentAllocation();
void verifyPassengerStopSharing();
void verifyPlayerTripPolicyLifecycle();
void verifyScheduledBusTiming();
void verifyPlayerTimetableController();
void verifyPassengerServiceBehavior();
void verifyIntegratedPassengerJourney();
void verifyTrafficWaterClearance();
void verifyDrivingBehavior(bool simultaneousPointMerge = false, bool reverseMergeActors = false);
void verifyTrafficRules();
void benchmarkDrivingLookahead(std::size_t actorCount = 69, double spacingMeters = 100.0,
                               bool reducedSpeedLookahead = false,
                               bool sharedDirectedRoute = false);
void benchmarkDrivingQueue(bool verify = false, bool mixedDimensions = false);
openbus::map::MapTrafficRoute makeOppositeLaneRoute(bool reverse, double x);
void verifyLeaderWithCloseFollower();
void verifyOppositeLaneTraffic();
void verifyLowSpeedFollowingStop();
std::vector<openbus::map::MapTrafficActor> makeJunctionGridActors();
void verifyJunctionSubstepEquivalence();
void benchmarkDrivingJunctionGrid(bool multiSubstep = false);
void verifyAutomaticRoundaboutPriority();
void verifyMalformedRouteErrors();
void verifyRealisticTrafficBehavior();
void verifyAdjacentStraightAndRightTurn();
void verifyCommittedLeftTurnPriority();
void verifyTJunctionTraffic();
void verifyIncrementalLaneNetwork();
void verifyDefaultRightOfWay();
void verifyAuthoredPriorityOrder();

} // namespace openbus::traffic_probe
