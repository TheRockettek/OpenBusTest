#include "MapTrafficRuntimeProbeSupport.h"

using namespace openbus::traffic_probe;

int main(int argc, char** argv) {
    std::size_t verifiedAiSpawns = 0;
    std::size_t verifiedHumanSpawns = 0;
    std::size_t verifiedAiPopulationSpawns = 0;
    std::size_t verifiedHumanPopulationSpawns = 0;
    try {
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark-lookahead") {
            benchmarkDrivingLookahead();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark-traffic-scale") {
            benchmarkDrivingLookahead(333);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark-traffic-scale-reduced") {
            benchmarkDrivingLookahead(333, 100.0, true);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark-same-route") {
            benchmarkDrivingLookahead(1000, 100.0, false, true);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark-traffic-dense") {
            benchmarkDrivingLookahead(333, 6.0);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark-junctions") {
            benchmarkDrivingJunctionGrid();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark-junction-substeps") {
            benchmarkDrivingJunctionGrid(true);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--junction-substep-equivalence") {
            verifyJunctionSubstepEquivalence();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark-queue") {
            benchmarkDrivingQueue();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--dense-queue") {
            benchmarkDrivingQueue(true);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--mixed-queue") {
            benchmarkDrivingQueue(true, true);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--opposite-lanes") {
            verifyOppositeLaneTraffic();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--close-follower") {
            verifyLeaderWithCloseFollower();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--low-speed-stop") {
            verifyLowSpeedFollowingStop();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--t-junction") {
            verifyTJunctionTraffic();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--incremental-lane-network") {
            verifyIncrementalLaneNetwork();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--default-right-of-way") {
            verifyDefaultRightOfWay();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--authored-priority-order") {
            verifyAuthoredPriorityOrder();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--passenger-service") {
            verifyPlayerPassengerApproachSpeedLimit();
            verifyPassengerSideOffsets();
            verifyPassengerStopDepartureHandshake();
            verifyPassengerDoorGating();
            verifyPassengerServiceRetirement();
            verifyPassengerServiceBehavior();
            verifyIntegratedPassengerJourney();
            verifyPassengerComponentAllocation();
            verifyPassengerStopSharing();
            verifyPlayerTripPolicyLifecycle();
            verifyScheduledBusTiming();
            verifyPlayerTimetableController();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--committed-left-turn") {
            verifyCommittedLeftTurnPriority();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--adjacent-straight-right-turn") {
            verifyAdjacentStraightAndRightTurn();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--rear-axle") {
            verifyRearAxleTrafficPose();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--simultaneous-point-merge") {
            verifyDrivingBehavior(true);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--simultaneous-point-merge-reversed") {
            verifyDrivingBehavior(true, true);
            return 0;
        }
        using namespace openbus::map;
        verifyPlayerPassengerApproachSpeedLimit();
        verifyRearAxleTrafficPose();
        verifyPassengerSideOffsets();
        verifyPassengerStopDepartureHandshake();
        verifyPassengerDoorGating();
        verifyPassengerServiceRetirement();
        verifyPassengerServiceBehavior();
        verifyIntegratedPassengerJourney();
        verifyPassengerComponentAllocation();
        verifyPassengerStopSharing();
        verifyPlayerTripPolicyLifecycle();
        verifyScheduledBusTiming();
        verifyPlayerTimetableController();
        verifyTrafficWaterClearance();
        verifyDrivingBehavior();
        verifyTrafficRules();
        verifyAutomaticRoundaboutPriority();
        verifyMalformedRouteErrors();
        verifyRealisticTrafficBehavior();
        verifyAdjacentStraightAndRightTurn();
        const auto spawnPopulation = [](const MapTrafficRouteNetwork& routeNetwork,
                                        const std::vector<int>& splineIds,
                                        const std::string& modelPath, double speedMetersPerSecond,
                                        const std::array<double, 3>& spawnCenter,
                                        std::size_t targetCount, double spacingMeters,
                                        double maximumDistanceMeters, double endpointMarginMeters) {
            std::vector<MapTrafficActor> actors;
            for (std::size_t candidate = 0;
                 candidate < targetCount * 4 && actors.size() < targetCount; ++candidate) {
                if (splineIds.empty()) {
                    break;
                }
                const auto route = routeNetwork.buildRoute(splineIds[candidate % splineIds.size()]);
                if (!route) {
                    continue;
                }
                MapTrafficActor actor =
                    makeMapTrafficActor(*route, modelPath, speedMetersPerSecond, 0.0, false);
                if (placeMapTrafficActorNearLooping(
                        actor, static_cast<double>(candidate) * spacingMeters, spawnCenter[0],
                        spawnCenter[1], maximumDistanceMeters, endpointMarginMeters)) {
                    actors.push_back(std::move(actor));
                }
            }
            return actors;
        };

        MapTrafficRouteNetwork network;
        network.addTileSplines({makeSpline(10, 0, 11, 6.0)}, 1, 2);
        network.addTileSplines({makeSpline(11, 10, 0, 16.0)}, 1, 2);
        network.finalize();
        require(network.splineIds() == std::vector<int>({10, 11}),
                "traffic route start IDs are returned in deterministic order");
        require(network.splineIdsInTiles({{1, 2}}) == std::vector<int>({10, 11}) &&
                    network.splineIdsInTiles({{1, 3}}).empty() &&
                    network.splineIdsInTiles({}).empty(),
                "traffic spline filtering uses the owning active tiles");
        MapTrafficRouteNetwork tileFilteredNetwork;
        bool unfinalizedTileLookupRejected = false;
        try {
            static_cast<void>(tileFilteredNetwork.splineIdsInTiles({{1, 2}}));
        } catch (const std::logic_error&) {
            unfinalizedTileLookupRejected = true;
        }
        require(unfinalizedTileLookupRejected, "tile filtering requires a finalized network");
        auto invalidSpline = makeSpline(35, 0, 0, 0.0);
        invalidSpline.geometryValid = false;
        tileFilteredNetwork.addTileSplines(
            {makeSpline(32, 0, 0, 0.0), makeSpline(30, 0, 0, 0.0), invalidSpline}, 1, 2);
        tileFilteredNetwork.addTileSplines({makeSpline(31, 0, 0, 0.0),
                                             makeSpline(33, 0, 0, 0.0)}, -2, 4);
        tileFilteredNetwork.addTileSplines({makeSpline(33, 0, 0, 0.0),
                                             makeSpline(34, 0, 0, 0.0)}, 8, 9);
        tileFilteredNetwork.finalize();
        const std::vector<std::pair<int, int>> debugTiles = {{-2, 4}, {1, 2}, {-2, 4}};
        const auto filteredIds = tileFilteredNetwork.splineIdsInTiles(debugTiles);
        require(filteredIds == std::vector<int>({30, 31, 32, 35}),
                "tile filtering retains sorted unique unambiguous IDs");
        std::vector<int> originalDebugIds;
        for (const int id : tileFilteredNetwork.splineIds()) {
            const auto candidate = tileFilteredNetwork.buildRoute(id);
            if (candidate && !candidate->segments.empty()) {
                const auto& spline = candidate->segments.front().spline;
                if (std::find(debugTiles.begin(), debugTiles.end(),
                              std::pair{spline.tileX, spline.tileY}) != debugTiles.end()) {
                    originalDebugIds.push_back(id);
                }
            }
        }
        std::vector<int> filteredDebugIds;
        for (const int id : filteredIds) {
            const auto candidate = tileFilteredNetwork.buildRoute(id);
            if (candidate && !candidate->segments.empty()) {
                filteredDebugIds.push_back(id);
            }
        }
        require(filteredDebugIds == originalDebugIds,
                "pre-filtering preserves the debug routes selected by the original algorithm");
        require(network.routeStartSplineIds() == std::vector<int>({10}),
                "connected splines expose one deterministic start for their full route");
        const auto firstEndpoints = network.endpointStatus(10);
        const auto lastEndpoints = network.endpointStatus(11);
        require(firstEndpoints.has_value() && !firstEndpoints->startConnected &&
                    firstEndpoints->endConnected && lastEndpoints.has_value() &&
                    lastEndpoints->startConnected && !lastEndpoints->endConnected,
                "only the unjoined ends of an open connected route are marked disconnected");
        const auto route = network.buildRoute(10);
        require(route.has_value() && route->segments.size() == 2 && !route->closed,
                "route follows reciprocal spline links and stops at the open end");
        requireNear(route->totalLength, 20.0, "route length sums linked splines");
        require(
            std::none_of(route->segments.begin(), route->segments.end(),
                         [](const MapTrafficRouteSegment& segment) { return segment.reversed; }),
            "a normal connected route follows its authored spline direction");
        MapTrafficLaneNetwork lanes;
        MapTrafficRouteSegment firstLane{{makeSpline(40, 0, 0, 0.0), 0, 0}};
        firstLane.pathLateralMeters = -2.0;
        firstLane.pathHeightMeters = 0.1;
        MapTrafficRouteSegment secondLane{{makeSpline(41, 0, 0, 20.0), 0, 0}};
        secondLane.pathLateralMeters = -2.0;
        secondLane.pathHeightMeters = 0.1;
        MapTrafficRouteSegment junction;
        junction.points = {{3.0, 10.0, 2.1}, {3.0, 15.0, 2.1}, {3.0, 20.0, 2.1}};
        MapTrafficRouteSegment wrongWay = firstLane;
        wrongWay.reversed = true;
        lanes.addSegment(firstLane);
        lanes.addSegment(secondLane);
        lanes.addSegment(junction);
        lanes.addSegment(wrongWay);
        lanes.finalize();
        const auto drivingRoute = lanes.buildRoute(40);
        require(drivingRoute && drivingRoute->segments.size() == 3 && !drivingRoute->closed,
                "authored lanes join through scenery even without reciprocal spline IDs");
        MapTrafficActor drivingActor =
            makeMapTrafficActor(*drivingRoute, "Vehicles\\regular.ovh", 2.0, 0.0, false);
        for (int step = 0; step < 29; ++step) {
            require(advanceMapTrafficActor(drivingActor, 0.5),
                    "vehicle stays active until the final unconnected lane end");
            const auto pose =
                sampleMapTrafficRoute(drivingActor.route, drivingActor.distanceMeters, 0.0);
            require(pose.has_value(), "driving lane pose is valid");
            requireNear(pose->position[0], 3.0, "vehicle uses F2 lane lateral position");
            requireNear(pose->position[1], static_cast<double>(step + 1),
                        "vehicle travels forward without bouncing or teleporting");
            requireNear(pose->position[2], 2.1, "vehicle uses F2 lane height");
            requireNear(pose->headingRadians, 0.0, "vehicle follows authored direction");
        }
        require(!advanceMapTrafficActor(drivingActor, 0.5),
                "vehicle retires only at the final unconnected end without reversing");
        MapTrafficLaneNetwork reversedLanes;
        firstLane.reversed = true;
        secondLane = firstLane;
        secondLane.spline.placement = makeSpline(42, 0, 0, -10.0);
        reversedLanes.addSegment(firstLane);
        reversedLanes.addSegment(secondLane);
        reversedLanes.finalize();
        const auto reverseDrivingRoute = reversedLanes.buildRoute(40);
        require(reverseDrivingRoute && reverseDrivingRoute->segments.size() == 2,
                "reverse-direction authored lanes join end to start");
        const auto reverseDrivingPose = sampleMapTrafficRoute(*reverseDrivingRoute, 12.0, 0.0);
        require(reverseDrivingPose.has_value(), "reverse-direction lane can be sampled");
        requireNear(reverseDrivingPose->position[0], 3.0,
                    "reverse lane keeps authored lateral offset rather than mirroring it");
        requireNear(reverseDrivingPose->position[1], -2.0,
                    "reverse lane crosses into the preceding spline");
        requireNear(std::abs(reverseDrivingPose->headingRadians), std::acos(-1.0),
                    "reverse lane vehicle heading follows authored travel");
        MapTrafficRouteSegment bidirectionalLane = firstLane;
        bidirectionalLane.reversed = true;
        bidirectionalLane.spline.placement = makeSpline(44, 0, 0, 0.0);
        MapTrafficLaneNetwork bidirectionalLanes;
        bidirectionalLanes.addSegment(bidirectionalLane);
        bidirectionalLanes.addSegment(reverseMapTrafficRouteSegment(
            bidirectionalLane, bidirectionalLane.spline.placement.length));
        bidirectionalLanes.finalize();
        const auto authoredReverseRoute = bidirectionalLanes.buildRoute(44, 0);
        const auto oppositeDirectionRoute = bidirectionalLanes.buildRoute(44, 1);
        require(authoredReverseRoute && oppositeDirectionRoute,
                "bidirectional roads retain both authored and opposite travel directions");
        const auto authoredReversePose = sampleMapTrafficRoute(*authoredReverseRoute, 2.0, 0.0);
        const auto oppositePose = sampleMapTrafficRoute(*oppositeDirectionRoute, 2.0, 0.0);
        require(authoredReversePose && oppositePose &&
                    std::abs(std::remainder(authoredReversePose->headingRadians - std::numbers::pi,
                                            2.0 * std::numbers::pi)) < 1.0e-8 &&
                    std::abs(oppositePose->headingRadians) < 1.0e-8,
                "bidirectional lane expansion flips the spline travel direction exactly once");
        requireNear(mapTrafficHeadingToVehicleYawDegrees(authoredReversePose->headingRadians),
                    -90.0, "reverse lane vehicle yaw faces its spline travel direction");
        requireNear(mapTrafficHeadingToVehicleYawDegrees(oppositePose->headingRadians), 90.0,
                    "opposite lane vehicle yaw faces its spline travel direction");
        MapTrafficRouteSegment gradedSegment;
        gradedSegment.spline.placement = makeSpline(45, 0, 0, 0.0);
        gradedSegment.spline.placement.elevation = 0.0;
        gradedSegment.spline.placement.gradientStart = 10.0;
        gradedSegment.spline.placement.gradientEnd = 10.0;
        gradedSegment.spline.placement.cantStart = 5.0;
        gradedSegment.spline.placement.cantEnd = 5.0;
        const auto makeGradedRoute = [](const MapTrafficRouteSegment& segment) {
            MapTrafficRoute route;
            route.segments = {segment};
            route.cumulativeEndDistances = {segment.spline.placement.length};
            route.totalLength = segment.spline.placement.length;
            return route;
        };
        const auto gradedRoute = makeGradedRoute(gradedSegment);
        const auto gradedPose = sampleMapTrafficRoute(gradedRoute, 5.0, 0.0);
        require(gradedPose.has_value(), "graded road pose includes full surface orientation");
        requireNear(gradedPose->pitchRadians, std::atan(0.1),
                    "vehicle pitch follows authored uphill gradient");
        requireNear(gradedPose->rollRadians, -std::atan(0.05),
                    "vehicle roll follows authored road cant");
        gradedSegment.spline.placement.skewStart = 0.5;
        gradedSegment.spline.placement.skewEnd = 0.5;
        gradedSegment.pathLateralMeters = 2.0;
        const auto skewedPose = sampleMapTrafficRoute(makeGradedRoute(gradedSegment), 5.0, 0.0);
        require(skewedPose.has_value(), "skewed road pose is valid");
        requireNear(skewedPose->position[1], 6.0,
                    "traffic lane follows the road surface's lateral skew");
        requireNear(skewedPose->position[2], 0.5,
                    "traffic lane elevation follows the skew-adjusted road surface");
        gradedSegment.pathLateralMeters = 0.0;
        gradedSegment.spline.placement.skewStart = 0.0;
        gradedSegment.spline.placement.skewEnd = 0.0;
        gradedSegment.reversed = true;
        gradedSegment.splineDistanceAtRouteStartMeters = gradedSegment.spline.placement.length;
        const auto downhillPose = sampleMapTrafficRoute(makeGradedRoute(gradedSegment), 5.0, 0.0);
        require(downhillPose.has_value(), "reversed graded road pose is valid");
        requireNear(downhillPose->pitchRadians, -std::atan(0.1),
                    "reversed vehicle pitch follows downhill travel");
        requireNear(downhillPose->rollRadians, std::atan(0.05),
                    "reversed vehicle roll follows the opposite road edge");
        MapTrafficRouteSegment sceneryGrade;
        sceneryGrade.points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 1.0}};
        MapTrafficRoute sceneryGradeRoute;
        sceneryGradeRoute.segments = {sceneryGrade};
        sceneryGradeRoute.cumulativeEndDistances = {10.0};
        sceneryGradeRoute.totalLength = 10.0;
        const auto sceneryGradePose = sampleMapTrafficRoute(sceneryGradeRoute, 5.0, 0.0);
        require(sceneryGradePose.has_value(), "scenery road grade pose is valid");
        requireNear(sceneryGradePose->pitchRadians, std::atan(0.1),
                    "vehicle pitch follows scenery-path elevation");
        const auto assertHeadingFollowsRoute = [](const MapTrafficRoute& route, double distance,
                                                  const char* message) {
            const double heading = mapTrafficRouteTravelHeadingRadians(route, distance, 0.0);
            const auto before = sampleMapTrafficRoute(route, distance - 0.5, 0.0);
            const auto after = sampleMapTrafficRoute(route, distance + 0.5, 0.0);
            require(before.has_value() && after.has_value(), message);
            const double dx = after->position[0] - before->position[0];
            const double dy = after->position[1] - before->position[1];
            require(dx * std::sin(heading) + dy * std::cos(heading) > 0.0, message);
        };
        assertHeadingFollowsRoute(*authoredReverseRoute, 2.0,
                                  "reverse-lane vehicle yaw follows increasing route distance");
        assertHeadingFollowsRoute(*oppositeDirectionRoute, 2.0,
                                  "opposite-lane vehicle yaw follows increasing route distance");
        requireNear(mapTrafficRouteTravelHeadingRadians(*authoredReverseRoute, 2.0, 0.0),
                    std::acos(-1.0), "reverse-lane travel heading points along route movement");
        requireNear(mapTrafficRouteTravelHeadingRadians(*oppositeDirectionRoute, 2.0, 0.0), 0.0,
                    "opposite-lane travel heading points along route movement");
        MapTrafficLaneNetwork disconnectedLanes;
        firstLane.reversed = false;
        secondLane = firstLane;
        secondLane.spline.placement = makeSpline(43, 40, 0, 10.6);
        firstLane.spline.placement.nextSplineId = 43;
        disconnectedLanes.addSegment(firstLane);
        disconnectedLanes.addSegment(secondLane);
        disconnectedLanes.finalize();
        const auto disconnectedRoute = disconnectedLanes.buildRoute(40);
        require(disconnectedRoute && disconnectedRoute->segments.size() == 1,
                "authored ID links alone do not bridge spatially disconnected lanes");
        const MapTrafficLaneNetworkStats disconnectedStats = disconnectedLanes.stats();
        require(disconnectedStats.lanes == 2 && disconnectedStats.deadEnds == 2 &&
                    disconnectedStats.nearMissDeadEnds == 1,
                "lane stats report open ends and gaps just beyond the join tolerance");
        MapTrafficLaneNetwork elevatedLanes;
        secondLane.spline.placement.localY = 10.0;
        secondLane.spline.placement.elevation += 3.0;
        elevatedLanes.addSegment(firstLane);
        elevatedLanes.addSegment(secondLane);
        elevatedLanes.finalize();
        const auto elevatedRoute = elevatedLanes.buildRoute(40);
        require(elevatedRoute && elevatedRoute->segments.size() == 1,
                "overlapping roads at different elevations are not connected");
        MapTrafficLaneNetwork cyclicLanes;
        MapTrafficRouteSegment approach;
        approach.spline.placement.splineId = 50;
        approach.points = {{0.0, -10.0, 0.0}, {0.0, 0.0, 0.0}};
        MapTrafficRouteSegment cycleA;
        cycleA.points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}, {10.0, 10.0, 0.0}};
        MapTrafficRouteSegment cycleB;
        cycleB.points = {{10.0, 10.0, 0.0}, {10.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
        cyclicLanes.addSegment(approach);
        cyclicLanes.addSegment(cycleA);
        cyclicLanes.addSegment(cycleB);
        cyclicLanes.finalize();
        const auto cyclicRoute = cyclicLanes.buildRoute(50);
        require(cyclicRoute && cyclicRoute->loopStartDistance == 10.0 && !cyclicRoute->closed,
                "a route entering an authored loop retains its one-way approach");
        MapTrafficActor cyclicActor =
            makeMapTrafficActor(*cyclicRoute, "Vehicles\\regular.ovh", 2.0, 0.0, false);
        cyclicActor.distanceMeters = cyclicRoute->totalLength - 1.0;
        require(advanceMapTrafficActor(cyclicActor, 1.0),
                "an actor entering a real loop is not retired or reversed");
        requireNear(cyclicActor.distanceMeters, 11.0,
                    "an actor loops at the authored join rather than teleporting to its approach");
        MapTrafficLaneNetwork singleLoop;
        MapTrafficRouteSegment loopLane;
        loopLane.spline.placement.splineId = 51;
        loopLane.points = {{0.0, 0.0, 0.0},    {0.0, 10.0, 0.0},  {10.0, 10.0, 0.0},
                           {10.0, -10.0, 0.0}, {0.0, -10.0, 0.0}, {0.0, 0.0, 0.0}};
        singleLoop.addSegment(loopLane);
        singleLoop.finalize();
        const auto singleLoopRoute = singleLoop.buildRoute(51);
        require(singleLoopRoute && singleLoopRoute->closed && singleLoopRoute->segments.size() == 1,
                "a single authored closed path remains a loop without artificial reversal");
        MapTrafficLaneNetwork branchingLanes;
        MapTrafficRouteSegment turningLane;
        turningLane.points = {{3.0, 10.0, 2.1}, {13.0, 10.0, 2.1}};
        secondLane = firstLane;
        secondLane.spline.placement = makeSpline(44, 0, 0, 10.0);
        branchingLanes.addSegment(firstLane);
        branchingLanes.addSegment(turningLane);
        branchingLanes.addSegment(secondLane);
        branchingLanes.addSegment(wrongWay);
        branchingLanes.finalize();
        const auto straightRoute = branchingLanes.buildRoute(40);
        require(straightRoute && straightRoute->segments.size() == 2 &&
                    straightRoute->segments.back().spline.placement.splineId == 44,
                "branch selection prefers the forward lane, not a turn or a U-turn");
        require(branchingLanes.laneCount(40) == 2 && branchingLanes.laneCount(0) == 0,
                "authored lanes are indexed per spline, excluding scenery junction paths");
        const auto oppositeRoute = branchingLanes.buildRoute(40, 1);
        require(oppositeRoute && oppositeRoute->segments.front().reversed &&
                    oppositeRoute->segments.size() == 1,
                "a lane selector spawns on the opposite-direction lane of the same spline");
        const auto wrappedSelector = branchingLanes.buildRoute(40, 2);
        require(wrappedSelector && !wrappedSelector->segments.front().reversed,
                "lane selectors wrap across the spline's authored lanes");
        require(!branchingLanes.buildRoute(999), "unknown splines have no driving lane");
        MapTrafficLaneNetwork timetableLanes;
        MapTrafficRouteSegment timetableApproach;
        timetableApproach.spline.placement.splineId = 60;
        timetableApproach.points = {{0.0, -10.0, 0.0}, {0.0, 0.0, 0.0}};
        MapTrafficRouteSegment timetableStraight;
        timetableStraight.spline.placement.splineId = 61;
        timetableStraight.points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}};
        MapTrafficRouteSegment timetableTurn;
        timetableTurn.spline.placement.splineId = 62;
        timetableTurn.points = {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}};
        MapTrafficRouteSegment timetableAfterDestination;
        timetableAfterDestination.spline.placement.splineId = 63;
        timetableAfterDestination.points = {{10.0, 0.0, 0.0}, {20.0, 0.0, 0.0}};
        timetableLanes.addSegment(timetableApproach);
        timetableLanes.addSegment(timetableStraight);
        timetableLanes.addSegment(timetableTurn);
        timetableLanes.addSegment(timetableAfterDestination);
        timetableLanes.finalize();
        const auto authoredEntryLanes = timetableLanes.entryLanes();
        const auto timetableStartLanes = timetableLanes.lanesForTimetableEntry(61, std::nullopt);
        require(std::find(authoredEntryLanes.begin(), authoredEntryLanes.end(),
                          MapTrafficLaneStart{61, 0}) == authoredEntryLanes.end() &&
                    timetableStartLanes == std::vector<MapTrafficLaneStart>{{61, 0}},
                "timetable starts can select their authored route entry without a mid-route spawn");
        const auto timetableGuidedRoute = timetableLanes.buildRoute(60, 0, 0, 0.0, {}, {60, 62});
        require(timetableGuidedRoute && timetableGuidedRoute->segments.size() == 3 &&
                    timetableGuidedRoute->segments[1].spline.placement.splineId == 62 &&
                    timetableGuidedRoute->segments.back().spline.placement.splineId == 63,
                "a timetable spline sequence guides route choice through a non-default turn");
        const auto timetableEndingRoute =
            timetableLanes.buildRoute(60, 0, 0, 0.0, {}, {60, 62}, {}, true);
        require(timetableEndingRoute && timetableEndingRoute->segments.size() == 2 &&
                    timetableEndingRoute->segments.back().spline.placement.splineId == 62,
                "a scheduled route can end at the timetable destination instead of continuing");
        require(!timetableLanes.buildRoute(60, 0, 0, 0.0, {}, {60, 63}),
                "a timetable-guided route rejects a spline sequence absent from the lane network");
        MapTrafficLaneNetwork indexedSceneryPaths;
        MapTrafficRouteSegment sceneryPathA;
        sceneryPathA.spline.placement.splineId = 70;
        sceneryPathA.sceneryPathIndex = 0;
        sceneryPathA.points = {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}};
        MapTrafficRouteSegment sceneryPathB;
        sceneryPathB.spline.placement.splineId = 70;
        sceneryPathB.sceneryPathIndex = 1;
        sceneryPathB.points = {{10.0, 0.0, 0.0}, {20.0, 0.0, 0.0}};
        MapTrafficRouteSegment sceneryExit;
        sceneryExit.spline.placement.splineId = 71;
        sceneryExit.points = {{20.0, 0.0, 0.0}, {30.0, 0.0, 0.0}};
        indexedSceneryPaths.addSegment(sceneryPathA);
        indexedSceneryPaths.addSegment(sceneryPathB);
        indexedSceneryPaths.addSegment(sceneryExit);
        indexedSceneryPaths.finalize();
        const auto indexedTimetableRoute = indexedSceneryPaths.buildRoute(
            70, 0, 0, 0.0, {}, {70, 70, 71}, {std::size_t{0}, std::size_t{1}, std::nullopt});
        require(indexedTimetableRoute && indexedTimetableRoute->segments.size() == 3 &&
                    indexedTimetableRoute->segments[1].sceneryPathIndex == 1,
                "timetable path indices disambiguate successive paths of the same SCO");
        require(!indexedSceneryPaths.buildRoute(70, 0, 0, 0.0, {}, {70, 70, 71},
                                                {std::size_t{0}, std::size_t{0}, std::nullopt}),
                "a timetable path index rejects the wrong SCO junction movement");
        MapTrafficLaneNetwork elevatedTimetablePaths;
        MapTrafficRouteSegment elevatedPathA;
        elevatedPathA.spline.placement.splineId = 72;
        elevatedPathA.sceneryPathIndex = 0;
        elevatedPathA.points = {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}};
        MapTrafficRouteSegment elevatedPathB;
        elevatedPathB.spline.placement.splineId = 72;
        elevatedPathB.sceneryPathIndex = 1;
        elevatedPathB.points = {{20.0, 0.0, 1.7424}, {10.0, 0.0, 1.7424}};
        elevatedTimetablePaths.addSegment(elevatedPathA);
        elevatedTimetablePaths.addSegment(elevatedPathB);
        elevatedTimetablePaths.finalize();
        const auto elevatedReverseTimetableRoute = elevatedTimetablePaths.buildRoute(
            72, 0, 0, 0.0, {}, {72, 72}, {std::size_t{0}, std::size_t{1}}, true, true, true);
        require(elevatedReverseTimetableRoute &&
                    elevatedReverseTimetableRoute->segments.size() == 2 &&
                    elevatedReverseTimetableRoute->segments[1].points.front() ==
                        elevatedReverseTimetableRoute->segments[0].points.back(),
                "a required reverse SCO path joins across the permitted 2.5 m elevation gap");
        MapTrafficActor oneWayActor =
            makeMapTrafficActor(*route, "Vehicles\\one_way.bus", 2.0, 0.0, false);
        const MapTrafficActor rightHandActor =
            makeMapTrafficActor(*route, "Vehicles\\right_hand.bus", 2.0, 1.5, false);
        const MapTrafficActor leftHandActor =
            makeMapTrafficActor(*route, "Vehicles\\left_hand.bus", 2.0, 1.5, true);
        requireNear(rightHandActor.lateralOffsetMeters, 1.5,
                    "right-hand traffic actors are placed on the right side of travel");
        requireNear(leftHandActor.lateralOffsetMeters, -1.5,
                    "left-hand traffic actors are placed on the left side of travel");
        oneWayActor.distanceMeters = 19.5;
        require(!advanceMapTrafficActor(oneWayActor, 0.5) &&
                    oneWayActor.distanceMeters == route->totalLength,
                "an open AI route completes at its endpoint instead of reversing");
        const auto acrossJoin = sampleMapTrafficRoute(*route, 12.0, 0.0);
        require(acrossJoin.has_value() && acrossJoin->splineId == 11,
                "sampling crosses into the next linked spline");
        requireNear(acrossJoin->position[0], 305.0, "tile X origin is applied");
        requireNear(acrossJoin->position[1], 618.0, "tile Y origin is applied");
        requireNear(acrossJoin->position[2], 2.0, "spline elevation is sampled");
        requireNear(mapTrafficLaneOffsetMeters(false, 1.5), 1.5,
                    "right-hand traffic uses the right side of travel");
        requireNear(mapTrafficLaneOffsetMeters(true, 1.5), -1.5,
                    "left-hand traffic uses the left side of travel");
        requireNear(mapTrafficHeadingToVehicleYawDegrees(0.0), 90.0,
                    "northbound spline heading aligns the vehicle's local forward axis");
        requireNear(mapTrafficHeadingToVehicleYawDegrees(std::acos(-1.0) / 2.0), 0.0,
                    "eastbound spline heading maps to zero vehicle yaw");
        requireNear(mapTrafficHourAtElapsedSeconds(12.0, 0.0), 12.0,
                    "map traffic clock starts at the configured hour");
        requireNear(mapTrafficHourAtElapsedSeconds(12.0, 7200.0), 14.0,
                    "map traffic clock advances with simulation time");
        requireNear(mapTrafficHourAtElapsedSeconds(23.5, 3600.0), 0.5,
                    "map traffic clock wraps across midnight");
        requireNear(mapTrafficHourAtElapsedSeconds(12.0, 86400.0), 12.0,
                    "map traffic clock wraps after a full day");
        require(mapTrafficWeekdayMaskAtElapsedSeconds(5, 23.5, 0.0) == 1 &&
                    mapTrafficWeekdayMaskAtElapsedSeconds(5, 23.5, 1799.999) == 1 &&
                    mapTrafficWeekdayMaskAtElapsedSeconds(5, 23.5, 1800.0) == 2 &&
                    mapTrafficWeekdayMaskAtElapsedSeconds(5, 23.5, 1800.0 + 86400.0) == 4 &&
                    mapTrafficWeekdayMaskAtElapsedSeconds(5, 23.5, 1800.0 + 2.0 * 86400.0) == 1 &&
                    mapTrafficWeekdayMaskAtElapsedSeconds(5, 23.5, 7.0 * 86400.0) == 1 &&
                    mapTrafficWeekdayMaskAtElapsedSeconds(6, 0.0, 0.0) == 2 &&
                    mapTrafficWeekdayMaskAtElapsedSeconds(6, 0.0, 86400.0) == 4,
                "unscheduled density weekday class changes at calendar midnight and wraps weekly");
        bool rejectedInvalidWeekdayClock = false;
        try {
            static_cast<void>(mapTrafficWeekdayMaskAtElapsedSeconds(5, 24.0, 0.0));
        } catch (const std::invalid_argument&) {
            rejectedInvalidWeekdayClock = true;
        }
        require(rejectedInvalidWeekdayClock, "weekday clock rejects invalid start hours");
        MapAiTrafficData dayTraffic;
        dayTraffic.hasUnscheduledTrafficDensityFile = true;
        dayTraffic.unscheduledTrafficDensityGroups = {
            {"Cars", 1.0, {{1, {{0.0, 0.9}}}, {2, {{0.0, 0.5}}}, {4, {{0.0, 0.2}}}}}};
        MapAiRoadVehicle dayVehicle;
        dayVehicle.groupName = "Cars";
        const auto densityAt = [&](double elapsed) {
            return mapAiRoadTrafficDensityAtHour(
                dayTraffic, {dayVehicle}, mapTrafficHourAtElapsedSeconds(23.5, elapsed),
                mapTrafficWeekdayMaskAtElapsedSeconds(5, 23.5, elapsed));
        };
        require(densityAt(1799.0).has_value() && densityAt(1800.0).has_value() &&
                    densityAt(88200.0).has_value(),
                "Friday, Saturday, and Sunday density schedules resolve");
        requireNear(*densityAt(1799.0), 0.9, "Friday density remains active before midnight");
        requireNear(*densityAt(1800.0), 0.5, "Saturday density activates at midnight");
        requireNear(*densityAt(88200.0), 0.2, "Sunday density activates at the next midnight");
        requireNear(mapTrafficNextDepartureElapsedSeconds(6.0, 0.0, 405.0), 2700.0,
                    "scheduled departure is measured from the configured start hour");
        requireNear(mapTrafficNextDepartureElapsedSeconds(23.5, 0.0, 30.0), 3600.0,
                    "a departure after midnight is scheduled on the next clock day");
        requireNear(mapTrafficNextDepartureElapsedSeconds(6.75, 0.0, 405.0), 0.0,
                    "departure at the configured start hour is immediately due");
        requireNear(mapTrafficNextDepartureElapsedSeconds(8.05, 0.0, 483.0), 0.0,
                    "a decimal start hour matching a timetable departure is immediately due");
        require(
            mapTrafficScheduledDepartureDue(
                0.0, mapTrafficNextDepartureElapsedSeconds(8.05, 0.0, 483.0)),
            "a timetable departure at a decimal start hour does not produce a negative due time");
        requireNear(mapTrafficNextDepartureElapsedSeconds(6.75, 1.0, 405.0), 86400.0,
                    "a missed departure rolls to the following day");
        require(mapTrafficNextDepartureIndex(12.0, 0.0, {483.0, 739.0, 780.0}) == 1,
                "the initial bus departure is the next one today, not the first timetable time");
        requireNear(mapTrafficNextDepartureElapsedSeconds(12.0, 0.0, 739.0), 1140.0,
                    "the selected noon-start timetable departure is due in 19 minutes");
        require(mapTrafficNextDepartureIndex(14.0, 0.0, {483.0, 739.0, 780.0}) == 0,
                "after today's final departure, buses roll over to the first time tomorrow");
        openbus::app::ScheduledBusState rebasedBus;
        rebasedBus.scheduledDepartureMinutes = {390.0, 780.0};
        rebasedBus.scheduledTripActive = true;
        rebasedBus.activeScheduledDepartureElapsedSeconds = 1800.0;
        openbus::app::rebaseScheduledBusClock(rebasedBus, 8.0, 3600.0);
        require(rebasedBus.nextScheduledDepartureIndex == 1,
                "rebasing selects the next departure at the updated map time");
        requireNear(rebasedBus.nextScheduledDepartureElapsedSeconds, 18000.0,
                    "rebased next departure uses the new clock epoch");
        requireNear(rebasedBus.activeScheduledDepartureElapsedSeconds, -1800.0,
                    "rebasing preserves the elapsed time of an active trip");
        openbus::app::ScheduledBusState rebasedSuppression;
        rebasedSuppression.scheduledDepartureMinutes = {390.0, 780.0};
        rebasedSuppression.suppressedDeparture =
            openbus::app::ScheduledDepartureSuppression{1, 1800.0};
        openbus::app::rebaseScheduledBusClock(rebasedSuppression, 8.0, 3600.0);
        require(rebasedSuppression.suppressedDeparture.has_value() &&
                    rebasedSuppression.suppressedDeparture->departureIndex == 1 &&
                    rebasedSuppression.suppressedDeparture->departureElapsedSeconds == 18000.0,
                "rebasing keeps player-trip suppression aligned with its next departure");
        rebasedSuppression.suppressedDeparture =
            openbus::app::ScheduledDepartureSuppression{0, 1800.0};
        openbus::app::rebaseScheduledBusClock(rebasedSuppression, 8.0, 0.0);
        require(!rebasedSuppression.suppressedDeparture,
                "rebasing does not transfer a past selected trip to an unrelated departure");
        rebasedSuppression.scheduledDepartureMinutes = {10.0, 1435.0};
        rebasedSuppression.suppressedDeparture =
            openbus::app::ScheduledDepartureSuppression{0, 0.0};
        openbus::app::rebaseScheduledBusClock(rebasedSuppression, 23.0, 0.0);
        require(rebasedSuppression.suppressedDeparture &&
                    rebasedSuppression.suppressedDeparture->departureElapsedSeconds == 4200.0,
                "rebasing preserves the selected trip across midnight");
        require(!mapTrafficScheduledDepartureDue(2699.0, 2700.0),
                "a queued bus is held before its departure time");
        require(mapTrafficScheduledDepartureDue(2700.0, 2700.0) &&
                    mapTrafficScheduledDepartureDue(2701.0, 2700.0),
                "a queued bus becomes eligible at and after its departure time");
        const auto departurePartitions =
            mapTrafficPartitionScheduledDepartures({360.0, 370.0, 390.0, 410.0, 440.0}, 2);
        require(departurePartitions.size() == 2 &&
                    departurePartitions[0] == std::vector<double>({360.0, 390.0, 440.0}) &&
                    departurePartitions[1] == std::vector<double>({370.0, 410.0}),
                "overlapping bus assignments partition departures without duplication");
        require(
            mapTrafficAllocateScheduledBuses({5, 2, 1}, 2) == std::vector<std::size_t>({1, 1, 0}) &&
                mapTrafficAllocateScheduledBuses({5, 2, 1}, 5) ==
                    std::vector<std::size_t>({3, 1, 1}) &&
                mapTrafficAllocateScheduledBuses({0, 5, 1}, 1) ==
                    std::vector<std::size_t>({0, 1, 0}) &&
                mapTrafficAllocateScheduledBuses({0, 0}, 4) == std::vector<std::size_t>({0, 0}),
            "scheduled bus pools skip routes without departures and balance eligible route load");
        require(
            mapTrafficScheduledDepartureIndices({1, 2, 0, 255}, 2) ==
                    std::vector<std::size_t>({0, 1}) &&
                mapTrafficScheduledDepartureIndices({1, 2, 0, 255}, 255) ==
                    std::vector<std::size_t>({0, 1, 3}) &&
                mapTrafficScheduledDepartureIndices({1, 2}, 0).empty(),
            "scheduled priority limits include only nonzero priorities up to the configured cap");
        require(mapTrafficAllocateScheduledBuses({3, 5, 4}, {2, 1, 1}, 2) ==
                    std::vector<std::size_t>({0, 1, 1}),
                "scheduled bus pools allocate the limited first buses by ascending priority");
        MapTrafficActor createdActor = makeMapTrafficActor(
            *route, "Vehicles\\traffic.bus", 8.0, 1.5, true, std::string("Humans\\driver.hum"));
        require(createdActor.modelPath == "Vehicles\\traffic.bus" &&
                    createdActor.driverModelPath == "Humans\\driver.hum" &&
                    createdActor.speedMetersPerSecond == 8.0 &&
                    createdActor.lateralOffsetMeters == -1.5,
                "actor factory retains assets, movement speed, and map-side lane offset");
        const auto roadSpawnCenter = sampleMapTrafficRoute(createdActor.route, 7.0, -1.5);
        require(roadSpawnCenter.has_value() &&
                    placeMapTrafficActorNear(createdActor, 7.0, roadSpawnCenter->position[0],
                                             roadSpawnCenter->position[1], 0.0, 1.0),
                "AI vehicle spawns on a road route at its requested map position");
        ++verifiedAiSpawns;
        requireNear(createdActor.distanceMeters, 7.0,
                    "AI vehicle spawn retains the initialized route distance");
        MapTrafficActor repeatedRoadSpawn =
            makeMapTrafficActor(*route, "Vehicles\\open_traffic.bus", 8.0, 0.0, false);
        const auto openRoadSpawnCenter = sampleMapTrafficRoute(*route, 7.0, 0.0);
        require(openRoadSpawnCenter.has_value(), "open route spawn center can be sampled");
        require(placeMapTrafficActorNearLooping(repeatedRoadSpawn, 42.0,
                                                openRoadSpawnCenter->position[0],
                                                openRoadSpawnCenter->position[1], 5.0, 1.0),
                "AI vehicle population can place repeated actors on an open route");
        ++verifiedAiSpawns;
        requireNear(repeatedRoadSpawn.distanceMeters, 4.0,
                    "looping AI spawn wraps before the open route endpoint");
        require(repeatedRoadSpawn.distanceMeters != createdActor.distanceMeters,
                "repeated AI spawns do not pile up at the open route endpoint");
        require(advanceMapTrafficActorLooping(createdActor, 1.0),
                "spawned AI vehicle remains active while traversing its route");
        const auto movedRoadPose = sampleMapTrafficRoute(
            createdActor.route, createdActor.distanceMeters, createdActor.lateralOffsetMeters);
        require(movedRoadPose.has_value(),
                "spawned AI vehicle advances across its continuous road route");
        const std::vector<MapTrafficActor> aiPopulation =
            spawnPopulation(network, network.routeStartSplineIds(), "Vehicles\\traffic.bus", 8.0,
                            roadSpawnCenter->position, 4, 5.0, 20.0, 1.0);
        verifiedAiPopulationSpawns = aiPopulation.size();
        require(verifiedAiPopulationSpawns == 4,
                "bounded route candidate selection fills the requested AI population");

        MapTrafficRouteNetwork humanNetwork;
        humanNetwork.addTileSplines({makeSpline(20, 0, 0, 6.0)}, 1, 2);
        humanNetwork.finalize();
        const auto humanRoute = humanNetwork.buildRoute(20);
        require(humanRoute.has_value() && humanRoute->segments.size() == 1,
                "human-path network builds a route independently from road traffic");
        MapTrafficActor humanActor =
            makeMapTrafficActor(*humanRoute, "Humans\\pedestrian.hum", 1.2, 0.0, false);
        const auto humanSpawnCenter = sampleMapTrafficRoute(humanActor.route, 2.0, 0.0);
        require(humanSpawnCenter.has_value() &&
                    placeMapTrafficActorNear(humanActor, 2.0, humanSpawnCenter->position[0],
                                             humanSpawnCenter->position[1], 0.0, 0.01),
                "human actor spawns on its configured human path");
        ++verifiedHumanSpawns;
        requireNear(humanActor.distanceMeters, 2.0,
                    "human spawn retains its initial route distance");
        MapTrafficActor repeatedHumanSpawn = humanActor;
        require(placeMapTrafficActorNearLooping(repeatedHumanSpawn, 12.0,
                                                humanSpawnCenter->position[0],
                                                humanSpawnCenter->position[1], 12.0, 0.01),
                "human population can place repeated actors on an open route");
        ++verifiedHumanSpawns;
        requireNear(repeatedHumanSpawn.distanceMeters, 2.01,
                    "human spawn wraps into its endpoint-safe route range");
        require(placeMapTrafficActorNearLooping(repeatedHumanSpawn, 22.0,
                                                humanSpawnCenter->position[0],
                                                humanSpawnCenter->position[1], 12.0, 0.01),
                "human spawn cycles route distance after passing its endpoint");
        requireNear(repeatedHumanSpawn.distanceMeters, 2.02,
                    "looping human spawn wraps before the open route endpoint");
        require(advanceMapTrafficActorLooping(humanActor, 1.0),
                "spawned human actor remains active during route traversal");
        const auto movedHumanPose = sampleMapTrafficRoute(
            humanActor.route, humanActor.distanceMeters, humanActor.lateralOffsetMeters);
        require(movedHumanPose.has_value() && movedHumanPose->splineId == 20,
                "spawned human actor advances on a human route");
        const std::vector<MapTrafficActor> humanPopulation =
            spawnPopulation(humanNetwork, humanNetwork.splineIds(), "Humans\\pedestrian.hum", 1.2,
                            humanSpawnCenter->position, 4, 2.5, 6.0, 0.01);
        verifiedHumanPopulationSpawns = humanPopulation.size();
        require(verifiedHumanPopulationSpawns == 4,
                "bounded route candidate selection fills the requested human population");
        const double previousHumanDistance = humanActor.distanceMeters;
        require(!placeMapTrafficActorNear(humanActor, 4.0, 10000.0, 10000.0, 1.0, 0.01),
                "actors outside the configured spawn radius are rejected");
        requireNear(humanActor.distanceMeters, previousHumanDistance,
                    "rejected spawn leaves existing actor state unchanged");
        MapTrafficActor endClampedHuman = humanActor;
        require(placeMapTrafficActorNear(endClampedHuman, 10.0, humanSpawnCenter->position[0],
                                         humanSpawnCenter->position[1], 100.0, 0.01),
                "human actor spawn accepts a route endpoint margin");
        requireNear(endClampedHuman.distanceMeters, 9.99,
                    "human actor spawn remains just before an open route endpoint");
        MapTrafficActor unusableShortRoute = humanActor;
        unusableShortRoute.distanceMeters = 3.0;
        require(!placeMapTrafficActorNearLooping(
                    unusableShortRoute, 4.0, humanSpawnCenter->position[0],
                    humanSpawnCenter->position[1], 100.0, unusableShortRoute.route.totalLength),
                "open routes fully consumed by endpoint margins are rejected");
        requireNear(unusableShortRoute.distanceMeters, 3.0,
                    "rejected short-route spawn leaves actor state unchanged");
        const double previousSpawnDistance = humanActor.distanceMeters;
        bool invalidSpawnRejected = false;
        try {
            static_cast<void>(placeMapTrafficActorNear(
                humanActor, std::numeric_limits<double>::quiet_NaN(), humanSpawnCenter->position[0],
                humanSpawnCenter->position[1], 1.0));
        } catch (const std::invalid_argument&) {
            invalidSpawnRejected = true;
        }
        require(invalidSpawnRejected && humanActor.distanceMeters == previousSpawnDistance,
                "invalid spawn values are rejected without changing actor state");

        MapTrafficRouteNetwork reverseNetwork;
        reverseNetwork.addTileSplines({makeSpline(30, 0, 31, 0.0)}, 0, 0);
        reverseNetwork.addTileSplines({makeSpline(31, 0, 30, 10.0)}, 0, 0);
        reverseNetwork.finalize();
        const auto reverseRoute = reverseNetwork.buildRoute(30);
        require(reverseRoute.has_value() && reverseRoute->segments.size() == 2 &&
                    reverseRoute->segments[1].reversed,
                "route records reversed traversal of a reciprocal spline");
        const auto reversePose =
            sampleMapTrafficRoute(*reverseRoute, 12.0, mapTrafficLaneOffsetMeters(false, 1.0));
        require(reversePose.has_value(), "reverse-traversed actor pose is sampled");
        requireNear(reversePose->headingRadians, std::acos(-1.0),
                    "actor heading follows reversed spline traversal");
        requireNear(reversePose->position[0], 4.0,
                    "positive lane offset remains right of reversed travel");
        const auto leftHandReversePose =
            sampleMapTrafficRoute(*reverseRoute, 12.0, mapTrafficLaneOffsetMeters(true, 1.0));
        require(leftHandReversePose.has_value(), "left-hand reverse actor pose is sampled");
        requireNear(leftHandReversePose->position[0], 6.0,
                    "left-hand lane offset uses the opposite side of reversed travel");

        MapTrafficActor actor;
        actor.route = *route;
        actor.distanceMeters = 9.0;
        actor.speedMetersPerSecond = 4.0;
        require(advanceMapTrafficActor(actor, 1.0), "actor remains on an open route");
        requireNear(actor.distanceMeters, 13.0, "actor advances by speed times elapsed time");
        const auto advancedPose =
            sampleMapTrafficRoute(actor.route, actor.distanceMeters, actor.lateralOffsetMeters);
        require(advancedPose.has_value() && advancedPose->splineId == 11,
                "advanced actor pose remains on the linked route");
        requireNear(advancedPose->position[1], 619.0, "advanced actor position follows the spline");
        MapTrafficActor endingActor = actor;
        endingActor.distanceMeters = 18.0;
        endingActor.speedMetersPerSecond = 1.5;
        std::vector<MapTrafficActor> population{actor, endingActor};
        require(advanceMapTrafficActors(population, 0.5) == 0 && population.size() == 2,
                "population update advances actors without removing those still on route");
        requireNear(population.front().distanceMeters, 15.0,
                    "population update advances each actor by elapsed time");
        require(advanceMapTrafficActors(population, 1.0) == 1 && population.size() == 1,
                "population update removes actors that reach open-route endpoints");
        requireNear(population.front().distanceMeters, 19.0,
                    "remaining population actor retains its independently advanced position");
        const double positionBeforeInvalidUpdate = population.front().distanceMeters;
        bool invalidPopulationElapsedRejected = false;
        try {
            static_cast<void>(advanceMapTrafficActors(population, -0.1));
        } catch (const std::invalid_argument&) {
            invalidPopulationElapsedRejected = true;
        }
        require(invalidPopulationElapsedRejected &&
                    population.front().distanceMeters == positionBeforeInvalidUpdate,
                "invalid population time is rejected without changing actor state");
        MapTrafficActor invalidPopulationActor = actor;
        invalidPopulationActor.speedMetersPerSecond = -1.0;
        std::vector<MapTrafficActor> invalidPopulation{actor, invalidPopulationActor};
        const double firstActorDistance = invalidPopulation.front().distanceMeters;
        bool invalidActorRejected = false;
        try {
            static_cast<void>(advanceMapTrafficActors(invalidPopulation, 0.5));
        } catch (const std::invalid_argument&) {
            invalidActorRejected = true;
        }
        require(invalidActorRejected && invalidPopulation.size() == 2 &&
                    invalidPopulation.front().distanceMeters == firstActorDistance,
                "invalid actor state rejects population update without partial advancement");
        actor.distanceMeters = 19.0;
        actor.speedMetersPerSecond = 3.0;
        require(!advanceMapTrafficActor(actor, 1.0),
                "actor reports leaving an open route at its endpoint");
        requireNear(actor.distanceMeters, 20.0, "open route clamps at its endpoint");
        actor.route = *route;
        actor.distanceMeters = 18.0;
        actor.speedMetersPerSecond = 5.0;
        require(advanceMapTrafficActorLooping(actor, 1.0),
                "looping actor remains active after reaching an open-route endpoint");
        requireNear(actor.distanceMeters, 3.0,
                    "generic open-route looping retains its existing wrap behavior");
        bool invalidElapsedRejected = false;
        try {
            static_cast<void>(advanceMapTrafficActor(actor, -0.1));
        } catch (const std::invalid_argument&) {
            invalidElapsedRejected = true;
        }
        require(invalidElapsedRejected, "negative actor update time is rejected");

        MapSplinePlacement first = makeSpline(20, 21, 21, 0.0);
        MapSplinePlacement second = makeSpline(21, 20, 20, 10.0);
        std::unordered_map<int, MapSplinePlacementReference> loopSplines{{20, {first, 0, 0}},
                                                                         {21, {second, 0, 0}}};
        const MapSplineChainResolver loopResolver =
            [&loopSplines](int id) -> std::optional<MapSplinePlacementReference> {
            const auto found = loopSplines.find(id);
            return found == loopSplines.end()
                       ? std::nullopt
                       : std::optional<MapSplinePlacementReference>(found->second);
        };
        const auto loop = buildMapTrafficRoute(loopSplines.at(20), loopResolver);
        require(loop.has_value() && loop->closed && loop->segments.size() == 2,
                "reciprocal cycle closes without duplicating its first segment");
        MapTrafficRouteNetwork closedNetwork;
        closedNetwork.addTileSplines({first, second}, 0, 0);
        closedNetwork.finalize();
        require(closedNetwork.routeStartSplineIds() == std::vector<int>({20}),
                "closed routes select one stable spline ID instead of every segment");
        const auto closedEndpoints = closedNetwork.endpointStatus(20);
        require(closedEndpoints.has_value() && closedEndpoints->startConnected &&
                    closedEndpoints->endConnected,
                "closed routes have no unjoined endpoint markers");
        actor.route = *loop;
        actor.distanceMeters = 18.0;
        actor.speedMetersPerSecond = 5.0;
        require(advanceMapTrafficActor(actor, 1.0), "actor remains on a closed route");
        requireNear(actor.distanceMeters, 3.0, "closed route wraps actor distance");
        const auto closedSpawnCenter = sampleMapTrafficRoute(*loop, 2.0, 0.0);
        MapTrafficActor closedSpawnActor =
            makeMapTrafficActor(*loop, "Humans\\closed_path.hum", 1.2, 0.0, false);
        require(closedSpawnCenter.has_value() &&
                    placeMapTrafficActorNearLooping(closedSpawnActor, 22.0,
                                                    closedSpawnCenter->position[0],
                                                    closedSpawnCenter->position[1], 0.0, 1.0),
                "actors spawn near the requested center on closed routes");
        requireNear(closedSpawnActor.distanceMeters, 2.0,
                    "closed route spawn distances wrap by total route length");

        MapTrafficRouteNetwork ambiguousNetwork;
        ambiguousNetwork.addTileSplines({makeSpline(10, 0, 11, 6.0)}, 1, 2);
        ambiguousNetwork.addTileSplines({makeSpline(11, 10, 0, 16.0)}, 1, 2);
        ambiguousNetwork.addTileSplines({makeSpline(11, 10, 0, 16.0)}, 1, 3);
        ambiguousNetwork.finalize();
        require(!ambiguousNetwork.buildRoute(11),
                "ambiguous spline IDs cannot be selected as route starts");
        const auto truncatedRoute = ambiguousNetwork.buildRoute(10);
        require(truncatedRoute.has_value() && truncatedRoute->segments.size() == 1,
                "ambiguous linked IDs terminate a route safely");
        const auto ambiguousEndpoints = ambiguousNetwork.endpointStatus(10);
        require(ambiguousEndpoints.has_value() && !ambiguousEndpoints->endConnected,
                "an ambiguous linked spline is exposed as an unjoined endpoint");
        std::cout << "MAP_TRAFFIC_SPAWN_PROBE=PASS AI_ROUTE_SPAWNS=" << verifiedAiSpawns
                  << " HUMAN_ROUTE_SPAWNS=" << verifiedHumanSpawns
                  << " AI_POPULATION_SPAWNS=" << verifiedAiPopulationSpawns
                  << " HUMAN_POPULATION_SPAWNS=" << verifiedHumanPopulationSpawns << '\n';
    } catch (const std::exception& error) {
        std::cerr << "map traffic runtime probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
