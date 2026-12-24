#include "MapTrafficRuntimeProbeSupport.h"

namespace openbus::traffic_probe {

void verifyRearAxleTrafficPose() {
    using namespace openbus::map;
    for (const double direction : {-1.0, 1.0}) {
        MapTrafficRouteSegment approach{{makeSpline(3200, 0, 0, -40.0), 0, 0}};
        approach.spline.placement.localX = 0.0;
        approach.spline.placement.elevation = 0.0;
        approach.spline.placement.length = 40.0;
        MapTrafficRouteSegment turn;
        constexpr double radius = 8.0;
        for (int step = 0; step <= 64; ++step) {
            const double angle = std::numbers::pi * 0.5 * step / 64.0;
            turn.points.push_back(
                {direction * radius * (1.0 - std::cos(angle)), radius * std::sin(angle), 0.0});
        }
        double turnLength = 0.0;
        for (std::size_t index = 1; index < turn.points.size(); ++index) {
            turnLength += std::hypot(turn.points[index][0] - turn.points[index - 1][0],
                                     turn.points[index][1] - turn.points[index - 1][1]);
        }
        MapTrafficRouteSegment exit{{makeSpline(3201, 0, 0, radius), 0, 0}};
        exit.spline.placement.localX = direction * radius;
        exit.spline.placement.elevation = 0.0;
        exit.spline.placement.rotationDegrees = direction * 90.0;
        exit.spline.placement.length = 40.0;
        MapTrafficRoute route;
        route.segments = {approach, turn, exit};
        route.cumulativeEndDistances = {40.0, 40.0 + turnLength, 80.0 + turnLength};
        route.totalLength = route.cumulativeEndDistances.back();
        const double turnSpeedCheckDistance = 40.0 + turnLength * 0.5;
        const double carTurnSpeed =
            mapTrafficCurveSpeedLimit(route, turnSpeedCheckDistance, 12.0, 0.0, 4.5);
        const double truckTurnSpeed =
            mapTrafficCurveSpeedLimit(route, turnSpeedCheckDistance, 12.0, 0.0, 9.0);
        const double busTurnSpeed =
            mapTrafficCurveSpeedLimit(route, turnSpeedCheckDistance, 12.0, 0.0, 12.0);
        require(busTurnSpeed < truckTurnSpeed && truckTurnSpeed < carTurnSpeed &&
                    busTurnSpeed > carTurnSpeed * 0.88,
                "longer vehicles slow modestly more than cars on the same curve");
        auto actor = makeMapTrafficActor(route, "rear-axle.ovh", 4.0, 0.0, false);
        actor.lengthMeters = 12.0;
        actor.widthMeters = 2.4;
        actor.rearAxleOffsetMeters = -3.0;
        for (double distance : {0.0, 20.0, 40.0, 44.0, 48.0, 53.0, 60.0}) {
            const auto body = sampleMapTrafficActorPose(actor, distance);
            require(body.has_value(), "rear-axle vehicle pose can be sampled");
            if (distance >= 3.0) {
                const auto axle = sampleMapTrafficRoute(route, distance - 3.0, 0.0);
                require(axle.has_value(), "rear axle route pose can be sampled");
                requireNear(body->position[0] - 3.0 * std::sin(body->headingRadians),
                            axle->position[0], "rear axle follows the route horizontally");
                requireNear(body->position[1] - 3.0 * std::cos(body->headingRadians),
                            axle->position[1], "rear axle follows the route longitudinally");
                requireNear(body->headingRadians,
                            mapTrafficRouteTravelHeadingRadians(route, distance - 3.0, 0.0),
                            "body heading follows the rear axle tangent");
            } else {
                const auto origin = sampleMapTrafficRoute(route, distance, 0.0);
                require(origin.has_value(), "route origin can be sampled");
                requireNear(body->position[0], origin->position[0],
                            "rear axle extrapolates before an open route");
                requireNear(body->position[1], origin->position[1],
                            "open-route entry retains the vehicle origin");
            }
        }
        const auto body = sampleMapTrafficActorPose(actor, 48.0);
        const auto centerline = sampleMapTrafficRoute(route, 48.0, 0.0);
        require(body && centerline &&
                    std::abs(std::remainder(body->headingRadians - centerline->headingRadians,
                                            2.0 * std::numbers::pi)) > 0.25,
                "a long vehicle pivots around its rear axle rather than its route center");

        actor.distanceMeters = 44.0;
        actor.speedMetersPerSecond = 4.0;
        const auto start = sampleMapTrafficActorPose(actor, actor.distanceMeters);
        const auto future = sampleMapTrafficActorPose(actor, actor.distanceMeters + 2.0);
        const auto oldFuture = sampleMapTrafficRoute(route, actor.distanceMeters + 2.0, 0.0);
        require(start && future && oldFuture, "turning collision test samples body poses");
        const MapTrafficObstacle startBody{*start, actor.lengthMeters, actor.widthMeters};
        const MapTrafficObstacle futureBody{*future, actor.lengthMeters, actor.widthMeters};
        const MapTrafficObstacle oldFutureBody{*oldFuture, actor.lengthMeters, actor.widthMeters};
        std::optional<MapTrafficObstacle> obstacle;
        for (double x = -12.0; x <= 12.0 && !obstacle; x += 0.25) {
            for (double y = -8.0; y <= 16.0; y += 0.25) {
                MapTrafficPose obstaclePose;
                obstaclePose.position = {x, y, 0.0};
                const MapTrafficObstacle candidate{obstaclePose, 0.25, 0.25};
                if (mapTrafficHasClearance(startBody, {candidate}, 0.1) &&
                    !mapTrafficHasClearance(futureBody, {candidate}, 0.0) &&
                    mapTrafficHasClearance(oldFutureBody, {candidate}, 0.0)) {
                    obstacle = candidate;
                    break;
                }
            }
        }
        require(obstacle.has_value(), "turning vehicle has a swept-body obstacle");
        for (int frame = 0; frame < 60; ++frame) {
            advanceMapTrafficDriving({&actor}, {*obstacle}, 0.05);
            const auto pose = sampleMapTrafficActorPose(actor, actor.distanceMeters);
            require(pose && mapTrafficHasClearance({*pose, actor.lengthMeters, actor.widthMeters},
                                                   {*obstacle}, 0.0),
                    "rear-axle turn preserves physical body clearance");
        }
        require(actor.distanceMeters < 46.0,
                "swept collision stops the rear-axle vehicle before its body reaches an obstacle");
    }
    MapTrafficRouteSegment loop;
    constexpr double radius = 20.0;
    for (int step = 0; step <= 128; ++step) {
        const double angle = 2.0 * std::numbers::pi * step / 128.0;
        loop.points.push_back({radius * (1.0 - std::cos(angle)), radius * std::sin(angle), 0.0});
    }
    double length = 0.0;
    for (std::size_t index = 1; index < loop.points.size(); ++index) {
        length += std::hypot(loop.points[index][0] - loop.points[index - 1][0],
                             loop.points[index][1] - loop.points[index - 1][1]);
    }
    MapTrafficRoute loopRoute;
    loopRoute.segments = {loop};
    loopRoute.cumulativeEndDistances = {length};
    loopRoute.totalLength = length;
    loopRoute.closed = true;
    auto loopActor = makeMapTrafficActor(loopRoute, "loop-rear-axle.ovh", 4.0, 0.0, false);
    loopActor.rearAxleOffsetMeters = -3.0;
    const auto body = sampleMapTrafficActorPose(loopActor, 1.0);
    const auto axle = sampleMapTrafficRoute(loopRoute, length - 2.0, 0.0);
    require(body && axle, "rear axle samples across a closed route seam");
    requireNear(body->position[0] - 3.0 * std::sin(body->headingRadians), axle->position[0],
                "rear axle wraps across the loop horizontally");
    requireNear(body->position[1] - 3.0 * std::cos(body->headingRadians), axle->position[1],
                "rear axle wraps across the loop longitudinally");
    loopActor.rearAxleOffsetMeters = std::numeric_limits<double>::quiet_NaN();
    bool rejectedInvalidOffset = false;
    try {
        (void)sampleMapTrafficActorPose(loopActor, 1.0);
    } catch (const std::invalid_argument&) {
        rejectedInvalidOffset = true;
    }
    require(rejectedInvalidOffset, "non-finite rear axle offsets are rejected");
}

void verifyTrafficWaterClearance() {
    using namespace openbus::map;
    MapTrafficRouteSegment segment;
    segment.spline.placement = makeSpline(1, 0, 0, 10.0);
    segment.spline.placement.elevation = -0.1;
    segment.pathHeightMeters = 0.1;

    WaterData water;
    water.surfaces.push_back({{0.0F, 0.0F, 0.0F, 0.0F}});
    require(!mapTrafficRouteSegmentClearsWater(segment, water, OMSI_TILE_SIZE_METERS),
            "traffic lane at water level must not be used");

    segment.pathHeightMeters = 0.5;
    require(mapTrafficRouteSegmentClearsWater(segment, water, OMSI_TILE_SIZE_METERS),
            "traffic lane above water must remain usable");
    require(mapTrafficRouteSegmentClearsWater(segment, WaterData{}, OMSI_TILE_SIZE_METERS),
            "traffic lane in a tile without water must remain usable");

    segment.spline.placement.elevation = 0.5;
    segment.pathHeightMeters = 0.0;
    segment.spline.placement.gradientStart = 0.0;
    segment.spline.placement.gradientEnd = -20.0;
    require(!mapTrafficRouteSegmentClearsWater(segment, water, OMSI_TILE_SIZE_METERS),
            "traffic lane that crosses below water must be excluded");

    MapTrafficRouteSegment junctionPath;
    junctionPath.spline.tileX = 0;
    junctionPath.spline.tileY = 0;
    junctionPath.points = {{{2.0, 10.0, -0.5}}, {{12.0, 10.0, -0.5}}};
    require(!mapTrafficRouteSegmentClearsWater(junctionPath, water, OMSI_TILE_SIZE_METERS),
            "scenery junction paths below water must also be excluded");
    junctionPath.points = {{{30.0, 270.0, 0.0}}, {{31.0, 270.0, 0.0}}};
    water.surfaces[0].heights = {-5.0F, -5.0F, 1.25F, -5.0F};
    require(!mapTrafficRouteSegmentClearsWater(junctionPath, water, OMSI_TILE_SIZE_METERS),
            "traffic clearance uses the raised north-west water corner");
    water.surfaces[0].heights = {-5.0F, -5.0F, -5.0F, 1.25F};
    require(mapTrafficRouteSegmentClearsWater(junctionPath, water, OMSI_TILE_SIZE_METERS),
            "traffic clearance does not swap north-east and north-west water corners");
}

void verifyDrivingBehavior(bool simultaneousPointMerge, bool reverseMergeActors) {
    using namespace openbus::map;
    const auto straight = [](int id, double x, double y, double heading, double length) {
        MapTrafficRouteSegment segment{{makeSpline(id, 0, 0, y), 0, 0}};
        segment.spline.placement.localX = x;
        segment.spline.placement.elevation = 0.0;
        segment.spline.placement.rotationDegrees = heading;
        segment.spline.placement.length = length;
        return segment;
    };
    const auto oneSegment = [](const MapTrafficRouteSegment& segment) {
        MapTrafficRoute route;
        route.segments = {segment};
        route.totalLength = segment.spline.placement.length;
        route.cumulativeEndDistances = {route.totalLength};
        return route;
    };
    {
        MapTrafficRouteSegment approach = straight(2300, 0.0, -20.0, 0.0, 20.0);
        MapTrafficRouteSegment junction;
        junction.points = {{0.0, 0.0, 0.0}, {0.0, 4.0, 0.0}};
        const auto routeWithExit = [&](double outgoingHeading) {
            MapTrafficRoute route;
            route.segments = {approach, junction, straight(2301, 0.0, 4.0, outgoingHeading, 30.0)};
            route.cumulativeEndDistances = {20.0, 24.0, 54.0};
            route.totalLength = 54.0;
            return route;
        };
        MapTrafficActor shallowRight;
        shallowRight.route = routeWithExit(15.0);
        require(mapTrafficActorTurnSignal(shallowRight) == MapTrafficTurnSignal::Right &&
                    mapTrafficActorTurnSignal(shallowRight, 10.0) == MapTrafficTurnSignal::None,
                "a shallow selected junction exit signals right within the approach lookahead");
        shallowRight.distanceMeters = 10.0;
        require(mapTrafficActorTurnSignal(shallowRight, 10.0) == MapTrafficTurnSignal::Right,
                "a junction signal activates exactly at its lookahead boundary");
        shallowRight.distanceMeters = 21.0;
        require(mapTrafficActorTurnSignal(shallowRight) == MapTrafficTurnSignal::Right,
                "a junction turn signal remains active while the vehicle crosses the junction");
        shallowRight.distanceMeters = 26.25;
        require(mapTrafficActorTurnSignal(shallowRight) == MapTrafficTurnSignal::Right,
                "a junction signal remains active until the rear clears the junction");
        shallowRight.distanceMeters = 27.0;
        require(mapTrafficActorTurnSignal(shallowRight) == MapTrafficTurnSignal::None,
                "a junction turn signal clears after the vehicle exits the junction");
        shallowRight.route.closed = true;
        shallowRight.distanceMeters = 50.0;
        require(mapTrafficActorTurnSignal(shallowRight, 24.0) == MapTrafficTurnSignal::Right &&
                    mapTrafficActorTurnSignal(shallowRight, 23.0) == MapTrafficTurnSignal::None,
                "a closed route signals a turn across its loop boundary");
        shallowRight.route.closed = false;
        shallowRight.route.loopStartDistance = 10.0;
        require(mapTrafficActorTurnSignal(shallowRight, 14.0) == MapTrafficTurnSignal::Right &&
                    mapTrafficActorTurnSignal(shallowRight, 13.0) == MapTrafficTurnSignal::None,
                "a route with a loop prefix signals turns in its repeated section");

        MapTrafficActor shallowLeft;
        shallowLeft.route = routeWithExit(345.0);
        require(mapTrafficActorTurnSignal(shallowLeft) == MapTrafficTurnSignal::Left,
                "a shallow selected junction exit signals left");

        MapTrafficRoute directTurnRoute;
        directTurnRoute.segments = {approach, straight(2302, 0.0, 0.0, 90.0, 30.0)};
        directTurnRoute.cumulativeEndDistances = {20.0, 50.0};
        directTurnRoute.totalLength = 50.0;
        MapTrafficActor directTurn;
        directTurn.route = std::move(directTurnRoute);
        require(mapTrafficActorTurnSignal(directTurn) == MapTrafficTurnSignal::Right,
                "a sharp outgoing road signals by its selected route direction");
        directTurn.distanceMeters = 10.0;
        require(mapTrafficActorTurnSignal(directTurn, 10.0) == MapTrafficTurnSignal::Right &&
                    mapTrafficActorTurnSignal(directTurn, 9.99) == MapTrafficTurnSignal::None,
                "a direct road turn respects its exact lookahead boundary");
        directTurn.distanceMeters = 22.25;
        require(mapTrafficActorTurnSignal(directTurn, 0.0) == MapTrafficTurnSignal::Right,
                "a direct road turn signals until the rear clears the boundary");
        directTurn.distanceMeters = 22.26;
        require(mapTrafficActorTurnSignal(directTurn) == MapTrafficTurnSignal::None,
                "a direct road turn clears after the rear passes the boundary");
        MapTrafficActor nearestTurn;
        nearestTurn.route.segments = {approach, straight(2308, 0.0, 0.0, 270.0, 20.0), junction,
                                      straight(2309, 0.0, 4.0, 0.0, 30.0)};
        nearestTurn.route.cumulativeEndDistances = {20.0, 40.0, 44.0, 74.0};
        nearestTurn.route.totalLength = 74.0;
        nearestTurn.distanceMeters = 10.0;
        require(mapTrafficActorTurnSignal(nearestTurn, 40.0) == MapTrafficTurnSignal::Left,
                "a nearer road turn takes precedence over a later junction turn");
        MapTrafficRouteSegment thresholdExit = straight(2305, 0.0, 0.0, 35.0, 30.0);
        MapTrafficRoute thresholdRoute;
        thresholdRoute.segments = {approach, thresholdExit};
        thresholdRoute.cumulativeEndDistances = {20.0, 50.0};
        thresholdRoute.totalLength = 50.0;
        MapTrafficActor thresholdTurn;
        thresholdTurn.route = std::move(thresholdRoute);
        require(mapTrafficActorTurnSignal(thresholdTurn) == MapTrafficTurnSignal::Right,
                "a distinct outgoing road signals once its direction change exceeds 30 degrees");
        MapTrafficRouteSegment slightExit = straight(2306, 0.0, 0.0, 20.0, 30.0);
        MapTrafficRoute slightRoute;
        slightRoute.segments = {approach, slightExit};
        slightRoute.cumulativeEndDistances = {20.0, 50.0};
        slightRoute.totalLength = 50.0;
        MapTrafficActor slightTurn;
        slightTurn.route = std::move(slightRoute);
        require(mapTrafficActorTurnSignal(slightTurn) == MapTrafficTurnSignal::None,
                "a shallow non-junction spline transition does not trigger a turn signal");

        MapTrafficRoute continuousRoute;
        continuousRoute.segments = {approach, straight(2303, 0.0, 0.0, 0.0, 30.0)};
        continuousRoute.cumulativeEndDistances = {20.0, 50.0};
        continuousRoute.totalLength = 50.0;
        MapTrafficActor continuousBend;
        continuousBend.route = std::move(continuousRoute);
        require(mapTrafficActorTurnSignal(continuousBend) == MapTrafficTurnSignal::None,
                "a smooth road continuation does not trigger a turn signal");
        MapTrafficRouteSegment curvedSignalSegment = straight(2307, 0.0, 0.0, 0.0, 35.0);
        curvedSignalSegment.spline.placement.radius = 50.0;
        MapTrafficRoute curvedRoute = oneSegment(curvedSignalSegment);
        MapTrafficActor curvedRoad;
        curvedRoad.route = std::move(curvedRoute);
        require(mapTrafficActorTurnSignal(curvedRoad) == MapTrafficTurnSignal::None,
                "a continuous bend within one spline does not trigger a turn signal");

        MapTrafficRouteSegment adjacentLane = straight(2304, 0.0, 0.0, 0.0, 30.0);
        adjacentLane.pathLateralMeters = 3.5;
        adjacentLane.splineDistanceAtRouteStartMeters = 20.0;
        MapTrafficRoute laneChangeRoute;
        laneChangeRoute.segments = {straight(2304, 0.0, -20.0, 0.0, 20.0), adjacentLane};
        laneChangeRoute.cumulativeEndDistances = {20.0, 50.0};
        laneChangeRoute.totalLength = 50.0;
        MapTrafficActor laneChange;
        laneChange.route = std::move(laneChangeRoute);
        require(mapTrafficActorTurnSignal(laneChange) == MapTrafficTurnSignal::Right,
                "crossing into an adjacent route lane signals even without a heading change");
        require(mapTrafficActorTurnSignal(laneChange, 19.99) == MapTrafficTurnSignal::None,
                "an adjacent lane change does not signal outside its lookahead");
    }
    MapTrafficRouteSegment longStraight = straight(1899, 12.0, -7.0, 23.0, 35.0);
    longStraight.sceneryPathIndex = 0;
    longStraight.trafficSignal = MapTrafficSignalSchedule{10.0, {{0, 5.0}, {6, 5.0}}};
    const MapTrafficRoute unsplitStraightRoute = oneSegment(longStraight);
    const MapTrafficRoute splitStraightRoute = subdivideMapTrafficRoute(unsplitStraightRoute);
    require(splitStraightRoute.segments.size() == 3 &&
                splitStraightRoute.cumulativeEndDistances[0] == 10.0 &&
                splitStraightRoute.cumulativeEndDistances[1] == 20.0 &&
                splitStraightRoute.segments.front().trafficSignal.has_value() &&
                !splitStraightRoute.segments[1].trafficSignal.has_value() &&
                !splitStraightRoute.segments[2].trafficSignal.has_value(),
            "long straight splines split at 10 m intervals with signals kept at the route start");
    MapTrafficRoute closedSignalRoute = splitStraightRoute;
    closedSignalRoute.closed = true;
    require(mapTrafficRouteSpawnCandidates(closedSignalRoute, 4.5).empty(),
            "road traffic does not spawn inside a subdivided signalized spline");
    const auto splitStopPosition =
        mapTrafficRoutePositionOnSpline(splitStraightRoute, 1899, 0, 15.0);
    require(splitStopPosition && splitStopPosition->segmentIndex == 1,
            "passenger stops project onto the correct subdivided spline segment");
    requireNear(splitStopPosition->distanceMeters, 15.0,
                "passenger stop route distance includes its within-spline offset");
    MapTrafficRouteSegment ordinarySpline = longStraight;
    ordinarySpline.sceneryPathIndex.reset();
    require(mapTrafficSegmentMatchesTimetablePath(ordinarySpline, 1899, 3) &&
                !mapTrafficSegmentMatchesTimetablePath(longStraight, 1899, 3),
            "passenger stop segment lookup distinguishes spline and scenery paths");
    const auto ordinaryStopPosition =
        mapTrafficRoutePositionOnSpline(oneSegment(ordinarySpline), 1899, 3, 15.0);
    require(ordinaryStopPosition && ordinaryStopPosition->distanceMeters == 15.0,
            "ordinary spline passenger stops do not require a scenery path index");
    require(!mapTrafficRoutePositionOnSpline(unsplitStraightRoute, 1899, 3, 15.0),
            "scenery passenger stops require the matching scenery path index");
    MapTrafficRouteSegment reversedSpline = longStraight;
    reversedSpline.reversed = true;
    const auto reversedStopPosition =
        mapTrafficRoutePositionOnSpline(oneSegment(reversedSpline), 1899, 0, 15.0);
    require(reversedStopPosition && reversedStopPosition->segmentIndex == 0,
            "passenger stops project onto reversed route segments");
    requireNear(reversedStopPosition->distanceMeters, 20.0,
                "reversed passenger stop offsets follow route travel direction");
    require(!mapTrafficRoutePositionOnSpline(splitStraightRoute, 1899, 0, 36.0),
            "passenger stop projection rejects positions outside the spline");
    for (const double distance : {0.0, 3.0, 10.0, 20.0, 28.0, 35.0}) {
        const auto originalPose = sampleMapTrafficRoute(unsplitStraightRoute, distance, 0.75);
        const auto splitPose = sampleMapTrafficRoute(splitStraightRoute, distance, 0.75);
        require(originalPose && splitPose &&
                    std::hypot(originalPose->position[0] - splitPose->position[0],
                               originalPose->position[1] - splitPose->position[1],
                               originalPose->position[2] - splitPose->position[2]) < 1.0e-8,
                "safe straight-spline subdivisions preserve their original positions");
        require(std::abs(std::remainder(originalPose->headingRadians - splitPose->headingRadians,
                                        2.0 * std::acos(-1.0))) < 1.0e-8,
                "safe straight-spline subdivisions preserve their original headings");
    }
    MapTrafficRouteSegment curvedSpline = straight(1898, 0.0, 0.0, 0.0, 35.0);
    curvedSpline.spline.placement.radius = 50.0;
    require(subdivideMapTrafficRoute(oneSegment(curvedSpline)).segments.size() == 1,
            "curved splines remain intact to avoid artificial heading transitions");
    MapTrafficRouteSegment junctionPath;
    junctionPath.points = {{0.0, 0.0, 0.0}, {0.0, 4.0, 0.0}};
    MapTrafficRouteSegment divergingStraight = straight(1897, 0.0, 0.0, 90.0, 30.0);
    MapTrafficRouteSegment unsignalizedLongStraight = longStraight;
    unsignalizedLongStraight.trafficSignal.reset();
    MapTrafficRoute mergeRoute;
    mergeRoute.segments = {unsignalizedLongStraight, junctionPath, divergingStraight};
    mergeRoute.cumulativeEndDistances = {35.0, 39.0, 69.0};
    mergeRoute.totalLength = 69.0;
    const MapTrafficRoute safeMergeRoute = subdivideMapTrafficRoute(mergeRoute);
    require(safeMergeRoute.segments.size() == 7 &&
                safeMergeRoute.cumulativeEndDistances[1] == 20.0 &&
                safeMergeRoute.cumulativeEndDistances[2] == 35.0 &&
                safeMergeRoute.segments[3].points.size() == 2 &&
                safeMergeRoute.cumulativeEndDistances[4] == 49.0 &&
                safeMergeRoute.cumulativeEndDistances[5] == 59.0,
            "merge approaches stay unsplit within 5 m while downstream diverging roads may split");
    const auto originalRouteSpawnCandidates = mapTrafficRouteSpawnCandidates(mergeRoute, 4.5);
    const auto subdividedRouteSpawnCandidates = mapTrafficRouteSpawnCandidates(safeMergeRoute, 4.5);
    require(originalRouteSpawnCandidates.size() == 2 &&
                subdividedRouteSpawnCandidates.size() == originalRouteSpawnCandidates.size(),
            "route validity still finds entry candidates after safe subdivision");
    for (std::size_t index = 0; index < originalRouteSpawnCandidates.size(); ++index) {
        requireNear(subdividedRouteSpawnCandidates[index].distanceMeters,
                    originalRouteSpawnCandidates[index].distanceMeters,
                    "subdivision preserves spawn candidates on the original spline span");
        require(subdividedRouteSpawnCandidates[index].tileX ==
                        originalRouteSpawnCandidates[index].tileX &&
                    subdividedRouteSpawnCandidates[index].tileY ==
                        originalRouteSpawnCandidates[index].tileY,
                "subdivision preserves spawn-candidate tile ownership");
    }
    const auto footprint = [](const MapTrafficActor& actor) {
        return MapTrafficObstacle{
            *sampleMapTrafficRoute(actor.route, actor.distanceMeters, actor.lateralOffsetMeters),
            actor.lengthMeters, actor.widthMeters};
    };
    require(mapTrafficPoseOnActiveTile({{10.0, 10.0, 0.0}, 0.0, 0}, {{0, 0}}) &&
                !mapTrafficPoseOnActiveTile({{OMSI_TILE_SIZE_METERS * 2.1, 10.0, 0.0}, 0.0, 0},
                                            {{0, 0}}),
            "map traffic tile gating admits only poses in the active tile set");
    const MapTrafficPose playerSpawnPose{{0.0, 0.0, 0.0}, 0.0, 0};
    require(mapTrafficSpawnInsideForwardExclusion(playerSpawnPose, 4.0, 2.0,
                                                  {{10.0, 0.0, 0.0}, 0.0, 0}, 2.0, 30.0) &&
                !mapTrafficSpawnInsideForwardExclusion(playerSpawnPose, 4.0, 2.0,
                                                       {{10.0, 4.0, 0.0}, 0.0, 0}, 2.0, 30.0) &&
                !mapTrafficSpawnInsideForwardExclusion(playerSpawnPose, 4.0, 2.0,
                                                       {{-5.0, 0.0, 0.0}, 0.0, 0}, 2.0, 30.0),
            "the player-front spawn exclusion covers only the forward corridor");
    requireNear(
        mapTrafficSpawnPriorityDistanceMeters(playerSpawnPose, {{10.0, 3.0, 0.0}, 0.0, 0}, 20.0),
        3.0, "spawn priority measures distance to the predicted travel path");
    requireNear(
        mapTrafficSpawnPriorityDistanceMeters(playerSpawnPose, {{-5.0, 0.0, 0.0}, 0.0, 0}, 20.0),
        5.0, "spawn priority also includes locations behind the player");
    MapTrafficSignalSchedule cycleSignal;
    cycleSignal.cycleDurationSeconds = 10.0;
    cycleSignal.phases = {{0, 3.0}, {6, 5.0}, {9, 2.0}};
    require(mapTrafficSignalStateAtTime(cycleSignal, 0.0) == 0 &&
                mapTrafficSignalStateAtTime(cycleSignal, 3.0) == 6 &&
                mapTrafficSignalStateAtTime(cycleSignal, 8.0) == 9 &&
                mapTrafficSignalStateAtTime(cycleSignal, 10.0) == 0,
            "signal phase schedule wraps at the configured cycle duration");
    const MapTrafficSignalSchedule signalWithCycleRemainder{10.0, {{0, 3.0}, {6, 5.0}}, false};
    require(mapTrafficSignalStateAtTime(signalWithCycleRemainder, 7.9) == 6 &&
                mapTrafficSignalStateAtTime(signalWithCycleRemainder, 8.0) == 6 &&
                mapTrafficSignalStateAtTime(signalWithCycleRemainder, 10.0) == 0,
            "the final configured traffic-light phase extends through the cycle remainder");
    const MapTrafficSignalSchedule explicitDarkPhase{10.0, {{0, 3.0}, {6, 5.0}, {12, 2.0}}, false};
    require(mapTrafficSignalStateAtTime(explicitDarkPhase, 8.0) == 12,
            "an explicitly configured OMSI off phase remains dark");
    MapTrafficRouteSegment signalWaitSegment = straight(1901, 0.0, 0.0, 0.0, 10.0);
    signalWaitSegment.trafficSignal = cycleSignal;
    MapTrafficActor signalWaiter;
    signalWaiter.route = oneSegment(signalWaitSegment);
    require(mapTrafficActorWaitingAtSignal(signalWaiter, 0.0) &&
                !mapTrafficActorWaitingAtSignal(signalWaiter, 3.0),
            "stuck diagnostics distinguish red-signal waits from stopped traffic");
    const auto redSignalStop = mapTrafficNextSignalStopDebugInfo(signalWaiter, 0.0);
    const auto greenSignalStop = mapTrafficNextSignalStopDebugInfo(signalWaiter, 3.0);
    require(redSignalStop.has_value() && redSignalStop->blocked && greenSignalStop.has_value() &&
                !greenSignalStop->blocked,
            "traffic signal debug data exposes the stop-line pose and active block state");
    MapTrafficRoute signalStopLineRoute;
    signalStopLineRoute.segments = {straight(1899, 0.0, 0.0, 0.0, 10.0),
                                    straight(1898, 0.0, 10.0, 0.0, 20.0)};
    signalStopLineRoute.segments.back().trafficSignal = cycleSignal;
    signalStopLineRoute.cumulativeEndDistances = {10.0, 30.0};
    signalStopLineRoute.totalLength = 30.0;
    auto shortSignalVehicle =
        makeMapTrafficActor(signalStopLineRoute, "short.ovh", 0.0, 0.0, false);
    auto longSignalVehicle = makeMapTrafficActor(signalStopLineRoute, "long.ovh", 0.0, 0.0, false);
    shortSignalVehicle.distanceMeters = 2.0;
    longSignalVehicle.distanceMeters = 2.0;
    shortSignalVehicle.lengthMeters = 4.0;
    longSignalVehicle.lengthMeters = 12.0;
    const auto shortSignalLine = mapTrafficNextSignalStopDebugInfo(shortSignalVehicle, 0.0);
    const auto longSignalLine = mapTrafficNextSignalStopDebugInfo(longSignalVehicle, 0.0);
    const auto expectedSignalLine = sampleMapTrafficRoute(signalStopLineRoute, 9.25, 0.0);
    require(shortSignalLine.has_value() && longSignalLine.has_value() &&
                expectedSignalLine.has_value() &&
                std::hypot(shortSignalLine->pose.position[0] - longSignalLine->pose.position[0],
                           shortSignalLine->pose.position[1] - longSignalLine->pose.position[1]) <
                    1.0e-6 &&
                std::hypot(shortSignalLine->pose.position[0] - expectedSignalLine->position[0],
                           shortSignalLine->pose.position[1] - expectedSignalLine->position[1]) <
                    1.0e-6,
            "signal stopline debug position stays fixed regardless of vehicle length");
    auto heldSignalProgram = std::make_shared<MapTrafficSignalProgram>();
    heldSignalProgram->cycleDurationSeconds = 10.0;
    heldSignalProgram->lights = {{{6, 5.0}, {0, 5.0}}};
    heldSignalProgram->approachDistancesMeters = {std::nullopt};
    heldSignalProgram->controlPoints = {{0, 3.0, true}};
    MapTrafficSignalController heldSignal(heldSignalProgram);
    heldSignal.advance(4.0, 0.0);
    requireNear(heldSignal.clockSeconds(), 3.0,
                "a conditional stop holds the clock when no vehicle requests its light");
    heldSignal.clearRequests();
    heldSignal.request(0);
    heldSignal.advance(1.0, 0.0);
    requireNear(heldSignal.clockSeconds(), 4.0,
                "a conditional stop releases when a vehicle requests its light");
    auto requestingController = std::make_shared<MapTrafficSignalController>(heldSignalProgram);
    MapTrafficSignalSchedule requestedSchedule;
    requestedSchedule.cycleDurationSeconds = 10.0;
    requestedSchedule.phases = heldSignalProgram->lights[0];
    requestedSchedule.hasConditionalOverrides = true;
    requestedSchedule.approachDistanceMeters = 0.0;
    requestedSchedule.program = heldSignalProgram;
    requestedSchedule.controller = requestingController;
    MapTrafficRouteSegment requestedSignalPath = straight(1900, 0.0, 0.0, 0.0, 10.0);
    requestedSignalPath.trafficSignal = requestedSchedule;
    auto requestingActor =
        makeMapTrafficActor(oneSegment(requestedSignalPath), "requesting-car.ovh", 0.0, 0.0, false);
    advanceMapTrafficSignalControllers({requestingController}, {&requestingActor}, 4.0, 0.0);
    requireNear(requestingController->clockSeconds(), 4.0,
                "a stopped actor at the linked signal line submits a traffic-light request");
    require(mapTrafficSignalStateAtTime(requestedSchedule, 4.0) == 6,
            "the active conditional phase is exposed for scenery signal rendering");

    auto jumpProgram = std::make_shared<MapTrafficSignalProgram>();
    jumpProgram->cycleDurationSeconds = 10.0;
    jumpProgram->lights = {{{0, 2.0}, {6, 3.0}, {9, 5.0}}};
    jumpProgram->approachDistancesMeters = {std::nullopt};
    jumpProgram->controlPoints = {{0, 1.0, true, 5.0}};
    MapTrafficSignalController unrequestedJump(jumpProgram);
    unrequestedJump.advance(2.0, 0.0);
    requireNear(unrequestedJump.clockSeconds(), 6.0,
                "an if_request jump skips to its target when the light has no request");
    MapTrafficSignalController requestedJump(jumpProgram);
    requestedJump.request(0);
    requestedJump.advance(2.0, 0.0);
    requireNear(requestedJump.clockSeconds(), 2.0,
                "an if_request jump does not fire while a vehicle requests its light");

    auto rewindProgram = std::make_shared<MapTrafficSignalProgram>();
    rewindProgram->cycleDurationSeconds = 10.0;
    rewindProgram->lights = {{{0, 2.0}, {6, 3.0}, {0, 5.0}}};
    rewindProgram->approachDistancesMeters = {std::nullopt};
    rewindProgram->controlPoints = {{0, 5.0, false, 1.0}};
    MapTrafficSignalController requestedRewind(rewindProgram);
    requestedRewind.request(0);
    requestedRewind.advance(5.5, 0.0);
    requireNear(requestedRewind.clockSeconds(), 1.5,
                "a requested backward jump rewinds the shared cycle clock");
    requestedRewind.advance(0.5, 0.0);
    requireNear(requestedRewind.clockSeconds(), 2.0,
                "a backward jump does not immediately retrigger while replaying its interval");

    auto changeoverStopProgram = std::make_shared<MapTrafficSignalProgram>();
    changeoverStopProgram->cycleDurationSeconds = 10.0;
    changeoverStopProgram->lights = {{{4, 5.0}, {6, 5.0}}};
    changeoverStopProgram->approachDistancesMeters = {std::nullopt};
    changeoverStopProgram->controlPoints = {{0, 2.0, true}};
    MapTrafficSignalController changeoverStop(changeoverStopProgram);
    changeoverStop.advance(3.0, 0.0);
    requireNear(changeoverStop.clockSeconds(), 3.0,
                "a conditional stop does not hold a red-yellow changeover");

    auto boundaryJumpProgram = std::make_shared<MapTrafficSignalProgram>();
    boundaryJumpProgram->cycleDurationSeconds = 10.0;
    boundaryJumpProgram->lights = {{{0, 5.0}, {6, 5.0}}};
    boundaryJumpProgram->approachDistancesMeters = {std::nullopt};
    boundaryJumpProgram->controlPoints = {{0, 0.0, true, 10.0}};
    MapTrafficSignalController boundaryJump(boundaryJumpProgram);
    boundaryJump.advance(0.1, 0.0);
    requireNear(boundaryJump.clockSeconds(), 0.1,
                "a jump to the cycle boundary does not freeze the signal clock");

    MapTrafficSignalController dayTimeAligned(jumpProgram);
    dayTimeAligned.advance(0.0, 12.0 * 60.0 * 60.0 + 2.5);
    requireNear(dayTimeAligned.clockSeconds(), 2.5,
                "signal cycle position initializes from the selected time of day");

    MapTrafficSignalSchedule darkSignalSchedule;
    darkSignalSchedule.cycleDurationSeconds = 10.0;
    darkSignalSchedule.phases = {{12, 10.0}};
    MapTrafficRouteSegment darkSignalPath = straight(1901, 0.0, 0.0, 0.0, 10.0);
    darkSignalPath.trafficSignal = darkSignalSchedule;
    auto darkSignalActor =
        makeMapTrafficActor(oneSegment(darkSignalPath), "dark-signal-car.ovh", 0.0, 0.0, false);
    require(!mapTrafficActorWaitingAtSignal(darkSignalActor, 0.0),
            "a dark traffic signal is permissive for vehicles");
    darkSignalActor.speedMetersPerSecond = 2.0;
    darkSignalActor.cruiseSpeedMetersPerSecond = 2.0;
    advanceMapTrafficDriving({&darkSignalActor}, {}, 0.5, 0.0);
    require(darkSignalActor.distanceMeters > 0.0,
            "vehicles continue across the stopline during the dark phase");

    MapTrafficLaneNetwork junction;
    for (int index = 0; index < 4; ++index) {
        junction.addSegment(straight(1090 + index, 1000.0 + index * 20.0, 1000.0, 0.0, 5.0));
    }
    junction.addSegment(straight(1001, 0.0, -40.0, 0.0, 40.0));
    junction.addSegment(straight(1002, 0.0, 0.0, 0.0, 40.0));
    for (const double radius : {-10.0, 10.0}) {
        MapTrafficRouteSegment turn;
        const double length = std::acos(-1.0) * 5.0;
        for (const auto& sample : tessellateMapSpline(0.0, 0.0, 0.0, length, radius)) {
            turn.points.push_back({sample.x, sample.y, 0.0});
        }
        junction.addSegment(turn);
        junction.addSegment(
            straight(radius < 0 ? 1003 : 1004, radius, 10.0, radius < 0 ? -90.0 : 90.0, 60.0));
    }
    junction.finalize();
    MapTrafficLaneNetwork splineTransitions;
    splineTransitions.addSegment(straight(1020, 0.0, -20.0, 0.0, 20.0));
    splineTransitions.addSegment(straight(1021, 0.2, 0.0, 10.0, 20.0));
    splineTransitions.finalize();
    const auto transitionRoute = splineTransitions.buildRoute(1020, 0, 0, 4.5);
    require(transitionRoute && transitionRoute->segments.size() == 2,
            "slightly misaligned but feasible spline endpoints remain connected");
    MapTrafficLaneNetwork requiredSequence;
    requiredSequence.addSegment(straight(1022, 0.0, 0.0, 0.0, 20.0));
    requiredSequence.addSegment(straight(1023, 0.0, 20.0, 0.0, 20.0));
    requiredSequence.finalize();
    require(!requiredSequence.buildRoute(1022, 0, 0, 0.0, {}, {1022, 1023, 1024}),
            "a required timetable path cannot succeed after reaching a shorter dead end");
    const auto disconnectedStop = requiredSequence.timetableStopPose(1023, 0, 5.0);
    require(disconnectedStop.has_value(),
            "a player stop can be sampled even when the complete AI route cannot be built");
    requireNear(disconnectedStop->position[1], 25.0,
                "a player stop uses its authored position on the individual spline");
    const auto roundedEndpoint = requiredSequence.timetableStopPose(1023, 0, 20.00001);
    require(roundedEndpoint.has_value(),
            "rounded timetable lengths still locate stops at a spline endpoint");
    require(!requiredSequence.timetableStopPose(1023, 0, 20.1),
            "a materially out-of-range stop offset is not clamped to the endpoint");
    require(!requiredSequence.timetableStopPose(1024, 0, 0.0),
            "missing player stop geometry is reported rather than fabricated");
    const auto completeRequiredSequence =
        requiredSequence.buildRoute(1022, 0, 0, 0.0, {}, {1022, 1023});
    require(completeRequiredSequence && completeRequiredSequence->segments.size() == 2,
            "an endpoint route succeeds when it completes the required timetable sequence");
    MapTrafficLaneNetwork intermediaryRequiredSequence;
    intermediaryRequiredSequence.addSegment(straight(1030, 0.0, 0.0, 0.0, 20.0));
    intermediaryRequiredSequence.addSegment(straight(1031, 0.0, 20.0, 0.0, 20.0));
    intermediaryRequiredSequence.addSegment(straight(1032, 0.0, 40.0, 0.0, 20.0));
    intermediaryRequiredSequence.finalize();
    require(!intermediaryRequiredSequence.buildRoute(1030, 0, 0, 0.0, {}, {1030, 1032}),
            "timetable checkpoints remain adjacent by default");
    const auto intermediaryMatchedRoute =
        intermediaryRequiredSequence.buildRoute(1030, 0, 0, 0.0, {}, {1030, 1032}, {}, true, true);
    require(intermediaryMatchedRoute && intermediaryMatchedRoute->segments.size() == 3 &&
                mapTrafficTimetablePathContainedInRouteInOrder(
                    {{1030, std::nullopt}, {1032, std::nullopt}},
                    {{1030, std::nullopt}, {1031, std::nullopt}, {1032, std::nullopt}}),
            "scheduled path search traverses connected intermediary lanes between checkpoints");
    const auto repeatedIntermediaryCheckpointRoute = intermediaryRequiredSequence.buildRoute(
        1030, 0, 0, 0.0, {}, {1030, 1030, 1032}, {}, true, true);
    require(repeatedIntermediaryCheckpointRoute &&
                repeatedIntermediaryCheckpointRoute->segments.size() == 3,
            "connected route search consumes consecutive duplicate timetable checkpoints");
    MapTrafficLaneNetwork outOfOrderWaypointNetwork;
    outOfOrderWaypointNetwork.addSegment(straight(1040, 0.0, 0.0, 0.0, 20.0));
    outOfOrderWaypointNetwork.addSegment(straight(1042, 0.0, 20.0, 0.0, 20.0));
    outOfOrderWaypointNetwork.addSegment(straight(1041, 0.0, 40.0, 0.0, 20.0));
    outOfOrderWaypointNetwork.addSegment(straight(1042, 0.0, 60.0, 0.0, 20.0));
    outOfOrderWaypointNetwork.addSegment(straight(1043, 0.0, 80.0, 0.0, 20.0));
    outOfOrderWaypointNetwork.finalize();
    const auto waypointConnectionGap =
        outOfOrderWaypointNetwork.nearestConnectionGap(1040, std::nullopt, 1041, std::nullopt);
    require(waypointConnectionGap && waypointConnectionGap->horizontalMeters == 20.0 &&
                waypointConnectionGap->verticalMeters == 0.0 &&
                waypointConnectionGap->headingAlignment > 0.99,
            "connection diagnostics report the closest directed endpoint gap and alignment");
    const auto outOfOrderWaypointRoute = outOfOrderWaypointNetwork.buildRoute(
        1040, 0, 0, 0.0, {}, {1040, 1041, 1042, 1043}, {}, true, true);
    require(outOfOrderWaypointRoute && outOfOrderWaypointRoute->segments.size() == 5 &&
                mapTrafficTimetablePathContainedInRouteInOrder(
                    {{1040, std::nullopt},
                     {1041, std::nullopt},
                     {1042, std::nullopt},
                     {1043, std::nullopt}},
                    [&] {
                        std::vector<MapTrafficRouteRequirement> routeRequirements;
                        for (const auto& segment : outOfOrderWaypointRoute->segments) {
                            routeRequirements.push_back(
                                {segment.spline.placement.splineId, segment.sceneryPathIndex});
                        }
                        return routeRequirements;
                    }()),
            "waypoint search can pass a later checkpoint before matching the required order");
    MapTrafficLaneNetwork timetableReverseRouteNetwork;
    timetableReverseRouteNetwork.addSegment(straight(1050, 0.0, 0.0, 0.0, 20.0));
    timetableReverseRouteNetwork.addSegment(straight(1051, 0.0, 40.0, 180.0, 20.0));
    timetableReverseRouteNetwork.addSegment(straight(1052, 0.0, 60.0, 180.0, 20.0));
    timetableReverseRouteNetwork.finalize();
    require(!timetableReverseRouteNetwork.buildRoute(1050, 0, 0, 0.0, {}, {1050, 1051, 1052}, {},
                                                     true, true),
            "schedule-directed reverse traversal is disabled by default");
    const auto timetableReverseRoute = timetableReverseRouteNetwork.buildRoute(
        1050, 0, 0, 0.0, {}, {1050, 1051, 1052}, {}, true, true, true);
    require(
        timetableReverseRoute && timetableReverseRoute->segments.size() == 3 &&
            timetableReverseRoute->segments[1].reversed &&
            timetableReverseRoute->segments[2].reversed,
        "scheduled route requirements can authorize reverse travel through a linked spline chain");
    const auto reverseRouteStart = sampleMapTrafficRoute(*timetableReverseRoute, 20.0, 0.0);
    const auto reverseRouteMiddle = sampleMapTrafficRoute(*timetableReverseRoute, 40.0, 0.0);
    require(reverseRouteStart && reverseRouteMiddle &&
                std::abs(reverseRouteStart->position[1] - 20.0) < 1.0e-6 &&
                std::abs(reverseRouteMiddle->position[1] - 40.0) < 1.0e-6,
            "schedule-directed reversed spline segments sample continuously at their joins");
    MapTrafficLaneNetwork repeatedTimetableSpline;
    repeatedTimetableSpline.addSegment(straight(1027, 0.0, 0.0, 0.0, 20.0));
    repeatedTimetableSpline.addSegment(straight(1028, 0.0, 20.0, 0.0, 20.0));
    repeatedTimetableSpline.addSegment(straight(1029, 0.0, 40.0, 0.0, 20.0));
    repeatedTimetableSpline.finalize();
    const auto repeatedSplineRoute = repeatedTimetableSpline.buildRoute(
        1027, 0, 0, 0.0, {}, {1027, 1027, 1028, 1028, 1029}, {47, 46, 24, 23, 0}, true);
    require(repeatedSplineRoute && repeatedSplineRoute->segments.size() == 3 &&
                repeatedSplineRoute->segments.back().spline.placement.splineId == 1029,
            "repeated timetable checkpoints on ordinary splines collapse to one route segment");
    MapTrafficLaneNetwork scheduledHeightStep;
    MapTrafficRouteSegment scheduledIncoming;
    scheduledIncoming.spline.placement.splineId = 1025;
    scheduledIncoming.points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}};
    scheduledIncoming.sceneryPathIndex = 3;
    MapTrafficRouteSegment scheduledOutgoing;
    scheduledOutgoing.spline.placement.splineId = 1026;
    scheduledOutgoing.points = {{0.1, 10.0, 1.98}, {0.1, 20.0, 2.18}};
    scheduledOutgoing.sceneryPathIndex = 7;
    scheduledHeightStep.addSegment(std::move(scheduledIncoming));
    scheduledHeightStep.addSegment(std::move(scheduledOutgoing));
    scheduledHeightStep.finalize();
    const auto unconstrainedHeightStepRoute = scheduledHeightStep.buildRoute(1025);
    require(unconstrainedHeightStepRoute && unconstrainedHeightStepRoute->segments.size() == 1,
            "ordinary road routing does not connect lanes with a large vertical step");
    const auto scheduledHeightStepRoute =
        scheduledHeightStep.buildRoute(1025, 0, 0, 0.0, {}, {1025, 1026}, {3, 7}, true);
    require(scheduledHeightStepRoute && scheduledHeightStepRoute->segments.size() == 2 &&
                scheduledHeightStepRoute->segments[1].points.front() ==
                    scheduledHeightStepRoute->segments[0].points.back() &&
                std::abs(scheduledHeightStepRoute->segments[1].points.back()[2] - 0.2) < 1.0e-8,
            "an exact timetable path selector may bridge a small authored vertical step");
    MapTrafficLaneNetwork sceneryTimetableRoute;
    auto invisibleRoadSpline = straight(15155, 0.0, 0.0, 0.0, 20.0);
    auto placedJunctionPath = straight(10129, 0.0, 20.0, 0.0, 20.0);
    sceneryTimetableRoute.addSegment(std::move(invisibleRoadSpline));
    sceneryTimetableRoute.addSegment(std::move(placedJunctionPath));
    sceneryTimetableRoute.finalize();
    const auto sceneryTimetableMatch =
        sceneryTimetableRoute.buildRoute(15155, 0, 0, 0.0, {}, {15155, 10129});
    require(sceneryTimetableMatch && sceneryTimetableMatch->segments.size() == 2 &&
                sceneryTimetableMatch->segments[1].spline.placement.splineId == 10129,
            "a placed scenery traffic path retains its map object ID for timetable matching");
    const auto beforeTransition = sampleMapTrafficRoute(*transitionRoute, 19.99, 0.0);
    const auto afterTransition = sampleMapTrafficRoute(*transitionRoute, 20.01, 0.0);
    require(beforeTransition && afterTransition &&
                std::hypot(beforeTransition->position[0] - afterTransition->position[0],
                           beforeTransition->position[1] - afterTransition->position[1]) < 0.05,
            "traffic position remains continuous across adjacent splines");
    const double headingChange = std::abs(std::remainder(
        afterTransition->headingRadians - beforeTransition->headingRadians, 2.0 * std::acos(-1.0)));
    require(headingChange < 0.02 &&
                std::abs(std::remainder(
                    mapTrafficHeadingToVehicleYawDegrees(afterTransition->headingRadians) -
                        mapTrafficHeadingToVehicleYawDegrees(beforeTransition->headingRadians),
                    360.0)) < 1.0,
            "vehicle heading and rendered yaw rotate smoothly across adjacent splines");
    require(junction.entryLanes() == std::vector<MapTrafficLaneStart>{{1001, 0}},
            "only an unconnected incoming lane is an entry, not internal or exit splines");
    MapTrafficLaneNetwork isolatedLane;
    isolatedLane.addSegment(straight(1005, 20.0, 20.0, 0.0, 20.0));
    isolatedLane.finalize();
    require(isolatedLane.entryLanes().empty(),
            "a spline with no connected continuation is never a vehicle spawn entry");
    require(isolatedLane.spawnLanes().empty() &&
                !isolatedLane.selectSpawnLane({0, std::nullopt, false}, 1).has_value(),
            "a spline with no connected continuation is never a road traffic spawn lane");
    MapTrafficLaneNetwork connectedSpawnLanes;
    connectedSpawnLanes.addSegment(straight(1010, 0.0, 0.0, 0.0, 20.0));
    connectedSpawnLanes.addSegment(straight(1011, 0.0, 20.0, 0.0, 20.0));
    connectedSpawnLanes.addSegment(straight(1012, 0.0, 40.0, 0.0, 20.0));
    connectedSpawnLanes.finalize();
    require(connectedSpawnLanes.entryLanes() == std::vector<MapTrafficLaneStart>{{1010, 0}} &&
                connectedSpawnLanes.spawnLanes() ==
                    std::vector<MapTrafficLaneStart>{{1010, 0}, {1011, 0}},
            "road traffic may start on connected internal lanes but not terminal dead ends");
    bool selectedInternalSpawnLane = false;
    for (std::size_t seed = 1; seed <= 64; ++seed) {
        selectedInternalSpawnLane |=
            connectedSpawnLanes.selectSpawnLane({0, std::nullopt, false}, seed) ==
            std::optional<MapTrafficLaneStart>{{1011, 0}};
    }
    require(selectedInternalSpawnLane,
            "seeded road spawn selection can choose a connected internal lane");
    for (std::size_t seed = 1; seed <= 64; ++seed) {
        const auto cachedSelection =
            connectedSpawnLanes.selectSpawnLane({0, std::nullopt, false}, seed);
        const auto referenceSelection =
            connectedSpawnLanes.selectSpawnLaneInTiles({0, std::nullopt, false}, seed, {{0, 0}});
        require(cachedSelection == referenceSelection,
                "cached spawn-lane filtering preserves the uncached weighted selection");
    }
    require(connectedSpawnLanes.selectSpawnLaneInTiles({0, std::nullopt, false}, 1, {{0, 0}})
                    .has_value() &&
                !connectedSpawnLanes.selectSpawnLaneInTiles({0, std::nullopt, false}, 1, {{5, 5}})
                     .has_value(),
            "local spawn lane selection excludes roads outside the streamed tile window");
    MapTrafficLaneNetwork streamedSpawnLanes;
    const auto addStreamedLanes = [&](int tile) {
        auto incoming = straight(1100 + tile * 2, 0.0, 0.0, 0.0, 20.0);
        auto outgoing = straight(1101 + tile * 2, 0.0, 20.0, 0.0, 20.0);
        incoming.spline.tileX = tile;
        outgoing.spline.tileX = tile;
        streamedSpawnLanes.addSegment(std::move(incoming));
        streamedSpawnLanes.addSegment(std::move(outgoing));
    };
    addStreamedLanes(0);
    streamedSpawnLanes.finalize();
    const auto oldLocalLane =
        streamedSpawnLanes.selectSpawnLaneInTiles({0, std::nullopt, false}, 1, {{0, 0}});
    const auto oldCachedSelection = streamedSpawnLanes.selectSpawnLane({0, std::nullopt, false}, 1);
    require(oldCachedSelection == std::optional<MapTrafficLaneStart>{{1100, 0}},
            "initial streamed spawn lanes are cached before appending another tile");
    require(!streamedSpawnLanes.selectSpawnLaneInTiles({0, std::nullopt, false}, 1, {{3, 0}}),
            "an unloaded tile has no local spawn lane");
    addStreamedLanes(3);
    streamedSpawnLanes.finalize();
    const auto newLocalLane =
        streamedSpawnLanes.selectSpawnLaneInTiles({0, std::nullopt, false}, 1, {{3, 0}});
    require(oldLocalLane == std::optional<MapTrafficLaneStart>{{1100, 0}} &&
                newLocalLane == std::optional<MapTrafficLaneStart>{{1106, 0}},
            "streaming to a distant tile selects that tile's connected road lane");
    const auto newLocalRoute =
        streamedSpawnLanes.buildRoute(newLocalLane->splineId, newLocalLane->laneSelector);
    require(newLocalRoute && mapTrafficSpawnCandidatesOverlapActiveTiles(
                                 mapTrafficRouteSpawnCandidates(*newLocalRoute, 4.5), {{3, 0}}),
            "the replacement route provides a spawn candidate in the new active tile");
    for (std::size_t seed = 1; seed <= 64; ++seed) {
        require(streamedSpawnLanes.selectSpawnLane({0, std::nullopt, false}, seed) ==
                    streamedSpawnLanes.selectSpawnLaneInTiles({0, std::nullopt, false}, seed,
                                                              {{0, 0}, {3, 0}}),
                "appending streamed lanes invalidates cached spawn-lane filters");
    }
    const auto connectedSpawnRoute = connectedSpawnLanes.buildRoute(1010);
    require(connectedSpawnRoute.has_value(),
            "a connected road lane builds a route for interior spawn candidates");
    const auto spawnCandidates = mapTrafficRouteSpawnCandidates(*connectedSpawnRoute, 4.5);
    require(spawnCandidates.size() == 2 && connectedSpawnRoute->startsAtEntryLane,
            "road spawn candidates include connected route interiors, not terminal dead ends");
    requireNear(spawnCandidates[0].distanceMeters, 8.0,
                "road spawn candidates keep a vehicle-sized margin from the route start");
    requireNear(spawnCandidates[1].distanceMeters, 28.0,
                "road spawn candidates include interior positions beyond the first lane");
    const auto subdividedEntryCandidates =
        mapTrafficRouteSpawnCandidates(subdivideMapTrafficRoute(*connectedSpawnRoute), 4.5);
    const auto internalRoute = connectedSpawnLanes.buildRoute(1011);
    require(
        internalRoute && !internalRoute->startsAtEntryLane &&
            spawnCandidates.front().entryPreferenceMeters == 10.0 &&
            subdividedEntryCandidates.front().entryPreferenceMeters == 10.0 &&
            mapTrafficRouteSpawnCandidates(*internalRoute, 4.5).front().entryPreferenceMeters ==
                0.0,
        "only actual network entry lanes receive a spawn preference, including after subdivision");
    require(spawnCandidates[0].tileX == 0 && spawnCandidates[0].tileY == 0 &&
                spawnCandidates[1].tileX == 0 && spawnCandidates[1].tileY == 0,
            "road spawn candidates report their sampled world tile");
    MapTrafficLaneNetwork sceneryRoadLanes;
    MapTrafficRouteSegment sceneryRoadStart;
    sceneryRoadStart.spline.placement.splineId = 1020;
    sceneryRoadStart.spline.coordinates.tileSize = OMSI_TILE_SIZE_METERS;
    sceneryRoadStart.points = {{0.0, 0.0, 0.0}, {0.0, 30.0, 0.0}};
    MapTrafficRouteSegment sceneryRoadEnd;
    sceneryRoadEnd.spline.placement.splineId = 1021;
    sceneryRoadEnd.spline.coordinates.tileSize = OMSI_TILE_SIZE_METERS;
    sceneryRoadEnd.points = {{0.0, 30.0, 0.0}, {0.0, 60.0, 0.0}};
    sceneryRoadLanes.addSegment(std::move(sceneryRoadStart));
    sceneryRoadLanes.addSegment(std::move(sceneryRoadEnd));
    sceneryRoadLanes.finalize();
    require(sceneryRoadLanes.spawnLanes() == std::vector<MapTrafficLaneStart>{{1020, 0}},
            "connected point-backed scenery roads are eligible traffic spawn lanes");
    const auto sceneryRoadRoute = sceneryRoadLanes.buildRoute(1020);
    require(sceneryRoadRoute.has_value(),
            "point-backed scenery road lanes build routes for spawn candidates");
    const auto scenerySpawnCandidates = mapTrafficRouteSpawnCandidates(*sceneryRoadRoute, 4.5);
    require(scenerySpawnCandidates.size() == 2 && scenerySpawnCandidates[0].tileX == 0 &&
                scenerySpawnCandidates[0].tileY == 0 && scenerySpawnCandidates[1].tileX == 0 &&
                scenerySpawnCandidates[1].tileY == 0,
            "point-backed scenery road interiors produce world-tile spawn candidates");
    openbus::map::MapTrafficRoute signalizedSpawnRoute;
    openbus::map::MapTrafficRouteSegment signalizedSpawnPath;
    signalizedSpawnPath.spline.placement.splineId = 1022;
    signalizedSpawnPath.spline.coordinates.tileSize = OMSI_TILE_SIZE_METERS;
    signalizedSpawnPath.sceneryPathIndex = 0;
    signalizedSpawnPath.points = {{0.0, 0.0, 0.0}, {0.0, 60.0, 0.0}};
    signalizedSpawnPath.trafficSignal = openbus::map::MapTrafficSignalSchedule{};
    openbus::map::MapTrafficRouteSegment postSignalSpawnPath;
    postSignalSpawnPath.spline.placement.splineId = 1022;
    postSignalSpawnPath.spline.coordinates.tileSize = OMSI_TILE_SIZE_METERS;
    postSignalSpawnPath.sceneryPathIndex = 1;
    postSignalSpawnPath.points = {{0.0, 60.0, 0.0}, {0.0, 120.0, 0.0}};
    signalizedSpawnRoute.segments = {signalizedSpawnPath, postSignalSpawnPath};
    signalizedSpawnRoute.cumulativeEndDistances = {60.0, 120.0};
    signalizedSpawnRoute.totalLength = 120.0;
    signalizedSpawnRoute.closed = true;
    const auto signalSafeSpawnCandidates =
        mapTrafficRouteSpawnCandidates(signalizedSpawnRoute, 4.5);
    require(!signalSafeSpawnCandidates.empty() &&
                std::all_of(signalSafeSpawnCandidates.begin(), signalSafeSpawnCandidates.end(),
                            [](const openbus::map::MapTrafficSpawnCandidate& candidate) {
                                return candidate.distanceMeters >= 60.0;
                            }),
            "road traffic never spawns inside a signalized SCO path beyond its stopline");
    require(std::all_of(signalSafeSpawnCandidates.begin(), signalSafeSpawnCandidates.end(),
                        [](const openbus::map::MapTrafficSpawnCandidate& candidate) {
                            return candidate.locationPenaltyMeters >= 20.0;
                        }),
            "SCO junction paths are less preferred than ordinary road interiors");
    require(signalSafeSpawnCandidates.back().locationPenaltyMeters == 29.0,
            "signal approach penalties account for a signal across a closed route boundary");
    auto approachRoute = signalizedSpawnRoute;
    approachRoute.segments[0].trafficSignal.reset();
    approachRoute.segments[0].sceneryPathIndex.reset();
    approachRoute.segments[1].trafficSignal = openbus::map::MapTrafficSignalSchedule{};
    const auto approachCandidates = mapTrafficRouteSpawnCandidates(approachRoute, 4.5);
    require(approachCandidates.size() == 4 &&
                approachCandidates.front().locationPenaltyMeters == 0.0 &&
                approachCandidates.back().locationPenaltyMeters == 9.0,
            "candidates close to an upcoming signal stopline receive a graded penalty");
    MapTrafficLaneNetwork crossTileSpawnLanes;
    crossTileSpawnLanes.addSegment(straight(1013, 0.0, OMSI_TILE_SIZE_METERS - 60.0, 0.0, 120.0));
    crossTileSpawnLanes.addSegment(straight(1014, 0.0, OMSI_TILE_SIZE_METERS + 60.0, 0.0, 30.0));
    crossTileSpawnLanes.finalize();
    const auto crossTileSpawnRoute = crossTileSpawnLanes.buildRoute(1013);
    require(crossTileSpawnRoute.has_value(), "a connected route can cross an active-tile boundary");
    const auto crossTileSpawnCandidates = mapTrafficRouteSpawnCandidates(*crossTileSpawnRoute, 4.5);
    require(std::all_of(crossTileSpawnCandidates.begin(), crossTileSpawnCandidates.end(),
                        [&](const auto& candidate) {
                            const auto pose = sampleMapTrafficRoute(*crossTileSpawnRoute,
                                                                    candidate.distanceMeters, 0.0);
                            return pose && mapTrafficPoseOnActiveTile(
                                               *pose, {{candidate.tileX, candidate.tileY}},
                                               OMSI_TILE_SIZE_METERS);
                        }),
            "spawn candidate tiles match their sampled world positions");
    require(std::any_of(crossTileSpawnCandidates.begin(), crossTileSpawnCandidates.end(),
                        [](const auto& candidate) { return candidate.tileY == 1; }),
            "spawn candidates crossing a tile boundary use the tile containing their pose");
    require(
        mapTrafficSpawnCandidatesOverlapActiveTiles(crossTileSpawnCandidates, {{0, 0}, {0, 1}}) &&
            !mapTrafficSpawnCandidatesOverlapActiveTiles(crossTileSpawnCandidates, {{2, 2}}),
        "active route admission follows candidate positions rather than source spline tiles");
    MapTrafficLaneNetwork sidewalkLane;
    auto sidewalk = straight(1006, 0.0, 0.0, 0.0, 20.0);
    sidewalk.pathLateralMeters = 2.5;
    sidewalk.pathHeightMeters = 0.2;
    sidewalkLane.addSegment(sidewalk);
    sidewalkLane.finalize();
    const auto sidewalkRoute = sidewalkLane.buildRoute(1006);
    const std::optional<MapTrafficPose> sidewalkPose =
        sidewalkRoute ? sampleMapTrafficRoute(*sidewalkRoute, 0.0, 0.0) : std::nullopt;
    require(sidewalkPose.has_value(),
            "pedestrian routes can be built from authored human-path lanes");
    requireNear(sidewalkPose->position[0], 2.5,
                "pedestrian routes preserve the authored sidewalk lateral offset");
    requireNear(sidewalkPose->position[2], 0.2,
                "pedestrian routes preserve the authored path height offset");
    for (std::size_t seed = 1; seed <= 12; ++seed) {
        const auto route = junction.buildRoute(1001, 0, seed, 4.5);
        require(route.has_value(), "a normal car can route through an authored junction");
        for (double distance = 0.0; distance < route->totalLength; distance += 0.25) {
            require(mapTrafficCurveSpeedLimit(*route, distance, 12.0, 4.5) > 0.0,
                    "a route accepted for a vehicle never produces a permanent zero curve speed");
        }
        const int exit = route->segments.back().spline.placement.splineId;
        const auto largeVehicle = junction.buildRoute(1001, 0, seed, 20.0);
        require(largeVehicle && largeVehicle->segments.back().spline.placement.splineId == 1002,
                "vehicles with a 20 m minimum radius reject the 10 m junction turns");
        const auto exactRadius = junction.buildRoute(1001, 0, seed, 10.0);
        require(exactRadius && exactRadius->segments.back().spline.placement.splineId == exit,
                "a vehicle with a 10 m minimum radius can use authored 10 m turns");
    }
    std::optional<MapTrafficRoute> left;
    std::optional<MapTrafficRoute> right;
    std::size_t straightSelections = 0;
    std::size_t leftSelections = 0;
    std::size_t rightSelections = 0;
    std::size_t smallPoolStraightSelections = 0;
    std::size_t smallPoolLeftSelections = 0;
    std::size_t smallPoolRightSelections = 0;
    for (std::size_t seed = 1; seed <= 1200; ++seed) {
        const auto route = junction.buildRoute(1001, 0, seed, 4.5);
        require(route.has_value(), "a seeded vehicle route is available through the junction");
        switch (route->segments.back().spline.placement.splineId) {
        case 1002:
            ++straightSelections;
            smallPoolStraightSelections += seed <= 8 ? 1U : 0U;
            break;
        case 1003:
            ++leftSelections;
            smallPoolLeftSelections += seed <= 8 ? 1U : 0U;
            left = route;
            break;
        case 1004:
            ++rightSelections;
            smallPoolRightSelections += seed <= 8 ? 1U : 0U;
            right = route;
            break;
        default:
            require(false, "junction route selects one of its three authored exits");
        }
    }
    require(straightSelections > leftSelections * 3 / 2 &&
                straightSelections > rightSelections * 3 / 2 && leftSelections > 0 &&
                rightSelections > 0 && left.has_value() && right.has_value(),
            "equal-density junction choices favor straight movement over each turn");
    require(
        smallPoolStraightSelections >= smallPoolLeftSelections &&
            smallPoolStraightSelections >= smallPoolRightSelections &&
            smallPoolLeftSelections > 0 && smallPoolRightSelections > 0,
        "a small fixed vehicle pool samples straight, left, and right exits without a branch skew");
    MapTrafficRouteSegment sharpCurveSegment;
    for (const auto& sample : tessellateMapSpline(0.0, 0.0, 0.0, std::acos(-1.0) * 0.25, 0.5)) {
        sharpCurveSegment.points.push_back({sample.x, sample.y, 0.0});
    }
    double sharpCurveLength = 0.0;
    for (std::size_t index = 1; index < sharpCurveSegment.points.size(); ++index) {
        const auto& from = sharpCurveSegment.points[index - 1];
        const auto& to = sharpCurveSegment.points[index];
        sharpCurveLength += std::hypot(to[0] - from[0], to[1] - from[1]);
    }
    MapTrafficRoute sharpCurveRoute;
    sharpCurveRoute.segments.push_back(std::move(sharpCurveSegment));
    sharpCurveRoute.cumulativeEndDistances = {sharpCurveLength};
    sharpCurveRoute.totalLength = sharpCurveLength;
    require(mapTrafficCurveSpeedLimit(sharpCurveRoute, sharpCurveLength * 0.5, 8.0, 4.5) >= 2.0,
            "tight-curve speed limits retain a 2 m/s floor rather than freezing traffic");
    {
        auto scheduledBus = makeMapTrafficActor(oneSegment(straight(2299, 0.0, 0.0, 0.0, 100.0)),
                                                "scheduled.bus", 10.0, 0.0, false);
        scheduledBus.isBus = true;
        scheduledBus.scheduledStopDistanceMeters = 20.0;
        for (int frame = 0; frame < 200 && scheduledBus.speedMetersPerSecond > 0.0; ++frame) {
            advanceMapTrafficDriving({&scheduledBus}, {}, 0.1);
        }
        requireNear(scheduledBus.distanceMeters, 20.0,
                    "scheduled bus reaches the configured passenger-stop position");
        requireNear(scheduledBus.speedMetersPerSecond, 0.0,
                    "scheduled bus holds safely at a passenger stop");
    }
    {
        auto busPastScheduledStop = makeMapTrafficActor(
            oneSegment(straight(2298, 0.0, 0.0, 0.0, 100.0)), "scheduled.bus", 11.0, 0.0, false);
        busPastScheduledStop.distanceMeters = 0.0307274;
        busPastScheduledStop.speedMetersPerSecond = 11.0;
        busPastScheduledStop.targetSpeedMetersPerSecond = 11.0;
        busPastScheduledStop.cruiseSpeedMetersPerSecond = 11.0;
        busPastScheduledStop.scheduledStopDistanceMeters = 0.0;
        advanceMapTrafficDriving({&busPastScheduledStop}, {}, 0.1);
        requireNear(busPastScheduledStop.distanceMeters, 0.0307274,
                    "a bus already past a scheduled stop remains safely held");
        requireNear(busPastScheduledStop.speedMetersPerSecond, 0.0,
                    "a bus already past a scheduled stop brakes to a hold");
    }
    for (const auto* route : {&*left, &*right}) {
        auto actor = makeMapTrafficActor(*route, "car.ovh", 12.0, 0.0, false);
        actor.minimumTurnRadiusMeters = 10.0;
        actor.speedMetersPerSecond = 0.0;
        bool sampledTurn = false;
        bool reachedExit = false;
        double minimumTurnSpeed = std::numeric_limits<double>::infinity();
        for (int frame = 0; frame < 400; ++frame) {
            const double oldSpeed = actor.speedMetersPerSecond;
            advanceMapTrafficDriving({&actor}, {}, 0.1);
            require(actor.speedMetersPerSecond <= oldSpeed + 0.160001 &&
                        actor.speedMetersPerSecond >= oldSpeed - 0.300001,
                    "free driving respects acceleration and comfortable braking limits");
            if (actor.distanceMeters > 40.0 && actor.distanceMeters < 55.0) {
                sampledTurn = true;
                minimumTurnSpeed = std::min(minimumTurnSpeed, actor.speedMetersPerSecond);
                require(actor.speedMetersPerSecond <= 7.0,
                        "10 m radius junction turns stay below the relaxed safe-speed limit");
            }
            if (actor.distanceMeters > 60.0) {
                reachedExit = true;
                break;
            }
        }
        require(sampledTurn && reachedExit,
                "vehicles actually traverse left/right scenery curves and enter their exit lane");
        require(minimumTurnSpeed > 5.2,
                "a moderate-radius turn does not impose the previous overly low speed cap");
        const auto firstJunctionSegment = std::find_if(
            route->segments.begin(), route->segments.end(),
            [](const MapTrafficRouteSegment& segment) { return !segment.points.empty(); });
        require(firstJunctionSegment != route->segments.end(),
                "the sampled junction route contains its authored turn");
        const std::size_t junctionSegmentIndex =
            static_cast<std::size_t>(firstJunctionSegment - route->segments.begin());
        const double junctionStartDistance =
            junctionSegmentIndex == 0 ? 0.0
                                      : route->cumulativeEndDistances[junctionSegmentIndex - 1];
        const double junctionEndDistance = route->cumulativeEndDistances[junctionSegmentIndex];
        double safeTurnDistance = junctionStartDistance;
        while (safeTurnDistance < junctionEndDistance &&
               mapTrafficCurveSpeedLimit(*route, safeTurnDistance, 12.0, 4.5) < 4.0) {
            safeTurnDistance += 0.25;
        }
        require(safeTurnDistance < junctionEndDistance,
                "the turn contains a curve section safe for a slow-moving vehicle");
        auto slowTurningActor =
            makeMapTrafficActor(*route, "slow-turning-car.ovh", 12.0, 0.0, false);
        slowTurningActor.distanceMeters = safeTurnDistance;
        slowTurningActor.speedMetersPerSecond = 3.5;
        advanceMapTrafficDriving({&slowTurningActor}, {}, 0.1);
        require(slowTurningActor.speedMetersPerSecond >= 3.5,
                "a turn does not slow a vehicle already below its curvature-based safe speed");
        const auto exitPose = sampleMapTrafficRoute(actor.route, actor.distanceMeters, 0.0);
        require(std::abs(std::abs(exitPose->headingRadians) - std::acos(-1.0) * 0.5) < 0.01,
                "vehicles leave the turn aligned with the perpendicular exit lane");
    }
    MapTrafficLaneNetwork radiusBlocked;
    radiusBlocked.addSegment(straight(1500, 0.0, -40.0, 0.0, 40.0));
    radiusBlocked.addSegment(straight(1501, 0.0, 0.0, 0.0, 10.0));
    for (const auto& [radius, startY] : {std::pair{5.0, 10.0}, std::pair{40.0, 0.0}}) {
        MapTrafficRouteSegment turn;
        for (const auto& sample :
             tessellateMapSpline(0.0, startY, 0.0, radius * std::acos(-1.0) * 0.5, radius)) {
            turn.points.push_back({sample.x, sample.y, 0.0});
        }
        radiusBlocked.addSegment(turn);
        radiusBlocked.addSegment(
            straight(radius == 5.0 ? 1502 : 1503, radius, startY + radius, 90.0, 60.0));
    }
    radiusBlocked.finalize();
    const auto alternative = radiusBlocked.buildRoute(1500, 0, 0, 20.0);
    require(alternative && alternative->segments.back().spline.placement.splineId == 1503,
            "routing backtracks from an impossible later bend to a feasible branch");
    require(!radiusBlocked.buildRoute(1500, 0, 0, 60.0),
            "no route is spawned when every branch needs an impossible turning radius");
    const auto road = oneSegment(straight(1100, 0.0, 0.0, 0.0, 500.0));
    auto stoppedFollower = makeMapTrafficActor(road, "car.ovh", 12.0, 0.0, false);
    const MapTrafficObstacle playerBus{{{0.0, 60.0, 0.0}, 0.0, 0}, 12.0, 2.5};
    int slowApproachFrames = 0;
    for (int frame = 0; frame < 300; ++frame) {
        const double bumperGap = playerBus.pose.position[1] -
                                 (stoppedFollower.distanceMeters +
                                  (stoppedFollower.lengthMeters + playerBus.lengthMeters) * 0.5);
        if (stoppedFollower.speedMetersPerSecond < 0.5 && bumperGap > 3.0) {
            ++slowApproachFrames;
        }
        advanceMapTrafficDriving({&stoppedFollower}, {playerBus}, 0.1);
        require(mapTrafficHasClearance(footprint(stoppedFollower), {playerBus}, 0.49),
                "a follower never overlaps a stopped player bus");
    }
    const double stoppedBusBumperGap =
        playerBus.pose.position[1] -
        (stoppedFollower.distanceMeters +
         (stoppedFollower.lengthMeters + playerBus.lengthMeters) * 0.5);
    require(stoppedFollower.speedMetersPerSecond < 0.01 && stoppedBusBumperGap >= 0.5 &&
                stoppedBusBumperGap <= 1.5 && slowApproachFrames < 30,
            "a car brakes smoothly to a close, collision-safe standstill behind the bus");
    require(mapTrafficActorBehindObstacle(stoppedFollower, playerBus, 25.0),
            "a stopped traffic actor behind the bus is recognized as a legitimate queue");
    MapTrafficObstacle adjacentBus = playerBus;
    adjacentBus.pose.position[0] = 5.0;
    require(!mapTrafficActorBehindObstacle(stoppedFollower, adjacentBus, 25.0),
            "a bus in an adjacent lane does not excuse a stopped traffic actor");
    requireNear(playerBus.pose.position[1], 60.0,
                "traffic avoidance never changes the player bus state");
    MapTrafficRoute busAtJunctionRoute;
    MapTrafficRouteSegment busAtJunctionConnector;
    busAtJunctionConnector.points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}};
    busAtJunctionRoute.segments = {straight(1101, 0.0, -40.0, 0.0, 40.0), busAtJunctionConnector,
                                   straight(1102, 0.0, 10.0, 0.0, 100.0)};
    busAtJunctionRoute.cumulativeEndDistances = {40.0, 50.0, 150.0};
    busAtJunctionRoute.totalLength = 150.0;
    auto joiningBusLane =
        makeMapTrafficActor(busAtJunctionRoute, "joining-bus-lane.ovh", 8.0, 0.0, false);
    const MapTrafficObstacle busOnExitLane{{{0.0, 22.5, 0.0}, 0.0, 0}, 12.0, 2.5};
    for (int frame = 0; frame < 500; ++frame) {
        advanceMapTrafficDriving({&joiningBusLane}, {busOnExitLane}, 0.1);
        require(mapTrafficHasClearance(footprint(joiningBusLane), {busOnExitLane}, 0.49),
                "a vehicle entering a bus-occupied road maintains physical clearance");
    }
    const double junctionBusBumperGap =
        busOnExitLane.pose.position[1] -
        (joiningBusLane.distanceMeters - 40.0 +
         (joiningBusLane.lengthMeters + busOnExitLane.lengthMeters) * 0.5);
    require(joiningBusLane.distanceMeters > 52.5 && junctionBusBumperGap >= 0.5 &&
                junctionBusBumperGap <= 1.5,
            "a vehicle clears a junction with one meter of rear clearance and queues close behind "
            "a bus");
    MapTrafficActor blockedAtJunction =
        makeMapTrafficActor(busAtJunctionRoute, "blocked-at-junction.ovh", 8.0, 0.0, false);
    const MapTrafficObstacle busBlockingExit{{{0.0, 18.0, 0.0}, 0.0, 0}, 12.0, 2.5};
    for (int frame = 0; frame < 200; ++frame) {
        advanceMapTrafficDriving({&blockedAtJunction}, {busBlockingExit}, 0.1);
    }
    require(blockedAtJunction.distanceMeters < 40.0 &&
                mapTrafficHasClearance(footprint(blockedAtJunction), {busBlockingExit}, 0.49),
            "a vehicle waits before the junction when a stopped bus leaves no room to clear it");
    auto leader = makeMapTrafficActor(road, "slow.ovh", 6.0, 0.0, false);
    auto follower = makeMapTrafficActor(road, "fast.ovh", 12.0, 0.0, false);
    leader.distanceMeters = 30.0;
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&follower, &leader}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(follower), {footprint(leader)}, 0.49),
                "a faster vehicle cannot drive through a slower leader");
        require(follower.distanceMeters < leader.distanceMeters,
                "same-lane vehicles retain their ordering");
    }
    require(follower.distanceMeters > 100.0 && follower.speedMetersPerSecond <= 6.5,
            "following traffic makes progress at the leader's speed");
    enum class MetadataMode { Uncached, Cached, HashCollision };
    for (const bool equalLengths : {false, true}) {
        for (const bool reverseOrder : {false, true}) {
            for (const auto metadataMode :
                 {MetadataMode::Uncached, MetadataMode::Cached, MetadataMode::HashCollision}) {
                for (const bool reversedSpline : {false, true}) {
                    auto fullRoute = oneSegment(straight(2271, 0.0, 0.0, 0.0, 100.0));
                    fullRoute.segments.front().reversed = reversedSpline;
                    auto trimmedRoute = fullRoute;
                    trimmedRoute.segments.front().splineDistanceAtRouteStartMeters =
                        reversedSpline ? 80.0 : 20.0;
                    trimmedRoute.cumulativeEndDistances = {80.0};
                    trimmedRoute.totalLength = 80.0;
                    if (equalLengths) {
                        fullRoute.cumulativeEndDistances = {80.0};
                        fullRoute.totalLength = 80.0;
                    }
                    auto front =
                        makeMapTrafficActor(trimmedRoute, "trimmed-front.ovh", 8.0, 0.0, false);
                    auto rear =
                        makeMapTrafficActor(fullRoute, "untrimmed-rear.ovh", 0.0, 0.0, false);
                    front.distanceMeters = 10.0;
                    rear.distanceMeters = 20.0;
                    const std::vector<MapTrafficActor*> actors =
                        reverseOrder ? std::vector<MapTrafficActor*>{&rear, &front}
                                     : std::vector<MapTrafficActor*>{&front, &rear};
                    const auto makeMetadata = [&](const std::vector<MapTrafficActor*>& values) {
                        std::vector<MapTrafficDrivingRouteMetadata> result;
                        if (metadataMode != MetadataMode::Uncached) {
                            for (const auto* actor : values) {
                                auto entry = analyzeMapTrafficDrivingRoute(actor->route);
                                if (metadataMode == MetadataMode::HashCollision) {
                                    entry.routeHash = 0;
                                }
                                result.push_back(entry);
                            }
                        }
                        return result;
                    };
                    auto metadata = makeMetadata(actors);
                    for (int frame = 0; frame < 10; ++frame) {
                        advanceMapTrafficDriving(actors, {}, 0.1, 0.0, metadata);
                        require(mapTrafficHasClearance(footprint(front), {footprint(rear)}, 0.0),
                                "vehicles on differently trimmed routes retain physical clearance");
                        require(front.blockingActor != &rear && front.speedMetersPerSecond > 7.9,
                                "a leader is not slowed by a vehicle behind it on a differently "
                                "trimmed route");
                    }
                    auto stoppedFront =
                        makeMapTrafficActor(trimmedRoute, "trimmed-stopped.ovh", 0.0, 0.0, false);
                    auto movingRear =
                        makeMapTrafficActor(fullRoute, "untrimmed-moving.ovh", 8.0, 0.0, false);
                    stoppedFront.distanceMeters = movingRear.distanceMeters = 20.0;
                    const std::vector<MapTrafficActor*> followingActors =
                        reverseOrder ? std::vector<MapTrafficActor*>{&movingRear, &stoppedFront}
                                     : std::vector<MapTrafficActor*>{&stoppedFront, &movingRear};
                    metadata = makeMetadata(followingActors);
                    bool followedFront = false;
                    for (int frame = 0; frame < 80; ++frame) {
                        advanceMapTrafficDriving(followingActors, {}, 0.1, 0.0, metadata);
                        require(mapTrafficHasClearance(footprint(stoppedFront),
                                                       {footprint(movingRear)}, 0.0),
                                "differently trimmed route following retains physical clearance");
                        followedFront = followedFront ||
                                        (movingRear.blockReason == MapTrafficBlockReason::Leader &&
                                         movingRear.blockingActor == &stoppedFront);
                    }
                    require(followedFront, "a vehicle follows the real leader despite different "
                                           "route distance origins");
                }
            }
        }
    }
    const auto steadyFollowingGap = [&](double leaderSpeed) {
        auto speedLeader = makeMapTrafficActor(road, "speed-leader.ovh", leaderSpeed, 0.0, false);
        auto speedFollower = makeMapTrafficActor(road, "speed-follower.ovh", 12.0, 0.0, false);
        speedLeader.distanceMeters = 30.0;
        for (int frame = 0; frame < 300; ++frame) {
            advanceMapTrafficDriving({&speedFollower, &speedLeader}, {}, 0.1);
            require(
                mapTrafficHasClearance(footprint(speedFollower), {footprint(speedLeader)}, 0.49),
                "speed-dependent following gaps retain physical clearance");
        }
        return speedLeader.distanceMeters - speedFollower.distanceMeters;
    };
    const double slowLeaderGap = steadyFollowingGap(3.0);
    const double fastLeaderGap = steadyFollowingGap(8.0);
    require(fastLeaderGap > slowLeaderGap + 4.0,
            "faster traffic maintains a larger following gap than slower traffic");
    const auto followingSpeedAfterLeaderSlows = [&](double centerGapMeters) {
        auto slowingLeader = makeMapTrafficActor(road, "slowing-leader.ovh", 6.0, 0.0, false);
        auto adaptingFollower =
            makeMapTrafficActor(road, "adapting-follower.ovh", 10.0, 0.0, false);
        slowingLeader.distanceMeters = centerGapMeters;
        adaptingFollower.speedMetersPerSecond = 8.0;
        slowingLeader.speedMetersPerSecond = 6.0;
        for (int frame = 0; frame < 5; ++frame) {
            advanceMapTrafficDriving({&adaptingFollower, &slowingLeader}, {}, 0.1);
            require(mapTrafficHasClearance(footprint(adaptingFollower), {footprint(slowingLeader)},
                                           0.49),
                    "adaptive following retains physical clearance while matching a slower leader");
        }
        return adaptingFollower.speedMetersPerSecond;
    };
    const double closeFollowingSpeed = followingSpeedAfterLeaderSlows(20.0);
    const double distantFollowingSpeed = followingSpeedAfterLeaderSlows(36.0);
    require(closeFollowingSpeed + 1.0 < distantFollowingSpeed && closeFollowingSpeed > 0.0,
            "following speed adapts smoothly to a slowing leader according to the available gap");
    auto reducedDetailLeader =
        makeMapTrafficActor(road, "reduced-detail-leader.ovh", 5.0, 0.0, false);
    auto reducedDetailFollower =
        makeMapTrafficActor(road, "reduced-detail-follower.ovh", 12.0, 0.0, false);
    reducedDetailLeader.distanceMeters = 30.0;
    reducedDetailFollower.reducedSpeedLookahead = true;
    for (int frame = 0; frame < 20; ++frame) {
        advanceMapTrafficDriving({&reducedDetailFollower, &reducedDetailLeader}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(reducedDetailFollower),
                                       {footprint(reducedDetailLeader)}, 0.49),
                "reduced curve-speed sampling retains full-rate leader clearance checks");
    }
    require(reducedDetailFollower.blockReason == MapTrafficBlockReason::Leader,
            "reduced-detail vehicles still adapt speed to a slower leader");
    std::vector<MapTrafficActor> indexedFollowingActors;
    std::vector<MapTrafficActor*> indexedFollowingPointers;
    indexedFollowingActors.reserve(8);
    indexedFollowingPointers.reserve(8);
    for (std::size_t index = 0; index < 8; ++index) {
        auto indexedActor = makeMapTrafficActor(
            road, "indexed-following-" + std::to_string(index) + ".ovh", 12.0, 0.0, false);
        indexedActor.distanceMeters = index == 0   ? 100.0
                                      : index == 1 ? 130.0
                                                   : 250.0 + (index - 2) * 45.0;
        indexedActor.speedMetersPerSecond = index == 1 ? 0.0 : 10.0;
        indexedFollowingActors.push_back(std::move(indexedActor));
    }
    for (auto& indexedActor : indexedFollowingActors) {
        indexedFollowingPointers.push_back(&indexedActor);
    }
    std::vector<MapTrafficActor> exhaustiveFollowingActors(indexedFollowingActors.begin(),
                                                           indexedFollowingActors.end() - 1);
    std::vector<MapTrafficActor*> exhaustiveFollowingPointers;
    exhaustiveFollowingPointers.reserve(exhaustiveFollowingActors.size());
    for (auto& exhaustiveActor : exhaustiveFollowingActors) {
        exhaustiveFollowingPointers.push_back(&exhaustiveActor);
    }
    for (int frame = 0; frame < 20; ++frame) {
        advanceMapTrafficDriving(indexedFollowingPointers, {}, 0.1);
        advanceMapTrafficDriving(exhaustiveFollowingPointers, {}, 0.1);
        require(indexedFollowingActors[0].blockReason == MapTrafficBlockReason::Leader,
                "large shared routes retain the nearest same-route leader for speed control");
        require(mapTrafficHasClearance(footprint(indexedFollowingActors[0]),
                                       {footprint(indexedFollowingActors[1])}, 0.49),
                "large shared routes retain full collision clearance");
        requireNear(indexedFollowingActors[0].distanceMeters,
                    exhaustiveFollowingActors[0].distanceMeters,
                    "the route-distance index matches exhaustive same-route following");
        requireNear(indexedFollowingActors[0].targetSpeedMetersPerSecond,
                    exhaustiveFollowingActors[0].targetSpeedMetersPerSecond,
                    "the route-distance index preserves the exhaustive speed target");
    }
    auto stoppedFollowingLeader =
        makeMapTrafficActor(road, "stopped-following-leader.ovh", 0.0, 0.0, false);
    auto approachingFollower =
        makeMapTrafficActor(road, "approaching-follower.ovh", 12.0, 0.0, false);
    stoppedFollowingLeader.distanceMeters = 60.0;
    advanceMapTrafficDriving({&approachingFollower, &stoppedFollowingLeader}, {}, 0.1);
    require(approachingFollower.targetSpeedMetersPerSecond < 4.5 &&
                approachingFollower.blockReason == MapTrafficBlockReason::Leader,
            "a fast follower reduces its target speed early when approaching a stopped leader");
    {
        auto waitingLeader = makeMapTrafficActor(road, "waiting-leader.ovh", 0.0, 0.0, false);
        auto waitingFollower = makeMapTrafficActor(road, "waiting-follower.ovh", 6.0, 0.0, false);
        waitingLeader.distanceMeters = 24.0;
        for (int frame = 0; frame < 20; ++frame) {
            advanceMapTrafficDriving({&waitingFollower, &waitingLeader}, {}, 0.1);
        }
        requireNear(waitingLeader.distanceMeters, 24.0,
                    "a stationary leader retains its occupied position across substeps");
        waitingLeader.cruiseSpeedMetersPerSecond = 6.0;
        for (int frame = 0; frame < 60; ++frame) {
            advanceMapTrafficDriving({&waitingFollower, &waitingLeader}, {}, 0.1);
            require(mapTrafficHasClearance(footprint(waitingFollower), {footprint(waitingLeader)},
                                           0.49),
                    "a follower keeps clearance when a stationary leader starts moving");
        }
        require(waitingLeader.distanceMeters > 36.0 && waitingFollower.distanceMeters > 5.0,
                "vehicles resume safely when the leader crosses an occupancy cell boundary");
    }
    for (const double startDistance : {11.9, 12.1}) {
        for (const bool reverseOrder : {false, true}) {
            auto followerOnRoute =
                makeMapTrafficActor(road, "projected-follower.ovh", 12.0, 0.0, false);
            auto otherRoute = road;
            otherRoute.segments.front().spline.placement.splineId += 1;
            auto leaderOnOtherRoute =
                makeMapTrafficActor(otherRoute, "projected-leader.ovh", 0.0, 0.0, false);
            followerOnRoute.distanceMeters = startDistance;
            followerOnRoute.speedMetersPerSecond = 8.0;
            leaderOnOtherRoute.distanceMeters = startDistance + 20.0;
            const std::vector<MapTrafficActor*> ordered =
                reverseOrder ? std::vector<MapTrafficActor*>{&leaderOnOtherRoute, &followerOnRoute}
                             : std::vector<MapTrafficActor*>{&followerOnRoute, &leaderOnOtherRoute};
            advanceMapTrafficDriving(ordered, {}, 0.05);
            require(followerOnRoute.blockReason == MapTrafficBlockReason::Leader &&
                        followerOnRoute.blockingActor == &leaderOnOtherRoute,
                    "following finds leaders on different routes across occupancy cell boundaries");
        }
    }
    {
        const auto adjacentLane = oneSegment(straight(1104, 2.4, 0.0, 0.0, 500.0));
        auto adjacentStoppedCar =
            makeMapTrafficActor(adjacentLane, "adjacent-stopped.ovh", 0.0, 0.0, false);
        adjacentStoppedCar.distanceMeters = 40.0;
        auto passingCar = makeMapTrafficActor(road, "passing.ovh", 10.0, 0.0, false);
        const double originalLateralOffset = passingCar.lateralOffsetMeters;
        for (int frame = 0; frame < 80; ++frame) {
            advanceMapTrafficDriving({&passingCar, &adjacentStoppedCar}, {}, 0.1);
            requireNear(passingCar.lateralOffsetMeters, originalLateralOffset,
                        "unverified adjacent paths do not trigger a lane change");
        }
        require(passingCar.distanceMeters > 60.0 && passingCar.speedMetersPerSecond > 9.0,
                "a stopped vehicle in a narrow adjacent lane is not followed as a leader");
        require(passingCar.blockReason == MapTrafficBlockReason::None,
                "free-flowing traffic reports no blocking constraint");
    }
    {
        auto prohibitedRoad = road;
        prohibitedRoad.segments.front().pathRules.overtakingProhibited = true;
        auto stoppedLeader =
            makeMapTrafficActor(prohibitedRoad, "prohibited-leader.ovh", 0.0, 0.0, false);
        auto follower =
            makeMapTrafficActor(prohibitedRoad, "prohibited-follower.ovh", 10.0, 0.0, false);
        stoppedLeader.distanceMeters = 40.0;
        for (int frame = 0; frame < 120; ++frame) {
            advanceMapTrafficDriving({&follower, &stoppedLeader}, {}, 0.1);
            require(follower.distanceMeters < stoppedLeader.distanceMeters,
                    "an explicitly prohibited path never passes its leader");
            requireNear(follower.lateralOffsetMeters, 0.0,
                        "an explicitly prohibited path never triggers a lane change");
        }
    }
    {
        auto stoppedLeader = makeMapTrafficActor(road, "stopped-leader.ovh", 0.0, 0.0, false);
        stoppedLeader.distanceMeters = 40.0;
        auto queuedCar = makeMapTrafficActor(road, "queued.ovh", 10.0, 0.0, false);
        for (int frame = 0; frame < 150; ++frame) {
            advanceMapTrafficDriving({&queuedCar, &stoppedLeader}, {}, 0.1);
        }
        require(queuedCar.speedMetersPerSecond < 0.01 &&
                    (queuedCar.blockReason == MapTrafficBlockReason::Leader ||
                     queuedCar.blockReason == MapTrafficBlockReason::Vehicle),
                "a vehicle queued behind a stopped leader reports the leader as its constraint");
    }
    auto closeLeader = makeMapTrafficActor(road, "leader.ovh", 10.0, 0.0, false);
    auto closeFollower = makeMapTrafficActor(road, "follower.ovh", 10.0, 0.0, false);
    closeLeader.distanceMeters = 5.5;
    closeLeader.speedMetersPerSecond = 0.0;
    closeFollower.speedMetersPerSecond = 0.0;
    for (int frame = 0; frame < 150; ++frame) {
        advanceMapTrafficDriving({&closeFollower, &closeLeader}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(closeLeader), {footprint(closeFollower)}, 0.49),
                "a close queue restarts without losing physical clearance");
    }
    require(closeLeader.distanceMeters > 50.0 && closeFollower.distanceMeters > 40.0,
            "a close follower cannot immobilize its leader after a blockage clears");
    auto cutIn = makeMapTrafficActor(road, "car.ovh", 20.0, 0.0, false);
    const MapTrafficObstacle suddenObstacle{{{0.0, 10.0, 0.0}, 0.0, 0}, 4.5, 1.8};
    advanceMapTrafficDriving({&cutIn}, {suddenObstacle}, 2.0);
    require(mapTrafficHasClearance(footprint(cutIn), {suddenObstacle}, 0.49),
            "swept movement prevents tunnelling during a long frame or sudden blockage");
    require(cutIn.speedMetersPerSecond == 0.0, "emergency blockage stops the actor");
    auto pedestrianApproach = makeMapTrafficActor(road, "car.ovh", 20.0, 0.0, false);
    pedestrianApproach.speedMetersPerSecond = 20.0;
    const MapTrafficObstacle pedestrian{{{0.0, 10.0, 0.0}, 0.0, 0}, 0.5, 0.8};
    advanceMapTrafficDriving({&pedestrianApproach}, {pedestrian}, 2.0);
    require(mapTrafficHasClearance(footprint(pedestrianApproach), {pedestrian}, 0.0) &&
                pedestrianApproach.speedMetersPerSecond == 0.0,
            "road AI yields to a pedestrian footprint instead of driving through it");
    auto pedestrianBehindCar = makeMapTrafficActor(road, "car.ovh", 8.0, 0.0, false);
    pedestrianBehindCar.distanceMeters = 20.0;
    pedestrianBehindCar.speedMetersPerSecond = 8.0;
    const MapTrafficObstacle pedestrianNearRear{{{0.0, 17.6, 0.0}, 0.0, 0}, 0.25, 0.42};
    for (int frame = 0; frame < 30; ++frame) {
        advanceMapTrafficDriving({&pedestrianBehindCar}, {pedestrianNearRear}, 0.1);
    }
    require(pedestrianBehindCar.distanceMeters > 24.0 &&
                pedestrianBehindCar.speedMetersPerSecond > 5.0,
            "a pedestrian behind a car does not force it to stop while it moves away");
    auto pedestrianWalker = makeMapTrafficActor(road, "walker.hum", 1.2, 0.0, false);
    const MapTrafficObstacle parkedVehicle{{{0.0, 5.0, 0.0}, 0.0, 0}, 4.5, 1.8};
    require(!advanceMapTrafficActorLoopingAvoidingObstacles(pedestrianWalker, {parkedVehicle}, 0.5,
                                                            0.8, 3.0) &&
                pedestrianWalker.distanceMeters > 0.0 && pedestrianWalker.distanceMeters < 2.6,
            "pedestrians stop before an occupied vehicle footprint");
    require(advanceMapTrafficActorLoopingAvoidingObstacles(pedestrianWalker, {}, 0.5, 0.8, 1.0) &&
                pedestrianWalker.distanceMeters > 2.4,
            "pedestrians resume along their route after the vehicle clears");
    MapTrafficRouteSegment forwardPedestrianPath = straight(1198, 0.0, 0.0, 0.0, 30.0);
    MapTrafficRouteSegment reversePedestrianPath = forwardPedestrianPath;
    reversePedestrianPath.reversed = true;
    auto pedestrianGoingForward = makeMapTrafficActor(oneSegment(forwardPedestrianPath),
                                                      "forward-walker.hum", 1.2, 0.0, false);
    auto pedestrianGoingBackward = makeMapTrafficActor(oneSegment(reversePedestrianPath),
                                                       "backward-walker.hum", 1.2, 0.0, false);
    pedestrianGoingForward.lengthMeters = pedestrianGoingBackward.lengthMeters = 0.25;
    pedestrianGoingForward.widthMeters = pedestrianGoingBackward.widthMeters = 0.42;
    pedestrianGoingForward.distanceMeters = 10.0;
    pedestrianGoingBackward.distanceMeters = 10.0;
    const auto pedestrianStartPose = sampleMapTrafficRoute(
        pedestrianGoingForward.route, pedestrianGoingForward.distanceMeters, 0.0);
    const auto pedestrianOppositeStartPose = sampleMapTrafficRoute(
        pedestrianGoingBackward.route, pedestrianGoingBackward.distanceMeters, 0.0);
    require(pedestrianStartPose && pedestrianOppositeStartPose &&
                std::hypot(
                    pedestrianStartPose->position[0] - pedestrianOppositeStartPose->position[0],
                    pedestrianStartPose->position[1] - pedestrianOppositeStartPose->position[1]) >
                    5.0,
            "opposing pedestrians start apart on the same path");
    for (int frame = 0; frame < 50; ++frame) {
        require(advanceMapTrafficActorLoopingAvoidingObstacles(pedestrianGoingForward, {}, 0.25,
                                                               0.42, 0.1) &&
                    advanceMapTrafficActorLoopingAvoidingObstacles(pedestrianGoingBackward, {},
                                                                   0.25, 0.42, 0.1),
                "opposing pedestrians are not blocked by one another");
    }
    const auto pedestrianEndPose = sampleMapTrafficRoute(
        pedestrianGoingForward.route, pedestrianGoingForward.distanceMeters, 0.0);
    const auto pedestrianOppositeEndPose = sampleMapTrafficRoute(
        pedestrianGoingBackward.route, pedestrianGoingBackward.distanceMeters, 0.0);
    require(pedestrianEndPose && pedestrianOppositeEndPose &&
                pedestrianGoingForward.distanceMeters > 15.0 &&
                pedestrianGoingBackward.distanceMeters > 15.0 &&
                std::hypot(pedestrianEndPose->position[0] - pedestrianOppositeEndPose->position[0],
                           pedestrianEndPose->position[1] -
                               pedestrianOppositeEndPose->position[1]) < 5.0,
            "opposing pedestrians pass through each other and keep moving");
    auto pedestrianSignalPath = straight(1199, 20.0, 0.0, 0.0, 20.0);
    MapTrafficSignalSchedule pedestrianRedThenGreen;
    pedestrianRedThenGreen.cycleDurationSeconds = 200.0;
    pedestrianRedThenGreen.phases = {{0, 100.0}, {6, 100.0}};
    pedestrianSignalPath.trafficSignal = pedestrianRedThenGreen;
    MapTrafficLaneNetwork pedestrianSignalNetwork;
    pedestrianSignalNetwork.addSegment(pedestrianSignalPath);
    pedestrianSignalNetwork.finalize();
    const auto pedestrianSignalRoute = pedestrianSignalNetwork.buildRoute(1199);
    require(pedestrianSignalRoute && pedestrianSignalRoute->segments.front().trafficSignal,
            "pedestrian routes retain schedules attached to authored crossing paths");
    auto signalWaitingWalker =
        makeMapTrafficActor(*pedestrianSignalRoute, "walker.hum", 1.2, 0.0, false);
    signalWaitingWalker.lengthMeters = 0.25;
    signalWaitingWalker.widthMeters = 0.42;
    advanceMapTrafficActorLoopingAvoidingObstacles(signalWaitingWalker, {}, 0.25, 0.42, 1.0, 0.0);
    require(signalWaitingWalker.distanceMeters == 0.0 &&
                signalWaitingWalker.speedMetersPerSecond == 0.0,
            "pedestrians wait at a red signal on their authored crossing path");
    advanceMapTrafficActorLoopingAvoidingObstacles(signalWaitingWalker, {}, 0.25, 0.42, 1.0, 100.0);
    require(signalWaitingWalker.distanceMeters > 0.0,
            "pedestrians resume when their crossing path signal turns green");
    auto adjacent = makeMapTrafficActor(road, "car.ovh", 10.0, 0.0, false);
    const MapTrafficObstacle oncoming{{{3.8, 10.0, 0.0}, std::acos(-1.0), 0}, 12.0, 2.5};
    advanceMapTrafficDriving({&adjacent}, {oncoming}, 1.0);
    requireNear(adjacent.speedMetersPerSecond, 10.0,
                "an oncoming bus in the adjacent lane does not falsely block this lane");
    auto north = makeMapTrafficActor(oneSegment(straight(1200, 0.0, -40.0, 0.0, 100.0)),
                                     "north.ovh", 8.0, 0.0, false);
    auto east = makeMapTrafficActor(oneSegment(straight(1201, -40.0, 0.0, 90.0, 100.0)), "east.ovh",
                                    8.0, 0.0, false);
    bool crossingYieldObserved = false;
    for (int frame = 0; frame < 250; ++frame) {
        advanceMapTrafficDriving({&north, &east}, {}, 0.1);
        crossingYieldObserved = crossingYieldObserved || north.junctionWaitSeconds > 0.0 ||
                                east.junctionWaitSeconds > 0.0;
        require(mapTrafficHasClearance(footprint(north), {footprint(east)}, 0.49),
                "conflicting junction movements remain separated");
    }
    require(crossingYieldObserved && north.distanceMeters > 60.0 && east.distanceMeters > 60.0,
            "waiting vehicles gain junction priority and both conflicting movements traverse");
    for (const double offset : {-12.01, -0.01, 11.99}) {
        auto shiftedNorth =
            makeMapTrafficActor(oneSegment(straight(1200, offset, offset - 40.0, 0.0, 100.0)),
                                "north.ovh", 8.0, 0.0, false);
        auto shiftedEast =
            makeMapTrafficActor(oneSegment(straight(1201, offset - 40.0, offset, 90.0, 100.0)),
                                "east.ovh", 8.0, 0.0, false);
        shiftedNorth.lengthMeters = 18.0;
        bool shiftedYieldObserved = false;
        for (int frame = 0; frame < 250; ++frame) {
            advanceMapTrafficDriving({&shiftedNorth, &shiftedEast}, {}, 0.1);
            shiftedYieldObserved = shiftedYieldObserved || shiftedNorth.junctionWaitSeconds > 0.0 ||
                                   shiftedEast.junctionWaitSeconds > 0.0;
            require(
                mapTrafficHasClearance(footprint(shiftedNorth), {footprint(shiftedEast)}, 0.49),
                "cross-cell reservations protect long vehicles across negative cell boundaries");
        }
        require(shiftedYieldObserved && shiftedNorth.distanceMeters > 60.0 &&
                    shiftedEast.distanceMeters > 60.0,
                "cross-cell reservation checks let both crossing vehicles traverse");
    }
    MapTrafficGroupRules committedPathRules;
    committedPathRules.groupIndex = 0;
    committedPathRules.priority = 64.0;
    MapTrafficGroupRules approachingPathRules;
    approachingPathRules.groupIndex = 0;
    approachingPathRules.priority = 192.0;
    MapTrafficRoute committedJunctionRoute = oneSegment(straight(1204, 0.0, -40.0, 0.0, 100.0));
    committedJunctionRoute.segments.front().points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}};
    MapTrafficRoute junctionClassificationRoute;
    MapTrafficRouteSegment approachSegment = straight(1206, 0.0, -40.0, 0.0, 40.0);
    MapTrafficRouteSegment junctionSegment = straight(1207, 0.0, 0.0, 0.0, 10.0);
    junctionSegment.points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}};
    junctionClassificationRoute.segments = {approachSegment, junctionSegment};
    junctionClassificationRoute.cumulativeEndDistances = {40.0, 50.0};
    junctionClassificationRoute.totalLength = 50.0;
    require(mapTrafficRoutePositionOnJunctionPath(junctionClassificationRoute, 45.0) &&
                !mapTrafficRoutePositionOnJunctionPath(junctionClassificationRoute, 10.0),
            "junction debug classification follows the actor's current route segment");
    auto partiallyCommitted = makeMapTrafficActor(junctionClassificationRoute,
                                                  "partially-committed.ovh", 8.0, 0.0, false);
    partiallyCommitted.distanceMeters = 39.0;
    require(
        !mapTrafficRoutePositionOnJunctionPath(partiallyCommitted.route,
                                               partiallyCommitted.distanceMeters) &&
            !mapTrafficRoutePositionOnJunctionPath(partiallyCommitted.route,
                                                   partiallyCommitted.distanceMeters -
                                                       partiallyCommitted.lengthMeters * 0.5) &&
            mapTrafficActorOnJunctionPath(partiallyCommitted, partiallyCommitted.distanceMeters),
        "a vehicle commits when its front, not only its center or rear, enters the junction");
    MapTrafficRoute articulatedJunctionRoute = junctionClassificationRoute;
    articulatedJunctionRoute.segments.push_back(straight(1208, 0.0, 10.0, 0.0, 50.0));
    articulatedJunctionRoute.cumulativeEndDistances = {40.0, 50.0, 100.0};
    articulatedJunctionRoute.totalLength = 100.0;
    auto rearOnlyJunctionActor =
        makeMapTrafficActor(articulatedJunctionRoute, "rear-only-junction.bus", 8.0, 0.0, false);
    rearOnlyJunctionActor.distanceMeters = 55.0;
    rearOnlyJunctionActor.articulatedRear =
        MapTrafficActor::ArticulatedRear{{-2.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 4.0, 2.0};
    auto ordinaryAtJunctionExit = rearOnlyJunctionActor;
    ordinaryAtJunctionExit.articulatedRear.reset();
    require(!mapTrafficActorOnJunctionPath(ordinaryAtJunctionExit,
                                           ordinaryAtJunctionExit.distanceMeters) &&
                mapTrafficActorOnJunctionPath(rearOnlyJunctionActor,
                                              rearOnlyJunctionActor.distanceMeters),
            "an articulated actor remains committed while its rear section occupies the junction");
    committedJunctionRoute.segments.front().pathRules.groups.push_back(committedPathRules);
    MapTrafficRoute approachingJunctionRoute = oneSegment(straight(1205, -40.0, 0.0, 90.0, 100.0));
    approachingJunctionRoute.segments.front().pathRules.groups.push_back(approachingPathRules);
    auto committedJunctionActor = makeMapTrafficActor(std::move(committedJunctionRoute),
                                                      "inside-junction.ovh", 8.0, 0.0, false);
    auto highPriorityApproach = makeMapTrafficActor(std::move(approachingJunctionRoute),
                                                    "approaching.ovh", 8.0, 0.0, false);
    committedJunctionActor.unscheduledGroupIndex = 0;
    highPriorityApproach.unscheduledGroupIndex = 0;
    committedJunctionActor.trafficRuleGroupIndex = 0;
    highPriorityApproach.trafficRuleGroupIndex = 0;
    committedJunctionActor.distanceMeters = 45.0;
    highPriorityApproach.distanceMeters = 35.0;
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&highPriorityApproach, &committedJunctionActor}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(highPriorityApproach),
                                       {footprint(committedJunctionActor)}, 0.49),
                "an approaching high-priority vehicle does not collide with junction traffic");
    }
    require(committedJunctionActor.distanceMeters > 60.0 &&
                highPriorityApproach.distanceMeters > 60.0,
            "a vehicle already committed to a junction clears before new priority traffic enters");
    const auto throughJunction = [&](int firstId, double startX, double startY, double heading,
                                     double directionX, double directionY) {
        MapTrafficRoute route;
        auto junctionPath = straight(firstId + 1, startX + directionX * 34.0,
                                     startY + directionY * 34.0, heading, 12.0);
        junctionPath.points = {{startX + directionX * 34.0, startY + directionY * 34.0, 0.0},
                               {startX + directionX * 46.0, startY + directionY * 46.0, 0.0}};
        route.segments = {straight(firstId, startX, startY, heading, 34.0), junctionPath,
                          straight(firstId + 2, startX + directionX * 46.0,
                                   startY + directionY * 46.0, heading, 40.0)};
        route.cumulativeEndDistances = {34.0, 46.0, 86.0};
        route.totalLength = 86.0;
        return route;
    };
    auto rearOccupyingJunction = makeMapTrafficActor(
        throughJunction(1680, 0.0, -40.0, 0.0, 0.0, 1.0), "rear-occupying.bus", 0.0, 0.0, false);
    rearOccupyingJunction.lengthMeters = 4.0;
    rearOccupyingJunction.widthMeters = 2.0;
    rearOccupyingJunction.distanceMeters = 50.0;
    rearOccupyingJunction.articulatedRear =
        MapTrafficActor::ArticulatedRear{{-2.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 4.0, 2.0};
    auto waitingForRearClearance = makeMapTrafficActor(
        throughJunction(1683, -40.0, 5.0, 90.0, 1.0, 0.0), "rear-clearance.ovh", 8.0, 0.0, false);
    waitingForRearClearance.distanceMeters = 20.0;
    for (int frame = 0; frame < 20; ++frame) {
        advanceMapTrafficDriving({&waitingForRearClearance, &rearOccupyingJunction}, {}, 0.1);
    }
    require(rearOccupyingJunction.distanceMeters == 50.0 &&
                waitingForRearClearance.distanceMeters < 32.0,
            "a trailer still in the junction reserves the crossing before the lead enters");
    rearOccupyingJunction.distanceMeters = 58.0;
    for (int frame = 0; frame < 60; ++frame) {
        advanceMapTrafficDriving({&waitingForRearClearance, &rearOccupyingJunction}, {}, 0.1);
    }
    require(waitingForRearClearance.distanceMeters > 34.0,
            "a crossing proceeds after the articulated rear clears the junction");
    MapTrafficRoute turningBusRoute;
    MapTrafficRouteSegment turningBusJunction;
    turningBusJunction.points = {{0.0, 0.0, 0.0}, {0.0, 4.0, 0.0}};
    turningBusRoute.segments = {straight(1590, 0.0, -20.0, 0.0, 20.0), turningBusJunction,
                                straight(1591, 0.0, 4.0, 90.0, 30.0)};
    turningBusRoute.cumulativeEndDistances = {20.0, 24.0, 54.0};
    turningBusRoute.totalLength = 54.0;
    auto turningBus = makeMapTrafficActor(turningBusRoute, "turning-bus.ovh", 8.0, 0.0, false);
    turningBus.isBus = true;
    turningBus.distanceMeters = 22.5;
    auto turningCar = makeMapTrafficActor(turningBusRoute, "turning-car.ovh", 8.0, 0.0, false);
    turningCar.distanceMeters = 22.5;
    const MapTrafficObstacle nearbyVehicle{{{3.7, 6.4, 0.0}, std::numbers::pi / 2.0, 0}, 2.5, 2.5};
    for (int frame = 0; frame < 80; ++frame) {
        advanceMapTrafficDriving({&turningBus}, {nearbyVehicle}, 0.1);
        advanceMapTrafficDriving({&turningCar}, {nearbyVehicle}, 0.1);
        require(mapTrafficHasClearance(footprint(turningBus), {nearbyVehicle}, 0.0) &&
                    mapTrafficHasClearance(footprint(turningCar), {nearbyVehicle}, 0.0),
                "vehicle-box leeway never permits actual footprint overlap");
    }
    require(turningBus.distanceMeters > 27.5 && turningCar.distanceMeters > 27.5,
            "committed bus and car turns tolerate small vehicle-box clearance");

    auto longJunctionRoute = throughJunction(1600, 0.0, -40.0, 0.0, 0.0, 1.0);
    longJunctionRoute.segments[1].points = {{0.0, -6.0, 0.0}, {0.0, 194.0, 0.0}};
    longJunctionRoute.segments[2] = straight(1602, 0.0, 194.0, 0.0, 40.0);
    longJunctionRoute.cumulativeEndDistances = {34.0, 234.0, 274.0};
    longJunctionRoute.totalLength = 274.0;
    auto distantQueueApproach =
        makeMapTrafficActor(longJunctionRoute, "distant-junction-queue.ovh", 8.0, 0.0, false);
    distantQueueApproach.distanceMeters = 20.0;
    distantQueueApproach.speedMetersPerSecond = 8.0;
    const MapTrafficObstacle distantQueue{{{0.0, 110.0, 0.0}, 0.0, 0}, 12.0, 2.5};
    for (int frame = 0; frame < 120; ++frame) {
        advanceMapTrafficDriving({&distantQueueApproach}, {distantQueue}, 0.1);
        require(mapTrafficHasClearance(footprint(distantQueueApproach), {distantQueue}, 0.49),
                "rolling junction lookahead preserves clearance from a distant queue");
    }
    require(distantQueueApproach.distanceMeters > 90.0 &&
                distantQueueApproach.speedMetersPerSecond > 4.0,
            "a distant queue on a long junction path cannot hold traffic at the path start");
    auto stoppedLongPath =
        makeMapTrafficActor(longJunctionRoute, "stopped-long-path.ovh", 8.0, 0.0, false);
    stoppedLongPath.distanceMeters = 40.0;
    stoppedLongPath.blockReason = MapTrafficBlockReason::Obstacle;
    auto distantLongPathCrossing =
        makeMapTrafficActor(throughJunction(1610, -40.0, 80.0, 90.0, 1.0, 0.0),
                            "distant-crossing.ovh", 8.0, 0.0, false);
    distantLongPathCrossing.distanceMeters = 20.0;
    distantLongPathCrossing.speedMetersPerSecond = 8.0;
    const MapTrafficObstacle holdingLongPath{{{0.0, 5.5, 0.0}, 0.0, 0}, 4.5, 1.8};
    for (int frame = 0; frame < 120; ++frame) {
        advanceMapTrafficDriving({&stoppedLongPath, &distantLongPathCrossing}, {holdingLongPath},
                                 0.1);
    }
    require(distantLongPathCrossing.distanceMeters > 70.0,
            "a stopped vehicle does not reserve a distant crossing on its remaining spline");
    auto longPathPriorityRoute = longJunctionRoute;
    for (auto& segment : longPathPriorityRoute.segments) {
        segment.pathRules.priority = 1.0;
    }
    auto priorityCrossingRoute = throughJunction(1620, -40.0, 80.0, 90.0, 1.0, 0.0);
    for (auto& segment : priorityCrossingRoute.segments) {
        segment.pathRules.priority = 200.0;
    }
    auto lowOnLongPath =
        makeMapTrafficActor(longPathPriorityRoute, "low-on-long-path.ovh", 8.0, 0.0, false);
    auto highAtLocalCrossing =
        makeMapTrafficActor(priorityCrossingRoute, "high-local-crossing.ovh", 8.0, 0.0, false);
    lowOnLongPath.distanceMeters = 100.0;
    highAtLocalCrossing.distanceMeters = 20.0;
    lowOnLongPath.speedMetersPerSecond = 8.0;
    highAtLocalCrossing.speedMetersPerSecond = 8.0;
    bool highCrossedFirst = false;
    for (int frame = 0; frame < 200; ++frame) {
        advanceMapTrafficDriving({&lowOnLongPath, &highAtLocalCrossing}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(lowOnLongPath), {footprint(highAtLocalCrossing)},
                                       0.49),
                "local priority arbitration retains physical clearance on a long junction path");
        highCrossedFirst = highCrossedFirst || (highAtLocalCrossing.distanceMeters > 45.0 &&
                                                lowOnLongPath.distanceMeters < 120.0);
    }
    require(highCrossedFirst && lowOnLongPath.distanceMeters > 150.0,
            "being on a long junction spline does not outrank priority at a later crossing");
    auto splitLongPathRoute = longPathPriorityRoute;
    splitLongPathRoute.segments.clear();
    splitLongPathRoute.cumulativeEndDistances.clear();
    splitLongPathRoute.segments.push_back(longPathPriorityRoute.segments.front());
    splitLongPathRoute.cumulativeEndDistances.push_back(34.0);
    for (int piece = 0; piece < 50; ++piece) {
        auto path = longPathPriorityRoute.segments[1];
        path.points = {{0.0, -6.0 + piece * 4.0, 0.0}, {0.0, -2.0 + piece * 4.0, 0.0}};
        splitLongPathRoute.segments.push_back(std::move(path));
        splitLongPathRoute.cumulativeEndDistances.push_back(38.0 + piece * 4.0);
    }
    splitLongPathRoute.segments.push_back(longPathPriorityRoute.segments.back());
    splitLongPathRoute.cumulativeEndDistances.push_back(274.0);
    const auto compareLongPathPartition = [&](const MapTrafficRoute& route) {
        auto low = makeMapTrafficActor(route, "partition-low.ovh", 8.0, 0.0, false);
        auto high =
            makeMapTrafficActor(priorityCrossingRoute, "partition-high.ovh", 8.0, 0.0, false);
        low.distanceMeters = 100.0;
        high.distanceMeters = 20.0;
        low.speedMetersPerSecond = 8.0;
        high.speedMetersPerSecond = 8.0;
        std::vector<std::array<double, 4>> trace;
        for (int frame = 0; frame < 140; ++frame) {
            advanceMapTrafficDriving({&low, &high}, {}, 0.1);
            trace.push_back({low.distanceMeters, high.distanceMeters, low.speedMetersPerSecond,
                             high.speedMetersPerSecond});
        }
        return trace;
    };
    const auto continuousPathTrace = compareLongPathPartition(longPathPriorityRoute);
    const auto splitPathTrace = compareLongPathPartition(splitLongPathRoute);
    for (std::size_t frame = 0; frame < continuousPathTrace.size(); ++frame) {
        for (std::size_t value = 0; value < continuousPathTrace[frame].size(); ++value) {
            requireNear(splitPathTrace[frame][value], continuousPathTrace[frame][value],
                        "junction priority and speed are invariant under harmless path splits");
        }
    }
    auto redPriorityRoute = priorityCrossingRoute;
    redPriorityRoute.segments[1].trafficSignal =
        MapTrafficSignalSchedule{120.0, {{0, 20.0}, {6, 100.0}}};
    auto redPriorityVehicle =
        makeMapTrafficActor(redPriorityRoute, "red-priority.ovh", 8.0, 0.0, false);
    auto permissiveLongPath =
        makeMapTrafficActor(longPathPriorityRoute, "permissive-long-path.ovh", 8.0, 0.0, false);
    redPriorityVehicle.distanceMeters = 20.0;
    permissiveLongPath.distanceMeters = 100.0;
    redPriorityVehicle.speedMetersPerSecond = 8.0;
    permissiveLongPath.speedMetersPerSecond = 8.0;
    for (int frame = 0; frame < 150; ++frame) {
        advanceMapTrafficDriving({&permissiveLongPath, &redPriorityVehicle}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(permissiveLongPath),
                                       {footprint(redPriorityVehicle)}, 0.49),
                "red-signal priority traffic remains separated from the permitted movement");
    }
    require(permissiveLongPath.distanceMeters > 200.0 &&
                redPriorityVehicle.distanceMeters < 34.0 - redPriorityVehicle.lengthMeters * 0.5 &&
                redPriorityVehicle.blockReason == MapTrafficBlockReason::Signal,
            "a vehicle held at red cannot reserve a crossing beyond its stop line");
    for (int frame = 0; frame < 120; ++frame) {
        advanceMapTrafficDriving({&permissiveLongPath, &redPriorityVehicle}, {}, 0.1,
                                 20.0 + frame * 0.1);
        require(mapTrafficHasClearance(footprint(permissiveLongPath),
                                       {footprint(redPriorityVehicle)}, 0.49),
                "priority traffic resumes safely when its signal turns green");
    }
    require(redPriorityVehicle.distanceMeters > 70.0,
            "signal-clipped local reservations are rebuilt when green permits entry");
    MapTrafficRoute longMergeRoute;
    auto longMergePath = straight(1631, 0.0, -6.0, 45.0, 1.0);
    longMergePath.points = {{0.0, -6.0, 0.0}, {6.0, 0.0, 0.0}, {206.0, 0.0, 0.0}};
    longMergeRoute.segments = {straight(1630, 0.0, -40.0, 0.0, 34.0), longMergePath,
                               straight(1632, 206.0, 0.0, 90.0, 40.0)};
    const double longMergeLength = std::sqrt(72.0) + 200.0;
    longMergeRoute.cumulativeEndDistances = {34.0, 34.0 + longMergeLength, 74.0 + longMergeLength};
    longMergeRoute.totalLength = longMergeRoute.cumulativeEndDistances.back();
    auto localMerger = makeMapTrafficActor(longMergeRoute, "local-merger.ovh", 8.0, 0.0, false);
    auto remoteMergedLaneVehicle =
        makeMapTrafficActor(oneSegment(straight(1633, 0.0, 0.0, 90.0, 250.0)),
                            "remote-merged-lane.ovh", 0.0, 0.0, false);
    localMerger.distanceMeters = 20.0;
    localMerger.speedMetersPerSecond = 8.0;
    remoteMergedLaneVehicle.distanceMeters = 120.0;
    for (int frame = 0; frame < 180; ++frame) {
        advanceMapTrafficDriving({&localMerger, &remoteMergedLaneVehicle}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(localMerger), {footprint(remoteMergedLaneVehicle)},
                                       0.49),
                "a local merge into a long occupied spline preserves vehicle clearance");
    }
    require(localMerger.distanceMeters > 90.0,
            "a remote vehicle on a long downstream spline cannot hold a clear local merge");
    const auto singleLaneCorridor = [&](int id, bool reverse) {
        MapTrafficRoute route;
        const double direction = reverse ? -1.0 : 1.0;
        const double startY = reverse ? 240.0 : -40.0;
        const double heading = reverse ? 180.0 : 0.0;
        auto shared = straight(id + 1, 0.0, startY + direction * 40.0, heading, 200.0);
        shared.points = {{0.0, startY + direction * 40.0, 0.0},
                         {0.0, startY + direction * 220.0, 0.0},
                         {direction * 20.0, startY + direction * 240.0, 0.0}};
        const double sharedLength = 180.0 + std::sqrt(800.0);
        route.segments = {straight(id, 0.0, startY, heading, 40.0), shared,
                          straight(id + 2, direction * 20.0, startY + direction * 240.0,
                                   reverse ? 270.0 : 90.0, 40.0)};
        route.cumulativeEndDistances = {40.0, 40.0 + sharedLength, 80.0 + sharedLength};
        route.totalLength = route.cumulativeEndDistances.back();
        return route;
    };
    auto northCorridor =
        makeMapTrafficActor(singleLaneCorridor(1640, false), "corridor-north.ovh", 8.0, 0.0, false);
    auto southCorridor =
        makeMapTrafficActor(singleLaneCorridor(1650, true), "corridor-south.ovh", 8.0, 0.0, false);
    northCorridor.distanceMeters = 20.0;
    southCorridor.distanceMeters = 20.0;
    northCorridor.speedMetersPerSecond = 8.0;
    southCorridor.speedMetersPerSecond = 8.0;
    for (const bool northStartsAtRed : {false, true}) {
        northCorridor.distanceMeters = 20.0;
        southCorridor.distanceMeters = 20.0;
        northCorridor.speedMetersPerSecond = 8.0;
        southCorridor.speedMetersPerSecond = 8.0;
        northCorridor.junctionClaimEndMeters.reset();
        southCorridor.junctionClaimEndMeters.reset();
        northCorridor.blockReason = MapTrafficBlockReason::None;
        southCorridor.blockReason = MapTrafficBlockReason::None;
        if (northStartsAtRed) {
            northCorridor.route.segments[1].trafficSignal =
                MapTrafficSignalSchedule{120.0, {{0, 20.0}, {6, 100.0}}};
        }
        for (int frame = 0; frame < 800; ++frame) {
            advanceMapTrafficDriving({&northCorridor, &southCorridor}, {}, 0.1, frame * 0.1);
            require(
                mapTrafficHasClearance(footprint(northCorridor), {footprint(southCorridor)}, 0.49),
                "opposing single-lane corridor traffic retains physical clearance");
            if (northStartsAtRed && frame == 120) {
                require(northCorridor.distanceMeters < 40.0 && southCorridor.distanceMeters > 100.0,
                        "a red-held vehicle cannot claim an unentered single-lane corridor");
            }
        }
        require(northCorridor.distanceMeters > 260.0 && southCorridor.distanceMeters > 260.0,
                "exclusive opposing-corridor admission prevents a head-on deadlock on long paths");
    }
    auto claimNorth = makeMapTrafficActor(throughJunction(1300, 0.0, -40.0, 0.0, 0.0, 1.0),
                                          "claim-north.ovh", 8.0, 0.0, false);
    auto claimEast = makeMapTrafficActor(throughJunction(1310, -40.0, 0.0, 90.0, 1.0, 0.0),
                                         "claim-east.ovh", 8.0, 0.0, false);
    claimNorth.distanceMeters = 20.0;
    claimEast.distanceMeters = 20.0;
    claimNorth.speedMetersPerSecond = 8.0;
    claimEast.speedMetersPerSecond = 8.0;
    bool junctionClaimWaitObserved = false;
    double slowestCommittedSpeed = std::numeric_limits<double>::infinity();
    for (int frame = 0; frame < 400; ++frame) {
        advanceMapTrafficDriving({&claimNorth, &claimEast}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(claimNorth), {footprint(claimEast)}, 0.49),
                "junction claims keep simultaneously arriving crossing vehicles separated");
        for (const MapTrafficActor* actor : {&claimNorth, &claimEast}) {
            junctionClaimWaitObserved =
                junctionClaimWaitObserved ||
                actor->blockReason == MapTrafficBlockReason::JunctionTraffic;
            if (actor->distanceMeters < 70.0 &&
                mapTrafficActorOnJunctionPath(*actor, actor->distanceMeters)) {
                slowestCommittedSpeed =
                    std::min(slowestCommittedSpeed, actor->speedMetersPerSecond);
            }
        }
    }
    require(junctionClaimWaitObserved,
            "a vehicle waits outside a junction claimed by a conflicting vehicle");
    require(slowestCommittedSpeed > 1.0,
            "vehicles admitted into a claimed junction never stop inside it");
    require(claimNorth.distanceMeters > 70.0 && claimEast.distanceMeters > 70.0,
            "both conflicting junction movements traverse after claims are released");
    for (const bool closedLoop : {false, true}) {
        auto loopingNorthRoute = throughJunction(1660, 0.0, -40.0, 0.0, 0.0, 1.0);
        auto loopingEastRoute = throughJunction(1670, -40.0, 0.0, 90.0, 1.0, 0.0);
        loopingNorthRoute.segments.insert(loopingNorthRoute.segments.end(),
                                          {straight(1663, 0.0, 46.0, 90.0, 40.0),
                                           straight(1664, 40.0, 46.0, 180.0, 86.0),
                                           straight(1665, 40.0, -40.0, 270.0, 40.0)});
        loopingEastRoute.segments.insert(loopingEastRoute.segments.end(),
                                         {straight(1673, 46.0, 0.0, 0.0, 40.0),
                                          straight(1674, 46.0, 40.0, 270.0, 86.0),
                                          straight(1675, -40.0, 40.0, 180.0, 40.0)});
        for (auto* route : {&loopingNorthRoute, &loopingEastRoute}) {
            route->cumulativeEndDistances.insert(route->cumulativeEndDistances.end(),
                                                 {126.0, 212.0, 252.0});
            route->totalLength = 252.0;
            route->closed = closedLoop;
            if (!closedLoop) {
                route->loopStartDistance = 0.0;
            }
        }
        auto loopingNorth =
            makeMapTrafficActor(loopingNorthRoute, "looping-north.ovh", 8.0, 0.0, false);
        auto loopingEast =
            makeMapTrafficActor(loopingEastRoute, "looping-east.ovh", 8.0, 0.0, false);
        loopingNorth.distanceMeters = 20.0;
        loopingEast.distanceMeters = 20.0;
        loopingNorth.speedMetersPerSecond = 8.0;
        loopingEast.speedMetersPerSecond = 8.0;
        double slowestLoopJunctionSpeed = std::numeric_limits<double>::infinity();
        for (int frame = 0; frame < 140; ++frame) {
            advanceMapTrafficDriving({&loopingNorth, &loopingEast}, {}, 0.1);
            require(mapTrafficHasClearance(footprint(loopingNorth), {footprint(loopingEast)}, 0.49),
                    "looping-route junction admission preserves crossing clearance");
            for (const auto* actor : {&loopingNorth, &loopingEast}) {
                if (mapTrafficActorOnJunctionPath(*actor, actor->distanceMeters)) {
                    slowestLoopJunctionSpeed =
                        std::min(slowestLoopJunctionSpeed, actor->speedMetersPerSecond);
                }
            }
        }
        require(loopingNorth.distanceMeters > 60.0 && loopingEast.distanceMeters > 60.0 &&
                    slowestLoopJunctionSpeed > 1.0,
                "closed and entry-loop routes use junction admission rather than stopping inside");
    }
    auto committedPerpendicularNorth =
        makeMapTrafficActor(throughJunction(1350, 0.0, -40.0, 0.0, 0.0, 1.0),
                            "committed-perpendicular-north.ovh", 8.0, 0.0, false);
    auto committedPerpendicularEast =
        makeMapTrafficActor(throughJunction(1360, -40.0, 0.0, 90.0, 1.0, 0.0),
                            "committed-perpendicular-east.ovh", 8.0, 0.0, false);
    committedPerpendicularNorth.distanceMeters = 35.0;
    committedPerpendicularEast.distanceMeters = 35.0;
    committedPerpendicularNorth.speedMetersPerSecond = 8.0;
    committedPerpendicularEast.speedMetersPerSecond = 8.0;
    for (int frame = 0; frame < 250; ++frame) {
        advanceMapTrafficDriving({&committedPerpendicularNorth, &committedPerpendicularEast}, {},
                                 0.1);
        require(mapTrafficHasClearance(footprint(committedPerpendicularNorth),
                                       {footprint(committedPerpendicularEast)}, 0.49),
                "committed perpendicular vehicles retain crossing clearance");
    }
    require(committedPerpendicularNorth.distanceMeters > 60.0 &&
                committedPerpendicularEast.distanceMeters > 60.0,
            "one committed perpendicular vehicle clears before the other proceeds");
    const auto junctionRouteFromPose = [&](int id, double x, double y, double headingDegrees) {
        constexpr double approachLength = 20.0;
        constexpr double connectorLength = 20.0;
        constexpr double exitLength = 30.0;
        const double headingRadians = headingDegrees * std::acos(-1.0) / 180.0;
        auto approach =
            straight(id, x - std::sin(headingRadians) * approachLength,
                     y - std::cos(headingRadians) * approachLength, headingDegrees, approachLength);
        auto connector = straight(id + 1, x, y, headingDegrees, connectorLength);
        connector.points = {{x, y, 0.0},
                            {x + std::sin(headingRadians) * connectorLength,
                             y + std::cos(headingRadians) * connectorLength, 0.0}};
        auto exit =
            straight(id + 2, x + std::sin(headingRadians) * connectorLength,
                     y + std::cos(headingRadians) * connectorLength, headingDegrees, exitLength);
        MapTrafficRoute route;
        route.segments = {approach, connector, exit};
        route.cumulativeEndDistances = {approachLength, approachLength + connectorLength,
                                        approachLength + connectorLength + exitLength};
        route.totalLength = route.cumulativeEndDistances.back();
        return route;
    };
    for (const bool reverseOrder : {false, true}) {
        auto approaching = makeMapTrafficActor(
            junctionRouteFromPose(1450, -6.0, 0.0, 90.0), "crossing-approach.ovh", 4.0, 0.0,
            false);
        auto occupying = makeMapTrafficActor(
            junctionRouteFromPose(1460, 0.0, 0.0, 0.0), "crossing-occupant.ovh", 4.0, 0.0,
            false);
        approaching.distanceMeters = occupying.distanceMeters = 20.0;
        approaching.speedMetersPerSecond = 2.0;
        const std::vector<MapTrafficActor*> actors =
            reverseOrder ? std::vector<MapTrafficActor*>{&occupying, &approaching}
                         : std::vector<MapTrafficActor*>{&approaching, &occupying};
        for (int frame = 0; frame < 300; ++frame) {
            advanceMapTrafficDriving(actors, {}, 0.1);
            require(mapTrafficHasClearance(footprint(approaching), {footprint(occupying)}, 0.0),
                    "an occupied crossing retains clearance as its occupant moves away");
        }
        require(occupying.distanceMeters > 40.0 && approaching.distanceMeters > 40.0,
                "a stopped crossing occupant clears before approaching traffic passes");
    }
    {
        const auto pointRoute = [](const std::array<double, 3>& start,
                                   const std::array<double, 3>& end) {
            MapTrafficRouteSegment segment;
            segment.points = {start, end};
            MapTrafficRoute route;
            route.segments = {segment};
            route.cumulativeEndDistances = {100.0};
            route.totalLength = 100.0;
            return route;
        };
        auto occupant = makeMapTrafficActor(pointRoute({-20.0, 0.0, 0.0}, {80.0, 0.0, 0.0}),
                                            "wide-crossing-occupant.ovh", 10.0, 0.0, false);
        auto priority = makeMapTrafficActor(pointRoute({0.0, -24.95, 0.0}, {0.0, 75.05, 0.0}),
                                           "wide-crossing-priority.ovh", 0.35, 0.0, false);
        occupant.distanceMeters = priority.distanceMeters = 20.0;
        occupant.speedMetersPerSecond = priority.speedMetersPerSecond = 0.0;
        occupant.lengthMeters = 10.0;
        occupant.widthMeters = 1.8;
        priority.lengthMeters = 4.5;
        priority.widthMeters = 5.0;
        advanceMapTrafficDriving({&priority, &occupant}, {}, 0.05);
        require(occupant.distanceMeters > 20.001 &&
                    mapTrafficHasClearance(footprint(occupant), {footprint(priority)}, 0.0),
                "a stopped vehicle clears a wide priority vehicle's occupied crossing");
    }
    {
        const auto crossingRoute = [](const std::array<double, 3>& start,
                                      const std::array<double, 3>& end) {
            MapTrafficRouteSegment segment;
            segment.points = {start, end};
            MapTrafficRoute route;
            route.segments = {segment};
            route.totalLength = 100.0;
            route.cumulativeEndDistances = {100.0};
            return route;
        };
        for (const bool nearbyFirst : {false, true}) {
            auto distant = makeMapTrafficActor(
                crossingRoute({15.0, -15.0, 0.0}, {15.0, 85.0, 0.0}), "distant-crossing.ovh",
                2.0, 0.0, false);
            auto nearby = makeMapTrafficActor(
                crossingRoute({10.0, -10.0, 0.0}, {10.0, 90.0, 0.0}), "nearby-crossing.ovh",
                2.0, 0.0, false);
            auto yielding = makeMapTrafficActor(
                crossingRoute({0.0, 0.0, 0.0}, {100.0, 0.0, 0.0}), "yielding-crossings.ovh",
                2.0, 0.0, false);
            if (nearbyFirst) {
                advanceMapTrafficDriving({&nearby, &distant, &yielding}, {}, 0.05);
            } else {
                advanceMapTrafficDriving({&distant, &nearby, &yielding}, {}, 0.05);
            }
            require(yielding.blockReason == MapTrafficBlockReason::JunctionTraffic &&
                        yielding.blockingActor == &nearby,
                    "the closest crossing is reported as the limiting priority vehicle");
        }
    }
    auto collisionBlockedEast = makeMapTrafficActor(junctionRouteFromPose(1362, 0.0, 0.0, 90.0),
                                                    "collision-blocked-east.ovh", 8.0, 0.0, false);
    auto collisionBlockedNorth =
        makeMapTrafficActor(junctionRouteFromPose(1363, 5.0, -5.0, 0.0),
                            "collision-blocked-north.ovh", 8.0, 0.0, false);
    collisionBlockedEast.distanceMeters = 20.2;
    collisionBlockedNorth.distanceMeters = 20.2;
    collisionBlockedEast.speedMetersPerSecond = 8.0;
    collisionBlockedNorth.speedMetersPerSecond = 8.0;
    collisionBlockedEast.junctionWaitSeconds = 18.0;
    collisionBlockedNorth.junctionWaitSeconds = 18.0;
    collisionBlockedEast.blockReason = MapTrafficBlockReason::Collision;
    collisionBlockedNorth.blockReason = MapTrafficBlockReason::Collision;
    collisionBlockedEast.blockingActor = &collisionBlockedNorth;
    collisionBlockedNorth.blockingActor = &collisionBlockedEast;
    require(mapTrafficHasClearance(footprint(collisionBlockedEast),
                                   {footprint(collisionBlockedNorth)}, 0.0),
            "collision recovery begins before overlapping vehicle bodies");
    bool collisionPairCleared = false;
    double previousEastDistance = collisionBlockedEast.distanceMeters;
    double previousNorthDistance = collisionBlockedNorth.distanceMeters;
    for (int frame = 0; frame < 600; ++frame) {
        advanceMapTrafficDriving({&collisionBlockedEast, &collisionBlockedNorth}, {}, 0.1);
        const bool hasClearance = mapTrafficHasClearance(footprint(collisionBlockedEast),
                                                         {footprint(collisionBlockedNorth)}, 0.0);
        require(!collisionPairCleared || hasClearance,
                "collision recovery preserves clearance after the vehicles separate");
        require(collisionBlockedEast.distanceMeters + 1.0e-9 >= previousEastDistance &&
                    collisionBlockedNorth.distanceMeters + 1.0e-9 >= previousNorthDistance,
                "collision-blocked junction vehicles never retreat along their routes");
        collisionPairCleared = collisionPairCleared || hasClearance;
        previousEastDistance = collisionBlockedEast.distanceMeters;
        previousNorthDistance = collisionBlockedNorth.distanceMeters;
    }
    require(collisionPairCleared && collisionBlockedEast.distanceMeters > 40.0 &&
                collisionBlockedNorth.distanceMeters > 40.0,
            "collision-blocked crossing vehicles break the deadlock and both clear");
    const auto parallelJunctionRoute = [&](int splineId, double y) {
        auto path = straight(splineId, 0.0, y, 90.0, 30.0);
        path.points = {{0.0, y, 0.0}, {30.0, y, 0.0}};
        return oneSegment(path);
    };
    auto closeTurningLaneA = makeMapTrafficActor(parallelJunctionRoute(1365, 0.0),
                                                 "close-turning-a.ovh", 8.0, 0.0, false);
    auto closeTurningLaneB = makeMapTrafficActor(parallelJunctionRoute(1366, 1.95),
                                                 "close-turning-b.ovh", 8.0, 0.0, false);
    closeTurningLaneA.distanceMeters = 5.0;
    closeTurningLaneB.distanceMeters = 5.0;
    for (int frame = 0; frame < 50; ++frame) {
        advanceMapTrafficDriving({&closeTurningLaneA, &closeTurningLaneB}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(closeTurningLaneA), {footprint(closeTurningLaneB)},
                                       0.0),
                "relaxed in-junction collision checks never allow actual body overlap");
        require(closeTurningLaneA.blockReason != MapTrafficBlockReason::Collision &&
                    closeTurningLaneB.blockReason != MapTrafficBlockReason::Collision,
                "vehicles with tight but physically clear turning paths are not collision-blocked");
        require(closeTurningLaneA.blockReason != MapTrafficBlockReason::JunctionTraffic &&
                    closeTurningLaneB.blockReason != MapTrafficBlockReason::JunctionTraffic,
                "vehicles on parallel clear paths do not yield to each other");
    }
    require(closeTurningLaneA.distanceMeters > 10.0 && closeTurningLaneB.distanceMeters > 10.0,
            "vehicles with physically clear paths continue through the junction");
    const auto makeShallowMergeRoute = [&](int approachId, double headingDegrees) {
        constexpr double approachLength = 18.0;
        const double headingRadians = headingDegrees * std::acos(-1.0) / 180.0;
        MapTrafficRoute route;
        route.segments = {straight(approachId, -std::sin(headingRadians) * approachLength,
                                   -std::cos(headingRadians) * approachLength, headingDegrees,
                                   approachLength),
                          straight(1344, 0.0, 0.0, 90.0, 70.0)};
        route.cumulativeEndDistances = {approachLength, approachLength + 70.0};
        route.totalLength = route.cumulativeEndDistances.back();
        return route;
    };
    auto shallowMergeFirst = makeMapTrafficActor(makeShallowMergeRoute(1342, 72.0),
                                                 "shallow-merge-first.ovh", 8.0, 0.0, false);
    auto shallowMergeSecond = makeMapTrafficActor(makeShallowMergeRoute(1343, 90.0),
                                                  "shallow-merge-second.ovh", 8.0, 0.0, false);
    shallowMergeFirst.speedMetersPerSecond = 8.0;
    shallowMergeSecond.speedMetersPerSecond = 8.0;
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&shallowMergeFirst, &shallowMergeSecond}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(shallowMergeFirst),
                                       {footprint(shallowMergeSecond)}, 0.49),
                "shallow-angle same-direction merges retain clearance without join reservations");
    }
    require(shallowMergeFirst.distanceMeters > 60.0 && shallowMergeSecond.distanceMeters > 60.0,
            "vehicles continue through shared road flow without a spline-boundary deadlock");
    const auto makeSharedExitRoute = [&](int approachId, double headingDegrees, bool pointPath) {
        constexpr double approachLength = 30.0;
        constexpr double exitLength = 70.0;
        const double headingRadians = headingDegrees * std::acos(-1.0) / 180.0;
        auto approach =
            straight(approachId, -std::sin(headingRadians) * approachLength,
                     -std::cos(headingRadians) * approachLength, headingDegrees, approachLength);
        if (pointPath) {
            approach.points = {{-std::sin(headingRadians) * approachLength,
                                -std::cos(headingRadians) * approachLength, 0.0},
                               {0.0, 0.0, 0.0}};
        }
        auto exit = straight(1390, 0.0, 0.0, 90.0, exitLength);
        MapTrafficRoute route;
        route.segments = {approach, exit};
        route.cumulativeEndDistances = {approachLength, approachLength + exitLength};
        route.totalLength = route.cumulativeEndDistances.back();
        return route;
    };
    for (const bool pointPath : {false, true}) {
        auto diagonalMerge = makeMapTrafficActor(makeSharedExitRoute(1391, 60.0, pointPath),
                                                 "diagonal-merge.ovh", 8.0, 0.0, false);
        auto straightMerge = makeMapTrafficActor(makeSharedExitRoute(1392, 90.0, pointPath),
                                                 "straight-merge.ovh", 8.0, 0.0, false);
        if (pointPath) {
            diagonalMerge.lengthMeters = straightMerge.lengthMeters = 10.0;
            diagonalMerge.distanceMeters = simultaneousPointMerge ? 0.0 : 12.0;
        }
        diagonalMerge.speedMetersPerSecond = 8.0;
        straightMerge.speedMetersPerSecond = 8.0;
        const std::vector<MapTrafficActor*> mergeActors =
            reverseMergeActors ? std::vector<MapTrafficActor*>{&straightMerge, &diagonalMerge}
                               : std::vector<MapTrafficActor*>{&diagonalMerge, &straightMerge};
        for (int frame = 0; frame < 300; ++frame) {
            advanceMapTrafficDriving(mergeActors, {}, 0.1);
            if (!mapTrafficHasClearance(footprint(diagonalMerge), {footprint(straightMerge)},
                                        pointPath ? 0.0 : 0.49)) {
                throw std::runtime_error(
                    "moving-block merge clearance: points=" + std::to_string(pointPath) +
                    " frame=" + std::to_string(frame) +
                    " first=" + std::to_string(diagonalMerge.distanceMeters) +
                    " second=" + std::to_string(straightMerge.distanceMeters) +
                    " physical=" + std::to_string(mapTrafficHasClearance(
                        footprint(diagonalMerge), {footprint(straightMerge)}, 0.0)));
            }
        }
        if (simultaneousPointMerge) {
            auto first = makeMapTrafficActor(makeSharedExitRoute(1393, 60.0, true),
                                             "three-way-first.ovh", 8.0, 0.0, false);
            auto second = makeMapTrafficActor(makeSharedExitRoute(1394, 90.0, true),
                                              "three-way-second.ovh", 8.0, 0.0, false);
            auto third = makeMapTrafficActor(makeSharedExitRoute(1395, 120.0, true),
                                             "three-way-third.ovh", 8.0, 0.0, false);
            first.lengthMeters = second.lengthMeters = third.lengthMeters = 10.0;
            first.speedMetersPerSecond = second.speedMetersPerSecond = third.speedMetersPerSecond = 8.0;
            const std::vector<MapTrafficActor*> actors =
                reverseMergeActors ? std::vector<MapTrafficActor*>{&third, &second, &first}
                                   : std::vector<MapTrafficActor*>{&first, &second, &third};
            for (int frame = 0; frame < 600; ++frame) {
                advanceMapTrafficDriving(actors, {}, 0.1);
                require(mapTrafficHasClearance(footprint(first),
                                               {footprint(second), footprint(third)}, 0.0) &&
                            mapTrafficHasClearance(footprint(second), {footprint(third)}, 0.0),
                        "three-way merge preserves physical clearance");
            }
            if (first.distanceMeters <= 60.0 || second.distanceMeters <= 60.0 ||
                third.distanceMeters <= 60.0) {
                throw std::runtime_error(
                    "three-way merge deadlock: first=" + std::to_string(first.distanceMeters) +
                    " reason=" + mapTrafficBlockReasonName(first.blockReason) +
                    " second=" + std::to_string(second.distanceMeters) +
                    " reason=" + mapTrafficBlockReasonName(second.blockReason) +
                    " third=" + std::to_string(third.distanceMeters) +
                    " reason=" + mapTrafficBlockReasonName(third.blockReason));
            }
        }
        if (diagonalMerge.distanceMeters <= 60.0 || straightMerge.distanceMeters <= 60.0) {
            throw std::runtime_error(
                "shared-exit merge deadlock: point_path=" + std::to_string(pointPath) +
                " first=" + std::to_string(diagonalMerge.distanceMeters) +
                " second=" + std::to_string(straightMerge.distanceMeters) +
                " first_reason=" + std::string(mapTrafficBlockReasonName(diagonalMerge.blockReason)) +
                " second_reason=" + std::string(mapTrafficBlockReasonName(straightMerge.blockReason)) +
                " first_wait=" + std::to_string(diagonalMerge.junctionWaitSeconds) +
                " second_wait=" + std::to_string(straightMerge.junctionWaitSeconds));
        }
    }
    MapTrafficRoute seamRoute;
    MapTrafficRoute seamLeaderRoute;
    for (int piece = 0; piece < 30; ++piece) {
        seamRoute.segments.push_back(straight(1700 + piece, 500.0, piece * 10.0, 0.0, 10.0));
        seamRoute.cumulativeEndDistances.push_back((piece + 1) * 10.0);
    }
    seamRoute.totalLength = 300.0;
    seamLeaderRoute = seamRoute;
    auto seamFollower = makeMapTrafficActor(seamRoute, "seam-follower.ovh", 8.0, 0.0, false);
    auto seamLeader = makeMapTrafficActor(seamLeaderRoute, "seam-leader.ovh", 8.0, 0.0, false);
    seamFollower.distanceMeters = 5.0;
    seamFollower.speedMetersPerSecond = 8.0;
    seamLeader.distanceMeters = 45.0;
    seamLeader.speedMetersPerSecond = 8.0;
    for (int frame = 0; frame < 250; ++frame) {
        advanceMapTrafficDriving({&seamFollower, &seamLeader}, {}, 0.1);
        require(seamFollower.speedMetersPerSecond > 7.9 && seamLeader.speedMetersPerSecond > 7.9,
                "same-direction traffic never slows at ordinary spline starts or ends");
    }
    auto slowTurnPath = straight(1321, 0.0, -40.0, 0.0, 80.0);
    slowTurnPath.points = {{0.0, -40.0, 0.0}, {0.0, 40.0, 0.0}};
    auto slowTurnaround =
        makeMapTrafficActor(oneSegment(slowTurnPath), "slow-turnaround.ovh", 2.0, 0.0, false);
    slowTurnaround.speedMetersPerSecond = 2.0;
    auto turnaroundCrossingApproach = straight(1322, -40.0, 0.0, 90.0, 30.0);
    auto turnaroundCrossingPath = straight(1323, -10.0, 0.0, 90.0, 20.0);
    turnaroundCrossingPath.points = {{-10.0, 0.0, 0.0}, {10.0, 0.0, 0.0}};
    MapTrafficRoute turnaroundCrossingRoute;
    turnaroundCrossingRoute.segments = {turnaroundCrossingApproach, turnaroundCrossingPath,
                                        straight(1324, 10.0, 0.0, 90.0, 40.0)};
    turnaroundCrossingRoute.cumulativeEndDistances = {30.0, 50.0, 90.0};
    turnaroundCrossingRoute.totalLength = 90.0;
    auto turnaroundCrossing = makeMapTrafficActor(std::move(turnaroundCrossingRoute),
                                                  "turnaround-crossing.ovh", 8.0, 0.0, false);
    turnaroundCrossing.distanceMeters = 20.0;
    turnaroundCrossing.speedMetersPerSecond = 8.0;
    bool turnaroundCrossingWaitedAtEntry = false;
    for (int frame = 0; frame < 450; ++frame) {
        advanceMapTrafficDriving({&turnaroundCrossing, &slowTurnaround}, {}, 0.1);
        turnaroundCrossingWaitedAtEntry =
            turnaroundCrossingWaitedAtEntry ||
            (turnaroundCrossing.distanceMeters < 30.0 &&
             turnaroundCrossing.blockReason == MapTrafficBlockReason::JunctionTraffic);
        require(mapTrafficHasClearance(footprint(turnaroundCrossing), {footprint(slowTurnaround)},
                                       0.49),
                "a crossing vehicle clears before a slow junction movement reaches the crossing");
    }
    require(
        !turnaroundCrossingWaitedAtEntry && turnaroundCrossing.distanceMeters > 70.0 &&
            slowTurnaround.distanceMeters > 70.0,
        "a moving vehicle's distant future junction path does not block entry for its full route");
    auto stoppedTurnaround =
        makeMapTrafficActor(oneSegment(slowTurnPath), "stopped-turnaround.ovh", 2.0, 0.0, false);
    stoppedTurnaround.distanceMeters = 40.0;
    stoppedTurnaround.speedMetersPerSecond = 0.0;
    stoppedTurnaround.blockReason = MapTrafficBlockReason::Obstacle;
    auto stoppedCrossingRoute = turnaroundCrossing.route;
    auto stoppedCrossing = makeMapTrafficActor(std::move(stoppedCrossingRoute),
                                               "stopped-crossing.ovh", 8.0, 0.0, false);
    stoppedCrossing.distanceMeters = 20.0;
    stoppedCrossing.speedMetersPerSecond = 8.0;
    advanceMapTrafficDriving({&stoppedCrossing, &stoppedTurnaround}, {}, 0.1);
    require(stoppedCrossing.distanceMeters < 30.0 - stoppedCrossing.lengthMeters * 0.5 &&
                stoppedCrossing.blockReason == MapTrafficBlockReason::JunctionTraffic,
            "a stopped vehicle occupying the crossing keeps conflicting approaches out");
    auto groundCrossingPath = straight(1330, 0.0, -40.0, 0.0, 100.0);
    groundCrossingPath.points = {{0.0, -40.0, 0.0}, {0.0, 60.0, 0.0}};
    auto elevatedCrossingPath = straight(1331, -40.0, 0.0, 90.0, 100.0);
    elevatedCrossingPath.points = {{-40.0, 0.0, 4.0}, {60.0, 0.0, 4.0}};
    auto groundCrossing =
        makeMapTrafficActor(oneSegment(groundCrossingPath), "ground-crossing.ovh", 8.0, 0.0, false);
    auto elevatedCrossing = makeMapTrafficActor(oneSegment(elevatedCrossingPath),
                                                "elevated-crossing.ovh", 8.0, 0.0, false);
    groundCrossing.distanceMeters = 35.0;
    elevatedCrossing.distanceMeters = 35.0;
    groundCrossing.speedMetersPerSecond = 8.0;
    elevatedCrossing.speedMetersPerSecond = 8.0;
    for (int frame = 0; frame < 100; ++frame) {
        advanceMapTrafficDriving({&groundCrossing, &elevatedCrossing}, {}, 0.1);
    }
    require(groundCrossing.distanceMeters > 60.0 && elevatedCrossing.distanceMeters > 60.0 &&
                groundCrossing.junctionWaitSeconds == 0.0 &&
                elevatedCrossing.junctionWaitSeconds == 0.0,
            "vertically separated spline overlaps do not block junction movement");
    auto claimLeader = makeMapTrafficActor(throughJunction(1320, 0.0, -40.0, 0.0, 0.0, 1.0),
                                           "claim-leader.ovh", 8.0, 0.0, false);
    auto claimFollower = makeMapTrafficActor(throughJunction(1320, 0.0, -40.0, 0.0, 0.0, 1.0),
                                             "claim-follower.ovh", 8.0, 0.0, false);
    claimLeader.distanceMeters = 30.0;
    claimFollower.distanceMeters = 16.0;
    claimLeader.speedMetersPerSecond = 8.0;
    claimFollower.speedMetersPerSecond = 8.0;
    bool followerOverlappedLeaderClaim = false;
    double slowestFollowerSpeed = std::numeric_limits<double>::infinity();
    for (int frame = 0; frame < 200; ++frame) {
        advanceMapTrafficDriving({&claimLeader, &claimFollower}, {}, 0.1);
        if (claimFollower.distanceMeters < 70.0) {
            slowestFollowerSpeed =
                std::min(slowestFollowerSpeed, claimFollower.speedMetersPerSecond);
        }
        followerOverlappedLeaderClaim =
            followerOverlappedLeaderClaim || (claimLeader.junctionClaimEndMeters.has_value() &&
                                              claimFollower.junctionClaimEndMeters.has_value());
    }
    require(slowestFollowerSpeed > 4.0,
            "a same-lane follower is not stopped at the entry by its leader's junction claim");
    require(followerOverlappedLeaderClaim && claimFollower.distanceMeters > 70.0,
            "a same-lane follower enters the junction while its leader still holds a claim");
    MapTrafficRoute differentExitLeaderRoute;
    auto differentExitApproach = straight(1325, 0.0, -40.0, 0.0, 34.0);
    auto differentExitTurn = straight(1326, 0.0, -6.0, 45.0, std::sqrt(72.0));
    differentExitTurn.points = {{0.0, -6.0, 0.0}, {6.0, 0.0, 0.0}};
    differentExitLeaderRoute.segments = {differentExitApproach, differentExitTurn,
                                         straight(1327, 6.0, 0.0, 90.0, 40.0)};
    differentExitLeaderRoute.cumulativeEndDistances = {34.0, 34.0 + std::sqrt(72.0),
                                                       74.0 + std::sqrt(72.0)};
    differentExitLeaderRoute.totalLength = differentExitLeaderRoute.cumulativeEndDistances.back();
    MapTrafficRoute differentExitFollowerRoute;
    auto differentExitFollowerApproach = differentExitApproach;
    auto differentExitThrough = straight(1328, 0.0, -6.0, 0.0, 12.0);
    differentExitThrough.points = {{0.0, -6.0, 0.0}, {0.0, 6.0, 0.0}};
    differentExitFollowerRoute.segments = {differentExitFollowerApproach, differentExitThrough,
                                           straight(1329, 0.0, 6.0, 0.0, 40.0)};
    differentExitFollowerRoute.cumulativeEndDistances = {34.0, 46.0, 86.0};
    differentExitFollowerRoute.totalLength = 86.0;
    auto differentExitLeader =
        makeMapTrafficActor(differentExitLeaderRoute, "different-exit-leader.ovh", 8.0, 0.0, false);
    auto differentExitFollower = makeMapTrafficActor(
        differentExitFollowerRoute, "different-exit-follower.ovh", 8.0, 0.0, false);
    differentExitLeader.distanceMeters = 32.5;
    differentExitFollower.distanceMeters = 20.0;
    differentExitLeader.speedMetersPerSecond = 8.0;
    differentExitFollower.speedMetersPerSecond = 8.0;
    bool differentExitFollowerEnteredDuringClaim = false;
    double slowestDifferentExitFollower = std::numeric_limits<double>::infinity();
    for (int frame = 0; frame < 160; ++frame) {
        advanceMapTrafficDriving({&differentExitLeader, &differentExitFollower}, {}, 0.1);
        slowestDifferentExitFollower =
            std::min(slowestDifferentExitFollower, differentExitFollower.speedMetersPerSecond);
        differentExitFollowerEnteredDuringClaim =
            differentExitFollowerEnteredDuringClaim ||
            (differentExitLeader.junctionClaimEndMeters.has_value() &&
             differentExitFollower.junctionClaimEndMeters.has_value());
        require(mapTrafficHasClearance(footprint(differentExitLeader),
                                       {footprint(differentExitFollower)}, 0.49),
                "different-exit queue movements preserve vehicle clearance");
    }
    require(differentExitFollowerEnteredDuringClaim && slowestDifferentExitFollower > 2.0 &&
                differentExitFollower.distanceMeters > 70.0,
            "a follower with a different exit does not wait for its leader to clear the junction");
    MapTrafficRoute segmentedLeaderRoute;
    segmentedLeaderRoute.segments.push_back(straight(1350, 0.0, -40.0, 0.0, 30.0));
    segmentedLeaderRoute.cumulativeEndDistances.push_back(30.0);
    for (int segmentIndex = 0; segmentIndex < 6; ++segmentIndex) {
        const double segmentStartY = -10.0 + segmentIndex * 1.5;
        auto segment = straight(1351 + segmentIndex, 0.0, segmentStartY, 0.0, 1.5);
        segment.points = {{0.0, segmentStartY, 0.0}, {0.0, segmentStartY + 1.5, 0.0}};
        segmentedLeaderRoute.segments.push_back(std::move(segment));
        segmentedLeaderRoute.cumulativeEndDistances.push_back(30.0 + (segmentIndex + 1) * 1.5);
    }
    segmentedLeaderRoute.segments.push_back(straight(1357, 0.0, -1.0, 0.0, 40.0));
    segmentedLeaderRoute.cumulativeEndDistances.push_back(79.0);
    segmentedLeaderRoute.totalLength = 79.0;
    MapTrafficRoute segmentedFollowerRoute;
    segmentedFollowerRoute.segments.push_back(straight(1350, 0.0, -40.0, 0.0, 30.0));
    auto segmentedFollowerTurn = straight(1358, 0.0, -10.0, 45.0, std::sqrt(200.0));
    segmentedFollowerTurn.points = {{0.0, -10.0, 0.0}, {10.0, 0.0, 0.0}};
    segmentedFollowerRoute.segments = {segmentedFollowerRoute.segments.front(),
                                       segmentedFollowerTurn,
                                       straight(1359, 10.0, 0.0, 90.0, 40.0)};
    segmentedFollowerRoute.cumulativeEndDistances = {30.0, 30.0 + std::sqrt(200.0),
                                                     70.0 + std::sqrt(200.0)};
    segmentedFollowerRoute.totalLength = segmentedFollowerRoute.cumulativeEndDistances.back();
    auto segmentedLeader =
        makeMapTrafficActor(segmentedLeaderRoute, "segmented-leader.ovh", 8.0, 0.0, false);
    auto segmentedFollower =
        makeMapTrafficActor(segmentedFollowerRoute, "segmented-follower.ovh", 8.0, 0.0, false);
    segmentedLeader.distanceMeters = 35.0;
    segmentedFollower.distanceMeters = 25.0;
    segmentedLeader.speedMetersPerSecond = 8.0;
    segmentedFollower.speedMetersPerSecond = 8.0;
    double slowestSegmentedFollowerSpeed = std::numeric_limits<double>::infinity();
    bool segmentedLeaderKeptStaleClaim = false;
    int segmentedFollowerJunctionWaitFrames = 0;
    for (int frame = 0; frame < 120; ++frame) {
        advanceMapTrafficDriving({&segmentedLeader, &segmentedFollower}, {}, 0.1);
        if (segmentedFollower.blockReason == MapTrafficBlockReason::JunctionTraffic) {
            ++segmentedFollowerJunctionWaitFrames;
        }
        if (segmentedFollower.distanceMeters < 60.0) {
            slowestSegmentedFollowerSpeed =
                std::min(slowestSegmentedFollowerSpeed, segmentedFollower.speedMetersPerSecond);
        }
        segmentedLeaderKeptStaleClaim =
            segmentedLeaderKeptStaleClaim || (segmentedLeader.distanceMeters > 43.0 &&
                                              segmentedLeader.junctionClaimEndMeters.has_value());
        require(mapTrafficHasClearance(footprint(segmentedLeader), {footprint(segmentedFollower)},
                                       0.49),
                "a follower with many junction connectors keeps clearance from its leader");
    }
    require(!segmentedLeaderKeptStaleClaim && slowestSegmentedFollowerSpeed > 2.0 &&
                segmentedFollower.distanceMeters > 60.0 && segmentedFollowerJunctionWaitFrames < 5,
            "a follower still shares its approach after its leader crosses several junction "
            "connectors");
    MapTrafficRoute sharedLaneLeaderRoute;
    sharedLaneLeaderRoute.segments = {straight(1340, 0.0, 0.0, 0.0, 100.0),
                                      straight(1341, 0.0, 100.0, 0.0, 50.0)};
    sharedLaneLeaderRoute.cumulativeEndDistances = {100.0, 150.0};
    sharedLaneLeaderRoute.totalLength = 150.0;
    auto movingSharedLaneLeader = makeMapTrafficActor(std::move(sharedLaneLeaderRoute),
                                                      "shared-lane-leader.ovh", 8.0, 0.0, false);
    auto sharedLaneFollower = makeMapTrafficActor(oneSegment(straight(1340, 0.0, 0.0, 0.0, 100.0)),
                                                  "shared-lane-follower.ovh", 8.0, 0.0, false);
    movingSharedLaneLeader.distanceMeters = 25.0;
    sharedLaneFollower.distanceMeters = 10.0;
    movingSharedLaneLeader.speedMetersPerSecond = 8.0;
    sharedLaneFollower.speedMetersPerSecond = 8.0;
    double slowestSharedLaneFollower = std::numeric_limits<double>::infinity();
    for (int frame = 0; frame < 80; ++frame) {
        advanceMapTrafficDriving({&movingSharedLaneLeader, &sharedLaneFollower}, {}, 0.1);
        slowestSharedLaneFollower =
            std::min(slowestSharedLaneFollower, sharedLaneFollower.speedMetersPerSecond);
        require(mapTrafficHasClearance(footprint(sharedLaneFollower),
                                       {footprint(movingSharedLaneLeader)}, 0.49),
                "a follower on a different route keeps clear of its shared-lane leader");
    }
    require(slowestSharedLaneFollower > 6.0,
            "a moving shared-lane leader is followed instead of being braked for as parked");
    const auto approachThen = [&](int approachId, MapTrafficRouteSegment junctionPath,
                                  MapTrafficRouteSegment exit) {
        MapTrafficRoute route;
        const double junctionLength = junctionPath.spline.placement.length;
        route.segments = {straight(approachId, 0.0, -40.0, 0.0, 34.0), std::move(junctionPath),
                          std::move(exit)};
        route.cumulativeEndDistances = {34.0, 34.0 + junctionLength, 74.0 + junctionLength};
        route.totalLength = 74.0 + junctionLength;
        return route;
    };
    auto straightOn = straight(1351, 0.0, -6.0, 0.0, 12.0);
    straightOn.points = {{0.0, -6.0, 0.0}, {0.0, 6.0, 0.0}};
    auto turnOff = straight(1352, 0.0, -6.0, 45.0, std::sqrt(72.0));
    turnOff.points = {{0.0, -6.0, 0.0}, {6.0, 0.0, 0.0}};
    auto slowQueueLeader =
        makeMapTrafficActor(approachThen(1350, straightOn, straight(1353, 0.0, 6.0, 0.0, 40.0)),
                            "queue-leader.ovh", 8.0, 0.0, false);
    auto fastQueueFollower =
        makeMapTrafficActor(approachThen(1350, turnOff, straight(1354, 6.0, 0.0, 90.0, 40.0)),
                            "queue-follower.ovh", 8.0, 0.0, false);
    // The follower claimed the junction before the leader merged in ahead of it.
    slowQueueLeader.distanceMeters = 31.0;
    fastQueueFollower.distanceMeters = 23.0;
    fastQueueFollower.junctionClaimEndMeters = 34.0 + std::sqrt(72.0) + 4.25;
    for (int frame = 0; frame < 600; ++frame) {
        advanceMapTrafficDriving({&slowQueueLeader, &fastQueueFollower}, {}, 0.1);
        require(slowQueueLeader.blockingActor != &fastQueueFollower,
                "a vehicle is never held at a junction by the vehicle queued behind it");
    }
    require(slowQueueLeader.distanceMeters > 50.0 && fastQueueFollower.distanceMeters > 50.0,
            "a queue whose vehicles take different junction movements clears in order");
    MapTrafficGroupRules mainRoadRules;
    mainRoadRules.groupIndex = 0;
    mainRoadRules.priority = 192.0;
    MapTrafficGroupRules sideRoadRules;
    sideRoadRules.groupIndex = 0;
    sideRoadRules.priority = 64.0;
    for (const bool mainRoadUsesJunctionPath : {true, false}) {
        // Main road runs east through x=-6..6 at y=0; the side road joins from the south.
        MapTrafficRoute mainRoute;
        auto mainApproach = straight(1360, -80.0, 0.0, 90.0, 74.0);
        mainApproach.pathRules.groups.push_back(mainRoadRules);
        auto mainThrough = straight(1361, -6.0, 0.0, 90.0, 12.0);
        if (mainRoadUsesJunctionPath) {
            mainThrough.points = {{-6.0, 0.0, 0.0}, {6.0, 0.0, 0.0}};
        }
        mainThrough.pathRules.groups.push_back(sideRoadRules);
        mainRoute.segments = {mainApproach, mainThrough, straight(1362, 6.0, 0.0, 90.0, 60.0)};
        mainRoute.cumulativeEndDistances = {74.0, 86.0, 146.0};
        mainRoute.totalLength = 146.0;
        MapTrafficRoute sideRoute;
        auto sideApproach = straight(1363, 0.0, -40.0, 0.0, 34.0);
        sideApproach.pathRules.groups.push_back(sideRoadRules);
        auto sideTurn = straight(1364, 0.0, -6.0, 45.0, std::sqrt(72.0));
        sideTurn.points = {{0.0, -6.0, 0.0}, {6.0, 0.0, 0.0}};
        sideTurn.pathRules.groups.push_back(mainRoadRules);
        sideRoute.segments = {sideApproach, sideTurn, straight(1365, 6.0, 0.0, 90.0, 60.0)};
        sideRoute.cumulativeEndDistances = {34.0, 34.0 + std::sqrt(72.0), 94.0 + std::sqrt(72.0)};
        sideRoute.totalLength = 94.0 + std::sqrt(72.0);
        auto mainRoadCar =
            makeMapTrafficActor(std::move(mainRoute), "main-road.ovh", 10.0, 0.0, false);
        auto sideRoadCar =
            makeMapTrafficActor(std::move(sideRoute), "side-road.ovh", 8.0, 0.0, false);
        mainRoadCar.unscheduledGroupIndex = 0;
        sideRoadCar.unscheduledGroupIndex = 0;
        mainRoadCar.trafficRuleGroupIndex = 0;
        sideRoadCar.trafficRuleGroupIndex = 0;
        // The side-road car reaches its entry line first, with the main-road car a few
        // seconds away, and has already been waiting long enough to have aged.
        mainRoadCar.distanceMeters = 40.0;
        mainRoadCar.speedMetersPerSecond = 10.0;
        sideRoadCar.distanceMeters = 26.0;
        sideRoadCar.speedMetersPerSecond = 0.0;
        sideRoadCar.junctionWaitSeconds = 30.0;
        double slowestMainRoad = std::numeric_limits<double>::infinity();
        bool sideRoadYieldedToMainRoad = false;
        for (int frame = 0; frame < 400; ++frame) {
            advanceMapTrafficDriving({&sideRoadCar, &mainRoadCar}, {}, 0.1);
            if (mainRoadCar.distanceMeters < 90.0) {
                slowestMainRoad = std::min(slowestMainRoad, mainRoadCar.speedMetersPerSecond);
            }
            sideRoadYieldedToMainRoad =
                sideRoadYieldedToMainRoad ||
                (sideRoadCar.blockingActor == &mainRoadCar && sideRoadCar.distanceMeters < 34.0);
            require(mapTrafficHasClearance(footprint(mainRoadCar), {footprint(sideRoadCar)}, 0.49),
                    "priority arbitration keeps main and side road vehicles separated");
        }
        require(slowestMainRoad > 9.0,
                "a vehicle on a higher-priority spline does not give way to a lower-priority one");
        require(sideRoadYieldedToMainRoad,
                "a vehicle on a lower-priority spline gives way to approaching priority traffic");
        require(mainRoadCar.distanceMeters > 100.0 && sideRoadCar.distanceMeters > 60.0,
                "the lower-priority vehicle enters after the priority vehicle has passed");
    }
    auto straightTLeader = makeMapTrafficActor(throughJunction(1370, 0.0, -40.0, 0.0, 0.0, 1.0),
                                               "straight-t-leader.ovh", 8.0, 0.0, false);
    auto straightTFollower = makeMapTrafficActor(throughJunction(1370, 0.0, -40.0, 0.0, 0.0, 1.0),
                                                 "straight-t-follower.ovh", 8.0, 0.0, false);
    straightTLeader.distanceMeters = 25.0;
    straightTFollower.distanceMeters = 12.0;
    straightTLeader.speedMetersPerSecond = 8.0;
    straightTFollower.speedMetersPerSecond = 8.0;
    for (int frame = 0; frame < 180; ++frame) {
        advanceMapTrafficDriving({&straightTLeader, &straightTFollower}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(straightTLeader), {footprint(straightTFollower)},
                                       0.49),
                "straight-through T-junction traffic maintains lane clearance");
    }
    require(straightTLeader.distanceMeters > 70.0 && straightTFollower.distanceMeters > 55.0 &&
                straightTLeader.junctionWaitSeconds == 0.0 &&
                straightTFollower.junctionWaitSeconds == 0.0,
            "straight-through vehicles don't wait when nobody is turning across their path");
    auto acceleratingTLeader = makeMapTrafficActor(throughJunction(1372, 0.0, -40.0, 0.0, 0.0, 1.0),
                                                   "accelerating-t-leader.ovh", 8.0, 0.0, false);
    auto acceleratingTFollower =
        makeMapTrafficActor(throughJunction(1372, 0.0, -40.0, 0.0, 0.0, 1.0),
                            "accelerating-t-follower.ovh", 8.0, 0.0, false);
    acceleratingTLeader.distanceMeters = 30.0;
    acceleratingTFollower.distanceMeters = 18.0;
    acceleratingTLeader.speedMetersPerSecond = 5.5;
    acceleratingTFollower.speedMetersPerSecond = 8.0;
    double slowestAcceleratingTFollower = std::numeric_limits<double>::infinity();
    for (int frame = 0; frame < 80; ++frame) {
        advanceMapTrafficDriving({&acceleratingTFollower, &acceleratingTLeader}, {}, 0.1);
        if (acceleratingTFollower.distanceMeters < 70.0) {
            slowestAcceleratingTFollower =
                std::min(slowestAcceleratingTFollower, acceleratingTFollower.speedMetersPerSecond);
        }
    }
    require(slowestAcceleratingTFollower > 2.0 && acceleratingTFollower.distanceMeters > 55.0,
            "a straight-through T-junction follower keeps moving behind an accelerating leader");
    MapTrafficRoute queuedMainRoad = throughJunction(1380, -40.0, 0.0, 90.0, 1.0, 0.0);
    queuedMainRoad.segments.front().pathRules.groups.push_back(mainRoadRules);
    queuedMainRoad.segments[1].pathRules.groups.push_back(sideRoadRules);
    MapTrafficRoute queuedSideTurn;
    auto queuedSideApproach = straight(1383, 0.0, -40.0, 0.0, 34.0);
    queuedSideApproach.pathRules.groups.push_back(sideRoadRules);
    auto queuedSideConnector = straight(1384, 0.0, -6.0, 45.0, std::sqrt(72.0));
    queuedSideConnector.points = {{0.0, -6.0, 0.0}, {6.0, 0.0, 0.0}};
    queuedSideTurn.segments = {queuedSideApproach, queuedSideConnector,
                               straight(1385, 6.0, 0.0, 90.0, 60.0)};
    queuedSideTurn.cumulativeEndDistances = {34.0, 34.0 + std::sqrt(72.0), 94.0 + std::sqrt(72.0)};
    queuedSideTurn.totalLength = queuedSideTurn.cumulativeEndDistances.back();
    auto queuedMainLeader =
        makeMapTrafficActor(queuedMainRoad, "queued-main-leader.ovh", 10.0, 0.0, false);
    auto queuedMainFollower =
        makeMapTrafficActor(queuedMainRoad, "queued-main-follower.ovh", 10.0, 0.0, false);
    auto queuedTTurn = makeMapTrafficActor(queuedSideTurn, "queued-t-turn.ovh", 8.0, 0.0, false);
    queuedMainLeader.unscheduledGroupIndex = 0;
    queuedMainFollower.unscheduledGroupIndex = 0;
    queuedTTurn.unscheduledGroupIndex = 0;
    queuedMainLeader.trafficRuleGroupIndex = 0;
    queuedMainFollower.trafficRuleGroupIndex = 0;
    queuedTTurn.trafficRuleGroupIndex = 0;
    queuedMainLeader.distanceMeters = 28.0;
    queuedMainFollower.distanceMeters = 14.0;
    queuedTTurn.distanceMeters = 26.0;
    queuedMainLeader.speedMetersPerSecond = 8.0;
    queuedMainFollower.speedMetersPerSecond = 8.0;
    queuedTTurn.speedMetersPerSecond = 0.0;
    double slowestQueuedMainFollower = std::numeric_limits<double>::infinity();
    bool sideTurnYielded = false;
    for (int frame = 0; frame < 80; ++frame) {
        advanceMapTrafficDriving({&queuedMainFollower, &queuedMainLeader, &queuedTTurn}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(queuedTTurn),
                                       {footprint(queuedMainLeader), footprint(queuedMainFollower)},
                                       0.49),
                "a local T-junction merge keeps clear of both priority-road vehicles");
        if (queuedMainFollower.distanceMeters < 75.0) {
            slowestQueuedMainFollower =
                std::min(slowestQueuedMainFollower, queuedMainFollower.speedMetersPerSecond);
        }
        sideTurnYielded = sideTurnYielded || ((queuedTTurn.blockingActor == &queuedMainLeader ||
                                               queuedTTurn.blockingActor == &queuedMainFollower) &&
                                              queuedTTurn.distanceMeters < 34.0);
    }
    require(slowestQueuedMainFollower > 2.0 && queuedMainLeader.distanceMeters > 70.0 &&
                queuedMainFollower.distanceMeters > 45.0,
            "main-road straight traffic and its follower continue through a T junction");
    require(sideTurnYielded,
            "a T-junction turn yields to main-road traffic without stopping its follower");
    auto stoppedLeader = makeMapTrafficActor(oneSegment(straight(1330, 0.0, 0.0, 0.0, 100.0)),
                                             "stopped-leader.ovh", 0.0, 0.0, false);
    auto blockedFollower = makeMapTrafficActor(oneSegment(straight(1330, 0.0, 0.0, 0.0, 100.0)),
                                               "blocked-follower.ovh", 8.0, 0.0, false);
    stoppedLeader.distanceMeters = 30.0;
    blockedFollower.distanceMeters = 10.0;
    for (int frame = 0; frame < 100; ++frame) {
        advanceMapTrafficDriving({&stoppedLeader, &blockedFollower}, {}, 0.1);
    }
    require(blockedFollower.blockingActor == &stoppedLeader &&
                !blockedFollower.blockingObstacleIndex.has_value(),
            "a queued vehicle records the leader that blocks it");
    auto obstacleBlocked = makeMapTrafficActor(oneSegment(straight(1331, 0.0, 0.0, 0.0, 100.0)),
                                               "obstacle-blocked.ovh", 8.0, 0.0, false);
    obstacleBlocked.distanceMeters = 10.0;
    const MapTrafficObstacle farObstacle{{{30.0, 30.0, 0.0}, 0.0, 0}, 4.0, 2.0};
    const MapTrafficObstacle parkedAhead{{{0.0, 30.0, 0.0}, 0.0, 0}, 4.0, 2.0};
    for (int frame = 0; frame < 100; ++frame) {
        advanceMapTrafficDriving({&obstacleBlocked}, {farObstacle, parkedAhead}, 0.1);
    }
    require(obstacleBlocked.blockReason == MapTrafficBlockReason::Obstacle &&
                obstacleBlocked.blockingActor == nullptr &&
                obstacleBlocked.blockingObstacleIndex == std::optional<std::size_t>{1},
            "a vehicle records which external obstacle blocks it");
    MapTrafficRoute lowTurningRoute;
    auto lowTurningApproach = straight(1220, 0.0, -40.0, 0.0, 40.0);
    auto lowTurningConnector = straight(1221, 0.0, 0.0, 0.0, 10.0);
    lowTurningConnector.points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}};
    lowTurningRoute.segments = {lowTurningApproach, lowTurningConnector,
                                straight(1222, 0.0, 10.0, 0.0, 60.0)};
    lowTurningRoute.cumulativeEndDistances = {40.0, 50.0, 110.0};
    lowTurningRoute.totalLength = 110.0;
    lowTurningRoute.segments.front().pathRules.groups.push_back(committedPathRules);
    MapTrafficRoute highPriorityTurnApproach = oneSegment(straight(1223, -40.0, 0.0, 90.0, 100.0));
    highPriorityTurnApproach.segments.front().pathRules.groups.push_back(approachingPathRules);
    auto lowTurning =
        makeMapTrafficActor(std::move(lowTurningRoute), "low-turn.ovh", 8.0, 0.0, false);
    auto highPriorityTurn =
        makeMapTrafficActor(std::move(highPriorityTurnApproach), "high-turn.ovh", 8.0, 0.0, false);
    lowTurning.unscheduledGroupIndex = 0;
    highPriorityTurn.unscheduledGroupIndex = 0;
    lowTurning.trafficRuleGroupIndex = 0;
    highPriorityTurn.trafficRuleGroupIndex = 0;
    lowTurning.distanceMeters = 39.0;
    highPriorityTurn.distanceMeters = 35.0;
    lowTurning.speedMetersPerSecond = 0.0;
    highPriorityTurn.speedMetersPerSecond = 0.0;
    lowTurning.junctionWaitSeconds = 10.0;
    require(!mapTrafficRoutePositionOnJunctionPath(lowTurning.route, lowTurning.distanceMeters) &&
                !mapTrafficRoutePositionOnJunctionPath(
                    lowTurning.route, lowTurning.distanceMeters - lowTurning.lengthMeters * 0.5) &&
                mapTrafficRoutePositionOnJunctionPath(
                    lowTurning.route, lowTurning.distanceMeters + lowTurning.lengthMeters * 0.5),
            "the front of a vehicle can commit it to a junction before its center arrives");
    require(mapTrafficHasClearance(footprint(lowTurning), {footprint(highPriorityTurn)}, 0.49),
            "a partially committed turning vehicle begins clear of crossing traffic");
    advanceMapTrafficDriving({&highPriorityTurn, &lowTurning}, {}, 0.1);
    require(lowTurning.distanceMeters > 39.0,
            "a turning vehicle whose front entered the junction is not preempted by an approach");
    requireNear(highPriorityTurn.distanceMeters, 35.0,
                "an approach yields while a turning vehicle occupies the junction boundary");
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&highPriorityTurn, &lowTurning}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(lowTurning), {footprint(highPriorityTurn)}, 0.49),
                "a committed turn preserves physical footprint clearance");
    }
    require(lowTurning.distanceMeters > 60.0 && highPriorityTurn.distanceMeters > 60.0,
            "committed low-priority turns clear before higher-priority approaches");
    MapTrafficRoute globalPriorityTurnRoute;
    auto globalPriorityTurnApproach = straight(1224, 0.0, -40.0, 0.0, 40.0);
    globalPriorityTurnApproach.pathRules.priority = 64.0;
    const double diagonalConnectorLength = 15.0 * std::sqrt(2.0);
    auto globalPriorityTurnConnector =
        straight(1225, 0.0, 0.0, 0.0, 15.0 + diagonalConnectorLength);
    globalPriorityTurnConnector.points = {{0.0, 0.0, 0.0}, {0.0, 15.0, 0.0}, {15.0, 30.0, 0.0}};
    globalPriorityTurnRoute.segments = {globalPriorityTurnApproach, globalPriorityTurnConnector,
                                        straight(1226, 15.0, 30.0, 90.0, 50.0)};
    globalPriorityTurnRoute.cumulativeEndDistances = {40.0, 40.0 + 15.0 + diagonalConnectorLength,
                                                      90.0 + 15.0 + diagonalConnectorLength};
    globalPriorityTurnRoute.totalLength = globalPriorityTurnRoute.cumulativeEndDistances.back();
    auto defaultPriorityCrossingRoute = oneSegment(straight(1227, -40.0, 15.0, 90.0, 100.0));
    auto globalPriorityTurn =
        makeMapTrafficActor(globalPriorityTurnRoute, "global-priority-turn.ovh", 4.0, 0.0, false);
    auto defaultPriorityCrossing = makeMapTrafficActor(
        defaultPriorityCrossingRoute, "default-priority-crossing.ovh", 8.0, 0.0, false);
    globalPriorityTurn.distanceMeters = 45.0;
    defaultPriorityCrossing.distanceMeters = 30.0;
    globalPriorityTurn.speedMetersPerSecond = 4.0;
    defaultPriorityCrossing.speedMetersPerSecond = 8.0;
    for (int frame = 0; frame < 30; ++frame) {
        advanceMapTrafficDriving({&globalPriorityTurn, &defaultPriorityCrossing}, {}, 0.1);
    }
    require(globalPriorityTurn.junctionWaitSeconds > 0.0 &&
                defaultPriorityCrossing.distanceMeters > 30.0 &&
                globalPriorityTurn.distanceMeters < 55.0,
            "a turning vehicle keeps its incoming road priority while on a long junction path");
    MapTrafficRouteSegment northboundSegment = straight(1210, 1.2, -40.0, 0.0, 100.0);
    MapTrafficRouteSegment southboundSegment = straight(1211, -1.2, 60.0, 180.0, 100.0);
    MapTrafficRouteSegment eastboundSegment = straight(1212, -40.0, -1.2, 90.0, 100.0);
    MapTrafficRouteSegment westboundSegment = straight(1213, 60.0, 1.2, 270.0, 100.0);
    auto fourWayNorth =
        makeMapTrafficActor(oneSegment(northboundSegment), "north.ovh", 8.0, 0.0, false);
    auto fourWaySouth =
        makeMapTrafficActor(oneSegment(southboundSegment), "south.ovh", 8.0, 0.0, false);
    auto fourWayEast =
        makeMapTrafficActor(oneSegment(eastboundSegment), "east.ovh", 8.0, 0.0, false);
    auto fourWayWest =
        makeMapTrafficActor(oneSegment(westboundSegment), "west.ovh", 8.0, 0.0, false);
    const std::array<MapTrafficActor*, 4> fourWayActors = {&fourWayNorth, &fourWaySouth,
                                                           &fourWayEast, &fourWayWest};
    const std::vector<MapTrafficActor*> fourWayTraffic(fourWayActors.begin(), fourWayActors.end());
    for (int frame = 0; frame < 400; ++frame) {
        advanceMapTrafficDriving(fourWayTraffic, {}, 0.1);
        for (std::size_t first = 0; first < fourWayActors.size(); ++first) {
            for (std::size_t second = first + 1; second < fourWayActors.size(); ++second) {
                require(mapTrafficHasClearance(footprint(*fourWayActors[first]),
                                               {footprint(*fourWayActors[second])}, 0.49),
                        "four-way junction reservations keep conflicting vehicles separated");
            }
        }
    }
    for (const MapTrafficActor* actor : fourWayActors) {
        require(actor->distanceMeters > 60.0,
                "all four approaches eventually clear a busy junction");
    }
    MapTrafficRoute lowPriorityRoute = oneSegment(straight(1202, 0.0, -40.0, 0.0, 100.0));
    MapTrafficRoute highPriorityRoute = oneSegment(straight(1203, -40.0, 0.0, 90.0, 100.0));
    lowPriorityRoute.segments.front().pathRules =
        mapTrafficRulesForPath({{false, {"0", "priority", "64", "0"}}}, 0);
    highPriorityRoute.segments.front().pathRules =
        mapTrafficRulesForPath({{false, {"0", "priority", "256", "0"}}}, 0);
    auto lowPriority = makeMapTrafficActor(std::move(lowPriorityRoute), "low.ovh", 8.0, 0.0, false);
    auto highPriority =
        makeMapTrafficActor(std::move(highPriorityRoute), "high.ovh", 8.0, 0.0, false);
    lowPriority.unscheduledGroupIndex = 0;
    highPriority.unscheduledGroupIndex = 0;
    lowPriority.trafficRuleGroupIndex = 0;
    highPriority.trafficRuleGroupIndex = 0;
    lowPriority.distanceMeters = 35.0;
    highPriority.distanceMeters = 35.0;
    lowPriority.junctionWaitSeconds = 5.0;
    bool lowPriorityYielded = false;
    bool highPriorityWasServedFirst = false;
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&lowPriority, &highPriority}, {}, 0.1);
        if (lowPriority.junctionWaitSeconds > 0.0) {
            lowPriorityYielded = true;
            highPriorityWasServedFirst = highPriorityWasServedFirst ||
                                         highPriority.distanceMeters > lowPriority.distanceMeters;
        }
    }
    require(lowPriorityYielded && highPriorityWasServedFirst && lowPriority.distanceMeters > 60.0 &&
                highPriority.distanceMeters > 60.0,
            "priority 256 wins over priority 64 before wait aging closes the priority gap");
    auto blockedPriorityRoute = oneSegment(straight(1260, -40.0, 0.0, 90.0, 100.0));
    auto blockingSegment = straight(1261, -10.0, -10.0, 0.0, 20.0);
    blockingSegment.points = {{-10.0, -10.0, 0.0}, {-10.0, 10.0, 0.0}};
    auto blockingRoute = oneSegment(blockingSegment);
    auto laterCrossingRoute = oneSegment(straight(1262, -4.0, -60.0, 0.0, 100.0));
    blockedPriorityRoute.segments.front().pathRules.priority = 128.0;
    blockingRoute.segments.front().pathRules.priority = 256.0;
    laterCrossingRoute.segments.front().pathRules.priority = 64.0;
    auto blockedPriority =
        makeMapTrafficActor(blockedPriorityRoute, "blocked-priority.ovh", 8.0, 0.0, false);
    auto intersectionBlocker =
        makeMapTrafficActor(blockingRoute, "intersection-blocker.ovh", 0.0, 0.0, false);
    auto laterCrossing =
        makeMapTrafficActor(laterCrossingRoute, "later-crossing.ovh", 8.0, 0.0, false);
    blockedPriority.distanceMeters = 20.0;
    blockedPriority.speedMetersPerSecond = 8.0;
    intersectionBlocker.distanceMeters = 10.0;
    laterCrossing.distanceMeters = 46.0;
    laterCrossing.speedMetersPerSecond = 8.0;
    bool blockedPriorityYielded = false;
    bool laterCrossingPassedBlockedVehicle = false;
    bool downstreamYieldedWhileFrontWasStopped = false;
    for (int frame = 0; frame < 160; ++frame) {
        advanceMapTrafficDriving({&blockedPriority, &intersectionBlocker, &laterCrossing}, {}, 0.1);
        blockedPriorityYielded =
            blockedPriorityYielded ||
            (blockedPriority.blockReason == MapTrafficBlockReason::JunctionTraffic &&
             blockedPriority.speedMetersPerSecond < 0.3);
        laterCrossingPassedBlockedVehicle =
            laterCrossingPassedBlockedVehicle ||
            (laterCrossing.distanceMeters > 60.0 && blockedPriority.distanceMeters < 50.0);
        downstreamYieldedWhileFrontWasStopped =
            downstreamYieldedWhileFrontWasStopped ||
            (blockedPriority.speedMetersPerSecond < 0.3 &&
             blockedPriority.blockReason == MapTrafficBlockReason::JunctionTraffic &&
             laterCrossing.blockingActor == &blockedPriority &&
             laterCrossing.blockReason == MapTrafficBlockReason::JunctionTraffic);
    }
    require(blockedPriorityYielded, "the middle-priority vehicle stops for an occupied junction");
    require(!downstreamYieldedWhileFrontWasStopped,
            "a stopped, uncommitted junction yielder does not block a downstream crossing");
    require(laterCrossingPassedBlockedVehicle,
            "a vehicle waiting to yield does not make other traffic yield to it downstream");
    MapTrafficRoute lowPriorityTurningRoute;
    auto lowPriorityApproach = straight(1208, 0.0, -40.0, 0.0, 40.0);
    lowPriorityApproach.pathRules.groups.push_back(committedPathRules);
    auto lowPriorityConnector = straight(1217, 0.0, 0.0, 0.0, 1.0);
    lowPriorityConnector.points = {
        {0.0, 0.0, 0.0}, {0.0, 4.0, 0.0}, {4.0, 8.0, 0.0}, {10.0, 8.0, 0.0}};
    lowPriorityConnector.pathRules.groups.push_back(committedPathRules);
    const double lowPriorityConnectorLength = 4.0 + std::hypot(4.0, 4.0) + 6.0;
    lowPriorityTurningRoute.segments = {lowPriorityApproach, lowPriorityConnector,
                                        straight(1218, 10.0, 8.0, 90.0, 60.0)};
    lowPriorityTurningRoute.cumulativeEndDistances = {40.0, 40.0 + lowPriorityConnectorLength,
                                                      100.0 + lowPriorityConnectorLength};
    lowPriorityTurningRoute.totalLength = lowPriorityTurningRoute.cumulativeEndDistances.back();
    MapTrafficRoute highPriorityJunctionRoute;
    auto highJunctionApproach = straight(1209, -40.0, 0.0, 90.0, 20.0);
    highJunctionApproach.pathRules.groups.push_back(approachingPathRules);
    auto highPriorityThrough = straight(1219, -20.0, 0.0, 90.0, 40.0);
    highPriorityThrough.points = {{-20.0, 0.0, 0.0}, {20.0, 0.0, 0.0}};
    highPriorityThrough.pathRules.groups.push_back(approachingPathRules);
    highPriorityJunctionRoute.segments = {highJunctionApproach, highPriorityThrough,
                                          straight(1220, 20.0, 0.0, 90.0, 60.0)};
    highPriorityJunctionRoute.cumulativeEndDistances = {20.0, 60.0, 120.0};
    highPriorityJunctionRoute.totalLength = 120.0;
    auto lowPriorityTurning = makeMapTrafficActor(std::move(lowPriorityTurningRoute),
                                                  "low-priority-turn.ovh", 8.0, 0.0, false);
    auto highPriorityInJunction = makeMapTrafficActor(
        std::move(highPriorityJunctionRoute), "high-priority-junction.ovh", 8.0, 0.0, false);
    lowPriorityTurning.unscheduledGroupIndex = 0;
    highPriorityInJunction.unscheduledGroupIndex = 0;
    lowPriorityTurning.trafficRuleGroupIndex = 0;
    highPriorityInJunction.trafficRuleGroupIndex = 0;
    lowPriorityTurning.distanceMeters = 24.0;
    highPriorityInJunction.distanceMeters = 30.0;
    lowPriorityTurning.speedMetersPerSecond = 8.0;
    highPriorityInJunction.speedMetersPerSecond = 8.0;
    lowPriorityTurning.junctionWaitSeconds = 30.0;
    require(!mapTrafficRoutePositionOnJunctionPath(lowPriorityTurning.route,
                                                   lowPriorityTurning.distanceMeters) &&
                !mapTrafficRoutePositionOnJunctionPath(lowPriorityTurning.route,
                                                       lowPriorityTurning.distanceMeters +
                                                           lowPriorityTurning.lengthMeters * 0.5) &&
                mapTrafficRoutePositionOnJunctionPath(highPriorityInJunction.route,
                                                      highPriorityInJunction.distanceMeters),
            "a lower-priority turn approaches while the priority vehicle is already established "
            "in the junction");
    bool lowerEnteredBeforePriorityCleared = false;
    for (int frame = 0; frame < 80; ++frame) {
        advanceMapTrafficDriving({&highPriorityInJunction, &lowPriorityTurning}, {}, 0.1);
        lowerEnteredBeforePriorityCleared =
            lowerEnteredBeforePriorityCleared || (lowPriorityTurning.distanceMeters >= 40.0 &&
                                                  highPriorityInJunction.distanceMeters <= 60.0);
        require(mapTrafficHasClearance(footprint(lowPriorityTurning),
                                       {footprint(highPriorityInJunction)}, 0.49),
                "a priority vehicle in the junction clears physically separated lower-priority "
                "turning traffic");
    }
    require(highPriorityInJunction.distanceMeters > 50.0 && !lowerEnteredBeforePriorityCleared,
            "a lower-priority turn does not commit ahead of higher-priority traffic already in "
            "the junction");
    auto yieldingLowerTurn =
        makeMapTrafficActor(lowPriorityTurning.route, "yielding-lower-turn.ovh", 8.0, 0.0, false);
    auto yieldingHigherThrough = makeMapTrafficActor(
        highPriorityInJunction.route, "yielding-higher-through.ovh", 8.0, 0.0, false);
    yieldingLowerTurn.unscheduledGroupIndex = 0;
    yieldingHigherThrough.unscheduledGroupIndex = 0;
    yieldingLowerTurn.trafficRuleGroupIndex = 0;
    yieldingHigherThrough.trafficRuleGroupIndex = 0;
    yieldingLowerTurn.distanceMeters = 42.0;
    yieldingHigherThrough.distanceMeters = 30.0;
    yieldingLowerTurn.speedMetersPerSecond = 0.0;
    yieldingHigherThrough.speedMetersPerSecond = 0.0;
    yieldingLowerTurn.blockReason = MapTrafficBlockReason::JunctionTraffic;
    yieldingHigherThrough.blockReason = MapTrafficBlockReason::JunctionTraffic;
    require(mapTrafficActorOnJunctionPath(yieldingLowerTurn, yieldingLowerTurn.distanceMeters) &&
                mapTrafficActorOnJunctionPath(yieldingHigherThrough,
                                              yieldingHigherThrough.distanceMeters),
            "both yielders are on their junction paths");
    const double yieldingLowerStart = yieldingLowerTurn.distanceMeters;
    const double yieldingHigherStart = yieldingHigherThrough.distanceMeters;
    for (int frame = 0; frame < 30; ++frame) {
        advanceMapTrafficDriving({&yieldingLowerTurn, &yieldingHigherThrough}, {}, 0.1);
    }
    const double lowerYieldingProgress = yieldingLowerTurn.distanceMeters - yieldingLowerStart;
    const double higherPriorityProgress =
        yieldingHigherThrough.distanceMeters - yieldingHigherStart;
    require(higherPriorityProgress > lowerYieldingProgress + 1.0,
            "higher-priority traffic continues when both conflicting vehicles wait on junction "
            "paths");
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&highPriorityInJunction, &lowPriorityTurning}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(lowPriorityTurning),
                                       {footprint(highPriorityInJunction)}, 0.49),
                "lower-priority traffic preserves clearance after the priority vehicle passes");
    }
    require(lowPriorityTurning.distanceMeters > 60.0 &&
                highPriorityInJunction.distanceMeters > 60.0,
            "a lower-priority turn enters after higher-priority junction traffic clears");
    auto committedLowerTurn =
        makeMapTrafficActor(lowPriorityTurning.route, "committed-lower-turn.ovh", 8.0, 0.0, false);
    auto establishedMainTraffic = makeMapTrafficActor(
        highPriorityInJunction.route, "established-main-traffic.ovh", 8.0, 0.0, false);
    committedLowerTurn.unscheduledGroupIndex = 0;
    establishedMainTraffic.unscheduledGroupIndex = 0;
    committedLowerTurn.trafficRuleGroupIndex = 0;
    establishedMainTraffic.trafficRuleGroupIndex = 0;
    committedLowerTurn.distanceMeters = 39.0;
    establishedMainTraffic.distanceMeters = 55.0;
    committedLowerTurn.speedMetersPerSecond = 0.0;
    establishedMainTraffic.speedMetersPerSecond = 8.0;
    require(mapTrafficActorOnJunctionPath(committedLowerTurn, committedLowerTurn.distanceMeters) &&
                !mapTrafficRoutePositionOnJunctionPath(committedLowerTurn.route,
                                                       committedLowerTurn.distanceMeters),
            "the turning vehicle is committed by its front before its center enters");
    const double committedTurnStart = committedLowerTurn.distanceMeters;
    for (int frame = 0; frame < 200; ++frame) {
        advanceMapTrafficDriving({&establishedMainTraffic, &committedLowerTurn}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(committedLowerTurn),
                                       {footprint(establishedMainTraffic)}, 0.49),
                "an already-committed turn preserves physical clearance from main-road traffic");
    }
    require(committedLowerTurn.distanceMeters > committedTurnStart + 10.0 &&
                establishedMainTraffic.distanceMeters > 60.0,
            "an already-committed lower-priority turn clears instead of stopping mid-junction");
    MapTrafficRoute rightTurnRoute;
    auto rightTurnApproach = straight(1214, 0.0, -40.0, 0.0, 30.0);
    rightTurnApproach.pathRules.groups.push_back(committedPathRules);
    MapTrafficRouteSegment rightTurnConnector = straight(1215, 0.0, -10.0, 0.0, 1.0);
    constexpr int rightTurnSteps = 16;
    const double quarterTurn = std::acos(-1.0) * 0.5;
    for (int index = 0; index <= rightTurnSteps; ++index) {
        const double angle =
            std::acos(-1.0) - quarterTurn * static_cast<double>(index) / rightTurnSteps;
        rightTurnConnector.points.push_back(
            {10.0 + 10.0 * std::cos(angle), -10.0 + 10.0 * std::sin(angle), 0.0});
    }
    rightTurnConnector.pathRules.groups.push_back(committedPathRules);
    const double connectorLength = [&] {
        double length = 0.0;
        for (std::size_t index = 1; index < rightTurnConnector.points.size(); ++index) {
            const auto& from = rightTurnConnector.points[index - 1];
            const auto& to = rightTurnConnector.points[index];
            length += std::hypot(to[0] - from[0], to[1] - from[1]);
        }
        return length;
    }();
    auto rightTurnExit = straight(1216, 10.0, 0.0, 90.0, 60.0);
    rightTurnExit.pathRules.groups.push_back(committedPathRules);
    rightTurnRoute.segments = {rightTurnApproach, rightTurnConnector, rightTurnExit};
    rightTurnRoute.cumulativeEndDistances = {30.0, 30.0 + connectorLength, 90.0 + connectorLength};
    rightTurnRoute.totalLength = rightTurnRoute.cumulativeEndDistances.back();
    auto queuedMergeVehicle =
        makeMapTrafficActor(rightTurnRoute, "queued-merge.ovh", 8.0, 0.0, false);
    queuedMergeVehicle.speedMetersPerSecond = 8.0;
    const MapTrafficObstacle queuedMergeExit{
        {{14.0, 0.0, 0.0}, std::acos(-1.0) * 0.5, 0}, 4.5, 1.8};
    for (int frame = 0; frame < 200; ++frame) {
        advanceMapTrafficDriving({&queuedMergeVehicle}, {queuedMergeExit}, 0.1);
    }
    require(
        queuedMergeVehicle.distanceMeters < 30.0 - queuedMergeVehicle.lengthMeters * 0.5 &&
            !mapTrafficActorOnJunctionPath(queuedMergeVehicle, queuedMergeVehicle.distanceMeters),
        "a vehicle waits before a T-junction when queued traffic blocks its merge exit");
    require(queuedMergeVehicle.distanceMeters > 30.0 - queuedMergeVehicle.lengthMeters * 0.5 - 1.0,
            "a vehicle waiting for a blocked turn stops close to the junction entry");
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&queuedMergeVehicle}, {}, 0.1);
    }
    require(queuedMergeVehicle.distanceMeters > 60.0,
            "a vehicle completes its turn and clears the T-junction after the exit opens");
    auto unobstructedTurn =
        makeMapTrafficActor(rightTurnRoute, "unobstructed-turn.ovh", 8.0, 0.0, false);
    unobstructedTurn.speedMetersPerSecond = 8.0;
    double minimumUnobstructedTurnSpeed = std::numeric_limits<double>::infinity();
    for (int frame = 0; frame < 160; ++frame) {
        advanceMapTrafficDriving({&unobstructedTurn}, {}, 0.1);
        if (unobstructedTurn.distanceMeters >= 27.0 &&
            unobstructedTurn.distanceMeters <= 30.0 + connectorLength) {
            minimumUnobstructedTurnSpeed =
                std::min(minimumUnobstructedTurnSpeed, unobstructedTurn.speedMetersPerSecond);
        }
    }
    require(unobstructedTurn.distanceMeters > 60.0 && minimumUnobstructedTurnSpeed > 1.5 &&
                unobstructedTurn.junctionWaitSeconds == 0.0,
            "an unblocked turning request crosses the spline boundary without stopping");
    auto closePassingTurn =
        makeMapTrafficActor(rightTurnRoute, "close-passing-turn.ovh", 8.0, 0.0, false);
    closePassingTurn.speedMetersPerSecond = 8.0;
    const auto nearbyTurnPose =
        sampleMapTrafficRoute(rightTurnRoute, 30.0 + connectorLength * 0.5, 0.0);
    require(nearbyTurnPose.has_value(), "sample a turning vehicle's path for clearance test");
    MapTrafficPose nearbyBusPose = *nearbyTurnPose;
    nearbyBusPose.position[0] += std::cos(nearbyBusPose.headingRadians) * 3.5;
    nearbyBusPose.position[1] -= std::sin(nearbyBusPose.headingRadians) * 3.5;
    const MapTrafficObstacle nearbyBus{nearbyBusPose, 4.5, 1.8};
    double minimumClosePassingTurnSpeed = std::numeric_limits<double>::infinity();
    for (int frame = 0; frame < 160; ++frame) {
        advanceMapTrafficDriving({&closePassingTurn}, {nearbyBus}, 0.1);
        require(mapTrafficHasClearance(footprint(closePassingTurn), {nearbyBus}, 0.49),
                "a turn maintains physical clearance from a nearby but non-conflicting vehicle");
        if (closePassingTurn.distanceMeters >= 27.0 &&
            closePassingTurn.distanceMeters <= 30.0 + connectorLength) {
            minimumClosePassingTurnSpeed =
                std::min(minimumClosePassingTurnSpeed, closePassingTurn.speedMetersPerSecond);
        }
    }
    require(closePassingTurn.distanceMeters > 60.0 &&
                minimumClosePassingTurnSpeed >= minimumUnobstructedTurnSpeed - 0.1,
            "a nearby vehicle with physical clearance does not cause extra turn slowdown");
    auto tightTurnFollower =
        makeMapTrafficActor(rightTurnRoute, "tight-turn-follower.ovh", 8.0, 0.0, false);
    auto tightTurnLeader =
        makeMapTrafficActor(rightTurnRoute, "tight-turn-leader.ovh", 8.0, 0.0, false);
    tightTurnFollower.distanceMeters = 33.0;
    tightTurnLeader.distanceMeters = 43.0;
    tightTurnFollower.speedMetersPerSecond = 4.0;
    tightTurnLeader.speedMetersPerSecond = 4.0;
    const double tightTurnFollowerStart = tightTurnFollower.distanceMeters;
    const double tightTurnLeaderStart = tightTurnLeader.distanceMeters;
    for (int frame = 0; frame < 120; ++frame) {
        advanceMapTrafficDriving({&tightTurnFollower, &tightTurnLeader}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(tightTurnFollower), {footprint(tightTurnLeader)},
                                       0.49),
                "vehicles following the same tight turn retain physical clearance");
    }
    require(tightTurnFollower.distanceMeters > tightTurnFollowerStart + 10.0 &&
                tightTurnLeader.distanceMeters > tightTurnLeaderStart + 10.0,
            "a follower's curved-path reservation cannot deadlock the turning leader");
    auto splineBoundaryFollower =
        makeMapTrafficActor(rightTurnRoute, "spline-boundary-follower.ovh", 8.0, 0.0, false);
    auto splineBoundaryLeader =
        makeMapTrafficActor(rightTurnRoute, "spline-boundary-leader.ovh", 8.0, 0.0, false);
    splineBoundaryFollower.distanceMeters = 35.0;
    splineBoundaryLeader.distanceMeters = 47.0;
    splineBoundaryFollower.speedMetersPerSecond = 4.0;
    splineBoundaryLeader.speedMetersPerSecond = 4.0;
    splineBoundaryFollower.junctionWaitSeconds = 20.0;
    for (int frame = 0; frame < 200; ++frame) {
        advanceMapTrafficDriving({&splineBoundaryFollower, &splineBoundaryLeader}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(splineBoundaryFollower),
                                       {footprint(splineBoundaryLeader)}, 0.49),
                "a follower remains separated while traversing a multi-spline turn");
    }
    require(splineBoundaryLeader.distanceMeters > 60.0 &&
                splineBoundaryFollower.distanceMeters > 50.0,
            "vehicles following through a spline boundary keep moving around the turn");
    const auto makeSplitRoadCurve = [&](int firstSplineId) {
        MapTrafficRoute route;
        route.segments = {straight(firstSplineId, 0.0, -30.0, 0.0, 30.0),
                          straight(firstSplineId + 1, 0.0, 0.0, 90.0, 40.0)};
        route.cumulativeEndDistances = {30.0, 70.0};
        route.totalLength = 70.0;
        return route;
    };
    auto differentlySegmentedCurveLeader = makeMapTrafficActor(
        makeSplitRoadCurve(1510), "segmented-curve-leader.ovh", 6.0, 0.0, false);
    auto differentlySegmentedCurveFollower = makeMapTrafficActor(
        makeSplitRoadCurve(1512), "segmented-curve-follower.ovh", 6.0, 0.0, false);
    differentlySegmentedCurveLeader.distanceMeters = 26.0;
    differentlySegmentedCurveFollower.distanceMeters = 14.0;
    differentlySegmentedCurveLeader.speedMetersPerSecond = 6.0;
    differentlySegmentedCurveFollower.speedMetersPerSecond = 6.0;
    bool curveWasTreatedAsCrossing = false;
    for (int frame = 0; frame < 240; ++frame) {
        advanceMapTrafficDriving(
            {&differentlySegmentedCurveLeader, &differentlySegmentedCurveFollower}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(differentlySegmentedCurveLeader),
                                       {footprint(differentlySegmentedCurveFollower)}, 0.49),
                "different spline segmentations preserve clearance on the same curved road");
        curveWasTreatedAsCrossing = curveWasTreatedAsCrossing ||
                                    differentlySegmentedCurveLeader.blockReason ==
                                        MapTrafficBlockReason::CrossingReservation ||
                                    differentlySegmentedCurveFollower.blockReason ==
                                        MapTrafficBlockReason::CrossingReservation;
    }
    require(!curveWasTreatedAsCrossing && differentlySegmentedCurveLeader.distanceMeters > 60.0 &&
                differentlySegmentedCurveFollower.distanceMeters > 50.0,
            "different spline boundaries do not create crossing blocks on a shared road");
    {
        const auto minimumTurnSpeed = [&](bool withStraightAheadCar) {
            auto turningCar =
                makeMapTrafficActor(rightTurnRoute, "turning-car.ovh", 10.0, 0.0, false);
            auto straightAheadCar =
                makeMapTrafficActor(oneSegment(straight(1230, 0.0, 10.0, 0.0, 50.0)),
                                    "straight-ahead.ovh", 0.0, 0.0, false);
            double minimumSpeed = std::numeric_limits<double>::infinity();
            for (int frame = 0; frame < 120; ++frame) {
                if (withStraightAheadCar) {
                    advanceMapTrafficDriving({&turningCar, &straightAheadCar}, {}, 0.1);
                } else {
                    advanceMapTrafficDriving({&turningCar}, {}, 0.1);
                }
                if (turningCar.distanceMeters > 5.0 && turningCar.distanceMeters < 40.0) {
                    minimumSpeed = std::min(minimumSpeed, turningCar.speedMetersPerSecond);
                }
            }
            require(turningCar.distanceMeters > 60.0,
                    "a turning car completes its turn past a car on the straight-ahead road");
            return minimumSpeed;
        };
        require(minimumTurnSpeed(true) >= minimumTurnSpeed(false) - 0.1,
                "a stopped car straight ahead on another road does not slow a turning car");
    }
    MapTrafficRoute highPriorityCrossingRoute =
        oneSegment(straight(1217, -40.0, -5.0, 90.0, 100.0));
    highPriorityCrossingRoute.segments.front().pathRules.groups.push_back(approachingPathRules);
    auto waitingRightTurn =
        makeMapTrafficActor(rightTurnRoute, "waiting-right-turn.ovh", 8.0, 0.0, false);
    auto highPriorityCrossing = makeMapTrafficActor(highPriorityCrossingRoute,
                                                    "high-priority-crossing.ovh", 8.0, 0.0, false);
    waitingRightTurn.unscheduledGroupIndex = 0;
    highPriorityCrossing.unscheduledGroupIndex = 0;
    waitingRightTurn.trafficRuleGroupIndex = 0;
    highPriorityCrossing.trafficRuleGroupIndex = 0;
    waitingRightTurn.distanceMeters = 25.0;
    highPriorityCrossing.distanceMeters = 25.0;
    advanceMapTrafficDriving({&waitingRightTurn, &highPriorityCrossing}, {}, 0.1);
    require(waitingRightTurn.junctionWaitSeconds > 0.0,
            "a right-turning approach accrues wait time when lookahead sees crossing traffic");
    MapTrafficRoute priorityTurnExitRoute = oneSegment(straight(1250, -40.0, -2.0, 90.0, 100.0));
    priorityTurnExitRoute.segments.front().pathRules.groups.push_back(approachingPathRules);
    auto yieldingRightTurn =
        makeMapTrafficActor(rightTurnRoute, "yielding-right-turn.ovh", 8.0, 0.0, false);
    auto approachingPriorityExit = makeMapTrafficActor(
        priorityTurnExitRoute, "approaching-priority-exit.ovh", 8.0, 0.0, false);
    yieldingRightTurn.unscheduledGroupIndex = 0;
    approachingPriorityExit.unscheduledGroupIndex = 0;
    yieldingRightTurn.trafficRuleGroupIndex = 0;
    approachingPriorityExit.trafficRuleGroupIndex = 0;
    yieldingRightTurn.distanceMeters = 15.0;
    approachingPriorityExit.distanceMeters = 20.0;
    yieldingRightTurn.speedMetersPerSecond = 8.0;
    approachingPriorityExit.speedMetersPerSecond = 8.0;
    double yieldingTurnMinimumSpeed = std::numeric_limits<double>::infinity();
    bool yieldingTurnWaitedBeforeEntry = false;
    for (int frame = 0; frame < 120; ++frame) {
        advanceMapTrafficDriving({&yieldingRightTurn, &approachingPriorityExit}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(yieldingRightTurn),
                                       {footprint(approachingPriorityExit)}, 0.49),
                "a lower-priority turn and an approaching exit vehicle remain separated");
        if (yieldingRightTurn.distanceMeters >= 30.0 &&
            yieldingRightTurn.distanceMeters <= 30.0 + connectorLength) {
            yieldingTurnMinimumSpeed =
                std::min(yieldingTurnMinimumSpeed, yieldingRightTurn.speedMetersPerSecond);
        }
        yieldingTurnWaitedBeforeEntry =
            yieldingTurnWaitedBeforeEntry || (yieldingRightTurn.junctionWaitSeconds > 0.0 &&
                                              yieldingRightTurn.distanceMeters < 30.0);
    }
    require(yieldingRightTurn.distanceMeters > 60.0 &&
                approachingPriorityExit.distanceMeters > 60.0,
            "a lower-priority turn and approaching exit vehicle eventually clear");
    require(yieldingTurnWaitedBeforeEntry,
            "a lower-priority turn waits before entering the junction");
    require(yieldingTurnMinimumSpeed > 1.5,
            "a lower-priority turn does not stop mid-turn after yielding");
    auto shortConnectorRightTurn =
        makeMapTrafficActor(rightTurnRoute, "short-connector-right-turn.ovh", 8.0, 0.0, false);
    auto nearPriorityCrossing = makeMapTrafficActor(highPriorityCrossingRoute,
                                                    "near-priority-crossing.ovh", 8.0, 0.0, false);
    shortConnectorRightTurn.unscheduledGroupIndex = 0;
    nearPriorityCrossing.unscheduledGroupIndex = 0;
    shortConnectorRightTurn.trafficRuleGroupIndex = 0;
    nearPriorityCrossing.trafficRuleGroupIndex = 0;
    shortConnectorRightTurn.distanceMeters = 27.0;
    nearPriorityCrossing.distanceMeters = 32.0;
    shortConnectorRightTurn.speedMetersPerSecond = 6.0;
    bool shortTurnYieldedBeforeEnteringConflict = false;
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&shortConnectorRightTurn, &nearPriorityCrossing}, {}, 0.1);
        shortTurnYieldedBeforeEnteringConflict =
            shortTurnYieldedBeforeEnteringConflict ||
            ((shortConnectorRightTurn.blockReason == MapTrafficBlockReason::JunctionTraffic ||
              shortConnectorRightTurn.blockReason == MapTrafficBlockReason::CrossingReservation) &&
             shortConnectorRightTurn.blockingActor == &nearPriorityCrossing &&
             shortConnectorRightTurn.junctionWaitSeconds > 0.0 &&
             shortConnectorRightTurn.distanceMeters < 35.0);
        require(mapTrafficHasClearance(footprint(shortConnectorRightTurn),
                                       {footprint(nearPriorityCrossing)}, 0.49),
                "a lower-priority turn remains clear of nearby priority traffic");
    }
    require(shortTurnYieldedBeforeEnteringConflict,
            "a lower-priority short turn yields before entering the conflict");
    require(shortConnectorRightTurn.distanceMeters > 50.0,
            "the lower-priority turn eventually clears after yielding");
    MapTrafficRoute secondRightTurnRoute;
    auto secondRightTurnApproach = straight(1240, -40.0, 0.0, 90.0, 30.0);
    auto secondRightTurnConnector = straight(1241, -10.0, 0.0, 135.0, std::sqrt(200.0));
    for (int index = 0; index <= rightTurnSteps; ++index) {
        const double angle = quarterTurn * (1.0 - static_cast<double>(index) / rightTurnSteps);
        secondRightTurnConnector.points.push_back(
            {-10.0 + 10.0 * std::cos(angle), -10.0 + 10.0 * std::sin(angle), 0.0});
    }
    const double secondConnectorLength = [&] {
        double length = 0.0;
        for (std::size_t index = 1; index < secondRightTurnConnector.points.size(); ++index) {
            const auto& from = secondRightTurnConnector.points[index - 1];
            const auto& to = secondRightTurnConnector.points[index];
            length += std::hypot(to[0] - from[0], to[1] - from[1]);
        }
        return length;
    }();
    secondRightTurnRoute.segments = {secondRightTurnApproach, secondRightTurnConnector,
                                     straight(1242, 0.0, -10.0, 180.0, 60.0)};
    secondRightTurnRoute.cumulativeEndDistances = {30.0, 30.0 + secondConnectorLength,
                                                   90.0 + secondConnectorLength};
    secondRightTurnRoute.totalLength = secondRightTurnRoute.cumulativeEndDistances.back();
    auto simultaneousFirstTurn =
        makeMapTrafficActor(rightTurnRoute, "simultaneous-first-turn.ovh", 8.0, 0.0, false);
    auto simultaneousSecondTurn =
        makeMapTrafficActor(secondRightTurnRoute, "simultaneous-second-turn.ovh", 8.0, 0.0, false);
    simultaneousFirstTurn.distanceMeters = 15.0;
    simultaneousSecondTurn.distanceMeters = 15.0;
    simultaneousFirstTurn.speedMetersPerSecond = 8.0;
    simultaneousSecondTurn.speedMetersPerSecond = 8.0;
    for (int frame = 0; frame < 500; ++frame) {
        advanceMapTrafficDriving({&simultaneousFirstTurn, &simultaneousSecondTurn}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(simultaneousFirstTurn),
                                       {footprint(simultaneousSecondTurn)}, 0.49),
                "simultaneous turning vehicles retain physical clearance");
    }
    require(simultaneousFirstTurn.distanceMeters > 70.0 &&
                simultaneousSecondTurn.distanceMeters > 70.0,
            "simultaneous right turns clear the junction without deadlocking");
    MapTrafficGroupRules mergePriorityRules;
    mergePriorityRules.groupIndex = 0;
    mergePriorityRules.priority = 192.0;
    MapTrafficGroupRules mergeYieldRules;
    mergeYieldRules.groupIndex = 0;
    mergeYieldRules.priority = 64.0;
    MapTrafficRoute priorityMergeRoute;
    auto priorityMergeApproach = straight(1244, -40.0, 0.0, 90.0, 34.0);
    priorityMergeApproach.pathRules.groups.push_back(mergePriorityRules);
    auto priorityMergeConnector = straight(1245, -6.0, 0.0, 45.0, std::sqrt(72.0));
    priorityMergeConnector.points = {{-6.0, 0.0, 0.0}, {0.0, 6.0, 0.0}};
    priorityMergeRoute.segments = {priorityMergeApproach, priorityMergeConnector,
                                   straight(1246, 0.0, 6.0, 0.0, 60.0)};
    priorityMergeRoute.cumulativeEndDistances = {34.0, 34.0 + std::sqrt(72.0),
                                                 94.0 + std::sqrt(72.0)};
    priorityMergeRoute.totalLength = priorityMergeRoute.cumulativeEndDistances.back();
    MapTrafficRoute yieldingMergeRoute;
    auto yieldingMergeApproach = straight(1247, 0.0, -40.0, 0.0, 34.0);
    yieldingMergeApproach.pathRules.groups.push_back(mergeYieldRules);
    auto yieldingMergeConnector = straight(1248, 0.0, -6.0, 0.0, 12.0);
    yieldingMergeConnector.points = {{0.0, -6.0, 0.0}, {0.0, 6.0, 0.0}};
    yieldingMergeRoute.segments = {yieldingMergeApproach, yieldingMergeConnector,
                                   straight(1249, 0.0, 6.0, 0.0, 60.0)};
    yieldingMergeRoute.cumulativeEndDistances = {34.0, 46.0, 106.0};
    yieldingMergeRoute.totalLength = 106.0;
    auto priorityMergeVehicle =
        makeMapTrafficActor(priorityMergeRoute, "priority-merge.ovh", 8.0, 0.0, false);
    auto yieldingMergeVehicle =
        makeMapTrafficActor(yieldingMergeRoute, "yielding-merge.ovh", 8.0, 0.0, false);
    priorityMergeVehicle.unscheduledGroupIndex = 0;
    yieldingMergeVehicle.unscheduledGroupIndex = 0;
    priorityMergeVehicle.trafficRuleGroupIndex = 0;
    yieldingMergeVehicle.trafficRuleGroupIndex = 0;
    priorityMergeVehicle.distanceMeters = 26.0;
    yieldingMergeVehicle.distanceMeters = 26.0;
    double firstMergePriorityDistance = -1.0;
    double firstMergeYieldDistance = -1.0;
    bool priorityMergeEnteredFirst = false;
    for (int frame = 0; frame < 400; ++frame) {
        advanceMapTrafficDriving({&yieldingMergeVehicle, &priorityMergeVehicle}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(priorityMergeVehicle),
                                       {footprint(yieldingMergeVehicle)}, 0.49),
                "priority arbitration keeps merging vehicles physically separated");
        priorityMergeEnteredFirst =
            priorityMergeEnteredFirst || (priorityMergeVehicle.distanceMeters > 42.0 &&
                                          yieldingMergeVehicle.distanceMeters < 40.0);
        if (firstMergePriorityDistance < 0.0 && priorityMergeVehicle.distanceMeters > 40.0) {
            firstMergePriorityDistance = priorityMergeVehicle.distanceMeters;
        }
        if (firstMergeYieldDistance < 0.0 && yieldingMergeVehicle.distanceMeters > 40.0) {
            firstMergeYieldDistance = yieldingMergeVehicle.distanceMeters;
        }
    }
    require(priorityMergeEnteredFirst && firstMergePriorityDistance > 40.0 &&
                firstMergeYieldDistance > 40.0 && priorityMergeVehicle.distanceMeters > 70.0 &&
                yieldingMergeVehicle.distanceMeters > 70.0,
            "the authored higher-priority spline claims a shared merge before the yielding spline");
    auto lateRightTurn =
        makeMapTrafficActor(rightTurnRoute, "late-right-turn.ovh", 8.0, 0.0, false);
    auto passedPriorityCrossing = makeMapTrafficActor(
        highPriorityCrossingRoute, "passed-priority-crossing.ovh", 30.0, 0.0, false);
    lateRightTurn.unscheduledGroupIndex = 0;
    passedPriorityCrossing.unscheduledGroupIndex = 0;
    lateRightTurn.trafficRuleGroupIndex = 0;
    passedPriorityCrossing.trafficRuleGroupIndex = 0;
    passedPriorityCrossing.distanceMeters = 20.0;
    passedPriorityCrossing.speedMetersPerSecond = 30.0;
    double lateTurnMinimumSpeed = std::numeric_limits<double>::infinity();
    for (int frame = 0; frame < 12; ++frame) {
        advanceMapTrafficDriving({&lateRightTurn, &passedPriorityCrossing}, {}, 0.1);
        lateTurnMinimumSpeed = std::min(lateTurnMinimumSpeed, lateRightTurn.speedMetersPerSecond);
    }
    require(lateRightTurn.distanceMeters > 8.0 && lateTurnMinimumSpeed > 7.0,
            "a turn continues when priority traffic clears before it reaches the crossing");
    MapTrafficRoute distantCrossingRoute = oneSegment(straight(1330, -40.0, -5.0, 90.0, 100.0));
    distantCrossingRoute.segments.front().points = {{-40.0, -5.0, 0.0}, {60.0, -5.0, 0.0}};
    auto rightTurnPastDistantClaim =
        makeMapTrafficActor(rightTurnRoute, "right-turn-past-distant-claim.ovh", 8.0, 0.0, false);
    auto distantCrossing =
        makeMapTrafficActor(distantCrossingRoute, "distant-crossing.ovh", 8.0, 0.0, false);
    rightTurnPastDistantClaim.distanceMeters = 25.0;
    distantCrossing.distanceMeters = 5.0;
    rightTurnPastDistantClaim.speedMetersPerSecond = 8.0;
    distantCrossing.speedMetersPerSecond = 8.0;
    bool rightTurnEnteredWhileDistantClaimHeld = false;
    for (int frame = 0; frame < 100; ++frame) {
        advanceMapTrafficDriving({&rightTurnPastDistantClaim, &distantCrossing}, {}, 0.1);
        rightTurnEnteredWhileDistantClaimHeld =
            rightTurnEnteredWhileDistantClaimHeld ||
            (distantCrossing.junctionClaimEndMeters.has_value() &&
             rightTurnPastDistantClaim.distanceMeters > 40.0 &&
             distantCrossing.distanceMeters < 35.0);
    }
    require(rightTurnEnteredWhileDistantClaimHeld,
            "a right turn uses a safe arrival gap instead of waiting for a distant crossing "
            "vehicle to clear the whole junction");
    MapTrafficRoute distantHorizontalRoute;
    distantHorizontalRoute.segments = {straight(1331, -40.0, 0.0, 90.0, 30.0),
                                       straight(1332, -10.0, 0.0, 90.0, 20.0),
                                       straight(1333, 10.0, 0.0, 90.0, 30.0)};
    distantHorizontalRoute.segments[1].points = {{-10.0, 0.0, 0.0}, {10.0, 0.0, 0.0}};
    distantHorizontalRoute.cumulativeEndDistances = {30.0, 50.0, 80.0};
    distantHorizontalRoute.totalLength = 80.0;
    MapTrafficRoute nearVerticalRoute;
    nearVerticalRoute.segments = {straight(1334, 0.0, -40.0, 0.0, 30.0),
                                  straight(1335, 0.0, -10.0, 0.0, 20.0),
                                  straight(1336, 0.0, 10.0, 0.0, 30.0)};
    nearVerticalRoute.segments[1].points = {{0.0, -10.0, 0.0}, {0.0, 10.0, 0.0}};
    nearVerticalRoute.cumulativeEndDistances = {30.0, 50.0, 80.0};
    nearVerticalRoute.totalLength = 80.0;
    auto distantHorizontal =
        makeMapTrafficActor(distantHorizontalRoute, "distant-horizontal.ovh", 8.0, 0.0, false);
    auto nearVertical =
        makeMapTrafficActor(nearVerticalRoute, "near-vertical.ovh", 8.0, 0.0, false);
    distantHorizontal.distanceMeters = 12.0;
    nearVertical.distanceMeters = 27.0;
    distantHorizontal.speedMetersPerSecond = 8.0;
    nearVertical.speedMetersPerSecond = 8.0;
    bool verticalClearedBeforeHorizontalEntered = false;
    for (int frame = 0; frame < 80; ++frame) {
        advanceMapTrafficDriving({&distantHorizontal, &nearVertical}, {}, 0.1);
        verticalClearedBeforeHorizontalEntered =
            verticalClearedBeforeHorizontalEntered ||
            (nearVertical.distanceMeters > 42.0 && distantHorizontal.distanceMeters < 30.0 &&
             distantHorizontal.junctionClaimEndMeters.has_value());
        require(
            mapTrafficHasClearance(footprint(distantHorizontal), {footprint(nearVertical)}, 0.49),
            "time-separated crossing traffic keeps physical clearance");
    }
    require(verticalClearedBeforeHorizontalEntered,
            "straight-through traffic can clear before a distant crossing claimant arrives");
    auto agedRightTurn =
        makeMapTrafficActor(rightTurnRoute, "aged-right-turn.ovh", 8.0, 0.0, false);
    auto agedCrossing =
        makeMapTrafficActor(highPriorityCrossingRoute, "aged-crossing.ovh", 8.0, 0.0, false);
    agedRightTurn.unscheduledGroupIndex = 0;
    agedCrossing.unscheduledGroupIndex = 0;
    agedRightTurn.trafficRuleGroupIndex = 0;
    agedCrossing.trafficRuleGroupIndex = 0;
    agedRightTurn.distanceMeters = 25.0;
    agedCrossing.distanceMeters = 25.0;
    agedRightTurn.speedMetersPerSecond = 8.0;
    agedCrossing.speedMetersPerSecond = 8.0;
    agedRightTurn.junctionWaitSeconds = 20.0;
    bool agedRightTurnEnteredFirst = false;
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&agedRightTurn, &agedCrossing}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(agedRightTurn), {footprint(agedCrossing)}, 0.49),
                "a right-turning vehicle keeps physical clearance after gaining junction priority");
        agedRightTurnEnteredFirst =
            agedRightTurnEnteredFirst ||
            (agedRightTurn.distanceMeters > 36.0 && agedCrossing.distanceMeters < 60.0);
    }
    require(
        agedRightTurnEnteredFirst && agedRightTurn.distanceMeters > 70.0 &&
            agedCrossing.distanceMeters > 60.0,
        "a persistently waiting lower-priority right turn eventually gets a safe junction slot");
    auto entryActor = makeMapTrafficActor(road, "entry.ovh", 12.0, 0.0, false);
    require(!canSpawnMapTrafficEntry(entryActor, false, {}),
            "vehicles do not materialize at a visible endpoint");
    require(!canSpawnMapTrafficEntry(entryActor, true, {footprint(entryActor)}),
            "occupied endpoint entries queue rather than overlapping spawns");
    require(canSpawnMapTrafficEntry(entryActor, true, {}),
            "an off-screen, clear endpoint admits a spawn at distance zero");
    requireNear(entryActor.distanceMeters, 0.0,
                "entry admission does not offset actors into a route");
    require(mapTrafficRoutesShareCompleteOrderedPath({1, 2, 3, 4}, {2, 3}),
            "a complete timetable path can be a contiguous part of a longer endpoint route");
    require(mapTrafficRoutesShareCompleteOrderedPath({2, 3}, {1, 2, 3, 4}),
            "a complete endpoint route can be a contiguous part of a longer timetable path");
    require(!mapTrafficRoutesShareCompleteOrderedPath({1, 2, 3}, {2, 4}),
            "route matching rejects partial or out-of-order spline overlaps");
    require(!mapTrafficRoutesShareCompleteOrderedPath({1}, {1, 2}),
            "route matching requires at least two ordered spline IDs");
    require(mapTrafficRoutePrefixMatchingTimetable({1, 2, 3, 4}, {2, 3, 8}) ==
                std::vector<int>{2, 3},
            "an endpoint route matches a consecutive timetable section from its first spline");
    require(mapTrafficRoutePrefixMatchingTimetable({1, 2, 3, 4}, {9, 2, 3}).empty(),
            "timetable overlap after the route endpoint does not qualify a bus route");
    const std::vector<MapTrafficRouteRequirement> repeatedMapSplineTimetable{
        {20, 47}, {20, 46}, {21, 24}, {21, 23}, {22, 0}};
    const std::vector<MapTrafficRouteRequirement> mapSplineRoute{
        {20, std::nullopt}, {21, std::nullopt}, {22, std::nullopt}};
    require(mapTrafficTimetablePathContainedInRoute(repeatedMapSplineTimetable, mapSplineRoute),
            "repeated checkpoints on ordinary map splines match one route segment each");
    require(!mapTrafficTimetablePathContainedInRoute(
                repeatedMapSplineTimetable,
                std::vector<MapTrafficRouteRequirement>{{20, std::nullopt}, {21, std::nullopt}}),
            "a route missing the timetable suffix remains a partial match");
    const std::vector<MapTrafficRouteRequirement> repeatedSceneryPathTimetable{
        {30, 13}, {30, 12}, {31, 0}};
    const std::vector<MapTrafficRouteRequirement> sceneryPathRoute{
        {30, 13}, {30, 12}, {31, std::nullopt}};
    require(mapTrafficTimetablePathContainedInRoute(repeatedSceneryPathTimetable, sceneryPathRoute),
            "repeated placed-scenery IDs retain their distinct timetable path selectors");
    require(
        !mapTrafficTimetablePathContainedInRoute({{30, 13}, {30, 11}, {31, 0}}, sceneryPathRoute),
        "a scenery timetable match rejects a different authored path selector");
    const auto repeatedPrefix = mapTrafficRoutePrefixMatch(
        repeatedMapSplineTimetable,
        std::vector<MapTrafficRouteRequirement>{{21, std::nullopt}, {22, std::nullopt}});
    require(repeatedPrefix.routePrefix.size() == 2 &&
                repeatedPrefix.routePrefix.back().splineId == 22 &&
                repeatedPrefix.timetableStartIndex == 2 &&
                repeatedPrefix.timetableEntriesMatched == 3,
            "partial matching collapses repeated map-spline checkpoints and reports its position");
    entryActor.distanceMeters = entryActor.route.totalLength;
    require(mapTrafficRouteEndReadyForUnload(entryActor),
            "vehicles unload immediately when they reach an open route end");
    entryActor.speedMetersPerSecond = 4.0;
    entryActor.junctionWaitSeconds = 8.0;
    entryActor.committedSignalSegmentIndex = 1;
    resetMapTrafficActorForEntry(entryActor);
    requireNear(entryActor.distanceMeters, 0.0,
                "recycled traffic re-enters at route distance zero");
    requireNear(entryActor.speedMetersPerSecond, 0.0,
                "recycled traffic starts from rest rather than retaining route speed");
    requireNear(entryActor.junctionWaitSeconds, 0.0,
                "recycled traffic does not retain junction wait priority from its prior trip");
    require(!entryActor.committedSignalSegmentIndex.has_value(),
            "recycled traffic does not retain permission to pass a red signal");
    require(!mapTrafficRouteEndReadyForUnload(entryActor),
            "vehicles do not unload before reaching an open route end");
    {
        // Camera at the origin looking along +Y with a 90 degree, square perspective frustum.
        constexpr double nearPlane = 0.1;
        constexpr double farPlane = 1000.0;
        std::array<double, 16> viewProjection = {};
        viewProjection[0] = 1.0;
        viewProjection[9] = 1.0;
        viewProjection[6] = (farPlane + nearPlane) / (farPlane - nearPlane);
        viewProjection[14] = -2.0 * farPlane * nearPlane / (farPlane - nearPlane);
        viewProjection[7] = 1.0;
        const std::array<double, 3> camera = {0.0, 0.0, 0.0};
        require(
            !mapTrafficEntryHiddenFromCamera({0.0, 100.0, 0.0}, 3.0, camera, viewProjection, 50.0),
            "an entry in front of the camera is visible, so nothing spawns there");
        require(
            mapTrafficEntryHiddenFromCamera({0.0, -100.0, 0.0}, 3.0, camera, viewProjection, 50.0),
            "an entry behind the camera is hidden");
        require(
            mapTrafficEntryHiddenFromCamera({200.0, 100.0, 0.0}, 3.0, camera, viewProjection, 50.0),
            "an entry beside the view frustum is hidden");
        require(!mapTrafficEntryHiddenFromCamera({103.0, 100.0, 0.0}, 5.0, camera, viewProjection,
                                                 50.0),
                "a vehicle footprint straddling the screen edge counts as visible");
        require(
            !mapTrafficEntryHiddenFromCamera({0.0, -30.0, 0.0}, 3.0, camera, viewProjection, 50.0),
            "entries near the camera never admit spawns even when behind it");
        require(
            mapTrafficEntryHiddenFromCamera({0.0, 1500.0, 0.0}, 3.0, camera, viewProjection, 50.0),
            "entries beyond the far plane are hidden");
        auto mirrorViewProjection = viewProjection;
        mirrorViewProjection[7] = -1.0;
        mirrorViewProjection[6] = -viewProjection[6];
        const MapTrafficCameraView mainCamera{camera, viewProjection};
        const std::vector<MapTrafficCameraView> mirrorCameras = {{camera, mirrorViewProjection}};
        require(mapTrafficEntryHiddenFromCamera({0.0, -100.0, 0.0}, 3.0, camera, viewProjection,
                                                50.0) &&
                    !mapTrafficEntryHiddenFromCameras({0.0, -100.0, 0.0}, 3.0, mainCamera,
                                                      mirrorCameras, 50.0),
                "traffic hidden from the forward view remains visible to a mirror camera");
    }
    MapTrafficLaneNetwork twoWay;
    auto forward = straight(1300, 0.0, 0.0, 0.0, 20.0);
    auto reverse = forward;
    reverse.reversed = true;
    reverse.pathLateralMeters = 3.5;
    auto continuation = forward;
    continuation.spline.placement = straight(1301, 0.0, 20.0, 0.0, 20.0).spline.placement;
    auto reverseContinuation = continuation;
    reverseContinuation.reversed = true;
    reverseContinuation.pathLateralMeters = 3.5;
    for (const auto& lane : {forward, reverse, continuation, reverseContinuation}) {
        twoWay.addSegment(lane);
    }
    twoWay.finalize();
    require(twoWay.entryLanes() == std::vector<MapTrafficLaneStart>{{1300, 0}, {1301, 1}},
            "reverse lanes enter at the far open end, never at an internal spline join");
    MapTrafficLaneNetwork circular;
    auto circle = straight(1400, 0.0, 0.0, 0.0, 40.0 * std::acos(-1.0));
    circle.spline.placement.radius = 20.0;
    circular.addSegment(circle);
    circular.finalize();
    require(circular.entryLanes().empty(), "a closed circuit has no endpoint spawn candidates");
    const auto circleRoute = circular.buildRoute(1400);
    auto circulating = makeMapTrafficActor(*circleRoute, "car.ovh", 5.0, 0.0, false);
    circulating.distanceMeters = circleRoute->totalLength - 1.0;
    advanceMapTrafficDriving({&circulating}, {}, 1.0);
    require(circulating.distanceMeters < 5.0,
            "the driving controller preserves genuine loops without endpoint teleportation");
    auto tightCurveSegment = straight(1401, 0.0, 0.0, 0.0, 10.0 * std::acos(-1.0));
    tightCurveSegment.spline.placement.radius = 5.0;
    auto tightCurveRoute = oneSegment(tightCurveSegment);
    tightCurveRoute.closed = true;
    auto tightCurveFollower =
        makeMapTrafficActor(tightCurveRoute, "tight-curve-follower.ovh", 4.0, 0.0, false);
    auto tightCurveLeader =
        makeMapTrafficActor(tightCurveRoute, "tight-curve-leader.ovh", 4.0, 0.0, false);
    tightCurveFollower.distanceMeters = 1.0;
    tightCurveLeader.distanceMeters = 7.5;
    tightCurveFollower.speedMetersPerSecond = 2.5;
    tightCurveLeader.speedMetersPerSecond = 2.5;
    require(
        mapTrafficHasClearance(footprint(tightCurveFollower), {footprint(tightCurveLeader)}, 0.49),
        "close vehicles on a tight curve begin with physical clearance");
    double tightCurveFollowerTravel = 0.0;
    double tightCurveLeaderTravel = 0.0;
    for (int frame = 0; frame < 200; ++frame) {
        const double previousFollowerDistance = tightCurveFollower.distanceMeters;
        const double previousLeaderDistance = tightCurveLeader.distanceMeters;
        advanceMapTrafficDriving({&tightCurveFollower, &tightCurveLeader}, {}, 0.1);
        double followerStep = tightCurveFollower.distanceMeters - previousFollowerDistance;
        double leaderStep = tightCurveLeader.distanceMeters - previousLeaderDistance;
        if (followerStep < 0.0) {
            followerStep += tightCurveRoute.totalLength;
        }
        if (leaderStep < 0.0) {
            leaderStep += tightCurveRoute.totalLength;
        }
        tightCurveFollowerTravel += followerStep;
        tightCurveLeaderTravel += leaderStep;
        require(mapTrafficHasClearance(footprint(tightCurveFollower), {footprint(tightCurveLeader)},
                                       0.49),
                "vehicles on a tight curve retain physical clearance while moving");
    }
    require(tightCurveFollowerTravel > 20.0,
            "a follower on a tight curve keeps progressing with physical clearance");
    require(tightCurveLeaderTravel > 20.0,
            "a leader on a tight curve keeps progressing with physical clearance");

    MapTrafficRoute signalRoute;
    MapTrafficRouteSegment approach = straight(1600, 0.0, -20.0, 0.0, 20.0);
    MapTrafficRouteSegment signalPath = straight(1601, 0.0, 0.0, 0.0, 4.0);
    MapTrafficSignalSchedule redThenGreen;
    redThenGreen.cycleDurationSeconds = 200.0;
    redThenGreen.phases = {{0, 100.0}, {6, 100.0}};
    signalPath.trafficSignal = redThenGreen;
    MapTrafficRouteSegment exit = straight(1602, 0.0, 4.0, 0.0, 80.0);
    signalRoute.segments = {approach, signalPath, exit};
    signalRoute.cumulativeEndDistances = {20.0, 24.0, 104.0};
    signalRoute.totalLength = 104.0;
    auto signalActor = makeMapTrafficActor(signalRoute, "car.ovh", 8.0, 0.0, false);
    advanceMapTrafficDriving({&signalActor}, {}, 0.1);
    require(signalActor.speedMetersPerSecond < 8.0 && signalActor.speedMetersPerSecond > 0.0,
            "AI traffic eases off speed while approaching a red signal");
    for (int frame = 0; frame < 299; ++frame) {
        advanceMapTrafficDriving({&signalActor}, {}, 0.1);
    }
    require(signalActor.distanceMeters >= 16.8 && signalActor.distanceMeters <= 17.001 &&
                signalActor.speedMetersPerSecond < 1.0e-6,
            "AI traffic stops before entering a signalized path on red");
    advanceMapTrafficDriving({&signalActor}, {}, 3.0, 100.0);
    require(signalActor.distanceMeters > 20.0,
            "AI traffic proceeds through the signalized path on green");

    {
        auto closeActor = makeMapTrafficActor(signalRoute, "close.ovh", 8.0, 0.0, false);
        closeActor.distanceMeters = 12.0;
        advanceMapTrafficDriving({&closeActor}, {}, 0.05, 199.9);
        const double beforeRed = closeActor.distanceMeters;
        advanceMapTrafficDriving({&closeActor}, {}, 0.05, 200.0);
        require(closeActor.committedSignalSegmentIndex == 1 &&
                    closeActor.speedMetersPerSecond >= 8.0 && closeActor.distanceMeters > beforeRed,
                "a vehicle inside its braking distance when green turns red commits to passing");
        const auto debug = mapTrafficNextSignalStopDebugInfo(closeActor, 200.05);
        require(debug.has_value() && !debug->blocked,
                "signal stop overlay reflects the committed pass decision");
        advanceMapTrafficDriving({&closeActor}, {}, 1.0, 200.05);
        require(closeActor.distanceMeters > 20.0 &&
                    !closeActor.committedSignalSegmentIndex.has_value(),
                "a committed vehicle crosses red and clears its decision after the entry");
        closeActor.route.segments[2].trafficSignal = redThenGreen;
        closeActor.speedMetersPerSecond = 0.0;
        advanceMapTrafficDriving({&closeActor}, {}, 3.0, 201.05);
        require(closeActor.distanceMeters <= 21.001 &&
                    !closeActor.committedSignalSegmentIndex.has_value() &&
                    mapTrafficActorWaitingAtSignal(closeActor, 204.05),
                "passing one red signal does not grant permission at the next signal");

        auto slowedActor = makeMapTrafficActor(signalRoute, "slowed.ovh", 8.0, 0.0, false);
        slowedActor.distanceMeters = 16.0;
        advanceMapTrafficDriving({&slowedActor}, {}, 0.05);
        slowedActor.speedMetersPerSecond = 0.0;
        require(!mapTrafficActorWaitingAtSignal(slowedActor, 0.05),
                "a committed vehicle slowed by other traffic is not classified as waiting at red");
        advanceMapTrafficDriving({&slowedActor}, {}, 3.0, 0.05);
        require(slowedActor.distanceMeters > 20.0,
                "a committed pass survives slowing below the original braking threshold");

        auto stoppedActor = makeMapTrafficActor(signalRoute, "stopped.ovh", 8.0, 0.0, false);
        stoppedActor.distanceMeters = 17.0;
        stoppedActor.speedMetersPerSecond = 0.0;
        advanceMapTrafficDriving({&stoppedActor}, {}, 2.0);
        requireNear(stoppedActor.distanceMeters, 17.0,
                    "a vehicle already stopped at red does not acquire a pass commitment");
        require(mapTrafficActorWaitingAtSignal(stoppedActor, 2.0),
                "a vehicle stopped at red remains classified as waiting");

        auto boundaryActor = makeMapTrafficActor(signalRoute, "boundary.ovh", 6.0, 0.0, false);
        boundaryActor.distanceMeters = 11.0;
        advanceMapTrafficDriving({&boundaryActor}, {}, 0.05);
        require(!boundaryActor.committedSignalSegmentIndex.has_value() &&
                    boundaryActor.speedMetersPerSecond < 6.0,
                "a vehicle exactly one braking distance from red still brakes");

        auto blockedActor = makeMapTrafficActor(signalRoute, "blocked.ovh", 8.0, 0.0, false);
        blockedActor.distanceMeters = 12.0;
        const MapTrafficObstacle obstruction{*sampleMapTrafficRoute(signalRoute, 21.0, 0.0), 4.5,
                                             1.8};
        advanceMapTrafficDriving({&blockedActor}, {obstruction}, 3.0);
        require(blockedActor.distanceMeters < 17.0 &&
                    mapTrafficHasClearance(footprint(blockedActor), {obstruction}, 0.49),
                "permission to pass red never bypasses obstacle clearance");

        auto invalidActor = makeMapTrafficActor(signalRoute, "invalid.ovh", 8.0, 0.0, false);
        invalidActor.distanceMeters = 12.0;
        invalidActor.route.segments[1].trafficSignal->cycleDurationSeconds = 0.0;
        advanceMapTrafficDriving({&invalidActor}, {}, 2.0);
        require(invalidActor.distanceMeters <= 17.001 &&
                    !invalidActor.committedSignalSegmentIndex.has_value(),
                "an invalid signal schedule remains blocking even inside braking distance");
    }

    MapTrafficRoute signalStartRoute;
    signalStartRoute.segments = {signalPath, exit};
    signalStartRoute.cumulativeEndDistances = {4.0, 84.0};
    signalStartRoute.totalLength = 84.0;
    auto signalStartActor = makeMapTrafficActor(signalStartRoute, "car.ovh", 8.0, 0.0, false);
    advanceMapTrafficDriving({&signalStartActor}, {}, 1.0);
    require(signalStartActor.distanceMeters == 0.0 &&
                signalStartActor.speedMetersPerSecond < 1.0e-6,
            "AI traffic starting on a signalized path waits at route entry on red");
    advanceMapTrafficDriving({&signalStartActor}, {}, 1.0, 100.0);
    require(signalStartActor.distanceMeters > 0.0,
            "AI traffic starting on a signalized path proceeds on green");

    MapTrafficRoute loopSignalRoute = *circleRoute;
    loopSignalRoute.segments.front().trafficSignal = redThenGreen;
    auto loopSignalActor = makeMapTrafficActor(loopSignalRoute, "car.ovh", 8.0, 0.0, false);
    loopSignalActor.distanceMeters = loopSignalRoute.totalLength - 5.0;
    loopSignalActor.speedMetersPerSecond = 0.0;
    for (int frame = 0; frame < 100; ++frame) {
        advanceMapTrafficDriving({&loopSignalActor}, {}, 0.05);
    }
    require(loopSignalActor.distanceMeters < loopSignalRoute.totalLength - 2.0 &&
                loopSignalActor.speedMetersPerSecond < 1.0e-6,
            "AI traffic approaching a signal across a loop wrap stops before red");
    advanceMapTrafficDriving({&loopSignalActor}, {}, 3.0, 100.0);
    require(loopSignalActor.distanceMeters < 10.0,
            "AI traffic resumes across the loop wrap when the signal turns green");
    auto committedLoopActor =
        makeMapTrafficActor(loopSignalRoute, "committed-loop.ovh", 8.0, 0.0, false);
    committedLoopActor.distanceMeters = loopSignalRoute.totalLength - 5.0;
    advanceMapTrafficDriving({&committedLoopActor}, {}, 1.0);
    require(
        committedLoopActor.distanceMeters < 10.0 &&
            !committedLoopActor.committedSignalSegmentIndex.has_value(),
        "a too-close vehicle passes a red signal across a loop wrap without retaining permission");
    committedLoopActor.distanceMeters = loopSignalRoute.totalLength - 20.0;
    advanceMapTrafficDriving({&committedLoopActor}, {}, 15.0);
    require(committedLoopActor.distanceMeters >= loopSignalRoute.totalLength - 3.2 &&
                committedLoopActor.distanceMeters <= loopSignalRoute.totalLength - 2.999 &&
                committedLoopActor.speedMetersPerSecond < 1.0e-6,
            "the same looped vehicle stops at red on its next approach with room to brake");

    bool rejected = false;
    try {
        advanceMapTrafficDriving({&entryActor}, {}, -1.0);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "invalid driving time is explicitly rejected");
}

} // namespace openbus::traffic_probe
