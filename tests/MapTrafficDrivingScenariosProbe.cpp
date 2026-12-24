#include "MapTrafficRuntimeProbeSupport.h"

namespace openbus::traffic_probe {

openbus::map::MapTrafficRoute makeOppositeLaneRoute(bool reverse, double x) {
    using namespace openbus::map;
    const double startY = reverse ? 120.0 : -40.0;
    const double direction = reverse ? -1.0 : 1.0;
    const double heading = reverse ? 180.0 : 0.0;
    const auto spline = [&](int id, double y) {
        MapTrafficRouteSegment segment;
        segment.spline.placement = makeSpline(id, 0, 0, y);
        segment.spline.placement.localX = x;
        segment.spline.placement.elevation = 0.0;
        segment.spline.placement.rotationDegrees = heading;
        segment.spline.placement.length = 40.0;
        return segment;
    };
    auto junction = spline(reverse ? 99101 : 99100, startY + direction * 40.0);
    junction.points = {{x, startY + direction * 40.0, 0.0},
                       {x, startY + direction * 120.0, 0.0}};
    MapTrafficRoute result;
    result.segments = {spline(reverse ? 99103 : 99102, startY), junction,
                       spline(reverse ? 99105 : 99104, startY + direction * 120.0)};
    result.cumulativeEndDistances = {40.0, 120.0, 160.0};
    result.totalLength = 160.0;
    return result;
}

void verifyLeaderWithCloseFollower() {
    using namespace openbus::map;
    const auto circularLane = [](double radius, double startAngle) {
        MapTrafficRouteSegment segment;
        segment.pathRules.roundabout = true;
        for (int step = 0; step <= 128; ++step) {
            const double angle = startAngle + 2.0 * std::numbers::pi * step / 128.0;
            segment.points.push_back({radius * std::cos(angle), radius * std::sin(angle), 0.0});
        }
        double length = 0.0;
        for (std::size_t index = 1; index < segment.points.size(); ++index) {
            length += std::hypot(segment.points[index][0] - segment.points[index - 1][0],
                                 segment.points[index][1] - segment.points[index - 1][1]);
        }
        MapTrafficRoute route;
        route.segments = {segment};
        route.cumulativeEndDistances = {length};
        route.totalLength = length;
        route.closed = true;
        return route;
    };
    {
        for (const bool reverseOrder : {false, true}) {
            auto inner = makeMapTrafficActor(circularLane(20.0, 0.0), "inner-lane.ovh", 3.0, 0.0,
                                             false);
            auto outer = makeMapTrafficActor(circularLane(23.0, 0.0), "outer-lane.ovh", 3.45, 0.0,
                                             false);
            inner.distanceMeters = 4.0;
            outer.distanceMeters = 4.6;
            const std::vector<MapTrafficActor*> actors =
                reverseOrder ? std::vector<MapTrafficActor*>{&outer, &inner}
                             : std::vector<MapTrafficActor*>{&inner, &outer};
            for (int step = 0; step < 100; ++step) {
                advanceMapTrafficDriving(actors, {}, 0.05, step * 0.05);
                const auto innerPose = sampleMapTrafficActorPose(inner, inner.distanceMeters);
                const auto outerPose = sampleMapTrafficActorPose(outer, outer.distanceMeters);
                require(innerPose && outerPose &&
                            mapTrafficHasClearance(
                                {*innerPose, inner.lengthMeters, inner.widthMeters},
                                {{*outerPose, outer.lengthMeters, outer.widthMeters}}, 0.0),
                        "parallel roundabout lanes retain physical clearance");
                require(inner.blockReason != MapTrafficBlockReason::JunctionTraffic &&
                            inner.blockReason != MapTrafficBlockReason::CrossingReservation &&
                            outer.blockReason != MapTrafficBlockReason::JunctionTraffic &&
                            outer.blockReason != MapTrafficBlockReason::CrossingReservation,
                        "parallel roundabout traffic does not yield to the neighboring lane");
            }
            require(inner.distanceMeters > 15.0 && outer.distanceMeters > 17.0,
                    "parallel roundabout traffic continues through the curve");
        }
    }
    {
        constexpr double radius = 6.0;
        const auto roundaboutRoute = [&](double startAngle) {
            return circularLane(radius, startAngle);
        };
        for (const bool reverseOrder : {false, true}) {
            auto leader = makeMapTrafficActor(roundaboutRoute(0.0), "roundabout-leader.ovh",
                                             3.0, 0.0, false);
            auto follower =
                makeMapTrafficActor(roundaboutRoute(-std::numbers::pi / 2.0),
                                    "roundabout-follower.ovh", 3.0, 0.0, false);
            leader.distanceMeters = 20.0;
            follower.distanceMeters = 20.0 + follower.route.totalLength * 0.25 - 7.0;
            leader.speedMetersPerSecond = follower.speedMetersPerSecond = 3.0;
            const std::vector<MapTrafficActor*> actors =
                reverseOrder ? std::vector<MapTrafficActor*>{&follower, &leader}
                             : std::vector<MapTrafficActor*>{&leader, &follower};
            for (int step = 0; step < 100; ++step) {
                advanceMapTrafficDriving(actors, {}, 0.05, step * 0.05);
                if (leader.blockingActor == &follower) {
                    throw std::runtime_error(
                        "roundabout leader yielded to its follower: step=" +
                        std::to_string(step) + " reason=" +
                        std::string(mapTrafficBlockReasonName(leader.blockReason)) +
                        " leader=" + std::to_string(leader.distanceMeters) +
                        " follower=" + std::to_string(follower.distanceMeters));
                }
                const auto leaderPose = sampleMapTrafficActorPose(leader, leader.distanceMeters);
                const auto followerPose =
                    sampleMapTrafficActorPose(follower, follower.distanceMeters);
                require(leaderPose && followerPose &&
                            mapTrafficHasClearance(
                                {*leaderPose, leader.lengthMeters, leader.widthMeters},
                                {{*followerPose, follower.lengthMeters, follower.widthMeters}}, 0.0),
                        "roundabout leader and follower retain physical clearance");
            }
            require(leader.distanceMeters > 30.0,
                    "a close follower cannot stop traffic already on a roundabout");
        }
        for (const bool reverseOrder : {false, true}) {
            MapTrafficRouteSegment approach{{makeSpline(99150, 0, 0, 0.0), 0, 0}};
            approach.spline.placement.localX = 22.0;
            approach.spline.placement.elevation = 0.0;
            approach.spline.placement.rotationDegrees = 270.0;
            approach.spline.placement.length = 16.0;
            MapTrafficRouteSegment entry;
            entry.points = {{6.0, 0.0, 0.0}, {5.54, 2.30, 0.0}, {4.24, 4.24, 0.0}};
            const double entryLength = std::hypot(0.46, 2.30) + std::hypot(1.30, 1.94);
            MapTrafficRouteSegment exit;
            exit.points = {{4.24, 4.24, 0.0}, {-8.49, 16.97, 0.0}};
            const double exitLength = std::hypot(12.73, 12.73);
            MapTrafficRoute enteringRoute;
            enteringRoute.segments = {approach, entry, exit};
            enteringRoute.cumulativeEndDistances = {16.0, 16.0 + entryLength,
                                                     16.0 + entryLength + exitLength};
            enteringRoute.totalLength = enteringRoute.cumulativeEndDistances.back();
            auto circulating =
                makeMapTrafficActor(roundaboutRoute(0.0), "circulating.ovh", 3.0, 0.0, false);
            auto truck = makeMapTrafficActor(enteringRoute, "entering-truck.ovh", 4.0, 0.0, false);
            truck.lengthMeters = 10.0;
            truck.widthMeters = 2.2;
            circulating.distanceMeters =
                circulating.route.totalLength - radius * std::numbers::pi / 3.0;
            circulating.speedMetersPerSecond = 3.0;
            truck.speedMetersPerSecond = 4.0;
            const std::vector<MapTrafficActor*> actors =
                reverseOrder ? std::vector<MapTrafficActor*>{&truck, &circulating}
                             : std::vector<MapTrafficActor*>{&circulating, &truck};
            bool truckYielded = false;
            bool circulatingPassedEntry = false;
            for (int step = 0; step < 400; ++step) {
                const double previousDistance = circulating.distanceMeters;
                advanceMapTrafficDriving(actors, {}, 0.05, step * 0.05);
                circulatingPassedEntry =
                    circulatingPassedEntry || circulating.distanceMeters < previousDistance;
                const auto ringPose =
                    sampleMapTrafficActorPose(circulating, circulating.distanceMeters);
                const auto truckPose = sampleMapTrafficActorPose(truck, truck.distanceMeters);
                require(ringPose && truckPose &&
                            mapTrafficHasClearance(
                                {*ringPose, circulating.lengthMeters, circulating.widthMeters},
                                {{*truckPose, truck.lengthMeters, truck.widthMeters}}, 0.0),
                        "entering truck and circulating vehicle retain physical clearance");
                truckYielded = truckYielded || truck.blockingActor == &circulating;
                require(circulating.blockingActor != &truck,
                        "an entering truck cannot block circulating roundabout traffic");
            }
            if (!truckYielded || !circulatingPassedEntry ||
                truck.distanceMeters <= 16.0 + entryLength) {
                throw std::runtime_error(
                    "roundabout entry: yielded=" + std::to_string(truckYielded) +
                    " circulating=" + std::to_string(circulating.distanceMeters) +
                    " truck=" + std::to_string(truck.distanceMeters) + " reason=" +
                    std::string(mapTrafficBlockReasonName(truck.blockReason)));
            }

            auto stoppedRing =
                makeMapTrafficActor(roundaboutRoute(0.0), "stopped-roundabout.ovh", 0.0, 0.0, false);
            auto waitingTruck =
                makeMapTrafficActor(enteringRoute, "waiting-truck.ovh", 4.0, 0.0, false);
            waitingTruck.lengthMeters = 10.0;
            waitingTruck.widthMeters = 2.2;
            waitingTruck.speedMetersPerSecond = 4.0;
            const std::vector<MapTrafficActor*> stoppedActors =
                reverseOrder ? std::vector<MapTrafficActor*>{&waitingTruck, &stoppedRing}
                             : std::vector<MapTrafficActor*>{&stoppedRing, &waitingTruck};
            for (int step = 0; step < 100; ++step) {
                advanceMapTrafficDriving(stoppedActors, {}, 0.05, step * 0.05);
                const auto ringPose = sampleMapTrafficActorPose(stoppedRing, stoppedRing.distanceMeters);
                const auto truckPose =
                    sampleMapTrafficActorPose(waitingTruck, waitingTruck.distanceMeters);
                require(ringPose && truckPose &&
                            mapTrafficHasClearance(
                                {*ringPose, stoppedRing.lengthMeters, stoppedRing.widthMeters},
                                {{*truckPose, waitingTruck.lengthMeters, waitingTruck.widthMeters}},
                                0.0),
                        "entry maintains physical clearance from stopped circulating traffic");
            }
            require(waitingTruck.distanceMeters < 16.0 && waitingTruck.speedMetersPerSecond < 0.3,
                    "a truck waits before an occupied roundabout entry");
            stoppedRing.cruiseSpeedMetersPerSecond = 3.0;
            for (int step = 0; step < 400; ++step) {
                advanceMapTrafficDriving(stoppedActors, {}, 0.05, 5.0 + step * 0.05);
                const auto ringPose =
                    sampleMapTrafficActorPose(stoppedRing, stoppedRing.distanceMeters);
                const auto truckPose =
                    sampleMapTrafficActorPose(waitingTruck, waitingTruck.distanceMeters);
                require(ringPose && truckPose &&
                            mapTrafficHasClearance(
                                {*ringPose, stoppedRing.lengthMeters, stoppedRing.widthMeters},
                                {{*truckPose, waitingTruck.lengthMeters, waitingTruck.widthMeters}},
                                0.0),
                        "entry maintains physical clearance when circulating traffic restarts");
                require(stoppedRing.blockingActor != &waitingTruck,
                        "waiting truck does not block restarting roundabout traffic");
            }
            require(waitingTruck.distanceMeters > 16.0 + entryLength,
                    "waiting truck clears the entry after circulating traffic restarts");

            auto stoppingRing =
                makeMapTrafficActor(roundaboutRoute(0.0), "stopping-roundabout.ovh", 3.0, 0.0, false);
            stoppingRing.distanceMeters = 8.7;
            stoppingRing.speedMetersPerSecond = 3.0;
            stoppingRing.scheduledStopDistanceMeters = 10.7;
            auto stopApproachTruck =
                makeMapTrafficActor(enteringRoute, "stop-approach-truck.ovh", 4.0, 0.0, false);
            stopApproachTruck.lengthMeters = 10.0;
            stopApproachTruck.widthMeters = 2.2;
            stopApproachTruck.distanceMeters = 8.0;
            stopApproachTruck.speedMetersPerSecond = 4.0;
            const std::vector<MapTrafficActor*> stoppingActors =
                reverseOrder ? std::vector<MapTrafficActor*>{&stopApproachTruck, &stoppingRing}
                             : std::vector<MapTrafficActor*>{&stoppingRing, &stopApproachTruck};
            for (int step = 0; step < 200; ++step) {
                advanceMapTrafficDriving(stoppingActors, {}, 0.05, step * 0.05);
                const auto ringPose =
                    sampleMapTrafficActorPose(stoppingRing, stoppingRing.distanceMeters);
                const auto truckPose =
                    sampleMapTrafficActorPose(stopApproachTruck, stopApproachTruck.distanceMeters);
                require(ringPose && truckPose &&
                            mapTrafficHasClearance(
                                {*ringPose, stoppingRing.lengthMeters, stoppingRing.widthMeters},
                                {{*truckPose, stopApproachTruck.lengthMeters,
                                  stopApproachTruck.widthMeters}},
                                0.0),
                        "entry maintains physical clearance from scheduled stopping traffic");
                require(stoppingRing.blockingActor != &stopApproachTruck,
                        "entry does not block a circulating vehicle approaching its stop");
            }
            require(stoppingRing.speedMetersPerSecond < 0.3 &&
                        stopApproachTruck.distanceMeters < 16.0,
                    "a truck waits for circulating traffic stopped at the entry");
        }
    }
    for (const bool differentRoutes : {false, true}) {
        for (const bool reverseOrder : {false, true}) {
            for (const double initialSpeed : {0.0, 4.0}) {
                for (const double startDistance : {30.0, 60.0}) {
                    auto route = makeOppositeLaneRoute(false, 0.0);
                    auto followerRoute = route;
                    if (differentRoutes) {
                        followerRoute.segments.back().spline.placement.splineId += 100;
                    }
                    auto leader =
                        makeMapTrafficActor(route, "close-leader.ovh", 4.0, 0.0, false);
                    auto follower =
                        makeMapTrafficActor(followerRoute, "close-follower.ovh", 4.0, 0.0, false);
                    leader.rearAxleOffsetMeters = follower.rearAxleOffsetMeters = -1.35;
                    follower.lengthMeters = 5.1;
                    leader.distanceMeters = startDistance;
                    follower.distanceMeters =
                        startDistance - (leader.lengthMeters + follower.lengthMeters) * 0.5 - 0.05;
                    leader.speedMetersPerSecond = follower.speedMetersPerSecond = initialSpeed;
                    const std::vector<MapTrafficActor*> actors =
                        reverseOrder ? std::vector<MapTrafficActor*>{&follower, &leader}
                                     : std::vector<MapTrafficActor*>{&leader, &follower};
                    for (int step = 0; step < 60; ++step) {
                        advanceMapTrafficDriving(actors, {}, 0.05, step * 0.05);
                        if (leader.blockingActor == &follower) {
                            throw std::runtime_error(
                                "a leader yields to the follower behind it: step=" +
                                std::to_string(step) + " reason=" +
                                std::string(mapTrafficBlockReasonName(leader.blockReason)) +
                                " leader=" + std::to_string(leader.distanceMeters) +
                                " follower=" + std::to_string(follower.distanceMeters));
                        }
                        const auto leaderPose =
                            sampleMapTrafficActorPose(leader, leader.distanceMeters);
                        const auto followerPose =
                            sampleMapTrafficActorPose(follower, follower.distanceMeters);
                        require(leaderPose && followerPose &&
                                    mapTrafficHasClearance(
                                        {*leaderPose, leader.lengthMeters, leader.widthMeters},
                                        {{*followerPose, follower.lengthMeters, follower.widthMeters}},
                                        0.0),
                                "a leader moving away from a close follower maintains physical clearance");
                    }
                    require(leader.distanceMeters > startDistance + 5.0 &&
                                leader.speedMetersPerSecond > 3.0,
                            "a close follower cannot stop a clear leader");
                }
            }
        }
    }
    const auto route = makeOppositeLaneRoute(false, 0.0);
    auto front = makeMapTrafficActor(route, "stationary-front.ovh", 0.0, 0.0, false);
    auto leader = makeMapTrafficActor(route, "constrained-leader.ovh", 4.0, 0.0, false);
    auto follower = makeMapTrafficActor(route, "close-follower.ovh", 4.0, 0.0, false);
    front.distanceMeters = 66.5;
    leader.distanceMeters = 60.0;
    follower.distanceMeters = 55.45;
    leader.speedMetersPerSecond = follower.speedMetersPerSecond = 0.0;
    for (int step = 0; step < 60; ++step) {
        advanceMapTrafficDriving({&follower, &leader, &front}, {}, 0.05, step * 0.05);
        const auto frontPose = sampleMapTrafficActorPose(front, front.distanceMeters);
        const auto leaderPose = sampleMapTrafficActorPose(leader, leader.distanceMeters);
        require(frontPose && leaderPose &&
                    mapTrafficHasClearance({*leaderPose, leader.lengthMeters, leader.widthMeters},
                                           {{*frontPose, front.lengthMeters, front.widthMeters}},
                                           0.0),
                "a close follower does not weaken clearance from the vehicle ahead");
    }
    require(leader.distanceMeters < 62.0 && leader.speedMetersPerSecond < 0.1 &&
                leader.blockingActor == &front,
            "a leader still stops for traffic ahead when it has a close follower");
}

void verifyOppositeLaneTraffic() {
    using namespace openbus::map;
    for (const bool offsetCenterline : {false, true}) {
        for (const double rearAxle : {0.0, -1.35}) {
            for (const bool reverseOrder : {false, true}) {
                auto north = makeMapTrafficActor(
                    makeOppositeLaneRoute(false, offsetCenterline ? 0.0 : 1.1),
                    "opposite-north.ovh", 4.0, 0.0, false);
                auto south = makeMapTrafficActor(
                    makeOppositeLaneRoute(true, offsetCenterline ? 0.0 : -1.1),
                    "opposite-south.ovh", 0.0, 0.0, false);
                north.lateralOffsetMeters = south.lateralOffsetMeters =
                    offsetCenterline ? 1.3 : 0.0;
                north.rearAxleOffsetMeters = south.rearAxleOffsetMeters = rearAxle;
                north.widthMeters = 1.6;
                south.widthMeters = 2.0;
                north.distanceMeters = 30.0;
                north.speedMetersPerSecond = 4.0;
                south.distanceMeters = 65.0;
                const std::vector<MapTrafficActor*> actors =
                    reverseOrder ? std::vector<MapTrafficActor*>{&south, &north}
                                 : std::vector<MapTrafficActor*>{&north, &south};
                double lowestSpeed = north.speedMetersPerSecond;
                for (int step = 0; step < 80; ++step) {
                    advanceMapTrafficDriving(actors, {}, 0.05, step * 0.05);
                    lowestSpeed = std::min(lowestSpeed, north.speedMetersPerSecond);
                    const auto northPose = sampleMapTrafficActorPose(north, north.distanceMeters);
                    const auto southPose = sampleMapTrafficActorPose(south, south.distanceMeters);
                    require(northPose && southPose &&
                                mapTrafficHasClearance(
                                    {*northPose, north.lengthMeters, north.widthMeters},
                                    {{*southPose, south.lengthMeters, south.widthMeters}}, 0.0),
                            "opposite-lane vehicles maintain physical clearance");
                }
                require(lowestSpeed > 3.9 && north.distanceMeters > 45.0,
                        "straight traffic does not yield to a stationary vehicle in a clear opposite lane");
            }
        }
        auto north = makeMapTrafficActor(makeOppositeLaneRoute(false, 0.0),
                                         "narrow-north.ovh", 4.0, 0.0, false);
        auto south = makeMapTrafficActor(makeOppositeLaneRoute(true, 0.0),
                                         "narrow-south.ovh", 0.0, 0.0, false);
        north.lateralOffsetMeters = south.lateralOffsetMeters = 0.8;
        north.distanceMeters = 30.0;
        north.speedMetersPerSecond = 4.0;
        south.distanceMeters = 65.0;
        for (int step = 0; step < 100; ++step) {
            advanceMapTrafficDriving({&north, &south}, {}, 0.05, step * 0.05);
            const auto northPose = sampleMapTrafficActorPose(north, north.distanceMeters);
            const auto southPose = sampleMapTrafficActorPose(south, south.distanceMeters);
            require(northPose && southPose &&
                        mapTrafficHasClearance({*northPose, north.lengthMeters, north.widthMeters},
                                               {{*southPose, south.lengthMeters, south.widthMeters}},
                                               0.0),
                    "overlapping opposing lanes retain physical clearance");
        }
        require(north.distanceMeters < 40.0 && north.speedMetersPerSecond < 0.05,
                "overlapping opposing lanes remain exclusive");
    }
}

void verifyLowSpeedFollowingStop() {
    using namespace openbus::map;
    MapTrafficRouteSegment segment;
    segment.spline.placement = makeSpline(99200, 0, 0, 0.0);
    segment.spline.placement.localX = 0.0;
    segment.spline.placement.elevation = 0.0;
    segment.spline.placement.length = 100.0;
    MapTrafficRoute route;
    route.segments = {segment};
    route.cumulativeEndDistances = {100.0};
    route.totalLength = 100.0;
    auto leader = makeMapTrafficActor(route, "stopped-leader.ovh", 0.0, 0.0, false);
    auto follower = makeMapTrafficActor(route, "slow-follower.ovh", 8.0, 0.0, false);
    leader.distanceMeters = 50.0;
    follower.distanceMeters = 50.0 - 4.5 - 2.7;
    follower.speedMetersPerSecond = 0.5;
    for (int step = 0; step < 60; ++step) {
        const double previousSpeed = follower.speedMetersPerSecond;
        advanceMapTrafficDriving({&follower, &leader}, {}, 0.05, step * 0.05);
        const double gap = leader.distanceMeters - follower.distanceMeters -
                           (leader.lengthMeters + follower.lengthMeters) * 0.5;
        require(gap >= 2.0, "low-speed following maintains the standstill gap");
        require(follower.speedMetersPerSecond + 0.15 + 1.0e-8 >= previousSpeed,
                "low-speed settling respects maximum deceleration");
    }
    require(follower.speedMetersPerSecond < 0.05,
            "a vehicle below 2 km/h settles promptly behind a stopped leader");
    leader.cruiseSpeedMetersPerSecond = 0.5;
    leader.speedMetersPerSecond = 0.5;
    follower.distanceMeters = leader.distanceMeters - 4.5 - 2.7;
    follower.speedMetersPerSecond = 0.5;
    const double movingFollowerStart = follower.distanceMeters;
    for (int step = 0; step < 60; ++step) {
        advanceMapTrafficDriving({&follower, &leader}, {}, 0.05, 3.0 + step * 0.05);
    }
    require(follower.distanceMeters > movingFollowerStart + 0.9 &&
                follower.speedMetersPerSecond > 0.3,
            "a vehicle continues following a slowly moving leader");

    auto approaching = makeMapTrafficActor(makeOppositeLaneRoute(false, 0.0),
                                            "slow-junction.ovh", 0.5, 0.0, false);
    auto opposing = makeMapTrafficActor(makeOppositeLaneRoute(true, 0.0),
                                         "junction-blocker.ovh", 0.0, 0.0, false);
    approaching.distanceMeters = 36.0;
    approaching.speedMetersPerSecond = 0.5;
    opposing.distanceMeters = 65.0;
    for (int step = 0; step < 60; ++step) {
        const double previousSpeed = approaching.speedMetersPerSecond;
        advanceMapTrafficDriving({&approaching, &opposing}, {}, 0.05, step * 0.05);
        require(approaching.distanceMeters <= 37.25 + 1.0e-8,
                "low-speed junction traffic stops before the shared corridor");
        require(approaching.speedMetersPerSecond + 0.15 + 1.0e-8 >= previousSpeed,
                "low-speed junction settling respects maximum deceleration");
    }
    if (approaching.speedMetersPerSecond >= 0.05) {
        throw std::runtime_error(
            "a vehicle below 2 km/h takes too long to settle at a junction: speed=" +
            std::to_string(approaching.speedMetersPerSecond) + " distance=" +
            std::to_string(approaching.distanceMeters));
    }
    const double stoppedDistance = approaching.distanceMeters;
    for (int step = 0; step < 60; ++step) {
        advanceMapTrafficDriving({&approaching}, {}, 0.05, 3.0 + step * 0.05);
    }
    require(approaching.distanceMeters > stoppedDistance + 1.0 &&
                approaching.speedMetersPerSecond > 0.4,
            "a vehicle resumes after its junction blocker clears");
}

std::vector<openbus::map::MapTrafficActor> makeJunctionGridActors() {
    using namespace openbus::map;
    constexpr double pi = std::numbers::pi;
    constexpr double junctionHalfLength = 6.0;
    constexpr double laneOffset = 1.75;
    constexpr std::array<double, 3> crossings = {0.0, 80.0, 160.0};
    int nextSplineId = 50000;
    const auto laneRoute = [&](double startX, double startY, double headingDegrees) {
        const double headingRadians = headingDegrees * pi / 180.0;
        const double directionX = std::sin(headingRadians);
        const double directionY = std::cos(headingRadians);
        MapTrafficRoute route;
        const auto addSpline = [&](double from, double to) {
            for (double pieceStart = from; pieceStart < to - 1.0e-9;) {
                const double pieceEnd = std::min(to, pieceStart + 17.0);
                MapTrafficRouteSegment segment;
                segment.spline.placement = makeSpline(nextSplineId++, 0, 0, 0.0);
                segment.spline.placement.localX = startX + directionX * pieceStart;
                segment.spline.placement.localY = startY + directionY * pieceStart;
                segment.spline.placement.elevation = 0.0;
                segment.spline.placement.rotationDegrees = headingDegrees;
                segment.spline.placement.length = pieceEnd - pieceStart;
                route.segments.push_back(segment);
                route.totalLength += pieceEnd - pieceStart;
                route.cumulativeEndDistances.push_back(route.totalLength);
                pieceStart = pieceEnd;
            }
        };
        double along = 0.0;
        for (const double crossing : {40.0, 120.0, 200.0}) {
            addSpline(along, crossing - junctionHalfLength);
            MapTrafficRouteSegment junction;
            junction.spline.placement = makeSpline(nextSplineId++, 0, 0, 0.0);
            junction.spline.placement.length = junctionHalfLength * 2.0;
            const double from = crossing - junctionHalfLength;
            const double to = crossing + junctionHalfLength;
            junction.points = {{startX + directionX * from, startY + directionY * from, 0.0},
                               {startX + directionX * to, startY + directionY * to, 0.0}};
            route.segments.push_back(junction);
            route.totalLength += junctionHalfLength * 2.0;
            route.cumulativeEndDistances.push_back(route.totalLength);
            along = to;
        }
        addSpline(along, 240.0);
        return route;
    };
    std::vector<MapTrafficRoute> lanes;
    for (const double crossing : crossings) {
        lanes.push_back(laneRoute(-40.0, crossing - laneOffset, 90.0));
        lanes.push_back(laneRoute(200.0, crossing + laneOffset, 270.0));
        lanes.push_back(laneRoute(crossing + laneOffset, -40.0, 0.0));
        lanes.push_back(laneRoute(crossing - laneOffset, 200.0, 180.0));
    }
    std::vector<MapTrafficActor> actors;
    actors.reserve(lanes.size() * 6);
    for (std::size_t lane = 0; lane < lanes.size(); ++lane) {
        for (int slot = 0; slot < 6; ++slot) {
            MapTrafficActor actor;
            actor.modelPath = "grid.ovh";
            actor.route = lanes[lane];
            actor.distanceMeters = 5.0 + slot * 18.0 + static_cast<double>(lane % 4) * 3.0;
            actor.speedMetersPerSecond = 6.0;
            actor.cruiseSpeedMetersPerSecond = 10.0 + static_cast<double>((lane + slot) % 3);
            actors.push_back(std::move(actor));
        }
    }
    return actors;
}

void verifyJunctionSubstepEquivalence() {
    using namespace openbus::map;
    auto combinedActors = makeJunctionGridActors();
    auto separateActors = combinedActors;
    std::vector<MapTrafficActor*> combined;
    std::vector<MapTrafficActor*> separate;
    for (std::size_t index = 0; index < combinedActors.size(); ++index) {
        combined.push_back(&combinedActors[index]);
        separate.push_back(&separateActors[index]);
    }
    const auto blockerIndex = [](const std::vector<MapTrafficActor>& actors,
                                 const MapTrafficActor* blocker) {
        for (std::size_t index = 0; index < actors.size(); ++index) {
            if (&actors[index] == blocker) {
                return index;
            }
        }
        return actors.size();
    };
    for (int update = 0; update < 8; ++update) {
        const double startTime = update * 0.2;
        advanceMapTrafficDriving(combined, {}, 0.2, startTime);
        for (int step = 0; step < 4; ++step) {
            advanceMapTrafficDriving(separate, {}, 0.05, startTime + step * 0.05);
        }
        for (std::size_t index = 0; index < combinedActors.size(); ++index) {
            const auto& actual = combinedActors[index];
            const auto& expected = separateActors[index];
            require(std::abs(actual.distanceMeters - expected.distanceMeters) < 1.0e-8 &&
                        std::abs(actual.speedMetersPerSecond - expected.speedMetersPerSecond) <
                            1.0e-8 &&
                        std::abs(actual.targetSpeedMetersPerSecond -
                                 expected.targetSpeedMetersPerSecond) < 1.0e-8 &&
                        actual.blockReason == expected.blockReason &&
                        blockerIndex(combinedActors, actual.blockingActor) ==
                            blockerIndex(separateActors, expected.blockingActor) &&
                        actual.junctionClaimEndMeters.has_value() ==
                            expected.junctionClaimEndMeters.has_value() &&
                        (!actual.junctionClaimEndMeters ||
                         std::abs(*actual.junctionClaimEndMeters -
                                  *expected.junctionClaimEndMeters) < 1.0e-8),
                    "combined junction substeps preserve movement, priorities, and claims");
        }
    }
}

void verifyRealisticTrafficBehavior() {
    using namespace openbus::map;
    constexpr double frameSeconds = 1.0 / 60.0;
    constexpr double carLengthMeters = 4.5;

    MapTrafficRoute laneRoute;
    for (int piece = 0; piece < 200; ++piece) {
        MapTrafficRouteSegment segment{{makeSpline(70000 + piece, 0, 0, piece * 10.0), 0, 0}};
        segment.spline.placement.localX = 0.0;
        segment.spline.placement.elevation = 0.0;
        laneRoute.segments.push_back(segment);
        laneRoute.totalLength += 10.0;
        laneRoute.cumulativeEndDistances.push_back(laneRoute.totalLength);
    }
    struct QueueResult {
        std::vector<double> cruiseGaps;
        std::vector<double> stoppedGaps;
        std::vector<double> stoppedSpeeds;
        double minimumGap = 1.0e9;
    };
    // A leader cruises at leaderCruise with five cars behind it, then stops.
    const auto runQueue = [&](double leaderCruise) {
        std::vector<MapTrafficActor> actors;
        for (int car = 0; car < 6; ++car) {
            MapTrafficActor actor;
            actor.modelPath = "queue.ovh";
            actor.route = laneRoute;
            actor.distanceMeters = 150.0 - car * 25.0;
            actor.cruiseSpeedMetersPerSecond = car == 0 ? leaderCruise : 13.0;
            actor.speedMetersPerSecond = actor.cruiseSpeedMetersPerSecond;
            actors.push_back(actor);
        }
        std::vector<MapTrafficActor*> pointers;
        for (MapTrafficActor& actor : actors) {
            pointers.push_back(&actor);
        }
        const auto gaps = [&] {
            std::vector<double> result;
            for (std::size_t car = 1; car < actors.size(); ++car) {
                result.push_back(actors[car - 1].distanceMeters - actors[car].distanceMeters -
                                 carLengthMeters);
            }
            return result;
        };
        QueueResult result;
        for (int update = 0; update < 60 * 70; ++update) {
            if (update == 60 * 25) {
                result.cruiseGaps = gaps();
                actors[0].cruiseSpeedMetersPerSecond = 0.0;
            }
            advanceMapTrafficDriving(pointers, {}, frameSeconds, update * frameSeconds);
            if (update > 60 * 5) {
                for (const double gap : gaps()) {
                    result.minimumGap = std::min(result.minimumGap, gap);
                }
            }
        }
        result.stoppedGaps = gaps();
        for (std::size_t car = 1; car < actors.size(); ++car) {
            result.stoppedSpeeds.push_back(actors[car].speedMetersPerSecond);
        }
        return result;
    };

    const QueueResult crawling = runQueue(2.0);
    require(crawling.cruiseGaps.front() > 2.8 && crawling.cruiseGaps.front() < 4.0,
            "traffic following a 2 m/s leader closes up to a short urban gap");
    const QueueResult fast = runQueue(13.0);
    require(fast.cruiseGaps.front() > 18.0 && fast.cruiseGaps.front() < 23.0,
            "traffic following a 13 m/s leader keeps a time-headway gap");
    require(fast.minimumGap > 2.0, "a braking queue never closes inside the standstill gap");
    for (std::size_t car = 0; car < fast.stoppedGaps.size(); ++car) {
        require(fast.stoppedGaps[car] > 2.0 && fast.stoppedGaps[car] < 2.4 &&
                    fast.stoppedSpeeds[car] < 0.01,
                "a stopped queue settles bumper to bumper at the standstill gap");
    }

    // Equal authored priority: a car waiting at the line to turn left across oncoming traffic
    // must let a 12 m/s straight-through car pass instead of forcing it to brake.
    int nextId = 80000;
    const auto spline = [&](double x, double y, double heading, double length) {
        MapTrafficRouteSegment segment{{makeSpline(nextId++, 0, 0, y), 0, 0}};
        segment.spline.placement.localX = x;
        segment.spline.placement.elevation = 0.0;
        segment.spline.placement.rotationDegrees = heading;
        segment.spline.placement.length = length;
        return segment;
    };
    const auto routeOf = [](std::vector<MapTrafficRouteSegment> segments,
                            const std::vector<double>& lengths) {
        MapTrafficRoute route;
        route.segments = std::move(segments);
        for (const double length : lengths) {
            route.totalLength += length;
            route.cumulativeEndDistances.push_back(route.totalLength);
        }
        return route;
    };
    MapTrafficRouteSegment straightJunction;
    straightJunction.points = {{1.75, -6.0, 0.0}, {1.75, 6.0, 0.0}};
    const MapTrafficRoute straightRoute =
        routeOf({spline(1.75, -60.0, 0.0, 54.0), straightJunction, spline(1.75, 6.0, 0.0, 54.0)},
                {54.0, 12.0, 54.0});
    MapTrafficRouteSegment turnJunction;
    constexpr double turnRadius = 7.75;
    for (int step = 0; step <= 12; ++step) {
        const double angle = std::numbers::pi * (1.0 + 0.5 * step / 12.0);
        turnJunction.points.push_back(
            {6.0 + turnRadius * std::cos(angle), 6.0 + turnRadius * std::sin(angle), 0.0});
    }
    const MapTrafficRoute turnRoute =
        routeOf({spline(-1.75, 60.0, 180.0, 54.0), turnJunction, spline(6.0, -1.75, 90.0, 54.0)},
                {54.0, turnRadius * std::numbers::pi * 0.5, 54.0});
    for (const auto& [straightStart, turnerStart, turnerSpeed] :
         {std::tuple<double, double, double>{4.0, 51.0, 0.0},
          {14.0, 51.0, 0.0},
          {24.0, 51.0, 0.0},
          {15.0, 35.0, 9.0},
          {20.0, 38.0, 9.0}}) {
        MapTrafficActor straight;
        straight.modelPath = "straight.ovh";
        straight.route = straightRoute;
        straight.distanceMeters = straightStart;
        straight.speedMetersPerSecond = 12.0;
        straight.cruiseSpeedMetersPerSecond = 12.0;
        MapTrafficActor turner;
        turner.modelPath = "turner.ovh";
        turner.route = turnRoute;
        turner.distanceMeters = turnerStart;
        turner.speedMetersPerSecond = turnerSpeed;
        turner.cruiseSpeedMetersPerSecond = 10.0;
        double straightEnter = -1.0;
        double turnerEnter = -1.0;
        double straightMinimumSpeed = 1.0e9;
        for (int update = 0; update < 60 * 12; ++update) {
            advanceMapTrafficDriving({&straight, &turner}, {}, frameSeconds, update * frameSeconds);
            straightMinimumSpeed = std::min(straightMinimumSpeed, straight.speedMetersPerSecond);
            if (straightEnter < 0.0 && straight.distanceMeters > 54.0) {
                straightEnter = update * frameSeconds;
            }
            if (turnerEnter < 0.0 && turner.distanceMeters > 54.0) {
                turnerEnter = update * frameSeconds;
            }
        }
        require(straightMinimumSpeed > 11.9,
                "straight-through traffic keeps its speed past a car turning across it");
        require(straightEnter >= 0.0 && turnerEnter > straightEnter,
                "a turning car waits for oncoming straight-through traffic before turning");
    }

    MapTrafficRouteSegment rightTurnJunction;
    for (int step = 0; step <= 12; ++step) {
        const double angle =
            std::numbers::pi - std::numbers::pi * 0.5 * static_cast<double>(step) / 12.0;
        rightTurnJunction.points.push_back(
            {9.5 + turnRadius * std::cos(angle), 6.0 + turnRadius * std::sin(angle), 0.0});
    }
    const MapTrafficRoute rightTurnRoute =
        routeOf({spline(1.75, -60.0, 0.0, 66.0), rightTurnJunction, spline(9.5, 13.75, 90.0, 60.0)},
                {66.0, turnRadius * std::numbers::pi * 0.5, 60.0});
    MapTrafficRouteSegment crossingJunction;
    crossingJunction.points = {{-6.0, 10.0, 0.0}, {6.0, 10.0, 0.0}};
    const MapTrafficRoute crossingRoute =
        routeOf({spline(-60.0, 10.0, 90.0, 54.0), crossingJunction, spline(6.0, 10.0, 90.0, 60.0)},
                {54.0, 12.0, 60.0});
    MapTrafficActor rightTurner;
    rightTurner.modelPath = "right-turn.ovh";
    rightTurner.route = rightTurnRoute;
    rightTurner.distanceMeters = 55.0;
    rightTurner.speedMetersPerSecond = 10.0;
    rightTurner.cruiseSpeedMetersPerSecond = 10.0;
    MapTrafficActor crossing;
    crossing.modelPath = "crossing.ovh";
    crossing.route = crossingRoute;
    crossing.distanceMeters = 60.0;
    crossing.speedMetersPerSecond = 8.0;
    crossing.cruiseSpeedMetersPerSecond = 8.0;
    double minimumRightTurnSpeed = std::numeric_limits<double>::infinity();
    bool yieldedToPassingTraffic = false;
    double maximumTurnerDistanceWhileYielding = 0.0;
    int yieldStateChanges = 0;
    bool previousYieldState = false;
    int crossingClearUpdate = -1;
    int rightTurnEntryUpdate = -1;
    int rightTurnExitUpdate = -1;
    double recoveredRightTurnSpeed = 0.0;
    const double rightTurnStopLine = 66.0 - rightTurner.lengthMeters * 0.5 - 0.5;
    constexpr double crossingConflictClearDistance = 68.0;
    constexpr double rightTurnEnd = 66.0 + turnRadius * std::numbers::pi * 0.5;
    for (int update = 0; update < 60 * 20; ++update) {
        advanceMapTrafficDriving({&rightTurner, &crossing}, {}, frameSeconds,
                                 update * frameSeconds);
        if (rightTurner.blockReason == MapTrafficBlockReason::JunctionTraffic) {
            yieldedToPassingTraffic = true;
        }
        const bool currentlyYielding =
            rightTurner.blockReason == MapTrafficBlockReason::JunctionTraffic;
        if (currentlyYielding) {
            maximumTurnerDistanceWhileYielding =
                std::max(maximumTurnerDistanceWhileYielding, rightTurner.distanceMeters);
        }
        if (currentlyYielding != previousYieldState) {
            ++yieldStateChanges;
        }
        previousYieldState = currentlyYielding;
        if (rightTurnEntryUpdate < 0 && rightTurner.distanceMeters >= 66.0) {
            rightTurnEntryUpdate = update;
        }
        if (rightTurner.distanceMeters >= 66.0 && rightTurner.distanceMeters <= rightTurnEnd) {
            minimumRightTurnSpeed =
                std::min(minimumRightTurnSpeed, rightTurner.speedMetersPerSecond);
        }
        if (crossingClearUpdate < 0 && crossing.distanceMeters > crossingConflictClearDistance) {
            crossingClearUpdate = update;
        }
        if (rightTurnExitUpdate < 0 && rightTurner.distanceMeters > rightTurnEnd) {
            rightTurnExitUpdate = update;
        } else if (rightTurnExitUpdate >= 0 && update == rightTurnExitUpdate + 180) {
            recoveredRightTurnSpeed = rightTurner.speedMetersPerSecond;
            break;
        }
    }
    require(yieldedToPassingTraffic && crossingClearUpdate >= 0,
            "a right turn yields to a passing vehicle and proceeds after it clears");
    require(maximumTurnerDistanceWhileYielding <= rightTurnStopLine - 3.5 &&
                rightTurnEntryUpdate > crossingClearUpdate,
            "a yielding right turn stays clear of the crossing path until passing traffic clears");
    require(yieldStateChanges <= 2,
            "a yielding vehicle does not repeatedly toggle between blocked and moving");
    require(minimumRightTurnSpeed > 3.5,
            "a right turn does not crawl through the junction after yielding");
    require(rightTurnExitUpdate >= 0 && recoveredRightTurnSpeed > 9.4,
            "a right-turning vehicle accelerates back to cruise speed after the junction clears");
}

} // namespace openbus::traffic_probe
