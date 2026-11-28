#include "MapTrafficRuntimeProbeSupport.h"

namespace openbus::traffic_probe {

void verifyTrafficRules() {
    using namespace openbus::map;
    const MapTrafficPathRules unrestrictedRoad;
    require(mapTrafficPathAllowsVehicle(unrestrictedRoad, {0, std::nullopt, false}) &&
                mapTrafficPathAllowsVehicle(unrestrictedRoad, {1, std::nullopt, false}) &&
                mapTrafficPathAllowsVehicle(unrestrictedRoad, {3, std::nullopt, false}),
            "unmarked road paths admit cars, commercial vehicles and trucks by default");
    MapTrafficPathRules noTrafficPriorityRoad;
    noTrafficPriorityRoad.priority = 0.0;
    require(!mapTrafficPathAllowsVehicle(noTrafficPriorityRoad, {0, 0, false, 0}) &&
                !mapTrafficPathAllowsVehicle(noTrafficPriorityRoad, {2, std::nullopt, true}),
            "priority-zero paths exclude unscheduled and scheduled traffic");
    MapTrafficPathRules groupPriorityRoad;
    groupPriorityRoad.groups = {{0, std::nullopt, std::nullopt, 0.0},
                                {1, std::nullopt, std::nullopt, 0.0}};
    require(!mapTrafficPathAllowsVehicle(groupPriorityRoad, {0, 0, false, 0}) &&
                !mapTrafficPathAllowsVehicle(groupPriorityRoad, {0, 1, false, 1}) &&
                !mapTrafficPathAllowsVehicle(groupPriorityRoad, {2, std::nullopt, true}),
            "group priority zero excludes that group and paths closed to all scheduled traffic");
    groupPriorityRoad.groups[1].priority = 64.0;
    require(mapTrafficPathAllowsVehicle(groupPriorityRoad, {0, 1, false, 1}) &&
                mapTrafficPathAllowsVehicle(groupPriorityRoad, {2, std::nullopt, true}),
            "positive group priority keeps eligible traffic paths available");
    MapTrafficPathRules truckRestrictedRoad;
    truckRestrictedRoad.trucksAllowed = false;
    require(!mapTrafficPathAllowsVehicle(truckRestrictedRoad, {3, std::nullopt, false}),
            "an explicit truck restriction still excludes trucks");

    const std::vector<MapTileRule> authoredRules = {
        {false, {"0", "speedlimit", "36", "0"}},
        {false, {"0", "trafficdensity", "0.5", "0"}},
        {false, {"0", "trafficdensity", "0.1", "1"}},
        {false, {"0", "trafficdensity", "0", "1"}},
        {false, {"0", "priority", "192", "0"}},
        {false, {"0", "no_cars", "1", "0"}},
        {false, {"0", "bus", "1", "0"}},
        {false, {"0", "trucks", "1", "0"}},
        {false, {"0", "overtaking_prohib", "1", "0"}},
        {false, {"0", "no_unsched_traffic", "1", "3"}},
        {false, {"0", "trafficdensity", "0.25", "7"}},
        {false, {"1", "speedlimit", "not-a-number", "0"}},
    };
    const MapTrafficPathRules rules = mapTrafficRulesForPath(authoredRules, 0);
    require(mapTrafficPathSpeedLimitForVehicle(rules, {0, 1, false, 0}) == 36.0 &&
                mapTrafficPathPriorityForVehicle(rules, {0, 1, false, 0}) == 192.0 &&
                mapTrafficPathSpeedLimitForVehicle(rules, {0, 0, false, 1}) == 36.0 &&
                mapTrafficPathPriorityForVehicle(rules, {0, 0, false, 1}) == 192.0,
            "group rules use the traffic-rule index, with missing properties falling back to group "
            "zero");
    const MapTrafficPathRules groupZeroFallbackRules =
        mapTrafficRulesForPath({{false, {"0", "speedlimit", "36", "0"}},
                                {false, {"0", "trafficdensity", "0.5", "0"}},
                                {false, {"0", "priority", "192", "0"}},
                                {false, {"0", "no_cars", "1", "0"}},
                                {false, {"0", "no_unsched_traffic", "1", "0"}},
                                {false, {"0", "bus", "1", "0"}},
                                {false, {"0", "trucks", "1", "0"}},
                                {false, {"0", "trafficdensity", "0.25", "4"}},
                                {false, {"0", "no_cars", "0", "4"}},
                                {false, {"0", "no_unsched_traffic", "0", "4"}}},
                               0);
    require(
        mapTrafficPathSpeedLimitForVehicle(groupZeroFallbackRules, {0, 0, false, 4}) == 36.0 &&
            mapTrafficPathPriorityForVehicle(groupZeroFallbackRules, {0, 0, false, 4}) == 192.0 &&
            mapTrafficPathDensityForVehicle(groupZeroFallbackRules, {0, 0, false, 4}) == 0.25 &&
            mapTrafficPathAllowsVehicle(groupZeroFallbackRules, {0, 0, false, 4}) &&
            mapTrafficPathSpeedLimitForVehicle(groupZeroFallbackRules, {0, 0, false, 5}) == 36.0 &&
            mapTrafficPathPriorityForVehicle(groupZeroFallbackRules, {0, 0, false, 5}) == 192.0 &&
            mapTrafficPathDensityForVehicle(groupZeroFallbackRules, {0, 0, false, 5}) == 0.0 &&
            !mapTrafficPathAllowsVehicle(groupZeroFallbackRules, {0, 0, false, 5}),
        "groups inherit group-zero path properties unless their own rule overrides that property, "
        "including explicit zeros and prohibitions");
    const MapTrafficPathRules groupZeroAccessRules =
        mapTrafficRulesForPath({{false, {"0", "no_cars", "1", "0"}},
                                {false, {"0", "no_cars", "0", "4"}},
                                {false, {"0", "bus", "1", "0"}},
                                {false, {"0", "trucks", "1", "0"}}},
                               0);
    require(mapTrafficPathAllowsVehicle(groupZeroAccessRules, {0, 0, false, 4}) &&
                !mapTrafficPathAllowsVehicle(groupZeroAccessRules, {0, 0, false, 5}) &&
                mapTrafficPathAllowsVehicle(groupZeroAccessRules, {1, 0, false, 5}) &&
                mapTrafficPathAllowsVehicle(groupZeroAccessRules, {3, 0, false, 5}),
            "access restrictions and permissions inherit group-zero rules while explicit group "
            "rules win");
    const MapTrafficPathRules zeroDensityRules = mapTrafficRulesForPath(
        {{false, {"0", "trafficdensity", "0", "0"}}, {false, {"0", "trafficdensity", "0", "1"}}},
        0);
    require(!mapTrafficPathAllowsVehicle(zeroDensityRules, {0, 0, false, 0}) &&
                !mapTrafficPathAllowsVehicle(zeroDensityRules, {0, 1, false, 1}) &&
                !mapTrafficPathAllowsVehicle(zeroDensityRules, {2, std::nullopt, true}),
            "zero density for every traffic group excludes scheduled and unscheduled vehicles");
    const MapTrafficPathRules groupSpecificZeroDensity = mapTrafficRulesForPath(
        {{false, {"0", "trafficdensity", "0", "0"}}, {false, {"0", "trafficdensity", "0.5", "1"}}},
        0);
    require(!mapTrafficPathAllowsVehicle(groupSpecificZeroDensity, {0, 0, false, 0}) &&
                mapTrafficPathAllowsVehicle(groupSpecificZeroDensity, {0, 1, false, 1}) &&
                mapTrafficPathAllowsVehicle(groupSpecificZeroDensity, {2, std::nullopt, true}),
            "group-specific zero density blocks its group without closing positive-density routes");
    const MapTrafficPathRules singleGroupDensityRule =
        mapTrafficRulesForPath({{false, {"0", "trafficdensity", "0", "0"}}}, 0);
    require(!mapTrafficPathAllowsVehicle(singleGroupDensityRule, {2, std::nullopt, true}),
            "scheduled buses are excluded when all configured density rules are zero");
    MapTrafficLaneNetwork zeroDensityLaneNetwork;
    MapTrafficRouteSegment zeroDensityLane;
    zeroDensityLane.spline.placement = makeSpline(1200, 0, 1201, 0.0);
    zeroDensityLane.pathRules = zeroDensityRules;
    zeroDensityLaneNetwork.addSegment(std::move(zeroDensityLane));
    MapTrafficRouteSegment densityContinuationLane;
    densityContinuationLane.spline.placement = makeSpline(1201, 1200, 0, 10.0);
    zeroDensityLaneNetwork.addSegment(std::move(densityContinuationLane));
    zeroDensityLaneNetwork.finalize();
    require(!zeroDensityLaneNetwork.selectSpawnLane({0, 0, false, 0}, 1) &&
                !zeroDensityLaneNetwork.selectSpawnLane({2, std::nullopt, true}, 2) &&
                !zeroDensityLaneNetwork.buildRoute(1200, 0, 0, 0.0, {0, 0, false, 0}) &&
                !zeroDensityLaneNetwork.buildRoute(1200, 0, 0, 0.0, {2, std::nullopt, true}),
            "zero-density lanes are neither spawn points nor traversable route segments");
    require(rules.groups.size() == 4 && rules.groups[0].carsProhibited == true &&
                rules.groups[0].busesAllowed == true && rules.groups[0].trucksAllowed == true &&
                rules.groups[0].overtakingProhibited == true && rules.groups[2].groupIndex == 3 &&
                rules.groups[2].unscheduledTrafficProhibited == true &&
                rules.groups[3].groupIndex == 7,
            "access, overtaking and no-unscheduled-traffic rules decode as group overrides");
    requireNear(mapTrafficPathDensityForVehicle(rules, {0, 1, false, 0}), 0.5,
                "traffic density resolves for its matching vehicle group");
    requireNear(mapTrafficPathDensityForVehicle(rules, {0, 0, false, 1}), 0.0,
                "the last matching group density rule takes effect");
    requireNear(mapTrafficPathDensityForVehicle(rules, {0, 0, false, 3}), 0.0,
                "no_unsched_traffic removes the matching group's effective path density");
    requireNear(mapTrafficPathDensityForVehicle(rules, {0, 0, false, 7}), 0.25,
                "traffic rule groups above three parse and match without truncation");
    MapTrafficRoute spawnSpeedRoute;
    MapTrafficRouteSegment spawnSpeedSegment;
    spawnSpeedSegment.points = {{0.0, 0.0, 0.0}, {0.0, 100.0, 0.0}};
    spawnSpeedRoute.segments.push_back(std::move(spawnSpeedSegment));
    spawnSpeedRoute.cumulativeEndDistances = {100.0};
    spawnSpeedRoute.totalLength = 100.0;
    auto spawnSpeedActor =
        makeMapTrafficActor(std::move(spawnSpeedRoute), "car.ovh", 12.0, 0.0, false);
    spawnSpeedActor.vehicleType = 0;
    spawnSpeedActor.trafficRuleGroupIndex = 0;
    spawnSpeedActor.route.segments.front().pathRules.speedLimitKmh = 30.0;
    requireNear(mapTrafficSpawnSpeedMetersPerSecond(spawnSpeedActor, 0.0), 30.0 / 3.6,
                "traffic actors spawn at the posted speed limit when it is below cruise speed");
    spawnSpeedActor.route.segments.front().pathRules.speedLimitKmh = 60.0;
    requireNear(mapTrafficSpawnSpeedMetersPerSecond(spawnSpeedActor, 0.0), 12.0,
                "traffic spawn speed never exceeds the configured cruise speed");
    spawnSpeedActor.route.segments.front().pathRules.speedLimitKmh.reset();
    requireNear(mapTrafficSpawnSpeedMetersPerSecond(spawnSpeedActor, 0.0), 12.0,
                "traffic without a posted limit uses its configured cruise speed");
    require(mapTrafficPathAllowsVehicle(rules, {1, 1, false, 0}) &&
                mapTrafficPathAllowsVehicle(rules, {2, 1, false, 0}) &&
                mapTrafficPathAllowsVehicle(rules, {3, 1, false, 0}) &&
                !mapTrafficPathAllowsVehicle(rules, {0, 1, false, 0}) &&
                !mapTrafficPathAllowsVehicle(rules, {3, 0, false, 1}) &&
                !mapTrafficPathAllowsVehicle(rules, {0, 1, false, 2}) &&
                !mapTrafficPathAllowsVehicle(rules, {0, 0, false, 3}) &&
                mapTrafficPathAllowsVehicle(rules, {2, std::nullopt, true}),
            "path rules enforce unscheduled access and density while preserving scheduled buses");
    const MapTrafficPathRules scheduledBusRestrictedRoad =
        mapTrafficRulesForPath({{false, {"0", "bus", "0", "0"}},
                                {false, {"0", "trafficdensity", "0", "0"}},
                                {false, {"0", "no_unsched_traffic", "1", "0"}}},
                               0);
    require(!mapTrafficPathAllowsVehicle(scheduledBusRestrictedRoad, {2, std::nullopt, true}),
            "scheduled buses respect explicit bus access restrictions");
    const MapTrafficPathRules scheduledBusAllowedRoad =
        mapTrafficRulesForPath({{false, {"0", "bus", "1", "0"}},
                                {false, {"0", "trafficdensity", "0", "0"}},
                                {false, {"0", "no_unsched_traffic", "1", "0"}}},
                               0);
    require(!mapTrafficPathAllowsVehicle(scheduledBusAllowedRoad, {2, std::nullopt, true}),
            "an explicit bus allowance cannot override a path with zero traffic density");
    const MapTrafficPathRules afterKill =
        mapTrafficRulesForPath({{false, {"0", "no_cars", "1", "0"}},
                                {true, {"0", "no_cars", "1", "0"}},
                                {false, {"0", "trafficdensity", "0", "1"}},
                                {true, {"0", "trafficdensity", "0", "1"}},
                                {false, {"0", "no_unsched_traffic", "1", "2"}},
                                {true, {"0", "no_unsched_traffic", "1", "2"}}},
                               0);
    require(!afterKill.groups[0].carsProhibited.has_value() &&
                mapTrafficPathDensityForVehicle(afterKill, {0, 0, false, 1}) == 1.0 &&
                !afterKill.groups[1].unscheduledTrafficProhibited.has_value() &&
                mapTrafficPathAllowsVehicle(afterKill, {0, 0, false, 2}),
            "kill rules remove their matching path restrictions and group density override");

    bool malformedRuleRejected = false;
    try {
        static_cast<void>(mapTrafficRulesForPath(
            std::vector<MapTileRule>{{false, {"0", "speedlimit", "fast", "0"}}}, 0));
    } catch (const std::invalid_argument&) {
        malformedRuleRejected = true;
    }
    require(malformedRuleRejected,
            "malformed values for recognized map traffic rules fail explicitly");
    bool malformedPathRejected = false;
    try {
        static_cast<void>(mapTrafficRulesForPath(
            std::vector<MapTileRule>{{false, {"path", "speedlimit", "30", "0"}}}, 0));
    } catch (const std::invalid_argument&) {
        malformedPathRejected = true;
    }
    require(malformedPathRejected, "malformed path indices fail explicitly");
    bool negativeVehicleGroupRejected = false;
    try {
        static_cast<void>(mapTrafficRulesForPath(
            std::vector<MapTileRule>{{false, {"0", "trafficdensity", "1", "-1"}}}, 0));
    } catch (const std::invalid_argument&) {
        negativeVehicleGroupRejected = true;
    }
    require(negativeVehicleGroupRejected, "negative traffic rule vehicle groups are rejected");

    MapTrafficRouteSegment restrictedSegment;
    restrictedSegment.spline = {makeSpline(1300, 0, 0, 0.0), 0, 0};
    restrictedSegment.pathRules = rules;
    MapTrafficLaneNetwork restrictedNetwork;
    restrictedNetwork.addSegment(restrictedSegment);
    restrictedNetwork.finalize();
    require(
        !restrictedNetwork.buildRoute(1300, 0, 0, 0.0, {0, 1, false, 0}) &&
            restrictedNetwork.buildRoute(1300, 0, 0, 0.0, {2, 1, false, 0}) &&
            !restrictedNetwork.buildRoute(1300, 0, 0, 0.0, {3, 1, false, 1}) &&
            !restrictedNetwork.buildRoute(1300, 0, 0, 0.0, {0, 1, false, 3}) &&
            restrictedNetwork.buildRoute(1300, 0, 0, 0.0, {2, std::nullopt, true}),
        "route construction rejects prohibited lanes and preserves allowed scheduled bus lanes");
    MapTrafficRouteSegment scheduledRestrictedSegment;
    scheduledRestrictedSegment.spline = {makeSpline(1301, 0, 0, 0.0), 0, 0};
    scheduledRestrictedSegment.pathRules = scheduledBusRestrictedRoad;
    MapTrafficLaneNetwork scheduledRestrictedNetwork;
    scheduledRestrictedNetwork.addSegment(scheduledRestrictedSegment);
    scheduledRestrictedNetwork.finalize();
    require(!scheduledRestrictedNetwork.buildRoute(1301, 0, 0, 0.0, {2, std::nullopt, true}),
            "route construction rejects scheduled buses on explicitly prohibited paths");

    const auto straightSegment = [](int id, double x, double y) {
        MapTrafficRouteSegment segment{{makeSpline(id, 0, 0, y), 0, 0}};
        segment.spline.placement.localX = x;
        segment.spline.placement.elevation = 0.0;
        segment.spline.placement.length = 10.0;
        return segment;
    };
    MapTrafficLaneNetwork densityNetwork;
    auto lowDensityEntry = straightSegment(1310, 0.0, 0.0);
    MapTrafficGroupRules lowDensityRules;
    lowDensityRules.groupIndex = 0;
    lowDensityRules.density = 0.1;
    lowDensityEntry.pathRules.groups.push_back(lowDensityRules);
    densityNetwork.addSegment(lowDensityEntry);
    densityNetwork.addSegment(straightSegment(1311, 0.0, 10.0));
    auto highDensityEntry = straightSegment(1312, 10.0, 0.0);
    MapTrafficGroupRules highDensityRules;
    highDensityRules.groupIndex = 0;
    highDensityRules.density = 1.0;
    highDensityEntry.pathRules.groups.push_back(highDensityRules);
    densityNetwork.addSegment(highDensityEntry);
    densityNetwork.addSegment(straightSegment(1313, 10.0, 10.0));
    auto closedEntry = straightSegment(1314, 20.0, 0.0);
    MapTrafficGroupRules closedRules;
    closedRules.groupIndex = 0;
    closedRules.density = 0.0;
    closedEntry.pathRules.groups.push_back(closedRules);
    densityNetwork.addSegment(closedEntry);
    densityNetwork.addSegment(straightSegment(1315, 20.0, 10.0));
    densityNetwork.finalize();
    std::size_t lowDensitySelections = 0;
    std::size_t highDensitySelections = 0;
    for (std::size_t seed = 1; seed <= 1000; ++seed) {
        const auto entry = densityNetwork.selectEntryLane({0, 7, false, 0}, seed);
        require(entry.has_value() && entry->splineId != 1314,
                "zero-density paths are excluded from unscheduled entry selection");
        if (entry->splineId == 1310) {
            ++lowDensitySelections;
        } else if (entry->splineId == 1312) {
            ++highDensitySelections;
        }
    }
    require(highDensitySelections > lowDensitySelections * 5,
            "positive path density scales the relative selection frequency for its AI group");
    require(!densityNetwork.buildRoute(1314, 0, 0, 0.0, {0, 7, false, 0}),
            "an unscheduled vehicle cannot start a route on a zero-density path");
    for (std::size_t seed = 1; seed <= 1000; ++seed) {
        const auto spawn = densityNetwork.selectSpawnLane({0, 7, false, 0}, seed);
        require(spawn.has_value() && spawn->splineId != 1314,
                "zero-density paths are excluded from unscheduled spawn selection");
        require(densityNetwork.selectSpawnLaneInTiles({0, 7, false, 0}, seed, {{0, 0}}) == spawn,
                "local spawn lane selection retains weighted vehicle-specific path rules");
    }

    MapTrafficLaneNetwork zeroDensityContinuation;
    zeroDensityContinuation.addSegment(straightSegment(1320, 0.0, 0.0));
    auto zeroDensityPath = straightSegment(1321, 0.0, 10.0);
    MapTrafficGroupRules zeroDensityPathRules;
    zeroDensityPathRules.groupIndex = 0;
    zeroDensityPathRules.density = 0.0;
    zeroDensityPath.pathRules.groups.push_back(zeroDensityPathRules);
    zeroDensityContinuation.addSegment(zeroDensityPath);
    zeroDensityContinuation.finalize();
    const auto routeBeforeZeroDensityPath =
        zeroDensityContinuation.buildRoute(1320, 0, 0, 0.0, {0, 7, false, 0});
    require(!routeBeforeZeroDensityPath,
            "an unscheduled route with only a zero-density continuation cannot be built");

    MapTrafficRouteSegment speedSegment;
    speedSegment.spline = {makeSpline(1301, 0, 0, 0.0), 0, 0};
    speedSegment.spline.placement.length = 100.0;
    MapTrafficGroupRules speedRules;
    speedRules.groupIndex = 0;
    speedRules.speedLimitKmh = 18.0;
    speedSegment.pathRules.groups.push_back(speedRules);
    MapTrafficRoute speedRoute;
    speedRoute.segments = {speedSegment};
    speedRoute.totalLength = 100.0;
    speedRoute.cumulativeEndDistances = {100.0};
    MapTrafficActor speedCapped =
        makeMapTrafficActor(std::move(speedRoute), "speed.ovh", 15.0, 0.0, false);
    speedCapped.speedMetersPerSecond = 0.0;
    speedCapped.unscheduledGroupIndex = 0;
    speedCapped.trafficRuleGroupIndex = 0;
    MapTrafficActor reducedSpeedCapped = speedCapped;
    reducedSpeedCapped.reducedSpeedLookahead = true;
    advanceMapTrafficDriving({&speedCapped}, {}, 4.0);
    advanceMapTrafficDriving({&reducedSpeedCapped}, {}, 4.0);
    require(speedCapped.speedMetersPerSecond <= 5.0 + 1.0e-8,
            "authored speed limits cap vehicle speed in km/h converted to m/s");
    requireNear(reducedSpeedCapped.targetSpeedMetersPerSecond,
                speedCapped.targetSpeedMetersPerSecond,
                "reduced curve sampling retains exact authored speed-limit decisions");

    MapTrafficRouteSegment firstSpeedSegment;
    firstSpeedSegment.spline = {makeSpline(1302, 0, 0, 0.0), 0, 0};
    firstSpeedSegment.spline.placement.length = 20.0;
    MapTrafficRouteSegment nextSpeedSegment;
    nextSpeedSegment.spline = {makeSpline(1303, 0, 0, 20.0), 0, 0};
    nextSpeedSegment.spline.placement.length = 100.0;
    nextSpeedSegment.pathRules.groups.push_back(speedRules);
    MapTrafficRoute changingSpeedRoute;
    changingSpeedRoute.segments = {firstSpeedSegment, nextSpeedSegment};
    changingSpeedRoute.cumulativeEndDistances = {20.0, 120.0};
    changingSpeedRoute.totalLength = 120.0;
    auto approachingSpeedLimit =
        makeMapTrafficActor(changingSpeedRoute, "changing-speed.ovh", 12.0, 0.0, false);
    approachingSpeedLimit.distanceMeters = 12.0;
    approachingSpeedLimit.speedMetersPerSecond = 8.0;
    approachingSpeedLimit.trafficRuleGroupIndex = 0;
    advanceMapTrafficDriving({&approachingSpeedLimit}, {}, 0.05);
    requireNear(approachingSpeedLimit.targetSpeedMetersPerSecond, std::sqrt(67.0),
                "lookahead applies a new group speed limit at the route segment boundary");

    changingSpeedRoute.closed = true;
    changingSpeedRoute.segments.front().pathRules.groups.push_back(speedRules);
    changingSpeedRoute.segments.back().pathRules.groups.clear();
    auto approachingLoopSpeedLimit =
        makeMapTrafficActor(changingSpeedRoute, "loop-speed.ovh", 12.0, 0.0, false);
    approachingLoopSpeedLimit.distanceMeters = 112.0;
    approachingLoopSpeedLimit.speedMetersPerSecond = 8.0;
    approachingLoopSpeedLimit.trafficRuleGroupIndex = 0;
    advanceMapTrafficDriving({&approachingLoopSpeedLimit}, {}, 0.05);
    requireNear(approachingLoopSpeedLimit.targetSpeedMetersPerSecond, std::sqrt(61.0),
                "lookahead applies a group speed limit across a closed route seam");
}

void verifyAutomaticRoundaboutPriority() {
    using namespace openbus::map;
    MapTrafficRouteSegment ring;
    ring.spline.placement.splineId = 9500;
    ring.points.reserve(65);
    constexpr double radius = 12.0;
    for (int index = 0; index <= 64; ++index) {
        const double angle = 2.0 * std::numbers::pi * index / 64.0;
        ring.points.push_back({radius * std::cos(angle), radius * std::sin(angle), 0.0});
    }
    MapTrafficGroupRules lowGroupPriority;
    lowGroupPriority.groupIndex = 0;
    lowGroupPriority.priority = 0.0;
    ring.pathRules.groups.push_back(lowGroupPriority);

    MapTrafficLaneNetwork network;
    network.addSegment(ring);
    network.finalize();
    const auto route = network.buildRoute(9500);
    require(route.has_value() && route->closed && route->segments.size() == 1 &&
                route->segments.front().pathRules.roundabout &&
                mapTrafficRoutePositionOnJunctionPath(*route, 10.0),
            "a closed circular lane is automatically detected as a roundabout");
    MapTrafficVehicleFilter vehicle;
    vehicle.trafficRuleGroupIndex = 0;
    require(mapTrafficPathPriorityForVehicle(route->segments.front().pathRules, vehicle) == 256.0,
            "roundabout priority overrides lower vehicle-group priorities");

    MapTrafficRouteSegment square;
    square.spline.placement.splineId = 9501;
    square.points = {
        {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 10.0, 0.0}, {0.0, 10.0, 0.0}, {0.0, 0.0, 0.0}};
    MapTrafficLaneNetwork nonRoundaboutNetwork;
    nonRoundaboutNetwork.addSegment(square);
    nonRoundaboutNetwork.finalize();
    const auto squareRoute = nonRoundaboutNetwork.buildRoute(9501);
    require(squareRoute.has_value() && squareRoute->closed &&
                !squareRoute->segments.front().pathRules.roundabout,
            "a closed square loop is not misclassified as a roundabout");
}

void verifyMalformedRouteErrors() {
    using namespace openbus::map;
    const auto drivingError = [](const std::vector<MapTrafficActor*>& actors, int updates,
                                 double elapsedSeconds) -> std::pair<int, std::string> {
        for (int update = 0; update < updates; ++update) {
            std::vector<MapTrafficActor*> active;
            for (MapTrafficActor* actor : actors) {
                if (actor->distanceMeters < actor->route.totalLength) {
                    active.push_back(actor);
                }
            }
            try {
                advanceMapTrafficDriving(active, {}, elapsedSeconds, update * elapsedSeconds);
            } catch (const std::exception& error) {
                return {update, error.what()};
            }
        }
        return {updates, ""};
    };
    for (const double startMeters : {4.5, 10.0}) {
        MapTrafficRouteSegment valid{{makeSpline(9001, 0, 9002, 0.0), 0, 0}};
        valid.spline.placement.localX = 0.0;
        valid.spline.placement.length = 20.0;
        MapTrafficRouteSegment malformed{{makeSpline(9002, 9001, 0, 0.0), 0, 0}};
        malformed.spline.placement.localX = 20.0;
        malformed.spline.placement.length = 20.0;
        malformed.spline.placement.geometryValid = false;
        MapTrafficRoute route;
        route.segments = {valid, malformed};
        route.cumulativeEndDistances = {20.0, 40.0};
        route.totalLength = 40.0;
        // Slow enough that the lookahead curve query could be skipped on a well-formed route.
        MapTrafficActor actor = makeMapTrafficActor(route, "malformed.ovh", 1.0, 0.0, false);
        actor.distanceMeters = startMeters;
        actor.speedMetersPerSecond = 1.0;
        const auto [update, message] = drivingError({&actor}, 1, 0.05);
        require(update == 0 && message.find("Cannot sample traffic curve") == 0 &&
                    message.find("distanceMeters=") != std::string::npos &&
                    message.find("fromDistance=") != std::string::npos &&
                    message.find("toSampled=0") != std::string::npos,
                "slow traffic on a malformed route reports the curve sampling failure");
    }
    // Lane 0 segment 8 exercises the lookahead curve query; lane 2 segment 8 exercises the
    // junction arrival-window queries (deferring them moves the failure to a later update).
    for (const auto& [lane, segment, expectedUpdate] :
         {std::tuple<std::size_t, std::size_t, int>{0, 8, 0}, {2, 8, 9}}) {
        std::vector<MapTrafficActor> actors = makeJunctionGridActors();
        for (std::size_t slot = 0; slot < 6; ++slot) {
            actors[lane * 6 + slot].route.segments[segment].spline.placement.geometryValid = false;
        }
        std::vector<MapTrafficActor*> pointers;
        for (MapTrafficActor& actor : actors) {
            pointers.push_back(&actor);
        }
        const auto [update, message] = drivingError(pointers, 60, 1.0 / 60.0);
        require(update == expectedUpdate && message.find("Cannot sample traffic curve") == 0 &&
                    message.find("distanceMeters=") != std::string::npos &&
                    message.find("toDistance=") != std::string::npos &&
                    message.find("toSampled=0") != std::string::npos,
                "malformed junction traffic fails at the same update with the same error");
    }
}

void verifyAdjacentStraightAndRightTurn() {
    using namespace openbus::map;
    const auto spline = [](int id, double x, double y, double heading, double length) {
        MapTrafficRouteSegment segment{{makeSpline(id, 0, 0, y), 0, 0}};
        segment.spline.placement.localX = x;
        segment.spline.placement.elevation = 0.0;
        segment.spline.placement.rotationDegrees = heading;
        segment.spline.placement.length = length;
        return segment;
    };
    const auto route = [](std::vector<MapTrafficRouteSegment> segments,
                          const std::vector<double>& lengths) {
        MapTrafficRoute result;
        result.segments = std::move(segments);
        for (const double length : lengths) {
            result.totalLength += length;
            result.cumulativeEndDistances.push_back(result.totalLength);
        }
        return result;
    };
    MapTrafficRouteSegment throughJunction;
    throughJunction.points = {{3.4, 0.0, 0.0}, {3.4, 20.0, 0.0}};
    throughJunction.trafficSignal = MapTrafficSignalSchedule{120.0, {{6, 120.0}}};
    const auto throughRoute =
        route({spline(3100, 3.4, -40.0, 0.0, 40.0), throughJunction,
               spline(3101, 3.4, 20.0, 0.0, 60.0)},
              {40.0, 20.0, 60.0});
    MapTrafficRouteSegment turningJunction;
    constexpr double radius = 8.0;
    constexpr int steps = 32;
    for (int step = 0; step <= steps; ++step) {
        const double angle = std::numbers::pi -
                             std::numbers::pi * 0.5 * static_cast<double>(step) / steps;
        turningJunction.points.push_back(
            {radius + radius * std::cos(angle), radius * std::sin(angle), 0.0});
    }
    turningJunction.trafficSignal = MapTrafficSignalSchedule{120.0, {{6, 120.0}}};
    double turnLength = 0.0;
    for (std::size_t index = 1; index < turningJunction.points.size(); ++index) {
        const auto& first = turningJunction.points[index - 1];
        const auto& second = turningJunction.points[index];
        turnLength += std::hypot(second[0] - first[0], second[1] - first[1]);
    }
    const auto turnRoute =
        route({spline(3102, 0.0, -40.0, 0.0, 40.0), turningJunction,
               spline(3103, radius, radius, 90.0, 60.0)},
              {40.0, turnLength, 60.0});
    for (const auto& [startDistance, reverseOrder, redFirst, turnLengthMeters] :
         {std::tuple{35.0, false, false, 4.5}, std::tuple{35.0, true, false, 4.5},
          std::tuple{38.0, false, false, 4.5}, std::tuple{38.0, true, false, 4.5},
          std::tuple{39.0, false, false, 4.5}, std::tuple{39.0, true, false, 4.5},
          std::tuple{35.0, false, true, 4.5}, std::tuple{35.0, true, true, 4.5},
          std::tuple{38.0, false, true, 4.5}, std::tuple{38.0, true, true, 4.5},
          std::tuple{35.0, false, false, 12.0}, std::tuple{35.0, true, false, 12.0},
          std::tuple{35.0, false, true, 12.0}, std::tuple{35.0, true, true, 12.0},
          std::tuple{35.0, false, false, 18.0}, std::tuple{35.0, true, false, 18.0},
          std::tuple{35.0, false, true, 18.0}, std::tuple{35.0, true, true, 18.0}}) {
        auto through = makeMapTrafficActor(throughRoute, "adjacent-through.ovh", 8.0, 0.0, false);
        auto turn = makeMapTrafficActor(turnRoute, "adjacent-turn.ovh", 8.0, 0.0, false);
        turn.lengthMeters = turnLengthMeters;
        if (turnLengthMeters > 4.5) {
            turn.rearAxleOffsetMeters = -3.0;
        }
        if (redFirst) {
            const MapTrafficSignalSchedule redThenGreen{120.0, {{0, 5.0}, {6, 115.0}}};
            through.route.segments[1].trafficSignal = redThenGreen;
            turn.route.segments[1].trafficSignal = redThenGreen;
        }
        through.distanceMeters = startDistance;
        turn.distanceMeters = startDistance;
        through.speedMetersPerSecond = 0.0;
        turn.speedMetersPerSecond = 0.0;
        bool turnYielded = false;
        int throughYieldFrames = 0;
        double minimumThroughYieldSpeed = std::numeric_limits<double>::infinity();
        std::string throughYieldDetails;
        int throughClearedFrame = -1;
        int turnEnteredFrame = -1;
        for (int frame = 0; frame < 300; ++frame) {
            const std::vector<MapTrafficActor*> actors =
                reverseOrder ? std::vector<MapTrafficActor*>{&turn, &through}
                             : std::vector<MapTrafficActor*>{&through, &turn};
            advanceMapTrafficDriving(actors, {}, 0.1, frame * 0.1);
            const auto throughPose = sampleMapTrafficActorPose(through, through.distanceMeters);
            const auto turnPose = sampleMapTrafficActorPose(turn, turn.distanceMeters);
            require(throughPose && turnPose, "adjacent vehicles retain valid route poses");
            require(mapTrafficHasClearance({*throughPose, through.lengthMeters, through.widthMeters},
                                          {{*turnPose, turn.lengthMeters, turn.widthMeters}}, 0.0),
                    "adjacent through and turning vehicles do not collide");
            turnYielded |= (!redFirst || frame >= 50) && turn.blockingActor == &through &&
                           (turn.blockReason == MapTrafficBlockReason::JunctionTraffic ||
                            turn.blockReason == MapTrafficBlockReason::CrossingReservation);
            if ((!redFirst || frame >= 50) && through.blockingActor == &turn &&
                (through.blockReason == MapTrafficBlockReason::JunctionTraffic ||
                 through.blockReason == MapTrafficBlockReason::CrossingReservation)) {
                ++throughYieldFrames;
                minimumThroughYieldSpeed =
                    std::min(minimumThroughYieldSpeed, through.speedMetersPerSecond);
                throughYieldDetails += " frame=" + std::to_string(frame) +
                                       " through=" + std::to_string(through.distanceMeters) +
                                       " turn=" + std::to_string(turn.distanceMeters) +
                                       " reason=" + mapTrafficBlockReasonName(through.blockReason);
            }
            if ((!redFirst || frame >= 50) && throughClearedFrame < 0 &&
                through.distanceMeters > 50.0) {
                throughClearedFrame = frame;
            }
            if ((!redFirst || frame >= 50) && turnEnteredFrame < 0 && turn.distanceMeters > 40.0) {
                turnEnteredFrame = frame;
            }
        }
        if (!(throughClearedFrame >= 0 && throughClearedFrame < (redFirst ? 150 : 100) &&
              turnYielded &&
              (throughYieldFrames == 0 ||
               (turnLengthMeters > 4.5 && minimumThroughYieldSpeed > 1.0)) &&
              turnEnteredFrame > throughClearedFrame && turn.distanceMeters > 60.0)) {
            throw std::runtime_error(
                "adjacent straight/right-turn priority failed: start=" +
                std::to_string(startDistance) + ", reverseOrder=" + std::to_string(reverseOrder) +
                ", redFirst=" + std::to_string(redFirst) +
                ", turnLength=" + std::to_string(turnLengthMeters) +
                ", throughClearedFrame=" + std::to_string(throughClearedFrame) +
                ", turnEnteredFrame=" + std::to_string(turnEnteredFrame) +
                ", turnYielded=" + std::to_string(turnYielded) +
                ", throughYieldFrames=" + std::to_string(throughYieldFrames) +
                ", minimumThroughYieldSpeed=" + std::to_string(minimumThroughYieldSpeed) +
                ", throughYieldDetails=" + throughYieldDetails +
                ", throughDistance=" + std::to_string(through.distanceMeters) +
                ", turnDistance=" + std::to_string(turn.distanceMeters));
        }
    }
    for (const bool reverseOrder : {false, true}) {
        auto through = makeMapTrafficActor(throughRoute, "lower-priority-through.ovh", 8.0, 0.0,
                                           false);
        auto turn = makeMapTrafficActor(turnRoute, "higher-priority-turn.ovh", 8.0, 0.0, false);
        for (auto& segment : through.route.segments) {
            segment.pathRules.priority = 64.0;
        }
        for (auto& segment : turn.route.segments) {
            segment.pathRules.priority = 192.0;
        }
        turn.lengthMeters = 12.0;
        turn.rearAxleOffsetMeters = -3.0;
        through.distanceMeters = turn.distanceMeters = 35.0;
        bool throughYielded = false;
        for (int frame = 0; frame < 300; ++frame) {
            const std::vector<MapTrafficActor*> actors =
                reverseOrder ? std::vector<MapTrafficActor*>{&turn, &through}
                             : std::vector<MapTrafficActor*>{&through, &turn};
            advanceMapTrafficDriving(actors, {}, 0.1, frame * 0.1);
            const auto throughPose = sampleMapTrafficActorPose(through, through.distanceMeters);
            const auto turnPose = sampleMapTrafficActorPose(turn, turn.distanceMeters);
            require(throughPose && turnPose, "priority vehicles retain valid route poses");
            require(mapTrafficHasClearance({*throughPose, through.lengthMeters, through.widthMeters},
                                          {{*turnPose, turn.lengthMeters, turn.widthMeters}}, 0.0),
                    "authored-priority vehicles do not collide");
            throughYielded |= through.blockingActor == &turn &&
                              (through.blockReason == MapTrafficBlockReason::JunctionTraffic ||
                               through.blockReason == MapTrafficBlockReason::CrossingReservation);
        }
        require(throughYielded && through.distanceMeters > 60.0 && turn.distanceMeters > 60.0,
                "an adjacent long turn with higher authored priority goes before through traffic");
    }
}

void verifyCommittedLeftTurnPriority() {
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
    const auto footprint = [](const MapTrafficActor& actor) {
        return MapTrafficObstacle{
            *sampleMapTrafficRoute(actor.route, actor.distanceMeters, actor.lateralOffsetMeters),
            actor.lengthMeters, actor.widthMeters};
    };
    MapTrafficGroupRules committedRules;
    committedRules.groupIndex = 0;
    committedRules.priority = 192.0;
    MapTrafficGroupRules approachRules;
    approachRules.groupIndex = 0;
    approachRules.priority = 64.0;

    MapTrafficRoute committedLeftTurnRoute;
    MapTrafficRouteSegment committedLeftTurnPath;
    committedLeftTurnPath.points = {{0.0, 0.0, 0.0}, {0.0, 8.0, 0.0}, {-8.0, 8.0, 0.0}};
    committedLeftTurnPath.pathRules.groups.push_back(committedRules);
    committedLeftTurnRoute.segments = {committedLeftTurnPath,
                                       straight(1208, -8.0, 8.0, 270.0, 40.0)};
    committedLeftTurnRoute.cumulativeEndDistances = {16.0, 56.0};
    committedLeftTurnRoute.totalLength = 56.0;
    MapTrafficRoute higherPriorityApproachRoute =
        oneSegment(straight(1209, -40.0, 4.0, 90.0, 80.0));
    higherPriorityApproachRoute.segments.front().pathRules.groups.push_back(approachRules);
    auto committedLeftTurn =
        makeMapTrafficActor(committedLeftTurnRoute, "committed-left-turn.ovh", 3.0, 0.0, false);
    auto higherPriorityCrossing = makeMapTrafficActor(
        higherPriorityApproachRoute, "higher-priority-crossing.ovh", 8.0, 0.0, false);
    committedLeftTurn.unscheduledGroupIndex = 0;
    committedLeftTurn.trafficRuleGroupIndex = 0;
    higherPriorityCrossing.unscheduledGroupIndex = 0;
    higherPriorityCrossing.trafficRuleGroupIndex = 0;
    higherPriorityCrossing.distanceMeters = 20.0;

    bool committedTurnPassedFirst = false;
    for (int frame = 0; frame < 100; ++frame) {
        advanceMapTrafficDriving({&committedLeftTurn, &higherPriorityCrossing}, {}, 0.1);
        require(mapTrafficHasClearance(footprint(committedLeftTurn),
                                       {footprint(higherPriorityCrossing)}, 0.49),
                "a committed left turn and an approaching vehicle remain separated");
        committedTurnPassedFirst =
            committedTurnPassedFirst || (committedLeftTurn.distanceMeters > 8.0 &&
                                         higherPriorityCrossing.distanceMeters < 40.0);
    }
    require(committedTurnPassedFirst,
            "a vehicle already turning through a junction keeps priority over a higher-priority "
            "approach");
}

void verifyTJunctionTraffic() {
    using namespace openbus::map;
    constexpr double laneOffset = 1.75;
    constexpr double frameSeconds = 0.1;
    constexpr int updates = 300;
    int nextSplineId = 90000;
    const auto spline = [&](double x, double y, double heading, double length) {
        MapTrafficRouteSegment segment{{makeSpline(nextSplineId++, 0, 0, y), 0, 0}};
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
    const auto throughRoute = [&](bool westbound) {
        const double startX = westbound ? 60.0 : -60.0;
        const double laneY = westbound ? laneOffset : -laneOffset;
        const double heading = westbound ? 270.0 : 90.0;
        MapTrafficRouteSegment junction;
        junction.points =
            westbound ? std::vector<std::array<double, 3>>{{6.0, laneY, 0.0}, {-6.0, laneY, 0.0}}
                      : std::vector<std::array<double, 3>>{{-6.0, laneY, 0.0}, {6.0, laneY, 0.0}};
        return routeOf({spline(startX, laneY, heading, 54.0), junction,
                        spline(westbound ? -6.0 : 6.0, laneY, heading, 100.0)},
                       {54.0, 12.0, 100.0});
    };
    const MapTrafficRoute eastboundRoute = throughRoute(false);
    const MapTrafficRoute westboundRoute = throughRoute(true);

    constexpr double turnRadius = 7.75;
    const double turnArcLength = turnRadius * std::numbers::pi * 0.5;
    MapTrafficRouteSegment turnJunction;
    for (int step = 0; step <= 12; ++step) {
        const double angle =
            -std::numbers::pi * 0.5 + std::numbers::pi * 0.5 * static_cast<double>(step) / 12.0;
        turnJunction.points.push_back(
            {-6.0 + turnRadius * std::cos(angle), 6.0 + turnRadius * std::sin(angle), 0.0});
    }
    const MapTrafficRoute turnRoute = routeOf({spline(-60.0, -laneOffset, 90.0, 54.0), turnJunction,
                                               spline(turnRadius - 6.0, 6.0, 0.0, 100.0)},
                                              {54.0, turnArcLength, 100.0});

    const auto makeActor = [](MapTrafficRoute route, const char* model, double distance,
                              double speed) {
        auto actor = makeMapTrafficActor(std::move(route), model, speed, 0.0, false);
        actor.distanceMeters = distance;
        actor.speedMetersPerSecond = speed;
        actor.cruiseSpeedMetersPerSecond = speed;
        return actor;
    };
    std::vector<MapTrafficActor> actors;
    actors.push_back(makeActor(turnRoute, "t-junction-turn.ovh", 30.0, 9.0));
    actors.push_back(makeActor(eastboundRoute, "t-junction-east.ovh", 0.0, 10.0));
    actors.push_back(makeActor(westboundRoute, "t-junction-west-a.ovh", 30.0, 8.0));
    actors.push_back(makeActor(westboundRoute, "t-junction-west-b.ovh", 5.0, 8.0));
    std::vector<MapTrafficActor*> actorPointers;
    for (MapTrafficActor& actor : actors) {
        actorPointers.push_back(&actor);
    }
    const auto footprint = [](const MapTrafficActor& actor) {
        const auto pose =
            sampleMapTrafficRoute(actor.route, actor.distanceMeters, actor.lateralOffsetMeters);
        require(pose.has_value(), "T-junction vehicles retain a valid route pose");
        return MapTrafficObstacle{*pose, actor.lengthMeters, actor.widthMeters};
    };
    std::vector<double> previousDistances;
    std::vector<double> lastProgressSeconds(actors.size(), 0.0);
    const std::vector<double> clearanceDistances = {54.0 + turnArcLength + 20.0, 100.0, 100.0,
                                                    100.0};
    bool turnerYieldedToThroughTraffic = false;
    for (const MapTrafficActor& actor : actors) {
        previousDistances.push_back(actor.distanceMeters);
    }
    for (int update = 0; update < updates; ++update) {
        const double elapsed = (update + 1) * frameSeconds;
        advanceMapTrafficDriving(actorPointers, {}, frameSeconds, update * frameSeconds);
        turnerYieldedToThroughTraffic =
            turnerYieldedToThroughTraffic ||
            actors[0].blockReason == MapTrafficBlockReason::JunctionTraffic;
        std::vector<MapTrafficObstacle> footprints;
        footprints.reserve(actors.size());
        for (const MapTrafficActor& actor : actors) {
            footprints.push_back(footprint(actor));
        }
        for (std::size_t first = 0; first < footprints.size(); ++first) {
            for (std::size_t second = first + 1; second < footprints.size(); ++second) {
                require(mapTrafficHasClearance(footprints[first], {footprints[second]}, 0.49),
                        "T-junction turns and through traffic preserve vehicle clearance");
            }
        }
        for (std::size_t index = 0; index < actors.size(); ++index) {
            const MapTrafficActor& actor = actors[index];
            if (actor.distanceMeters > previousDistances[index] + 0.01) {
                lastProgressSeconds[index] = elapsed;
            }
            previousDistances[index] = actor.distanceMeters;
            if (actor.distanceMeters < clearanceDistances[index]) {
                require(elapsed - lastProgressSeconds[index] < 8.0,
                        "every T-junction vehicle continues making progress without deadlock");
            }
        }
    }
    require(turnerYieldedToThroughTraffic,
            "the turning vehicle yields to conflicting major-road through traffic");
    require(actors[0].distanceMeters > clearanceDistances[0],
            "the turning vehicle clears the minor-road junction exit");
    require(actors[1].distanceMeters > clearanceDistances[1] &&
                actors[2].distanceMeters > clearanceDistances[2] &&
                actors[3].distanceMeters > clearanceDistances[3],
            "all straight-through vehicles clear the T-junction");
    std::cout << "T_JUNCTION_PROBE updates=" << updates
              << " simulated_seconds=" << updates * frameSeconds << " vehicles=" << actors.size()
              << " all_clear=1\n";
}

void verifyIncrementalLaneNetwork() {
    using namespace openbus::map;
    const auto straight = [](int id, double y) {
        MapTrafficRouteSegment segment;
        segment.spline.placement = makeSpline(id, 0, 0, y);
        segment.spline.placement.length = 20.0;
        segment.spline.placement.elevation = 0.0;
        return segment;
    };

    MapTrafficLaneNetwork network;
    const MapTrafficRouteSegment first = straight(1024, -20.0);
    const MapTrafficRouteSegment second = straight(1025, 0.0);
    network.addSegment(first);
    network.finalize();
    network.addSegment(second);
    network.finalize();
    const auto route = network.buildRoute(1024);
    require(route && route->segments.size() == 2,
            "lane networks can be extended and finalized as map tiles load");
    MapTrafficLaneNetwork batchNetwork;
    batchNetwork.addSegment(first);
    batchNetwork.addSegment(second);
    batchNetwork.finalize();
    const MapTrafficLaneNetworkStats incrementalStats = network.stats();
    const MapTrafficLaneNetworkStats batchStats = batchNetwork.stats();
    require(incrementalStats.lanes == batchStats.lanes &&
                incrementalStats.deadEnds == batchStats.deadEnds &&
                incrementalStats.nearMissDeadEnds == batchStats.nearMissDeadEnds &&
                network.spawnLanes() == batchNetwork.spawnLanes(),
            "incremental lane finalization matches a batch-built network");
}

void verifyDefaultRightOfWay() {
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
    auto fromSouth = makeMapTrafficActor(
        oneSegment(straight(1200, 0.0, -40.0, 0.0, 100.0)), "south-approach.ovh", 8.0, 0.0,
        false);
    auto fromEast = makeMapTrafficActor(
        oneSegment(straight(1201, 40.0, 0.0, 270.0, 100.0)), "east-approach.ovh", 8.0, 0.0,
        false);
    fromSouth.distanceMeters = 35.0;
    fromEast.distanceMeters = 35.0;
    bool southYieldedToRight = false;
    bool eastWasServedFirst = false;
    for (int frame = 0; frame < 20; ++frame) {
        advanceMapTrafficDriving({&fromSouth, &fromEast}, {}, 0.1);
        southYieldedToRight =
            southYieldedToRight ||
            (fromSouth.speedMetersPerSecond < 0.3 && fromEast.distanceMeters > 35.1);
        eastWasServedFirst =
            eastWasServedFirst || fromEast.distanceMeters > fromSouth.distanceMeters + 0.1;
    }
    require(southYieldedToRight && eastWasServedFirst,
            "an unmarked crossing yields to the vehicle approaching from the right");
}

void verifyAuthoredPriorityOrder() {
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
    verifyDefaultRightOfWay();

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

    MapTrafficRoute shortLowPriorityRoute;
    auto highPriorityApproach = straight(1206, 0.0, -40.0, 0.0, 30.0);
    highPriorityApproach.pathRules.groups.push_back(
        MapTrafficGroupRules{.groupIndex = 0, .priority = 192.0});
    auto shortLowPriorityConnector = straight(1207, 0.0, -10.0, 0.0, 10.0);
    shortLowPriorityConnector.pathRules.groups.push_back(
        MapTrafficGroupRules{.groupIndex = 0, .priority = 64.0});
    shortLowPriorityRoute.segments = {highPriorityApproach, shortLowPriorityConnector,
                                      straight(1208, 0.0, 0.0, 0.0, 100.0)};
    shortLowPriorityRoute.cumulativeEndDistances = {30.0, 40.0, 140.0};
    shortLowPriorityRoute.totalLength = 140.0;
    MapTrafficRoute defaultPriorityCrossingRoute =
        oneSegment(straight(1209, -40.0, 0.0, 90.0, 100.0));
    auto vehicleApproachingShortLowPriority =
        makeMapTrafficActor(shortLowPriorityRoute, "short-low-priority.ovh", 8.0, 0.0, false);
    auto defaultPriorityCrossing = makeMapTrafficActor(
        defaultPriorityCrossingRoute, "default-priority-crossing.ovh", 8.0, 0.0, false);
    vehicleApproachingShortLowPriority.unscheduledGroupIndex = 0;
    defaultPriorityCrossing.unscheduledGroupIndex = 0;
    vehicleApproachingShortLowPriority.trafficRuleGroupIndex = 0;
    defaultPriorityCrossing.trafficRuleGroupIndex = 0;
    vehicleApproachingShortLowPriority.distanceMeters = 20.0;
    defaultPriorityCrossing.distanceMeters = 35.0;
    bool shortLowPriorityVehicleYielded = false;
    bool defaultPriorityTrafficWasServedFirst = false;
    for (int frame = 0; frame < 300; ++frame) {
        advanceMapTrafficDriving({&vehicleApproachingShortLowPriority, &defaultPriorityCrossing},
                                 {}, 0.1);
        if (vehicleApproachingShortLowPriority.junctionWaitSeconds > 0.0) {
            shortLowPriorityVehicleYielded = true;
            defaultPriorityTrafficWasServedFirst =
                defaultPriorityTrafficWasServedFirst ||
                defaultPriorityCrossing.distanceMeters >
                    vehicleApproachingShortLowPriority.distanceMeters;
        }
    }
    require(shortLowPriorityVehicleYielded && defaultPriorityTrafficWasServedFirst &&
                vehicleApproachingShortLowPriority.distanceMeters > 40.0 &&
                defaultPriorityCrossing.distanceMeters > 60.0,
            "a short low-priority connector lowers the approaching vehicle's junction priority");
}

} // namespace openbus::traffic_probe
