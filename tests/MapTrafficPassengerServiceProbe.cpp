#include "MapTrafficRuntimeProbeSupport.h"

namespace openbus::traffic_probe {

void verifyPassengerServiceBehavior() {
    using namespace openbus::map;
    MapPassengerQueueIdentities queueIdentities;
    {
        MapTrafficPose approachStart;
        approachStart.position = {0.0, 0.0, 2.0};
        MapTrafficPose approachEnd;
        approachEnd.position = {10.0, 0.0, 2.0};
        const auto queueApproachMidpoint = openbus::app::passengerQueueApproachPose(
            std::nullopt, approachStart, approachEnd,
            openbus::app::passengerQueueApproachDuration(std::nullopt, approachStart,
                                                        approachEnd) *
                0.5);
        requireNear(queueApproachMidpoint.position[0], 5.0,
                    "queue-to-door movement follows the direct approach");
        requireNear(queueApproachMidpoint.position[1], 0.0,
                    "queue-to-door movement is not constrained to a pedestrian spline");
        MapTrafficPose smallDoorShift = approachEnd;
        smallDoorShift.position[0] += 0.5;
        require(!openbus::app::passengerApproachTargetChanged(approachEnd, smallDoorShift),
                "small door movements do not restart passenger approaches");
        MapTrafficPose movedDoor = approachEnd;
        movedDoor.position[0] += 1.0;
        require(openbus::app::passengerApproachTargetChanged(approachEnd, movedDoor),
                "material door movement triggers passenger approach replanning");
        movedDoor = approachEnd;
        movedDoor.headingRadians = 0.2;
        require(openbus::app::passengerApproachTargetChanged(approachEnd, movedDoor),
                "material door rotation triggers passenger approach replanning");

        MapTrafficLaneNetwork lanes;
        auto spline = makeSpline(9901, 0, 0, 0.0);
        spline.length = 100.0;
        lanes.addSegment({{spline, 0, 0}});
        lanes.finalize();
        const auto journey = lanes.passengerJourneyNear({9901}, {5.0, 0.0, 2.0}, 5);
        require(journey && journey->route && journey->destinationDistanceMeters >
                                                 journey->startDistanceMeters,
                "nearby directed human lane produces a forward pedestrian destination");
        require(std::abs(journey->lateralOffsetMeters) <= 0.5,
                "pedestrian movement remains within a one-metre-wide path");
        require(std::hypot(journey->destination[0] - 5.0, journey->destination[1]) <= 200.0,
                "generated pedestrian destination is within 200 metres of the stop");
        require(!lanes.passengerJourneyNear({9901}, {500.0, 0.0, 2.0}, 5),
                "a distant pedestrian lane is not treated as nearby");
        MapTrafficLaneNetwork destinationLanes;
        auto nearestLane = makeSpline(9910, 0, 0, 0.0);
        nearestLane.length = 20.0;
        destinationLanes.addSegment({{nearestLane, 0, 0}});
        MapTrafficRouteSegment alternateLane{{makeSpline(9911, 0, 0, 1.5), 0, 0}};
        alternateLane.points = {{5.0, 1.5, 2.0}, {10.0, 6.0, 2.0}, {15.0, 10.0, 2.0}};
        destinationLanes.addSegment(std::move(alternateLane));
        destinationLanes.finalize();
        const auto connectedJourney = destinationLanes.passengerJourneyBetween(
            {9910, 9911}, {5.0, 0.0, 2.0}, {15.0, 10.0, 2.0}, 4);
        require(connectedJourney && connectedJourney->route &&
                    connectedJourney->route->segments.front().spline.placement.splineId == 9911,
                "door-aware pedestrian lookup tries another nearby route when the nearest cannot connect");
        require(std::hypot(connectedJourney->destination[0] - 15.0,
                           connectedJourney->destination[1] - 10.0) <= 2.0,
                "alternate pedestrian route reaches a safe connector near the door");
        const auto strictJourney = destinationLanes.passengerJourneyBetween(
            {9910, 9911}, {5.0, 1.1, 2.0}, {15.0, 10.0, 2.0}, 4, 0.5, 50.0);
        require(strictJourney && strictJourney->route &&
                    strictJourney->route->segments.front().spline.placement.splineId == 9911,
                "strict alternate-route search finds a path within the alighting connector limit");
        const auto strictStart = sampleMapTrafficRoute(
            *strictJourney->route, strictJourney->startDistanceMeters, 0.0);
        require(strictStart.has_value(), "strict alternate-route start can be sampled");
        require(openbus::app::makePassengerPedestrianHandoff(
                    *strictJourney, *strictStart, 22)
                    .has_value(),
                "a nearby passenger spline accepts the alighter");
        require(!destinationLanes.passengerJourneyBetween(
                    {9910, 9911}, {5.0, 0.0, 2.0}, {15.0, 10.0, 2.0}, 4, 0.5, 50.0),
                "strict handoff lookup rejects a connector outside its safety limit");
        require(!destinationLanes.passengerJourneyBetween(
                    {9910, 9911}, {5.0, 0.0, 2.0}, {15.0, 15.0, 2.0}, 4),
                "door-aware lookup rejects routes without a safe destination connector");
        const auto laneStart = sampleMapTrafficRoute(*journey->route, journey->startDistanceMeters, 0.0);
        require(laneStart.has_value(), "pedestrian handoff start can be sampled");
        const auto side = mapTrafficPassengerWorldOffset(false, 0.0, 1.0, 0.0);
        MapTrafficPose exitPose = *laneStart;
        for (std::size_t axis = 0; axis < 2; ++axis) {
            exitPose.position[axis] -= 0.25 * side[axis];
        }
        auto handoff = openbus::app::makePassengerPedestrianHandoff(*journey, exitPose, 17);
        require(handoff && handoff->modelIndex == 17,
                "nearby forward pedestrian route accepts the alighter and preserves its model");
        const auto initialPose = openbus::app::passengerPedestrianHandoffPose(*handoff);
        requireNear(initialPose.position[0], exitPose.position[0],
                    "handoff begins at the rendered exit position");
        requireNear(initialPose.position[1], exitPose.position[1],
                    "handoff begins at the rendered exit position");
        require(openbus::app::advancePassengerPedestrianHandoff(*handoff, 1.0),
                "handoff advances onto the pedestrian route");
        const auto walkingPose = openbus::app::passengerPedestrianHandoffPose(*handoff);
        require(std::hypot(walkingPose.position[0] - exitPose.position[0],
                           walkingPose.position[1] - exitPose.position[1]) > 0.25,
                "handoff continues forward after the connector");
        require(!openbus::app::advancePassengerPedestrianHandoff(*handoff, 100.0),
                "handoff completes at its destination");
        const auto longJourney = lanes.passengerJourneyNear({9901}, {5.0, 0.0, 2.0}, 30);
        require(longJourney.has_value(), "long handoff fixture has a pedestrian route");
        const auto fartherLanePose = sampleMapTrafficRoute(
            *longJourney->route, longJourney->startDistanceMeters + 30.0, 0.0);
        require(fartherLanePose.has_value(), "farther handoff point can be sampled");
        auto fartherExitPose = *fartherLanePose;
        for (std::size_t axis = 0; axis < 2; ++axis) {
            fartherExitPose.position[axis] -= 0.25 * side[axis];
        }
        require(openbus::app::makePassengerPedestrianHandoff(
                    *longJourney, fartherExitPose, 18)
                    .has_value(),
                "handoff can use a farther point along the assigned sidewalk route");
        auto unsafeExit = exitPose;
        unsafeExit.position[2] += 1.0;
        require(!openbus::app::makePassengerPedestrianHandoff(*journey, unsafeExit, 17),
                "handoff rejects vertically separated paths");
        unsafeExit = exitPose;
        for (std::size_t axis = 0; axis < 2; ++axis) {
            unsafeExit.position[axis] += side[axis] * 2.5;
        }
        require(openbus::app::makePassengerPedestrianHandoff(*journey, unsafeExit, 17)
                    .has_value(),
                "handoff accepts the nearest passenger spline within three metres");
        unsafeExit = exitPose;
        for (std::size_t axis = 0; axis < 2; ++axis) {
            unsafeExit.position[axis] += side[axis] * 3.5;
        }
        require(!openbus::app::makePassengerPedestrianHandoff(*journey, unsafeExit, 17),
                "handoff rejects passenger splines farther than three metres");
        unsafeExit = exitPose;
        unsafeExit.position[1] += 40.0;
        require(!openbus::app::makePassengerPedestrianHandoff(*journey, unsafeExit, 17),
                "handoff rejects distant paths and points beyond the destination");
        auto missingRoute = *journey;
        missingRoute.route.reset();
        require(!openbus::app::makePassengerPedestrianHandoff(missingRoute, exitPose, 17),
                "missing pedestrian routes do not create a handoff");
        MapPassengerServiceRuntime loadingService(1);
        require(loadingService.arrive({.stopId = 100, .waitingPassengers = 1,
                                       .dwellSeconds = 0.1, .nextStopId = 200}),
                "destination-loading fixture starts dwelling");
        loadingService.advance(1.0, false, true, true, false, nullptr, false, nullptr, false, true);
        require(loadingService.dwelling(),
                "a held service does not depart while a destination is being prepared");
        loadingService.advance(0.1, true, true);
        require(loadingService.boardingPassenger(),
                "destination preparation preserves enough dwell to start boarding");
        loadingService.advance(1.0, true, true);
        require(!loadingService.dwelling(),
                "service can depart once the destination preparation hold is released");
        openbus::app::PassengerNetwork network;
        openbus::app::PassengerStopRouteState route;
        route.timetableKey = "walk";
        route.stops = openbus::app::PassengerStops(
            {{.stopId = 100, .waitingPassengers = 1}, {.stopId = 200}});
        route.stopPoses = {MapTrafficPose{}, MapTrafficPose{}};
        network.routes.push_back(route);
        network.initializeQueues(route.stops.values());
        MapPassengerServiceRuntime service(1);
        require(service.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}),
                "pedestrian destination fixture starts boarding");
        const auto passenger = network.nextPassenger(100, 0, service);
        require(passenger.has_value(), "pedestrian destination fixture has a waiting rider");
        network.resolvePassengerPedestrianJourney(100, *passenger, journey);
        network.advanceService(service, 0, passenger, 0.1, true, true, true);
        network.departService(service);
        require(network.waitingPassengers(100)[0].journey->pedestrianJourney.has_value(),
                "cancellation retains the rider's pedestrian destination");
        require(service.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}),
                "the rider can reboard after cancellation");
        network.advanceService(service, 0, network.nextPassenger(100, 0, service), 0.1, true,
                               true, true);
        service.setPassengerAnimationDuration(0.75);
        network.advanceService(service, 0, std::nullopt, 0.75, true, true, true);
        require(service.passengerPedestrianJourneyOnSeat(0).has_value(),
                "the pedestrian destination follows the rider to their seat");
        const auto destination = journey->destination;
        service.requestStopForPassengers(
            200, {destination[0] - 200.01, destination[1], destination[2]}, {5.0, 0.0, 2.0});
        require(service.passengerStopRequestSequence() == 0,
                "a destination just beyond 200 metres does not request the stop");
        service.requestStopForPassengers(
            200, {destination[0] - 200.0, destination[1], destination[2]}, {5.0, 0.0, 2.0});
        require(service.passengerStopRequestSequence() == 1,
                "the 200-metre request uses the pedestrian destination");
        service.depart();
        require(service.arrive({.stopId = 200, .dwellSeconds = 1.0, .nextStopId = 300,
                                .alightingPositions = {{destination[0] - 200.01,
                                                        destination[1], destination[2]}}}) &&
                    !service.alightingPassenger() &&
                    service.outOfRangeAssignedPassengers() == 1,
                "a repeated stop ID beyond 200 metres does not unload the rider");
        service.depart();
        service.rearmPassengerStopRequestsAfterStop(200);
        service.requestStopForPassengers(
            200, {destination[0] - 200.0, destination[1], destination[2]}, {5.0, 0.0, 2.0});
        require(service.passengerStopRequestSequence() == 2,
                "a retained rider can request the later call with the same stop ID");
        require(service.arrive({.stopId = 200, .dwellSeconds = 1.0, .nextStopId = 300,
                                .alightingPositions = {{destination[0] - 200.0,
                                                        destination[1], destination[2]}}}) &&
                    service.alightingPassenger(),
                "a rider may alight when the exit is exactly 200 metres from the destination");
        require(service.canCurrentPassengerAlightAt(
                    {destination[0] - 200.0, destination[1], destination[2]}) &&
                    !service.canCurrentPassengerAlightAt(
                        {destination[0] - 200.01, destination[1], destination[2]}),
                "an alighter waits if the bus drifts beyond the destination radius");
        service.setPassengerAnimationDuration(1.0);
        service.setAlightingDoorWaitProgress(0.5);
        service.advance(1.0, true,
                        service.canCurrentPassengerAlightAt(
                            {destination[0] - 200.01, destination[1], destination[2]}));
        require(service.alightingPassenger() && service.alightingProgress() == 0.5 &&
                    service.passengerCountOnSeat(0) == 1,
                "drift blocks the alighter at the door without removing the rider");
        service.advance(0.5, true,
                        service.canCurrentPassengerAlightAt(
                            {destination[0] - 200.0, destination[1], destination[2]}));
        require(!service.alightingPassenger() && service.passengerCountOnSeat(0) == 0,
                "alighting resumes when the exit returns within 200 metres");
    }
    {
        openbus::app::PassengerNetwork network;
        openbus::app::PassengerStopRouteState route;
        route.timetableKey = "fallback-position";
        route.stops = openbus::app::PassengerStops(
            {{.stopId = 101, .waitingPassengers = 1}, {.stopId = 201}});
        MapTrafficPose destinationPose;
        destinationPose.position = {1000.0, 0.0, 2.0};
        route.stopPoses = {MapTrafficPose{}, destinationPose};
        network.routes.push_back(route);
        network.initializeQueues(route.stops.values());
        MapPassengerServiceRuntime service(1);
        require(service.arrive({.stopId = 101, .dwellSeconds = 5.0, .nextStopId = 201}),
                "mapped destination fixture starts boarding");
        const auto rider = network.nextPassenger(101, 0, service);
        require(rider.has_value(), "mapped destination fixture selects a rider");
        network.resolvePassengerPedestrianJourney(101, *rider, std::nullopt);
        network.advanceService(service, 0, rider, 0.1, true, true, true);
        service.setPassengerAnimationDuration(0.75);
        network.advanceService(service, 0, std::nullopt, 0.75, true, true, true);
        service.requestStopForPassengers(201, {0.0, 0.0, 2.0}, {0.0, 0.0, 2.0});
        require(service.passengerStopRequestSequence() == 0,
                "fallback requests use the rider's original stop position, not a repeated ID");
        service.requestStopForPassengers(201, {800.0, 0.0, 2.0}, {0.0, 0.0, 2.0});
        require(service.passengerStopRequestSequence() == 1,
                "fallback requests trigger at the original position's 200-metre boundary");
        service.depart();
        require(service.arrive({.stopId = 201, .dwellSeconds = 1.0, .nextStopId = 301,
                                .alightingPositions = {{{0.0, 0.0, 2.0}}}}) &&
                    !service.alightingPassenger(),
                "mapped-stop fallback retains its original position for repeated stop IDs");
        service.depart();
        require(service.arrive({.stopId = 201, .passengersAlighting = 1,
                                .dwellSeconds = 1.0, .nextStopId = 301,
                                .alightingPositions = {{{0.0, 0.0, 2.0}}}}) &&
                    service.alightingPassenger() &&
                    service.canCurrentPassengerAlightAt({0.0, 0.0, 2.0}),
                "explicit forced unloading retains its existing distance override");
        service.depart();
        require(service.arrive({.stopId = 201, .dwellSeconds = 1.0, .nextStopId = 301,
                                .alightingPositions = {{{800.0, 0.0, 2.0}}}}) &&
                    service.alightingPassenger(),
                "mapped-stop fallback allows alighting at the 200-metre boundary");
    }
    {
        MapPassengerServiceRuntime service(1);
        require(service.arrive({.stopId = 101, .waitingPassengers = 1, .dwellSeconds = 5.0,
                                .nextStopId = 201}),
                "cancelled-service fixture starts boarding");
        const openbus::map::MapPassengerBoardingSelection passenger{
            .modelIndex = 0,
            .queueSlot = 0,
            .destinationStopId = 201,
            .destinationPosition = std::array<double, 3>{1000.0, 0.0, 2.0}};
        service.advance(0.1, true, true, true, false, nullptr, true, &passenger, true);
        service.setPassengerAnimationDuration(0.75);
        service.advance(0.75, true, true, true, false, nullptr, true, nullptr, true);
        require(service.onboardPassengerCount() == 1,
                "cancelled-service fixture boards a rider with a distant destination");
        service.depart();
        require(service.arrive({.stopId = 201, .dwellSeconds = 1.0, .nextStopId = 301,
                                .alightingPositions = {{{0.0, 0.0, 2.0}}}}) &&
                    !service.alightingPassenger(),
                "normal service does not unload the rider outside the destination radius");
        service.endServiceAtCurrentStop();
        require(service.alightingPassenger() &&
                    service.canCurrentPassengerAlightAt({0.0, 0.0, 2.0}),
                "cancelled service forces alighting beyond the normal destination radius");
        service.advance(0.75, true, true);
        require(service.onboardPassengerCount() == 0,
                "cancelled-service forced alighting completes");
    }
    {
        openbus::app::PassengerNetwork network;
        openbus::app::PassengerStopRouteState route;
        route.timetableKey = "unlocated";
        route.stops =
            openbus::app::PassengerStops({{.stopId = 90, .waitingPassengers = 1}, {.stopId = 91}});
        route.stopPoses = {MapTrafficPose{}, std::nullopt};
        network.routes.push_back(route);
        network.initializeQueues(route.stops.values());
        MapPassengerServiceRuntime service(1);
        require(service.arrive({.stopId = 90, .dwellSeconds = 5.0, .nextStopId = 91}) &&
                    !network.waitingPassengers(90)[0].journey &&
                    !network.nextPassenger(90, 0, service),
                "an unlocated destination does not create a fabricated journey");
        network.routes.push_back(route);
        network.routes.back().stopPoses[1] = MapTrafficPose{};
        require(network.waitingPassengers(90)[0].journey &&
                    network.waitingPassengers(90)[0].journey->routeIndex == 1,
                "unassigned riders can choose a newly registered located route");
    }
    {
        openbus::app::PassengerNetwork network;
        openbus::app::PassengerStopRouteState route;
        route.timetableKey = "repeated-calls";
        route.stops = openbus::app::PassengerStops(
            {{.stopId = 100, .waitingPassengers = 4, .timetableStationIndex = 0},
             {.stopId = 200, .timetableStationIndex = 1},
             {.stopId = 100, .timetableStationIndex = 2},
             {.stopId = 200, .timetableStationIndex = 3}});
        route.stopPoses = {MapTrafficPose{{0.0, 0.0, 0.0}, 0.0},
                           MapTrafficPose{{10.0, 0.0, 0.0}, 0.0},
                           MapTrafficPose{{20.0, 0.0, 0.0}, 0.0},
                           MapTrafficPose{{30.0, 0.0, 0.0}, 0.0}};
        network.routes.push_back(route);
        network.initializeQueues(route.stops.values());
        const openbus::app::PassengerStops sparseBusStops(
            {route.stops.values()[0], route.stops.values()[2], route.stops.values()[3]});
        require(network.routeCallIndexForBusStop(0, sparseBusStops, 1) == 2 &&
                    network.routeCallIndexForBusStop(0, sparseBusStops, 2) == 3,
                "scheduled call indices map through preserved timetable station indices");
        const auto& passengers = network.waitingPassengers(100);
        require(std::ranges::any_of(passengers, [](const auto& passenger) {
                    return passenger.journey && passenger.journey->originStopIndex == 0 &&
                           passenger.journey->destinationStopIndex == 1;
                }) &&
                    std::ranges::any_of(passengers, [](const auto& passenger) {
                        return passenger.journey && passenger.journey->originStopIndex == 0 &&
                               passenger.journey->destinationStopIndex == 3;
                    }) &&
                    std::ranges::any_of(passengers, [](const auto& passenger) {
                        return passenger.journey && passenger.journey->originStopIndex == 2 &&
                               passenger.journey->destinationStopIndex == 3;
                    }),
                "repeated stop IDs retain separate origin and destination call indices");
        MapPassengerServiceRuntime firstCall(1);
        MapPassengerServiceRuntime repeatedCall(1);
        require(firstCall.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}) &&
                    repeatedCall.arrive(
                        {.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}),
                "both occurrences of a repeated stop can begin service");
        const auto firstPassenger = network.nextPassenger(100, 0, firstCall, 0);
        const auto repeatedPassenger = network.nextPassenger(100, 0, repeatedCall, 2);
        require(firstPassenger &&
                    passengers[*firstPassenger].journey->originStopIndex == 0 &&
                    repeatedPassenger &&
                    passengers[*repeatedPassenger].journey->originStopIndex == 2 &&
                    network.passengerMatchesService(passengers[*firstPassenger], 0, firstCall, 0) &&
                    network.passengerMatchesService(passengers[*repeatedPassenger], 0,
                                                    repeatedCall, 2),
                "boarding selects riders for the exact repeated origin call");
    }
    {
        openbus::app::PassengerNetwork network;
        openbus::app::PassengerStopRouteState manyDestinations;
        manyDestinations.timetableKey = "many-destinations";
        manyDestinations.stops = openbus::app::PassengerStops(
            {{.stopId = 100, .waitingPassengers = 8},
             {.stopId = 201},
             {.stopId = 202},
             {.stopId = 203},
             {.stopId = 204}});
        manyDestinations.stopPoses.assign(5, MapTrafficPose{});
        openbus::app::PassengerStopRouteState oneDestination;
        oneDestination.timetableKey = "one-destination";
        oneDestination.stops = openbus::app::PassengerStops(
            {{.stopId = 100, .waitingPassengers = 8}, {.stopId = 300}});
        oneDestination.stopPoses.assign(2, MapTrafficPose{});
        network.routes.push_back(std::move(manyDestinations));
        network.routes.push_back(std::move(oneDestination));
        network.initializeQueues(network.routes[0].stops.values());
        const auto& passengers = network.waitingPassengers(100);
        const auto manyDestinationRiders = std::ranges::count_if(
            passengers, [](const auto& passenger) {
                return passenger.journey && passenger.journey->routeIndex == 0;
            });
        const auto oneDestinationRiders = std::ranges::count_if(
            passengers, [](const auto& passenger) {
                return passenger.journey && passenger.journey->routeIndex == 1;
            });
        require(manyDestinationRiders == 4 && oneDestinationRiders == 4,
                "shared-stop riders are balanced across service routes independent of destination count");
    }
    {
        openbus::app::PassengerNetwork network;
        const auto route = [](const std::string& key, int destination) {
            openbus::app::PassengerStopRouteState result;
            result.timetableKey = key;
            result.stops = openbus::app::PassengerStops(
                {{.stopId = 100, .waitingPassengers = 4}, {.stopId = destination}});
            result.stopPoses = {MapTrafficPose{}, MapTrafficPose{}};
            return result;
        };
        network.routes.push_back(route("line-a", 200));
        network.routes.push_back(route("line-b", 300));
        network.initializeQueues(network.routes[0].stops.values());
        const auto original = network.waitingPassengers(100);
        require(original.size() == 4 && original[2].journey->routeIndex == 0 &&
                    original[2].queueSlot == 1 && original[3].journey->routeIndex == 1 &&
                    original[3].queueSlot == 0,
                "waiting riders have persistent service and destination choices");

        MapPassengerServiceRuntime busA(1);
        MapPassengerServiceRuntime busB(1);
        require(busA.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}) &&
                    busB.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 300}),
                "different services arrive at the shared queue");
        const auto indexA = network.nextPassenger(100, 0, busA);
        require(indexA == 2, "a matching rider can board past a rider for another service");
        network.advanceService(busA, 0, indexA, 0.1, true, true, true);
        const auto indexB = network.nextPassenger(100, 1, busB);
        require(indexB && network.waitingPassengers(100)[*indexB].modelIndex == 103,
                "the first bus leaves the other service's front rider in place");
        network.advanceService(busB, 1, indexB, 0.1, true, true, true);
        require(network.queues.at(100) == 2 && busA.boardingPassengerModelIndex() == 102 &&
                    busA.boardingPassengerQueueSlot(4) == 1 &&
                    busA.boardingPassengerDestinationStopId() == 200 &&
                    busB.boardingPassengerModelIndex() == 103 &&
                    busB.boardingPassengerQueueSlot(4) == 0 &&
                    busB.boardingPassengerDestinationStopId() == 300 &&
                    network.waitingPassengers(100)[0].queueSlot == 3 &&
                    network.waitingPassengers(100)[1].queueSlot == 2,
                "concurrent service reservations preserve identities, destinations and slots");
        network.departService(busA);
        network.endService(busB);
        require(network.queues.at(100) == 4, "cancelled reservations return to the shared queue");
        network.routes.push_back(route("line-c", 400));
        const auto& returned = network.waitingPassengers(100);
        const auto riderA = std::ranges::find(returned, std::size_t{102},
                                              &openbus::app::WaitingPassenger::modelIndex);
        const auto riderB = std::ranges::find(returned, std::size_t{103},
                                              &openbus::app::WaitingPassenger::modelIndex);
        require(riderA != returned.end() && riderB != returned.end() && riderA->queueSlot == 1 &&
                    riderA->journey->routeIndex == 0 && riderA->journey->destinationStopId == 200 &&
                    riderB->queueSlot == 0 && riderB->journey->routeIndex == 1 &&
                    riderB->journey->destinationStopId == 300,
                "returned journeys and positions do not change when routes are added");
        MapPassengerServiceRuntime multiBoarder(3);
        require(multiBoarder.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}),
                "multi-boarder service reaches its stop");
        auto firstBoarder = network.nextPassenger(100, 0, multiBoarder);
        network.advanceService(multiBoarder, 0, firstBoarder, 0.1, true, true, true);
        multiBoarder.setPassengerAnimationDuration(2.0);
        multiBoarder.setBoardingDoorClearanceProgress(*multiBoarder.boardingSeatIndex(), 0.3);
        network.advanceService(multiBoarder, 0, std::nullopt, 0.6, true, true, true);
        auto secondBoarder = network.nextPassenger(100, 0, multiBoarder);
        network.advanceService(multiBoarder, 0, secondBoarder, 0.1, true, true, true);
        require(multiBoarder.boardingPassengers().size() == 2 &&
                    !multiBoarder.canStartBoardingPassenger() && network.queues.at(100) == 2,
                "successive boarders retain separate reservations and are spaced");
        network.departService(multiBoarder);
        require(network.queues.at(100) == 4 && network.waitingPassengers(100).size() == 4,
                "departure restores both active boarding reservations to the shared queue");
        MapPassengerServiceRuntime unrelated(1);
        require(unrelated.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 400}),
                "newly registered service can reach the same stop");
        require(!network.nextPassenger(100, 2, unrelated),
                "existing riders do not switch to a newly registered service");
        network.advanceService(unrelated, 2, std::nullopt, 0.1, true, true, true);
        require(!unrelated.boardingPassenger() && unrelated.eligibleWaitingPassengers() == 0 &&
                    !openbus::app::vehicle::passengerServiceRequestVariables(0, 0, unrelated)
                         .entries[0],
                "unmatched passengers neither board nor request the entry door");
        network.routes.push_back(route("line-a", 400));
        require(!network.nextPassenger(100, 3, unrelated),
                "a same-key route variant cannot board a rider for an unavailable destination");
        auto otherLine = route("line-a", 200);
        otherLine.lineName = "another line";
        network.routes.push_back(std::move(otherLine));
        MapPassengerServiceRuntime otherLineBus(1);
        require(otherLineBus.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}) &&
                    !network.nextPassenger(100, 4, otherLineBus),
                "a shared timetable key does not make a different line the expected service");
        auto distantVariant = route("line-a", 200);
        distantVariant.stopPoses[1]->position[0] = 1000.0;
        network.routes.push_back(std::move(distantVariant));
        require(!network.passengerMatchesService(*riderA, 5, otherLineBus),
                "a same-key service cannot board a rider for a distant stop with the same ID");
        network.routes.push_back(route("line-a", 200));
        MapPassengerServiceRuntime sameCourseDifferentRoute(1);
        require(sameCourseDifferentRoute.arrive(
                    {.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}) &&
                    !network.nextPassenger(100, 6, sameCourseDifferentRoute),
                "a route variant cannot board riders assigned to another route identity");
        MapPassengerServiceRuntime replacement(1);
        require(replacement.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}),
                "replacement bus can serve returned passengers");
        const auto replacementIndex = network.nextPassenger(100, 0, replacement);
        require(replacementIndex &&
                    network.waitingPassengers(100)[*replacementIndex].modelIndex == 102,
                "the same service selects its oldest returned rider");
        network.advanceService(replacement, 0, replacementIndex, 0.1, true, true, true);
        replacement.setPassengerAnimationDuration(0.75);
        network.advanceService(replacement, 0, std::nullopt, 0.75, true, true, true);
        require(replacement.passengerModelIndexOnSeat(0) == 102 && network.queues.at(100) == 3,
                "the reserved passenger keeps their model through seating");
        network.queues.at(100) = 4;
        const auto& replenished = network.waitingPassengers(100);
        std::unordered_set<std::size_t> occupiedSlots;
        for (const auto& passenger : replenished) {
            occupiedSlots.insert(passenger.queueSlot);
        }
        require(replenished.size() == 4 && occupiedSlots.size() == 4 &&
                    std::ranges::any_of(replenished,
                                        [](const auto& passenger) {
                                            return passenger.modelIndex == 104 &&
                                                   passenger.journey.has_value();
                                        }),
                "replenishment creates a new journey without overlapping waiting slots");
        require(replacement.arrive({.stopId = 200, .dwellSeconds = 1.0}) == false,
                "a held service cannot arrive at another stop");
    }
    {
        openbus::app::PassengerNetwork network;
        openbus::app::PassengerStopRouteState route;
        route.timetableKey = "single";
        route.stops = openbus::app::PassengerStops(
            {{.stopId = 100, .waitingPassengers = 1}, {.stopId = 200}});
        route.stopPoses = {MapTrafficPose{}, MapTrafficPose{}};
        network.routes.push_back(route);
        network.initializeQueues(route.stops.values());
        MapPassengerServiceRuntime first(1);
        require(first.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}),
                "replenishment fixture starts at a stop");
        network.advanceService(first, 0, network.nextPassenger(100, 0, first), 0.1, true, true,
                               true);
        network.queues.at(100) = 1;
        require(network.waitingPassengers(100).empty(),
                "new demand waits for a slot reserved by a boarding passenger");
        network.departService(first);
        require(network.queues.at(100) == 2 && network.waitingPassengers(100).size() == 1 &&
                    network.waitingPassengers(100).front().modelIndex == 100,
                "a cancelled reservation returns without overlapping replenished demand");
        MapPassengerServiceRuntime second(1);
        require(second.arrive({.stopId = 100, .dwellSeconds = 5.0, .nextStopId = 200}),
                "a replacement bus serves the restored rider");
        network.advanceService(second, 0, network.nextPassenger(100, 0, second), 0.1, true, true,
                               true);
        second.setPassengerAnimationDuration(0.75);
        network.advanceService(second, 0, std::nullopt, 0.75, true, true, true);
        require(network.queues.at(100) == 1 && network.waitingPassengers(100).size() == 1 &&
                    network.waitingPassengers(100).front().modelIndex == 101 &&
                    network.waitingPassengers(100).front().queueSlot == 0,
                "deferred demand enters the free slot after the rider boards");
    }
    {
        openbus::app::PassengerStops stops({{.stopId = 100},
                                            {.stopId = 200},
                                            {.stopId = 200},
                                            {.stopId = 300},
                                            {.stopId = 100},
                                            {.stopId = 400}});
        const auto destinations = openbus::app::onwardPassengerStopIds(
            stops, 1, 100, [](std::size_t index) { return index != 3; });
        require(destinations == std::vector<int>({200, 400}),
                "onward destinations exclude unavailable, repeated and origin stop IDs");
        openbus::app::ScheduledBusState scheduled;
        scheduled.passengerStops = stops;
        MapPassengerServiceRuntime emptyService(0);
        const auto scheduledStop = openbus::app::scheduledBusStopService(scheduled, emptyService);
        require(scheduledStop.nextStopId == 200 &&
                    scheduledStop.onwardStopIds == std::vector<int>({200, 300, 400}),
                "scheduled buses expose all distinct downstream destination stops");
        MapPassengerServiceRuntime service(3);
        service.setWaitingPassengers(100, 3);
        require(service.arrive({.stopId = 100,
                                .dwellSeconds = 3.0,
                                .nextStopId = 200,
                                .onwardStopIds = {200, 300, 400}}),
                "multiple-destination fixture starts boarding");
        service.advance(2.25, true, true, true);
        require(service.onboardPassengerCount() == 3,
                "multiple-destination fixture boards three passengers");
        service.requestStopForPassengers(200, 200.01);
        require(service.passengerStopRequestSequence() == 0,
                "passengers do not request their destinations beyond 200 metres");
        service.requestStopForPassengers(200, 200.0);
        require(service.passengerStopRequestSequence() == 1,
                "only the passenger assigned to the approaching stop requests it");
        service.depart();
        require(service.arrive({.stopId = 200, .dwellSeconds = 1.0, .nextStopId = 300}),
                "multiple-destination fixture reaches its first destination");
        require(service.alightingSeatIndex() == 0,
                "only the rider assigned to the first stop alights");
        service.advance(0.75, false, true, true);
        require(service.onboardPassengerCount() == 2, "riders for later stops remain on board");
        service.depart();
        require(service.arrive({.stopId = 300, .dwellSeconds = 1.0, .nextStopId = 400}) &&
                    service.alightingSeatIndex() == 2,
                "the next assigned rider alights at the second destination");
        service.advance(0.75, false, true, true);
        service.depart();
        require(service.arrive({.stopId = 400, .dwellSeconds = 1.0}) &&
                    service.alightingSeatIndex() == 1,
                "the last assigned rider continues to the third destination");
        service.advance(0.75, false, true, true);
        require(service.onboardPassengerCount() == 0,
                "all riders alight at their assigned destinations");
    }
    {
        const openbus::app::PassengerStops stops(
            {{.stopId = 100}, {.stopId = 200}, {.stopId = 300}, {.stopId = 400}});
        MapPassengerServiceRuntime service(3);
        service.setWaitingPassengers(100, 3);
        require(service.arrive({.stopId = 100,
                                .dwellSeconds = 3.0,
                                .nextStopId = 200,
                                .onwardStopIds = {200, 300, 400}}),
                "future-stop request fixture starts boarding");
        service.advance(2.25, true, true, true);
        service.depart();
        const auto position = [](std::size_t index) -> std::optional<std::array<double, 3>> {
            if (index == 1) {
                return std::array<double, 3>{250.0, 0.0, 0.0};
            }
            if (index == 3) {
                return std::array<double, 3>{200.0, 0.0, 0.0};
            }
            return std::nullopt;
        };
        openbus::app::requestPassengerStopsOnRoute(service, stops, 1, {0.0, 0.0, 0.0}, position);
        require(service.passengerStopRequestSequence() == 1 &&
                    !service.hasUnrequestedPassengerStop(400) &&
                    service.hasUnrequestedPassengerStop(200) &&
                    service.hasUnrequestedPassengerStop(300),
                "a later stop at 200 metres is requested despite an intervening stop");
        openbus::app::requestPassengerStopsOnRoute(service, stops, 2, {50.0, 0.0, 0.0}, position);
        require(service.passengerStopRequestSequence() == 1,
                "past stops and missing positions do not generate requests");
        openbus::app::requestPassengerStopsOnRoute(service, stops, 1, {49.99, 0.0, 0.0}, position);
        require(service.passengerStopRequestSequence() == 1,
                "an unrequested stop just over 200 metres away remains pending");
        openbus::app::requestPassengerStopsOnRoute(service, stops, 1, {50.0, 0.0, 0.0}, position);
        openbus::app::requestPassengerStopsOnRoute(service, stops, 1, {50.0, 0.0, 0.0}, position);
        require(service.passengerStopRequestSequence() == 2,
                "each rider requests their stop only once at the 200-metre boundary");
        service.rearmPassengerStopRequestsAfterStop(200);
        require(service.hasUnrequestedPassengerStop(400) &&
                    !service.hasUnrequestedPassengerStop(200),
                "an intermediate stop rearms later riders without rearming its own riders");
        openbus::app::requestPassengerStopsOnRoute(service, stops, 2, {50.0, 0.0, 0.0}, position);
        openbus::app::requestPassengerStopsOnRoute(service, stops, 2, {50.0, 0.0, 0.0}, position);
        require(service.passengerStopRequestSequence() == 3,
                "a later rider can request again after the intermediate stop resets the bell");
    }
    {
        MapPassengerQueueIdentities identities;
        MapPassengerServiceRuntime service(1);
        std::size_t waiting = 2;
        const MapPassengerStopService stop{.stopId = 720,
                                           .dwellSeconds = 2.0,
                                           .nextStopId = 721,
                                           .onwardStopIds = {721, 722, 723}};
        require(service.arrive(stop), "returning rider fixture starts boarding");
        advanceMapPassengerServiceWithSharedQueue(service, 720, waiting, identities, 0.25);
        const auto identity = service.boardingPassengerModelIndex();
        const auto destination = service.boardingPassengerDestinationStopId();
        require(identity && destination, "a reserved rider has a model and destination");
        departMapPassengerServiceWithSharedQueue(service, waiting, identities);
        require(waiting == 2 && service.arrive(stop), "an interrupted rider returns to the queue");
        advanceMapPassengerServiceWithSharedQueue(service, 720, waiting, identities, 0.25);
        require(service.boardingPassengerModelIndex() == identity &&
                    service.boardingPassengerDestinationStopId() == destination,
                "reboarding on the same route preserves the rider's destination");

        for (const std::vector<int>& destinations :
             std::vector<std::vector<int>>{{721, 721}, {721, 720}, {721, 0}, {722, 721}}) {
            MapPassengerServiceRuntime invalid(1);
            bool rejected = false;
            try {
                invalid.arrive({.stopId = 720,
                                .dwellSeconds = 1.0,
                                .nextStopId = 721,
                                .onwardStopIds = destinations});
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected && !invalid.dwelling(),
                    "invalid destination lists are rejected before the stop state changes");
        }
    }
    {
        require(openbus::app::playerPassengerStopArrivalRadiusMeters == 10.0 &&
                    openbus::app::playerPassengerStopReleaseRadiusMeters >
                        openbus::app::playerPassengerStopArrivalRadiusMeters,
                "player stop allows a 10-metre approach with a larger release radius");
        const auto floor = openbus::app::passengerCabinStandingPoint(
            {-0.8875, 4.3534, 3.0557}, 0.45);
        const auto modelPoint = openbus::app::passengerCabinModelPoint(floor);
        requireNear(modelPoint[0], 4.3534, "seat forward coordinate follows the vehicle mesh");
        requireNear(modelPoint[1], 0.8875, "seat lateral coordinate follows the vehicle mesh");
        requireNear(modelPoint[2], 2.6057, "standing model feet are at the cabin floor");
        requireNear(openbus::app::passengerCabinHeading(std::numbers::pi / 2.0, 0.0),
                    std::numbers::pi / 2.0, "forward-facing seats follow the bus heading");
        requireNear(openbus::app::passengerCabinHeading(0.0, 180.0), std::numbers::pi,
                    "rear-facing seats turn passengers around");
        const auto boardingWalk = openbus::app::passengerSeatTransition(0.4, true, true);
        const auto boardingSit = openbus::app::passengerSeatTransition(0.9, true, true);
        const auto alightingStand = openbus::app::passengerSeatTransition(0.1, false, true);
        const auto alightingWalk = openbus::app::passengerSeatTransition(0.6, false, true);
        const auto standingWalk = openbus::app::passengerSeatTransition(0.5, true, false);
        requireNear(boardingWalk.pathProgress, 0.5, "boarding walks before sitting");
        requireNear(boardingWalk.seatedFraction, 0.0, "boarding does not sit in the aisle");
        requireNear(boardingSit.pathProgress, 1.0, "boarding reaches its seat before sitting");
        requireNear(boardingSit.seatedFraction, 0.5, "boarding blends into a seated pose");
        requireNear(alightingStand.pathProgress, 0.0, "alighting stands up before walking");
        requireNear(alightingStand.seatedFraction, 0.5, "alighting blends out of sitting");
        requireNear(alightingWalk.pathProgress, 0.5, "alighting walks after standing up");
        requireNear(standingWalk.pathProgress, 0.5, "standing positions retain the walking timing");
        requireNear(standingWalk.seatedFraction, 0.0, "standing positions never sit down");
        const std::vector<std::pair<double, std::optional<std::size_t>>> links{
            {0.5, std::size_t{2}}, {1.0, std::size_t{3}}};
        const auto boardingLinks = openbus::app::passengerSeatPathLinkProfile(links, true, true);
        const auto alightingLinks = openbus::app::passengerSeatPathLinkProfile(links, false, true);
        require(boardingLinks.size() == 3 && alightingLinks.size() == 3 &&
                    !boardingLinks.back().second && !alightingLinks.front().second,
                "seating transitions do not claim a cabin path link");
        requireNear(boardingLinks[0].first, 0.4, "boarding link timing follows walking progress");
        requireNear(alightingLinks[1].first, 0.6, "alighting link timing follows walking progress");
        require(openbus::app::passengerSeatPathLinkProfile(links, true, false) == links,
                "standing positions retain the original path timing");
        require(openbus::app::passengerCoinVisualBurstCount(0.0, 0.0) == 0 &&
                    openbus::app::passengerCoinVisualBurstCount(2.0, 5.0) == 3 &&
                    openbus::app::passengerCoinVisualBurstCount(5.0, 2.0) == 0 &&
                    openbus::app::passengerCoinVisualBurstCount(0.0, 20.0) == 4,
                "coin visuals track increments, resets, and a bounded burst");
        bool rejectedInvalidCoinCount = false;
        try {
            (void)openbus::app::passengerCoinVisualBurstCount(
                0.0, std::numeric_limits<double>::quiet_NaN());
        } catch (const std::invalid_argument&) {
            rejectedInvalidCoinCount = true;
        }
        require(rejectedInvalidCoinCount, "invalid coin counters are rejected");
        std::vector<openbus::rendering::PrimitiveVertex> ticketVertices;
        const std::array<double, 3> ticketPosition{1.0, 2.0, 0.0};
        openbus::app::appendPassengerTicketCard(ticketVertices, ticketPosition, 0.0, true,
                                                 false);
        require(ticketVertices.empty(), "ticket cards are omitted when the actor is not submitted");
        openbus::app::appendPassengerTicketCard(ticketVertices, ticketPosition, 0.0, false,
                                                 true);
        require(ticketVertices.empty(), "ticket cards are omitted when no ticket is visible");
        openbus::app::appendPassengerTicketCard(ticketVertices, ticketPosition, 0.0, true, true);
        require(ticketVertices.size() == 12, "visible tickets render with their passenger actor");
        const MapTrafficPose bus{{10.0, 20.0, 1.0}, 0.0};
        const auto right = openbus::app::passengerDoorQueuePose(bus, 3.0, 2.4, false, 0);
        const auto left = openbus::app::passengerDoorQueuePose(bus, 3.0, 2.4, true, 0);
        const auto firstCallQueue = openbus::app::passengerStopCallQueuePose(
            MapTrafficPose{{0.0, 0.0, 1.0}, 0.0}, false, 0);
        const auto repeatedCallQueue = openbus::app::passengerStopCallQueuePose(
            MapTrafficPose{{20.0, 0.0, 1.0}, 0.0}, false, 0);
        requireNear(std::hypot(firstCallQueue.position[0] - repeatedCallQueue.position[0],
                               firstCallQueue.position[1] - repeatedCallQueue.position[1]),
                    20.0, "repeated stop calls keep separate world queue locations");
        auto previousCallQueue = firstCallQueue;
        for (std::size_t slot = 1; slot < 5; ++slot) {
            const auto firstCallSlot = openbus::app::passengerStopCallQueuePose(
                MapTrafficPose{{0.0, 0.0, 1.0}, 0.0}, false, slot);
            const auto repeatedCallSlot = openbus::app::passengerStopCallQueuePose(
                MapTrafficPose{{20.0, 0.0, 1.0}, 0.0}, false, slot);
            requireNear(std::hypot(firstCallSlot.position[0] - previousCallQueue.position[0],
                                   firstCallSlot.position[1] - previousCallQueue.position[1]),
                        0.8, "successive riders retain consistent spacing at a stop call");
            requireNear(std::hypot(firstCallSlot.position[0] - repeatedCallSlot.position[0],
                                   firstCallSlot.position[1] - repeatedCallSlot.position[1]),
                        20.0, "each repeated stop call retains its own spaced queue");
            previousCallQueue = firstCallSlot;
        }
        requireNear(right.position[0], 11.8, "right-hand traffic queues at the right door");
        requireNear(left.position[0], 8.2, "left-hand traffic queues at the left door");
        requireNear(right.position[1], 23.0, "queue follows the actual front entry");
        for (std::size_t slot = 1; slot < 5; ++slot) {
            const auto rightQueued =
                openbus::app::passengerDoorQueuePose(bus, 3.0, 2.4, false, slot);
            const auto leftQueued = openbus::app::passengerDoorQueuePose(bus, 3.0, 2.4, true, slot);
            const double expectedLateral = right.position[0] + 0.75 * (slot % 2);
            const double expectedForward = right.position[1] - 0.55 * (slot / 2);
            requireNear(rightQueued.position[0], expectedLateral,
                        "right-hand queue forms compact columns beside the door");
            requireNear(leftQueued.position[0], 20.0 - expectedLateral,
                        "left-hand queue mirrors the compact crowd layout");
            requireNear(rightQueued.position[1], expectedForward,
                        "additional queue rows remain compact behind the door");
            requireNear(leftQueued.position[1], rightQueued.position[1],
                        "both traffic directions preserve the same crowd layout");
            requireNear(rightQueued.headingRadians, -std::numbers::pi * 0.5,
                        "queued passengers face the bus door");
        }
        const MapTrafficPose start{{right.position[0], 9.0, 1.0}, 0.0};
        const double duration = openbus::app::passengerApproachDuration(start, right);
        requireNear(duration, 10.0, "approach time follows walking distance");
        requireNear(openbus::app::passengerApproachPose(start, right, 5.0).position[1], 16.0,
                    "waiting passengers walk halfway in half the travel time");
        const auto returnStart = openbus::app::passengerApproachPose(right, start, 0.0);
        const auto returnMidpoint = openbus::app::passengerApproachPose(right, start, 5.0);
        const auto returnDestination = openbus::app::passengerApproachPose(right, start, 10.0);
        require(returnStart.position == right.position &&
                    returnDestination.position == start.position &&
                    returnMidpoint.position[1] < right.position[1] &&
                    returnMidpoint.position[1] > start.position[1],
                "passengers walk back to their queue position instead of teleporting after departure");
        auto secondStart = start;
        secondStart.position[1] -= 0.7;
        const auto secondDestination =
            openbus::app::passengerDoorQueuePose(bus, 3.0, 2.4, false, 1);
        const double secondDuration =
            openbus::app::passengerApproachDuration(secondStart, secondDestination);
        const auto firstConcurrentPose =
            openbus::app::passengerApproachPose(start, right, duration * 0.5);
        const auto secondConcurrentPose =
            openbus::app::passengerApproachPose(secondStart, secondDestination,
                                                secondDuration * 0.5);
        require(std::hypot(firstConcurrentPose.position[0] - secondConcurrentPose.position[0],
                           firstConcurrentPose.position[1] - secondConcurrentPose.position[1]) >
                    0.5 &&
                    openbus::app::passengerApproachPose(start, right, duration).position ==
                        right.position &&
                    openbus::app::passengerApproachPose(secondStart, secondDestination,
                                                        secondDuration)
                            .position == secondDestination.position,
                "multiple passengers keep independent progress toward distinct door queue slots");
        requireNear(openbus::app::passengerApproachPose(start, right, 20.0).position[1], 23.0,
                    "waiting passengers stop at the entrance");
        const MapTrafficPose stamper{{11.9, 26.0, 1.0}, 0.0};
        const MapTrafficPose destination{{11.9, 29.0, 1.0}, 0.0};
        const double stampApproachDuration =
            openbus::app::passengerApproachDuration(right, stamper);
        const auto walkingToStamper = openbus::app::passengerStamperActorPose(
            right, stamper, destination, stampApproachDuration * 0.5, 0.0, 0.0);
        require(walkingToStamper.walking,
                "ticket passenger walks from the machine toward the configured stamper");
        requireNear(walkingToStamper.pose.position[1], 24.5,
                    "ticket passenger follows the timed stamper approach");
        const auto waitingAtStamper = openbus::app::passengerStamperActorPose(
            right, stamper, destination, stampApproachDuration, 0.2, 0.0);
        require(!waitingAtStamper.walking,
                "ticket passenger pauses at the stamper before returning");
        requireNear(waitingAtStamper.pose.position[1], 26.0,
                    "ticket passenger waits at the stamper position");
        const auto returningFromStamper = openbus::app::passengerStamperActorPose(
            right, stamper, destination, stampApproachDuration, 0.5, 1.0);
        require(returningFromStamper.walking,
                "ticket passenger returns to the entry after stamping");
        const MapTrafficPose moneyPoint{{11.9, 24.0, 1.0}, 0.0};
        const MapTrafficPose changePoint{{11.9, 27.0, 1.0}, 0.0};
        const auto walkingToMoneyPoint = openbus::app::passengerTicketTransactionActorPose(
            right, moneyPoint, changePoint, true, 0.25, false, false,
            openbus::app::passengerApproachDuration(right, moneyPoint) * 0.5, 0.0);
        require(walkingToMoneyPoint.walking,
                "ticket passenger walks to the configured money point");
        requireNear(walkingToMoneyPoint.pose.position[1], 23.5,
                    "money-point movement follows the walking duration");
        const auto walkingToChangePoint = openbus::app::passengerTicketTransactionActorPose(
            right, moneyPoint, changePoint, true, 0.25, true, false, 1.0,
            openbus::app::passengerApproachDuration(moneyPoint, changePoint) * 0.5);
        require(walkingToChangePoint.walking,
                "ticket passenger walks from the money point to the change point");
        requireNear(walkingToChangePoint.pose.position[1], 25.5,
                    "change-point movement follows the walking duration");
        const auto waitingForChange = openbus::app::passengerTicketTransactionActorPose(
            right, moneyPoint, changePoint, true, 0.25, true, true, 1.0, 2.0);
        require(!waitingForChange.walking,
                "ticket passenger waits at the change point for the transaction");
        requireNear(waitingForChange.pose.position[1], 27.0,
                    "ticket passenger waits at the configured change point");
    }
    {
        VehicleConfig cabin;
        cabin.passengerPositions = {{{0.0, 2.0, 0.0}}};
        cabin.passengerPathPoints = {
            {0, {0.0, 0.0, 0.0}}, {1, {0.0, 1.0, 0.0}}, {2, {0.0, 2.0, 0.0}}};
        cabin.passengerPathLinks = {{0, 1, false}, {1, 2, false}};
        cabin.passengerEntryPathPoints = {0};
        cabin.passengerExitPathPoints = {0};
        const MapTrafficPose bus{{10.0, 20.0, 1.0}, 0.3};
        PassengerCabinPosition doorPosition;
        const auto door = openbus::app::passengerCabinSeatPose(bus, doorPosition);
        const auto seat = openbus::app::passengerCabinSeatPose(bus, cabin.passengerPositions[0]);
        const auto seatLocal = openbus::app::passengerCabinStandingPoint(
            cabin.passengerPositions[0].position, cabin.passengerPositions[0].seatHeight);
        auto tiltedBus = bus;
        tiltedBus.pitchRadians = 0.1;
        tiltedBus.rollRadians = -0.05;
        const auto tiltedWorldPoint =
            openbus::app::passengerCabinWorldPoint(tiltedBus, cabin.passengerPositions[0].position);
        const auto recoveredLocalPoint =
            openbus::app::passengerCabinLocalPoint(tiltedBus, tiltedWorldPoint);
        for (std::size_t axis = 0; axis < recoveredLocalPoint.size(); ++axis) {
            requireNear(recoveredLocalPoint[axis], cabin.passengerPositions[0].position[axis],
                        "tilted cabin point transforms round-trip through world coordinates");
        }
        const auto tiltedSeat =
            openbus::app::passengerCabinSeatPose(tiltedBus, cabin.passengerPositions[0]);
        const auto expectedTiltedSeatPosition =
            openbus::app::passengerCabinWorldPoint(tiltedBus, seatLocal);
        requireNear(tiltedSeat.position[2], expectedTiltedSeatPosition[2],
                    "seated passengers follow pitch and roll in the cabin");
        require(std::abs(tiltedSeat.position[2] - seat.position[2]) > 0.1,
                "vehicle pitch changes seat world height along the cabin");
        const openbus::app::PassengerCabinTravelPathData directPath;
        requireNear(openbus::app::passengerCabinTravelDuration(
                        directPath, {0.0, 0.0, 0.0}, {0.0, 14.0, 0.0}, false),
                    10.0, "fallback walking time scales with distance");
        requireNear(openbus::app::passengerCabinTravelDuration(
                        directPath, {0.0, 0.0, 0.0}, {0.0, 14.0, 0.0}, true),
                    12.5, "seated walking time includes the sitting transition");
        requireNear(openbus::app::passengerCabinTravelDuration(
                        directPath, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false),
                    0.75, "zero-length paths retain a bounded transition time");
        openbus::app::PassengerCabinTravelPathData bentPath;
        bentPath.positions = {{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}, {3.0, 4.0, 0.0}};
        requireNear(openbus::app::passengerCabinTravelDuration(
                        bentPath, bentPath.positions.front(), bentPath.positions.back(), false),
                    5.0, "cabin walking time follows the full path rather than its chord");
        MapPassengerServiceRuntime service(1);
        service.setWaitingPassengers(901, 1);
        require(service.arrive({.stopId = 901, .dwellSeconds = 1.0, .nextStopId = 902}),
                "headless cabin occupancy fixture starts boarding");
        service.advance(0.225, true, true, true);
        openbus::app::updatePassengerCabinPathOccupancy(service, cabin, bus, door.position,
                                                        seatLocal, true, 0, 0);
        require(service.passengerCountOnPathLink(0) == 1 &&
                    service.passengerCountOnPathLink(1) == 0,
                "simulation computes the first boarding link without a render pass");
        service.advance(0.55, true, true, true);
        require(service.passengerCountOnPathLink(0) == 0 &&
                    service.passengerCountOnPathLink(1) == 1,
                "simulation progress moves boarding occupancy to the next link");
        service.advance(0.8, true, true, true);
        require(service.passengerCountOnPathLink(1) == 0 && service.onboardPassengerCount() == 1,
                "boarding completion clears path occupancy");
        service.depart();
        require(service.arrive({.stopId = 902, .dwellSeconds = 1.0}),
                "headless cabin occupancy fixture starts alighting");
        service.advance(0.225, false, true, true);
        openbus::app::updatePassengerCabinPathOccupancy(
            service, cabin, bus, seat.position,
            openbus::app::passengerCabinLocalPoint(bus, door.position), false, 0, 0);
        require(service.passengerCountOnPathLink(1) == 1 &&
                    service.passengerCountOnPathLink(0) == 0,
                "simulation computes the reverse alighting route without rendering");
        service.advance(0.225, false, false, true);
        require(service.passengerCountOnPathLink(1) == 1,
                "closed exit doors leave alighting occupancy on the current link");
        service.advance(0.55, false, true, true);
        require(service.passengerCountOnPathLink(1) == 0 &&
                    service.passengerCountOnPathLink(0) == 1,
                "simulation advances alighting occupancy to the selected exit");
        cabin.passengerPathLinks[0].oneWay = true;
        openbus::app::updatePassengerCabinPathOccupancy(
            service, cabin, bus, seat.position,
            openbus::app::passengerCabinLocalPoint(bus, door.position), false, 0, 0);
        require(service.passengerCountOnPathLink(0) == 0 &&
                    service.passengerCountOnPathLink(1) == 0,
                "an unreachable selected exit clears occupancy for the direct-path fallback");
        service.depart();
        require(service.passengerCountOnPathLink(0) == 0,
                "departure clears active cabin path occupancy");

        cabin.passengerPathLinks[0].oneWay = false;
        cabin.passengerPositions[0].position[2] = 0.45;
        cabin.passengerPositions[0].seatHeight = 0.45;
        MapPassengerServiceRuntime seatedService(1);
        seatedService.setWaitingPassengers(903, 1);
        require(seatedService.arrive({.stopId = 903, .dwellSeconds = 1.0, .nextStopId = 904}),
                "seated cabin occupancy fixture starts boarding");
        seatedService.advance(0.375, true, true, true);
        openbus::app::updatePassengerCabinPathOccupancy(
            seatedService, cabin, bus, door.position, seatLocal, true, 0, 0);
        seatedService.advance(0.7, true, true, true);
        require(seatedService.passengerCountOnPathLink(1) == 1,
                "a seated passenger occupies the cabin link while walking to the seat");
        seatedService.advance(0.55, true, true, true);
        require(seatedService.boardingPassenger() &&
                    seatedService.passengerCountOnPathLink(0) == 0 &&
                    seatedService.passengerCountOnPathLink(1) == 0,
                "the sitting transition does not occupy a cabin link");
        seatedService.advance(0.2, true, true, true);
        seatedService.depart();
        require(seatedService.arrive({.stopId = 904, .dwellSeconds = 1.0}),
                "seated cabin occupancy fixture starts alighting");
        seatedService.advance(0.075, false, true, true);
        openbus::app::updatePassengerCabinPathOccupancy(
            seatedService, cabin, bus, seat.position,
            openbus::app::passengerCabinLocalPoint(bus, door.position), false, 0, 0);
        require(seatedService.passengerCountOnPathLink(0) == 0 &&
                    seatedService.passengerCountOnPathLink(1) == 0,
                "the standing transition does not occupy a cabin link");
        seatedService.advance(0.55, false, true, true);
        require(seatedService.passengerCountOnPathLink(1) == 1,
                "alighting occupies the selected path after standing");
    }
    {
        MapPassengerServiceRuntime service(2);
        service.setWaitingPassengers(905, 2);
        require(service.arrive({.stopId = 905, .dwellSeconds = 10.0, .nextStopId = 906}),
                "distance-based animation fixture starts boarding");
        service.advance(0.25, true, true, true, true, nullptr, true);
        require(service.boardingPassenger() && service.boardingProgress() == 0.0,
                "boarding waits until its path duration is configured");
        service.setPassengerAnimationDuration(2.0);
        service.advance(0.75, true, true, true, true, nullptr, true);
        requireNear(service.boardingProgress(), 0.375,
                    "boarding progression uses the configured walking duration");
        service.setPassengerAnimationDuration(10.0);
        service.advance(1.0, false, true, true, true, nullptr, true);
        requireNear(service.boardingProgress(), 0.375,
                    "closing the door pauses distance-based boarding");
        service.advance(1.25, true, true, true, true, nullptr, true);
        require(service.onboardPassengerCount() == 1 && !service.boardingPassenger(),
                "the first passenger completes after its original duration");
        service.advance(0.25, true, true, true, true, nullptr, true);
        service.setPassengerAnimationDuration(3.0);
        service.advance(0.25, true, true, true, true, nullptr, true);
        requireNear(service.boardingProgress(), 0.25 / 3.0,
                    "the next passenger receives a fresh path duration");
        service.advance(2.75, true, true, true, true, nullptr, true);
        service.depart();
        require(service.arrive({.stopId = 906, .dwellSeconds = 1.0}),
                "distance-based animation fixture starts alighting");
        service.advance(0.25, false, true, true, true, nullptr, true);
        require(service.alightingPassenger() && service.alightingProgress() == 0.0,
                "alighting waits until its path duration is configured");
        service.setPassengerAnimationDuration(2.0);
        service.advance(1.0, false, true, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.5,
                    "alighting progression uses the configured walking duration");
        service.advance(1.0, false, true, true, true, nullptr, true);
        require(service.alightingPassenger() && service.alightingProgress() == 0.0,
                "the next alighter starts with no inherited animation duration");
        service.advance(0.25, false, true, true, true, nullptr, true);
        require(service.alightingProgress() == 0.0,
                "the next alighter also waits for its own path duration");
        service.setPassengerAnimationDuration(3.0);
        service.advance(1.5, false, true, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.5,
                    "the next alighter uses its own path duration");
    }
    {
        MapPassengerServiceRuntime service(3);
        service.setWaitingPassengers(907, 3);
        require(service.arrive({.stopId = 907, .dwellSeconds = 10.0, .nextStopId = 908}),
                "concurrent boarding fixture starts service");
        service.advance(0.1, true, true, true, true, nullptr, true);
        const auto firstSeat = service.boardingSeatIndex();
        require(firstSeat.has_value(), "first passenger begins boarding");
        service.setPassengerAnimationDurationForSeat(*firstSeat, 2.0);
        service.setBoardingDoorClearanceProgress(*firstSeat, 0.3);
        require(!service.canStartBoardingPassenger(),
                "the next passenger waits for boarding separation");
        service.advance(0.6, true, true, true, true, nullptr, true, nullptr, true);
        const openbus::map::MapPassengerBoardingSelection secondPassenger{
            .modelIndex = 777, .queueSlot = 1, .destinationStopId = 908};
        service.advance(0.1, true, true, true, true, nullptr, true, &secondPassenger, true);
        const auto boarding = service.boardingPassengers();
        require(boarding.size() == 2 && service.waitingPassengers(907) == 1,
                "a second passenger begins before the first reaches their seat");
        const auto second = std::ranges::find_if(
            boarding, [&](const auto& passenger) { return passenger.seatIndex != *firstSeat; });
        require(second != boarding.end(), "the second passenger receives a separate seat");
        service.setPassengerAnimationDurationForSeat(second->seatIndex, 1.0);
        service.advance(0.5, true, true, true, true, nullptr, true);
        requireNear(service.boardingProgressForSeat(*firstSeat), 0.6,
                    "the first boarding animation progresses independently");
        requireNear(service.boardingProgressForSeat(second->seatIndex), 0.5,
                    "the second boarding animation progresses independently");
        service.setBoardingDoorClearanceProgress(*firstSeat, 0.9);
        service.setBoardingDoorClearanceProgress(second->seatIndex, 0.4);
        service.advance(0.1, true, true, true, true, nullptr, true, nullptr, true);
        require(!service.canStartBoardingPassenger(),
                "an earlier boarder returning near the door blocks new arrivals");
        service.setBoardingDoorClearanceProgress(*firstSeat, 0.3);
        require(service.canStartBoardingPassenger(),
                "boarding resumes when every active rider has cleared the doorway");
        service.advance(0.4, true, true, true, true, nullptr, true);
        require(service.boardingPassengers().size() == 1 && service.onboardPassengerCount() == 1 &&
                    service.canStartBoardingPassenger(),
                "a completed boarder frees a seat and a concurrency slot");
    }
    {
        openbus::app::PassengerNetwork network;
        openbus::app::PassengerStopRouteState route;
        route.timetableKey = "boarding-flow";
        route.stops = openbus::app::PassengerStops(
            {{.stopId = 909, .waitingPassengers = 5}, {.stopId = 910}});
        route.stopPoses = {MapTrafficPose{}, MapTrafficPose{}};
        network.routes.push_back(route);
        network.initializeQueues(route.stops.values());
        const auto original = network.waitingPassengers(909);
        MapPassengerServiceRuntime service(4);
        require(service.arrive({.stopId = 909, .dwellSeconds = 20.0, .nextStopId = 910}),
                "boarding flow fixture reaches its stop");
        for (std::size_t index = 0; index < 4; ++index) {
            const auto next = network.nextPassenger(909, 0, service);
            require(next.has_value(), "the next boarding rider is available");
            network.advanceService(service, 0, next, 0.01, true, true, true);
            const auto boarders = service.boardingPassengers();
            require(boarders.size() == index + 1,
                    "each boarding rider keeps an independent reservation");
            service.setPassengerAnimationDurationForSeat(boarders.back().seatIndex, 10.0);
            service.setBoardingDoorClearanceProgress(boarders.back().seatIndex, 0.06);
            if (index == 0) {
                network.advanceService(service, 0, std::nullopt, 0.6, false, true, true);
                require(!service.canStartBoardingPassenger() &&
                            service.boardingProgressForSeat(boarders.back().seatIndex) == 0.0,
                        "a closed entry door pauses boarders and their spacing");
            }
            if (index < 3) {
                network.advanceService(service, 0, std::nullopt, 0.6, true, true, true);
                require(service.canStartBoardingPassenger(),
                        "another rider can start after sufficient boarding movement");
            }
        }
        require(network.queues.at(909) == 1 && !service.canAcceptWaitingPassenger(),
                "four passengers can board concurrently but cannot exceed cabin capacity");
        network.departService(service);
        require(network.queues.at(909) == original.size(),
                "cancelling multiple boarders restores the shared queue");
        const auto& returned = network.waitingPassengers(909);
        for (const auto& rider : original) {
            require(std::ranges::any_of(returned, [&](const auto& candidate) {
                        return candidate.modelIndex == rider.modelIndex &&
                               candidate.queueSlot == rider.queueSlot;
                    }),
                    "cancelled boarders retain their identities and queue positions");
        }
    }
    {
        openbus::app::PassengerCabinTravelPathData path;
        path.positions = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {6.0, 0.0, 0.0}};
        path.doorPointIndex = 1;
        const double duration = openbus::app::passengerCabinTravelDuration(
            path, path.positions.front(), path.positions.back(), true);
        const double clearance = openbus::app::passengerBoardingDoorClearanceProgress(path, true);
        requireNear(clearance, 0.8 * 2.6 / 6.0,
                    "boarding clearance includes the distance through the entry door");
        MapPassengerServiceRuntime service(2);
        service.setWaitingPassengers(911, 2);
        require(service.arrive({.stopId = 911, .dwellSeconds = 20.0, .nextStopId = 912}),
                "door clearance fixture starts service");
        service.advance(0.01, true, true, true, true, nullptr, true);
        const auto firstSeat = *service.boardingSeatIndex();
        service.setPassengerAnimationDurationForSeat(firstSeat, duration);
        service.setBoardingDoorClearanceProgress(firstSeat, clearance);
        service.advance(0.6, true, true, true, true, nullptr, true, nullptr, true);
        require(!service.canStartBoardingPassenger(),
                "elapsed time alone does not admit a rider closer to the door");
        service.advance(clearance * duration - 0.6 - 0.01, true, true, true, true, nullptr, true,
                        nullptr, true);
        require(!service.canStartBoardingPassenger(),
                "the next rider waits until the doorway is clear");
        service.advance(0.011, true, true, true, true, nullptr, true, nullptr, true);
        require(service.canStartBoardingPassenger() &&
                    clearance * duration >= 2.6 / openbus::app::passengerApproachSpeedMetersPerSecond,
                "the next rider can start after the previous rider clears the doorway");
        path.doorPointIndex.reset();
        requireNear(openbus::app::passengerBoardingDoorClearanceProgress(path, true), 1.0,
                    "an unknown entry path waits until the prior boarding is complete");
    }
    {
        VehicleConfig cabin;
        cabin.passengerPositions = {{{0.0, 0.0, 0.0}}};
        const MapTrafficPose bus{{0.0, 0.0, 1.0}, 0.3};
        MapPassengerServiceRuntime service(1);
        service.setWaitingPassengers(907, 1);
        require(service.arrive({.stopId = 907, .dwellSeconds = 10.0, .nextStopId = 908}),
                "fallback animation fixture starts boarding");
        service.advance(0.25, true, true, true, true, nullptr, true);
        openbus::app::updatePassengerCabinPathOccupancy(
            service, cabin, bus, {0.0, 0.0, 0.0},
            openbus::app::passengerCabinLocalPoint(bus, {6.0, 0.0, 0.0}), true, 0,
            std::nullopt, std::array<double, 3>{3.0, 4.0, 0.0});
        service.advance(1.0, true, true, true, true, nullptr, true);
        requireNear(service.boardingProgress(), 0.14,
                    "fallback duration includes the rendered intermediate curb point");
        require(service.passengerCountOnPathLink(0) == 0,
                "fallback movement does not occupy an authored cabin link");
    }
    {
        openbus::app::PassengerCabinTravelPathData path;
        path.positions = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {3.0, 0.0, 0.0}};
        path.doorPointIndex = 1;
        const auto standingWait = openbus::app::passengerAlightingDoorWaitProgress(path, false);
        const auto seatedWait = openbus::app::passengerAlightingDoorWaitProgress(path, true);
        require(standingWait && seatedWait, "a connected exit has a door waiting position");
        requireNear(*standingWait, 0.5, "waiting position is half a metre inside the exit");
        requireNear(*seatedWait, 0.6, "exit approach includes the standing transition");
        path.doorPointIndex.reset();
        require(!openbus::app::passengerAlightingDoorWaitProgress(path, true),
                "an unknown exit does not invent a safe waiting position");

        MapPassengerServiceRuntime service(2);
        service.setWaitingPassengers(909, 2);
        require(service.arrive({.stopId = 909, .dwellSeconds = 2.0, .nextStopId = 910}),
                "exit waiting fixture starts boarding");
        service.advance(1.5, true, true, true);
        service.depart();
        require(service.arrive({.stopId = 910, .dwellSeconds = 1.0}),
                "exit waiting fixture reaches its destination");
        service.advance(0.25, false, false, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.0,
                    "closed exit waits for its path to be configured");
        service.setPassengerAnimationDuration(3.0);
        service.setAlightingDoorWaitProgress(seatedWait);
        service.advance(10.0, false, false, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.6,
                    "alighter approaches but does not pass the closed door");
        require(service.onboardPassengerCount() == 2 &&
                    openbus::app::vehicle::passengerServiceRequestVariables(0, 1, service)
                        .exits[1],
                "waiting alighter keeps its seat reservation and requests the selected exit");
        service.advance(1.0, false, false, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.6,
                    "alighter remains at the closed door");
        service.advance(0.6, false, true, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.8,
                    "an open door lets the alighter continue past the waiting point");
        service.advance(1.0, false, false, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.8,
                    "closing the door again pauses without moving the alighter backwards");
        service.advance(0.6, false, true, true, true, nullptr, true);
        require(service.onboardPassengerCount() == 1 && service.alightingPassenger() &&
                    service.alightingProgress() == 0.0,
                "opening the door releases the first alighter and selects the next");
        service.setPassengerAnimationDuration(3.0);
        service.advance(1.0, false, false, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.0,
                    "the next alighter does not inherit the previous door waiting position");
    }
    {
        VehicleConfig cabin;
        cabin.passengerPositions = {{{0.0, 2.0, 0.45}, 0.45, 0.0}};
        cabin.passengerPathPoints = {
            {0, {0.0, 0.0, 0.0}}, {1, {0.0, 1.0, 0.0}}, {2, {0.0, 2.0, 0.0}}};
        cabin.passengerPathLinks = {{0, 1, false}, {1, 2, false}};
        cabin.passengerExitPathPoints = {0};
        const MapTrafficPose bus{{10.0, 20.0, 1.0}, 0.3};
        const auto seat = openbus::app::passengerCabinSeatPose(bus, cabin.passengerPositions[0]);
        const std::array<double, 3> outsideLocal{0.0, -1.0, 0.0};
        MapPassengerServiceRuntime service(1);
        service.setWaitingPassengers(911, 1);
        require(service.arrive({.stopId = 911, .dwellSeconds = 1.0, .nextStopId = 912}),
                "connected exit approach fixture starts boarding");
        service.advance(0.75, true, true, true);
        service.depart();
        require(service.arrive({.stopId = 912, .dwellSeconds = 1.0}),
                "connected exit approach fixture reaches its destination");
        service.advance(0.25, false, false, true, true, nullptr, true);
        openbus::app::updatePassengerCabinPathOccupancy(service, cabin, bus, seat.position,
                                                        outsideLocal, false, 0, 0);
        service.advance(10.0, false, false, true, true, nullptr, true);
        requireNear(service.alightingProgress(), 0.6,
                    "the authored exit path stops a closed-door alighter before the exit point");
        require(service.onboardPassengerCount() == 1,
                "a closed door cannot complete an authored exit path");
    }
    {
        MapPassengerServiceRuntime player(1);
        std::size_t queue = 1;
        require(player.arrive({.stopId = 50, .dwellSeconds = 1.0, .nextStopId = 51}),
                "player stop starts");
        advanceMapPassengerServiceWithSharedQueue(player, 50, queue, queueIdentities, 10.0, false,
                                                  false, true);
        require(player.dwelling() && queue == 1 && player.onboardPassengerCount() == 0,
                "closed doors keep a player stop open without boarding past its nominal dwell");
        advanceMapPassengerServiceWithSharedQueue(player, 50, queue, queueIdentities, 0.25, true,
                                                  true, true);
        require(player.boardingPassenger() && queue == 0,
                "an open door reserves a passenger after the wait");
        const double progress = player.boardingProgress();
        advanceMapPassengerServiceWithSharedQueue(player, 50, queue, queueIdentities, 2.0, false,
                                                  false, true);
        require(player.boardingPassenger() && player.boardingProgress() == progress,
                "closing the door pauses an in-progress boarding passenger");
        player.depart();
        require(!player.dwelling() && player.waitingPassengers(50) == 1 &&
                    player.onboardPassengerCount() == 0,
                "pulling away returns an unfinished boarder to the queue");
        require(player.arrive({.stopId = 50, .dwellSeconds = 1.0, .nextStopId = 51}),
                "a departed service can arrive again");
        player.advance(0.75, true, true, true);
        require(player.onboardPassengerCount() == 1, "boarding completes while a stop is held");
        player.depart();
        require(player.onboardPassengerCount() == 1,
                "pulling away preserves passengers already on board");
    }
    for (const std::size_t waiting : {1U, 3U, 7U, 10U}) {
        constexpr std::size_t initial = 10;
        constexpr std::size_t capacity = 3;
        const std::size_t visible = std::min(waiting, capacity);
        std::unordered_set<std::size_t> occupied;
        for (std::size_t passenger = waiting - visible; passenger < waiting; ++passenger) {
            occupied.insert(mapScheduledPassengerQueueSlot(initial, passenger) % capacity);
        }

        require(occupied.size() == visible,
                "visible waiting passengers occupy distinct authored slots");
        const auto nextBoardingSlot = mapScheduledPassengerQueueSlot(initial, waiting - 1);
        require(occupied.contains(nextBoardingSlot % capacity),
                "next boarding passenger starts in a visible waiting slot");
    }
    bool rejectedInvalidQueueIndex = false;
    try {
        (void)mapScheduledPassengerQueueSlot(3, 3);
    } catch (const std::invalid_argument&) {
        rejectedInvalidQueueIndex = true;
    }
    require(rejectedInvalidQueueIndex, "queue slots reject out-of-range passenger indices");
    MapPassengerServiceRuntime boardingQueue(1);
    boardingQueue.setWaitingPassengers(42, 4);
    require(boardingQueue.arrive({.stopId = 42, .dwellSeconds = 2.0, .nextStopId = 43}),
            "boarding continuity test arrives at its stop");
    const std::size_t beforeBoarding = boardingQueue.waitingPassengers(42);
    const auto visibleSlot = mapScheduledPassengerQueueSlot(4, beforeBoarding - 1);
    boardingQueue.advance(0.01);
    const std::size_t afterBoarding = boardingQueue.waitingPassengers(42);
    require(boardingQueue.boardingPassenger() && afterBoarding + 1 == beforeBoarding &&
                mapScheduledPassengerQueueSlot(4, afterBoarding) == visibleSlot &&
                boardingQueue.boardingPassengerQueueSlot(4) == visibleSlot &&
                boardingQueue.boardingPassengerModelIndex() ==
                    mapScheduledPassengerModelIdentity(42, beforeBoarding - 1),
            "boarding retains the visible passenger's slot and model after queue decrement");
    require(mapScheduledPassengerModelIdentity(400, 0) == 400 &&
                mapScheduledPassengerModelIdentity(400, 1) == 401,
            "visible passenger model identities follow deterministic queue positions");
    bool rejectedInvalidPassengerStop = false;
    try {
        (void)mapScheduledPassengerModelIdentity(0, 0);
    } catch (const std::invalid_argument& error) {
        rejectedInvalidPassengerStop =
            std::string_view(error.what()).find("stopId=0") != std::string_view::npos &&
            std::string_view(error.what()).find("queuePosition=0") != std::string_view::npos;
    }
    bool rejectedPassengerIdentityOverflow = false;
    try {
        (void)mapScheduledPassengerModelIdentity(1, (std::numeric_limits<std::size_t>::max)());
    } catch (const std::overflow_error& error) {
        rejectedPassengerIdentityOverflow =
            std::string_view(error.what()).find("stopId=1") != std::string_view::npos &&
            std::string_view(error.what()).find("queuePosition=") != std::string_view::npos;
    }
    require(rejectedInvalidPassengerStop && rejectedPassengerIdentityOverflow,
            "passenger identity rejects invalid stop IDs and overflowing queue positions");
    require(mapScheduledPassengerQueueSize(10, 0.5) == 5 &&
                mapScheduledPassengerQueueSize(1, 0.5) == 1 &&
                mapScheduledPassengerQueueSize(10, 0.0) == 0 &&
                mapScheduledPassengerQueueSize(10, -1.0) == 0 &&
                mapScheduledPassengerQueueSize(10, 2.0, 12) == 12 &&
                mapScheduledPassengerQueueSize((std::numeric_limits<std::size_t>::max)(), 1.0e100,
                                               50) == 50 &&
                mapScheduledPassengerQueueAfterDeparture(1, 4) == 4 &&
                mapScheduledPassengerQueueAfterDeparture(5, 4) == 5 &&
                mapScheduledPassengerQueueAfterDeparture(0, 0) == 0 &&
                mapPassengerServiceUpdateOrder({0, 40, 0, 40}, 0) ==
                    std::vector<std::size_t>{1, 3, 0, 2} &&
                mapPassengerServiceUpdateOrder({0, 40, 0, 40}, 1) ==
                    std::vector<std::size_t>{3, 1, 0, 2} &&
                mapPassengerServiceUpdateOrder({0, 40, 0, 40}, 2) ==
                    std::vector<std::size_t>{1, 3, 0, 2} &&
                mapPassengerServiceUpdateOrder({0, 60, 60, 40, 40}, 1) ==
                    std::vector<std::size_t>{4, 3, 2, 1, 0} &&
                mapPassengerServiceUpdateOrder({0, 60, 60, 40, 40}, 2) ==
                    std::vector<std::size_t>{3, 4, 1, 2, 0} &&
                mapPassengerServiceUpdateOrder({0, 0}, 5) == std::vector<std::size_t>{0, 1} &&
                mapPassengerServiceUpdateOrder({}, 5).empty(),
            "passenger-service priority rotates independently for each shared stop queue");

    MapPassengerServiceRuntime service(2);
    require(service.seatCount() == 2, "vehicle passenger seats define service capacity");
    MapPassengerServiceRuntime articulatedService(1);
    articulatedService.setWaitingPassengers(90, 2);
    require(articulatedService.arrive({.stopId = 90, .dwellSeconds = 2.0, .nextStopId = 91}),
            "single-section passenger service can start before trailer seats are attached");
    articulatedService.advance(0.75);
    articulatedService.appendSeats(2);
    require(articulatedService.seatCount() == 3 &&
                articulatedService.passengerCountOnSeat(0) == 1 &&
                articulatedService.passengerCountOnSeat(1) == 0 &&
                articulatedService.passengerCountOnSeat(2) == 0,
            "appending articulated seats preserves existing passengers and initializes trailer seats");
    articulatedService.advance(0.75);
    require(articulatedService.passengerCountOnSeat(1) == 1,
            "newly appended trailer seats accept later boarding assignments");
    service.setWaitingPassengers(100, 4);
    require(service.arrive({.stopId = 100, .dwellSeconds = 2.0, .nextStopId = 200}) &&
                service.dwelling() && service.currentStopId() == 100 &&
                service.onboardPassengerCount() == 0,
            "arrival opens a stop dwell and alights no more than occupied seats");
    service.advance(0.5);
    require(service.passengerStopRequestSequence() == 0,
            "no passenger stop request is generated during boarding");
    service.advance(0.25);
    require(service.passengerCountOnSeat(0) == 1 && service.passengerCountOnSeat(1) == 0 &&
                service.waitingPassengers(100) == 3 &&
                service.passengerStopRequestSequence() == 0,
            "boarding assigns a destination without requesting the stop immediately");
    service.advance(1.25);
    require(!service.dwelling() && service.onboardPassengerCount() == 2 &&
                service.waitingPassengers(100) == 2 &&
                service.passengerStopRequestSequence() == 0,
            "boarding multiple passengers does not request the destination prematurely");
    service.requestStopForPassengers(200, 200.0);
    require(service.passengerStopRequestSequence() == 2,
            "each passenger requests the destination once when it is within 200 metres");
    service.setWaitingPassengers(200, 2);
    require(service.arrive({.stopId = 200, .dwellSeconds = 1.0, .nextStopId = 300}) &&
                service.onboardPassengerCount() == 2 && service.alightingPassenger(),
            "passengers reserve a timed alighting animation at their assigned destination");
    service.advance(2.0);
    require(!service.dwelling() && service.onboardPassengerCount() == 0 &&
                !service.boardingPassenger() && service.waitingPassengers(200) == 2,
            "alighting that outlasts the dwell does not start new boarding");
    require(!service.arrive({.stopId = 0, .dwellSeconds = 1.0}) &&
                !service.arrive({.stopId = 201, .dwellSeconds = -1.0}),
            "invalid stops and dwell durations are rejected");

    MapPassengerServiceRuntime finalStopService(2);
    finalStopService.setWaitingPassengers(850, 2);
    require(finalStopService.arrive({.stopId = 850, .dwellSeconds = 2.0, .nextStopId = 900}),
            "final-stop passenger fixture boards its passengers");
    finalStopService.advance(1.5);
    require(finalStopService.onboardPassengerCount() == 2,
            "final-stop passenger fixture has two seated riders");
    finalStopService.advance(0.5);
    require(!finalStopService.dwelling(),
            "final-stop passenger fixture completes the prior stop dwell");
    require(finalStopService.arrive({.stopId = 900, .dwellSeconds = 0.75}),
            "final stop starts its configured dwell and passenger exit");
    finalStopService.advance(0.75);
    require(
        finalStopService.dwelling() && finalStopService.onboardPassengerCount() == 1 &&
            finalStopService.alightingPassenger(),
        "final-stop service remains active when the configured dwell ends before all riders exit");
    finalStopService.advance(0.75);
    require(!finalStopService.dwelling() && finalStopService.onboardPassengerCount() == 0,
            "final-stop service completes after the last passenger has exited");

    MapPassengerServiceRuntime doorSwitchService(2);
    doorSwitchService.setWaitingPassengers(870, 2);
    require(doorSwitchService.arrive({.stopId = 870, .dwellSeconds = 2.0, .nextStopId = 871}),
            "multi-door fixture starts boarding");
    doorSwitchService.advance(2.0);
    require(doorSwitchService.onboardPassengerCount() == 2 &&
                doorSwitchService.arrive({.stopId = 871, .dwellSeconds = 2.0}),
            "multi-door fixture has two alighting passengers");
    doorSwitchService.advance(0.7, false, true, true, true);
    doorSwitchService.advance(0.2, false, true, true, true);
    require(doorSwitchService.alightingSeatIndex() == 1 &&
                doorSwitchService.alightingProgress() == 0.0 &&
                doorSwitchService.onboardPassengerCount() == 1,
            "next alighter waits for its own door to be selected after a previous exit");
    doorSwitchService.advance(0.25, false, false, true, true);
    require(doorSwitchService.alightingProgress() == 0.0,
            "an open previous door cannot move the next passenger through a closed exit");

    MapPassengerServiceRuntime alightingService(1);
    alightingService.setWaitingPassengers(800, 1);
    require(alightingService.arrive({.stopId = 800, .dwellSeconds = 2.0, .nextStopId = 900}),
            "alighting animation fixture starts at a valid stop");
    alightingService.advance(0.75);
    alightingService.advance(1.25);
    alightingService.setWaitingPassengers(900, 1);
    require(alightingService.passengerCountOnSeat(0) == 1 &&
                alightingService.arrive({.stopId = 900, .dwellSeconds = 2.0, .nextStopId = 1000}),
            "a seated passenger arrives at their assigned destination");
    alightingService.advance(0.375);
    require(alightingService.alightingPassenger() && alightingService.alightingSeatIndex() == 0 &&
                std::abs(alightingService.alightingProgress() - 0.5) < 1.0e-9 &&
                alightingService.passengerCountOnSeat(0) == 1 &&
                !alightingService.boardingPassenger() &&
                alightingService.waitingPassengers(900) == 1,
            "alighting starts first and prevents boarding through the same cabin exit");
    alightingService.setPassengerPathLinkProgressProfile(
        {{0.7, std::size_t{2}}, {1.0, std::nullopt}});
    require(alightingService.passengerCountOnPathLink(2) == 1,
            "an active alighting passenger occupies its current cabin pathlink");
    alightingService.advance(0.15);
    require(alightingService.passengerCountOnPathLink(2) == 0,
            "simulation progress moves an alighting passenger off the previous pathlink");
    alightingService.advance(0.35);
    require(!alightingService.alightingPassenger() &&
                alightingService.passengerCountOnSeat(0) == 0 &&
                alightingService.boardingPassenger() &&
                alightingService.passengerCountOnPathLink(2) == 0 &&
                std::abs(alightingService.boardingProgress() - (1.0 / 6.0)) < 1.0e-9,
            "boarding begins after alighting clears its pathlink occupancy and shared exit");

    MapPassengerServiceRuntime firstBus(1);
    MapPassengerServiceRuntime secondBus(1);
    require(firstBus.arrive({.stopId = 400, .dwellSeconds = 2.0, .nextStopId = 500}) &&
                secondBus.arrive({.stopId = 400, .dwellSeconds = 2.0, .nextStopId = 500}),
            "multiple buses can dwell at a shared stop");
    std::size_t sharedWaitingPassengers = 2;
    advanceMapPassengerServiceWithSharedQueue(firstBus, 400, sharedWaitingPassengers,
                                              queueIdentities, 0.375);
    advanceMapPassengerServiceWithSharedQueue(secondBus, 400, sharedWaitingPassengers,
                                              queueIdentities, 0.375);
    require(
        sharedWaitingPassengers == 0 &&
            firstBus.boardingPassengerModelIndex() == mapScheduledPassengerModelIdentity(400, 1) &&
            secondBus.boardingPassengerModelIndex() == mapScheduledPassengerModelIdentity(400, 0) &&
            firstBus.boardingPassengerQueueSlot(2) == 0 &&
            secondBus.boardingPassengerQueueSlot(2) == 1,
        "buses at a shared stop reserve different passengers from the visible queue");
    advanceMapPassengerServiceWithSharedQueue(firstBus, 400, sharedWaitingPassengers,
                                              queueIdentities, 0.1);
    require(firstBus.waitingPassengers(400) == 0 && firstBus.boardingPassengerQueueSlot(2) == 0 &&
                secondBus.boardingPassengerQueueSlot(2) == 1,
            "other reservations do not move an already boarding passenger to a different slot");
    advanceMapPassengerServiceWithSharedQueue(firstBus, 400, sharedWaitingPassengers,
                                              queueIdentities, 0.275);
    advanceMapPassengerServiceWithSharedQueue(secondBus, 400, sharedWaitingPassengers,
                                              queueIdentities, 0.375);
    require(firstBus.passengerModelIndexOnSeat(0) == 401 &&
                secondBus.passengerModelIndexOnSeat(0) == 400 &&
                !firstBus.boardingPassengerQueueSlot(2) && !secondBus.boardingPassengerQueueSlot(2),
            "shared queue passenger identities persist into each bus seat");

    MapPassengerServiceRuntime departingBus(1);
    MapPassengerServiceRuntime retiringBus(1);
    require(departingBus.arrive({.stopId = 410, .dwellSeconds = 2.0, .nextStopId = 420}) &&
                retiringBus.arrive({.stopId = 410, .dwellSeconds = 2.0, .nextStopId = 420}),
            "shared cancellation fixture starts two buses at the same stop");
    std::size_t cancellationQueue = 2;
    advanceMapPassengerServiceWithSharedQueue(departingBus, 410, cancellationQueue, queueIdentities,
                                              0.25);
    advanceMapPassengerServiceWithSharedQueue(retiringBus, 410, cancellationQueue, queueIdentities,
                                              0.25);
    require(cancellationQueue == 0 && departingBus.waitingPassengers(410) == 1,
            "the first bus has a stale local queue after the second reservation");
    departMapPassengerServiceWithSharedQueue(departingBus, cancellationQueue, queueIdentities);
    require(cancellationQueue == 1 && !departingBus.boardingPassenger() &&
                !departingBus.boardingPassengerQueueSlot(2) &&
                queueIdentities.modelIdentity(410, 0) == 411 &&
                retiringBus.boardingPassengerModelIndex() == 410,
            "departure returns its original model without replacing another reserved rider");
    endMapPassengerServiceWithSharedQueue(retiringBus, cancellationQueue, queueIdentities);
    require(cancellationQueue == 2 && !retiringBus.boardingPassenger() &&
                !retiringBus.boardingPassengerQueueSlot(2) &&
                queueIdentities.modelIdentity(410, 0) == 411 &&
                queueIdentities.modelIdentity(410, 1) == 410,
            "retirement preserves both returned models in the shared queue");
    endMapPassengerServiceWithSharedQueue(retiringBus, cancellationQueue, queueIdentities);
    require(cancellationQueue == 2 && queueIdentities.modelIdentity(410, 1) == 410,
            "repeated retirement does not return or replace a rider twice");
    MapPassengerServiceRuntime reboardingBus(2);
    require(reboardingBus.arrive({.stopId = 410, .dwellSeconds = 2.0, .nextStopId = 420}),
            "returned passengers can board a later bus");
    advanceMapPassengerServiceWithSharedQueue(reboardingBus, 410, cancellationQueue,
                                              queueIdentities, 1.5);
    require(cancellationQueue == 0 && reboardingBus.passengerModelIndexOnSeat(0) == 410 &&
                reboardingBus.passengerModelIndexOnSeat(1) == 411,
            "multiple returned passengers keep their models when boarded in one update");
    require(queueIdentities.modelIdentity(410, 0) == 410 &&
                queueIdentities.modelIdentity(410, 1) == 411,
            "boarding consumes overrides so later queue replenishment uses default models");
    reboardingBus.advance(0.5);
    require(reboardingBus.arrive({.stopId = 420, .dwellSeconds = 2.0}) &&
                reboardingBus.alightingPassenger() &&
                reboardingBus.passengerModelIndexOnSeat(0) == 410 &&
                reboardingBus.passengerModelIndexOnSeat(1) == 411,
            "reboarded passenger models persist through to alighting");

    MapPassengerServiceRuntime interruptedBus(1);
    MapPassengerServiceRuntime concurrentBus(1);
    MapPassengerServiceRuntime replacementBus(1);
    require(interruptedBus.arrive({.stopId = 415, .dwellSeconds = 2.0, .nextStopId = 420}) &&
                concurrentBus.arrive({.stopId = 415, .dwellSeconds = 2.0, .nextStopId = 420}) &&
                replacementBus.arrive({.stopId = 415, .dwellSeconds = 2.0, .nextStopId = 420}),
            "replacement fixture starts three buses at the same stop");
    std::size_t replacementQueue = 2;
    advanceMapPassengerServiceWithSharedQueue(interruptedBus, 415, replacementQueue,
                                              queueIdentities, 0.25);
    advanceMapPassengerServiceWithSharedQueue(concurrentBus, 415, replacementQueue, queueIdentities,
                                              0.25);
    departMapPassengerServiceWithSharedQueue(interruptedBus, replacementQueue, queueIdentities);
    advanceMapPassengerServiceWithSharedQueue(replacementBus, 415, replacementQueue,
                                              queueIdentities, 0.25, false);
    require(replacementQueue == 1 && queueIdentities.modelIdentity(415, 0) == 416,
            "a closed door does not consume the returned rider's model identity");
    advanceMapPassengerServiceWithSharedQueue(replacementBus, 415, replacementQueue,
                                              queueIdentities, 0.75);
    advanceMapPassengerServiceWithSharedQueue(concurrentBus, 415, replacementQueue, queueIdentities,
                                              0.5);
    require(replacementQueue == 0 && replacementBus.passengerModelIndexOnSeat(0) == 416 &&
                concurrentBus.passengerModelIndexOnSeat(0) == 415,
            "a returned rider can reboard while the other reserved rider finishes boarding");
    require(queueIdentities.modelIdentity(410, 0) == 410,
            "passenger identity overrides are isolated by stop");
    MapPassengerQueueIdentities independentIdentities;
    independentIdentities.returnPassenger(700, 0, 707);
    independentIdentities.returnPassenger(701, 0, 709);
    require(independentIdentities.take(700, 0) == 707 &&
                independentIdentities.modelIdentity(701, 0) == 709 &&
                independentIdentities.modelIdentity(700, 0) == 700,
            "consuming an override leaves other stops intact and restores the default slot");
    bool rejectedDuplicateQueuePosition = false;
    try {
        independentIdentities.returnPassenger(701, 0, 701);
    } catch (const std::logic_error&) {
        rejectedDuplicateQueuePosition = true;
    }
    require(rejectedDuplicateQueuePosition && independentIdentities.modelIdentity(701, 0) == 709,
            "an already occupied returned-passenger slot is not silently replaced");
    bool rejectedMismatchedQueue = false;
    try {
        advanceMapPassengerServiceWithSharedQueue(concurrentBus, 416, replacementQueue,
                                                  queueIdentities, 0.1);
    } catch (const std::invalid_argument&) {
        rejectedMismatchedQueue = true;
    }
    require(rejectedMismatchedQueue && replacementQueue == 0,
            "a service cannot consume another stop's shared queue");

    MapPassengerServiceRuntime finishedBus(1);
    MapPassengerServiceRuntime activeBus(1);
    require(finishedBus.arrive({.stopId = 430, .dwellSeconds = 2.0, .nextStopId = 440}) &&
                activeBus.arrive({.stopId = 430, .dwellSeconds = 2.0, .nextStopId = 440}),
            "shared completed-boarding fixture starts two buses");
    std::size_t completedQueue = 2;
    advanceMapPassengerServiceWithSharedQueue(finishedBus, 430, completedQueue, queueIdentities,
                                              0.75);
    advanceMapPassengerServiceWithSharedQueue(activeBus, 430, completedQueue, queueIdentities,
                                              0.25);
    require(completedQueue == 0 && finishedBus.waitingPassengers(430) == 1,
            "a completed bus may have a stale snapshot after another reservation");
    departMapPassengerServiceWithSharedQueue(finishedBus, completedQueue, queueIdentities);
    require(completedQueue == 0 && finishedBus.onboardPassengerCount() == 1,
            "a completed bus cannot restore its stale queue snapshot on departure");
    advanceMapPassengerServiceWithSharedQueue(activeBus, 430, completedQueue, queueIdentities, 0.5);
    require(completedQueue == 0 && activeBus.onboardPassengerCount() == 1,
            "the second reservation completes without creating extra passengers");

    MapPassengerServiceRuntime terminalBus(1);
    require(terminalBus.arrive({.stopId = 450, .dwellSeconds = 0.75, .nextStopId = 0}),
            "terminal bus opens a stop dwell without an onward passenger destination");
    std::size_t terminalStopQueue = 3;
    advanceMapPassengerServiceWithSharedQueue(terminalBus, 450, terminalStopQueue, queueIdentities,
                                              0.75);
    require(terminalStopQueue == 3 && terminalBus.onboardPassengerCount() == 0 &&
                !terminalBus.boardingPassenger(),
            "terminal calls preserve shared waiting passengers and do not board riders without a "
            "destination");

    MapPassengerServiceRuntime capacityService(1);
    const auto capacityRequests = [&] {
        return openbus::app::vehicle::passengerServiceRequestVariables(0, 0, capacityService);
    };
    capacityService.setWaitingPassengers(460, 2);
    require(capacityService.arrive({.stopId = 460, .dwellSeconds = 4.0, .nextStopId = 470}) &&
                capacityRequests().entries[0],
            "waiting passengers request entry when a seat is available");
    capacityService.advance(0.375, true, true, true);
    require(!capacityService.canAcceptWaitingPassenger() && capacityRequests().entries[0] &&
                capacityService.waitingPassengers(460) == 1,
            "a reserved last seat cannot accept another rider but keeps its entry request");
    capacityService.advance(0.375, true, true, true);
    require(capacityService.onboardPassengerCount() == 1 && !capacityRequests().entries[0] &&
                capacityService.waitingPassengers(460) == 1,
            "a full bus clears the entry request without consuming the remaining queue");
    capacityService.depart();
    capacityService.setWaitingPassengers(470, 1);
    require(capacityService.arrive({.stopId = 470, .dwellSeconds = 4.0, .nextStopId = 480}) &&
                capacityRequests().entries[0] && capacityRequests().exits[0],
            "a pending alighter makes room for a waiting passenger and requests both doors");
    capacityService.advance(0.375, false, false, true);
    require(capacityRequests().entries[0] && capacityRequests().exits[0],
            "closed doors retain requests while the occupied seat is due to be freed");
    capacityService.advance(0.75, false, true, true);
    require(capacityRequests().entries[0] && !capacityRequests().exits[0] &&
                capacityService.onboardPassengerCount() == 0,
            "entry stays requested once alighting frees the seat");
    capacityService.advance(0.75, true, true, true);
    require(!capacityRequests().entries[0] && capacityService.onboardPassengerCount() == 1,
            "entry request clears after the newly available seat is filled");
    capacityService.depart();
    capacityService.setWaitingPassengers(480, 1);
    require(capacityService.arrive({.stopId = 480, .dwellSeconds = 1.0}) &&
                !capacityRequests().entries[0] && capacityRequests().exits[0],
            "terminal service requests only alighting even when a seat will become available");
    MapPassengerServiceRuntime noSeatService(0);
    noSeatService.setWaitingPassengers(490, 1);
    require(noSeatService.arrive({.stopId = 490, .dwellSeconds = 1.0, .nextStopId = 500}) &&
                !openbus::app::vehicle::passengerServiceRequestVariables(0, 0, noSeatService)
                     .entries[0],
            "a vehicle with no seats does not request boarding");

    MapPassengerServiceRuntime boardingService(1);
    boardingService.setWaitingPassengers(600, 3);
    require(boardingService.arrive({.stopId = 600, .dwellSeconds = 0.75, .nextStopId = 700}),
            "boarding animation service starts at a valid stop");
    boardingService.advance(0.375);
    require(boardingService.boardingPassenger() &&
                std::abs(boardingService.boardingProgress() - 0.5) < 1.0e-9 &&
                boardingService.boardingSeatIndex() == 0 &&
                boardingService.boardingPassengerModelIndex() == 602 &&
                boardingService.passengerCountOnSeat(0) == 0 &&
                boardingService.waitingPassengers(600) == 2,
            "a reserved passenger has visible intermediate boarding progress");
    boardingService.setPassengerPathLinkProgressProfile(
        {{0.8, std::size_t{1}}, {1.0, std::size_t{2}}});
    require(boardingService.passengerCountOnPathLink(0) == 0 &&
                boardingService.passengerCountOnPathLink(1) == 1,
            "an active boarding passenger occupies only its current cabin pathlink");
    boardingService.advance(0.15);
    require(boardingService.passengerCountOnPathLink(1) == 1,
            "simulation progress retains occupancy within the current pathlink");
    boardingService.advance(0.08);
    require(boardingService.passengerCountOnPathLink(1) == 0 &&
                boardingService.passengerCountOnPathLink(2) == 1,
            "simulation progress advances a boarding passenger to the next pathlink");
    boardingService.advance(0.145);
    require(!boardingService.boardingPassenger() && !boardingService.boardingSeatIndex() &&
                boardingService.passengerCountOnSeat(0) == 1 &&
                boardingService.passengerCountOnPathLink(1) == 0 &&
                boardingService.passengerModelIndexOnSeat(0) == 602,
            "boarding clears pathlink occupancy and preserves the passenger identity at the seat");
    require(boardingService.arrive({.stopId = 700, .dwellSeconds = 0.75, .nextStopId = 0}),
            "passenger destination opens an alighting animation");
    boardingService.advance(0.375);
    require(boardingService.alightingPassenger() &&
                boardingService.passengerModelIndexOnSeat(0) == 602,
            "alighting preserves the seated passenger identity in motion");
    boardingService.advance(0.375);
    require(!boardingService.alightingPassenger() && !boardingService.passengerModelIndexOnSeat(0),
            "passenger identity is released when alighting completes");
}

void verifyIntegratedPassengerJourney() {
    using namespace openbus::map;
    MapTrafficLaneNetwork lanes;
    auto spline = makeSpline(9902, 0, 0, 0.0);
    spline.length = 100.0;
    lanes.addSegment({{spline, 0, 0}});
    lanes.finalize();
    const auto pedestrian = lanes.passengerJourneyNear({9902}, {5.0, 0.0, 2.0}, 7);
    require(pedestrian && pedestrian->route,
            "integrated passenger fixture resolves a directed pedestrian journey");
    const auto destinationPose = sampleMapTrafficRoute(
        *pedestrian->route, pedestrian->destinationDistanceMeters,
        pedestrian->lateralOffsetMeters);
    require(destinationPose.has_value(), "integrated passenger destination can be sampled");

    openbus::app::PassengerNetwork network;
    openbus::app::PassengerStopRouteState route;
    route.timetableKey = "integrated-passenger";
    route.stops =
        openbus::app::PassengerStops({{.stopId = 710, .waitingPassengers = 1},
                                      {.stopId = 720}});
    route.stopPoses = {MapTrafficPose{{5.0, 0.0, 2.0}, 0.0}, *destinationPose};
    network.routes.push_back(route);
    network.initializeQueues(route.stops.values());

    MapPassengerServiceRuntime service(1);
    require(service.arrive({.stopId = 710, .dwellSeconds = 5.0, .nextStopId = 720}),
            "integrated passenger service opens at the journey origin");
    const auto rider = network.nextPassenger(710, 0, service, 0);
    require(rider.has_value(), "integrated passenger service selects its assigned rider");
    network.resolvePassengerPedestrianJourney(710, *rider, pedestrian);
    network.advanceService(service, 0, rider, 0.1, true, true, true);
    service.setPassengerAnimationDuration(0.75);
    network.advanceService(service, 0, std::nullopt, 0.75, true, true, true);
    require(service.passengerPedestrianJourneyOnSeat(0).has_value(),
            "boarding preserves the rider's pedestrian destination");
    const auto seatedModelIndex = service.passengerModelIndexOnSeat(0);
    require(seatedModelIndex.has_value(), "integrated rider retains its model identity");

    const auto& destination = pedestrian->destination;
    service.requestStopForPassengers(
        720, {destination[0] - 200.01, destination[1], destination[2]}, {5.0, 0.0, 2.0});
    require(service.passengerStopRequestSequence() == 0,
            "integrated rider does not request the stop just beyond 200 metres");
    service.requestStopForPassengers(
        720, {destination[0] - 200.0, destination[1], destination[2]}, {5.0, 0.0, 2.0});
    require(service.passengerStopRequestSequence() == 1,
            "integrated rider requests the stop at the 200-metre boundary");
    network.departService(service);

    const auto side = mapTrafficPassengerWorldOffset(
        false, destinationPose->headingRadians, 1.0, 0.0);
    MapTrafficPose busPose = *destinationPose;
    MapTrafficPose exitPose = *destinationPose;
    for (std::size_t axis = 0; axis < 2; ++axis) {
        busPose.position[axis] -= 2.0 * side[axis];
        exitPose.position[axis] -= 0.25 * side[axis];
    }
    require(service.arrive({.stopId = 720,
                            .dwellSeconds = 1.0,
                            .alightingPositions = {exitPose.position}}) &&
                service.alightingPassenger(),
            "the destination stop starts normal alighting at the actual exit position");
    service.setPassengerAnimationDuration(0.75);
    service.advance(0.75, false, true);
    require(service.onboardPassengerCount() == 0,
            "integrated rider leaves the bus at the assigned destination");

    auto handoff = openbus::app::makePassengerPedestrianHandoff(
        *pedestrian, exitPose, *seatedModelIndex);
    require(handoff && !openbus::app::advancePassengerPedestrianHandoff(*handoff, 100.0),
            "the alighted rider completes the directed pedestrian handoff");
}

} // namespace openbus::traffic_probe
