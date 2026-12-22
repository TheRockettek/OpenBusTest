#include "MapTrafficRuntimeProbeSupport.h"

namespace openbus::traffic_probe {

void verifyPlayerPassengerApproachSpeedLimit() {
    using openbus::app::playerPassengerCanApproachStop;
    require(playerPassengerCanApproachStop(0.0, 0.0),
            "passengers approach a stationary bus");
    require(playerPassengerCanApproachStop(5.0, 10.0) &&
                playerPassengerCanApproachStop(-5.0, 10.0),
            "passengers approach at the speed and distance limits");
    require(!playerPassengerCanApproachStop(5.01, 5.0),
            "passengers do not approach a bus above the speed limit");
    require(!playerPassengerCanApproachStop(1.0, 10.01),
            "passengers do not approach a bus outside the arrival radius");
    require(!playerPassengerCanApproachStop(1.0, -1.0),
            "passenger approach rejects invalid negative distances");
}

void verifyPassengerSideOffsets() {
    using namespace openbus::map;
    requireNear(mapTrafficPassengerSideSign(false), 1.0,
                "right-hand traffic boards on the right side of travel");
    requireNear(mapTrafficPassengerSideSign(true), -1.0,
                "left-hand traffic boards on the left side of travel");
    requireNear(mapTrafficPassengerCurbOffsetMeters(false, 0.2, 2.0, 0.35), 1.55,
                "right-hand passenger curb offset includes lane and vehicle width");
    requireNear(mapTrafficPassengerCurbOffsetMeters(true, -0.2, 2.0, 0.35), -1.55,
                "left-hand passenger curb offset includes lane and vehicle width");
    MapTrafficPose busPose;
    busPose.headingRadians = 0.0;
    const auto rightHandDoorQueue = openbus::app::passengerDoorQueuePose(
        busPose, 0.0, 2.0, false, 0);
    const auto leftHandDoorQueue = openbus::app::passengerDoorQueuePose(
        busPose, 0.0, 2.0, true, 0);
    require(rightHandDoorQueue.position[0] > busPose.position[0] &&
                leftHandDoorQueue.position[0] < busPose.position[0],
            "live door-queue placement switches passenger sides with traffic handedness");
    const auto rightHandCurb = openbus::app::passengerCurbPose(busPose, false, 0.2, 2.0);
    const auto leftHandCurb = openbus::app::passengerCurbPose(busPose, true, -0.2, 2.0);
    require(rightHandCurb.position[0] > busPose.position[0] &&
                leftHandCurb.position[0] < busPose.position[0],
            "live bus-stop curb placement switches passenger sides with traffic handedness");
    const auto rightHandStopQueue =
        openbus::app::passengerStopCallQueuePose(busPose, false, 0, 2.0);
    const auto leftHandStopQueue =
        openbus::app::passengerStopCallQueuePose(busPose, true, 0, 2.0);
    require(rightHandStopQueue.position[0] > busPose.position[0] &&
                leftHandStopQueue.position[0] < busPose.position[0],
            "live stop-call queue placement switches passenger sides with traffic handedness");
    const auto northboundRight = mapSplineRightOffset(0.0, 1.0);
    requireNear(northboundRight[0], 1.0,
                "northbound passenger curb offset points east on map coordinates");
    requireNear(northboundRight[1], 0.0,
                "northbound passenger curb offset does not shift along the road");
    const auto eastboundRight = mapSplineRightOffset(std::numbers::pi / 2.0, 1.0);
    requireNear(eastboundRight[0], 0.0,
                "eastbound passenger curb offset does not shift along the road");
    requireNear(eastboundRight[1], -1.0,
                "eastbound passenger curb offset points south on map coordinates");
    const auto eastboundCurbOffset =
        mapTrafficPassengerWorldOffset(false, std::numbers::pi / 2.0, 1.0, 0.0);
    requireNear(eastboundCurbOffset[0], 0.0, "eastbound curb offset does not shift along the road");
    requireNear(eastboundCurbOffset[1], -1.0, "eastbound right-side curb offset points south");
    {
        MapSceneryPose scenery;
        scenery.x = 100.0;
        scenery.y = 200.0;
        scenery.z = 3.0;
        scenery.rotationDegrees[0] = 90.0;
        scenery.rotationCount = 3;
        const auto pose = mapTrafficSceneryPassengerPose(scenery, {1.0, 2.0, 0.5}, 0.25, 30.0);
        requireNear(pose.position[0], 102.0, "passenger position follows editor object rotation");
        requireNear(pose.position[1], 199.0, "passenger position follows editor object origin");
        requireNear(pose.position[2], 3.75, "passenger position includes authored seat height");
        requireNear(pose.headingRadians, 2.0 * std::numbers::pi / 3.0,
                    "passenger heading combines editor and authored rotations");
        scenery.rotationDegrees[1] = 90.0;
        const auto pitched = mapTrafficSceneryPassengerPose(scenery, {0.0, 0.0, 0.0}, 1.0, 0.0);
        const auto transformedUp = transformMapSceneryVector(scenery, {0.0, 0.0, 1.0});
        requireNear(pitched.position[0], scenery.x + transformedUp[0],
                    "seat height follows tilted editor object x axis");
        requireNear(pitched.position[1], scenery.y + transformedUp[1],
                    "seat height follows tilted editor object y axis");
        requireNear(pitched.position[2], scenery.z + transformedUp[2],
                    "seat height follows tilted editor object z axis");
    }
    {
        MapTrafficPose firstPosition;
        firstPosition.position = {36.9, 191.8, 0.25};
        MapTrafficPose secondPosition;
        secondPosition.position = {15.1, 195.8, 0.25};
        MapTrafficPose thirdPosition;
        thirdPosition.position = {24.9, 170.0, 0.25};
        const std::vector<MapPassengerStopAnchor> stops = {
            {8318690, {33.79, 192.28, 0.1}}, {8318798, {16.41, 197.22, 0.1}},
            {8318801, {26.43, 175.47, 0.1}}, {100, {100.0, 100.0, 20.0}}};
        const std::vector<MapPassengerWaitingArea> areas = {
            {8318803, {24.86, 170.03, 0.25}, {thirdPosition}},
            {8318692, {36.98, 191.76, 0.25}, {firstPosition}},
            {8318802, {15.07, 195.78, 0.25}, {secondPosition}},
            {999, {100.0, 100.0, 0.0}, {firstPosition}},
            {1000, {200.0, 200.0, 0.0}, {firstPosition}}};
        const auto assigned = mapTrafficAssignPassengerPositions(stops, areas);
        require(assigned.size() == 3 && assigned.at(8318690)[0].position == firstPosition.position &&
                    assigned.at(8318798)[0].position == secondPosition.position &&
                    assigned.at(8318801)[0].position == thirdPosition.position,
                "BRT waiting areas belong to the nearest nearby stop on the same level");
        require(mapTrafficAssignPassengerPositions({{42, {0.0, 0.0, 0.0}}}, {}).empty(),
                "a stop without an authored waiting area has no generated passenger positions");
        const auto ordered = mapTrafficAssignPassengerPositions(
            {{20, {0.0, 0.0, 0.0}}, {10, {2.0, 0.0, 0.0}}},
            {{4, {1.0, 0.0, 0.0}, {secondPosition}},
             {3, {1.0, 0.0, 0.0}, {firstPosition}}});
        require(ordered.size() == 1 && ordered.at(10).size() == 2 &&
                    ordered.at(10)[0].position == firstPosition.position &&
                    ordered.at(10)[1].position == secondPosition.position,
                "equidistant stops and multiple waiting areas are assigned deterministically");
        const std::array<std::array<double, 3>, 8> areaBounds = {{
            {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 4.0, 0.0}, {2.0, 4.0, 0.0},
            {0.0, 0.0, 2.0}, {2.0, 0.0, 2.0}, {0.0, 4.0, 2.0}, {2.0, 4.0, 2.0}}};
        const std::vector<MapTrafficPose> authored = {
            {.position = {0.5, 0.5, 0.0}, .headingRadians = 0.2},
            {.position = {1.5, 3.5, 0.0}, .headingRadians = 0.4}};
        const auto expanded = mapTrafficAssignPassengerPositions(
            {{55, {10.0, 10.0, 0.0}}},
            {{8, {10.1, 10.0, 0.0}, authored, areaBounds}}, {{55, 12}});
        require(expanded.size() == 1 && expanded.at(55).size() == 12 &&
                    expanded.at(55)[0].position == authored[0].position &&
                    expanded.at(55)[1].position == authored[1].position,
                "waiting areas provide authored and excess passenger positions");
        for (std::size_t index = authored.size(); index < expanded.at(55).size(); ++index) {
            const auto& position = expanded.at(55)[index].position;
            require(position[0] >= 0.0 && position[0] <= 2.0 && position[1] >= 0.0 &&
                        position[1] <= 4.0 && position[2] == 0.0,
                    "excess waiting passengers stay within the authored area bounds");
            require(std::none_of(expanded.at(55).begin(),
                                 expanded.at(55).begin() + static_cast<std::ptrdiff_t>(index),
                                 [&](const MapTrafficPose& existing) {
                                     return existing.position == position;
                                 }),
                    "generated passenger positions do not duplicate occupied slots");
        }
    }
}

void verifyPassengerDoorGating() {
    using namespace openbus::map;
    MapPassengerServiceRuntime service(1);
    service.setWaitingPassengers(10, 1);
    require(service.arrive({.stopId = 10, .dwellSeconds = 1.5, .nextStopId = 20}),
            "door-gating fixture starts passenger service");
    require(service.remainingDwellSeconds() == 1.5,
            "passenger service exposes its initial remaining dwell time");
    service.advance(0.75, false, true);
    require(service.waitingPassengers(10) == 1 && service.onboardPassengerCount() == 0 &&
                service.passengerStopRequestSequence() == 0 &&
                service.remainingDwellSeconds() == 0.75,
            "closed entry doors prevent boarding and stop requests");
    service.advance(0.75, true, true);
    require(service.waitingPassengers(10) == 0 && service.onboardPassengerCount() == 1 &&
                service.passengerStopRequestSequence() == 0,
            "opening an entry door allows the queued passenger to board");
    service.requestStopForPassengers(20, 200.01);
    service.requestStopForPassengers(30, 0.0);
    require(service.passengerStopRequestSequence() == 0,
            "a passenger does not request a distant or unrelated stop");
    service.requestStopForPassengers(20, 200.0);
    service.requestStopForPassengers(20, 0.0);
    require(service.passengerStopRequestSequence() == 1,
            "a passenger requests their stop once within the 200-metre boundary");
    bool rejectedInvalidDistance = false;
    try {
        service.requestStopForPassengers(20, -1.0);
    } catch (const std::invalid_argument&) {
        rejectedInvalidDistance = true;
    }
    require(rejectedInvalidDistance, "stop requests reject invalid distance inputs");

    require(service.arrive({.stopId = 20, .dwellSeconds = 0.75, .nextStopId = 30}),
            "door-gating fixture reaches the passenger destination");
    service.advance(0.75, true, false);
    require(service.alightingPassenger() && service.onboardPassengerCount() == 1 &&
                service.dwelling(),
            "closed exit doors pause alighting and keep the vehicle at the stop");
    service.advance(0.75, true, true);
    require(!service.alightingPassenger() && service.onboardPassengerCount() == 0 &&
                !service.dwelling(),
            "opening an exit door resumes and completes alighting");

    MapPassengerServiceRuntime queuedAlighting(3);
    queuedAlighting.setWaitingPassengers(40, 3);
    require(queuedAlighting.arrive({.stopId = 40, .dwellSeconds = 2.25, .nextStopId = 50}),
            "queued alighting fixture boards its passengers");
    queuedAlighting.advance(2.25);
    require(queuedAlighting.arrive({.stopId = 50, .dwellSeconds = 5.0, .nextStopId = 60}),
            "queued alighting fixture reaches their destination");
    require(queuedAlighting.alightingSeatIndex() == 0 &&
                queuedAlighting.queuedAlightingSeatIndices() ==
                    std::vector<std::size_t>{1, 2},
            "alighters retain FIFO seat order");
    queuedAlighting.setPassengerAnimationDuration(3.0);
    queuedAlighting.setAlightingDoorWaitProgress(0.8);
    queuedAlighting.setQueuedAlightingPassengerAnimation(1, 3.0, 0.2);
    queuedAlighting.setQueuedAlightingPassengerAnimation(2, 3.0, 0.4);
    queuedAlighting.advance(0.3, true, false, false, true, nullptr, true);
    require(queuedAlighting.alightingProgressForSeat(1) > 0.0 &&
                queuedAlighting.alightingProgressForSeat(1) < 0.2 &&
                queuedAlighting.alightingProgressForSeat(2) > 0.0 &&
                queuedAlighting.alightingProgressForSeat(2) < 0.4,
            "queued alighters walk toward the exit while waiting for the closed door");
    queuedAlighting.setQueuedAlightingPassengerAnimation(1, 3.0, 0.1);
    queuedAlighting.advance(1.0, true, false, false, true, nullptr, true);
    const double firstQueuedProgress = queuedAlighting.alightingProgressForSeat(1);
    require(std::abs(firstQueuedProgress - 0.2) < 1.0e-9 &&
                std::abs(queuedAlighting.alightingProgressForSeat(2) - 0.4) < 1.0e-9,
            "queued alighters wait at their spaced positions until the exit opens");
    queuedAlighting.advance(1.7, true, true, false, true, nullptr, true);
    require(queuedAlighting.alightingSeatIndex() == 1 &&
                std::abs(queuedAlighting.alightingProgress() - firstQueuedProgress) < 1.0e-9 &&
                queuedAlighting.queuedAlightingSeatIndices() ==
                    std::vector<std::size_t>{2},
            "the first queued alighter is promoted with their progress preserved");
}

void verifyPassengerServiceRetirement() {
    using namespace openbus::map;
    {
        auto leadDefinition = std::make_shared<SharedVehicleDefinition>();
        leadDefinition->vehicleConfiguration.passengerPositions.resize(2);
        leadDefinition->vehicleConfiguration.passengerPathLinks = {{0, 1, false}};
        auto trailerDefinition = std::make_shared<SharedVehicleDefinition>();
        trailerDefinition->vehicleConfiguration.passengerPositions.resize(3);
        trailerDefinition->vehicleConfiguration.passengerPathLinks = {{0, 1, false}};
        openbus::app::vehicle::PassengerState articulatedState(leadDefinition);
        articulatedState.appendSection(trailerDefinition, nullptr);
        require(articulatedState.service.seatCount() == 5 &&
                    articulatedState.sectionIndexForSeat(1) == 0 &&
                    articulatedState.sectionIndexForSeat(2) == 1 &&
                    articulatedState.localSeatIndex(4) == 2 &&
                    articulatedState.globalPathLinkIndex(1, 0) == 1,
                "articulated passenger state maps trailer seats and links after lead indices");

        VehicleConfig leadCabin;
        leadCabin.passengerPathPoints = {{0, {0.0, 0.0, 0.0}}, {1, {0.0, 1.0, 0.0}}};
        leadCabin.passengerPathLinks = {{0, 1, false}};
        leadCabin.passengerEntryPathPoints = {0};
        leadCabin.passengerExitPathPoints = {0};
        leadCabin.passengerPathPointToPreviousVehicle = 1;
        VehicleConfig trailerCabin;
        trailerCabin.passengerPathPoints = {{0, {0.0, -1.0, 0.0}}, {1, {0.0, 0.0, 0.0}}};
        trailerCabin.passengerPathLinks = {{0, 1, false}};
        trailerCabin.passengerPathPointToNextVehicle = 0;
        MapTrafficPose leadPose;
        MapTrafficPose trailerPose;
        trailerPose.position = {0.0, 2.0, 0.0};
        const std::vector<openbus::app::PassengerCabinSectionPose> cabins = {
            {&leadCabin, leadPose}, {&trailerCabin, trailerPose}};
        const auto boardingPath = openbus::app::passengerCabinTravelPath(
            cabins, 0, {-0.5, 0.0, 0.0}, 1, {0.0, 0.0, 0.0}, true, 0, 0);
        const auto alightingPath = openbus::app::passengerCabinTravelPath(
            cabins, 1, {0.0, 2.0, 0.0}, 0, {0.0, -0.5, 0.0}, false, 0, 0);
        require(!boardingPath.positions.empty() && boardingPath.doorPointIndex.has_value() &&
                    std::ranges::find(boardingPath.segmentLinkIndices,
                                      std::optional<std::size_t>{0}) !=
                        boardingPath.segmentLinkIndices.end() &&
                    std::ranges::find(boardingPath.segmentLinkIndices,
                                      std::optional<std::size_t>{1}) !=
                        boardingPath.segmentLinkIndices.end() &&
                    !alightingPath.positions.empty() &&
                    std::ranges::find(alightingPath.segmentLinkIndices,
                                      std::optional<std::size_t>{0}) !=
                        alightingPath.segmentLinkIndices.end() &&
                    std::ranges::find(alightingPath.segmentLinkIndices,
                                      std::optional<std::size_t>{1}) !=
                        alightingPath.segmentLinkIndices.end(),
                "articulated passenger paths cross reciprocal cabin links in both directions");
    }

    MapPassengerServiceRuntime service(2);
    service.setWaitingPassengers(10, 1);
    require(service.arrive({.stopId = 10, .dwellSeconds = 0.75, .nextStopId = 20}),
            "retirement fixture begins the first stop");
    service.advance(0.75);
    require(service.onboardPassengerCount() == 1, "retirement fixture boards a passenger");
    service.setWaitingPassengers(15, 2);
    require(service.arrive({.stopId = 15, .dwellSeconds = 2.0, .nextStopId = 30}),
            "retirement fixture begins the next stop");
    service.advance(0.25);
    require(service.boardingPassenger() && service.waitingPassengers(15) == 1,
            "a passenger is boarding when retirement begins");
    service.endServiceAtCurrentStop();
    require(!service.acceptsBoarding() && !service.boardingPassenger() &&
                service.waitingPassengers(15) == 2 && service.alightingPassenger(),
            "retirement returns the boarding passenger to the queue and unloads onboard riders");
    service.endServiceAtCurrentStop();
    service.advance(1.0, true, false);
    require(service.onboardPassengerCount() == 1 && service.waitingPassengers(15) == 2,
            "retirement respects closed exit doors and does not board waiting passengers");
    service.advance(2.0, true, true);
    require(service.onboardPassengerCount() == 0 && service.waitingPassengers(15) == 2 &&
                !service.dwelling(),
            "retirement unloads all passengers without consuming the shared queue");

    MapPassengerServiceRuntime enRoute(2);
    enRoute.setWaitingPassengers(10, 2);
    require(enRoute.arrive({.stopId = 10, .dwellSeconds = 1.5, .nextStopId = 20}),
            "en-route retirement fixture begins boarding");
    enRoute.advance(1.5);
    openbus::map::MapTrafficPassengerStop nextStop;
    nextStop.stopId = 15;
    nextStop.dwellSeconds = 1.0;
    openbus::map::MapTrafficPassengerStop terminus;
    terminus.stopId = 30;
    openbus::app::ScheduledBusState bus;
    bus.passengerStops = openbus::app::PassengerStops({nextStop, terminus});
    const auto normalStop = openbus::app::scheduledBusStopService(bus, enRoute);
    require(normalStop.nextStopId == 30 && normalStop.passengersAlighting == 0,
            "non-retiring service keeps its normal stop behavior");
    bus.scheduledServiceCancelled = true;
    const auto retirementStop = openbus::app::scheduledBusStopService(bus, enRoute);
    require(retirementStop.nextStopId == 0 && retirementStop.passengersAlighting == 2,
            "retiring service unloads every onboard passenger at the next stop");
    enRoute.setWaitingPassengers(15, 3);
    require(enRoute.arrive(retirementStop), "retiring bus arrives at the next stop");
    enRoute.advance(3.0);
    require(enRoute.onboardPassengerCount() == 0 && enRoute.waitingPassengers(15) == 3 &&
                !enRoute.dwelling(),
            "en-route retirement unloads everyone without boarding from the stop queue");
}

void verifyPassengerStopDepartureHandshake() {
    {
        openbus::app::ScheduledBusState bus;
        bus.scheduledTripActive = true;
        require(!openbus::app::scheduledBusWaitingForPassengers(bus),
                "a bus stopped between passenger calls is still eligible for stuck cleanup");
        bus.passengerStopArrived = true;
        require(openbus::app::scheduledBusWaitingForPassengers(bus),
                "passenger service must not count toward the deadlock timeout");
        openbus::map::MapPassengerServiceRuntime service(1);
        require(service.arrive({.stopId = 10, .dwellSeconds = 20.0}),
                "long-dwell fixture arrives at a passenger stop");
        for (int second = 0; second < 20; ++second) {
            require(service.dwelling() &&
                        openbus::app::scheduledBusWaitingForPassengers(bus),
                    "a valid dwell longer than the 15-second stuck timeout stays exempt");
            service.advance(1.0);
        }
        require(!service.dwelling(), "long passenger dwell eventually completes");
        bus.passengerStopDepartureRequested = true;
        require(openbus::app::scheduledBusWaitingForPassengers(bus),
                "waiting for the door-close handshake remains a legitimate stop");
        openbus::app::beginScheduledBusRetirementRun(bus);
        require(!openbus::app::scheduledBusWaitingForPassengers(bus),
                "a retirement run no longer inherits the passenger-wait exemption");
        bus.passengerStopArrived = true;
        openbus::app::finishScheduledBusTrip(bus, 0.0);
        require(!openbus::app::scheduledBusWaitingForPassengers(bus),
                "an inactive trip cannot suppress stuck detection");
    }
    using namespace openbus::map;
    require(mapTrafficPassengerStopDepartureAction(false, false, false, 1.0) ==
                    MapTrafficPassengerStopDepartureAction::None &&
                mapTrafficPassengerStopDepartureAction(true, true, false, 1.0) ==
                    MapTrafficPassengerStopDepartureAction::None,
            "departure is not requested before arrival or while passenger service is active");
    require(mapTrafficPassengerStopDepartureAction(true, false, false, 1.0) ==
                MapTrafficPassengerStopDepartureAction::RequestDeparture,
            "completed passenger service requests script-controlled door closure");
    require(mapTrafficPassengerStopDepartureAction(true, false, true, -1.0) ==
                    MapTrafficPassengerStopDepartureAction::None &&
                mapTrafficPassengerStopDepartureAction(true, false, true, 1.0) ==
                    MapTrafficPassengerStopDepartureAction::None,
            "the bus remains at the stop until its script clears the departure state");
    require(mapTrafficPassengerStopDepartureAction(true, false, true, 0.0) ==
                MapTrafficPassengerStopDepartureAction::ResumeRoute,
            "the bus resumes only after its script signals that departure can proceed");
    require(mapTrafficPassengerStopDepartureAction(true, false, true, -1.0, true) ==
                    MapTrafficPassengerStopDepartureAction::None &&
                mapTrafficPassengerStopDepartureAction(true, false, true, 1.0, true) ==
                    MapTrafficPassengerStopDepartureAction::None &&
                mapTrafficPassengerStopDepartureAction(true, false, true, 0.0, true) ==
                    MapTrafficPassengerStopDepartureAction::BeginRetirementRun,
            "a conflicting AI bus leaves the stop after the script closes its doors");
    require(mapTrafficPlayerTripMatchesScheduledRoute("line12", "line12", false) &&
                !mapTrafficPlayerTripMatchesScheduledRoute("line12", "other", false) &&
                !mapTrafficPlayerTripMatchesScheduledRoute("", "", false) &&
                !mapTrafficPlayerTripMatchesScheduledRoute("line12", "line12", true),
            "takeover matches the selected trip route without departure-time checks");
    openbus::app::ScheduledBusState bus;
    bus.suppressedDeparture = openbus::app::ScheduledDepartureSuppression{1, 120.0};
    bus.nextScheduledDepartureIndex = 0;
    bus.nextScheduledDepartureElapsedSeconds = 60.0;
    require(!openbus::app::shouldSuppressScheduledDeparture(bus, 60.0),
            "an earlier unrelated departure is not suppressed");
    bus.nextScheduledDepartureIndex = 1;
    bus.nextScheduledDepartureElapsedSeconds = 120.0;
    require(!openbus::app::shouldSuppressScheduledDeparture(bus, 119.0) &&
                openbus::app::shouldSuppressScheduledDeparture(bus, 120.0),
            "only the selected departure is suppressed when it is due");
    bus.scheduledTripActive = true;
    require(!openbus::app::shouldSuppressScheduledDeparture(bus, 120.0),
            "an active bus cannot dispatch a second trip");
    bus.scheduledTripActive = false;
    bus.nextScheduledDepartureElapsedSeconds += 86400.0;
    require(!openbus::app::shouldSuppressScheduledDeparture(bus, 86520.0),
            "suppression does not repeat on the following day");
    bus.suppressedDeparture.reset();
    bus.nextScheduledDepartureElapsedSeconds = 120.0;
    require(!openbus::app::shouldSuppressScheduledDeparture(bus, 120.0),
            "clearing takeover restores an unconsumed departure");
    bus.scheduledTripActive = true;
    bus.scheduledServiceCancelled = true;
    bus.suppressedDeparture = openbus::app::ScheduledDepartureSuppression{1, 120.0};
    openbus::app::finishScheduledBusTrip(bus, 119.0);
    require(!bus.scheduledTripActive && !bus.scheduledServiceCancelled &&
                bus.suppressedDeparture.has_value(),
            "retiring a bus releases cancellation while preserving a future suppression");
    bus.scheduledTripActive = true;
    openbus::app::finishScheduledBusTrip(bus, 120.0);
    require(!bus.suppressedDeparture,
            "finishing an overlapping trip clears an already missed suppression");
}

void verifyPassengerComponentAllocation() {
    auto definition = std::make_shared<SharedVehicleDefinition>();
    require(!openbus::app::vehicle::makePassengerState(definition, false),
            "a car without passenger configuration has no passenger component");
    const auto emptyBus = openbus::app::vehicle::makePassengerState(definition, true);
    require(emptyBus && emptyBus->service.seatCount() == 0,
            "a scheduled bus without seats still has passenger service");
    definition->vehicleConfiguration.passengerPositions.emplace_back();
    const auto first = openbus::app::vehicle::makePassengerState(definition, false);
    const auto second = openbus::app::vehicle::makePassengerState(definition, false);
    require(first && second && first->service.seatCount() == 1 &&
                &first->configuration() == &second->configuration(),
            "passenger-capable vehicles share immutable cabin geometry");
    require(&first->service != &second->service,
            "each passenger-capable vehicle has independent service state");
}

void verifyPassengerStopSharing() {
    openbus::map::MapTrafficPassengerStop stop;
    stop.stopId = 12;
    stop.routeDistanceMeters = 35.0;
    const openbus::app::PassengerStops catalog({stop});
    const auto matching = openbus::app::PassengerStops::shareIfEqual({stop}, catalog);
    require(&matching.values() == &catalog.values(),
            "identical mapped stops share catalog storage");
    stop.routeDistanceMeters = 36.0;
    const auto different = openbus::app::PassengerStops::shareIfEqual({stop}, catalog);
    require(&different.values() != &catalog.values() &&
                different[0].routeDistanceMeters == 36.0,
            "route-specific stop distances retain separate storage");
    auto actor = std::make_shared<const openbus::map::MapTrafficActor>();
    const std::weak_ptr<const openbus::map::MapTrafficActor> snapshot = actor;
    openbus::app::PassengerStopRouteState route{actor, catalog, {}, {}, {}, {}};
    actor.reset();
    require(!snapshot.expired() && route.actor == snapshot.lock(),
            "passenger routes retain the immutable worker actor snapshot");

    openbus::map::MapTrafficRoute trafficRoute;
    trafficRoute.segments = {
        {{makeSpline(10, 0, 11, 0.0), 0, 0}},
        {{makeSpline(11, 10, 0, 10.0), 0, 0}},
    };
    trafficRoute.cumulativeEndDistances = {10.0, 20.0};
    trafficRoute.totalLength = 20.0;
    openbus::map::MapTrafficPassengerStop first;
    first.stopId = 1;
    first.splineId = 10;
    first.splinePositionMeters = 5.0;
    openbus::map::MapTrafficPassengerStop unmatched;
    unmatched.stopId = 2;
    unmatched.splineId = 99;
    openbus::map::MapTrafficPassengerStop last;
    last.stopId = 3;
    last.splineId = 11;
    std::vector<int> unmatchedIds;
    const auto mapped = openbus::app::mapPassengerStopsToTrafficRoute(
        trafficRoute, {first, unmatched, last},
        [&](const auto& missed) { unmatchedIds.push_back(missed.stopId); });
    require(mapped.size() == 2 && mapped[0].routeDistanceMeters == 5.0 &&
                mapped[1].routeDistanceMeters == 10.0 &&
                mapped[1].passengersAlighting == (std::numeric_limits<std::size_t>::max)() &&
                unmatchedIds == std::vector<int>{2},
            "AI stop projection preserves offsets, order, terminus, and unmatched diagnostics");
    bool invalidRejected = false;
    try {
        first.stopId = 0;
        openbus::app::mapPassengerStopsToTrafficRoute(trafficRoute, {first},
                                                      [](const auto&) {});
    } catch (const std::invalid_argument&) {
        invalidRejected = true;
    }
    require(invalidRejected, "AI stop projection rejects invalid stops");
}

void verifyPlayerTripPolicyLifecycle() {
    using namespace openbus::app;
    ScheduledBusState first;
    ScheduledBusState second;
    first.timetableKey = second.timetableKey = "route";
    first.scheduledDepartureMinutes = second.scheduledDepartureMinutes = {480.0, 490.0};
    first.scheduledDepartureProfileIndices = second.scheduledDepartureProfileIndices = {1, 1};
    first.nextScheduledDepartureElapsedSeconds = second.nextScheduledDepartureElapsedSeconds =
        28800.0;
    std::uint64_t firstGeneration = 0;
    std::uint64_t secondGeneration = 0;
    const std::array targets{PlayerTripPolicyTarget{first, firstGeneration},
                             PlayerTripPolicyTarget{second, secondGeneration}};
    const openbus::map::MapAiTimetableCourseTrip trip{"route", 1, 480.0};

    applyPlayerTripPolicy(targets, trip, true);
    require(!first.suppressedDeparture && !second.suppressedDeparture && firstGeneration == 0,
            "additional buses leave AI departures unchanged");
    applyPlayerTripPolicy(targets, trip, false);
    require(first.suppressedDeparture && !second.suppressedDeparture && firstGeneration == 1,
            "one matching duplicate departure is selected deterministically");
    clearPlayerTripPolicy(targets);
    require(!first.suppressedDeparture && firstGeneration == 2,
            "releasing a pending takeover invalidates worker decisions");
    applyPlayerTripPolicy(targets, trip, false);
    require(first.suppressedDeparture &&
                first.suppressedDeparture->departureElapsedSeconds == 28800.0,
            "an overdue pending departure can still be taken over");
    require(consumeSuppressedDeparture(first, 0.0, 28801.0) &&
                first.nextScheduledDepartureIndex == 1 &&
                first.nextScheduledDepartureElapsedSeconds == 29400.0 &&
                !first.suppressedDeparture,
            "the selected departure is consumed once and the next trip remains available");
    const std::array firstTarget{PlayerTripPolicyTarget{first, firstGeneration}};
    applyPlayerTripPolicy(firstTarget, trip, false);
    require(!first.suppressedDeparture,
            "pending takeover does not match a different departure time");
    clearPlayerTripPolicy(firstTarget);
    advanceScheduledBusDeparture(first, 0.0, 29400.0);
    require(first.nextScheduledDepartureIndex == 0 &&
                first.nextScheduledDepartureElapsedSeconds == 115200.0 &&
                !consumeSuppressedDeparture(first, 0.0, 115200.0),
            "the same departure runs normally on the following day");
    ScheduledBusState later;
    later.timetableKey = "route";
    later.scheduledDepartureMinutes = {480.0, 490.0};
    later.scheduledDepartureProfileIndices = {1, 1};
    later.nextScheduledDepartureElapsedSeconds = 28800.0;
    later.scheduledTripActive = true;
    std::uint64_t laterGeneration = 0;
    const std::array laterTarget{PlayerTripPolicyTarget{later, laterGeneration}};
    applyPlayerTripPolicy(laterTarget, {"route", 1, 490.0}, false);
    require(later.suppressedDeparture && later.suppressedDeparture->departureIndex == 1 &&
                later.suppressedDeparture->departureElapsedSeconds == 29400.0,
            "selecting a later trip reserves its departure while an earlier trip runs");
    finishScheduledBusTrip(later, 29000.0);
    advanceScheduledBusDeparture(later, 0.0, 28800.0);
    require(consumeSuppressedDeparture(later, 0.0, 29400.0),
            "the later reserved departure is suppressed when it becomes due");
    ScheduledBusState overnight;
    overnight.timetableKey = "route";
    overnight.scheduledDepartureMinutes = {10.0, 1435.0};
    overnight.scheduledDepartureProfileIndices = {1, 1};
    overnight.nextScheduledDepartureIndex = 1;
    overnight.nextScheduledDepartureElapsedSeconds = 86100.0;
    std::uint64_t overnightGeneration = 0;
    const std::array overnightTarget{PlayerTripPolicyTarget{overnight, overnightGeneration}};
    applyPlayerTripPolicy(overnightTarget, {"route", 1, 10.0}, false);
    require(overnight.suppressedDeparture &&
                overnight.suppressedDeparture->departureElapsedSeconds == 87000.0,
            "a selected trip after midnight is reserved after an earlier late-night departure");
    advanceScheduledBusDeparture(overnight, 0.0, 86100.0);
    require(consumeSuppressedDeparture(overnight, 0.0, 87000.0),
            "the overnight selected departure is suppressed when due");

    ScheduledBusState differentPendingProfile;
    differentPendingProfile.timetableKey = "route";
    differentPendingProfile.scheduledDepartureMinutes = {480.0};
    differentPendingProfile.scheduledDepartureProfileIndices = {3};
    differentPendingProfile.nextScheduledDepartureElapsedSeconds = 28800.0;
    std::uint64_t differentPendingProfileGeneration = 0;
    const std::array differentPendingProfileTarget{
        PlayerTripPolicyTarget{differentPendingProfile, differentPendingProfileGeneration}};
    applyPlayerTripPolicy(differentPendingProfileTarget, trip, false);
    require(!differentPendingProfile.suppressedDeparture &&
                differentPendingProfileGeneration == 0,
            "pending takeover does not match a different profile");

    first.scheduledTripActive = true;
    first.activeTimetableDepartureIndex = 1;
    first.activeScheduledDepartureElapsedSeconds = 1.0;
    first.scheduledDepartureProfileIndices[1] = 3;
    second.scheduledTripActive = true;
    second.activeTimetableDepartureIndex = 0;
    second.timetableKey = "other";
    applyPlayerTripPolicy(targets, trip, false);
    require(!first.scheduledServiceCancelled && !second.scheduledServiceCancelled,
            "active buses on unrelated route or departure continue normally");
    second.timetableKey = "route";
    applyPlayerTripPolicy(targets, trip, false);
    require(!first.scheduledServiceCancelled && second.scheduledServiceCancelled &&
                !second.suppressedDeparture,
            "only the active bus matching route, departure time, and profile is retired");
    clearPlayerTripPolicy(targets);
    require(!first.scheduledServiceCancelled && second.scheduledServiceCancelled,
            "an already active takeover remains committed when the player advances");

    ScheduledBusState differentDeparture;
    differentDeparture.timetableKey = "route";
    differentDeparture.scheduledDepartureMinutes = {490.0};
    differentDeparture.scheduledDepartureProfileIndices = {1};
    differentDeparture.scheduledTripActive = true;
    std::uint64_t differentDepartureGeneration = 0;
    const std::array differentDepartureTarget{
        PlayerTripPolicyTarget{differentDeparture, differentDepartureGeneration}};
    applyPlayerTripPolicy(differentDepartureTarget, trip, false);
    require(!differentDeparture.scheduledServiceCancelled,
            "active takeover does not cancel a different departure time");

    ScheduledBusState differentProfile;
    differentProfile.timetableKey = "route";
    differentProfile.scheduledDepartureMinutes = {480.0};
    differentProfile.scheduledDepartureProfileIndices = {3};
    differentProfile.scheduledTripActive = true;
    std::uint64_t differentProfileGeneration = 0;
    const std::array differentProfileTarget{
        PlayerTripPolicyTarget{differentProfile, differentProfileGeneration}};
    applyPlayerTripPolicy(differentProfileTarget, trip, false);
    require(!differentProfile.scheduledServiceCancelled,
            "active takeover does not cancel a different profile");

    openbus::map::MapTrafficPassengerStop firstStop;
    firstStop.routeDistanceMeters = 50.0;
    openbus::map::MapTrafficPassengerStop lastStop;
    lastStop.routeDistanceMeters = 200.0;
    first.passengerStops = PassengerStops({firstStop, lastStop});
    first.passengerStopArrived = true;
    first.passengerStopDepartureRequested = true;
    beginScheduledBusRetirementRun(first);
    require(first.retirementDrivingToTerminus && !first.passengerStopArrived &&
                !first.passengerStopDepartureRequested &&
                first.nextPassengerStopIndex == first.passengerStops.size() &&
                scheduledBusRetirementTerminus(first) == 200.0,
            "after unloading the bus skips intermediate stops and targets the terminus");
    require(!scheduledBusReachedRetirementTerminus(first, 199.9, 0.0, 0.2) &&
                !scheduledBusReachedRetirementTerminus(first, 200.0, 0.5, 0.2) &&
                scheduledBusReachedRetirementTerminus(first, 199.96, 0.0, 0.2),
            "retiring buses despawn only after stopping at the terminus");
    finishScheduledBusTrip(first, 115210.0);
    require(!first.scheduledTripActive && !first.scheduledServiceCancelled &&
                !first.retirementDrivingToTerminus,
            "retirement releases the bus for later departures");
}

void verifyScheduledBusTiming() {
    openbus::app::ScheduledBusState bus;
    openbus::map::MapTrafficActor actor;
    openbus::map::MapTrafficPassengerStop first;
    openbus::map::MapTrafficPassengerStop second;
    first.timetableStationIndex = 0;
    second.timetableStationIndex = 1;
    second.routeDistanceMeters = 100.0;
    bus.passengerStops = openbus::app::PassengerStops({first, second});
    bus.scheduledDepartureProfileIndices = {0};
    openbus::map::MapAiTimetableProfile profile;
    profile.arrivalOffsetSeconds = {0.0, 300.0};
    profile.departureOffsetSeconds = {60.0, 320.0};
    bus.timetableProfiles =
        std::make_shared<const std::vector<openbus::map::MapAiTimetableProfile>>(
            std::vector{profile});
    requireNear(openbus::app::scheduledBusDelaySeconds(bus, actor, 30.0), 0.0,
                "inactive scheduled trips have no delay");
    bus.scheduledTripActive = true;
    requireNear(openbus::app::scheduledBusDelaySeconds(bus, actor, 30.0), 0.0,
                "scheduled dwell time does not count as delay");
    actor.distanceMeters = 50.0;
    requireNear(openbus::app::scheduledBusDelaySeconds(bus, actor, 170.0), -10.0,
                "scheduled travel delay interpolates between stop times");
    actor.distanceMeters = 100.0;
    requireNear(openbus::app::scheduledBusDelaySeconds(bus, actor, 340.0), 20.0,
                "delay after the final stop reflects its departure time");
    bus.activeTimetableDepartureIndex = 1;
    requireNear(openbus::app::scheduledBusDelaySeconds(bus, actor, 340.0), 0.0,
                "missing departure profiles preserve the existing zero delay");

    openbus::app::PassengerStopRouteState playerRoute;
    openbus::map::MapTrafficPassengerStop playerFirst;
    playerFirst.timetableStationIndex = 0;
    openbus::map::MapTrafficPassengerStop playerSecond;
    playerSecond.timetableStationIndex = 1;
    playerRoute.stops = openbus::app::PassengerStops({playerFirst, playerSecond});
    playerRoute.stopPoses = {
        openbus::map::MapTrafficPose{.position = {0.0, 0.0, 0.0}},
        openbus::map::MapTrafficPose{.position = {100.0, 0.0, 0.0}},
    };
    const std::array<double, 3> halfwayPosition = {50.0, 0.0, 0.0};
    const auto playerDelay = openbus::app::playerTimetableDelaySeconds(
        playerRoute, profile, 480.0, 480.0 * 60.0 + 170.0, 0, 1, halfwayPosition, std::nullopt);
    require(playerDelay.has_value(), "player timetable delay requires a valid next stop");
    requireNear(*playerDelay, -10.0, "player trip delay interpolates between stop schedules");
    const auto dwellingDelay = openbus::app::playerTimetableDelaySeconds(
        playerRoute, profile, 480.0, 480.0 * 60.0 + 340.0, 0, 1, halfwayPosition, 1);
    require(dwellingDelay.has_value(), "player timetable dwell delay is available");
    requireNear(*dwellingDelay, 20.0, "player trip delay uses scheduled dwell time");
}

void verifyPlayerTimetableController() {
    using namespace openbus::app;
    openbus::map::MapTrafficPassengerStop stop;
    const PassengerStops stops({stop, stop});
    const auto actor = std::make_shared<const openbus::map::MapTrafficActor>();
    const std::vector<PassengerStopRouteState> routes{
        {actor, stops, "outbound", "line A", {}, {}},
        {actor, stops, "return", "line B", {}, {}},
    };
    const std::vector<openbus::map::MapAiTimetableCourse> courses{
        {"course", {{"outbound", 0, 480.0}, {"unavailable", 0, 500.0},
                    {"return", 0, 520.0}}},
    };
    PlayerTimetableController controller;
    const PlayerTimetableSelection selection{0, 0, 0, 1, true};
    const auto* trip = controller.select(selection, routes, courses);
    require(trip && trip->timetableKey == "outbound" && controller.state &&
                controller.state->nextStopIndex == 1 &&
                controller.state->selection.driveAsAdditionalBus,
            "selection retains the requested course, first stop, and additional-bus mode");
    std::optional<PlayerTimetableStopVisitLatch> stopVisitLatch{
        PlayerTimetableStopVisitLatch{1, {10.0, 20.0}}};
    require(!releasePlayerTimetableStopVisit(stopVisitLatch, 1, {60.0, 20.0, 0.0}, 50.0) &&
                stopVisitLatch.has_value() &&
                !releasePlayerTimetableStopVisit(stopVisitLatch, 1, {59.99, 20.0, 0.0}, 50.0),
            "timetable stop remains current while the bus stays within the stop radius");
    require(releasePlayerTimetableStopVisit(stopVisitLatch, 1, {60.01, 20.0, 0.0}, 50.0) == 1 &&
                !stopVisitLatch,
            "timetable stop releases only after the bus drives away");
    trip = controller.advance(routes, courses);
    require(trip && trip->timetableKey == "return" && controller.state &&
                controller.state->selection.courseTripIndex == 2 &&
                controller.state->selection.passengerRouteIndex == 1 &&
                controller.state->nextStopIndex == 0 &&
                controller.state->selection.driveAsAdditionalBus,
            "terminus progression selects the next available course trip");
    controller.state->stopAfterCurrentTrip = true;
    require(!controller.advance(routes, courses) && !controller.state,
            "stop-after-trip ends player timetable service");
    controller.select(selection, routes, courses);
    controller.advance(routes, courses);
    require(!controller.advance(routes, courses) && !controller.state,
            "course end clears player timetable service");
    bool rejectedInvalidStop = false;
    try {
        controller.select(PlayerTimetableSelection{0, 0, 0, 2, false}, routes, courses);
    } catch (const std::out_of_range&) {
        rejectedInvalidStop = true;
    }
    require(rejectedInvalidStop && !controller.state,
            "invalid first stops cannot start timetable service");
    bool rejectedMismatchedRoute = false;
    try {
        controller.select(PlayerTimetableSelection{1, 0, 0, 0, false}, routes, courses);
    } catch (const std::invalid_argument&) {
        rejectedMismatchedRoute = true;
    }
    require(rejectedMismatchedRoute && !controller.state,
            "a selected trip must match its passenger route");
    controller.select(selection, routes, courses);
    require(!controller.select(std::nullopt, routes, courses) && !controller.state,
            "cancellation immediately clears an active timetable selection");

    auto hofStops = stops.values();
    hofStops[0].name = "Central Station";
    hofStops[1].name = "STOP_B";
    const PassengerStopRouteState hofRoute{
        actor, PassengerStops(hofStops), "hof-trip", "0100", {}, {}};
    openbus::config::HofData hof;
    hof.busstops = {{"STOP_A", {"Central Station"}}, {"STOP_B", {"Airport"}}};
    hof.routes = {{"1001", 0, false, {"STOP_A", "STOP_B"}, "Outbound", "100"}};
    openbus::map::MapAiTimetableRoute scheduledRoute;
    scheduledRoute.timetableKey = "hof-trip";
    scheduledRoute.lineName = "100";
    scheduledRoute.scheduledDepartureMinutes = {480.0};
    scheduledRoute.trackEntries = {{1001, 0, 0, 10.0}, {1002, 0, 0, 10.0}};
    openbus::map::MapAiTimetableRoute::Station firstStation;
    firstStation.id = 1;
    firstStation.name = "Central Station";
    openbus::map::MapAiTimetableRoute::Station secondStation;
    secondStation.id = 2;
    secondStation.trackEntryIndex = 1;
    secondStation.name = "STOP_B";
    scheduledRoute.stations = {firstStation, secondStation};
    const auto independentRoute = makePlayerTimetableRoute(
        scheduledRoute, 4, [](const auto& stop) -> std::optional<openbus::map::MapTrafficPose> {
            if (stop.stopId == 2) {
                return std::nullopt;
            }
            return openbus::map::MapTrafficPose{};
        });
    require(!independentRoute.actor && independentRoute.stops.size() == 2 &&
                independentRoute.stopPose(0) && !independentRoute.stopPose(1) &&
                passengerRouteMatchesHof(independentRoute, hof),
            "map schedule and HOF remain selectable without an AI route or all stop geometry");
    require(matchingPlayerTimetableRouteCount({independentRoute}, hof) == 1,
            "HOF auto-matching scores distinct map timetable routes that it can serve");
    openbus::config::HofData unrelatedHof;
    unrelatedHof.routes = {{"9001", 0, false, {"UNRELATED_A", "UNRELATED_B"}, "Other", "900"}};
    require(matchingPlayerTimetableRouteCount({independentRoute}, unrelatedHof) == 0,
            "HOF auto-matching rejects files with no compatible map timetable route");
    const auto vehiclePreferredHof = selectAutomaticVehicleHof(
        {{1, 0}}, AutomaticVehicleHofCandidate{2, 1});
    require(vehiclePreferredHof.depotIndex == 1 && vehiclePreferredHof.selectedForVehicle &&
                vehiclePreferredHof.matchingRouteCount == 0,
            "a unique HOF in the selected vehicle folder takes precedence over map matching");
    const auto routeRankedVehicleHof =
        selectAutomaticVehicleHof({{1, 1}, {2, 2}}, AutomaticVehicleHofCandidate{3, 3});
    require(routeRankedVehicleHof.depotIndex == 2 && routeRankedVehicleHof.selectedForVehicle &&
                routeRankedVehicleHof.matchingRouteCount == 2,
            "multiple vehicle-local HOFs are ranked by map route overlap");
    const auto tiedVehicleHofs =
        selectAutomaticVehicleHof({{1, 2}, {2, 2}}, AutomaticVehicleHofCandidate{3, 1});
    require(tiedVehicleHofs.depotIndex == 3 && !tiedVehicleHofs.selectedForVehicle &&
                tiedVehicleHofs.matchingRouteCount == 1,
            "tied vehicle-local HOFs fall back to the existing global map match");
    const auto globalFallbackHof =
        selectAutomaticVehicleHof({}, AutomaticVehicleHofCandidate{4, 1});
    require(globalFallbackHof.depotIndex == 4 && !globalFallbackHof.selectedForVehicle,
            "maps without vehicle-local HOFs retain global route matching");
    const auto uniqueStandardDepot =
        selectMapStandardDepotHof("HOF SPANDAU", {{5, "Hof Spandau", 0, false}});
    require(uniqueStandardDepot.depotIndex == 5 && !uniqueStandardDepot.selectedForVehicle &&
                !uniqueStandardDepot.ambiguous,
            "map standard-depot names match installed HOF names without case or spacing");
    const auto vehicleStandardDepot =
        selectMapStandardDepotHof("BVG D", {{6, "BVG D", 1, true}, {7, "BVG D", 4, false}});
    require(vehicleStandardDepot.depotIndex == 6 && vehicleStandardDepot.selectedForVehicle &&
                vehicleStandardDepot.matchingRouteCount == 1,
            "a unique standard-depot HOF in the selected bus folder disambiguates duplicates");
    const auto routeRankedStandardDepot = selectMapStandardDepotHof(
        "Cranleigh", {{8, "Cranleigh", 1, false}, {9, "cranleigh", 2, false}});
    require(routeRankedStandardDepot.depotIndex == 9 &&
                routeRankedStandardDepot.matchingRouteCount == 2,
            "duplicate standard-depot names use a unique timetable-route match");
    const auto ambiguousStandardDepot = selectMapStandardDepotHof(
        "shared depot", {{10, "Shared Depot", 1, false}, {11, "shared depot", 1, false}});
    require(!ambiguousStandardDepot.depotIndex && ambiguousStandardDepot.ambiguous,
            "ambiguous standard-depot HOFs fall back instead of selecting arbitrarily");
    const auto missingStandardDepot =
        selectMapStandardDepotHof("missing depot", {{12, "Other depot", 1, false}});
    require(!missingStandardDepot.depotIndex && !missingStandardDepot.ambiguous,
            "an unmatched standard depot leaves the existing automatic selection available");
    require(!selectAutomaticVehicleHof({}, std::nullopt).depotIndex,
            "automatic HOF matching returns no selection when neither policy matches");
    auto unmatchedSameKey = independentRoute;
    auto unmatchedStops = hofStops;
    unmatchedStops[0].name = "Unrelated origin";
    unmatchedStops[1].name = "Unrelated destination";
    unmatchedSameKey.stops = PassengerStops(unmatchedStops);
    unmatchedSameKey.lineName = "900";
    auto differentKey = independentRoute;
    differentKey.timetableKey = "other-trip";
    require(!passengerRouteMatchesHof(unmatchedSameKey, hof),
            "the first variant of the timetable key does not match");
    require(matchingPlayerTimetableRouteCount(
                {unmatchedSameKey, independentRoute, independentRoute, differentKey}, hof) == 2,
            "HOF auto-matching counts distinct keys and checks later variants after a non-match");
    const std::vector<openbus::map::MapAiTimetableCourse> independentCourses{
        {"course", {{"hof-trip", 0, 480.0}}, true}};
    PlayerTimetableCatalog independentCatalog;
    independentCatalog.update({independentRoute}, independentCourses, hof);
    require(independentCatalog.lines.size() == 1 &&
                independentCatalog.lines.front().courses.front().trips.size() == 1,
            "the player catalog includes scheduled trips independent of AI route construction");
    const auto& catalogCourse = independentCatalog.lines.front().courses.front();
    const auto& catalogTrip = catalogCourse.trips.front();
    PlayerTimetableController independentController;
    const auto* selectedIndependentTrip = independentController.select(
        PlayerTimetableSelection{catalogTrip.routeIndex, catalogCourse.courseIndex,
                                 catalogTrip.tripIndex, 0, false},
        {independentRoute}, independentCourses);
    require(selectedIndependentTrip != nullptr &&
                selectedIndependentTrip->timetableKey == independentRoute.timetableKey &&
                independentController.state.has_value(),
            "a HOF-matched trip can be selected without an AI route or located geometry for every "
            "stop");
    PassengerNetwork network;
    openbus::map::MapAiTrafficData traffic;
    traffic.timetableRoutes.push_back(scheduledRoute);
    const auto report = network.registerTimetables(
        traffic, 4, [](const auto& stop) -> std::optional<openbus::map::MapTrafficPose> {
            if (stop.stopId == 2) {
                return std::nullopt;
            }
            return openbus::map::MapTrafficPose{};
        });
    require(report.missingStops == 1 && report.routesWithMissingStops == 1 &&
                report.routesWithoutStops == 0 && network.findRouteIndex("hof-trip") == 0 &&
                network.queues.at(1) == 4 && !network.queues.contains(2),
            "registration reports missing locations and initializes only located stops");
    openbus::map::MapAiTrafficData stopOnlyTraffic;
    stopOnlyTraffic.busStops = {{"Alpha", 0, 10, {}}, {"Beta", 0, 11, {}},
                                {"Gamma", 0, 12, {}}};
    openbus::map::MapAiPassengerTimetable stopOnlyTimetable;
    stopOnlyTimetable.timetableKey = "stop-only";
    stopOnlyTimetable.lineName = "42";
    stopOnlyTimetable.stationIds = {10, 11, 12};
    stopOnlyTimetable.scheduledDepartureMinutes = {480.0};
    stopOnlyTraffic.passengerTimetables.push_back(stopOnlyTimetable);
    auto sharedDrivingTimetable = scheduledRoute;
    sharedDrivingTimetable.timetableKey = "stop-only";
    stopOnlyTraffic.timetableRoutes.push_back(sharedDrivingTimetable);
    require(scheduledPlayerTimetableKeys(stopOnlyTraffic) == std::vector<std::string>{"stop-only"},
            "scheduled route keys include passenger timetables without duplicating driving routes");
    stopOnlyTraffic.timetableRoutes.clear();
    openbus::map::MapAiStationLink partialLink;
    partialLink.fromStopId = 10;
    partialLink.toStopId = 11;
    partialLink.entries = {{100, 1, 0, 20.0, {}}};
    stopOnlyTraffic.stationLinks.push_back(partialLink);
    PassengerNetwork stopOnlyNetwork;
    const auto stopOnlyReport = stopOnlyNetwork.registerTimetables(
        stopOnlyTraffic, 4, [](const auto&) -> std::optional<openbus::map::MapTrafficPose> {
            return openbus::map::MapTrafficPose{};
        });
    require(stopOnlyNetwork.routes.size() == 1 &&
                stopOnlyNetwork.routes[0].stops.size() == 3 &&
                stopOnlyNetwork.routes[0].stops[0].name == "Alpha" &&
                stopOnlyNetwork.routes[0].stops[2].name == "Gamma" &&
                stopOnlyNetwork.routes[0].stopPose(0) && stopOnlyNetwork.routes[0].stopPose(1) &&
                !stopOnlyNetwork.routes[0].stopPose(2) &&
                stopOnlyNetwork.routes[0].stops[1].splinePositionMeters == 20.0 &&
                stopOnlyReport.missingStops == 1 && stopOnlyReport.routesWithoutStops == 0,
            "station-only trips register without complete links and use each available link");
    const auto firstStopPose = stopOnlyNetwork.routes[0].stopPose(0);
    require(firstStopPose.has_value(), "first line stop has a route pose");
    const auto anyLineStop = stopOnlyNetwork.findNearestStop(
        firstStopPose->position, firstStopPose->headingRadians, 0, 0);
    const auto nextScheduledStop = stopOnlyNetwork.findNearestStop(
        firstStopPose->position, firstStopPose->headingRadians, 0, 1);
    require(anyLineStop.stopIndex == 0 && nextScheduledStop.stopIndex == 1,
            "proximity lookup can consider earlier line stops independently of service order");
    stopOnlyTraffic.stationLinks.clear();
    PassengerNetwork unlocatedNetwork;
    const auto unlocatedReport = unlocatedNetwork.registerTimetables(
        stopOnlyTraffic, 4, [](const auto&) -> std::optional<openbus::map::MapTrafficPose> {
            throw std::logic_error("an unlocated stop must not invoke the pose resolver");
        });
    openbus::config::HofData stopOnlyHof;
    stopOnlyHof.routes = {{"4201", 0, false, {"Alpha", "Beta", "Gamma"}, "Outbound", "42"}};
    const std::vector<openbus::map::MapAiTimetableCourse> stopOnlyCourses{
        {"course", {{"stop-only", 0, 480.0}}, true}};
    PlayerTimetableCatalog stopOnlyCatalog;
    stopOnlyCatalog.update(unlocatedNetwork.routes, stopOnlyCourses, stopOnlyHof);
    PlayerTimetableController stopOnlyController;
    require(unlocatedReport.routesWithoutStops == 1 && unlocatedNetwork.routes.size() == 1 &&
                stopOnlyCatalog.lines.size() == 1 &&
                stopOnlyController.select({PlayerTimetableSelection{0, 0, 0, 2, false}},
                                          unlocatedNetwork.routes, stopOnlyCourses),
            "trips with existing but unlocated stops remain selectable");
    auto missingStopTraffic = stopOnlyTraffic;
    missingStopTraffic.busStops.pop_back();
    PassengerNetwork missingStopNetwork;
    const auto missingStopReport = missingStopNetwork.registerTimetables(
        missingStopTraffic, 4, [](const auto&) -> std::optional<openbus::map::MapTrafficPose> {
            return std::nullopt;
        });
    require(missingStopNetwork.routes.empty() && missingStopReport.routesMissingStopDefinitions == 1 &&
                missingStopReport.missingStopDefinitionExamples.find("stop ID 12") !=
                    std::string::npos,
            "missing stop definitions are diagnosed instead of inventing a stop name");
    auto ambiguousStopTraffic = stopOnlyTraffic;
    ambiguousStopTraffic.busStops.push_back(ambiguousStopTraffic.busStops.back());
    PassengerNetwork ambiguousStopNetwork;
    require(ambiguousStopNetwork.registerTimetables(
                ambiguousStopTraffic, 4,
                [](const auto&) -> std::optional<openbus::map::MapTrafficPose> {
                    return std::nullopt;
                }).routesMissingStopDefinitions == 1 &&
                ambiguousStopNetwork.routes.empty(),
            "ambiguous stop IDs are not resolved arbitrarily");
    auto authoredStopTraffic = stopOnlyTraffic;
    authoredStopTraffic.busStops.clear();
    auto& authoredStops = authoredStopTraffic.passengerTimetables[0].stationRecords;
    authoredStops = {openbus::map::MapAiTimetableRoute::Station{10, 0, "Alpha", 0, {}, {}},
                     openbus::map::MapAiTimetableRoute::Station{11, 0, "Beta", 0, {}, {}},
                     openbus::map::MapAiTimetableRoute::Station{12, 0, "Gamma", 0, {}, {}}};
    PassengerNetwork authoredStopNetwork;
    require(authoredStopNetwork.registerTimetables(
                authoredStopTraffic, 4,
                [](const auto&) -> std::optional<openbus::map::MapTrafficPose> {
                    return std::nullopt;
                }).routesWithoutStops == 1 &&
                authoredStopNetwork.routes.size() == 1,
            "explicit timetable stops register without Busstops.cfg or road links");
    network.queues.at(1) = 2;
    network.initializeQueues(independentRoute.stops.values());
    require(network.queues.at(1) == 2 && network.initialQueues.at(1) == 4 &&
                network.queues.at(2) == 4,
            "shared stops preserve existing passenger queues");
    const auto nearby = network.findNearestStop({0.0, 0.0, 0.0}, 0.0, 0, 0);
    require(nearby.routeIndex == 0 && nearby.stopIndex == 0 && nearby.distanceMeters == 0.0,
            "nearest stop honors route and heading");
    const auto editorNearby = network.findNearestStop(
        {10.0, 0.0, 0.0}, 0.0, std::nullopt, 0,
        [](const auto& stop) -> std::optional<std::array<double, 3>> {
            return stop.stopId == 1 ? std::optional{std::array<double, 3>{10.0, 0.0, 0.0}}
                                    : std::nullopt;
        });
    require(editorNearby.stopIndex == 0 && editorNearby.distanceMeters == 0.0,
            "nearest stop uses the editor position when available");
    require(!std::isfinite(network.findNearestStop({0.0, 0.0, 0.0}, std::numbers::pi, 0, 0)
                               .distanceMeters) &&
                !std::isfinite(network.findNearestStop({0.0, 0.0, 0.0}, 0.0, 0, 1)
                                   .distanceMeters) &&
                !nextLocatedPassengerStop(network.routes[0], 1),
            "wrong directions, earlier stops, and unlocated stops are excluded");
    auto editorOnlyRoute = network.routes[0];
    editorOnlyRoute.stopPoses.assign(editorOnlyRoute.stops.size(), std::nullopt);
    const auto editorOnlyStopIndex = nextPassengerStopWithPosition(
        editorOnlyRoute, 1, [](const auto& stop) -> std::optional<std::array<double, 3>> {
            return stop.stopId == 2 ? std::optional{std::array<double, 3>{10.0, 0.0, 0.0}}
                                    : std::nullopt;
        });
    require(editorOnlyStopIndex == std::optional<std::size_t>{1},
            "editor-only bus-stop positions locate stops without route poses");
    auto placeholderHof = hof;
    placeholderHof.routes.front().line = "XXX";
    PlayerTimetableCatalog placeholderCatalog;
    placeholderCatalog.update({independentRoute}, independentCourses, placeholderHof);
    require(placeholderCatalog.lines.size() == 1 &&
                placeholderCatalog.lines.front().name == "100",
            "an HOF placeholder line displays the map's public line instead of XXX");
    auto tripKeyOnlyRoute = independentRoute;
    tripKeyOnlyRoute.lineName = tripKeyOnlyRoute.timetableKey;
    require(passengerRouteDisplayLine(tripKeyOnlyRoute, placeholderHof.routes.front()) == "XXX",
            "an internal trip key is not displayed as a public line");
    require(passengerRouteMatchesHof(hofRoute, hof),
            "HOF matching uses the line and ordered stop identifiers or display names");
    auto tripKeyLine = hofRoute;
    tripKeyLine.lineName = "outbound-trip-key";
    require(passengerRouteHofRoute(tripKeyLine, hof) &&
                passengerRouteHofRoute(tripKeyLine, hof)->line == "100",
            "HOF supplies the public line when a map uses a trip key as its line label");
    auto ambiguousHof = hof;
    ambiguousHof.routes.push_back(
        {"1011", 0, false, {"STOP_A", "STOP_B"}, "Other line", "101"});
    require(!passengerRouteMatchesHof(tripKeyLine, ambiguousHof),
            "ambiguous HOF lines cannot be inferred from a trip key");
    require(passengerRouteMatchesHof(hofRoute, ambiguousHof),
            "an authored line disambiguates identical HOF stop sequences");
    auto extendedHof = hof;
    extendedHof.busstops.push_back({"STOP_MID", {"Midtown"}});
    extendedHof.routes[0].busstopIdents = {"STOP_A", "STOP_A", "STOP_MID", "STOP_B"};
    require(passengerRouteMatchesHof(hofRoute, extendedHof),
            "a scheduled partial route matches an ordered subset of its HOF stops");
    auto reversePartialRoute = hofRoute;
    auto reversePartialStops = hofStops;
    std::ranges::reverse(reversePartialStops);
    reversePartialRoute.stops = PassengerStops(std::move(reversePartialStops));
    require(!passengerRouteMatchesHof(reversePartialRoute, extendedHof),
            "partial HOF stop matching still distinguishes route direction");
    openbus::config::HofData destinationOnlyHof;
    destinationOnlyHof.termini = {{7, {"Central Hub"}}};
    destinationOnlyHof.routes = {{"7001", 7, true, {}, "Outbound", "7"}};
    auto destinationOnlyRoute = hofRoute;
    destinationOnlyRoute.lineName = "7";
    destinationOnlyRoute.destinationName = "7 Central Hub";
    require(passengerRouteMatchesHof(destinationOnlyRoute, destinationOnlyHof),
            "a stop-list-free HOF route matches by its line and exact terminus");
    destinationOnlyRoute.destinationName = "7 Other Hub";
    require(!passengerRouteMatchesHof(destinationOnlyRoute, destinationOnlyHof),
            "a stop-list-free HOF route does not match by line alone");
    const auto grundorfRoute = [&](std::vector<std::string> names) {
        auto mapStops = stops.values();
        mapStops.clear();
        for (std::string& name : names) {
            auto stop = stops.front();
            stop.name = std::move(name);
            mapStops.push_back(std::move(stop));
        }
        return PassengerStopRouteState{actor, PassengerStops(std::move(mapStops)),
                                       "grundorf-trip", "76", {}, {}};
    };
    openbus::config::HofData grundorfHof;
    grundorfHof.routes = {
        {"7601", 0, false,
         {"Bauernhof", "Nordspitze", "Elsterplatz", "Gaussdorf", "Einsteindorf Ausbau",
          "Einsteindorf Marktpl", "Krankenhaus"},
         "Bauernhof-Krankenhaus", "TML"},
        {"7602", 0, false,
         {"Krankenhaus", "Einsteindorf Ausbau", "Gaussdorf", "Elsterplatz", "Nordspitze",
          "Bauernhof"},
         "Krankenhaus-Bauernhof", "76"},
    };
    const auto grundorfOutbound = grundorfRoute(
        {"Bauernhof", "Bauernhof", "Nordspitze", "Elsterplatz", "Gaussdorf",
         "Einsteindorf Ausbau", "Einsteindorf Marktpl", "Krankenhaus"});
    require(passengerRouteMatchesHof(grundorfOutbound, grundorfHof),
            "Grundorf outbound HOF route matches when map has an additional terminal stop");
    const auto grundorfInbound = grundorfRoute(
        {"Krankenhaus", "Einsteindorf Marktpl", "Einsteindorf Ausbau", "Gaussdorf",
         "Elsterplatz", "Nordspitze", "Bauernhof"});
    require(passengerRouteMatchesHof(grundorfInbound, grundorfHof),
            "Grundorf return HOF route matches when the map has an intermediate extra stop");
    const auto wrongGrundorfDirection = grundorfRoute(
        {"Bauernhof", "Nordspitze", "Elsterplatz", "Gaussdorf", "Einsteindorf Ausbau",
         "Krankenhaus"});
    require(passengerRouteMatchesHof(wrongGrundorfDirection, grundorfHof),
            "a partial map timetable matches when its stops remain ordered in the HOF");
    const auto unrelatedGrundorfRoute = grundorfRoute(
        {"Bauernhof", "Nordspitze", "Unlisted stop", "Gaussdorf", "Einsteindorf Ausbau",
         "Einsteindorf Marktpl", "Krankenhaus"});
    require(!passengerRouteMatchesHof(unrelatedGrundorfRoute, grundorfHof),
            "HOF matching rejects a route containing a stop outside the HOF sequence");
    const auto brtRoute = [&](std::vector<std::string> names) {
        std::vector<openbus::map::MapTrafficPassengerStop> mapStops;
        for (auto& name : names) {
            auto stop = stops.front();
            stop.name = std::move(name);
            mapStops.push_back(std::move(stop));
        }
        return PassengerStopRouteState{actor, PassengerStops(std::move(mapStops)),
                                       "626-trip", "626", {}, {}};
    };
    openbus::config::HofData brtHof;
    brtHof.routes = {
        {"626005", 0, false,
         {"Waldschaenke", "Gruener Weg", "See", "HOF detour", "Neissestr.",
          "Mitte", "Heinersdorfer Weg"},
         "Outbound", "XXX"},
    };
    const auto brtOutbound = brtRoute(
        {"Waldsch\xc3\xa4nke 3 Terminus", "Gr\xfcner Weg", "Map detour", "See",
         "Nei\xc3\x9f" "estr.", "Mitte", "Heinersdorfer Weg/Reha"});
    require(passengerRouteMatchesHof(brtOutbound, brtHof),
            "placeholder HOF routes match stop aliases and different ordered detours");
    auto reversedBrtStops = brtOutbound.stops.values();
    std::ranges::reverse(reversedBrtStops);
    auto reversedBrt = brtOutbound;
    reversedBrt.stops = PassengerStops(std::move(reversedBrtStops));
    require(!passengerRouteMatchesHof(reversedBrt, brtHof),
            "relaxed matching rejects the opposite direction");
    const auto unrelatedBrt = brtRoute(
        {"Waldsch\xc3\xa4nke 3", "Other 1", "Other 2", "See", "Other 3",
         "Other 4", "Mitte", "Heinersdorfer Weg/Reha"});
    require(!passengerRouteMatchesHof(unrelatedBrt, brtHof),
            "shared endpoints and a few stops do not match an unrelated itinerary");
    auto wrongLineHof = brtHof;
    wrongLineHof.routes[0].line = "999";
    require(!passengerRouteMatchesHof(brtOutbound, wrongLineHof),
            "relaxed matching does not override an explicit different HOF line");
    auto tripKeyBrt = brtOutbound;
    tripKeyBrt.lineName = tripKeyBrt.timetableKey;
    require(!passengerRouteMatchesHof(tripKeyBrt, brtHof),
            "relaxed matching cannot infer a public line from an internal trip key");
    openbus::config::HofData x10Hof;
    x10Hof.routes = {
        {"510230", 0, false, {"Middle A", "Middle B"}, "Short route", "XXX"},
        {"510002", 0, false,
         {"Teltow Bahnhof", "Middle A", "Middle B", "Third", "Hertzallee*T13"},
         "Outbound", "XXX"},
    };
    auto x10 = brtRoute({"Bahnhof Terminus", "Teltow Bahnhof", "Middle A", "Middle B",
                         "Third", "Hertzallee X10"});
    x10.lineName = "X10";
    require(passengerRouteHofRoute(x10, x10Hof) &&
                passengerRouteHofRoute(x10, x10Hof)->code == "510002",
            "line-qualified and extra terminus stops match the full X10 HOF route");
    x10Hof.routes.pop_back();
    require(!passengerRouteMatchesHof(x10, x10Hof),
            "a two-stop shared corridor cannot stand in for a longer HOF itinerary");
    openbus::config::HofData suffixedHof;
    suffixedHof.busstops = {{"Tel_Start", {"Start"}}, {"Tel_Middle1", {"Middle 1"}},
                            {"Tel_Middle2", {"Middle 2"}}, {"Tel_End", {"End"}}};
    suffixedHof.routes = {
        {"4201", 0, false, {"Tel_Start", "Tel_Middle1", "Tel_Middle2", "Tel_End*T13"},
         "Outbound", "XXX"}};
    require(passengerRouteMatchesHof(brtRoute({"Start", "Middle 1", "Middle 2", "End"}),
                                     suffixedHof),
            "HOF stop timing suffixes retain the underlying stop's display aliases");
    std::vector<std::string> longHofStops{"Start"};
    std::vector<std::string> longMapStops{"Start"};
    for (int index = 0; index < 20; ++index) {
        const std::string name = "Common stop" + std::to_string(index);
        longHofStops.push_back(name);
        longMapStops.push_back(name);
    }
    longHofStops.push_back("HOF-only detour");
    longHofStops.push_back("End");
    for (int index = 0; index < 18; ++index)
        longMapStops.push_back("Map-only detour" + std::to_string(index));
    longMapStops.push_back("End");
    openbus::config::HofData longHof;
    longHof.routes = {{"912002", 0, false, longHofStops, "Outbound", "XXX"}};
    require(passengerRouteMatchesHof(brtRoute(longMapStops), longHof),
            "relaxed matching accepts 55 percent ordered coverage of the longer itinerary");
    longMapStops.insert(longMapStops.end() - 1, "Another map-only stop");
    require(!passengerRouteMatchesHof(brtRoute(longMapStops), longHof),
            "relaxed matching rejects longer itineraries below the coverage threshold");
    std::ranges::reverse(hofStops);
    auto wrongDirection = hofRoute;
    wrongDirection.stops = PassengerStops(hofStops);
    require(!passengerRouteMatchesHof(wrongDirection, hof),
            "HOF stop sequence matching distinguishes route direction");
    require(!passengerRouteMatchesHof(hofRoute, {}),
            "an absent or empty HOF does not expose unrelated map routes");
    const std::vector<PassengerStopRouteState> hofRoutes{hofRoute, routes[1]};
    const std::vector<openbus::map::MapAiTimetableCourse> hofCourses{
        {"HOF course", {{"hof-trip", 0, 480.0}, {"return", 0, 520.0}}, true},
        {"AI-only course", {{"hof-trip", 0, 481.0}}}};
    PlayerTimetableCatalog catalog;
    require(catalog.update(hofRoutes, hofCourses, hof) && catalog.routes.size() == 2 &&
                catalog.routes[0].status == PassengerHofMatchStatus::Matched &&
                catalog.routes[1].status == PassengerHofMatchStatus::NoMatchingSequence &&
                catalog.lines.size() == 1 && catalog.lines[0].name == "100" &&
                catalog.lines[0].courses.size() == 1 &&
                catalog.lines[0].courses[0].courseIndex == 0 &&
                catalog.lines[0].courses[0].trips.size() == 1 &&
                catalog.lines[0].courses[0].trips[0].tripIndex == 0 &&
                catalog.lines[0].courses[0].trips[0].routeIndex == 0,
            "catalog caches only HOF-compatible course trips");
    const std::vector<openbus::map::MapAiTimetableCourse> aiOnlyCourses{
        {"AI-only course", {{"hof-trip", 0, 480.0}}}};
    PlayerTimetableCatalog aiOnlyCatalog;
    require(aiOnlyCatalog.update({hofRoute}, aiOnlyCourses, hof) &&
                aiOnlyCatalog.routes.size() == 1 && aiOnlyCatalog.lines.empty(),
            "the player catalog omits matched routes whose timetable line is not user-allowed");
    require(!catalog.update(hofRoutes, hofCourses, {}) && catalog.lines.size() == 1,
            "repeated frames reuse the catalog without matching the HOF again");
    catalog.invalidate();
    require(catalog.update(hofRoutes, hofCourses, {}) && catalog.lines.empty() &&
                catalog.routes[0].status == PassengerHofMatchStatus::NoMatchingSequence,
            "catalog invalidation rebuilds the results for changed input");
    auto appendedRoute = hofRoute;
    appendedRoute.timetableKey = "second-trip";
    const std::vector<PassengerStopRouteState> expandedRoutes{hofRoute, appendedRoute};
    const std::vector<openbus::map::MapAiTimetableCourse> expandedCourses{
        {"updated", {{"second-trip", 0, 520.0}, {"hof-trip", 0, 480.0}}, true}};
    catalog.invalidate();
    require(catalog.update(expandedRoutes, expandedCourses, hof) &&
                catalog.lines.size() == 1 && catalog.lines[0].courses[0].trips.size() == 2 &&
                catalog.lines[0].courses[0].trips[0].tripIndex == 1 &&
                catalog.lines[0].courses[0].trips[0].routeIndex == 0 &&
                catalog.lines[0].courses[0].trips[1].tripIndex == 0 &&
                catalog.lines[0].courses[0].trips[1].routeIndex == 1,
            "catalog sorts matched course trips by departure time");
    const std::vector<openbus::map::MapAiTimetableCourse> duplicateTrips{
        {"duplicate entries",
         {{"hof-trip", 0, 480.0}, {"hof-trip", 0, 480.0}, {"hof-trip", 1, 480.0}}, true}};
    catalog.invalidate();
    require(catalog.update(hofRoutes, duplicateTrips, hof) &&
                catalog.lines.size() == 1 &&
                catalog.lines[0].courses[0].trips.size() == 2 &&
                catalog.lines[0].courses[0].trips[0].tripIndex == 0 &&
                catalog.lines[0].courses[0].trips[1].tripIndex == 2,
            "catalog drops exact duplicate Tour trips but retains distinct profile variants");
    const auto ambiguousMatch = analyzePassengerRouteHof(tripKeyLine, ambiguousHof);
    require(ambiguousMatch.status == PassengerHofMatchStatus::AmbiguousLines &&
                ambiguousMatch.matchingSequences == 2,
            "diagnostics distinguish ambiguous matching HOF lines");
    auto oneStopRoute = hofRoute;
    oneStopRoute.stops = PassengerStops({hofRoute.stops.front()});
    require(analyzePassengerRouteHof(oneStopRoute, hof).status ==
                PassengerHofMatchStatus::TooFewStops,
            "diagnostics identify routes with too few registered stops");
    controller.select(PlayerTimetableSelection{0, 0, 0, 0, false}, hofRoutes, hofCourses);
    require(!controller.advance(hofRoutes, hofCourses, &hof) && !controller.state,
            "course progression cannot switch to a trip outside the bus's HOF");
}

} // namespace openbus::traffic_probe
