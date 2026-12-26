#include "map/traffic/MapTrafficRuntime.h"

#include "core/Environment.h"
#include "core/PerfTrace.h"
#include "map/geometry/MapSplineGeometry.h"
#include "map/MapTileWindow.h"

#include <algorithm>
#include <atomic>
#include <charconv>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <numbers>
#include <map>
#include <limits>
#include <numeric>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "map/traffic/MapTrafficRuntimeInternal.h"

namespace openbus::map {
using detail::mapTrafficCurveFitsMinimumTurnRadius;
using detail::mapTrafficCurveSpeedLimitFromCurvature;
using detail::mapTrafficRouteCurvatureAt;
using detail::mapTrafficRouteCurvatureFromPoses;
using detail::routeSegmentAtDistance;
using detail::trafficBrakingDeceleration;
using detail::trafficInputError;

std::size_t mapScheduledPassengerQueueSize(std::size_t nominalCount, double humanScale,
                                           std::size_t safetyLimit) noexcept {
    if (nominalCount == 0 || safetyLimit == 0 || !std::isfinite(humanScale) || humanScale <= 0.0) {
        return 0;
    }
    const long double scaled =
        static_cast<long double>(nominalCount) * static_cast<long double>(humanScale);
    if (scaled >= static_cast<long double>(safetyLimit)) {
        return safetyLimit;
    }
    return static_cast<std::size_t>(std::floor(scaled + 0.5L));
}

std::size_t mapScheduledPassengerQueueAfterDeparture(std::size_t waitingPassengers,
                                                     std::size_t initialPassengers) noexcept {
    return std::max(waitingPassengers, initialPassengers);
}

std::size_t mapScheduledPassengerModelIdentity(int stopId, std::size_t queuePosition) {
    if (stopId <= 0) {
        throw std::invalid_argument(
            trafficInputError("Passenger model identity requires a positive stop ID",
                              "stopId=", stopId, "queuePosition=", queuePosition));
    }
    const std::size_t stopIdentity = static_cast<std::size_t>(stopId);
    if (queuePosition > (std::numeric_limits<std::size_t>::max)() - stopIdentity) {
        throw std::overflow_error(
            trafficInputError("Passenger model identity exceeds its supported range",
                              "stopId=", stopId, "queuePosition=", queuePosition,
                              "maximumIdentity=", (std::numeric_limits<std::size_t>::max)()));
    }
    return stopIdentity + queuePosition;
}

std::size_t MapPassengerQueueIdentities::modelIdentity(int stopId,
                                                       std::size_t queuePosition) const {
    const std::size_t defaultIdentity = mapScheduledPassengerModelIdentity(stopId, queuePosition);
    const auto stop = overrides_.find(stopId);
    if (stop == overrides_.end()) {
        return defaultIdentity;
    }
    const auto passenger = stop->second.find(queuePosition);
    return passenger == stop->second.end() ? defaultIdentity : passenger->second;
}

std::size_t MapPassengerQueueIdentities::take(int stopId, std::size_t queuePosition) {
    const std::size_t identity = modelIdentity(stopId, queuePosition);
    const auto stop = overrides_.find(stopId);
    if (stop != overrides_.end()) {
        stop->second.erase(queuePosition);
        if (stop->second.empty()) {
            overrides_.erase(stop);
        }
    }
    return identity;
}

void MapPassengerQueueIdentities::returnPassenger(int stopId, std::size_t queuePosition,
                                                  std::size_t modelIdentity) {
    const std::size_t defaultIdentity = mapScheduledPassengerModelIdentity(stopId, queuePosition);
    const auto stop = overrides_.find(stopId);
    if (stop != overrides_.end() && stop->second.contains(queuePosition)) {
        throw std::logic_error("Returned passenger queue position is already occupied");
    }
    if (modelIdentity != defaultIdentity) {
        overrides_[stopId].emplace(queuePosition, modelIdentity);
    }
}

std::size_t mapScheduledPassengerQueueSlot(std::size_t initialCount, std::size_t passengerIndex) {
    if (passengerIndex >= initialCount) {
        throw std::invalid_argument(
            trafficInputError("Passenger queue index exceeds its initial count",
                              "initialCount=", initialCount, "passengerIndex=", passengerIndex));
    }
    return initialCount - passengerIndex - 1;
}

std::array<double, 2> mapTrafficPassengerWorldOffset(bool leftHandTraffic, double headingRadians,
                                                     double lateralOffsetMeters,
                                                     double longitudinalOffsetMeters) {
    if (!std::isfinite(headingRadians) || !std::isfinite(lateralOffsetMeters) ||
        !std::isfinite(longitudinalOffsetMeters)) {
        throw std::invalid_argument(trafficInputError(
            "Passenger world offset inputs must be finite", "headingRadians=", headingRadians,
            "lateralOffsetMeters=", lateralOffsetMeters,
            "longitudinalOffsetMeters=", longitudinalOffsetMeters));
    }
    const double sideOffset = lateralOffsetMeters * mapTrafficPassengerSideSign(leftHandTraffic);
    return {sideOffset * std::cos(headingRadians) +
                longitudinalOffsetMeters * std::sin(headingRadians),
            -sideOffset * std::sin(headingRadians) +
                longitudinalOffsetMeters * std::cos(headingRadians)};
}

std::vector<std::size_t> mapPassengerServiceUpdateOrder(const std::vector<int>& serviceStopIds,
                                                        std::size_t rotation) {
    std::map<int, std::vector<std::size_t>> activeIndicesByStop;
    std::vector<std::size_t> inactiveIndices;
    inactiveIndices.reserve(serviceStopIds.size());
    for (std::size_t index = 0; index < serviceStopIds.size(); ++index) {
        if (serviceStopIds[index] == 0) {
            inactiveIndices.push_back(index);
        } else {
            activeIndicesByStop[serviceStopIds[index]].push_back(index);
        }
    }
    std::vector<std::size_t> order;
    order.reserve(serviceStopIds.size());
    for (const auto& [stopId, activeIndices] : activeIndicesByStop) {
        (void)stopId;
        const std::size_t startIndex = rotation % activeIndices.size();
        order.insert(order.end(), activeIndices.begin() + static_cast<std::ptrdiff_t>(startIndex),
                     activeIndices.end());
        order.insert(order.end(), activeIndices.begin(),
                     activeIndices.begin() + static_cast<std::ptrdiff_t>(startIndex));
    }
    order.insert(order.end(), inactiveIndices.begin(), inactiveIndices.end());
    return order;
}

MapPassengerServiceRuntime::MapPassengerServiceRuntime(std::size_t seatCount)
    : seatDestinations_(seatCount), seatPassengerModelIndices_(seatCount),
      seatPedestrianJourneys_(seatCount), seatDestinationPositions_(seatCount),
      seatStopRequests_(seatCount, false), seatOutsideAlightingRadius_(seatCount, false),
      seatForcedAlighting_(seatCount, false), queuedAlightingAccumulatorSeconds_(seatCount, 0.0),
      queuedAlightingAnimationSeconds_(seatCount, 0.75),
      queuedAlightingAnimationDurationSet_(seatCount, false),
      queuedAlightingTargetProgress_(seatCount, 0.0) {}

void MapPassengerServiceRuntime::setWaitingPassengers(int stopId, std::size_t count) {
    if (stopId != 0) {
        waitingByStop_[stopId] = count;
    }
}

bool MapPassengerServiceRuntime::arrive(const MapPassengerStopService& stop) {
    if (dwelling_ || stop.stopId == 0 || !std::isfinite(stop.dwellSeconds) ||
        stop.dwellSeconds < 0.0) {
        return false;
    }
    if (!stop.alightingPositions.empty() &&
        (stop.alightingPositions.size() != seatDestinations_.size() ||
         !std::ranges::all_of(stop.alightingPositions, [](const auto& position) {
             return std::ranges::all_of(position,
                                        [](double value) { return std::isfinite(value); });
         }))) {
        throw std::invalid_argument(
            "Passenger alighting positions must match the seats and be finite");
    }
    if (!stop.onwardStopIds.empty()) {
        std::unordered_set<int> uniqueStops;
        if (stop.nextStopId != stop.onwardStopIds.front()) {
            throw std::invalid_argument("First passenger destination must match the next stop");
        }
        for (const int destination : stop.onwardStopIds) {
            if (destination <= 0 || destination == stop.stopId ||
                !uniqueStops.insert(destination).second) {
                throw std::invalid_argument("Passenger destination stops must be positive, unique "
                                            "and distinct from origin");
            }
        }
    }
    currentStopId_ = stop.stopId;
    eligibleWaitingPassengers_.reset();
    nextStopId_ = stop.nextStopId;
    onwardStopIds_ = stop.onwardStopIds;
    if (onwardStopIds_.empty() && nextStopId_ != 0) {
        onwardStopIds_.push_back(nextStopId_);
    }
    clearPassengerPathLinkProgressProfile();
    queuedAlightingSeats_.clear();
    outOfRangeAssignedPassengers_ = 0;
    std::fill(seatOutsideAlightingRadius_.begin(), seatOutsideAlightingRadius_.end(), false);
    std::fill(seatForcedAlighting_.begin(), seatForcedAlighting_.end(), false);
    alightingSeat_.reset();
    alightingAccumulatorSeconds_ = 0.0;
    alightingAnimationSeconds_ = 0.75;
    alightingAnimationDurationSet_ = false;
    alightingDoorWaitProgress_.reset();
    std::fill(queuedAlightingAccumulatorSeconds_.begin(), queuedAlightingAccumulatorSeconds_.end(),
              0.0);
    std::fill(queuedAlightingAnimationSeconds_.begin(), queuedAlightingAnimationSeconds_.end(),
              0.75);
    std::fill(queuedAlightingAnimationDurationSet_.begin(),
              queuedAlightingAnimationDurationSet_.end(), false);
    std::fill(queuedAlightingTargetProgress_.begin(), queuedAlightingTargetProgress_.end(), 0.0);
    std::vector<bool> selectedSeats(seatDestinations_.size(), false);
    for (std::size_t seat = 0; seat < seatDestinations_.size(); ++seat) {
        const auto& destination = seatPedestrianJourneys_[seat]
                                      ? std::optional{seatPedestrianJourneys_[seat]->destination}
                                      : seatDestinationPositions_[seat];
        const bool withinDestinationRadius =
            stop.alightingPositions.empty() || !destination ||
            std::hypot(stop.alightingPositions[seat][0] - (*destination)[0],
                       stop.alightingPositions[seat][1] - (*destination)[1]) <=
                passengerStopRequestRadiusMeters;
        if (seatDestinations_[seat] && *seatDestinations_[seat] == stop.stopId &&
            withinDestinationRadius) {
            queuedAlightingSeats_.push_back(seat);
            selectedSeats[seat] = true;
        } else if (seatDestinations_[seat] && *seatDestinations_[seat] == stop.stopId &&
                   !withinDestinationRadius) {
            ++outOfRangeAssignedPassengers_;
            seatOutsideAlightingRadius_[seat] = true;
        }
    }
    std::size_t remainingToAlight = stop.passengersAlighting > queuedAlightingSeats_.size()
                                        ? stop.passengersAlighting - queuedAlightingSeats_.size()
                                        : 0;
    for (std::size_t seat = seatDestinations_.size(); seat > 0 && remainingToAlight > 0; --seat) {
        const std::size_t seatIndex = seat - 1;
        if (seatDestinations_[seatIndex] && !selectedSeats[seatIndex]) {
            queuedAlightingSeats_.push_back(seatIndex);
            selectedSeats[seatIndex] = true;
            seatForcedAlighting_[seatIndex] = true;
            --remainingToAlight;
        }
    }
    if (!queuedAlightingSeats_.empty()) {
        alightingSeat_ = queuedAlightingSeats_.front();
        queuedAlightingSeats_.erase(queuedAlightingSeats_.begin());
    }
    std::size_t& waiting = waitingByStop_[stop.stopId];
    const std::size_t available = (std::numeric_limits<std::size_t>::max)() - waiting;
    waiting += std::min(stop.waitingPassengers, available);
    dwellRemainingSeconds_ = stop.dwellSeconds;
    boardingPassengers_.clear();
    dwelling_ = stop.dwellSeconds > 0.0 || alightingSeat_.has_value();
    return true;
}

void MapPassengerServiceRuntime::endServiceAtCurrentStop() {
    if (currentStopId_ == 0) {
        throw std::logic_error("Cannot end passenger service without a current stop");
    }
    nextStopId_ = 0;
    if (!boardingPassengers_.empty()) {
        auto& waiting = waitingByStop_[currentStopId_];
        if (boardingPassengers_.size() > (std::numeric_limits<std::size_t>::max)() - waiting) {
            throw std::overflow_error("Cannot return boarding passengers to a full queue");
        }
        waiting += boardingPassengers_.size();
        boardingPassengers_.clear();
        clearPassengerPathLinkProgressProfile();
    }
    queuedAlightingSeats_.clear();
    for (std::size_t seat = 0; seat < seatDestinations_.size(); ++seat) {
        if (seatDestinations_[seat]) {
            seatForcedAlighting_[seat] = true;
        }
        if (seatDestinations_[seat] && alightingSeat_ != seat) {
            queuedAlightingSeats_.push_back(seat);
        }
    }
    if (!alightingSeat_ && !queuedAlightingSeats_.empty()) {
        alightingSeat_ = queuedAlightingSeats_.front();
        queuedAlightingSeats_.erase(queuedAlightingSeats_.begin());
        alightingAccumulatorSeconds_ = 0.0;
        alightingAnimationSeconds_ = 0.75;
        alightingAnimationDurationSet_ = false;
        alightingDoorWaitProgress_.reset();
        clearPassengerPathLinkProgressProfile();
    }
    dwelling_ = dwelling_ || alightingSeat_.has_value();
}

void MapPassengerServiceRuntime::depart() {
    if (!dwelling_) {
        return;
    }
    if (!boardingPassengers_.empty()) {
        auto& waiting = waitingByStop_[currentStopId_];
        if (boardingPassengers_.size() > (std::numeric_limits<std::size_t>::max)() - waiting) {
            throw std::overflow_error("Cannot return boarding passengers to a full queue");
        }
        waiting += boardingPassengers_.size();
    }
    boardingPassengers_.clear();
    eligibleWaitingPassengers_.reset();
    alightingSeat_.reset();
    queuedAlightingSeats_.clear();
    std::fill(queuedAlightingAccumulatorSeconds_.begin(), queuedAlightingAccumulatorSeconds_.end(),
              0.0);
    std::fill(queuedAlightingAnimationDurationSet_.begin(),
              queuedAlightingAnimationDurationSet_.end(), false);
    alightingAccumulatorSeconds_ = 0.0;
    alightingDoorWaitProgress_.reset();
    dwellRemainingSeconds_ = 0.0;
    dwelling_ = false;
    clearPassengerPathLinkProgressProfile();
}

void MapPassengerServiceRuntime::advance(double elapsedSeconds, bool allowBoarding,
                                         bool allowAlighting, bool holdAtStop,
                                         bool stopAfterAlightingPassenger,
                                         MapPassengerQueueIdentities* queueIdentities,
                                         bool requireAnimationDuration,
                                         const MapPassengerBoardingSelection* selectedPassenger,
                                         bool requireSelectedPassenger, bool pauseDwellTimer) {
    if (!dwelling_ || !std::isfinite(elapsedSeconds) || elapsedSeconds <= 0.0) {
        return;
    }
    if (selectedPassenger && (!requireSelectedPassenger || !requireAnimationDuration ||
                              queueIdentities != nullptr || !canStartBoardingPassenger())) {
        throw std::invalid_argument("Selected boarding requires a new, duration-gated reservation");
    }
    if (selectedPassenger &&
        ((selectedPassenger->destinationPosition &&
          !std::ranges::all_of(*selectedPassenger->destinationPosition,
                               [](double value) { return std::isfinite(value); })) ||
         (selectedPassenger->pedestrianJourney &&
          !std::ranges::all_of(selectedPassenger->pedestrianJourney->destination,
                               [](double value) { return std::isfinite(value); })))) {
        throw std::invalid_argument("Selected passenger destination must be finite");
    }
    const double dwellAtStartSeconds =
        holdAtStop ? std::max(dwellRemainingSeconds_, elapsedSeconds) : dwellRemainingSeconds_;
    double elapsedForAlightingSeconds = 0.0;
    double alightingSeconds = elapsedSeconds;
    double queuedAlightingElapsedSeconds = elapsedSeconds;
    if (allowAlighting && alightingSeat_ &&
        (!requireAnimationDuration || alightingAnimationDurationSet_)) {
        queuedAlightingElapsedSeconds =
            std::min(elapsedSeconds,
                     std::max(0.0, alightingAnimationSeconds_ - alightingAccumulatorSeconds_));
    }
    for (const std::size_t seat : queuedAlightingSeats_) {
        if (!queuedAlightingAnimationDurationSet_[seat]) {
            continue;
        }
        const double targetTime =
            queuedAlightingTargetProgress_[seat] * queuedAlightingAnimationSeconds_[seat];
        queuedAlightingAccumulatorSeconds_[seat] = std::min(
            targetTime, queuedAlightingAccumulatorSeconds_[seat] + queuedAlightingElapsedSeconds);
    }
    while (alightingSeconds > 1.0e-9 && alightingSeat_) {
        if (requireAnimationDuration && !alightingAnimationDurationSet_) {
            break;
        }
        const double allowedProgress =
            allowAlighting ? 1.0 : alightingDoorWaitProgress_.value_or(0.0);
        const double timeToAlight = std::max(0.0, allowedProgress * alightingAnimationSeconds_ -
                                                      alightingAccumulatorSeconds_);
        if (timeToAlight <= 1.0e-9) {
            break;
        }
        const double alightingTime = std::min(alightingSeconds, timeToAlight);
        alightingAccumulatorSeconds_ += alightingTime;
        alightingSeconds -= alightingTime;
        elapsedForAlightingSeconds += alightingTime;
        if (allowAlighting && alightingAccumulatorSeconds_ + 1.0e-9 >= alightingAnimationSeconds_) {
            seatDestinations_[*alightingSeat_].reset();
            seatPassengerModelIndices_[*alightingSeat_].reset();
            seatPedestrianJourneys_[*alightingSeat_].reset();
            seatDestinationPositions_[*alightingSeat_].reset();
            seatStopRequests_[*alightingSeat_] = false;
            alightingSeat_.reset();
            alightingAccumulatorSeconds_ = 0.0;
            alightingAnimationSeconds_ = 0.75;
            alightingAnimationDurationSet_ = false;
            alightingDoorWaitProgress_.reset();
            clearPassengerPathLinkProgressProfile();
            if (!queuedAlightingSeats_.empty()) {
                alightingSeat_ = queuedAlightingSeats_.front();
                queuedAlightingSeats_.erase(queuedAlightingSeats_.begin());
                alightingAccumulatorSeconds_ = queuedAlightingAccumulatorSeconds_[*alightingSeat_];
                alightingAnimationSeconds_ = queuedAlightingAnimationSeconds_[*alightingSeat_];
                alightingAnimationDurationSet_ =
                    queuedAlightingAnimationDurationSet_[*alightingSeat_];
            }
            if (stopAfterAlightingPassenger && alightingSeat_) {
                break;
            }
        }
    }

    const double dwellAfterAlightingSeconds =
        std::max(0.0, dwellAtStartSeconds - elapsedForAlightingSeconds);
    double activeSeconds =
        alightingSeat_ ? 0.0
                       : std::min(std::max(0.0, elapsedSeconds - elapsedForAlightingSeconds),
                                  dwellAfterAlightingSeconds);
    std::size_t& waiting = waitingByStop_[currentStopId_];
    const auto startBoardingPassenger = [&]() {
        if (!allowBoarding || !canStartBoardingPassenger() || waiting == 0 ||
            (requireSelectedPassenger && selectedPassenger == nullptr)) {
            return false;
        }
        if (selectedPassenger &&
            !acceptsPassengerDestination(selectedPassenger->destinationStopId)) {
            throw std::invalid_argument("Selected passenger destination is not served");
        }
        const auto seat = std::find_if(
            seatDestinations_.begin(), seatDestinations_.end(),
            [this, seatIndex = std::size_t{0}](const std::optional<int>& destination) mutable {
                const bool occupied = std::ranges::any_of(
                    boardingPassengers_, [seatIndex](const BoardingPassenger& passenger) {
                        return passenger.seatIndex == seatIndex;
                    });
                ++seatIndex;
                return !destination.has_value() && !occupied;
            });
        if (seat != seatDestinations_.end()) {
            BoardingPassenger passenger;
            passenger.seatIndex =
                static_cast<std::size_t>(std::distance(seatDestinations_.begin(), seat));
            --waiting;
            passenger.queuePosition = waiting;
            passenger.modelIndex =
                selectedPassenger ? selectedPassenger->modelIndex
                : queueIdentities ? queueIdentities->take(currentStopId_, waiting)
                                  : mapScheduledPassengerModelIdentity(currentStopId_, waiting);
            passenger.fixedQueueSlot =
                selectedPassenger ? std::optional<std::size_t>(selectedPassenger->queueSlot)
                                  : std::nullopt;
            if (onwardStopIds_.empty()) {
                throw std::logic_error("Boarding passenger has no onward destination");
            }
            passenger.destinationStopId =
                selectedPassenger ? selectedPassenger->destinationStopId
                                  : onwardStopIds_[passenger.modelIndex % onwardStopIds_.size()];
            passenger.pedestrianJourney =
                selectedPassenger ? selectedPassenger->pedestrianJourney : std::nullopt;
            passenger.destinationPosition =
                selectedPassenger ? selectedPassenger->destinationPosition : std::nullopt;
            boardingPassengers_.push_back(std::move(passenger));
            return true;
        }
        return false;
    };
    if (requireAnimationDuration) {
        if (activeSeconds > 1.0e-9 &&
            (boardingPassengers_.empty() || selectedPassenger != nullptr)) {
            startBoardingPassenger();
        }
        for (std::size_t index = 0; index < boardingPassengers_.size();) {
            auto& passenger = boardingPassengers_[index];
            if (!allowBoarding || !passenger.animationDurationSet) {
                ++index;
                continue;
            }
            passenger.accumulatorSeconds += activeSeconds;
            if (passenger.accumulatorSeconds + 1.0e-9 >= passenger.animationSeconds) {
                completeBoardingPassenger(index);
            } else {
                ++index;
            }
        }
    } else {
        while (activeSeconds > 1.0e-9 && allowBoarding) {
            if (boardingPassengers_.empty() && !startBoardingPassenger()) {
                break;
            }
            if (boardingPassengers_.empty()) {
                break;
            }
            auto& passenger = boardingPassengers_.front();
            const double timeToBoard =
                std::max(0.0, passenger.animationSeconds - passenger.accumulatorSeconds);
            const double boardingTime = std::min(activeSeconds, timeToBoard);
            passenger.accumulatorSeconds += boardingTime;
            activeSeconds -= boardingTime;
            if (passenger.accumulatorSeconds + 1.0e-9 >= passenger.animationSeconds) {
                completeBoardingPassenger(0);
            }
        }
    }
    dwellRemainingSeconds_ =
        pauseDwellTimer
            ? dwellAtStartSeconds
            : std::max(0.0, dwellAtStartSeconds - std::min(elapsedSeconds, dwellAtStartSeconds));
    const double overrunSeconds = elapsedSeconds - std::min(elapsedSeconds, dwellAtStartSeconds);
    if (allowBoarding && overrunSeconds > 0.0) {
        for (std::size_t index = 0; index < boardingPassengers_.size();) {
            auto& passenger = boardingPassengers_[index];
            if (requireAnimationDuration && !passenger.animationDurationSet) {
                ++index;
                continue;
            }
            passenger.accumulatorSeconds += overrunSeconds;
            if (passenger.accumulatorSeconds + 1.0e-9 >= passenger.animationSeconds) {
                completeBoardingPassenger(index);
            } else {
                ++index;
            }
        }
    }
    if (!holdAtStop && dwellRemainingSeconds_ <= 1.0e-9 && boardingPassengers_.empty() &&
        !alightingSeat_ && queuedAlightingSeats_.empty()) {
        dwellRemainingSeconds_ = 0.0;
        dwelling_ = false;
    }
    updatePassengerPathLinkIndex();
}

void MapPassengerServiceRuntime::completeBoardingPassenger(std::size_t boardingIndex) {
    if (boardingIndex >= boardingPassengers_.size()) {
        throw std::logic_error("Completed boarding passenger is missing");
    }
    const auto passenger = boardingPassengers_[boardingIndex];
    if (passenger.destinationStopId <= 0) {
        throw std::logic_error("Completed boarding passenger has incomplete journey data");
    }
    seatDestinations_[passenger.seatIndex] = passenger.destinationStopId;
    seatPassengerModelIndices_[passenger.seatIndex] = passenger.modelIndex;
    seatPedestrianJourneys_[passenger.seatIndex] = passenger.pedestrianJourney;
    seatDestinationPositions_[passenger.seatIndex] = passenger.destinationPosition;
    seatStopRequests_[passenger.seatIndex] = false;
    boardingPassengers_.erase(boardingPassengers_.begin() +
                              static_cast<std::ptrdiff_t>(boardingIndex));
}

bool MapPassengerServiceRuntime::dwelling() const noexcept {
    return dwelling_;
}

double MapPassengerServiceRuntime::remainingDwellSeconds() const noexcept {
    return dwellRemainingSeconds_;
}

int MapPassengerServiceRuntime::currentStopId() const noexcept {
    return currentStopId_;
}

bool MapPassengerServiceRuntime::boardingPassenger() const noexcept {
    return !boardingPassengers_.empty();
}

bool MapPassengerServiceRuntime::canStartBoardingPassenger() const noexcept {
    constexpr double boardingSpacingSeconds = 0.6;
    if (!dwelling_ || !acceptsBoarding() || alightingSeat_ || !queuedAlightingSeats_.empty()) {
        return false;
    }
    for (const auto& passenger : boardingPassengers_) {
        if (!passenger.animationDurationSet ||
            passenger.accumulatorSeconds <
                passenger.doorClearanceProgress * passenger.animationSeconds) {
            return false;
        }
    }
    if (!boardingPassengers_.empty() &&
        boardingPassengers_.back().accumulatorSeconds < boardingSpacingSeconds) {
        return false;
    }
    for (std::size_t seat = 0; seat < seatDestinations_.size(); ++seat) {
        if (seatDestinations_[seat]) {
            continue;
        }
        if (std::ranges::none_of(boardingPassengers_, [seat](const BoardingPassenger& passenger) {
                return passenger.seatIndex == seat;
            })) {
            return true;
        }
    }
    return false;
}

std::vector<MapPassengerBoardingInfo> MapPassengerServiceRuntime::boardingPassengers() const {
    std::vector<MapPassengerBoardingInfo> result;
    result.reserve(boardingPassengers_.size());
    for (const auto& passenger : boardingPassengers_) {
        result.push_back(
            {passenger.seatIndex, passenger.modelIndex, passenger.destinationStopId,
             std::clamp(passenger.accumulatorSeconds / passenger.animationSeconds, 0.0, 1.0),
             passenger.pedestrianJourney, passenger.destinationPosition, passenger.fixedQueueSlot,
             passenger.queuePosition});
    }
    return result;
}

bool MapPassengerServiceRuntime::acceptsBoarding() const noexcept {
    return nextStopId_ != 0;
}

bool MapPassengerServiceRuntime::canAcceptWaitingPassenger() const noexcept {
    if (!dwelling_ || !acceptsBoarding()) {
        return false;
    }
    if (alightingSeat_ || !queuedAlightingSeats_.empty()) {
        return true;
    }
    for (std::size_t seat = 0; seat < seatDestinations_.size(); ++seat) {
        if (!seatDestinations_[seat] &&
            std::ranges::none_of(boardingPassengers_, [seat](const BoardingPassenger& passenger) {
                return passenger.seatIndex == seat;
            })) {
            return true;
        }
    }
    return false;
}

bool MapPassengerServiceRuntime::acceptsPassengerDestination(int stopId) const noexcept {
    return std::find(onwardStopIds_.begin(), onwardStopIds_.end(), stopId) != onwardStopIds_.end();
}

void MapPassengerServiceRuntime::setEligibleWaitingPassengers(
    std::optional<std::size_t> count) noexcept {
    eligibleWaitingPassengers_ = count;
}

std::size_t MapPassengerServiceRuntime::eligibleWaitingPassengers() const noexcept {
    return eligibleWaitingPassengers_.value_or(waitingPassengers(currentStopId_));
}

double MapPassengerServiceRuntime::boardingProgress() const noexcept {
    return !boardingPassengers_.empty()
               ? std::clamp(boardingPassengers_.front().accumulatorSeconds /
                                boardingPassengers_.front().animationSeconds,
                            0.0, 1.0)
               : 0.0;
}

std::optional<std::size_t> MapPassengerServiceRuntime::boardingSeatIndex() const noexcept {
    return boardingPassengers_.empty()
               ? std::nullopt
               : std::optional<std::size_t>(boardingPassengers_.front().seatIndex);
}

bool MapPassengerServiceRuntime::alightingPassenger() const noexcept {
    return alightingSeat_.has_value() || !queuedAlightingSeats_.empty();
}

std::size_t MapPassengerServiceRuntime::outOfRangeAssignedPassengers() const noexcept {
    return outOfRangeAssignedPassengers_;
}

bool MapPassengerServiceRuntime::canCurrentPassengerAlightAt(
    const std::array<double, 3>& position) const {
    if (!std::ranges::all_of(position, [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Passenger alighting position must be finite");
    }
    if (!alightingSeat_ || seatForcedAlighting_[*alightingSeat_]) {
        return true;
    }
    const auto& journey = seatPedestrianJourneys_[*alightingSeat_];
    const auto destination =
        journey ? std::optional{journey->destination} : seatDestinationPositions_[*alightingSeat_];
    return !destination ||
           std::hypot(position[0] - (*destination)[0], position[1] - (*destination)[1]) <=
               passengerStopRequestRadiusMeters;
}

double MapPassengerServiceRuntime::alightingProgress() const noexcept {
    return alightingSeat_
               ? std::clamp(alightingAccumulatorSeconds_ / alightingAnimationSeconds_, 0.0, 1.0)
               : 0.0;
}

std::optional<std::size_t> MapPassengerServiceRuntime::alightingSeatIndex() const noexcept {
    return alightingSeat_;
}

std::optional<std::size_t> MapPassengerServiceRuntime::alightingPathLinkIndex() const noexcept {
    return passengerPathLinkIndex_;
}

double MapPassengerServiceRuntime::alightingProgressForSeat(std::size_t seatIndex) const noexcept {
    if (alightingSeat_ == seatIndex) {
        return alightingProgress();
    }
    if (seatIndex >= queuedAlightingAccumulatorSeconds_.size() ||
        queuedAlightingAnimationSeconds_[seatIndex] <= 0.0) {
        return 0.0;
    }
    return std::clamp(queuedAlightingAccumulatorSeconds_[seatIndex] /
                          queuedAlightingAnimationSeconds_[seatIndex],
                      0.0, 1.0);
}

const std::vector<std::size_t>&
MapPassengerServiceRuntime::queuedAlightingSeatIndices() const noexcept {
    return queuedAlightingSeats_;
}

std::optional<std::size_t>
MapPassengerServiceRuntime::boardingPassengerModelIndex() const noexcept {
    return boardingPassengers_.empty()
               ? std::nullopt
               : std::optional<std::size_t>(boardingPassengers_.front().modelIndex);
}

std::optional<int> MapPassengerServiceRuntime::boardingPassengerDestinationStopId() const noexcept {
    return boardingPassengers_.empty()
               ? std::nullopt
               : std::optional<int>(boardingPassengers_.front().destinationStopId);
}

std::optional<std::size_t>
MapPassengerServiceRuntime::boardingPassengerQueueSlot(std::size_t initialCount) const {
    return boardingPassengers_.empty() ? std::nullopt
                                       : boardingPassengerQueueSlotForSeat(
                                             boardingPassengers_.front().seatIndex, initialCount);
}

std::optional<std::size_t>
MapPassengerServiceRuntime::boardingPassengerQueueSlotForSeat(std::size_t seatIndex,
                                                              std::size_t initialCount) const {
    const auto passenger =
        std::ranges::find(boardingPassengers_, seatIndex, &BoardingPassenger::seatIndex);
    if (passenger == boardingPassengers_.end()) {
        return std::nullopt;
    }
    if (passenger->fixedQueueSlot) {
        return passenger->fixedQueueSlot;
    }
    if (!passenger->queuePosition) {
        return std::nullopt;
    }
    return mapScheduledPassengerQueueSlot(std::max(initialCount, *passenger->queuePosition + 1),
                                          *passenger->queuePosition);
}

std::optional<std::size_t> MapPassengerServiceRuntime::boardingPassengerModelIndexForSeat(
    std::size_t seatIndex) const noexcept {
    const auto passenger =
        std::ranges::find(boardingPassengers_, seatIndex, &BoardingPassenger::seatIndex);
    return passenger == boardingPassengers_.end()
               ? std::nullopt
               : std::optional<std::size_t>(passenger->modelIndex);
}

double MapPassengerServiceRuntime::boardingProgressForSeat(std::size_t seatIndex) const noexcept {
    const auto passenger =
        std::ranges::find(boardingPassengers_, seatIndex, &BoardingPassenger::seatIndex);
    return passenger == boardingPassengers_.end()
               ? 0.0
               : std::clamp(passenger->accumulatorSeconds / passenger->animationSeconds, 0.0, 1.0);
}

std::optional<std::size_t>
MapPassengerServiceRuntime::boardingPathLinkIndexForSeat(std::size_t seatIndex) const noexcept {
    const auto passenger =
        std::ranges::find(boardingPassengers_, seatIndex, &BoardingPassenger::seatIndex);
    return passenger == boardingPassengers_.end() ? std::nullopt : passenger->pathLinkIndex;
}

std::uint64_t MapPassengerServiceRuntime::passengerStopRequestSequence() const noexcept {
    return passengerStopRequestSequence_;
}

bool MapPassengerServiceRuntime::hasUnrequestedPassengerStop(int stopId) const noexcept {
    for (std::size_t seat = 0; seat < seatDestinations_.size(); ++seat) {
        if (seatDestinations_[seat] == stopId && !seatStopRequests_[seat]) {
            return true;
        }
    }
    return false;
}

void MapPassengerServiceRuntime::requestStopForPassengers(int stopId, double distanceMeters) {
    if (stopId <= 0 || !std::isfinite(distanceMeters) || distanceMeters < 0.0) {
        throw std::invalid_argument("Passenger stop request requires a valid stop and distance");
    }
    if (distanceMeters > passengerStopRequestRadiusMeters) {
        return;
    }
    for (std::size_t seat = 0; seat < seatDestinations_.size(); ++seat) {
        if (seatDestinations_[seat] == stopId && !seatStopRequests_[seat]) {
            seatStopRequests_[seat] = true;
            ++passengerStopRequestSequence_;
        }
    }
}

void MapPassengerServiceRuntime::requestStopForPassengers(
    int stopId, const std::array<double, 3>& busPosition,
    const std::array<double, 3>& stopPosition) {
    if (stopId <= 0 ||
        !std::ranges::all_of(busPosition, [](double value) { return std::isfinite(value); }) ||
        !std::ranges::all_of(stopPosition, [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Passenger stop request requires finite positions");
    }
    for (std::size_t seat = 0; seat < seatDestinations_.size(); ++seat) {
        if (seatDestinations_[seat] != stopId || seatStopRequests_[seat]) {
            continue;
        }
        const auto& destination = seatPedestrianJourneys_[seat]
                                      ? seatPedestrianJourneys_[seat]->destination
                                      : seatDestinationPositions_[seat].value_or(stopPosition);
        if (std::hypot(destination[0] - busPosition[0], destination[1] - busPosition[1]) <=
            passengerStopRequestRadiusMeters) {
            seatStopRequests_[seat] = true;
            ++passengerStopRequestSequence_;
        }
    }
}

void MapPassengerServiceRuntime::rearmPassengerStopRequestsAfterStop(int stopId) {
    if (stopId <= 0) {
        throw std::invalid_argument("Served passenger stop must have a positive ID");
    }
    for (std::size_t seat = 0; seat < seatDestinations_.size(); ++seat) {
        if (seatDestinations_[seat] &&
            (*seatDestinations_[seat] != stopId || seatOutsideAlightingRadius_[seat])) {
            seatStopRequests_[seat] = false;
        }
    }
}

std::size_t MapPassengerServiceRuntime::waitingPassengers(int stopId) const noexcept {
    const auto found = waitingByStop_.find(stopId);
    return found == waitingByStop_.end() ? 0 : found->second;
}

void MapPassengerServiceRuntime::setPassengerAnimationDuration(double seconds) {
    if (!std::isfinite(seconds) || seconds <= 0.0) {
        throw std::invalid_argument("Passenger animation duration must be finite and positive");
    }
    if (!boardingPassengers_.empty()) {
        setPassengerAnimationDurationForSeat(boardingPassengers_.front().seatIndex, seconds);
    } else if (alightingSeat_) {
        if (!alightingAnimationDurationSet_) {
            if (seconds < alightingAccumulatorSeconds_) {
                throw std::invalid_argument("Alighting duration is less than elapsed time");
            }
            alightingAnimationSeconds_ = seconds;
            alightingAnimationDurationSet_ = true;
            queuedAlightingAnimationSeconds_[*alightingSeat_] = seconds;
            queuedAlightingAnimationDurationSet_[*alightingSeat_] = true;
        }
    } else {
        throw std::logic_error("Cannot set animation duration without an active passenger");
    }
    updatePassengerPathLinkIndex();
}

void MapPassengerServiceRuntime::setPassengerAnimationDurationForSeat(std::size_t seatIndex,
                                                                      double seconds) {
    if (!std::isfinite(seconds) || seconds <= 0.0) {
        throw std::invalid_argument("Passenger animation duration must be finite and positive");
    }
    const auto passenger =
        std::ranges::find(boardingPassengers_, seatIndex, &BoardingPassenger::seatIndex);
    if (passenger == boardingPassengers_.end()) {
        throw std::logic_error("Cannot set boarding duration without an active passenger");
    }
    if (!passenger->animationDurationSet) {
        if (seconds < passenger->accumulatorSeconds) {
            throw std::invalid_argument("Boarding duration is less than elapsed time");
        }
        passenger->animationSeconds = seconds;
        passenger->animationDurationSet = true;
    }
    updatePassengerPathLinkIndex();
}

void MapPassengerServiceRuntime::setBoardingDoorClearanceProgress(std::size_t seatIndex,
                                                                  double progress) {
    if (!std::isfinite(progress) || progress < 0.0 || progress > 1.0) {
        throw std::invalid_argument(
            "Boarding door clearance progress must be finite and in [0, 1]");
    }
    const auto passenger =
        std::ranges::find(boardingPassengers_, seatIndex, &BoardingPassenger::seatIndex);
    if (passenger == boardingPassengers_.end()) {
        throw std::logic_error("Cannot set door clearance without an active boarding passenger");
    }
    passenger->doorClearanceProgress = progress;
}

void MapPassengerServiceRuntime::appendSeats(std::size_t count) {
    if (count > seatDestinations_.max_size() - seatDestinations_.size()) {
        throw std::length_error("Passenger seat count exceeds the supported limit");
    }
    const std::size_t newSize = seatDestinations_.size() + count;
    seatDestinations_.resize(newSize);
    seatPassengerModelIndices_.resize(newSize);
    seatPedestrianJourneys_.resize(newSize);
    seatDestinationPositions_.resize(newSize);
    seatStopRequests_.resize(newSize, false);
    seatOutsideAlightingRadius_.resize(newSize, false);
    seatForcedAlighting_.resize(newSize, false);
    queuedAlightingAccumulatorSeconds_.resize(newSize, 0.0);
    queuedAlightingAnimationSeconds_.resize(newSize, 0.75);
    queuedAlightingAnimationDurationSet_.resize(newSize, false);
    queuedAlightingTargetProgress_.resize(newSize, 0.0);
}

void MapPassengerServiceRuntime::setAlightingPassengerAnimationDuration(double seconds) {
    if (!std::isfinite(seconds) || seconds <= 0.0) {
        throw std::invalid_argument("Passenger animation duration must be finite and positive");
    }
    if (!alightingSeat_) {
        throw std::logic_error("Cannot set alighting duration without an active passenger");
    }
    if (!alightingAnimationDurationSet_) {
        if (seconds < alightingAccumulatorSeconds_) {
            throw std::invalid_argument("Alighting duration is less than elapsed time");
        }
        alightingAnimationSeconds_ = seconds;
        alightingAnimationDurationSet_ = true;
        queuedAlightingAnimationSeconds_[*alightingSeat_] = seconds;
        queuedAlightingAnimationDurationSet_[*alightingSeat_] = true;
    }
    updatePassengerPathLinkIndex();
}

void MapPassengerServiceRuntime::setQueuedAlightingPassengerAnimation(std::size_t seatIndex,
                                                                      double seconds,
                                                                      double queueProgress) {
    if (!std::isfinite(seconds) || seconds <= 0.0 || !std::isfinite(queueProgress) ||
        queueProgress < 0.0 || queueProgress >= 1.0 ||
        std::ranges::find(queuedAlightingSeats_, seatIndex) == queuedAlightingSeats_.end()) {
        throw std::invalid_argument("Queued alighting animation parameters are invalid");
    }
    if (!queuedAlightingAnimationDurationSet_[seatIndex]) {
        if (seconds < queuedAlightingAccumulatorSeconds_[seatIndex]) {
            throw std::invalid_argument("Queued alighting duration is less than elapsed time");
        }
        queuedAlightingAnimationSeconds_[seatIndex] = seconds;
        queuedAlightingAnimationDurationSet_[seatIndex] = true;
    }
    queuedAlightingTargetProgress_[seatIndex] =
        std::max(queuedAlightingTargetProgress_[seatIndex], queueProgress);
}

void MapPassengerServiceRuntime::setAlightingDoorWaitProgress(std::optional<double> progress) {
    if (!alightingSeat_) {
        throw std::logic_error("Cannot set exit wait progress without an active alighter");
    }
    if (progress && (!std::isfinite(*progress) || *progress < 0.0 || *progress >= 1.0)) {
        throw std::invalid_argument("Exit wait progress must be finite and in [0, 1)");
    }
    alightingDoorWaitProgress_ = progress;
}

void MapPassengerServiceRuntime::setPassengerPathLinkProgressProfile(
    std::vector<std::pair<double, std::optional<std::size_t>>> profile) {
    double previousProgress = 0.0;
    for (const auto& segment : profile) {
        const double endProgress = segment.first;
        if (!std::isfinite(endProgress) || endProgress <= previousProgress || endProgress > 1.0) {
            throw std::invalid_argument(
                "Passenger path-link progress profile must have increasing ends in (0, 1]");
        }
        previousProgress = endProgress;
    }
    if (!profile.empty() && previousProgress != 1.0) {
        throw std::invalid_argument("Passenger path-link progress profile must end at 1");
    }
    passengerPathLinkProgressProfile_ = std::move(profile);
    if (!boardingPassengers_.empty()) {
        boardingPassengers_.front().pathLinkProgressProfile = passengerPathLinkProgressProfile_;
    }
    updatePassengerPathLinkIndex();
}

void MapPassengerServiceRuntime::setPassengerPathLinkProgressProfileForSeat(
    std::size_t seatIndex, std::vector<std::pair<double, std::optional<std::size_t>>> profile) {
    double previousProgress = 0.0;
    for (const auto& segment : profile) {
        const double endProgress = segment.first;
        if (!std::isfinite(endProgress) || endProgress <= previousProgress || endProgress > 1.0) {
            throw std::invalid_argument(
                "Passenger path-link progress profile must have increasing ends in (0, 1]");
        }
        previousProgress = endProgress;
    }
    if (!profile.empty() && previousProgress != 1.0) {
        throw std::invalid_argument("Passenger path-link progress profile must end at 1");
    }
    const auto passenger =
        std::ranges::find(boardingPassengers_, seatIndex, &BoardingPassenger::seatIndex);
    if (passenger == boardingPassengers_.end()) {
        throw std::logic_error("Cannot set path profile without an active boarding passenger");
    }
    passenger->pathLinkProgressProfile = std::move(profile);
    updatePassengerPathLinkIndex();
}

void MapPassengerServiceRuntime::setAlightingPassengerPathLinkProgressProfile(
    std::vector<std::pair<double, std::optional<std::size_t>>> profile) {
    double previousProgress = 0.0;
    for (const auto& segment : profile) {
        const double endProgress = segment.first;
        if (!std::isfinite(endProgress) || endProgress <= previousProgress || endProgress > 1.0) {
            throw std::invalid_argument(
                "Passenger path-link progress profile must have increasing ends in (0, 1]");
        }
        previousProgress = endProgress;
    }
    if (!profile.empty() && previousProgress != 1.0) {
        throw std::invalid_argument("Passenger path-link progress profile must end at 1");
    }
    passengerPathLinkProgressProfile_ = std::move(profile);
    updatePassengerPathLinkIndex();
}

void MapPassengerServiceRuntime::clearPassengerPathLinkProgressProfile() noexcept {
    passengerPathLinkProgressProfile_.clear();
    passengerPathLinkIndex_.reset();
    for (auto& passenger : boardingPassengers_) {
        passenger.pathLinkProgressProfile.clear();
        passenger.pathLinkIndex.reset();
    }
}

void MapPassengerServiceRuntime::updatePassengerPathLinkIndex() noexcept {
    passengerPathLinkIndex_.reset();
    if (alightingSeat_) {
        const double progress = alightingProgress();
        const auto segment = std::find_if(
            passengerPathLinkProgressProfile_.begin(), passengerPathLinkProgressProfile_.end(),
            [progress](const auto& candidate) { return progress <= candidate.first; });
        if (segment != passengerPathLinkProgressProfile_.end()) {
            passengerPathLinkIndex_ = segment->second;
        }
    }
    for (auto& passenger : boardingPassengers_) {
        passenger.pathLinkIndex.reset();
        const double progress =
            std::clamp(passenger.accumulatorSeconds / passenger.animationSeconds, 0.0, 1.0);
        const auto segment = std::find_if(
            passenger.pathLinkProgressProfile.begin(), passenger.pathLinkProgressProfile.end(),
            [progress](const auto& candidate) { return progress <= candidate.first; });
        if (segment != passenger.pathLinkProgressProfile.end()) {
            passenger.pathLinkIndex = segment->second;
        }
    }
}

std::size_t
MapPassengerServiceRuntime::passengerCountOnPathLink(std::size_t linkIndex) const noexcept {
    const auto boardingCount = static_cast<std::size_t>(
        std::count_if(boardingPassengers_.begin(), boardingPassengers_.end(),
                      [linkIndex](const BoardingPassenger& passenger) {
                          return passenger.pathLinkIndex == linkIndex;
                      }));
    return boardingCount + (alightingSeat_ && passengerPathLinkIndex_ == linkIndex ? 1 : 0);
}

std::size_t MapPassengerServiceRuntime::passengerCountOnSeat(std::size_t seatIndex) const noexcept {
    return seatIndex < seatDestinations_.size() && seatDestinations_[seatIndex].has_value() ? 1 : 0;
}

std::optional<std::size_t>
MapPassengerServiceRuntime::passengerModelIndexOnSeat(std::size_t seatIndex) const noexcept {
    return seatIndex < seatPassengerModelIndices_.size() ? seatPassengerModelIndices_[seatIndex]
                                                         : std::nullopt;
}

std::optional<MapPassengerPedestrianJourney>
MapPassengerServiceRuntime::passengerPedestrianJourneyOnSeat(std::size_t seatIndex) const {
    return seatIndex < seatPedestrianJourneys_.size() ? seatPedestrianJourneys_[seatIndex]
                                                      : std::nullopt;
}

std::size_t MapPassengerServiceRuntime::onboardPassengerCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        seatDestinations_.begin(), seatDestinations_.end(),
        [](const std::optional<int>& destination) { return destination.has_value(); }));
}

std::size_t MapPassengerServiceRuntime::seatCount() const noexcept {
    return seatDestinations_.size();
}

void advanceMapPassengerServiceWithSharedQueue(MapPassengerServiceRuntime& service, int stopId,
                                               std::size_t& sharedWaitingPassengers,
                                               MapPassengerQueueIdentities& queueIdentities,
                                               double elapsedSeconds, bool allowBoarding,
                                               bool allowAlighting, bool holdAtStop,
                                               bool stopAfterAlightingPassenger,
                                               bool requireAnimationDuration) {
    if (stopId == 0) {
        throw std::invalid_argument(trafficInputError(
            "Shared passenger queue requires a valid stop ID", "stopId=", stopId,
            "waitingPassengers=", sharedWaitingPassengers, "elapsedSeconds=", elapsedSeconds));
    }
    if (service.currentStopId() != stopId) {
        throw std::invalid_argument("Shared passenger queue does not match the service stop");
    }
    service.setWaitingPassengers(stopId, sharedWaitingPassengers);
    service.advance(elapsedSeconds, allowBoarding, allowAlighting, holdAtStop,
                    stopAfterAlightingPassenger, &queueIdentities, requireAnimationDuration);
    sharedWaitingPassengers = service.waitingPassengers(stopId);
}

void departMapPassengerServiceWithSharedQueue(MapPassengerServiceRuntime& service,
                                              std::size_t& sharedWaitingPassengers,
                                              MapPassengerQueueIdentities& queueIdentities) {
    const int stopId = service.currentStopId();
    if (stopId == 0) {
        throw std::invalid_argument("Cannot depart a shared passenger queue without a stop ID");
    }
    const auto boardings = service.boardingPassengers();
    for (const auto& boarding : boardings) {
        if (boarding.modelIndex == 0) {
            throw std::logic_error("Boarding passenger has no model identity");
        }
    }
    service.setWaitingPassengers(stopId, sharedWaitingPassengers);
    service.depart();
    for (std::size_t index = 0; index < boardings.size(); ++index) {
        queueIdentities.returnPassenger(stopId, sharedWaitingPassengers + index,
                                        boardings[index].modelIndex);
    }
    sharedWaitingPassengers = service.waitingPassengers(stopId);
}

void endMapPassengerServiceWithSharedQueue(MapPassengerServiceRuntime& service,
                                           std::size_t& sharedWaitingPassengers,
                                           MapPassengerQueueIdentities& queueIdentities) {
    const int stopId = service.currentStopId();
    if (stopId == 0) {
        throw std::invalid_argument("Cannot end a shared passenger service without a stop ID");
    }
    const auto boardings = service.boardingPassengers();
    for (const auto& boarding : boardings) {
        if (boarding.modelIndex == 0) {
            throw std::logic_error("Boarding passenger has no model identity");
        }
    }
    service.setWaitingPassengers(stopId, sharedWaitingPassengers);
    service.endServiceAtCurrentStop();
    for (std::size_t index = 0; index < boardings.size(); ++index) {
        queueIdentities.returnPassenger(stopId, sharedWaitingPassengers + index,
                                        boardings[index].modelIndex);
    }
    sharedWaitingPassengers = service.waitingPassengers(stopId);
}

MapTrafficPassengerStopDepartureAction
mapTrafficPassengerStopDepartureAction(bool stopArrived, bool passengerServiceDwelling,
                                       bool departureRequested, double aiScheduledAtStation,
                                       bool retireAfterStop) noexcept {
    if (!stopArrived || passengerServiceDwelling) {
        return MapTrafficPassengerStopDepartureAction::None;
    }
    if (!departureRequested) {
        return MapTrafficPassengerStopDepartureAction::RequestDeparture;
    }
    if (aiScheduledAtStation != 0.0) {
        return MapTrafficPassengerStopDepartureAction::None;
    }
    return retireAfterStop ? MapTrafficPassengerStopDepartureAction::BeginRetirementRun
                           : MapTrafficPassengerStopDepartureAction::ResumeRoute;
}

} // namespace openbus::map
