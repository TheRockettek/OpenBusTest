#include "app/runtime/RenderLoopInternal.h"

#include "core/PerfTrace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <vector>

void RenderLoop::updatePassengerMass(BusSimulation& simulation) {
    TraceScope massTrace("passenger", "RenderLoop::updatePlayerVariables.passengerMass");
    std::vector<std::vector<BusPassengerMassPoint>> passengerMassPointsBySection;
    if (playerVehicle_ != nullptr && playerVehicle_->passengers) {
        passengerMassPointsBySection.resize(playerVehicle_->passengers->sections.size());
        const auto& service = playerVehicle_->passengers->service;
        for (std::size_t seatIndex = 0; seatIndex < service.seatCount(); ++seatIndex) {
            if (service.passengerCountOnSeat(seatIndex) == 0) {
                continue;
            }
            const auto modelIndex = service.passengerModelIndexOnSeat(seatIndex);
            if (!modelIndex || scheduledPassengerHumanMassesKg_.empty()) {
                continue;
            }
            const auto& passengerMass =
                scheduledPassengerHumanMassesKg_[*modelIndex %
                                                 scheduledPassengerHumanMassesKg_.size()];
            if (passengerMass && *passengerMass > 0.0) {
                const std::size_t sectionIndex =
                    playerVehicle_->passengers->sectionIndexForSeat(seatIndex);
                const auto& cabin = playerVehicle_->passengers->sectionConfiguration(sectionIndex);
                const std::size_t localSeatIndex =
                    playerVehicle_->passengers->localSeatIndex(seatIndex);
                const auto& sectionVehicle =
                    playerVehicle_->passengers->sectionVehicle(sectionIndex);
                if (sectionVehicle == nullptr) {
                    throw std::logic_error("Passenger mass point has no owning vehicle section");
                }
                const auto& seat = cabin.passengerPositions.at(localSeatIndex);
                const auto standingPoint =
                    passengerCabinStandingPoint(seat.position, seat.seatHeight);
                const auto modelPoint = passengerCabinModelPoint(standingPoint);
                passengerMassPointsBySection[sectionIndex].push_back(
                    {localSeatIndex,
                     *passengerMass,
                     {modelPoint[0], modelPoint[1], modelPoint[2] + sectionVehicle->modelOffsetZ}});
            }
        }
    }
    if (!passengerMassPointsBySection.empty()) {
        simulation.setPassengerMassPoints(passengerMassPointsBySection.front());
        for (std::size_t sectionIndex = 1; sectionIndex < passengerMassPointsBySection.size();
             ++sectionIndex) {
            Vehicle* const sectionVehicle =
                playerVehicle_->passengers->sectionVehicle(sectionIndex);
            if (sectionVehicle == nullptr || sectionVehicle->passengerMassSimulation == nullptr) {
                if (!passengerMassPointsBySection[sectionIndex].empty()) {
                    throw std::logic_error(
                        "Articulated passenger mass points have no section simulation");
                }
                continue;
            }
            sectionVehicle->passengerMassSimulation->setPassengerMassPoints(
                passengerMassPointsBySection[sectionIndex]);
        }
    } else {
        simulation.setPassengerMassPoints({});
    }
    massTrace.finish();
}

void RenderLoop::updatePassengerCoinAnimations(BusSimulation& simulation) {
    TraceScope coinsTrace("passenger", "RenderLoop::updatePlayerVariables.coinAnimations");
    const double simulationTime = simulation.simulationTime();
    std::erase_if(passengerCoinAnimations_,
                  [simulationTime](const PassengerCoinAnimation& animation) {
                      return simulationTime - animation.startedAtSeconds > 0.8;
                  });
    std::unordered_set<Vehicle*> observedCoinVehicles;
    const auto observeDispensedCoins = [&](Vehicle& vehicle,
                                           const openbus::map::MapTrafficPose& busPose) {
        observedCoinVehicles.insert(&vehicle);
        auto& observedCounts = observedPassengerCoinCounts_[&vehicle];
        observedCounts.resize(passengerCurrency_.coins.size(), 0.0);
        std::array<double, 3> localCoinPosition = {};
        if (vehicle.passengers) {
            const auto& cabin = vehicle.passengers->configuration();
            if (cabin.passengerTicketChangePoint) {
                localCoinPosition = cabin.passengerTicketChangePoint->position;
            } else if (cabin.passengerTicketMoneyPoint) {
                localCoinPosition = cabin.passengerTicketMoneyPoint->position;
            } else if (!cabin.passengerTicketSaleMachines.empty()) {
                localCoinPosition = cabin.passengerTicketSaleMachines.front().position;
            }
        }
        const auto worldCoinPosition =
            passengerVehicleLocalPose(busPose, localCoinPosition).position;
        for (std::size_t coinIndex = 0; coinIndex < observedCounts.size(); ++coinIndex) {
            const std::string counterName =
                "cash_coin_dispensed_count_" + std::to_string(coinIndex);
            const double currentCount = vehicle.variables.get(counterName);
            const std::size_t visualBurst = openbus::app::passengerCoinVisualBurstCount(
                observedCounts[coinIndex], currentCount);
            if (currentCount < observedCounts[coinIndex]) {
                observedCounts[coinIndex] = currentCount;
                continue;
            }
            for (std::size_t burstIndex = 0; burstIndex < visualBurst; ++burstIndex) {
                if (passengerCoinAnimations_.size() >= 128) {
                    break;
                }
                auto position = worldCoinPosition;
                const double spread = (static_cast<double>(burstIndex) -
                                       (static_cast<double>(visualBurst) - 1.0) * 0.5) *
                                      0.025;
                position[0] += std::cos(busPose.headingRadians) * spread;
                position[1] += std::sin(busPose.headingRadians) * spread;
                passengerCoinAnimations_.push_back(
                    {position, busPose.headingRadians, simulationTime, coinIndex});
            }
            observedCounts[coinIndex] = currentCount;
        }
    };
    if (playerVehicle_ != nullptr) {
        const BodyPose chassis = simulation.chassisPose();
        openbus::map::MapTrafficPose playerPose;
        playerPose.position =
            transformLocalPoint(chassis, {0.0, 0.0, playerVehicle_->modelOffsetZ});
        playerPose.headingRadians = std::atan2(chassis.rotation[0], chassis.rotation[3]);
        observeDispensedCoins(*playerVehicle_, playerPose);
    }
    for (const TrafficVehicleState& trafficVehicle : trafficFleet_.vehicles) {
        if (trafficVehicle.vehicle == nullptr || !trafficVehicle.bus) {
            continue;
        }
        const auto busPose = openbus::map::sampleMapTrafficActorPose(
            trafficVehicle.actor, trafficVehicle.actor.distanceMeters);
        if (!busPose) {
            throw std::runtime_error("Cannot sample bus pose for passenger coin animation");
        }
        auto adjustedBusPose = *busPose;
        adjustedBusPose.position[2] += trafficVehicle.vehicle->aiDeltaHeight;
        observeDispensedCoins(*trafficVehicle.vehicle, adjustedBusPose);
    }
    std::erase_if(observedPassengerCoinCounts_, [&observedCoinVehicles](const auto& entry) {
        return !observedCoinVehicles.contains(entry.first);
    });
    coinsTrace.finish();
}
