#include "map/traffic/MapTrafficRuntime.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <ranges>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace openbus::map {

std::optional<MapPassengerPedestrianJourney>
MapTrafficLaneNetwork::passengerJourneyNear(const std::vector<int>& splineIds,
                                            const std::array<double, 3>& stopPosition,
                                            std::size_t seed, double maximumDistanceMeters) const {
    return passengerJourney(splineIds, stopPosition, seed, maximumDistanceMeters, std::nullopt, 0.0,
                            0.0);
}

double mapTrafficPedestrianLateralOffset(const MapTrafficRoute& route, std::size_t seed) {
    if (route.segments.empty()) {
        return 0.0;
    }
    double halfWidth = std::numeric_limits<double>::infinity();
    for (const MapTrafficRouteSegment& segment : route.segments) {
        if (!std::isfinite(segment.pathWidthMeters) || segment.pathWidthMeters <= 0.0) {
            return 0.0;
        }
        halfWidth = std::min(halfWidth, segment.pathWidthMeters * 0.5);
    }
    if (!std::isfinite(halfWidth) || halfWidth <= 0.0) {
        return 0.0;
    }
    constexpr std::size_t bucketCount = 1001;
    const std::size_t bucket = (seed * 2654435761ULL + 1013904223ULL) % bucketCount;
    const double position = static_cast<double>(bucket) / static_cast<double>(bucketCount - 1);
    return (position * 2.0 - 1.0) * halfWidth;
}

std::optional<MapPassengerPedestrianJourney> MapTrafficLaneNetwork::passengerJourneyBetween(
    const std::vector<int>& splineIds, const std::array<double, 3>& startPosition,
    const std::array<double, 3>& destinationPosition, std::size_t seed,
    double maximumConnectorMeters, double maximumRouteMeters) const {
    return passengerJourney(splineIds, startPosition, seed, maximumConnectorMeters,
                            destinationPosition, maximumConnectorMeters, maximumRouteMeters);
}

std::optional<MapPassengerPedestrianJourney> MapTrafficLaneNetwork::passengerJourney(
    const std::vector<int>& splineIds, const std::array<double, 3>& startPosition, std::size_t seed,
    double maximumStartDistanceMeters,
    const std::optional<std::array<double, 3>>& destinationPosition, double maximumConnectorMeters,
    double maximumRouteMeters) const {
    if (!finalized_) {
        throw std::logic_error("Pedestrian journey requires a finalized lane network");
    }
    if (!std::isfinite(maximumStartDistanceMeters) || maximumStartDistanceMeters < 0.0 ||
        !std::ranges::all_of(
            startPosition, [](double value) { return std::isfinite(value); }) ||
        (destinationPosition &&
         (!std::ranges::all_of(
              *destinationPosition, [](double value) { return std::isfinite(value); }) ||
          !std::isfinite(maximumConnectorMeters) || maximumConnectorMeters < 0.0 ||
          !std::isfinite(maximumRouteMeters) || maximumRouteMeters <= 0.0))) {
        throw std::invalid_argument("Pedestrian journey position or search radius is invalid");
    }
    struct Candidate {
        int splineId;
        std::size_t laneSelector;
        double distanceAlongLane;
        double distanceToStop;
    };
    std::vector<Candidate> candidates;
    for (const int splineId : splineIds) {
        const auto lanes = lanesBySpline_.find(splineId);
        if (lanes == lanesBySpline_.end()) {
            continue;
        }
        for (std::size_t selector = 0; selector < lanes->second.size(); ++selector) {
            const auto lane = lanes->second[selector];
            const double length = lengths_[lane];
            MapTrafficRoute single;
            single.segments.push_back(segments_[lane]);
            single.cumulativeEndDistances.push_back(length);
            single.totalLength = length;
            double bestDistance = std::numeric_limits<double>::infinity();
            double bestAlong = 0.0;
            const std::size_t samples = std::max<std::size_t>(
                1, static_cast<std::size_t>(std::ceil(length / (destinationPosition ? 1.0 : 2.0))));
            for (std::size_t sample = 0; sample <= samples; ++sample) {
                const double along = length * static_cast<double>(sample) / samples;
                const auto pose = sampleMapTrafficRoute(single, along, 0.0);
                if (!pose) {
                    throw std::runtime_error("Cannot sample a pedestrian lane");
                }
                if (std::abs(pose->position[2] - startPosition[2]) >
                    (destinationPosition ? 0.5 : 2.0)) {
                    continue;
                }
                const double distance = std::hypot(pose->position[0] - startPosition[0],
                                                   pose->position[1] - startPosition[1]);
                if (distance < bestDistance) {
                    bestDistance = distance;
                    bestAlong = along;
                }
            }
            if (bestDistance <= maximumStartDistanceMeters) {
                candidates.push_back({splineId, selector, bestAlong, bestDistance});
            }
        }
    }
    std::ranges::sort(candidates, [](const auto& first, const auto& second) {
        return std::tie(first.distanceToStop, first.splineId, first.laneSelector) <
               std::tie(second.distanceToStop, second.splineId, second.laneSelector);
    });
    std::optional<MapPassengerPedestrianJourney> bestJourney;
    double bestWalkingDistance = std::numeric_limits<double>::infinity();
    for (const auto& candidate : candidates) {
        const std::size_t routeVariantCount = destinationPosition ? 16 : 1;
        for (std::size_t routeVariant = 0; routeVariant < routeVariantCount; ++routeVariant) {
            const std::size_t routeSeed = destinationPosition ? seed + routeVariant : 0;
            auto route = buildRoute(candidate.splineId, candidate.laneSelector, routeSeed);
            if (!route) {
                continue;
            }
            const double lateralOffsetMeters = mapTrafficPedestrianLateralOffset(*route, seed);
            if (!destinationPosition) {
                if (route->totalLength - candidate.distanceAlongLane < 5.0) {
                    continue;
                }
                const double destinationDistance =
                    std::min(route->totalLength - 0.01,
                             candidate.distanceAlongLane + 15.0 + static_cast<double>(seed % 31));
                const auto destination =
                    sampleMapTrafficRoute(*route, destinationDistance, lateralOffsetMeters);
                if (!destination) {
                    throw std::runtime_error("Cannot sample a pedestrian destination");
                }
                return MapPassengerPedestrianJourney{
                    std::make_shared<const MapTrafficRoute>(std::move(*route)),
                    candidate.distanceAlongLane, destinationDistance, destination->position,
                    lateralOffsetMeters};
            }

            const double lastRouteDistance = std::min(
                route->totalLength - 0.01, candidate.distanceAlongLane + maximumRouteMeters);
            if (lastRouteDistance < candidate.distanceAlongLane) {
                continue;
            }
            const auto routeView = std::make_shared<const MapTrafficRoute>(*route);
            const double routeSpan = lastRouteDistance - candidate.distanceAlongLane;
            const std::size_t sampleCount =
                std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(routeSpan / 0.5)));
            for (std::size_t sample = 0; sample <= sampleCount; ++sample) {
                const double destinationDistance =
                    candidate.distanceAlongLane +
                    routeSpan * static_cast<double>(sample) / static_cast<double>(sampleCount);
                const auto destination =
                    sampleMapTrafficRoute(*route, destinationDistance, lateralOffsetMeters);
                if (!destination) {
                    throw std::runtime_error("Cannot sample a pedestrian destination");
                }
                if (std::abs(destination->position[2] - (*destinationPosition)[2]) > 0.5) {
                    continue;
                }
                const double connectorDistance =
                    std::hypot(destination->position[0] - (*destinationPosition)[0],
                               destination->position[1] - (*destinationPosition)[1]);
                if (connectorDistance > maximumConnectorMeters) {
                    continue;
                }
                const double walkingDistance = candidate.distanceToStop + destinationDistance -
                                               candidate.distanceAlongLane + connectorDistance;
                if (walkingDistance < bestWalkingDistance) {
                    bestWalkingDistance = walkingDistance;
                    bestJourney = MapPassengerPedestrianJourney{
                        routeView, candidate.distanceAlongLane, destinationDistance,
                        destination->position, lateralOffsetMeters};
                }
            }
        }
    }
    return bestJourney;
}

} // namespace openbus::map
