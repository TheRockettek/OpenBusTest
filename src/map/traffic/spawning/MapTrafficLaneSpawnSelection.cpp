#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::trafficInputError;

std::vector<MapTrafficLaneStart> MapTrafficLaneNetwork::entryLanes() const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before entry lookup",
                              "finalized=", finalized_));
    }
    std::vector<MapTrafficLaneStart> entries;
    for (const auto& [splineId, lanes] : lanesBySpline_) {
        for (std::size_t lane = 0; lane < lanes.size(); ++lane) {
            if (incoming_[lanes[lane]] == 0 && !next_[lanes[lane]].empty()) {
                entries.push_back({splineId, lane});
            }
        }
    }
    std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) {
        return std::pair{a.splineId, a.laneSelector} < std::pair{b.splineId, b.laneSelector};
    });
    return entries;
}

std::optional<MapTrafficLaneStart>
MapTrafficLaneNetwork::selectEntryLane(MapTrafficVehicleFilter vehicle,
                                       std::size_t selectionSeed) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before entry lookup",
                              "finalized=", finalized_, "selectionSeed=", selectionSeed));
    }
    if (selectionSeed == 0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic entry selection seed must be nonzero", "selectionSeed=", selectionSeed));
    }
    return selectLane(vehicle, selectionSeed, entryLanes());
}

std::vector<MapTrafficLaneStart> MapTrafficLaneNetwork::spawnLanes() const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before spawn lookup",
                              "finalized=", finalized_));
    }
    return spawnLanes_;
}

std::optional<MapTrafficLaneStart>
MapTrafficLaneNetwork::selectSpawnLane(MapTrafficVehicleFilter vehicle,
                                       std::size_t selectionSeed) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before spawn lookup",
                              "finalized=", finalized_, "selectionSeed=", selectionSeed));
    }
    if (selectionSeed == 0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic spawn selection seed must be nonzero", "selectionSeed=", selectionSeed));
    }
    const auto& cache = spawnLaneSelectionCache_;

    const SpawnLaneFilterKey key =
        std::make_tuple(vehicle.vehicleType, vehicle.unscheduledGroupIndex, vehicle.scheduled,
                        vehicle.trafficRuleGroupIndex);
    std::shared_ptr<const SpawnLaneSelection> selection;
    {
        std::lock_guard<std::mutex> lock(cache->mutex);
        auto found = cache->selections.find(key);
        if (found == cache->selections.end()) {
            auto filtered = std::make_shared<SpawnLaneSelection>();
            std::vector<std::pair<std::size_t, double>> eligible;
            eligible.reserve(spawnLanes_.size());
            double maximumDensity = 0.0;
            for (std::size_t laneIndex = 0; laneIndex < spawnLanes_.size(); ++laneIndex) {
                const MapTrafficLaneStart& entry = spawnLanes_[laneIndex];
                const auto laneGroup = lanesBySpline_.find(entry.splineId);
                if (laneGroup == lanesBySpline_.end() || laneGroup->second.empty()) {
                    continue;
                }
                const MapTrafficRouteSegment& segment =
                    segments_[laneGroup->second[entry.laneSelector % laneGroup->second.size()]];
                const double density = mapTrafficPathDensityForVehicle(segment.pathRules, vehicle);
                if (!mapTrafficPathAllowsVehicle(segment.pathRules, vehicle)) {
                    continue;
                }
                maximumDensity = std::max(maximumDensity, density);
                eligible.emplace_back(laneIndex, density);
            }
            filtered->candidates.reserve(eligible.size());
            for (const auto& [laneIndex, density] : eligible) {
                const double weight = density / maximumDensity;
                filtered->totalWeight += weight;
                filtered->candidates.push_back({laneIndex, weight});
            }
            if (cache->selections.size() >= 128) {
                cache->selections.clear();
            }
            found = cache->selections.emplace(key, std::move(filtered)).first;
        }
        selection = found->second;
    }
    if (selection->candidates.empty()) {
        return std::nullopt;
    }

    std::uint64_t mixedSeed = static_cast<std::uint64_t>(selectionSeed);
    mixedSeed += 0x9e3779b97f4a7c15ULL;
    mixedSeed = (mixedSeed ^ (mixedSeed >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    mixedSeed = (mixedSeed ^ (mixedSeed >> 27U)) * 0x94d049bb133111ebULL;
    mixedSeed ^= mixedSeed >> 31U;
    double weightedSelection =
        static_cast<double>(static_cast<long double>(mixedSeed) /
                            static_cast<long double>(std::numeric_limits<std::uint64_t>::max()) *
                            static_cast<long double>(selection->totalWeight));
    for (const WeightedSpawnLane& candidate : selection->candidates) {
        if (weightedSelection < candidate.weight) {
            return spawnLanes_[candidate.laneIndex];
        }
        weightedSelection -= candidate.weight;
    }
    return spawnLanes_[selection->candidates.back().laneIndex];
}

std::optional<MapTrafficLaneStart> MapTrafficLaneNetwork::selectSpawnLaneInTiles(
    MapTrafficVehicleFilter vehicle, std::size_t selectionSeed,
    const std::vector<std::pair<int, int>>& activeTiles) const {
    if (!finalized_) {
        throw std::logic_error("Traffic lane network must be finalized before spawn lookup");
    }
    if (selectionSeed == 0) {
        throw std::invalid_argument("Traffic spawn selection seed must be nonzero");
    }
    std::vector<MapTrafficLaneStart> candidates;
    for (const MapTrafficLaneStart& entry : spawnLanes_) {
        const auto& lanes = lanesBySpline_.at(entry.splineId);
        const std::size_t laneIndex = lanes[entry.laneSelector];
        const auto& segment = segments_[laneIndex];
        const double tileSize = segment.spline.coordinates.tileSize;
        const auto& start = laneStarts_[laneIndex].position;
        if (std::any_of(activeTiles.begin(), activeTiles.end(), [&](const auto& tile) {
                if (tile.first == segment.spline.tileX && tile.second == segment.spline.tileY) {
                    return true;
                }
                const double minX = static_cast<double>(tile.first) * tileSize;
                const double minY = static_cast<double>(tile.second) * tileSize;
                const double dx = std::max({minX - start[0], 0.0, start[0] - minX - tileSize});
                const double dy = std::max({minY - start[1], 0.0, start[1] - minY - tileSize});
                return std::hypot(dx, dy) <= lengths_[laneIndex] + 0.01;
            })) {
            candidates.push_back(entry);
        }
    }
    return selectLane(vehicle, selectionSeed, candidates);
}

std::optional<MapTrafficLaneStart>
MapTrafficLaneNetwork::selectLane(MapTrafficVehicleFilter vehicle, std::size_t selectionSeed,
                                  const std::vector<MapTrafficLaneStart>& laneStarts) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before lane selection",
                              "finalized=", finalized_, "selectionSeed=", selectionSeed,
                              "laneStartCount=", laneStarts.size()));
    }
    struct WeightedEntry {
        MapTrafficLaneStart entry;
        double density;
    };
    std::vector<WeightedEntry> candidates;
    double maximumDensity = 0.0;
    for (const MapTrafficLaneStart& entry : laneStarts) {
        const auto laneGroup = lanesBySpline_.find(entry.splineId);
        if (laneGroup == lanesBySpline_.end() || laneGroup->second.empty()) {
            continue;
        }
        const MapTrafficRouteSegment& segment =
            segments_[laneGroup->second[entry.laneSelector % laneGroup->second.size()]];
        const double density = mapTrafficPathDensityForVehicle(segment.pathRules, vehicle);
        if (!mapTrafficPathAllowsVehicle(segment.pathRules, vehicle)) {
            continue;
        }
        maximumDensity = std::max(maximumDensity, density);
        candidates.push_back({entry, density});
    }
    if (candidates.empty()) {
        return std::nullopt;
    }
    double totalWeight = 0.0;
    for (const WeightedEntry& candidate : candidates) {
        totalWeight += candidate.density / maximumDensity;
    }
    std::uint64_t mixedSeed = static_cast<std::uint64_t>(selectionSeed);
    mixedSeed += 0x9e3779b97f4a7c15ULL;
    mixedSeed = (mixedSeed ^ (mixedSeed >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    mixedSeed = (mixedSeed ^ (mixedSeed >> 27U)) * 0x94d049bb133111ebULL;
    mixedSeed ^= mixedSeed >> 31U;
    double selection =
        static_cast<double>(static_cast<long double>(mixedSeed) /
                            static_cast<long double>(std::numeric_limits<std::uint64_t>::max()) *
                            static_cast<long double>(totalWeight));
    for (const WeightedEntry& candidate : candidates) {
        const double weight = candidate.density / maximumDensity;
        if (selection < weight) {
            return candidate.entry;
        }
        selection -= weight;
    }
    return candidates.back().entry;
}

} // namespace openbus::map
