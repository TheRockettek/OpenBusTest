#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <map>
#include <queue>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::detectRoundaboutLanes;
using detail::mapTrafficCurveFitsMinimumTurnRadius;
using detail::trafficInputError;

void MapTrafficLaneNetwork::addSegment(MapTrafficRouteSegment segment) {
    const std::pair tile{segment.spline.tileX, segment.spline.tileY};
    const int splineId = segment.spline.placement.splineId;
    double length = segment.spline.placement.length;
    if (segment.points.empty() && !segment.spline.placement.geometryValid) {
        throw std::invalid_argument(trafficInputError(
            "Traffic lane has invalid spline geometry",
            "splineId=", segment.spline.placement.splineId,
            "geometryValid=", segment.spline.placement.geometryValid, "length=", length));
    }
    if (!segment.points.empty()) {
        length = 0.0;
        for (std::size_t pointIndex = 0; pointIndex < segment.points.size(); ++pointIndex) {
            const auto& point = segment.points[pointIndex];
            if (!std::all_of(point.begin(), point.end(),
                             [](double value) { return std::isfinite(value); })) {
                throw std::invalid_argument(trafficInputError(
                    "Traffic lane has non-finite points", "pointIndex=", pointIndex, "x=", point[0],
                    "y=", point[1], "z=", point[2]));
            }
        }
        for (std::size_t index = 1; index < segment.points.size(); ++index) {
            const auto& from = segment.points[index - 1];
            const auto& to = segment.points[index];
            length += std::hypot(to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        }
    }
    if (!std::isfinite(length) || length <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Traffic lane has invalid geometry", "splineId=", segment.spline.placement.splineId,
            "length=", length, "pointCount=", segment.points.size()));
    }
    lengths_.push_back(length);
    segments_.push_back(std::move(segment));
    splineIdsByTile_[tile].insert(splineId);
    finalized_ = false;
    spawnLaneSelectionCache_ = std::make_shared<SpawnLaneSelectionCache>();
}

std::vector<int>
MapTrafficLaneNetwork::splineIdsInTiles(const std::vector<std::pair<int, int>>& tiles) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before listing splines",
                              "finalized=", finalized_));
    }
    std::set<int> ids;
    for (const auto& tile : tiles) {
        const auto found = splineIdsByTile_.find(tile);
        if (found != splineIdsByTile_.end()) {
            ids.insert(found->second.begin(), found->second.end());
        }
    }
    return {ids.begin(), ids.end()};
}

void MapTrafficLaneNetwork::finalize() {
    if (finalized_) {
        throw std::logic_error(trafficInputError(
            "Traffic lane network is already finalized", "finalized=", finalized_,
            "segmentCount=", segments_.size(), "finalizedSegmentCount=", finalizedSegmentCount_));
    }
    if (finalizedSegmentCount_ != 0) {
        finalizeAppendedSegments();
        return;
    }
    constexpr double tolerance = 0.5;
    const auto cellFor = [](const std::array<double, 3>& position) -> Cell {
        return {static_cast<long long>(std::floor(position[0] / tolerance)),
                static_cast<long long>(std::floor(position[1] / tolerance))};
    };
    std::map<Cell, std::vector<std::size_t>> starts;
    for (std::size_t index = 0; index < segments_.size(); ++index) {
        MapTrafficRoute single;
        single.segments.push_back(segments_[index]);
        single.totalLength = lengths_[index];
        single.cumulativeEndDistances.push_back(single.totalLength);
        const auto start = sampleMapTrafficRoute(single, 0.0, 0.0);
        const auto end = sampleMapTrafficRoute(single, single.totalLength, 0.0);
        if (!start || !end) {
            throw std::runtime_error(trafficInputError(
                "Cannot sample traffic lane endpoints", "segmentIndex=", index,
                "totalLength=", single.totalLength, "startSampled=", start.has_value(),
                "endSampled=", end.has_value()));
        }
        laneStarts_.push_back(*start);
        laneEnds_.push_back(*end);
        double maximumCurvature = 0.0;
        for (double distance = 0.0; distance < single.totalLength; distance += 1.0) {
            const double endDistance = std::min(distance + 2.0, single.totalLength);
            const auto from = sampleMapTrafficRoute(single, distance, 0.0);
            const auto to = sampleMapTrafficRoute(single, endDistance, 0.0);
            const double span = std::hypot(to->position[0] - from->position[0],
                                           to->position[1] - from->position[1]);
            if (span > 1.0e-6) {
                maximumCurvature =
                    std::max(maximumCurvature,
                             std::abs(std::remainder(to->headingRadians - from->headingRadians,
                                                     2.0 * std::numbers::pi)) /
                                 span);
            }
        }
        maximumCurvatures_.push_back(maximumCurvature);
        starts[cellFor(start->position)].push_back(index);
        if (segments_[index].spline.placement.splineId != 0) {
            lanesBySpline_[segments_[index].spline.placement.splineId].push_back(index);
        }
    }
    laneStartCells_ = starts;
    for (std::size_t index = 0; index < laneEnds_.size(); ++index) {
        laneEndCells_[cellFor(laneEnds_[index].position)].push_back(index);
    }
    next_.resize(segments_.size());
    incoming_.resize(segments_.size());
    for (std::size_t index = 0; index < segments_.size(); ++index) {
        const auto& end = laneEnds_[index];
        const Cell cell = cellFor(end.position);
        for (long long x = -1; x <= 1; ++x) {
            for (long long y = -1; y <= 1; ++y) {
                const auto bucket = starts.find({cell.first + x, cell.second + y});
                if (bucket == starts.end()) {
                    continue;
                }
                for (const std::size_t candidate : bucket->second) {
                    const auto& start = laneStarts_[candidate];
                    const double distance = std::hypot(end.position[0] - start.position[0],
                                                       end.position[1] - start.position[1]);
                    if (candidate == index &&
                        (distance > 1.0e-6 ||
                         std::abs(end.position[2] - start.position[2]) > 1.0e-6)) {
                        continue;
                    }
                    if (distance > tolerance ||
                        std::abs(end.position[2] - start.position[2]) > tolerance) {
                        continue;
                    }
                    const double alignment = std::cos(end.headingRadians - start.headingRadians);
                    if (alignment >= -0.01) {
                        next_[index].push_back(candidate);
                        ++incoming_[candidate];
                    }
                }
            }
        }
        std::stable_sort(next_[index].begin(), next_[index].end(),
                         [&](std::size_t a, std::size_t b) {
                             return std::cos(end.headingRadians - laneStarts_[a].headingRadians) >
                                    std::cos(end.headingRadians - laneStarts_[b].headingRadians);
                         });
    }
    const std::size_t laneCount = segments_.size();
    const auto orientedStart = [&](std::size_t orientedLane) {
        if (orientedLane < laneCount) {
            return laneStarts_[orientedLane];
        }
        MapTrafficPose pose = laneEnds_[orientedLane - laneCount];
        pose.headingRadians += std::numbers::pi;
        return pose;
    };
    const auto orientedEnd = [&](std::size_t orientedLane) {
        if (orientedLane < laneCount) {
            return laneEnds_[orientedLane];
        }
        MapTrafficPose pose = laneStarts_[orientedLane - laneCount];
        pose.headingRadians += std::numbers::pi;
        return pose;
    };
    std::map<Cell, std::vector<std::size_t>> timetableStarts;
    timetableNext_.resize(laneCount * 2);
    for (std::size_t orientedLane = 0; orientedLane < laneCount * 2; ++orientedLane) {
        timetableStarts[cellFor(orientedStart(orientedLane).position)].push_back(orientedLane);
    }
    timetableStartCells_ = timetableStarts;
    for (std::size_t orientedLane = 0; orientedLane < laneCount * 2; ++orientedLane) {
        const MapTrafficPose end = orientedEnd(orientedLane);
        const Cell cell = cellFor(end.position);
        for (long long x = -1; x <= 1; ++x) {
            for (long long y = -1; y <= 1; ++y) {
                const auto bucket = timetableStarts.find({cell.first + x, cell.second + y});
                if (bucket == timetableStarts.end()) {
                    continue;
                }
                for (const std::size_t candidate : bucket->second) {
                    const MapTrafficPose start = orientedStart(candidate);
                    const double horizontal = std::hypot(end.position[0] - start.position[0],
                                                         end.position[1] - start.position[1]);
                    if (horizontal > tolerance ||
                        std::abs(end.position[2] - start.position[2]) > tolerance ||
                        std::cos(end.headingRadians - start.headingRadians) < -0.01) {
                        continue;
                    }
                    timetableNext_[orientedLane].push_back(candidate);
                }
            }
        }
        std::stable_sort(timetableNext_[orientedLane].begin(), timetableNext_[orientedLane].end(),
                         [&](std::size_t a, std::size_t b) {
                             return std::cos(end.headingRadians - orientedStart(a).headingRadians) >
                                    std::cos(end.headingRadians - orientedStart(b).headingRadians);
                         });
    }
    // Report open ends that nearly meet an aligned lane start. These usually indicate
    // authoring gaps or height mismatches rather than intentional dead ends.
    constexpr double nearMissMeters = 3.0;
    stats_ = {segments_.size(), 0, 0};
    nearMissByLane_.assign(segments_.size(), false);
    for (std::size_t index = 0; index < segments_.size(); ++index) {
        if (!next_[index].empty()) {
            continue;
        }
        ++stats_.deadEnds;
        const auto& end = laneEnds_[index];
        const Cell cell = cellFor(end.position);
        bool hasNearMiss = false;
        constexpr long long searchCells = static_cast<long long>(nearMissMeters / tolerance) + 1;
        for (long long x = -searchCells; x <= searchCells && !hasNearMiss; ++x) {
            for (long long y = -searchCells; y <= searchCells && !hasNearMiss; ++y) {
                const auto bucket = laneStartCells_.find({cell.first + x, cell.second + y});
                if (bucket == laneStartCells_.end()) {
                    continue;
                }
                for (const std::size_t candidate : bucket->second) {
                    const auto& start = laneStarts_[candidate];
                    if (candidate != index &&
                        std::hypot(end.position[0] - start.position[0],
                                   end.position[1] - start.position[1]) <= nearMissMeters &&
                        std::abs(end.position[2] - start.position[2]) <= nearMissMeters &&
                        std::cos(end.headingRadians - start.headingRadians) > 0.5) {
                        hasNearMiss = true;
                        break;
                    }
                }
            }
        }
        if (hasNearMiss) {
            nearMissByLane_[index] = true;
            ++stats_.nearMissDeadEnds;
        }
    }
    for (const auto& [splineId, indexes] : lanesBySpline_) {
        for (std::size_t laneSelector = 0; laneSelector < indexes.size(); ++laneSelector) {
            const std::size_t index = indexes[laneSelector];
            if (!next_[index].empty()) {
                spawnLanes_.push_back({splineId, laneSelector});
            }
        }
    }
    std::sort(spawnLanes_.begin(), spawnLanes_.end(), [](const auto& a, const auto& b) {
        return std::pair{a.splineId, a.laneSelector} < std::pair{b.splineId, b.laneSelector};
    });
    detectRoundaboutLanes(segments_, lengths_, next_, laneStarts_, laneEnds_);
    finalizedSegmentCount_ = segments_.size();
    finalized_ = true;
}

void MapTrafficLaneNetwork::finalizeAppendedSegments() {
    constexpr double tolerance = 0.5;
    constexpr double nearMissMeters = 3.0;
    constexpr long long nearMissSearchCells =
        static_cast<long long>(nearMissMeters / tolerance) + 1;
    const auto cellFor = [](const std::array<double, 3>& position) -> Cell {
        return {static_cast<long long>(std::floor(position[0] / tolerance)),
                static_cast<long long>(std::floor(position[1] / tolerance))};
    };
    const std::size_t firstNewSegment = finalizedSegmentCount_;
    const std::size_t segmentCount = segments_.size();
    const std::size_t orientedLaneCount = segmentCount * 2;
    next_.resize(segmentCount);
    incoming_.resize(segmentCount, 0);
    timetableNext_.assign(orientedLaneCount, {});
    std::vector<bool> touchedOutgoing(segmentCount, false);
    std::vector<bool> touchedTimetableOutgoing(orientedLaneCount, false);

    for (std::size_t index = firstNewSegment; index < segmentCount; ++index) {
        MapTrafficRoute single;
        single.segments.push_back(segments_[index]);
        single.totalLength = lengths_[index];
        single.cumulativeEndDistances.push_back(single.totalLength);
        const auto start = sampleMapTrafficRoute(single, 0.0, 0.0);
        const auto end = sampleMapTrafficRoute(single, single.totalLength, 0.0);
        if (!start || !end) {
            throw std::runtime_error(trafficInputError(
                "Cannot sample traffic lane endpoints", "segmentIndex=", index,
                "totalLength=", single.totalLength, "startSampled=", start.has_value(),
                "endSampled=", end.has_value()));
        }
        laneStarts_.push_back(*start);
        laneEnds_.push_back(*end);
        double maximumCurvature = 0.0;
        for (double distance = 0.0; distance < single.totalLength; distance += 1.0) {
            const double endDistance = std::min(distance + 2.0, single.totalLength);
            const auto from = sampleMapTrafficRoute(single, distance, 0.0);
            const auto to = sampleMapTrafficRoute(single, endDistance, 0.0);
            const double span = std::hypot(to->position[0] - from->position[0],
                                           to->position[1] - from->position[1]);
            if (span > 1.0e-6) {
                maximumCurvature =
                    std::max(maximumCurvature,
                             std::abs(std::remainder(to->headingRadians - from->headingRadians,
                                                     2.0 * std::numbers::pi)) /
                                 span);
            }
        }
        maximumCurvatures_.push_back(maximumCurvature);
        laneStartCells_[cellFor(start->position)].push_back(index);
        laneEndCells_[cellFor(end->position)].push_back(index);
        if (segments_[index].spline.placement.splineId != 0) {
            lanesBySpline_[segments_[index].spline.placement.splineId].push_back(index);
        }
    }

    const auto addConnection = [&](std::size_t from, std::size_t to) {
        const MapTrafficPose& end = laneEnds_[from];
        const MapTrafficPose& start = laneStarts_[to];
        const double horizontal =
            std::hypot(end.position[0] - start.position[0], end.position[1] - start.position[1]);
        if ((from == to &&
             (horizontal > 1.0e-6 || std::abs(end.position[2] - start.position[2]) > 1.0e-6)) ||
            horizontal > tolerance || std::abs(end.position[2] - start.position[2]) > tolerance ||
            std::cos(end.headingRadians - start.headingRadians) < -0.01) {
            return;
        }
        next_[from].push_back(to);
        ++incoming_[to];
        touchedOutgoing[from] = true;
    };
    const auto forNearbyCells = [](const Cell& cell, long long radius, const auto& callback) {
        for (long long x = -radius; x <= radius; ++x) {
            for (long long y = -radius; y <= radius; ++y) {
                callback(Cell{cell.first + x, cell.second + y});
            }
        }
    };
    for (std::size_t from = firstNewSegment; from < segmentCount; ++from) {
        forNearbyCells(cellFor(laneEnds_[from].position), 1, [&](const Cell& cell) {
            const auto bucket = laneStartCells_.find(cell);
            if (bucket == laneStartCells_.end()) {
                return;
            }
            for (const std::size_t to : bucket->second) {
                addConnection(from, to);
            }
        });
    }
    for (std::size_t to = firstNewSegment; to < segmentCount; ++to) {
        forNearbyCells(cellFor(laneStarts_[to].position), 1, [&](const Cell& cell) {
            const auto bucket = laneEndCells_.find(cell);
            if (bucket == laneEndCells_.end()) {
                return;
            }
            for (const std::size_t from : bucket->second) {
                if (from < firstNewSegment) {
                    addConnection(from, to);
                }
            }
        });
    }
    for (std::size_t from = 0; from < segmentCount; ++from) {
        if (!touchedOutgoing[from]) {
            continue;
        }
        const MapTrafficPose& end = laneEnds_[from];
        std::stable_sort(
            next_[from].begin(), next_[from].end(), [&](std::size_t first, std::size_t second) {
                return std::cos(end.headingRadians - laneStarts_[first].headingRadians) >
                       std::cos(end.headingRadians - laneStarts_[second].headingRadians);
            });
    }

    const auto orientedStart = [&](std::size_t orientedLane) {
        if (orientedLane < segmentCount) {
            return laneStarts_[orientedLane];
        }
        MapTrafficPose pose = laneEnds_[orientedLane - segmentCount];
        pose.headingRadians += std::numbers::pi;
        return pose;
    };
    const auto orientedEnd = [&](std::size_t orientedLane) {
        if (orientedLane < segmentCount) {
            return laneEnds_[orientedLane];
        }
        MapTrafficPose pose = laneStarts_[orientedLane - segmentCount];
        pose.headingRadians += std::numbers::pi;
        return pose;
    };
    timetableStartCells_.clear();
    for (std::size_t orientedLane = 0; orientedLane < orientedLaneCount; ++orientedLane) {
        timetableStartCells_[cellFor(orientedStart(orientedLane).position)].push_back(orientedLane);
    }
    const auto addTimetableConnection = [&](std::size_t from, std::size_t to) {
        const MapTrafficPose end = orientedEnd(from);
        const MapTrafficPose start = orientedStart(to);
        const double horizontal =
            std::hypot(end.position[0] - start.position[0], end.position[1] - start.position[1]);
        if (horizontal > tolerance || std::abs(end.position[2] - start.position[2]) > tolerance ||
            std::cos(end.headingRadians - start.headingRadians) < -0.01) {
            return;
        }
        timetableNext_[from].push_back(to);
        touchedTimetableOutgoing[from] = true;
    };
    for (std::size_t from = 0; from < orientedLaneCount; ++from) {
        const MapTrafficPose end = orientedEnd(from);
        forNearbyCells(cellFor(end.position), 1, [&](const Cell& cell) {
            const auto bucket = timetableStartCells_.find(cell);
            if (bucket == timetableStartCells_.end()) {
                return;
            }
            for (const std::size_t to : bucket->second) {
                addTimetableConnection(from, to);
            }
        });
    }
    for (std::size_t from = 0; from < orientedLaneCount; ++from) {
        if (!touchedTimetableOutgoing[from]) {
            continue;
        }
        const MapTrafficPose end = orientedEnd(from);
        std::stable_sort(
            timetableNext_[from].begin(), timetableNext_[from].end(),
            [&](std::size_t first, std::size_t second) {
                return std::cos(end.headingRadians - orientedStart(first).headingRadians) >
                       std::cos(end.headingRadians - orientedStart(second).headingRadians);
            });
    }

    std::vector<bool> nearMissCandidates(segmentCount, false);
    for (std::size_t index = firstNewSegment; index < segmentCount; ++index) {
        nearMissCandidates[index] = true;
        forNearbyCells(cellFor(laneStarts_[index].position), nearMissSearchCells,
                       [&](const Cell& cell) {
                           const auto bucket = laneEndCells_.find(cell);
                           if (bucket == laneEndCells_.end()) {
                               return;
                           }
                           for (const std::size_t from : bucket->second) {
                               if (from < firstNewSegment) {
                                   nearMissCandidates[from] = true;
                               }
                           }
                       });
    }
    for (std::size_t index = 0; index < segmentCount; ++index) {
        if (touchedOutgoing[index]) {
            nearMissCandidates[index] = true;
        }
    }
    nearMissByLane_.resize(segmentCount, false);
    for (std::size_t index = 0; index < segmentCount; ++index) {
        if (!nearMissCandidates[index]) {
            continue;
        }
        nearMissByLane_[index] = false;
        if (!next_[index].empty()) {
            continue;
        }
        const MapTrafficPose& end = laneEnds_[index];
        forNearbyCells(cellFor(end.position), nearMissSearchCells, [&](const Cell& cell) {
            if (nearMissByLane_[index]) {
                return;
            }
            const auto bucket = laneStartCells_.find(cell);
            if (bucket == laneStartCells_.end()) {
                return;
            }
            for (const std::size_t candidate : bucket->second) {
                const MapTrafficPose& start = laneStarts_[candidate];
                if (candidate != index &&
                    std::hypot(end.position[0] - start.position[0],
                               end.position[1] - start.position[1]) <= nearMissMeters &&
                    std::abs(end.position[2] - start.position[2]) <= nearMissMeters &&
                    std::cos(end.headingRadians - start.headingRadians) > 0.5) {
                    nearMissByLane_[index] = true;
                    break;
                }
            }
        });
    }
    stats_ = {segmentCount, 0, 0};
    for (std::size_t index = 0; index < segmentCount; ++index) {
        if (next_[index].empty()) {
            ++stats_.deadEnds;
            stats_.nearMissDeadEnds += nearMissByLane_[index] ? 1U : 0U;
        }
    }
    spawnLanes_.clear();
    for (const auto& [splineId, indexes] : lanesBySpline_) {
        for (std::size_t laneSelector = 0; laneSelector < indexes.size(); ++laneSelector) {
            const std::size_t index = indexes[laneSelector];
            if (!next_[index].empty()) {
                spawnLanes_.push_back({splineId, laneSelector});
            }
        }
    }
    std::sort(spawnLanes_.begin(), spawnLanes_.end(), [](const auto& a, const auto& b) {
        return std::pair{a.splineId, a.laneSelector} < std::pair{b.splineId, b.laneSelector};
    });
    detectRoundaboutLanes(segments_, lengths_, next_, laneStarts_, laneEnds_);
    finalizedSegmentCount_ = segmentCount;
    finalized_ = true;
}

MapTrafficLaneNetworkStats MapTrafficLaneNetwork::stats() const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before reading stats",
                              "finalized=", finalized_, "segmentCount=", segments_.size()));
    }
    return stats_;
}

std::size_t MapTrafficLaneNetwork::laneCount(int splineId) const {
    if (!finalized_) {
        throw std::logic_error(
            trafficInputError("Traffic lane network must be finalized before lane lookup",
                              "finalized=", finalized_, "splineId=", splineId));
    }
    const auto lanes = lanesBySpline_.find(splineId);
    return lanes == lanesBySpline_.end() ? 0 : lanes->second.size();
}

std::optional<MapTrafficRoute> MapTrafficLaneNetwork::buildRoute(
    int splineId, std::size_t laneSelector, std::size_t routeSeed, double minimumTurnRadiusMeters,
    MapTrafficVehicleFilter vehicle, const std::vector<int>& requiredSplineSequence,
    const std::vector<std::optional<std::size_t>>& requiredSceneryPathSequence,
    bool stopAtRequiredSequenceEnd, bool allowIntermediarySegmentsBetweenRequired,
    bool allowReverseTraversalForRequired) const {
    if (!finalized_) {
        throw std::logic_error(trafficInputError(
            "Traffic lane network must be finalized before route lookup", "finalized=", finalized_,
            "splineId=", splineId, "laneSelector=", laneSelector, "routeSeed=", routeSeed));
    }
    if (!std::isfinite(minimumTurnRadiusMeters) || minimumTurnRadiusMeters < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Traffic route minimum turn radius is invalid",
                              "minimumTurnRadiusMeters=", minimumTurnRadiusMeters));
    }
    const auto lanes = lanesBySpline_.find(splineId);
    if (lanes == lanesBySpline_.end() || lanes->second.empty()) {
        return std::nullopt;
    }
    std::size_t current = lanes->second[laneSelector % lanes->second.size()];
    if (!requiredSceneryPathSequence.empty() &&
        requiredSceneryPathSequence.size() != requiredSplineSequence.size()) {
        throw std::invalid_argument(trafficInputError(
            "Traffic route path-selector sequence has the wrong size",
            "requiredSceneryPathSequenceSize=", requiredSceneryPathSequence.size(),
            "requiredSplineSequenceSize=", requiredSplineSequence.size()));
    }
    std::vector<int> effectiveRequiredSplineSequence;
    std::vector<std::optional<std::size_t>> effectiveRequiredSceneryPathSequence;
    effectiveRequiredSplineSequence.reserve(requiredSplineSequence.size());
    effectiveRequiredSceneryPathSequence.reserve(requiredSplineSequence.size());
    for (std::size_t index = 0; index < requiredSplineSequence.size(); ++index) {
        const int requiredSplineId = requiredSplineSequence[index];
        const auto requiredLanes = lanesBySpline_.find(requiredSplineId);
        const bool hasSceneryPath =
            requiredLanes != lanesBySpline_.end() &&
            std::any_of(
                requiredLanes->second.begin(), requiredLanes->second.end(),
                [&](std::size_t lane) { return segments_[lane].sceneryPathIndex.has_value(); });
        if (!hasSceneryPath && !effectiveRequiredSplineSequence.empty() &&
            effectiveRequiredSplineSequence.back() == requiredSplineId) {
            continue;
        }
        effectiveRequiredSplineSequence.push_back(requiredSplineId);
        effectiveRequiredSceneryPathSequence.push_back(requiredSceneryPathSequence.empty()
                                                           ? std::nullopt
                                                           : requiredSceneryPathSequence[index]);
    }
    if (!effectiveRequiredSplineSequence.empty() &&
        segments_[current].spline.placement.splineId != effectiveRequiredSplineSequence.front()) {
        return std::nullopt;
    }
    if (!effectiveRequiredSceneryPathSequence.empty() &&
        effectiveRequiredSceneryPathSequence.front().has_value() &&
        segments_[current].sceneryPathIndex.has_value() &&
        segments_[current].sceneryPathIndex != effectiveRequiredSceneryPathSequence.front()) {
        return std::nullopt;
    }
    if (!mapTrafficPathAllowsVehicle(segments_[current].pathRules, vehicle)) {
        return std::nullopt;
    }
    if (minimumTurnRadiusMeters > 0.0 &&
        maximumCurvatures_[current] > 1.05 / minimumTurnRadiusMeters) {
        return std::nullopt;
    }
    MapTrafficRoute route;
    route.startsAtEntryLane = incoming_[current] == 0;
    const auto matchesRequiredLane = [&](std::size_t lane, std::size_t requiredIndex) {
        return requiredIndex < effectiveRequiredSplineSequence.size() &&
               segments_[lane].spline.placement.splineId ==
                   effectiveRequiredSplineSequence[requiredIndex] &&
               (!effectiveRequiredSceneryPathSequence[requiredIndex].has_value() ||
                !segments_[lane].sceneryPathIndex.has_value() ||
                segments_[lane].sceneryPathIndex ==
                    effectiveRequiredSceneryPathSequence[requiredIndex]);
    };
    const auto advanceRequiredIndex = [&](std::size_t lane, std::size_t requiredIndex) {
        while (matchesRequiredLane(lane, requiredIndex)) {
            ++requiredIndex;
        }
        return requiredIndex;
    };
    const auto choicesFor = [&](std::size_t currentLane, std::size_t nextRequiredIndex) {
        std::vector<std::size_t> choices;
        const bool followingRequiredSequence =
            nextRequiredIndex < effectiveRequiredSplineSequence.size();
        const int requiredSplineId =
            followingRequiredSequence ? effectiveRequiredSplineSequence[nextRequiredIndex] : 0;
        const std::optional<std::size_t> requiredPathIndex =
            followingRequiredSequence && !effectiveRequiredSceneryPathSequence.empty()
                ? effectiveRequiredSceneryPathSequence[nextRequiredIndex]
                : std::nullopt;
        std::vector<std::size_t> possibleCandidates = next_[currentLane];
        if (followingRequiredSequence && requiredPathIndex.has_value()) {
            const auto requiredLanes = lanesBySpline_.find(requiredSplineId);
            if (requiredLanes != lanesBySpline_.end()) {
                constexpr double horizontalToleranceMeters = 0.5;
                constexpr double verticalToleranceMeters = 2.5;
                for (const std::size_t candidate : requiredLanes->second) {
                    if (segments_[candidate].sceneryPathIndex != requiredPathIndex ||
                        std::find(possibleCandidates.begin(), possibleCandidates.end(),
                                  candidate) != possibleCandidates.end()) {
                        continue;
                    }
                    const MapTrafficPose& from = laneEnds_[currentLane];
                    const MapTrafficPose& to = laneStarts_[candidate];
                    const double horizontalGap = std::hypot(from.position[0] - to.position[0],
                                                            from.position[1] - to.position[1]);
                    const double verticalGap = std::abs(from.position[2] - to.position[2]);
                    if (horizontalGap <= horizontalToleranceMeters &&
                        verticalGap <= verticalToleranceMeters &&
                        std::cos(from.headingRadians - to.headingRadians) >= -0.01) {
                        possibleCandidates.push_back(candidate);
                    }
                }
            }
        }
        for (const auto candidate : possibleCandidates) {
            if (!allowIntermediarySegmentsBetweenRequired && followingRequiredSequence &&
                segments_[candidate].spline.placement.splineId != requiredSplineId) {
                continue;
            }
            if (allowIntermediarySegmentsBetweenRequired && followingRequiredSequence &&
                segments_[candidate].spline.placement.splineId == requiredSplineId &&
                !matchesRequiredLane(candidate, nextRequiredIndex)) {
                continue;
            }
            if ((!allowIntermediarySegmentsBetweenRequired ||
                 (followingRequiredSequence &&
                  segments_[candidate].spline.placement.splineId == requiredSplineId)) &&
                requiredPathIndex.has_value() &&
                segments_[candidate].sceneryPathIndex.has_value() &&
                segments_[candidate].sceneryPathIndex != requiredPathIndex) {
                continue;
            }
            if (!mapTrafficPathAllowsVehicle(segments_[candidate].pathRules, vehicle)) {
                continue;
            }
            if (minimumTurnRadiusMeters > 0.0) {
                if (maximumCurvatures_[candidate] > 1.05 / minimumTurnRadiusMeters) {
                    continue;
                }
                MapTrafficRoute join;
                join.segments = {segments_[currentLane], segments_[candidate]};
                join.cumulativeEndDistances = {lengths_[currentLane],
                                               lengths_[currentLane] + lengths_[candidate]};
                join.totalLength = join.cumulativeEndDistances.back();
                const MapTrafficRoute subdividedJoin = subdivideMapTrafficRoute(join);
                if (!mapTrafficCurveFitsMinimumTurnRadius(subdividedJoin, lengths_[currentLane],
                                                          minimumTurnRadiusMeters)) {
                    continue;
                }
            }
            choices.push_back(candidate);
        }
        // Seed zero retains straight-first routing for route inspection and timetable matching.
        if (!choices.empty() && routeSeed != 0) {
            // A low-discrepancy sequence avoids lopsided branch counts in small fixed pools.
            std::uint64_t lanePhase =
                0x9e3779b97f4a7c15ULL * (static_cast<std::uint64_t>(currentLane) + 1U);
            lanePhase = (lanePhase ^ (lanePhase >> 30U)) * 0xbf58476d1ce4e5b9ULL;
            lanePhase = (lanePhase ^ (lanePhase >> 27U)) * 0x94d049bb133111ebULL;
            lanePhase ^= lanePhase >> 31U;
            const long double laneOffset =
                static_cast<long double>(lanePhase >> 11U) / 9007199254740992.0L;
            constexpr long double routeSeedStep = 0.61803398874989484820458683436563811772L;
            const long double selectionFraction = std::fmod(
                static_cast<long double>(routeSeed - 1U) * routeSeedStep + laneOffset, 1.0L);
            constexpr double straightHeadingToleranceRadians = std::numbers::pi / 12.0;
            constexpr double straightRouteWeight = 2;
            double maximumDensity = 0.0;
            for (const std::size_t choice : choices) {
                maximumDensity =
                    std::max(maximumDensity,
                             mapTrafficPathDensityForVehicle(segments_[choice].pathRules, vehicle));
            }
            const auto choiceWeight = [&](std::size_t candidate) {
                const double densityWeight =
                    maximumDensity > 0.0
                        ? mapTrafficPathDensityForVehicle(segments_[candidate].pathRules, vehicle) /
                              maximumDensity
                        : 1.0;
                const double headingDifference = std::abs(std::remainder(
                    laneEnds_[currentLane].headingRadians - laneEnds_[candidate].headingRadians,
                    2.0 * std::numbers::pi));
                return densityWeight * (headingDifference <= straightHeadingToleranceRadians
                                            ? straightRouteWeight
                                            : 1.0);
            };
            double totalWeight = 0.0;
            for (const std::size_t choice : choices) {
                totalWeight += choiceWeight(choice);
            }
            double selection =
                static_cast<double>(selectionFraction * static_cast<long double>(totalWeight));
            std::size_t choice = choices.size() - 1;
            for (std::size_t index = 0; index < choices.size(); ++index) {
                const double weight = choiceWeight(choices[index]);
                if (selection < weight) {
                    choice = index;
                    break;
                }
                selection -= weight;
            }
            std::rotate(choices.begin(), choices.begin() + choice, choices.end());
        }
        return choices;
    };
    struct Frame {
        std::size_t lane;
        std::size_t nextRequiredIndex;
        std::vector<std::size_t> choices;
        std::size_t nextChoice = 0;
    };
    struct SearchState {
        std::size_t lane;
        std::size_t nextRequiredIndex;
        bool operator==(const SearchState&) const = default;
    };
    struct SearchStateHash {
        std::size_t operator()(const SearchState& state) const noexcept {
            const std::size_t laneHash = std::hash<std::size_t>{}(state.lane);
            const std::size_t progressHash = std::hash<std::size_t>{}(state.nextRequiredIndex);
            return laneHash ^ (progressHash + 0x9e3779b9U + (laneHash << 6U) + (laneHash >> 2U));
        }
    };
    if (allowIntermediarySegmentsBetweenRequired && !effectiveRequiredSplineSequence.empty()) {
        const std::size_t laneCount = segments_.size();
        const auto baseLaneFor = [&](std::size_t orientedLane) {
            return orientedLane < laneCount ? orientedLane : orientedLane - laneCount;
        };
        const auto orientedSegment = [&](std::size_t orientedLane) {
            MapTrafficRouteSegment segment = segments_[baseLaneFor(orientedLane)];
            if (orientedLane >= laneCount) {
                segment = reverseMapTrafficRouteSegment(std::move(segment),
                                                        lengths_[baseLaneFor(orientedLane)]);
            }
            return segment;
        };
        const auto timetableChoicesFor = [&](const SearchState& state) {
            if (!allowReverseTraversalForRequired) {
                return choicesFor(state.lane, state.nextRequiredIndex);
            }
            std::vector<std::size_t> possibleCandidates = timetableNext_[state.lane];
            if (state.nextRequiredIndex < effectiveRequiredSplineSequence.size() &&
                !effectiveRequiredSceneryPathSequence.empty() &&
                effectiveRequiredSceneryPathSequence[state.nextRequiredIndex].has_value()) {
                const int requiredSplineId =
                    effectiveRequiredSplineSequence[state.nextRequiredIndex];
                const std::optional<std::size_t> requiredPathIndex =
                    effectiveRequiredSceneryPathSequence[state.nextRequiredIndex];
                const auto requiredLanes = lanesBySpline_.find(requiredSplineId);
                if (requiredLanes != lanesBySpline_.end()) {
                    const auto directedStart = [&](std::size_t orientedLane) {
                        if (orientedLane < laneCount) {
                            return laneStarts_[orientedLane];
                        }
                        MapTrafficPose pose = laneEnds_[orientedLane - laneCount];
                        pose.headingRadians += std::numbers::pi;
                        return pose;
                    };
                    const auto directedEnd = [&](std::size_t orientedLane) {
                        if (orientedLane < laneCount) {
                            return laneEnds_[orientedLane];
                        }
                        MapTrafficPose pose = laneStarts_[orientedLane - laneCount];
                        pose.headingRadians += std::numbers::pi;
                        return pose;
                    };
                    const MapTrafficPose from = directedEnd(state.lane);
                    for (const std::size_t requiredLane : requiredLanes->second) {
                        if (segments_[requiredLane].sceneryPathIndex != requiredPathIndex) {
                            continue;
                        }
                        for (const std::size_t candidate :
                             {requiredLane, requiredLane + laneCount}) {
                            if (std::find(possibleCandidates.begin(), possibleCandidates.end(),
                                          candidate) != possibleCandidates.end()) {
                                continue;
                            }
                            const MapTrafficPose to = directedStart(candidate);
                            if (std::hypot(from.position[0] - to.position[0],
                                           from.position[1] - to.position[1]) <= 0.5 &&
                                std::abs(from.position[2] - to.position[2]) <= 2.5 &&
                                std::cos(from.headingRadians - to.headingRadians) >= -0.01) {
                                possibleCandidates.push_back(candidate);
                            }
                        }
                    }
                }
            }
            std::vector<std::size_t> choices;
            for (const std::size_t candidate : possibleCandidates) {
                const std::size_t candidateLane = baseLaneFor(candidate);
                const int candidateSplineId = segments_[candidateLane].spline.placement.splineId;
                if (state.nextRequiredIndex < effectiveRequiredSplineSequence.size() &&
                    candidateSplineId == effectiveRequiredSplineSequence[state.nextRequiredIndex] &&
                    !matchesRequiredLane(candidateLane, state.nextRequiredIndex)) {
                    continue;
                }
                if (!mapTrafficPathAllowsVehicle(segments_[candidateLane].pathRules, vehicle)) {
                    continue;
                }
                if (minimumTurnRadiusMeters > 0.0) {
                    if (maximumCurvatures_[candidateLane] > 1.05 / minimumTurnRadiusMeters) {
                        continue;
                    }
                    MapTrafficRoute join;
                    join.segments = {orientedSegment(state.lane), orientedSegment(candidate)};
                    join.cumulativeEndDistances = {lengths_[baseLaneFor(state.lane)],
                                                   lengths_[baseLaneFor(state.lane)] +
                                                       lengths_[candidateLane]};
                    join.totalLength = join.cumulativeEndDistances.back();
                    if (!mapTrafficCurveFitsMinimumTurnRadius(subdivideMapTrafficRoute(join),
                                                              lengths_[baseLaneFor(state.lane)],
                                                              minimumTurnRadiusMeters)) {
                        continue;
                    }
                }
                choices.push_back(candidate);
            }
            return choices;
        };
        const SearchState startState{current, advanceRequiredIndex(current, 0)};
        std::queue<SearchState> pending;
        std::unordered_map<SearchState, SearchState, SearchStateHash> predecessors;
        pending.push(startState);
        predecessors.emplace(startState, startState);
        std::optional<SearchState> completedState;
        while (!pending.empty()) {
            const SearchState state = pending.front();
            pending.pop();
            if (state.nextRequiredIndex >= effectiveRequiredSplineSequence.size()) {
                completedState = state;
                break;
            }
            for (const std::size_t candidate : timetableChoicesFor(state)) {
                const std::size_t candidateLane = baseLaneFor(candidate);
                const std::size_t nextRequiredIndex =
                    advanceRequiredIndex(candidateLane, state.nextRequiredIndex);
                const SearchState nextState{candidate, nextRequiredIndex};
                if (predecessors.contains(nextState)) {
                    continue;
                }
                predecessors.emplace(nextState, state);
                pending.push(nextState);
            }
        }
        if (!completedState.has_value()) {
            return std::nullopt;
        }
        std::vector<std::size_t> routeLaneIndexes;
        for (SearchState state = *completedState;; state = predecessors.at(state)) {
            routeLaneIndexes.push_back(state.lane);
            if (state == startState) {
                break;
            }
        }
        std::reverse(routeLaneIndexes.begin(), routeLaneIndexes.end());
        for (const std::size_t orientedLane : routeLaneIndexes) {
            const std::size_t lane = baseLaneFor(orientedLane);
            MapTrafficRouteSegment segment = orientedSegment(orientedLane);
            if (!route.segments.empty() && !route.segments.back().points.empty() &&
                !segment.points.empty()) {
                const std::array<double, 3>& previousEnd = route.segments.back().points.back();
                std::array<double, 3>& currentStart = segment.points.front();
                const double horizontalGap =
                    std::hypot(previousEnd[0] - currentStart[0], previousEnd[1] - currentStart[1]);
                const double verticalGap = std::abs(previousEnd[2] - currentStart[2]);
                if (horizontalGap <= 0.5 && verticalGap <= 2.5) {
                    const double verticalOffset = previousEnd[2] - currentStart[2];
                    for (auto& point : segment.points) {
                        point[2] += verticalOffset;
                    }
                    segment.points.front() = previousEnd;
                }
            }
            route.segments.push_back(std::move(segment));
            route.totalLength += lengths_[lane];
            route.cumulativeEndDistances.push_back(route.totalLength);
        }
        return route;
    }
    std::vector<Frame> stack;
    std::unordered_map<std::size_t, double> visitedLanes;
    std::unordered_set<std::size_t> blockedLanes;
    std::unordered_map<SearchState, double, SearchStateHash> visitedStates;
    std::unordered_set<SearchState, SearchStateHash> blockedStates;
    const auto append = [&](std::size_t lane, std::size_t nextRequiredIndex) {
        const double laneStartDistance = route.totalLength;
        MapTrafficRouteSegment segment = segments_[lane];
        if (!effectiveRequiredSplineSequence.empty() && !route.segments.empty() &&
            !route.segments.back().points.empty() && !segment.points.empty()) {
            const std::array<double, 3>& previousEnd = route.segments.back().points.back();
            std::array<double, 3>& currentStart = segment.points.front();
            const double horizontalGap =
                std::hypot(previousEnd[0] - currentStart[0], previousEnd[1] - currentStart[1]);
            const double verticalGap = std::abs(previousEnd[2] - currentStart[2]);
            if (horizontalGap <= 0.5 && verticalGap <= 2.5) {
                const double verticalOffset = previousEnd[2] - currentStart[2];
                for (auto& point : segment.points) {
                    point[2] += verticalOffset;
                }
                segment.points.front() = previousEnd;
            }
        }
        route.segments.push_back(std::move(segment));
        route.totalLength += lengths_[lane];
        route.cumulativeEndDistances.push_back(route.totalLength);
        nextRequiredIndex = advanceRequiredIndex(lane, nextRequiredIndex);
        const SearchState state{lane, nextRequiredIndex};
        if (allowIntermediarySegmentsBetweenRequired) {
            visitedStates.emplace(state, laneStartDistance);
        } else {
            visitedLanes.emplace(lane, laneStartDistance);
        }
        stack.push_back({lane, nextRequiredIndex, choicesFor(lane, nextRequiredIndex)});
    };
    append(current, 0);
    while (!stack.empty()) {
        if (stopAtRequiredSequenceEnd && !effectiveRequiredSplineSequence.empty() &&
            stack.back().nextRequiredIndex >= effectiveRequiredSplineSequence.size()) {
            return route;
        }
        auto& frame = stack.back();
        if (next_[frame.lane].empty() &&
            (effectiveRequiredSplineSequence.empty() ||
             frame.nextRequiredIndex >= effectiveRequiredSplineSequence.size())) {
            return route;
        }
        if (frame.nextChoice == frame.choices.size()) {
            // Do not invent an exit where geometry continues but the vehicle cannot turn.
            const SearchState state{frame.lane, frame.nextRequiredIndex};
            if (allowIntermediarySegmentsBetweenRequired) {
                blockedStates.insert(state);
                visitedStates.erase(state);
            } else {
                blockedLanes.insert(frame.lane);
                visitedLanes.erase(frame.lane);
            }
            stack.pop_back();
            route.segments.pop_back();
            route.cumulativeEndDistances.pop_back();
            route.totalLength =
                route.cumulativeEndDistances.empty() ? 0.0 : route.cumulativeEndDistances.back();
            continue;
        }
        current = frame.choices[frame.nextChoice++];
        const std::size_t candidateRequiredIndex =
            advanceRequiredIndex(current, frame.nextRequiredIndex);
        const SearchState candidateState{current, candidateRequiredIndex};
        if (allowIntermediarySegmentsBetweenRequired) {
            if (blockedStates.contains(candidateState)) {
                continue;
            }
            const auto visitedState = visitedStates.find(candidateState);
            if (visitedState != visitedStates.end()) {
                if (!effectiveRequiredSplineSequence.empty() &&
                    candidateRequiredIndex < effectiveRequiredSplineSequence.size()) {
                    continue;
                }
                route.loopStartDistance = visitedState->second;
                route.closed = *route.loopStartDistance == 0.0;
                return route;
            }
        } else {
            if (blockedLanes.contains(current)) {
                continue;
            }
            const auto visitedLane = visitedLanes.find(current);
            if (visitedLane != visitedLanes.end()) {
                if (!effectiveRequiredSplineSequence.empty() &&
                    route.segments.size() < effectiveRequiredSplineSequence.size()) {
                    continue;
                }
                route.loopStartDistance = visitedLane->second;
                route.closed = *route.loopStartDistance == 0.0;
                return route;
            }
        }
        append(current, frame.nextRequiredIndex);
    }
    return std::nullopt;
}

} // namespace openbus::map
