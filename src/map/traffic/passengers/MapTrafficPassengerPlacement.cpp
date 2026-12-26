#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"
#include "map/MapTileWindow.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::trafficInputError;

MapTrafficPose mapTrafficSceneryPassengerPose(const MapSceneryPose& sceneryPose,
                                              const std::array<double, 3>& localPosition,
                                              double seatHeight, double rotationDegrees) {
    const auto offset = transformMapSceneryVector(
        sceneryPose, {localPosition[0], localPosition[1], localPosition[2] + seatHeight});
    const double angle = rotationDegrees * std::numbers::pi / 180.0;
    const auto direction =
        transformMapSceneryVector(sceneryPose, {std::cos(angle), -std::sin(angle), 0.0});
    MapTrafficPose result;
    result.position = {sceneryPose.x + offset[0], sceneryPose.y + offset[1],
                       sceneryPose.z + offset[2]};
    result.headingRadians = -std::atan2(direction[1], direction[0]);
    return result;
}

bool mapTrafficPoseOnActiveTile(const MapTrafficPose& pose,
                                const std::vector<std::pair<int, int>>& activeTiles,
                                double tileSize) {
    const MapTileCoordinate tile{mapWorldTile(pose.position[0], tileSize),
                                 mapWorldTile(pose.position[1], tileSize)};
    return std::find(activeTiles.begin(), activeTiles.end(), tile) != activeTiles.end();
}

bool mapTrafficSpawnInsideForwardExclusion(const MapTrafficPose& playerPose,
                                           double playerLengthMeters, double playerWidthMeters,
                                           const MapTrafficPose& spawnPose, double spawnWidthMeters,
                                           double forwardDistanceMeters) noexcept {
    if (forwardDistanceMeters < 0.0) {
        return false;
    }
    const double forwardX = std::cos(playerPose.headingRadians);
    const double forwardY = std::sin(playerPose.headingRadians);
    const double relativeX = spawnPose.position[0] - playerPose.position[0];
    const double relativeY = spawnPose.position[1] - playerPose.position[1];
    const double forward = relativeX * forwardX + relativeY * forwardY;
    const double lateral = -relativeX * forwardY + relativeY * forwardX;
    const double playerFront = playerLengthMeters * 0.5;
    const double halfWidth = (playerWidthMeters + spawnWidthMeters) * 0.5 + 0.5;
    return forward >= playerFront && forward <= playerFront + forwardDistanceMeters &&
           std::abs(lateral) <= halfWidth;
}

double mapTrafficSpawnPriorityDistanceMeters(const MapTrafficPose& playerPose,
                                             const MapTrafficPose& spawnPose,
                                             double predictedForwardDistanceMeters) noexcept {
    const double forwardX = std::cos(playerPose.headingRadians);
    const double forwardY = std::sin(playerPose.headingRadians);
    const double relativeX = spawnPose.position[0] - playerPose.position[0];
    const double relativeY = spawnPose.position[1] - playerPose.position[1];
    const double forward = relativeX * forwardX + relativeY * forwardY;
    const double lateral = -relativeX * forwardY + relativeY * forwardX;
    const double pathEnd = std::max(0.0, predictedForwardDistanceMeters);
    const double closestForward = std::clamp(forward, 0.0, pathEnd);
    return std::hypot(forward - closestForward, lateral);
}

std::map<int, std::vector<MapTrafficPose>>
mapTrafficAssignPassengerPositions(const std::vector<MapPassengerStopAnchor>& stops,
                                   const std::vector<MapPassengerWaitingArea>& areas,
                                   const std::map<int, std::size_t>& requestedCounts) {
    constexpr double maximumDistanceMeters = 30.0;
    constexpr double maximumHeightDifferenceMeters = 2.0;
    std::vector<const MapPassengerWaitingArea*> orderedAreas;
    orderedAreas.reserve(areas.size());
    for (const auto& area : areas) {
        orderedAreas.push_back(&area);
    }
    std::sort(orderedAreas.begin(), orderedAreas.end(), [](const auto* first, const auto* second) {
        return std::tie(first->objectId, first->position) <
               std::tie(second->objectId, second->position);
    });
    std::map<int, std::vector<MapTrafficPose>> result;
    std::map<int, std::vector<const MapPassengerWaitingArea*>> assignedAreas;
    for (const auto* area : orderedAreas) {
        const MapPassengerStopAnchor* nearest = nullptr;
        double nearestDistance = maximumDistanceMeters;
        for (const auto& stop : stops) {
            if (stop.stopId == 0 ||
                std::abs(stop.position[2] - area->position[2]) > maximumHeightDifferenceMeters) {
                continue;
            }
            const double distance = std::hypot(stop.position[0] - area->position[0],
                                               stop.position[1] - area->position[1]);
            if (distance <= maximumDistanceMeters &&
                (nearest == nullptr || distance < nearestDistance ||
                 (distance == nearestDistance && stop.stopId < nearest->stopId))) {
                nearest = &stop;
                nearestDistance = distance;
            }
        }
        if (nearest != nullptr && !area->positions.empty()) {
            auto& positions = result[nearest->stopId];
            positions.insert(positions.end(), area->positions.begin(), area->positions.end());
            assignedAreas[nearest->stopId].push_back(area);
        }
    }

    for (const auto& [stopId, requestedCount] : requestedCounts) {
        auto positions = result.find(stopId);
        const auto areasForStop = assignedAreas.find(stopId);
        if (positions == result.end() || areasForStop == assignedAreas.end() ||
            positions->second.size() >= requestedCount) {
            continue;
        }
        std::size_t extraCount = requestedCount - positions->second.size();
        std::vector<std::vector<MapTrafficPose>> extrasByArea(areasForStop->second.size());
        for (std::size_t areaIndex = 0; areaIndex < areasForStop->second.size() && extraCount > 0;
             ++areaIndex) {
            const auto* area = areasForStop->second[areaIndex];
            const std::size_t share = (extraCount + areasForStop->second.size() - areaIndex - 1) /
                                      (areasForStop->second.size() - areaIndex);
            const auto& bounds = area->bounds;
            const std::array<double, 3> axisX = {bounds[1][0] - bounds[0][0],
                                                 bounds[1][1] - bounds[0][1],
                                                 bounds[1][2] - bounds[0][2]};
            const std::array<double, 3> axisY = {bounds[2][0] - bounds[0][0],
                                                 bounds[2][1] - bounds[0][1],
                                                 bounds[2][2] - bounds[0][2]};
            const double width = std::hypot(axisX[0], axisX[1], axisX[2]);
            const double depth = std::hypot(axisY[0], axisY[1], axisY[2]);
            if (width <= 1.0e-6 || depth <= 1.0e-6) {
                continue;
            }
            const double aspectRatio = width / depth;
            const std::size_t columns = std::max<std::size_t>(
                1, static_cast<std::size_t>(std::ceil(std::sqrt(share * aspectRatio))));
            const std::size_t rows = (share + columns - 1) / columns;
            auto& generated = extrasByArea[areaIndex];
            for (std::size_t passenger = 0; passenger < share; ++passenger) {
                const std::size_t row = passenger / columns;
                const std::size_t column = passenger % columns;
                const double u = (static_cast<double>(column) + 0.5) / static_cast<double>(columns);
                const double v = (static_cast<double>(row) + 0.5) / static_cast<double>(rows);
                const std::array<double, 3> selected = {bounds[0][0] + u * axisX[0] + v * axisY[0],
                                                        bounds[0][1] + u * axisX[1] + v * axisY[1],
                                                        bounds[0][2] + u * axisX[2] + v * axisY[2]};
                const auto nearestPosition = std::min_element(
                    area->positions.begin(), area->positions.end(),
                    [&](const MapTrafficPose& left, const MapTrafficPose& right) {
                        const auto distanceSquared = [&](const MapTrafficPose& pose) {
                            const double dx = pose.position[0] - selected[0];
                            const double dy = pose.position[1] - selected[1];
                            const double dz = pose.position[2] - selected[2];
                            return dx * dx + dy * dy + dz * dz;
                        };
                        return distanceSquared(left) < distanceSquared(right);
                    });
                MapTrafficPose generatedPose = *nearestPosition;
                generatedPose.position = selected;
                generated.push_back(generatedPose);
            }
            extraCount -= generated.size();
        }
        for (const auto& areaExtras : extrasByArea) {
            positions->second.insert(positions->second.end(), areaExtras.begin(), areaExtras.end());
        }
    }
    return result;
}

} // namespace openbus::map
