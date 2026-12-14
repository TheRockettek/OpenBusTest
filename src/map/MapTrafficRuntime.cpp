#include "map/MapTrafficRuntime.h"

#include "core/Environment.h"
#include "core/PerfTrace.h"
#include "map/MapSplineGeometry.h"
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

#include "map/MapTrafficRuntimeInternal.h"

namespace openbus::map {
using detail::mapTrafficCurveFitsMinimumTurnRadius;
using detail::mapTrafficCurveSpeedLimitFromCurvature;
using detail::mapTrafficRouteCurvatureAt;
using detail::mapTrafficRouteCurvatureFromPoses;
using detail::routeSegmentAtDistance;
using detail::trafficBrakingDeceleration;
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

namespace {

std::string_view trimRuleField(std::string_view field) {
    const auto whitespace = [](char value) {
        return value == ' ' || value == '\t' || value == '\r' || value == '\n';
    };
    while (!field.empty() && whitespace(field.front())) {
        field.remove_prefix(1);
    }
    while (!field.empty() && whitespace(field.back())) {
        field.remove_suffix(1);
    }
    return field;
}

std::string lowerRuleField(std::string_view field) {
    std::string value(trimRuleField(field));
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return value;
}

template <typename Number> Number parseRuleNumber(std::string_view field, const char* name) {
    field = trimRuleField(field);
    Number value{};
    const auto parsed = std::from_chars(field.data(), field.data() + field.size(), value);
    if (field.empty() || parsed.ec != std::errc{} || parsed.ptr != field.data() + field.size()) {
        throw std::invalid_argument(std::string("Invalid map traffic rule ") + name + ": " +
                                    std::string(field));
    }
    if constexpr (std::is_floating_point_v<Number>) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument(trafficInputError(
                std::string("Non-finite map traffic rule ") + name + ": ", field));
        }
    }
    return value;
}

} // namespace

double mapTrafficLaneOffsetMeters(bool leftHandTraffic, double distanceMeters) {
    if (!std::isfinite(distanceMeters) || distanceMeters < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Map traffic lane offset must be a finite, non-negative distance",
                              "distanceMeters=", distanceMeters));
    }
    return leftHandTraffic ? -distanceMeters : distanceMeters;
}

double mapTrafficPassengerSideSign(bool leftHandTraffic) noexcept {
    return leftHandTraffic ? -1.0 : 1.0;
}

double mapTrafficPassengerCurbOffsetMeters(bool leftHandTraffic, double laneOffsetMeters,
                                           double vehicleWidthMeters, double clearanceMeters) {
    if (!std::isfinite(laneOffsetMeters) || !std::isfinite(vehicleWidthMeters) ||
        vehicleWidthMeters <= 0.0 || !std::isfinite(clearanceMeters) || clearanceMeters < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Passenger curb offset inputs are invalid", "laneOffsetMeters=", laneOffsetMeters,
            "vehicleWidthMeters=", vehicleWidthMeters, "clearanceMeters=", clearanceMeters));
    }
    return laneOffsetMeters + mapTrafficPassengerSideSign(leftHandTraffic) *
                                  (vehicleWidthMeters * 0.5 + clearanceMeters);
}

double mapTrafficHeadingToVehicleYawDegrees(double headingRadians) {
    if (!std::isfinite(headingRadians)) {
        throw std::invalid_argument(trafficInputError("Map traffic heading must be finite",
                                                      "headingRadians=", headingRadians));
    }
    return std::remainder(90.0 - headingRadians * 180.0 / std::numbers::pi, 360.0);
}

bool mapTrafficPlayerTripMatchesScheduledRoute(std::string_view playerTimetableKey,
                                               std::string_view scheduledTimetableKey,
                                               bool driveAsAdditionalBus) noexcept {
    return !driveAsAdditionalBus && !playerTimetableKey.empty() &&
           playerTimetableKey == scheduledTimetableKey;
}

double mapTrafficHourAtElapsedSeconds(double startHour, double elapsedSeconds) {
    if (!std::isfinite(startHour) || !std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Map traffic clock requires a finite start hour and elapsed time",
                              "startHour=", startHour, "elapsedSeconds=", elapsedSeconds));
    }
    constexpr double hoursPerDay = 24.0;
    const double elapsedHours = std::fmod(elapsedSeconds / 3600.0, hoursPerDay);
    const double hour = std::fmod(std::fmod(startHour, hoursPerDay) + elapsedHours, hoursPerDay);
    return hour < 0.0 ? hour + hoursPerDay : hour;
}

int mapTrafficWeekdayMaskAtElapsedSeconds(int startWeekday, double startHour,
                                          double elapsedSeconds) {
    if (startWeekday < 0 || startWeekday > 6 || !std::isfinite(startHour) || startHour < 0.0 ||
        startHour >= 24.0 || !std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0) {
        throw std::invalid_argument(
            trafficInputError("Map AI weekday clock is invalid", "startWeekday=", startWeekday,
                              "startHour=", startHour, "elapsedSeconds=", elapsedSeconds));
    }
    constexpr double secondsPerDay = 86400.0;
    int elapsedDays = static_cast<int>(std::fmod(std::floor(elapsedSeconds / secondsPerDay), 7.0));
    if (std::fmod(elapsedSeconds, secondsPerDay) >= secondsPerDay - startHour * 3600.0) {
        ++elapsedDays;
    }
    const int weekday = (startWeekday + elapsedDays) % 7;
    if (weekday == 0) {
        return 4;
    }
    return weekday == 6 ? 2 : 1;
}

double mapTrafficNextDepartureElapsedSeconds(double startHour, double elapsedSeconds,
                                             double departureMinutes) {
    if (!std::isfinite(startHour) || startHour < 0.0 || startHour >= 24.0 ||
        !std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::isfinite(departureMinutes) || departureMinutes < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Timetable departure clock inputs are invalid", "startHour=", startHour,
            "elapsedSeconds=", elapsedSeconds, "departureMinutes=", departureMinutes));
    }
    constexpr double secondsPerDay = 24.0 * 60.0 * 60.0;
    const double startSeconds = startHour * 60.0 * 60.0;
    const double currentSeconds = startSeconds + elapsedSeconds;
    const double dailyDepartureSeconds = std::fmod(departureMinutes * 60.0, secondsPerDay);
    double nextDepartureSeconds =
        std::floor(currentSeconds / secondsPerDay) * secondsPerDay + dailyDepartureSeconds;
    if (nextDepartureSeconds + 1.0e-9 < currentSeconds) {
        nextDepartureSeconds += secondsPerDay;
    }
    return std::max(0.0, nextDepartureSeconds - startSeconds);
}

std::size_t mapTrafficNextDepartureIndex(double startHour, double elapsedSeconds,
                                         const std::vector<double>& departureMinutes) {
    if (departureMinutes.empty()) {
        throw std::invalid_argument(trafficInputError("Timetable departure list cannot be empty",
                                                      "departureCount=", departureMinutes.size()));
    }
    std::size_t nextIndex = 0;
    double nextElapsedSeconds =
        mapTrafficNextDepartureElapsedSeconds(startHour, elapsedSeconds, departureMinutes.front());
    for (std::size_t index = 1; index < departureMinutes.size(); ++index) {
        const double candidateElapsedSeconds = mapTrafficNextDepartureElapsedSeconds(
            startHour, elapsedSeconds, departureMinutes[index]);
        if (candidateElapsedSeconds < nextElapsedSeconds) {
            nextIndex = index;
            nextElapsedSeconds = candidateElapsedSeconds;
        }
    }
    return nextIndex;
}

bool mapTrafficScheduledDepartureDue(double elapsedSeconds, double departureElapsedSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::isfinite(departureElapsedSeconds) || departureElapsedSeconds < 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Scheduled departure comparison inputs are invalid", "elapsedSeconds=", elapsedSeconds,
            "departureElapsedSeconds=", departureElapsedSeconds));
    }
    return elapsedSeconds + 1.0e-9 >= departureElapsedSeconds;
}

namespace {

template <typename T>
std::optional<T>
mapTrafficGroupRuleForVehicle(const MapTrafficPathRules& rules,
                              const MapTrafficVehicleFilter& vehicle,
                              std::optional<T> MapTrafficGroupRules::* rule) noexcept {
    if (!vehicle.trafficRuleGroupIndex.has_value()) {
        return std::nullopt;
    }
    const auto configuredValue = [&](std::size_t groupIndex) -> std::optional<T> {
        const auto group = std::find_if(rules.groups.begin(), rules.groups.end(),
                                        [&](const MapTrafficGroupRules& candidate) {
                                            return candidate.groupIndex == groupIndex;
                                        });
        return group == rules.groups.end() ? std::nullopt : (*group).*rule;
    };
    if (const std::optional<T> specific = configuredValue(*vehicle.trafficRuleGroupIndex)) {
        return specific;
    }
    return *vehicle.trafficRuleGroupIndex == 0 ? std::nullopt : configuredValue(0);
}

} // namespace

MapTrafficPathRules mapTrafficRulesForPath(const std::vector<MapTileRule>& rules,
                                           std::size_t pathIndex) {
    MapTrafficPathRules result;
    for (const MapTileRule& rule : rules) {
        const long long rulePathIndex = parseRuleNumber<long long>(rule.fields[0], "path index");
        if (rulePathIndex < 0) {
            throw std::invalid_argument(
                trafficInputError("Map traffic rule path index cannot be negative",
                                  "pathIndex=", rulePathIndex, "requestedPathIndex=", pathIndex));
        }
        if (static_cast<std::size_t>(rulePathIndex) != pathIndex) {
            continue;
        }
        const std::string kind = lowerRuleField(rule.fields[1]);
        if (kind != "speedlimit" && kind != "trafficdensity" && kind != "priority" &&
            kind != "no_cars" && kind != "no_unsched_traffic" && kind != "bus" &&
            kind != "trucks" && kind != "overtaking_prohib") {
            continue;
        }
        const long long groupIndex = parseRuleNumber<long long>(rule.fields[3], "vehicle group");
        if (groupIndex < 0) {
            throw std::invalid_argument(trafficInputError(
                "Map traffic rule vehicle group cannot be negative", "vehicleGroup=", groupIndex));
        }
        const auto existing = std::find_if(
            result.groups.begin(), result.groups.end(), [&](const MapTrafficGroupRules& group) {
                return group.groupIndex == static_cast<std::size_t>(groupIndex);
            });
        MapTrafficGroupRules* groupRules = nullptr;
        if (existing == result.groups.end()) {
            MapTrafficGroupRules group;
            group.groupIndex = static_cast<std::size_t>(groupIndex);
            result.groups.push_back(std::move(group));
            groupRules = &result.groups.back();
        } else {
            groupRules = &*existing;
        }
        if (rule.kill) {
            if (kind == "speedlimit") {
                groupRules->speedLimitKmh.reset();
            } else if (kind == "trafficdensity") {
                groupRules->density.reset();
            } else if (kind == "priority") {
                groupRules->priority.reset();
            } else if (kind == "no_cars") {
                groupRules->carsProhibited.reset();
            } else if (kind == "no_unsched_traffic") {
                groupRules->unscheduledTrafficProhibited.reset();
            } else if (kind == "bus") {
                groupRules->busesAllowed.reset();
            } else if (kind == "trucks") {
                groupRules->trucksAllowed.reset();
            } else if (kind == "overtaking_prohib") {
                groupRules->overtakingProhibited.reset();
            }
            continue;
        }
        const double value = parseRuleNumber<double>(rule.fields[2], kind.c_str());
        if (kind == "speedlimit") {
            groupRules->speedLimitKmh = value > 0.0 ? std::optional<double>(value) : std::nullopt;
        } else if (kind == "trafficdensity") {
            if (value < 0.0) {
                throw std::invalid_argument(trafficInputError(
                    "Map traffic density rule cannot be negative", "density=", value));
            }
            groupRules->density = value;
        } else if (kind == "priority") {
            if (value < 0.0 || value > 256.0) {
                throw std::invalid_argument(trafficInputError(
                    "Map traffic priority must be in [0, 256]", "priority=", value));
            }
            groupRules->priority = value;
        } else if (kind == "no_cars") {
            groupRules->carsProhibited = value != 0.0;
        } else if (kind == "no_unsched_traffic") {
            groupRules->unscheduledTrafficProhibited = value != 0.0;
        } else if (kind == "bus") {
            groupRules->busesAllowed = value != 0.0;
        } else if (kind == "trucks") {
            groupRules->trucksAllowed = value != 0.0;
        } else if (kind == "overtaking_prohib") {
            groupRules->overtakingProhibited = value != 0.0;
        }
    }
    return result;
}

double mapTrafficPathDensityForVehicle(const MapTrafficPathRules& rules,
                                       const MapTrafficVehicleFilter& vehicle) noexcept {
    if (mapTrafficGroupRuleForVehicle(rules, vehicle,
                                      &MapTrafficGroupRules::unscheduledTrafficProhibited)
            .value_or(false)) {
        return 0.0;
    }
    return mapTrafficGroupRuleForVehicle(rules, vehicle, &MapTrafficGroupRules::density)
        .value_or(rules.density.value_or(1.0));
}

std::optional<double>
mapTrafficPathSpeedLimitForVehicle(const MapTrafficPathRules& rules,
                                   const MapTrafficVehicleFilter& vehicle) noexcept {
    const std::optional<double> groupSpeedLimit =
        mapTrafficGroupRuleForVehicle(rules, vehicle, &MapTrafficGroupRules::speedLimitKmh);
    return groupSpeedLimit.has_value() ? groupSpeedLimit : rules.speedLimitKmh;
}

double mapTrafficSpawnSpeedMetersPerSecond(const MapTrafficActor& actor, double distanceMeters) {
    if (!std::isfinite(distanceMeters) || !std::isfinite(actor.cruiseSpeedMetersPerSecond) ||
        actor.cruiseSpeedMetersPerSecond < 0.0 || actor.route.segments.empty() ||
        actor.route.cumulativeEndDistances.size() != actor.route.segments.size()) {
        throw std::invalid_argument(trafficInputError(
            "Traffic spawn speed requires a valid actor and route position", "distanceMeters=",
            distanceMeters, "cruiseSpeedMetersPerSecond=", actor.cruiseSpeedMetersPerSecond,
            "segments=", actor.route.segments.size(),
            "cumulativeEndDistances=", actor.route.cumulativeEndDistances.size()));
    }
    const MapTrafficVehicleFilter vehicle{actor.vehicleType, actor.unscheduledGroupIndex,
                                          actor.scheduled, actor.trafficRuleGroupIndex};
    const auto speedLimitKmh = mapTrafficPathSpeedLimitForVehicle(
        routeSegmentAtDistance(actor.route, distanceMeters).pathRules, vehicle);
    if (!speedLimitKmh.has_value()) {
        return actor.cruiseSpeedMetersPerSecond;
    }
    return std::min(actor.cruiseSpeedMetersPerSecond, std::max(0.0, *speedLimitKmh / 3.6));
}

double mapTrafficPathPriorityForVehicle(const MapTrafficPathRules& rules,
                                        const MapTrafficVehicleFilter& vehicle) noexcept {
    if (rules.roundabout) {
        return 256.0;
    }
    return mapTrafficGroupRuleForVehicle(rules, vehicle, &MapTrafficGroupRules::priority)
        .value_or(rules.priority);
}

bool mapTrafficPathAllowsVehicle(const MapTrafficPathRules& rules,
                                 const MapTrafficVehicleFilter& vehicle) {
    if (rules.priority <= 0.0 ||
        mapTrafficGroupRuleForVehicle(rules, vehicle, &MapTrafficGroupRules::priority)
                .value_or(rules.priority) <= 0.0) {
        return false;
    }
    if (vehicle.scheduled && !vehicle.trafficRuleGroupIndex) {
        const bool hasGroupPriorities = std::any_of(
            rules.groups.begin(), rules.groups.end(),
            [](const MapTrafficGroupRules& group) { return group.priority.has_value(); });
        const bool everyGroupPriorityIsZero =
            hasGroupPriorities && std::all_of(rules.groups.begin(), rules.groups.end(),
                                              [](const MapTrafficGroupRules& group) {
                                                  return !group.priority.has_value() ||
                                                         *group.priority <= 0.0;
                                              });
        if (everyGroupPriorityIsZero) {
            return false;
        }
        const bool hasGroupDensities = std::any_of(
            rules.groups.begin(), rules.groups.end(),
            [](const MapTrafficGroupRules& group) { return group.density.has_value(); });
        const bool everyGroupDensityIsZero =
            hasGroupDensities && std::all_of(rules.groups.begin(), rules.groups.end(),
                                             [](const MapTrafficGroupRules& group) {
                                                 return group.density.has_value() &&
                                                        *group.density <= 0.0;
                                             });
        if ((rules.density.has_value() && *rules.density <= 0.0) || everyGroupDensityIsZero) {
            return false;
        }
    }
    if (!vehicle.scheduled) {
        const double density = mapTrafficPathDensityForVehicle(rules, vehicle);
        if (!std::isfinite(density) || density <= 0.0) {
            return false;
        }
    } else if (vehicle.vehicleType == 2) {
        bool hasBusAccessRule = false;
        bool busesAllowed = false;
        for (const MapTrafficGroupRules& group : rules.groups) {
            if (group.busesAllowed.has_value()) {
                hasBusAccessRule = true;
                busesAllowed = busesAllowed || *group.busesAllowed;
            }
        }
        if (hasBusAccessRule) {
            return busesAllowed;
        }
        return true;
    }
    const bool carsProhibited =
        mapTrafficGroupRuleForVehicle(rules, vehicle, &MapTrafficGroupRules::carsProhibited)
            .value_or(rules.carsProhibited);
    const bool busesAllowed =
        mapTrafficGroupRuleForVehicle(rules, vehicle, &MapTrafficGroupRules::busesAllowed)
            .value_or(rules.busesAllowed);
    const bool trucksAllowed =
        mapTrafficGroupRuleForVehicle(rules, vehicle, &MapTrafficGroupRules::trucksAllowed)
            .value_or(rules.trucksAllowed);
    switch (vehicle.vehicleType) {
    case 0:
        return !carsProhibited;
    case 1:
        return !carsProhibited || busesAllowed || trucksAllowed;
    case 2:
        return busesAllowed;
    case 3:
        return trucksAllowed;
    default:
        return false;
    }
}

std::vector<std::vector<double>>
mapTrafficPartitionScheduledDepartures(const std::vector<double>& departureMinutes,
                                       std::size_t partitionCount) {
    if (departureMinutes.empty() || partitionCount == 0 ||
        partitionCount > departureMinutes.size() ||
        std::any_of(departureMinutes.begin(), departureMinutes.end(),
                    [](double minute) { return !std::isfinite(minute) || minute < 0.0; })) {
        const auto invalidDeparture =
            std::find_if(departureMinutes.begin(), departureMinutes.end(),
                         [](double minute) { return !std::isfinite(minute) || minute < 0.0; });
        const std::size_t invalidIndex =
            static_cast<std::size_t>(invalidDeparture - departureMinutes.begin());
        throw std::invalid_argument(trafficInputError(
            "Timetable departure partition is invalid", "departureCount=", departureMinutes.size(),
            "partitionCount=", partitionCount, "invalidDepartureIndex=",
            invalidDeparture == departureMinutes.end() ? (std::numeric_limits<std::size_t>::max)()
                                                       : invalidIndex,
            "invalidDepartureMinutes=",
            invalidDeparture == departureMinutes.end() ? 0.0 : *invalidDeparture));
    }
    std::vector<std::vector<double>> partitions(partitionCount);
    for (std::size_t index = 0; index < departureMinutes.size(); ++index) {
        partitions[index % partitionCount].push_back(departureMinutes[index]);
    }
    return partitions;
}

std::vector<std::size_t>
mapTrafficAllocateScheduledBuses(const std::vector<std::size_t>& departureCounts,
                                 std::size_t busPoolLimit) {
    return mapTrafficAllocateScheduledBuses(
        departureCounts, std::vector<int>(departureCounts.size(), 1), busPoolLimit);
}

std::vector<std::size_t>
mapTrafficAllocateScheduledBuses(const std::vector<std::size_t>& departureCounts,
                                 const std::vector<int>& routePriorities,
                                 std::size_t busPoolLimit) {
    if (departureCounts.size() != routePriorities.size()) {
        throw std::invalid_argument(trafficInputError(
            "Scheduled bus route priorities are not aligned with departure counts",
            "departureCounts=", departureCounts.size(),
            "routePriorities=", routePriorities.size()));
    }
    if (std::any_of(routePriorities.begin(), routePriorities.end(),
                    [](int priority) { return priority < 0 || priority > 255; })) {
        throw std::invalid_argument(trafficInputError(
            "Scheduled bus route priority is outside the supported range", "priorityRange=0..255"));
    }

    std::vector<std::size_t> busesPerRoute(departureCounts.size(), 0);
    std::vector<std::size_t> routeOrder;
    routeOrder.reserve(departureCounts.size());
    for (std::size_t routeIndex = 0; routeIndex < departureCounts.size(); ++routeIndex) {
        routeOrder.push_back(routeIndex);
    }
    std::stable_sort(routeOrder.begin(), routeOrder.end(),
                     [&](std::size_t left, std::size_t right) {
                         return routePriorities[left] < routePriorities[right];
                     });

    std::size_t allocatedBuses = 0;
    for (const std::size_t routeIndex : routeOrder) {
        if (allocatedBuses >= busPoolLimit) {
            break;
        }
        if (departureCounts[routeIndex] == 0) {
            continue;
        }
        busesPerRoute[routeIndex] = 1;
        ++allocatedBuses;
    }
    while (allocatedBuses < busPoolLimit) {
        std::size_t bestRoute = departureCounts.size();
        double bestDepartureLoad = 0.0;
        for (const std::size_t routeIndex : routeOrder) {
            if (busesPerRoute[routeIndex] >= departureCounts[routeIndex]) {
                continue;
            }
            const double departureLoad = static_cast<double>(departureCounts[routeIndex]) /
                                         static_cast<double>(busesPerRoute[routeIndex] + 1);
            if (departureLoad > bestDepartureLoad) {
                bestDepartureLoad = departureLoad;
                bestRoute = routeIndex;
            }
        }
        if (bestRoute == departureCounts.size()) {
            break;
        }
        ++busesPerRoute[bestRoute];
        ++allocatedBuses;
    }
    return busesPerRoute;
}

std::vector<std::size_t>
mapTrafficScheduledDepartureIndices(const std::vector<int>& departurePriorities,
                                    int maximumPriority) {
    if (maximumPriority < 0 || maximumPriority > 255) {
        throw std::invalid_argument(
            trafficInputError("Scheduled AI priority limit is outside the supported range",
                              "maximumPriority=", maximumPriority, "priorityRange=0..255"));
    }
    if (std::any_of(departurePriorities.begin(), departurePriorities.end(),
                    [](int priority) { return priority < 0 || priority > 255; })) {
        throw std::invalid_argument(trafficInputError(
            "Scheduled departure priority is outside the supported range", "priorityRange=0..255"));
    }

    std::vector<std::size_t> indices;
    for (std::size_t index = 0; index < departurePriorities.size(); ++index) {
        const int priority = departurePriorities[index];
        if (priority != 0 && priority <= maximumPriority) {
            indices.push_back(index);
        }
    }
    return indices;
}

MapTrafficActor makeMapTrafficActor(MapTrafficRoute route, std::string modelPath,
                                    double speedMetersPerSecond, double laneOffsetMagnitudeMeters,
                                    bool leftHandTraffic,
                                    std::optional<std::string> driverModelPath) {
    if (modelPath.empty() || (driverModelPath.has_value() && driverModelPath->empty()) ||
        !std::isfinite(speedMetersPerSecond) || speedMetersPerSecond < 0.0 ||
        route.segments.empty() || route.cumulativeEndDistances.size() != route.segments.size() ||
        !std::isfinite(route.totalLength) || route.totalLength <= 0.0) {
        throw std::invalid_argument(trafficInputError(
            "Map traffic actor has invalid route, model path, or speed",
            "modelPathEmpty=", modelPath.empty(),
            "driverModelPathEmpty=", driverModelPath.has_value() && driverModelPath->empty(),
            "speedMetersPerSecond=", speedMetersPerSecond, "segments=", route.segments.size(),
            "cumulativeEndDistances=", route.cumulativeEndDistances.size(),
            "totalLength=", route.totalLength));
    }
    MapTrafficActor actor;
    actor.modelPath = std::move(modelPath);
    actor.driverModelPath = std::move(driverModelPath);
    actor.route = std::move(route);
    actor.speedMetersPerSecond = speedMetersPerSecond;
    actor.targetSpeedMetersPerSecond = speedMetersPerSecond;
    actor.cruiseSpeedMetersPerSecond = speedMetersPerSecond;
    actor.lateralOffsetMeters =
        mapTrafficLaneOffsetMeters(leftHandTraffic, laneOffsetMagnitudeMeters);
    return actor;
}

} // namespace openbus::map
