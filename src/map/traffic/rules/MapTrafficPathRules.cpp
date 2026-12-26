#include "map/traffic/MapTrafficRuntime.h"

#include "map/traffic/MapTrafficRuntimeInternal.h"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::trafficInputError;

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

} // namespace openbus::map
