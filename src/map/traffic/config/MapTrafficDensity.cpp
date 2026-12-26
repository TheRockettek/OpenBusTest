#include "map/MapConfigLoader.h"

#include "core/Logger.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace openbus::map {

namespace {

std::optional<double>
evaluateTrafficDensityAtHour(const std::vector<MapTrafficDensityPoint>& schedule, double hour,
                             bool allowDuplicateTimes) {
    if (!std::isfinite(hour) || hour < 0.0 || hour > 24.0) {
        throw std::invalid_argument("Map traffic density lookup hour must be in [0, 24]");
    }

    if (schedule.empty()) {
        return std::nullopt;
    }
    for (std::size_t index = 0; index < schedule.size(); ++index) {
        const MapTrafficDensityPoint& point = schedule[index];
        if (!std::isfinite(point.hour) || point.hour < 0.0 || point.hour > 24.0 ||
            !std::isfinite(point.density) || point.density < 0.0 ||
            (index > 0 && (point.hour < schedule[index - 1].hour ||
                           (!allowDuplicateTimes && point.hour == schedule[index - 1].hour)))) {
            return std::nullopt;
        }
    }
    if (allowDuplicateTimes) {
        for (std::size_t index = 1; index < schedule.size(); ++index) {
            const MapTrafficDensityPoint& leftPoint = schedule[index - 1];
            const MapTrafficDensityPoint& rightPoint = schedule[index];
            if (leftPoint.hour == rightPoint.hour && hour == rightPoint.hour) {
                return std::midpoint(leftPoint.density, rightPoint.density);
            }
        }
    }
    if (hour <= schedule.front().hour) {
        return schedule.front().density;
    }
    if (hour >= schedule.back().hour) {
        return schedule.back().density;
    }
    const auto right = std::upper_bound(schedule.begin(), schedule.end(), hour,
                                        [](double targetHour, const MapTrafficDensityPoint& point) {
                                            return targetHour < point.hour;
                                        });
    const MapTrafficDensityPoint& leftPoint = *(right - 1);
    const MapTrafficDensityPoint& rightPoint = *right;
    const double fraction = (hour - leftPoint.hour) / (rightPoint.hour - leftPoint.hour);
    return leftPoint.density + (rightPoint.density - leftPoint.density) * fraction;
}

} // namespace

std::optional<double> mapTrafficDensityAtHour(const std::vector<MapTrafficDensityPoint>& schedule,
                                              double hour) {
    return evaluateTrafficDensityAtHour(schedule, hour, false);
}

std::optional<double>
mapGlobalTrafficDensityAtHour(const std::vector<MapTrafficDensityPoint>& schedule, double hour) {
    return evaluateTrafficDensityAtHour(schedule, hour, true);
}

std::size_t
mapMaximumTrafficPopulationForDensitySchedule(std::size_t basePopulation,
                                              const std::vector<MapTrafficDensityPoint>& schedule,
                                              double densityMultiplier, double factorPercent) {
    const auto populationForDensity = [&](std::optional<double> density) {
        const std::optional<double> scaledDensity =
            mapScaleTrafficDensityByPercent(density, factorPercent);
        return mapTrafficPopulationForDensity(basePopulation,
                                              scaledDensity.value_or(1.0) * densityMultiplier);
    };
    const std::size_t fallback = populationForDensity(std::nullopt);
    if (schedule.empty() || !std::isfinite(schedule.front().hour) || schedule.front().hour < 0.0 ||
        schedule.front().hour > 24.0) {
        return fallback;
    }

    const std::optional<double> firstDensity =
        mapGlobalTrafficDensityAtHour(schedule, schedule.front().hour);
    if (!firstDensity.has_value()) {
        return fallback;
    }

    std::size_t maximum = populationForDensity(firstDensity);
    for (const MapTrafficDensityPoint& point : schedule) {
        const std::optional<double> density = mapGlobalTrafficDensityAtHour(schedule, point.hour);
        if (!density.has_value()) {
            return maximum;
        }
        maximum = std::max(maximum, populationForDensity(density));
    }
    return maximum;
}

std::optional<double> mapScaleTrafficDensityByPercent(std::optional<double> density,
                                                      double factorPercent) {
    if (!std::isfinite(factorPercent) || factorPercent < 0.0) {
        throw std::invalid_argument("Map traffic density factor must be finite and non-negative");
    }
    if (!density.has_value()) {
        return std::nullopt;
    }
    if (!std::isfinite(*density) || *density < 0.0) {
        throw std::invalid_argument("Map traffic density must be finite and non-negative");
    }
    const double scaledDensity = *density * (factorPercent / 100.0);
    if (!std::isfinite(scaledDensity)) {
        throw std::overflow_error("Map traffic density factor exceeds the supported range");
    }
    return scaledDensity;
}

std::size_t mapTrafficPopulationForDensity(std::size_t basePopulation,
                                           std::optional<double> density) {
    if (basePopulation == 0) {
        return 0;
    }
    if (!density.has_value()) {
        return basePopulation;
    }
    if (!std::isfinite(*density) || *density < 0.0) {
        throw std::invalid_argument("Map traffic density must be finite and non-negative");
    }
    const long double scaled =
        static_cast<long double>(basePopulation) * static_cast<long double>(*density);
    const long double rounded = std::round(scaled);
    if (!std::isfinite(rounded) ||
        rounded >= std::ldexp(1.0L, std::numeric_limits<std::size_t>::digits)) {
        throw std::overflow_error("Map traffic population exceeds the supported integer range");
    }

    Logger mapLog("Map");
    mapLog.Log("Map traffic population for density: basePopulation = {}" +
               std::to_string(basePopulation));
    mapLog.Log("Map traffic population for density: density = {}" + std::to_string(*density));
    mapLog.Log("Map traffic population for density: scaled = {}" + std::to_string(scaled));
    mapLog.Log("Map traffic population for density: rounded = {}" + std::to_string(rounded));

    return static_cast<std::size_t>(rounded);
}

} // namespace openbus::map
