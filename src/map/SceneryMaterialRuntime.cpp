#include "map/SceneryMaterialRuntime.h"

#include "core/Variables.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::map {

namespace {

constexpr double secondsPerHour = 60.0 * 60.0;
constexpr double scheduleFadeSeconds = 30.0 * 60.0;

std::uint64_t scheduleHash(std::uint64_t seed, std::uint64_t domain) {
    std::uint64_t value = seed + 0x9E3779B97F4A7C15ULL * (domain + 1U);
    value = (value ^ (value >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    value = (value ^ (value >> 27U)) * 0x94D049BB133111EBULL;
    return value ^ (value >> 31U);
}

double scheduleVariationSeconds(std::uint64_t seed, std::uint64_t domain) {
    if (seed == 0) {
        return 0.0;
    }
    const int offsetMinutes = static_cast<int>(scheduleHash(seed, domain) % 121U) - 60;
    return static_cast<double>(offsetMinutes) * 60.0;
}

double smoothstep(double start, double end, double value) {
    const double position = std::clamp((value - start) / (end - start), 0.0, 1.0);
    return position * position * (3.0 - 2.0 * position);
}

float scheduledNightMapStrength(int mode, double secondsOfDay,
                                std::uint64_t variationSeed) {
    double activeStartHour = 0.0;
    double activeEndHour = 0.0;
    switch (mode) {
    case 2:
        activeStartHour = 6.0;
        activeEndHour = 23.0;
        break;
    case 3:
        activeStartHour = 7.0;
        activeEndHour = 18.0;
        break;
    case 4:
        activeStartHour = 7.0;
        activeEndHour = 15.0;
        break;
    default:
        throw std::invalid_argument("Unsupported scheduled night-map mode");
    }

    const std::uint64_t domain = static_cast<std::uint64_t>(mode) * 2U;
    const double activeStart = activeStartHour * secondsPerHour +
                               scheduleVariationSeconds(variationSeed, domain);
    const double activeEnd = activeEndHour * secondsPerHour +
                             scheduleVariationSeconds(variationSeed, domain + 1U);
    const double fadeHalf = scheduleFadeSeconds * 0.5;
    const double fadeIn = smoothstep(activeStart - fadeHalf, activeStart + fadeHalf, secondsOfDay);
    const double fadeOut =
        1.0 - smoothstep(activeEnd - fadeHalf, activeEnd + fadeHalf, secondsOfDay);
    return static_cast<float>(std::clamp(fadeIn * fadeOut, 0.0, 1.0));
}

float resolveNightMapStrength(const SceneryMaterialRuntimeConfig& config,
                              const Variables* variables, std::optional<double> weatherBrightness) {
    const float weatherStrength =
        weatherBrightness ? static_cast<float>(1.0 - *weatherBrightness) : config.nightmapStrength;
    if (!config.nightMapMode) {
        return weatherStrength;
    }
    if (*config.nightMapMode == 1) {
        return 1.0F;
    }
    if (*config.nightMapMode < 2 || *config.nightMapMode > 4) {
        return weatherStrength;
    }
    if (*config.nightMapMode == 4 &&
        (config.schoolHoliday || (config.dayOfWeek && (*config.dayOfWeek == 0 ||
                                                       *config.dayOfWeek == 6)))) {
        return 0.0F;
    }
    if (variables == nullptr || !variables->has("time")) {
        return weatherStrength;
    }

    const double time = variables->get("time");
    if (!std::isfinite(time)) {
        return weatherStrength;
    }
    double secondsOfDay = std::fmod(time, 86400.0);
    if (secondsOfDay < 0.0) {
        secondsOfDay += 86400.0;
    }
    return weatherStrength *
           scheduledNightMapStrength(*config.nightMapMode, secondsOfDay,
                                     config.scheduleVariationSeed);
}

} // namespace

SceneryMaterialRuntimeState
resolveSceneryMaterialRuntime(const SceneryMaterialRuntimeConfig& config,
                              const Variables* variables, std::optional<double> weatherBrightness) {
    if (config.dayOfWeek && (*config.dayOfWeek < 0 || *config.dayOfWeek > 6)) {
        throw std::invalid_argument("Scenery schedule weekday must be between zero and six");
    }
    SceneryMaterialRuntimeState result;
    result.lightmapStrength = config.lightmapStrength;
    result.nightmapStrength = resolveNightMapStrength(config, variables, weatherBrightness);
    result.alphaScale = config.alphaScaleVariable.empty() ? 1.0 : 0.0;
    if (variables == nullptr) {
        return result;
    }

    const std::string* lightmapVariable = &config.lightmapStrengthVariable;
    if (config.auxiliaryMaterialSelection != nullptr) {
        const ModelMaterialState& selected = selectModelMaterial(
            *config.auxiliaryMaterialSelection,
            [variables](const std::string& name) { return variables->get(name); });
        if (&selected != config.auxiliaryMaterialSelection) {
            result.selectedItem = &selected;
            lightmapVariable = &selected.lightmapStrengthVariable;
        }
    }
    if (result.selectedItem != nullptr || !config.visibilityVariable.empty()) {
        result.nightmapStrength = 1.0F;
    } else if (variables->hasExplicitSceneryNightlight()) {
        result.nightmapStrength = std::clamp(variables->get("nightlighta"), 0.0F, 1.0F);
    }
    if (!config.texcoordTransXVariable.empty()) {
        result.texcoordOffsetX = variables->get(config.texcoordTransXVariable);
    }
    if (!config.texcoordTransYVariable.empty()) {
        result.texcoordOffsetY = variables->get(config.texcoordTransYVariable);
    }
    result.lightmapStrength = lightmapVariable->empty()
                                  ? 1.0F
                                  : std::clamp(variables->get(*lightmapVariable), 0.0F, 1.0F);
    if (!config.alphaScaleVariable.empty()) {
        result.alphaScale = std::clamp(variables->get(config.alphaScaleVariable), 0.0F, 1.0F);
    }
    return result;
}

} // namespace openbus::map
