#include "map/SceneryMaterialRuntime.h"

#include "core/Variables.h"

#include <algorithm>
#include <cmath>

namespace openbus::map {

namespace {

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
    if ((*config.nightMapMode < 2 || *config.nightMapMode > 4) || variables == nullptr ||
        !variables->has("time")) {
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
    const int hour = static_cast<int>(secondsOfDay / 3600.0);
    const bool suppressed = *config.nightMapMode == 2   ? (hour >= 23 || hour < 6)
                            : *config.nightMapMode == 3 ? (hour >= 18 || hour < 7)
                                                        : (hour >= 15 || hour < 7);
    return suppressed ? 0.0F : weatherStrength;
}

} // namespace

SceneryMaterialRuntimeState
resolveSceneryMaterialRuntime(const SceneryMaterialRuntimeConfig& config,
                              const Variables* variables, std::optional<double> weatherBrightness) {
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
