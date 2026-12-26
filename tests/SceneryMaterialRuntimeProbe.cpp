#include "core/Variables.h"
#include "map/materials/SceneryMaterialRuntime.h"

#include <iostream>
#include <memory>

int main() {
    std::string light = "lamp";
    std::string visibility;
    std::string x = "offset_x";
    std::string y;
    std::string alpha = "opacity";
    ModelMaterialState selection;
    auto item = std::make_shared<ModelMaterialState>();
    item->lightmapStrengthVariable = "item_lamp";
    ModelMaterialState::TextureChange change;
    change.activationVariable = "variant";
    change.items.push_back(item);
    selection.textureChanges.push_back(change);
    const openbus::map::SceneryMaterialRuntimeConfig config{light, visibility, x,     y,
                                                            alpha, &selection, 0.25F, 0.4F};
    const auto fail = [](const char* message) {
        std::cerr << message << '\n';
        return 1;
    };

    auto result = openbus::map::resolveSceneryMaterialRuntime(config, nullptr, std::nullopt);
    if (result.selectedItem || result.lightmapStrength != 0.25F ||
        result.nightmapStrength != 0.4F || result.alphaScale != 0.0 || result.texcoordOffsetX ||
        result.texcoordOffsetY) {
        return fail("No-script material defaults were not retained");
    }
    result = openbus::map::resolveSceneryMaterialRuntime(config, nullptr, 0.75);
    if (result.nightmapStrength != 0.25F || result.lightmapStrength != 0.25F) {
        return fail("Weather did not override night strength without script state");
    }
    auto scheduledConfig = config;
    scheduledConfig.nightMapMode = 1;
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, nullptr, 0.75);
    if (result.nightmapStrength != 1.0F) {
        return fail("Always-on night-map mode did not override weather");
    }
    scheduledConfig.nightMapMode = 2;
    openbus::scripting::SceneryObject clock;
    clock.set("time", 22.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.75F) {
        return fail("Residential night-map mode suppressed lighting before 23:00");
    }
    clock.set("time", 23.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.375F) {
        return fail("Residential night-map mode did not fade out at 23:00");
    }
    clock.set("time", 23.5F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.0F) {
        return fail("Residential night-map mode remained active after its fade-out");
    }
    clock.set("time", 5.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.0F) {
        return fail("Residential night-map mode remained active before 06:00");
    }
    clock.set("time", 6.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.375F) {
        return fail("Residential night-map mode did not fade in at 06:00");
    }
    clock.set("time", 6.5F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.75F) {
        return fail("Residential night-map mode did not finish fading in");
    }
    scheduledConfig.nightMapMode = 3;
    clock.set("time", 17.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.75F) {
        return fail("Commercial night-map mode suppressed lighting before 18:00");
    }
    clock.set("time", 18.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.375F) {
        return fail("Commercial night-map mode did not fade out at 18:00");
    }
    clock.set("time", 18.5F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.0F) {
        return fail("Commercial night-map mode remained active after its fade-out");
    }
    scheduledConfig.nightMapMode = 4;
    scheduledConfig.dayOfWeek = 2;
    clock.set("time", 14.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.75F) {
        return fail("School night-map mode suppressed lighting before 15:00");
    }
    clock.set("time", 15.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.375F) {
        return fail("School night-map mode did not fade out at 15:00");
    }
    clock.set("time", 15.5F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.0F) {
        return fail("School night-map mode remained active after its fade-out");
    }
    scheduledConfig.dayOfWeek = 0;
    clock.set("time", 12.0F * 3600.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.0F) {
        return fail("School night-map mode remained active on Sunday");
    }
    scheduledConfig.dayOfWeek = 6;
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.0F) {
        return fail("School night-map mode remained active on Saturday");
    }
    scheduledConfig.dayOfWeek = 2;
    scheduledConfig.schoolHoliday = true;
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.0F) {
        return fail("School night-map mode remained active during a school holiday");
    }
    scheduledConfig.schoolHoliday = false;
    scheduledConfig.dayOfWeek.reset();
    clock.set("time", 0.0F);
    for (const int mode : {2, 3, 4}) {
        scheduledConfig.nightMapMode = mode;
        result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
        if (result.nightmapStrength != 0.0F) {
            return fail("Scheduled building night-map remained active at midnight");
        }
    }
    scheduledConfig.nightMapMode = 2;
    scheduledConfig.scheduleVariationSeed = 42;
    clock.set("time", 6.0F * 3600.0F);
    const auto variedSchedule =
        openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    const auto repeatedSchedule =
        openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (variedSchedule.nightmapStrength != repeatedSchedule.nightmapStrength) {
        return fail("Building light schedule variation was not deterministic");
    }
    bool scheduleVariationObserved = false;
    for (std::uint64_t seed = 43; seed < 59; ++seed) {
        scheduledConfig.scheduleVariationSeed = seed;
        const auto candidate =
            openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
        scheduleVariationObserved |=
            candidate.nightmapStrength != variedSchedule.nightmapStrength;
    }
    if (!scheduleVariationObserved) {
        return fail("Building light schedules did not vary between placement seeds");
    }
    scheduledConfig.scheduleVariationSeed = 0;
    scheduledConfig.nightMapMode = 1;
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 1.0F) {
        return fail("Always-on building night-map was disabled at midnight");
    }
    scheduledConfig.nightMapMode = 0;
    result = openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.25);
    if (result.nightmapStrength != 0.75F) {
        return fail("Default night-map mode did not follow weather brightness");
    }
    const auto nightMapAtNight =
        openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.06);
    const auto nightMapAtTwilight =
        openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 0.5);
    const auto nightMapAtDay =
        openbus::map::resolveSceneryMaterialRuntime(scheduledConfig, &clock, 1.0);
    if (!(nightMapAtNight.nightmapStrength > nightMapAtTwilight.nightmapStrength &&
          nightMapAtTwilight.nightmapStrength > nightMapAtDay.nightmapStrength)) {
        return fail("Default building night-map strength did not transition gradually");
    }
    alpha.clear();
    result = openbus::map::resolveSceneryMaterialRuntime(config, nullptr, std::nullopt);
    if (result.alphaScale != 1.0) {
        return fail("Uncontrolled alpha was not opaque");
    }

    alpha = "opacity";
    openbus::scripting::SceneryObject variables;
    variables.set("lamp", -1.0F);
    variables.set("offset_x", -0.5F);
    variables.set("opacity", 2.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(config, &variables, 0.75);
    if (result.selectedItem || result.nightmapStrength != 0.25F ||
        result.lightmapStrength != 0.0F || result.alphaScale != 1.0 ||
        result.texcoordOffsetX != -0.5F || result.texcoordOffsetY) {
        return fail("Script variables, clamping, or implicit nightlight were incorrect");
    }
    variables.set("nightlighta", 1.5F);
    y = "offset_y";
    variables.set("offset_y", 0.75F);
    variables.set("opacity", -1.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(config, &variables, 0.75);
    if (result.nightmapStrength != 1.0F || result.alphaScale != 0.0 ||
        result.texcoordOffsetY != 0.75F) {
        return fail("Explicit nightlight or second offset was not resolved correctly");
    }
    variables.set("nightlighta", -1.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(config, &variables, std::nullopt);
    if (result.nightmapStrength != 0.0F) {
        return fail("Explicit negative nightlight was not clamped");
    }
    visibility = "visible";
    result = openbus::map::resolveSceneryMaterialRuntime(config, &variables, 1.0);
    if (result.nightmapStrength != 1.0F) {
        return fail("Visibility variable did not override explicit nightlight");
    }
    visibility.clear();
    variables.set("variant", 1.0F);
    variables.set("item_lamp", 2.0F);
    result = openbus::map::resolveSceneryMaterialRuntime(config, &variables, 1.0);
    if (result.selectedItem != item.get() || result.nightmapStrength != 1.0F ||
        result.lightmapStrength != 1.0F) {
        return fail("Selected item did not override lightmap and nightmap controls");
    }
    item->lightmapStrengthVariable.clear();
    result = openbus::map::resolveSceneryMaterialRuntime(config, &variables, std::nullopt);
    if (result.lightmapStrength != 1.0F) {
        return fail("Uncontrolled item lightmap was not fully enabled");
    }
    variables.set("variant", 0.0F);
    light.clear();
    result = openbus::map::resolveSceneryMaterialRuntime(config, &variables, std::nullopt);
    if (result.selectedItem || result.lightmapStrength != 1.0F) {
        return fail("Base material was not restored");
    }
    return 0;
}
