#include "app/vehicle/DiligentVehicleRuntimeTextures.h"
#include "app/vehicle/DiligentVehicleSourceBridge.h"

#include <cstdint>
#include <iostream>
#include <span>
#include <utility>
#include <vector>

int main() {
    Vehicle::Batch batch;
    batch.transmap.name = "\\S:1";
    const auto transmapReferences =
        openbus::app::vehicle::diligentVehicleRuntimeTextureReferences(batch);
    if (transmapReferences.freeMapScriptTextureIndex != -1 ||
        transmapReferences.textMapTextureIndex != -1 ||
        transmapReferences.transMapScriptTextureIndex != 1) {
        std::cerr << "Script-backed transmap reference was not retained as a runtime slot\n";
        return 1;
    }

    batch.scriptTextureIndex = 2;
    batch.textTextureIndex = 4;
    const auto combinedReferences =
        openbus::app::vehicle::diligentVehicleRuntimeTextureReferences(batch);
    if (combinedReferences.freeMapScriptTextureIndex != -1 ||
        combinedReferences.textMapTextureIndex != 4 ||
        combinedReferences.transMapScriptTextureIndex != 1) {
        std::cerr << "Text-map precedence or concurrent transmap reference was lost\n";
        return 1;
    }
    batch.textTextureIndex = -1;
    const auto freeMapReferences =
        openbus::app::vehicle::diligentVehicleRuntimeTextureReferences(batch);
    if (freeMapReferences.freeMapScriptTextureIndex != 2 ||
        freeMapReferences.transMapScriptTextureIndex != 1) {
        std::cerr << "Free-map and transmap references were not resolved independently\n";
        return 1;
    }

    Vehicle::DisplayPart part;
    part.batches.push_back(std::move(batch));
    Variables variables(ScriptObjectKind::Vehicle);
    auto* const transmapTexture = reinterpret_cast<const openbus::rendering::
                                      DiligentRuntimeTexture2D*>(static_cast<std::uintptr_t>(1));
    openbus::rendering::DiligentVehicleMaterialOverride runtimeOverride;
    runtimeOverride.animationGroupIndex = 0;
    runtimeOverride.sourceBatchIndex = 0;
    runtimeOverride.transMapTexture = transmapTexture;
    const std::vector<openbus::rendering::DiligentVehicleMaterialOverride> runtimeOverrides = {
        runtimeOverride};
    const auto materialOverrides =
        openbus::app::vehicle::buildDiligentVehicleMaterialOverrides(
            std::span<const Vehicle::DisplayPart>(&part, 1), variables, runtimeOverrides);
    if (materialOverrides.overrides.size() != 1 ||
        materialOverrides.overrides[0].transMapTexture != transmapTexture) {
        std::cerr << "Runtime transmap override did not reach the vehicle draw material\n";
        return 1;
    }
    return 0;
}
