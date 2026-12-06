#include "app/vehicle/DiligentVehicleRuntimeTextures.h"

#include "config/ScriptTextureLimits.h"
#include "scripting/ScriptRuntime.h"

namespace openbus::app::vehicle {

DiligentVehicleRuntimeTextureReferences
diligentVehicleRuntimeTextureReferences(const Vehicle::Batch& batch) noexcept {
    DiligentVehicleRuntimeTextureReferences references;
    references.textMapTextureIndex = batch.textTextureIndex;
    if (batch.textTextureIndex < 0) {
        references.freeMapScriptTextureIndex = batch.scriptTextureIndex;
    }
    references.transMapScriptTextureIndex =
        openbus::scripting::scriptTextureReferenceIndex(batch.transmap.name);
    return references;
}

DiligentVehicleRuntimeTextures::DiligentVehicleRuntimeTextures(Diligent::IRenderDevice& device)
    : device_(&device) {}

bool DiligentVehicleRuntimeTextures::synchronize(
    const Vehicle::DisplayPart& part, std::size_t displayPartIndex, ScriptRuntime& scripts,
    Diligent::IDeviceContext& immediateContext,
    std::vector<openbus::rendering::DiligentVehicleMaterialOverride>& overrides) {
    overrides.clear();
    std::vector<openbus::rendering::DiligentVehicleMaterialOverride> synchronizedOverrides;
    synchronizedOverrides.reserve(part.batches.size());

    for (std::size_t batchIndex = 0; batchIndex < part.batches.size(); ++batchIndex) {
        const Vehicle::Batch& batch = part.batches[batchIndex];
        const DiligentVehicleRuntimeTextureReferences references =
            diligentVehicleRuntimeTextureReferences(batch);
        if (references.freeMapScriptTextureIndex < 0 && references.textMapTextureIndex < 0 &&
            references.transMapScriptTextureIndex < 0) {
            continue;
        }

        openbus::rendering::DiligentVehicleMaterialOverride override;
        override.materialIndex = batch.baseMaterial.materialIndex;
        override.animationGroupIndex = displayPartIndex;
        override.sourceBatchIndex = batchIndex;
        bool ready = true;
        const auto synchronizedTexture =
            [&](DiligentScriptTextureKind kind,
                int textureIndex) -> const openbus::rendering::DiligentRuntimeTexture2D* {
            const TextureKey key{kind, textureIndex};
            auto texture = textures_.find(key);
            if (texture == textures_.end()) {
                texture = textures_
                              .emplace(key, std::make_unique<DiligentScriptTexture>(*device_, kind,
                                                                                    textureIndex))
                              .first;
            }
            DiligentScriptTexture& scriptTexture = *texture->second;
            const bool updated = scriptTexture.synchronize(scripts, immediateContext);
            if (!updated && !scriptTexture.texture().initialized()) {
                ready = false;
                return nullptr;
            }
            return &scriptTexture.texture();
        };
        if (references.textMapTextureIndex >= 0) {
            override.textMapTexture = synchronizedTexture(DiligentScriptTextureKind::Text,
                                                          references.textMapTextureIndex);
        } else if (references.freeMapScriptTextureIndex >= 0) {
            override.freeMapTexture = synchronizedTexture(DiligentScriptTextureKind::Script,
                                                          references.freeMapScriptTextureIndex);
        }
        if (references.transMapScriptTextureIndex >= 0) {
            override.transMapTexture = synchronizedTexture(DiligentScriptTextureKind::Script,
                                                           references.transMapScriptTextureIndex);
        }
        if (!ready) {
            overrides.clear();
            return false;
        }
        synchronizedOverrides.push_back(std::move(override));
    }

    overrides = std::move(synchronizedOverrides);
    return true;
}

bool DiligentVehicleRuntimeTextures::synchronize(
    std::span<const Vehicle::DisplayPart> displayParts, ScriptRuntime& scripts,
    Diligent::IDeviceContext& immediateContext,
    std::vector<openbus::rendering::DiligentVehicleMaterialOverride>& overrides) {
    overrides.clear();
    std::vector<openbus::rendering::DiligentVehicleMaterialOverride> synchronizedOverrides;
    for (std::size_t displayPartIndex = 0; displayPartIndex < displayParts.size();
         ++displayPartIndex) {
        std::vector<openbus::rendering::DiligentVehicleMaterialOverride> partOverrides;
        if (!synchronize(displayParts[displayPartIndex], displayPartIndex, scripts,
                         immediateContext, partOverrides)) {
            overrides.clear();
            return false;
        }
        for (auto& override : partOverrides) {
            synchronizedOverrides.push_back(std::move(override));
        }
    }

    overrides = std::move(synchronizedOverrides);
    return true;
}

} // namespace openbus::app::vehicle
