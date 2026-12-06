// Material state updates: CTC textures, material changes, interior lights.

#include "app/vehicle/Vehicle.h"
#include "app/vehicle/VehicleMaterialSelection.h"

std::string Vehicle::resolveCtcTextureName(const std::string& textureName) const {
    return openbus::app::vehicle::resolveCtcTextureName(textureName, ctcTextureReplacements);
}

void Vehicle::updateMaterialChange(Batch& batch) {
    if (batch.materialSelectionGeneration == materialSelectionGeneration) {
        return;
    }
    if (batch.materialSelectionGeneration != 0 && batch.textureChanges.empty()) {
        batch.materialSelectionGeneration = materialSelectionGeneration;
        return;
    }
    TraceScope phase("texture", "updateMaterialChange");
    const MaterialState& selected = selectModelMaterial(
        batch.baseMaterial, [this](const std::string& name) { return variables.get(name); });
    const bool auxiliaryTextureChanged =
        batch.lightmap.name != selected.lightmapTextureName ||
        batch.nightmap.name != selected.nightmapTextureName ||
        batch.transmap.name != selected.transmapTextureName ||
        batch.bumpmap.name != selected.bumpmapTextureName ||
        batch.environmentMask.name != selected.environmentMaskTextureName;
    const bool environmentTextureChanged =
        batch.environmentTextureName != selected.environmentTextureName ||
        batch.environmentStrength != selected.environmentStrength;
    const bool freeTextureChanged = batch.freeTextureName != selected.freeTextureName ||
                                    batch.freeTextureVariable != selected.freeTextureVariable ||
                                    batch.scriptTextureIndex != selected.scriptTextureIndex ||
                                    batch.textTextureIndex != selected.textTextureIndex;
    const bool freeTextureAssetChanged =
        freeTextureChanged && ((batch.scriptTextureIndex < 0 && batch.textTextureIndex < 0) ||
                               (selected.scriptTextureIndex < 0 && selected.textTextureIndex < 0));
    batch.selectedMaterialItem = &selected != &batch.baseMaterial;
    const auto auxiliary = [](AuxiliaryTexture& texture, const std::string& name) {
        if (texture.name != name) {
            texture = {};
            texture.name = name;
        }
    };
    auxiliary(batch.lightmap, selected.lightmapTextureName);
    auxiliary(batch.nightmap, selected.nightmapTextureName);
    auxiliary(batch.transmap, selected.transmapTextureName);
    auxiliary(batch.bumpmap, selected.bumpmapTextureName);
    auxiliary(batch.environmentMask, selected.environmentMaskTextureName);
    batch.bumpmapStrength = selected.bumpmapStrength;
    if (batch.environmentTextureName != selected.environmentTextureName) {
        batch.environmentTextureCacheEntry.reset();
        batch.environmentLoadAttempted = false;
    }
    batch.environmentTextureName = selected.environmentTextureName;
    batch.environmentStrength = selected.environmentStrength;
    batch.lightmapStrengthVariable = selected.lightmapStrengthVariable;
    if (batch.freeTextureName != selected.freeTextureName ||
        batch.freeTextureVariable != selected.freeTextureVariable ||
        batch.scriptTextureIndex != selected.scriptTextureIndex ||
        batch.textTextureIndex != selected.textTextureIndex) {
        // Text, script and file textures can reuse the same slot number,
        // but they are different sources. Never retain a previous binding.
        batch.freeTextureIndex = -1;
        batch.freeTextureRevision = 0;
        batch.freeTextureAsset = {};
    }
    batch.freeTextureName = selected.freeTextureName;
    batch.freeTextureVariable = selected.freeTextureVariable;
    batch.scriptTextureIndex = selected.scriptTextureIndex;
    batch.textTextureIndex = selected.textTextureIndex;
    batch.texcoordTransXVariable = selected.texcoordTransXVariable;
    batch.texcoordTransYVariable = selected.texcoordTransYVariable;
    batch.alphaMode = selected.alphaMode;
    batch.noZwrite = selected.noZwrite;
    batch.noZcheck = selected.noZcheck;
    batch.alphaScaleVariable = selected.alphaScaleVariable;
    batch.textureAddressS = selected.textureAddressS;
    batch.textureAddressT = selected.textureAddressT;

    // matl_change's index identifies a texture occurrence in the mesh,
    // not a DDS array layer or a replacement texture.
    const std::filesystem::path texturePath = batch.baseTexturePath;
    const std::string textureName = batch.baseTextureName;
    const int requestedLayer = batch.baseTextureLayer;
    const int layer = openbus::app::vehicle::resolveTextureArrayLayer(
        batch.textureArray, requestedLayer, batch.textureArrayLayers);
    const bool sameRequestedTexture =
        textureName == batch.textureName &&
        (texturePath == batch.texturePath || batch.textureLoadAttempted);
    if (sameRequestedTexture && layer == batch.textureLayer) {
        if (auxiliaryTextureChanged || environmentTextureChanged || freeTextureAssetChanged) {
            invalidateDiligentAuxiliaryTextures();
        }
        batch.materialSelectionGeneration = materialSelectionGeneration;
        return;
    }
    invalidateDiligentAsset();
    batch.textureName = textureName;
    batch.textureCacheEntry.reset();
    batch.textureRequest.reset();
    batch.textured = false;
    batch.textureLoadAttempted = false;
    batch.textureLoadStarted = false;
    if (layer != batch.textureLayer) {
        batch.textureLayer = layer;
        for (auto& cachedSort : batch.transparentSortCache) {
            cachedSort.valid = false;
        }
        for (Vertex& vertex : batch.vertices) {
            vertex.layer = static_cast<float>(layer);
        }
    }
    batch.materialSelectionGeneration = materialSelectionGeneration;
}

float Vehicle::alphaScale(const Batch& batch) const {
    if (batch.alphaScaleVariable.empty()) {
        return 1.0F;
    }
    return std::clamp(variables.get(batch.alphaScaleVariable), 0.0F, 1.0F);
}
