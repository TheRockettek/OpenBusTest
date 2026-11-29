// Per-frame part visibility, LOD and reflection texture requirements.

#include "app/vehicle/Vehicle.h"

const std::vector<int>& Vehicle::reflectionTextureIndicesForPart(const DisplayPart& part) const {
    return part.reflectionTextureIndices;
}

void Vehicle::cacheReflectionTextureIndices(DisplayPart& part) const {
    std::unordered_set<int> uniqueReflectionIndices;
    for (const Batch& batch : part.batches) {
        const auto registerReflection = [&](const std::string& textureName) {
            const int reflectionIndex = openbus::rendering::reflectionTextureIndex(textureName);
            if (reflectionIndex >= 0) {
                uniqueReflectionIndices.insert(reflectionIndex);
            }
        };
        registerReflection(batch.baseTextureName);
        registerReflection(batch.textureName);
        for (const MaterialTextureSource& source : batch.materialTextures) {
            registerReflection(source.textureName);
        }
        for (const MaterialState::TextureChange& change : batch.textureChanges) {
            registerReflection(change.textureName);
        }
    }
    part.reflectionTextureIndices.assign(uniqueReflectionIndices.begin(),
                                         uniqueReflectionIndices.end());
}

void Vehicle::prepareVisiblePartLists(RenderViewContext context) {
    TraceScope trace("render", "Vehicle::prepareVisiblePartLists");
    variableVisibleParts.resize(displayLists.size());
    visibleClickablePartIndices.clear();
    visibleOpaquePickPartIndices.clear();

    for (std::size_t partIndex = 0; partIndex < displayLists.size(); ++partIndex) {
        const DisplayPart& part = displayLists[partIndex];
        const bool visible =
            part.visibleVariable.empty() ||
            variables.get(part.visibleVariable) == static_cast<double>(part.visibleValue);
        variableVisibleParts[partIndex] = visible;
        if (!visible) {
            continue;
        }
        if (!openbus::rendering::viewpointMatches(part.viewpoint, context)) {
            continue;
        }
        const bool lodMatches = activeLod < 0 || part.lodIndex < 0 || part.lodIndex == activeLod;
        if (lodMatches && !part.mouseEvent.empty()) {
            visibleClickablePartIndices.push_back(partIndex);
        }
        if (lodMatches && part.pickOccluder) {
            visibleOpaquePickPartIndices.push_back(partIndex);
        }
    }
}

void Vehicle::prepareReflectionVisibility(RenderViewContext context,
                                          const openbus::rendering::Matrix4& modelView,
                                          const openbus::rendering::Matrix4& projection,
                                          std::optional<ViewFrustum>* sharedFrustum) {
    visibleReflectionTextureIndices.clear();
    std::optional<ViewFrustum> localFrustum;
    auto& frustum = sharedFrustum != nullptr ? *sharedFrustum : localFrustum;

    for (const DisplayPart& part : displayLists) {
        const bool visible =
            part.visibleVariable.empty() ||
            variables.get(part.visibleVariable) == static_cast<double>(part.visibleValue);
        if (!visible || !openbus::rendering::viewpointMatches(part.viewpoint, context)) {
            continue;
        }
        if (activeLod >= 0 && part.lodIndex >= 0 && part.lodIndex != activeLod) {
            continue;
        }
        const std::vector<int>& partReflectionIndices = reflectionTextureIndicesForPart(part);
        if (partReflectionIndices.empty()) {
            continue;
        }
        const std::array<double, 3> center = animatedPartCenter(part);
        const std::array<double, 4> local = {center[0], center[1], center[2], 1.0};
        const std::array<double, 4> eye = transformPoint(modelView, local);
        if (frustumCulling) {
            if (!frustum) {
                frustum = buildViewFrustum(projection);
            }
            if (sphereOutsideFrustum(*frustum, eye, part.radius)) {
                continue;
            }
        }

        for (const int reflectionIndex : partReflectionIndices) {
            visibleReflectionTextureIndices.insert(reflectionIndex);
        }
    }
}

bool Vehicle::needsReflectionTexture(std::size_t reflectionIndex) const {
    return visibleReflectionTextureIndices.find(static_cast<int>(reflectionIndex)) !=
           visibleReflectionTextureIndices.end();
}

int Vehicle::lodForDistance(double distance) const {
    if (lodThresholds.empty()) {
        return -1;
    }
    for (std::size_t index = 0; index < lodThresholds.size(); ++index) {
        const double boundary = 25.0 / std::max(lodThresholds[index], 0.001);
        if (distance <= boundary) {
            return static_cast<int>(index);
        }
    }
    return static_cast<int>(lodThresholds.size() - 1);
}

void Vehicle::rebuildDisplayOrder() {
    preparedDrawListsValid = false;
    std::stable_sort(displayLists.begin(), displayLists.end(),
                     [](const DisplayPart& first, const DisplayPart& second) {
                         return first.transparent < second.transparent;
                     });
    for (DisplayPart& part : displayLists) {
        part.pickOccluder =
            std::any_of(part.batches.begin(), part.batches.end(), [](const Batch& batch) {
                return batch.alphaMode == 0 && !batch.noZwrite && !batch.noZcheck;
            });
    }
    opaqueDisplayCount = 0;
    while (opaqueDisplayCount < displayLists.size() &&
           !displayLists[opaqueDisplayCount].transparent) {
        ++opaqueDisplayCount;
    }
}
