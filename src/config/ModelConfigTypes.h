#pragma once

#include "config/ConfigurationTypes.h"
#include "config/TextureAddressMode.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

enum class ModelConfigKind { Vehicle, Bus, SceneryObject };

struct ModelMaterialState {
    std::filesystem::path texturePath;
    std::string textureName;
    int materialIndex = -1;
    std::string environmentTextureName;
    double environmentStrength = 0.0;
    std::string environmentMaskTextureName;
    int alphaMode = 0;
    bool noZwrite = false;
    bool noZcheck = false;
    std::string alphaScaleVariable;
    std::string transmapTextureName;
    std::string nightmapTextureName;
    std::string lightmapTextureName;
    std::string lightmapStrengthVariable;
    std::string freeTextureName;
    std::string freeTextureVariable;
    int scriptTextureIndex = -1;
    int textTextureIndex = -1;
    std::string texcoordTransXVariable;
    std::string texcoordTransYVariable;
    std::string bumpmapTextureName;
    double bumpmapStrength = 0.0;
    TextureAddressMode textureAddressS = TextureAddressMode::Repeat;
    TextureAddressMode textureAddressT = TextureAddressMode::Repeat;
    struct TextureChange {
        std::filesystem::path texturePath;
        std::string textureName;
        int layer = 0;
        std::string activationVariable;
        // The controller selects the base (0) or one of these authored items (1..N).
        std::vector<std::shared_ptr<ModelMaterialState>> items;
    };
    std::vector<TextureChange> textureChanges;
};

template <typename VariableLookup>
const ModelMaterialState& selectModelMaterial(const ModelMaterialState& base,
                                              VariableLookup lookup) {
    const ModelMaterialState* selected = &base;
    for (const auto& change : base.textureChanges) {
        const double value = std::round(lookup(change.activationVariable));
        if (value >= 1.0 && value < static_cast<double>(change.items.size()) + 1.0) {
            const auto& item = change.items[static_cast<std::size_t>(value) - 1];
            if (item) {
                selected = item.get();
            }
        }
    }
    return *selected;
}

struct ModelScriptTexture {
    int slot = -1;
    int width = 0;
    int height = 0;
    std::vector<std::string> options;
};

struct ModelTextTexture {
    int slot = -1;
    bool enhanced = false;
    std::vector<std::string> values;
    bool placementLabel = false;
};

struct ModelWheelAnimation {
    std::string rotationVariable;
    double rotationScale = 0.0;
    std::string suspensionVariable;
    double suspensionScale = 0.0;
    std::string steeringVariable;
    double steeringScale = 0.0;
    std::array<double, 3> origin = {};
    std::array<double, 3> originRotation = {};
    bool hasOrigin = false;
};

enum class ModelAnimationOriginType { Translation, RotationX, RotationY, RotationZ, FromMesh };

struct ModelAnimationOrigin {
    ModelAnimationOriginType type = ModelAnimationOriginType::Translation;
    std::array<double, 3> value = {};
};

struct ModelAnimation {
    std::string type;
    std::string variable;
    double scale = 0.0;
    double maxSpeed = 0.0;
    double delay = 0.0;
    double offset = 0.0;
    std::array<double, 3> origin = {};
    std::array<double, 3> originRotation = {};
    bool hasOrigin = false;
    bool originFromMesh = false;
    std::vector<ModelAnimationOrigin> originOperations;
    std::array<double, 9> meshRotation = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    bool hasMeshRotation = false;
    std::array<double, 16> meshTransform = {1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                                            0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    bool hasMeshTransform = false;
};

struct ModelInteriorLight {
    std::string controller;
    double intensity = 0.0;
    std::array<double, 3> color = {};
    std::array<double, 3> position = {};
};

struct ModelEnhancedLight {
    bool enhanced = false;
    std::optional<std::size_t> meshPartIndex;
    std::string controller;
    std::vector<double> parameters;
    std::string textureName;
};

struct ModelSpotlight {
    std::array<double, 12> parameters = {};
};

struct ModelSmoke {
    std::array<std::string, 19> fields = {};
};

struct ModelCollisionMesh {
    std::filesystem::path sourcePath;
    std::filesystem::path resolvedPath;
    std::string bundleEntry;
    std::size_t partIndex = 0;
    bool hasPart = false;
};

struct ModelAttachmentPoint {
    std::string name;
    std::array<double, 3> translation = {};
    std::array<double, 3> rotationDegrees = {};
    bool hasTranslation = false;
    bool hasRotation = false;
};

struct SceneryPoleCrashConfiguration {
    double resistanceRadiansPerTonneMeterPerSecond = 0.0;
    double breakAngleRadians = 0.0;
};

struct ModelDisplayBounds {
    std::array<double, 6> minimumAndMaximum = {};
    std::optional<std::string> viewContextFlag;
};

struct ModelTerrainMapping {
    std::size_t sourceLine = 0;
    std::vector<std::string> payload;
};

struct ModelTextureChangeRecord {
    std::string keyword;
    std::size_t sourceLine = 0;
    std::vector<std::string> payload;
};

struct ModelCtcTemplate {
    std::string name;
    std::string texturePath;
    int index = 0;
};

struct ModelCtcTexture {
    std::string slot;
    std::string textureName;
};

struct ModelBoneBinding {
    std::string name;
    int index = 0;
};

struct ModelPart {
    std::filesystem::path objPath;
    std::string bundleEntry;
    std::filesystem::path sourceMeshPath;
    std::string textureName;
    std::array<double, 3> color = {1.0, 1.0, 1.0};
    int viewpoint = 0;
    int renderType = 2;
    bool hasRenderType = false;
    bool fixed = false;
    bool isShadow = false;
    bool castsShadow = false;
    bool noCollision = false;
    bool smoothSkin = false;
    std::vector<ModelBoneBinding> boneBindings;
    std::string meshIdentifier;
    std::string animationParent;
    std::string mouseEvent;
    std::string visibleVariable;
    int visibleValue = 0;
    std::array<int, 4> interiorLightIndexes = {-1, -1, -1, -1};
    std::vector<std::size_t> enhancedLightIndexes;
    std::unordered_map<std::string, ModelMaterialState> materialStates;
    std::vector<ModelMaterialState> materialStatesInOrder;
    int lodIndex = -1;
    std::vector<ModelAnimation> animations;
    ModelWheelAnimation wheelAnimation;
};
// Explicit scenery model-part render categories override the SCO-level default.
inline int resolveSceneryRenderType(const ModelPart& part, int objectRenderType) {
    return part.hasRenderType ? part.renderType : objectRenderType;
}

inline bool modelPartInheritsAnimationParent(bool fixed, const std::string& animationParent) {
    return !fixed && !animationParent.empty();
}

struct ModelMeshDiagnosticContext {
    std::size_t diagnosticIndex = 0;
    int lodIndex = -1;
};

struct ModelConfig {
    std::vector<ModelPart> parts;
    std::vector<ModelInteriorLight> interiorLights;
    std::vector<ModelEnhancedLight> enhancedLights;
    std::vector<ModelSpotlight> spotlights;
    std::vector<ModelSmoke> smokes;
    std::vector<ModelCtcTemplate> ctcTemplates;
    std::vector<ModelCtcTexture> ctcTextures;
    std::vector<ModelScriptTexture> scriptTextures;
    std::vector<ModelTextTexture> textTextures;
    std::vector<ModelCollisionMesh> collisionMeshes;
    std::vector<ModelAttachmentPoint> attachmentPoints;
    std::optional<SceneryPoleCrashConfiguration> poleCrash;
    bool hasBoundingBox = false;
    // OMSI model bounds: size X/Y/Z followed by center X/Y/Z.
    std::array<double, 6> boundingBox = {};
    std::optional<double> detailFactor;
    std::optional<double> textureDetailFactor;
    std::vector<ModelTerrainMapping> terrainMappings;
    std::vector<ModelTextureChangeRecord> textureChangeRecords;
    std::vector<ModelDisplayBounds> vfdDisplayBounds;
    std::vector<double> lodThresholds;
    bool absoluteHeight = false;
    bool helpArrow = false;
    ConfigurationDiagnostics diagnostics;
    std::vector<ModelMeshDiagnosticContext> meshDiagnosticContexts;
};
