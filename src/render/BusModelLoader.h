#pragma once

#include "config/ConfigurationTypes.h"
#include "config/ModelConfigTypes.h"

#include <array>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace openbus::scripting {
class Vehicle;
}

namespace openbus::rendering {

struct WheelAnimation {
    std::string rotationVariable;
    double rotationScale = 0.0;
    std::string suspensionVariable;
    double suspensionScale = 0.0;
    std::string steeringVariable;
    double steeringScale = 0.0;
    std::array<double, 3> origin = {};
    bool hasOrigin = false;
};

using BusModelMaterialState = ModelMaterialState;

struct BusModelPart {
    std::filesystem::path objPath;
    std::string bundleEntry;
    std::filesystem::path texturePath;
    std::string textureName;
    std::array<double, 3> color = {1.0, 1.0, 1.0};
    int viewpoint = 0;
    int renderType = 2;
    bool fixed = false;
    bool isShadow = false;
    bool castsShadow = false;
    bool noCollision = false;
    std::string visibleVariable;
    int visibleValue = 0;
    std::array<int, 4> interiorLightIndexes = {-1, -1, -1, -1};
    std::vector<std::size_t> enhancedLightIndexes;
    std::string meshIdentifier;
    std::string animationParent;
    std::string mouseEvent;
    std::unordered_map<std::string, BusModelMaterialState> materialStates;
    std::vector<BusModelMaterialState> materialStatesInOrder;
    std::vector<ModelAnimation> animations;
    int lodIndex = -1;
    WheelAnimation wheelAnimation;
};

struct BusModelLoadResult {
    std::vector<BusModelPart> parts;
    std::vector<ModelInteriorLight> interiorLights;
    std::vector<ModelEnhancedLight> enhancedLights;
    std::vector<ModelSpotlight> spotlights;
    std::vector<ModelCtcTemplate> ctcTemplates;
    std::vector<ModelCtcTexture> ctcTextures;
    std::vector<ModelScriptTexture> scriptTextures;
    std::vector<ModelTextTexture> textTextures;
    std::vector<ModelCollisionMesh> collisionMeshes;
    bool hasBoundingBox = false;
    std::array<double, 6> boundingBox = {};
    std::vector<double> lodThresholds;
    std::optional<double> detailFactor;
    std::optional<double> textureDetailFactor;
    ConfigurationDiagnostics diagnostics;
};

BusModelLoadResult loadBusModel(const std::filesystem::path& configPath,
                                const std::filesystem::path& modelRoot,
                                openbus::scripting::Vehicle& variables);
BusModelLoadResult loadVehicleModel(const std::filesystem::path& configPath,
                                    const std::filesystem::path& modelRoot,
                                    openbus::scripting::Vehicle& variables);

} // namespace openbus::rendering
