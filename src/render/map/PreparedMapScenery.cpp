#include "render/map/PreparedMapScenery.h"

#include "assets/O3DLoader.h"
#include "assets/XLoader.h"
#include "config/ConfigurationParser.h"
#include "config/ModelConfigLoader.h"
#include "config/TextureSurfaceConfigLoader.h"
#include "core/AssetPath.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "map/geometry/MapSceneryGeometry.h"
#include "map/materials/SceneryMaterialBinding.h"
#include "render/MaterialConstants.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace openbus::rendering {
namespace {

double vertexBoundingRadius(const std::vector<ModelVertex>& vertices) {
    double radiusSquared = 0.0;
    for (const ModelVertex& vertex : vertices) {
        const double x = vertex.x;
        const double y = vertex.y;
        const double z = vertex.z;
        radiusSquared = std::max(radiusSquared, x * x + y * y + z * z);
    }
    return std::sqrt(radiusSquared);
}

std::vector<ModelVertex> makeTreePreview(double height, double width) {
    // OMSI's SCO supplies a texture and height/ratio ranges; this preview uses
    // crossed cutout planes because its editor-only helper mesh is often .x.
    const float halfWidth = static_cast<float>(width * 0.5);
    const float top = static_cast<float>(height);
    constexpr float low = 0.0F;
    constexpr float high = 1.0F;
    const auto vertex = [](float x, float y, float z, float u, float v) {
        return ModelVertex{x, y, z, u, v, 0.0F, 0.0F, 0.0F, 1.0F};
    };
    const ModelVertex xLow = vertex(-halfWidth, 0.0F, low, 0.0F, 0.0F);
    const ModelVertex xHigh = vertex(halfWidth, 0.0F, low, 1.0F, 0.0F);
    const ModelVertex xTopHigh = vertex(halfWidth, 0.0F, top, 1.0F, high);
    const ModelVertex xTopLow = vertex(-halfWidth, 0.0F, top, 0.0F, high);
    const ModelVertex yLow = vertex(0.0F, -halfWidth, low, 0.0F, 0.0F);
    const ModelVertex yHigh = vertex(0.0F, halfWidth, low, 1.0F, 0.0F);
    const ModelVertex yTopHigh = vertex(0.0F, halfWidth, top, 1.0F, high);
    const ModelVertex yTopLow = vertex(0.0F, -halfWidth, top, 0.0F, high);
    return {xLow, xHigh, xTopHigh, xLow, xTopHigh, xTopLow,
            yLow, yHigh, yTopHigh, yLow, yTopHigh, yTopLow};
}

using LightVector = std::array<double, 3>;

// ModelConfigLoader removes the controller string from [light_enh_2]'s 23 fields.
constexpr std::size_t enhancedLightPositionIndex = 0;
constexpr std::size_t enhancedLightDirectionIndex = 3;
constexpr std::size_t enhancedLightUpIndex = 6;
constexpr std::size_t enhancedLightOmnidirectionalIndex = 9;
constexpr std::size_t enhancedLightRotationIndex = 10;
constexpr std::size_t enhancedLightColorIndex = 11;
constexpr std::size_t enhancedLightSizeIndex = 14;
constexpr std::size_t enhancedLightFactorIndex = 17;
constexpr std::size_t enhancedLightOffsetIndex = 18;
constexpr std::size_t enhancedLightParameterCount = 22;
constexpr std::size_t enhancedLightDiskSegments = 24;
constexpr double pi = 3.14159265358979323846;

LightVector toMapLightVector(double x, double y, double z) {
    // Match the OMSI-to-OpenBus axis conversion used for vehicle light positions.
    return {y, -x, z};
}

LightVector cross(const LightVector& left, const LightVector& right) {
    return {left[1] * right[2] - left[2] * right[1], left[2] * right[0] - left[0] * right[2],
            left[0] * right[1] - left[1] * right[0]};
}

LightVector add(const LightVector& left, const LightVector& right) {
    return {left[0] + right[0], left[1] + right[1], left[2] + right[2]};
}

LightVector scale(const LightVector& value, double amount) {
    return {value[0] * amount, value[1] * amount, value[2] * amount};
}

bool normalize(LightVector& value) {
    const double length = std::hypot(value[0], value[1], value[2]);
    if (!std::isfinite(length) || length <= 1.0e-10) {
        return false;
    }
    value = scale(value, 1.0 / length);
    return true;
}

ModelVertex makeLightVertex(const LightVector& position, double u, double v,
                            const LightVector& normal) {
    return {static_cast<float>(position[0]), static_cast<float>(position[1]),
            static_cast<float>(position[2]), static_cast<float>(u),
            static_cast<float>(v),           0.0F,
            static_cast<float>(normal[0]),   static_cast<float>(normal[1]),
            static_cast<float>(normal[2])};
}

void appendLightDisk(std::vector<ModelVertex>& vertices, const LightVector& center,
                     const LightVector& normal, LightVector preferredUp, double radius) {
    LightVector right = cross(preferredUp, normal);
    if (!normalize(right)) {
        preferredUp =
            std::abs(normal[2]) < 0.9 ? LightVector{0.0, 0.0, 1.0} : LightVector{0.0, 1.0, 0.0};
        right = cross(preferredUp, normal);
        static_cast<void>(normalize(right));
    }
    LightVector up = cross(normal, right);
    static_cast<void>(normalize(up));

    for (std::size_t index = 0; index < enhancedLightDiskSegments; ++index) {
        const double startAngle =
            2.0 * pi * static_cast<double>(index) / static_cast<double>(enhancedLightDiskSegments);
        const double endAngle = 2.0 * pi * static_cast<double>(index + 1U) /
                                static_cast<double>(enhancedLightDiskSegments);
        const double startU = 0.5 + 0.5 * std::cos(startAngle);
        const double startV = 0.5 - 0.5 * std::sin(startAngle);
        const double endU = 0.5 + 0.5 * std::cos(endAngle);
        const double endV = 0.5 - 0.5 * std::sin(endAngle);
        const LightVector startPosition =
            add(center, add(scale(right, radius * std::cos(startAngle)),
                            scale(up, radius * std::sin(startAngle))));
        const LightVector endPosition = add(center, add(scale(right, radius * std::cos(endAngle)),
                                                        scale(up, radius * std::sin(endAngle))));
        vertices.push_back(makeLightVertex(center, 0.5, 0.5, normal));
        vertices.push_back(makeLightVertex(startPosition, startU, startV, normal));
        vertices.push_back(makeLightVertex(endPosition, endU, endV, normal));
    }
}

std::vector<ModelVertex> makeEnhancedLightVertices(const ModelEnhancedLight& light) {
    const std::vector<double>& parameters = light.parameters;
    if (!light.enhanced || parameters.size() < enhancedLightParameterCount ||
        !std::all_of(parameters.begin(), parameters.begin() + enhancedLightParameterCount,
                     [](double value) { return std::isfinite(value); })) {
        return {};
    }

    const double size = parameters[enhancedLightSizeIndex];
    const double factor = parameters[enhancedLightFactorIndex];
    if (size <= 0.0 || factor < 0.0) {
        return {};
    }
    const double roundedRotation = std::round(parameters[enhancedLightRotationIndex]);
    if (std::abs(parameters[enhancedLightRotationIndex] - roundedRotation) > 1.0e-6 ||
        roundedRotation < 0.0 || roundedRotation > 2.0) {
        return {};
    }

    LightVector center = toMapLightVector(parameters[enhancedLightPositionIndex],
                                          parameters[enhancedLightPositionIndex + 1U],
                                          parameters[enhancedLightPositionIndex + 2U]);
    LightVector direction = toMapLightVector(parameters[enhancedLightDirectionIndex],
                                             parameters[enhancedLightDirectionIndex + 1U],
                                             parameters[enhancedLightDirectionIndex + 2U]);
    LightVector up =
        toMapLightVector(parameters[enhancedLightUpIndex], parameters[enhancedLightUpIndex + 1U],
                         parameters[enhancedLightUpIndex + 2U]);
    const bool omnidirectional = parameters[enhancedLightOmnidirectionalIndex] >= 0.5;
    const int rotation = static_cast<int>(roundedRotation);
    if (!normalize(direction) && !omnidirectional) {
        return {};
    }
    if (!normalize(up)) {
        up = {0.0, 0.0, 1.0};
    }
    if (!omnidirectional) {
        center = add(center, scale(direction, parameters[enhancedLightOffsetIndex]));
    }

    const double radius = size * 0.5;
    const double maximumFloat = std::numeric_limits<float>::max();
    if (!std::isfinite(radius) ||
        std::any_of(center.begin(), center.end(), [radius, maximumFloat](double value) {
            return !std::isfinite(value) || std::abs(value) > maximumFloat - radius;
        })) {
        return {};
    }

    std::vector<ModelVertex> vertices;
    if (omnidirectional || rotation == 2) {
        // Crossed planes approximate effects that can rotate freely toward the camera.
        appendLightDisk(vertices, center, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, radius);
        appendLightDisk(vertices, center, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, radius);
        appendLightDisk(vertices, center, {0.0, 0.0, 1.0}, {0.0, 1.0, 0.0}, radius);
    } else if (rotation == 1) {
        LightVector reference =
            std::abs(up[0]) < 0.9 ? LightVector{1.0, 0.0, 0.0} : LightVector{0.0, 1.0, 0.0};
        LightVector firstNormal = cross(up, reference);
        if (!normalize(firstNormal)) {
            return {};
        }
        LightVector secondNormal = cross(up, firstNormal);
        if (!normalize(secondNormal)) {
            return {};
        }
        appendLightDisk(vertices, center, firstNormal, up, radius);
        appendLightDisk(vertices, center, secondNormal, up, radius);
    } else {
        appendLightDisk(vertices, center, direction, up, radius);
    }
    return vertices;
}

Image makeDefaultEnhancedLightTexture() {
    constexpr int textureSize = 64;
    Image image;
    image.width = textureSize;
    image.height = textureSize;
    image.rgba.resize(static_cast<std::size_t>(textureSize * textureSize * 4));
    for (int y = 0; y < textureSize; ++y) {
        for (int x = 0; x < textureSize; ++x) {
            const double u = (static_cast<double>(x) + 0.5) / textureSize * 2.0 - 1.0;
            const double v = (static_cast<double>(y) + 0.5) / textureSize * 2.0 - 1.0;
            const double distance = std::hypot(u, v);
            const double fade = std::clamp((1.0 - distance) / 0.42, 0.0, 1.0);
            const double alpha = fade * fade * (3.0 - 2.0 * fade);
            const std::size_t offset = static_cast<std::size_t>((y * textureSize + x) * 4);
            image.rgba[offset] = 255;
            image.rgba[offset + 1U] = 255;
            image.rgba[offset + 2U] = 255;
            image.rgba[offset + 3U] = static_cast<std::uint8_t>(std::lround(alpha * 255.0));
        }
    }
    return image;
}

PreparedSceneryMesh prepareSceneryMesh(const std::filesystem::path& meshPath);

} // namespace

PreparedSceneryAsset prepareSceneryAsset(const std::filesystem::path& configPath,
                                         const std::filesystem::path& omsiRootPath,
                                         SharedMapTextureImages& textureImages, bool decodeImages,
                                         bool prepareRenderAssets) {
    PreparedSceneryAsset prepared;
    prepared.objectConfiguration = loadSceneryObjectFile(configPath);
    prepared.modelConfigPath = resolveSceneryObjectModelConfigPath(prepared.objectConfiguration);
    prepared.usesExternalModelConfig = !prepared.objectConfiguration.modelPath.empty();
    prepared.externalModelConfigPath = prepared.modelConfigPath;
    if (prepared.usesExternalModelConfig &&
        !std::filesystem::is_regular_file(prepared.modelConfigPath)) {
        prepared.externalModelConfigMissing = true;
        prepared.modelConfigPath = configPath;
        prepared.usesExternalModelConfig = false;
    }
    prepared.modelRoot = prepared.usesExternalModelConfig ? prepared.modelConfigPath.parent_path()
                                                          : configPath.parent_path() / "model";
    if (!prepared.objectConfiguration.onlyEditor || !prepared.objectConfiguration.trees.empty()) {
        if (prepared.objectConfiguration.trees.empty()) {
            prepared.modelConfiguration =
                loadModelConfig(prepared.modelConfigPath, prepared.modelRoot,
                                ModelConfigKind::SceneryObject, prepared.variables);
            prepared.hasModelConfiguration = true;
            if (!prepared.objectConfiguration.poleCrash.has_value() &&
                prepared.modelConfiguration.poleCrash.has_value()) {
                prepared.objectConfiguration.poleCrash = prepared.modelConfiguration.poleCrash;
            }
            if (prepareRenderAssets) {
                for (const ModelPart& part : prepared.modelConfiguration.parts) {
                    if (part.objPath.empty()) {
                        continue;
                    }
                    std::string extension = part.objPath.extension().string();
                    std::transform(
                        extension.begin(), extension.end(), extension.begin(),
                        [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
                    if (extension == ".o3d" || extension == ".x") {
                        const std::string meshKey =
                            openbus::pathToUtf8(part.objPath.lexically_normal());
                        if (!prepared.meshes.contains(meshKey)) {
                            PreparedSceneryMesh mesh;
                            try {
                                mesh = prepareSceneryMesh(part.objPath);
                            } catch (...) {
                                mesh.preparationError = std::current_exception();
                            }
                            prepared.meshes.emplace(meshKey, std::move(mesh));
                        }
                    }
                }
            }
        }
    }
    if (!prepareRenderAssets) {
        return prepared;
    }
    const auto decodeTexture = [&](const std::string& textureName) {
        if (textureName.empty()) {
            return;
        }
        ++prepared.textureLookups;
        if (prepared.resolvedTexturePaths.contains(textureName)) {
            return;
        }
        ++prepared.textureResolutions;
        const std::filesystem::path texturePath = openbus::assets::findSceneryTexture(
            configPath.parent_path(), prepared.modelRoot, omsiRootPath, textureName);
        if (texturePath.empty()) {
            prepared.resolvedTexturePaths.try_emplace(textureName, texturePath);
            return;
        }
        prepared.resolvedTexturePaths.try_emplace(textureName, texturePath);
        if (!decodeImages) {
            return;
        }
        const std::string key = openbus::pathToUtf8(texturePath.lexically_normal());
        if (prepared.decodedTextures.contains(key)) {
            return;
        }
        auto image = textureImages.getOrDecode(key, texturePath, [&texturePath] {
            textureLog.Trace("Reading scenery image: " + openbus::pathToUtf8(texturePath));
            auto decoded = std::make_shared<Image>();
            if (!TextureLoader::readImage(texturePath, *decoded)) {
                throw std::runtime_error("Could not decode scenery texture: " +
                                         openbus::pathToUtf8(texturePath));
            }
            return decoded;
        });
        prepared.decodedTextures.emplace(key, std::move(image));
    };
    const auto decodeOptionalTexture = [&](const std::string& textureName) {
        if (prepared.auxiliaryTexturePreparationErrors.contains(textureName)) {
            return;
        }
        try {
            decodeTexture(textureName);
        } catch (const std::runtime_error& error) {
            prepared.auxiliaryTexturePreparationErrors.try_emplace(textureName, error.what());
        }
    };
    for (const SceneryTreeDefinition& tree : prepared.objectConfiguration.trees) {
        decodeTexture(tree.texturePath);
    }
    for (const auto& [meshKey, mesh] : prepared.meshes) {
        static_cast<void>(meshKey);
        if (!mesh.parsed) {
            continue;
        }
        for (const auto& [materialName, material] : mesh.parsed->materials) {
            static_cast<void>(materialName);
            decodeTexture(material.textureName);
        }
    }
    for (const ModelPart& part : prepared.modelConfiguration.parts) {
        for (const ModelMaterialState& state : part.materialStatesInOrder) {
            decodeTexture(state.textureName);
            decodeTexture(state.transmapTextureName);
            decodeOptionalTexture(state.lightmapTextureName);
            decodeOptionalTexture(state.nightmapTextureName);
            for (const auto& change : state.textureChanges) {
                for (const auto& item : change.items) {
                    if (item) {
                        decodeOptionalTexture(item->lightmapTextureName);
                        decodeOptionalTexture(item->nightmapTextureName);
                    }
                }
            }
            decodeOptionalTexture(state.bumpmapTextureName);
            if (state.environmentStrength > 0.0) {
                decodeOptionalTexture(state.environmentTextureName);
            }
            decodeOptionalTexture(state.environmentMaskTextureName);
            decodeTexture(state.freeTextureName);
        }
    }
    for (const ModelEnhancedLight& light : prepared.modelConfiguration.enhancedLights) {
        if (light.enhanced && !light.textureName.empty()) {
            decodeOptionalTexture(light.textureName);
        }
    }
    const auto resolvedTexture = [&prepared](const std::string& textureName) {
        if (textureName.empty()) {
            return std::filesystem::path{};
        }
        const auto texture = prepared.resolvedTexturePaths.find(textureName);
        if (texture == prepared.resolvedTexturePaths.end()) {
            throw std::logic_error("Scenery texture path was not prepared: " + textureName);
        }
        return texture->second;
    };
    std::unordered_map<std::string, std::optional<int>> textureNightMapModes;
    const auto nightMapModeForTexture = [&](const std::filesystem::path& texturePath) {
        if (texturePath.empty()) {
            return prepared.objectConfiguration.nightMapMode;
        }
        const std::string key = openbus::pathToUtf8(texturePath.lexically_normal());
        const auto cached = textureNightMapModes.find(key);
        if (cached != textureNightMapModes.end()) {
            return cached->second ? cached->second : prepared.objectConfiguration.nightMapMode;
        }
        const openbus::config::TextureSurfaceConfiguration configuration =
            openbus::config::loadTextureSurfaceConfiguration(texturePath);
        for (const ConfigurationDiagnostic& diagnostic : configuration.diagnostics.entries) {
            gameLog.Log(diagnostic.severity == ConfigurationDiagnostic::Severity::Error
                            ? LogLevel::Error
                            : LogLevel::Info,
                        "Scenery texture surface " + key + ":" + std::to_string(diagnostic.line) +
                            ": " + diagnostic.message);
        }
        const std::optional<int> mode =
            configuration.diagnostics.hasErrors() ? std::nullopt : configuration.nightMapMode;
        textureNightMapModes.emplace(key, mode);
        return mode ? mode : prepared.objectConfiguration.nightMapMode;
    };
    const auto preparedAuxTexture = [&](const std::string& textureName) {
        PreparedSceneryAuxTexture result;
        result.name = textureName;
        const auto error = prepared.auxiliaryTexturePreparationErrors.find(textureName);
        if (error != prepared.auxiliaryTexturePreparationErrors.end()) {
            result.preparationError = error->second;
        } else {
            result.path = resolvedTexture(textureName);
        }
        return result;
    };
    for (const SceneryTreeDefinition& tree : prepared.objectConfiguration.trees) {
        const std::filesystem::path texturePath = resolvedTexture(tree.texturePath);
        if (texturePath.empty()) {
            PreparedSceneryTreeBatch batch;
            batch.textureName = tree.texturePath;
            prepared.treeBatches.push_back(std::move(batch));
            continue;
        }
        const double height = (tree.minimumHeight + tree.maximumHeight) * 0.5;
        const double ratio = (tree.minimumRatio + tree.maximumRatio) * 0.5;
        PreparedSceneryTreeBatch batch;
        batch.vertices = makeTreePreview(height, height * 0.55 * ratio);
        batch.textureName = tree.texturePath;
        batch.texturePath = texturePath;
        batch.seasonTexturePaths = textureImages.seasonalPaths(texturePath);
        batch.batch.vertexCount = batch.vertices.size();
        batch.batch.boundingRadius = vertexBoundingRadius(batch.vertices);
        batch.batch.renderType = prepared.objectConfiguration.renderType;
        batch.batch.detailFactor = prepared.modelConfiguration.detailFactor.value_or(1.0);
        batch.batch.nightMapMode = nightMapModeForTexture(texturePath);
        batch.batch.material.textured = true;
        batch.batch.material.flipTextureY = true;
        batch.batch.alphaMode = 1;
        prepared.treeBatches.push_back(std::move(batch));
    }
    for (const ModelPart& part : prepared.modelConfiguration.parts) {
        if (part.objPath.empty()) {
            continue;
        }
        std::string meshExtension = part.objPath.extension().string();
        std::transform(meshExtension.begin(), meshExtension.end(), meshExtension.begin(),
                       [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
        if (meshExtension != ".o3d" && meshExtension != ".x") {
            continue;
        }
        const std::string meshKey = openbus::pathToUtf8(part.objPath.lexically_normal());
        const auto preparedMesh = prepared.meshes.find(meshKey);
        if (preparedMesh == prepared.meshes.end() || !preparedMesh->second.parsed ||
            preparedMesh->second.preparationError) {
            continue;
        }
        const PreparedSceneryMesh& mesh = preparedMesh->second;
        const ParsedObj& parsed = *mesh.parsed;
        const auto statesByMaterial = openbus::map::resolveSceneryMaterialStates(parsed, part);
        const bool partUsesTextTexture =
            std::any_of(statesByMaterial.begin(), statesByMaterial.end(), [](const auto& entry) {
                return entry.second != nullptr && entry.second->textTextureIndex >= 0;
            });
        for (const auto& [materialIndex, vertices] : mesh.verticesByMaterial) {
            if (vertices.empty()) {
                continue;
            }
            const auto sourceMaterial =
                parsed.materials.find("matl_" + std::to_string(materialIndex));
            const auto stateFound = statesByMaterial.find(materialIndex);
            const ModelMaterialState* state =
                stateFound == statesByMaterial.end() ? nullptr : stateFound->second;
            std::string textureName = sourceMaterial == parsed.materials.end()
                                          ? std::string{}
                                          : sourceMaterial->second.textureName;
            std::array<double, 3> color = sourceMaterial == parsed.materials.end()
                                              ? std::array<double, 3>{1.0, 1.0, 1.0}
                                              : sourceMaterial->second.color;
            if (state != nullptr && !state->textureName.empty()) {
                textureName = state->textureName;
                const std::string stateTexture =
                    openbus::map::sceneryTextureBasename(state->textureName);
                const auto materialForTexture = std::find_if(
                    parsed.materials.begin(), parsed.materials.end(), [&](const auto& entry) {
                        return openbus::map::sceneryTextureBasename(entry.second.textureName) ==
                               stateTexture;
                    });
                if (materialForTexture != parsed.materials.end()) {
                    color = materialForTexture->second.color;
                }
            }
            PreparedSceneryBatch preparedBatch;
            preparedBatch.meshKey = meshKey;
            preparedBatch.materialIndex = materialIndex;
            preparedBatch.batch.detailFactor =
                prepared.modelConfiguration.detailFactor.value_or(1.0);
            preparedBatch.textureName = textureName;
            preparedBatch.texturePath = resolvedTexture(textureName);
            preparedBatch.seasonTexturePaths =
                textureImages.seasonalPaths(preparedBatch.texturePath);
            if (state != nullptr) {
                preparedBatch.transmapTextureName = state->transmapTextureName;
                preparedBatch.transmapTexturePath = resolvedTexture(state->transmapTextureName);
                preparedBatch.lightmap = preparedAuxTexture(state->lightmapTextureName);
                preparedBatch.nightmap = preparedAuxTexture(state->nightmapTextureName);
                for (const auto& change : state->textureChanges) {
                    for (const auto& item : change.items) {
                        if (item) {
                            if (!item->lightmapTextureName.empty()) {
                                preparedBatch.itemLightmaps.push_back(
                                    preparedAuxTexture(item->lightmapTextureName));
                            }
                            if (!item->nightmapTextureName.empty()) {
                                preparedBatch.itemNightmaps.push_back(
                                    preparedAuxTexture(item->nightmapTextureName));
                            }
                        }
                    }
                }
                preparedBatch.bumpmap = preparedAuxTexture(state->bumpmapTextureName);
                if (state->environmentStrength > 0.0) {
                    preparedBatch.environment = preparedAuxTexture(state->environmentTextureName);
                }
                preparedBatch.environmentMask =
                    preparedAuxTexture(state->environmentMaskTextureName);
                preparedBatch.freeTextureName = state->freeTextureName;
                preparedBatch.freeTexturePath = resolvedTexture(state->freeTextureName);
                preparedBatch.hasMaterialState = true;
                preparedBatch.stateAlphaMode = state->alphaMode;
            }
            openbus::map::MapSceneryBatch& batch = preparedBatch.batch;
            batch.material.weatherLitDynamicTexture = true;
            batch.material.whiteAmbient = !part.isShadow;
            // Textured signs can split their face and lettering across materials.
            batch.cullBackFaces = parsed.backFaceCulling || partUsesTextTexture;
            batch.vertexCount = vertices.size();
            batch.boundingRadius = vertexBoundingRadius(vertices);
            batch.nightMapMode = nightMapModeForTexture(preparedBatch.texturePath);
            batch.castsShadow = part.castsShadow;
            batch.sceneryLodIndex =
                part.lodIndex < 0 ? 0U : static_cast<std::size_t>(part.lodIndex);
            if (sourceMaterial != parsed.materials.end()) {
                for (std::size_t index = 0; index < 3; ++index) {
                    batch.material.specularColor[index] =
                        static_cast<float>(sourceMaterial->second.specular[index]);
                    batch.material.emissionColor[index] =
                        static_cast<float>(sourceMaterial->second.emission[index]);
                }
                batch.material.specularPower =
                    static_cast<float>(sourceMaterial->second.specularPower);
                batch.alpha = std::clamp(sourceMaterial->second.alpha, 0.0, 1.0);
            }
            batch.color = color;
            batch.renderType =
                resolveSceneryRenderType(part, prepared.objectConfiguration.renderType);
            batch.visibilityVariable = part.visibleVariable;
            batch.visibilityValue = part.visibleValue;
            batch.mouseEvent = part.mouseEvent;
            if (state != nullptr) {
                batch.scriptTextureIndex = state->scriptTextureIndex;
                batch.textTextureIndex = state->textTextureIndex;
                batch.freeTextureName = state->freeTextureName;
                batch.freeTextureVariable = state->freeTextureVariable;
                batch.texcoordTransXVariable = state->texcoordTransXVariable;
                batch.texcoordTransYVariable = state->texcoordTransYVariable;
                batch.lightmapStrengthVariable = state->lightmapStrengthVariable;
                batch.alphaScaleVariable = state->alphaScaleVariable;
                if (!preparedBatch.itemLightmaps.empty() || !preparedBatch.itemNightmaps.empty()) {
                    batch.auxiliaryMaterialSelection = *state;
                }
                batch.material.lightmapStrength =
                    state->lightmapStrengthVariable.empty() ? 1.0F : 0.0F;
                batch.material.bumpmapStrength =
                    static_cast<float>(std::clamp(state->bumpmapStrength, 0.0, 1.0));
                batch.material.environmentStrength = static_cast<float>(
                    std::clamp(state->environmentStrength * ENVIRONMENT_MAP_OPACITY, 0.0, 1.0));
                batch.textureObjectRoot = configPath.parent_path();
                batch.textureModelRoot = prepared.modelRoot;
                batch.material.addressU = state->textureAddressS;
                batch.material.addressV = state->textureAddressT;
                batch.alphaMode = state->alphaMode;
                batch.noZwrite = state->noZwrite;
                batch.noZcheck = state->noZcheck;
            }
            if (batch.alphaMode == 1 && batch.alpha == 0.0) {
                batch.alpha = 1.0;
            }
            if (batch.alphaMode == 0 && batch.alpha < 1.0 - 1.0e-6) {
                batch.alphaMode = 2;
            }
            prepared.batches.push_back(std::move(preparedBatch));
        }
    }

    std::filesystem::path generatedLightTexturePath;
    std::shared_ptr<Image> generatedLightTexture;
    for (std::size_t lightIndex = 0; lightIndex < prepared.modelConfiguration.enhancedLights.size();
         ++lightIndex) {
        const ModelEnhancedLight& light = prepared.modelConfiguration.enhancedLights[lightIndex];
        if (!light.enhanced) {
            continue;
        }
        std::vector<ModelVertex> vertices = makeEnhancedLightVertices(light);
        if (vertices.empty()) {
            gameLog.Warning("Skipping invalid scenery [light_enh_2] record " +
                            std::to_string(lightIndex) + " in " + openbus::pathToUtf8(configPath));
            continue;
        }

        PreparedSceneryBatch preparedBatch;
        preparedBatch.meshKey = "__openbus_light_effect_" + std::to_string(lightIndex);
        preparedBatch.materialIndex = 0;
        preparedBatch.batch.vertexCount = vertices.size();
        preparedBatch.batch.boundingRadius = vertexBoundingRadius(vertices);
        preparedBatch.batch.alphaMode = 2;
        preparedBatch.batch.noZwrite = true;
        preparedBatch.batch.alphaScaleVariable = light.controller;
        preparedBatch.batch.textureObjectRoot = configPath.parent_path();
        preparedBatch.batch.textureModelRoot = prepared.modelRoot;
        preparedBatch.batch.material.textured = true;
        preparedBatch.batch.material.textureAlphaOnly = true;
        preparedBatch.batch.material.whiteAmbient = true;
        preparedBatch.batch.material.emissionColor = {1.0F, 1.0F, 1.0F};
        const double factor = light.parameters[enhancedLightFactorIndex];
        for (std::size_t channel = 0; channel < 3; ++channel) {
            const double color =
                std::clamp(light.parameters[enhancedLightColorIndex + channel], 0.0, 255.0);
            preparedBatch.batch.color[channel] = color / 255.0 * factor;
        }

        const ModelPart* sourcePart =
            light.meshPartIndex && *light.meshPartIndex < prepared.modelConfiguration.parts.size()
                ? &prepared.modelConfiguration.parts[*light.meshPartIndex]
                : nullptr;
        preparedBatch.batch.renderType =
            sourcePart == nullptr
                ? prepared.objectConfiguration.renderType
                : resolveSceneryRenderType(*sourcePart, prepared.objectConfiguration.renderType);
        preparedBatch.batch.detailFactor = prepared.modelConfiguration.detailFactor.value_or(1.0);
        if (sourcePart != nullptr && sourcePart->lodIndex >= 0) {
            preparedBatch.batch.sceneryLodIndex = static_cast<std::size_t>(sourcePart->lodIndex);
        }

        if (light.controller.empty()) {
            preparedBatch.batch.alpha = 1.0;
        } else {
            double constantController = 0.0;
            if (openbus::config::parseDouble(light.controller, constantController)) {
                if (!std::isfinite(constantController)) {
                    gameLog.Warning(
                        "Skipping scenery [light_enh_2] record " + std::to_string(lightIndex) +
                        " with a non-finite controller in " + openbus::pathToUtf8(configPath));
                    continue;
                }
                preparedBatch.batch.alpha = std::clamp(constantController, 0.0, 1.0);
            } else {
                preparedBatch.batch.alphaScaleVariable = light.controller;
            }
        }

        if (light.textureName.empty()) {
            if (!generatedLightTexture) {
                const std::filesystem::path generatedRoot =
                    omsiRootPath.empty() ? configPath.parent_path() : omsiRootPath;
                generatedLightTexturePath =
                    generatedRoot / "__openbus_generated__" / "scenery-light-effect-radial.png";
                generatedLightTexture = std::make_shared<Image>(makeDefaultEnhancedLightTexture());
                const std::string key =
                    openbus::pathToUtf8(generatedLightTexturePath.lexically_normal());
                prepared.decodedTextures.insert_or_assign(key, generatedLightTexture);
            }
            preparedBatch.textureName = "generated scenery light effect";
            preparedBatch.texturePath = generatedLightTexturePath;
        } else {
            const auto textureError =
                prepared.auxiliaryTexturePreparationErrors.find(light.textureName);
            if (textureError != prepared.auxiliaryTexturePreparationErrors.end()) {
                gameLog.Warning("Skipping scenery [light_enh_2] record " +
                                std::to_string(lightIndex) + " in " +
                                openbus::pathToUtf8(configPath) + ": " + textureError->second);
                continue;
            }
            preparedBatch.textureName = light.textureName;
            preparedBatch.texturePath = resolvedTexture(light.textureName);
        }

        PreparedSceneryMesh lightMesh;
        lightMesh.parsed = std::make_shared<ParsedObj>();
        lightMesh.verticesByMaterial.emplace(0, std::move(vertices));
        prepared.meshes.emplace(preparedBatch.meshKey, std::move(lightMesh));
        prepared.batches.push_back(std::move(preparedBatch));
    }
    return prepared;
}

namespace {

PreparedSceneryMesh prepareSceneryMesh(const std::filesystem::path& meshPath) {
    PreparedSceneryMesh prepared;
    std::string extension = meshPath.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    prepared.parsed = extension == ".x" ? XLoader::parse(meshPath) : O3DLoader::parse(meshPath);
    if (!prepared.parsed) {
        return prepared;
    }
    auto geometry = openbus::map::prepareMapSceneryGeometry(*prepared.parsed);
    prepared.verticesByMaterial = std::move(geometry.verticesByMaterial);
    prepared.invalidPositionIndices = geometry.invalidPositionIndices;
    return prepared;
}

} // namespace

} // namespace openbus::rendering
