#include "render/diligent/DiligentVehicleAsset.h"

#include "render/diligent/DiligentTexture2D.h"
#include "render/diligent/DiligentTexture2DArray.h"
#include "render/diligent/DiligentRuntimeTexture2D.h"
#include "render/diligent/DiligentSceneLighting.h"
#include "render/diligent/DiligentVehiclePaletteFallback.h"
#include "render/math/MatrixMath.h"
#include "config/ModelConfigTypes.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"

#include <Graphics/GraphicsEngine/interface/TextureView.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <new>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <type_traits>
#include <utility>

namespace openbus::rendering {
namespace {

bool hasTextureSource(const DiligentVehicleTextureSource& source) {
    return std::visit(
        [](const auto& value) {
            using Value = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Value, std::monostate>) {
                return false;
            } else {
                return static_cast<bool>(value);
            }
        },
        source);
}

void bindAuxiliaryTextures(DiligentMaterialState& material,
                           const DiligentVehicleAuxiliaryTextures& textures) {
    if (material.lightMap == nullptr && textures.lightMap) {
        material.lightMap = &textures.lightMap->shaderResourceView();
    }
    if (material.nightMap == nullptr && textures.nightMap) {
        material.nightMap = &textures.nightMap->shaderResourceView();
    }
    if (material.transMap == nullptr && textures.transMap) {
        material.transMap = &textures.transMap->shaderResourceView();
    }
    if (material.detailMap == nullptr && textures.detailMap) {
        material.detailMap = &textures.detailMap->shaderResourceView();
    }
    if (material.freeMap == nullptr && textures.freeMap) {
        material.freeMap = &textures.freeMap->shaderResourceView();
    }
    if (material.textMap == nullptr && textures.textMap) {
        material.textMap = &textures.textMap->shaderResourceView();
    }
    if (material.environmentMap == nullptr && textures.environmentMap) {
        material.environmentMap = &textures.environmentMap->shaderResourceView();
    }
    if (material.environmentMaskMap == nullptr && textures.environmentMaskMap) {
        material.environmentMaskMap = &textures.environmentMaskMap->shaderResourceView();
    }
}

void unbindAuxiliaryTextures(DiligentMaterialState& material,
                             const DiligentVehicleAuxiliaryTextures& textures) {
    const auto clearIfBound = [](Diligent::ITextureView*& bound,
                                 const std::shared_ptr<DiligentTexture2D>& texture) {
        if (texture && bound == &texture->shaderResourceView()) {
            bound = nullptr;
        }
    };
    clearIfBound(material.lightMap, textures.lightMap);
    clearIfBound(material.nightMap, textures.nightMap);
    clearIfBound(material.transMap, textures.transMap);
    clearIfBound(material.detailMap, textures.detailMap);
    clearIfBound(material.freeMap, textures.freeMap);
    clearIfBound(material.textMap, textures.textMap);
    clearIfBound(material.environmentMap, textures.environmentMap);
    clearIfBound(material.environmentMaskMap, textures.environmentMaskMap);
}

} // namespace

DiligentVehicleGroupTransform DiligentVehicleGroupTransform::fromMotionHistory(
    std::size_t animationGroupIndex, const MotionDataFrame& frame, MotionHistory& history,
    MotionObjectKey objectKey, const Matrix4& currentModelView, bool geometryHistoryValid,
    double maximumTranslationDeltaMeters) {
    DiligentVehicleGroupTransform transform;
    transform.animationGroupIndex = animationGroupIndex;
    transform.modelView = currentModelView;
    transform.modelViewProjection = multiplyMatrix4(frame.currentProjection, currentModelView);
    const MotionTransform previous = history.previousModelView(
        currentModelView, objectKey, geometryHistoryValid, maximumTranslationDeltaMeters);
    transform.motion = DiligentMotionParameters::fromHistory(frame, previous);
    return transform;
}

DiligentVehicleGroupTransform DiligentVehicleGroupTransform::fromAnimationsAndHistory(
    std::size_t animationGroupIndex, const MotionDataFrame& frame, MotionHistory& history,
    MotionObjectKey objectKey, const Matrix4& parentModelView,
    std::span<const ModelAnimation> animations, std::span<const double> animationAmounts,
    bool geometryHistoryValid, double maximumTranslationDeltaMeters) {
    if (animations.size() != animationAmounts.size()) {
        throw std::invalid_argument(
            "Diligent vehicle animation definitions and values must have matching sizes");
    }
    ModelAnimationTransformBuilder animationTransform;
    for (std::size_t index = 0; index < animations.size(); ++index) {
        animationTransform.append(animations[index], animationAmounts[index]);
    }
    const Matrix4 currentModelView = multiplyMatrix4(parentModelView, animationTransform.matrix());
    return fromMotionHistory(animationGroupIndex, frame, history, objectKey, currentModelView,
                             geometryHistoryValid, maximumTranslationDeltaMeters);
}

std::vector<DiligentVehicleGroupTransform>
buildDiligentVehicleGroupTransforms(std::span<const DiligentVehicleAnimationGroupInput> groups,
                                    const MotionDataFrame& frame, MotionHistory& history,
                                    std::uint64_t vehicleObjectId, const Matrix4& parentModelView,
                                    double maximumTranslationDeltaMeters) {
    if (vehicleObjectId == 0) {
        throw std::invalid_argument("Diligent vehicle motion requires a stable object identifier");
    }

    std::unordered_map<std::size_t, std::size_t> groupPositions;
    groupPositions.reserve(groups.size());
    for (std::size_t index = 0; index < groups.size(); ++index) {
        if (!groupPositions.emplace(groups[index].animationGroupIndex, index).second) {
            throw std::invalid_argument(
                "Diligent vehicle animation group identifiers must be unique");
        }
        if (groups[index].animations.size() != groups[index].animationAmounts.size()) {
            throw std::invalid_argument(
                "Diligent vehicle animation definitions and values must have matching sizes");
        }
    }

    std::vector<Matrix4> modelViews(groups.size());
    std::vector<bool> effectiveHistoryValidity(groups.size(), false);
    std::vector<std::uint8_t> states(groups.size(), 0);
    const std::function<void(std::size_t)> resolveGroup = [&](std::size_t position) {
        if (states[position] == 2) {
            return;
        }
        if (states[position] == 1) {
            throw std::invalid_argument("Diligent vehicle animation groups contain a parent cycle");
        }
        states[position] = 1;
        const DiligentVehicleAnimationGroupInput& group = groups[position];
        Matrix4 groupParentModelView = parentModelView;
        bool parentHistoryValid = true;
        if (group.parentAnimationGroupIndex.has_value()) {
            const auto parent = groupPositions.find(*group.parentAnimationGroupIndex);
            if (parent == groupPositions.end()) {
                throw std::invalid_argument(
                    "Diligent vehicle animation group references a missing parent");
            }
            resolveGroup(parent->second);
            groupParentModelView = modelViews[parent->second];
            parentHistoryValid = effectiveHistoryValidity[parent->second];
        }

        ModelAnimationTransformBuilder localTransform;
        for (std::size_t index = 0; index < group.animations.size(); ++index) {
            localTransform.append(group.animations[index], group.animationAmounts[index]);
        }
        modelViews[position] = multiplyMatrix4(groupParentModelView, localTransform.matrix());
        effectiveHistoryValidity[position] = group.geometryHistoryValid && parentHistoryValid;
        states[position] = 2;
    };

    for (std::size_t index = 0; index < groups.size(); ++index) {
        resolveGroup(index);
    }

    std::vector<DiligentVehicleGroupTransform> transforms;
    transforms.reserve(groups.size());
    for (std::size_t index = 0; index < groups.size(); ++index) {
        const DiligentVehicleAnimationGroupInput& group = groups[index];
        transforms.push_back(DiligentVehicleGroupTransform::fromMotionHistory(
            group.animationGroupIndex, frame, history,
            {vehicleObjectId, static_cast<std::uint64_t>(group.animationGroupIndex)},
            modelViews[index], effectiveHistoryValidity[index], maximumTranslationDeltaMeters));
    }
    return transforms;
}

void DiligentVehicleSubmesh::draw(
    DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
    const DiligentMaterialState* materialOverride, Diligent::ITextureView* baseTextureOverride,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion,
    Diligent::ITextureView* normalMap) const {
    if (!mesh) {
        throw std::logic_error("Diligent vehicle submesh has no mesh");
    }
    DiligentMaterialState selectedMaterial =
        materialOverride == nullptr ? material : *materialOverride;
    // Projected materials do not share the mesh UVs that the authored auxiliary maps use.
    if (!selectedMaterial.surfaceProjectionEnabled) {
        bindAuxiliaryTextures(selectedMaterial, auxiliaryTextures);
    }
    Diligent::ITextureView* selectedNormalMap =
        normalMap != nullptr          ? normalMap
        : auxiliaryTextures.normalMap ? &auxiliaryTextures.normalMap->shaderResourceView()
                                      : nullptr;
    if (baseTextureOverride != nullptr) {
        if (motion != nullptr) {
            renderer.drawMotion(context, *mesh, *baseTextureOverride, modelViewProjection, *motion,
                                selectedMaterial, lighting, selectedNormalMap);
        } else {
            renderer.draw(context, *mesh, *baseTextureOverride, modelViewProjection,
                          selectedMaterial, lighting, selectedNormalMap);
        }
    } else if (textureArray) {
        if (motion != nullptr) {
            renderer.drawMotion(context, *mesh, *textureArray, modelViewProjection, *motion,
                                selectedMaterial, lighting, selectedNormalMap);
        } else {
            renderer.draw(context, *mesh, *textureArray, modelViewProjection, selectedMaterial,
                          lighting, selectedNormalMap);
        }
    } else if (texture) {
        if (motion != nullptr) {
            renderer.drawMotion(context, *mesh, *texture, modelViewProjection, *motion,
                                selectedMaterial, lighting, selectedNormalMap);
        } else {
            renderer.draw(context, *mesh, *texture, modelViewProjection, selectedMaterial, lighting,
                          selectedNormalMap);
        }
    } else {
        if (motion != nullptr) {
            renderer.drawMotion(context, *mesh, fallbackTexture, modelViewProjection, *motion,
                                selectedMaterial, lighting, selectedNormalMap);
        } else {
            renderer.draw(context, *mesh, fallbackTexture, modelViewProjection, selectedMaterial,
                          lighting, selectedNormalMap);
        }
    }
}

namespace {

struct TextureArrayKeyHash {
    std::size_t operator()(const std::vector<const Image*>& layers) const noexcept {
        std::size_t hash = layers.size();
        for (const Image* image : layers) {
            const std::size_t value = std::hash<const Image*>{}(image);
            hash ^= value + 0x9e3779b9U + (hash << 6U) + (hash >> 2U);
        }
        return hash;
    }
};

} // namespace

DiligentVehicleAsset::DiligentVehicleAsset(Diligent::IRenderDevice& device,
                                           std::span<const DiligentVehicleBatchSource> batches,
                                           bool generateMipmaps, double textureScale) {
    diligent_detail::validateTextureScale(textureScale);
    if (batches.empty()) {
        throw std::invalid_argument("Diligent vehicle asset requires at least one batch");
    }

    for (const auto& batch : batches) {
        if (batch.vertices.empty() || batch.vertices.size() % 3 != 0) {
            throw std::invalid_argument("Diligent vehicle batches must contain complete triangles");
        }
    }

    const bool sharedBuffers =
        parseEnabledFlag(openbus::getEnvironment("OPENBUS_SHARED_VEHICLE_BUFFERS"));
    if (parseEnabledFlag(openbus::getEnvironment("OPENBUS_BENCHMARK"))) {
        Logger::Marker(std::string("BENCHMARK_VEHICLE_BUFFERS shared=") +
                       (sharedBuffers ? "true" : "false") +
                       " batches=" + std::to_string(batches.size()));
    }
    std::vector<std::unique_ptr<DiligentTexturedMesh>> sharedMeshes;
    if (sharedBuffers && batches.size() > 1) {
        TraceScope packingTrace("render", "DiligentVehicleAsset.packVertexBuffers");
        std::vector<std::span<const ModelVertex>> vertices;
        vertices.reserve(batches.size());
        for (const auto& batch : batches) {
            vertices.push_back(batch.vertices);
        }
        sharedMeshes = DiligentTexturedMesh::createSharedVertexMeshes(device, vertices);
    }

    std::unordered_map<const Image*, std::shared_ptr<DiligentTexture2D>> uploadedTextures;
    std::unordered_map<const gli::texture*, std::shared_ptr<DiligentTexture2D>>
        uploadedCompressedTextures;
    std::unordered_map<std::vector<const Image*>, std::shared_ptr<DiligentTexture2DArray>,
                       TextureArrayKeyHash>
        uploadedTextureArrays;
    std::unordered_map<const gli::texture*, std::shared_ptr<DiligentTexture2DArray>>
        uploadedCompressedTextureArrays;
    std::unordered_map<const CompressedDds*, std::shared_ptr<DiligentTexture2D>>
        uploadedCompressedDds;
    const auto uploadTexture = [&](const DiligentVehicleTextureSource& source) {
        if (const auto* image = std::get_if<std::shared_ptr<const Image>>(&source)) {
            if (!*image) {
                return std::shared_ptr<DiligentTexture2D>{};
            }
            auto [texture, inserted] = uploadedTextures.try_emplace(image->get());
            if (inserted) {
                texture->second = std::make_shared<DiligentTexture2D>(
                    device, **image, generateMipmaps, textureScale);
            }
            return texture->second;
        }
        if (const auto* image = std::get_if<std::shared_ptr<const CompressedDds>>(&source)) {
            if (!*image) {
                return std::shared_ptr<DiligentTexture2D>{};
            }
            auto [texture, inserted] = uploadedCompressedDds.try_emplace(image->get());
            if (inserted) {
                texture->second =
                    std::make_shared<DiligentTexture2D>(device, **image, textureScale);
            }
            return texture->second;
        }
        if (const auto* image = std::get_if<std::shared_ptr<const gli::texture>>(&source)) {
            if (!*image) {
                return std::shared_ptr<DiligentTexture2D>{};
            }
            auto [texture, inserted] = uploadedCompressedTextures.try_emplace(image->get());
            if (inserted) {
                texture->second =
                    std::make_shared<DiligentTexture2D>(device, **image, textureScale);
            }
            return texture->second;
        }
        return std::shared_ptr<DiligentTexture2D>{};
    };
    submeshes_.reserve(batches.size());
    std::size_t batchIndex = 0;
    for (const auto& batch : batches) {
        const bool hasBaseTexture = hasTextureSource(batch.texture);
        const bool hasDecodedTextureArray = !batch.textureArrayLayers.empty();
        const bool hasCompressedTextureArray = static_cast<bool>(batch.compressedTextureArray);
        if ((hasDecodedTextureArray && hasCompressedTextureArray) ||
            (hasBaseTexture && (hasDecodedTextureArray || hasCompressedTextureArray))) {
            throw std::invalid_argument(
                "Diligent vehicle batch cannot combine multiple base texture sources");
        }
        DiligentVehicleSubmesh submesh;
        submesh.materialIndex = batch.materialIndex;
        submesh.sourceBatchIndex = batch.sourceBatchIndex;
        submesh.castsShadow = batch.castsShadow;
        submesh.vertexCount = batch.vertices.size();
        submesh.animationGroupIndex = batch.animationGroupIndex;
        if (batch.vertices.size() >
            std::numeric_limits<Diligent::Uint32>::max() / sizeof(ModelVertex)) {
            throw std::length_error("Diligent vehicle vertex buffer exceeds supported size");
        }
        std::array<double, 3> center = {};
        for (const ModelVertex& vertex : batch.vertices) {
            center[0] += vertex.x;
            center[1] += vertex.y;
            center[2] += vertex.z;
        }
        const double inverseVertexCount = 1.0 / static_cast<double>(batch.vertices.size());
        for (double& coordinate : center) {
            coordinate *= inverseVertexCount;
        }
        submesh.localCenter = center;
        submesh.mesh = sharedMeshes.empty()
                           ? std::make_unique<DiligentTexturedMesh>(device, batch.vertices)
                           : std::move(sharedMeshes[batchIndex]);
        ++batchIndex;
        submesh.material = batch.material;
        submesh.texture = uploadTexture(batch.texture);
        submesh.auxiliaryTextures.lightMap = uploadTexture(batch.auxiliaryTextures.lightMap);
        submesh.auxiliaryTextures.nightMap = uploadTexture(batch.auxiliaryTextures.nightMap);
        submesh.auxiliaryTextures.transMap = uploadTexture(batch.auxiliaryTextures.transMap);
        submesh.auxiliaryTextures.detailMap = uploadTexture(batch.auxiliaryTextures.detailMap);
        submesh.auxiliaryTextures.freeMap = uploadTexture(batch.auxiliaryTextures.freeMap);
        submesh.auxiliaryTextures.textMap = uploadTexture(batch.auxiliaryTextures.textMap);
        submesh.auxiliaryTextures.environmentMap =
            uploadTexture(batch.auxiliaryTextures.environmentMap);
        submesh.auxiliaryTextures.environmentMaskMap =
            uploadTexture(batch.auxiliaryTextures.environmentMaskMap);
        submesh.auxiliaryTextures.normalMap = uploadTexture(batch.auxiliaryTextures.normalMap);
        submesh.auxiliaryTextureSources = batch.auxiliaryTextures;
        bindAuxiliaryTextures(submesh.material, submesh.auxiliaryTextures);
        if (!batch.textureArrayLayers.empty()) {
            std::vector<const Image*> key;
            key.reserve(batch.textureArrayLayers.size());
            for (const auto& layer : batch.textureArrayLayers) {
                if (!layer) {
                    throw std::invalid_argument(
                        "Diligent vehicle texture array contains a null layer");
                }
                key.push_back(layer.get());
            }
            auto [textureArray, inserted] = uploadedTextureArrays.try_emplace(key);
            if (inserted) {
                textureArray->second = std::make_shared<DiligentTexture2DArray>(
                    device, batch.textureArrayLayers, textureScale, generateMipmaps);
            }
            submesh.textureArray = textureArray->second;
        } else if (batch.compressedTextureArray) {
            auto [textureArray, inserted] =
                uploadedCompressedTextureArrays.try_emplace(batch.compressedTextureArray.get());
            if (inserted) {
                textureArray->second = std::make_shared<DiligentTexture2DArray>(
                    device, *batch.compressedTextureArray, textureScale);
            }
            submesh.textureArray = textureArray->second;
        }
        submeshes_.push_back(std::move(submesh));
    }

    // Off by default. Keep the prototype independent of persistent vehicle assets,
    // bounded in both individual allocation and total additional GPU geometry.
    if (parseEnabledFlag(openbus::getEnvironment("OPENBUS_VEHICLE_TRANSFORM_PALETTE")) &&
        diligentVehiclePaletteDeviceSupported(device)) {
        diligent_detail::tryVehiclePaletteResource(
            [&] {
                try {
                    palettePairs_.resize(submeshes_.size());
                    std::size_t bytes = 0;
                    constexpr std::size_t bytesPerVertex =
                        sizeof(ModelVertex) + sizeof(std::uint32_t);
                    constexpr std::size_t maxVertices =
                        DILIGENT_VEHICLE_PALETTE_PAIR_MAX_BYTES / bytesPerVertex;
                    for (std::size_t index = 0; index + 1 < submeshes_.size();) {
                        const auto& first = submeshes_[index];
                        const auto& second = submeshes_[index + 1];
                        const std::size_t firstCount = batches[index].vertices.size();
                        const std::size_t secondCount = batches[index + 1].vertices.size();
                        if (first.texture != second.texture ||
                            first.textureArray != second.textureArray || firstCount > maxVertices ||
                            secondCount > maxVertices - firstCount) {
                            ++index;
                            continue;
                        }
                        const std::size_t pairBytes = (firstCount + secondCount) * bytesPerVertex;
                        if (pairBytes > DILIGENT_VEHICLE_PALETTE_ASSET_MAX_BYTES - bytes) {
                            break;
                        }
                        palettePairs_[index] = DiligentTexturedMesh::createVehiclePalettePair(
                            device, batches[index].vertices, batches[index + 1].vertices);
                        bytes += pairBytes;
                        index += 2;
                    }
                } catch (const std::bad_alloc&) {
                    throw diligent_detail::VehiclePaletteResourceError(
                        "palette geometry allocation failed");
                }
            },
            [&](const char* reason) {
                palettePairs_.clear();
                gameLog.Warning(std::string("Vehicle transform palette disabled; using individual "
                                            "draws: ") +
                                reason);
            });
    }
}

void DiligentVehicleAsset::synchronizeAuxiliaryTextures(
    Diligent::IRenderDevice& device, std::span<const DiligentVehicleBatchSource> batches,
    bool generateMipmaps, double textureScale) {
    diligent_detail::validateTextureScale(textureScale);
    if (batches.size() != submeshes_.size()) {
        throw std::invalid_argument(
            "Diligent vehicle auxiliary texture update changed the batch count");
    }

    std::unordered_map<const Image*, std::shared_ptr<DiligentTexture2D>> uploadedImages;
    std::unordered_map<const gli::texture*, std::shared_ptr<DiligentTexture2D>>
        uploadedCompressedTextures;
    std::unordered_map<const CompressedDds*, std::shared_ptr<DiligentTexture2D>>
        uploadedCompressedDds;
    const auto uploadTexture = [&](const DiligentVehicleTextureSource& source) {
        if (const auto* image = std::get_if<std::shared_ptr<const Image>>(&source)) {
            if (!*image) {
                return std::shared_ptr<DiligentTexture2D>{};
            }
            auto [texture, inserted] = uploadedImages.try_emplace(image->get());
            if (inserted) {
                texture->second = std::make_shared<DiligentTexture2D>(
                    device, **image, generateMipmaps, textureScale);
            }
            return texture->second;
        }
        if (const auto* image = std::get_if<std::shared_ptr<const CompressedDds>>(&source)) {
            if (!*image) {
                return std::shared_ptr<DiligentTexture2D>{};
            }
            auto [texture, inserted] = uploadedCompressedDds.try_emplace(image->get());
            if (inserted) {
                texture->second =
                    std::make_shared<DiligentTexture2D>(device, **image, textureScale);
            }
            return texture->second;
        }
        if (const auto* image = std::get_if<std::shared_ptr<const gli::texture>>(&source)) {
            if (!*image) {
                return std::shared_ptr<DiligentTexture2D>{};
            }
            auto [texture, inserted] = uploadedCompressedTextures.try_emplace(image->get());
            if (inserted) {
                texture->second =
                    std::make_shared<DiligentTexture2D>(device, **image, textureScale);
            }
            return texture->second;
        }
        return std::shared_ptr<DiligentTexture2D>{};
    };

    std::vector<DiligentVehicleAuxiliaryTextures> synchronizedTextures;
    synchronizedTextures.reserve(batches.size());
    for (std::size_t index = 0; index < batches.size(); ++index) {
        const DiligentVehicleBatchSource& batch = batches[index];
        const DiligentVehicleSubmesh& submesh = submeshes_[index];
        if (batch.materialIndex != submesh.materialIndex ||
            batch.sourceBatchIndex != submesh.sourceBatchIndex ||
            batch.animationGroupIndex != submesh.animationGroupIndex ||
            batch.vertices.size() != submesh.vertexCount) {
            throw std::invalid_argument(
                "Diligent vehicle auxiliary texture update changed batch identity or geometry");
        }

        synchronizedTextures.push_back(submesh.auxiliaryTextures);
        DiligentVehicleAuxiliaryTextures& textures = synchronizedTextures.back();
        const DiligentVehicleAuxiliaryTextureSources& previous = submesh.auxiliaryTextureSources;
        const DiligentVehicleAuxiliaryTextureSources& next = batch.auxiliaryTextures;
        const auto synchronize = [&](const DiligentVehicleTextureSource& previousSource,
                                     const DiligentVehicleTextureSource& nextSource,
                                     std::shared_ptr<DiligentTexture2D>& texture) {
            if (previousSource != nextSource) {
                texture = uploadTexture(nextSource);
            }
        };
        synchronize(previous.lightMap, next.lightMap, textures.lightMap);
        synchronize(previous.nightMap, next.nightMap, textures.nightMap);
        synchronize(previous.transMap, next.transMap, textures.transMap);
        synchronize(previous.detailMap, next.detailMap, textures.detailMap);
        synchronize(previous.freeMap, next.freeMap, textures.freeMap);
        synchronize(previous.textMap, next.textMap, textures.textMap);
        synchronize(previous.environmentMap, next.environmentMap, textures.environmentMap);
        synchronize(previous.environmentMaskMap, next.environmentMaskMap,
                    textures.environmentMaskMap);
        synchronize(previous.normalMap, next.normalMap, textures.normalMap);
    }

    for (std::size_t index = 0; index < submeshes_.size(); ++index) {
        DiligentVehicleSubmesh& submesh = submeshes_[index];
        unbindAuxiliaryTextures(submesh.material, submesh.auxiliaryTextures);
        submesh.auxiliaryTextures = std::move(synchronizedTextures[index]);
        submesh.auxiliaryTextureSources = batches[index].auxiliaryTextures;
        bindAuxiliaryTextures(submesh.material, submesh.auxiliaryTextures);
    }
}

std::span<const DiligentVehicleSubmesh> DiligentVehicleAsset::submeshes() const noexcept {
    return submeshes_;
}

std::vector<DiligentShadowCaster> DiligentVehicleAsset::shadowCasters(
    const Matrix4& lightClipFromView, const Matrix4& modelView,
    std::span<const DiligentVehicleGroupTransform> groupTransforms,
    std::span<const DiligentVehicleMaterialOverride> materialOverrides) const {
    std::unordered_map<std::size_t, const DiligentVehicleGroupTransform*> transformsByGroup;
    transformsByGroup.reserve(groupTransforms.size());
    for (const DiligentVehicleGroupTransform& transform : groupTransforms) {
        if (!transformsByGroup.emplace(transform.animationGroupIndex, &transform).second) {
            throw std::invalid_argument("Diligent vehicle animation group has multiple transforms");
        }
    }
    for (const DiligentVehicleMaterialOverride& override : materialOverrides) {
        if (override.animationGroupIndex.has_value() != override.sourceBatchIndex.has_value()) {
            throw std::invalid_argument(
                "Diligent vehicle batch override must specify both source indices");
        }
    }

    std::vector<DiligentShadowCaster> casters;
    casters.reserve(submeshes_.size());
    // Keep legacy all-mesh casting when a model has no explicit [shadow] markers.
    const bool hasExplicitShadowMeshes =
        std::any_of(submeshes_.begin(), submeshes_.end(),
                    [](const DiligentVehicleSubmesh& submesh) { return submesh.castsShadow; });
    for (const DiligentVehicleSubmesh& submesh : submeshes_) {
        if (hasExplicitShadowMeshes && !submesh.castsShadow) {
            continue;
        }
        const DiligentVehicleGroupTransform* transform = nullptr;
        if (!groupTransforms.empty()) {
            const auto group = transformsByGroup.find(submesh.animationGroupIndex);
            if (group == transformsByGroup.end()) {
                throw std::invalid_argument(
                    "Diligent vehicle submesh has no animation group transform");
            }
            transform = group->second;
            if (!transform->visible || transform->isGroundShadow) {
                continue;
            }
        }

        const auto batchOverride =
            std::find_if(materialOverrides.begin(), materialOverrides.end(),
                         [&](const DiligentVehicleMaterialOverride& candidate) {
                             return candidate.animationGroupIndex.has_value() &&
                                    *candidate.animationGroupIndex == submesh.animationGroupIndex &&
                                    *candidate.sourceBatchIndex == submesh.sourceBatchIndex;
                         });
        const auto materialOverride =
            std::find_if(materialOverrides.begin(), materialOverrides.end(),
                         [&](const DiligentVehicleMaterialOverride& candidate) {
                             return !candidate.animationGroupIndex.has_value() &&
                                    candidate.materialIndex == submesh.materialIndex;
                         });
        const DiligentVehicleMaterialOverride* selectedOverride =
            batchOverride != materialOverrides.end()      ? &*batchOverride
            : materialOverride != materialOverrides.end() ? &*materialOverride
                                                          : nullptr;
        const DiligentMaterialState& material =
            selectedOverride != nullptr && selectedOverride->material != nullptr
                ? *selectedOverride->material
                : submesh.material;
        if (!std::isfinite(material.baseColor[3]) || material.baseColor[3] < 0.0F ||
            material.baseColor[3] > 1.0F || !std::isfinite(material.visibilityFade) ||
            material.visibilityFade < 0.0F || material.visibilityFade > 1.0F) {
            throw std::invalid_argument("Diligent vehicle shadow alpha scale is invalid");
        }
        if (material.blendEnabled) {
            continue;
        }
        const DiligentAlphaMode shadowAlphaMode = submesh.material.alphaMode;
        float alphaCutoff = 0.0F;
        if (shadowAlphaMode == DiligentAlphaMode::Cutout) {
            alphaCutoff = 0.5F;
        } else if (shadowAlphaMode == DiligentAlphaMode::NearOpaque) {
            alphaCutoff = 0.99F;
        } else if (shadowAlphaMode == DiligentAlphaMode::NearOpaqueBlend) {
            continue;
        }
        if (alphaCutoff > 0.0F) {
            const float alphaScale = material.baseColor[3] * material.visibilityFade;
            if (alphaScale < alphaCutoff) {
                continue;
            }
            alphaCutoff /= alphaScale;
        }

        Diligent::ITextureView* alphaTexture =
            selectedOverride != nullptr ? selectedOverride->baseTexture : nullptr;
        if (selectedOverride != nullptr && selectedOverride->runtimeTexture != nullptr) {
            if (alphaTexture != nullptr) {
                throw std::invalid_argument(
                    "Diligent vehicle override cannot specify both runtime and base textures");
            }
            if (!selectedOverride->runtimeTexture->initialized() ||
                selectedOverride->runtimeTexture->shaderResourceView() == nullptr) {
                throw std::logic_error("Diligent vehicle runtime base texture is not initialized");
            }
            alphaTexture = selectedOverride->runtimeTexture->shaderResourceView();
        }
        if (alphaTexture == nullptr) {
            if (submesh.textureArray) {
                alphaTexture = &submesh.textureArray->shaderResourceView();
            } else if (submesh.texture) {
                alphaTexture = &submesh.texture->shaderResourceView();
            }
        }

        DiligentShadowCaster caster;
        caster.mesh = submesh.mesh.get();
        const Matrix4& selectedModelView = transform != nullptr ? transform->modelView : modelView;
        caster.modelViewProjection = multiplyMatrix4(lightClipFromView, selectedModelView);
        caster.alphaTexture = alphaCutoff > 0.0F ? alphaTexture : nullptr;
        caster.alphaCutoff = caster.alphaTexture != nullptr ? alphaCutoff : 0.0F;
        caster.textureTransform = {material.textureScale[0], material.textureScale[1],
                                   material.textureOffset[0], material.textureOffset[1]};
        if (caster.alphaTexture != nullptr &&
            caster.alphaTexture->GetDesc().TextureDim == Diligent::RESOURCE_DIM_TEX_2D_ARRAY) {
            caster.useVertexArrayLayer = true;
        }
        casters.push_back(caster);
    }
    return casters;
}

void DiligentVehicleAsset::draw(DiligentTexturedMeshRenderer& renderer,
                                Diligent::IDeviceContext& context,
                                Diligent::ITextureView& fallbackTexture,
                                const Matrix4& modelViewProjection, const Matrix4& modelView,
                                const DiligentLightingParameters& lighting,
                                const DiligentMotionParameters* motion,
                                std::span<const DiligentVehicleMaterialOverride> materialOverrides,
                                Diligent::ITextureView* normalMap,
                                std::span<const DiligentVehicleGroupTransform> groupTransforms,
                                DiligentVehicleRenderPass pass) const {
    (void)drawPass(renderer, context, fallbackTexture, modelViewProjection, modelView, pass,
                   lighting, motion, materialOverrides, normalMap, groupTransforms);
}

std::size_t DiligentVehicleAsset::drawPass(
    DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
    const Matrix4& modelView, DiligentVehicleRenderPass pass,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion,
    std::span<const DiligentVehicleMaterialOverride> materialOverrides,
    Diligent::ITextureView* normalMap,
    std::span<const DiligentVehicleGroupTransform> groupTransforms,
    bool allowVehiclePalette) const {
    if (pass != DiligentVehicleRenderPass::All && pass != DiligentVehicleRenderPass::Opaque &&
        pass != DiligentVehicleRenderPass::NearOpaqueDepth &&
        pass != DiligentVehicleRenderPass::Transparent) {
        throw std::invalid_argument("Diligent vehicle draw pass is invalid");
    }
    const auto plan = prepareDrawPlan(modelView, materialOverrides, groupTransforms,
                                      pass != DiligentVehicleRenderPass::NearOpaqueDepth);
    return drawPreparedPass(renderer, context, fallbackTexture, modelViewProjection, modelView,
                            pass, plan, lighting, motion, normalMap, allowVehiclePalette);
}

DiligentVehicleDrawPlan DiligentVehicleAsset::prepareDrawPlan(
    const Matrix4& modelView, std::span<const DiligentVehicleMaterialOverride> materialOverrides,
    std::span<const DiligentVehicleGroupTransform> groupTransforms) const {
    return prepareDrawPlan(modelView, materialOverrides, groupTransforms, true);
}

DiligentVehicleDrawPlan DiligentVehicleAsset::prepareDrawPlan(
    const Matrix4& modelView, std::span<const DiligentVehicleMaterialOverride> materialOverrides,
    std::span<const DiligentVehicleGroupTransform> groupTransforms,
    bool includeTransparentOrder) const {
    DiligentVehicleDrawPlan plan;
    plan.asset_ = this;
    auto& opaqueOrder = plan.opaqueOrder_;
    auto& nearOpaqueDepthOrder = plan.nearOpaqueDepthOrder_;
    auto& transparentOrder = plan.transparentOrder_;
    auto& selectedOverrides = plan.selectedOverrides_;
    auto& selectedTransforms = plan.selectedTransforms_;
    selectedOverrides.resize(submeshes_.size(), nullptr);
    selectedTransforms.resize(submeshes_.size(), nullptr);
    std::unordered_map<std::size_t, const DiligentVehicleGroupTransform*> transformsByGroup;
    for (const DiligentVehicleMaterialOverride& override : materialOverrides) {
        if (override.animationGroupIndex.has_value() != override.sourceBatchIndex.has_value()) {
            throw std::invalid_argument(
                "Diligent vehicle batch override must specify both source indices");
        }
    }
    bool alignedBatchOverrides = materialOverrides.size() == submeshes_.size();
    for (std::size_t index = 0; alignedBatchOverrides && index < submeshes_.size(); ++index) {
        const DiligentVehicleMaterialOverride& override = materialOverrides[index];
        const DiligentVehicleSubmesh& submesh = submeshes_[index];
        if (!override.animationGroupIndex.has_value() ||
            *override.animationGroupIndex != submesh.animationGroupIndex ||
            *override.sourceBatchIndex != submesh.sourceBatchIndex) {
            alignedBatchOverrides = false;
        } else if (index != 0) {
            const auto previous = std::pair{*materialOverrides[index - 1].animationGroupIndex,
                                            *materialOverrides[index - 1].sourceBatchIndex};
            const auto current =
                std::pair{*override.animationGroupIndex, *override.sourceBatchIndex};
            alignedBatchOverrides = previous < current;
        }
    }
    transformsByGroup.reserve(groupTransforms.size());
    for (const DiligentVehicleGroupTransform& transform : groupTransforms) {
        if (!transformsByGroup.emplace(transform.animationGroupIndex, &transform).second) {
            throw std::invalid_argument("Diligent vehicle animation group has multiple transforms");
        }
    }
    opaqueOrder.reserve(submeshes_.size());
    nearOpaqueDepthOrder.reserve(submeshes_.size());
    transparentOrder.reserve(submeshes_.size());
    for (std::size_t index = 0; index < submeshes_.size(); ++index) {
        const DiligentVehicleSubmesh& submesh = submeshes_[index];
        if (!groupTransforms.empty()) {
            const auto group = transformsByGroup.find(submesh.animationGroupIndex);
            if (group == transformsByGroup.end()) {
                throw std::invalid_argument(
                    "Diligent vehicle submesh has no animation group transform");
            }
            selectedTransforms[index] = group->second;
            if (!group->second->visible) {
                continue;
            }
        }
        if (alignedBatchOverrides) {
            selectedOverrides[index] = &materialOverrides[index];
        } else {
            const auto batchOverride = std::find_if(
                materialOverrides.begin(), materialOverrides.end(),
                [&](const DiligentVehicleMaterialOverride& candidate) {
                    return candidate.animationGroupIndex.has_value() &&
                           *candidate.animationGroupIndex == submesh.animationGroupIndex &&
                           *candidate.sourceBatchIndex == submesh.sourceBatchIndex;
                });
            if (batchOverride != materialOverrides.end()) {
                selectedOverrides[index] = &*batchOverride;
            } else {
                const auto materialOverride =
                    std::find_if(materialOverrides.begin(), materialOverrides.end(),
                                 [&](const DiligentVehicleMaterialOverride& candidate) {
                                     return !candidate.animationGroupIndex.has_value() &&
                                            candidate.materialIndex == submesh.materialIndex;
                                 });
                if (materialOverride != materialOverrides.end()) {
                    selectedOverrides[index] = &*materialOverride;
                }
            }
        }
        const DiligentVehicleMaterialOverride* selectedOverride = selectedOverrides[index];
        const DiligentMaterialState& selectedMaterial =
            selectedOverride != nullptr && selectedOverride->material != nullptr
                ? *selectedOverride->material
                : submesh.material;
        const DiligentVehicleGroupTransform* transform = selectedTransforms[index];
        if (selectedMaterial.alphaMode == DiligentAlphaMode::Blend &&
            !selectedMaterial.blendEnabled && selectedMaterial.visibilityFade >= 1.0F &&
            selectedMaterial.depthMode != DiligentDepthMode::Disabled &&
            !(transform != nullptr && transform->isGroundShadow)) {
            nearOpaqueDepthOrder.push_back(index);
        }
        if (!includeTransparentOrder) {
            continue;
        }
        if (diligentMaterialBlends(selectedMaterial)) {
            transparentOrder.push_back(index);
        } else {
            opaqueOrder.push_back(index);
        }
    }

    std::vector<double> viewDepths(submeshes_.size(), 0.0);
    for (const std::size_t index : transparentOrder) {
        const auto& center = submeshes_[index].localCenter;
        const DiligentVehicleGroupTransform* transform = selectedTransforms[index];
        const Matrix4& selectedModelView = transform != nullptr ? transform->modelView : modelView;
        const double depth = selectedModelView[2] * center[0] + selectedModelView[6] * center[1] +
                             selectedModelView[10] * center[2] + selectedModelView[14];
        if (!std::isfinite(depth)) {
            throw std::invalid_argument(
                "Diligent vehicle transparent batch has invalid view depth");
        }
        viewDepths[index] = depth;
    }
    std::stable_sort(
        transparentOrder.begin(), transparentOrder.end(),
        [&](std::size_t left, std::size_t right) { return viewDepths[left] < viewDepths[right]; });

    return plan;
}

std::size_t DiligentVehicleAsset::drawPreparedPass(
    DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
    const Matrix4& modelView, DiligentVehicleRenderPass pass, const DiligentVehicleDrawPlan& plan,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion,
    Diligent::ITextureView* normalMap, bool allowVehiclePalette) const {
    if (pass != DiligentVehicleRenderPass::All && pass != DiligentVehicleRenderPass::Opaque &&
        pass != DiligentVehicleRenderPass::NearOpaqueDepth &&
        pass != DiligentVehicleRenderPass::Transparent) {
        throw std::invalid_argument("Diligent vehicle draw pass is invalid");
    }
    if (plan.asset_ != this) {
        throw std::invalid_argument("Diligent vehicle draw plan belongs to a different asset");
    }
    const auto& opaqueOrder = plan.opaqueOrder_;
    const auto& nearOpaqueDepthOrder = plan.nearOpaqueDepthOrder_;
    const auto& transparentOrder = plan.transparentOrder_;
    const auto& selectedOverrides = plan.selectedOverrides_;
    const auto& selectedTransforms = plan.selectedTransforms_;
    const auto drawSubmesh = [&](std::size_t index, bool nearOpaqueDepthPass) {
        const DiligentVehicleSubmesh& submesh = submeshes_[index];
        const DiligentVehicleMaterialOverride* override = selectedOverrides[index];
        const DiligentVehicleGroupTransform* transform = selectedTransforms[index];
        const DiligentMaterialState* materialOverride =
            override != nullptr ? override->material : nullptr;
        Diligent::ITextureView* textureOverride =
            override != nullptr ? override->baseTexture : nullptr;
        DiligentMaterialState runtimeMaterial;
        const bool hasRuntimeBase = override != nullptr && override->runtimeTexture != nullptr;
        const bool hasRuntimeFreeMap = override != nullptr && override->freeMapTexture != nullptr;
        const bool hasRuntimeTextMap = override != nullptr && override->textMapTexture != nullptr;
        const bool hasRuntimeTransMap = override != nullptr && override->transMapTexture != nullptr;
        const bool isGroundShadow = transform != nullptr && transform->isGroundShadow;
        if (hasRuntimeBase || hasRuntimeFreeMap || hasRuntimeTextMap || hasRuntimeTransMap ||
            isGroundShadow || nearOpaqueDepthPass) {
            if (textureOverride != nullptr) {
                if (hasRuntimeBase) {
                    throw std::invalid_argument(
                        "Diligent vehicle override cannot specify both runtime and base textures");
                }
            }
            runtimeMaterial = materialOverride != nullptr ? *materialOverride : submesh.material;
            if (isGroundShadow) {
                runtimeMaterial.depthMode = DiligentDepthMode::LessEqual;
                runtimeMaterial.depthWrite = false;
            }
            if (hasRuntimeBase) {
                if (!override->runtimeTexture->initialized() ||
                    override->runtimeTexture->shaderResourceView() == nullptr) {
                    throw std::logic_error(
                        "Diligent vehicle runtime base texture is not initialized");
                }
                runtimeMaterial.nearestBaseTexture = !override->runtimeTexture->filtered();
                textureOverride = override->runtimeTexture->shaderResourceView();
            }
            if (hasRuntimeFreeMap) {
                if (!override->freeMapTexture->initialized() ||
                    override->freeMapTexture->shaderResourceView() == nullptr) {
                    throw std::logic_error(
                        "Diligent vehicle runtime free texture is not initialized");
                }
                runtimeMaterial.freeMap = override->freeMapTexture->shaderResourceView();
                runtimeMaterial.nearestFreeTexture = !override->freeMapTexture->filtered();
            }
            if (hasRuntimeTextMap) {
                if (!override->textMapTexture->initialized() ||
                    override->textMapTexture->shaderResourceView() == nullptr) {
                    throw std::logic_error(
                        "Diligent vehicle runtime text texture is not initialized");
                }
                runtimeMaterial.textMap = override->textMapTexture->shaderResourceView();
                runtimeMaterial.nearestTextTexture = !override->textMapTexture->filtered();
            }
            if (hasRuntimeTransMap) {
                if (!override->transMapTexture->initialized() ||
                    override->transMapTexture->shaderResourceView() == nullptr) {
                    throw std::logic_error(
                        "Diligent vehicle runtime transmap texture is not initialized");
                }
                runtimeMaterial.transMap = override->transMapTexture->shaderResourceView();
            }
            if (nearOpaqueDepthPass) {
                runtimeMaterial.alphaMode = DiligentAlphaMode::NearOpaque;
                runtimeMaterial.blendEnabled = false;
                runtimeMaterial.depthMode = DiligentDepthMode::LessEqual;
                runtimeMaterial.depthWrite = true;
                runtimeMaterial.colorWriteEnabled = false;
            }
            materialOverride = &runtimeMaterial;
        }
        const Matrix4& selectedModelViewProjection =
            transform != nullptr ? transform->modelViewProjection : modelViewProjection;
        const Matrix4& selectedModelView = transform != nullptr ? transform->modelView : modelView;
        const DiligentLightingParameters& sourceLighting =
            transform != nullptr && transform->lighting.has_value() ? *transform->lighting
                                                                    : lighting;
        const DiligentLightingParameters selectedLighting =
            diligentLightingForObject(sourceLighting, selectedModelView);
        const DiligentMotionParameters* selectedMotion =
            transform != nullptr && transform->motion.has_value() ? &*transform->motion : motion;
        submesh.draw(renderer, context, fallbackTexture, selectedModelViewProjection,
                     materialOverride, textureOverride, selectedLighting, selectedMotion,
                     normalMap);
    };
    const auto drawPalettePair = [&](std::size_t index) {
        if (!allowVehiclePalette || paletteDrawDisabled_ || index >= palettePairs_.size() ||
            !palettePairs_[index]) {
            return false;
        }
        std::array<DiligentMaterialState, 2> materials;
        std::array<Diligent::ITextureView*, 2> textures = {};
        std::array<Diligent::ITextureView*, 2> normalMaps = {};
        std::array<const DiligentMotionParameters*, 2> motions = {};
        std::array<DiligentMeshInstanceTransform, 2> transforms;
        std::array<DiligentLightingParameters, 2> objectLighting;
        for (std::size_t slot = 0; slot < 2; ++slot) {
            const std::size_t part = index + slot;
            const auto& submesh = submeshes_[part];
            const auto* override = selectedOverrides[part];
            const auto* group = selectedTransforms[part];
            // Runtime textures and group-specific lighting require their existing path.
            if ((group != nullptr && (group->isGroundShadow || group->lighting.has_value())) ||
                (override != nullptr && (override->runtimeTexture || override->freeMapTexture ||
                                         override->textMapTexture || override->transMapTexture))) {
                return false;
            }
            materials[slot] = override != nullptr && override->material != nullptr
                                  ? *override->material
                                  : submesh.material;
            bindAuxiliaryTextures(materials[slot], submesh.auxiliaryTextures);
            const auto& material = materials[slot];
            if ((material.alphaMode != DiligentAlphaMode::Opaque &&
                 material.alphaMode != DiligentAlphaMode::Cutout) ||
                diligentMaterialBlends(material) || material.visibilityFade != 1.0F ||
                material.depthMode == DiligentDepthMode::Disabled || !material.depthWrite ||
                !material.colorWriteEnabled) {
                return false;
            }
            textures[slot] = override != nullptr && override->baseTexture != nullptr
                                 ? override->baseTexture
                             : submesh.textureArray ? &submesh.textureArray->shaderResourceView()
                             : submesh.texture      ? &submesh.texture->shaderResourceView()
                                                    : &fallbackTexture;
            normalMaps[slot] = normalMap != nullptr ? normalMap
                               : submesh.auxiliaryTextures.normalMap
                                   ? &submesh.auxiliaryTextures.normalMap->shaderResourceView()
                                   : nullptr;
            const Matrix4& view = group != nullptr ? group->modelView : modelView;
            objectLighting[slot] = diligentLightingForObject(lighting, view);
            motions[slot] =
                group != nullptr && group->motion.has_value() ? &*group->motion : motion;
            transforms[slot].modelViewProjection =
                group != nullptr ? group->modelViewProjection : modelViewProjection;
            transforms[slot].objectToView = objectLighting[slot].objectToView;
            transforms[slot].normalTransform = objectLighting[slot].normalTransform;
            if (motions[slot] != nullptr) {
                transforms[slot].previousModelViewProjection =
                    motions[slot]->previousModelViewProjection;
                transforms[slot].motionHistoryValid = motions[slot]->historyValid;
            }
        }
        if (!(materials[0] == materials[1]) || textures[0] != textures[1] ||
            normalMaps[0] != normalMaps[1] || (motions[0] == nullptr) != (motions[1] == nullptr) ||
            (motions[0] != nullptr && (motions[0]->viewportWidth != motions[1]->viewportWidth ||
                                       motions[0]->viewportHeight != motions[1]->viewportHeight))) {
            return false;
        }
        return diligent_detail::tryVehiclePaletteResource(
            [&] {
                TraceScope trace("render", "DiligentVehicleAsset.drawPalettePair");
                renderer.drawVehiclePalette(context, *palettePairs_[index], *textures[0],
                                            transforms, motions[0], materials[0], objectLighting[0],
                                            normalMaps[0]);
            },
            [&](const char* reason) {
                paletteDrawDisabled_ = true;
                gameLog.Warning(std::string("Vehicle transform palette draw disabled; using "
                                            "individual draws: ") +
                                reason);
            });
    };
    std::size_t submitted = 0;
    if (pass == DiligentVehicleRenderPass::NearOpaqueDepth) {
        for (const std::size_t index : nearOpaqueDepthOrder) {
            drawSubmesh(index, true);
            ++submitted;
        }
    } else {
        if (pass != DiligentVehicleRenderPass::Transparent) {
            for (std::size_t position = 0; position < opaqueOrder.size(); ++position) {
                const std::size_t index = opaqueOrder[position];
                if (position + 1 < opaqueOrder.size() && opaqueOrder[position + 1] == index + 1 &&
                    drawPalettePair(index)) {
                    ++position;
                } else {
                    drawSubmesh(index, false);
                }
                ++submitted;
            }
        }
        if (pass != DiligentVehicleRenderPass::Opaque) {
            for (const std::size_t index : transparentOrder) {
                drawSubmesh(index, false);
                ++submitted;
            }
        }
    }
    return submitted;
}

} // namespace openbus::rendering
