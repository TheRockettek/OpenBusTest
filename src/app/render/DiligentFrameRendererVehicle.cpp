#include "app/render/detail/DiligentFrameRendererImpl.h"

namespace openbus::rendering {

void DiligentFrameRenderer::prepareVehicleAsset(std::uint64_t vehicleObjectId,
                                                std::uint64_t assetGeneration,
                                                std::uint64_t auxiliaryTextureGeneration,
                                                std::uint64_t materialSelectionGeneration,
                                                std::span<const DiligentVehicleBatchSource> batches,
                                                double textureScale) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot prepare a Diligent vehicle asset during scene drawing");
    }
    if (vehicleObjectId == 0) {
        throw std::invalid_argument("Diligent vehicle assets require a stable object identifier");
    }

    validateTextureScale(textureScale, "Diligent vehicle texture scale");
    auto cached = impl_->vehicleAssets.find(vehicleObjectId);
    const bool qualityChanged = cached != impl_->vehicleAssets.end() && cached->second.asset &&
                                (cached->second.textureScale != textureScale ||
                                 cached->second.generateMipmaps != impl_->generateMipmaps);
    if (cached != impl_->vehicleAssets.end() && cached->second.asset &&
        cached->second.assetGeneration == assetGeneration && !qualityChanged) {
        if (cached->second.auxiliaryTextureGeneration != auxiliaryTextureGeneration &&
            !batches.empty()) {
            cached->second.asset->synchronizeAuxiliaryTextures(
                impl_->frame.device(), batches, impl_->generateMipmaps, textureScale);
            cached->second.auxiliaryTextureGeneration = auxiliaryTextureGeneration;
        }
        cached->second.materialSelectionGeneration = materialSelectionGeneration;
        return;
    }
    if (batches.empty()) {
        throw std::invalid_argument("Diligent vehicle asset refresh requires batch sources");
    }
    auto asset = std::make_unique<DiligentVehicleAsset>(impl_->frame.device(), batches,
                                                        impl_->generateMipmaps, textureScale);

    if (cached == impl_->vehicleAssets.end()) {
        Impl::VehicleAssetRecord record;
        record.asset = std::move(asset);
        record.runtimeTextures =
            std::make_unique<openbus::app::vehicle::DiligentVehicleRuntimeTextures>(
                impl_->frame.device());
        record.assetGeneration = assetGeneration;
        record.auxiliaryTextureGeneration = auxiliaryTextureGeneration;
        record.materialSelectionGeneration = materialSelectionGeneration;
        record.textureScale = textureScale;
        record.generateMipmaps = impl_->generateMipmaps;
        impl_->vehicleAssets.emplace(vehicleObjectId, std::move(record));
    } else {
        cached->second.asset = std::move(asset);
        cached->second.assetGeneration = assetGeneration;
        cached->second.auxiliaryTextureGeneration = auxiliaryTextureGeneration;
        cached->second.materialSelectionGeneration = materialSelectionGeneration;
        cached->second.textureScale = textureScale;
        cached->second.generateMipmaps = impl_->generateMipmaps;
        if (!cached->second.runtimeTextures) {
            cached->second.runtimeTextures =
                std::make_unique<openbus::app::vehicle::DiligentVehicleRuntimeTextures>(
                    impl_->frame.device());
        }
    }
}

bool DiligentFrameRenderer::vehicleAssetCurrent(std::uint64_t vehicleObjectId,
                                                std::uint64_t assetGeneration) const noexcept {
    const auto cached = impl_->vehicleAssets.find(vehicleObjectId);
    return cached != impl_->vehicleAssets.end() && cached->second.asset &&
           cached->second.assetGeneration == assetGeneration;
}

bool DiligentFrameRenderer::vehicleAssetAuxiliaryTexturesCurrent(
    std::uint64_t vehicleObjectId, std::uint64_t auxiliaryTextureGeneration) const noexcept {
    const auto cached = impl_->vehicleAssets.find(vehicleObjectId);
    return cached != impl_->vehicleAssets.end() && cached->second.asset &&
           cached->second.auxiliaryTextureGeneration == auxiliaryTextureGeneration;
}

const DiligentVehicleAsset*
DiligentFrameRenderer::vehicleAsset(std::uint64_t vehicleObjectId) const noexcept {
    const auto cached = impl_->vehicleAssets.find(vehicleObjectId);
    return cached == impl_->vehicleAssets.end() ? nullptr : cached->second.asset.get();
}

std::size_t
DiligentFrameRenderer::retainVehicleAssets(std::span<const std::uint64_t> vehicleObjectIds) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot evict Diligent vehicle assets during scene drawing");
    }
    std::unordered_set<std::uint64_t> retained;
    retained.reserve(vehicleObjectIds.size());
    for (const std::uint64_t vehicleObjectId : vehicleObjectIds) {
        if (vehicleObjectId == 0) {
            throw std::invalid_argument(
                "Diligent vehicle retention requires valid object identifiers");
        }
        retained.insert(vehicleObjectId);
    }
    std::size_t removed = 0;
    for (auto vehicle = impl_->vehicleAssets.begin(); vehicle != impl_->vehicleAssets.end();) {
        if (retained.contains(vehicle->first)) {
            ++vehicle;
        } else {
            vehicle = impl_->vehicleAssets.erase(vehicle);
            ++removed;
        }
    }
    return removed;
}

bool DiligentFrameRenderer::buildVehicleMaterialOverrides(
    Vehicle& vehicle, const Matrix4& vehicleRootModelView,
    openbus::app::vehicle::DiligentVehicleMaterialOverrideSet& overrides) {
    impl_->requireActiveScene("Vehicle material overrides");
    const auto cached = impl_->vehicleAssets.find(vehicle.motionObjectId);
    if (cached == impl_->vehicleAssets.end() || !cached->second.asset ||
        cached->second.assetGeneration != vehicle.diligentAssetGeneration ||
        cached->second.materialSelectionGeneration != vehicle.materialSelectionGeneration) {
        throw std::logic_error(
            "Diligent vehicle assets must be prepared for the current material generation");
    }

    Impl::VehicleAssetRecord& record = cached->second;
    ScriptRuntime* const scriptRuntime = vehicle.scripts.get();
    if (record.scriptRuntime != scriptRuntime) {
        record.runtimeTextures =
            std::make_unique<openbus::app::vehicle::DiligentVehicleRuntimeTextures>(
                impl_->frame.device());
        record.scriptRuntime = scriptRuntime;
    }

    std::vector<DiligentVehicleMaterialOverride> runtimeOverrides;
    if (scriptRuntime != nullptr) {
        if (!record.runtimeTextures->synchronize(vehicle.displayLists, *scriptRuntime,
                                                 impl_->frame.immediateContext(),
                                                 runtimeOverrides)) {
            overrides = {};
            return false;
        }
    } else {
        const bool hasRuntimeTextures =
            std::any_of(vehicle.displayLists.begin(), vehicle.displayLists.end(),
                        [](const Vehicle::DisplayPart& part) {
                            return std::any_of(part.batches.begin(), part.batches.end(),
                                               [](const Vehicle::Batch& batch) {
                                                   return batch.scriptTextureIndex >= 0 ||
                                                          batch.textTextureIndex >= 0;
                                               });
                        });
        if (hasRuntimeTextures) {
            overrides = {};
            return false;
        }
    }

    overrides = openbus::app::vehicle::buildDiligentVehicleMaterialOverrides(
        vehicle, vehicleRootModelView, runtimeOverrides);
    impl_->applyWindshieldRainOverrides(vehicle, record, overrides);
    return true;
}

void DiligentFrameRenderer::Impl::applyWindshieldRainOverrides(
    const Vehicle& vehicle, VehicleAssetRecord& record,
    openbus::app::vehicle::DiligentVehicleMaterialOverrideSet& overrides) {
    if (!vehicle.windshieldRain) {
        record.windshieldRainTextures.clear();
        return;
    }
    const auto channels = vehicle.windshieldRain->channels();
    if (record.windshieldRainTextures.size() != channels.size()) {
        record.windshieldRainTextures.clear();
        for (std::size_t index = 0; index < channels.size(); ++index) {
            record.windshieldRainTextures.push_back(
                std::make_unique<DiligentRuntimeTexture2D>(frame.device()));
        }
    }
    for (std::size_t index = 0; index < channels.size(); ++index) {
        const auto& channel = channels[index];
        if (!channel.rendered) {
            continue;
        }
        const auto& surface = channel.water->surface();
        record.windshieldRainTextures[index]->synchronize(
            frame.immediateContext(), surface.textureWidth, surface.textureHeight, channel.pixels,
            true, channel.pixelRevision);
    }

    std::vector<std::size_t> partOffsets(vehicle.displayLists.size() + 1, 0);
    for (std::size_t part = 0; part < vehicle.displayLists.size(); ++part) {
        partOffsets[part + 1] = partOffsets[part] + vehicle.displayLists[part].batches.size();
    }
    if (overrides.overrides.size() != partOffsets.back()) {
        return;
    }
    for (const auto& reference : vehicle.windshieldRain->batches()) {
        if (reference.displayPartIndex >= vehicle.displayLists.size() ||
            reference.batchIndex >=
                vehicle.displayLists[reference.displayPartIndex].batches.size() ||
            reference.channelIndex >= channels.size()) {
            continue;
        }
        const DiligentRuntimeTexture2D& texture =
            *record.windshieldRainTextures[reference.channelIndex];
        if (!texture.initialized()) {
            continue;
        }
        const std::size_t flatIndex =
            partOffsets[reference.displayPartIndex] + reference.batchIndex;
        auto& override = overrides.overrides[flatIndex];
        if (flatIndex >= overrides.materials.size() ||
            override.material != &overrides.materials[flatIndex] ||
            override.freeMapTexture != nullptr || override.textMapTexture != nullptr ||
            override.transMapTexture != nullptr) {
            continue;
        }
        DiligentMaterialState& material = overrides.materials[flatIndex];
        const auto& projection = channels[reference.channelIndex].projection;
        material.alphaMode = DiligentAlphaMode::Blend;
        material.blendEnabled = true;
        material.depthWrite = false;
        material.baseColor = {1.0F, 1.0F, 1.0F, 1.0F};
        material.textureScale = {1.0F, 1.0F};
        material.textureOffset = {0.0F, 0.0F};
        material.flipTextureY = false;
        material.textureAlphaOnly = false;
        material.addressU = TextureAddressMode::Clamp;
        material.addressV = TextureAddressMode::Clamp;
        material.lightMap = nullptr;
        material.nightMap = nullptr;
        material.transMap = nullptr;
        material.detailMap = nullptr;
        material.freeMap = nullptr;
        material.textMap = nullptr;
        material.environmentMap = nullptr;
        material.environmentMaskMap = nullptr;
        material.environmentStrength = 0.0F;
        material.emissionColor = {};
        material.snowCoverage = 0.0F;
        material.surfaceProjectionEnabled = true;
        material.surfaceProjectionObject = projection;
        override.baseTexture = nullptr;
        override.runtimeTexture = &texture;
    }
}

void DiligentFrameRenderer::drawVehicle(
    const DiligentVehicleAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion,
    std::span<const DiligentVehicleMaterialOverride> materialOverrides,
    Diligent::ITextureView* normalMap,
    std::span<const DiligentVehicleGroupTransform> groupTransforms) {
    impl_->requireActiveScene("Vehicle draw");
    asset.draw(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
               modelViewProjection, modelView, lighting, motion, materialOverrides, normalMap,
               groupTransforms);
}

std::size_t DiligentFrameRenderer::drawVehiclePass(
    const DiligentVehicleAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView, DiligentVehicleRenderPass pass,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion,
    std::span<const DiligentVehicleMaterialOverride> materialOverrides,
    Diligent::ITextureView* normalMap,
    std::span<const DiligentVehicleGroupTransform> groupTransforms) {
    impl_->requireActiveScene("Vehicle draw pass");
    return asset.drawPass(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                          modelViewProjection, modelView, pass, lighting, motion, materialOverrides,
                          normalMap, groupTransforms);
}

DiligentVehicleGroupTransform DiligentFrameRenderer::makeVehicleGroupTransform(
    std::size_t animationGroupIndex, std::uint64_t vehicleObjectId, const Matrix4& currentModelView,
    bool geometryHistoryValid, bool visible, double maximumTranslationDeltaMeters) {
    impl_->requireActiveScene("Vehicle group transform");
    if (vehicleObjectId == 0) {
        throw std::invalid_argument("Diligent vehicle motion requires a stable object identifier");
    }
    if (visible && impl_->activeMotionHistory == nullptr) {
        throw std::logic_error("Diligent vehicle group motion requires managed frame history");
    }
    const MotionDataFrame& frame = impl_->scene.frameData();
    if (!visible) {
        DiligentVehicleGroupTransform transform;
        transform.animationGroupIndex = animationGroupIndex;
        transform.modelView = currentModelView;
        transform.modelViewProjection = multiplyMatrix4(frame.currentProjection, currentModelView);
        transform.visible = false;
        return transform;
    }
    return DiligentVehicleGroupTransform::fromMotionHistory(
        animationGroupIndex, frame, *impl_->activeMotionHistory,
        {vehicleObjectId, static_cast<std::uint64_t>(animationGroupIndex)}, currentModelView,
        geometryHistoryValid, maximumTranslationDeltaMeters);
}

} // namespace openbus::rendering
