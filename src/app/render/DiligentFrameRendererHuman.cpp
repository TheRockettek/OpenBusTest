#include "app/render/detail/DiligentFrameRendererImpl.h"

namespace openbus::rendering {

void DiligentFrameRenderer::drawHuman(const DiligentHumanSubmesh& submesh,
                                      Diligent::ITextureView& fallbackTexture,
                                      const Matrix4& modelViewProjection,
                                      const HumanBonePalette& currentPose,
                                      const HumanBonePalette* previousPose, bool seated,
                                      const DiligentLightingParameters& lighting,
                                      const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Human draw");
    submesh.draw(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                 modelViewProjection, currentPose, previousPose, seated, lighting, motion);
}

void DiligentFrameRenderer::drawHumanAsset(
    const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView,
    const HumanBonePalette& currentPose, const HumanBonePalette* previousPose, bool seated,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Human asset draw");
    asset.draw(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
               modelViewProjection, modelView, currentPose, previousPose, seated, lighting, motion);
}

std::size_t DiligentFrameRenderer::drawHumanAssetPass(
    const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView,
    const HumanBonePalette& currentPose, const HumanBonePalette* previousPose, bool seated,
    DiligentHumanRenderPass pass, const DiligentLightingParameters& lighting,
    const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Human asset pass");
    return asset.drawPass(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                          modelViewProjection, modelView, currentPose, previousPose, seated, pass,
                          lighting, motion);
}

void DiligentFrameRenderer::prepareHumanAsset(
    std::string_view modelKey, std::uint64_t sourceGeneration, const HumanMeshGeometry& geometry,
    const std::unordered_map<int, std::shared_ptr<const Image>>& textures,
    const std::unordered_map<int, DiligentMaterialState>& materials) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot prepare a Diligent human asset during scene drawing");
    }
    std::string key = normalizeHumanAssetKey(modelKey);
    auto existing = impl_->humanAssets.find(key);
    if (existing != impl_->humanAssets.end() &&
        existing->second.sourceGeneration == sourceGeneration) {
        return;
    }

    auto asset = std::make_unique<DiligentHumanAsset>(impl_->frame.device(), geometry, textures,
                                                      materials, sourceGeneration);
    Impl::HumanAssetRecord record;
    record.asset = std::move(asset);
    record.sourceGeneration = sourceGeneration;
    impl_->humanAssets.insert_or_assign(std::move(key), std::move(record));
}

bool DiligentFrameRenderer::humanAssetCurrent(std::string_view modelKey,
                                              std::uint64_t sourceGeneration) const {
    const auto existing = impl_->humanAssets.find(normalizeHumanAssetKey(modelKey));
    return existing != impl_->humanAssets.end() &&
           existing->second.sourceGeneration == sourceGeneration;
}

const DiligentHumanAsset* DiligentFrameRenderer::humanAsset(std::string_view modelKey) const {
    const auto existing = impl_->humanAssets.find(normalizeHumanAssetKey(modelKey));
    return existing != impl_->humanAssets.end() ? existing->second.asset.get() : nullptr;
}

std::size_t DiligentFrameRenderer::retainHumanAssets(std::span<const std::string> modelKeys) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot evict Diligent human assets during scene drawing");
    }
    std::unordered_set<std::string> retainedKeys;
    retainedKeys.reserve(modelKeys.size());
    for (const std::string& modelKey : modelKeys) {
        retainedKeys.insert(normalizeHumanAssetKey(modelKey));
    }
    const std::size_t previousSize = impl_->humanAssets.size();
    std::erase_if(impl_->humanAssets, [&retainedKeys](const auto& entry) {
        return !retainedKeys.contains(entry.first);
    });
    return previousSize - impl_->humanAssets.size();
}

DiligentHumanDrawResult DiligentFrameRenderer::drawHumanPlacement(
    const DiligentHumanAsset& asset, const Matrix4& worldTransform, double boundingRadius,
    Diligent::ITextureView& fallbackTexture, DiligentHumanPoseKey poseKey,
    MotionObjectKey motionKey, const HumanBonePalette& currentPose, bool seated,
    const DiligentLightingParameters& lighting, bool geometryHistoryValid, bool visible,
    DiligentHumanRenderPass pass) {
    impl_->requireActiveScene("Human placement draw");
    if (!isValidHumanPass(pass)) {
        throw std::invalid_argument("Diligent human render pass is invalid");
    }
    if (poseKey.objectId == 0 || motionKey.isStatic() || poseKey.objectId != motionKey.object ||
        poseKey.subObjectId != motionKey.subObject) {
        throw std::invalid_argument(
            "Diligent human pose and motion keys must identify the same object");
    }
    if (!std::isfinite(boundingRadius) || boundingRadius < 0.0) {
        throw std::invalid_argument(
            "Diligent human placement radius must be finite and non-negative");
    }
    if (!std::all_of(worldTransform.begin(), worldTransform.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent human placement transform must be finite");
    }
    if (!visible || asset.submeshes().empty()) {
        return {};
    }
    const MotionDataFrame& frame = impl_->scene.frameData();
    const Matrix4 modelView = multiplyMatrix4(frame.currentView, worldTransform);
    const std::array<double, 4> center = transformPoint(modelView, {0.0, 0.0, 0.0, 1.0});
    const double transformScale =
        (std::max)({std::hypot(worldTransform[0], worldTransform[1], worldTransform[2]),
                    std::hypot(worldTransform[4], worldTransform[5], worldTransform[6]),
                    std::hypot(worldTransform[8], worldTransform[9], worldTransform[10])});
    const double viewRadius = boundingRadius * transformScale;
    if (!std::isfinite(transformScale) || !std::isfinite(viewRadius) ||
        !std::all_of(center.begin(), center.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent human placement bounds exceed numeric range");
    }
    if (sphereOutsideFrustum(buildReversedZViewFrustum(frame.currentProjection), center,
                             viewRadius)) {
        DiligentHumanDrawResult result;
        result.culled = true;
        return result;
    }
    const Matrix4 modelViewProjection = multiplyMatrix4(frame.currentProjection, modelView);
    return drawHumanAssetWithHistory(asset, fallbackTexture, modelViewProjection, modelView,
                                     poseKey, motionKey, currentPose, seated, lighting,
                                     geometryHistoryValid, pass);
}

DiligentHumanDrawResult DiligentFrameRenderer::drawHumanAssetWithHistory(
    const DiligentHumanAsset& asset, Diligent::ITextureView& fallbackTexture,
    const Matrix4& modelViewProjection, const Matrix4& modelView, DiligentHumanPoseKey poseKey,
    MotionObjectKey motionKey, const HumanBonePalette& currentPose, bool seated,
    const DiligentLightingParameters& lighting, bool geometryHistoryValid,
    DiligentHumanRenderPass pass) {
    impl_->requireActiveScene("Human asset history draw");
    if (!isValidHumanPass(pass)) {
        throw std::invalid_argument("Diligent human render pass is invalid");
    }
    DiligentHumanDrawResult result;
    if (asset.submeshes().empty()) {
        return result;
    }
    if (!asset.hasSubmeshesForPass(pass)) {
        return result;
    }
    try {
        const DiligentHumanPoseHistoryResult poseHistory =
            impl_->humanPoseHistory.recordRenderedPose(poseKey, currentPose, geometryHistoryValid,
                                                       seated, asset.sourceGeneration());
        result.poseHistoryValid = poseHistory.historyValid;
        std::optional<DiligentMotionParameters> motion;
        if (impl_->activeMotionHistory != nullptr) {
            MotionTransform transform = impl_->activeMotionHistory->previousModelView(
                modelView, motionKey, geometryHistoryValid);
            transform.valid = transform.valid && poseHistory.historyValid;
            motion = DiligentMotionParameters::fromHistory(impl_->scene.frameData(), transform);
            result.motionHistoryValid = motion->historyValid;
        }
        const std::size_t submeshesDrawn =
            asset.drawPass(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                           modelViewProjection, modelView, currentPose, poseHistory.previousPose,
                           seated, pass, lighting, motion ? &*motion : nullptr);
        result.drawn = submeshesDrawn != 0;
    } catch (...) {
        impl_->humanPoseHistory.invalidate();
        if (impl_->activeMotionHistory != nullptr) {
            impl_->activeMotionHistory->invalidate();
        }
        impl_->invalidateMotionHistoryOnNextFrame = true;
        throw;
    }
    return result;
}

DiligentMotionRenderTargets& DiligentFrameRenderer::targets() noexcept {
    return impl_->scene.targets();
}

DiligentColorFilter DiligentFrameRenderer::defaultColorFilter() const noexcept {
    return impl_->defaultColorFilter;
}

} // namespace openbus::rendering
