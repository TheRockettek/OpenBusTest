#pragma once

#include "assets/TextureLoader.h"
#include "config/ModelConfigTypes.h"
#include "render/diligent/DiligentTexturedMesh.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <variant>
#include <vector>

namespace Diligent {
struct IRenderDevice;
}

namespace gli {
class texture;
}

namespace openbus::rendering {

class DiligentTexture2D;
class DiligentTexture2DArray;
class DiligentRuntimeTexture2D;

using DiligentVehicleTextureSource =
    std::variant<std::monostate, std::shared_ptr<const Image>, std::shared_ptr<const CompressedDds>,
                 std::shared_ptr<const gli::texture>>;

struct DiligentVehicleAuxiliaryTextureSources {
    DiligentVehicleTextureSource lightMap;
    DiligentVehicleTextureSource nightMap;
    DiligentVehicleTextureSource transMap;
    DiligentVehicleTextureSource detailMap;
    DiligentVehicleTextureSource freeMap;
    DiligentVehicleTextureSource textMap;
    DiligentVehicleTextureSource environmentMap;
    DiligentVehicleTextureSource environmentMaskMap;
    DiligentVehicleTextureSource normalMap;
};

struct DiligentVehicleAuxiliaryTextures {
    std::shared_ptr<DiligentTexture2D> lightMap;
    std::shared_ptr<DiligentTexture2D> nightMap;
    std::shared_ptr<DiligentTexture2D> transMap;
    std::shared_ptr<DiligentTexture2D> detailMap;
    std::shared_ptr<DiligentTexture2D> freeMap;
    std::shared_ptr<DiligentTexture2D> textMap;
    std::shared_ptr<DiligentTexture2D> environmentMap;
    std::shared_ptr<DiligentTexture2D> environmentMaskMap;
    std::shared_ptr<DiligentTexture2D> normalMap;
};

struct DiligentVehicleBatchSource {
    int materialIndex = 0;
    std::span<const ModelVertex> vertices;
    DiligentVehicleTextureSource texture;
    DiligentMaterialState material;
    std::span<const std::shared_ptr<const Image>> textureArrayLayers;
    DiligentVehicleAuxiliaryTextureSources auxiliaryTextures;
    std::shared_ptr<const gli::texture> compressedTextureArray;
    std::size_t animationGroupIndex = 0;
    std::size_t sourceBatchIndex = 0;
    bool castsShadow = false;
};

struct DiligentVehicleSubmesh {
    int materialIndex = 0;
    std::size_t sourceBatchIndex = 0;
    bool castsShadow = false;
    std::size_t vertexCount = 0;
    std::array<double, 3> localCenter = {};
    std::unique_ptr<DiligentTexturedMesh> mesh;
    std::shared_ptr<DiligentTexture2D> texture;
    std::shared_ptr<DiligentTexture2DArray> textureArray;
    DiligentVehicleAuxiliaryTextures auxiliaryTextures;
    DiligentVehicleAuxiliaryTextureSources auxiliaryTextureSources;
    DiligentMaterialState material;
    std::size_t animationGroupIndex = 0;

    // Runtime script textures can be supplied through the optional material override.
    void draw(DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
              Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
              const DiligentMaterialState* materialOverride = nullptr,
              Diligent::ITextureView* baseTextureOverride = nullptr,
              const DiligentLightingParameters& lighting = {},
              const DiligentMotionParameters* motion = nullptr,
              Diligent::ITextureView* normalMap = nullptr) const;
};

struct DiligentVehicleMaterialOverride {
    int materialIndex = 0;
    const DiligentMaterialState* material = nullptr;
    Diligent::ITextureView* baseTexture = nullptr;
    const DiligentRuntimeTexture2D* runtimeTexture = nullptr;
    const DiligentRuntimeTexture2D* freeMapTexture = nullptr;
    const DiligentRuntimeTexture2D* textMapTexture = nullptr;
    const DiligentRuntimeTexture2D* transMapTexture = nullptr;
    std::optional<std::size_t> animationGroupIndex;
    std::optional<std::size_t> sourceBatchIndex;
};

struct DiligentVehicleGroupTransform {
    std::size_t animationGroupIndex = 0;
    Matrix4 modelViewProjection = {};
    Matrix4 modelView = {};
    bool visible = true;
    bool isGroundShadow = false;
    // Omitted values inherit the draw call's lighting and motion state.
    std::optional<DiligentLightingParameters> lighting;
    std::optional<DiligentMotionParameters> motion;

    [[nodiscard]] static DiligentVehicleGroupTransform fromMotionHistory(
        std::size_t animationGroupIndex, const MotionDataFrame& frame, MotionHistory& history,
        MotionObjectKey objectKey, const Matrix4& currentModelView,
        bool geometryHistoryValid = true,
        double maximumTranslationDeltaMeters = std::numeric_limits<double>::infinity());
    [[nodiscard]] static DiligentVehicleGroupTransform fromAnimationsAndHistory(
        std::size_t animationGroupIndex, const MotionDataFrame& frame, MotionHistory& history,
        MotionObjectKey objectKey, const Matrix4& parentModelView,
        std::span<const ModelAnimation> animations, std::span<const double> animationAmounts,
        bool geometryHistoryValid = true,
        double maximumTranslationDeltaMeters = std::numeric_limits<double>::infinity());
};

enum class DiligentVehicleRenderPass : std::uint8_t {
    All,
    Opaque,
    // Writes depth for near-opaque texels in blended materials without changing color.
    NearOpaqueDepth,
    Transparent,
};

class DiligentVehicleAsset;

// Valid only while its asset, transforms and material overrides remain unchanged.
class DiligentVehicleDrawPlan final {
    friend class DiligentVehicleAsset;
    const DiligentVehicleAsset* asset_ = nullptr;
    std::vector<std::size_t> opaqueOrder_;
    std::vector<std::size_t> nearOpaqueDepthOrder_;
    std::vector<std::size_t> transparentOrder_;
    std::vector<const DiligentVehicleMaterialOverride*> selectedOverrides_;
    std::vector<const DiligentVehicleGroupTransform*> selectedTransforms_;
};

struct DiligentVehicleAnimationGroupInput {
    std::size_t animationGroupIndex = 0;
    std::optional<std::size_t> parentAnimationGroupIndex;
    std::span<const ModelAnimation> animations;
    std::span<const double> animationAmounts;
    bool geometryHistoryValid = true;
};

// Composes a vehicle's animation-group hierarchy and records stable per-group motion history.
// Parent groups must be included in the input, even when they have no animated submeshes.
std::vector<DiligentVehicleGroupTransform> buildDiligentVehicleGroupTransforms(
    std::span<const DiligentVehicleAnimationGroupInput> groups, const MotionDataFrame& frame,
    MotionHistory& history, std::uint64_t vehicleObjectId, const Matrix4& parentModelView,
    double maximumTranslationDeltaMeters = std::numeric_limits<double>::infinity());

// Uploads vehicle geometry and sorts blended triangles per view at draw time.
// The caller retains animation state and supplies transforms/history per animation group.
// OPENBUS_VEHICLE_TRANSFORM_PALETTE=1 opts new assets into a bounded Vulkan
// two-part prototype; unsupported state and auxiliary views use individual draws.
class DiligentVehicleAsset final {
  public:
    DiligentVehicleAsset(Diligent::IRenderDevice& device,
                         std::span<const DiligentVehicleBatchSource> batches,
                         bool generateMipmaps = false, double textureScale = 1.0);

    // Replace changed auxiliary texture bindings while retaining the existing meshes.
    // Batch identity and vertex counts must remain stable.
    void synchronizeAuxiliaryTextures(Diligent::IRenderDevice& device,
                                      std::span<const DiligentVehicleBatchSource> batches,
                                      bool generateMipmaps = false, double textureScale = 1.0);

    [[nodiscard]] std::span<const DiligentVehicleSubmesh> submeshes() const noexcept;

    [[nodiscard]] std::vector<DiligentShadowCaster>
    shadowCasters(const Matrix4& lightClipFromView, const Matrix4& modelView,
                  std::span<const DiligentVehicleGroupTransform> groupTransforms = {},
                  std::span<const DiligentVehicleMaterialOverride> materialOverrides = {}) const;

    // Opaque batches retain source order; blended batches are submitted back-to-front.
    // modelView must include the same object transform used by modelViewProjection.
    void draw(DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
              Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
              const Matrix4& modelView, const DiligentLightingParameters& lighting = {},
              const DiligentMotionParameters* motion = nullptr,
              std::span<const DiligentVehicleMaterialOverride> materialOverrides = {},
              Diligent::ITextureView* normalMap = nullptr,
              std::span<const DiligentVehicleGroupTransform> groupTransforms = {},
              DiligentVehicleRenderPass pass = DiligentVehicleRenderPass::All) const;
    // Returns actual draw submissions, which can be fewer than source batches.
    [[nodiscard]] std::size_t
    drawPass(DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
             Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
             const Matrix4& modelView, DiligentVehicleRenderPass pass,
             const DiligentLightingParameters& lighting = {},
             const DiligentMotionParameters* motion = nullptr,
             std::span<const DiligentVehicleMaterialOverride> materialOverrides = {},
             Diligent::ITextureView* normalMap = nullptr,
             std::span<const DiligentVehicleGroupTransform> groupTransforms = {},
             bool allowVehiclePalette = true) const;

    // Prepare once after all view-specific transforms and overrides are finalized, then reuse
    // for the view's passes. Referenced inputs must not be modified or destroyed until the last
    // prepared pass completes.
    [[nodiscard]] DiligentVehicleDrawPlan
    prepareDrawPlan(const Matrix4& modelView,
                    std::span<const DiligentVehicleMaterialOverride> materialOverrides = {},
                    std::span<const DiligentVehicleGroupTransform> groupTransforms = {}) const;
    [[nodiscard]] std::size_t drawPreparedPass(
        DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
        Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
        const Matrix4& modelView, DiligentVehicleRenderPass pass,
        const DiligentVehicleDrawPlan& plan, const DiligentLightingParameters& lighting = {},
        const DiligentMotionParameters* motion = nullptr,
        Diligent::ITextureView* normalMap = nullptr, bool allowVehiclePalette = true) const;

  private:
    [[nodiscard]] DiligentVehicleDrawPlan
    prepareDrawPlan(const Matrix4& modelView,
                    std::span<const DiligentVehicleMaterialOverride> materialOverrides,
                    std::span<const DiligentVehicleGroupTransform> groupTransforms,
                    bool includeTransparentOrder) const;
    std::vector<DiligentVehicleSubmesh> submeshes_;
    // Non-overlapping adjacent source pairs; absent entries always use individual draws.
    std::vector<std::unique_ptr<DiligentTexturedMesh>> palettePairs_;
    mutable bool paletteDrawDisabled_ = false;
};

} // namespace openbus::rendering
