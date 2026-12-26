#include "app/render/detail/DiligentFrameRendererImpl.h"

namespace openbus::rendering {

void DiligentFrameRenderer::setMapLights(std::span<const MapPointLight> activeLights,
                                         const Matrix4& view,
                                         const std::array<double, 3>& cameraWorldPosition,
                                         double strength, std::size_t maximumLights) {
    impl_->requireActiveScene("Map-light update");
    const std::vector<DiligentPointLight> lights = buildDiligentMapPointLights(
        activeLights, view, cameraWorldPosition, strength, maximumLights);
    impl_->scene.meshes().setPointLights(impl_->frame.immediateContext(), lights);
}

void DiligentFrameRenderer::setSpotLights(std::span<const DiligentSpotLight> activeLights) {
    impl_->requireActiveScene("Spotlight update");
    if (std::any_of(activeLights.begin(), activeLights.end(), [&](const auto& light) {
            return light.shadowValid &&
                   (impl_->spotlightShadowMaps == nullptr ||
                    light.shadowMapIndex >= impl_->spotlightShadowMaps->capacity());
        })) {
        throw std::invalid_argument("Diligent spotlight refers to an unavailable shadow-map layer");
    }
    auto& meshes = impl_->scene.meshes();
    meshes.setSpotlightShadowMapView(impl_->spotlightShadowMaps != nullptr
                                         ? &impl_->spotlightShadowMaps->shaderResourceView()
                                         : nullptr);
    meshes.setSpotLights(impl_->frame.immediateContext(), activeLights);
}

void DiligentFrameRenderer::setSpotLightsWithShadows(
    std::span<const DiligentSpotLight> activeLights,
    std::span<const DiligentSpotlightShadowBinding> shadowBindings, const Matrix4& cameraView,
    float minimumNdcZ) {
    impl_->requireActiveScene("Shadowed spotlight update");
    std::vector<DiligentSpotLight> lights(activeLights.begin(), activeLights.end());
    applyDiligentSpotlightShadowBindings(lights, shadowBindings, cameraView, minimumNdcZ);
    setSpotLights(lights);
}

void DiligentFrameRenderer::setVehicleSpotLights(std::span<const VehicleSpotlight> viewSpaceLights,
                                                 std::size_t maximumLights) {
    impl_->requireActiveScene("Vehicle spotlight update");
    const std::vector<DiligentSpotLight> lights =
        openbus::app::vehicle::makeDiligentVehicleSpotLights(viewSpaceLights, maximumLights);
    setSpotLights(lights);
}

void DiligentFrameRenderer::setVehicleSpotLightsWithShadows(
    std::span<const VehicleSpotlight> viewSpaceLights,
    std::span<const DiligentSpotlightShadowBinding> shadowBindings, const Matrix4& cameraView,
    std::size_t maximumLights, float minimumNdcZ) {
    impl_->requireActiveScene("Shadowed vehicle spotlight update");
    const std::vector<DiligentSpotLight> lights =
        openbus::app::vehicle::makeDiligentVehicleSpotLights(viewSpaceLights, maximumLights);
    setSpotLightsWithShadows(lights, shadowBindings, cameraView, minimumNdcZ);
}

} // namespace openbus::rendering
