#pragma once

#include "app/map/DiligentMapBridgeTypes.h"

namespace openbus::app {

template <typename MapSource>
void uploadDiligentMapLights(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                             const MapSource& mapSource, const openbus::rendering::Matrix4& view,
                             const std::array<double, 3>& cameraWorldPosition, double strength,
                             std::size_t maximumLights) {
    const auto activeLights = mapSource.activeSceneryLights();
    frameRenderer.setMapLights(activeLights, view, cameraWorldPosition, strength, maximumLights);
}

// Mirrors the production map-light policy: light output fades with environment brightness and
// clears stale lights when the weather system has no brightness value.
template <typename MapSource>
void uploadDiligentMapLightsForEnvironment(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                                           const MapSource& mapSource,
                                           const openbus::rendering::Matrix4& view,
                                           const std::array<double, 3>& cameraWorldPosition,
                                           std::optional<double> environmentBrightness,
                                           std::size_t maximumLights) {
    uploadDiligentMapLights(
        frameRenderer, mapSource, view, cameraWorldPosition,
        openbus::rendering::mapLightStrengthForEnvironmentBrightness(environmentBrightness),
        maximumLights);
}

// Configure the caller-owned renderer for an auxiliary view without changing main-view lights.
template <typename MapSource>
std::size_t uploadDiligentMapLightsInView(openbus::rendering::DiligentTexturedMeshRenderer& meshes,
                                          Diligent::IDeviceContext& context,
                                          const MapSource& mapSource,
                                          const openbus::rendering::Matrix4& view,
                                          const std::array<double, 3>& cameraWorldPosition,
                                          double strength, std::size_t maximumLights) {
    const auto activeLights = mapSource.activeSceneryLights();
    const auto viewLights = openbus::rendering::buildDiligentMapPointLights(
        activeLights, view, cameraWorldPosition, strength, maximumLights);
    meshes.setPointLights(context, viewLights);
    return viewLights.size();
}

template <typename MapSource>
std::size_t uploadDiligentMapLightsInViewForEnvironment(
    openbus::rendering::DiligentTexturedMeshRenderer& meshes, Diligent::IDeviceContext& context,
    const MapSource& mapSource, const openbus::rendering::Matrix4& view,
    const std::array<double, 3>& cameraWorldPosition, std::optional<double> environmentBrightness,
    std::size_t maximumLights) {
    return uploadDiligentMapLightsInView(
        meshes, context, mapSource, view, cameraWorldPosition,
        openbus::rendering::mapLightStrengthForEnvironmentBrightness(environmentBrightness),
        maximumLights);
}

} // namespace openbus::app
