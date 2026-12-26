#pragma once

#include "app/map/DiligentMapBridgeTypes.h"

namespace openbus::app {

enum class DiligentMapTileViewPass : std::uint8_t {
    Terrain,
    OpaqueRoads,
    CutoutRoads,
    Water,
    TransparentRoads,
};

enum class DiligentMapMainViewPass : std::uint8_t {
    All,
    Opaque,
    Transparent,
};

struct DiligentMapMainViewDrawResult {
    std::size_t terrainBatches = 0;
    std::size_t opaqueRoadBatches = 0;
    std::size_t cutoutRoadBatches = 0;
    std::size_t waterBatches = 0;
    std::size_t transparentRoadBatches = 0;
};

// Gather opaque/cutout terrain and road casters for one spotlight depth layer.
// Water and transparent road materials do not cast into the production opaque shadow pass.
[[nodiscard]] std::vector<openbus::rendering::DiligentShadowCaster>
buildDiligentMapTileShadowCasters(const openbus::rendering::DiligentMapTileSet& tiles,
                                  double tileSize, const openbus::rendering::Matrix4& view,
                                  const openbus::rendering::Matrix4& lightClipFromView);
[[nodiscard]] std::vector<openbus::rendering::DiligentShadowCaster>
buildDiligentMapTileShadowCasters(const openbus::rendering::DiligentMapTileAsset& tile,
                                  double tileSize, const openbus::rendering::Matrix4& view,
                                  const openbus::rendering::Matrix4& lightClipFromView);
void appendDiligentMapTileShadowCasters(
    const openbus::rendering::DiligentMapTileAsset& tile, double tileSize,
    const openbus::rendering::Matrix4& view, const openbus::rendering::Matrix4& lightClipFromView,
    std::vector<openbus::rendering::DiligentShadowCaster>& casters);

// Submit the main-view tile phases using the frame host's current matrices and motion history.
[[nodiscard]] DiligentMapMainViewDrawResult
drawDiligentMapMainView(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                        Diligent::ITextureView& fallbackTexture,
                        const openbus::rendering::DiligentLightingParameters& lighting = {},
                        DiligentMapMainViewPass pass = DiligentMapMainViewPass::All,
                        const openbus::rendering::DiligentMapWeather* weather = nullptr);

// Submit one map-tile phase with the supplied view. The caller owns pass ordering and
// secondary-view temporal history; these draws intentionally do not update main-view history.
std::size_t drawDiligentMapTilesInView(
    const openbus::rendering::DiligentMapTileSet& tiles,
    openbus::rendering::DiligentTexturedMeshRenderer& meshes, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const openbus::rendering::Matrix4& viewProjection,
    DiligentMapTileViewPass pass,
    const openbus::rendering::DiligentMaterialState* materialOverride = nullptr,
    const openbus::rendering::DiligentLightingParameters& lighting = {},
    const openbus::rendering::DiligentMapWeather* weather = nullptr);

template <typename MapSource>
DiligentMapStreamingUpdate
updateDiligentMapTiles(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                       const MapSource& mapSource, double worldX, double worldY, int radius) {
    DiligentMapStreamingUpdate update;
    frameRenderer.configureMapSkyTexture(mapSource.mapDefinition(), mapSource.omsiRoot());
    const auto roadConnections = mapSource.roadConnectionIndex();
    if (!roadConnections) {
        return update;
    }

    update.roadIndexReady = true;
    openbus::rendering::TraceScope requestTrace("map", "updateDiligentMapTiles.requestWindow");
    update.scheduledTiles = frameRenderer.requestMapTileWindow(
        mapSource.mapDefinition(), worldX, worldY, radius, mapSource.omsiRoot(),
        mapSource.baseGroundTextureIndex(), roadConnections);
    requestTrace.finish();
    openbus::rendering::TraceScope publishTrace("map",
                                                "updateDiligentMapTiles.publishAndRetireTiles");
    update.publishedTiles = frameRenderer.publishReadyMapTiles();
    update.removedTiles = frameRenderer.removeInactiveMapTiles();
    publishTrace.finish();
    return update;
}

// MapRenderer exposes its active radius so the Diligent request stays aligned with production
// tile selection instead of duplicating the renderer's streaming policy at each call site.
template <typename MapSource>
DiligentMapStreamingUpdate
updateDiligentMapTiles(openbus::rendering::DiligentFrameRenderer& frameRenderer,
                       const MapSource& mapSource, double worldX, double worldY) {
    return updateDiligentMapTiles(frameRenderer, mapSource, worldX, worldY,
                                  mapSource.activeTileRadius());
}

// Borrowed placement paths and the asset root must remain valid while snapshots are used.
// Call outside scene submission after MapRenderer has updated its active window.

} // namespace openbus::app
