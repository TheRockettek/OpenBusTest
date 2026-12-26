#include "render/diligent/DiligentMapTileSet.h"

#include "assets/TextureAssetLoader.h"
#include "core/AssetPath.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"
#include "config/TextureSurfaceConfigLoader.h"
#include "map/geometry/MapRoadRenderGeometry.h"
#include "render/MaterialConstants.h"
#include "render/math/MatrixMath.h"
#include "render/diligent/DiligentSceneLighting.h"
#include "render/diligent/DiligentTexture2D.h"
#include "render/map/SharedMapTextureImages.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <charconv>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>

namespace openbus::rendering {
namespace {

constexpr std::size_t distantTerrainMaximumIntervals = 16;
constexpr std::size_t preparedTileTextureBudgetBytes = std::size_t{64} << 20;
std::mutex tileTextureDecodeMutex;

std::size_t textureAssetBytes(const TextureAsset& asset) {
    std::size_t bytes = asset.image.rgba.size();
    if (asset.compressedDds) {
        for (const auto& level : asset.compressedDds->levels) {
            bytes += level.size();
        }
    }
    if (asset.compressedTexture) {
        bytes += asset.compressedTexture->size();
    }
    return bytes;
}

DiligentMapPreparedTextures
prepareTileTexturesImpl(std::span<const DiligentMapTerrainLayerSource> layers,
                        const DiligentMapWaterSource& water,
                        std::span<const openbus::map::RoadMeshGeometry> roads) {
    TraceScope trace("filesystem", "DiligentMapTileSet.prepareTextures");
    DiligentMapPreparedTextures result;
    std::unordered_set<std::filesystem::path> attempted;
    std::size_t retainedBytes = 0;
    bool budgetExceeded = false;
    const auto prepare = [&](const std::filesystem::path& path) {
        if (path.empty()) {
            return;
        }
        const auto normalized = path.lexically_normal();
        if (!attempted.insert(normalized).second) {
            return;
        }
        if (retainedBytes == preparedTileTextureBudgetBytes) {
            budgetExceeded = true;
            return;
        }
        std::lock_guard lock(tileTextureDecodeMutex);
        auto asset = std::make_shared<TextureAsset>();
        if (!loadTextureAsset(normalized, *asset)) {
            throw std::runtime_error("Failed to load Diligent texture asset: " +
                                     openbus::pathToUtf8(normalized));
        }
        const std::size_t bytes = textureAssetBytes(*asset);
        if (bytes > preparedTileTextureBudgetBytes - retainedBytes) {
            budgetExceeded = true;
            return;
        }
        retainedBytes += bytes;
        result.textures.emplace(normalized, std::move(asset));
    };
    for (const auto& layer : layers) {
        prepare(layer.texturePath);
        prepare(layer.transMapPath);
        prepare(layer.detailMapPath);
        prepare(layer.nightMapPath);
    }
    prepare(water.texturePath);
    prepare(water.normalMapPath);
    prepare(water.environmentMapPath);
    SharedMapTextureImages seasonalPathCache;
    for (const auto& road : roads) {
        if (road.texturePath.empty()) {
            continue;
        }
        const auto path = road.texturePath.lexically_normal();
        prepare(path);
        const auto seasonalPaths = seasonalPathCache.seasonalPaths(path);
        if (seasonalPaths) {
            result.seasonalPaths.emplace(path, *seasonalPaths);
            for (const auto& seasonalPath : *seasonalPaths) {
                prepare(seasonalPath);
            }
        }
    }
    if (budgetExceeded) {
        textureLog.Warning("Diligent map tile texture preparation exceeded its 64 MiB limit; "
                           "remaining textures will be loaded on the render thread");
    }
    return result;
}

std::filesystem::path resolveMapTexturePath(const std::filesystem::path& mapRoot,
                                            const std::filesystem::path& omsiRoot,
                                            const std::string& configuredPath) {
    TraceScope trace("filesystem", "DiligentMapTileSet.resolveMapTexturePath");
    std::string normalized = configuredPath;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    const std::filesystem::path relative = openbus::pathFromUtf8(normalized);
    std::filesystem::path mapRelative;
    auto component = relative.begin();
    if (component != relative.end() && openbus::pathToUtf8(*component) == "maps") {
        ++component;
        if (component != relative.end()) {
            ++component;
        }
        for (; component != relative.end(); ++component) {
            mapRelative /= *component;
        }
    }
    const std::array<std::filesystem::path, 3> candidates = {
        mapRoot / relative, omsiRoot / relative,
        mapRelative.empty() ? std::filesystem::path{} : mapRoot / mapRelative};
    for (const std::filesystem::path& candidate : candidates) {
        if (candidate.empty()) {
            continue;
        }
        const std::filesystem::path resolved = openbus::assets::resolveTexturePath(candidate);
        if (std::filesystem::is_regular_file(resolved)) {
            return resolved;
        }
    }
    throw std::runtime_error("Could not resolve Diligent map ground texture: " + configuredPath);
}

std::filesystem::path resolveOptionalMapTexturePath(const std::filesystem::path& path) {
    TraceScope trace("filesystem", "DiligentMapTileSet.resolveOptionalMapTexturePath");
    if (path.empty()) {
        return {};
    }
    const std::filesystem::path resolved = openbus::assets::resolveTexturePath(path);
    return std::filesystem::is_regular_file(resolved) ? resolved : std::filesystem::path{};
}

std::filesystem::path resolveSplineProfilePath(const std::filesystem::path& mapRoot,
                                               const std::filesystem::path& omsiRoot,
                                               const std::string& assetPath) {
    TraceScope trace("filesystem", "DiligentMapTileSet.resolveSplineProfilePath");
    std::string normalized = assetPath;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    const std::filesystem::path relative = openbus::pathFromUtf8(normalized);
    const std::array<std::filesystem::path, 2> candidates = {omsiRoot / relative,
                                                             mapRoot / relative};
    for (const std::filesystem::path& candidate : candidates) {
        const auto resolved = openbus::assets::resolveCaseInsensitivePath(candidate);
        if (std::filesystem::is_regular_file(resolved)) {
            return resolved;
        }
    }
    return {};
}

double projectedSortDepth(const Matrix4& viewProjection,
                          const std::array<double, 3>& worldPosition) {
    if (!std::all_of(worldPosition.begin(), worldPosition.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent map transparent geometry has invalid world position");
    }
    const double clipZ = viewProjection[2] * worldPosition[0] +
                         viewProjection[6] * worldPosition[1] +
                         viewProjection[10] * worldPosition[2] + viewProjection[14];
    const double clipW = viewProjection[3] * worldPosition[0] +
                         viewProjection[7] * worldPosition[1] +
                         viewProjection[11] * worldPosition[2] + viewProjection[15];
    if (!std::isfinite(clipZ) || !std::isfinite(clipW) || std::abs(clipW) <= 1.0e-12) {
        throw std::invalid_argument("Diligent map transparent geometry has invalid clip depth");
    }
    const double depth = clipZ / clipW;
    if (!std::isfinite(depth)) {
        throw std::invalid_argument(
            "Diligent map transparent geometry has invalid projected depth");
    }
    return depth;
}

std::string
groundTextureSignature(std::span<const openbus::map::GroundTextureDefinition> groundTextures) {
    std::string signature;
    const auto append = [&signature](const std::string& value) {
        signature += std::to_string(value.size());
        signature.push_back(':');
        signature += value;
    };
    for (const openbus::map::GroundTextureDefinition& groundTexture : groundTextures) {
        append(groundTexture.texturePath);
        append(groundTexture.detailTexturePath);
        for (const std::string& parameter : groundTexture.parameters) {
            append(parameter);
        }
    }
    return signature;
}

std::string terrainSourceSignature(const std::filesystem::path& mapRoot,
                                   const std::filesystem::path& omsiRoot,
                                   const openbus::map::MapTileReference& tile,
                                   const std::string& groundTexturesSignature,
                                   std::size_t baseGroundTextureIndex,
                                   const openbus::map::MapRoadConnectionIndex* roadConnections,
                                   bool distant) {
    std::string signature;
    const auto append = [&signature](const std::string& value) {
        signature += std::to_string(value.size());
        signature.push_back(':');
        signature += value;
    };
    const auto appendPath = [&append](const std::filesystem::path& path) {
        append(openbus::pathToUtf8(path.lexically_normal()));
    };
    appendPath(mapRoot);
    appendPath(omsiRoot);
    append(std::to_string(tile.hasTerrainFile));
    appendPath(tile.terrainPath);
    append(std::to_string(tile.hasWaterFile));
    appendPath(tile.waterPath);
    append(std::to_string(tile.hasLightmapFile));
    appendPath(tile.lightmapPath);
    append(std::to_string(baseGroundTextureIndex));
    append(distant ? "distant-terrain" : "full-detail");
    if (roadConnections != nullptr) {
        appendPath(tile.textPath);
        append(std::to_string(tile.chronoOverlayPaths.size()));
        for (const std::filesystem::path& overlayPath : tile.chronoOverlayPaths) {
            appendPath(overlayPath);
        }
        append(std::to_string(roadConnections->sourceSignature()));
    }
    signature += groundTexturesSignature;
    for (const openbus::map::MapGroundTextureSidecar& sidecar : tile.groundTextureSidecars) {
        append(sidecar.ordinalSuffix);
        appendPath(sidecar.path);
    }
    return signature;
}

void validateMotionHistoryPair(const MotionDataFrame* frame, const MotionHistory* history) {
    if ((frame == nullptr) != (history == nullptr)) {
        throw std::invalid_argument(
            "Diligent map motion requires both frame data and motion history");
    }
}

} // namespace

DiligentMapPreparedTextures
prepareDiligentMapTileTextures(std::span<const DiligentMapTerrainLayerSource> layers,
                               const DiligentMapWaterSource& water,
                               std::span<const openbus::map::RoadMeshGeometry> roads) {
    return prepareTileTexturesImpl(layers, water, roads);
}

DiligentMapTileSet::DiligentMapTileSet(Diligent::IRenderDevice& device, double tileSize,
                                       bool generateMipmaps, double textureScale)
    : DiligentMapTileSet(device, openbus::map::MapCoordinates{tileSize, false}, generateMipmaps,
                         textureScale) {}

DiligentMapTileSet::DiligentMapTileSet(Diligent::IRenderDevice& device,
                                       openbus::map::MapCoordinates coordinates,
                                       bool generateMipmaps, double textureScale)
    : device_(device), coordinates_(coordinates), generateMipmaps_(generateMipmaps),
      textureScale_(textureScale),
      prepareTextures_(parseEnabledFlag(openbus::getEnvironment("OPENBUS_ASYNC_TILE_TEXTURES"))) {
    if (!std::isfinite(coordinates_.tileSize) || coordinates_.tileSize <= 0.0) {
        throw std::invalid_argument("Map tile set size must be finite and positive");
    }
    if (!std::isfinite(textureScale_) || textureScale_ < 0.25 || textureScale_ > 1.0) {
        throw std::invalid_argument("Map texture scale must be between 0.25 and 1.0");
    }
}

void DiligentMapTileSet::requireOwnerThread() const {
    ownerThread_.requireOwnerThread(
        "Diligent map tile set must be accessed on its owning render thread");
}

DiligentMapTileSet::~DiligentMapTileSet() {
    if (!ownerThread_.isOwnerThread()) {
        textureLog.Error("Diligent map tile set must be destroyed on its owning render thread");
        std::terminate();
    }
}

std::size_t DiligentMapTileSet::TileKeyHash::operator()(
    const openbus::map::MapTileCoordinate& tile) const noexcept {
    const std::size_t xHash = std::hash<int>{}(tile.first);
    const std::size_t yHash = std::hash<int>{}(tile.second);
    return xHash ^ (yHash + static_cast<std::size_t>(0x9e3779b9U) + (xHash << 6U) + (xHash >> 2U));
}

void DiligentMapTileSet::addTile(int tileX, int tileY, const openbus::map::MapTerrainMesh* terrain,
                                 std::span<const DiligentMapTerrainLayerSource> terrainLayers,
                                 const openbus::map::MapWaterMesh* water,
                                 DiligentMapWaterSource waterSource,
                                 std::span<const DiligentMapRoadSource> roads) {
    requireOwnerThread();
    const openbus::map::MapTileCoordinate coordinate{tileX, tileY};
    if (tiles_.contains(coordinate)) {
        throw std::invalid_argument("Map tile is already present in the Diligent tile set");
    }
    auto asset = std::make_unique<DiligentMapTileAsset>(
        device_, tileX, tileY, terrain, terrainLayers, water, std::move(waterSource), roads,
        generateMipmaps_, textureScale_);
    tiles_.emplace(coordinate, std::move(asset));
}

DiligentMapTileSet::PreparedTerrainTile DiligentMapTileSet::prepareTerrainTile(
    const openbus::map::MapCoordinates& coordinates, const std::filesystem::path& mapRoot,
    const openbus::map::MapTileReference& tile, const std::filesystem::path& omsiRoot,
    std::span<const openbus::map::GroundTextureDefinition> groundTextures,
    std::size_t baseGroundTextureIndex, const openbus::map::MapRoadConnectionIndex* roadConnections,
    bool distant, bool prepareTextures) {
    TraceScope trace("filesystem", "DiligentMapTileSet.prepareTerrainTile");
    if (!tile.hasTerrainFile || tile.terrainPath.empty()) {
        throw std::invalid_argument("Diligent map terrain tile has no terrain file");
    }
    if (baseGroundTextureIndex >= groundTextures.size()) {
        throw std::out_of_range("Diligent map base ground-texture index is out of range");
    }

    const openbus::map::TerrainGrid grid = openbus::map::loadTerrainGrid(tile.terrainPath);
    PreparedTerrainTile prepared;
    prepared.tileX = tile.x;
    prepared.tileY = tile.y;
    const std::size_t sampleStride =
        distant
            ? (grid.intervals + distantTerrainMaximumIntervals - 1) / distantTerrainMaximumIntervals
            : 1;
    prepared.sourceSignature =
        terrainSourceSignature(mapRoot, omsiRoot, tile, groundTextureSignature(groundTextures),
                               baseGroundTextureIndex, roadConnections, distant);
    prepared.geometry =
        openbus::map::prepareMapTerrainMesh(grid, coordinates.tileSize, sampleStride);
    const float inverseIntervals = 1.0F / static_cast<float>(grid.intervals);
    prepared.terrainLayers.reserve(tile.groundTextureSidecars.size() + 1);

    const auto makeLayer = [&](std::size_t textureIndex) {
        const openbus::map::GroundTextureDefinition& groundTexture = groundTextures[textureIndex];
        const openbus::map::MapGroundTextureTiling tiling =
            openbus::map::mapGroundTextureTiling(groundTexture);
        DiligentMapTerrainLayerSource layer;
        layer.texturePath = resolveMapTexturePath(mapRoot, omsiRoot, groundTexture.texturePath);
        layer.material.textureScale = {
            static_cast<float>(tiling.textureRepeatsPerTile) * inverseIntervals,
            static_cast<float>(tiling.textureRepeatsPerTile) * inverseIntervals};
        if (!groundTexture.detailTexturePath.empty()) {
            layer.detailMapPath =
                resolveMapTexturePath(mapRoot, omsiRoot, groundTexture.detailTexturePath);
            layer.material.detailMapScale = {
                static_cast<float>(tiling.detailTextureRepeatsPerTile) * inverseIntervals,
                static_cast<float>(tiling.detailTextureRepeatsPerTile) * inverseIntervals};
        }
        if (tile.hasLightmapFile) {
            layer.nightMapPath = tile.lightmapPath;
            layer.material.nightMapScale = {inverseIntervals, inverseIntervals};
        }
        return layer;
    };

    prepared.terrainLayers.push_back(makeLayer(baseGroundTextureIndex));
    std::map<std::size_t, const openbus::map::MapGroundTextureSidecar*> sidecarsByIndex;
    for (const openbus::map::MapGroundTextureSidecar& sidecar : tile.groundTextureSidecars) {
        const std::optional<std::size_t> textureIndex =
            openbus::map::resolveMapGroundTextureSidecarIndex(sidecar.ordinalSuffix,
                                                              groundTextures.size());
        if (!textureIndex) {
            textureLog.Warning("Ignoring ground-texture mask with no configured layer: " +
                               openbus::pathToUtf8(sidecar.path) + " (index " +
                               sidecar.ordinalSuffix + ")");
            continue;
        }
        const auto [entry, inserted] = sidecarsByIndex.emplace(*textureIndex, &sidecar);
        if (!inserted) {
            const auto isTerminalAlias = [&](const auto& candidate) {
                std::size_t ordinal = 0;
                std::from_chars(candidate.ordinalSuffix.data(),
                                candidate.ordinalSuffix.data() + candidate.ordinalSuffix.size(),
                                ordinal);
                return ordinal == groundTextures.size();
            };
            const bool existingAlias = isTerminalAlias(*entry->second);
            const bool incomingAlias = isTerminalAlias(sidecar);
            if (existingAlias == incomingAlias) {
                throw std::invalid_argument("Diligent map terrain has duplicate ground-texture "
                                            "sidecar indices");
            }
            // A legacy terminal suffix is a fallback only. An explicit zero-based
            // layer takes precedence regardless of filesystem enumeration order.
            const auto* ignored = incomingAlias ? &sidecar : entry->second;
            textureLog.Warning("Ignoring terminal ground-texture alias because its layer has "
                               "an explicit mask: " +
                               openbus::pathToUtf8(ignored->path));
            if (existingAlias) {
                entry->second = &sidecar;
            }
        }
    }
    for (const auto& [textureIndex, sidecar] : sidecarsByIndex) {
        DiligentMapTerrainLayerSource layer = makeLayer(textureIndex);
        layer.transMapPath = sidecar->path;
        layer.material.alphaMode = DiligentAlphaMode::Blend;
        layer.material.depthMode = DiligentDepthMode::LessEqual;
        layer.material.depthWrite = false;
        layer.material.transMapScale = {inverseIntervals, inverseIntervals};
        layer.material.flipTransmapY = true;
        prepared.terrainLayers.push_back(std::move(layer));
    }

    if (!distant && tile.hasWaterFile) {
        const openbus::map::WaterData waterData = openbus::map::loadWaterData(tile.waterPath);
        prepared.water =
            openbus::map::prepareMapWaterMesh(waterData, tile.x, tile.y, coordinates.tileSize);
        prepared.waterSource.material.alphaMode = DiligentAlphaMode::Blend;
        prepared.waterSource.material.baseColor = {1.0F, 1.0F, 1.0F, 0.62F};
        prepared.waterSource.material.depthMode = DiligentDepthMode::LessEqual;
        prepared.waterSource.material.depthWrite = false;
        prepared.waterSource.material.normalMapStrength = 0.35F;
        prepared.waterSource.material.environmentStrength =
            static_cast<float>(openbus::rendering::ENVIRONMENT_MAP_OPACITY);
        prepared.waterSource.texturePath =
            resolveOptionalMapTexturePath(mapRoot / "texture" / "water.tga");
        prepared.waterSource.normalMapPath =
            resolveOptionalMapTexturePath(mapRoot / "texture" / "water_bump.bmp");
        prepared.waterSource.environmentMapPath =
            resolveOptionalMapTexturePath(mapRoot / "texture" / "water_envmap.bmp");
        if (prepared.waterSource.texturePath.empty()) {
            prepared.waterSource.material.baseColor = {0.24F, 0.48F, 0.60F, 0.62F};
        }
    }
    if (!distant && roadConnections != nullptr) {
        const openbus::map::MapTileData mapTile = openbus::map::loadMapTile(tile);
        std::vector<openbus::map::MapSplineProfile> profiles;
        std::vector<openbus::map::MapRoadSplineRenderInput> roadInputs;
        std::map<std::string, std::size_t> profileIndexes;
        profiles.reserve(mapTile.splines.size());
        roadInputs.reserve(mapTile.splines.size());
        for (const openbus::map::MapSplinePlacement& spline : mapTile.splines) {
            if (!spline.geometryValid) {
                continue;
            }
            const std::filesystem::path profilePath =
                resolveSplineProfilePath(mapRoot, omsiRoot, spline.assetPath);
            if (profilePath.empty()) {
                throw std::runtime_error("Could not resolve Diligent map spline profile: " +
                                         spline.assetPath);
            }
            const std::string profileKey = openbus::pathToUtf8(profilePath.lexically_normal());
            const auto [profileEntry, inserted] =
                profileIndexes.try_emplace(profileKey, profiles.size());
            if (inserted) {
                profiles.push_back(openbus::map::loadMapSplineProfile(profilePath));
            }
            const openbus::map::MapSplineProfile& profile = profiles[profileEntry->second];
            roadInputs.push_back(
                {spline, roadConnections->joinsFor(spline, tile.x, tile.y), profilePath, &profile});
        }
        std::map<std::string, openbus::map::RoadMeshGeometry> roadBatches =
            openbus::map::prepareMapRoadRenderBatches(tile.x, tile.y, coordinates, omsiRoot,
                                                      roadInputs);
        prepared.roadGeometry.reserve(roadBatches.size());
        for (auto& [batchKey, road] : roadBatches) {
            (void)batchKey;
            if (road.textured) {
                const auto surface =
                    openbus::config::loadTextureSurfaceConfiguration(road.texturePath);
                for (const auto& diagnostic : surface.diagnostics.entries) {
                    gameLog.Warning("Diligent road texture surface " +
                                    openbus::pathToUtf8(road.texturePath) + ":" +
                                    std::to_string(diagnostic.line) + ": " + diagnostic.message);
                }
                if (!surface.diagnostics.hasErrors()) {
                    road.supportsMoisture = surface.supportsMoisture;
                    road.weatherClassified = surface.configFound;
                }
            }
            prepared.roadGeometry.push_back(std::move(road));
        }
    }
    if (prepareTextures) {
        prepared.textures = prepareDiligentMapTileTextures(
            prepared.terrainLayers, prepared.waterSource, prepared.roadGeometry);
    }
    return prepared;
}

void DiligentMapTileSet::addPreparedTerrainTile(PreparedTerrainTile&& prepared) {
    TraceScope trace("render", "DiligentMapTileSet.publishPreparedTile");
    const openbus::map::MapTileCoordinate coordinate{prepared.tileX, prepared.tileY};
    std::vector<DiligentMapRoadSource> roadSources;
    roadSources.reserve(prepared.roadGeometry.size());
    for (const openbus::map::RoadMeshGeometry& geometry : prepared.roadGeometry) {
        DiligentMapRoadSource source;
        source.geometry = &geometry;
        source.texturePath = geometry.texturePath;
        roadSources.push_back(std::move(source));
    }
    auto asset = std::make_unique<DiligentMapTileAsset>(
        device_, prepared.tileX, prepared.tileY, &prepared.geometry, prepared.terrainLayers,
        prepared.water ? &*prepared.water : nullptr, std::move(prepared.waterSource), roadSources,
        generateMipmaps_, textureScale_, prepared.textures ? &*prepared.textures : nullptr);
    const auto existing = tiles_.find(coordinate);
    if (existing == tiles_.end()) {
        tiles_.emplace(coordinate, std::move(asset));
    } else {
        if (!terrainSourceSignatures_.contains(coordinate)) {
            throw std::invalid_argument("Cannot replace a manually added Diligent map tile");
        }
        existing->second = std::move(asset);
    }
    terrainSourceSignatures_[coordinate] = std::move(prepared.sourceSignature);
    terrainPreparationFailures_.erase(coordinate);
}

void DiligentMapTileSet::addTerrainTileFromFiles(
    const openbus::map::MapDefinition& map, const openbus::map::MapTileReference& tile,
    const std::filesystem::path& omsiRoot, std::size_t baseGroundTextureIndex,
    std::shared_ptr<const openbus::map::MapRoadConnectionIndex> roadConnections) {
    requireOwnerThread();
    if (map.coordinates.worldCoordinates != coordinates_.worldCoordinates ||
        map.coordinates.tileSize != coordinates_.tileSize) {
        throw std::invalid_argument(
            "Diligent map tile set and map definition use different coordinate systems");
    }
    PreparedTerrainTile prepared =
        prepareTerrainTile(map.coordinates, map.rootPath, tile, omsiRoot, map.groundTextures,
                           baseGroundTextureIndex, roadConnections.get(), false, prepareTextures_);
    addPreparedTerrainTile(std::move(prepared));
}

std::size_t DiligentMapTileSet::updateTerrainWindow(
    const openbus::map::MapDefinition& map, double worldX, double worldY, int radius,
    const std::filesystem::path& omsiRoot, std::size_t baseGroundTextureIndex,
    std::shared_ptr<const openbus::map::MapRoadConnectionIndex> roadConnections) {
    requireOwnerThread();
    if (map.coordinates.worldCoordinates != coordinates_.worldCoordinates ||
        map.coordinates.tileSize != coordinates_.tileSize) {
        throw std::invalid_argument(
            "Diligent map tile set and map definition use different coordinate systems");
    }

    std::vector<openbus::map::MapTileCoordinate> mapCoordinates;
    mapCoordinates.reserve(map.tiles.size());
    std::unordered_map<openbus::map::MapTileCoordinate, const openbus::map::MapTileReference*,
                       TileKeyHash>
        references;
    references.reserve(map.tiles.size());
    for (const openbus::map::MapTileReference& tile : map.tiles) {
        const openbus::map::MapTileCoordinate coordinate{tile.x, tile.y};
        if (!references.emplace(coordinate, &tile).second) {
            throw std::invalid_argument(
                "Diligent map definition contains duplicate tile coordinates");
        }
        mapCoordinates.push_back(coordinate);
    }
    const std::vector<openbus::map::MapTileCoordinate> selected =
        openbus::map::selectMapTilesWithinRadius(mapCoordinates, worldX, worldY, radius,
                                                 coordinates_.tileSize);
    std::vector<std::pair<openbus::map::MapTileCoordinate, std::string>> requestedSignatures;
    requestedSignatures.reserve(selected.size());
    const std::string groundTexturesSignature = groundTextureSignature(map.groundTextures);
    for (const openbus::map::MapTileCoordinate& coordinate : selected) {
        const openbus::map::MapTileReference& tile = *references.at(coordinate);
        if (tile.hasTerrainFile) {
            requestedSignatures.emplace_back(
                coordinate,
                terrainSourceSignature(map.rootPath, omsiRoot, tile, groundTexturesSignature,
                                       baseGroundTextureIndex, roadConnections.get(), false));
        }
    }
    for (auto failure = terrainPreparationFailures_.begin();
         failure != terrainPreparationFailures_.end();) {
        const auto requested =
            std::find_if(requestedSignatures.begin(), requestedSignatures.end(),
                         [&failure](const auto& entry) { return entry.first == failure->first; });
        if (requested == requestedSignatures.end() ||
            requested->second != failure->second.sourceSignature) {
            failure = terrainPreparationFailures_.erase(failure);
        } else {
            ++failure;
        }
    }
    queuedTerrainTiles_.clear();
    terrainWindow_ = TerrainWindowState{worldX, worldY, radius, std::move(requestedSignatures)};
    std::size_t added = 0;
    for (const openbus::map::MapTileCoordinate& coordinate : selected) {
        const openbus::map::MapTileReference& tile = *references.at(coordinate);
        if (!tile.hasTerrainFile) {
            if (terrainSourceSignatures_.contains(coordinate)) {
                removeTile(coordinate.first, coordinate.second);
            }
            continue;
        }
        const std::string sourceSignature =
            terrainSourceSignature(map.rootPath, omsiRoot, tile, groundTexturesSignature,
                                   baseGroundTextureIndex, roadConnections.get(), false);
        const auto loadedSignature = terrainSourceSignatures_.find(coordinate);
        if (tiles_.contains(coordinate) && (loadedSignature == terrainSourceSignatures_.end() ||
                                            loadedSignature->second == sourceSignature)) {
            continue;
        }
        addTerrainTileFromFiles(map, tile, omsiRoot, baseGroundTextureIndex, roadConnections);
        ++added;
    }
    updateActiveTiles(worldX, worldY, radius);
    return added;
}

std::size_t DiligentMapTileSet::requestTerrainWindow(
    const openbus::map::MapDefinition& map, double worldX, double worldY, int radius,
    const std::filesystem::path& omsiRoot, std::size_t baseGroundTextureIndex,
    std::shared_ptr<const openbus::map::MapRoadConnectionIndex> roadConnections) {
    requireOwnerThread();
    return requestTerrainWindow(map, worldX, worldY, radius, radius, omsiRoot,
                                baseGroundTextureIndex, std::move(roadConnections));
}

std::size_t DiligentMapTileSet::requestTerrainWindow(
    const openbus::map::MapDefinition& map, double worldX, double worldY, int detailRadius,
    int outerRadius, const std::filesystem::path& omsiRoot, std::size_t baseGroundTextureIndex,
    std::shared_ptr<const openbus::map::MapRoadConnectionIndex> roadConnections) {
    requireOwnerThread();
    if (map.coordinates.worldCoordinates != coordinates_.worldCoordinates ||
        map.coordinates.tileSize != coordinates_.tileSize) {
        throw std::invalid_argument(
            "Diligent map tile set and map definition use different coordinate systems");
    }
    if (detailRadius < 0 || outerRadius < detailRadius) {
        throw std::invalid_argument("Diligent map tile radii must be non-negative and ordered");
    }
    if (baseGroundTextureIndex >= map.groundTextures.size()) {
        throw std::out_of_range("Diligent map base ground-texture index is out of range");
    }

    std::vector<openbus::map::MapTileCoordinate> mapCoordinates;
    mapCoordinates.reserve(map.tiles.size());
    std::unordered_map<openbus::map::MapTileCoordinate, const openbus::map::MapTileReference*,
                       TileKeyHash>
        references;
    references.reserve(map.tiles.size());
    for (const openbus::map::MapTileReference& tile : map.tiles) {
        const openbus::map::MapTileCoordinate coordinate{tile.x, tile.y};
        if (!references.emplace(coordinate, &tile).second) {
            throw std::invalid_argument(
                "Diligent map definition contains duplicate tile coordinates");
        }
        mapCoordinates.push_back(coordinate);
    }
    const openbus::map::MapTileWindowRings rings = openbus::map::selectMapTileWindowRings(
        mapCoordinates, worldX, worldY, detailRadius, outerRadius, coordinates_.tileSize);
    const std::string groundTexturesSignature = groundTextureSignature(map.groundTextures);
    std::shared_ptr<const std::vector<openbus::map::GroundTextureDefinition>> groundTextures;

    queuedTerrainTiles_.clear();
    std::vector<std::pair<openbus::map::MapTileCoordinate, std::string>> requestedSignatures;
    requestedSignatures.reserve(rings.nearTiles.size() + rings.distantTiles.size());
    const auto requestTile = [&](const openbus::map::MapTileCoordinate& coordinate, bool distant) {
        const openbus::map::MapTileReference& tile = *references.at(coordinate);
        if (!tile.hasTerrainFile) {
            if (terrainSourceSignatures_.contains(coordinate)) {
                removeTile(coordinate.first, coordinate.second);
            }
            return;
        }
        std::shared_ptr<const openbus::map::MapRoadConnectionIndex> tileRoadConnections =
            distant ? nullptr : roadConnections;
        std::string sourceSignature =
            terrainSourceSignature(map.rootPath, omsiRoot, tile, groundTexturesSignature,
                                   baseGroundTextureIndex, tileRoadConnections.get(), distant);
        requestedSignatures.emplace_back(coordinate, sourceSignature);
        const auto loadedSignature = terrainSourceSignatures_.find(coordinate);
        if (tiles_.contains(coordinate) && (loadedSignature == terrainSourceSignatures_.end() ||
                                            loadedSignature->second == sourceSignature)) {
            return;
        }
        const auto pending = pendingTerrainTiles_.find(coordinate);
        if (pending != pendingTerrainTiles_.end() &&
            pending->second.sourceSignature == sourceSignature) {
            return;
        }
        if (!groundTextures) {
            groundTextures =
                std::make_shared<const std::vector<openbus::map::GroundTextureDefinition>>(
                    map.groundTextures);
        }
        queuedTerrainTiles_.push_back({coordinate, std::move(sourceSignature), map.coordinates,
                                       map.rootPath, tile, omsiRoot, groundTextures,
                                       std::move(tileRoadConnections), baseGroundTextureIndex,
                                       distant, prepareTextures_});
    };
    for (const openbus::map::MapTileCoordinate& coordinate : rings.nearTiles) {
        requestTile(coordinate, false);
    }
    for (const openbus::map::MapTileCoordinate& coordinate : rings.distantTiles) {
        requestTile(coordinate, true);
    }
    for (auto failure = terrainPreparationFailures_.begin();
         failure != terrainPreparationFailures_.end();) {
        const auto requested =
            std::find_if(requestedSignatures.begin(), requestedSignatures.end(),
                         [&failure](const auto& entry) { return entry.first == failure->first; });
        if (requested == requestedSignatures.end() ||
            requested->second != failure->second.sourceSignature) {
            failure = terrainPreparationFailures_.erase(failure);
        } else {
            ++failure;
        }
    }
    terrainWindow_ =
        TerrainWindowState{worldX, worldY, outerRadius, std::move(requestedSignatures)};
    const std::size_t scheduled = schedulePendingTerrainTiles();
    updateActiveTiles(worldX, worldY, outerRadius);
    return scheduled;
}

std::size_t DiligentMapTileSet::schedulePendingTerrainTiles() {
    constexpr std::size_t maxConcurrentPreparations = 4;
    std::size_t scheduled = 0;
    std::size_t deferred = 0;
    while (!queuedTerrainTiles_.empty() &&
           pendingTerrainTiles_.size() < maxConcurrentPreparations) {
        TerrainPreparationRequest request = queuedTerrainTiles_.front();
        const auto pending = pendingTerrainTiles_.find(request.coordinate);
        if (pending != pendingTerrainTiles_.end()) {
            if (pending->second.sourceSignature == request.sourceSignature) {
                queuedTerrainTiles_.pop_front();
                deferred = 0;
            } else {
                queuedTerrainTiles_.push_back(std::move(queuedTerrainTiles_.front()));
                queuedTerrainTiles_.pop_front();
                if (++deferred >= queuedTerrainTiles_.size()) {
                    break;
                }
            }
            continue;
        }
        auto failure = terrainPreparationFailures_.find(request.coordinate);
        if (failure != terrainPreparationFailures_.end()) {
            if (failure->second.sourceSignature != request.sourceSignature) {
                terrainPreparationFailures_.erase(failure);
            } else if (std::chrono::steady_clock::now() < failure->second.retryAfter) {
                queuedTerrainTiles_.push_back(std::move(queuedTerrainTiles_.front()));
                queuedTerrainTiles_.pop_front();
                if (++deferred >= queuedTerrainTiles_.size()) {
                    break;
                }
                continue;
            }
        }
        const auto loadedSignature = terrainSourceSignatures_.find(request.coordinate);
        if (tiles_.contains(request.coordinate) &&
            (loadedSignature == terrainSourceSignatures_.end() ||
             loadedSignature->second == request.sourceSignature)) {
            queuedTerrainTiles_.pop_front();
            deferred = 0;
            continue;
        }
        std::future<PreparedTerrainTile> preparation =
            std::async(std::launch::async, [request = std::move(request)]() mutable {
                return prepareTerrainTile(
                    request.coordinates, request.mapRoot, request.tile, request.omsiRoot,
                    *request.groundTextures, request.baseGroundTextureIndex,
                    request.roadConnections.get(), request.distant, request.prepareTextures);
            });
        const auto coordinate = queuedTerrainTiles_.front().coordinate;
        std::string sourceSignature = queuedTerrainTiles_.front().sourceSignature;
        pendingTerrainTiles_.emplace(
            coordinate, PendingTerrainTile{std::move(sourceSignature), std::move(preparation)});
        queuedTerrainTiles_.pop_front();
        ++scheduled;
        deferred = 0;
    }
    return scheduled;
}

std::size_t DiligentMapTileSet::publishReadyTerrainTiles(std::size_t maxPublications) {
    requireOwnerThread();
    std::unordered_map<openbus::map::MapTileCoordinate, std::string, TileKeyHash>
        requestedSignatures;
    std::vector<openbus::map::MapTileCoordinate> publicationOrder;
    if (terrainWindow_) {
        requestedSignatures.insert(terrainWindow_->sourceSignatures.begin(),
                                   terrainWindow_->sourceSignatures.end());
        publicationOrder.reserve(pendingTerrainTiles_.size());
        for (const auto& [coordinate, signature] : terrainWindow_->sourceSignatures) {
            (void)signature;
            publicationOrder.push_back(coordinate);
        }
        const int centerX =
            openbus::map::mapWorldTile(terrainWindow_->worldX, coordinates_.tileSize);
        const int centerY =
            openbus::map::mapWorldTile(terrainWindow_->worldY, coordinates_.tileSize);
        std::sort(publicationOrder.begin(), publicationOrder.end(),
                  [centerX, centerY](const auto& left, const auto& right) {
                      const auto distance = [centerX, centerY](const auto& coordinate) {
                          return std::abs(static_cast<long long>(coordinate.first) - centerX) +
                                 std::abs(static_cast<long long>(coordinate.second) - centerY);
                      };
                      const long long leftDistance = distance(left);
                      const long long rightDistance = distance(right);
                      return leftDistance != rightDistance ? leftDistance < rightDistance
                                                           : left < right;
                  });
    }
    std::unordered_set<openbus::map::MapTileCoordinate, TileKeyHash> orderedCoordinates(
        publicationOrder.begin(), publicationOrder.end());
    for (const auto& [coordinate, pending] : pendingTerrainTiles_) {
        (void)pending;
        if (orderedCoordinates.insert(coordinate).second) {
            publicationOrder.push_back(coordinate);
        }
    }

    std::size_t published = 0;
    for (const openbus::map::MapTileCoordinate& coordinate : publicationOrder) {
        auto pending = pendingTerrainTiles_.find(coordinate);
        if (pending == pendingTerrainTiles_.end()) {
            continue;
        }
        if (pending->second.preparation.wait_for(std::chrono::seconds(0)) !=
            std::future_status::ready) {
            continue;
        }
        const std::string sourceSignature = pending->second.sourceSignature;
        const auto requestedSignature = requestedSignatures.find(coordinate);
        const auto loadedSignature = terrainSourceSignatures_.find(coordinate);
        const bool shouldPublish =
            requestedSignature != requestedSignatures.end() &&
            requestedSignature->second == sourceSignature &&
            (!tiles_.contains(coordinate) || (loadedSignature != terrainSourceSignatures_.end() &&
                                              loadedSignature->second != sourceSignature));
        if (shouldPublish && published >= maxPublications) {
            continue;
        }
        std::future<PreparedTerrainTile> preparation = std::move(pending->second.preparation);
        pendingTerrainTiles_.erase(pending);
        PreparedTerrainTile prepared;
        try {
            prepared = preparation.get();
        } catch (const std::exception& error) {
            if (!shouldPublish) {
                textureLog.Warning("Discarding obsolete Diligent map tile preparation failure: " +
                                   std::string(error.what()));
                continue;
            }
            TerrainPreparationFailure& failure = terrainPreparationFailures_[coordinate];
            if (failure.sourceSignature != sourceSignature) {
                failure = TerrainPreparationFailure{sourceSignature};
            }
            failure.attempts = (std::min)(failure.attempts + 1U, 5U);
            const unsigned exponent = (std::min)(failure.attempts - 1U, 3U);
            const auto retryDelay = std::chrono::milliseconds(250U * (1U << exponent));
            failure.retryAfter = std::chrono::steady_clock::now() + retryDelay;
            throw;
        }
        if (shouldPublish && prepared.sourceSignature == sourceSignature) {
            addPreparedTerrainTile(std::move(prepared));
            ++published;
        }
    }
    schedulePendingTerrainTiles();
    if (terrainWindow_) {
        updateActiveTiles(terrainWindow_->worldX, terrainWindow_->worldY, terrainWindow_->radius);
    }
    return published;
}

bool DiligentMapTileSet::terrainWindowReady() const {
    requireOwnerThread();
    if (!terrainWindow_) {
        return false;
    }
    for (const auto& [coordinate, signature] : terrainWindow_->sourceSignatures) {
        const auto tile = tiles_.find(coordinate);
        const auto loadedSignature = terrainSourceSignatures_.find(coordinate);
        if (tile == tiles_.end() || loadedSignature == terrainSourceSignatures_.end() ||
            loadedSignature->second != signature) {
            return false;
        }
    }
    return true;
}

std::size_t DiligentMapTileSet::pendingTerrainPreparations() const {
    requireOwnerThread();
    return pendingTerrainTiles_.size() + queuedTerrainTiles_.size();
}

void DiligentMapTileSet::removeTile(int tileX, int tileY) {
    requireOwnerThread();
    const openbus::map::MapTileCoordinate coordinate{tileX, tileY};
    terrainPreparationFailures_.erase(coordinate);
    tileLastUseSequence_.erase(coordinate);
    const auto found = tiles_.find(coordinate);
    if (found == tiles_.end()) {
        terrainSourceSignatures_.erase(coordinate);
        return;
    }
    const DiligentMapTileAsset* removed = found->second.get();
    tiles_.erase(found);
    terrainSourceSignatures_.erase(coordinate);
    terrainPreparationFailures_.erase(coordinate);
    std::erase(activeTiles_, removed);
}

void DiligentMapTileSet::updateActiveTiles(double worldX, double worldY, int radius) {
    requireOwnerThread();
    std::vector<openbus::map::MapTileCoordinate> loadedCoordinates;
    loadedCoordinates.reserve(tiles_.size());
    for (const auto& [coordinate, asset] : tiles_) {
        (void)asset;
        loadedCoordinates.push_back(coordinate);
    }
    const auto selected = openbus::map::selectMapTilesWithinRadius(
        loadedCoordinates, worldX, worldY, radius, coordinates_.tileSize);
    activeTiles_.clear();
    activeTiles_.reserve(selected.size());
    ++tileUseSequence_;
    for (const auto& coordinate : selected) {
        activeTiles_.push_back(tiles_.at(coordinate).get());
        tileLastUseSequence_[coordinate] = tileUseSequence_;
    }
}

std::size_t DiligentMapTileSet::removeInactiveTiles(std::size_t maxInactiveTiles,
                                                    std::size_t maxRemovals) {
    requireOwnerThread();
    std::unordered_set<const DiligentMapTileAsset*> activeAssets(activeTiles_.begin(),
                                                                 activeTiles_.end());
    std::unordered_set<openbus::map::MapTileCoordinate, TileKeyHash> retainedCoordinates;
    if (terrainWindow_ && maxInactiveTiles > 0) {
        std::vector<openbus::map::MapTileCoordinate> loadedCoordinates;
        loadedCoordinates.reserve(tiles_.size());
        for (const auto& [coordinate, asset] : tiles_) {
            if (!activeAssets.contains(asset.get())) {
                loadedCoordinates.push_back(coordinate);
            }
        }
        const int retentionRadius = terrainWindow_->radius == (std::numeric_limits<int>::max)()
                                        ? terrainWindow_->radius
                                        : terrainWindow_->radius + 1;
        const auto nearbyCoordinates = openbus::map::selectMapTilesWithinRadius(
            loadedCoordinates, terrainWindow_->worldX, terrainWindow_->worldY, retentionRadius,
            coordinates_.tileSize);
        std::vector<openbus::map::MapTileCoordinate> recentCoordinates = nearbyCoordinates;
        std::sort(recentCoordinates.begin(), recentCoordinates.end(),
                  [this](const auto& left, const auto& right) {
                      const auto leftUse = tileLastUseSequence_.find(left);
                      const auto rightUse = tileLastUseSequence_.find(right);
                      const std::uint64_t leftSequence =
                          leftUse == tileLastUseSequence_.end() ? 0 : leftUse->second;
                      const std::uint64_t rightSequence =
                          rightUse == tileLastUseSequence_.end() ? 0 : rightUse->second;
                      return leftSequence != rightSequence ? leftSequence > rightSequence
                                                           : left < right;
                  });
        const std::size_t retainedCount = (std::min)(maxInactiveTiles, recentCoordinates.size());
        retainedCoordinates.insert(recentCoordinates.begin(),
                                   recentCoordinates.begin() +
                                       static_cast<std::ptrdiff_t>(retainedCount));
    }

    std::vector<std::pair<std::uint64_t, openbus::map::MapTileCoordinate>> evictionOrder;
    for (const auto& [coordinate, asset] : tiles_) {
        if (activeAssets.contains(asset.get()) || retainedCoordinates.contains(coordinate)) {
            continue;
        }
        const auto lastUse = tileLastUseSequence_.find(coordinate);
        evictionOrder.emplace_back(lastUse == tileLastUseSequence_.end() ? 0 : lastUse->second,
                                   coordinate);
    }
    std::sort(evictionOrder.begin(), evictionOrder.end());
    const std::size_t removalCount = (std::min)(maxRemovals, evictionOrder.size());
    for (std::size_t index = 0; index < removalCount; ++index) {
        const auto& coordinate = evictionOrder[index].second;
        tiles_.erase(coordinate);
        terrainSourceSignatures_.erase(coordinate);
        tileLastUseSequence_.erase(coordinate);
    }
    return removalCount;
}

std::size_t DiligentMapTileSet::tileCount() const {
    requireOwnerThread();
    return tiles_.size();
}

std::span<const DiligentMapTileAsset* const> DiligentMapTileSet::activeTiles() const {
    requireOwnerThread();
    return activeTiles_;
}

std::size_t DiligentMapTileSet::drawTerrain(
    DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const Matrix4& viewProjection,
    const DiligentMaterialState* materialOverride, const DiligentLightingParameters& lighting,
    const DiligentMotionParameters* motion, const MotionDataFrame* motionFrame,
    MotionHistory* motionHistory, const DiligentMapWeather* weather) const {
    requireOwnerThread();
    validateMotionHistoryPair(motionFrame, motionHistory);
    if (weather != nullptr && (!std::isfinite(weather->groundSnow) || weather->groundSnow < 0.0F ||
                               weather->groundSnow > 1.0F)) {
        throw std::invalid_argument("Diligent ground-snow coverage must be a finite fraction");
    }
    std::size_t submitted = 0;
    for (const DiligentMapTileAsset* tile : activeTiles_) {
        const Matrix4 modelViewProjection =
            tile->modelViewProjection(viewProjection, coordinates_.tileSize);
        const DiligentLightingParameters tileLighting = diligentLightingForObject(
            lighting,
            multiplyMatrix4(lighting.objectToView, tile->worldTransform(coordinates_.tileSize)));
        const std::optional<DiligentMotionParameters> tileMotion =
            motionFrame != nullptr ? std::optional<DiligentMotionParameters>(tile->motionParameters(
                                         *motionFrame, *motionHistory, coordinates_.tileSize))
                                   : std::nullopt;
        const DiligentMotionParameters* selectedMotion =
            tileMotion.has_value() ? &*tileMotion : motion;
        for (const DiligentMapMeshBatch& layer : tile->terrainLayers()) {
            DiligentMaterialState weatherMaterial;
            const DiligentMaterialState* selectedMaterial = materialOverride;
            if (weather != nullptr) {
                weatherMaterial = materialOverride != nullptr ? *materialOverride : layer.material;
                weatherMaterial.snowCoverage = 0.85F * weather->groundSnow;
                selectedMaterial = &weatherMaterial;
            }
            if (layer.draw(renderer, context, fallbackTexture, modelViewProjection,
                           selectedMaterial, nullptr, tileLighting, selectedMotion)) {
                ++submitted;
            }
        }
    }
    return submitted;
}

std::size_t DiligentMapTileSet::drawWater(
    DiligentTexturedMeshRenderer& renderer, Diligent::IDeviceContext& context,
    Diligent::ITextureView& fallbackTexture, const Matrix4& viewProjection,
    const DiligentMaterialState* materialOverride, const DiligentLightingParameters& lighting,
    const DiligentMotionParameters* motion, const MotionDataFrame* motionFrame,
    MotionHistory* motionHistory) const {
    requireOwnerThread();
    validateMotionHistoryPair(motionFrame, motionHistory);

    struct WaterTile {
        const DiligentMapTileAsset* tile = nullptr;
        double projectedDepth = 0.0;
    };
    std::vector<WaterTile> visibleWater;
    visibleWater.reserve(activeTiles_.size());
    for (const DiligentMapTileAsset* tile : activeTiles_) {
        if (tile->water() == nullptr) {
            continue;
        }
        const double centerX = (static_cast<double>(tile->tileX()) + 0.5) * coordinates_.tileSize;
        const double centerY = (static_cast<double>(tile->tileY()) + 0.5) * coordinates_.tileSize;
        const double depth =
            projectedSortDepth(viewProjection, {centerX, centerY, tile->water()->meanHeight});
        visibleWater.push_back({tile, depth});
    }
    std::sort(visibleWater.begin(), visibleWater.end(),
              [](const WaterTile& first, const WaterTile& second) {
                  if (first.projectedDepth != second.projectedDepth) {
                      return first.projectedDepth > second.projectedDepth;
                  }
                  return std::pair{first.tile->tileX(), first.tile->tileY()} <
                         std::pair{second.tile->tileX(), second.tile->tileY()};
              });

    std::size_t submitted = 0;
    for (const WaterTile& water : visibleWater) {
        const Matrix4 modelViewProjection =
            water.tile->modelViewProjection(viewProjection, coordinates_.tileSize);
        const DiligentLightingParameters tileLighting = diligentLightingForObject(
            lighting, multiplyMatrix4(lighting.objectToView,
                                      water.tile->worldTransform(coordinates_.tileSize)));
        const std::optional<DiligentMotionParameters> tileMotion =
            motionFrame != nullptr
                ? std::optional<DiligentMotionParameters>(water.tile->motionParameters(
                      *motionFrame, *motionHistory, coordinates_.tileSize))
                : std::nullopt;
        const DiligentMotionParameters* selectedMotion =
            tileMotion.has_value() ? &*tileMotion : motion;
        if (water.tile->water()->draw(renderer, context, fallbackTexture, modelViewProjection,
                                      materialOverride, nullptr, tileLighting, selectedMotion)) {
            ++submitted;
        }
    }
    return submitted;
}

std::size_t DiligentMapTileSet::drawRoads(
    DiligentMapRoadPass pass, DiligentTexturedMeshRenderer& renderer,
    Diligent::IDeviceContext& context, Diligent::ITextureView& fallbackTexture,
    const Matrix4& viewProjection, const DiligentMaterialState* materialOverride,
    const DiligentLightingParameters& lighting, const DiligentMotionParameters* motion,
    const MotionDataFrame* motionFrame, MotionHistory* motionHistory,
    const DiligentMapWeather* weather) const {
    requireOwnerThread();
    validateMotionHistoryPair(motionFrame, motionHistory);
    const std::optional<std::size_t> seasonalTextureIndex =
        weather != nullptr ? std::optional<std::size_t>(diligentMapRoadTextureSeasonIndex(*weather))
                           : std::nullopt;

    struct RoadSubmission {
        const DiligentMapTileAsset* tile = nullptr;
        const DiligentMapMeshBatch* batch = nullptr;
        double projectedDepth = 0.0;
        std::size_t sourceOrder = 0;
    };
    std::vector<RoadSubmission> submissions;
    std::size_t sourceOrder = 0;
    for (const DiligentMapTileAsset* tile : activeTiles_) {
        for (const DiligentMapMeshBatch& road : tile->roads()) {
            const bool passMatches = (pass == DiligentMapRoadPass::Opaque &&
                                      road.material.alphaMode == DiligentAlphaMode::Opaque) ||
                                     (pass == DiligentMapRoadPass::Cutout &&
                                      road.material.alphaMode == DiligentAlphaMode::Cutout) ||
                                     (pass == DiligentMapRoadPass::Transparent &&
                                      road.material.alphaMode == DiligentAlphaMode::Blend);
            if (!passMatches || !road.mesh) {
                ++sourceOrder;
                continue;
            }
            double projectedDepth = 0.0;
            if (pass == DiligentMapRoadPass::Transparent) {
                const double fallbackX =
                    (static_cast<double>(tile->tileX()) + 0.5) * coordinates_.tileSize;
                const double fallbackY =
                    (static_cast<double>(tile->tileY()) + 0.5) * coordinates_.tileSize;
                const double centerX = road.hasSortCenter ? road.sortCenter[0] : fallbackX;
                const double centerY = road.hasSortCenter ? road.sortCenter[1] : fallbackY;
                const double centerZ = road.hasSortCenter ? road.sortCenter[2] : road.meanHeight;
                projectedDepth = projectedSortDepth(viewProjection, {centerX, centerY, centerZ});
            }
            submissions.push_back({tile, &road, projectedDepth, sourceOrder++});
        }
    }
    if (pass == DiligentMapRoadPass::Transparent) {
        std::sort(
            submissions.begin(), submissions.end(),
            [](const RoadSubmission& first, const RoadSubmission& second) {
                if (first.projectedDepth != second.projectedDepth) {
                    return first.projectedDepth > second.projectedDepth;
                }
                return std::tuple{first.tile->tileX(), first.tile->tileY(), first.sourceOrder} <
                       std::tuple{second.tile->tileX(), second.tile->tileY(), second.sourceOrder};
            });
    }

    std::size_t submitted = 0;
    DiligentMaterialState selectedMaterial;
    for (const RoadSubmission& road : submissions) {
        const DiligentMaterialState* material = materialOverride;
        Diligent::ITextureView* textureOverride = nullptr;
        if (materialOverride != nullptr || weather != nullptr) {
            selectedMaterial =
                materialOverride != nullptr ? *materialOverride : road.batch->material;
            if (weather != nullptr) {
                selectedMaterial = applyDiligentRoadWeather(std::move(selectedMaterial),
                                                            road.batch->weatherClassified,
                                                            road.batch->supportsMoisture, *weather);
            }
            selectedMaterial.alphaMode = road.batch->material.alphaMode;
            material = &selectedMaterial;
        }
        if (seasonalTextureIndex.has_value()) {
            const auto selectSeasonalTexture = [&](std::size_t index) {
                if (index >= road.batch->seasonalTextures.size()) {
                    return static_cast<Diligent::ITextureView*>(nullptr);
                }
                const auto& texture = road.batch->seasonalTextures[index];
                return texture ? &texture->shaderResourceView() : nullptr;
            };
            textureOverride = selectSeasonalTexture(*seasonalTextureIndex);
            if (textureOverride == nullptr && *seasonalTextureIndex == 5) {
                textureOverride = selectSeasonalTexture(weather->seasonIndex);
            }
            if (textureOverride == nullptr && weather->seasonIndex == 4) {
                textureOverride = selectSeasonalTexture(3);
            }
        }
        const Matrix4 modelViewProjection =
            road.tile->modelViewProjection(viewProjection, coordinates_.tileSize);
        const DiligentLightingParameters tileLighting = diligentLightingForObject(
            lighting, multiplyMatrix4(lighting.objectToView,
                                      road.tile->worldTransform(coordinates_.tileSize)));
        const std::optional<DiligentMotionParameters> tileMotion =
            motionFrame != nullptr
                ? std::optional<DiligentMotionParameters>(road.tile->motionParameters(
                      *motionFrame, *motionHistory, coordinates_.tileSize))
                : std::nullopt;
        const DiligentMotionParameters* selectedMotion =
            tileMotion.has_value() ? &*tileMotion : motion;
        if (road.batch->draw(renderer, context, fallbackTexture, modelViewProjection, material,
                             textureOverride, tileLighting, selectedMotion)) {
            ++submitted;
        }
    }
    return submitted;
}

} // namespace openbus::rendering
