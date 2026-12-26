#include "render/map/MapSceneLoader.h"

#include "core/Utf8Path.h"
#include "map/geometry/MapSceneryGeometry.h"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace openbus::rendering {

void MapSceneLoader::configureGroundTextures() {
    if (map.groundTextures.empty()) {
        throw std::runtime_error("Map has no [groundtex] records");
    }
    if (centerTileIndex >= map.tiles.size()) {
        throw std::runtime_error("Map spawn references an invalid tile index");
    }
    if (groundTextureIndex >= map.groundTextures.size()) {
        throw std::runtime_error("Map ground-texture preview references an invalid [groundtex] "
                                 "index");
    }
}

void MapSceneLoader::validateGroundTextures() {
    const char* groundTextureOverride = openbus::getEnvironment("OPENBUS_MAP_GROUNDTEX");
    const bool uniformGroundTexturePreview =
        groundTextureOverride != nullptr && *groundTextureOverride != '\0';
    const std::size_t baseGroundTextureIndex = uniformGroundTexturePreview ? groundTextureIndex : 0;
    const std::filesystem::path texturePath =
        groundTexturePath(map, omsiRoot, map.groundTextures[baseGroundTextureIndex].texturePath);
    if (uniformGroundTexturePreview) {
        gameLog.Log("Map base-ground-texture preview override: [groundtex] index=" +
                    std::to_string(groundTextureIndex) +
                    ", path=" + openbus::pathToUtf8(texturePath) + "; applied uniformly.");
    } else {
        gameLog.Log("Map base-ground-texture: [groundtex] index=0, path=" +
                    openbus::pathToUtf8(texturePath) + "; per-tile ground-texture masks enabled.");
    }
    terrainByCoordinate.reserve(map.tiles.size());
    const openbus::map::MapTileReference& center = map.tiles[centerTileIndex];
    gameLog.Log("Map loading started: root=" + openbus::pathToUtf8(map.rootPath) +
                ", tiles=" + std::to_string(map.tiles.size()) +
                ", render tiles load on demand, render visibility=" +
                std::to_string(static_cast<int>(MAP_VISIBILITY_RADIUS_METERS)) +
                " m, spawn=" + tileLabel(center.x, center.y) + ".");
}

bool MapSceneLoader::loadTerrainTiles(const std::unordered_set<std::uint64_t>& tileKeys,
                                      const openbus::map::MapTileCoordinate& priorityCenter,
                                      bool waitForCompletion) {
    const auto terrainLoadStart = std::chrono::steady_clock::now();
    std::size_t terrainTilesVisited = 0;
    std::size_t terrainTilesLoaded = 0;
    bool terrainChanged = false;
    {
        TraceScope phase("map", "MapRenderer.loadActiveTerrainTiles");
        std::vector<const openbus::map::MapTileReference*> prioritizedTerrainTiles;
        prioritizedTerrainTiles.reserve(tileKeys.size());
        for (const std::uint64_t key : tileKeys) {
            const auto tileReference = terrainTileReferences_.find(key);
            if (tileReference != terrainTileReferences_.end() &&
                !loadedTerrainTileKeys.contains(key)) {
                prioritizedTerrainTiles.push_back(tileReference->second);
            }
        }
        const auto tileDistanceSquared = [&](const auto* tile) {
            const long long x = static_cast<long long>(tile->x) - priorityCenter.first;
            const long long y = static_cast<long long>(tile->y) - priorityCenter.second;
            return x * x + y * y;
        };
        std::sort(prioritizedTerrainTiles.begin(), prioritizedTerrainTiles.end(),
                  [&](const auto* left, const auto* right) {
                      const long long leftDistance = tileDistanceSquared(left);
                      const long long rightDistance = tileDistanceSquared(right);
                      return leftDistance != rightDistance
                                 ? leftDistance < rightDistance
                                 : std::pair{left->x, left->y} < std::pair{right->x, right->y};
                  });
        constexpr std::size_t maxPendingTerrainPreparations = 8;
        for (const openbus::map::MapTileReference* tileReference : prioritizedTerrainTiles) {
            const openbus::map::MapTileReference& tile = *tileReference;
            const std::uint64_t key = tileKey(tile.x, tile.y);
            ++terrainTilesVisited;
            if (!tile.hasTerrainFile) {
                loadedTerrainTileKeys.insert(key);
                recordSkipped(skipped, "listed map tiles without a .terrain sidecar",
                              tileLabel(tile.x, tile.y) + " " +
                                  openbus::pathToUtf8(tile.textPath.filename()));
                terrainChanged = true;
                continue;
            }
            if (!tilePreparationRetryReady(key)) {
                continue;
            }
            auto request = pendingTerrainRequests.find(key);
            if (request == pendingTerrainRequests.end() &&
                (waitForCompletion ||
                 pendingTerrainRequests.size() < maxPendingTerrainPreparations)) {
                const std::filesystem::path terrainPath = tile.terrainPath;
                request = pendingTerrainRequests
                              .emplace(key, assetRequests_->submit([terrainPath] {
                                  TraceScope preparationTrace(
                                      "map", "MapSceneLoader.prepareTerrainTile.work");
                                  PreparedTerrainTile prepared;
                                  prepared.grid = openbus::map::loadTerrainGrid(terrainPath);
                                  return prepared;
                              }))
                              .first;
            }
            if (request == pendingTerrainRequests.end()) {
                continue;
            }
            if (waitForCompletion) {
                request->second.wait();
            } else if (request->second.wait_for(std::chrono::seconds(0)) !=
                       std::future_status::ready) {
                continue;
            }
            if (!waitForCompletion && terrainTilesLoaded >= 1) {
                continue;
            }
            PreparedTerrainTile prepared;
            try {
                prepared = request->second.get();
            } catch (...) {
                const std::exception_ptr error = std::current_exception();
                pendingTerrainRequests.erase(request);
                recordTilePreparationFailure(key, true, "terrain preparation", tile.terrainPath,
                                             error, waitForCompletion);
                continue;
            }
            pendingTerrainRequests.erase(request);
            tilePreparationFailures.erase(key);
            gameLog.Trace("Map terrain tile " + std::to_string(terrainTilesVisited) + ": " +
                          openbus::pathToUtf8(tile.terrainPath) +
                          "; terrain tiles loaded=" + std::to_string(impl_->terrainBuffers.size()) +
                          ", elapsed=" + std::to_string(elapsedMilliseconds(terrainLoadStart)) +
                          " ms.");
            const auto [terrain, inserted] =
                terrainByCoordinate.emplace(key, std::move(prepared.grid));
            static_cast<void>(inserted);
            static_cast<void>(terrain);
            Impl::TileBuffer buffer;
            buffer.tileX = tile.x;
            buffer.tileY = tile.y;
            impl_->terrainBuffers.push_back(buffer);
            ++impl_->terrainTilesByTile[tileKey(buffer.tileX, buffer.tileY)];
            loadedTerrainTileKeys.insert(key);
            terrainChanged = true;
            ++terrainTilesLoaded;
        }
    }
    if (terrainTilesVisited > 0 || terrainTilesLoaded > 0) {
        gameLog.Debug("Map active terrain load progress: " + std::to_string(terrainTilesVisited) +
                      " tiles visited, " + std::to_string(terrainTilesLoaded) + " loaded, " +
                      std::to_string(impl_->terrainBuffers.size()) + " total terrain tiles in " +
                      std::to_string(elapsedMilliseconds(terrainLoadStart)) + " ms.");
    }
    return terrainChanged;
}

std::optional<double> MapSceneLoader::sampleTerrainHeight(int tileX, int tileY, double localX,
                                                          double localY) const {
    const auto found = terrainByCoordinate.find(tileKey(tileX, tileY));
    const auto* grid =
        found != terrainByCoordinate.end() ? &found->second : sceneryPlacementTerrain(tileX, tileY);
    if (grid == nullptr) {
        return std::nullopt;
    }
    return openbus::map::sampleMapTerrainHeight(*grid, localX, localY, map.coordinates.tileSize);
}

std::optional<std::array<double, 3>> MapSceneLoader::sampleTerrainNormal(double worldX,
                                                                         double worldY) const {
    const int tileX = static_cast<int>(std::floor(worldX / map.coordinates.tileSize));
    const int tileY = static_cast<int>(std::floor(worldY / map.coordinates.tileSize));
    const auto found = terrainByCoordinate.find(tileKey(tileX, tileY));
    const auto* grid =
        found != terrainByCoordinate.end() ? &found->second : sceneryPlacementTerrain(tileX, tileY);
    if (grid == nullptr) {
        return std::nullopt;
    }
    const double localX = worldX - static_cast<double>(tileX) * map.coordinates.tileSize;
    const double localY = worldY - static_cast<double>(tileY) * map.coordinates.tileSize;
    return openbus::map::sampleMapTerrainNormal(*grid, localX, localY, map.coordinates.tileSize);
}

const openbus::map::TerrainGrid* MapSceneLoader::sceneryPlacementTerrain(int tileX,
                                                                         int tileY) const {
    const auto key = tileKey(tileX, tileY);
    const auto existing = sceneryPlacementTerrain_.find(key);
    if (existing != sceneryPlacementTerrain_.end()) {
        return &existing->second;
    }
    const auto reference = terrainTileReferences_.find(key);
    if (reference == terrainTileReferences_.end() || !reference->second->hasTerrainFile ||
        unavailableSceneryPlacementTerrain_.contains(key)) {
        return nullptr;
    }
    try {
        auto [it, inserted] = sceneryPlacementTerrain_.emplace(
            key, openbus::map::loadTerrainGrid(reference->second->terrainPath));
        (void)inserted;
        return &it->second;
    } catch (const std::exception& error) {
        unavailableSceneryPlacementTerrain_.insert(key);
        gameLog.Warning("Could not load terrain for scenery placement in " +
                        tileLabel(tileX, tileY) + ": " + error.what());
        return nullptr;
    }
}

} // namespace openbus::rendering
