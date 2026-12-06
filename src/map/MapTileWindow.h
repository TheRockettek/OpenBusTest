#pragma once

#include "map/MapConfigLoader.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace openbus::map {

using MapTileCoordinate = std::pair<int, int>;

struct MapTileWindowRings {
    std::vector<MapTileCoordinate> nearTiles;
    std::vector<MapTileCoordinate> distantTiles;
};

inline int mapWorldTile(double coordinate, double tileSize = OMSI_TILE_SIZE_METERS) {
    if (!std::isfinite(coordinate)) {
        throw std::invalid_argument("Map tile position must be finite");
    }
    if (!std::isfinite(tileSize) || tileSize <= 0.0) {
        throw std::invalid_argument("Map tile size must be finite and positive");
    }
    const double tile = std::floor(coordinate / tileSize);
    if (tile < static_cast<double>(std::numeric_limits<int>::min()) ||
        tile > static_cast<double>(std::numeric_limits<int>::max())) {
        throw std::out_of_range("Map position exceeds tile coordinates");
    }
    return static_cast<int>(tile);
}

inline bool mapTileWithinRadius(int x, int y, int centerX, int centerY, int radius) {
    return radius >= 0 && std::abs(static_cast<long long>(x) - centerX) <= radius &&
           std::abs(static_cast<long long>(y) - centerY) <= radius;
}

inline std::vector<MapTileCoordinate>
selectMapTilesWithinRadius(const std::vector<MapTileCoordinate>& mapTiles, double worldX,
                           double worldY, int radius, double tileSize = OMSI_TILE_SIZE_METERS) {
    if (radius < 0) {
        throw std::invalid_argument("Map tile window radius must not be negative");
    }
    const int centerX = mapWorldTile(worldX, tileSize);
    const int centerY = mapWorldTile(worldY, tileSize);
    std::vector<MapTileCoordinate> selected;
    selected.reserve(mapTiles.size());
    for (const MapTileCoordinate& tile : mapTiles) {
        if (mapTileWithinRadius(tile.first, tile.second, centerX, centerY, radius)) {
            selected.push_back(tile);
        }
    }
    std::sort(selected.begin(), selected.end());
    selected.erase(std::unique(selected.begin(), selected.end()), selected.end());
    return selected;
}

inline MapTileWindowRings selectMapTileWindowRings(const std::vector<MapTileCoordinate>& mapTiles,
                                                   double worldX, double worldY, int nearRadius,
                                                   int outerRadius,
                                                   double tileSize = OMSI_TILE_SIZE_METERS) {
    if (nearRadius < 0 || outerRadius < nearRadius) {
        throw std::invalid_argument("Map tile window radii must be non-negative and ordered");
    }
    MapTileWindowRings rings;
    rings.nearTiles = selectMapTilesWithinRadius(mapTiles, worldX, worldY, nearRadius, tileSize);
    const std::vector<MapTileCoordinate> outerTiles =
        selectMapTilesWithinRadius(mapTiles, worldX, worldY, outerRadius, tileSize);
    for (const MapTileCoordinate& tile : outerTiles) {
        if (!std::binary_search(rings.nearTiles.begin(), rings.nearTiles.end(), tile)) {
            rings.distantTiles.push_back(tile);
        }
    }
    return rings;
}

} // namespace openbus::map
