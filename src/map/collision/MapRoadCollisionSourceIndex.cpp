#include "map/collision/MapRoadCollisionSourceIndex.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>

namespace openbus::map {
namespace {

bool finiteDouble(double value) {
    // Floating-point optimizations may assume std::isfinite is always true.
    static_assert(sizeof(double) == sizeof(std::uint64_t) &&
                  std::numeric_limits<double>::is_iec559);
    constexpr std::uint64_t exponentMask = 0x7ff0000000000000ULL;
    return (std::bit_cast<std::uint64_t>(value) & exponentMask) != exponentMask;
}

// Pad the geometry-derived bounds by a whole tile to cover rounding of both division and
// tile boundary construction. This padding does not substitute for the geometry bounds.
bool tileBound(double coordinate, double tileSize, bool lower, int& out) {
    const double quotient = coordinate / tileSize;
    if (!finiteDouble(quotient)) {
        return false;
    }
    const double tile = std::floor(quotient);
    if (tile <= static_cast<double>((std::numeric_limits<int>::min)()) ||
        tile >= static_cast<double>((std::numeric_limits<int>::max)())) {
        return false;
    }
    out = static_cast<int>(tile) + (lower ? -1 : 1);
    return true;
}

} // namespace

MapRoadCollisionSourceIndex::MapRoadCollisionSourceIndex(double tileSize,
                                                         const std::vector<Tile>& authoredSources,
                                                         MapRoadSourceVerification inventory)
    : tileSize_(tileSize),
      inventoryVerified_(inventory == MapRoadSourceVerification::IndependentlyVerified) {
    if (!finiteDouble(tileSize_) || tileSize_ <= 0.0 || authoredSources.size() > maxSources) {
        invalid_ = true;
        return;
    }
    for (const Tile& source : authoredSources) {
        if (!sources_.emplace(source, MapRoadSourceIndexState::Unreported).second) {
            invalid_ = true;
        }
    }
    unreported_ = sources_.size();
}

void MapRoadCollisionSourceIndex::report(Tile source, const MapRoadCollisionResult* result,
                                         MapRoadSourceVerification verification) {
    const auto found = sources_.find(source);
    if (found == sources_.end() || found->second != MapRoadSourceIndexState::Unreported) {
        invalid_ = true;
        return;
    }
    --unreported_;
    ++unknown_;
    found->second = MapRoadSourceIndexState::Unknown;
    if (invalid_ || verification != MapRoadSourceVerification::IndependentlyVerified ||
        result == nullptr || result->splineSourceTile != source || result->tilesVisited != 1 ||
        result->skippedProfiles != 0 || result->skippedSplines != 0 ||
        result->failedSurfaceHeightMaps != 0 || result->profilesWithCollisionInputIssues != 0 ||
        result->malformedSplineChainOffsets != 0 || result->unsupportedTileSections != 0 ||
        result->tileInputDiagnostics != 0 || result->profilesWithUnsupportedDirectives != 0 ||
        !result->connectionIndexFinalized || result->connectionInputIssues != 0 ||
        result->unresolvedConnections != 0 || result->sceneryCollisionObjectsAdded != 0 ||
        result->sceneryCollisionMeshesMissing != 0 || !result->poles.empty() ||
        result->meshes.size() > maxMeshes - meshes_) {
        return;
    }
    meshes_ += result->meshes.size();
    if (result->meshes.empty()) {
        if (result->splineSectionsAdded == 0) {
            found->second = MapRoadSourceIndexState::Empty;
            --unknown_;
        }
        return;
    }
    if (result->splineSectionsAdded == 0) {
        return;
    }

    double minX = 0.0;
    double minY = 0.0;
    double maxX = 0.0;
    double maxY = 0.0;
    bool haveBounds = false;
    for (const StaticCollisionMesh& mesh : result->meshes) {
        if (mesh.vertices.empty() || mesh.vertices.size() % 3 != 0 || mesh.indices.empty() ||
            mesh.indices.size() % 3 != 0 || mesh.vertices.size() / 3 > maxVertices - vertices_ ||
            mesh.indices.size() > maxIndices - indices_) {
            return;
        }
        const std::size_t vertexCount = mesh.vertices.size() / 3;
        vertices_ += vertexCount;
        indices_ += mesh.indices.size();
        for (std::size_t i = 0; i < mesh.vertices.size(); i += 3) {
            const double x = mesh.vertices[i];
            const double y = mesh.vertices[i + 1];
            const double z = mesh.vertices[i + 2];
            if (!finiteDouble(x) || !finiteDouble(y) || !finiteDouble(z)) {
                return;
            }
            if (!haveBounds) {
                minX = maxX = x;
                minY = maxY = y;
                haveBounds = true;
            } else {
                minX = std::min(minX, x);
                minY = std::min(minY, y);
                maxX = std::max(maxX, x);
                maxY = std::max(maxY, y);
            }
        }
        for (const int index : mesh.indices) {
            if (index < 0 || static_cast<std::size_t>(index) >= vertexCount) {
                return;
            }
        }
    }

    int startX, startY, endX, endY;
    if (!tileBound(minX, tileSize_, true, startX) || !tileBound(minY, tileSize_, true, startY) ||
        !tileBound(maxX, tileSize_, false, endX) || !tileBound(maxY, tileSize_, false, endY)) {
        return;
    }
    const auto width = static_cast<std::uint64_t>(static_cast<std::int64_t>(endX) - startX) + 1;
    const auto height = static_cast<std::uint64_t>(static_cast<std::int64_t>(endY) - startY) + 1;
    const std::size_t remaining = maxAssociations - associations_;
    if (width > remaining || height > remaining / width) {
        return;
    }
    associations_ += static_cast<std::size_t>(width * height);
    for (std::int64_t y = startY; y <= endY; ++y) {
        for (std::int64_t x = startX; x <= endX; ++x) {
            bySpatialTile_[{static_cast<int>(x), static_cast<int>(y)}].push_back(source);
        }
    }
    found->second = MapRoadSourceIndexState::Indexed;
    --unknown_;
}

MapRoadSourceIndexState MapRoadCollisionSourceIndex::sourceState(Tile source) const {
    const auto found = sources_.find(source);
    return found == sources_.end() ? MapRoadSourceIndexState::Unknown : found->second;
}

MapRoadSourceQuery MapRoadCollisionSourceIndex::query(Tile spatialTile) const {
    MapRoadSourceQuery result;
    result.globallyUnknown = invalid_ || !inventoryVerified_ || unreported_ != 0 || unknown_ != 0;
    const auto found = bySpatialTile_.find(spatialTile);
    if (found != bySpatialTile_.end()) {
        result.sources = found->second;
    }
    return result;
}

MapRoadSourceQuery MapRoadCollisionSourceIndex::queryBounds(double minX, double minY, double maxX,
                                                            double maxY) const {
    MapRoadSourceQuery result;
    int startX, startY, endX, endY;
    if (invalid_ || !finiteDouble(minX) || !finiteDouble(minY) || !finiteDouble(maxX) ||
        !finiteDouble(maxY) || minX > maxX || minY > maxY ||
        !tileBound(minX, tileSize_, true, startX) || !tileBound(minY, tileSize_, true, startY) ||
        !tileBound(maxX, tileSize_, false, endX) || !tileBound(maxY, tileSize_, false, endY)) {
        return result;
    }
    const auto width = static_cast<std::uint64_t>(static_cast<std::int64_t>(endX) - startX) + 1;
    const auto height = static_cast<std::uint64_t>(static_cast<std::int64_t>(endY) - startY) + 1;
    if (width > maxQueryTiles || height > maxQueryTiles / width) {
        return result;
    }
    std::set<Tile> uniqueSources;
    for (std::int64_t y = startY; y <= endY; ++y) {
        for (std::int64_t x = startX; x <= endX; ++x) {
            const auto found = bySpatialTile_.find({static_cast<int>(x), static_cast<int>(y)});
            if (found != bySpatialTile_.end()) {
                uniqueSources.insert(found->second.begin(), found->second.end());
            }
        }
    }
    result.globallyUnknown = !inventoryVerified_ || unreported_ != 0 || unknown_ != 0;
    result.sources.assign(uniqueSources.begin(), uniqueSources.end());
    return result;
}

} // namespace openbus::map
