#pragma once

#include "map/collision/MapCollisionBuilder.h"

#include <cstddef>
#include <map>
#include <utility>
#include <vector>

namespace openbus::map {

// Experimental CPU-only groundwork, not a physics coverage or readiness check.
// The caller must independently verify both the complete authored source inventory and each
// source build. Existing map/profile parsers and connection loading do not provide that proof:
// zero builder diagnostic counts alone are insufficient. Unverified is the safe default.
// Inventory, verified builds, connection metadata and future consumers must refer to the same
// unchanged map/asset snapshot. Geometry generation itself is outside this index's work limits.
// This class is not thread-safe; it creates no graphics or physics objects.
enum class MapRoadSourceVerification { Unverified, IndependentlyVerified };
enum class MapRoadSourceIndexState { Unreported, Unknown, Empty, Indexed };

struct MapRoadSourceQuery {
    bool globallyUnknown = true;
    // Incomplete when globallyUnknown; never a proof of collision or terrain readiness.
    std::vector<std::pair<int, int>> sources;
};

class MapRoadCollisionSourceIndex {
  public:
    using Tile = std::pair<int, int>;

    static constexpr std::size_t maxSources = 16384;
    static constexpr std::size_t maxMeshes = 65536;
    static constexpr std::size_t maxVertices = 1000000;
    static constexpr std::size_t maxIndices = 3000000;
    static constexpr std::size_t maxAssociations = 131072;
    static constexpr std::size_t maxQueryTiles = 16384;

    MapRoadCollisionSourceIndex(
        double tileSize, const std::vector<Tile>& authoredSources,
        MapRoadSourceVerification inventory = MapRoadSourceVerification::Unverified);

    // Exactly one report per inventoried source. Failed or unavailable builds should be
    // reported with a null result. Never label a build verified based on diagnostics alone.
    void report(Tile source, const MapRoadCollisionResult* result,
                MapRoadSourceVerification verification = MapRoadSourceVerification::Unverified);

    MapRoadSourceIndexState sourceState(Tile source) const;
    MapRoadSourceQuery query(Tile spatialTile) const;
    // Collects sources intersecting a caller-supplied conservative world-space rectangle.
    // Invalid, unrepresentable or oversized rectangles are globally unknown. This does not
    // compute swept-body bounds or establish terrain, scenery, residency or physics readiness.
    MapRoadSourceQuery queryBounds(double minX, double minY, double maxX, double maxY) const;

  private:
    double tileSize_;
    bool inventoryVerified_;
    bool invalid_ = false;
    std::size_t unreported_ = 0;
    std::size_t unknown_ = 0;
    std::size_t meshes_ = 0;
    std::size_t vertices_ = 0;
    std::size_t indices_ = 0;
    std::size_t associations_ = 0;
    std::map<Tile, MapRoadSourceIndexState> sources_;
    std::map<Tile, std::vector<Tile>> bySpatialTile_;
};

} // namespace openbus::map
