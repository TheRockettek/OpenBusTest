#pragma once

#include "map/collision/MapCollisionBuilder.h"

#include <optional>

namespace openbus::map {

std::optional<MapPoleCollision> makeMapPoleCollision(const MapSceneryCollisionObject& object,
                                                     const MapDefinition& map, int tileX,
                                                     int tileY);
void appendSceneryCollisionForTile(StaticCollisionMesh& tileMesh,
                                   const MapSceneryCollisionIndex& index, int tileX, int tileY,
                                   MapRoadCollisionResult& result, const MapDefinition& map);

} // namespace openbus::map
