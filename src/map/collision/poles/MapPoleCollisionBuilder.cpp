#include "map/collision/MapCollisionBuilder.h"
#include "map/collision/MapCollisionBuilderInternal.h"

#include "assets/CollisionMesh.h"
#include "map/geometry/MapSceneryPlacement.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace openbus::map {
namespace {

std::uint64_t tileKey(int x, int y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32U) |
           static_cast<std::uint32_t>(y);
}

bool isUsablePoleCollisionTriangle(const openbus::rendering::ParsedObj& mesh,
                                   const openbus::rendering::ObjTriangle& triangle) {
    if (!openbus::assets::isUsableCollisionTriangle(mesh, triangle)) {
        return false;
    }
    const auto& a = mesh.positions[static_cast<std::size_t>(triangle.indices[0].position - 1)];
    const auto& b = mesh.positions[static_cast<std::size_t>(triangle.indices[1].position - 1)];
    const auto& c = mesh.positions[static_cast<std::size_t>(triangle.indices[2].position - 1)];
    const std::array<double, 3> ab = {b.x - a.x, b.y - a.y, b.z - a.z};
    const std::array<double, 3> ac = {c.x - a.x, c.y - a.y, c.z - a.z};
    const std::array<double, 3> cross = {ab[1] * ac[2] - ab[2] * ac[1],
                                         ab[2] * ac[0] - ab[0] * ac[2],
                                         ab[0] * ac[1] - ab[1] * ac[0]};
    const double area = std::hypot(cross[0], cross[1], cross[2]);
    return std::isfinite(area) && area > 0.0;
}

} // namespace

std::optional<MapPoleCollision> makeMapPoleCollision(const MapSceneryCollisionObject& object,
                                                     const MapDefinition& map, int tileX,
                                                     int tileY) {
    if (!object.poleCrash.has_value()) {
        return std::nullopt;
    }
    // Lamp arms and signs can extend far beyond the shaft. Fit the horizontal
    // center and width to the lowest fifth of the collision geometry.
    const double lowerLimit = std::lerp(object.localBounds[2], object.localBounds[5], 0.2);
    std::array<double, 4> shaftBounds = {
        std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
        std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
    for (const auto& mesh : object.meshes) {
        for (const auto& triangle : mesh->triangles) {
            if (!isUsablePoleCollisionTriangle(*mesh, triangle)) {
                continue;
            }
            for (const auto& index : triangle.indices) {
                const auto& vertex = mesh->positions[static_cast<std::size_t>(index.position - 1)];
                if (vertex.z <= lowerLimit) {
                    shaftBounds[0] = std::min(shaftBounds[0], vertex.x);
                    shaftBounds[1] = std::min(shaftBounds[1], vertex.y);
                    shaftBounds[2] = std::max(shaftBounds[2], vertex.x);
                    shaftBounds[3] = std::max(shaftBounds[3], vertex.y);
                }
            }
        }
    }
    const std::array<double, 3> localBottom = {(shaftBounds[0] + shaftBounds[2]) * 0.5,
                                               (shaftBounds[1] + shaftBounds[3]) * 0.5,
                                               object.localBounds[2]};
    const std::array<double, 3> localTop = {localBottom[0], localBottom[1], object.localBounds[5]};
    const auto bottomOffset = transformMapSceneryVector(object.pose, localBottom);
    const auto topOffset = transformMapSceneryVector(object.pose, localTop);
    MapPoleCollision pole;
    pole.mapObjectId = object.mapObjectId;
    pole.tileX = object.sourceTileX;
    pole.tileY = object.sourceTileY;
    pole.basePosition = {object.pose.x + bottomOffset[0], object.pose.y + bottomOffset[1],
                         object.worldZ + bottomOffset[2]};
    pole.topPosition = {object.pose.x + topOffset[0], object.pose.y + topOffset[1],
                        object.worldZ + topOffset[2]};
    const double horizontalWidth = shaftBounds[2] - shaftBounds[0];
    const double horizontalDepth = shaftBounds[3] - shaftBounds[1];
    const double narrowestWidth = std::min(horizontalWidth, horizontalDepth) > 1.0e-4
                                      ? std::min(horizontalWidth, horizontalDepth)
                                      : std::max(horizontalWidth, horizontalDepth);
    const auto xAxis = transformMapSceneryVector(object.pose, {1.0, 0.0, 0.0});
    const auto yAxis = transformMapSceneryVector(object.pose, {0.0, 1.0, 0.0});
    const double boundRadius = 0.5 * narrowestWidth *
                               std::max(std::hypot(xAxis[0], xAxis[1], xAxis[2]),
                                        std::hypot(yAxis[0], yAxis[1], yAxis[2]));
    const double poleLength = std::hypot(pole.topPosition[0] - pole.basePosition[0],
                                         pole.topPosition[1] - pole.basePosition[1],
                                         pole.topPosition[2] - pole.basePosition[2]);
    pole.radiusMeters = std::min(boundRadius, std::max(0.0, (poleLength - 0.01) * 0.5));
    pole.resistanceRadiansPerTonneMeterPerSecond =
        object.poleCrash->resistanceRadiansPerTonneMeterPerSecond;
    pole.breakAngleRadians = object.poleCrash->breakAngleRadians;
    const double baseTileX = std::floor(pole.basePosition[0] / map.coordinates.tileSize);
    const double baseTileY = std::floor(pole.basePosition[1] / map.coordinates.tileSize);
    if (baseTileX != static_cast<double>(tileX) || baseTileY != static_cast<double>(tileY) ||
        std::hypot(pole.topPosition[0] - pole.basePosition[0],
                   pole.topPosition[1] - pole.basePosition[1],
                   pole.topPosition[2] - pole.basePosition[2]) <= 0.1 ||
        !std::isfinite(pole.radiusMeters) || pole.radiusMeters <= 0.0) {
        return std::nullopt;
    }
    return pole;
}

std::vector<MapPoleCollision> buildMapPoleCollisionTile(const MapDefinition& map,
                                                        const std::filesystem::path& omsiRoot,
                                                        int tileX, int tileY,
                                                        const MapSceneryCollisionIndex* scenery) {
    const auto tile = std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& reference) {
        return reference.x == tileX && reference.y == tileY;
    });
    if (tile == map.tiles.end()) {
        return {};
    }
    const std::shared_ptr<const MapSceneryCollisionIndex> ownedScenery =
        scenery == nullptr ? buildMapSceneryCollisionIndex(map, omsiRoot) : nullptr;
    const MapSceneryCollisionIndex& collisionIndex = scenery == nullptr ? *ownedScenery : *scenery;
    const auto found = collisionIndex.objectsByTile.find(tileKey(tileX, tileY));
    if (found == collisionIndex.objectsByTile.end()) {
        return {};
    }
    std::vector<MapPoleCollision> poles;
    for (const std::size_t index : found->second) {
        if (index >= collisionIndex.objects.size()) {
            continue;
        }
        if (auto pole = makeMapPoleCollision(collisionIndex.objects[index], map, tileX, tileY)) {
            poles.push_back(std::move(*pole));
        }
    }
    return poles;
}

} // namespace openbus::map
