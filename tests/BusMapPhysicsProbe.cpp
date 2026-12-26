#include "map/collision/MapCollisionBuilder.h"
#include "map/collision/MapCollisionStreamer.h"
#include "map/MapConfigLoader.h"
#include "map/geometry/MapSceneryPlacement.h"
#include "map/MapTileWindow.h"
#include "physics/BusConfiguration.h"
#include "physics/BusSimulation.h"
#include "physics/World.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

bool finitePose(const BodyPose& pose) {
    return std::all_of(pose.position.begin(), pose.position.end(),
                       [](double value) { return std::isfinite(value); }) &&
           std::all_of(pose.rotation.begin(), pose.rotation.end(),
                       [](double value) { return std::isfinite(value); });
}

double wheelPivotError(const BusConfiguration& configuration, const BodyPose& chassis,
                       const BodyPose& wheel, std::size_t wheelIndex) {
    const double deltaX = wheel.position[0] - chassis.position[0];
    const double deltaY = wheel.position[1] - chassis.position[1];
    const double deltaZ = wheel.position[2] - chassis.position[2];
    const double localX =
        chassis.rotation[0] * deltaX + chassis.rotation[3] * deltaY + chassis.rotation[6] * deltaZ;
    const double localY =
        chassis.rotation[1] * deltaX + chassis.rotation[4] * deltaY + chassis.rotation[7] * deltaZ;
    const BusAxle& axle = configuration.axles[wheelIndex / 2];
    const double expectedY =
        (wheelIndex % 2 == 0 ? 1.0 : -1.0) *
        (axle.trackWidth * 0.5 - configuration.wheelHalfWidth);
    return std::hypot(localX - axle.position, localY - expectedY);
}

double pointTriangleDistanceSquared(const std::array<double, 3>& point,
                                    const std::array<double, 3>& a,
                                    const std::array<double, 3>& b,
                                    const std::array<double, 3>& c) {
    const auto subtract = [](const std::array<double, 3>& left,
                             const std::array<double, 3>& right) {
        return std::array<double, 3>{left[0] - right[0], left[1] - right[1],
                                     left[2] - right[2]};
    };
    const auto dot = [](const std::array<double, 3>& left,
                        const std::array<double, 3>& right) {
        return left[0] * right[0] + left[1] * right[1] + left[2] * right[2];
    };
    const auto segmentDistanceSquared = [&](const std::array<double, 3>& start,
                                            const std::array<double, 3>& end) {
        const auto segment = subtract(end, start);
        const auto offset = subtract(point, start);
        const double segmentLengthSquared = dot(segment, segment);
        const double fraction = segmentLengthSquared > 0.0
                                    ? std::clamp(dot(offset, segment) / segmentLengthSquared,
                                                 0.0, 1.0)
                                    : 0.0;
        const std::array<double, 3> closest = {start[0] + fraction * segment[0],
                                               start[1] + fraction * segment[1],
                                               start[2] + fraction * segment[2]};
        const auto difference = subtract(point, closest);
        return dot(difference, difference);
    };

    const auto ab = subtract(b, a);
    const auto ac = subtract(c, a);
    const std::array<double, 3> normal = {ab[1] * ac[2] - ab[2] * ac[1],
                                          ab[2] * ac[0] - ab[0] * ac[2],
                                          ab[0] * ac[1] - ab[1] * ac[0]};
    const double normalLengthSquared = dot(normal, normal);
    if (normalLengthSquared <= 1.0e-18) {
        return std::min({segmentDistanceSquared(a, b), segmentDistanceSquared(b, c),
                         segmentDistanceSquared(c, a)});
    }

    const auto pointFromA = subtract(point, a);
    const double planeOffset = dot(pointFromA, normal) / normalLengthSquared;
    const std::array<double, 3> projected = {
        point[0] - planeOffset * normal[0], point[1] - planeOffset * normal[1],
        point[2] - planeOffset * normal[2]};
    const auto projectedFromA = subtract(projected, a);
    const double d00 = dot(ab, ab);
    const double d01 = dot(ab, ac);
    const double d11 = dot(ac, ac);
    const double d20 = dot(projectedFromA, ab);
    const double d21 = dot(projectedFromA, ac);
    const double denominator = d00 * d11 - d01 * d01;
    const double v = (d11 * d20 - d01 * d21) / denominator;
    const double w = (d00 * d21 - d01 * d20) / denominator;
    if (v >= 0.0 && w >= 0.0 && v + w <= 1.0) {
        return planeOffset * planeOffset * normalLengthSquared;
    }
    return std::min({segmentDistanceSquared(a, b), segmentDistanceSquared(b, c),
                     segmentDistanceSquared(c, a)});
}

std::array<double, 3>
transformCollisionVertex(const openbus::map::MapSceneryCollisionObject& object,
                         const openbus::rendering::ObjPosition& vertex) {
    const auto offset =
        openbus::map::transformMapSceneryVector(object.pose, {vertex.x, vertex.y, vertex.z});
    return {object.pose.x + offset[0], object.pose.y + offset[1], object.worldZ + offset[2]};
}

void runProbe(const std::filesystem::path& busConfigPath,
              const std::filesystem::path& mapDirectory,
              const std::filesystem::path& omsiRoot, bool roadsOnly) {
    BusConfiguration configuration = loadBusConfiguration(busConfigPath);
    openbus::map::MapDefinition map = openbus::map::loadMapDefinition(mapDirectory);
    if (map.entryPoints.empty()) {
        throw std::runtime_error("Map has no entry points to use for the physics probe");
    }

    const openbus::map::MapEntryPoint& entry = map.entryPoints.front();
    if (entry.tileIndex < 0 || static_cast<std::size_t>(entry.tileIndex) >= map.tiles.size()) {
        throw std::runtime_error("First map entry point references an invalid tile");
    }
    const openbus::map::MapTileReference& tile =
        map.tiles[static_cast<std::size_t>(entry.tileIndex)];
    std::vector<openbus::map::MapTileCoordinate> mapTiles;
    mapTiles.reserve(map.tiles.size());
    for (const openbus::map::MapTileReference& mapTile : map.tiles) {
        mapTiles.emplace_back(mapTile.x, mapTile.y);
    }
    const std::vector<openbus::map::MapTileCoordinate> residentTiles =
        openbus::map::selectMapTilesWithinRadius(mapTiles, entry.placement.position[0],
                                                 entry.placement.position[1], 1,
                                                 map.coordinates.tileSize);
    std::vector<openbus::map::MapTileData> residentGeometry;
    residentGeometry.reserve(residentTiles.size());
    for (const auto& [tileX, tileY] : residentTiles) {
        const auto residentTile =
            std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& candidate) {
                return candidate.x == tileX && candidate.y == tileY;
            });
        if (residentTile != map.tiles.end()) {
            residentGeometry.push_back(openbus::map::loadMapTile(*residentTile));
        }
    }
    if (residentGeometry.size() != residentTiles.size()) {
        throw std::runtime_error("Unable to load all map geometry tiles around the entry point");
    }

    World world(0.0, {}, {}, false);
    std::unique_ptr<openbus::map::MapCollisionStreamer> collisionStreamer;
    if (roadsOnly) {
        const openbus::map::MapRoadConnectionIndex connections =
            openbus::map::loadMapRoadConnections(map, omsiRoot);
        for (const auto& [tileX, tileY] : residentTiles) {
            const auto residentTile =
                std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& candidate) {
                    return candidate.x == tileX && candidate.y == tileY;
                });
            if (residentTile == map.tiles.end()) {
                continue;
            }
            std::optional<TerrainCollisionGrid> terrain;
            if (residentTile->hasTerrainFile) {
                openbus::map::TerrainGrid grid =
                    openbus::map::loadTerrainGrid(residentTile->terrainPath);
                terrain = TerrainCollisionGrid{tileX, tileY, map.coordinates.tileSize,
                                               grid.intervals, std::move(grid.heights)};
            }
            openbus::map::MapRoadCollisionResult roads =
                openbus::map::buildMapSplineCollisionTile(map, omsiRoot, tileX, tileY,
                                                          &connections);
            world.addMapTileCollision(tileX, tileY, std::move(terrain), std::move(roads.meshes),
                                      std::move(roads.poles));
        }
    } else {
        collisionStreamer =
            std::make_unique<openbus::map::MapCollisionStreamer>(map, omsiRoot, world, 1, 2);
        collisionStreamer->waitForTileCollision(entry.placement.position[0],
                                                entry.placement.position[1], residentTiles);
    }
    if (world.loadedMapCollisionTileCount() == 0) {
        throw std::runtime_error("Map collision did not become resident for the entry tile");
    }

    const BusConfiguration alignmentConfiguration = configuration;
    BusSimulation simulation(world, std::move(configuration), entry.placement, 60.0, 8);
    if (simulation.wheelCount() == 0 || alignmentConfiguration.axles.empty()) {
        throw std::runtime_error("Loaded vehicle configuration has no wheels");
    }

    constexpr double fixedStep = 1.0 / 60.0;
    for (int step = 0; step < 240; ++step) {
        simulation.step(0.0, 0.0, 1.0);
    }
    const BodyPose settledChassis = simulation.chassisPose();
    std::vector<double> initialWheelRotations;
    initialWheelRotations.reserve(simulation.wheelCount());
    for (std::size_t wheel = 0; wheel < simulation.wheelCount(); ++wheel) {
        initialWheelRotations.push_back(simulation.wheelRotation(wheel));
    }

    double maximumIdleHorizontalDrift = 0.0;
    double maximumIdleWheelPivotError = 0.0;
    double maximumIdleWheelSpin = 0.0;
    bool finiteTelemetry = finitePose(settledChassis);
    for (int step = 0; step < 600; ++step) {
        simulation.step(0.0, 0.0, 1.0);
        const BodyPose chassis = simulation.chassisPose();
        finiteTelemetry = finiteTelemetry && finitePose(chassis) &&
                          std::isfinite(simulation.speed());
        maximumIdleHorizontalDrift =
            std::max(maximumIdleHorizontalDrift,
                     std::hypot(chassis.position[0] - settledChassis.position[0],
                                chassis.position[1] - settledChassis.position[1]));
        for (std::size_t wheel = 0; wheel < simulation.wheelCount(); ++wheel) {
            const BodyPose pose = simulation.wheelPose(wheel);
            const double rotation = simulation.wheelRotation(wheel);
            finiteTelemetry = finiteTelemetry && finitePose(pose) && std::isfinite(rotation);
            maximumIdleWheelPivotError =
                std::max(maximumIdleWheelPivotError,
                         wheelPivotError(alignmentConfiguration, chassis, pose, wheel));
            maximumIdleWheelSpin =
                std::max(maximumIdleWheelSpin,
                         std::abs(rotation - initialWheelRotations[wheel]));
        }
    }

    double maximumDriveWheelSpeed = 0.0;
    double maximumDriveWheelSpin = 0.0;
    double maximumDriveWheelPivotError = 0.0;
    double maximumSpeed = 0.0;
    double maximumTravel = 0.0;
    double maximumCollisionEnergy = 0.0;
    std::size_t collisionEvents = 0;
    std::array<double, 3> maximumEnergyCollisionWorldPosition = {};
    std::vector<BodyPose> previousWheelPoses;
    std::vector<double> previousWheelRotations;
    for (std::size_t wheel = 0; wheel < simulation.wheelCount(); ++wheel) {
        previousWheelPoses.push_back(simulation.wheelPose(wheel));
        previousWheelRotations.push_back(simulation.wheelRotation(wheel));
    }
    int driveSteps = 0;
    std::pair<int, int> lastCollisionTile = {tile.x, tile.y};
    for (; driveSteps < 900; ++driveSteps) {
        const int currentTileX =
            openbus::map::mapWorldTile(simulation.positionX(), map.coordinates.tileSize);
        const int currentTileY =
            openbus::map::mapWorldTile(simulation.positionY(), map.coordinates.tileSize);
        const openbus::map::MapTileCoordinate currentTile = {currentTileX, currentTileY};
        if (std::find(residentTiles.begin(), residentTiles.end(), currentTile) ==
            residentTiles.end()) {
            break;
        }
        if (currentTile != lastCollisionTile) {
            if (collisionStreamer != nullptr) {
                collisionStreamer->waitForTileCollision(simulation.positionX(),
                                                        simulation.positionY(), residentTiles);
            }
            lastCollisionTile = currentTile;
        }
        simulation.step(1.0, 0.0, 0.0);
        if (const std::optional<BusCollisionEvent> collision = simulation.consumeCollisionEvent();
            collision.has_value()) {
            ++collisionEvents;
            if (collision->energy >= maximumCollisionEnergy) {
                maximumCollisionEnergy = collision->energy;
                const BodyPose chassis = simulation.chassisPose();
                const double localZ =
                    collision->position[2] - alignmentConfiguration.centerOfGravityHeight;
                maximumEnergyCollisionWorldPosition = {
                    chassis.position[0] + chassis.rotation[0] * collision->position[0] +
                        chassis.rotation[1] * collision->position[1] +
                        chassis.rotation[2] * localZ,
                    chassis.position[1] + chassis.rotation[3] * collision->position[0] +
                        chassis.rotation[4] * collision->position[1] +
                        chassis.rotation[5] * localZ,
                    chassis.position[2] + chassis.rotation[6] * collision->position[0] +
                        chassis.rotation[7] * collision->position[1] +
                        chassis.rotation[8] * localZ};
            }
        }
        const BodyPose chassis = simulation.chassisPose();
        finiteTelemetry = finiteTelemetry && finitePose(chassis) &&
                          std::isfinite(simulation.speed());
        maximumSpeed = std::max(maximumSpeed, simulation.speed());
        for (std::size_t wheel = 0; wheel < simulation.wheelCount(); ++wheel) {
            const BodyPose pose = simulation.wheelPose(wheel);
            const double rotation = simulation.wheelRotation(wheel);
            const double travel = simulation.wheelSuspensionSliderTravel(wheel);
            finiteTelemetry = finiteTelemetry && finitePose(pose) && std::isfinite(rotation) &&
                              std::isfinite(travel);
            const double dx = pose.position[0] - previousWheelPoses[wheel].position[0];
            const double dy = pose.position[1] - previousWheelPoses[wheel].position[1];
            const double dz = pose.position[2] - previousWheelPoses[wheel].position[2];
            maximumDriveWheelSpeed =
                std::max(maximumDriveWheelSpeed, std::hypot(std::hypot(dx, dy), dz) / fixedStep);
            maximumDriveWheelSpin =
                std::max(maximumDriveWheelSpin,
                         std::abs(rotation - previousWheelRotations[wheel]) / fixedStep);
            maximumDriveWheelPivotError =
                std::max(maximumDriveWheelPivotError,
                         wheelPivotError(alignmentConfiguration, chassis, pose, wheel));
            maximumTravel = std::max(maximumTravel, std::abs(travel));
            previousWheelPoses[wheel] = pose;
            previousWheelRotations[wheel] = rotation;
        }
    }

    std::vector<std::pair<double, std::string>> nearbyScenery;
    for (const openbus::map::MapTileData& geometry : residentGeometry) {
        for (const openbus::map::MapSceneryPlacement& object : geometry.sceneryObjects) {
            const auto pose = openbus::map::placeMapSceneryObject(
                object, geometry.reference.x, geometry.reference.y, map.coordinates);
            if (!pose.has_value()) {
                continue;
            }
            const double distance =
                std::hypot(pose->x - maximumEnergyCollisionWorldPosition[0],
                           pose->y - maximumEnergyCollisionWorldPosition[1]);
            if (distance < 15.0) {
                nearbyScenery.emplace_back(
                    distance, "id=" + std::to_string(object.id) + " asset=" + object.assetPath);
            }
        }
    }
    std::sort(nearbyScenery.begin(), nearbyScenery.end());

    if (!roadsOnly && maximumCollisionEnergy > 0.0) {
        struct CollisionCandidate {
            double distance = 0.0;
            const openbus::map::MapSceneryCollisionObject* object = nullptr;
            std::string assetPath;
        };
        const auto sceneryIndex =
            openbus::map::buildMapSceneryCollisionIndex(map, omsiRoot);
        std::vector<CollisionCandidate> collisionCandidates;
        for (const openbus::map::MapSceneryCollisionObject& object : sceneryIndex->objects) {
            const double dx = std::max(
                {object.minX - maximumEnergyCollisionWorldPosition[0], 0.0,
                 maximumEnergyCollisionWorldPosition[0] - object.maxX});
            const double dy = std::max(
                {object.minY - maximumEnergyCollisionWorldPosition[1], 0.0,
                 maximumEnergyCollisionWorldPosition[1] - object.maxY});
            const double distance = std::hypot(dx, dy);
            if (distance > 5.0) {
                continue;
            }
            std::string assetPath;
            for (const openbus::map::MapTileData& geometry : residentGeometry) {
                if (geometry.reference.x != object.sourceTileX ||
                    geometry.reference.y != object.sourceTileY) {
                    continue;
                }
                const auto placement = std::find_if(
                    geometry.sceneryObjects.begin(), geometry.sceneryObjects.end(),
                    [&](const openbus::map::MapSceneryPlacement& candidate) {
                        return candidate.id == object.mapObjectId;
                    });
                if (placement != geometry.sceneryObjects.end()) {
                    assetPath = placement->assetPath;
                    break;
                }
            }
            collisionCandidates.push_back({distance, &object, std::move(assetPath)});
        }
        std::sort(collisionCandidates.begin(), collisionCandidates.end(),
                  [](const CollisionCandidate& first, const CollisionCandidate& second) {
                      return first.distance < second.distance;
                  });
        for (std::size_t index = 0;
             index < std::min<std::size_t>(collisionCandidates.size(), 10); ++index) {
            const CollisionCandidate& candidate = collisionCandidates[index];
            const auto& object = *candidate.object;
            double nearestTriangleDistanceSquared = std::numeric_limits<double>::infinity();
            std::size_t nearestMeshIndex = 0;
            std::size_t nearestTriangleIndex = 0;
            for (std::size_t meshIndex = 0; meshIndex < object.meshes.size(); ++meshIndex) {
                const auto& mesh = object.meshes[meshIndex];
                if (!mesh) {
                    continue;
                }
                for (std::size_t triangleIndex = 0; triangleIndex < mesh->triangles.size();
                     ++triangleIndex) {
                    const auto& triangle = mesh->triangles[triangleIndex];
                    std::array<std::array<double, 3>, 3> vertices;
                    bool valid = true;
                    for (std::size_t corner = 0; corner < triangle.indices.size(); ++corner) {
                        const int positionIndex = triangle.indices[corner].position;
                        if (positionIndex <= 0 ||
                            static_cast<std::size_t>(positionIndex) > mesh->positions.size()) {
                            valid = false;
                            break;
                        }
                        vertices[corner] = transformCollisionVertex(
                            object, mesh->positions[static_cast<std::size_t>(positionIndex - 1)]);
                    }
                    if (!valid) {
                        continue;
                    }
                    const double distanceSquared = pointTriangleDistanceSquared(
                        maximumEnergyCollisionWorldPosition, vertices[0], vertices[1], vertices[2]);
                    if (distanceSquared < nearestTriangleDistanceSquared) {
                        nearestTriangleDistanceSquared = distanceSquared;
                        nearestMeshIndex = meshIndex;
                        nearestTriangleIndex = triangleIndex;
                    }
                }
            }
            std::cout << "collisionCandidate distance=" << candidate.distance
                      << " id=" << object.mapObjectId << " sourceTile=" << object.sourceTileX
                      << ',' << object.sourceTileY << " asset=" << candidate.assetPath
                      << " bounds=" << object.minX << ',' << object.minY << ',' << object.maxX
                      << ',' << object.maxY << " nearestTriangleDistance="
                      << std::sqrt(nearestTriangleDistanceSquared) << " mesh="
                      << nearestMeshIndex << " triangle=" << nearestTriangleIndex << '\n';
        }
    }

    std::cout << "collisionMode=" << (roadsOnly ? "roads-only" : "streamed-full")
              << " map=" << mapDirectory.filename().string() << " entry=" << entry.name
              << " tile=" << tile.x << ',' << tile.y << " start="
              << entry.placement.position[0] << ',' << entry.placement.position[1] << ','
              << entry.placement.position[2] << " heading=" << entry.placement.yawDegrees
              << " collisionTiles=" << world.loadedMapCollisionTileCount() << '\n'
              << "idle horizontalDrift=" << maximumIdleHorizontalDrift
              << " wheelSpin=" << maximumIdleWheelSpin
              << " wheelPivotError=" << maximumIdleWheelPivotError << '\n'
              << "drive seconds=" << static_cast<double>(driveSteps) * fixedStep
              << " speed=" << maximumSpeed << " wheelSpeed=" << maximumDriveWheelSpeed
              << " wheelSpin=" << maximumDriveWheelSpin
              << " suspensionTravel=" << maximumTravel
              << " wheelPivotError=" << maximumDriveWheelPivotError
              << " collisions=" << collisionEvents
              << " maxCollisionEnergy=" << maximumCollisionEnergy
              << " maxEnergyCollisionWorld="
              << maximumEnergyCollisionWorldPosition[0] << ','
              << maximumEnergyCollisionWorldPosition[1] << ','
              << maximumEnergyCollisionWorldPosition[2]
              << " distance="
              << std::hypot(simulation.positionX() - entry.placement.position[0],
                            simulation.positionY() - entry.placement.position[1])
              << " finalSpeed=" << simulation.speed()
              << " end=" << simulation.positionX() << ',' << simulation.positionY() << ','
              << simulation.positionZ() << '\n';
    for (std::size_t index = 0; index < std::min<std::size_t>(nearbyScenery.size(), 5);
         ++index) {
        std::cout << "nearCollision distance=" << nearbyScenery[index].first << ' '
                  << nearbyScenery[index].second << '\n';
    }
    if (!finiteTelemetry) {
        throw std::runtime_error("Map physics probe produced non-finite vehicle telemetry");
    }
}

} // namespace

int main(int argc, char** argv) {
    const bool roadsOnly = argc == 5 && std::string(argv[4]) == "--roads-only";
    if (argc != 4 && !roadsOnly) {
        std::cerr << "Usage: OpenBusMapPhysicsProbe <bus-config> <map-directory> <omsi-root> "
                     "[--roads-only]\n";
        return 2;
    }
    try {
        runProbe(argv[1], argv[2], argv[3], roadsOnly);
    } catch (const std::exception& error) {
        std::cerr << "Map physics probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
