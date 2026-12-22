#include "physics/BusSimulation.h"
#include "physics/World.h"
#include "map/MapCollisionStreamer.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace {

void writeU16(std::ofstream& output, std::uint16_t value) {
    output.put(static_cast<char>(value & 0xffU));
    output.put(static_cast<char>((value >> 8U) & 0xffU));
}

void writeU32(std::ofstream& output, std::uint32_t value) {
    for (int byte = 0; byte < 4; ++byte) {
        output.put(static_cast<char>((value >> (byte * 8)) & 0xffU));
    }
}

void writeF32(std::ofstream& output, float value) {
    writeU32(output, std::bit_cast<std::uint32_t>(value));
}

void writeText(const std::filesystem::path& path, const std::string& content) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output || !(output << content)) {
        throw std::runtime_error("failed to write map collision streaming fixture");
    }
}

void writeStationCollisionMesh(const std::filesystem::path& path) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("failed to write station collision mesh fixture");
    }
    output.put(static_cast<char>(0x84));
    output.put(static_cast<char>(0x19));
    output.put(static_cast<char>(3));
    output.put(static_cast<char>(0x17));
    writeU16(output, 3);
    const std::array<std::array<float, 3>, 3> positions = {
        std::array<float, 3>{-1.0F, 0.0F, -1.0F},
        std::array<float, 3>{1.0F, 0.0F, -1.0F},
        std::array<float, 3>{0.0F, 0.0F, 1.0F}};
    for (const auto& position : positions) {
        for (const float value : position) {
            writeF32(output, value);
        }
        for (int value = 0; value < 5; ++value) {
            writeF32(output, value == 2 ? 1.0F : 0.0F);
        }
    }
    output.put(static_cast<char>(0x49));
    writeU16(output, 1);
    writeU16(output, 0);
    writeU16(output, 2);
    writeU16(output, 1);
    writeU16(output, 0);
}

void writeTerrain(const std::filesystem::path& path) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("failed to write map collision terrain fixture");
    }
    writeU32(output, 1);
    for (int index = 0; index < 4; ++index) {
        writeU32(output, std::bit_cast<std::uint32_t>(0.0F));
    }
}

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

openbus::map::MapDefinition makeTerrainRetryMap(const std::filesystem::path& mapRoot,
                                                const std::filesystem::path& terrainPath) {
    writeText(mapRoot / "tile_0.map", "[version]\n12\n[terrain]\n");
    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    openbus::map::MapTileReference tile;
    tile.x = 0;
    tile.y = 0;
    tile.textPath = mapRoot / "tile_0.map";
    tile.hasTerrainFile = true;
    tile.terrainPath = terrainPath;
    map.tiles.push_back(std::move(tile));
    return map;
}

void verifyTerrainRetry(const std::filesystem::path& root) {
    const std::filesystem::path mapRoot = root / "retry-map";
    const std::filesystem::path terrainPath = mapRoot / "tile_0.terrain";
    writeText(terrainPath, "invalid");
    openbus::map::MapDefinition map = makeTerrainRetryMap(mapRoot, terrainPath);

    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, root / "retry-omsi", world);
    std::jthread repairTerrain([terrainPath] {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        writeTerrain(terrainPath);
    });
    streamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    repairTerrain.join();
    require(streamer.loadedTileCount() == 1 && world.loadedMapCollisionTileCount() == 1,
            "a repaired terrain sidecar should load within the bounded retry policy");

    const std::filesystem::path failedMapRoot = root / "failed-retry-map";
    const std::filesystem::path failedTerrainPath = failedMapRoot / "tile_0.terrain";
    writeText(failedTerrainPath, "invalid");
    openbus::map::MapDefinition failedMap = makeTerrainRetryMap(failedMapRoot, failedTerrainPath);
    World failedWorld(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer failedStreamer(failedMap, root / "failed-retry-omsi",
                                                      failedWorld);
    bool reportedTerminalFailure = false;
    try {
        failedStreamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    } catch (const std::runtime_error& error) {
        reportedTerminalFailure =
            std::string(error.what()).find("Spawn terrain collision could not be loaded") !=
            std::string::npos;
    }
    require(reportedTerminalFailure, "terrain failure must stop after the bounded retry count");
}

void verifyRetryBudgetAcrossWindowChanges(const std::filesystem::path& root) {
    const std::filesystem::path mapRoot = root / "changing-window-map";
    const std::filesystem::path terrainPath = mapRoot / "tile_0.terrain";
    writeText(terrainPath, "invalid");
    openbus::map::MapDefinition map = makeTerrainRetryMap(mapRoot, terrainPath);
    openbus::map::MapTileReference adjacentTile;
    adjacentTile.x = 1;
    adjacentTile.y = 0;
    adjacentTile.textPath = mapRoot / "tile_1.map";
    writeText(adjacentTile.textPath, "[version]\n12\n[terrain]\n");
    map.tiles.push_back(std::move(adjacentTile));

    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, root / "changing-window-omsi", world);
    const std::vector<openbus::map::MapTileCoordinate> firstWindow{{0, 0}};
    const std::vector<openbus::map::MapTileCoordinate> secondWindow{{0, 0}, {1, 0}};
    const auto pumpWindow = [&](const auto& window) {
        for (int update = 0; update < 5; ++update) {
            streamer.update(5.0, 5.0, window);
            streamer.waitForPendingBuilds();
        }
    };

    std::ostringstream retryLog;
    std::streambuf* previousErrorBuffer = std::cerr.rdbuf(retryLog.rdbuf());
    bool terminalFailure = false;
    try {
        pumpWindow(firstWindow);
        streamer.setRadius(2);
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
        pumpWindow(secondWindow);
        streamer.setRadius(1);
        std::this_thread::sleep_for(std::chrono::milliseconds(220));
        pumpWindow(firstWindow);

        try {
            streamer.waitForTileCollision(5.0, 5.0, firstWindow);
        } catch (const std::runtime_error& error) {
            terminalFailure =
                std::string(error.what()).find("Spawn terrain collision could not be loaded") !=
                std::string::npos;
        }
        streamer.update(5.0, 5.0, {});
        pumpWindow(firstWindow);
    } catch (...) {
        std::cerr.rdbuf(previousErrorBuffer);
        throw;
    }
    std::cerr.rdbuf(previousErrorBuffer);

    const std::string log = retryLog.str();
    std::size_t terrainFailureCount = 0;
    std::size_t position = 0;
    while ((position = log.find("Map terrain collision load failed at", position)) !=
           std::string::npos) {
        ++terrainFailureCount;
        ++position;
    }
    require(terrainFailureCount == 4 &&
                log.find("Map terrain collision load failed at tile (0,0) (attempt 1/3)") !=
                    log.rfind("Map terrain collision load failed at tile (0,0) (attempt 1/3)"),
            "a desired tile must keep its three-attempt budget across window and radius changes, "
            "and start a new budget only after leaving the desired window");
    require(terminalFailure,
            "a still-active terrain tile must report terminal failure after its bounded retries");
}

BusConfiguration probeConfiguration() {
    BusConfiguration configuration{};
    configuration.mass = 10000.0;
    configuration.length = 10.0;
    configuration.width = 2.5;
    configuration.bodyHalfLength = 5.0;
    configuration.bodyHalfWidth = 1.25;
    configuration.bodyHalfHeight = 1.4;
    configuration.wheelRadius = 0.48;
    configuration.wheelHalfWidth = 0.14;
    configuration.collisionLength = 10.0;
    configuration.collisionWidth = 2.5;
    configuration.collisionHeight = 2.8;
    configuration.centerOfGravityHeight = 1.2;
    configuration.axles = {{3.0, 2.4, 2.4, 1.8, 0.96, 200000.0, 80000.0,
                            18000.0, true, false},
                           {-3.0, 2.4, 2.4, 1.8, 0.96, 200000.0, 80000.0,
                            18000.0, false, true}};
    return configuration;
}

void runProbe() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("OpenBusMapCollisionStreamerProbe");
    const std::filesystem::path mapRoot = root / "map";
    const std::filesystem::path omsiRoot = root / "omsi";
    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    for (int tileX = -3; tileX <= 3; ++tileX) {
        openbus::map::MapTileReference tile;
        tile.x = tileX;
        tile.y = 0;
        tile.textPath = mapRoot / ("tile_" + std::to_string(tileX) + ".map");
        const std::string sceneryObject =
            tileX == 0
                ? "[object]\n0\nSceneryobjects\\Test\\Station.sco\n77\n5\n5\n0\n0\n0\n0\n0\n"
                : "";
        writeText(tile.textPath, "[version]\n12\n[terrain]\n" + sceneryObject);
        if (tileX == 0) {
            tile.hasTerrainFile = true;
            tile.terrainPath = mapRoot / "tile_0.terrain";
            writeTerrain(tile.terrainPath);
        }
        map.tiles.push_back(std::move(tile));
    }
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "Station.sco",
              "[model]\nstation.cfg\n");
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "station.cfg",
              "[collision_mesh]\nstation.o3d\n");
    writeStationCollisionMesh(omsiRoot / "Sceneryobjects" / "Test" / "station.o3d");
    std::vector<openbus::map::MapTileCoordinate> mapTileCoordinates;
    for (const openbus::map::MapTileReference& tile : map.tiles) {
        mapTileCoordinates.emplace_back(tile.x, tile.y);
    }

    World world(0.0, {}, {}, false);
    BusSimulation simulation(world, probeConfiguration(),
                             VehiclePlacement{{5.0, 5.0, 0.0}, 0.0});
    openbus::map::MapCollisionStreamer streamer(map, omsiRoot, world);
    const auto updateUntilSettled = [&](double worldX, double worldY,
                                        const std::vector<openbus::map::MapTileCoordinate>& tiles,
                                        std::size_t expectedCount, const char* message) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        do {
            streamer.update(worldX, worldY, tiles);
            streamer.waitForPendingBuilds();
            streamer.update(worldX, worldY, tiles);
            if (streamer.loadedTileCount() == expectedCount &&
                world.loadedMapCollisionTileCount() == expectedCount) {
                return;
            }
            std::this_thread::yield();
        } while (std::chrono::steady_clock::now() < deadline);
        require(false, message);
    };

    bool rejectedMissingGeometry = false;
    try {
        streamer.waitForTileCollision(5.0, 5.0, {});
    } catch (const std::runtime_error&) {
        rejectedMissingGeometry = true;
    }
    require(rejectedMissingGeometry,
            "spawn collision wait rejects a tile without resident map geometry");
    streamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    require(streamer.loadedTileCount() == 1 && world.loadedMapCollisionTileCount() == 1,
            "spawn collision wait makes the current tile resident before returning");
    require(!world.collisionDebugMeshes().empty(),
            "spawn terrain collision is published before collision readiness returns");
    const auto hasStationCollision = [&]() {
        const std::vector<StaticCollisionMesh> collisionMeshes = world.collisionDebugMeshes();
        return std::any_of(collisionMeshes.begin(), collisionMeshes.end(),
                           [](const StaticCollisionMesh& mesh) {
                               return mesh.vertices.size() == 9 && mesh.indices.size() == 3;
                           });
    };
    require(hasStationCollision(),
            "spawn tile SCO collision is published before collision readiness returns");
    updateUntilSettled(
        605.0, 5.0, openbus::map::selectMapTilesWithinRadius(mapTileCoordinates, 605.0, 5.0, 2), 4,
        "tiles should load ahead while the previous tile remains in the hysteresis ring");
    updateUntilSettled(905.0, 5.0,
                       openbus::map::selectMapTilesWithinRadius(mapTileCoordinates, 905.0, 5.0, 2),
                       3, "tiles outside the unload radius should be removed as the bus advances");
    updateUntilSettled(
        -0.01, 5.0,
        openbus::map::selectMapTilesWithinRadius(mapTileCoordinates, -0.01, 5.0, 2), 4,
        "negative world positions should use floor-based tile selection");
    updateUntilSettled(-0.01, 5.0, {{-1, 0}}, 1,
                       "collision residency must follow geometry changes without center movement");
    streamer.setRadius(0);
    updateUntilSettled(905.0, 5.0, mapTileCoordinates, 1,
                       "shrinking the collision radius must unload non-player chunks");
    updateUntilSettled(605.0, 5.0, mapTileCoordinates, 2,
                       "collision tiles should remain resident one tile beyond the load radius");
    streamer.setRadius(2);
    updateUntilSettled(905.0, 5.0, mapTileCoordinates, 3,
                       "increasing the collision radius must load nearby chunks without restart");
    bool rejectedInvalidRadius = false;
    try {
        streamer.setRadius(6);
    } catch (const std::invalid_argument&) {
        rejectedInvalidRadius = true;
    }
    require(rejectedInvalidRadius, "collision streaming must reject out-of-range radii");

    const std::size_t collisionTilesBeforeTeleport = streamer.loadedTileCount();
    streamer.update(605.0, 5.0, {});
    require(streamer.loadedTileCount() == collisionTilesBeforeTeleport,
            "an already-loaded destination must remain while its geometry window is unavailable");
    streamer.update(-895.0, 5.0, {});
    require(streamer.loadedTileCount() == collisionTilesBeforeTeleport,
            "existing collision must remain resident while destination geometry is unavailable");
    streamer.update(-895.0, 5.0, {{-3, 0}});
    streamer.waitForPendingBuilds();
    streamer.update(-895.0, 5.0, {{-3, 0}});
    require(streamer.loadedTileCount() == collisionTilesBeforeTeleport,
            "one update must remove at most one stale collision tile after arrival");
    updateUntilSettled(-895.0, 5.0, {{-3, 0}}, 1,
                       "destination collision must publish before distant collision is removed");
    require(world.loadedMapCollisionTileCount() == 1,
            "teleport arrival should retain only collision near the destination");

    World preloadedWorld(0.0, {{0, 0, map.coordinates.tileSize, 1, {0, 0, 0, 0}}}, {}, false);
    openbus::map::MapCollisionStreamer preloadedStreamer(map, omsiRoot, preloadedWorld, 0, 0,
                                                         {{0, 0}});
    const auto hasPreloadedStation = [&]() {
        const auto meshes = preloadedWorld.collisionDebugMeshes();
        return std::any_of(meshes.begin(), meshes.end(), [](const StaticCollisionMesh& mesh) {
            return mesh.vertices.size() == 9 && mesh.indices.size() == 3;
        });
    };
    preloadedStreamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    require(hasPreloadedStation(), "preloaded tile static collision should load");
    preloadedStreamer.waitForTileCollision(905.0, 5.0, {{3, 0}});
    preloadedStreamer.update(905.0, 5.0, {{3, 0}});
    require(!hasPreloadedStation(), "preloaded tile static collision should unload");
    preloadedStreamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    require(hasPreloadedStation(), "returning to preloaded terrain should restore static collision");
    verifyTerrainRetry(root);
    verifyRetryBudgetAcrossWindowChanges(root);
    openbus::probe::removeProbeDirectory(root);
}

} // namespace

int main() {
    try {
        runProbe();
    } catch (const std::exception& error) {
        std::cerr << "map collision streamer probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
