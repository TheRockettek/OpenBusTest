#include "map/collision/MapCollisionStreamer.h"
#include "physics/BusSimulation.h"
#include "physics/World.h"
#include "ProbeTempDirectory.h"

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void writeText(const std::filesystem::path& path, const std::string& content) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output || !(output << content)) {
        throw std::runtime_error("failed to write terrain seam map fixture");
    }
}

void writeU32(std::ofstream& output, std::uint32_t value) {
    for (int byte = 0; byte < 4; ++byte) {
        output.put(static_cast<char>((value >> (byte * 8)) & 0xffU));
    }
}

void writeTerrain(const std::filesystem::path& path, float height) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("failed to write terrain seam height fixture");
    }
    writeU32(output, 1);
    const std::uint32_t heightBits = std::bit_cast<std::uint32_t>(height);
    for (int index = 0; index < 4; ++index) {
        writeU32(output, heightBits);
    }
    if (!output) {
        throw std::runtime_error("failed to finish terrain seam height fixture");
    }
}

openbus::map::MapDefinition makeFlatTerrainMap(const std::filesystem::path& root) {
    openbus::map::MapDefinition map;
    map.rootPath = root;
    for (int tileX = 0; tileX <= 1; ++tileX) {
        const std::string tileName = "tile_" + std::to_string(tileX);
        const std::filesystem::path textPath = root / (tileName + ".map");
        const std::filesystem::path terrainPath = root / (tileName + ".terrain");
        writeText(textPath, "[version]\n12\n[terrain]\n");
        writeTerrain(terrainPath, 2.0F);

        openbus::map::MapTileReference tile;
        tile.x = tileX;
        tile.y = 0;
        tile.textPath = textPath;
        tile.hasTerrainFile = true;
        tile.terrainPath = terrainPath;
        map.tiles.push_back(std::move(tile));
    }
    return map;
}

void advanceOnFoot(World& world, OnFootState& state, int steps, double forward) {
    constexpr double stepSeconds = 1.0 / 60.0;
    for (int step = 0; step < steps; ++step) {
        world.updateOnFoot(state, stepSeconds, 0.0, forward, 0.0, false);
        require(state.feetPosition[2] >= 1.98 && state.feetPosition[2] <= 2.02,
                "on-foot contact height must remain continuous across the terrain seam");
    }
}

BusConfiguration makeBusConfiguration() {
    BusConfiguration configuration{};
    configuration.mass = 12620.0;
    configuration.length = 12.6;
    configuration.width = 2.546;
    configuration.bodyHalfLength = 6.3;
    configuration.bodyHalfWidth = 1.273;
    configuration.bodyHalfHeight = 1.55;
    configuration.wheelRadius = 0.47825;
    configuration.wheelHalfWidth = 0.145;
    configuration.collisionLength = 12.6;
    configuration.collisionWidth = 2.546;
    configuration.collisionHeight = 3.1;
    configuration.collisionOffsetZ = 0.8;
    configuration.centerOfGravityHeight = 1.3;
    configuration.momentOfInertia = {300.0, 80.0, 300.0};
    configuration.axles = {
        {3.2921, 2.4, 2.4, 1.85, 0.9565, 240000.0, 90000.0, 20000.0, true, false},
        {-3.0008, 2.45, 2.45, 1.25, 0.9565, 280000.0, 116000.0, 20000.0, false, true}};
    return configuration;
}

void verifyBusContactAcrossSeam(World& world) {
    BusSimulation bus(world, makeBusConfiguration(), VehiclePlacement{{291.0, 150.0, 2.0}, 0.0});
    for (int step = 0; step < 300; ++step) {
        bus.step(0.0, 0.0, 1.0);
    }
    require(std::abs(bus.positionZ() - 3.3) < 0.25,
            "bus must settle on the terrain before crossing its seam");

    double minimumChassisHeight = bus.positionZ();
    double maximumChassisHeight = bus.positionZ();
    double maximumPerStepHeightChange = 0.0;
    double previousHeight = bus.positionZ();
    for (int step = 0; step < 1200 && bus.positionX() < 309.0; ++step) {
        bus.step(0.55);
        const double x = bus.positionX();
        const double height = bus.positionZ();
        require(std::isfinite(x) && std::isfinite(height) && std::isfinite(bus.speed()),
                "bus motion must remain finite while crossing the terrain seam");
        if (x >= 291.0 && x <= 309.0) {
            minimumChassisHeight = std::min(minimumChassisHeight, height);
            maximumChassisHeight = std::max(maximumChassisHeight, height);
            maximumPerStepHeightChange =
                std::max(maximumPerStepHeightChange, std::abs(height - previousHeight));
        }
        previousHeight = height;
    }
    require(bus.positionX() > 306.0 && bus.speed() > 0.0,
            "bus must drive fully across the streamed terrain seam");
    require(minimumChassisHeight > 3.0 && maximumChassisHeight < 3.6 &&
                maximumPerStepHeightChange < 0.15,
            "bus chassis contact must stay stable across the terrain seam");
}

void runProbe() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("OpenBusMapCollisionSeamProbe");
    const openbus::map::MapDefinition map = makeFlatTerrainMap(root / "map");
    const std::vector<openbus::map::MapTileCoordinate> geometryTiles = {{0, 0}, {1, 0}};
    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, root / "omsi", world);

    streamer.waitForTileCollision(301.0, 150.0, geometryTiles);
    streamer.waitForTileCollision(299.0, 150.0, geometryTiles);
    require(streamer.loadedTileCount() == 2 && world.loadedMapCollisionTileCount() == 2,
            "both terrain tiles must be published before seam contact is tested");

    for (const double x : {299.9, 300.1}) {
        const std::optional<double> distance =
            world.raycastStatic({x, 150.0, 5.0}, {0.0, 0.0, -1.0}, 10.0);
        if (!distance || std::abs(*distance - 3.0) >= 0.01) {
            throw std::runtime_error("terrain raycast at x=" + std::to_string(x) + " returned " +
                                     (distance ? std::to_string(*distance) : "no hit") +
                                     " instead of the expected 3-meter distance");
        }
    }

    OnFootState state;
    state.feetPosition = {299.0, 150.0, 2.0};
    advanceOnFoot(world, state, 10, 0.0);
    require(state.grounded, "on-foot collision must settle on the streamed terrain");
    advanceOnFoot(world, state, 120, 1.0);
    require(state.grounded && state.feetPosition[0] > 301.0,
            "on-foot collision must remain grounded while crossing the streamed seam");
    verifyBusContactAcrossSeam(world);

    openbus::probe::removeProbeDirectory(root);
}

} // namespace

int main() {
    try {
        runProbe();
    } catch (const std::exception& error) {
        std::cerr << "map collision seam probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
