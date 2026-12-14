#include "physics/World.h"

#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void runProbe() {
    World world(0.0, {}, {}, false);
    world.addMapTileCollision(0, 0, std::nullopt, {});
    auto collisionForNewTile = world.prepareMapTileStaticCollision({});
    auto collisionForExistingTile = world.prepareMapTileStaticCollision({});

    std::array<bool, 6> rejectedOffThread = {};
    TerrainCollisionGrid terrain;
    terrain.tileX = 0;
    terrain.tileY = 0;
    terrain.tileSizeMeters = 300.0;
    terrain.intervals = 1;
    terrain.heights.assign(4, 0.0F);
    std::thread worker([&] {
        const auto expectRejection = [&](std::size_t index, auto&& operation) {
            try {
                operation();
            } catch (const std::logic_error&) {
                rejectedOffThread[index] = true;
            }
        };
        expectRejection(0, [&] { world.addMapTileCollision(1, 0, std::nullopt, {}); });
        expectRejection(1, [&] { world.addMapTileStaticCollision(0, 0, {}); });
        expectRejection(2, [&] {
            world.addMapTileCollisionPrepared(1, 0, std::nullopt, std::move(collisionForNewTile));
        });
        expectRejection(3, [&] {
            world.addMapTileStaticCollisionPrepared(0, 0, std::move(collisionForExistingTile));
        });
        expectRejection(4, [&] { world.addMapTileTerrainCollision(0, 0, terrain); });
        expectRejection(5, [&] { world.removeMapTileCollision(0, 0); });
    });
    worker.join();

    require(std::all_of(rejectedOffThread.begin(), rejectedOffThread.end(),
                        [](bool rejected) { return rejected; }),
            "all ODE collision mutations must reject calls from non-owner threads");
    require(world.loadedMapCollisionTileCount() == 1,
            "rejected worker calls must leave World collision state unchanged");
    world.removeMapTileCollision(0, 0);
    require(world.loadedMapCollisionTileCount() == 0,
            "the World owner thread must still remove collision tiles");
}

} // namespace

int main() {
    try {
        runProbe();
        std::cout << "World collision thread probe passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "World collision thread probe failed: " << error.what() << '\n';
        return 1;
    }
}
