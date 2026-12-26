#include "physics/BusSimulation.h"
#include "physics/World.h"
#include "map/collision/MapCollisionStreamer.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

namespace {

struct StreamerProbeHooks {
    std::mutex mutex;
    std::condition_variable condition;
    const openbus::map::MapDefinition* map = nullptr;
    std::filesystem::path terrainPath;
    bool terrainFailure = false;
    bool staticEnqueued = false;
    bool delayedPublication = false;
    bool retryUnscheduledAtPublication = false;
};

StreamerProbeHooks streamerProbeHooks;
void writeTerrain(const std::filesystem::path& path);

} // namespace

namespace openbus::map {

void collisionStreamerProbePoint(const MapDefinition* map, const char* point,
                                 bool terrainRetryUnscheduled) {
    std::unique_lock lock(streamerProbeHooks.mutex);
    if (streamerProbeHooks.map != map) {
        return;
    }
    const std::string_view stage(point);
    if (stage == "before-static-build") {
        streamerProbeHooks.condition.wait_for(lock, std::chrono::seconds(5), [map] {
            return streamerProbeHooks.map != map || streamerProbeHooks.terrainFailure;
        });
    } else if (stage == "before-terrain-failure") {
        streamerProbeHooks.terrainFailure = true;
        streamerProbeHooks.condition.notify_all();
        streamerProbeHooks.condition.wait_for(lock, std::chrono::seconds(5), [map] {
            return streamerProbeHooks.map != map || streamerProbeHooks.staticEnqueued;
        });
    } else if (stage == "after-static-enqueued") {
        streamerProbeHooks.staticEnqueued = true;
        streamerProbeHooks.condition.notify_all();
    } else if (stage == "before-static-publication" && streamerProbeHooks.terrainFailure &&
               streamerProbeHooks.staticEnqueued) {
        const auto terrainPath = streamerProbeHooks.terrainPath;
        streamerProbeHooks.delayedPublication = true;
        streamerProbeHooks.retryUnscheduledAtPublication = terrainRetryUnscheduled;
        lock.unlock();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        writeTerrain(terrainPath);
    }
}

} // namespace openbus::map

namespace {

using PublicationState = openbus::map::MapCollisionPublicationState;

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
    const auto failed = failedStreamer.tilePublication(0, 0, {{0, 0}});
    require(failed.mapTileExists && failed.geometryResident &&
                failed.terrain == PublicationState::Failed &&
                failed.sourceTileStatic == PublicationState::Published,
            "terminal terrain failure must remain distinct from published static collision");
    failedStreamer.update(5.0, 5.0, {});
    writeTerrain(failedTerrainPath);
    require(failedStreamer.tilePublication(0, 0, {{0, 0}}).terrain ==
                PublicationState::Pending,
            "leaving the desired window resets a terrain failure to pending");
    failedStreamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    require(failedStreamer.tilePublication(0, 0, {{0, 0}}).terrain ==
                PublicationState::Published,
            "repaired terrain must report publication after retry");
}

void verifyRetryDeadlineDuringPublication(const std::filesystem::path& root) {
    const auto mapRoot = root / "publication-retry-map";
    const auto terrainPath = mapRoot / "tile_0.terrain";
    writeText(terrainPath, "invalid");
    auto map = makeTerrainRetryMap(mapRoot, terrainPath);
    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, root / "publication-retry-omsi", world);
    {
        std::lock_guard lock(streamerProbeHooks.mutex);
        streamerProbeHooks.map = &map;
        streamerProbeHooks.terrainPath = terrainPath;
        streamerProbeHooks.terrainFailure = false;
        streamerProbeHooks.staticEnqueued = false;
        streamerProbeHooks.delayedPublication = false;
        streamerProbeHooks.retryUnscheduledAtPublication = false;
    }
    struct ResetHooks {
        ~ResetHooks() {
            std::lock_guard lock(streamerProbeHooks.mutex);
            streamerProbeHooks.map = nullptr;
            streamerProbeHooks.condition.notify_all();
        }
    } resetHooks;
    streamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    {
        std::lock_guard lock(streamerProbeHooks.mutex);
        require(streamerProbeHooks.delayedPublication &&
                    streamerProbeHooks.retryUnscheduledAtPublication,
                "fixture must delay publication while the terrain retry is unscheduled");
    }
    const auto published = streamer.tilePublication(0, 0, {{0, 0}});
    require(published.terrain == PublicationState::Published &&
                published.sourceTileStatic == PublicationState::Published,
            "a retry due during publication must be scheduled before waiting for a worker");
}

void verifyStaticFailure(const std::filesystem::path& root) {
    const std::filesystem::path mapRoot = root / "failed-static-map";
    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    openbus::map::MapTileReference tile;
    tile.textPath = mapRoot / "tile_0.map";
    map.tiles.push_back(tile);
    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, root / "failed-static-omsi", world);
    bool reportedTerminalFailure = false;
    try {
        streamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    } catch (const std::runtime_error& error) {
        reportedTerminalFailure =
            std::string(error.what()).find("Spawn collision could not be built") !=
            std::string::npos;
    }
    const auto failed = streamer.tilePublication(0, 0, {{0, 0}});
    require(reportedTerminalFailure && failed.sourceTileStatic == PublicationState::Failed &&
                failed.terrain == PublicationState::Missing,
            "terminal static failure and absent terrain must not appear published");
    streamer.update(5.0, 5.0, {});
    writeText(tile.textPath, "[version]\n12\n[terrain]\n");
    require(streamer.tilePublication(0, 0, {{0, 0}}).sourceTileStatic ==
                PublicationState::Pending,
            "leaving the desired window resets a static failure to pending");
    streamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    const auto repaired = streamer.tilePublication(0, 0, {{0, 0}});
    require(repaired.sourceTileStatic == PublicationState::Published &&
                repaired.staticBuildDiagnostics &&
                repaired.staticBuildDiagnostics->connectionIndexFinalized &&
                repaired.staticBuildDiagnostics->connectionInputIssues != 0,
            "repaired source tile must retain the unverified earlier connection snapshot");
}

void verifyIncompleteStaticDiagnostics(const std::filesystem::path& root) {
    const auto mapRoot = root / "incomplete-static-map";
    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    openbus::map::MapTileReference source;
    source.textPath = mapRoot / "tile_0.map";
    writeText(source.textPath,
              "[version]\n12\n[terrain]\n"
              "[spline]\ntest spline\nSplines/Missing.sli\n"
              "1\n0\n0\n5\n2\n10\n90\n10\n0\n0\n0\n0\n0\n0\n0\n"
              "[spline]\ntest spline\nSplines/Corrupt.sli\n"
              "2\n0\n0\n5\n2\n10\n90\n10\n0\n0\n0\n0\n0\ninvalid\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\Missing.sco\n77\n5\n5\n0\n0\n0\n0\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\NoCollision.sco\n78\n10\n5\n0\n0\n0\n0\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\Broken.sco\n79\n15\n5\n0\n0\n0\n0\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\Valid.sco\n80\n20\n5\n0\n0\n0\n0\n0\n"
              "[future_section]\nopaque payload\n");
    const auto omsiRoot = root / "incomplete-static-omsi";
    writeText(omsiRoot / "Splines" / "Corrupt.sli",
              "[texture]\nroad.bmp\n[profile]\n0\n"
              "[profilepnt]\n-2\n0\n0\n0\n[profilepnt]\n2\n0\n1\n0\n"
              "[profilepnt]\ninvalid\n0\n0\n0\n");
    writeText(omsiRoot / "Splines" / "texture" / "road.bmp.surf", "invalid");
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "NoCollision.sco", "[nocollision]\n");
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "Valid.sco",
              "[boundingbox]\n2\n2\n2\n0\n0\n0\n");
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "Broken.sco", "[model]\nbroken.cfg\n");
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "broken.cfg",
              "[collision_mesh]\nbroken.o3d\n");
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "broken.o3d", "invalid");
    map.tiles.push_back(source);
    openbus::map::MapTileReference missingTile;
    missingTile.x = 1;
    missingTile.textPath = mapRoot / "missing.map";
    map.tiles.push_back(missingTile);

    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, omsiRoot, world);
    require(!streamer.tilePublication(0, 0, {{0, 0}}).staticBuildDiagnostics,
            "unpublished static collision must not have build diagnostics");
    streamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    const auto published = streamer.tilePublication(0, 0, {{0, 0}});
    require(published.sourceTileStatic == PublicationState::Published &&
                published.staticBuildDiagnostics &&
                published.staticBuildDiagnostics->skippedProfiles == 1 &&
                published.staticBuildDiagnostics->failedSurfaceHeightMaps == 1 &&
                published.staticBuildDiagnostics->profilesWithCollisionInputIssues == 1 &&
                published.staticBuildDiagnostics->malformedSplineChainOffsets == 1 &&
                published.staticBuildDiagnostics->unsupportedTileSections == 1 &&
                published.staticBuildDiagnostics->firstUnsupportedTileSection.find(
                    "[future_section]") != std::string::npos &&
                published.staticBuildDiagnostics->tileInputDiagnostics == 1 &&
                published.staticBuildDiagnostics->firstTileInputDiagnostic.find(
                    "[future_section]") != std::string::npos &&
                published.staticBuildDiagnostics->firstProfileCollisionInputIssue.find(
                    "[profilepnt]") != std::string::npos &&
                published.staticBuildDiagnostics->sceneryIndexTileLoadFailures == 1 &&
                published.staticBuildDiagnostics->sceneryIndexUnresolvedPlacements == 2 &&
                published.staticBuildDiagnostics->sceneryTerrainPositionUncertainties == 2 &&
                published.staticBuildDiagnostics->connectionIndexFinalized &&
                published.staticBuildDiagnostics->connectionInputIssues != 0 &&
                !published.staticBuildDiagnostics->firstConnectionInputIssue.empty(),
            "published collision must retain road and scenery index failures without "
            "treating no-collision objects as missing");
    streamer.update(900.0, 900.0, {});
    const auto evicted = streamer.tilePublication(0, 0, {});
    require(evicted.sourceTileStatic == PublicationState::Pending &&
                !evicted.staticBuildDiagnostics,
            "evicted collision must not retain stale build diagnostics");
}

void verifyUnsupportedProfileWarning(const std::filesystem::path& root) {
    const auto mapRoot = root / "unsupported-profile-map";
    const auto omsiRoot = root / "unsupported-profile-omsi";
    writeText(omsiRoot / "Splines" / "Test.sli",
              "[texture]\nroad.bmp\n[profile]\n0\n"
              "[profilepnt]\n-2\n0\n0\n0\n[profilepnt]\n2\n0\n1\n0\n"
              "[future_profile_directive]\n");
    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    openbus::map::MapTileReference source;
    source.textPath = mapRoot / "tile_0.map";
    writeText(source.textPath, "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Test.sli\n"
                               "10\n0\n0\n5\n2\n10\n90\n10\n0\n0\n0\n0\n0\n0\n0\n0\n");
    map.tiles.push_back(source);

    {
        World world(0.0, {}, {}, false);
        openbus::map::MapCollisionStreamer streamer(map, omsiRoot, world);
        streamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
        const auto publication = streamer.tilePublication(0, 0, {{0, 0}});
        require(publication.staticBuildDiagnostics &&
                    publication.staticBuildDiagnostics->profilesWithUnsupportedDirectives == 1 &&
                    publication.staticBuildDiagnostics->skippedProfiles == 0 &&
                    publication.staticBuildDiagnostics->skippedSplines == 0 &&
                    publication.staticBuildDiagnostics->profilesWithCollisionInputIssues == 0 &&
                    publication.staticBuildDiagnostics->tileInputDiagnostics == 0 &&
                    publication.staticBuildDiagnostics->unsupportedTileSections == 0,
                "unsupported profile fixture must isolate that diagnostic");
    }
}

void verifySourceTileOverlap(const std::filesystem::path& root) {
    const auto mapRoot = root / "overlap-map";
    const auto omsiRoot = root / "overlap-omsi";
    writeText(omsiRoot / "Splines" / "Test.sli",
              "[texture]\nroad.bmp\n[profile]\n0\n"
              "[profilepnt]\n-2\n0\n0\n0\n[profilepnt]\n2\n0\n1\n0\n");
    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    for (int x = 0; x < 2; ++x) {
        openbus::map::MapTileReference tile;
        tile.x = x;
        tile.textPath = mapRoot / ("tile_" + std::to_string(x) + ".map");
        tile.terrainPath = mapRoot / ("tile_" + std::to_string(x) + ".terrain");
        tile.hasTerrainFile = true;
        const std::string road =
            x == 0 ? "[spline]\ntest spline\nSplines/Test.sli\n"
                     "1\n0\n0\n295\n2\n10\n90\n10\n0\n0\n0\n0\n0\n0\n0\n"
                   : "";
        writeText(tile.textPath, "[version]\n12\n[terrain]\n" + road);
        writeTerrain(tile.terrainPath);
        map.tiles.push_back(std::move(tile));
    }
    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, omsiRoot, world, 0, 0);
    streamer.waitForTileCollision(305.0, 10.0, {{1, 0}});
    const auto target = streamer.tilePublication(1, 0, {{1, 0}});
    const auto source = streamer.tilePublication(0, 0, {{1, 0}});
    const auto terrainHit = world.raycastStatic({302.0, 10.0, 10.0}, {0.0, 0.0, -1.0}, 15.0);
    require(target.terrain == PublicationState::Published &&
                target.sourceTileStatic == PublicationState::Published &&
                !source.geometryResident && source.sourceTileStatic == PublicationState::Pending &&
                terrainHit && *terrainHit > 9.9,
            "target publication cannot establish collision from an unpublished overlapping road");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (streamer.tilePublication(0, 0, {{1, 0}}).sourceTileStatic !=
               PublicationState::Published &&
           std::chrono::steady_clock::now() < deadline) {
        streamer.update(305.0, 10.0, {{1, 0}}, {{0, 0}});
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    streamer.update(305.0, 10.0, {{1, 0}}, {{0, 0}});
    const auto prefetched = streamer.tilePublication(0, 0, {{1, 0}});
    const auto roadHit = world.raycastStatic({302.0, 10.0, 10.0}, {0.0, 0.0, -1.0}, 15.0);
    require(!prefetched.geometryResident &&
                prefetched.sourceTileStatic == PublicationState::Published &&
                roadHit && *roadHit > 7.9 && *roadHit < 8.1,
            "explicit prefetch publishes and retains overlapping source collision without visuals");
    streamer.waitForTileCollision(305.0, 10.0, {{1, 0}});
    require(streamer.tilePublication(0, 0, {{1, 0}}).sourceTileStatic ==
                PublicationState::Published,
            "waiting for a tile preserves explicit prefetch requests");
    streamer.update(305.0, 10.0, {}, {{0, 0}});
    streamer.update(305.0, 10.0, {});
    const auto released = streamer.tilePublication(0, 0, {{1, 0}});
    const auto retainedCenter = streamer.tilePublication(1, 0, {});
    require(released.sourceTileStatic == PublicationState::Pending &&
                retainedCenter.sourceTileStatic == PublicationState::Published,
            "released prefetch is evicted while previous active collision remains resident");
    streamer.update(305.0, 10.0, {{1, 0}}, {{0, 0}});
    streamer.update(305.0, 10.0, {{1, 0}});
    streamer.waitForPendingBuilds();
    streamer.update(305.0, 10.0, {{1, 0}});
    streamer.update(305.0, 10.0, {{1, 0}});
    require(streamer.tilePublication(0, 0, {{1, 0}}).sourceTileStatic ==
                PublicationState::Pending,
            "a released request must not publish stale completed work");
    const auto reprefetchDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (streamer.tilePublication(0, 0, {{1, 0}}).sourceTileStatic !=
               PublicationState::Published &&
           std::chrono::steady_clock::now() < reprefetchDeadline) {
        streamer.update(305.0, 10.0, {{1, 0}}, {{0, 0}});
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    streamer.update(5.0, 10.0, {}, {{0, 0}});
    streamer.update(305.0, 10.0, {});
    require(streamer.tilePublication(0, 0, {}).sourceTileStatic == PublicationState::Published,
            "an explicitly requested center remains resident when moving to an unready tile");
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

void verifyWaitWithFullPrefetch(const std::filesystem::path& root) {
    const auto mapRoot = root / "full-prefetch-map";
    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    std::vector<openbus::map::MapTileCoordinate> requested;
    for (int x = 0; x <= 64; ++x) {
        openbus::map::MapTileReference tile;
        tile.x = x;
        tile.textPath = mapRoot / ("tile_" + std::to_string(x) + ".map");
        tile.terrainPath = mapRoot / ("tile_" + std::to_string(x) + ".terrain");
        tile.hasTerrainFile = true;
        writeText(tile.textPath, "[version]\n12\n[terrain]\n");
        writeTerrain(tile.terrainPath);
        map.tiles.push_back(std::move(tile));
        if (x != 0) {
            requested.emplace_back(x, 0);
        }
    }
    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, root / "full-prefetch-omsi", world, 0, 0);
    streamer.update(5.0, 5.0, {}, requested);
    streamer.waitForPendingBuilds();
    streamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    const auto center = streamer.tilePublication(0, 0, {{0, 0}});
    require(center.terrain == PublicationState::Published &&
                center.sourceTileStatic == PublicationState::Published,
            "center wait drains completed prefetch when both job queues are full");
}

void verifyExplicitRequestPriority(const std::filesystem::path& root) {
    const auto mapRoot = root / "explicit-priority-map";
    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    std::vector<openbus::map::MapTileCoordinate> visible;
    for (int x = 0; x <= 64; ++x) {
        openbus::map::MapTileReference tile;
        tile.x = x;
        tile.textPath = mapRoot / ("tile_" + std::to_string(x) + ".map");
        writeText(tile.textPath, "[version]\n12\n[terrain]\n");
        map.tiles.push_back(std::move(tile));
        visible.emplace_back(x, 0);
    }
    openbus::map::MapTileReference remote;
    remote.x = 100;
    remote.textPath = mapRoot / "remote.map";
    writeText(remote.textPath, "[version]\n12\n[terrain]\n");
    map.tiles.push_back(std::move(remote));
    const std::vector<openbus::map::MapTileCoordinate> requested = {{100, 0}};
    World world(0.0, {}, {}, false);
    openbus::map::MapCollisionStreamer streamer(map, root / "priority-omsi", world, 64, 64);
    streamer.update(5.0, 5.0, visible, requested);
    streamer.waitForPendingBuilds();
    streamer.update(5.0, 5.0, visible, requested);
    streamer.update(5.0, 5.0, visible, requested);
    require(streamer.tilePublication(0, 0, visible).sourceTileStatic ==
                PublicationState::Published &&
                streamer.tilePublication(100, 0, visible).sourceTileStatic ==
                    PublicationState::Published,
            "center and explicitly requested source must precede visual-neighbor backlog");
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
#ifdef _WIN32
    require(_putenv_s("OPENBUS_LOG_FILE", "NUL") == 0 &&
                _putenv_s("OPENBUS_LOG_LEVEL", "WARNING") == 0,
            "could not configure collision probe logging");
#else
    require(setenv("OPENBUS_LOG_FILE", "/dev/null", 1) == 0 &&
                setenv("OPENBUS_LOG_LEVEL", "WARNING", 1) == 0,
            "could not configure collision probe logging");
#endif
    std::ostringstream captured;
    struct RestoreOutput {
        std::ostringstream& captured;
        std::streambuf* previous;
        ~RestoreOutput() {
            Logger::Flush();
            std::cout.rdbuf(previous);
            std::cout << captured.str();
        }
    } restore{captured, std::cout.rdbuf(captured.rdbuf())};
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
    const auto missingTile = streamer.tilePublication(50, 0, {{50, 0}});
    require(!missingTile.mapTileExists && missingTile.geometryResident &&
                missingTile.terrain == PublicationState::Missing &&
                missingTile.sourceTileStatic == PublicationState::Missing,
            "a geometry coordinate without a map tile has no collision coverage");
    const auto initial = streamer.tilePublication(0, 0, {});
    require(initial.mapTileExists && !initial.geometryResident &&
                initial.terrain == PublicationState::Pending &&
                initial.sourceTileStatic == PublicationState::Pending &&
                streamer.loadedTileCount() == 0 && world.loadedMapCollisionTileCount() == 0,
            "a read-only query must not load a tile or conceal missing geometry");
    streamer.update(5.0, 5.0, {{0, 0}});
    streamer.waitForPendingBuilds();
    const auto unpublished = streamer.tilePublication(0, 0, {{0, 0}});
    require(unpublished.terrain == PublicationState::Pending &&
                unpublished.sourceTileStatic == PublicationState::Pending,
            "worker completion alone is not owner-thread publication");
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
    const auto published = streamer.tilePublication(0, 0, {{0, 0}});
    require(published.mapTileExists && published.geometryResident &&
                published.terrain == PublicationState::Published &&
                published.sourceTileStatic == PublicationState::Published &&
                published.staticBuildDiagnostics &&
                published.staticBuildDiagnostics->skippedProfiles == 0 &&
                published.staticBuildDiagnostics->skippedSplines == 0 &&
                published.staticBuildDiagnostics->sceneryCollisionMeshesMissing == 0 &&
                published.staticBuildDiagnostics->sceneryIndexTileLoadFailures == 0 &&
                published.staticBuildDiagnostics->sceneryIndexUnresolvedPlacements == 0,
            "terrain and source-tile static publication must be reported independently");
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
    const auto evicted = streamer.tilePublication(0, 0, {{0, 0}});
    require(evicted.terrain == PublicationState::Pending &&
                evicted.sourceTileStatic == PublicationState::Pending,
            "an evicted tile must not retain published component states");
    const auto noTerrain = streamer.tilePublication(3, 0, {{3, 0}});
    require(noTerrain.sourceTileStatic == PublicationState::Published &&
                noTerrain.terrain == PublicationState::Missing,
            "static publication must not hide a missing terrain sidecar");
    updateUntilSettled(
        -0.01, 5.0,
        openbus::map::selectMapTilesWithinRadius(mapTileCoordinates, -0.01, 5.0, 2), 4,
        "negative world positions should use floor-based tile selection");
    streamer.waitForTileCollision(
        5.0, 5.0,
        openbus::map::selectMapTilesWithinRadius(mapTileCoordinates, -0.01, 5.0, 2));
    const auto reentered = streamer.tilePublication(0, 0, {{0, 0}});
    require(reentered.terrain == PublicationState::Published &&
                reentered.sourceTileStatic == PublicationState::Published,
            "re-entered tiles must report their newly published components");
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
    const auto retained = streamer.tilePublication(2, 0, {});
    require(!retained.geometryResident && retained.sourceTileStatic == PublicationState::Published,
            "retained collision and missing current geometry must be reported independently");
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
    const auto preloaded = preloadedStreamer.tilePublication(0, 0, {{0, 0}});
    require(preloaded.terrain == PublicationState::Published &&
                preloaded.sourceTileStatic == PublicationState::Pending &&
                preloadedStreamer.loadedTileCount() == 1,
            "preloaded terrain and tile count must not imply static publication");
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
    const auto preloadedEvicted = preloadedStreamer.tilePublication(0, 0, {{3, 0}});
    require(!preloadedEvicted.geometryResident &&
                preloadedEvicted.terrain == PublicationState::Published &&
                preloadedEvicted.sourceTileStatic == PublicationState::Pending,
            "preloaded terrain persists independently after source static collision eviction");
    preloadedStreamer.waitForTileCollision(5.0, 5.0, {{0, 0}});
    require(hasPreloadedStation(), "returning to preloaded terrain should restore static collision");
    verifyTerrainRetry(root);
    verifyRetryDeadlineDuringPublication(root);
    verifyStaticFailure(root);
    verifyIncompleteStaticDiagnostics(root);
    verifyUnsupportedProfileWarning(root);
    verifySourceTileOverlap(root);
    verifyRetryBudgetAcrossWindowChanges(root);
    verifyWaitWithFullPrefetch(root);
    verifyExplicitRequestPriority(root);
    Logger::Flush();
    require(captured.str().find(
                "profiles with unsupported directives=1, first=" +
                openbus::pathToUtf8(root / "unsupported-profile-omsi")) != std::string::npos &&
                captured.str().find("[future_profile_directive]") != std::string::npos,
            "an unsupported profile directive alone must trigger the collision warning");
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
