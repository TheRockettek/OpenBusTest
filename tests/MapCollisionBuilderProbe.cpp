#include "map/collision/MapCollisionBuilder.h"
#include "map/geometry/MapRoadGeometry.h"
#include "map/geometry/MapSceneryPlacement.h"
#include "map/geometry/MapSplineProfile.h"
#include "physics/World.h"
#include "ProbeTempDirectory.h"

#include <ode/ode.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {
std::atomic<bool> watchingRoadAllocations{false};
std::atomic<bool> oversizedRoadAllocationAttempted{false};

struct WatchRoadAllocations {
    WatchRoadAllocations() {
        oversizedRoadAllocationAttempted.store(false, std::memory_order_relaxed);
        watchingRoadAllocations.store(true, std::memory_order_relaxed);
    }
    ~WatchRoadAllocations() {
        watchingRoadAllocations.store(false, std::memory_order_relaxed);
    }
};
}

void* operator new(std::size_t size) {
    if (watchingRoadAllocations.load(std::memory_order_relaxed) && size >= 16 * 1024 * 1024) {
        oversizedRoadAllocationAttempted.store(true, std::memory_order_relaxed);
        throw std::bad_alloc();
    }
    if (void* memory = std::malloc(size == 0 ? 1 : size)) {
        return memory;
    }
    throw std::bad_alloc();
}

void operator delete(void* memory) noexcept {
    std::free(memory);
}

void operator delete(void* memory, std::size_t) noexcept {
    std::free(memory);
}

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
        throw std::runtime_error("failed to write map collision fixture: " + path.string());
    }
}

void writeU16(std::ofstream& output, std::uint16_t value) {
    output.put(static_cast<char>(value & 0xff));
    output.put(static_cast<char>((value >> 8) & 0xff));
}

void writeU32(std::ofstream& output, std::uint32_t value) {
    for (unsigned int byte = 0; byte < 4; ++byte) {
        output.put(static_cast<char>((value >> (byte * 8)) & 0xff));
    }
}

void writeF32(std::ofstream& output, float value) {
    writeU32(output, std::bit_cast<std::uint32_t>(value));
}

void writeSurfaceBitmap(const std::filesystem::path& path, bool constant = false) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("failed to write surface-height fixture");
    }
    const auto writeU16 = [&](std::uint16_t value) {
        output.put(static_cast<char>(value & 0xffU));
        output.put(static_cast<char>((value >> 8) & 0xffU));
    };
    const auto writeU32 = [&](std::uint32_t value) {
        for (unsigned int byte = 0; byte < 4; ++byte) {
            output.put(static_cast<char>((value >> (byte * 8)) & 0xffU));
        }
    };
    output.put('B');
    output.put('M');
    writeU32(62);
    writeU16(0);
    writeU16(0);
    writeU32(54);
    writeU32(40);
    writeU32(2);
    writeU32(1);
    writeU16(1);
    writeU16(24);
    writeU32(0);
    writeU32(8);
    writeU32(0);
    writeU32(0);
    writeU32(0);
    writeU32(0);
    const std::array<unsigned char, 8> row =
        constant ? std::array<unsigned char, 8>{0, 0, 0, 0, 0, 0, 0, 0}
                 : std::array<unsigned char, 8>{0, 0, 0, 255, 255, 255, 0, 0};
    output.write(reinterpret_cast<const char*>(row.data()),
                 static_cast<std::streamsize>(row.size()));
}

void writeJunctionO3D(const std::filesystem::path& path) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("failed to write junction O3D fixture");
    }
    output.put(static_cast<char>(0x84));
    output.put(static_cast<char>(0x19));
    output.put(static_cast<char>(3));
    output.put(static_cast<char>(0x17)); // Vertex list
    writeU16(output, 3);
    const std::array<std::array<float, 3>, 3> positions = {
        std::array<float, 3>{0.0F, 0.0F, 0.0F},
        std::array<float, 3>{1.0F, 0.0F, 0.0F},
        std::array<float, 3>{0.0F, 0.0F, 1.0F}};
    for (const auto& position : positions) {
        for (float value : position) {
            writeF32(output, value);
        }
        for (int value = 0; value < 5; ++value) {
            writeF32(output, value == 2 ? 1.0F : 0.0F);
        }
    }
    output.put(static_cast<char>(0x49)); // Triangle list
    writeU16(output, 1);
    // This winding is upward in the O3D right/up/forward frame. O3DLoader's
    // axis swap flips it; the map collision builder must reverse it again.
    writeU16(output, 0);
    writeU16(output, 2);
    writeU16(output, 1);
    writeU16(output, 0);
}

void writePoleO3D(const std::filesystem::path& path) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("failed to write pole O3D fixture");
    }
    output.put(static_cast<char>(0x84));
    output.put(static_cast<char>(0x19));
    output.put(static_cast<char>(3));
    output.put(static_cast<char>(0x17));
    writeU16(output, 5);
    const std::array<std::array<float, 3>, 5> positions = {
        std::array<float, 3>{0.9F, 0.5F, 0.3F},
        std::array<float, 3>{1.1F, 0.5F, 0.3F},
        std::array<float, 3>{1.0F, 4.5F, 0.3F},
        std::array<float, 3>{4.0F, 4.5F, 0.3F},
        std::array<float, 3>{4.0F, 4.0F, 0.3F}};
    for (const auto& position : positions) {
        for (float value : position) {
            writeF32(output, value);
        }
        for (int value = 0; value < 5; ++value) {
            writeF32(output, value == 2 ? 1.0F : 0.0F);
        }
    }
    output.put(static_cast<char>(0x49));
    writeU16(output, 2);
    writeU16(output, 0);
    writeU16(output, 2);
    writeU16(output, 1);
    writeU16(output, 0);
    writeU16(output, 2);
    writeU16(output, 3);
    writeU16(output, 4);
    writeU16(output, 0);
}

void writeLongBridgeO3D(const std::filesystem::path& path) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("failed to write long bridge O3D fixture");
    }
    output.put(static_cast<char>(0x84));
    output.put(static_cast<char>(0x19));
    output.put(static_cast<char>(3));
    output.put(static_cast<char>(0x17));
    writeU16(output, 3);
    const std::array<std::array<float, 3>, 3> positions = {
        std::array<float, 3>{50.0F, 0.0F, 50.0F},
        std::array<float, 3>{650.0F, 0.0F, 50.0F},
        std::array<float, 3>{50.0F, 0.0F, 250.0F}};
    for (const auto& position : positions) {
        for (float value : position) {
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

std::string splineMapText() {
    return "[version]\n12\n[terrain]\n[spline]\n"
           "test spline\n"
           "Splines/Test.sli\n"
           "1\n0\n0\n"
           "10\n2\n20\n0\n10\n0\n0\n0\n0\n0\n0\n0\n0\n0\n";
}

void runLinkedProbe() {
    using namespace openbus::map;
    const auto root = openbus::probe::makeProbeDirectory("OpenBusMapLinkedCollisionProbe");
        const auto mapRoot = root / "map";
        const auto omsiRoot = root / "omsi";
        const std::string crossSection =
          "[TEXTURE]\nroad.bmp\n-<DISABLED>-\n[nocollision]\n-<ENABLED>-\n[PROFILE]\n0\n"
          "[PROFILEPNT]\n-2\n0.25\n0\n0.2\n[PROFILEPNT]\n2\n0.25\n1\n0.2\n";
                writeText(omsiRoot / "Splines" / "Test.sli",
              "[halfcantwidth]\n0.06\n[heightprofile]\n-0.2\n0.2\n0\n0\n" +
                                    crossSection);
                writeText(omsiRoot / "Splines" / "Wide.sli",
              "[halfcantwidth]\n0.12\n[heightprofile]\n-0.3\n0.3\n0\n0\n" +
                                    crossSection);
    MapDefinition map;
        map.rootPath = mapRoot;
    MapTileReference aTile;
        aTile.textPath = mapRoot / "tile_0_0.map";
    MapTileReference bTile;
    bTile.x = 1;
        bTile.textPath = mapRoot / "tile_1_0.map";
    writeText(aTile.textPath,
          "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Test.sli\n"
          "10\n0\n20\n290\n0\n0\n90\n10\n0\n12\n12\n200\n200\n0.5\n0.5\n0\n\n");
    writeText(bTile.textPath,
            "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Wide.sli\n"
          "20\n10\n0\n0\n1.25\n0\n0\n10\n0\n-11.2\n-11.2\n-120\n-120\n-0.25\n0\n10\n\n");
    map.tiles = {aTile, bTile};
        const auto full = buildMapRoadCollision(map, omsiRoot);
        const auto first = buildMapRoadCollisionTile(map, omsiRoot, 0, 0);
        const auto second = buildMapRoadCollisionTile(map, omsiRoot, 1, 0);
    require(full.meshes.size() == 2 && first.meshes.size() == 1 && second.meshes.size() == 1,
        "linked cross-tile roads remain partitioned for independent streaming");
    require(full.meshes[0].vertices == first.meshes[0].vertices &&
        full.meshes[1].vertices == second.meshes[0].vertices &&
        full.meshes[0].indices == first.meshes[0].indices &&
        full.meshes[1].indices == second.meshes[0].indices,
        "stitched collision is identical for full-map and independent tile builds");
    const auto& firstVertices = first.meshes[0].vertices;
    const auto& secondVertices = second.meshes[0].vertices;
    require(firstVertices.size() >= 6 && secondVertices.size() >= 6,
            "linked roads contain both seam edge vertices");
    for (std::size_t coordinate = 0; coordinate < 6; ++coordinate) {
        require(std::abs(firstVertices[firstVertices.size() - 6 + coordinate] -
                         secondVertices[coordinate]) < 1.0e-8,
                "cross-tile skew/cant/gradient seam has no collision crack");
    }
    // Shared center 1.225, grade/skew lift +/-0.276, profile height 0.25,
    // and separately clamped mean cant lift +/-(-0.06 + 0.072).
    require(std::abs(secondVertices[2] - 1.187) < 1.0e-8 &&
                std::abs(secondVertices[5] - 1.763) < 1.0e-8,
            "seam height averages each authored width's cant displacement independently");
    const auto connections = loadMapRoadConnections(map, omsiRoot);
    const std::array<const MapTileReference*, 2> references = {&aTile, &bTile};
    const std::array<const StaticCollisionMesh*, 2> meshes = {
        &first.meshes[0], &second.meshes[0]};
    for (std::size_t tileIndex = 0; tileIndex < references.size(); ++tileIndex) {
        const auto& reference = *references[tileIndex];
        const auto& mesh = *meshes[tileIndex];
        const auto cached = buildMapRoadCollisionTile(map, omsiRoot, reference.x, reference.y,
                                                      &connections);
        require(cached.meshes.size() == 1 && cached.meshes[0].vertices == mesh.vertices &&
                    cached.meshes[0].indices == mesh.indices,
                "retained hydrated connections match independently loaded tile metadata");
        const auto tile = loadMapTile(reference);
        const auto& spline = tile.splines.front();
        const auto profile = loadMapSplineProfile(omsiRoot / spline.assetPath);
        const auto cantHalfWidth = mapSplineProfileCantHalfWidth(profile);
        const double expectedWidth = tileIndex == 0 ? 0.06 : 0.12;
        require(cantHalfWidth.has_value() &&
                    std::abs(*cantHalfWidth - expectedWidth) < 1.0e-9,
                "collision profiles expose distinct authored cant half-widths");
        const auto samples = tessellateMapSpline(
            reference.x * OMSI_TILE_SIZE_METERS + spline.localX,
            reference.y * OMSI_TILE_SIZE_METERS + spline.localY,
            spline.rotationDegrees, spline.length, spline.radius);
        const auto rendered = buildMapRoadSectionGeometry(
            spline, samples, profile.sections[0],
            connections.joinsFor(spline, reference.x, reference.y), cantHalfWidth);
        require(rendered.vertices.size() * 3 == mesh.vertices.size(),
                "collision retains shared renderer road vertices");
        for (std::size_t vertex = 0; vertex < rendered.vertices.size(); ++vertex) {
            require(rendered.vertices[vertex].x == mesh.vertices[vertex * 3] &&
                        rendered.vertices[vertex].y == mesh.vertices[vertex * 3 + 1] &&
                        rendered.vertices[vertex].z == mesh.vertices[vertex * 3 + 2],
                    "collision and render skew/stitching use identical XYZ geometry");
        }
        require(rendered.indices.size() == mesh.indices.size(),
                "collision retains shared renderer road triangles");
        for (std::size_t index = 0; index < rendered.indices.size(); index += 3) {
            require(rendered.indices[index] == mesh.indices[index] &&
                        rendered.indices[index + 1] == mesh.indices[index + 2] &&
                        rendered.indices[index + 2] == mesh.indices[index + 1],
                    "collision matches renderer indices with only ODE winding reversed");
        }
    }
    MapTileReference missing;
    missing.x = 99;
    missing.textPath = mapRoot / "missing.map";
    map.tiles.push_back(missing);
    require(buildMapRoadCollisionTile(map, omsiRoot, 0, 0).meshes[0].vertices == firstVertices,
        "missing unrelated tile cannot break selected-tile seam metadata loading");
    openbus::probe::removeProbeDirectory(root);
}

void runNoCollisionProbe() {
    using namespace openbus::map;
    const auto root = openbus::probe::makeProbeDirectory("OpenBusMapNoCollisionProbe");
    const auto mapRoot = root / "map";
    const auto omsiRoot = root / "omsi";
    writeText(omsiRoot / "Splines" / "NoCollision.sli",
              "[nocollision]\n[texture]\nroad.bmp\n[profile]\n0\n"
              "[profilepnt]\n-2\n0\n0\n0\n"
              "[profilepnt]\n2\n0\n1\n0\n");

    MapDefinition map;
    map.rootPath = mapRoot;
    MapTileReference tile;
    tile.textPath = mapRoot / "tile_0_0.map";
    std::string tileText = splineMapText();
    const std::string oldAsset = "Splines/Test.sli";
    const std::size_t assetOffset = tileText.find(oldAsset);
    require(assetOffset != std::string::npos, "collision fixture contains its spline asset path");
    tileText.replace(assetOffset, oldAsset.size(), "Splines/NoCollision.sli");
    writeText(tile.textPath, tileText);
    map.tiles.push_back(tile);

    const MapSplineProfile profile = loadMapSplineProfile(omsiRoot / "Splines" / "NoCollision.sli");
    require(profile.noCollision && profile.sections.size() == 1 &&
                profile.sections.front().points.size() == 2,
            "[nocollision] profile remains parsed with its visible cross-section");
    const MapRoadCollisionResult result = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    require(result.tilesVisited == 1 && result.skippedProfiles == 0 &&
                result.skippedSplines == 0 && result.splineSectionsAdded == 0 &&
                result.meshes.empty(),
            "[nocollision] spline profile contributes no road collision geometry");
    openbus::probe::removeProbeDirectory(root);
}

void runRoadGenerationBudgetProbe() {
    using namespace openbus::map;
    const auto root = openbus::probe::makeProbeDirectory("OpenBusRoadGenerationBudgetProbe");
    const auto omsiRoot = root / "omsi";
    writeText(omsiRoot / "Splines" / "Test.sli",
              "[texture]\nroad.bmp\n[profile]\n0\n"
              "[profilepnt]\n-2\n0\n0\n0\n[profilepnt]\n2\n0\n1\n0\n"
              "[profile]\n0\n[profilepnt]\n-2\n0\n0\n0\n"
              "[profilepnt]\n2\n0\n1\n0\n");
    MapDefinition map;
    map.rootPath = root / "map";
    MapTileReference tile;
    tile.textPath = map.rootPath / "tile_0_0.map";
    writeText(tile.textPath, splineMapText());
    map.tiles.push_back(tile);
    const auto exact = buildMapSplineCollisionTile(map, omsiRoot, 0, 0, nullptr, 24);
    require(exact.splineSectionsAdded == 2 && exact.meshes.size() == 1 &&
                exact.meshes.front().vertices.size() / 3 == 24,
            "road generation accepts the exact aggregate vertex limit");
    bool rejected = false;
    try {
        (void)buildMapSplineCollisionTile(map, omsiRoot, 0, 0, nullptr, 23);
    } catch (const std::length_error& error) {
        rejected = std::string(error.what()).find("tile_0_0.map") != std::string::npos;
    }
    require(rejected, "road generation reports the source when its aggregate limit is exceeded");
    openbus::probe::removeProbeDirectory(root);
}

void runSurfaceHeightMapProbe() {
    using namespace openbus::map;
    const auto root = openbus::probe::makeProbeDirectory("OpenBusMapSurfaceHeightMapProbe");
    const auto mapRoot = root / "map";
    const auto omsiRoot = root / "omsi";
    const auto profilePath = omsiRoot / "Splines" / "Markings.sli";
    const auto texturePath = omsiRoot / "Texture" / "Markings" / "White.dds";
    const auto surfacePath = omsiRoot / "Texture" / "Markings" / "White.dds.surf";
    writeText(profilePath, "[texture]\nMarkings/White.dds\n[profile]\n0\n"
                           "[profilepnt]\n-2\n0\n0\n0.1\n"
                           "[profilepnt]\n2\n0\n1\n0.1\n");
    writeText(texturePath, "fixture texture");
    writeText(omsiRoot / "Texture" / "Markings" / "White.dds.CFG",
              "[puddles]\n[surface]\n8\n");
    writeSurfaceBitmap(surfacePath);

    MapDefinition map;
    map.rootPath = mapRoot;
    MapTileReference tile;
    tile.textPath = mapRoot / "tile_0_0.map";
    std::string tileText = splineMapText();
    const std::string originalProfile = "Splines/Test.sli";
    const std::size_t profileOffset = tileText.find(originalProfile);
    require(profileOffset != std::string::npos, "surface fixture has a spline profile path");
    tileText.replace(profileOffset, originalProfile.size(), "Splines/Markings.sli");
    writeText(tile.textPath, tileText);
    map.tiles.push_back(tile);

    const MapRoadCollisionResult result = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    require(result.splineSectionsAdded == 1 && result.meshes.size() == 1 &&
                result.failedSurfaceHeightMaps == 0,
            "surface height map retains road marking collision");
    const StaticCollisionMesh& mesh = result.meshes.front();
    const std::size_t generatedVertices = 12 + mesh.vertices.size() / 3;
    const auto exactBudget =
        buildMapSplineCollisionTile(map, omsiRoot, 0, 0, nullptr, generatedVertices);
    require(exactBudget.meshes.front().vertices == mesh.vertices,
            "surface generation accepts the exact aggregate vertex limit");
    bool rejectedSurfaceBudget = false;
    try {
        (void)buildMapSplineCollisionTile(map, omsiRoot, 0, 0, nullptr, generatedVertices - 1);
    } catch (const std::length_error&) {
        rejectedSurfaceBudget = true;
    }
    require(rejectedSurfaceBudget,
            "surface subdivisions count toward the aggregate road vertex limit");
    require(mesh.triangleSurfaces.size() == mesh.indices.size() / 3 &&
                std::all_of(mesh.triangleSurfaces.begin(), mesh.triangleSurfaces.end(),
                            [](const auto& surface) {
                                return surface && surface->type == 8 && surface->moisture &&
                                       surface->puddles;
                            }),
            "road collision triangles retain texture surface metadata");
    {
        World world(0.0, {}, {mesh}, false);
        const dGeomID geometry = dSpaceGetGeom(world.collisionSpace(), 0);
        const auto surface = world.collisionSurface(geometry, 0);
        require(surface && surface->type == 8 && surface->moisture && surface->puddles &&
                    !world.collisionSurface(geometry, -1) &&
                    !world.collisionSurface(geometry, static_cast<int>(mesh.indices.size() / 3)),
                "wheel-contact surface lookup retains metadata and checks triangle bounds");
        world.addMapTileCollision(1, 0, std::nullopt, {mesh, mesh, mesh});
        const auto afterGrowth = world.collisionSurface(geometry, 0);
        require(afterGrowth && afterGrowth->type == 8,
                "surface lookup survives collision storage growth");
        world.removeMapTileCollision(1, 0);
        const auto afterUnload = world.collisionSurface(geometry, 0);
        require(afterUnload && afterUnload->type == 8,
                "surface lookup survives another tile unloading");
        StaticCollisionMesh invalid = mesh;
        invalid.triangleSurfaces.pop_back();
        bool rejected = false;
        try {
            world.addMapTileCollision(2, 0, std::nullopt, {invalid});
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected && world.loadedMapCollisionTileCount() == 0,
                "misaligned surface metadata is rejected without publishing a collision tile");
    }
    double minimumHeight = std::numeric_limits<double>::infinity();
    double maximumHeight = -std::numeric_limits<double>::infinity();
    for (std::size_t index = 2; index < mesh.vertices.size(); index += 3) {
        minimumHeight = std::min(minimumHeight, mesh.vertices[index]);
        maximumHeight = std::max(maximumHeight, mesh.vertices[index]);
    }
    require(mesh.vertices.size() > 3 * (11 * 2),
            "surface height map subdivides road collision to sample texture details");
    require(!mesh.surfaceHeightMapIndices.empty() && mesh.surfaceHeightMapIndices.size() % 3 == 0 &&
                std::all_of(mesh.surfaceHeightMapIndices.begin(),
                            mesh.surfaceHeightMapIndices.end(),
                            [&](int index) {
                                return index >= 0 &&
                                       static_cast<std::size_t>(index) < mesh.vertices.size() / 3;
                            }),
            "surface-height-map triangles are separately identified for the collision outline");
    if (!(minimumHeight < 1.985 && maximumHeight > 2.015)) {
        throw std::runtime_error("surface-map collision heights are " +
                                 std::to_string(minimumHeight) + " to " +
                                 std::to_string(maximumHeight));
    }

    writeText(tile.textPath,
              "[version]\n12\n[terrain]\n[spline]\ntest spline\nSplines/Markings.sli\n"
              "1\n0\n0\n10\n2\n20\n0\n10\n0\n0\n0\n0\n0\n0\nmirror\n");
    const MapRoadCollisionResult mirroredResult = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    require(mirroredResult.meshes.size() == 1 &&
                !mirroredResult.meshes.front().surfaceHeightMapIndices.empty(),
            "mirrored surface-height-map road keeps tagged collision geometry");
    const StaticCollisionMesh& mirroredMesh = mirroredResult.meshes.front();
    for (std::size_t index = 0; index + 2 < mirroredMesh.indices.size(); index += 3) {
        const std::size_t first = static_cast<std::size_t>(mirroredMesh.indices[index]) * 3;
        const std::size_t second = static_cast<std::size_t>(mirroredMesh.indices[index + 1]) * 3;
        const std::size_t third = static_cast<std::size_t>(mirroredMesh.indices[index + 2]) * 3;
        const double firstEdgeX = mirroredMesh.vertices[second] - mirroredMesh.vertices[first];
        const double firstEdgeY =
            mirroredMesh.vertices[second + 1] - mirroredMesh.vertices[first + 1];
        const double secondEdgeX = mirroredMesh.vertices[third] - mirroredMesh.vertices[first];
        const double secondEdgeY =
            mirroredMesh.vertices[third + 1] - mirroredMesh.vertices[first + 1];
        require(firstEdgeX * secondEdgeY - firstEdgeY * secondEdgeX > 0.0,
                "mirrored .surf collision winding remains upward-facing for ODE");
    }
    writeSurfaceBitmap(surfacePath, true);
    writeText(tile.textPath, tileText);
    const MapRoadCollisionResult constantResult = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    require(constantResult.meshes.size() == 1, "constant surface road retains collision");
    const auto& constantMesh = constantResult.meshes.front();
    require(constantMesh.vertices.size() == 3 * 12 &&
                constantMesh.indices.size() == 5 * 6 &&
                constantMesh.surfaceHeightMapIndices == constantMesh.indices,
            "constant surface uses the original road tessellation and remains tagged");
    for (std::size_t index = 2; index < constantMesh.vertices.size(); index += 3) {
        require(std::abs(constantMesh.vertices[index] - 1.98) < 1.0e-9,
                "constant surface retains its exact height offset");
    }
    writeText(tile.textPath,
              "[version]\n12\n[terrain]\n[spline]\ntest spline\nSplines/Markings.sli\n"
              "1\n0\n0\n10\n2\n20\n0\n10\n20\n0\n0\n0\n0\n0\n0\n0\n0\n");
    const auto curvedResult = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    require(curvedResult.meshes.size() == 1 &&
                curvedResult.meshes.front().vertices.size() > constantMesh.vertices.size(),
            "constant surface keeps subdivisions when road quads are not affine");
    const auto nestedTexture = omsiRoot / "Splines" / "Markings" / "texture" / "White.dds";
    writeText(nestedTexture, "fixture nested texture");
    writeText(nestedTexture.string() + ".cfg", "[moisture]\n[surface]\n3\n");
    writeSurfaceBitmap(nestedTexture.string() + ".surf");
    writeText(tile.textPath, tileText);
    const auto nestedResult = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    require(nestedResult.meshes.size() == 1 &&
                !nestedResult.meshes.front().surfaceHeightMapIndices.empty() &&
                !nestedResult.meshes.front().triangleSurfaces.empty() &&
                nestedResult.meshes.front().triangleSurfaces.size() ==
                    nestedResult.meshes.front().indices.size() / 3 &&
                std::all_of(nestedResult.meshes.front().triangleSurfaces.begin(),
                            nestedResult.meshes.front().triangleSurfaces.end(),
                            [](const auto& surface) {
                                return surface && surface->type == 3 && surface->moisture;
                            }) &&
                nestedResult.meshes.front().vertices.size() > constantMesh.vertices.size(),
            "nested local road texture supplies surface metadata and height map before global");
    writeText(nestedTexture.string() + ".surf", "not a valid height map");
    const auto invalidSurface = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    require(invalidSurface.meshes.size() == 1 &&
                invalidSurface.meshes.front().surfaceHeightMapIndices.empty() &&
                invalidSurface.failedSurfaceHeightMaps == 1,
            "an unreadable road height map is diagnosed while retaining the fallback mesh");
    openbus::probe::removeProbeDirectory(root);
}

void runDenseTileCapacityProbe() {
    using namespace openbus::map;
    const auto root = openbus::probe::makeProbeDirectory("OpenBusDenseCollisionTileProbe");
    const auto mapRoot = root / "map";
    const auto omsiRoot = root / "omsi";
    const auto profilePath = omsiRoot / "Splines" / "Dense.sli";
    writeSurfaceBitmap(omsiRoot / "Splines" / "texture" / "road.bmp.surf");
    std::string profile = "[texture]\nroad.bmp\n";
    for (int section = 0; section < 7; ++section) {
        profile += "[profile]\n0\n[profilepnt]\n-2\n0\n0\n5\n"
                   "[profilepnt]\n2\n0\n1\n5\n";
    }
    writeText(profilePath, profile);
    const std::string spline =
        "[spline]\ntest spline\nSplines/Dense.sli\n"
        "1\n0\n0\n10\n2\n20\n0\n4096\n0\n0\n0\n0\n0\n0\n0\n0\n0\n";
    MapDefinition map;
    map.rootPath = mapRoot;
    MapTileReference tile;
    tile.textPath = mapRoot / "tile_0_0.map";
    writeText(tile.textPath, "[version]\n12\n[terrain]\n" + spline);
    map.tiles.push_back(tile);

    const auto result = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    std::size_t vertices = 0;
    std::size_t triangles = 0;
    for (const auto& mesh : result.meshes) {
        require(mesh.vertices.size() / 3 <= 1'000'000,
                "each streamed road mesh respects the vertex limit");
        require(mesh.surfaceHeightMapIndices == mesh.indices,
                "split meshes retain their surface-height debug triangles");
        vertices += mesh.vertices.size() / 3;
        triangles += mesh.indices.size() / 3;
    }
    require(result.meshes.size() >= 2 && vertices > 1'000'000 &&
                result.splineSectionsAdded == 7 && result.skippedSplines == 0 &&
                triangles == 7 * 2048 * 4 * 16 * 2,
            "dense tile retains every road section when exceeding one mesh's vertex limit");
    profile = "[texture]\nroad.bmp\n[profile]\n0\n";
    for (int point = 0; point < 8; ++point) {
        profile += "[profilepnt]\n" + std::to_string(point) + "\n0\n" +
                   std::to_string(point % 2) + "\n5\n";
    }
    writeText(profilePath, profile);
    const auto oversizedSurface = buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
    require(oversizedSurface.splineSectionsAdded == 1 &&
                oversizedSurface.failedSurfaceHeightMaps == 1 &&
                oversizedSurface.meshes.size() == 1 &&
                !oversizedSurface.meshes.front().indices.empty() &&
                oversizedSurface.meshes.front().surfaceHeightMapIndices.empty(),
            "oversized surface subdivision is diagnosed and retains unsubdivided road collision");
    profile = "[texture]\nroad.bmp\n[profile]\n0\n";
    for (int point = 0; point < 245; ++point) {
        profile += "[profilepnt]\n" + std::to_string(point) + "\n0\n0\n0\n";
    }
    writeText(profilePath, profile);
    std::string longSpline = spline;
    const auto lengthOffset = longSpline.find("\n4096\n");
    require(lengthOffset != std::string::npos, "dense spline fixture has an authored length");
    longSpline.replace(lengthOffset, 6, "\n8192\n");
    writeText(tile.textPath, "[version]\n12\n[terrain]\n" + longSpline);
    bool rejectedOversizedSection = false;
    {
        WatchRoadAllocations watch;
        try {
            (void)buildMapSplineCollisionTile(map, omsiRoot, 0, 0);
        } catch (const std::length_error&) {
            rejectedOversizedSection = true;
        }
    }
    require(rejectedOversizedSection &&
                !oversizedRoadAllocationAttempted.load(std::memory_order_relaxed),
            "oversized road sections are rejected before geometry allocation");
    openbus::probe::removeProbeDirectory(root);
}

void runProbe() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("OpenBusMapCollisionBuilderProbe");
    const std::filesystem::path mapRoot = root / "map";
    const std::filesystem::path omsiRoot = root / "omsi";
    writeText(omsiRoot / "Splines" / "Test.sli", "Test profile\n[texture]\nroad.bmp\n[profile]\n0\n"
                                                 "[profilepnt]\n-2\n0\n0\n0\n"
                                                 "[profilepnt]\n2\n0\n1\n0\n");
    writeText(omsiRoot / "Splines" / "texture" / "road.bmp", "fixture texture");
    writeText(omsiRoot / "Splines" / "texture" / "road.bmp.cfg",
              "[moisture]\n[surface]\n0\n");

    openbus::map::MapDefinition map;
    map.rootPath = mapRoot;
    const auto addTile = [&](int x, int y, const std::string& name) {
        openbus::map::MapTileReference tile;
        tile.x = x;
        tile.y = y;
        tile.textPath = mapRoot / name;
        writeText(tile.textPath, splineMapText());
        map.tiles.push_back(std::move(tile));
    };
    addTile(-1, -1, "center.map");
    addTile(0, -1, "neighbor.map");
    addTile(1, -1, "outside.map");
    writeText(map.tiles[1].textPath,
              splineMapText() + "[object]\n0\nSceneryobjects\\Test\\Junction.sco\n"
                                  "9\n10\n20\n4\n90\n0\n0\n0\n"
                                  "[object]\n0\nSceneryobjects\\Test\\NoCollision.sco\n"
                                  "10\n20\n20\n4\n0\n0\n0\n0\n");
    writeText(map.tiles[2].textPath,
              splineMapText() + "[object]\n0\nSceneryobjects\\Test\\Junction.sco\n"
                                  "11\n50\n20\n4\n0\n0\n10\n0\n"
                                  "[object]\n0\nSceneryobjects\\Test\\Junction.sco\n"
                                  "12\n80\n20\n4\n0\n10\n0\n0\n");
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "Junction.sco",
              "[collision_mesh]\njunction.o3d\n");
    writeText(omsiRoot / "Sceneryobjects" / "Test" / "NoCollision.sco",
              "[collision_mesh]\njunction.o3d\n[nocollision]\n");
    writeJunctionO3D(omsiRoot / "Sceneryobjects" / "Test" / "junction.o3d");

    const openbus::map::MapRoadCollisionResult result =
        openbus::map::buildMapRoadCollision(map, omsiRoot);
    const openbus::map::MapRoadCollisionResult selectedTile =
        openbus::map::buildMapRoadCollisionTile(map, omsiRoot, 0, -1);
    const openbus::map::MapRoadCollisionResult selectedSplineTile =
        openbus::map::buildMapSplineCollisionTile(map, omsiRoot, 0, -1);
    require(selectedTile.tilesVisited == 1 && selectedTile.meshes.size() == 1,
            "streaming collision builder processes only the requested tile");
    require(selectedSplineTile.meshes.size() == 1, "spline collision fixture has one mesh");
    const auto& combinedSurfaces = selectedTile.meshes[0].triangleSurfaces;
    const std::size_t splineTriangles = selectedSplineTile.meshes[0].indices.size() / 3;
    require(combinedSurfaces.size() == selectedTile.meshes[0].indices.size() / 3 &&
                combinedSurfaces.size() > splineTriangles &&
                std::all_of(combinedSurfaces.begin(), combinedSurfaces.begin() + splineTriangles,
                            [](const auto& surface) { return surface && surface->moisture; }) &&
                std::all_of(combinedSurfaces.begin() + splineTriangles, combinedSurfaces.end(),
                            [](const auto& surface) { return !surface; }),
            "scenery triangles appended to classified roads do not inherit their metadata");
    require(selectedSplineTile.tilesVisited == 1 && selectedSplineTile.meshes.size() == 1 &&
                selectedSplineTile.meshes[0].vertices.size() <=
                    selectedTile.meshes[0].vertices.size() &&
                selectedSplineTile.meshes[0].indices.size() <=
                    selectedTile.meshes[0].indices.size() &&
                std::equal(selectedSplineTile.meshes[0].vertices.begin(),
                           selectedSplineTile.meshes[0].vertices.end(),
                           selectedTile.meshes[0].vertices.begin()) &&
                std::equal(selectedSplineTile.meshes[0].indices.begin(),
                           selectedSplineTile.meshes[0].indices.end(),
                           selectedTile.meshes[0].indices.begin()),
            "spline-only streaming preserves the exact renderer-matched road collision");
    require(openbus::map::buildMapRoadCollisionTile(map, omsiRoot, 99, 99).tilesVisited == 0,
            "streaming collision builder ignores coordinates absent from the map manifest");
    require(result.tilesVisited == 3, "collision includes tiles beyond the spawn neighborhood");
    require(result.splineSectionsAdded == 3, "road strips are collected from every map tile");
    require(result.meshes.size() == 3, "collision meshes cover every fixture tile");
        require(result.sceneryCollisionObjectsAdded == 3,
            "authored SCO collision meshes include rotated objects and respect [nocollision]");
    require(result.skippedProfiles == 0 && result.skippedSplines == 0 &&
                result.failedSurfaceHeightMaps == 0,
            "valid fixture roads without optional height maps are not marked incomplete");
    require(result.meshes.front().vertices.size() >= 6,
            "selected tile road mesh contains world-space vertices");
    require(std::abs(result.meshes.front().vertices[0] - (-292.0)) < 1.0e-8,
            "negative tile coordinates are included in the road world transform");
        const StaticCollisionMesh& junctionMesh = result.meshes[1];
        require(junctionMesh.vertices.size() >= 18 && junctionMesh.indices.size() >= 9,
            "junction O3D collision triangles are appended to the tile road mesh");
        const std::size_t junctionVertex = junctionMesh.vertices.size() / 3 - 3;
        require(std::abs(junctionMesh.vertices[junctionVertex * 3] - 10.0) < 1.0e-8 &&
            std::abs(junctionMesh.vertices[junctionVertex * 3 + 1] + 280.0) < 1.0e-8 &&
            std::abs(junctionMesh.vertices[junctionVertex * 3 + 2] - 4.0) < 1.0e-8,
            "junction vertices receive tile, height, and authored rotation transforms");
        const std::size_t junctionIndex = junctionMesh.indices.size() - 3;
        const auto point = [&](std::size_t index) {
            const std::size_t offset = static_cast<std::size_t>(junctionMesh.indices[index]) * 3;
            return std::array<double, 3>{junctionMesh.vertices[offset],
                                         junctionMesh.vertices[offset + 1],
                                         junctionMesh.vertices[offset + 2]};
        };
        const auto junctionFirst = point(junctionIndex);
        const auto junctionSecond = point(junctionIndex + 1);
        const auto junctionThird = point(junctionIndex + 2);
        require((junctionSecond[0] - junctionFirst[0]) *
                            (junctionThird[1] - junctionFirst[1]) -
                        (junctionSecond[1] - junctionFirst[1]) *
                            (junctionThird[0] - junctionFirst[0]) >
                    0.0,
                "junction O3D winding produces upward-facing ODE contact normals");
            const StaticCollisionMesh& rotatedJunctionMesh = result.meshes[2];
            const std::size_t rotatedJunctionVertex = rotatedJunctionMesh.vertices.size() / 3 - 6;
            const double bankRadians = 10.0 * std::acos(-1.0) / 180.0;
            const std::size_t bankedEastVertex = rotatedJunctionVertex + 1;
            require(std::abs(rotatedJunctionMesh.vertices[bankedEastVertex * 3] -
                     (350.0 + std::cos(bankRadians))) < 1.0e-8 &&
                    std::abs(rotatedJunctionMesh.vertices[bankedEastVertex * 3 + 1] + 280.0) <
                    1.0e-8 &&
                    std::abs(rotatedJunctionMesh.vertices[bankedEastVertex * 3 + 2] -
                         (4.0 + std::sin(bankRadians))) < 1.0e-8,
                "collision bank uses the same Y-axis sign as rendered scenery");
            const std::size_t pitchedJunctionVertex = rotatedJunctionMesh.vertices.size() / 3 - 3;
            const std::size_t pitchedNorthVertex = pitchedJunctionVertex + 2;
            require(std::abs(rotatedJunctionMesh.vertices[pitchedNorthVertex * 3] - 380.0) < 1.0e-8 &&
                    std::abs(rotatedJunctionMesh.vertices[pitchedNorthVertex * 3 + 1] -
                         (-280.0 + std::cos(bankRadians))) < 1.0e-8 &&
                    std::abs(rotatedJunctionMesh.vertices[pitchedNorthVertex * 3 + 2] -
                         (4.0 - std::sin(bankRadians))) < 1.0e-8,
                "collision pitch remains around X and matches rendered scenery");
        require(dInitODE2(0) != 0, "ODE initializes for the junction contact regression");
        require(dAllocateODEDataForThread(dAllocateFlagCollisionData) != 0,
            "ODE allocates collision data for the junction contact regression");
        dTriMeshDataID junctionData = dGeomTriMeshDataCreate();
        const std::vector<double> junctionContactVertices = {
            junctionFirst[0], junctionFirst[1], junctionFirst[2],
            junctionSecond[0], junctionSecond[1], junctionSecond[2],
            junctionThird[0], junctionThird[1], junctionThird[2]};
        const std::vector<int> junctionContactIndices = {0, 1, 2};
        dGeomTriMeshDataBuildDouble(junctionData, junctionContactVertices.data(), 3 * sizeof(double), 3,
                                    junctionContactIndices.data(), 3, 3 * sizeof(int));
        dGeomID junctionGeometry = dCreateTriMesh(nullptr, junctionData, nullptr, nullptr, nullptr);
        dGeomID probeSphere = dCreateSphere(nullptr, 0.25);
        dGeomSetPosition(probeSphere, (junctionFirst[0] + junctionSecond[0] + junctionThird[0]) / 3.0,
                         (junctionFirst[1] + junctionSecond[1] + junctionThird[1]) / 3.0, 4.1);
        dContactGeom contacts[4] = {};
        const int contactCount = dCollide(probeSphere, junctionGeometry, 4, contacts,
                                          sizeof(dContactGeom));
        require(contactCount > 0,
                "ODE detects a body above the transformed authored junction collision surface");
        dGeomDestroy(probeSphere);
        dGeomDestroy(junctionGeometry);
        dGeomTriMeshDataDestroy(junctionData);
        dCloseODE();
        const StaticCollisionMesh& mesh = result.meshes.front();
        const int first = mesh.indices[0];
        const int second = mesh.indices[1];
        const int third = mesh.indices[2];
        const double firstEdgeX = mesh.vertices[static_cast<std::size_t>(second) * 3] -
                      mesh.vertices[static_cast<std::size_t>(first) * 3];
        const double firstEdgeY = mesh.vertices[static_cast<std::size_t>(second) * 3 + 1] -
                      mesh.vertices[static_cast<std::size_t>(first) * 3 + 1];
        const double secondEdgeX = mesh.vertices[static_cast<std::size_t>(third) * 3] -
                       mesh.vertices[static_cast<std::size_t>(first) * 3];
        const double secondEdgeY = mesh.vertices[static_cast<std::size_t>(third) * 3 + 1] -
                       mesh.vertices[static_cast<std::size_t>(first) * 3 + 1];
        require(firstEdgeX * secondEdgeY - firstEdgeY * secondEdgeX > 0.0,
            "ODE road triangle winding produces upward-facing normals");

        const std::filesystem::path longRoot = root / "long_bridge";
        const std::filesystem::path longMapRoot = longRoot / "map";
        const std::filesystem::path longOmsiRoot = longRoot / "omsi";
        using namespace openbus::map;
        MapDefinition longMap;
        longMap.rootPath = longMapRoot;
        for (int tileX = 0; tileX < 3; ++tileX) {
            MapTileReference tile;
            tile.x = tileX;
            tile.textPath = longMapRoot / ("tile_" + std::to_string(tileX) + "_0.map");
            writeText(tile.textPath, "[version]\n14\n[terrain]\n");
            longMap.tiles.push_back(std::move(tile));
        }
        writeText(longMap.tiles[0].textPath,
                  "[version]\n14\n[terrain]\n[object]\n0\n"
                  "Sceneryobjects\\Test\\Bridge.sco\n1\n10\n10\n0\n0\n0\n0\n0\n");
        writeText(longOmsiRoot / "Sceneryobjects" / "Test" / "Bridge.sco",
                  "[model]\nbridge.cfg\n[absheight]\n");
        writeText(longOmsiRoot / "Sceneryobjects" / "Test" / "bridge.cfg",
                  "[collision_mesh]\nbridge.o3d\n");
        writeLongBridgeO3D(longOmsiRoot / "Sceneryobjects" / "Test" / "bridge.o3d");
        const auto longScenery = buildMapSceneryCollisionIndex(longMap, longOmsiRoot);
        require(longScenery->objectsByTile.contains((std::uint64_t{1} << 32U) | 0U) &&
                    longScenery->objectsByTile.contains((std::uint64_t{2} << 32U) | 0U),
                "long bridge collision is indexed into every tile crossed by its mesh");
        const auto bridgeTile = buildMapRoadCollisionTile(longMap, longOmsiRoot, 1, 0, nullptr,
                                                           longScenery.get());
        require(bridgeTile.meshes.size() == 1 && !bridgeTile.meshes[0].indices.empty(),
                "streamed collision tile receives the bridge surface beyond its placement tile");
        for (std::size_t vertex = 0; vertex + 2 < bridgeTile.meshes[0].vertices.size(); vertex += 3) {
            require(bridgeTile.meshes[0].vertices[vertex] >= 300.0 - 1.0e-8 &&
                        bridgeTile.meshes[0].vertices[vertex] <= 600.0 + 1.0e-8 &&
                        bridgeTile.meshes[0].vertices[vertex + 1] >= -1.0e-8 &&
                        bridgeTile.meshes[0].vertices[vertex + 1] <= 300.0 + 1.0e-8,
                    "streamed bridge collision triangles are clipped to their owning tile");
        }

        MapDefinition poleMap;
        poleMap.rootPath = mapRoot;
        MapTileReference poleTile;
        poleTile.x = 0;
        poleTile.y = 0;
        poleTile.textPath = mapRoot / "pole.map";
        writeText(poleTile.textPath,
                  "[version]\n12\n[terrain]\n[object]\n0\n"
                  "Sceneryobjects\\Test\\Pole.sco\n77\n50\n50\n5\n0\n0\n0\n0\n"
                  "[object]\n0\nSceneryobjects\\Test\\BoundingBoxPole.sco\n"
                  "78\n60\n50\n5\n0\n0\n0\n0\n"
                  "[object]\n0\nSceneryobjects\\Test\\Pole.sco\n"
                  "79\n299.5\n50\n5\n0\n0\n0\n0\n"
                  "[object]\n0\nSceneryobjects\\Test\\BoundingBoxPole.sco\n"
                  "80\n90\n50\n5\n90\n0\n0\n0\n");
        poleMap.tiles.push_back(poleTile);
        MapTileReference adjacentPoleTile;
        adjacentPoleTile.x = 1;
        adjacentPoleTile.y = 0;
        adjacentPoleTile.textPath = mapRoot / "pole_adjacent.map";
        writeText(adjacentPoleTile.textPath, "[version]\n12\n[terrain]\n");
        poleMap.tiles.push_back(adjacentPoleTile);
        writeText(omsiRoot / "Sceneryobjects" / "Test" / "Pole.sco",
                  "[model]\npole.cfg\n");
        writeText(omsiRoot / "Sceneryobjects" / "Test" / "BoundingBoxPole.sco",
                  "[model]\nboundingboxpole.cfg\n[crashmode_pole]\n0.25\n1.2\n");
        writeText(omsiRoot / "Sceneryobjects" / "Test" / "boundingboxpole.cfg",
                  "[boundingbox]\n0.4\n0.4\n4\n0.8\n-0.5\n2\n"
                  "[crashmode_pole]\n0.3\n1.3\n");
        writeText(omsiRoot / "Sceneryobjects" / "Test" / "pole.cfg",
                  "[collision_mesh]\npole.o3d\n[crashmode_pole]\n0.25\n1.2\n");
        writePoleO3D(omsiRoot / "Sceneryobjects" / "Test" / "pole.o3d");
        const auto poleCollisions = buildMapPoleCollisionTile(poleMap, omsiRoot, 0, 0);
        require(
            poleCollisions.size() == 3 && poleCollisions.front().mapObjectId == 77 &&
                poleCollisions.front().radiusMeters > 0.0 &&
                poleCollisions.front().radiusMeters <= 0.12 &&
                std::hypot(
                    poleCollisions.front().topPosition[0] - poleCollisions.front().basePosition[0],
                    poleCollisions.front().topPosition[1] - poleCollisions.front().basePosition[1],
                    poleCollisions.front().topPosition[2] -
                        poleCollisions.front().basePosition[2]) > 0.1 &&
                poleCollisions.front().resistanceRadiansPerTonneMeterPerSecond == 0.25 &&
                poleCollisions.front().breakAngleRadians == 1.2 &&
                poleCollisions[1].mapObjectId == 78 &&
                poleCollisions[1].resistanceRadiansPerTonneMeterPerSecond == 0.25 &&
                poleCollisions[1].breakAngleRadians == 1.2 &&
                poleCollisions[1].radiusMeters > 0.0 &&
                std::hypot(
                    poleCollisions[1].topPosition[0] - poleCollisions[1].basePosition[0],
                    poleCollisions[1].topPosition[1] - poleCollisions[1].basePosition[1],
                    poleCollisions[1].topPosition[2] - poleCollisions[1].basePosition[2]) >
                    0.1,
            "[crashmode_pole] produces streamed collisions from mesh or bounding-box bounds");
        const auto& meshPole = poleCollisions.front();
        const auto& boxPole = poleCollisions[1];
        require(std::abs(meshPole.basePosition[0] - 51.0) < 1.0e-5 &&
                    std::abs(meshPole.basePosition[1] - 50.3) < 1.0e-5 &&
                    std::abs(meshPole.basePosition[2] - 5.5) < 1.0e-5 &&
                    std::abs(meshPole.topPosition[0] - 51.0) < 1.0e-5 &&
                    std::abs(meshPole.topPosition[2] - 9.5) < 1.0e-5 &&
                    std::abs(meshPole.radiusMeters - 0.1) < 1.0e-5,
                "pole shaft center and radius ignore the offset lamp arm");
        require(std::abs(boxPole.basePosition[0] - 60.8) < 1.0e-8 &&
                    std::abs(boxPole.basePosition[1] - 49.5) < 1.0e-8 &&
                    std::abs(boxPole.basePosition[2] - 5.0) < 1.0e-8 &&
                    std::abs(boxPole.topPosition[2] - 9.0) < 1.0e-8 &&
                    std::abs(boxPole.radiusMeters - 0.2) < 1.0e-8,
                "authored bounding box uses z as vertical and retains its offset");
        const auto& rotatedPole = poleCollisions.back();
        require(rotatedPole.mapObjectId == 80 &&
                    std::abs(rotatedPole.basePosition[0] - 89.5) < 1.0e-8 &&
                    std::abs(rotatedPole.basePosition[1] - 49.2) < 1.0e-8 &&
                    std::abs(rotatedPole.basePosition[2] - 5.0) < 1.0e-8 &&
                    std::abs(rotatedPole.topPosition[2] - 9.0) < 1.0e-8,
                "rotated pole bounds use the same placement transform as scenery");
        const auto adjacentPoles = buildMapPoleCollisionTile(poleMap, omsiRoot, 1, 0);
        require(adjacentPoles.size() == 1 && adjacentPoles.front().mapObjectId == 79 &&
                    adjacentPoles.front().tileX == 0 && adjacentPoles.front().tileY == 0 &&
                    std::abs(adjacentPoles.front().basePosition[0] - 300.5) < 1.0e-5,
                "cross-tile pole keeps its source placement identity for rendering");
        const auto poleTileCollision = buildMapRoadCollisionTile(poleMap, omsiRoot, 0, 0);
        require(poleTileCollision.poles.size() == 3 &&
                    poleTileCollision.sceneryCollisionObjectsAdded == 0 &&
                    poleTileCollision.meshes.empty(),
                "mesh and bounding-box poles stay dynamic instead of entering the static mesh");

        openbus::probe::removeProbeDirectory(root);
}

void runSceneryGeometryFallbackProbe() {
    using namespace openbus::map;
    const auto root = openbus::probe::makeProbeDirectory("OpenBusSceneryGeometryFallbackProbe");
    const auto mapRoot = root / "map";
    const auto omsiRoot = root / "omsi";
    const auto sceneryRoot = omsiRoot / "Sceneryobjects" / "Test";
    writeJunctionO3D(sceneryRoot / "model" / "model.o3d");

    writeText(sceneryRoot / "SurfaceFallback.sco",
              "[mesh]\nmodel.o3d\n[nocollision]\n[surface]\n");
    writeText(sceneryRoot / "GeometryFallback.sco", "[mesh]\nmodel.o3d\n");
    writeText(sceneryRoot / "BoundingBox.sco",
              "[boundingbox]\n2\n4\n6\n1\n0\n0\n[mesh]\nmodel.o3d\n");
    writeText(sceneryRoot / "NoSurfaceNoCollision.sco",
              "[nocollision]\n[mesh]\nmodel.o3d\n");
    writeText(sceneryRoot / "BrokenCollisionFallback.sco",
              "[collision_mesh]\nbroken.o3d\n[mesh]\nmodel.o3d\n");
    writeText(sceneryRoot / "model" / "broken.o3d", "not an O3D model");

    MapDefinition map;
    map.rootPath = mapRoot;
    MapTileReference tile;
    tile.textPath = mapRoot / "tile_0_0.map";
    writeText(tile.textPath,
              "[version]\n12\n[terrain]\n"
              "[object]\n0\nSceneryobjects\\Test\\SurfaceFallback.sco\n"
              "1\n50\n50\n4\n0\n0\n0\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\GeometryFallback.sco\n"
              "2\n60\n50\n4\n0\n0\n0\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\BoundingBox.sco\n"
              "3\n70\n50\n4\n0\n0\n0\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\NoSurfaceNoCollision.sco\n"
              "4\n80\n50\n4\n0\n0\n0\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\BrokenCollisionFallback.sco\n"
              "5\n90\n50\n4\n0\n0\n0\n0\n");
    map.tiles.push_back(tile);

    const auto index = buildMapSceneryCollisionIndex(map, omsiRoot);
    require(index->objects.size() == 4,
            "surface and ordinary scenery use model or box fallback while no-surface nocollision is honored");
    const auto box = std::find_if(index->objects.begin(), index->objects.end(),
                                  [](const MapSceneryCollisionObject& object) {
                                      return object.mapObjectId == 3;
                                  });
    require(box != index->objects.end() &&
                box->localBounds == std::array<double, 6>{0.0, -2.0, -3.0, 2.0, 2.0, 3.0},
            "static bounding-box collision uses map axes");
    const auto result = buildMapRoadCollisionTile(map, omsiRoot, 0, 0, nullptr, index.get());
    require(result.sceneryCollisionObjectsAdded == 4 && result.meshes.size() == 1 &&
                result.meshes.front().indices.size() == 45,
            "fallback model meshes and authored bounding boxes contribute scenery collision, including after a bad collision mesh");
    require(dInitODE2(0) != 0, "ODE initializes for bounding-box contact regression");
    require(dAllocateODEDataForThread(dAllocateFlagCollisionData) != 0,
            "ODE allocates bounding-box collision data");
    const auto& collision = result.meshes.front();
    dTriMeshDataID data = dGeomTriMeshDataCreate();
    dGeomTriMeshDataBuildDouble(data, collision.vertices.data(), 3 * sizeof(double),
                                static_cast<int>(collision.vertices.size() / 3),
                                collision.indices.data(),
                                static_cast<int>(collision.indices.size()), 3 * sizeof(int));
    dGeomID geometry = dCreateTriMesh(nullptr, data, nullptr, nullptr, nullptr);
    dGeomID sphere = dCreateSphere(nullptr, 0.25);
    dGeomSetPosition(sphere, 71.0, 50.0, 7.1);
    dContactGeom contacts[4] = {};
    require(dCollide(sphere, geometry, 4, contacts, sizeof(dContactGeom)) > 0,
            "bounding-box top face has outward collision winding");
    dGeomDestroy(sphere);
    dGeomDestroy(geometry);
    dGeomTriMeshDataDestroy(data);

    MapDefinition zeroBoundsMap;
    zeroBoundsMap.rootPath = root / "zero_bounds_map";
    MapTileReference zeroBoundsTile;
    zeroBoundsTile.textPath = zeroBoundsMap.rootPath / "tile_0_0.map";
    writeText(zeroBoundsTile.textPath,
              "[version]\n12\n[terrain]\n"
              "[object]\n0\nSceneryobjects\\Test\\ZeroBoundsFallback.sco\n"
              "6\n100\n50\n4\n0\n0\n0\n0\n");
    writeText(sceneryRoot / "ZeroBoundsFallback.sco",
              "[boundingbox]\n0\n0\n1.5\n0.05\n0.05\n3.0\n"
              "[mesh]\nmodel.o3d\n");
    zeroBoundsMap.tiles.push_back(zeroBoundsTile);
    const auto zeroBoundsIndex = buildMapSceneryCollisionIndex(zeroBoundsMap, omsiRoot);
    require(zeroBoundsIndex->objects.size() == 1 &&
                zeroBoundsIndex->objects.front().meshes.size() == 1 &&
                zeroBoundsIndex->objects.front().meshes.front()->positions.size() == 3 &&
                zeroBoundsIndex->objects.front().meshes.front()->triangles.size() == 1,
            "zero-size bounding boxes fall back to usable model collision geometry");
    const auto zeroBoundsCollision = buildMapRoadCollisionTile(
        zeroBoundsMap, omsiRoot, 0, 0, nullptr, zeroBoundsIndex.get());
    require(zeroBoundsCollision.meshes.size() == 1 &&
                zeroBoundsCollision.meshes.front().indices.size() == 3,
            "zero-size bounding boxes do not produce degenerate static collision meshes");

    dCloseODE();
    openbus::probe::removeProbeDirectory(root);
}

void runSceneryPlacementCollisionParityProbe() {
    using namespace openbus::map;
    const auto root = openbus::probe::makeProbeDirectory("OpenBusSceneryPlacementCollisionProbe");
    const auto mapRoot = root / "map";
    const auto omsiRoot = root / "omsi";
    const auto sceneryRoot = omsiRoot / "Sceneryobjects" / "Test";
    writeJunctionO3D(sceneryRoot / "junction.o3d");
    writeText(sceneryRoot / "Parent.sco",
              "[collision_mesh]\njunction.o3d\n"
              "[new_attachment]\nmount\nattach_trans\n5\n6\n7\n");
    writeText(sceneryRoot / "Child.sco", "[collision_mesh]\njunction.o3d\n");
    writeText(sceneryRoot / "Spline.sco", "[collision_mesh]\njunction.o3d\n");

    MapTileReference tile;
    tile.textPath = mapRoot / "tile_0_0.map";
    tile.terrainPath = mapRoot / "tile_0_0.terrain";
    tile.hasTerrainFile = true;
    writeText(tile.textPath,
              "[version]\n14\n[terrain]\n"
              "[object]\n0\nSceneryobjects\\Test\\Parent.sco\n"
              "100\n50\n50\n2\n0\n0\n0\n0\n0\n"
              "[spline_terrain_align]\n"
              "[attachObj]\n0\nSceneryobjects\\Test\\Child.sco\n"
              "101\n100\n0\n0\n0\n0\n0\n0\n0\n"
              "[spline_terrain_align]\n"
              "[attachObj]\n0\nSceneryobjects\\Test\\Child.sco\n"
              "201\n200\n0\n0\n0\n0\n0\n0\n0\n"
              "[spline]\n0\nSplines\\Test.sli\n10\n0\n0\n"
              "0\n0\n0\n0\n100\n0\n0\n0\n0\n0\n0\n0\n0\n"
              "[splineAttachement]\n0\nSceneryobjects\\Test\\Spline.sco\n"
              "102\n0\n0\n4\n5\n0\n0\n0\n10\n20\n0\n0\n"
              "[spline_terrain_align]\n");
    {
        std::ofstream terrain(tile.terrainPath, std::ios::binary);
        writeU32(terrain, 1);
        for (const float height : {0.0F, 0.0F, 10.0F, 10.0F}) {
            writeF32(terrain, height);
        }
        require(static_cast<bool>(terrain), "failed to write sloped terrain fixture");
    }
    MapTileReference remoteTile;
    remoteTile.x = 5;
    remoteTile.textPath = mapRoot / "tile_5_0.map";
    remoteTile.terrainPath = mapRoot / "tile_5_0.terrain";
    remoteTile.hasTerrainFile = true;
    writeText(remoteTile.textPath,
              "[version]\n14\n[terrain]\n"
              "[object]\n0\nSceneryobjects\\Test\\Parent.sco\n"
              "200\n50\n50\n2\n0\n0\n0\n0\n0\n");
    {
        std::ofstream terrain(remoteTile.terrainPath, std::ios::binary);
        writeU32(terrain, 1);
        for (int sample = 0; sample < 4; ++sample) {
            writeF32(terrain, 20.0F);
        }
        require(static_cast<bool>(terrain), "failed to write remote terrain fixture");
    }

    MapDefinition map;
    map.rootPath = mapRoot;
    map.tiles.push_back(tile);
    map.tiles.push_back(remoteTile);
    const auto index = buildMapSceneryCollisionIndex(map, omsiRoot);
    require(index->objects.size() == 7,
            "collision indexing includes local, cross-tile, and repeated spline scenery");
    require(index->terrainPositionUncertainPlacements == 0,
            "available terrain resolves the height and normal of indexed placements");
    const auto parent = std::find_if(index->objects.begin(), index->objects.end(),
                                     [](const auto& object) { return object.mapObjectId == 100; });
    const auto child = std::find_if(index->objects.begin(), index->objects.end(),
                                    [](const auto& object) { return object.mapObjectId == 101; });
    const auto remoteParent =
        std::find_if(index->objects.begin(), index->objects.end(),
                     [](const auto& object) { return object.mapObjectId == 200; });
    const auto remoteChild =
        std::find_if(index->objects.begin(), index->objects.end(),
                     [](const auto& object) { return object.mapObjectId == 201; });
    require(parent != index->objects.end() && child != index->objects.end(),
            "ordinary and attached scenery collision objects are indexed");
    require(remoteParent != index->objects.end() && remoteChild != index->objects.end(),
            "cross-tile parent and attached scenery collision objects are indexed");
    const TerrainGrid terrain = loadTerrainGrid(tile.terrainPath);
    const double ground = *sampleMapTerrainHeight(terrain, 50.0, 50.0);
    require(std::abs(parent->worldZ - (2.0 + ground)) < 1.0e-8 &&
                parent->pose.hasOrientationMatrix,
            "ordinary aligned scenery collision uses terrain-relative height and orientation");
    const auto alignedUp = transformMapSceneryVector(parent->pose, {0.0, 0.0, 1.0});
    require(std::abs(alignedUp[1]) > 0.01,
            "terrain alignment tilts the ordinary scenery collision pose");
    const MapSceneryPose expectedChild = composeMapAttachedObjectPose(
        parent->pose, {5.0, 6.0, 7.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
    require(std::abs(child->pose.x - expectedChild.x) < 1.0e-8 &&
                std::abs(child->pose.y - expectedChild.y) < 1.0e-8 &&
                std::abs(child->pose.z - expectedChild.z) < 1.0e-8 &&
                std::abs(child->worldZ - expectedChild.z) < 1.0e-8 &&
                child->pose.hasOrientationMatrix,
            "attached scenery collision inherits the rendered anchor transform and alignment");
    require(std::abs(remoteParent->worldZ - 22.0) < 1.0e-8 &&
                std::abs(remoteChild->worldZ - 29.0) < 1.0e-8,
            "cross-tile attached collision inherits the parent's sampled terrain height");
    const auto splineObjects = std::count_if(
        index->objects.begin(), index->objects.end(),
        [](const auto& object) { return object.mapObjectId == 102; });
    require(splineObjects == 3,
            "spline attachment collision includes every repeated placement with its authored ID");

    const auto collision =
        buildMapRoadCollisionTile(map, omsiRoot, 0, 0, nullptr, index.get());
    require(collision.sceneryCollisionObjectsAdded == 5 && collision.meshes.size() == 1,
            "local resolved scenery placements contribute collision geometry");
    const auto remoteCollision =
        buildMapRoadCollisionTile(map, omsiRoot, 5, 0, nullptr, index.get());
    require(remoteCollision.sceneryCollisionObjectsAdded == 2 &&
                remoteCollision.meshes.size() == 1,
            "cross-tile parent and attached scenery collide in their resolved world tile");
    const auto& sourceVertex = parent->meshes.front()->positions.front();
    const auto offset = transformMapSceneryVector(parent->pose,
                                                  {sourceVertex.x, sourceVertex.y, sourceVertex.z});
    const std::array<double, 3> expectedVertex = {
        parent->pose.x + offset[0], parent->pose.y + offset[1], parent->worldZ + offset[2]};
    const auto& vertices = collision.meshes.front().vertices;
    bool foundAlignedVertex = false;
    for (std::size_t offsetIndex = 0; offsetIndex + 2 < vertices.size(); offsetIndex += 3) {
        if (std::abs(vertices[offsetIndex] - expectedVertex[0]) < 1.0e-8 &&
            std::abs(vertices[offsetIndex + 1] - expectedVertex[1]) < 1.0e-8 &&
            std::abs(vertices[offsetIndex + 2] - expectedVertex[2]) < 1.0e-8) {
            foundAlignedVertex = true;
            break;
        }
    }
    require(foundAlignedVertex,
            "collision mesh vertices use the same terrain-aligned pose as rendered scenery");
    openbus::probe::removeProbeDirectory(root);
}

void runSceneryCollisionDiagnosticsProbe() {
    using namespace openbus::map;
    const auto root = openbus::probe::makeProbeDirectory("OpenBusSceneryCollisionDiagnosticsProbe");
    const auto mapRoot = root / "map";
    const auto omsiRoot = root / "omsi";
    const auto sceneryRoot = omsiRoot / "Sceneryobjects" / "Test";
    writeJunctionO3D(sceneryRoot / "model" / "model.o3d");
    writeText(sceneryRoot / "Partial.sco",
              "[collision_mesh]\nmissing.o3d\n[mesh]\nmodel.o3d\n");
    writeText(sceneryRoot / "PartialModel.sco",
              "[mesh]\nmodel.o3d\n[mesh]\nmissing-model.o3d\n");
    writeText(sceneryRoot / "Excluded.sco", "[mesh]\nmodel.o3d\n[nocollision]\n");
    writeText(sceneryRoot / "ExcludedLod.sco",
              "[lod]\n0.1\n[mesh]\nmodel.o3d\n[nocollision]\n"
              "[lod]\n0.01\n[mesh]\nmissing-model.o3d\n");
    writeText(sceneryRoot / "ExcludedZeroBox.sco",
              "[boundingbox]\n0\n0\n1.5\n0.05\n0.05\n3\n"
              "[mesh]\nmodel.o3d\n[nocollision]\n");
    writeText(sceneryRoot / "BoxWithMissingModel.sco",
              "[boundingbox]\n2\n4\n6\n0\n0\n0\n[mesh]\nmissing-model.o3d\n");
    writeText(sceneryRoot / "BoxWithMalformedModel.sco",
              "[boundingbox]\n2\n4\n6\n0\n0\n0\n[mesh]\n");
    writeText(sceneryRoot / "HighLodMalformed.sco",
              "[lod]\n0.1\n[mesh]\nmodel.o3d\n[lod]\n0.01\n[mesh]\n");
    writeText(sceneryRoot / "LowLodMalformed.sco", "[mesh]\nmodel.o3d\n[mesh]\n");
    writeText(sceneryRoot / "CollisionWithMalformedBox.sco",
              "[collision_mesh]\nmodel.o3d\n[boundingbox]\n");
    writeText(sceneryRoot / "FallbackWithMalformedBox.sco",
              "[mesh]\nmodel.o3d\n[boundingbox]\n");
    writeText(sceneryRoot / "BoxOverridesBadModel.sco",
              "[boundingbox]\n2\n4\n6\n0\n0\n0\n[model]\nbad-box.cfg\n");
    writeText(sceneryRoot / "bad-box.cfg", "[boundingbox]\n");
    writeText(sceneryRoot / "InvalidInlineBox.sco",
              "[mesh]\nmodel.o3d\n[boundingbox]\n-2\n4\n6\n0\n0\n0\n");
    writeText(sceneryRoot / "InvalidExternalBox.sco",
              "[boundingbox]\n-2\n4\n6\n0\n0\n0\n[model]\nvalid-mesh.cfg\n");
    writeText(sceneryRoot / "valid-mesh.cfg", "[mesh]\nmodel\\model.o3d\n");
    writeText(sceneryRoot / "model" / "triangle.X",
              "xof 0303txt 0032\n"
              "Frame Root { FrameTransformMatrix {"
              "1,0,0,0, 0,1,0,0, 0,0,1,0, 2,3,4,1;; }"
              "Mesh { 3; 0;0;0;, 1;0;0;, 0;0;1;; 1; 3;0,2,1;; } }\n");
    writeText(sceneryRoot / "model" / "triangle.obj", "not a collision mesh");
    writeText(sceneryRoot / "model" / "triangle.o3d", "not a collision mesh");
    writeText(sceneryRoot / "XFallback.sco", "[mesh]\ntriangle.X\n");
    writeText(sceneryRoot / "XCollision.sco", "[collision_mesh]\ntriangle.X\n");
    writeText(sceneryRoot / "XCollisionPrefixed.sco",
              "[collision_mesh]\nmodel\\triangle.X\n");
    writeText(sceneryRoot / "XCollisionAmbiguous.sco",
              "[collision_mesh]\nother\\triangle.X\n");
    writeText(sceneryRoot / "other" / "triangle.X",
              "xof 0303txt 0032\n"
              "Mesh { 3; 7;0;0;, 8;0;0;, 7;0;1;; 1; 3;0,2,1;; }\n");
    writeText(sceneryRoot / "BrokenX.sco", "[mesh]\nbroken.x\n");
    writeText(sceneryRoot / "model" / "broken.x", "not a valid X file");
    writeText(sceneryRoot / "MissingModelWithX.sco",
              "[model]\nmissing.cfg\n[mesh]\ntriangle.X\n");
    writeText(sceneryRoot / "DegenerateX.sco",
              "[collision_mesh]\ndegenerate.x\n[boundingbox]\n2\n4\n6\n0\n0\n0\n");
    writeText(sceneryRoot / "model" / "degenerate.x",
              "xof 0303txt 0032\n"
              "Mesh { 3; 0;0;0;, 1;0;0;, 0;0;1;; 1; 3;0,0,0;; }\n");
    writeText(sceneryRoot / "MixedX.sco", "[mesh]\nmixed.x\n");
    writeText(sceneryRoot / "model" / "mixed.x",
              "xof 0303txt 0032\n"
              "Mesh { 3; 0;0;0;, 1;0;0;, 0;0;1;; 2; 3;0,2,1;, 3;0,0,0;; }\n");
    writeText(sceneryRoot / "HugeX.sco", "[mesh]\nhuge.x\n");
    writeText(sceneryRoot / "model" / "huge.x",
              "xof 0303txt 0032\n"
              "Mesh { 4; 0;0;0;, 1e20;0;0;, 0;0;1;, 1e30;0;1e30;; "
              "1; 3;0,1,2;; }\n");
    writeText(sceneryRoot / "Malformed.sco", "[mesh]\nmodel.o3d\n[collision_mesh]\n");
    writeText(sceneryRoot / "NoCollision.sco", "[nocollision]\n");
    writeText(sceneryRoot / "Editor.sco", "[onlyeditor]\n");
    writeText(sceneryRoot / "Colliding.sco", "[mesh]\nmodel.o3d\n");
    writeText(sceneryRoot / "Absolute.sco", "[mesh]\nmodel.o3d\n[absheight]\n");
    writeText(sceneryRoot / "Scripted.sco",
              "[mesh]\nmodel.o3d\n[script]\n1\nscript.osc\n");
    writeText(sceneryRoot / "script.osc", "{init}\n{end}\n");

    MapDefinition map;
    map.rootPath = mapRoot;
    MapTileReference tile;
    tile.textPath = mapRoot / "tile_0_0.map";
    map.tiles.push_back(tile);
    const auto buildIndex = [&](const std::string& records) {
        writeText(tile.textPath, "[version]\n14\n[terrain]\n" + records);
        return buildMapSceneryCollisionIndex(map, omsiRoot);
    };

    for (const char* asset : {"XFallback.sco", "XCollision.sco", "XCollisionPrefixed.sco"}) {
        const auto xIndex = buildIndex(
            std::string("[object]\n0\nSceneryobjects\\Test\\") + asset +
            "\n23\n50\n50\n4\n0\n0\n0\n0\n0\n");
        require(xIndex->objects.size() == 1 && xIndex->unresolvedCollisionPlacements == 0,
                "native X geometry provides scenery collision");
        const auto& mesh = *xIndex->objects.front().meshes.front();
        require(mesh.positions.size() == 3 && mesh.triangles.size() == 1 &&
                    std::abs(mesh.positions[0].x - 2.0) < 1e-8 &&
                    std::abs(mesh.positions[0].y - 4.0) < 1e-8 &&
                    std::abs(mesh.positions[0].z - 3.0) < 1e-8,
                "X frame transforms and coordinate conversion reach collision geometry");
        const auto collision =
            buildMapRoadCollisionTile(map, omsiRoot, 0, 0, nullptr, xIndex.get());
        require(!collision.meshes.empty() && collision.meshes.front().indices.size() == 3,
                "native X scenery is published as collision triangles");
        World world(0.0, {}, collision.meshes, false);
        const auto hit = world.raycastStatic({52.25, 54.25, 10.0}, {0.0, 0.0, -1.0}, 10.0);
        require(hit && std::abs(*hit - 3.0) < 1e-8,
                "native X scenery collision is queryable at the transformed height");
    }
    const auto brokenX = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\BrokenX.sco\n"
        "24\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(brokenX->objects.empty() && brokenX->unresolvedCollisionPlacements == 1,
            "malformed X collision geometry remains unresolved");
    const auto ambiguousX = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\XCollisionAmbiguous.sco\n"
        "29\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(ambiguousX->objects.size() == 1 &&
                ambiguousX->objects.front().meshes.size() == 1 &&
                std::abs(ambiguousX->objects.front().meshes.front()->positions.front().x - 7.0) <
                    1e-8,
            "an inline X collision declaration resolves to one authored collider");
    const auto missingModelWithX = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\MissingModelWithX.sco\n"
        "25\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(missingModelWithX->objects.size() == 1 &&
                missingModelWithX->unresolvedCollisionPlacements == 1,
            "inline X geometry is retained when an external model is missing and diagnosed");
    const auto degenerateX = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\DegenerateX.sco\n"
        "26\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(degenerateX->objects.size() == 1 &&
                degenerateX->objects.front().meshes.front()->triangles.size() == 12 &&
                degenerateX->unresolvedCollisionPlacements == 1,
            "degenerate X collision falls back to the bounding box and is diagnosed");
    const auto mixedX = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\MixedX.sco\n"
        "28\n50\n50\n4\n0\n0\n0\n0\n0\n");
    const auto mixedCollision =
        buildMapRoadCollisionTile(map, omsiRoot, 0, 0, nullptr, mixedX.get());
    require(mixedX->objects.size() == 1 && mixedX->unresolvedCollisionPlacements == 0 &&
                mixedCollision.meshes.size() == 1 &&
                mixedCollision.meshes.front().indices.size() == 3,
            "zero-area faces are skipped without invalidating otherwise usable X collision");
    MapTileReference remote;
    remote.x = 1000000;
    remote.textPath = mapRoot / "tile_1000000_0.map";
    writeText(remote.textPath, "[version]\n14\n[terrain]\n");
    map.tiles.push_back(remote);
    const auto hugeX = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\HugeX.sco\n"
        "27\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(hugeX->objects.size() == 1 && hugeX->unresolvedCollisionPlacements == 0 &&
                hugeX->objects.front().localBounds[3] < 1e25 &&
                hugeX->objectsByTile.size() == 2,
            "huge sparse X geometry uses referenced bounds and indexes existing tiles only");
    map.tiles.pop_back();
    buildIndex({});
    MapSceneryCollisionIndex oversizedIndex;
    auto sparseMesh = std::make_shared<openbus::rendering::ParsedObj>();
    sparseMesh->positions.assign(1'000'001, {0.0, 0.0, 0.0});
    sparseMesh->positions[1] = {1.0, 0.0, 0.0};
    sparseMesh->positions[2] = {0.0, 1.0, 0.0};
    openbus::rendering::ObjTriangle triangle;
    triangle.indices[0].position = 1;
    triangle.indices[1].position = 2;
    triangle.indices[2].position = 3;
    sparseMesh->triangles.push_back(triangle);
    MapSceneryCollisionObject sparseObject;
    sparseObject.pose.x = 50.0;
    sparseObject.pose.y = 50.0;
    sparseObject.worldZ = 4.0;
    sparseObject.meshes.push_back(std::move(sparseMesh));
    oversizedIndex.objects.push_back(std::move(sparseObject));
    oversizedIndex.objectsByTile[0].push_back(0);
    const auto sparseCollision =
        buildMapRoadCollisionTile(map, omsiRoot, 0, 0, nullptr, &oversizedIndex);
    require(sparseCollision.sceneryCollisionMeshesMissing == 0 &&
                sparseCollision.meshes.size() == 1 &&
                sparseCollision.meshes.front().indices.size() == 3,
            "unreferenced oversized vertex arrays do not suppress a valid collision triangle");
    MapTileReference secondTile;
    secondTile.x = 1;
    secondTile.textPath = mapRoot / "tile_1_0.map";
    writeText(secondTile.textPath,
              "[version]\n14\n[terrain]\n"
              "[object]\n0\nSceneryobjects\\Test\\BrokenX.sco\n"
              "32\n50\n50\n4\n0\n0\n0\n0\n0\n"
              "[object]\n0\nSceneryobjects\\Test\\NoCollision.sco\n"
              "33\n50\n50\n4\n0\n0\n0\n0\n0\n");
    map.tiles.push_back(secondTile);
    const auto sourceIssues = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\BrokenX.sco\n"
        "30\n50\n50\n4\n0\n0\n0\n0\n0\n"
        "[object]\n0\nSceneryobjects\\Test\\PartialModel.sco\n"
        "31\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(sourceIssues->unresolvedCollisionPlacements == 3 &&
                sourceIssues->unresolvedBySourceTile.size() == 2 &&
                sourceIssues->firstOtherUnresolvedCollisionPlacement.has_value() &&
                sourceIssues->unresolvedBySourceTile.at({0, 0}).count == 2 &&
                sourceIssues->unresolvedBySourceTile.at({1, 0}).count == 1 &&
                sourceIssues->unresolvedBySourceTile.at({1, 0}).first.mapObjectId == 32,
            "collision issues retain per-source counts without counting non-colliding objects");
    const auto duplicateIssues = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\BrokenX.sco\n"
        "32\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(duplicateIssues->unresolvedCollisionPlacements == 2 &&
                duplicateIssues->unresolvedAmbiguousPlacements == 2 &&
                !duplicateIssues->firstOtherUnresolvedCollisionPlacement &&
                duplicateIssues->unresolvedBySourceTile.at({0, 0}).first.detail ==
                    "scenery object ID is ambiguous",
            "duplicate collision object IDs are distinguished from other unresolved placements");
    map.tiles.pop_back();
    const auto invalidPosition = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "34\n1e100\n50\n4\n0\n0\n0\n0\n0\n"
        "[object]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "35\n50\n-1e100\n4\n0\n0\n0\n0\n0\n");
    require(invalidPosition->unresolvedCollisionPlacements == 2 &&
                invalidPosition->objects.empty(),
            "out-of-range placement coordinates are diagnosed before terrain tile conversion");
    const auto uncertainTerrain = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "40\n50\n50\n4\n0\n0\n0\n0\n0\n"
        "[attachObj]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "41\n40\n0\n0\n0\n0\n0\n0\n0\n"
        "[object]\n0\nSceneryobjects\\Test\\Absolute.sco\n"
        "42\n55\n50\n4\n0\n0\n0\n0\n0\n"
        "[object]\n0\nSceneryobjects\\Test\\Absolute.sco\n"
        "43\n60\n50\n4\n0\n0\n0\n0\n0\n[spline_terrain_align]\n"
        "[object]\n0\nSceneryobjects\\Test\\NoCollision.sco\n"
        "44\n65\n50\n4\n0\n0\n0\n0\n0\n");
    require(uncertainTerrain->objects.size() == 4 &&
                uncertainTerrain->terrainPositionUncertainPlacements == 3 &&
                uncertainTerrain->firstTerrainPositionUncertainty &&
                uncertainTerrain->firstTerrainPositionUncertainty->mapObjectId == 40 &&
                std::abs(uncertainTerrain->objects.front().worldZ - 4.0) < 1e-8,
            "missing terrain diagnoses relative and aligned poses, including attachments, "
            "without dropping fallback collision or flagging absolute/no-collision objects");

    const auto partial = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\Partial.sco\n"
        "1\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(partial->objects.size() == 1 && partial->unresolvedCollisionPlacements == 1 &&
                partial->firstUnresolvedCollisionPlacement &&
                partial->firstUnresolvedCollisionPlacement->detail.find("missing.o3d") !=
                    std::string::npos,
            "missing authored collision mesh is diagnosed even with usable fallback geometry");
    const auto partialModel = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\PartialModel.sco\n"
        "8\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(partialModel->objects.size() == 1 &&
                partialModel->unresolvedCollisionPlacements == 1 &&
                partialModel->firstUnresolvedCollisionPlacement &&
                partialModel->firstUnresolvedCollisionPlacement->detail.find("missing-model.o3d") !=
                    std::string::npos,
            "a missing model part is diagnosed when another model part supplies fallback geometry");
    const auto scripted = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\Scripted.sco\n"
        "20\n50\n50\n4\n0\n0\n0\n0\n0\n");
    const bool generatedScript =
        std::any_of(std::filesystem::directory_iterator(sceneryRoot),
                    std::filesystem::directory_iterator(), [](const auto& entry) {
                        return entry.path().extension() == ".lua";
                    });
    require(scripted->objects.size() == 1 && !generatedScript,
            "collision indexing must not generate script files beside scenery assets");

    const auto excluded = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\Excluded.sco\n"
        "2\n50\n50\n4\n0\n0\n0\n0\n0\n"
        "[object]\n0\nSceneryobjects\\Test\\ExcludedLod.sco\n"
        "9\n60\n50\n4\n0\n0\n0\n0\n0\n"
        "[object]\n0\nSceneryobjects\\Test\\ExcludedZeroBox.sco\n"
        "13\n70\n50\n4\n0\n0\n0\n0\n0\n"
        "[attachObj]\n0\nSceneryobjects\\Test\\NoCollision.sco\n"
        "3\n999\n0\n0\n0\n0\n0\n0\n0\n"
        "[attachObj]\n0\nSceneryobjects\\Test\\Editor.sco\n"
        "4\n999\n0\n0\n0\n0\n0\n0\n0\n");
    require(excluded->objects.empty() && excluded->unresolvedCollisionPlacements == 0,
            "model-part exclusions and unplaceable explicitly non-colliding assets are ignored");

    const auto box = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\BoxWithMissingModel.sco\n"
        "10\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(box->objects.size() == 1 && box->unresolvedCollisionPlacements == 0,
            "unused missing model geometry does not invalidate an authored collision box");
    const auto boxWithMalformedModel = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\BoxWithMalformedModel.sco\n"
        "14\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(boxWithMalformedModel->objects.size() == 1 &&
                boxWithMalformedModel->unresolvedCollisionPlacements == 0,
            "unused malformed model geometry does not invalidate an authored collision box");
    const auto highLodMalformed = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\HighLodMalformed.sco\n"
        "16\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(highLodMalformed->objects.size() == 1 &&
                highLodMalformed->unresolvedCollisionPlacements == 0,
            "malformed higher-LOD meshes do not invalidate first-LOD collision geometry");
    const auto lowLodMalformed = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\LowLodMalformed.sco\n"
        "17\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(lowLodMalformed->objects.size() == 1 &&
                lowLodMalformed->unresolvedCollisionPlacements == 1,
            "malformed first-LOD meshes remain visible when fallback geometry is incomplete");
    const auto collisionWithMalformedBox = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\CollisionWithMalformedBox.sco\n"
        "18\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(collisionWithMalformedBox->objects.size() == 1 &&
                collisionWithMalformedBox->unresolvedCollisionPlacements == 0,
            "an unused malformed bounding box does not invalidate an authored collision mesh");
    const auto fallbackWithMalformedBox = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\FallbackWithMalformedBox.sco\n"
        "19\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(fallbackWithMalformedBox->objects.size() == 1 &&
                fallbackWithMalformedBox->unresolvedCollisionPlacements == 1,
            "a malformed bounding box is reported when collision falls back to model geometry");
    const auto boxOverridesBadModel = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\BoxOverridesBadModel.sco\n"
        "21\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(boxOverridesBadModel->objects.size() == 1 &&
                boxOverridesBadModel->unresolvedCollisionPlacements == 0,
            "an SCO collision box overrides an unused malformed model box");
    for (const char* asset : {"InvalidInlineBox.sco", "InvalidExternalBox.sco"}) {
        const auto invalidBox = buildIndex(
            std::string("[object]\n0\nSceneryobjects\\Test\\") + asset +
            "\n22\n50\n50\n4\n0\n0\n0\n0\n0\n");
        require(invalidBox->objects.size() == 1 &&
                    invalidBox->unresolvedCollisionPlacements == 1,
                "a negative SCO collision box is reported when model geometry is used");
    }
    const auto malformed = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\Malformed.sco\n"
        "11\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(malformed->objects.size() == 1 && malformed->unresolvedCollisionPlacements == 1 &&
                malformed->firstUnresolvedCollisionPlacement &&
                malformed->firstUnresolvedCollisionPlacement->detail.find("collision_mesh") !=
                    std::string::npos,
            "malformed collision records are diagnosed even with usable fallback geometry");

#ifdef _WIN32
    writeText(sceneryRoot / "Locked.sco",
              "[collision_mesh]\nmodel.o3d\n[model]\nlocked.cfg\n");
    writeText(sceneryRoot / "locked.cfg", "[mesh]\nmodel.o3d\n");
    struct LockedFile {
        HANDLE handle = INVALID_HANDLE_VALUE;
        ~LockedFile() {
            if (handle != INVALID_HANDLE_VALUE) {
                CloseHandle(handle);
            }
        }
    } lockedFile;
    lockedFile.handle = CreateFileW((sceneryRoot / "locked.cfg").c_str(), GENERIC_READ, 0, nullptr,
                                    OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    require(lockedFile.handle != INVALID_HANDLE_VALUE, "model fixture must be locked for reading");
    const auto locked = buildIndex(
        "[object]\n0\nSceneryobjects\\Test\\Locked.sco\n"
        "15\n50\n50\n4\n0\n0\n0\n0\n0\n");
    require(locked->objects.size() == 1 && locked->unresolvedCollisionPlacements == 1 &&
                locked->firstUnresolvedCollisionPlacement &&
                locked->firstUnresolvedCollisionPlacement->detail.find("unable to open") !=
                    std::string::npos,
            "an unreadable model configuration is diagnosed despite valid SCO collision");
    CloseHandle(lockedFile.handle);
    lockedFile.handle = INVALID_HANDLE_VALUE;
#endif

    const auto invalidSpline = buildIndex(
        "[splineAttachement]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "5\n9\n0\n0\n0\n0\n0\n0\n10\n20\n0\n0\n"
        "[splineAttachement]\n0\nSceneryobjects\\Test\\NoCollision.sco\n"
        "6\n9\n0\n0\n0\n0\n0\n0\n10\n20\n0\n0\n");
    require(invalidSpline->unresolvedCollisionPlacements == 1 &&
                invalidSpline->firstUnresolvedCollisionPlacement &&
                invalidSpline->firstUnresolvedCollisionPlacement->mapObjectId == 5,
            "invalid spline references are diagnosed only for collision-relevant objects");

    const auto brokenChain = buildIndex(
        "[spline]\n0\nSplines\\Test.sli\n10\n0\n11\n"
        "0\n0\n0\n0\n10\n0\n0\n0\n0\n0\n0\n0\n0\n"
        "[splineAttachement]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "12\n0\n0\n0\n5\n0\n0\n0\n10\n20\n0\n0\n");
    require(brokenChain->objects.size() == 1 &&
                brokenChain->unresolvedCollisionPlacements == 1 &&
                brokenChain->firstUnresolvedCollisionPlacement &&
                brokenChain->firstUnresolvedCollisionPlacement->detail.find("chain") !=
                    std::string::npos,
            "a broken spline link is retained as a diagnostic even when a partial row is built");

    const std::string badOffsetSpline =
        "[spline]\n0\nSplines\\Test.sli\n10\n0\n0\n"
        "0\n0\n0\n0\n10\n0\n0\n0\n0\n0\n0\n0\ninvalid\n";
    const auto badOffsetAttachment = buildIndex(
        badOffsetSpline +
        "[splineAttachement]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "12\n0\n0\n0\n5\n0\n0\n0\n0\n0\n0\n0\n");
    require(badOffsetAttachment->objects.size() == 1 &&
                badOffsetAttachment->unresolvedCollisionPlacements == 1 &&
                badOffsetAttachment->firstUnresolvedCollisionPlacement &&
                badOffsetAttachment->firstUnresolvedCollisionPlacement->detail.find("offset") !=
                    std::string::npos,
            "malformed spline offsets diagnose fallback-positioned collision");
    const auto badOffsetChild = buildIndex(
        badOffsetSpline +
        "[splineAttachement]\n0\nSceneryobjects\\Test\\NoCollision.sco\n"
        "12\n0\n0\n0\n5\n0\n0\n0\n0\n0\n0\n0\n"
        "[attachObj]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "13\n12\n0\n0\n0\n0\n0\n0\n0\n");
    require(badOffsetChild->objects.size() == 1 &&
                badOffsetChild->unresolvedCollisionPlacements == 1 &&
                badOffsetChild->firstUnresolvedCollisionPlacement &&
                badOffsetChild->firstUnresolvedCollisionPlacement->mapObjectId == 13,
            "offset uncertainty reaches colliding children of non-colliding attachments");
    const auto badOffsetEmptyRow = buildIndex(
        badOffsetSpline +
        "[splineAttachement]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "12\n0\n0\n0\n15\n0\n0\n0\n0\n0\n0\n0\n");
    require(badOffsetEmptyRow->unresolvedCollisionPlacements == 1 &&
                badOffsetEmptyRow->firstUnresolvedCollisionPlacement &&
                badOffsetEmptyRow->firstUnresolvedCollisionPlacement->detail.find("offset") !=
                    std::string::npos &&
                badOffsetEmptyRow->firstUnresolvedCollisionPlacement->detail.find(
                    "no placements") != std::string::npos,
            "multiple placement issues are reported once with both reasons");

    const auto emptyRow = buildIndex(
        "[spline]\n0\nSplines\\Test.sli\n10\n0\n0\n"
        "0\n0\n0\n0\n10\n0\n0\n0\n0\n0\n0\n0\n0\n"
        "[splineAttachement]\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "12\n0\n0\n0\n15\n0\n0\n0\n0\n0\n0\n0\n");
    require(emptyRow->objects.empty() && emptyRow->unresolvedCollisionPlacements == 1 &&
                emptyRow->firstUnresolvedCollisionPlacement &&
                emptyRow->firstUnresolvedCollisionPlacement->detail ==
                    "spline attachment produced no placements",
            "a collision-relevant regular spline row with no placements is diagnosed");

    const auto emptyRepeater = buildIndex(
        "[spline]\n0\nSplines\\Test.sli\n10\n0\n0\n"
        "0\n0\n0\n0\n100\n0\n0\n0\n0\n0\n0\n0\n0\n"
        "[splineAttachement_repeater]\n0\n0\n4\nSceneryobjects\\Test\\Colliding.sco\n"
        "7\n0\n0\n0\n0\n0\n0\n0\n10\n20\n0\n0\n");
    require(emptyRepeater->objects.empty() && emptyRepeater->unresolvedCollisionPlacements == 0,
            "a valid repeater with no remaining rows is not reported as unresolved");
    const auto unplacedRepeater = buildIndex(
        "[spline]\n0\nSplines\\Test.sli\n10\n0\n0\n"
        "0\n0\n0\n0\n10\n0\n0\n0\n0\n0\n0\n0\n0\n"
        "[splineAttachement_repeater]\n0\n0\n0\nSceneryobjects\\Test\\Colliding.sco\n"
        "7\n0\n0\n0\n15\n0\n0\n0\n0\n0\n0\n0\n");
    require(unplacedRepeater->objects.empty() &&
                unplacedRepeater->unresolvedCollisionPlacements == 1,
            "a repeater with requested rows but no placement remains unresolved");
    openbus::probe::removeProbeDirectory(root);
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 3 || (argc == 4 && std::string(argv[3]) == "--issues-by-source")) {
            const auto map = openbus::map::loadMapDefinition(argv[1]);
            const auto index = openbus::map::buildMapSceneryCollisionIndex(map, argv[2]);
            std::cout << "objects=" << index->objects.size()
                      << " tileLoadFailures=" << index->tileLoadFailures.size()
                      << " unresolvedPlacements=" << index->unresolvedCollisionPlacements
                      << " ambiguousPlacements=" << index->unresolvedAmbiguousPlacements
                      << " terrainUncertain=" << index->terrainPositionUncertainPlacements << '\n';
            if (index->firstUnresolvedCollisionPlacement) {
                const auto& issue = *index->firstUnresolvedCollisionPlacement;
                std::cout << "firstUnresolved=" << issue.sourceTileX << ',' << issue.sourceTileY
                          << " object=" << issue.mapObjectId << " asset=" << issue.assetPath
                          << " detail=" << issue.detail << '\n';
            }
            if (index->firstOtherUnresolvedCollisionPlacement) {
                const auto& issue = *index->firstOtherUnresolvedCollisionPlacement;
                std::cout << "firstOther=" << issue.sourceTileX << ',' << issue.sourceTileY
                          << " object=" << issue.mapObjectId << " asset=" << issue.assetPath
                          << " detail=" << issue.detail << '\n';
            }
            if (index->firstTerrainPositionUncertainty) {
                const auto& issue = *index->firstTerrainPositionUncertainty;
                std::cout << "firstTerrainUncertain=" << issue.sourceTileX << ','
                          << issue.sourceTileY << " object=" << issue.mapObjectId
                          << " asset=" << issue.assetPath << " detail=" << issue.detail << '\n';
            }
            if (argc == 4) {
                for (const auto& [tile, issues] : index->unresolvedBySourceTile) {
                    std::cout << "source=" << tile.first << ',' << tile.second
                              << " count=" << issues.count << " firstObject="
                              << issues.first.mapObjectId << " asset=" << issues.first.assetPath
                              << " detail=" << issues.first.detail << '\n';
                }
            }
            return 0;
        }
        if (argc != 1) {
            std::cerr << "usage: OpenBusMapCollisionBuilderProbe "
                         "[map-directory omsi-root [--issues-by-source]]\n";
            return 2;
        }
        runProbe();
        runLinkedProbe();
        runNoCollisionProbe();
        runRoadGenerationBudgetProbe();
        runSurfaceHeightMapProbe();
        runDenseTileCapacityProbe();
        runSceneryGeometryFallbackProbe();
        runSceneryPlacementCollisionParityProbe();
        runSceneryCollisionDiagnosticsProbe();
    } catch (const std::exception& error) {
        std::cerr << "map collision builder probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
