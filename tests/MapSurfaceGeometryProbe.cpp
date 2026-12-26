#include "map/geometry/MapRoadRenderGeometry.h"
#include "map/geometry/MapSurfaceGeometry.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void near(double actual, double expected, const char* message) {
    require(std::isfinite(actual) && std::abs(actual - expected) < 1.0e-4, message);
}

std::uint32_t findTerrainVertex(const openbus::map::MapTerrainMesh& mesh,
                                const openbus::map::TerrainGrid& grid, double tileSize,
                                std::size_t row, std::size_t column) {
    const std::size_t side = grid.intervals + 1;
    const double step = tileSize / grid.intervals;
    const double height = grid.heights[row * side + column];
    for (std::size_t index = 0; index < mesh.vertices.size(); ++index) {
        const auto& vertex = mesh.vertices[index];
        if (std::abs(vertex.x - column * step) < 1.0e-4 &&
            std::abs(vertex.y - row * step) < 1.0e-4 &&
            std::abs(vertex.z - height) < 1.0e-4) {
            return static_cast<std::uint32_t>(index);
        }
    }
    throw std::runtime_error("Distant terrain omitted an authored boundary vertex");
}

bool hasTerrainEdge(const openbus::map::MapTerrainMesh& mesh, std::uint32_t first,
                    std::uint32_t second) {
    for (std::size_t triangle = 0; triangle < mesh.indices.size(); triangle += 3) {
        for (std::size_t edge = 0; edge < 3; ++edge) {
            const std::uint32_t start = mesh.indices[triangle + edge];
            const std::uint32_t end = mesh.indices[triangle + (edge + 1) % 3];
            if ((start == first && end == second) || (start == second && end == first)) {
                return true;
            }
        }
    }
    return false;
}

template <typename Function> void requireInvalid(Function function) {
    try {
        function();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Invalid surface input was accepted");
}

} // namespace

int main() {
    try {
        using namespace openbus::map;
        const auto terrain = prepareMapTerrainMesh({2, {-2, -1, 0, 1, 2, 3, 4, 5, 6}}, 10);
        require(terrain.vertices.size() == 9 && terrain.indices.size() == 24,
                "Terrain grid dimensions changed");
        require(terrain.indices == std::vector<std::uint32_t>{0, 4, 1, 0, 3, 4, 1, 5, 2, 1, 4, 5,
                                                              3, 7, 4, 3, 6, 7, 4, 8, 5, 4, 7, 8},
                "Terrain winding or indexing changed");
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 3; ++column) {
                const auto& v = terrain.vertices[row * 3 + column];
                near(v.x, column * 5.0, "Terrain X");
                near(v.y, row * 5.0, "Terrain Y");
                near(v.z, static_cast<double>(row * 3 + column) - 2.0, "Terrain height");
                near(v.u, static_cast<double>(column), "Terrain U");
                near(v.v, static_cast<double>(row), "Terrain V");
                near(v.nx, 0, "Terrain normal X");
                near(v.ny, 0, "Terrain normal Y");
                near(v.nz, 1, "Terrain normal Z");
            }
        }
        near(terrain.minimumHeight, -2, "Terrain minimum");
        near(terrain.maximumHeight, 6, "Terrain maximum");
        const TerrainGrid distantGrid{5, {0,  1,  2,  3,  4,  5,  6,  7,  8,
                                           9,  10, 11, 12, 13, 14, 15, 16, 17,
                                           18, 19, 20, 21, 22, 23, 24, 25, 26,
                                           27, 28, 29, 30, 31, 32, 33, 34, 35}};
        const auto distantTerrain = prepareMapTerrainMesh(distantGrid, 50.0, 2);
        require(distantTerrain.vertices.size() < 36 && distantTerrain.indices.size() < 150,
                "Distant terrain reduces interior geometry");
        const std::size_t distantCorners[] = {0,  2,  4,  5,  12, 14, 16, 17,
                                              24, 26, 28, 29, 30, 32, 34, 35};
        for (std::size_t index = 0; index < 16; ++index) {
            const auto& vertex = distantTerrain.vertices[index];
            near(vertex.z, distantGrid.heights[distantCorners[index]],
                 "Distant terrain preserves sampled source heights");
            near(vertex.u, static_cast<double>(distantCorners[index] % 6),
                 "Distant terrain retains source U coordinates");
            near(vertex.v, static_cast<double>(distantCorners[index] / 6),
                 "Distant terrain retains source V coordinates");
        }
        near(distantTerrain.vertices[3].x, 50.0, "Distant terrain keeps the tile's far X edge");
        near(distantTerrain.vertices[12].y, 50.0, "Distant terrain keeps the tile's far Y edge");
        for (std::size_t coordinate = 0; coordinate < distantGrid.intervals; ++coordinate) {
            const auto topStart =
                findTerrainVertex(distantTerrain, distantGrid, 50.0, 0, coordinate);
            const auto topEnd =
                findTerrainVertex(distantTerrain, distantGrid, 50.0, 0, coordinate + 1);
            const auto bottomStart = findTerrainVertex(distantTerrain, distantGrid, 50.0,
                                                       distantGrid.intervals, coordinate);
            const auto bottomEnd = findTerrainVertex(distantTerrain, distantGrid, 50.0,
                                                     distantGrid.intervals, coordinate + 1);
            const auto leftStart =
                findTerrainVertex(distantTerrain, distantGrid, 50.0, coordinate, 0);
            const auto leftEnd =
                findTerrainVertex(distantTerrain, distantGrid, 50.0, coordinate + 1, 0);
            const auto rightStart = findTerrainVertex(distantTerrain, distantGrid, 50.0,
                                                      coordinate, distantGrid.intervals);
            const auto rightEnd = findTerrainVertex(distantTerrain, distantGrid, 50.0,
                                                    coordinate + 1, distantGrid.intervals);
            require(hasTerrainEdge(distantTerrain, topStart, topEnd) &&
                        hasTerrainEdge(distantTerrain, bottomStart, bottomEnd) &&
                        hasTerrainEdge(distantTerrain, leftStart, leftEnd) &&
                        hasTerrainEdge(distantTerrain, rightStart, rightEnd),
                    "Distant terrain connects every authored edge segment");
        }
        requireInvalid([] { (void)prepareMapTerrainMesh({0, {}}, 1); });
        requireInvalid([] { (void)prepareMapTerrainMesh({1, {0, 0, 0}}, 1); });
        requireInvalid([] { (void)prepareMapTerrainMesh({1, {0, 0, 0, 0}}, 0); });
        requireInvalid([] { (void)prepareMapTerrainMesh({1, {0, 0, 0, 0}}, 1, 0); });
        requireInvalid([] {
            (void)prepareMapTerrainMesh({1, {0, 0, 0, std::numeric_limits<float>::infinity()}}, 1);
        });

        const WaterData water{{WaterSurface{{1, 2, 3, 4}}, WaterSurface{{-4, -3, -2, -1}}}};
        const auto mesh = prepareMapWaterMesh(water, -2, 3, 10);
        require(mesh.vertices.size() == 8 &&
                    mesh.indices == std::vector<std::uint32_t>{0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7},
                "Water indexing changed");
        constexpr double x[] = {0, 10, 10, 0};
        constexpr double y[] = {0, 0, 10, 10};
        constexpr double z[] = {1, 2, 4, 3};
        for (std::size_t i = 0; i < 4; ++i) {
            const auto& v = mesh.vertices[i];
            near(v.x, x[i], "Water local X");
            near(v.y, y[i], "Water local Y");
            near(v.z, z[i], "Water corner height");
            near(v.u, x[i] / 10, "Water U");
            near(v.v, y[i] / 10, "Water V");
            near(v.nz, 1, "Water normal");
        }
        near(mesh.minimumHeight, -4, "Water minimum");
        near(mesh.maximumHeight, 4, "Water maximum");
        near(mesh.meanHeight, 0, "Water mean");
        const auto empty = prepareMapWaterMesh({}, 0, 0, 10);
        require(empty.vertices.empty() && empty.indices.empty(), "Empty water is not empty");
        requireInvalid([] { (void)prepareMapWaterMesh({}, 0, 0, -1); });
        requireInvalid([] {
            (void)prepareMapWaterMesh(
                {{WaterSurface{{0, 0, 0, std::numeric_limits<float>::quiet_NaN()}}}}, 0, 0, 1);
        });

        MapSplinePlacement spline;
        spline.geometryValid = true;
        spline.length = 10;
        MapSplineProfileSection section;
        section.points = {{-2, 0, 0, 0.1}, {2, 0, 1, 0.1}};
        MapCoordinates coordinates;
        RoadMeshGeometry road;
        road.tileX = -2;
        road.tileY = 3;
        const auto centerline = tessellateMapSpline(-600, 900, 0, spline.length, 0);
        const auto source = buildMapRoadSectionGeometry(spline, centerline, section, {},
                                                        std::nullopt, coordinates.tile(-2, 3));
        const auto normals = computeMapRoadVertexNormals(source);
        appendMapRoadProfile(road, spline, centerline, section, {}, std::nullopt, coordinates);
        require(!road.vertices.empty() && road.vertices.size() == source.vertices.size() &&
                    road.indices.size() == source.indices.size(),
                "Road geometry dimensions changed");
        for (std::size_t i = 0; i < source.vertices.size(); ++i) {
            const auto& v = road.vertices[i];
            const auto& s = source.vertices[i];
            near(v.x, s.x + 600, "Road local X");
            near(v.y, s.y - 900, "Road local Y");
            near(v.z, s.z, "Road height");
            near(v.u, s.textureU, "Road U");
            near(v.v, s.textureV, "Road V");
            near(v.nx, normals[i][0], "Road normal X");
            near(v.ny, normals[i][1], "Road normal Y");
            near(v.nz, normals[i][2], "Road normal Z");
            require(s.x >= road.minX && s.x <= road.maxX && s.y >= road.minY && s.y <= road.maxY &&
                        s.z >= road.minZ && s.z <= road.maxZ,
                    "Road world bounds do not contain vertex");
        }
        const auto vertexCount = road.vertices.size();
        const auto indexCount = road.indices.size();
        appendMapRoadProfile(road, spline, centerline, section, {}, std::nullopt, coordinates);
        require(road.vertices.size() == 2 * vertexCount && road.indices.size() == 2 * indexCount,
                "Road append did not preserve existing geometry");
        for (std::size_t i = 0; i < indexCount; ++i) {
            require(road.indices[i] == static_cast<std::uint32_t>(source.indices[i]) &&
                        road.indices[indexCount + i] == road.indices[i] + vertexCount,
                    "Road append index offsets changed");
        }
    } catch (const std::exception& error) {
        std::cerr << "map surface geometry probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
