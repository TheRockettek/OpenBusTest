#include "map/MapCollisionBuilder.h"

#include "core/AssetPath.h"
#include "map/MapSceneryPlacement.h"
#include "map/MapRoadGeometry.h"
#include "map/MapSplineGeometry.h"
#include "map/MapSplineProfile.h"
#include "assets/TextureLoader.h"
#include "config/ModelConfigLoader.h"
#include "config/TextureSurfaceConfigLoader.h"
#include "assets/O3DLoader.h"
#include "assets/XLoader.h"
#include "assets/CollisionMesh.h"
#include "config/SceneryObjectConfigLoader.h"
#include "core/Variables.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace openbus::map {
namespace {

constexpr std::size_t MAX_VERTICES_PER_TILE = 1'000'000;
constexpr std::size_t MAX_SURFACE_SUBDIVISIONS = 16;

struct RoadVertexBudget {
    std::size_t remaining;
    std::string source;

    void consume(std::size_t count) {
        if (count > remaining) {
            throw std::length_error("Road collision source exceeds generated vertex limit: " +
                                    source);
        }
        remaining -= count;
    }
};

std::filesystem::path normalizedAssetPath(const std::string& source) {
    std::string normalized = source;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    return std::filesystem::path(normalized);
}

bool isXMeshPath(const std::filesystem::path& path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    return extension == ".x";
}

bool isNativeSceneryMeshPath(const std::filesystem::path& path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    return extension == ".o3d" || extension == ".x";
}

std::shared_ptr<openbus::rendering::ParsedObj>
parseSceneryCollisionMesh(const std::filesystem::path& path) {
    return isXMeshPath(path) ? openbus::rendering::XLoader::parse(path)
                             : openbus::rendering::O3DLoader::parse(path);
}

std::filesystem::path resolveProfile(const MapDefinition& map,
                                     const std::filesystem::path& omsiRoot,
                                     const std::string& assetPath) {
    const std::filesystem::path relative = normalizedAssetPath(assetPath);
    const std::array<std::filesystem::path, 2> candidates = {omsiRoot / relative,
                                                             map.rootPath / relative};
    for (const std::filesystem::path& candidate : candidates) {
        const std::filesystem::path resolved =
            openbus::assets::resolveCaseInsensitivePath(candidate);
        if (std::filesystem::is_regular_file(resolved)) {
            return resolved;
        }
    }
    return {};
}

std::optional<CollisionSurface> loadRoadSurface(const MapDefinition& map,
                                                const std::filesystem::path& omsiRoot,
                                                const std::filesystem::path& profilePath,
                                                const std::string& texturePath) {
    const std::filesystem::path relative = normalizedAssetPath(texturePath);
    const std::filesystem::path profileRoot = profilePath.parent_path();
    for (const std::filesystem::path& candidate :
         {profileRoot / "texture" / relative, profileRoot / relative,
          openbus::assets::textureSubdirectoryPath(profileRoot, relative),
          omsiRoot / "Texture" / relative, omsiRoot / relative, map.rootPath / relative}) {
        if (candidate.empty()) {
            continue;
        }
        const auto texture = openbus::assets::resolveCaseInsensitivePath(candidate);
        if (!std::filesystem::is_regular_file(texture)) {
            continue;
        }
        const auto config = openbus::config::loadTextureSurfaceConfiguration(texture);
        for (const auto& diagnostic : config.diagnostics.entries) {
            gameLog.Log(diagnostic.severity == ConfigurationDiagnostic::Severity::Error
                            ? LogLevel::Error
                            : LogLevel::Info,
                        "Road texture surface " + openbus::pathToUtf8(texture) + ":" +
                            std::to_string(diagnostic.line) + ": " + diagnostic.message);
        }
        if (!config.configFound || config.diagnostics.hasErrors()) {
            return std::nullopt;
        }
        return CollisionSurface{config.surfaceType, config.supportsMoisture,
                                config.supportsPuddles};
    }
    return std::nullopt;
}

std::size_t surfaceSubdivisions(double uvSpan, int pixels) {
    const double requested = std::ceil(std::abs(uvSpan) * static_cast<double>(pixels) * 2.0);
    if (!std::isfinite(requested) || requested >= static_cast<double>(MAX_SURFACE_SUBDIVISIONS)) {
        return MAX_SURFACE_SUBDIVISIONS;
    }
    return std::max<std::size_t>(1, static_cast<std::size_t>(requested));
}

std::uint8_t sampleSurfaceRed(const openbus::rendering::Image& image, double u, double v) {
    const double wrappedU = u - std::floor(u);
    const double wrappedV = v - std::floor(v);
    const double pixelX = wrappedU * static_cast<double>(image.width) - 0.5;
    const double pixelY = wrappedV * static_cast<double>(image.height) - 0.5;
    const int x0 = static_cast<int>(std::floor(pixelX));
    const int y0 = static_cast<int>(std::floor(pixelY));
    const double xBlend = pixelX - static_cast<double>(x0);
    const double yBlend = pixelY - static_cast<double>(y0);
    const auto wrap = [](int value, int size) {
        const int remainder = value % size;
        return remainder < 0 ? remainder + size : remainder;
    };
    const auto redAt = [&](int x, int y) {
        const std::size_t offset = (static_cast<std::size_t>(wrap(y, image.height)) *
                                        static_cast<std::size_t>(image.width) +
                                    static_cast<std::size_t>(wrap(x, image.width))) *
                                   4;
        return static_cast<double>(image.rgba[offset]);
    };
    const double top = std::lerp(redAt(x0, y0), redAt(x0 + 1, y0), xBlend);
    const double bottom = std::lerp(redAt(x0, y0 + 1), redAt(x0 + 1, y0 + 1), xBlend);
    return static_cast<std::uint8_t>(
        std::clamp(std::lround(std::lerp(top, bottom, yBlend)), 0L, 255L));
}

bool applySurfaceHeightMap(MapRoadSectionGeometry& geometry, std::size_t rowCount,
                           std::size_t columnCount, bool mirrored,
                           const openbus::rendering::Image& image, RoadVertexBudget* budget) {
    if (image.width <= 0 || image.height <= 0 ||
        image.rgba.size() !=
            static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height) * 4 ||
        geometry.vertices.size() != rowCount * columnCount || rowCount < 2 || columnCount < 2) {
        return false;
    }

    const std::uint8_t constantRed = image.rgba.front();
    bool constantSurface = true;
    for (std::size_t offset = 4; offset < image.rgba.size(); offset += 4) {
        if (image.rgba[offset] != constantRed) {
            constantSurface = false;
            break;
        }
    }
    if (constantSurface) {
        for (std::size_t row = 0; row + 1 < rowCount && constantSurface; ++row) {
            for (std::size_t column = 0; column + 1 < columnCount; ++column) {
                const auto& a = geometry.vertices[row * columnCount + column];
                const auto& b = geometry.vertices[row * columnCount + column + 1];
                const auto& c = geometry.vertices[(row + 1) * columnCount + column];
                const auto& d = geometry.vertices[(row + 1) * columnCount + column + 1];
                if (std::hypot((a.x - b.x) - (c.x - d.x), (a.y - b.y) - (c.y - d.y),
                               (a.z - b.z) - (c.z - d.z)) > 1.0e-10) {
                    constantSurface = false;
                    break;
                }
            }
        }
    }
    if (constantSurface) {
        const double offset = (static_cast<double>(constantRed) / 255.0 - 0.5) * 0.04;
        for (MapRoadVertex& vertex : geometry.vertices) {
            vertex.z += offset;
        }
        return true;
    }

    std::vector<MapRoadVertex> vertices;
    std::vector<int> indices;
    for (std::size_t row = 0; row + 1 < rowCount; ++row) {
        for (std::size_t column = 0; column + 1 < columnCount; ++column) {
            const MapRoadVertex& topLeft = geometry.vertices[row * columnCount + column];
            const MapRoadVertex& topRight = geometry.vertices[row * columnCount + column + 1];
            const MapRoadVertex& bottomLeft = geometry.vertices[(row + 1) * columnCount + column];
            const MapRoadVertex& bottomRight =
                geometry.vertices[(row + 1) * columnCount + column + 1];
            const std::size_t horizontal =
                surfaceSubdivisions(std::max(std::abs(topRight.textureU - topLeft.textureU),
                                             std::abs(bottomRight.textureU - bottomLeft.textureU)),
                                    image.width);
            const std::size_t longitudinal =
                surfaceSubdivisions(std::max(std::abs(bottomLeft.textureV - topLeft.textureV),
                                             std::abs(bottomRight.textureV - topRight.textureV)),
                                    image.height);
            if (horizontal + 1 > MAX_VERTICES_PER_TILE / (longitudinal + 1) ||
                vertices.size() > MAX_VERTICES_PER_TILE - (horizontal + 1) * (longitudinal + 1)) {
                return false;
            }
            if (budget != nullptr) {
                budget->consume((horizontal + 1) * (longitudinal + 1));
            }
            const std::size_t base = vertices.size();
            for (std::size_t y = 0; y <= longitudinal; ++y) {
                const double fy = static_cast<double>(y) / static_cast<double>(longitudinal);
                for (std::size_t x = 0; x <= horizontal; ++x) {
                    const double fx = static_cast<double>(x) / static_cast<double>(horizontal);
                    const auto interpolate = [&](double a, double b, double c, double d) {
                        return std::lerp(std::lerp(a, b, fx), std::lerp(c, d, fx), fy);
                    };
                    MapRoadVertex vertex;
                    vertex.x = interpolate(topLeft.x, topRight.x, bottomLeft.x, bottomRight.x);
                    vertex.y = interpolate(topLeft.y, topRight.y, bottomLeft.y, bottomRight.y);
                    vertex.z = interpolate(topLeft.z, topRight.z, bottomLeft.z, bottomRight.z);
                    vertex.textureU = interpolate(topLeft.textureU, topRight.textureU,
                                                  bottomLeft.textureU, bottomRight.textureU);
                    vertex.textureV = interpolate(topLeft.textureV, topRight.textureV,
                                                  bottomLeft.textureV, bottomRight.textureV);
                    const double heightOffset = (static_cast<double>(sampleSurfaceRed(
                                                     image, vertex.textureU, vertex.textureV)) /
                                                     255.0 -
                                                 0.5) *
                                                0.04;
                    vertex.z += heightOffset;
                    vertices.push_back(vertex);
                }
            }
            for (std::size_t y = 0; y < longitudinal; ++y) {
                for (std::size_t x = 0; x < horizontal; ++x) {
                    const std::size_t topLeftIndex = base + y * (horizontal + 1) + x;
                    const std::size_t topRightIndex = topLeftIndex + 1;
                    const std::size_t bottomLeftIndex = topLeftIndex + horizontal + 1;
                    const std::size_t bottomRightIndex = bottomLeftIndex + 1;
                    if (bottomRightIndex >
                        static_cast<std::size_t>(std::numeric_limits<int>::max())) {
                        return false;
                    }
                    if (mirrored) {
                        indices.insert(
                            indices.end(),
                            {static_cast<int>(topLeftIndex), static_cast<int>(bottomRightIndex),
                             static_cast<int>(bottomLeftIndex), static_cast<int>(topLeftIndex),
                             static_cast<int>(topRightIndex), static_cast<int>(bottomRightIndex)});
                    } else {
                        indices.insert(
                            indices.end(),
                            {static_cast<int>(topLeftIndex), static_cast<int>(bottomLeftIndex),
                             static_cast<int>(bottomRightIndex), static_cast<int>(topLeftIndex),
                             static_cast<int>(bottomRightIndex), static_cast<int>(topRightIndex)});
                    }
                }
            }
        }
    }
    geometry.vertices = std::move(vertices);
    geometry.indices = std::move(indices);
    return true;
}

std::filesystem::path resolveAsset(const std::filesystem::path& relative,
                                   const std::filesystem::path& preferredRoot,
                                   const std::filesystem::path& omsiRoot,
                                   const std::filesystem::path& mapRoot) {
    if (relative.is_absolute() && std::filesystem::is_regular_file(relative)) {
        return relative;
    }
    for (const std::filesystem::path& candidate :
         {preferredRoot / relative, omsiRoot / relative, mapRoot / relative}) {
        const std::filesystem::path resolved =
            openbus::assets::resolveCaseInsensitivePath(candidate);
        if (std::filesystem::is_regular_file(resolved)) {
            return resolved.lexically_normal();
        }
    }
    return {};
}

std::uint64_t tileKey(int x, int y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32U) |
           static_cast<std::uint32_t>(y);
}

std::optional<std::pair<int, int>> terrainTileAt(const MapDefinition& map, double worldX,
                                                 double worldY) {
    const double tileSize = map.coordinates.tileSize;
    if (!std::isfinite(worldX) || !std::isfinite(worldY) || !std::isfinite(tileSize) ||
        tileSize <= 0.0) {
        return std::nullopt;
    }
    const double tileX = std::floor(worldX / tileSize);
    const double tileY = std::floor(worldY / tileSize);
    const double minTile = static_cast<double>(std::numeric_limits<int>::min());
    const double maxTile = static_cast<double>(std::numeric_limits<int>::max());
    if (!std::isfinite(tileX) || !std::isfinite(tileY) || tileX < minTile || tileX > maxTile ||
        tileY < minTile || tileY > maxTile) {
        return std::nullopt;
    }
    return std::pair{static_cast<int>(tileX), static_cast<int>(tileY)};
}

struct SampledTerrainHeight {
    double height = 0.0;
    bool available = false;
};

std::optional<SampledTerrainHeight>
sampleTerrainHeight(const MapDefinition& map, double worldX, double worldY,
                    std::unordered_map<std::uint64_t, TerrainGrid>& terrainCache) {
    const auto tile = terrainTileAt(map, worldX, worldY);
    if (!tile) {
        return std::nullopt;
    }
    const auto [tileX, tileY] = *tile;
    const std::uint64_t key = tileKey(tileX, tileY);
    auto found = terrainCache.find(key);
    if (found == terrainCache.end()) {
        const auto reference =
            std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& tile) {
                return tile.x == tileX && tile.y == tileY && tile.hasTerrainFile;
            });
        if (reference == map.tiles.end()) {
            return SampledTerrainHeight{};
        }
        try {
            openbus::rendering::TraceScope trace(
                "map_collision", "MapCollisionBuilder.loadSceneryCollisionTerrainGrid");
            found = terrainCache.emplace(key, loadTerrainGrid(reference->terrainPath)).first;
        } catch (const std::exception&) {
            return SampledTerrainHeight{};
        }
    }
    const TerrainGrid& grid = found->second;
    if (grid.intervals == 0 || grid.heights.size() != (grid.intervals + 1) * (grid.intervals + 1)) {
        return SampledTerrainHeight{};
    }
    const std::size_t side = grid.intervals + 1;
    const double localX = worldX - static_cast<double>(tileX) * map.coordinates.tileSize;
    const double localY = worldY - static_cast<double>(tileY) * map.coordinates.tileSize;
    const double gridX = std::clamp(localX / map.coordinates.tileSize * grid.intervals, 0.0,
                                    static_cast<double>(grid.intervals));
    const double gridY = std::clamp(localY / map.coordinates.tileSize * grid.intervals, 0.0,
                                    static_cast<double>(grid.intervals));
    const std::size_t x0 = static_cast<std::size_t>(gridX);
    const std::size_t y0 = static_cast<std::size_t>(gridY);
    const std::size_t x1 = std::min(x0 + 1, grid.intervals);
    const std::size_t y1 = std::min(y0 + 1, grid.intervals);
    const double fx = gridX - x0;
    const double fy = gridY - y0;
    const auto at = [&](std::size_t y, std::size_t x) {
        return static_cast<double>(grid.heights[y * side + x]);
    };
    const double height =
        std::lerp(std::lerp(at(y0, x0), at(y0, x1), fx), std::lerp(at(y1, x0), at(y1, x1), fx), fy);
    return std::isfinite(height) ? SampledTerrainHeight{height, true} : SampledTerrainHeight{};
}

std::array<double, 3> transformSceneryVertex(const openbus::rendering::ObjPosition& source,
                                             const MapSceneryPose& pose, double worldZ) {
    const auto offset = transformMapSceneryVector(pose, {source.x, source.y, source.z});
    return {pose.x + offset[0], pose.y + offset[1], worldZ + offset[2]};
}

bool isUsableSceneryCollisionTriangle(const openbus::rendering::ParsedObj& mesh,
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

std::array<double, 6> parsedMeshBounds(const openbus::rendering::ParsedObj& mesh) {
    std::array<double, 6> bounds = {
        std::numeric_limits<double>::max(),    std::numeric_limits<double>::max(),
        std::numeric_limits<double>::max(),    std::numeric_limits<double>::lowest(),
        std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
    for (const auto& triangle : mesh.triangles) {
        if (!isUsableSceneryCollisionTriangle(mesh, triangle)) {
            continue;
        }
        for (const auto& index : triangle.indices) {
            const auto& vertex = mesh.positions[static_cast<std::size_t>(index.position - 1)];
            bounds[0] = std::min(bounds[0], vertex.x);
            bounds[1] = std::min(bounds[1], vertex.y);
            bounds[2] = std::min(bounds[2], vertex.z);
            bounds[3] = std::max(bounds[3], vertex.x);
            bounds[4] = std::max(bounds[4], vertex.y);
            bounds[5] = std::max(bounds[5], vertex.z);
        }
    }
    return bounds;
}

bool expandSceneryCollisionObjectBounds(MapSceneryCollisionObject& object,
                                        const std::array<double, 6>& localBounds) {
    for (int corner = 0; corner < 8; ++corner) {
        const openbus::rendering::ObjPosition vertex{
            (corner & 1) == 0 ? localBounds[0] : localBounds[3],
            (corner & 2) == 0 ? localBounds[1] : localBounds[4],
            (corner & 4) == 0 ? localBounds[2] : localBounds[5]};
        const auto world = transformSceneryVertex(vertex, object.pose, object.worldZ);
        if (!std::isfinite(world[0]) || !std::isfinite(world[1]) || !std::isfinite(world[2])) {
            return false;
        }
        object.minX = std::min(object.minX, world[0]);
        object.minY = std::min(object.minY, world[1]);
        object.maxX = std::max(object.maxX, world[0]);
        object.maxY = std::max(object.maxY, world[1]);
    }
    return true;
}

bool hasUsableCollisionTriangles(const openbus::rendering::ParsedObj& mesh) {
    return std::any_of(mesh.triangles.begin(), mesh.triangles.end(), [&](const auto& triangle) {
        return isUsableSceneryCollisionTriangle(mesh, triangle);
    });
}

std::shared_ptr<openbus::rendering::ParsedObj>
makeBoundingBoxCollisionMesh(const std::array<double, 6>& boundingBox) {
    auto mesh = std::make_shared<openbus::rendering::ParsedObj>();
    const double halfX = boundingBox[0] * 0.5;
    const double halfY = boundingBox[1] * 0.5;
    const double halfZ = boundingBox[2] * 0.5;
    for (int corner = 0; corner < 8; ++corner) {
        const std::array<double, 3> position = {
            boundingBox[3] + ((corner & 1) == 0 ? -halfX : halfX),
            boundingBox[4] + ((corner & 2) == 0 ? -halfY : halfY),
            boundingBox[5] + ((corner & 4) == 0 ? -halfZ : halfZ)};
        mesh->positions.push_back({position[0], position[1], position[2]});
    }
    constexpr std::array<std::array<int, 3>, 12> triangles = {{
        {{0, 2, 3}},
        {{0, 3, 1}},
        {{4, 5, 7}},
        {{4, 7, 6}},
        {{0, 1, 5}},
        {{0, 5, 4}},
        {{2, 6, 7}},
        {{2, 7, 3}},
        {{0, 4, 6}},
        {{0, 6, 2}},
        {{1, 3, 7}},
        {{1, 7, 5}},
    }};
    for (const auto& indices : triangles) {
        openbus::rendering::ObjTriangle triangle;
        for (std::size_t corner = 0; corner < indices.size(); ++corner) {
            triangle.indices[corner].position = indices[2 - corner] + 1;
        }
        mesh->triangles.push_back(std::move(triangle));
    }
    return mesh;
}

std::vector<std::array<double, 3>> clipPolygonToTile(std::vector<std::array<double, 3>> polygon,
                                                     int tileX, int tileY,
                                                     const MapDefinition& map) {
    const double minX = static_cast<double>(tileX) * map.coordinates.tileSize;
    const double minY = static_cast<double>(tileY) * map.coordinates.tileSize;
    const double maxX = minX + map.coordinates.tileSize;
    const double maxY = minY + map.coordinates.tileSize;
    const auto clip = [](const std::vector<std::array<double, 3>>& input, std::size_t axis,
                         double boundary, bool keepGreater) {
        std::vector<std::array<double, 3>> output;
        if (input.empty()) {
            return output;
        }
        const auto inside = [=](const std::array<double, 3>& point) {
            return keepGreater ? point[axis] >= boundary : point[axis] <= boundary;
        };
        auto previous = input.back();
        bool previousInside = inside(previous);
        for (const auto& current : input) {
            const bool currentInside = inside(current);
            if (currentInside != previousInside) {
                const double denominator = current[axis] - previous[axis];
                if (std::abs(denominator) > 1.0e-12) {
                    const double amount = (boundary - previous[axis]) / denominator;
                    std::array<double, 3> intersection{};
                    for (std::size_t component = 0; component < 3; ++component) {
                        intersection[component] =
                            std::lerp(previous[component], current[component], amount);
                    }
                    intersection[axis] = boundary;
                    output.push_back(intersection);
                }
            }
            if (currentInside) {
                output.push_back(current);
            }
            previous = current;
            previousInside = currentInside;
        }
        return output;
    };
    polygon = clip(polygon, 0, minX, true);
    polygon = clip(polygon, 0, maxX, false);
    polygon = clip(polygon, 1, minY, true);
    return clip(polygon, 1, maxY, false);
}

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
            if (!isUsableSceneryCollisionTriangle(*mesh, triangle)) {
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

void flushTileCollisionMesh(StaticCollisionMesh& tileMesh, MapRoadCollisionResult& result) {
    if (!tileMesh.indices.empty()) {
        if (!tileMesh.triangleSurfaces.empty()) {
            tileMesh.triangleSurfaces.resize(tileMesh.indices.size() / 3);
        }
        result.meshes.push_back(std::move(tileMesh));
    }
    tileMesh = {};
}

void appendSceneryCollisionForTile(StaticCollisionMesh& tileMesh,
                                   const MapSceneryCollisionIndex& index, int tileX, int tileY,
                                   MapRoadCollisionResult& result, const MapDefinition& map) {
    const auto found = index.objectsByTile.find(tileKey(tileX, tileY));
    if (found == index.objectsByTile.end()) {
        return;
    }
    bool objectAdded = false;
    const double minX = static_cast<double>(tileX) * map.coordinates.tileSize;
    const double minY = static_cast<double>(tileY) * map.coordinates.tileSize;
    const double maxX = minX + map.coordinates.tileSize;
    const double maxY = minY + map.coordinates.tileSize;
    for (const std::size_t objectIndex : found->second) {
        if (objectIndex >= index.objects.size()) {
            continue;
        }
        const MapSceneryCollisionObject& object = index.objects[objectIndex];
        if (object.poleCrash.has_value()) {
            if (auto pole = makeMapPoleCollision(object, map, tileX, tileY)) {
                result.poles.push_back(std::move(*pole));
            }
            continue;
        }
        for (const auto& parsed : object.meshes) {
            if (!parsed) {
                continue;
            }
            std::vector<std::array<double, 3>> worldPositions;
            worldPositions.reserve(parsed->positions.size());
            for (const auto& vertex : parsed->positions) {
                worldPositions.push_back(
                    transformSceneryVertex(vertex, object.pose, object.worldZ));
            }
            const bool meshFitsTile =
                std::all_of(worldPositions.begin(), worldPositions.end(), [&](const auto& point) {
                    return point[0] >= minX && point[0] <= maxX && point[1] >= minY &&
                           point[1] <= maxY;
                });
            if (meshFitsTile && worldPositions.size() <= MAX_VERTICES_PER_TILE) {
                if (worldPositions.size() > MAX_VERTICES_PER_TILE - tileMesh.vertices.size() / 3) {
                    flushTileCollisionMesh(tileMesh, result);
                }
                const std::size_t currentVertexCount = tileMesh.vertices.size() / 3;
                const int baseVertex = static_cast<int>(currentVertexCount);
                for (const auto& point : worldPositions) {
                    tileMesh.vertices.insert(tileMesh.vertices.end(),
                                             {point[0], point[1], point[2]});
                }
                for (const auto& triangle : parsed->triangles) {
                    if (!isUsableSceneryCollisionTriangle(*parsed, triangle)) {
                        continue;
                    }
                    for (const std::size_t corner : {0U, 2U, 1U}) {
                        const auto& vertex = triangle.indices[corner];
                        if (vertex.position > 0 &&
                            static_cast<std::size_t>(vertex.position) <= worldPositions.size()) {
                            tileMesh.indices.push_back(baseVertex + vertex.position - 1);
                        }
                    }
                }
                objectAdded = true;
                continue;
            }
            for (const auto& triangle : parsed->triangles) {
                if (!isUsableSceneryCollisionTriangle(*parsed, triangle)) {
                    continue;
                }
                std::vector<std::array<double, 3>> polygon;
                polygon.reserve(3);
                for (const std::size_t corner : {0U, 2U, 1U}) {
                    const auto& vertex = triangle.indices[corner];
                    if (vertex.position <= 0 ||
                        static_cast<std::size_t>(vertex.position) > worldPositions.size()) {
                        polygon.clear();
                        break;
                    }
                    polygon.push_back(
                        worldPositions[static_cast<std::size_t>(vertex.position - 1)]);
                }
                polygon = clipPolygonToTile(std::move(polygon), tileX, tileY, map);
                if (polygon.size() < 3) {
                    continue;
                }
                for (std::size_t corner = 1; corner + 1 < polygon.size(); ++corner) {
                    if (tileMesh.vertices.size() / 3 > MAX_VERTICES_PER_TILE - 3) {
                        flushTileCollisionMesh(tileMesh, result);
                    }
                    const std::size_t currentVertexCount = tileMesh.vertices.size() / 3;
                    const int baseVertex = static_cast<int>(currentVertexCount);
                    for (const auto& point : {polygon[0], polygon[corner], polygon[corner + 1]}) {
                        tileMesh.vertices.insert(tileMesh.vertices.end(),
                                                 {point[0], point[1], point[2]});
                    }
                    tileMesh.indices.insert(tileMesh.indices.end(),
                                            {baseVertex, baseVertex + 1, baseVertex + 2});
                    objectAdded = true;
                }
            }
        }
        if (objectAdded) {
            ++result.sceneryCollisionObjectsAdded;
            objectAdded = false;
        }
    }
}

struct SceneryCollisionDefinition {
    std::vector<std::filesystem::path> meshes;
    std::vector<std::filesystem::path> modelGeometryMeshes;
    std::vector<ModelAttachmentPoint> attachmentPoints;
    bool noCollision = false;
    bool onlyEditor = false;
    bool surface = false;
    bool absoluteHeight = false;
    bool terrainHoleDirectivePresent = false;
    bool intentionallyEmpty = false;
    std::string unresolvedSource;
    std::string unresolvedBoundingBox;
    std::string unresolvedModelGeometry;
    std::optional<std::array<double, 6>> boundingBox;
    std::optional<SceneryPoleCrashConfiguration> poleCrash;
};

SceneryCollisionDefinition readSceneryCollisionDefinition(const std::filesystem::path& configPath,
                                                          const std::filesystem::path& omsiRoot,
                                                          const std::filesystem::path& mapRoot) {
    openbus::rendering::TraceScope trace("map_collision",
                                         "MapCollisionBuilder.readSceneryCollisionDefinition");
    SceneryCollisionDefinition definition;
    const SceneryObjectConfig scenery = loadSceneryObjectFile(configPath, false);
    const auto recordCollisionParseError = [&](const ConfigurationDiagnostics& diagnostics,
                                               const ModelConfig* model) {
        for (std::size_t index = 0; index < diagnostics.entries.size(); ++index) {
            const ConfigurationDiagnostic& diagnostic = diagnostics.entries[index];
            std::string keyword = diagnostic.keyword;
            std::transform(
                keyword.begin(), keyword.end(), keyword.begin(),
                [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
            if (diagnostic.severity != ConfigurationDiagnostic::Severity::Error) {
                continue;
            }
            if (keyword == "mesh" && model != nullptr &&
                std::any_of(model->meshDiagnosticContexts.begin(),
                            model->meshDiagnosticContexts.end(),
                            [index](const ModelMeshDiagnosticContext& context) {
                                return context.diagnosticIndex == index && context.lodIndex > 0;
                            })) {
                continue;
            }
            if (keyword == "boundingbox" && model != nullptr && scenery.hasBoundingBox) {
                continue;
            }
            if (diagnostic.line != 0 && (keyword == "mesh" || keyword == "lod")) {
                if (definition.unresolvedModelGeometry.empty()) {
                    definition.unresolvedModelGeometry = "invalid [" + keyword + "] at line " +
                                                         std::to_string(diagnostic.line) + ": " +
                                                         diagnostic.message;
                }
            } else if (keyword == "boundingbox") {
                if (definition.unresolvedBoundingBox.empty()) {
                    definition.unresolvedBoundingBox = "invalid [boundingbox] at line " +
                                                       std::to_string(diagnostic.line) + ": " +
                                                       diagnostic.message;
                }
            } else if ((keyword == "file" || (diagnostic.line != 0 &&
                                              (keyword == "collision_mesh" || keyword == "model" ||
                                               keyword == "surface" || keyword == "nocollision" ||
                                               keyword == "onlyeditor"))) &&
                       definition.unresolvedSource.empty()) {
                definition.unresolvedSource = "invalid [" + keyword + "] at line " +
                                              std::to_string(diagnostic.line) + ": " +
                                              diagnostic.message;
            }
        }
    };
    recordCollisionParseError(scenery.diagnostics, nullptr);
    definition.attachmentPoints = scenery.attachmentPoints;
    definition.noCollision = scenery.noCollision;
    definition.onlyEditor = scenery.onlyEditor;
    definition.surface = scenery.surface;
    definition.absoluteHeight = scenery.absoluteHeight;
    definition.terrainHoleDirectivePresent =
        std::any_of(scenery.diagnostics.entries.begin(), scenery.diagnostics.entries.end(),
                    [](const ConfigurationDiagnostic& diagnostic) {
                        std::string keyword = diagnostic.keyword;
                        std::transform(keyword.begin(), keyword.end(), keyword.begin(),
                                       [](unsigned char value) {
                                           return static_cast<char>(std::tolower(value));
                                       });
                        return keyword == "terrainhole";
                    });
    definition.poleCrash = scenery.poleCrash;
    if (scenery.hasBoundingBox) {
        definition.boundingBox = scenery.boundingBox;
        const auto& box = scenery.boundingBox;
        if (std::any_of(box.begin(), box.end(),
                        [](double value) { return !std::isfinite(value); }) ||
            box[0] < 0.0 || box[1] < 0.0 || box[2] < 0.0) {
            definition.unresolvedBoundingBox =
                "invalid [boundingbox]: expected non-negative finite sizes and finite center";
        }
    }
    const std::filesystem::path objectRoot = configPath.parent_path();
    std::filesystem::path sceneryCollisionPath;
    if (!scenery.collisionMesh.empty()) {
        const std::filesystem::path collisionRelative =
            normalizedAssetPath(scenery.collisionMesh.generic_string());
        std::filesystem::path direct =
            resolveAsset(collisionRelative, objectRoot / "model", omsiRoot, mapRoot);
        if (direct.empty()) {
            direct = resolveAsset(collisionRelative, objectRoot, omsiRoot, mapRoot);
        }
        if (!direct.empty()) {
            sceneryCollisionPath = direct;
            definition.meshes.push_back(direct);
        } else if (definition.unresolvedSource.empty()) {
            definition.unresolvedSource =
                "collision mesh was not found: " + scenery.collisionMesh.generic_string();
        }
    }

    std::filesystem::path modelConfigPath = resolveSceneryObjectModelConfigPath(scenery);
    bool usesExternalModel = !scenery.modelPath.empty();
    if (modelConfigPath.empty() || !std::filesystem::is_regular_file(modelConfigPath)) {
        if (usesExternalModel && definition.unresolvedSource.empty()) {
            definition.unresolvedSource =
                "model configuration was not found: " + scenery.modelPath.generic_string();
        }
        modelConfigPath = configPath;
        usesExternalModel = false;
        if (!std::filesystem::is_regular_file(modelConfigPath)) {
            return definition;
        }
    }
    const std::filesystem::path modelRoot =
        usesExternalModel ? modelConfigPath.parent_path() : objectRoot / "model";
    openbus::scripting::SceneryObject variables;
    const ModelConfig model =
        loadModelConfig(modelConfigPath, modelRoot, ModelConfigKind::SceneryObject, variables);
    recordCollisionParseError(model.diagnostics, &model);
    const bool surfaceOverridesNoCollision = scenery.surface;
    definition.absoluteHeight = definition.absoluteHeight || model.absoluteHeight;
    if (!definition.poleCrash.has_value() && model.poleCrash.has_value()) {
        definition.poleCrash = model.poleCrash;
    }
    if (!definition.boundingBox && model.hasBoundingBox) {
        definition.boundingBox = model.boundingBox;
    }
    bool hasEligibleCollisionMesh = false;
    for (const ModelCollisionMesh& collision : model.collisionMeshes) {
        if (collision.hasPart && collision.partIndex < model.parts.size() &&
            ((!surfaceOverridesNoCollision && model.parts[collision.partIndex].noCollision) ||
             model.parts[collision.partIndex].isShadow)) {
            continue;
        }
        hasEligibleCollisionMesh = true;
        if (!usesExternalModel && !sceneryCollisionPath.empty() &&
            normalizedAssetPath(collision.sourcePath.generic_string()).lexically_normal() ==
                normalizedAssetPath(scenery.collisionMesh.generic_string()).lexically_normal()) {
            continue;
        }
        std::filesystem::path resolved;
        if (isXMeshPath(collision.sourcePath)) {
            const auto source = normalizedAssetPath(collision.sourcePath.generic_string());
            std::vector<std::filesystem::path> roots{modelRoot};
            const auto parent = modelRoot.parent_path();
            if (!parent.empty()) {
                roots.push_back(parent);
                const auto directory = modelRoot.filename().native();
                const auto suffix = std::filesystem::path("_obj").native();
                if (directory.size() > suffix.size() && directory.ends_with(suffix)) {
                    roots.push_back(parent / std::filesystem::path(directory.substr(
                                                 0, directory.size() - suffix.size())));
                }
            }
            for (const auto& root : roots) {
                for (const auto& candidate : {root / source, root / source.filename()}) {
                    const auto path = openbus::assets::resolveCaseInsensitivePath(candidate);
                    if (std::filesystem::is_regular_file(path)) {
                        resolved = path;
                        break;
                    }
                }
                if (!resolved.empty()) {
                    break;
                }
            }
            if (resolved.empty()) {
                resolved = resolveAsset(source, modelRoot, omsiRoot, mapRoot);
            }
        }
        if (resolved.empty()) {
            resolved = collision.resolvedPath;
        }
        if (!std::filesystem::is_regular_file(resolved)) {
            resolved = resolveAsset(normalizedAssetPath(collision.sourcePath.generic_string()),
                                    modelRoot, omsiRoot, mapRoot);
        }
        if (!resolved.empty()) {
            resolved = resolved.lexically_normal();
            if (std::none_of(definition.meshes.begin(), definition.meshes.end(),
                             [&](const auto& existing) {
                                 return existing.lexically_normal() == resolved;
                             })) {
                definition.meshes.push_back(std::move(resolved));
            }
        } else if (definition.unresolvedSource.empty()) {
            definition.unresolvedSource =
                "collision mesh was not found: " + collision.sourcePath.generic_string();
        }
    }

    for (const ModelPart& part : model.parts) {
        if ((!surfaceOverridesNoCollision && part.noCollision) || part.isShadow ||
            part.lodIndex > 0) {
            continue;
        }
        std::filesystem::path meshPath = part.objPath;
        if (!isNativeSceneryMeshPath(meshPath)) {
            meshPath = resolveAsset(normalizedAssetPath(part.sourceMeshPath.generic_string()),
                                    modelRoot, omsiRoot, mapRoot);
        }
        if (!isNativeSceneryMeshPath(meshPath) || !std::filesystem::is_regular_file(meshPath)) {
            if (definition.unresolvedModelGeometry.empty()) {
                definition.unresolvedModelGeometry = "supported model geometry was not found: " +
                                                     part.sourceMeshPath.generic_string();
            }
            continue;
        }
        meshPath = meshPath.lexically_normal();
        if (std::none_of(
                definition.modelGeometryMeshes.begin(), definition.modelGeometryMeshes.end(),
                [&](const auto& existing) { return existing.lexically_normal() == meshPath; })) {
            definition.modelGeometryMeshes.push_back(std::move(meshPath));
        }
    }
    const bool usableBoundingBox = definition.boundingBox && (*definition.boundingBox)[0] > 0.0 &&
                                   (*definition.boundingBox)[1] > 0.0 &&
                                   (*definition.boundingBox)[2] > 0.0;
    definition.intentionallyEmpty =
        !scenery.surface && !hasEligibleCollisionMesh && definition.meshes.empty() &&
        !usableBoundingBox && definition.unresolvedSource.empty() &&
        definition.unresolvedBoundingBox.empty() && definition.unresolvedModelGeometry.empty() &&
        std::any_of(model.parts.begin(), model.parts.end(),
                    [](const ModelPart& part) { return part.lodIndex <= 0; }) &&
        std::all_of(model.parts.begin(), model.parts.end(), [](const ModelPart& part) {
            return part.lodIndex > 0 || part.noCollision || part.isShadow;
        });
    return definition;
}

} // namespace

std::filesystem::path resolveRoadSurfaceHeightMap(const std::filesystem::path& mapRoot,
                                                  const std::filesystem::path& omsiRoot,
                                                  const std::filesystem::path& profilePath,
                                                  const std::string& texturePath,
                                                  bool strictAccess) {
    const std::filesystem::path relative = normalizedAssetPath(texturePath);
    const std::filesystem::path profileRoot = profilePath.parent_path();
    for (const std::filesystem::path& textureCandidate :
         {profileRoot / "texture" / relative, profileRoot / relative,
          openbus::assets::textureSubdirectoryPath(profileRoot, relative),
          omsiRoot / "Texture" / relative, omsiRoot / "texture" / relative, omsiRoot / relative,
          mapRoot / relative}) {
        if (textureCandidate.empty()) {
            continue;
        }
        std::filesystem::path surfaceCandidate = textureCandidate;
        surfaceCandidate += ".surf";
        const std::filesystem::path resolved =
            openbus::assets::resolveCaseInsensitivePath(surfaceCandidate, strictAccess);
        if (std::filesystem::is_regular_file(resolved)) {
            return resolved.lexically_normal();
        }
    }
    return {};
}

std::shared_ptr<const MapSceneryCollisionIndex>
buildMapSceneryCollisionIndex(const MapDefinition& map, const std::filesystem::path& omsiRoot,
                              MapSceneryCollisionIndexOptions options) {
    openbus::rendering::TraceScope trace("map_collision",
                                         "MapCollisionBuilder.buildMapSceneryCollisionIndex");
    struct ConfigCollision {
        std::vector<std::filesystem::path> paths;
        std::vector<std::filesystem::path> modelGeometryPaths;
        std::vector<ModelAttachmentPoint> attachmentPoints;
        std::shared_ptr<openbus::rendering::ParsedObj> boundingBoxMesh;
        bool noCollision = false;
        bool onlyEditor = false;
        bool surface = false;
        bool absoluteHeight = false;
        bool terrainHoleDirectivePresent = false;
        bool intentionallyEmpty = false;
        std::string unresolvedSource;
        std::string unresolvedBoundingBox;
        std::string unresolvedModelGeometry;
        std::optional<SceneryPoleCrashConfiguration> poleCrash;
    };
    auto index = std::make_shared<MapSceneryCollisionIndex>();
    std::unordered_map<std::string, ConfigCollision> configCache;
    std::unordered_map<std::string, std::filesystem::path> sceneryConfigPathCache;
    std::unordered_map<std::string, std::shared_ptr<openbus::rendering::ParsedObj>> meshCache;
    std::unordered_map<std::string, std::array<double, 6>> meshLocalBoundsCache;
    std::unordered_map<std::string, bool> meshCompleteCache;
    std::unordered_map<std::uint64_t, TerrainGrid> terrainCache;
    std::unordered_set<std::uint64_t> mapTileKeys;
    mapTileKeys.reserve(map.tiles.size());
    int minMapX = std::numeric_limits<int>::max();
    int minMapY = std::numeric_limits<int>::max();
    int maxMapX = std::numeric_limits<int>::min();
    int maxMapY = std::numeric_limits<int>::min();
    if (!std::isfinite(map.coordinates.tileSize) || map.coordinates.tileSize <= 0.0) {
        throw std::invalid_argument("Collision map tile size must be finite and positive");
    }
    for (const MapTileReference& tile : map.tiles) {
        mapTileKeys.insert(tileKey(tile.x, tile.y));
        minMapX = std::min(minMapX, tile.x);
        minMapY = std::min(minMapY, tile.y);
        maxMapX = std::max(maxMapX, tile.x);
        maxMapY = std::max(maxMapY, tile.y);
    }

    const auto collisionConfigForAsset =
        [&](const std::string& assetPath) -> const ConfigCollision* {
        std::filesystem::path configPath;
        {
            openbus::rendering::TraceScope resolveConfigTrace(
                "map_collision", "MapCollisionBuilder.resolveSceneryConfigPath");
            const std::filesystem::path normalizedPath = normalizedAssetPath(assetPath);
            const std::string assetKey = normalizedPath.generic_string();
            const auto cachedPath = sceneryConfigPathCache.find(assetKey);
            if (cachedPath != sceneryConfigPathCache.end()) {
                configPath = cachedPath->second;
            } else {
                openbus::rendering::TraceScope filesystemResolveTrace(
                    "map_collision", "MapCollisionBuilder.resolveSceneryConfigPathFilesystem");
                configPath = resolveAsset(normalizedPath, map.rootPath, omsiRoot, map.rootPath);
                sceneryConfigPathCache.emplace(assetKey, configPath);
            }
        }
        if (configPath.empty()) {
            return nullptr;
        }
        const std::string configKey = configPath.lexically_normal().generic_string();
        auto config = configCache.find(configKey);
        if (config == configCache.end()) {
            SceneryCollisionDefinition definition =
                readSceneryCollisionDefinition(configPath, omsiRoot, map.rootPath);
            ConfigCollision collision;
            collision.paths = std::move(definition.meshes);
            collision.modelGeometryPaths = std::move(definition.modelGeometryMeshes);
            collision.attachmentPoints = std::move(definition.attachmentPoints);
            collision.noCollision = definition.noCollision;
            collision.onlyEditor = definition.onlyEditor;
            collision.surface = definition.surface;
            collision.absoluteHeight = definition.absoluteHeight;
            collision.terrainHoleDirectivePresent = definition.terrainHoleDirectivePresent;
            collision.intentionallyEmpty = definition.intentionallyEmpty;
            collision.unresolvedSource = std::move(definition.unresolvedSource);
            collision.unresolvedBoundingBox = std::move(definition.unresolvedBoundingBox);
            collision.unresolvedModelGeometry = std::move(definition.unresolvedModelGeometry);
            collision.poleCrash = definition.poleCrash;
            if (definition.boundingBox.has_value() && (*definition.boundingBox)[0] > 0.0 &&
                (*definition.boundingBox)[1] > 0.0 && (*definition.boundingBox)[2] > 0.0) {
                collision.boundingBoxMesh = makeBoundingBoxCollisionMesh(*definition.boundingBox);
            }
            config = configCache.emplace(configKey, std::move(collision)).first;
        }
        return &config->second;
    };

    struct CollisionTile {
        int x = 0;
        int y = 0;
        std::vector<MapSceneryPlacement> sceneryObjects;
        std::vector<MapAttachedObject> attachedObjects;
        std::vector<MapSplinePlacement> splines;
        std::vector<MapSplineAttachment> splineAttachments;
    };
    std::vector<CollisionTile> mapContentTiles;
    mapContentTiles.reserve(map.tiles.size());
    for (const MapTileReference& tileReference : map.tiles) {
        MapTileData loadedTile;
        try {
            loadedTile = loadMapTile(tileReference);
        } catch (const std::exception& error) {
            index->tileLoadFailures.push_back({tileReference.x, tileReference.y, error.what()});
            continue;
        }
        CollisionTile content;
        content.x = tileReference.x;
        content.y = tileReference.y;
        content.sceneryObjects = std::move(loadedTile.sceneryObjects);
        content.attachedObjects = std::move(loadedTile.attachedObjects);
        content.splines = std::move(loadedTile.splines);
        content.splineAttachments = std::move(loadedTile.splineAttachments);
        if (options.collectSplineHeightSamples) {
            for (const MapSplinePlacement& spline : content.splines) {
                if (!spline.geometryValid) {
                    continue;
                }
                const double startX =
                    static_cast<double>(content.x) * map.coordinates.tileSize + spline.localX;
                const double startY =
                    static_cast<double>(content.y) * map.coordinates.tileSize + spline.localY;
                const std::vector<MapSplineSample> centerline = tessellateMapSpline(
                    startX, startY, spline.rotationDegrees, spline.length, spline.radius);
                for (const MapSplineSample& sample : centerline) {
                    const double elevation = mapSplineElevation(
                        spline.elevation, spline.length, spline.gradientStart, spline.gradientEnd,
                        spline.elevated ? std::optional<double>(spline.heightDelta) : std::nullopt,
                        sample.distance);
                    if (std::isfinite(elevation)) {
                        index->splineHeightSamples.push_back({sample.x, sample.y, elevation});
                    }
                }
            }
        }
        mapContentTiles.push_back(std::move(content));
    }

    struct OrdinaryReference {
        const MapSceneryPlacement* placement = nullptr;
        int tileX = 0;
        int tileY = 0;
    };
    struct AttachedReference {
        const MapAttachedObject* placement = nullptr;
        int tileX = 0;
        int tileY = 0;
    };
    struct SplineAttachmentReference {
        const MapSplineAttachment* attachment = nullptr;
        const CollisionTile* tile = nullptr;
    };
    struct ResolvedPlacement {
        std::string assetPath;
        MapSceneryPose pose;
        bool surfaceHeightFallbackApplied = false;
        bool terrainPositionUncertain = false;
        bool splineOffsetUncertain = false;
    };
    struct CollisionPlacement {
        int mapObjectId = 0;
        int sourceTileX = 0;
        int sourceTileY = 0;
        std::string assetPath;
        MapSceneryPose pose;
        bool surfaceHeightFallbackApplied = false;
        bool terrainPositionUncertain = false;
    };

    std::unordered_map<int, OrdinaryReference> ordinaryById;
    std::unordered_map<int, AttachedReference> attachedById;
    std::unordered_map<int, SplineAttachmentReference> splineAttachmentsById;
    std::unordered_map<int, MapSplinePlacementReference> splinesById;
    std::unordered_set<int> ambiguousMapObjectIds;
    std::unordered_set<int> ambiguousSplineIds;
    std::unordered_set<int> registeredMapObjectIds;
    for (const CollisionTile& tile : mapContentTiles) {
        for (const MapSceneryPlacement& placement : tile.sceneryObjects) {
            if (!registeredMapObjectIds.insert(placement.id).second) {
                ambiguousMapObjectIds.insert(placement.id);
            }
            ordinaryById.try_emplace(placement.id, OrdinaryReference{&placement, tile.x, tile.y});
        }
        for (const MapAttachedObject& placement : tile.attachedObjects) {
            if (!registeredMapObjectIds.insert(placement.id).second) {
                ambiguousMapObjectIds.insert(placement.id);
            }
            attachedById.try_emplace(placement.id, AttachedReference{&placement, tile.x, tile.y});
        }
        for (const MapSplineAttachment& attachment : tile.splineAttachments) {
            if (!registeredMapObjectIds.insert(attachment.id).second) {
                ambiguousMapObjectIds.insert(attachment.id);
            }
            splineAttachmentsById.try_emplace(attachment.id,
                                              SplineAttachmentReference{&attachment, &tile});
        }
        for (const MapSplinePlacement& spline : tile.splines) {
            if (ambiguousSplineIds.contains(spline.splineId)) {
                continue;
            }
            const MapSplinePlacementReference reference{spline, tile.x, tile.y, map.coordinates};
            const auto [existing, inserted] = splinesById.try_emplace(spline.splineId, reference);
            if (!inserted) {
                splinesById.erase(existing);
                ambiguousSplineIds.insert(spline.splineId);
            }
        }
    }
    const MapSplineChainResolver splineResolver =
        [&splinesById,
         &ambiguousSplineIds](int splineId) -> std::optional<MapSplinePlacementReference> {
        if (ambiguousSplineIds.contains(splineId)) {
            return std::nullopt;
        }
        const auto spline = splinesById.find(splineId);
        return spline == splinesById.end()
                   ? std::nullopt
                   : std::optional<MapSplinePlacementReference>(spline->second);
    };
    std::unordered_map<std::string, std::optional<double>> splineCantWidths;
    const MapSplineCantWidthResolver splineCantWidth =
        [&](const MapSplinePlacement& spline) -> std::optional<double> {
        const auto cached = splineCantWidths.find(spline.assetPath);
        if (cached != splineCantWidths.end()) {
            return cached->second;
        }
        std::optional<double> halfWidth;
        try {
            const std::filesystem::path profilePath =
                resolveProfile(map, omsiRoot, spline.assetPath);
            if (!profilePath.empty()) {
                halfWidth = mapSplineProfileCantHalfWidth(loadMapSplineProfile(profilePath));
            }
        } catch (const std::exception&) {
            // Missing or malformed profiles use the same unbounded-cant fallback as rendering.
        }
        splineCantWidths.emplace(spline.assetPath, halfWidth);
        return halfWidth;
    };

    const auto terrainGridAt = [&](int tileX, int tileY) -> const TerrainGrid* {
        const std::uint64_t key = tileKey(tileX, tileY);
        auto terrain = terrainCache.find(key);
        if (terrain == terrainCache.end()) {
            const auto reference =
                std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& tile) {
                    return tile.x == tileX && tile.y == tileY && tile.hasTerrainFile;
                });
            if (reference == map.tiles.end()) {
                return nullptr;
            }
            try {
                terrain = terrainCache.emplace(key, loadTerrainGrid(reference->terrainPath)).first;
            } catch (const std::exception&) {
                return nullptr;
            }
        }
        return &terrain->second;
    };
    const auto alignPoseToTerrain = [&](MapSceneryPose& pose,
                                        bool requested) -> std::optional<bool> {
        const auto tile = terrainTileAt(map, pose.x, pose.y);
        if (!tile) {
            return std::nullopt;
        }
        if (!requested) {
            return true;
        }
        const auto [tileX, tileY] = *tile;
        const TerrainGrid* terrain = terrainGridAt(tileX, tileY);
        if (terrain == nullptr) {
            return false;
        }
        const auto normal = sampleMapTerrainNormal(
            *terrain, pose.x - static_cast<double>(tileX) * map.coordinates.tileSize,
            pose.y - static_cast<double>(tileY) * map.coordinates.tileSize,
            map.coordinates.tileSize);
        return normal && alignMapSceneryPoseToTerrainNormal(pose, *normal);
    };

    std::unordered_map<int, ResolvedPlacement> resolvedPlacements;
    std::unordered_set<int> resolvingPlacementIds;
    const bool surfaceHeightFallbackEnabled = mapSurfaceHeightFallbackEnabled();
    const auto resolvePlacement = [&](int objectId,
                                      const auto& self) -> std::optional<ResolvedPlacement> {
        if (ambiguousMapObjectIds.contains(objectId)) {
            return std::nullopt;
        }
        const auto cached = resolvedPlacements.find(objectId);
        if (cached != resolvedPlacements.end()) {
            return cached->second;
        }
        if (!resolvingPlacementIds.insert(objectId).second) {
            return std::nullopt;
        }
        struct ResolveGuard {
            std::unordered_set<int>& resolving;
            int objectId;
            ~ResolveGuard() {
                resolving.erase(objectId);
            }
        } guard{resolvingPlacementIds, objectId};

        const auto ordinary = ordinaryById.find(objectId);
        if (ordinary != ordinaryById.end()) {
            const OrdinaryReference& reference = ordinary->second;
            if (!reference.placement->transformValid) {
                return std::nullopt;
            }
            auto pose = placeMapSceneryObject(*reference.placement, reference.tileX,
                                              reference.tileY, map.coordinates);
            if (!pose) {
                return std::nullopt;
            }
            const ConfigCollision* metadata =
                collisionConfigForAsset(reference.placement->assetPath);
            const bool absoluteHeight = metadata != nullptr && metadata->absoluteHeight;
            const bool surface = metadata != nullptr && metadata->surface;
            const auto terrainHeight = sampleTerrainHeight(map, pose->x, pose->y, terrainCache);
            if (!terrainHeight) {
                return std::nullopt;
            }
            const bool surfaceHeightFallbackApplied = mapScenerySurfaceHeightFallbackApplies(
                pose->z, terrainHeight->height, absoluteHeight, surface,
                surfaceHeightFallbackEnabled);
            pose->z = mapSceneryWorldHeight(pose->z, terrainHeight->height, absoluteHeight, surface,
                                            surfaceHeightFallbackEnabled);
            const auto aligned = alignPoseToTerrain(*pose, reference.placement->splineTerrainAlign);
            if (!aligned) {
                return std::nullopt;
            }
            ResolvedPlacement resolved{reference.placement->assetPath, *pose,
                                       surfaceHeightFallbackApplied,
                                       (!absoluteHeight && !terrainHeight->available) || !*aligned};
            resolvedPlacements.emplace(objectId, resolved);
            return resolved;
        }

        const auto attached = attachedById.find(objectId);
        if (attached != attachedById.end()) {
            const AttachedReference& reference = attached->second;
            const MapAttachedObject& placement = *reference.placement;
            if (!placement.transformValid || placement.attachPointIndexValue < 0) {
                return std::nullopt;
            }
            const auto parent = self(placement.attachedToObjectId, self);
            if (!parent) {
                return std::nullopt;
            }
            ModelAttachmentPoint attachment;
            const ConfigCollision* parentMetadata = collisionConfigForAsset(parent->assetPath);
            if (parentMetadata != nullptr) {
                if (!parentMetadata->attachmentPoints.empty()) {
                    const auto attachmentIndex = mapSceneryAttachmentPointOffset(
                        placement.attachPointIndexValue, parentMetadata->attachmentPoints.size());
                    if (!attachmentIndex) {
                        return std::nullopt;
                    }
                    attachment = parentMetadata->attachmentPoints[*attachmentIndex];
                } else if (placement.attachPointIndexValue != 0) {
                    return std::nullopt;
                }
            } else if (placement.attachPointIndexValue != 0) {
                return std::nullopt;
            }
            MapSceneryPose pose =
                composeMapAttachedObjectPose(parent->pose, attachment.translation,
                                             attachment.rotationDegrees, placement.rotationDegrees);
            const auto aligned = alignPoseToTerrain(pose, placement.splineTerrainAlign);
            if (!aligned) {
                return std::nullopt;
            }
            ResolvedPlacement resolved{
                placement.assetPath, pose, parent->surfaceHeightFallbackApplied,
                parent->terrainPositionUncertain || !*aligned, parent->splineOffsetUncertain};
            resolvedPlacements.emplace(objectId, resolved);
            return resolved;
        }

        const auto splineAttachment = splineAttachmentsById.find(objectId);
        if (splineAttachment == splineAttachmentsById.end()) {
            return std::nullopt;
        }
        const SplineAttachmentReference& reference = splineAttachment->second;
        const auto parentPose = placeMapSplineAttachmentParent(
            *reference.attachment, reference.tile->splines, reference.tile->x, reference.tile->y,
            splineResolver, splineCantWidth, map.coordinates);
        if (!parentPose) {
            return std::nullopt;
        }
        MapSceneryPose pose = *parentPose;
        const auto aligned = alignPoseToTerrain(pose, reference.attachment->splineTerrainAlign);
        if (!aligned) {
            return std::nullopt;
        }
        const auto ownerIndex = static_cast<std::size_t>(reference.attachment->splineIndex);
        ResolvedPlacement resolved{reference.attachment->assetPath, pose, false, !*aligned,
                                   reference.tile->splines[ownerIndex].chainOffsetMalformed};
        resolvedPlacements.emplace(objectId, resolved);
        return resolved;
    };

    const auto recordUnresolvedCollision = [&](int id, int tileX, int tileY,
                                               const std::string& assetPath,
                                               const std::string& detail,
                                               bool ambiguousObjectId = false) {
        const ConfigCollision* config = collisionConfigForAsset(assetPath);
        if (config != nullptr && ((config->noCollision && !config->surface) || config->onlyEditor ||
                                  config->intentionallyEmpty)) {
            return;
        }
        ++index->unresolvedCollisionPlacements;
        if (ambiguousObjectId) {
            ++index->unresolvedAmbiguousPlacements;
        } else if (!index->firstOtherUnresolvedCollisionPlacement) {
            index->firstOtherUnresolvedCollisionPlacement =
                MapSceneryCollisionIssue{id, tileX, tileY, assetPath, detail};
        }
        auto [source, inserted] = index->unresolvedBySourceTile.try_emplace({tileX, tileY});
        if (inserted) {
            source->second.first = MapSceneryCollisionIssue{id, tileX, tileY, assetPath, detail};
        }
        ++source->second.count;
        if (!index->firstUnresolvedCollisionPlacement) {
            index->firstUnresolvedCollisionPlacement =
                MapSceneryCollisionIssue{id, tileX, tileY, assetPath, detail};
        }
    };
    std::vector<CollisionPlacement> placements;
    for (const CollisionTile& tile : mapContentTiles) {
        openbus::rendering::TraceScope tileTrace(
            "map_collision", "MapCollisionBuilder.resolveSceneryTilePlacements");
        for (const MapSceneryPlacement& placement : tile.sceneryObjects) {
            const auto resolved = resolvePlacement(placement.id, resolvePlacement);
            if (resolved) {
                if (resolved->splineOffsetUncertain) {
                    recordUnresolvedCollision(placement.id, tile.x, tile.y, placement.assetPath,
                                              "parent spline texture offset is malformed");
                }
                placements.push_back({placement.id, tile.x, tile.y, resolved->assetPath,
                                      resolved->pose, resolved->surfaceHeightFallbackApplied,
                                      resolved->terrainPositionUncertain});
            } else {
                const bool ambiguous = ambiguousMapObjectIds.contains(placement.id);
                recordUnresolvedCollision(placement.id, tile.x, tile.y, placement.assetPath,
                                          ambiguous ? "scenery object ID is ambiguous"
                                                    : "scenery placement could not be resolved",
                                          ambiguous);
            }
        }
        for (const MapAttachedObject& placement : tile.attachedObjects) {
            const auto resolved = resolvePlacement(placement.id, resolvePlacement);
            if (resolved) {
                if (resolved->splineOffsetUncertain) {
                    recordUnresolvedCollision(placement.id, tile.x, tile.y, placement.assetPath,
                                              "parent spline texture offset is malformed");
                }
                placements.push_back({placement.id, tile.x, tile.y, resolved->assetPath,
                                      resolved->pose, resolved->surfaceHeightFallbackApplied,
                                      resolved->terrainPositionUncertain});
            } else {
                const bool ambiguous = ambiguousMapObjectIds.contains(placement.id);
                recordUnresolvedCollision(placement.id, tile.x, tile.y, placement.assetPath,
                                          ambiguous ? "attached scenery object ID is ambiguous"
                                                    : "attached scenery placement could not be "
                                                      "resolved",
                                          ambiguous);
            }
        }
        for (const MapSplineAttachment& attachment : tile.splineAttachments) {
            if (!attachment.transformValid) {
                recordUnresolvedCollision(attachment.id, tile.x, tile.y, attachment.assetPath,
                                          "spline attachment transform is invalid");
                continue;
            }
            if (attachment.splineIndex < 0 ||
                static_cast<std::size_t>(attachment.splineIndex) >= tile.splines.size() ||
                !tile.splines[static_cast<std::size_t>(attachment.splineIndex)].geometryValid ||
                tile.splines[static_cast<std::size_t>(attachment.splineIndex)].length <= 0.0) {
                recordUnresolvedCollision(attachment.id, tile.x, tile.y, attachment.assetPath,
                                          "spline attachment has no valid source spline");
                continue;
            }
            bool incompleteChain = false;
            bool hasRequestedRows = false;
            const std::vector<MapSceneryPose> poses = placeMapSplineAttachment(
                attachment, tile.splines, tile.x, tile.y, splineResolver, splineCantWidth,
                map.coordinates, &incompleteChain, &hasRequestedRows);
            std::string placementIssue;
            if (hasRequestedRows && tile.splines[static_cast<std::size_t>(attachment.splineIndex)]
                                        .chainOffsetMalformed) {
                placementIssue = "parent spline texture offset is malformed";
            }
            if (incompleteChain) {
                if (!placementIssue.empty()) {
                    placementIssue += "; ";
                }
                placementIssue += "spline attachment chain is incomplete";
            } else if (poses.empty() && hasRequestedRows) {
                if (!placementIssue.empty()) {
                    placementIssue += "; ";
                }
                placementIssue += "spline attachment produced no placements";
            }
            if (!placementIssue.empty()) {
                recordUnresolvedCollision(attachment.id, tile.x, tile.y, attachment.assetPath,
                                          placementIssue);
            }
            for (MapSceneryPose pose : poses) {
                const auto aligned = alignPoseToTerrain(pose, attachment.splineTerrainAlign);
                if (!aligned) {
                    recordUnresolvedCollision(attachment.id, tile.x, tile.y, attachment.assetPath,
                                              "spline attachment position exceeds tile range");
                    continue;
                }
                placements.push_back(
                    {attachment.id, tile.x, tile.y, attachment.assetPath, pose, false, !*aligned});
            }
        }
    }

    for (const CollisionPlacement& placement : placements) {
        const auto addPositioningIssue = [&](const std::string& detail) {
            if (options.collectPositioningGeometry) {
                index->positioningIssues.push_back({placement.mapObjectId, placement.sourceTileX,
                                                    placement.sourceTileY, placement.assetPath,
                                                    detail});
            }
        };
        const ConfigCollision* config = collisionConfigForAsset(placement.assetPath);
        if (config == nullptr) {
            addPositioningIssue("scenery-object configuration was not found");
            recordUnresolvedCollision(placement.mapObjectId, placement.sourceTileX,
                                      placement.sourceTileY, placement.assetPath,
                                      "scenery-object configuration was not found");
            continue;
        }
        const ConfigCollision& collision = *config;
        const auto unresolvedDetail = [&](bool includeBoundingBox, bool includeModel,
                                          const char* fallback) -> std::string {
            if (!collision.unresolvedSource.empty()) {
                return collision.unresolvedSource;
            }
            if (includeBoundingBox && !collision.unresolvedBoundingBox.empty()) {
                return collision.unresolvedBoundingBox;
            }
            if (includeModel && !collision.unresolvedModelGeometry.empty()) {
                return collision.unresolvedModelGeometry;
            }
            return fallback;
        };
        if ((collision.noCollision && !collision.surface) || collision.onlyEditor ||
            collision.intentionallyEmpty ||
            (collision.paths.empty() && collision.modelGeometryPaths.empty() &&
             !collision.boundingBoxMesh)) {
            if (!(collision.noCollision && !collision.surface) && !collision.onlyEditor) {
                recordUnresolvedCollision(
                    placement.mapObjectId, placement.sourceTileX, placement.sourceTileY,
                    placement.assetPath,
                    unresolvedDetail(true, true, "no supported collision geometry was resolved"));
            }
            if (collision.surface && !collision.onlyEditor) {
                addPositioningIssue("surface placement has no supported model geometry");
            }
            continue;
        }

        if (placement.terrainPositionUncertain) {
            ++index->terrainPositionUncertainPlacements;
            if (!index->firstTerrainPositionUncertainty) {
                index->firstTerrainPositionUncertainty = MapSceneryCollisionIssue{
                    placement.mapObjectId, placement.sourceTileX, placement.sourceTileY,
                    placement.assetPath, "required terrain height or normal was unavailable"};
            }
        }
        MapSceneryCollisionObject object;
        object.mapObjectId = placement.mapObjectId;
        object.sourceTileX = placement.sourceTileX;
        object.sourceTileY = placement.sourceTileY;
        object.assetPath = placement.assetPath;
        object.pose = placement.pose;
        object.surface = collision.surface;
        object.absoluteHeight = collision.absoluteHeight;
        object.surfaceHeightFallbackApplied = placement.surfaceHeightFallbackApplied;
        object.terrainHoleDirectivePresent = collision.terrainHoleDirectivePresent;
        object.poleCrash = collision.poleCrash;
        object.worldZ = placement.pose.z;
        object.minX = object.minY = std::numeric_limits<double>::max();
        object.maxX = object.maxY = std::numeric_limits<double>::lowest();
        object.localBounds = {
            std::numeric_limits<double>::max(),    std::numeric_limits<double>::max(),
            std::numeric_limits<double>::max(),    std::numeric_limits<double>::lowest(),
            std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
        bool invalidWorldBounds = false;
        const auto addMesh = [&](const std::shared_ptr<openbus::rendering::ParsedObj>& parsed,
                                 const std::array<double, 6>& localBounds) {
            object.meshes.push_back(parsed);
            object.localBounds[0] = std::min(object.localBounds[0], localBounds[0]);
            object.localBounds[1] = std::min(object.localBounds[1], localBounds[1]);
            object.localBounds[2] = std::min(object.localBounds[2], localBounds[2]);
            object.localBounds[3] = std::max(object.localBounds[3], localBounds[3]);
            object.localBounds[4] = std::max(object.localBounds[4], localBounds[4]);
            object.localBounds[5] = std::max(object.localBounds[5], localBounds[5]);
            invalidWorldBounds =
                !expandSceneryCollisionObjectBounds(object, localBounds) || invalidWorldBounds;
        };
        bool failedCollisionMesh = false;
        const auto addMeshesFromPaths = [&](const std::vector<std::filesystem::path>& paths) {
            for (const std::filesystem::path& meshPath : paths) {
                const std::string meshKey = meshPath.lexically_normal().generic_string();
                auto mesh = meshCache.find(meshKey);
                if (mesh == meshCache.end()) {
                    try {
                        openbus::rendering::TraceScope parseMeshTrace(
                            "map_collision", "MapCollisionBuilder.parseSceneryCollisionMesh");
                        mesh =
                            meshCache.emplace(meshKey, parseSceneryCollisionMesh(meshPath)).first;
                    } catch (const std::exception&) {
                        mesh = meshCache.emplace(meshKey, nullptr).first;
                    }
                }
                if (!mesh->second || !hasUsableCollisionTriangles(*mesh->second)) {
                    failedCollisionMesh = true;
                    continue;
                }
                const auto [complete, inserted] = meshCompleteCache.try_emplace(meshKey, false);
                if (inserted) {
                    complete->second =
                        std::all_of(mesh->second->triangles.begin(), mesh->second->triangles.end(),
                                    [&](const auto& triangle) {
                                        return openbus::assets::isUsableCollisionTriangle(
                                            *mesh->second, triangle);
                                    });
                }
                if (!complete->second) {
                    failedCollisionMesh = true;
                }
                auto bounds = meshLocalBoundsCache.find(meshKey);
                if (bounds == meshLocalBoundsCache.end()) {
                    bounds = meshLocalBoundsCache.emplace(meshKey, parsedMeshBounds(*mesh->second))
                                 .first;
                }
                addMesh(mesh->second, bounds->second);
            }
        };
        const auto addModelMeshesForPositioning = [&] {
            if (!options.collectPositioningGeometry || !collision.surface) {
                return;
            }
            for (const std::filesystem::path& meshPath : collision.modelGeometryPaths) {
                const std::string meshKey = meshPath.lexically_normal().generic_string();
                auto mesh = meshCache.find(meshKey);
                if (mesh == meshCache.end()) {
                    try {
                        mesh =
                            meshCache.emplace(meshKey, parseSceneryCollisionMesh(meshPath)).first;
                    } catch (const std::exception&) {
                        mesh = meshCache.emplace(meshKey, nullptr).first;
                    }
                }
                if (mesh->second && !mesh->second->positions.empty()) {
                    object.modelMeshes.push_back(mesh->second);
                }
            }
        };
        addModelMeshesForPositioning();
        addMeshesFromPaths(collision.paths);
        const bool usedBoundingBoxFallback = object.meshes.empty();
        bool usedModelGeometry = false;
        if (object.meshes.empty()) {
            if (collision.boundingBoxMesh) {
                addMesh(collision.boundingBoxMesh, parsedMeshBounds(*collision.boundingBoxMesh));
            } else {
                usedModelGeometry = true;
                addMeshesFromPaths(collision.modelGeometryPaths);
            }
        }
        if (object.meshes.empty()) {
            if (collision.surface) {
                addPositioningIssue("surface geometry could not be decoded");
            }
        }
        if (failedCollisionMesh || invalidWorldBounds || object.meshes.empty() ||
            !collision.unresolvedSource.empty() ||
            (usedBoundingBoxFallback && !collision.unresolvedBoundingBox.empty()) ||
            (usedModelGeometry && !collision.unresolvedModelGeometry.empty())) {
            recordUnresolvedCollision(
                placement.mapObjectId, placement.sourceTileX, placement.sourceTileY,
                placement.assetPath,
                unresolvedDetail(usedBoundingBoxFallback, usedModelGeometry,
                                 "collision geometry could not be decoded completely"));
        }
        if (object.meshes.empty() || invalidWorldBounds) {
            continue;
        }
        const std::size_t objectIndex = index->objects.size();
        index->objects.push_back(std::move(object));
        const MapSceneryCollisionObject& stored = index->objects.back();
        const double minTileX = std::floor(stored.minX / map.coordinates.tileSize);
        const double minTileY = std::floor(stored.minY / map.coordinates.tileSize);
        const double maxTileX = std::floor(stored.maxX / map.coordinates.tileSize);
        const double maxTileY = std::floor(stored.maxY / map.coordinates.tileSize);
        if (mapTileKeys.empty() || maxTileX < minMapX || minTileX > maxMapX || maxTileY < minMapY ||
            minTileY > maxMapY) {
            continue;
        }
        const int startX = static_cast<int>(std::max(minTileX, static_cast<double>(minMapX)));
        const int startY = static_cast<int>(std::max(minTileY, static_cast<double>(minMapY)));
        const int endX = static_cast<int>(std::min(maxTileX, static_cast<double>(maxMapX)));
        const int endY = static_cast<int>(std::min(maxTileY, static_cast<double>(maxMapY)));
        const auto width = static_cast<std::uint64_t>(static_cast<std::int64_t>(endX) - startX) + 1;
        const auto height =
            static_cast<std::uint64_t>(static_cast<std::int64_t>(endY) - startY) + 1;
        if (width > mapTileKeys.size() / height) {
            for (const MapTileReference& tile : map.tiles) {
                if (tile.x >= startX && tile.x <= endX && tile.y >= startY && tile.y <= endY) {
                    auto& objects = index->objectsByTile[tileKey(tile.x, tile.y)];
                    if (objects.empty() || objects.back() != objectIndex) {
                        objects.push_back(objectIndex);
                    }
                }
            }
        } else {
            for (std::int64_t tileY = startY; tileY <= endY; ++tileY) {
                for (std::int64_t tileX = startX; tileX <= endX; ++tileX) {
                    const std::uint64_t key =
                        tileKey(static_cast<int>(tileX), static_cast<int>(tileY));
                    if (mapTileKeys.contains(key)) {
                        index->objectsByTile[key].push_back(objectIndex);
                    }
                }
            }
        }
    }
    return index;
}

static MapRoadCollisionResult buildMapRoadCollisionImpl(const MapDefinition& map,
                                                        const std::filesystem::path& omsiRoot,
                                                        const MapTileReference* selectedTile,
                                                        const MapRoadConnectionIndex& connections,
                                                        const MapSceneryCollisionIndex* scenery,
                                                        RoadVertexBudget* budget = nullptr) {
    openbus::rendering::TraceScope trace(
        "map_collision", selectedTile == nullptr
                             ? "MapCollisionBuilder.buildAllRoadCollision"
                             : "MapCollisionBuilder.buildSelectedTileRoadCollision");
    MapRoadCollisionResult result;
    result.connectionInputIssues = connections.inputIssueCount();
    result.firstConnectionInputIssue = connections.firstInputIssue();
    result.unresolvedConnections = connections.unresolvedConnectionCount();
    result.connectionIndexFinalized = connections.finalized();
    std::unordered_map<std::string, MapSplineProfile> profiles;
    std::unordered_set<std::string> failedProfiles;
    std::unordered_set<std::string> profilesWithInputIssues;
    std::unordered_set<std::string> profilesWithUnsupportedDirectives;
    std::unordered_map<std::string, std::optional<std::filesystem::path>> surfaceMapPaths;
    std::unordered_map<std::string, std::optional<openbus::rendering::Image>> surfaceMaps;
    std::unordered_map<std::string, std::optional<CollisionSurface>> roadSurfaces;

    for (const MapTileReference& tileReference : map.tiles) {
        if (selectedTile != nullptr &&
            (tileReference.x != selectedTile->x || tileReference.y != selectedTile->y)) {
            continue;
        }
        ++result.tilesVisited;
        const MapTileData tile = loadMapTile(tileReference);
        result.unsupportedTileSections += tile.unsupportedSections.size();
        if (result.firstUnsupportedTileSection.empty() && !tile.unsupportedSections.empty()) {
            const auto& section = tile.unsupportedSections.front();
            result.firstUnsupportedTileSection = openbus::pathToUtf8(section.sourcePath) + ":" +
                                                 std::to_string(section.sectionLine) + " [" +
                                                 section.keyword + "]";
        }
        result.tileInputDiagnostics += tile.diagnostics.entries.size();
        if (result.firstTileInputDiagnostic.empty() && !tile.diagnostics.entries.empty()) {
            const auto& diagnostic = tile.diagnostics.entries.front();
            result.firstTileInputDiagnostic = diagnostic.sourcePath + ":" +
                                              std::to_string(diagnostic.line) + " [" +
                                              diagnostic.keyword + "] " + diagnostic.message;
        }
        StaticCollisionMesh tileMesh;

        for (const MapSplinePlacement& spline : tile.splines) {
            if (spline.chainOffsetMalformed) {
                ++result.malformedSplineChainOffsets;
            }
            if (!spline.geometryValid) {
                ++result.skippedSplines;
                continue;
            }
            const std::filesystem::path profilePath =
                resolveProfile(map, omsiRoot, spline.assetPath);
            if (profilePath.empty()) {
                ++result.skippedProfiles;
                continue;
            }
            const std::string profileKey = profilePath.lexically_normal().generic_string();
            if (failedProfiles.contains(profileKey)) {
                ++result.skippedProfiles;
                continue;
            }
            auto profileIt = profiles.find(profileKey);
            if (profileIt == profiles.end()) {
                try {
                    profileIt =
                        profiles.emplace(profileKey, loadMapSplineProfile(profilePath)).first;
                } catch (const std::exception&) {
                    failedProfiles.insert(profileKey);
                    ++result.skippedProfiles;
                    continue;
                }
            }
            const MapSplineProfile& profile = profileIt->second;
            if (!profile.unsupportedDirectives.empty() &&
                profilesWithUnsupportedDirectives.insert(profileKey).second) {
                ++result.profilesWithUnsupportedDirectives;
                if (result.firstUnsupportedProfileDirective.empty()) {
                    const auto& directive = profile.unsupportedDirectives.front();
                    result.firstUnsupportedProfileDirective = openbus::pathToUtf8(profilePath) +
                                                              ":" + std::to_string(directive.line) +
                                                              " [" + directive.keyword + "]";
                }
            }
            if (profile.collisionInputIssueCount != 0 &&
                profilesWithInputIssues.insert(profileKey).second) {
                ++result.profilesWithCollisionInputIssues;
                if (result.firstProfileCollisionInputIssue.empty()) {
                    const auto& issue = *profile.firstCollisionInputIssue;
                    result.firstProfileCollisionInputIssue = openbus::pathToUtf8(profilePath) +
                                                             ":" + std::to_string(issue.line) +
                                                             " [" + issue.directive + "]";
                }
            }
            if (profile.editorOnly || profile.noCollision) {
                continue;
            }

            const double startX =
                static_cast<double>(tileReference.x) * map.coordinates.tileSize + spline.localX;
            const double startY =
                static_cast<double>(tileReference.y) * map.coordinates.tileSize + spline.localY;
            const std::vector<MapSplineSample> centerline = tessellateMapSpline(
                startX, startY, spline.rotationDegrees, spline.length, spline.radius);
            if (centerline.size() < 2) {
                ++result.skippedSplines;
                continue;
            }
            const std::optional<double> cantHalfWidth = mapSplineProfileCantHalfWidth(profile);
            for (const MapSplineProfileSection& section : profile.sections) {
                // The renderer only submits strips with a valid texture reference. Missing image
                // files still render untextured, so they do not remove collision geometry.
                if (section.points.size() < 2 || section.textureIndex < 0 ||
                    static_cast<std::size_t>(section.textureIndex) >= profile.textures.size()) {
                    continue;
                }
                if (section.points.size() > MAX_VERTICES_PER_TILE / centerline.size()) {
                    throw std::length_error("Road collision section exceeds vertex limit for " +
                                            spline.assetPath);
                }
                if (budget != nullptr) {
                    budget->consume(section.points.size() * centerline.size());
                }
                MapRoadSectionGeometry sectionGeometry;
                try {
                    sectionGeometry = buildMapRoadSectionGeometry(
                        spline, centerline, section,
                        connections.joinsFor(spline, tileReference.x, tileReference.y),
                        cantHalfWidth, map.coordinates.tile(tileReference.x, tileReference.y));
                } catch (const std::exception&) {
                    ++result.skippedSplines;
                    continue;
                }
                const std::string& texturePath =
                    profile.textures[static_cast<std::size_t>(section.textureIndex)];
                bool surfaceHeightMapApplied = false;
                const std::string surfaceRequestKey = profileKey + '\0' + texturePath;
                auto roadSurface = roadSurfaces.find(surfaceRequestKey);
                if (roadSurface == roadSurfaces.end()) {
                    roadSurface =
                        roadSurfaces
                            .emplace(surfaceRequestKey,
                                     loadRoadSurface(map, omsiRoot, profilePath, texturePath))
                            .first;
                }
                auto surfacePath = surfaceMapPaths.find(surfaceRequestKey);
                if (surfacePath == surfaceMapPaths.end()) {
                    std::filesystem::path resolved = resolveRoadSurfaceHeightMap(
                        map.rootPath, omsiRoot, profilePath, texturePath);
                    surfacePath =
                        surfaceMapPaths
                            .emplace(surfaceRequestKey, resolved.empty()
                                                            ? std::nullopt
                                                            : std::optional<std::filesystem::path>(
                                                                  std::move(resolved)))
                            .first;
                }
                if (surfacePath->second.has_value()) {
                    const std::string surfaceKey =
                        surfacePath->second->lexically_normal().generic_string();
                    auto surface = surfaceMaps.find(surfaceKey);
                    if (surface == surfaceMaps.end()) {
                        openbus::rendering::Image image;
                        if (openbus::rendering::TextureLoader::readImage(*surfacePath->second,
                                                                         image)) {
                            surface = surfaceMaps.emplace(surfaceKey, std::move(image)).first;
                        } else {
                            gameLog.Warning("Map road surface height map could not be decoded: " +
                                            surfacePath->second->string());
                            surface = surfaceMaps.emplace(surfaceKey, std::nullopt).first;
                        }
                    }
                    if (surface->second.has_value()) {
                        surfaceHeightMapApplied = applySurfaceHeightMap(
                            sectionGeometry, centerline.size(), section.points.size(),
                            spline.mirrored, *surface->second, budget);
                        if (!surfaceHeightMapApplied) {
                            gameLog.Warning("Map road surface height map could not be applied "
                                            "(invalid input or collision vertex limit): " +
                                            surfacePath->second->string());
                        }
                    }
                    if (!surfaceHeightMapApplied) {
                        ++result.failedSurfaceHeightMaps;
                    }
                }
                if (sectionGeometry.vertices.empty() || sectionGeometry.indices.empty()) {
                    continue;
                }
                if (sectionGeometry.vertices.size() > MAX_VERTICES_PER_TILE) {
                    throw std::length_error("Road collision section exceeds vertex limit for " +
                                            spline.assetPath);
                }
                if (sectionGeometry.vertices.size() >
                    MAX_VERTICES_PER_TILE - tileMesh.vertices.size() / 3) {
                    flushTileCollisionMesh(tileMesh, result);
                }
                const std::size_t currentVertexCount = tileMesh.vertices.size() / 3;
                const int baseVertex = static_cast<int>(currentVertexCount);
                for (const MapRoadVertex& vertex : sectionGeometry.vertices) {
                    tileMesh.vertices.insert(tileMesh.vertices.end(),
                                             {vertex.x, vertex.y, vertex.z});
                }
                // The renderer's road-strip winding is clockwise from above. ODE trimesh
                // contacts need the opposite orientation so surface normals point upward.
                for (std::size_t index = 0; index < sectionGeometry.indices.size(); index += 3) {
                    const std::array<int, 3> triangle = {
                        baseVertex + sectionGeometry.indices[index],
                        baseVertex + sectionGeometry.indices[index + 2],
                        baseVertex + sectionGeometry.indices[index + 1]};
                    tileMesh.indices.insert(tileMesh.indices.end(), triangle.begin(),
                                            triangle.end());
                    if (roadSurface->second || !tileMesh.triangleSurfaces.empty()) {
                        tileMesh.triangleSurfaces.resize(tileMesh.indices.size() / 3 - 1);
                        tileMesh.triangleSurfaces.push_back(roadSurface->second);
                    }
                    if (surfaceHeightMapApplied) {
                        tileMesh.surfaceHeightMapIndices.insert(
                            tileMesh.surfaceHeightMapIndices.end(), triangle.begin(),
                            triangle.end());
                    }
                }
                ++result.splineSectionsAdded;
            }
        }

        if (scenery != nullptr) {
            appendSceneryCollisionForTile(tileMesh, *scenery, tileReference.x, tileReference.y,
                                          result, map);
        }
        flushTileCollisionMesh(tileMesh, result);
    }
    return result;
}

MapRoadCollisionResult buildMapRoadCollision(const MapDefinition& map,
                                             const std::filesystem::path& omsiRoot) {
    const std::shared_ptr<const MapSceneryCollisionIndex> scenery =
        buildMapSceneryCollisionIndex(map, omsiRoot);
    const auto connections = loadMapRoadConnections(map, omsiRoot);
    return buildMapRoadCollisionImpl(map, omsiRoot, nullptr, connections, scenery.get());
}

MapRoadCollisionResult buildMapRoadCollisionTile(const MapDefinition& map,
                                                 const std::filesystem::path& omsiRoot, int tileX,
                                                 int tileY,
                                                 const MapRoadConnectionIndex* connections,
                                                 const MapSceneryCollisionIndex* scenery) {
    openbus::rendering::TraceScope trace("map_collision",
                                         "MapCollisionBuilder.buildMapRoadCollisionTile");
    const auto tile = std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& reference) {
        return reference.x == tileX && reference.y == tileY;
    });
    if (tile == map.tiles.end()) {
        return {};
    }
    const auto ownedScenery = scenery == nullptr
                                  ? buildMapSceneryCollisionIndex(map, omsiRoot)
                                  : std::shared_ptr<const MapSceneryCollisionIndex>{};
    const auto ownedConnections =
        connections == nullptr
            ? std::optional<MapRoadConnectionIndex>(loadMapRoadConnections(map, omsiRoot))
            : std::nullopt;
    return buildMapRoadCollisionImpl(map, omsiRoot, &*tile,
                                     connections == nullptr ? *ownedConnections : *connections,
                                     scenery == nullptr ? ownedScenery.get() : scenery);
}

MapRoadCollisionResult buildMapSplineCollisionTile(const MapDefinition& map,
                                                   const std::filesystem::path& omsiRoot, int tileX,
                                                   int tileY,
                                                   const MapRoadConnectionIndex* connections,
                                                   std::size_t maxGeneratedVertices) {
    const auto tile = std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& reference) {
        return reference.x == tileX && reference.y == tileY;
    });
    if (tile == map.tiles.end()) {
        return {};
    }
    const auto ownedConnections =
        connections == nullptr
            ? std::optional<MapRoadConnectionIndex>(loadMapRoadConnections(map, omsiRoot))
            : std::nullopt;
    RoadVertexBudget budget{maxGeneratedVertices, openbus::pathToUtf8(tile->textPath)};
    auto result = buildMapRoadCollisionImpl(
        map, omsiRoot, &*tile, connections == nullptr ? *ownedConnections : *connections, nullptr,
        &budget);
    result.splineSourceTile = std::pair{tileX, tileY};
    return result;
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

MapRoadConnectionIndex loadMapRoadConnections(const MapDefinition& map,
                                              const std::filesystem::path& omsiRoot) {
    openbus::rendering::TraceScope trace("map_collision",
                                         "MapCollisionBuilder.loadMapRoadConnections");
    MapRoadConnectionIndex connections(map.coordinates);
    std::unordered_map<std::string, std::optional<double>> cantHalfWidths;
    for (const auto& reference : map.tiles) {
        try {
            const auto tile = loadMapTile(reference);
            if (!tile.diagnostics.entries.empty()) {
                const auto& diagnostic = tile.diagnostics.entries.front();
                connections.recordInputIssue("Tile input diagnostic: " + diagnostic.sourcePath +
                                             ":" + std::to_string(diagnostic.line) + " [" +
                                             diagnostic.keyword + "] " + diagnostic.message);
            }
            for (const auto& spline : tile.splines) {
                const std::string assetKey =
                    normalizedAssetPath(spline.assetPath).lexically_normal().generic_string();
                const auto [width, inserted] = cantHalfWidths.try_emplace(assetKey, std::nullopt);
                if (inserted) {
                    // Cache unavailable widths too: a bad asset must not be reparsed for
                    // every placement, nor prevent later splines in this tile registering.
                    try {
                        const auto profilePath = resolveProfile(map, omsiRoot, spline.assetPath);
                        if (!profilePath.empty()) {
                            const auto profile = loadMapSplineProfile(profilePath);
                            width->second = mapSplineProfileCantHalfWidth(profile);
                            if (profile.collisionInputIssueCount != 0 ||
                                !profile.unsupportedDirectives.empty()) {
                                connections.recordInputIssue("Unverified spline profile: " +
                                                             openbus::pathToUtf8(profilePath));
                            }
                        } else {
                            connections.recordInputIssue("Spline profile not found: " +
                                                         spline.assetPath);
                        }
                    } catch (const std::exception& error) {
                        connections.recordInputIssue("Spline profile " + spline.assetPath + ": " +
                                                     error.what());
                        // Missing/malformed profiles retain legacy unbounded cant metadata.
                    }
                }
                connections.addSpline(spline, reference.x, reference.y, width->second);
            }
        } catch (const std::exception& error) {
            connections.recordInputIssue("Tile " + openbus::pathToUtf8(reference.textPath) + ": " +
                                         error.what());
            // An unrelated missing/malformed tile must not prevent a selected tile loading.
            // Its own collision build remains strict and reports the original parse failure.
        }
    }
    connections.finalize();
    return connections;
}

} // namespace openbus::map
