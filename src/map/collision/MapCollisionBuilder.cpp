#include "map/collision/MapCollisionBuilder.h"
#include "map/collision/MapCollisionBuilderInternal.h"

#include "core/AssetPath.h"
#include "map/geometry/MapRoadGeometry.h"
#include "map/geometry/MapSplineGeometry.h"
#include "map/geometry/MapSplineProfile.h"
#include "assets/TextureLoader.h"
#include "config/TextureSurfaceConfigLoader.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"

#include <algorithm>
#include <array>
#include <cmath>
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

void flushTileCollisionMesh(StaticCollisionMesh& tileMesh, MapRoadCollisionResult& result) {
    if (!tileMesh.indices.empty()) {
        if (!tileMesh.triangleSurfaces.empty()) {
            tileMesh.triangleSurfaces.resize(tileMesh.indices.size() / 3);
        }
        result.meshes.push_back(std::move(tileMesh));
    }
    tileMesh = {};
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

} // namespace openbus::map
