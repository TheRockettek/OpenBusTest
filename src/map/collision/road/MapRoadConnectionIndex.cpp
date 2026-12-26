#include "map/collision/MapCollisionBuilder.h"

#include "core/AssetPath.h"
#include "core/PerfTrace.h"
#include "map/geometry/MapSplineProfile.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace openbus::map {
namespace {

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

} // namespace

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
