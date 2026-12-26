#include "MapModelPositioningValidation.h"

#include "core/AssetPath.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "map/collision/MapCollisionBuilder.h"
#include "map/MapConfigLoader.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

struct Options {
    std::filesystem::path omsiRoot;
    std::optional<std::filesystem::path> mapDirectory;
    double terrainToleranceMeters = 0.5;
};

void setDefaultEnvironment(const char* name, const char* value) {
    if (!openbus::environmentValue(name).empty()) {
        return;
    }
#ifdef _WIN32
    if (_putenv_s(name, value) != 0) {
#else
    if (setenv(name, value, 1) != 0) {
#endif
        throw std::runtime_error(std::string("Could not configure ") + name);
    }
}

double parseTolerance(const std::string& value) {
    std::size_t parsed = 0;
    const double tolerance = std::stod(value, &parsed);
    if (parsed != value.size() || !std::isfinite(tolerance) || tolerance < 0.0) {
        throw std::invalid_argument("Terrain tolerance must be a finite non-negative number");
    }
    return tolerance;
}

Options parseOptions(int argc, char** argv) {
    if (argc < 2) {
        throw std::invalid_argument(
            "Usage: OpenBusMapModelPositionCheck <OMSI-root> [--map <map-directory>] "
            "[--terrain-tolerance <meters>]");
    }
    Options options;
    options.omsiRoot = openbus::pathFromUtf8(argv[1]);
    for (int index = 2; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--map" && index + 1 < argc && !options.mapDirectory) {
            options.mapDirectory = openbus::pathFromUtf8(argv[++index]);
        } else if (argument == "--terrain-tolerance" && index + 1 < argc) {
            options.terrainToleranceMeters = parseTolerance(argv[++index]);
        } else {
            throw std::invalid_argument("Unexpected or incomplete argument: " + argument);
        }
    }
    if (!std::filesystem::is_directory(options.omsiRoot)) {
        throw std::invalid_argument("OMSI root is not a directory: " +
                                    openbus::pathToUtf8(options.omsiRoot));
    }
    if (options.mapDirectory && !std::filesystem::is_directory(*options.mapDirectory)) {
        throw std::invalid_argument("Map directory is not a directory: " +
                                    openbus::pathToUtf8(*options.mapDirectory));
    }
    return options;
}

std::uint64_t tileKey(int x, int y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32U) |
           static_cast<std::uint32_t>(y);
}

using MapReportCounts = std::map<std::string, std::size_t>;

bool checkMap(const std::filesystem::path& mapDirectory, const Options& options) {
    std::cout << "Map: " << openbus::pathToUtf8(mapDirectory.filename()) << '\n';
    const openbus::map::MapDefinition map = openbus::map::loadMapDefinition(mapDirectory);
    if (map.tiles.empty()) {
        std::cout << "  INCOMPLETE: map definition contains no tiles\n";
        return false;
    }

    const auto index = openbus::map::buildMapSceneryCollisionIndex(
        map, options.omsiRoot,
        {.collectPositioningGeometry = true, .collectSplineHeightSamples = true});
    const openbus::tools::SplineHeightIndex splineIndex(index->splineHeightSamples);
    for (const openbus::map::MapSceneryTileLoadFailure& failure : index->tileLoadFailures) {
        std::cout << "  TILE_LOAD_FAILURE tile=(" << failure.tileX << ',' << failure.tileY
                  << "): " << failure.detail << '\n';
    }
    for (const openbus::map::MapSceneryPositioningIssue& issue : index->positioningIssues) {
        std::cout << "  POSITIONING_INPUT_MISSING tile=(" << issue.sourceTileX << ','
                  << issue.sourceTileY << ") object=" << issue.mapObjectId
                  << " asset=" << issue.assetPath << ": " << issue.detail << '\n';
    }
    std::unordered_map<std::uint64_t, const openbus::map::MapTileReference*> tilesByCoordinate;
    for (const openbus::map::MapTileReference& tile : map.tiles) {
        tilesByCoordinate.try_emplace(tileKey(tile.x, tile.y), &tile);
    }
    std::unordered_map<std::uint64_t, std::optional<openbus::map::TerrainGrid>> terrainCache;
    std::size_t terrainReadFailures = 0;
    const auto sampleTerrain = [&](double worldX, double worldY) -> std::optional<double> {
        const int tileX = static_cast<int>(std::floor(worldX / map.coordinates.tileSize));
        const int tileY = static_cast<int>(std::floor(worldY / map.coordinates.tileSize));
        const std::uint64_t key = tileKey(tileX, tileY);
        auto terrain = terrainCache.find(key);
        if (terrain == terrainCache.end()) {
            const auto tile = tilesByCoordinate.find(key);
            if (tile == tilesByCoordinate.end() || !tile->second->hasTerrainFile) {
                terrain = terrainCache.emplace(key, std::nullopt).first;
            } else {
                try {
                    terrain =
                        terrainCache
                            .emplace(key, openbus::map::loadTerrainGrid(tile->second->terrainPath))
                            .first;
                } catch (const std::exception&) {
                    ++terrainReadFailures;
                    terrain = terrainCache.emplace(key, std::nullopt).first;
                }
            }
        }
        if (!terrain->second) {
            return std::nullopt;
        }
        const double localX = worldX - static_cast<double>(tileX) * map.coordinates.tileSize;
        const double localY = worldY - static_cast<double>(tileY) * map.coordinates.tileSize;
        return openbus::map::sampleMapTerrainHeight(*terrain->second, localX, localY,
                                                    map.coordinates.tileSize);
    };

    MapReportCounts counts;
    std::size_t checkedSurfacePlacements = 0;
    std::size_t sampledVertices = 0;
    std::size_t missingTerrainSamples = 0;
    for (const openbus::map::MapSceneryCollisionObject& object : index->objects) {
        if (!object.surface) {
            continue;
        }
        ++checkedSurfacePlacements;
        const bool visualGeometryAvailable = !object.modelMeshes.empty();
        const auto& geometry = visualGeometryAvailable ? object.modelMeshes : object.meshes;
        const openbus::tools::TerrainClearance clearance =
            openbus::tools::measureTerrainClearance(geometry, object.pose, sampleTerrain);
        const openbus::tools::SplineAlignment splineAlignment =
            splineIndex.measure(geometry, object.pose, 12.0, 1.0);
        if (visualGeometryAvailable) {
            sampledVertices += clearance.sampledVertices;
            missingTerrainSamples += clearance.missingTerrainSamples;
        }
        const auto status = openbus::tools::assessSurfacePosition(
            clearance, splineAlignment, options.terrainToleranceMeters,
            object.terrainHoleDirectivePresent, visualGeometryAvailable);
        ++counts[openbus::tools::surfacePositionStatusName(status)];

        if (status != openbus::tools::SurfacePositionStatus::Aligned) {
            const std::optional<double> originTerrain = sampleTerrain(object.pose.x, object.pose.y);
            std::cout << "  " << openbus::tools::surfacePositionStatusName(status) << " tile=("
                      << object.sourceTileX << ',' << object.sourceTileY << ")"
                      << " object=" << object.mapObjectId << " asset=" << object.assetPath
                      << " worldZ=" << object.worldZ << " clearance=[" << clearance.minimumMeters
                      << ',' << clearance.maximumMeters << "]m"
                      << " spline-aligned-vertices=" << splineAlignment.verticesAlignedWithSpline
                      << '/' << splineAlignment.verticesNearSpline
                      << " samples=" << clearance.sampledVertices;
            if (splineAlignment.minimumVerticalGapMeters) {
                std::cout << " nearest-spline-gap=" << *splineAlignment.minimumVerticalGapMeters
                          << "m";
            } else {
                std::cout << " nearest-spline-gap=none";
            }
            if (originTerrain) {
                std::cout << " groundAtOrigin=" << *originTerrain
                          << " anchorClearance=" << object.worldZ - *originTerrain << "m";
            }
            const char* heightMode = "terrain-relative";
            if (object.absoluteHeight) {
                heightMode = "absolute";
            } else if (object.surfaceHeightFallbackApplied) {
                heightMode = "surface-fallback-absolute";
            }
            std::cout << " height-mode=" << heightMode;
            if (object.terrainHoleDirectivePresent) {
                std::cout << " terrain-hole directive is unsupported; clearance is not "
                             "classified";
            }
            if (!visualGeometryAvailable) {
                std::cout << " collision geometry only; no visual mesh was available";
            }
            if (clearance.invalidVertices != 0) {
                std::cout << " invalid-vertices=" << clearance.invalidVertices;
            }
            std::cout << '\n';
        }
    }

    std::cout << "  Summary: tiles=" << map.tiles.size()
              << " indexed-scenery-objects=" << index->objects.size()
              << " tile-load-failures=" << index->tileLoadFailures.size()
              << " positioning-input-issues=" << index->positioningIssues.size()
              << " spline-height-samples=" << index->splineHeightSamples.size()
              << " surface-placements=" << checkedSurfacePlacements
              << " sampled-vertices=" << sampledVertices
              << " missing-terrain-samples=" << missingTerrainSamples
              << " terrain-read-failures=" << terrainReadFailures << '\n';
    for (const auto& [status, count] : counts) {
        std::cout << "    " << status << ": " << count << '\n';
    }
    const bool incomplete = !index->tileLoadFailures.empty() || !index->positioningIssues.empty() ||
                            terrainReadFailures != 0 || counts["INDETERMINATE_NO_TERRAIN"] != 0 ||
                            counts["INDETERMINATE_NO_VISUAL_GEOMETRY"] != 0 ||
                            counts["INDETERMINATE_TERRAIN_HOLE"] != 0;
    if (incomplete) {
        std::cout << "  INCOMPLETE: some visual placements lack a conclusive terrain check\n";
    }
    return !incomplete && counts["POTENTIALLY_FLOATING"] == 0 && counts["POTENTIALLY_BURIED"] == 0;
}

std::vector<std::filesystem::path> mapDirectories(const Options& options) {
    if (options.mapDirectory) {
        return {*options.mapDirectory};
    }
    const std::filesystem::path mapsDirectory = options.omsiRoot / "Maps";
    if (!std::filesystem::is_directory(mapsDirectory)) {
        throw std::invalid_argument("OMSI Maps directory does not exist: " +
                                    openbus::pathToUtf8(mapsDirectory));
    }
    std::vector<std::filesystem::path> directories;
    for (const auto& entry : std::filesystem::directory_iterator(mapsDirectory)) {
        if (entry.is_directory()) {
            directories.push_back(entry.path());
        }
    }
    std::sort(directories.begin(), directories.end());
    if (directories.empty()) {
        throw std::invalid_argument("OMSI Maps directory contains no map directories");
    }
    return directories;
}

} // namespace

#ifdef _WIN32
int wmain(int argc, wchar_t** wideArgv) {
    std::vector<std::string> arguments;
    std::vector<char*> argv;
    arguments.reserve(static_cast<std::size_t>(argc));
    argv.reserve(static_cast<std::size_t>(argc));
    for (int index = 0; index < argc; ++index) {
        arguments.push_back(openbus::pathToUtf8(wideArgv[index]));
    }
    for (std::string& argument : arguments) {
        argv.push_back(argument.data());
    }
    char** args = argv.data();
#else
int main(int argc, char** args) {
#endif
    bool loggingConfigured = false;
    try {
        setDefaultEnvironment("OPENBUS_LOG_LEVEL", "ERROR");
#ifdef _WIN32
        setDefaultEnvironment("OPENBUS_LOG_FILE", "NUL");
#else
        setDefaultEnvironment("OPENBUS_LOG_FILE", "/dev/null");
#endif
        loggingConfigured = true;
        const Options options = parseOptions(argc, args);
        std::size_t failedMaps = 0;
        const std::vector<std::filesystem::path> maps = mapDirectories(options);
        for (const auto& mapDirectory : maps) {
            try {
                if (!checkMap(mapDirectory, options)) {
                    ++failedMaps;
                }
            } catch (const std::exception& error) {
                ++failedMaps;
                std::cerr << "Map check failed for " << openbus::pathToUtf8(mapDirectory) << ": "
                          << error.what() << '\n';
            }
        }
        Logger::Flush();
        std::cout << "Checked " << maps.size() << " map(s); " << failedMaps
                  << " map(s) had warnings or incomplete checks.\n";
        return failedMaps == 0 ? 0 : 1;
    } catch (const std::exception& error) {
        if (loggingConfigured) {
            Logger::Flush();
        }
        std::cerr << "Map model-position validation failed: " << error.what() << '\n';
        return 2;
    }
}
