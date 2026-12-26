#include "map/validation/MapAssetValidationInternal.h"

#include "core/Utf8Path.h"

#include <exception>
#include <filesystem>
#include <string>
#include <system_error>
#include <unordered_set>

namespace openbus::map::detail {

void collectMapPlacementIds(const MapTileData& tile, std::unordered_set<int>& placementIds) {
    const auto collectObjects = [&placementIds](const auto& objects) {
        for (const auto& object : objects) {
            if (object.id != 0) {
                placementIds.insert(object.id);
            }
        }
    };
    collectObjects(tile.sceneryObjects);
    collectObjects(tile.attachedObjects);
    collectObjects(tile.splineAttachments);
    for (const auto& spline : tile.splines) {
        if (spline.splineId != 0) {
            placementIds.insert(spline.splineId);
        }
    }
}

void checkUnsupportedTileSidecar(MapAssetValidationReport& report,
                                 const std::filesystem::path& tilePath, const std::string& suffix,
                                 const std::string& formatName) {
    auto sidecarPath = tilePath;
    sidecarPath += suffix;
    try {
        if (!std::filesystem::exists(sidecarPath)) {
            return;
        }
        if (!std::filesystem::is_regular_file(sidecarPath)) {
            report.findings.push_back({"tile sidecar", tilePath, pathToUtf8(sidecarPath),
                                       "Tile sidecar is not a regular file"});
            return;
        }
        recordSourceFile(report, sidecarPath);
        report.findings.push_back(
            {"unsupported tile sidecar",
             sidecarPath,
             pathToUtf8(sidecarPath),
             formatName + " is inventoried but its payload is not interpreted",
             {},
             true});
    } catch (const std::exception& error) {
        report.findings.push_back(
            {"tile sidecar", tilePath, pathToUtf8(sidecarPath), error.what()});
    }
}

void checkMissingTileSidecar(MapAssetValidationReport& report,
                             const std::filesystem::path& tilePath,
                             const std::filesystem::path& sidecarPath,
                             const std::string& category) {
    std::error_code statusError;
    const bool exists = std::filesystem::exists(sidecarPath, statusError);
    if (statusError) {
        report.findings.push_back({category, tilePath, pathToUtf8(sidecarPath),
                                   "Could not inspect tile sidecar: " + statusError.message()});
        return;
    }
    if (!exists) {
        report.findings.push_back(
            {category, tilePath, pathToUtf8(sidecarPath),
             category == "terrain" ? "Terrain file was not found" : "Water file was not found"});
        return;
    }

    const bool regularFile = std::filesystem::is_regular_file(sidecarPath, statusError);
    if (statusError) {
        report.findings.push_back({category, tilePath, pathToUtf8(sidecarPath),
                                   "Could not inspect tile sidecar: " + statusError.message()});
    } else if (!regularFile) {
        report.findings.push_back({category, tilePath, pathToUtf8(sidecarPath),
                                   "Sidecar path exists but is not a regular file"});
    } else {
        report.findings.push_back({category, tilePath, pathToUtf8(sidecarPath),
                                   "Sidecar file was not available during map discovery"});
    }
}

} // namespace openbus::map::detail
