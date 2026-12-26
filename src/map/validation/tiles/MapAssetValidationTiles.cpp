#include "map/validation/MapAssetValidationInternal.h"

#include "core/Utf8Path.h"

#include <exception>
#include <functional>
#include <unordered_map>
#include <unordered_set>

namespace openbus::map::detail {

bool checkTilePlacement(MapAssetValidationReport& report, const std::filesystem::path& source,
                        const std::string& assetPath, const std::vector<std::string>& labels,
                        const std::filesystem::path& mapRoot, const std::filesystem::path& omsiRoot,
                        std::unordered_map<std::string, bool>& checkedObjects,
                        std::unordered_set<std::string>& checkedCarparkLists,
                        const std::filesystem::path& listRoot, bool fallbackToMapRoot,
                        std::vector<CarparkPlacementCandidate>* carparkCandidates,
                        const std::function<void()>& checkCancellation) {
    if (checkCancellation) {
        checkCancellation();
    }
    if (!checkScenery(report, source, assetPath, mapRoot, omsiRoot, checkedObjects,
                      checkCancellation)) {
        return false;
    }
    if (carparkCandidates) {
        carparkCandidates->push_back({source, assetPath, labels});
    }
    const auto& effectiveListRoot = listRoot.empty() ? source.parent_path() : listRoot;
    return checkCarparkList(report, source, labels, mapRoot, omsiRoot, checkedObjects,
                            checkedCarparkLists, effectiveListRoot, fallbackToMapRoot);
}

void checkTile(MapAssetValidationReport& report, const MapTileReference& reference,
               const std::filesystem::path& mapRoot, const std::filesystem::path& omsiRoot,
               std::size_t groundTextureCount, std::unordered_set<std::string>& checkedProfiles,
               std::unordered_map<std::string, bool>& checkedObjects,
               std::unordered_set<std::string>& checkedCarparkLists,
               std::vector<CarparkPlacementCandidate>& basePlacements,
               std::unordered_set<int>& mapPlacementIds,
               const std::function<void()>& checkCancellation) {
    recordSourceFile(report, reference.textPath);
    if (reference.hasTerrainFile) {
        recordSourceFile(report, reference.terrainPath);
        try {
            (void)loadTerrainGrid(reference.terrainPath);
        } catch (const std::exception& error) {
            report.findings.push_back(
                {"terrain", reference.textPath, pathToUtf8(reference.terrainPath), error.what()});
        }
    }
    if (reference.hasWaterFile) {
        recordSourceFile(report, reference.waterPath);
        try {
            (void)loadWaterData(reference.waterPath);
        } catch (const std::exception& error) {
            report.findings.push_back(
                {"water", reference.textPath, pathToUtf8(reference.waterPath), error.what()});
        }
    }
    checkTileLightmap(report, reference.textPath, reference.lightmapPath);
    if (reference.hasTerrainReadinessFile) {
        recordSourceFile(report, reference.terrainReadinessPath);
    }
    checkGroundTextureSidecars(report, reference.textPath, reference.groundTextureSidecars,
                               groundTextureCount);
    checkUnsupportedTileSidecar(report, reference.textPath, ".prt",
                                "The .prt sidecar format and runtime role");
    checkUnsupportedTileSidecar(report, reference.textPath, ".terrain_0.rdy",
                                "The terrain-readiness sidecar");
    try {
        const MapTileData tile = loadMapTile(reference);
        collectMapPlacementIds(tile, mapPlacementIds);
        ++report.tilesScanned;
        const auto& source = reference.textPath;
        appendUnsupportedSections(report, source, tile.unsupportedSections, "map tile");
        const auto checkTileItem = [&] { checkCancellation(); };
        if (tile.hasTerrainMarker && !reference.hasTerrainFile) {
            checkMissingTileSidecar(report, source, reference.terrainPath, "terrain");
        }
        if (tile.hasWaterMarker && !reference.hasWaterFile) {
            checkMissingTileSidecar(report, source, reference.waterPath, "water");
        }
        for (const auto& diagnostic : tile.diagnostics.entries) {
            if (diagnostic.severity == ConfigurationDiagnostic::Severity::Error) {
                report.findings.push_back({"tile", source, diagnostic.keyword, diagnostic.message});
            }
        }
        for (const auto& object : tile.sceneryObjects) {
            checkTileItem();
            checkTilePlacement(report, source, object.assetPath, object.labels, mapRoot, omsiRoot,
                               checkedObjects, checkedCarparkLists, {}, true, &basePlacements,
                               checkCancellation);
        }
        for (const auto& object : tile.attachedObjects) {
            checkTileItem();
            checkTilePlacement(report, source, object.assetPath, object.labels, mapRoot, omsiRoot,
                               checkedObjects, checkedCarparkLists, {}, true, &basePlacements,
                               checkCancellation);
        }
        for (const auto& object : tile.splineAttachments) {
            checkTileItem();
            checkTilePlacement(report, source, object.assetPath, object.labels, mapRoot, omsiRoot,
                               checkedObjects, checkedCarparkLists, {}, true, &basePlacements,
                               checkCancellation);
        }
        for (const auto& spline : tile.splines) {
            checkTileItem();
            checkSpline(report, source, spline.assetPath, mapRoot, omsiRoot, checkedProfiles);
        }
    } catch (const std::exception& error) {
        report.findings.push_back({"tile", reference.textPath, {}, error.what()});
    }
}

} // namespace openbus::map::detail
