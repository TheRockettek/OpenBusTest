#include "map/validation/MapAssetValidationInternal.h"

#include "core/Utf8Path.h"
#include "map/MapCarparkList.h"

#include <algorithm>
#include <exception>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace openbus::map::detail {
namespace {

template <typename Placement>
bool checkChronoPlacement(MapAssetValidationReport& report, const std::filesystem::path& source,
                          const Placement& object, const std::filesystem::path& mapRoot,
                          const std::filesystem::path& omsiRoot,
                          std::unordered_map<std::string, bool>& checkedObjects,
                          std::unordered_set<std::string>& checkedCarparkLists,
                          const std::filesystem::path& listRoot, bool fallbackToMapRoot = true) {
    if (!checkScenery(report, source, object.assetPath, mapRoot, omsiRoot, checkedObjects)) {
        return false;
    }
    return checkCarparkList(report, source, object.labels, mapRoot, omsiRoot, checkedObjects,
                            checkedCarparkLists, listRoot, fallbackToMapRoot);
}

} // namespace

void checkChronoTile(MapAssetValidationReport& report, const MapTileReference& baseReference,
                     const std::filesystem::path& overlay, const std::filesystem::path& mapRoot,
                     const std::filesystem::path& omsiRoot,
                     const std::vector<MapGroundTextureSidecar>& groundTextureSidecars,
                     std::size_t groundTextureCount,
                     std::unordered_set<std::string>& checkedProfiles,
                     std::unordered_map<std::string, bool>& checkedObjects,
                     std::unordered_set<std::string>& checkedCarparkLists,
                     std::unordered_set<int>& mapPlacementIds) {
    checkUnsupportedTileSidecar(report, overlay, ".prt",
                                "The .prt sidecar format and runtime role");
    checkUnsupportedTileSidecar(report, overlay, ".terrain_0.rdy", "The terrain-readiness sidecar");
    auto lightmapPath = overlay;
    lightmapPath += ".LM.bmp";
    checkTileLightmap(report, overlay, lightmapPath);
    checkGroundTextureSidecars(report, overlay, groundTextureSidecars, groundTextureCount);
    for (const auto& sidecar : {std::pair{".terrain", "terrain"}, std::pair{".water", "water"}}) {
        auto path = overlay;
        path += sidecar.first;
        try {
            if (std::filesystem::exists(path)) {
                if (!std::filesystem::is_regular_file(path)) {
                    report.findings.push_back({sidecar.second, overlay, pathToUtf8(path),
                                               "Chrono sidecar is not a regular file"});
                } else {
                    recordSourceFile(report, path);
                    if (std::string_view(sidecar.first) == ".terrain") {
                        (void)loadTerrainGrid(path);
                    } else {
                        (void)loadWaterData(path);
                    }
                }
            }
        } catch (const std::exception& error) {
            report.findings.push_back({sidecar.second, overlay, pathToUtf8(path), error.what()});
        }
    }

    try {
        recordSourceFile(report, overlay);
        const auto chrono = loadChronoTile(overlay);
        appendErrors(report, "chrono tile", overlay, chrono.diagnostics, true);
        const auto base = loadMapTile(baseReference);
        auto variantReference = baseReference;
        variantReference.chronoBaseAssets =
            MapChronoBaseAssets{baseReference.textPath,        baseReference.terrainPath,
                                baseReference.hasTerrainFile,  baseReference.waterPath,
                                baseReference.hasWaterFile,    baseReference.lightmapPath,
                                baseReference.hasLightmapFile, baseReference.groundTextureSidecars};
        variantReference.textPath = overlay;
        variantReference.chronoOverlayPaths = {overlay};
        const auto variant = loadMapTile(variantReference);
        ++report.chronoTilesScanned;
        collectMapPlacementIds(variant, mapPlacementIds);
        std::vector<MapOpaqueSection> overlayUnsupportedSections;
        for (const auto& section : variant.unsupportedSections) {
            if (section.sourcePath == overlay) {
                overlayUnsupportedSections.push_back(section);
            }
        }
        appendUnsupportedSections(report, overlay, overlayUnsupportedSections, "map tile");
        for (std::size_t index = base.diagnostics.entries.size();
             index < variant.diagnostics.entries.size(); ++index) {
            const auto& diagnostic = variant.diagnostics.entries[index];
            const bool alreadyReported =
                std::any_of(chrono.diagnostics.entries.begin(), chrono.diagnostics.entries.end(),
                            [&](const auto& entry) {
                                return entry.line == diagnostic.line &&
                                       entry.keyword == diagnostic.keyword &&
                                       entry.message == diagnostic.message &&
                                       entry.severity == diagnostic.severity;
                            });
            if (!alreadyReported) {
                auto contextual = diagnostic;
                contextual.message = "Independent scenario check: " + contextual.message;
                appendDiagnostic(report, "chrono tile", overlay, contextual);
            }
        }

        const auto checkScenarioPlacements = [&](const auto& placements) {
            for (const auto& placement : placements) {
                checkChronoPlacement(report, overlay, placement, mapRoot, omsiRoot, checkedObjects,
                                     checkedCarparkLists, overlay.parent_path());
            }
        };
        checkScenarioPlacements(variant.sceneryObjects);
        checkScenarioPlacements(variant.attachedObjects);
        checkScenarioPlacements(variant.splineAttachments);
        for (const auto& spline : variant.splines) {
            const auto existing =
                std::find_if(base.splines.begin(), base.splines.end(), [&](const auto& candidate) {
                    return candidate.splineId == spline.splineId;
                });
            if (existing == base.splines.end() || existing->assetPath != spline.assetPath) {
                checkSpline(report, overlay, spline.assetPath, mapRoot, omsiRoot, checkedProfiles);
            }
        }
    } catch (const std::exception& error) {
        report.findings.push_back({"chrono tile", overlay, {}, error.what()});
    }
}

void checkChronoCombination(MapAssetValidationReport& report, const MapTileReference& baseReference,
                            const MapTileReference& activeReference, int date,
                            const std::filesystem::path& mapRoot,
                            const std::filesystem::path& omsiRoot,
                            std::unordered_set<std::string>& checkedProfiles,
                            std::unordered_map<std::string, bool>& checkedObjects,
                            std::unordered_set<std::string>& checkedCarparkLists,
                            std::set<ChronoDiagnosticKey>& checkedDiagnostics) {
    std::filesystem::path source = baseReference.textPath;
    try {
        const auto base = loadMapTile(baseReference);
        auto previous = base;
        struct PlacementOrigins {
            std::unordered_map<int, std::filesystem::path> assets;
            std::unordered_map<int, std::filesystem::path> labels;
        };
        PlacementOrigins objects;
        PlacementOrigins attached;
        PlacementOrigins attachments;
        std::unordered_map<int, std::filesystem::path> splines;
        auto reference = activeReference;
        reference.chronoOverlayPaths.clear();
        const auto rememberPlacements = [&](const auto& current, const auto& original,
                                            auto& origins) {
            for (const auto& placement : current) {
                const auto existing =
                    std::find_if(original.begin(), original.end(), [&](const auto& candidate) {
                        return candidate.id == placement.id;
                    });
                if (existing == original.end() || existing->assetPath != placement.assetPath) {
                    origins.assets[placement.id] = source;
                }
                if (existing == original.end() || existing->labels != placement.labels) {
                    origins.labels[placement.id] = source;
                }
            }
        };
        for (const auto& overlay : activeReference.chronoOverlayPaths) {
            source = overlay;
            reference.textPath = overlay;
            reference.chronoOverlayPaths.push_back(overlay);
            auto current = loadMapTile(reference);
            if (reference.chronoOverlayPaths.size() > 1) {
                for (std::size_t index = previous.diagnostics.entries.size();
                     index < current.diagnostics.entries.size(); ++index) {
                    auto diagnostic = current.diagnostics.entries[index];
                    if (!checkedDiagnostics
                             .emplace(overlay, diagnostic.line, diagnostic.keyword,
                                      diagnostic.message, diagnostic.severity)
                             .second) {
                        continue;
                    }
                    diagnostic.message = "Active Chrono combination on " + std::to_string(date) +
                                         ": " + diagnostic.message;
                    appendDiagnostic(report, "chrono tile", overlay, diagnostic);
                }
            }
            rememberPlacements(current.sceneryObjects, previous.sceneryObjects, objects);
            rememberPlacements(current.attachedObjects, previous.attachedObjects, attached);
            rememberPlacements(current.splineAttachments, previous.splineAttachments, attachments);
            for (const auto& spline : current.splines) {
                const auto existing = std::find_if(
                    previous.splines.begin(), previous.splines.end(),
                    [&](const auto& candidate) { return candidate.splineId == spline.splineId; });
                if (existing == previous.splines.end() || existing->assetPath != spline.assetPath) {
                    splines[spline.splineId] = source;
                }
            }
            previous = std::move(current);
        }
        ++report.chronoCombinedTilesScanned;

        const auto checkFinalPlacements = [&](const auto& current, const auto& original,
                                              const auto& origins) {
            for (const auto& placement : current) {
                const auto existing =
                    std::find_if(original.begin(), original.end(), [&](const auto& candidate) {
                        return candidate.id == placement.id;
                    });
                const bool changedAsset =
                    existing == original.end() || existing->assetPath != placement.assetPath;
                const bool changedLabels =
                    existing == original.end() || existing->labels != placement.labels;
                if (changedAsset || changedLabels) {
                    const auto& assetSource =
                        changedAsset ? origins.assets.at(placement.id) : baseReference.textPath;
                    if (checkScenery(report, assetSource, placement.assetPath, mapRoot, omsiRoot,
                                     checkedObjects)) {
                        const auto& labelSource =
                            changedLabels ? origins.labels.at(placement.id) : assetSource;
                        checkCarparkList(report, labelSource, placement.labels, mapRoot, omsiRoot,
                                         checkedObjects, checkedCarparkLists,
                                         labelSource.parent_path());
                    }
                }
            }
        };
        checkFinalPlacements(previous.sceneryObjects, base.sceneryObjects, objects);
        checkFinalPlacements(previous.attachedObjects, base.attachedObjects, attached);
        checkFinalPlacements(previous.splineAttachments, base.splineAttachments, attachments);
        for (const auto& spline : previous.splines) {
            const auto existing =
                std::find_if(base.splines.begin(), base.splines.end(), [&](const auto& candidate) {
                    return candidate.splineId == spline.splineId;
                });
            if (existing == base.splines.end() || existing->assetPath != spline.assetPath) {
                checkSpline(report, splines.at(spline.splineId), spline.assetPath, mapRoot,
                            omsiRoot, checkedProfiles);
            }
        }

        std::vector<std::filesystem::path> scenarioRoots;
        for (const auto& overlay : activeReference.chronoOverlayPaths) {
            const auto root = overlay.parent_path();
            if (std::find(scenarioRoots.begin(), scenarioRoots.end(), root) ==
                scenarioRoots.end()) {
                scenarioRoots.push_back(root);
            }
        }
        const auto checkCombinedCarparkLists = [&](const auto& placements) {
            for (const auto& placement : placements) {
                if (!carparkListIndex(placement.labels)) {
                    checkChronoPlacement(report, source, placement, mapRoot, omsiRoot,
                                         checkedObjects, checkedCarparkLists, mapRoot);
                    continue;
                }
                bool scenarioListFound = false;
                for (const auto& root : scenarioRoots) {
                    scenarioListFound =
                        checkChronoPlacement(report, source, placement, mapRoot, omsiRoot,
                                             checkedObjects, checkedCarparkLists, root, false) ||
                        scenarioListFound;
                }
                if (!scenarioListFound) {
                    checkChronoPlacement(report, source, placement, mapRoot, omsiRoot,
                                         checkedObjects, checkedCarparkLists, mapRoot);
                }
            }
        };
        checkCombinedCarparkLists(previous.sceneryObjects);
        checkCombinedCarparkLists(previous.attachedObjects);
        checkCombinedCarparkLists(previous.splineAttachments);
    } catch (const std::exception& error) {
        report.findings.push_back(
            {"chrono tile",
             source,
             {},
             "Combination on " + std::to_string(date) + " could not be checked: " + error.what()});
    }
}

} // namespace openbus::map::detail
