#pragma once

#include "map/validation/MapAssetValidation.h"
#include "map/MapConfigLoader.h"
#include "config/ModelConfigLoader.h"
#include "assets/VehicleTextureResolver.h"
#include "config/VehicleConfigLoader.h"

#include <filesystem>
#include <functional>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <set>
#include <string_view>
#include <string>
#include <tuple>

namespace openbus::map::detail {

struct CarparkPlacementCandidate {
    std::filesystem::path source;
    std::string assetPath;
    std::vector<std::string> labels;
};

bool checkTilePlacement(MapAssetValidationReport& report, const std::filesystem::path& source,
                        const std::string& assetPath, const std::vector<std::string>& labels,
                        const std::filesystem::path& mapRoot, const std::filesystem::path& omsiRoot,
                        std::unordered_map<std::string, bool>& checkedObjects,
                        std::unordered_set<std::string>& checkedCarparkLists,
                        const std::filesystem::path& listRoot = {}, bool fallbackToMapRoot = true,
                        std::vector<CarparkPlacementCandidate>* carparkCandidates = nullptr,
                        const std::function<void()>& checkCancellation = {});
void checkTile(MapAssetValidationReport& report, const MapTileReference& reference,
               const std::filesystem::path& mapRoot, const std::filesystem::path& omsiRoot,
               std::size_t groundTextureCount, std::unordered_set<std::string>& checkedProfiles,
               std::unordered_map<std::string, bool>& checkedObjects,
               std::unordered_set<std::string>& checkedCarparkLists,
               std::vector<CarparkPlacementCandidate>& basePlacements,
               std::unordered_set<int>& mapPlacementIds,
               const std::function<void()>& checkCancellation);

using ChronoDiagnosticKey = std::tuple<std::filesystem::path, std::size_t, std::string, std::string,
                                       ConfigurationDiagnostic::Severity>;

struct TrainReference {
    std::filesystem::path source;
    std::string reference;
    std::string category;
};

struct VehicleReference {
    std::filesystem::path source;
    std::string reference;
    std::string category;
};

void checkChronoTile(MapAssetValidationReport& report, const MapTileReference& baseReference,
                     const std::filesystem::path& overlay, const std::filesystem::path& mapRoot,
                     const std::filesystem::path& omsiRoot,
                     const std::vector<MapGroundTextureSidecar>& groundTextureSidecars,
                     std::size_t groundTextureCount,
                     std::unordered_set<std::string>& checkedProfiles,
                     std::unordered_map<std::string, bool>& checkedObjects,
                     std::unordered_set<std::string>& checkedCarparkLists,
                     std::unordered_set<int>& mapPlacementIds);
void checkChronoCombination(MapAssetValidationReport& report, const MapTileReference& baseReference,
                            const MapTileReference& activeReference, int date,
                            const std::filesystem::path& mapRoot,
                            const std::filesystem::path& omsiRoot,
                            std::unordered_set<std::string>& checkedProfiles,
                            std::unordered_map<std::string, bool>& checkedObjects,
                            std::unordered_set<std::string>& checkedCarparkLists,
                            std::set<ChronoDiagnosticKey>& checkedDiagnostics);

void appendUnsupportedSections(MapAssetValidationReport& report,
                               const std::filesystem::path& source,
                               const std::vector<MapOpaqueSection>& sections,
                               const std::string& sectionType);
void checkTrainConsist(MapAssetValidationReport& report, const TrainReference& item,
                       const std::filesystem::path& omsiRoot,
                       std::unordered_set<std::string>& checkedTrains,
                       std::vector<VehicleReference>& pendingVehicles);
void collectMapPlacementIds(const MapTileData& tile, std::unordered_set<int>& placementIds);
void checkUnsupportedTileSidecar(MapAssetValidationReport& report,
                                 const std::filesystem::path& tilePath, const std::string& suffix,
                                 const std::string& formatName);
void checkMissingTileSidecar(MapAssetValidationReport& report,
                             const std::filesystem::path& tilePath,
                             const std::filesystem::path& sidecarPath, const std::string& category);
void checkSpline(MapAssetValidationReport& report, const std::filesystem::path& source,
                 const std::string& reference, const std::filesystem::path& mapRoot,
                 const std::filesystem::path& omsiRoot,
                 std::unordered_set<std::string>& checkedProfiles);
void checkUnclassifiedDirectoryFiles(
    MapAssetValidationReport& report, const std::filesystem::path& directory,
    const std::string& category, const std::string& location,
    const std::function<void(const MapAssetValidationProgress&)>& onProgress);
void checkUnclassifiedMapRootFiles(
    MapAssetValidationReport& report, const std::filesystem::path& mapRoot,
    const std::function<void(const MapAssetValidationProgress&)>& onProgress);

void recordTimetableSources(MapAssetValidationReport& report,
                            const std::filesystem::path& directory);
void checkTimetableTrackReferences(
    MapAssetValidationReport& report, const std::vector<MapAiTimetableRoute>& routes,
    const std::unordered_set<int>& mapPlacementIds,
    std::set<std::pair<std::string, int>>& checkedTimetableTrackReferences);

void checkNonRegularVehicleSideFiles(MapAssetValidationReport& report,
                                     const std::filesystem::path& vehiclePath,
                                     const std::filesystem::path& omsiRoot,
                                     const std::string& extension, const std::string& category,
                                     const std::string& fileType);
void checkVehicle(MapAssetValidationReport& report, const VehicleReference& item,
                  const std::filesystem::path& omsiRoot,
                  std::unordered_set<std::string>& checkedVehicles,
                  std::unordered_set<std::string>& checkedSounds,
                  std::vector<VehicleReference>& pendingVehicles,
                  assets::VehicleTextureResolver& vehicleTextures,
                  const std::function<void()>& checkCancellation = {});

void appendDiagnostic(MapAssetValidationReport& report, const std::string& category,
                      const std::filesystem::path& source,
                      const ConfigurationDiagnostic& diagnostic);
bool checkResolvedRegularFile(MapAssetValidationReport& report, const std::string& category,
                              const std::filesystem::path& source, const std::string& reference,
                              const std::filesystem::path& resolvedPath,
                              const std::string& missingDetail);
void appendUnsupportedKeywordWarnings(MapAssetValidationReport& report,
                                      const std::filesystem::path& source,
                                      const ConfigurationDiagnostics& diagnostics,
                                      const std::string& warningMessage,
                                      const std::string& configType);
void appendErrors(MapAssetValidationReport& report, const std::string& category,
                  const std::filesystem::path& source, const ConfigurationDiagnostics& diagnostics,
                  bool includeWarnings = false, std::string_view skippedWarning = {});

void checkSceneryTexture(MapAssetValidationReport& report, const std::filesystem::path& source,
                         const std::filesystem::path& objectRoot,
                         const std::filesystem::path& modelRoot,
                         const std::filesystem::path& omsiRoot, const std::string& name,
                         bool checkSeasonalVariants = false);
void checkSceneryCollisionMesh(MapAssetValidationReport& report,
                               const std::filesystem::path& source, const std::string& reference,
                               const std::filesystem::path& resolvedPath);
void checkMesh(MapAssetValidationReport& report, const ModelPart& part,
               const std::filesystem::path& modelPath, const std::filesystem::path& objectRoot,
               const std::filesystem::path& modelRoot, const std::filesystem::path& omsiRoot,
               bool checkTextures, assets::VehicleTextureResolver* vehicleTextures);
ConfigurationDiagnostics excludingDiagnostics(const ConfigurationDiagnostics& diagnostics,
                                              const ConfigurationDiagnostics& excluded);
void checkReferencedConfig(MapAssetValidationReport& report, const std::string& category,
                           const std::filesystem::path& source,
                           const std::filesystem::path& configPath,
                           const ConfigurationDiagnostics& diagnostics,
                           const std::string& openDiagnosticKeyword);
void checkScripts(MapAssetValidationReport& report, const VehicleConfig& configuration);
void appendScriptOwnerErrors(MapAssetValidationReport& report, const std::string& category,
                             const std::filesystem::path& source,
                             const ConfigurationDiagnostics& diagnostics,
                             const VehicleConfig& configuration);
void checkHuman(MapAssetValidationReport& report, const std::filesystem::path& source,
                const std::string& reference, const std::filesystem::path& omsiRoot,
                std::unordered_set<std::string>& checkedHumans, const std::string& category,
                const std::function<void()>& checkCancellation = {});

bool checkScenery(MapAssetValidationReport& report, const std::filesystem::path& source,
                  const std::string& reference, const std::filesystem::path& mapRoot,
                  const std::filesystem::path& omsiRoot,
                  std::unordered_map<std::string, bool>& checkedObjects,
                  const std::function<void()>& checkCancellation = {});
bool checkCarparkList(MapAssetValidationReport& report, const std::filesystem::path& source,
                      const std::vector<std::string>& labels, const std::filesystem::path& mapRoot,
                      const std::filesystem::path& omsiRoot,
                      std::unordered_map<std::string, bool>& checkedObjects,
                      std::unordered_set<std::string>& checkedLists,
                      const std::filesystem::path& listRoot, bool fallbackToMapRoot = true);

void checkModel(MapAssetValidationReport& report, const std::filesystem::path& modelPath,
                const std::filesystem::path& modelRoot, ModelConfigKind kind,
                const std::filesystem::path& objectRoot, const std::filesystem::path& omsiRoot,
                bool checkTextures, const std::filesystem::path& sceneryMapRoot,
                assets::VehicleTextureResolver* vehicleTextures,
                std::vector<ModelCtcTexture>* vehicleCtcTextures,
                std::vector<ModelCtcTemplate>* vehicleCtcTemplates,
                const std::function<void()>& checkCancellation);

[[nodiscard]] std::string cacheKey(const std::filesystem::path& path);
[[nodiscard]] std::string chronoFilenameKey(const std::filesystem::path& path);
[[nodiscard]] std::filesystem::path assetPath(const std::string& reference);
[[nodiscard]] std::filesystem::path findAsset(const std::vector<std::filesystem::path>& roots,
                                              const std::string& reference, bool texture = false,
                                              bool strictAccess = false,
                                              MapAssetValidationReport* report = nullptr);
void recordSourceFile(MapAssetValidationReport& report, const std::filesystem::path& path);
void recordExistingSourceFile(MapAssetValidationReport& report, const std::filesystem::path& path);
void checkReference(MapAssetValidationReport& report, const std::string& category,
                    const std::filesystem::path& source, const std::string& reference,
                    const std::vector<std::filesystem::path>& roots, bool texture = false);
void checkTileLightmap(MapAssetValidationReport& report, const std::filesystem::path& tilePath,
                       const std::filesystem::path& lightmapPath);
void checkGroundTextureSidecars(MapAssetValidationReport& report,
                                const std::filesystem::path& tilePath,
                                const std::vector<MapGroundTextureSidecar>& sidecars,
                                std::size_t groundTextureCount);
void checkGroundTextureSidecarIssues(MapAssetValidationReport& report,
                                     const std::filesystem::path& tilePath,
                                     const std::vector<MapGroundTextureSidecarIssue>& issues);
void checkMapWaterTextures(MapAssetValidationReport& report, const std::filesystem::path& mapRoot);
void checkMapCarUseFiles(MapAssetValidationReport& report, const std::filesystem::path& mapRoot);
void checkMapDescriptionFile(MapAssetValidationReport& report, const std::filesystem::path& path);
void checkOpaqueMapCompanions(MapAssetValidationReport& report,
                              const std::filesystem::path& mapRoot);

} // namespace openbus::map::detail
