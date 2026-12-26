#include "map/validation/MapAssetValidation.h"
#include "map/validation/MapAssetValidationInternal.h"

#include "assets/VehicleTextureResolver.h"
#include "config/ConfigurationParser.h"
#include "config/HofData.h"
#include "config/VehicleCatalog.h"
#include "core/AssetPath.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"
#include "map/MapCarparkList.h"
#include "map/MapConfigLoader.h"

#include <algorithm>
#include <cctype>
#include <exception>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace openbus::map {
namespace {

using detail::appendDiagnostic;
using detail::appendErrors;
using detail::appendScriptOwnerErrors;
using detail::appendUnsupportedKeywordWarnings;
using detail::appendUnsupportedSections;
using detail::assetPath;
using detail::cacheKey;
using detail::CarparkPlacementCandidate;
using detail::checkCarparkList;
using detail::checkChronoCombination;
using detail::checkChronoTile;
using detail::checkGroundTextureSidecarIssues;
using detail::checkGroundTextureSidecars;
using detail::checkHuman;
using detail::checkMapCarUseFiles;
using detail::checkMapWaterTextures;
using detail::checkMesh;
using detail::checkMissingTileSidecar;
using detail::checkNonRegularVehicleSideFiles;
using detail::checkReference;
using detail::checkReferencedConfig;
using detail::checkResolvedRegularFile;
using detail::checkScenery;
using detail::checkSceneryCollisionMesh;
using detail::checkSceneryTexture;
using detail::checkScripts;
using detail::checkSpline;
using detail::checkTile;
using detail::checkTileLightmap;
using detail::checkTimetableTrackReferences;
using detail::checkTrainConsist;
using detail::checkUnclassifiedDirectoryFiles;
using detail::checkUnclassifiedMapRootFiles;
using detail::checkUnsupportedTileSidecar;
using detail::checkVehicle;
using detail::chronoFilenameKey;
using detail::collectMapPlacementIds;
using detail::excludingDiagnostics;
using detail::findAsset;
using detail::recordExistingSourceFile;
using detail::recordSourceFile;
using detail::recordTimetableSources;
using detail::TrainReference;
using detail::VehicleReference;

struct MapAssetValidationCancelled {};

void appendUnsupportedHumanListEntries(MapAssetValidationReport& report,
                                       const std::filesystem::path& source,
                                       const MapHumanModelList& list) {
    for (const auto& entry : list.unsupportedEntries) {
        report.findings.push_back(
            {"unsupported list entry",
             source,
             entry.value,
             "List line is not a .hum asset path (line " + std::to_string(entry.line) + ")",
             {},
             true});
    }
}

template <typename Loader>
void checkMapSupportConfig(MapAssetValidationReport& report, const std::filesystem::path& source,
                           const std::filesystem::path& omsiRoot, const std::string& reference,
                           const std::string& category, Loader loader) {
    if (reference.empty()) {
        return;
    }
    std::filesystem::path path;
    try {
        path = findAsset({omsiRoot}, reference, false, true, &report);
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back(
            {category, source, reference,
             "Could not resolve referenced file: " + std::string(error.what())});
        return;
    }
    if (path.empty()) {
        checkReference(report, category, source, reference, {omsiRoot});
        return;
    }
    try {
        const auto diagnostics = loader(path).diagnostics;
        const std::string_view unsupportedMessage =
            category.find("ticket pack") != std::string::npos ? "unsupported ticket-pack section"
                                                              : std::string_view{};
        if (!unsupportedMessage.empty()) {
            appendUnsupportedKeywordWarnings(report, path, diagnostics,
                                             std::string(unsupportedMessage), "ticket-pack");
        }
        appendErrors(report, category, path, diagnostics, true, unsupportedMessage);
    } catch (const std::exception& error) {
        report.findings.push_back({category, path, {}, error.what()});
    }
}

void checkCurrencyConfig(MapAssetValidationReport& report, const std::filesystem::path& source,
                         const std::filesystem::path& omsiRoot, const std::string& reference) {
    if (reference.empty()) {
        return;
    }
    std::filesystem::path path;
    try {
        path = findAsset({omsiRoot}, reference, false, true, &report);
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back(
            {"currency", source, reference,
             "Could not resolve currency configuration: " + std::string(error.what())});
        return;
    }
    if (path.empty()) {
        checkReference(report, "currency", source, reference, {omsiRoot});
        return;
    }
    try {
        const auto currency = loadMapCurrencyDefinition(path);
        appendUnsupportedKeywordWarnings(report, path, currency.diagnostics,
                                         "unsupported currency section", "currency");
        appendErrors(report, "currency", path, currency.diagnostics, true,
                     "unsupported currency section");
        std::unordered_set<std::string> checkedModelMeshes;
        const auto checkModels = [&](const auto& items, const std::string& kind) {
            for (const auto& item : items) {
                try {
                    const auto modelPath =
                        assets::resolveReferencedPath(path, item.modelPath, true);
                    if (!checkResolvedRegularFile(report, "currency model", path, item.modelPath,
                                                  modelPath,
                                                  "Referenced " + kind + " model was not found")) {
                        continue;
                    }
                    if (checkedModelMeshes.insert(cacheKey(modelPath)).second) {
                        recordSourceFile(report, modelPath);
                        ModelPart part;
                        part.objPath = modelPath;
                        const auto modelRoot = modelPath.parent_path();
                        checkMesh(report, part, modelPath, modelRoot, modelRoot, omsiRoot, true,
                                  nullptr);
                    }
                } catch (const std::filesystem::filesystem_error& error) {
                    report.findings.push_back(
                        {"currency model", path, item.modelPath,
                         "Could not resolve " + kind + " model: " + std::string(error.what())});
                }
            }
        };
        checkModels(currency.coins, "coin");
        checkModels(currency.bills, "bill");
    } catch (const std::exception& error) {
        report.findings.push_back({"currency", path, {}, error.what()});
    }
}

struct AiTrafficReference {
    std::filesystem::path source;
    MapAiTrafficData traffic;
};

struct HumanReference {
    std::filesystem::path source;
    std::string reference;
    std::string category;
};

void checkAiDepotHofs(MapAssetValidationReport& report, const MapDefinition& map,
                      const std::filesystem::path& omsiRoot,
                      const std::vector<AiTrafficReference>& chronoTraffic) {
    std::unordered_map<std::string, std::vector<config::VehicleDepot>> vehicleDepots;
    std::unordered_set<std::string> checkedAssociations;
    std::unordered_set<std::string> checkedHofs;
    const auto checkAssociation = [&](const std::string& hofName,
                                      const std::string& vehicleReference,
                                      const std::filesystem::path& source,
                                      const std::string& category) {
        const auto extension = config::lower(pathToUtf8(assetPath(vehicleReference).extension()));
        if (extension != ".bus") {
            return;
        }
        const auto vehiclePath = findAsset({omsiRoot}, vehicleReference, false, false, &report);
        if (vehiclePath.empty()) {
            return;
        }
        const auto vehicleKey = cacheKey(vehiclePath);
        const auto associationKey =
            vehicleKey + "\n" + config::lower(hofName) + "\n" + cacheKey(source);
        if (!checkedAssociations.insert(associationKey).second) {
            return;
        }
        try {
            auto [depots, inserted] = vehicleDepots.try_emplace(vehicleKey);
            if (inserted) {
                depots->second = config::discoverVehicleDepots(vehiclePath, omsiRoot / "Vehicles");
                for (const auto& vehicleDepot : depots->second) {
                    recordSourceFile(report, vehicleDepot.path);
                }
                checkNonRegularVehicleSideFiles(report, vehiclePath, omsiRoot, ".hof",
                                                "vehicle depot", "HOF");
            }
            const auto matchingDepot = std::find_if(
                depots->second.begin(), depots->second.end(), [&](const auto& vehicleDepot) {
                    return config::lower(vehicleDepot.name) == config::lower(hofName);
                });
            if (matchingDepot == depots->second.end()) {
                report.findings.push_back(
                    {category, source, hofName,
                     "No matching HOF was found for vehicle " + vehicleReference});
            } else if (checkedHofs.insert(cacheKey(matchingDepot->path)).second) {
                const auto hof = config::loadHofData(matchingDepot->path);
                for (const auto& section : hof.unsupportedSections) {
                    report.findings.push_back(
                        {"unsupported section",
                         matchingDepot->path,
                         section.keyword,
                         "OpenBus does not implement this HOF section (line " +
                             std::to_string(section.line) + ")",
                         {},
                         true});
                }
            }
        } catch (const std::exception& error) {
            report.findings.push_back({category, source, hofName,
                                       "Could not inspect HOF files for vehicle " +
                                           vehicleReference + ": " + error.what()});
        }
    };
    const auto checkAssociations = [&](const MapAiTrafficData& traffic,
                                       const std::filesystem::path& source) {
        for (const auto& depot : traffic.depots) {
            for (const auto typeIndex : depot.busTypeDefinitionIndices) {
                if (typeIndex < traffic.busTypes.size()) {
                    checkAssociation(depot.hofName, traffic.busTypes[typeIndex].assetPath, source,
                                     "AI depot HOF");
                }
            }
        }
        for (const auto& group : traffic.vehicleGroups) {
            if (group.hofName.empty()) {
                continue;
            }
            for (const auto& vehicle : group.vehicles) {
                checkAssociation(group.hofName, vehicle.assetPath, source, "AI group HOF");
            }
        }
    };
    checkAssociations(map.aiTraffic, map.rootPath / "ailists.cfg");
    for (const auto& chronoReference : chronoTraffic) {
        checkAssociations(chronoReference.traffic, chronoReference.source);
    }
}

template <typename Placement>
bool checkPlacement(MapAssetValidationReport& report, const std::filesystem::path& source,
                    const Placement& object, const std::filesystem::path& mapRoot,
                    const std::filesystem::path& omsiRoot,
                    std::unordered_map<std::string, bool>& checkedObjects,
                    std::unordered_set<std::string>& checkedCarparkLists,
                    const std::filesystem::path& listRoot = {}, bool fallbackToMapRoot = true,
                    std::vector<CarparkPlacementCandidate>* carparkCandidates = nullptr,
                    const std::function<void()>& checkCancellation = {}) {
    return detail::checkTilePlacement(report, source, object.assetPath, object.labels, mapRoot,
                                      omsiRoot, checkedObjects, checkedCarparkLists, listRoot,
                                      fallbackToMapRoot, carparkCandidates, checkCancellation);
}

void checkChronoTiles(MapAssetValidationReport& report, const MapDefinition& map,
                      const std::filesystem::path& omsiRoot,
                      std::unordered_set<std::string>& checkedProfiles,
                      std::unordered_map<std::string, bool>& checkedObjects,
                      std::unordered_set<std::string>& checkedCarparkLists,
                      std::vector<VehicleReference>& chronoVehicles,
                      std::vector<AiTrafficReference>& chronoAiTraffic,
                      std::vector<TrainReference>& chronoTrains,
                      std::vector<HumanReference>& chronoHumanModels,
                      const std::vector<detail::CarparkPlacementCandidate>& basePlacements,
                      std::unordered_set<int>& mapPlacementIds,
                      std::set<std::pair<std::string, int>>& checkedTimetableTrackReferences,
                      const std::function<void(const MapAssetValidationProgress&)>& onProgress) {
    const auto chronoRoot = map.rootPath / "Chrono";
    std::map<int, std::ptrdiff_t> activityChanges;
    bool discoveryComplete = true;
    try {
        if (!std::filesystem::exists(chronoRoot)) {
            return;
        }
        if (!std::filesystem::is_directory(chronoRoot)) {
            report.findings.push_back({"chrono", chronoRoot, {}, "Chrono path is not a directory"});
            report.findings.push_back({"chrono",
                                       chronoRoot,
                                       {},
                                       "Date-selected combinations were not checked because "
                                       "scenario discovery or configuration loading failed"});
            return;
        }
        std::unordered_map<std::string, const MapTileReference*> tiles;
        for (const auto& tile : map.tiles) {
            tiles.emplace(chronoFilenameKey(tile.textPath), &tile);
        }
        std::size_t chronoEntriesScanned = 0;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(chronoRoot)) {
            ++chronoEntriesScanned;
            if (onProgress && chronoEntriesScanned % 32 == 0) {
                onProgress({"Discovering Chrono scenarios", chronoEntriesScanned, 0});
            }
            if (chronoFilenameKey(entry.path()) != "chrono.cfg") {
                continue;
            }
            std::error_code statusError;
            if (!entry.is_regular_file(statusError)) {
                report.findings.push_back(
                    {"chrono",
                     entry.path(),
                     {},
                     statusError ? "Could not inspect Chrono scenario configuration: " +
                                       statusError.message()
                                 : "Chrono scenario configuration is not a regular file"});
                discoveryComplete = false;
                continue;
            }
            recordSourceFile(report, entry.path());
            std::ifstream config(entry.path(), std::ios::binary);
            if (!config) {
                report.findings.push_back(
                    {"chrono", entry.path(), {}, "Could not open Chrono scenario configuration"});
                discoveryComplete = false;
            } else {
                config.ignore((std::numeric_limits<std::streamsize>::max)());
                if (config.bad()) {
                    report.findings.push_back({"chrono",
                                               entry.path(),
                                               {},
                                               "Could not read Chrono scenario configuration"});
                    discoveryComplete = false;
                }
            }
            try {
                ConfigurationDiagnostics diagnostics;
                const auto chronoConfig = loadMapChronoConfigData(entry.path(), diagnostics);
                const auto dates = loadMapChronoTransitionDates(entry.path(), diagnostics);
                appendErrors(report, "chrono", entry.path(), diagnostics, true);
                appendUnsupportedSections(report, entry.path(), chronoConfig.unsupportedSections,
                                          "Chrono.cfg");
                for (const auto& reference : chronoConfig.assetReferences) {
                    if (reference.keyword == "ticketpack") {
                        checkMapSupportConfig(report, entry.path(), omsiRoot, reference.path,
                                              "Chrono ticket pack", loadMapTicketPackDefinition);
                    } else if (reference.keyword == "moneysystem") {
                        checkCurrencyConfig(report, entry.path(), omsiRoot, reference.path);
                    }
                }
                if (!dates.empty()) {
                    ++activityChanges[dates.front()];
                    if (dates.size() > 1) {
                        --activityChanges[dates.back()];
                    }
                }
            } catch (const std::exception& error) {
                report.findings.push_back({"chrono", entry.path(), {}, error.what()});
                discoveryComplete = false;
            }
            const auto scenario = entry.path().parent_path();
            std::error_code sidecarDiscoveryError;
            std::vector<MapGroundTextureSidecarIssue> groundTextureSidecarIssues;
            const auto scenarioGroundTextureSidecars = discoverMapGroundTextureSidecars(
                scenario, sidecarDiscoveryError, &groundTextureSidecarIssues);
            if (sidecarDiscoveryError) {
                report.findings.push_back({"ground texture sidecar",
                                           scenario,
                                           {},
                                           "Could not enumerate Chrono ground-texture sidecars: " +
                                               sidecarDiscoveryError.message()});
                discoveryComplete = false;
            }
            const std::vector<MapGroundTextureSidecar> noGroundTextureSidecars;
            recordTimetableSources(report, scenario / "TTData");
            for (const auto& placement : basePlacements) {
                checkPlacement(report, placement.source, placement, map.rootPath, omsiRoot,
                               checkedObjects, checkedCarparkLists, scenario, false);
            }
            std::size_t scenarioEntriesScanned = 0;
            try {
                for (const auto& candidate : std::filesystem::directory_iterator(scenario)) {
                    ++scenarioEntriesScanned;
                    if (onProgress && scenarioEntriesScanned % 8 == 0) {
                        onProgress({"Checking Chrono scenario files", scenarioEntriesScanned, 0});
                    }
                    const std::string candidateName = chronoFilenameKey(candidate.path());
                    std::error_code statusError;
                    const bool regularFile = candidate.is_regular_file(statusError);
                    if (statusError) {
                        report.findings.push_back(
                            {"chrono", candidate.path(), candidateName,
                             "Could not inspect Chrono scenario entry: " + statusError.message()});
                        discoveryComplete = false;
                        continue;
                    }
                    if (!regularFile) {
                        if (chronoFilenameKey(candidate.path().extension()) == ".map" &&
                            tiles.contains(candidateName)) {
                            report.findings.push_back(
                                {"chrono tile", candidate.path(),
                                 pathToUtf8(candidate.path().filename()),
                                 "Chrono tile path exists but is not a regular file"});
                            discoveryComplete = false;
                        } else if (candidateName == "humans.txt" ||
                                   candidateName == "drivers.txt" ||
                                   candidateName == "ailists_#upd.cfg" ||
                                   candidateName == "chrono_#upd.cfg" ||
                                   candidateName.ends_with("_#upd.cfg")) {
                            const std::string category =
                                candidateName == "humans.txt"         ? "human list"
                                : candidateName == "drivers.txt"      ? "driver list"
                                : candidateName == "ailists_#upd.cfg" ? "chrono traffic"
                                : candidateName == "chrono_#upd.cfg"  ? "Chrono traffic update"
                                                                      : "Chrono update";
                            report.findings.push_back(
                                {category, candidate.path(),
                                 pathToUtf8(candidate.path().filename()),
                                 "Recognized Chrono dependency path is not a regular file"});
                            discoveryComplete = false;
                        }
                        continue;
                    }
                    if (candidateName == "humans.txt" || candidateName == "drivers.txt") {
                        recordSourceFile(report, candidate.path());
                        const bool isDriverList = candidateName == "drivers.txt";
                        try {
                            const auto list = loadMapHumanModelList(candidate.path());
                            appendUnsupportedHumanListEntries(report, candidate.path(), list);
                            for (const auto& path : list.assetPaths) {
                                chronoHumanModels.push_back(
                                    {candidate.path(), path, isDriverList ? "driver" : "human"});
                            }
                        } catch (const std::exception& error) {
                            report.findings.push_back({isDriverList ? "driver list" : "human list",
                                                       candidate.path(),
                                                       {},
                                                       error.what()});
                        }
                        continue;
                    }
                    if (chronoFilenameKey(candidate.path()) == "ailists_#upd.cfg") {
                        recordSourceFile(report, candidate.path());
                        try {
                            MapAiTrafficData traffic = loadMapChronoAiTrafficData(candidate.path());
                            appendUnsupportedSections(report, candidate.path(),
                                                      traffic.unsupportedSections,
                                                      "Chrono AI list");
                            chronoAiTraffic.push_back({candidate.path(), std::move(traffic)});
                        } catch (const std::exception& error) {
                            report.findings.push_back(
                                {"chrono traffic", candidate.path(), {}, error.what()});
                        }
                        try {
                            for (const auto& path :
                                 loadMapChronoAiVehicleAssetPaths(candidate.path())) {
                                chronoVehicles.push_back(
                                    {candidate.path(), path, "Chrono AI vehicle"});
                            }
                        } catch (const std::exception& error) {
                            report.findings.push_back(
                                {"chrono traffic", candidate.path(), {}, error.what()});
                        }
                        try {
                            for (const auto& path :
                                 loadMapChronoAiTrainAssetPaths(candidate.path())) {
                                chronoTrains.push_back({candidate.path(), path, "Chrono AI train"});
                            }
                        } catch (const std::exception& error) {
                            report.findings.push_back(
                                {"chrono traffic", candidate.path(), {}, error.what()});
                        }
                        continue;
                    }
                    if (chronoFilenameKey(candidate.path()) == "chrono_#upd.cfg") {
                        recordSourceFile(report, candidate.path());
                        report.findings.push_back(
                            {"Chrono traffic update",
                             candidate.path(),
                             {},
                             "OpenBus does not interpret this update format; references in the "
                             "file are not checked",
                             {},
                             true});
                        continue;
                    }
                    if (chronoFilenameKey(candidate.path()).ends_with("_#upd.cfg")) {
                        recordSourceFile(report, candidate.path());
                        const std::string updateName = chronoFilenameKey(candidate.path());
                        const bool isDriverUpdate = updateName == "drivers_#upd.cfg";
                        if (isDriverUpdate || updateName == "humans_#upd.cfg") {
                            try {
                                const auto paths =
                                    isDriverUpdate ? loadMapDriverModelAssetPaths(candidate.path())
                                                   : loadMapHumanModelAssetPaths(candidate.path());
                                for (const auto& path : paths) {
                                    chronoHumanModels.push_back(
                                        {candidate.path(), path,
                                         isDriverUpdate ? "driver" : "human"});
                                }
                            } catch (const std::exception& error) {
                                report.findings.push_back(
                                    {isDriverUpdate ? "driver update" : "human update",
                                     candidate.path(),
                                     {},
                                     error.what()});
                            }
                            report.findings.push_back(
                                {"Chrono update",
                                 candidate.path(),
                                 {},
                                 "Human and driver references are checked, but full update "
                                 "semantics are not validated",
                                 {},
                                 true});
                            continue;
                        }
                        report.findings.push_back(
                            {"Chrono update",
                             candidate.path(),
                             {},
                             "OpenBus does not interpret this update format; references in the "
                             "file are not checked",
                             {},
                             true});
                        continue;
                    }
                    const std::string extension = chronoFilenameKey(candidate.path().extension());
                    if (extension == ".ttr" || extension == ".ttp" || extension == ".ttl" ||
                        chronoFilenameKey(candidate.path()) == "busstops.cfg" ||
                        chronoFilenameKey(candidate.path()) == "stnlinks.cfg") {
                        recordSourceFile(report, candidate.path());
                    }
                    if (extension != ".map") {
                        continue;
                    }
                    const auto tile = tiles.find(chronoFilenameKey(candidate.path()));
                    if (tile != tiles.end()) {
                        checkGroundTextureSidecarIssues(report, candidate.path(),
                                                        groundTextureSidecarIssues);
                        const auto sidecars =
                            scenarioGroundTextureSidecars.find(chronoFilenameKey(candidate.path()));
                        checkChronoTile(report, *tile->second, candidate.path(), map.rootPath,
                                        omsiRoot,
                                        sidecars == scenarioGroundTextureSidecars.end()
                                            ? noGroundTextureSidecars
                                            : sidecars->second,
                                        map.groundTextures.size(), checkedProfiles, checkedObjects,
                                        checkedCarparkLists, mapPlacementIds);
                    }
                }
                if (onProgress) {
                    onProgress({"Auditing Chrono scenario files", 0, 0});
                }
                checkUnclassifiedDirectoryFiles(report, scenario, "unclassified Chrono file",
                                                "Chrono scenario", onProgress);
            } catch (const std::filesystem::filesystem_error& error) {
                report.findings.push_back({"chrono", scenario, {}, error.what()});
                discoveryComplete = false;
            }
        }
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back({"chrono", chronoRoot, {}, error.what()});
        discoveryComplete = false;
    }
    if (!discoveryComplete) {
        report.findings.push_back({"chrono",
                                   chronoRoot,
                                   {},
                                   "Date-selected combinations were not checked because "
                                   "scenario discovery or configuration loading failed"});
        return;
    }

    std::set<std::vector<std::filesystem::path>> checkedCombinations;
    std::set<detail::ChronoDiagnosticKey> checkedDiagnostics;
    std::set<std::string> checkedTimetableDiagnostics;
    std::ptrdiff_t activeCount = 0;
    for (const auto& [date, change] : activityChanges) {
        activeCount += change;
        if (activeCount != 0) {
            auto timetableMap = map;
            try {
                applyMapChronoTimetables(timetableMap, date);
                ++report.chronoTimetableDatesScanned;
                checkTimetableTrackReferences(report, timetableMap.aiTraffic.timetableRoutes,
                                              mapPlacementIds, checkedTimetableTrackReferences);
                for (std::size_t index = map.diagnostics.entries.size();
                     index < timetableMap.diagnostics.entries.size(); ++index) {
                    const auto& diagnostic = timetableMap.diagnostics.entries[index];
                    const std::string detail =
                        (diagnostic.severity == ConfigurationDiagnostic::Severity::Warning
                             ? "Parser warning: "
                             : "") +
                        diagnostic.message +
                        (diagnostic.line == 0 ? std::string{}
                                              : " (line " + std::to_string(diagnostic.line) + ")");
                    if (checkedTimetableDiagnostics.insert(detail).second) {
                        if (diagnostic.message.starts_with("unsupported timetable section in ")) {
                            report.findings.push_back(
                                {"unsupported section",
                                 chronoRoot,
                                 diagnostic.keyword,
                                 "Date " + std::to_string(date) + ": " + detail,
                                 {},
                                 true});
                        } else {
                            report.findings.push_back(
                                {"chrono timetable", chronoRoot, diagnostic.keyword,
                                 "Date " + std::to_string(date) + ": " + detail});
                        }
                    }
                }
            } catch (const std::exception& error) {
                report.findings.push_back({"chrono timetable",
                                           chronoRoot,
                                           {},
                                           "Date-selected timetable state on " +
                                               std::to_string(date) +
                                               " could not be checked: " + error.what()});
            }
        }
        if (onProgress) {
            onProgress({"Checking date-selected Chrono combinations",
                        report.chronoTimetableDatesScanned, 0});
        }
        if (activeCount < 2) {
            continue;
        }
        auto activeMap = map;
        try {
            applyMapChronoTiles(activeMap, date);
        } catch (const std::exception& error) {
            report.findings.push_back({"chrono",
                                       chronoRoot,
                                       {},
                                       "Date-selected combinations could not be checked on " +
                                           std::to_string(date) + ": " + error.what()});
            continue;
        }
        for (std::size_t index = 0; index < activeMap.tiles.size(); ++index) {
            const auto& active = activeMap.tiles[index];
            if (active.chronoOverlayPaths.size() < 2) {
                continue;
            }
            std::vector<std::filesystem::path> key{map.tiles[index].textPath};
            key.insert(key.end(), active.chronoOverlayPaths.begin(),
                       active.chronoOverlayPaths.end());
            if (checkedCombinations.insert(std::move(key)).second) {
                checkChronoCombination(report, map.tiles[index], active, date, map.rootPath,
                                       omsiRoot, checkedProfiles, checkedObjects,
                                       checkedCarparkLists, checkedDiagnostics);
            }
        }
    }
}

} // namespace

MapAssetValidationReport validateMapAssets(const std::filesystem::path& mapDirectory,
                                           const std::filesystem::path& omsiRoot) {
    return validateMapAssets(mapDirectory, omsiRoot, {});
}

MapAssetValidationReport validateMapAssets(const std::filesystem::path& mapDirectory,
                                           const std::filesystem::path& omsiRoot,
                                           const MapAssetValidationOptions& options) {
    openbus::rendering::TraceScope trace("filesystem", "MapAssetValidation.validateMapAssets");
    const std::function<void()> checkCancellation = [&] {
        if (options.shouldCancel && options.shouldCancel()) {
            throw MapAssetValidationCancelled{};
        }
    };
    const auto notifyProgress = [&](std::string phase, std::size_t completed, std::size_t total) {
        checkCancellation();
        if (options.onProgress) {
            options.onProgress({std::move(phase), completed, total});
        }
        checkCancellation();
    };
    const std::function<void(const MapAssetValidationProgress&)> reportProgress =
        [&](const MapAssetValidationProgress& progress) {
            notifyProgress(progress.phase, progress.completed, progress.total);
        };
    MapAssetValidationReport report;
    const auto finalizeReport = [&] {
        std::set<std::tuple<std::string, std::string, std::string, std::string, std::string>>
            seenFindings;
        std::erase_if(report.findings, [&](const MapAssetFinding& finding) {
            return !seenFindings
                        .emplace(finding.category, cacheKey(finding.source), finding.reference,
                                 finding.detail,
                                 finding.context.empty() ? std::string{}
                                                         : cacheKey(finding.context))
                        .second;
        });
        std::sort(
            report.sourceFiles.begin(), report.sourceFiles.end(),
            [](const auto& left, const auto& right) { return cacheKey(left) < cacheKey(right); });
        report.sourceFiles.erase(std::unique(report.sourceFiles.begin(), report.sourceFiles.end(),
                                             [](const auto& left, const auto& right) {
                                                 return cacheKey(left) == cacheKey(right);
                                             }),
                                 report.sourceFiles.end());
    };
    try {
        notifyProgress("Checking map inputs", 0, 1);
        std::error_code statusError;
        const bool omsiRootExists = std::filesystem::exists(omsiRoot, statusError);
        if (statusError) {
            report.findings.push_back({"OMSI root", omsiRoot, pathToUtf8(omsiRoot),
                                       "Could not inspect OMSI root: " + statusError.message()});
            return report;
        }
        if (!omsiRootExists) {
            report.findings.push_back(
                {"OMSI root", omsiRoot, pathToUtf8(omsiRoot), "OMSI root was not found"});
            return report;
        }
        const bool omsiRootIsDirectory = std::filesystem::is_directory(omsiRoot, statusError);
        if (statusError) {
            report.findings.push_back({"OMSI root", omsiRoot, pathToUtf8(omsiRoot),
                                       "Could not inspect OMSI root: " + statusError.message()});
            return report;
        }
        if (!omsiRootIsDirectory) {
            report.findings.push_back(
                {"OMSI root", omsiRoot, pathToUtf8(omsiRoot), "OMSI root is not a directory"});
            return report;
        }

        const bool mapDirectoryExists = std::filesystem::is_directory(mapDirectory, statusError);
        if (statusError) {
            report.findings.push_back(
                {"map input", mapDirectory, pathToUtf8(mapDirectory),
                 "Could not inspect map directory: " + statusError.message()});
            return report;
        }
        if (!mapDirectoryExists) {
            report.findings.push_back({"map input", mapDirectory, pathToUtf8(mapDirectory),
                                       "Map path is not a directory"});
            return report;
        }

        const auto globalConfigPath = mapDirectory / "global.cfg";
        const bool globalConfigExists = std::filesystem::exists(globalConfigPath, statusError);
        if (statusError) {
            report.findings.push_back({"map configuration",
                                       globalConfigPath,
                                       {},
                                       "Could not inspect global.cfg: " + statusError.message()});
            return report;
        }
        if (!globalConfigExists) {
            report.findings.push_back(
                {"map configuration", globalConfigPath, {}, "Map global.cfg was not found"});
            return report;
        }
        const bool globalConfigIsRegularFile =
            std::filesystem::is_regular_file(globalConfigPath, statusError);
        if (statusError) {
            report.findings.push_back({"map configuration",
                                       globalConfigPath,
                                       {},
                                       "Could not inspect global.cfg: " + statusError.message()});
            return report;
        }
        if (!globalConfigIsRegularFile) {
            report.findings.push_back({"map configuration",
                                       globalConfigPath,
                                       {},
                                       "global.cfg exists but is not a regular file"});
            return report;
        }
        recordSourceFile(report, globalConfigPath);

        MapDefinition map;
        try {
            map = loadMapDefinition(mapDirectory, true);
        } catch (const std::filesystem::filesystem_error& error) {
            report.findings.push_back(
                {"map configuration",
                 globalConfigPath,
                 {},
                 "Could not load map configuration: " + std::string(error.what())});
            return report;
        } catch (const std::runtime_error& error) {
            report.findings.push_back(
                {"map configuration",
                 globalConfigPath,
                 {},
                 "Could not parse map configuration: " + std::string(error.what())});
            return report;
        }
        notifyProgress("Checking map inputs", 1, 1);
        std::error_code groundTextureSidecarDiscoveryError;
        std::vector<MapGroundTextureSidecarIssue> groundTextureSidecarIssues;
        (void)discoverMapGroundTextureSidecars(map.rootPath, groundTextureSidecarDiscoveryError,
                                               &groundTextureSidecarIssues);
        if (groundTextureSidecarDiscoveryError) {
            report.findings.push_back({"ground texture sidecar",
                                       map.rootPath / "texture" / "map",
                                       {},
                                       "Could not enumerate base ground-texture sidecars: " +
                                           groundTextureSidecarDiscoveryError.message()});
        }
        for (const auto& tile : map.tiles) {
            checkGroundTextureSidecarIssues(report, tile.textPath, groundTextureSidecarIssues);
        }
        recordSourceFile(report, map.rootPath / "global.cfg");
        appendUnsupportedSections(report, map.rootPath / "global.cfg", map.unsupportedSections,
                                  "global.cfg");
        if (map.metadata.hasBackgroundImage) {
            const auto& imagePath = map.metadata.backgroundImage[1];
            if (!imagePath.empty()) {
                if (assetPath(imagePath).is_absolute()) {
                    checkReference(report, "background image", map.rootPath / "global.cfg",
                                   imagePath, {map.rootPath, omsiRoot}, true);
                } else {
                    report.findings.push_back({"background image", map.rootPath / "global.cfg",
                                               imagePath,
                                               "Relative background-image paths are not resolved "
                                               "because their search roots are unverified"});
                }
            }
            report.findings.push_back({"unsupported section",
                                       map.rootPath / "global.cfg",
                                       "backgroundimage",
                                       "The background-image path is checked, but background-image "
                                       "rendering is not implemented",
                                       {},
                                       true});
        }
        appendUnsupportedSections(report, map.rootPath / "ailists.cfg",
                                  map.aiTraffic.unsupportedSections, "AI list");
        appendUnsupportedSections(report, map.rootPath / "environment",
                                  map.environment.unsupportedSections, "environment config");
        for (const auto* filename : {"ailists.cfg", "unsched_vehgroups.txt",
                                     "unsched_trafficdens.txt", "drivers.txt", "humans.txt"}) {
            recordExistingSourceFile(report, map.rootPath / filename);
        }
        recordExistingSourceFile(report, map.rootPath / "Holidays.txt");
        detail::checkOpaqueMapCompanions(report, map.rootPath);
        for (const auto* filename : {"sky.cfg", "clouds.cfg"}) {
            recordExistingSourceFile(report, map.rootPath / "environment" / filename);
        }
        recordTimetableSources(report, map.rootPath / "TTData");
        checkMapCarUseFiles(report, map.rootPath);
        constexpr std::string_view missingTile = "listed map tile does not exist: ";
        for (const auto& diagnostic : map.diagnostics.entries) {
            if (diagnostic.keyword == "map" && diagnostic.message.starts_with(missingTile)) {
                const auto tilePath = pathFromUtf8(diagnostic.message.substr(missingTile.size()));
                const auto tileReference = pathToUtf8(tilePath);
                (void)checkResolvedRegularFile(report, "tile", mapDirectory / "global.cfg",
                                               tileReference, tilePath,
                                               "Listed tile was not found");
            } else if (diagnostic.message.starts_with("unsupported timetable section in ")) {
                report.findings.push_back(
                    {"unsupported section",
                     map.rootPath / "TTData",
                     diagnostic.keyword,
                     diagnostic.message + (diagnostic.line == 0
                                               ? std::string{}
                                               : " (line " + std::to_string(diagnostic.line) + ")"),
                     {},
                     true});
            } else if (diagnostic.keyword == "holiday" || diagnostic.keyword == "holidays") {
                appendDiagnostic(report, "holiday", map.rootPath / "Holidays.txt", diagnostic);
            } else if (diagnostic.severity == ConfigurationDiagnostic::Severity::Error) {
                report.findings.push_back(
                    {"map", mapDirectory / "global.cfg", diagnostic.keyword, diagnostic.message});
            }
        }
        std::unordered_set<std::string> checkedProfiles;
        std::unordered_map<std::string, bool> checkedObjects;
        std::unordered_set<std::string> checkedCarparkLists;
        std::vector<VehicleReference> chronoVehicles;
        std::vector<AiTrafficReference> chronoAiTraffic;
        std::vector<TrainReference> chronoTrains;
        std::vector<HumanReference> chronoHumanModels;
        std::vector<TrainReference> mapTrains;
        std::vector<CarparkPlacementCandidate> basePlacements;
        std::unordered_set<int> mapPlacementIds;
        std::set<std::pair<std::string, int>> checkedTimetableTrackReferences;
        for (const auto& train : map.aiTraffic.trainAssetPaths) {
            mapTrains.push_back({mapDirectory / "ailists.cfg", train, "AI train"});
        }
        notifyProgress("Checking base tiles", 0, map.tiles.size());
        for (std::size_t index = 0; index < map.tiles.size(); ++index) {
            const auto& tile = map.tiles[index];
            checkTile(report, tile, mapDirectory, omsiRoot, map.groundTextures.size(),
                      checkedProfiles, checkedObjects, checkedCarparkLists, basePlacements,
                      mapPlacementIds, checkCancellation);
            notifyProgress("Checking base tiles", index + 1, map.tiles.size());
        }
        notifyProgress("Checking Chrono scenarios", 0, 1);
        checkChronoTiles(report, map, omsiRoot, checkedProfiles, checkedObjects,
                         checkedCarparkLists, chronoVehicles, chronoAiTraffic, chronoTrains,
                         chronoHumanModels, basePlacements, mapPlacementIds,
                         checkedTimetableTrackReferences, reportProgress);
        notifyProgress("Checking Chrono scenarios", 1, 1);
        const bool hasWaterSidecar = std::any_of(
            report.sourceFiles.begin(), report.sourceFiles.end(), [](const auto& source) {
                return pathToUtf8(source.filename()).ends_with(".map.water");
            });
        if (hasWaterSidecar) {
            checkMapWaterTextures(report, map.rootPath);
        }
        checkAiDepotHofs(report, map, omsiRoot, chronoAiTraffic);
        checkTimetableTrackReferences(report, map.aiTraffic.timetableRoutes, mapPlacementIds,
                                      checkedTimetableTrackReferences);
        for (const auto& ground : map.groundTextures) {
            checkReference(report, "ground texture", mapDirectory / "global.cfg",
                           ground.texturePath, {mapDirectory, omsiRoot}, true);
            checkReference(report, "ground texture", mapDirectory / "global.cfg",
                           ground.detailTexturePath, {mapDirectory, omsiRoot}, true);
        }
        const std::vector<std::filesystem::path> environmentTextureRoots = {
            mapDirectory / "environment", omsiRoot / "Texture", omsiRoot, mapDirectory};
        for (const auto& texture : map.environment.skyTexturePaths) {
            checkReference(report, "sky texture", mapDirectory / "environment" / "sky.cfg", texture,
                           environmentTextureRoots, true);
        }
        for (const auto& cloud : map.environment.cloudTypes) {
            checkReference(report, "cloud texture", mapDirectory / "environment" / "clouds.cfg",
                           cloud.texturePath, environmentTextureRoots, true);
        }
        checkMapSupportConfig(report, mapDirectory / "global.cfg", omsiRoot,
                              map.metadata.ticketPack, "ticket pack", loadMapTicketPackDefinition);
        checkCurrencyConfig(report, mapDirectory / "global.cfg", omsiRoot,
                            map.metadata.moneySystem);
        std::unordered_set<std::string> checkedVehicles;
        std::unordered_set<std::string> checkedSounds;
        assets::VehicleTextureResolver vehicleTextures(false,
                                                       assets::VehicleTextureAccessPolicy::Strict);
        std::vector<VehicleReference> pendingVehicles;
        for (const auto& group : map.aiTraffic.vehicleGroups) {
            for (const auto& vehicle : group.vehicles) {
                pendingVehicles.push_back(
                    {mapDirectory / "ailists.cfg", vehicle.assetPath, "AI vehicle"});
            }
        }
        for (const auto& bus : map.aiTraffic.busTypes) {
            pendingVehicles.push_back({mapDirectory / "ailists.cfg", bus.assetPath, "AI vehicle"});
        }
        pendingVehicles.insert(pendingVehicles.end(), chronoVehicles.begin(), chronoVehicles.end());
        std::unordered_set<std::string> checkedTrains;
        for (const auto& train : mapTrains) {
            checkTrainConsist(report, train, omsiRoot, checkedTrains, pendingVehicles);
        }
        for (const auto& train : chronoTrains) {
            checkTrainConsist(report, train, omsiRoot, checkedTrains, pendingVehicles);
        }
        for (std::size_t index = 0; index < pendingVehicles.size(); ++index) {
            const auto item = pendingVehicles[index];
            checkVehicle(report, item, omsiRoot, checkedVehicles, checkedSounds, pendingVehicles,
                         vehicleTextures, checkCancellation);
            notifyProgress("Checking vehicles", index + 1, 0);
        }
        std::unordered_set<std::string> checkedHumans;
        for (const auto* filename : {"humans.txt", "drivers.txt"}) {
            const auto listPath = map.rootPath / filename;
            if (std::filesystem::is_regular_file(listPath)) {
                appendUnsupportedHumanListEntries(report, listPath,
                                                  loadMapHumanModelList(listPath));
            }
        }
        for (const auto& human : map.aiTraffic.humanModelPaths) {
            checkHuman(report, mapDirectory / "humans.txt", human, omsiRoot, checkedHumans, "human",
                       checkCancellation);
        }
        for (const auto& driver : map.aiTraffic.driverModelPaths) {
            checkHuman(report, mapDirectory / "drivers.txt", driver, omsiRoot, checkedHumans,
                       "driver", checkCancellation);
        }
        for (const auto& human : chronoHumanModels) {
            checkHuman(report, human.source, human.reference, omsiRoot, checkedHumans,
                       human.category, checkCancellation);
        }
        notifyProgress("Auditing Map-root files", 0, 0);
        checkUnclassifiedMapRootFiles(report, map.rootPath, reportProgress);
        finalizeReport();
        if (options.onProgress) {
            options.onProgress({"Complete (dependency coverage remains incomplete)", 1, 1});
        }
        return report;
    } catch (const MapAssetValidationCancelled&) {
        report.cancelled = true;
        finalizeReport();
        return report;
    }
}

} // namespace openbus::map
