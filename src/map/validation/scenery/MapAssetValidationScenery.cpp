#include "map/validation/MapAssetValidationInternal.h"

#include "config/SceneryObjectConfigLoader.h"
#include "core/AssetPath.h"
#include "core/Utf8Path.h"
#include "map/MapCarparkList.h"

#include <exception>
#include <filesystem>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace openbus::map::detail {

bool checkScenery(MapAssetValidationReport& report, const std::filesystem::path& source,
                  const std::string& reference, const std::filesystem::path& mapRoot,
                  const std::filesystem::path& omsiRoot,
                  std::unordered_map<std::string, bool>& checkedObjects,
                  const std::function<void()>& checkCancellation) {
    if (checkCancellation) {
        checkCancellation();
    }
    const auto path = findAsset({omsiRoot, mapRoot}, reference, false, false, &report);
    if (path.empty()) {
        checkReference(report, "object", source, reference, {omsiRoot, mapRoot});
        return false;
    }
    const auto [cached, inserted] = checkedObjects.try_emplace(cacheKey(path), false);
    if (!inserted) {
        return cached->second;
    }
    try {
        if (checkCancellation) {
            checkCancellation();
        }
        const auto object = loadSceneryObjectFile(path, false);
        cached->second = object.carPark;
        const auto objectDiagnostics =
            excludingDiagnostics(object.diagnostics, object.passengerCabinDiagnostics);
        appendUnsupportedKeywordWarnings(report, path, objectDiagnostics,
                                         "unknown SceneryObject keyword", "scenery-object");
        appendScriptOwnerErrors(report, "object", path, objectDiagnostics,
                                object.scriptConfiguration);
        checkScripts(report, object.scriptConfiguration);
        checkReferencedConfig(report, "passenger cabin", path, object.passengerCabinConfigPath,
                              object.passengerCabinDiagnostics, "passengercabin");
        const auto objectRoot = path.parent_path();
        if (!object.collisionMesh.empty()) {
            const auto collisionReference = pathToUtf8(object.collisionMesh);
            const std::vector<std::filesystem::path> roots = {objectRoot / "model", omsiRoot,
                                                              mapRoot, objectRoot};
            const auto collisionPath = findAsset(roots, collisionReference, false, false, &report);
            if (collisionPath.empty()) {
                checkReference(report, "collision mesh", path, collisionReference, roots);
            } else {
                checkSceneryCollisionMesh(report, path, collisionReference, collisionPath);
            }
        }
        auto modelPath = resolveSceneryObjectModelConfigPath(object);
        bool external = !object.modelPath.empty();
        if (external &&
            !checkResolvedRegularFile(report, "model", path, pathToUtf8(object.modelPath),
                                      modelPath, "Referenced model configuration was not found")) {
            modelPath = path;
            external = false;
        }
        const auto modelRoot = external ? modelPath.parent_path() : objectRoot / "model";
        for (const auto& tree : object.trees) {
            if (checkCancellation) {
                checkCancellation();
            }
            checkSceneryTexture(report, path, objectRoot, modelRoot, omsiRoot, tree.texturePath,
                                true);
        }
        checkModel(report, modelPath, modelRoot, ModelConfigKind::SceneryObject, objectRoot,
                   omsiRoot, true, mapRoot, nullptr, nullptr, nullptr, checkCancellation);
    } catch (const std::exception& error) {
        report.findings.push_back({"object", path, {}, error.what()});
    }
    return cached->second;
}

bool checkCarparkList(MapAssetValidationReport& report, const std::filesystem::path& source,
                      const std::vector<std::string>& labels, const std::filesystem::path& mapRoot,
                      const std::filesystem::path& omsiRoot,
                      std::unordered_map<std::string, bool>& checkedObjects,
                      std::unordered_set<std::string>& checkedLists,
                      const std::filesystem::path& listRoot, bool fallbackToMapRoot) {
    const auto index = carparkListIndex(labels);
    if (!index) {
        report.findings.push_back(
            {"park list", source, labels.front(), "Invalid car-park list index"});
        return false;
    }
    auto requested = listRoot / carparkListFilename(*index);
    try {
        auto path = assets::resolveCaseInsensitivePath(requested, true);
        std::error_code statusError;
        bool exists = std::filesystem::exists(path, statusError);
        if (statusError) {
            throw std::filesystem::filesystem_error("Could not inspect car-park list", path,
                                                    statusError);
        }
        if (!exists && listRoot != mapRoot && fallbackToMapRoot) {
            requested = mapRoot / carparkListFilename(*index);
            path = assets::resolveCaseInsensitivePath(requested, true);
            exists = std::filesystem::exists(path, statusError);
            if (statusError) {
                throw std::filesystem::filesystem_error("Could not inspect car-park list", path,
                                                        statusError);
            }
        }
        if (!exists && listRoot != mapRoot && !fallbackToMapRoot) {
            return false;
        }
        if (!checkedLists.insert(cacheKey(path)).second) {
            return exists;
        }
        if (!checkResolvedRegularFile(report, "park list", source, pathToUtf8(requested.filename()),
                                      path, "Referenced car-park list was not found")) {
            return exists;
        }
        recordSourceFile(report, path);
        bool unresolvedAccess = false;
        const auto list = readCarparkList(path, [&](const std::string& reference) {
            try {
                if (findAsset({omsiRoot, mapRoot}, reference, false, true, &report).empty()) {
                    checkReference(report, "parked object", path, reference, {omsiRoot, mapRoot});
                    return false;
                }
                (void)checkScenery(report, path, reference, mapRoot, omsiRoot, checkedObjects);
                return true;
            } catch (const std::filesystem::filesystem_error& error) {
                unresolvedAccess = true;
                report.findings.push_back(
                    {"parked object", path, reference,
                     "Could not resolve scenery reference: " + std::string(error.what())});
                return false;
            }
        });
        if (!list.opened) {
            report.findings.push_back(
                {"park list", source, pathToUtf8(path), "Could not open car-park list"});
            return true;
        }
        if (!list.complete) {
            report.findings.push_back(
                {"park list", source, pathToUtf8(path), "Could not read car-park list completely"});
        }
        if (list.complete && !unresolvedAccess && list.entries.empty()) {
            report.findings.push_back(
                {"park list", source, pathToUtf8(path), "Car-park list has no available objects"});
        }
        return true;
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back(
            {"park list", source, pathToUtf8(requested),
             "Could not resolve car-park list: " + std::string(error.what())});
        return false;
    }
}

} // namespace openbus::map::detail
