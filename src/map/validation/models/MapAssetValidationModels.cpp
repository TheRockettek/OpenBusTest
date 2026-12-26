#include "map/validation/MapAssetValidationInternal.h"

#include "assets/CollisionMesh.h"
#include "assets/O3DLoader.h"
#include "assets/ObjLoader.h"
#include "assets/TextureLoader.h"
#include "assets/XLoader.h"
#include "config/ModelConfigLoader.h"
#include "config/ScriptTextureLimits.h"
#include "core/AssetPath.h"
#include "core/Utf8Path.h"
#include "core/Variables.h"
#include "map/materials/SceneryMaterialBinding.h"
#include "render/map/TreeSeason.h"

#include <algorithm>
#include <cctype>
#include <exception>
#include <functional>
#include <fstream>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_set>
#include <vector>

namespace openbus::map::detail {

void checkSeasonalSceneryTextures(MapAssetValidationReport& report,
                                  const std::filesystem::path& source,
                                  const std::filesystem::path& texturePath) {
    static constexpr const char* seasonalDirectories[] = {
        "Summer", "SummerDry", "Spring", "Fall", "Winter", "WinterSnow", "WinterSnowfall"};
    try {
        for (const char* season : seasonalDirectories) {
            const auto directory =
                assets::resolveCaseInsensitivePath(texturePath.parent_path() / season, true);
            if (!std::filesystem::is_directory(directory)) {
                continue;
            }
            const auto seasonalPath =
                assets::resolveTexturePath(directory / texturePath.filename());
            std::error_code statusError;
            const bool exists = std::filesystem::exists(seasonalPath, statusError);
            if (statusError) {
                report.findings.push_back(
                    {"seasonal scenery texture", source, pathToUtf8(seasonalPath),
                     "Could not inspect seasonal texture: " + statusError.message()});
                continue;
            }
            if (!exists) {
                continue;
            }
            const bool regularFile = std::filesystem::is_regular_file(seasonalPath, statusError);
            if (statusError) {
                report.findings.push_back(
                    {"seasonal scenery texture", source, pathToUtf8(seasonalPath),
                     "Could not inspect seasonal texture: " + statusError.message()});
                continue;
            }
            if (!regularFile) {
                report.findings.push_back(
                    {"seasonal scenery texture", source, pathToUtf8(seasonalPath),
                     "Seasonal texture path exists but is not a regular file"});
                continue;
            }

            recordSourceFile(report, seasonalPath);
            try {
                rendering::Image image;
                if (!rendering::TextureLoader::readImage(seasonalPath, image)) {
                    report.findings.push_back(
                        {"seasonal scenery texture", source, pathToUtf8(seasonalPath),
                         "Resolved seasonal texture could not be decoded as an image"});
                }
            } catch (const std::exception& error) {
                report.findings.push_back(
                    {"seasonal scenery texture", source, pathToUtf8(seasonalPath),
                     "Could not decode resolved seasonal texture: " + std::string(error.what())});
            }
        }
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back(
            {"seasonal scenery texture", source, pathToUtf8(texturePath),
             "Could not inspect seasonal texture variants: " + std::string(error.what())});
    }
}

void checkResolvedSceneryTexture(MapAssetValidationReport& report,
                                 const std::filesystem::path& source, const std::string& reference,
                                 const std::filesystem::path& path,
                                 bool checkSeasonalVariants = false) {
    recordSourceFile(report, path);
    try {
        rendering::Image image;
        if (!rendering::TextureLoader::readImage(path, image)) {
            report.findings.push_back(
                {"model texture", source, reference,
                 "Resolved texture could not be decoded as an image: " + pathToUtf8(path)});
        }
    } catch (const std::exception& error) {
        report.findings.push_back(
            {"model texture", source, reference,
             "Could not decode resolved texture " + pathToUtf8(path) + ": " + error.what()});
    }
    if (checkSeasonalVariants) {
        checkSeasonalSceneryTextures(report, source, path);
    }
}

void checkSceneryTexture(MapAssetValidationReport& report, const std::filesystem::path& source,
                         const std::filesystem::path& objectRoot,
                         const std::filesystem::path& modelRoot,
                         const std::filesystem::path& omsiRoot, const std::string& name,
                         bool checkSeasonalVariants) {
    if (name.empty()) {
        return;
    }
    const auto path = assets::findSceneryTexture(objectRoot, modelRoot, omsiRoot, name);
    if (path.empty()) {
        try {
            for (const auto& candidate :
                 assets::sceneryTextureCandidates(objectRoot, modelRoot, omsiRoot, name)) {
                if (candidate.empty()) {
                    continue;
                }
                const auto resolved = assets::resolveTexturePath(candidate);
                std::error_code statusError;
                const bool exists = std::filesystem::exists(resolved, statusError);
                if (statusError) {
                    report.findings.push_back(
                        {"model texture", source, name,
                         "Could not inspect referenced texture: " + statusError.message()});
                    return;
                }
                if (!exists) {
                    continue;
                }
                const bool regularFile = std::filesystem::is_regular_file(resolved, statusError);
                if (statusError) {
                    report.findings.push_back(
                        {"model texture", source, name,
                         "Could not inspect referenced texture: " + statusError.message()});
                    return;
                }
                if (!regularFile) {
                    report.findings.push_back(
                        {"model texture", source, name,
                         "Referenced texture path exists but is not a regular file: " +
                             pathToUtf8(resolved)});
                    return;
                }
            }
        } catch (const std::filesystem::filesystem_error& error) {
            report.findings.push_back(
                {"model texture", source, name,
                 "Could not inspect referenced texture: " + std::string(error.what())});
            return;
        }
        report.findings.push_back({"model texture", source, name, "Referenced file was not found"});
    } else {
        checkResolvedSceneryTexture(report, source, name, path, checkSeasonalVariants);
    }
}

void checkMaterial(MapAssetValidationReport& report, const ModelMaterialState& material,
                   const std::filesystem::path& source, const std::filesystem::path& objectRoot,
                   const std::filesystem::path& modelRoot, const std::filesystem::path& omsiRoot) {
    if (material.textTextureIndex < 0 && material.scriptTextureIndex < 0) {
        checkSceneryTexture(report, source, objectRoot, modelRoot, omsiRoot, material.textureName,
                            true);
    }
    for (const auto* name :
         {&material.transmapTextureName, &material.nightmapTextureName,
          &material.lightmapTextureName, &material.freeTextureName, &material.bumpmapTextureName}) {
        checkSceneryTexture(report, source, objectRoot, modelRoot, omsiRoot, *name);
    }
    if (material.environmentStrength > 0.0) {
        checkSceneryTexture(report, source, objectRoot, modelRoot, omsiRoot,
                            material.environmentTextureName);
    }
    if (!material.environmentMaskTextureName.empty()) {
        checkSceneryTexture(report, source, objectRoot, modelRoot, omsiRoot,
                            material.environmentMaskTextureName);
    }
    for (const auto& change : material.textureChanges) {
        for (const auto& item : change.items) {
            if (item) {
                checkMaterial(report, *item, source, objectRoot, modelRoot, omsiRoot);
            }
        }
    }
}

void checkVehicleTexture(MapAssetValidationReport& report, const std::string& name,
                         const std::filesystem::path& source, const std::filesystem::path& root,
                         assets::VehicleTextureResolver& resolver, bool scriptReference,
                         const std::string& bundleEntry = {}) {
    if (name.empty() || (scriptReference && scripting::scriptTextureReferenceIndex(name) >= 0)) {
        return;
    }
    const std::string context = bundleEntry.empty() ? "" : " (bundle entry: " + bundleEntry + ")";
    try {
        const auto resolved = resolver.find(root, name);
        if (resolved.empty()) {
            report.findings.push_back({"vehicle texture", source, name,
                                       "Referenced file was not found (mesh directory: " +
                                           pathToUtf8(root) + ")" + context});
        } else if (!std::filesystem::is_regular_file(resolved)) {
            report.findings.push_back(
                {"vehicle texture", source, name,
                 "Resolved texture is not a regular file: " + pathToUtf8(resolved) + context});
        } else {
            recordSourceFile(report, resolved);
            try {
                rendering::Image image;
                if (!rendering::TextureLoader::readImage(resolved, image)) {
                    report.findings.push_back(
                        {"vehicle texture", source, name,
                         "Resolved texture could not be decoded as an image: " +
                             pathToUtf8(resolved) + context});
                }
            } catch (const std::exception& error) {
                report.findings.push_back({"vehicle texture", source, name,
                                           "Could not decode resolved texture " +
                                               pathToUtf8(resolved) + ": " + error.what() +
                                               context});
            }
        }
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back(
            {"vehicle texture", source, name,
             "Could not resolve texture in " + pathToUtf8(root) + ": " + error.what() + context});
    }
}

void checkVehicleMaterial(MapAssetValidationReport& report, const ModelMaterialState& material,
                          const std::filesystem::path& source, const std::filesystem::path& root,
                          assets::VehicleTextureResolver& resolver) {
    if (material.textTextureIndex < 0 && material.scriptTextureIndex < 0) {
        checkVehicleTexture(report, material.textureName, source, root, resolver, true);
    }
    for (const auto* name : {&material.transmapTextureName, &material.nightmapTextureName,
                             &material.lightmapTextureName, &material.bumpmapTextureName}) {
        checkVehicleTexture(report, *name, source, root, resolver, true);
    }
    if (material.environmentStrength > 0.0) {
        checkVehicleTexture(report, material.environmentTextureName, source, root, resolver, false);
    }
    if (!material.environmentMaskTextureName.empty()) {
        checkVehicleTexture(report, material.environmentMaskTextureName, source, root, resolver,
                            false);
    }
    if (material.textTextureIndex < 0 && material.scriptTextureIndex < 0 &&
        !material.freeTextureVariable.empty()) {
        checkVehicleTexture(report, material.freeTextureName, source, root, resolver, true);
    }
    for (const auto& change : material.textureChanges) {
        for (const auto& item : change.items) {
            if (item) {
                checkVehicleMaterial(report, *item, source, root, resolver);
            }
        }
    }
}

void checkObjLibraries(MapAssetValidationReport& report, const std::filesystem::path& meshPath) {
    recordSourceFile(report, meshPath);
    std::ifstream input(meshPath);
    if (!input) {
        throw std::runtime_error("Could not open OBJ mesh");
    }
    std::string line;
    while (std::getline(input, line)) {
        std::istringstream fields(line);
        std::string keyword;
        std::string reference;
        fields >> keyword;
        if (keyword == "mtllib") {
            if (!(fields >> reference)) {
                report.findings.push_back(
                    {"material library", meshPath, {}, "Missing material library reference"});
            } else {
                checkReference(report, "material library", meshPath, reference,
                               {meshPath.parent_path()});
            }
        }
    }
    if (input.bad()) {
        throw std::runtime_error("Could not read OBJ mesh completely");
    }
}

void checkMesh(MapAssetValidationReport& report, const ModelPart& part,
               const std::filesystem::path& modelPath, const std::filesystem::path& objectRoot,
               const std::filesystem::path& modelRoot, const std::filesystem::path& omsiRoot,
               bool checkTextures, assets::VehicleTextureResolver* vehicleTextures) {
    if (part.objPath.empty()) {
        return;
    }
    try {
        recordSourceFile(report, part.objPath);
        std::string extension = pathToUtf8(part.objPath.extension());
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        std::shared_ptr<rendering::ParsedObj> parsed;
        if (!part.bundleEntry.empty()) {
            parsed = rendering::ObjLoader::parse(part.objPath, part.bundleEntry);
        } else if (extension == ".obj") {
            checkObjLibraries(report, part.objPath);
            parsed = rendering::ObjLoader::parse(part.objPath);
        } else if (extension == ".o3d") {
            parsed = rendering::O3DLoader::parse(part.objPath);
        } else if (extension == ".x") {
            parsed = rendering::XLoader::parse(part.objPath);
        }
        if (!parsed) {
            report.findings.push_back(
                {"mesh", modelPath,
                 part.bundleEntry.empty() ? pathToUtf8(part.objPath) : part.bundleEntry,
                 "Could not parse mesh; embedded dependencies were not checked"});
            return;
        }
        if (!checkTextures) {
            if (vehicleTextures) {
                std::unordered_set<std::string> checkedMaterials;
                for (const auto& triangle : parsed->triangles) {
                    if (!checkedMaterials.insert(triangle.material).second) {
                        continue;
                    }
                    const auto material = parsed->materials.find(triangle.material);
                    if (material == parsed->materials.end()) {
                        continue;
                    }
                    const auto state = std::find_if(
                        part.materialStatesInOrder.begin(), part.materialStatesInOrder.end(),
                        [&](const ModelMaterialState& item) {
                            return item.materialIndex == material->second.materialIndex;
                        });
                    if (state != part.materialStatesInOrder.end() &&
                        (state->textTextureIndex >= 0 || state->scriptTextureIndex >= 0)) {
                        continue;
                    }
                    const std::string name =
                        state != part.materialStatesInOrder.end() && !state->textureName.empty()
                            ? state->textureName
                            : (material->second.textureName.empty()
                                   ? material->second.texturePath.string()
                                   : material->second.textureName);
                    checkVehicleTexture(report, name, part.objPath, part.objPath.parent_path(),
                                        *vehicleTextures, true, part.bundleEntry);
                }
            }
            return;
        }
        const auto states = resolveSceneryMaterialStates(*parsed, part);
        for (const auto& [name, material] : parsed->materials) {
            (void)name;
            const auto state = states.find(material.materialIndex);
            if (state != states.end() &&
                (state->second->textTextureIndex >= 0 || state->second->scriptTextureIndex >= 0 ||
                 !state->second->textureName.empty())) {
                continue;
            }
            if (!material.textureName.empty()) {
                checkSceneryTexture(report, part.objPath, objectRoot, modelRoot, omsiRoot,
                                    material.textureName, true);
            }
        }
    } catch (const std::exception& error) {
        report.findings.push_back({"mesh", modelPath, pathToUtf8(part.objPath), error.what()});
    }
}

void checkVehicleCollisionMesh(MapAssetValidationReport& report,
                               const ModelCollisionMesh& collision,
                               const std::filesystem::path& modelPath,
                               const std::filesystem::path& modelRoot) {
    const std::string reference = pathToUtf8(collision.sourcePath);
    if (collision.resolvedPath.empty()) {
        if (!reference.empty()) {
            checkReference(report, "collision mesh", modelPath, reference,
                           {modelRoot, modelRoot.parent_path()});
        }
        return;
    }
    if (!checkResolvedRegularFile(report, "collision mesh", modelPath, reference,
                                  collision.resolvedPath, "Referenced mesh was not found")) {
        return;
    }
    try {
        recordSourceFile(report, collision.resolvedPath);
        std::string extension = pathToUtf8(collision.resolvedPath.extension());
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        const auto parsed =
            extension == ".o3d"
                ? rendering::O3DLoader::parse(collision.resolvedPath)
                : rendering::ObjLoader::parse(collision.resolvedPath, collision.bundleEntry);
        if (!parsed) {
            report.findings.push_back(
                {"collision mesh", modelPath, reference,
                 "Could not parse collision mesh: " + pathToUtf8(collision.resolvedPath)});
        } else if (std::none_of(parsed->triangles.begin(), parsed->triangles.end(),
                                [&](const auto& triangle) {
                                    return assets::isUsableCollisionTriangle(*parsed, triangle);
                                })) {
            report.findings.push_back(
                {"collision mesh", modelPath, reference,
                 "Collision mesh has no usable triangles: " + pathToUtf8(collision.resolvedPath)});
        }
    } catch (const std::exception& error) {
        report.findings.push_back({"collision mesh", modelPath, reference, error.what()});
    }
}

void checkSceneryCollisionMesh(MapAssetValidationReport& report,
                               const std::filesystem::path& source, const std::string& reference,
                               const std::filesystem::path& resolvedPath) {
    if (resolvedPath.empty()) {
        if (!reference.empty()) {
            report.findings.push_back(
                {"collision mesh", source, reference, "Referenced mesh was not found"});
        }
        return;
    }
    if (!checkResolvedRegularFile(report, "collision mesh", source, reference, resolvedPath,
                                  "Referenced mesh was not found")) {
        return;
    }
    try {
        recordSourceFile(report, resolvedPath);
        const auto parsed = rendering::O3DLoader::parse(resolvedPath);
        if (!parsed) {
            report.findings.push_back(
                {"collision mesh", source, reference,
                 "Could not parse scenery collision mesh: " + pathToUtf8(resolvedPath)});
        } else if (std::none_of(parsed->triangles.begin(), parsed->triangles.end(),
                                [&](const auto& triangle) {
                                    return assets::hasValidCollisionIndices(*parsed, triangle);
                                })) {
            report.findings.push_back(
                {"collision mesh", source, reference,
                 "Scenery collision mesh has no usable triangles: " + pathToUtf8(resolvedPath)});
        }
    } catch (const std::exception& error) {
        report.findings.push_back({"collision mesh", source, reference, error.what()});
    }
}

void checkModel(MapAssetValidationReport& report, const std::filesystem::path& modelPath,
                const std::filesystem::path& modelRoot, ModelConfigKind kind,
                const std::filesystem::path& objectRoot, const std::filesystem::path& omsiRoot,
                bool checkTextures, const std::filesystem::path& sceneryMapRoot,
                assets::VehicleTextureResolver* vehicleTextures,
                std::vector<ModelCtcTexture>* vehicleCtcTextures,
                std::vector<ModelCtcTemplate>* vehicleCtcTemplates,
                const std::function<void()>& checkCancellation) {
    recordSourceFile(report, modelPath);
    Variables variables(kind == ModelConfigKind::SceneryObject ? ScriptObjectKind::SceneryObject
                                                               : ScriptObjectKind::Vehicle);
    const ModelConfig model = loadModelConfig(modelPath, modelRoot, kind, variables);
    if (vehicleCtcTextures) {
        *vehicleCtcTextures = model.ctcTextures;
    }
    if (vehicleCtcTemplates) {
        *vehicleCtcTemplates = model.ctcTemplates;
    }
    appendErrors(report, "model", modelPath, model.diagnostics);
    appendUnsupportedKeywordWarnings(report, modelPath, model.diagnostics, "unknown keyword",
                                     "model.cfg");
    for (const auto& part : model.parts) {
        if (checkCancellation) {
            checkCancellation();
        }
        if (part.objPath.empty() && !part.sourceMeshPath.empty()) {
            std::vector<std::filesystem::path> roots = {modelRoot, modelRoot.parent_path()};
            const std::string modelDirectory = pathToUtf8(modelRoot.filename());
            if (modelDirectory.size() > 4 &&
                modelDirectory.compare(modelDirectory.size() - 4, 4, "_obj") == 0) {
                roots.push_back(modelRoot.parent_path() /
                                pathFromUtf8(modelDirectory.substr(0, modelDirectory.size() - 4)));
            }
            checkReference(report, "mesh", modelPath, pathToUtf8(part.sourceMeshPath), roots);
        }
        checkMesh(report, part, modelPath, objectRoot, modelRoot, omsiRoot, checkTextures,
                  vehicleTextures);
        if (checkTextures) {
            for (const auto& material : part.materialStatesInOrder) {
                if (checkCancellation) {
                    checkCancellation();
                }
                checkMaterial(report, material, modelPath, objectRoot, modelRoot, omsiRoot);
            }
        } else if (vehicleTextures && !part.objPath.empty()) {
            for (const auto& material : part.materialStatesInOrder) {
                if (checkCancellation) {
                    checkCancellation();
                }
                checkVehicleMaterial(report, material, modelPath, part.objPath.parent_path(),
                                     *vehicleTextures);
            }
        }
    }
    for (const auto& collision : model.collisionMeshes) {
        if (checkCancellation) {
            checkCancellation();
        }
        if (kind != ModelConfigKind::SceneryObject) {
            checkVehicleCollisionMesh(report, collision, modelPath, modelRoot);
        } else if (!sceneryMapRoot.empty()) {
            auto resolvedPath = collision.resolvedPath;
            const std::vector<std::filesystem::path> roots = {modelRoot, omsiRoot, sceneryMapRoot};
            if (resolvedPath.empty()) {
                resolvedPath =
                    findAsset(roots, pathToUtf8(collision.sourcePath), false, false, &report);
            }
            if (resolvedPath.empty()) {
                checkReference(report, "collision mesh", modelPath,
                               pathToUtf8(collision.sourcePath), roots);
            } else {
                checkSceneryCollisionMesh(report, modelPath, pathToUtf8(collision.sourcePath),
                                          resolvedPath);
            }
            if (!resolvedPath.empty()) {
                recordSourceFile(report, resolvedPath);
            }
        } else if (collision.resolvedPath.empty() && !collision.sourcePath.empty()) {
            checkReference(report, "collision mesh", modelPath, pathToUtf8(collision.sourcePath),
                           {modelRoot, modelRoot.parent_path(), omsiRoot});
        }
    }
}

} // namespace openbus::map::detail
