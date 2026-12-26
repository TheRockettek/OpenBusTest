#include "map/validation/MapAssetValidationInternal.h"

#include "assets/TextureLoader.h"
#include "assets/WavLoader.h"
#include "config/ConfigurationParser.h"
#include "config/VehicleCatalog.h"
#include "config/VehicleConfigLoader.h"
#include "core/AssetPath.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <cctype>
#include <exception>
#include <filesystem>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace openbus::map::detail {

void checkSoundConfig(MapAssetValidationReport& report, const std::filesystem::path& path) {
    try {
        recordSourceFile(report, path);
        std::unordered_map<std::string, bool> decodedSounds;
        config::Reader reader(path);
        if (!reader.isOpen()) {
            report.findings.push_back({"sound configuration", path, {}, "Could not open file"});
            return;
        }
        config::Line line;
        ConfigurationDiagnostics diagnostics;
        static const std::unordered_set<std::string> knownSoundKeywords = {
            "sound",  "loopsound", "trigger", "noloop",   "loop",
            "looped", "viewpoint", "3d",      "volcurve", "conditionsingle"};
        bool inVolumeCurve = false;
        while (reader.next(line)) {
            if (!line.isKeyword()) {
                continue;
            }
            const auto keyword = config::lower(line.keyword());
            if (keyword == "volcurve") {
                inVolumeCurve = true;
                continue;
            }
            if (keyword == "pnt" && inVolumeCurve) {
                continue;
            }
            inVolumeCurve = false;
            if (!knownSoundKeywords.contains(keyword)) {
                report.findings.push_back(
                    {"unsupported section",
                     path,
                     line.keyword(),
                     "OpenBus does not implement this sound configuration keyword; any asset "
                     "references in this directive are not checked (line " +
                         std::to_string(line.number) + ")",
                     {},
                     true});
                continue;
            }
            if (keyword != "sound" && keyword != "loopsound") {
                continue;
            }
            config::Line value;
            bool hadBlank = false;
            bool hasValue = false;
            while (reader.nextIncludingBlank(value)) {
                if (!value.text.empty()) {
                    hasValue = true;
                    break;
                }
                hadBlank = true;
            }
            if (!hasValue) {
                diagnostics.error(line.number, keyword, "missing sound filename at end of file");
            } else if (value.isKeyword()) {
                diagnostics.error(line.number, keyword,
                                  "missing sound filename before " + value.text);
                reader.pushBack(std::move(value));
            } else {
                double numericValue = 0.0;
                if (hadBlank && config::parseDouble(value.text, numericValue)) {
                    report.findings.push_back(
                        {"sound configuration", path, keyword,
                         "Blank sound filename may be dynamic or missing (line " +
                             std::to_string(line.number) + ")"});
                } else {
                    const std::string reference = config::trim(value.text);
                    const auto soundPath =
                        findAsset({path.parent_path()}, reference, false, false, &report);
                    if (soundPath.empty()) {
                        checkReference(report, "sound", path, reference, {path.parent_path()});
                    } else {
                        const auto [decoded, inserted] =
                            decodedSounds.try_emplace(cacheKey(soundPath), false);
                        if (inserted) {
                            decoded->second = assets::decodeWavFile(soundPath).has_value();
                        }
                        if (!decoded->second) {
                            report.findings.push_back(
                                {"sound", path, reference,
                                 "File could not be decoded by the runtime WAV decoder"});
                        }
                    }
                }
            }
        }
        appendErrors(report, "sound configuration", path, diagnostics);
    } catch (const std::exception& error) {
        report.findings.push_back({"sound configuration", path, {}, error.what()});
    }
}

void checkPassengerStepSounds(MapAssetValidationReport& report, const ::VehicleConfig& vehicle,
                              const std::filesystem::path& omsiRoot) {
    if (vehicle.pathsConfigPath.empty()) {
        return;
    }

    const std::filesystem::path passengerSoundRoot = omsiRoot / "Sounds" / "Passengers";
    std::unordered_set<std::string> checkedSounds;
    for (const auto& pack : vehicle.passengerStepSoundPacks) {
        for (const std::string& value : pack) {
            const std::string reference = config::trim(value);
            if (reference.empty()) {
                continue;
            }
            const auto soundPath =
                findAsset({passengerSoundRoot}, reference, false, false, &report);
            if (soundPath.empty()) {
                checkReference(report, "step sound", vehicle.pathsConfigPath, reference,
                               {passengerSoundRoot});
                continue;
            }
            if (!checkedSounds.insert(cacheKey(soundPath)).second) {
                continue;
            }
            if (!assets::decodeWavFile(soundPath)) {
                report.findings.push_back({"step sound", vehicle.pathsConfigPath, reference,
                                           "File could not be decoded by the runtime WAV decoder"});
            }
        }
    }
}

void checkNonRegularVehicleSideFiles(MapAssetValidationReport& report,
                                     const std::filesystem::path& vehiclePath,
                                     const std::filesystem::path& omsiRoot,
                                     const std::string& extension, const std::string& category,
                                     const std::string& fileType) {
    const auto reportDirectory = [&](const std::filesystem::path& path) {
        report.findings.push_back({category, vehiclePath, pathToUtf8(path),
                                   fileType + " path exists but is not a regular file"});
    };
    const auto inspectEntry = [&](const std::filesystem::directory_entry& entry) {
        const auto entryExtension = config::lower(pathToUtf8(entry.path().extension()));
        if (entryExtension != extension) {
            return;
        }
        std::error_code statusError;
        const bool regularFile = entry.is_regular_file(statusError);
        if (statusError) {
            report.findings.push_back(
                {category, vehiclePath, pathToUtf8(entry.path()),
                 "Could not inspect " + fileType + " path: " + statusError.message()});
        } else if (!regularFile) {
            reportDirectory(entry.path());
        }
    };

    const auto vehicleDirectory = vehiclePath.parent_path();
    std::error_code iterationError;
    std::filesystem::recursive_directory_iterator nested(
        vehicleDirectory, std::filesystem::directory_options::skip_permission_denied,
        iterationError);
    const std::filesystem::recursive_directory_iterator end;
    while (!iterationError && nested != end) {
        std::error_code typeError;
        if (nested->is_directory(typeError) &&
            config::lower(pathToUtf8(nested->path().extension())) == extension) {
            reportDirectory(nested->path());
            nested.disable_recursion_pending();
        } else if (typeError) {
            report.findings.push_back({category, vehiclePath, pathToUtf8(nested->path()),
                                       "Could not inspect vehicle asset: " + typeError.message()});
        } else {
            inspectEntry(*nested);
        }
        nested.increment(iterationError);
    }
    if (iterationError) {
        report.findings.push_back(
            {category,
             vehiclePath,
             {},
             "Could not enumerate vehicle assets: " + iterationError.message()});
        return;
    }

    const auto vehiclesRoot = std::filesystem::absolute(omsiRoot / "Vehicles").lexically_normal();
    for (auto parent = vehicleDirectory.parent_path(); !parent.empty();
         parent = parent.parent_path()) {
        std::filesystem::directory_iterator entry(parent, iterationError), parentEnd;
        for (; !iterationError && entry != parentEnd; entry.increment(iterationError)) {
            inspectEntry(*entry);
        }
        if (iterationError) {
            report.findings.push_back(
                {category, vehiclePath, pathToUtf8(parent),
                 "Could not enumerate vehicle assets: " + iterationError.message()});
            return;
        }
        if (std::filesystem::absolute(parent).lexically_normal() == vehiclesRoot ||
            parent == parent.parent_path()) {
            break;
        }
    }
}

std::string normalizeCtcSlot(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) {
        return ch == '\\' ? '/' : static_cast<char>(std::tolower(ch));
    });
    return value;
}

void checkVehicleRepaintTextures(MapAssetValidationReport& report,
                                 const std::filesystem::path& vehicleConfigPath,
                                 const std::filesystem::path& omsiRoot,
                                 const std::vector<ModelCtcTexture>& modelTextures,
                                 const std::vector<ModelCtcTemplate>& ctcTemplates) {
    if (modelTextures.empty()) {
        return;
    }
    std::unordered_set<std::string> modelSlots;
    for (const auto& texture : modelTextures) {
        modelSlots.insert(normalizeCtcSlot(texture.slot));
    }
    std::vector<std::filesystem::path> appearanceFiles;
    try {
        checkNonRegularVehicleSideFiles(report, vehicleConfigPath, omsiRoot / "Vehicles", ".cti",
                                        "vehicle appearance", "CTI appearance");
        const auto appearances = config::discoverVehicleAppearances(
            vehicleConfigPath, omsiRoot / "Vehicles", ctcTemplates, &appearanceFiles);
        for (const auto& appearance : appearances) {
            for (const auto& [slot, texture] : appearance.textureReplacements) {
                if (!modelSlots.contains(normalizeCtcSlot(slot))) {
                    continue;
                }
                const auto path = assetPath(texture);
                if (!checkResolvedRegularFile(report, "vehicle repaint texture",
                                              appearance.sourcePath, texture, path,
                                              "CTI replacement texture was not found")) {
                    continue;
                }
                recordSourceFile(report, path);
                try {
                    rendering::Image image;
                    if (!rendering::TextureLoader::readImage(path, image)) {
                        report.findings.push_back(
                            {"vehicle repaint texture", appearance.sourcePath, texture,
                             "CTI replacement texture could not be decoded as an image"});
                    }
                } catch (const std::exception& error) {
                    report.findings.push_back(
                        {"vehicle repaint texture", appearance.sourcePath, texture,
                         "Could not decode CTI replacement texture: " + std::string(error.what())});
                }
            }
        }
    } catch (const std::exception& error) {
        report.findings.push_back({"vehicle repaint", vehicleConfigPath, {}, error.what()});
    }
    for (const auto& source : appearanceFiles) {
        recordSourceFile(report, source);
    }
}

void checkVehicle(MapAssetValidationReport& report, const VehicleReference& item,
                  const std::filesystem::path& omsiRoot,
                  std::unordered_set<std::string>& checkedVehicles,
                  std::unordered_set<std::string>& checkedSounds,
                  std::vector<VehicleReference>& pendingVehicles,
                  assets::VehicleTextureResolver& vehicleTextures,
                  const std::function<void()>& checkCancellation) {
    if (checkCancellation) {
        checkCancellation();
    }
    const auto path = findAsset({omsiRoot}, item.reference, false, false, &report);
    if (path.empty()) {
        checkReference(report, item.category, item.source, item.reference, {omsiRoot});
        return;
    }
    if (!checkedVehicles.insert(cacheKey(path)).second) {
        return;
    }
    try {
        std::string extension = pathToUtf8(path.extension());
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        const auto kind = extension == ".bus" ? VehicleFileKind::Bus : VehicleFileKind::Vehicle;
        const auto vehicle = loadVehicleConfig(path, kind, false);
        auto vehicleDiagnostics =
            excludingDiagnostics(vehicle.diagnostics, vehicle.passengerCabinDiagnostics);
        vehicleDiagnostics = excludingDiagnostics(vehicleDiagnostics, vehicle.pathsDiagnostics);
        vehicleDiagnostics = excludingDiagnostics(vehicleDiagnostics, vehicle.numberDiagnostics);
        vehicleDiagnostics =
            excludingDiagnostics(vehicleDiagnostics, vehicle.registrationListDiagnostics);
        appendScriptOwnerErrors(report, item.category, path, vehicleDiagnostics, vehicle);
        appendUnsupportedKeywordWarnings(report, path, vehicleDiagnostics,
                                         "unknown vehicle keyword", "vehicle config");
        if (vehicle.rearCouplingReference) {
            pendingVehicles.push_back(
                {path,
                 pathToUtf8(
                     std::filesystem::absolute(vehicle.rearCouplingReference->vehicleConfigPath)
                         .lexically_normal()),
                 "coupled vehicle"});
        }
        for (const auto& depotPath :
             config::discoverVehicleDepotSourceFiles(path, omsiRoot / "Vehicles")) {
            recordSourceFile(report, depotPath);
        }
        checkScripts(report, vehicle);
        for (const auto& resource : {vehicle.soundConfigPath, vehicle.soundAiConfigPath}) {
            if (!resource.empty()) {
                checkReference(report, "vehicle resource", path, pathToUtf8(resource),
                               {resource.root_path()});
            }
        }
        checkReferencedConfig(report, "passenger cabin", path, vehicle.passengerCabinConfigPath,
                              vehicle.passengerCabinDiagnostics, "passengercabin");
        checkReferencedConfig(report, "passenger paths", path, vehicle.pathsConfigPath,
                              vehicle.pathsDiagnostics, "paths");
        checkReferencedConfig(report, "vehicle resource", path, vehicle.numberConfigPath,
                              vehicle.numberDiagnostics, "registration");
        checkReferencedConfig(report, "vehicle resource", path, vehicle.registrationListConfigPath,
                              vehicle.registrationListDiagnostics, "registration");
        for (const auto& sound : {vehicle.soundConfigPath, vehicle.soundAiConfigPath}) {
            if (!sound.empty() && std::filesystem::is_regular_file(sound) &&
                checkedSounds.insert(cacheKey(sound)).second) {
                checkSoundConfig(report, sound);
            }
        }
        checkPassengerStepSounds(report, vehicle, omsiRoot);
        if (vehicle.modelPath.empty()) {
            report.findings.push_back({"model", path, {}, "Vehicle has no model reference"});
            return;
        }
        const auto modelPath = assets::resolveReferencedPath(path, pathToUtf8(vehicle.modelPath));
        if (!checkResolvedRegularFile(report, "model", path, pathToUtf8(vehicle.modelPath),
                                      modelPath, "Referenced model configuration was not found")) {
            return;
        }
        recordSourceFile(report, modelPath);
        auto modelRoot = modelPath.parent_path();
        std::string directory = pathToUtf8(modelRoot.filename());
        std::transform(directory.begin(), directory.end(), directory.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        if (directory == "configuration files") {
            modelRoot = modelRoot.parent_path();
        }
        std::vector<ModelCtcTexture> ctcTextures;
        std::vector<ModelCtcTemplate> ctcTemplates;
        checkModel(report, modelPath, modelRoot,
                   kind == VehicleFileKind::Bus ? ModelConfigKind::Bus : ModelConfigKind::Vehicle,
                   modelRoot, omsiRoot, false, {}, &vehicleTextures, &ctcTextures, &ctcTemplates,
                   checkCancellation);
        checkVehicleRepaintTextures(report, path, omsiRoot, ctcTextures, ctcTemplates);
    } catch (const std::exception& error) {
        report.findings.push_back({item.category, path, {}, error.what()});
    }
}

} // namespace openbus::map::detail
