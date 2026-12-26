#include "app/vehicle/VehicleDefinition.h"

#include "core/Environment.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "core/Variables.h"
#include "render/camera/CameraMath.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <unordered_map>

using openbus::rendering::rotate;
using openbus::rendering::translate;

namespace {

std::string configPathIdentity(const std::filesystem::path& path) {
    // Case and ".." can distinguish files, including on case-sensitive Windows directories.
    return openbus::pathToUtf8(path.is_absolute() ? path : std::filesystem::absolute(path));
}

std::filesystem::path modelRootFor(const std::filesystem::path& modelConfigPath) {
    for (std::filesystem::path directory = modelConfigPath.parent_path(); !directory.empty();) {
        std::string directoryName = directory.filename().string();
        std::transform(
            directoryName.begin(), directoryName.end(), directoryName.begin(),
            [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
        if (directoryName == "model") {
            return directory;
        }
        const std::filesystem::path parent = directory.parent_path();
        if (parent == directory) {
            break;
        }
        directory = parent;
    }
    return modelConfigPath.parent_path();
}

} // namespace

std::shared_ptr<const SharedVehicleDefinition>
sharedVehicleDefinition(const std::filesystem::path& busConfigPath,
                        const std::filesystem::path& modelConfigPath, VehicleFileKind configKind) {
    static std::mutex cacheMutex;
    static std::unordered_map<std::string, std::shared_ptr<const SharedVehicleDefinition>> cache;
    const std::string busKey = configPathIdentity(busConfigPath);
    const std::string modelKey = configPathIdentity(modelConfigPath);
    const std::string key = std::to_string(busKey.size()) + ":" + busKey +
                            std::to_string(modelKey.size()) + ":" + modelKey + ":" +
                            std::to_string(static_cast<int>(configKind));
    std::lock_guard<std::mutex> lock(cacheMutex);
    const auto existing = cache.find(key);
    if (existing != cache.end()) {
        return existing->second;
    }

    auto definition = std::make_shared<SharedVehicleDefinition>();
    definition->cacheKey = key;
    definition->modelConfigPath = modelConfigPath;
    definition->modelRoot = modelRootFor(modelConfigPath);
    gameLog.Log("Loading vehicle model with config: " + modelConfigPath.string() +
                " and model root: " + definition->modelRoot.string());
    definition->vehicleConfiguration = loadVehicleConfig(busConfigPath, configKind);

    for (const ConfigurationDiagnostic& diagnostic :
         definition->vehicleConfiguration.diagnostics.entries) {
        if (diagnostic.keyword != "cog" && diagnostic.keyword != "rot_pnt_long" &&
            diagnostic.keyword != "coupling_front" && diagnostic.keyword != "coupling_back" &&
            diagnostic.keyword != "coupling_front_character" &&
            diagnostic.keyword != "couple_back" && diagnostic.keyword != "linktonextveh" &&
            diagnostic.keyword != "linktoprevveh" && diagnostic.keyword != "noticketsale" &&
            diagnostic.keyword != "ticket_sale" && diagnostic.keyword != "stamper" &&
            diagnostic.keyword != "ticket_sale_money_point" &&
            diagnostic.keyword != "ticket_sale_change_point" &&
            diagnostic.keyword != "ticket_sale_money_point_2" &&
            diagnostic.keyword != "ticket_sale_change_point_2") {
            continue;
        }
        const std::string severity =
            diagnostic.severity == ConfigurationDiagnostic::Severity::Error ? "error" : "info";
        gameLog.Log(diagnostic.severity == ConfigurationDiagnostic::Severity::Error
                        ? LogLevel::Error
                        : LogLevel::Info,
                    "CFG " + severity + " file=" + busConfigPath.generic_string() + " line " +
                        std::to_string(diagnostic.line) + " [" + diagnostic.keyword +
                        "]: " + diagnostic.message);
    }

    openbus::scripting::Vehicle modelVariables;
    definition->modelConfiguration =
        configKind == VehicleFileKind::Bus
            ? openbus::rendering::loadBusModel(modelConfigPath, definition->modelRoot,
                                               modelVariables)
            : openbus::rendering::loadVehicleModel(modelConfigPath, definition->modelRoot,
                                                   modelVariables);
    for (const auto& [name, value] : modelVariables.numericValues()) {
        (void)value;
        definition->modelNumericVariables.push_back(name);
    }
    for (const auto& [name, value] : modelVariables.stringValues()) {
        (void)value;
        definition->modelStringVariables.push_back(name);
    }
    for (const ConfigurationDiagnostic& diagnostic :
         definition->modelConfiguration.diagnostics.entries) {
        const bool knownIncompleteKeyword =
            diagnostic.keyword == "tex_detail_factor" || diagnostic.keyword == "vfdmaxmin";
        const std::string severity = diagnostic.severity == ConfigurationDiagnostic::Severity::Error
                                         ? "error"
                                         : (knownIncompleteKeyword ? "info" : "warning");
        gameLog.Log(diagnostic.severity == ConfigurationDiagnostic::Severity::Error
                        ? LogLevel::Error
                        : (knownIncompleteKeyword ? LogLevel::Info : LogLevel::Warning),
                    "CFG " + severity + " file=" + modelConfigPath.generic_string() + " line " +
                        std::to_string(diagnostic.line) + " [" + diagnostic.keyword +
                        "]: " + diagnostic.message);
    }

    std::shared_ptr<const SharedVehicleDefinition> shared = std::move(definition);
    cache.emplace(key, shared);
    return shared;
}

void selectRuntimeRegistration(VehicleConfig& configuration, const VehiclePlacement& placement) {
    if (const char* overrideValue = openbus::getEnvironment("OPENBUS_REGISTRATION");
        overrideValue != nullptr && *overrideValue != '\0') {
        configuration.selectedRegistration = overrideValue;
        return;
    }

    const std::size_t registrationCount = registrationOptionCount(configuration);
    if (configuration.registrationFree && registrationCount > 0) {
        std::size_t selectedIndex = 0;
        if (const char* indexValue = openbus::getEnvironment("OPENBUS_REGISTRATION_INDEX");
            indexValue != nullptr && *indexValue != '\0') {
            try {
                selectedIndex = std::stoull(indexValue);
            } catch (const std::exception&) {
                selectedIndex = 0;
            }
        }
        selectRegistrationAtIndex(configuration, selectedIndex);
        return;
    }

    if (configuration.registrationAutomatic) {
        // Keep automatic numbers repeatable for a vehicle placement while avoiding
        // process-global random state. The explicit override remains available for
        // multiplayer/replay workflows that need a prescribed registration.
        std::string seed = configuration.sourcePath.generic_string();
        seed += ':' + std::to_string(placement.position[0]);
        seed += ':' + std::to_string(placement.position[1]);
        seed += ':' + std::to_string(placement.position[2]);
        seed += ':' + std::to_string(placement.yawDegrees);
        std::uint32_t hash = 2166136261U;
        for (const unsigned char character : seed) {
            hash ^= character;
            hash *= 16777619U;
        }
        std::ostringstream generated;
        generated << configuration.registrationPrefix << std::setfill('0') << std::setw(3)
                  << (hash % 1000U);
        configuration.selectedRegistration = generated.str();
    }
}
