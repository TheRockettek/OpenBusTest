#pragma once

// Parsed, immutable vehicle definitions shared between vehicles that use the
// same .bus/.ovh and model CFG pair, plus per-placement setup helpers.

#include "config/VehicleConfigLoader.h"
#include "core/BusTypes.h"
#include "render/BusModelLoader.h"

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

struct SharedVehicleDefinition {
    std::string cacheKey;
    std::filesystem::path modelConfigPath;
    std::filesystem::path modelRoot;
    VehicleConfig vehicleConfiguration;
    openbus::rendering::BusModelLoadResult modelConfiguration;
    std::vector<std::string> modelNumericVariables;
    std::vector<std::string> modelStringVariables;
};

// Thread-safe; caches by path spelling and kind, not file contents. Different spellings
// may load separately, and changes to existing files do not invalidate cached definitions.
[[nodiscard]] std::shared_ptr<const SharedVehicleDefinition>
sharedVehicleDefinition(const std::filesystem::path& busConfigPath,
                        const std::filesystem::path& modelConfigPath, VehicleFileKind configKind);

void selectRuntimeRegistration(VehicleConfig& configuration, const VehiclePlacement& placement);
