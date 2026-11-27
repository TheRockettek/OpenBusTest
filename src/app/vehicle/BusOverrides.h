#pragma once

#include "config/ModelConfigTypes.h"
#include "config/VehicleConfigLoader.h"

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace openbus::app {

enum class BusOverrideScope { Model, BusConfiguration, Appearance };

struct BusOverrideIdentity {
    std::string modelKey;
    std::string busConfigurationKey;
    std::string appearanceKey;
};

struct BusLightPoseOverride {
    bool enabled = true;
    std::array<double, 3> positionOffset = {};
    std::array<double, 3> rotationDegrees = {};
};

struct BusLightCopyOverride {
    std::string id;
    std::string sourceId;
    BusLightPoseOverride pose;
};

struct BusCameraOverride {
    std::array<double, 3> positionOffset = {};
    double panOffsetDegrees = 0.0;
    double tiltOffsetDegrees = 0.0;
    double orbitDistanceOffset = 0.0;
    std::optional<double> fieldOfView;
};

struct BusFieldOfViewOverride {
    std::optional<double> defaultDegrees;
    std::optional<double> minimumDegrees;
    std::optional<double> maximumDegrees;
};

struct BusOverrideRecord {
    BusOverrideScope scope = BusOverrideScope::Model;
    std::string targetKey;
    std::unordered_map<std::string, BusLightPoseOverride> lights;
    std::vector<BusLightCopyOverride> copies;
    std::unordered_map<std::string, BusCameraOverride> cameras;
    BusFieldOfViewOverride fieldOfView;
};

struct BusOverrides {
    std::vector<BusOverrideRecord> records;
};

[[nodiscard]] std::filesystem::path busOverridesPreferencesPath();
[[nodiscard]] std::string busOverridePathKey(const std::filesystem::path& path);
[[nodiscard]] BusOverrides loadBusOverrides(const std::filesystem::path& path);
void saveBusOverrides(const std::filesystem::path& path, const BusOverrides& overrides);
[[nodiscard]] const BusOverrideRecord* findBusOverride(const BusOverrides& overrides,
                                                       const BusOverrideIdentity& identity);
[[nodiscard]] BusOverrideRecord& getOrCreateBusOverride(BusOverrides& overrides,
                                                        BusOverrideScope scope,
                                                        const BusOverrideIdentity& identity);
[[nodiscard]] std::string busOverrideScopeName(BusOverrideScope scope);
[[nodiscard]] std::string busOverrideTargetKey(BusOverrideScope scope,
                                               const BusOverrideIdentity& identity);
[[nodiscard]] std::string busOverrideCameraId(const VehicleCamera& camera, std::size_t cameraIndex,
                                              const std::vector<VehicleCamera>& cameras);
[[nodiscard]] std::string busOverrideLightId(std::string_view kind, std::size_t index);
void applyBusLightPoseOverride(ModelInteriorLight& light, const BusLightPoseOverride& override);
void applyBusLightPoseOverride(ModelEnhancedLight& light, const BusLightPoseOverride& override);
void applyBusLightPoseOverride(ModelSpotlight& light, const BusLightPoseOverride& override);

} // namespace openbus::app
