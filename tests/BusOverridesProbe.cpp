#include "app/vehicle/BusOverrides.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace {

bool near(double first, double second) {
    return std::abs(first - second) < 1e-9;
}

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

} // namespace

int main() {
    using namespace openbus::app;
    const auto path =
        std::filesystem::temp_directory_path() /
        ("OpenBusBusOverridesProbe-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".json");
    try {
        BusOverrideIdentity identity{"model-config", "bus-config", "paint-key"};
        BusOverrides overrides;

        BusOverrideRecord& model =
            getOrCreateBusOverride(overrides, BusOverrideScope::Model, identity);
        model.lights.emplace("spotlight:0", BusLightPoseOverride{false, {1.0, 0.0, 0.0}, {}});
        model.fieldOfView.defaultDegrees = 72.0;

        BusOverrideRecord& bus =
            getOrCreateBusOverride(overrides, BusOverrideScope::BusConfiguration, identity);
        bus.lights.emplace("enhanced:3", BusLightPoseOverride{true, {0.0, 2.0, 0.0}, {}});
        bus.copies.push_back({"copy-1", "enhanced:3",
                              BusLightPoseOverride{true, {0.0, 0.0, 1.0}, {0.0, 0.0, 15.0}}});

        BusOverrideRecord& appearance =
            getOrCreateBusOverride(overrides, BusOverrideScope::Appearance, identity);
        appearance.cameras.emplace("driver:0",
                                   BusCameraOverride{{0.1, 0.2, 0.3}, 4.0, -2.0, 0.0, 65.0});
        appearance.fieldOfView = {70.0, 30.0, 110.0};

        require(findBusOverride(overrides, identity) == &appearance,
                "appearance scope did not take precedence");
        saveBusOverrides(path, overrides);
        const BusOverrides loaded = loadBusOverrides(path);
        require(loaded.records.size() == 3, "record count changed after JSON round trip");
        const BusOverrideRecord* resolved = findBusOverride(loaded, identity);
        require(resolved != nullptr && resolved->scope == BusOverrideScope::Appearance,
                "scope resolution changed after JSON round trip");
        require(resolved->cameras.size() == 1 &&
                    near(resolved->cameras.at("driver:0").fieldOfView.value_or(0.0), 65.0),
                "camera override changed after JSON round trip");

        identity.appearanceKey.clear();
        require(busOverrideTargetKey(BusOverrideScope::Appearance, identity).empty(),
                "appearance scope accepted an empty appearance identity");
        resolved = findBusOverride(loaded, identity);
        require(resolved != nullptr && resolved->scope == BusOverrideScope::BusConfiguration,
                "bus configuration scope did not fall back correctly");
        identity.busConfigurationKey.clear();
        resolved = findBusOverride(loaded, identity);
        require(resolved != nullptr && resolved->scope == BusOverrideScope::Model,
                "model scope did not fall back correctly");

        ModelSpotlight spotlight;
        spotlight.parameters[0] = 2.0;
        spotlight.parameters[1] = 3.0;
        spotlight.parameters[2] = 4.0;
        spotlight.parameters[4] = 1.0;
        applyBusLightPoseOverride(spotlight,
                                  BusLightPoseOverride{true, {0.5, -1.0, 2.0}, {0.0, 0.0, 90.0}});
        require(near(spotlight.parameters[0], 2.5) && near(spotlight.parameters[1], 2.0) &&
                    near(spotlight.parameters[2], 6.0),
                "spotlight position offset was not applied");
        require(near(spotlight.parameters[3], -1.0) && near(spotlight.parameters[4], 0.0),
                "spotlight rotation was not applied in local coordinates");

        bool rejectedInvalidJson = false;
        {
            std::ofstream invalid(path, std::ios::binary | std::ios::trunc);
            invalid << "{\"version\":99,\"records\":[]}";
        }
        try {
            static_cast<void>(loadBusOverrides(path));
        } catch (const std::runtime_error&) {
            rejectedInvalidJson = true;
        }
        require(rejectedInvalidJson, "unsupported JSON version was accepted");
        std::filesystem::remove(path);
        std::cout << "Bus Overrides persistence and pose checks passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::error_code ignored;
        std::filesystem::remove(path, ignored);
        std::cerr << "Bus Overrides probe failed: " << error.what() << '\n';
        return 1;
    }
}
