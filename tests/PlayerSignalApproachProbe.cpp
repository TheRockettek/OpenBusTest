#include "config/SceneryObjectConfigLoader.h"
#include "render/map/MapRendererInternal.h"

#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

SceneryObjectConfig loadSignalConfiguration(const std::filesystem::path& path) {
    SceneryObjectConfig configuration = loadSceneryObjectFile(path, false);
    require(!configuration.diagnostics.hasErrors(), "signal fixture parses without errors");
    require(configuration.trafficPaths.size() == 1 &&
                configuration.trafficPaths.front().trafficSignal.has_value(),
            "parsed signal schedule is associated with its scenery path");
    require(configuration.trafficPaths.front().trafficSignal->hasConditionalOverrides,
            "parsed conditional stop creates a runtime signal program");
    return configuration;
}

std::vector<openbus::rendering::TrafficPathDebugSegment> makePlayerSignalSegments(
    const SceneryObjectConfig& configuration) {
    auto signal = *configuration.trafficPaths.front().trafficSignal;
    signal.controller = std::make_shared<openbus::map::MapTrafficSignalController>(signal.program);

    openbus::rendering::TrafficPathDebugSegment segment;
    segment.points = {{0.0, 0.0, 0.0}, {0.0, 10.0, 0.0}};
    segment.widthMeters = configuration.trafficPaths.front().widthMeters;
    segment.trafficSignal = std::move(signal);
    return {std::move(segment)};
}

bool playerRequestAtDistance(const SceneryObjectConfig& configuration, double distanceMeters,
                             int* resultingPhase = nullptr) {
    const auto segments = makePlayerSignalSegments(configuration);
    const auto requests = openbus::rendering::map_detail::trafficSignalRequestsForPlayer(
        segments, std::array<double, 2>{0.0, -distanceMeters}, 10.0);
    if (resultingPhase != nullptr) {
        std::vector<std::shared_ptr<openbus::map::MapTrafficSignalController>> controllers{
            segments.front().trafficSignal->controller};
        openbus::map::advanceMapTrafficSignalControllers(controllers, {}, 7.0, 0.0, requests);
        const auto phase = segments.front().trafficSignal->controller->state(0);
        require(phase.has_value(), "runtime signal phase remains available");
        *resultingPhase = *phase;
    }
    return !requests.empty();
}

void verifyThreshold(const SceneryObjectConfig& configuration, double thresholdMeters) {
    int phase = -1;
    require(playerRequestAtDistance(configuration, thresholdMeters, &phase),
            "player request is included at the configured approach-distance boundary");
    require(phase == 0,
            "player request holds the configured conditional signal stop phase");
    require(playerRequestAtDistance(
                configuration, std::nextafter(thresholdMeters, 0.0)),
            "player request is included just inside the configured boundary");
    phase = -1;
    require(!playerRequestAtDistance(
                configuration,
                std::nextafter(thresholdMeters, std::numeric_limits<double>::infinity()), &phase),
            "player request is excluded just outside the configured boundary");
    require(phase == 6,
            "without a player request the configured signal schedule advances past its stop");
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: OpenBusPlayerSignalApproachProbe <configured.sco> <default.sco>\n";
        return 2;
    }
    try {
        const SceneryObjectConfig configured = loadSignalConfiguration(argv[1]);
        const SceneryObjectConfig defaulted = loadSignalConfiguration(argv[2]);
        require(configured.trafficPaths.front().trafficSignal->approachDistanceMeters == 12.5,
                "parsed [approachdist] value reaches the path signal schedule");
        verifyThreshold(configured, 12.5);

        require(!defaulted.trafficPaths.front().trafficSignal->approachDistanceMeters.has_value(),
                "omitted [approachdist] remains unspecified in the parsed schedule");
        verifyThreshold(defaulted, 50.0);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
