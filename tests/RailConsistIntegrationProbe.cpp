#include "app/traffic/RenderLoopRailTrafficInternal.h"
#include "config/VehicleConfigLoader.h"
#include "map/MapConfigLoader.h"
#include "map/traffic/MapRailConsistRuntime.h"
#include "ProbeTempDirectory.h"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void requireNear(double actual, double expected, const char* message) {
    if (std::abs(actual - expected) > 1.0e-6) {
        throw std::runtime_error(message);
    }
}

void writeUtf16Le(const std::filesystem::path& path, const std::string& text) {
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("could not create train consist fixture");
    }
    output.put(static_cast<char>(0xff));
    output.put(static_cast<char>(0xfe));
    for (const unsigned char character : text) {
        output.put(static_cast<char>(character));
        output.put('\0');
    }
}

void writeVehicleConfig(const std::filesystem::path& path, const std::string& boundingBox) {
    std::ofstream output(path);
    if (!output) {
        throw std::runtime_error("could not create rail vehicle fixture");
    }
    output << "[model]\nmodel.cfg\n[boundingbox]\n" << boundingBox;
    if (!output) {
        throw std::runtime_error("could not write rail vehicle fixture");
    }
}

void writeCoupledVehicleConfig(const std::filesystem::path& path, double frontY, double rearY) {
    std::ofstream output(path);
    if (!output) {
        throw std::runtime_error("could not create coupled rail vehicle fixture");
    }
    output << "[model]\nmodel.cfg\n"
           << "[coupling_front]\n0\n"
           << frontY << "\n1\n"
           << "[coupling_back]\n0\n"
           << rearY << "\n1\n";
    if (!output) {
        throw std::runtime_error("could not write coupled rail vehicle fixture");
    }
}

openbus::map::MapTrafficRoute straightRoute(double lengthMeters) {
    using namespace openbus::map;
    MapTrafficRouteSegment segment;
    segment.spline.placement.splineId = 1;
    segment.spline.placement.length = lengthMeters;
    segment.spline.placement.geometryValid = true;
    MapTrafficRoute route;
    route.segments.push_back(std::move(segment));
    route.cumulativeEndDistances.push_back(lengthMeters);
    route.totalLength = lengthMeters;
    return route;
}

void verifyRailPosePlacement() {
    openbus::map::MapTrafficPose pose;
    pose.position = {1.0, 2.0, 3.0};
    pose.headingRadians = 0.0;
    pose.pitchRadians = std::numbers::pi / 4.0;
    pose.rollRadians = -std::numbers::pi / 6.0;

    const VehiclePlacement placement = openbus::app::rail_internal::placementForRailPose(pose);
    require(placement.position == pose.position,
            "rail pose conversion preserves the sampled world position");
    requireNear(placement.yawDegrees, 90.0,
                "rail pose conversion maps heading into vehicle yaw degrees");
    requireNear(placement.pitchDegrees, 45.0,
                "rail pose conversion converts pitch from radians to degrees");
    requireNear(placement.rollDegrees, -30.0,
                "rail pose conversion converts roll from radians to degrees");
}

} // namespace

int main() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_rail_consist_integration_probe", false);
    try {
        const std::filesystem::path vehicleDirectory = root / "vehicles";
        std::filesystem::create_directories(vehicleDirectory);
        writeVehicleConfig(vehicleDirectory / "locomotive.ovh", "2.4\n12.0\n3.2\n0.1\n-0.2\n1.4\n");
        writeCoupledVehicleConfig(vehicleDirectory / "passenger_car.ovh", 4.1, -4.1);

        const std::filesystem::path trainPath = root / "fixture.zug";
        writeUtf16Le(trainPath, "vehicles\\locomotive.ovh\n1\nvehicles\\passenger_car.ovh\n0\n");
        const openbus::map::MapTrainConsistDefinition definition =
            openbus::map::loadMapTrainConsistDefinition(trainPath);
        require(!definition.diagnostics.hasErrors() && definition.entries.size() == 2,
                "train parser loads both ordered consist entries");
        require(definition.entries[0].flagValue == 1 && definition.entries[1].flagValue == 0,
                "train parser preserves raw consist flags without assigning semantics");

        const std::filesystem::path malformedTrainPath = root / "malformed.zug";
        writeUtf16Le(malformedTrainPath, "vehicles\\locomotive.ovh\n");
        const auto malformedDefinition =
            openbus::map::loadMapTrainConsistDefinition(malformedTrainPath);
        require(malformedDefinition.entries.size() == 1 &&
                    !malformedDefinition.entries[0].flagValue &&
                    !malformedDefinition.diagnostics.entries.empty(),
                "incomplete train records retain their line diagnostic");

        const std::filesystem::path unsupportedTrainPath = root / "unsupported.zug";
        writeUtf16Le(unsupportedTrainPath, "vehicles\\locomotive.ovh\n1\n[unsupported]\npayload\n");
        const auto unsupportedDefinition =
            openbus::map::loadMapTrainConsistDefinition(unsupportedTrainPath);
        require(unsupportedDefinition.unsupportedSections.size() == 1 &&
                    unsupportedDefinition.unsupportedSections[0].keyword == "unsupported",
                "unsupported train sections remain identifiable for runtime rejection");

        std::vector<double> vehicleLengths;
        for (const openbus::map::MapTrainConsistEntry& entry : definition.entries) {
            require(entry.assetPath.has_value() && entry.flagValue.has_value(),
                    "each train entry has an asset path and parsed flag");
            const std::filesystem::path vehiclePath = root / *entry.assetPath;
            const VehicleConfig configuration =
                loadVehicleConfig(vehiclePath, VehicleFileKind::Vehicle, false);
            require(!configuration.diagnostics.hasErrors(),
                    "rail vehicle configuration parses without errors");
            if (entry.reference == "vehicles\\passenger_car.ovh") {
                require(!configuration.hasBoundingBox && configuration.frontCouplingPoint &&
                            configuration.rearCouplingPoint,
                        "rail car fixture has couplers but no bounding box");
            }
            const std::optional<double> footprint =
                vehicleLongitudinalFootprintMeters(configuration);
            require(footprint.has_value(),
                    "rail vehicle uses its bounds or complete coupling-anchor span");
            vehicleLengths.push_back(*footprint);
        }
        VehicleConfig incompleteCouplingConfiguration;
        incompleteCouplingConfiguration.frontCouplingPoint = std::array<double, 3>{0.0, 4.0, 0.0};
        require(!vehicleLongitudinalFootprintMeters(incompleteCouplingConfiguration),
                "one coupling anchor is insufficient to infer a rail footprint");
        incompleteCouplingConfiguration.rearCouplingPoint = std::array<double, 3>{0.0, 4.0, 0.0};
        require(!vehicleLongitudinalFootprintMeters(incompleteCouplingConfiguration),
                "coincident coupling anchors do not produce a rail footprint");

        constexpr double spacingGapMeters = 0.25;
        auto motion = openbus::map::makeMapRailConsistMotion(straightRoute(100.0), vehicleLengths,
                                                             spacingGapMeters, 10.0, 2.0, 4.0);
        require(motion.unitDistancesBehindLeadMeters.size() == 2,
                "runtime creates one motion position per parsed consist entry");
        requireNear(vehicleLengths[0], 12.4,
                    "lead footprint includes the configured longitudinal origin offset");
        requireNear(vehicleLengths[1], 8.2,
                    "trailing footprint includes its configured longitudinal origin offset");
        requireNear(motion.unitDistancesBehindLeadMeters[1], 10.55,
                    "runtime preserves parsed order when deriving inter-unit spacing");
        requireNear(motion.leadMotion.distanceMeters, 14.65,
                    "runtime places the lead so the full consist fits on the route");
        openbus::map::advanceMapRailConsistMotion(motion, {1.0, 0.0}, 1.0);
        requireNear(motion.leadMotion.distanceMeters, 15.65,
                    "parsed consist advances through the shared route motion");
        requireNear(motion.wheelTravelDistanceMeters, 1.0,
                    "parsed consist records actual distance for wheel animation");
        verifyRailPosePlacement();
    } catch (...) {
        openbus::probe::removeProbeDirectory(root);
        throw;
    }
    openbus::probe::removeProbeDirectory(root);
    std::cout << "Rail consist parser-to-motion integration passed\n";
    return 0;
}
