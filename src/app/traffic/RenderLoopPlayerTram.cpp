#include "app/runtime/RenderLoopInternal.h"

#include "app/traffic/RenderLoopRailTrafficInternal.h"
#include "app/vehicle/VehicleDefinition.h"
#include "core/AssetPath.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

std::optional<SpawnTramRequest> RenderLoop::consumeSpawnTramRequest() {
    if (!spawnTramRequestPending_) {
        return std::nullopt;
    }
    spawnTramRequestPending_ = false;
    const std::string path(tramConfigurationPathInput_.data());
    if (path.empty()) {
        playerTramError_ = "Enter an .ovh vehicle configuration path.";
        return std::nullopt;
    }
    return SpawnTramRequest{path};
}

void RenderLoop::SpawnPlayerTram(const std::string& configurationPath) {
    playerTramError_.clear();
    if (playerTramVehicle_ != nullptr || playerVehicle_ != nullptr || mapBusVehicle_ != nullptr) {
        throw std::logic_error("A player rail vehicle cannot be loaded while another player "
                               "vehicle is active");
    }
    if (mapRenderer_ == nullptr || !mapRenderer_->railTrafficLaneNetworkReady()) {
        throw std::logic_error("The map rail route network is not ready");
    }
    try {
        std::string normalizedPath = configurationPath;
        std::replace(normalizedPath.begin(), normalizedPath.end(), '\\', '/');
        std::filesystem::path requestedPath = openbus::pathFromUtf8(normalizedPath);
        if (!requestedPath.is_absolute()) {
            requestedPath = vehiclesDirectory_ / requestedPath;
        }
        const std::filesystem::path resolvedPath =
            openbus::assets::resolveCaseInsensitivePath(requestedPath);
        std::error_code fileError;
        if (openbus::app::rail_internal::lowercaseRailPath(resolvedPath.extension().string()) !=
                ".ovh" ||
            !std::filesystem::is_regular_file(resolvedPath, fileError) || fileError) {
            throw std::invalid_argument(
                "Player tram configuration must be an existing .ovh file: " + configurationPath);
        }

        const auto definition = sharedVehicleDefinition(
            resolvedPath, modelConfigurationPathForVehicle(resolvedPath), VehicleFileKind::Vehicle);
        const VehicleConfig& configuration = definition->vehicleConfiguration;
        if (!configuration.hasBoundingBox || configuration.boundingBox[0] <= 0.0 ||
            !std::isfinite(configuration.boundingBox[0])) {
            throw std::runtime_error("Player tram has no valid vehicle bounding box: " +
                                     resolvedPath.string());
        }
        const std::optional<double> vehicleLength =
            vehicleLongitudinalFootprintMeters(configuration);
        if (!vehicleLength) {
            throw std::runtime_error("Player tram has an invalid longitudinal footprint: " +
                                     resolvedPath.string());
        }

        const auto railEntries = mapRenderer_->railEntryLanes();
        if (railEntries.empty()) {
            throw std::runtime_error("The map rail route network has no entry lanes");
        }
        std::optional<openbus::map::MapTrafficRoute> selectedRoute;
        constexpr std::size_t maximumEntryCandidates = 16;
        constexpr std::size_t routeSeedsPerEntry = 4;
        constexpr double routeClearanceMeters = 10.0;
        const double vehicleLengthMeters = *vehicleLength;
        const double minimumRouteLength = vehicleLengthMeters + routeClearanceMeters;
        const std::size_t entryCandidateCount =
            std::min(maximumEntryCandidates, railEntries.size());
        for (std::size_t entryIndex = 0; entryIndex < entryCandidateCount; ++entryIndex) {
            const openbus::map::MapTrafficLaneStart& entry = railEntries[entryIndex];
            for (std::size_t seed = 0; seed < routeSeedsPerEntry; ++seed) {
                auto route = mapRenderer_->buildRailRoute(entry.splineId, entry.laneSelector, seed);
                if (route && route->totalLength > minimumRouteLength &&
                    (!selectedRoute || route->totalLength > selectedRoute->totalLength)) {
                    selectedRoute = std::move(route);
                }
            }
        }
        if (!selectedRoute) {
            throw std::runtime_error("No rail route is long enough to fit the tram and stopping "
                                     "clearance");
        }

        const double endpointMarginMeters = selectedRoute->closed ? 0.0 : vehicleLengthMeters * 0.5;
        auto motion = openbus::map::makeMapRailVehicleMotion(std::move(*selectedRoute), 15.0, 0.8,
                                                             2.0, endpointMarginMeters);
        motion.distanceMeters = endpointMarginMeters;
        const auto initialPose = openbus::map::sampleMapRailVehicleMotion(motion);
        if (!initialPose) {
            throw std::runtime_error("Could not sample the initial player tram route pose");
        }
        VehicleSetupOptions setupOptions;
        setupOptions.vehicleConfigurationPath = resolvedPath;
        Vehicle* vehicle = AddVehicle(
            resolvedPath, {}, openbus::app::rail_internal::placementForRailPose(*initialPose), {},
            false, std::move(setupOptions), false);
        vehicle->followsMapTrafficRoute = true;
        vehicle->mapTrafficTileActive = true;
        vehicle->trafficRenderPlacement = vehicle->placement;
        playerTramVehicle_ = vehicle;
        playerTramConfiguration_ = configuration;
        playerTramMotion_ = std::move(motion);
        playerTramDriving_ = true;
    } catch (const std::exception& error) {
        playerTramError_ = error.what();
        throw;
    }
}

void RenderLoop::SetPlayerTramDriving(bool driving) {
    if (playerTramVehicle_ == nullptr || !playerTramMotion_) {
        throw std::logic_error("No player rail vehicle is loaded");
    }
    playerTramDriving_ = driving && !playerTramMotion_->finished;
}

void RenderLoop::updatePlayerTram(openbus::map::MapRailVehicleControl control,
                                  double elapsedSeconds) {
    if (playerTramVehicle_ == nullptr || !playerTramMotion_ || !playerTramConfiguration_) {
        return;
    }
    openbus::map::advanceMapRailVehicleMotion(*playerTramMotion_, control, elapsedSeconds);
    const auto pose = openbus::map::sampleMapRailVehicleMotion(*playerTramMotion_);
    if (!pose) {
        throw std::runtime_error("Could not sample the active player tram route pose");
    }
    VehiclePlacement placement = placementForVehicle(
        *playerTramConfiguration_, openbus::app::rail_internal::placementForRailPose(*pose), false);
    placement.position[2] += playerTramVehicle_->aiDeltaHeight;
    playerTramVehicle_->placement = placement;
    playerTramVehicle_->trafficRenderPlacement = placement;
    playerTramVehicle_->variables.set("velocity", playerTramMotion_->speedMetersPerSecond * 3.6);
    playerTramVehicle_->variables.set("velocity_ground",
                                      playerTramMotion_->speedMetersPerSecond * 3.6);
    playerTramVehicle_->updateTrafficWheelAnimations(playerTramMotion_->distanceMeters, 0.0,
                                                     playerTramMotion_->speedMetersPerSecond);
    if (playerTramMotion_->finished) {
        playerTramDriving_ = false;
    }
}
