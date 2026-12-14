#include "app/RenderLoopInternal.h"

#include "app/traffic/RenderLoopRailTrafficInternal.h"
#include "app/vehicle/VehicleDefinition.h"
#include "core/AssetPath.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace {

std::optional<std::filesystem::path> existingRailAsset(const std::filesystem::path& omsiRoot,
                                                       std::string value, bool trainConsist) {
    std::replace(value.begin(), value.end(), '\\', '/');
    const std::filesystem::path relativePath = openbus::pathFromUtf8(value);
    std::vector<std::filesystem::path> candidates{omsiRoot / relativePath};
    const std::string normalized =
        openbus::app::rail_internal::lowercaseRailPath(relativePath.generic_string());
    if (trainConsist && normalized.rfind("trains/", 0) != 0) {
        candidates.push_back(omsiRoot / "Trains" / relativePath);
    } else if (!trainConsist && normalized.rfind("vehicles/", 0) != 0) {
        candidates.push_back(omsiRoot / "Vehicles" / relativePath);
    }

    for (const std::filesystem::path& candidate : candidates) {
        const std::filesystem::path resolved =
            openbus::assets::resolveCaseInsensitivePath(candidate);
        std::error_code error;
        if (std::filesystem::is_regular_file(resolved, error) && !error) {
            return resolved;
        }
    }
    return std::nullopt;
}

} // namespace

void RenderLoop::RegisterAiRailTraffic(const openbus::map::MapAiTrafficData& traffic) {
    std::unordered_set<Vehicle*> oldRailVehicles;
    for (const RailTrafficTrain& train : railTrafficTrains_) {
        for (const RailTrafficUnit& unit : train.units) {
            if (unit.vehicle != nullptr) {
                oldRailVehicles.insert(unit.vehicle);
            }
        }
    }
    std::erase_if(vehicles_, [&](const std::unique_ptr<Vehicle>& vehicle) {
        return oldRailVehicles.contains(vehicle.get());
    });
    railTrafficTrains_.clear();
    pendingRailTrainAssetPaths_ = traffic.trainAssetPaths;
    railTrafficRegistrationPending_ = !pendingRailTrainAssetPaths_.empty();
    updateRailTraffic(0.0);
}

void RenderLoop::updateRailTraffic(double elapsedSeconds) {
    if (mapRenderer_ == nullptr) {
        return;
    }

    if (railTrafficRegistrationPending_) {
        if (!mapRenderer_->railTrafficLaneNetworkReady()) {
            return;
        }
        railTrafficRegistrationPending_ = false;
        const auto railEntries = mapRenderer_->railEntryLanes();
        if (railEntries.empty()) {
            gameLog.Warning(
                "AI rail vehicles were listed for this map, but the rail route graph has no entry "
                "lanes.");
        } else {
            std::unordered_set<std::string> registeredConsists;
            for (const std::string& trainAssetPath : pendingRailTrainAssetPaths_) {
                if (!railTrafficTrains_.empty()) {
                    gameLog.Warning(
                        "OpenBus rail traffic currently admits one AI consist because train "
                        "service scheduling is not implemented; additional train references are "
                        "not spawned.");
                    break;
                }
                const std::string pathKey =
                    openbus::app::rail_internal::lowercaseRailPath(trainAssetPath);
                if (!registeredConsists.insert(pathKey).second) {
                    continue;
                }
                const auto trainPath =
                    existingRailAsset(mapRenderer_->omsiRoot(), trainAssetPath, true);
                if (!trainPath || openbus::app::rail_internal::lowercaseRailPath(
                                      trainPath->extension().string()) != ".zug") {
                    gameLog.Warning("AI rail consist is missing or is not a .zug file: " +
                                    trainAssetPath);
                    continue;
                }

                try {
                    const openbus::map::MapTrainConsistDefinition consist =
                        openbus::map::loadMapTrainConsistDefinition(*trainPath);
                    bool hasUnsupportedConsistData = false;
                    for (const ConfigurationDiagnostic& diagnostic : consist.diagnostics.entries) {
                        gameLog.Warning("AI rail consist has invalid data at line " +
                                        std::to_string(diagnostic.line) + " [" +
                                        diagnostic.keyword + "]: " + diagnostic.message + " (" +
                                        trainPath->string() + ")");
                        hasUnsupportedConsistData = true;
                    }
                    for (const openbus::map::MapOpaqueSection& section :
                         consist.unsupportedSections) {
                        gameLog.Warning("AI rail consist contains unsupported section [" +
                                        section.keyword + "] at line " +
                                        std::to_string(section.sectionLine) + " (" +
                                        trainPath->string() + ")");
                        hasUnsupportedConsistData = true;
                    }
                    if (hasUnsupportedConsistData) {
                        continue;
                    }
                    if (consist.entries.empty()) {
                        gameLog.Warning("AI rail consist has no usable vehicle entries: " +
                                        trainPath->string());
                        continue;
                    }

                    struct PreparedUnit {
                        std::filesystem::path configurationPath;
                        std::shared_ptr<const SharedVehicleDefinition> definition;
                        double lengthMeters = 0.0;
                        std::optional<int> flagValue;
                    };
                    std::vector<PreparedUnit> preparedUnits;
                    preparedUnits.reserve(consist.entries.size());
                    double consistSpanMeters = 0.0;
                    constexpr double spacingGapMeters = 0.25;
                    bool validConsist = true;
                    for (const openbus::map::MapTrainConsistEntry& entry : consist.entries) {
                        if (!entry.assetPath) {
                            gameLog.Warning("AI rail consist entry is a named reference that "
                                            "OpenBus cannot load: " +
                                            entry.reference);
                            validConsist = false;
                            break;
                        }
                        const auto vehiclePath =
                            existingRailAsset(mapRenderer_->omsiRoot(), *entry.assetPath, false);
                        if (!vehiclePath) {
                            gameLog.Warning("AI rail consist vehicle is missing: " +
                                            *entry.assetPath);
                            validConsist = false;
                            break;
                        }
                        const std::string extension =
                            openbus::app::rail_internal::lowercaseRailPath(
                                vehiclePath->extension().string());
                        if (extension != ".ovh" && extension != ".bus") {
                            gameLog.Warning("AI rail consist vehicle has an unsupported "
                                            "configuration extension: " +
                                            vehiclePath->string());
                            validConsist = false;
                            break;
                        }
                        const VehicleFileKind kind =
                            extension == ".ovh" ? VehicleFileKind::Vehicle : VehicleFileKind::Bus;
                        const std::filesystem::path modelConfig =
                            kind == VehicleFileKind::Bus
                                ? modelConfigurationPathForBusFromConfig(*vehiclePath)
                                : modelConfigurationPathForVehicle(*vehiclePath);
                        const auto definition =
                            sharedVehicleDefinition(*vehiclePath, modelConfig, kind);
                        const VehicleConfig& configuration = definition->vehicleConfiguration;
                        if (!configuration.hasBoundingBox || configuration.boundingBox[0] <= 0.0 ||
                            !std::isfinite(configuration.boundingBox[0])) {
                            gameLog.Warning("AI rail vehicle has no valid bounding box: " +
                                            vehiclePath->string());
                            validConsist = false;
                            break;
                        }
                        const std::optional<double> vehicleLength =
                            vehicleLongitudinalFootprintMeters(configuration);
                        if (!vehicleLength) {
                            gameLog.Warning("AI rail vehicle has an invalid length: " +
                                            vehiclePath->string());
                            validConsist = false;
                            break;
                        }
                        const double length = *vehicleLength;
                        if (!preparedUnits.empty()) {
                            consistSpanMeters += spacingGapMeters;
                        }
                        consistSpanMeters += length;
                        preparedUnits.push_back(
                            {*vehiclePath, definition, length, entry.flagValue});
                    }
                    if (!validConsist || preparedUnits.empty()) {
                        continue;
                    }
                    std::vector<double> unitLengthsMeters;
                    unitLengthsMeters.reserve(preparedUnits.size());
                    for (const PreparedUnit& unit : preparedUnits) {
                        unitLengthsMeters.push_back(unit.lengthMeters);
                    }

                    std::optional<openbus::map::MapTrafficRoute> selectedRoute;
                    constexpr std::size_t maximumEntryCandidates = 16;
                    constexpr std::size_t routeSeedsPerEntry = 4;
                    const std::size_t entryCandidateCount =
                        std::min(maximumEntryCandidates, railEntries.size());
                    for (std::size_t entryIndex = 0; entryIndex < entryCandidateCount;
                         ++entryIndex) {
                        const openbus::map::MapTrafficLaneStart& entry = railEntries[entryIndex];
                        for (std::size_t seed = 0; seed < routeSeedsPerEntry; ++seed) {
                            auto route = mapRenderer_->buildRailRoute(entry.splineId,
                                                                      entry.laneSelector, seed);
                            if (route && route->totalLength > consistSpanMeters + 10.0 &&
                                (!selectedRoute ||
                                 route->totalLength > selectedRoute->totalLength)) {
                                selectedRoute = std::move(route);
                            }
                        }
                    }
                    if (!selectedRoute) {
                        gameLog.Warning("AI rail consist has no rail route long enough to admit "
                                        "its vehicles: " +
                                        trainPath->string());
                        continue;
                    }

                    RailTrafficTrain train;
                    train.motion = openbus::map::makeMapRailConsistMotion(
                        std::move(*selectedRoute), unitLengthsMeters, spacingGapMeters, 18.0, 0.6,
                        1.5);
                    std::vector<Vehicle*> addedVehicles;
                    try {
                        for (std::size_t index = 0; index < preparedUnits.size(); ++index) {
                            const PreparedUnit& prepared = preparedUnits[index];
                            const auto pose =
                                openbus::map::sampleMapRailConsistUnitMotion(train.motion, index);
                            if (!pose) {
                                throw std::runtime_error(
                                    "Could not sample an initial AI rail consist pose");
                            }
                            VehicleSetupOptions setupOptions;
                            setupOptions.vehicleConfigurationPath = prepared.configurationPath;
                            Vehicle* vehicle =
                                AddVehicle(prepared.configurationPath, {},
                                           openbus::app::rail_internal::placementForRailPose(*pose),
                                           {}, true, std::move(setupOptions), false);
                            addedVehicles.push_back(vehicle);
                            vehicle->followsMapTrafficRoute = true;
                            vehicle->mapTrafficTileActive = true;
                            vehicle->trafficRenderPlacement = vehicle->placement;
                            train.units.push_back(
                                {vehicle, prepared.definition->vehicleConfiguration});
                        }
                    } catch (...) {
                        std::erase_if(vehicles_, [&](const std::unique_ptr<Vehicle>& vehicle) {
                            return std::find(addedVehicles.begin(), addedVehicles.end(),
                                             vehicle.get()) != addedVehicles.end();
                        });
                        throw;
                    }
                    if (std::any_of(
                            preparedUnits.begin(), preparedUnits.end(),
                            [](const PreparedUnit& unit) { return unit.flagValue.has_value(); })) {
                        gameLog.Log(
                            LogLevel::Info,
                            "AI rail consist flags are retained but not interpreted by OpenBus; "
                            "its vehicles follow the route in listed order: " +
                                trainPath->string());
                    }
                    gameLog.Log("Registered OpenBus AI rail consist with " +
                                std::to_string(train.units.size()) +
                                " vehicles: " + trainPath->string());
                    railTrafficTrains_.push_back(std::move(train));
                } catch (const std::exception& error) {
                    gameLog.Warning("Could not register AI rail consist '" + trainPath->string() +
                                    "': " + error.what());
                }
            }
        }
    }

    advanceRailTrafficMotion(elapsedSeconds);
}
