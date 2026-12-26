#include "app/runtime/RenderLoopInternal.h"
#include "app/traffic/MapTrafficWorker.h"
#include "app/traffic/PassengerCoinGeometry.h"
#include "app/vehicle/VehicleSpotlight.h"
#include "app/vehicle/VehicleDefinition.h"
#include "app/vehicle/SpotlightShadowScheduling.h"
#include "app/traffic/PassengerMotionKeys.h"
#include "config/HumanConfigLoader.h"
#include "core/AssetPath.h"
#include "core/PerfTrace.h"
#include "render/LightSelectionSettings.h"
#include "render/ReflectionSettings.h"
#include "render/map/MapRenderer.h"
#include "map/geometry/MapSplineProfile.h"
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/camera/DiligentCameraBridge.h"
#include "app/render/DiligentFrameRenderer.h"
#include "app/human/DiligentHumanBridge.h"
#include "app/map/DiligentMapBridge.h"
#include "app/window/DiligentWindowBridge.h"
#include "app/vehicle/DiligentVehicleBridge.h"
#include "app/vehicle/DiligentVehicleSceneBridge.h"
#include "render/diligent/DiligentMapTileAsset.h"
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <numbers>
namespace {
VehicleFileKind vehicleFileKindForConfig(const std::filesystem::path& configPath) {
    std::string extension = configPath.extension().string();
    std::transform(
        extension.begin(), extension.end(), extension.begin(),
        [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return extension == ".ovh" ? VehicleFileKind::Vehicle : VehicleFileKind::Bus;
}

double calculateTrafficMinimumTurnRadius(const VehicleConfig& configuration, bool isBus) {
    double turnRadius = configuration.inverseMinimumTurnRadius > 0.0
                            ? 1.0 / configuration.inverseMinimumTurnRadius
                            : (isBus ? 10.0 : 4.5);
    if (configuration.inverseMinimumTurnRadius <= 0.0 && configuration.axles.size() >= 2) {
        const auto [rear, front] = std::minmax_element(
            configuration.axles.begin(), configuration.axles.end(),
            [](const auto& a, const auto& b) { return a.position < b.position; });
        turnRadius = std::max(turnRadius, (front->position - rear->position) /
                                              std::tan(35.0 * std::numbers::pi / 180.0));
    }
    return turnRadius;
}

} // namespace

Vehicle* RenderLoop::AddVehicle(const std::filesystem::path& vehicleConfigPath,
                                const std::filesystem::path& modelConfigPath,
                                const VehiclePlacement& placement, ModelLoadingPolicy loadingPolicy,
                                bool isAiVehicle, VehicleSetupOptions setupOptions,
                                bool configurePlayerView) {
    TraceScope trace("startup", "RenderLoop::AddVehicle");
    const std::filesystem::path resolvedVehicleConfigPath =
        busConfigurationPathFor(vehicleConfigPath);
    const VehicleFileKind configKind = vehicleFileKindForConfig(resolvedVehicleConfigPath);
    const std::filesystem::path resolvedModelConfigPath =
        modelConfigPath.empty()
            ? (configKind == VehicleFileKind::Bus
                   ? modelConfigurationPathForBus(resolvedVehicleConfigPath)
                   : modelConfigurationPathForVehicle(resolvedVehicleConfigPath))
            : (configKind == VehicleFileKind::Bus
                   ? modelConfigurationPathForBus(resolvedVehicleConfigPath, modelConfigPath)
                   : modelConfigurationPathForVehicle(resolvedVehicleConfigPath, modelConfigPath));
    std::shared_ptr<const SharedVehicleDefinition> definition;
    {
        TraceScope definitionTrace("startup", "RenderLoop::AddVehicle.sharedDefinition");
        definition =
            sharedVehicleDefinition(resolvedVehicleConfigPath, resolvedModelConfigPath, configKind);
    }
    const VehicleConfig& vehicleConfiguration = definition->vehicleConfiguration;
    setupOptions.vehicleConfigurationPath = resolvedVehicleConfigPath;
    const openbus::app::BusOverrideIdentity overrideIdentity{
        openbus::app::busOverridePathKey(definition->modelConfigPath),
        openbus::app::busOverridePathKey(vehicleConfiguration.sourcePath),
        setupOptions.appearanceKey};
    const openbus::app::BusOverrideRecord* overrideRecord =
        openbus::app::findBusOverride(busOverrides_, overrideIdentity);
    if (overrideRecord != nullptr) {
        setupOptions.busOverride =
            std::make_shared<const openbus::app::BusOverrideRecord>(*overrideRecord);
    } else {
        setupOptions.busOverride.reset();
    }
    if (!isAiVehicle && configurePlayerView) {
        vehicleCameras_.clear();
        trafficReflectionViewsByIndex_.clear();
        trafficReflectionCameraViews_.clear();
        for (const VehicleCamera& camera : vehicleConfiguration.cameras) {
            if (camera.kind == VehicleCameraKind::Driver ||
                camera.kind == VehicleCameraKind::Passenger ||
                camera.kind == VehicleCameraKind::Reflexion ||
                camera.kind == VehicleCameraKind::Reflexion2) {
                vehicleCameras_.push_back(camera);
            }
        }
        defaultFieldOfViewDegrees_ = openbus::app::DEFAULT_FIELD_OF_VIEW;
        minimumFieldOfViewDegrees_ = openbus::app::MIN_FIELD_OF_VIEW;
        maximumFieldOfViewDegrees_ = openbus::app::MAX_FIELD_OF_VIEW;
        if (overrideRecord != nullptr) {
            applyBusOverrideCameras(*overrideRecord);
        }
        vehicleScheduleViews_ = vehicleConfiguration.scheduleViews;
        vehicleTicketSellingViews_ = vehicleConfiguration.ticketSellingViews;
        if (!vehicleCameras_.empty()) {
            int driverIndex = 0;
            int selectedCamera = -1;
            for (std::size_t index = 0; index < vehicleCameras_.size(); ++index) {
                if (vehicleCameras_[index].kind != VehicleCameraKind::Driver) {
                    continue;
                }
                if (driverIndex == vehicleConfiguration.standardDriverCamera) {
                    selectedCamera = static_cast<int>(index);
                    break;
                }
                ++driverIndex;
            }
            cameraView_ = selectedCamera >= 0 ? selectedCamera + 1 : 1;
            reflectionReferenceCamera_ = selectedCamera;
            for (std::size_t index = 0;
                 reflectionReferenceCamera_ < 0 && index < vehicleCameras_.size(); ++index) {
                if (vehicleCameras_[index].kind == VehicleCameraKind::Driver) {
                    reflectionReferenceCamera_ = static_cast<int>(index);
                }
            }
        }
    }
    const double modelOffsetZ = -vehicleConfiguration.centerOfGravityHeight;
    std::unique_ptr<Vehicle> model;
    {
        TraceScope vehicleTrace("startup", "RenderLoop::AddVehicle.constructVehicle");
        model = std::make_unique<Vehicle>(
            definition, placementForVehicle(vehicleConfiguration, placement, isAiVehicle),
            modelOffsetZ, loadingPolicy, *assetRequestManager_, simulationState_, soundEngine_,
            soundViewpoint_, isAiVehicle, false, std::move(setupOptions),
            configKind == VehicleFileKind::Bus, activeGraphicsPreferences_.vehicleTextureScale,
            activeGraphicsPreferences_.vehicleFrustumCulling);
    }
    Vehicle* result = model.get();
    vehicles_.push_back(std::move(model));
    return result;
}

void RenderLoop::RemoveCoupledVehicle(Vehicle* vehicle) {
    if (vehicle == nullptr) {
        return;
    }
    if (vehicle == playerVehicle_ || vehicle == mapBusVehicle_ || vehicle->followsMapTrafficRoute) {
        throw std::invalid_argument(
            "Coupled-section removal cannot remove a player or map-traffic vehicle");
    }
    const auto found = std::find_if(vehicles_.begin(), vehicles_.end(),
                                    [vehicle](const std::unique_ptr<Vehicle>& candidate) {
                                        return candidate.get() == vehicle;
                                    });
    if (found == vehicles_.end()) {
        throw std::invalid_argument("Coupled-section vehicle is not owned by the render loop");
    }
    vehicles_.erase(found);
}

void RenderLoop::RegisterPlayerTimetableRoutes(const openbus::map::MapAiTrafficData& traffic,
                                               double scheduledHumanScale) {
    if (!mapRenderer_) {
        throw std::logic_error("Cannot register player timetable routes before loading a map");
    }
    passengerTimetableCourses_ = traffic.timetableCourses;
    playerTimetableMapKeys_ = openbus::app::scheduledPlayerTimetableKeys(traffic);
    const auto report = passengerNetwork_.registerTimetables(
        traffic, openbus::map::mapScheduledPassengerQueueSize(4, scheduledHumanScale),
        [&](const openbus::map::MapTrafficPassengerStop& stop) {
            return mapRenderer_->timetableStopPose(stop.splineId, stop.pathIndex,
                                                   stop.splinePositionMeters.value_or(0.0));
        });
    updateAutomaticMapHofSelection();
    playerTimetableCatalog_.invalidate();
    gameLog.Log("Player timetable routes registered from map schedules: " +
                std::to_string(passengerNetwork_.routes.size()) +
                "; courses: " + std::to_string(passengerTimetableCourses_.size()));
    if (report.missingStops != 0) {
        gameLog.Log(
            LogLevel::Info,
            "Player timetable cannot locate " + std::to_string(report.missingStops) + " stops on " +
                std::to_string(report.routesWithMissingStops) + " routes, including " +
                std::to_string(report.routesWithoutStops) +
                " with no located stops; those stops cannot be serviced. Examples: " +
                report.missingExamples +
                (report.routesWithoutStopExamples.empty()
                     ? ""
                     : ". Routes with no located stops: " + report.routesWithoutStopExamples));
    }
    if (report.routesMissingStopDefinitions != 0) {
        gameLog.Warning("Player timetable cannot register " +
                        std::to_string(report.routesMissingStopDefinitions) +
                        " routes with missing or ambiguous stop definitions. Examples: " +
                        report.missingStopDefinitionExamples);
    }
}

std::optional<std::size_t> RenderLoop::playerTimetableRouteIndex(const std::string& key) const {
    return passengerNetwork_.findRouteIndex(key);
}

bool RenderLoop::AddTrafficVehicle(
    int splineId, int pathTypeCode, const std::filesystem::path& busConfigPath,
    std::optional<std::string> driverModelPath, double speedMetersPerSecond,
    ModelLoadingPolicy loadingPolicy, bool isBus, std::size_t laneSelector, std::size_t routeSeed,
    std::vector<double> scheduledDepartureMinutes, std::optional<std::size_t> unscheduledGroupIndex,
    int defaultVehicleType, std::vector<int> requiredRouteSplineIds,
    std::vector<std::optional<std::size_t>> requiredSceneryPathSequence,
    bool stopAtRequiredSequenceEnd, bool allowIntermediarySegmentsBetweenRequired,
    bool allowReverseTraversalForRequired,
    std::vector<openbus::map::MapTrafficPassengerStop> passengerStops,
    std::string timetableLineName, std::string timetableDestinationName,
    std::optional<std::size_t> trafficRuleGroupIndex, bool registerPassengerRouteOnly,
    std::optional<std::size_t> passengerRouteIndex, std::size_t* registeredPassengerRouteIndex,
    bool requireActiveTileSpawnCandidate, std::vector<int> scheduledDepartureProfileIndices,
    std::shared_ptr<const std::vector<openbus::map::MapAiTimetableProfile>> timetableProfiles,
    std::string timetableKey, std::string timetableTripName) {
    TraceScope trace("startup", "RenderLoop::AddTrafficVehicle");
    if (mapRenderer_ == nullptr) {
        throw std::logic_error("Cannot add map traffic before loading a map");
    }
    if (isBus && !registerPassengerRouteOnly &&
        (requiredRouteSplineIds.empty() || !stopAtRequiredSequenceEnd)) {
        throw std::invalid_argument("Scheduled map buses require a complete timetable route ending "
                                    "at its final checkpoint");
    }
    const auto laneStarts =
        isBus ? mapRenderer_->trafficEntryLanes() : mapRenderer_->trafficSpawnLanes();
    const openbus::map::MapTrafficLaneStart requestedStart{splineId, laneSelector};
    const bool isExistingEntry =
        std::find(laneStarts.begin(), laneStarts.end(), requestedStart) != laneStarts.end();
    const auto timetableEntryLanes = isBus && !requiredRouteSplineIds.empty()
                                         ? mapRenderer_->lanesForTimetableEntry(
                                               splineId, requiredSceneryPathSequence.empty()
                                                             ? std::nullopt
                                                             : requiredSceneryPathSequence.front())
                                         : std::vector<openbus::map::MapTrafficLaneStart>{};
    const bool isScheduledTimetableStart =
        std::find(timetableEntryLanes.begin(), timetableEntryLanes.end(), requestedStart) !=
        timetableEntryLanes.end();
    if (pathTypeCode != openbus::map::MAP_SPLINE_PATH_TYPE_ROAD ||
        (!isExistingEntry && !isScheduledTimetableStart)) {
        return false;
    }
    const auto resolvedConfig = busConfigurationPathFor(busConfigPath);
    const VehicleFileKind configKind = vehicleFileKindForConfig(resolvedConfig);
    const std::filesystem::path modelConfig =
        configKind == VehicleFileKind::Bus ? modelConfigurationPathForBusFromConfig(resolvedConfig)
                                           : modelConfigurationPathForVehicle(resolvedConfig);
    std::shared_ptr<const SharedVehicleDefinition> definition;
    {
        TraceScope definitionTrace("startup", "RenderLoop::AddTrafficVehicle.sharedDefinition");
        definition = sharedVehicleDefinition(resolvedConfig, modelConfig, configKind);
    }
    const auto& configuration = definition->vehicleConfiguration;
    if (driverModelPath && !registerPassengerRouteOnly) {
        const std::string configuredPath = *driverModelPath;
        const auto warnDriverOnce = [&](std::string key, std::string message) {
            if (mapTrafficDriverWarningsLogged_.insert(std::move(key)).second) {
                gameLog.Warning(message);
            }
        };
        if (!configuration.driverPosition ||
            !std::isfinite(configuration.driverPosition->seatHeight) ||
            configuration.driverPosition->seatHeight <= 0.0) {
            warnDriverOnce("seat:" + configuredPath + "|" + resolvedConfig.generic_string(),
                           "Map traffic driver model '" + configuredPath +
                               "' has no usable configured driver seat; rendering without a "
                               "driver");
            driverModelPath.reset();
        } else {
            std::string normalizedPath = configuredPath;
            std::replace(normalizedPath.begin(), normalizedPath.end(), '\\', '/');
            const std::filesystem::path resolvedPath = openbus::assets::resolveCaseInsensitivePath(
                mapRenderer_->omsiRoot() / openbus::pathFromUtf8(normalizedPath));
            std::error_code pathError;
            if (!std::filesystem::is_regular_file(resolvedPath, pathError) || pathError) {
                const std::string errorDetail =
                    pathError ? " (" + pathError.message() + ")" : std::string{};
                warnDriverOnce(
                    "file:" + configuredPath,
                    "Map traffic driver model is unavailable: " + resolvedPath.generic_string() +
                        errorDetail + "; rendering without a driver");
                driverModelPath.reset();
            } else {
                driverModelPath = openbus::pathToUtf8(resolvedPath);
            }
        }
    }
    VehicleSetupOptions trafficSetupOptions;
    trafficSetupOptions.vehicleConfigurationPath = resolvedConfig;
    const openbus::app::BusOverrideIdentity trafficOverrideIdentity{
        openbus::app::busOverridePathKey(definition->modelConfigPath),
        openbus::app::busOverridePathKey(configuration.sourcePath),
        {}};
    if (const auto* record =
            openbus::app::findBusOverride(busOverrides_, trafficOverrideIdentity)) {
        trafficSetupOptions.busOverride =
            std::make_shared<const openbus::app::BusOverrideRecord>(*record);
    }
    if (!configuration.hasBoundingBox || configuration.boundingBox[0] <= 0.0 ||
        configuration.boundingBox[1] <= 0.0) {
        throw std::runtime_error("Map traffic requires a valid vehicle bounding box: " +
                                 busConfigPath.string());
    }
    const int vehicleType = isBus ? 2 : configuration.vehicleType.value_or(defaultVehicleType);
    const double turnRadius = calculateTrafficMinimumTurnRadius(configuration, vehicleType == 2);
    if (!isBus && !trafficRuleGroupIndex.has_value()) {
        throw std::invalid_argument("Unscheduled map traffic requires a vehicle-rule group");
    }
    const openbus::map::MapTrafficVehicleFilter vehicleFilter{
        vehicleType, isBus ? std::nullopt : unscheduledGroupIndex, isBus,
        isBus ? std::nullopt : trafficRuleGroupIndex};
    const double routeSearchTurnRadius =
        isBus && !requiredRouteSplineIds.empty() ? 0.0 : turnRadius;
    std::optional<openbus::map::MapTrafficRoute> route;
    {
        TraceScope routeTrace("startup", "RenderLoop::AddTrafficVehicle.buildRoute");
        route = mapRenderer_->buildDrivingRoute(
            splineId, laneSelector, routeSeed, routeSearchTurnRadius, vehicleFilter,
            requiredRouteSplineIds, requiredSceneryPathSequence, stopAtRequiredSequenceEnd,
            allowIntermediarySegmentsBetweenRequired, allowReverseTraversalForRequired);
        if (route) {
            *route = openbus::map::subdivideMapTrafficRoute(*route);
        }
    }
    if (!route) {
        return false;
    }
    auto actor = openbus::map::makeMapTrafficActor(std::move(*route), busConfigPath.string(),
                                                   speedMetersPerSecond, 0.0, false,
                                                   std::move(driverModelPath));
    if (isBus && !registerPassengerRouteOnly) {
        if (scheduledDepartureMinutes.empty()) {
            throw std::invalid_argument("Scheduled map buses require timetable departures");
        }
        if (std::any_of(scheduledDepartureMinutes.begin(), scheduledDepartureMinutes.end(),
                        [](double minute) { return !std::isfinite(minute) || minute < 0.0; })) {
            throw std::invalid_argument("Map bus timetable departures are invalid");
        }
        if (scheduledDepartureProfileIndices.empty()) {
            scheduledDepartureProfileIndices.resize(scheduledDepartureMinutes.size(), 0);
        } else if (scheduledDepartureProfileIndices.size() != scheduledDepartureMinutes.size()) {
            throw std::invalid_argument(
                "Map bus timetable departures and profiles are not aligned");
        }
        std::vector<std::pair<double, int>> scheduledTrips;
        scheduledTrips.reserve(scheduledDepartureMinutes.size());
        for (std::size_t index = 0; index < scheduledDepartureMinutes.size(); ++index) {
            scheduledTrips.emplace_back(scheduledDepartureMinutes[index],
                                        std::max(0, scheduledDepartureProfileIndices[index]));
        }
        std::stable_sort(
            scheduledTrips.begin(), scheduledTrips.end(),
            [](const auto& left, const auto& right) { return left.first < right.first; });
        for (std::size_t index = 0; index < scheduledTrips.size(); ++index) {
            scheduledDepartureMinutes[index] = scheduledTrips[index].first;
            scheduledDepartureProfileIndices[index] = scheduledTrips[index].second;
        }
        if (timetableProfiles) {
            for (const openbus::map::MapAiTimetableProfile& profile : *timetableProfiles) {
                const auto validOffsets = [](const std::vector<double>& offsets) {
                    return std::all_of(offsets.begin(), offsets.end(), [](double seconds) {
                        return std::isfinite(seconds) && seconds >= 0.0;
                    });
                };
                if (profile.arrivalOffsetSeconds.size() != profile.departureOffsetSeconds.size() ||
                    !validOffsets(profile.arrivalOffsetSeconds) ||
                    !validOffsets(profile.departureOffsetSeconds)) {
                    throw std::invalid_argument("Map bus timetable profile times are invalid");
                }
                for (std::size_t station = 0; station < profile.arrivalOffsetSeconds.size();
                     ++station) {
                    if (profile.departureOffsetSeconds[station] <
                        profile.arrivalOffsetSeconds[station]) {
                        throw std::invalid_argument(
                            "Map bus timetable departure offset precedes arrival offset");
                    }
                }
            }
        }
    } else if (!scheduledDepartureMinutes.empty() || !scheduledDepartureProfileIndices.empty() ||
               (timetableProfiles && !timetableProfiles->empty())) {
        throw std::invalid_argument("Only map buses can have timetable departures");
    }
    actor.speedMetersPerSecond = 0.0;
    actor.minimumTurnRadiusMeters = turnRadius;
    actor.vehicleType = vehicleType;
    actor.unscheduledGroupIndex = isBus ? std::nullopt : unscheduledGroupIndex;
    actor.trafficRuleGroupIndex = isBus ? std::nullopt : trafficRuleGroupIndex;
    actor.scheduled = isBus;
    actor.isBus = isBus;
    actor.lengthMeters =
        configuration.boundingBox[1] + 2.0 * std::abs(configuration.boundingBox[4]);
    actor.widthMeters = configuration.boundingBox[0] + 2.0 * std::abs(configuration.boundingBox[3]);
    actor.rearAxleOffsetMeters =
        configuration.axles.empty()
            ? -configuration.boundingBox[1] * 0.3
            : std::min_element(configuration.axles.begin(), configuration.axles.end(),
                               [](const BusAxle& left, const BusAxle& right) {
                                   return left.position < right.position;
                               })
                  ->position;
    std::vector<openbus::map::MapTrafficSpawnCandidate> spawnCandidates;
    if (!isBus) {
        spawnCandidates =
            openbus::map::mapTrafficRouteSpawnCandidates(actor.route, actor.lengthMeters);
        if (spawnCandidates.empty()) {
            return false;
        }
        if (requireActiveTileSpawnCandidate) {
            if (!openbus::map::mapTrafficSpawnCandidatesOverlapActiveTiles(
                    spawnCandidates, mapRenderer_->activeTileCoordinates())) {
                return false;
            }
        }
    }

    const std::optional<openbus::map::MapTrafficPose> pose =
        openbus::map::sampleMapTrafficActorPose(actor, 0.0);
    if (!pose.has_value()) {
        throw std::runtime_error("Could not sample the initial map traffic route pose");
    }
    VehiclePlacement placement;
    placement.position = pose->position;
    placement.yawDegrees = openbus::map::mapTrafficHeadingToVehicleYawDegrees(pose->headingRadians);
    placement.pitchDegrees = pose->pitchRadians * 180.0 / std::numbers::pi;
    placement.rollDegrees = pose->rollRadians * 180.0 / std::numbers::pi;
    const VehiclePlacement configuredPlacement =
        placementForVehicle(configuration, placement, true);
    const double modelOffsetZ = -configuration.centerOfGravityHeight;
    TrafficVehicleState trafficState;
    trafficState.actor = std::move(actor);
    trafficState.workerActorTemplate =
        std::make_shared<const openbus::map::MapTrafficActor>(trafficState.actor);
    if (!isBus) {
        trafficState.spawnCandidates =
            std::make_shared<const std::vector<openbus::map::MapTrafficSpawnCandidate>>(
                std::move(spawnCandidates));
    }
    if (!isBus && (!passengerStops.empty() || registerPassengerRouteOnly)) {
        throw std::invalid_argument("Only scheduled map buses can service passenger stops");
    }
    if (isBus) {
        trafficState.bus = std::make_unique<openbus::app::ScheduledBusState>();
        trafficState.bus->scheduledDepartureMinutes = std::move(scheduledDepartureMinutes);
        trafficState.bus->scheduledDepartureProfileIndices =
            std::move(scheduledDepartureProfileIndices);
        trafficState.bus->timetableProfiles = std::move(timetableProfiles);
        trafficState.bus->timetableKey = timetableKey;
        trafficState.bus->timetableLineName = std::move(timetableLineName);
        trafficState.bus->timetableDestinationName = std::move(timetableDestinationName);
        auto mappedStops = openbus::app::mapPassengerStopsToTrafficRoute(
            trafficState.actor.route, std::move(passengerStops),
            [&](const openbus::map::MapTrafficPassengerStop& stop) {
                gameLog.Warning(
                    "Scheduled passenger stop could not be matched to the bus route; "
                    "stopId=" +
                    std::to_string(stop.stopId) + " spline=" + std::to_string(stop.splineId) +
                    " path=" + std::to_string(stop.pathIndex) + " bus=" + busConfigPath.string());
            });
        if (!mappedStops.empty()) {
            trafficState.bus->timetableTerminusIndex = static_cast<int>(mappedStops.size() - 1);
        }
        if (!registerPassengerRouteOnly && passengerRouteIndex && !mappedStops.empty()) {
            if (*passengerRouteIndex >= passengerNetwork_.routes.size()) {
                throw std::invalid_argument("Passenger route catalog index is out of range");
            }
            trafficState.bus->passengerStops = openbus::app::PassengerStops::shareIfEqual(
                std::move(mappedStops), passengerNetwork_.routes[*passengerRouteIndex].stops);
        } else {
            trafficState.bus->passengerStops = openbus::app::PassengerStops(std::move(mappedStops));
        }
        if (registerPassengerRouteOnly) {
            if (!isBus || trafficState.bus->passengerStops.empty()) {
                throw std::invalid_argument(
                    "Passenger-route-only registration requires a bus route with stops and no "
                    "scheduled vehicle departures");
            }
            const std::size_t routeIndex = passengerNetwork_.routes.size();
            passengerNetwork_.routes.push_back({trafficState.workerActorTemplate,
                                                trafficState.bus->passengerStops,
                                                trafficState.bus->timetableKey,
                                                trafficState.bus->timetableLineName,
                                                trafficState.bus->timetableDestinationName,
                                                std::move(timetableTripName),
                                                {},
                                                {}});
            playerTimetableCatalog_.invalidate();
            if (registeredPassengerRouteIndex != nullptr) {
                *registeredPassengerRouteIndex = routeIndex;
            }
            trafficState.bus->passengerRouteIndex = routeIndex;
            passengerNetwork_.initializeQueues(trafficState.bus->passengerStops.values());
            return true;
        }
        if (isBus && !trafficState.bus->passengerStops.empty()) {
            if (passengerRouteIndex) {
                trafficState.bus->passengerRouteIndex = passengerRouteIndex;
            } else {
                trafficState.bus->passengerRouteIndex = passengerNetwork_.routes.size();
                passengerNetwork_.routes.push_back({trafficState.workerActorTemplate,
                                                    trafficState.bus->passengerStops,
                                                    trafficState.bus->timetableKey,
                                                    trafficState.bus->timetableLineName,
                                                    trafficState.bus->timetableDestinationName,
                                                    std::move(timetableTripName),
                                                    {},
                                                    {}});
                playerTimetableCatalog_.invalidate();
            }
        }
        passengerNetwork_.initializeQueues(trafficState.bus->passengerStops.values());
    }
    if (isBus) {
        trafficState.bus->nextScheduledDepartureIndex = openbus::map::mapTrafficNextDepartureIndex(
            trafficFleet_.mapTrafficStartHour, 0.0, trafficState.bus->scheduledDepartureMinutes);
        trafficState.bus->nextScheduledDepartureElapsedSeconds =
            openbus::map::mapTrafficNextDepartureElapsedSeconds(
                trafficFleet_.mapTrafficStartHour, 0.0,
                trafficState.bus
                    ->scheduledDepartureMinutes[trafficState.bus->nextScheduledDepartureIndex]);
    }
    AssetRequestManager* const assetRequests = assetRequestManager_.get();
    SimulationState* const simulationState = &simulationState_;
    SoundEngine* const soundEngine = &soundEngine_;
    openbus::rendering::ViewpointContext* const soundViewpoint = &soundViewpoint_;
    if (isBus && configuration.rearCouplingReference) {
        try {
            const BusConfiguration frontBusConfiguration =
                loadBusConfiguration(resolvedConfig, modelConfig);
            const std::filesystem::path rearConfigPath =
                busConfigurationPathFor(configuration.rearCouplingReference->vehicleConfigPath);
            const std::filesystem::path rearModelConfigPath =
                modelConfigurationPathForBusFromConfig(rearConfigPath);
            const auto rearDefinition =
                sharedVehicleDefinition(rearConfigPath, rearModelConfigPath, VehicleFileKind::Bus);
            const BusConfiguration rearBusConfiguration =
                loadBusConfiguration(rearConfigPath, rearModelConfigPath);
            const VehicleConfig& rearVehicleConfiguration = rearDefinition->vehicleConfiguration;
            if (!frontBusConfiguration.rearCouplingPoint.has_value() ||
                !rearBusConfiguration.frontCouplingPoint.has_value() ||
                !rearBusConfiguration.frontCouplingCharacter.has_value() ||
                rearBusConfiguration.frontCouplingCharacter->type != 1 ||
                !rearVehicleConfiguration.hasBoundingBox ||
                rearVehicleConfiguration.boundingBox[0] <= 0.0 ||
                rearVehicleConfiguration.boundingBox[1] <= 0.0) {
                gameLog.Warning(
                    "Scheduled map AI bus rear section was not paired: type-1 coupling anchors "
                    "or a valid rear-section footprint are unavailable for " +
                    busConfigPath.string());
            } else {
                trafficState.frontRearCouplingPoint = *frontBusConfiguration.rearCouplingPoint;
                trafficState.coupledFrontCouplingPoint = *rearBusConfiguration.frontCouplingPoint;
                trafficState.actor.articulatedRear = openbus::map::MapTrafficActor::ArticulatedRear{
                    *frontBusConfiguration.rearCouplingPoint,
                    *rearBusConfiguration.frontCouplingPoint,
                    rearVehicleConfiguration.boundingBox[1] +
                        2.0 * std::abs(rearVehicleConfiguration.boundingBox[4]),
                    rearVehicleConfiguration.boundingBox[0] +
                        2.0 * std::abs(rearVehicleConfiguration.boundingBox[3])};
                trafficState.workerActorTemplate =
                    std::make_shared<const openbus::map::MapTrafficActor>(trafficState.actor);
                const VehiclePlacement rearPlacement = articulatedRearPlacement(
                    frontBusConfiguration, configuredPlacement, rearBusConfiguration);
                VehicleSetupOptions rearSetupOptions;
                rearSetupOptions.vehicleConfigurationPath = rearConfigPath;
                const openbus::app::BusOverrideIdentity rearOverrideIdentity{
                    openbus::app::busOverridePathKey(rearDefinition->modelConfigPath),
                    openbus::app::busOverridePathKey(rearVehicleConfiguration.sourcePath),
                    {}};
                if (const auto* record =
                        openbus::app::findBusOverride(busOverrides_, rearOverrideIdentity)) {
                    rearSetupOptions.busOverride =
                        std::make_shared<const openbus::app::BusOverrideRecord>(*record);
                }
                const double rearModelOffsetZ =
                    -rearDefinition->vehicleConfiguration.centerOfGravityHeight;
                trafficState.pendingCoupledVehicle = assetRequests->submit(
                    [rearDefinition, rearPlacement, rearModelOffsetZ, loadingPolicy, assetRequests,
                     simulationState, soundEngine, soundViewpoint,
                     vehicleTextureScale = activeGraphicsPreferences_.vehicleTextureScale,
                     vehicleFrustumCulling = activeGraphicsPreferences_.vehicleFrustumCulling,
                     rearSetupOptions = std::move(rearSetupOptions)]() mutable {
                        return std::make_unique<Vehicle>(
                            rearDefinition, rearPlacement, rearModelOffsetZ, loadingPolicy,
                            *assetRequests, *simulationState, *soundEngine, *soundViewpoint, true,
                            true, std::move(rearSetupOptions), true, vehicleTextureScale,
                            vehicleFrustumCulling);
                    });
                trafficState.hasCoupledVehicle = true;
            }
        } catch (const std::exception& error) {
            gameLog.Warning("Scheduled map AI bus rear section could not be prepared for '" +
                            busConfigPath.string() + "': " + error.what());
        }
    }
    std::future<std::unique_ptr<Vehicle>> pendingVehicle = assetRequests->submit(
        [definition, configuredPlacement, modelOffsetZ, loadingPolicy, assetRequests,
         simulationState, soundEngine, soundViewpoint, isBus,
         trafficSetupOptions = std::move(trafficSetupOptions),
         vehicleTextureScale = activeGraphicsPreferences_.vehicleTextureScale,
         vehicleFrustumCulling = activeGraphicsPreferences_.vehicleFrustumCulling]() mutable {
            return std::make_unique<Vehicle>(
                definition, configuredPlacement, modelOffsetZ, loadingPolicy, *assetRequests,
                *simulationState, *soundEngine, *soundViewpoint, true, true,
                std::move(trafficSetupOptions), isBus, vehicleTextureScale, vehicleFrustumCulling);
        });
    trafficState.pendingVehicle = std::move(pendingVehicle);
    trafficFleet_.vehicles.push_back(std::move(trafficState));
    return true;
}

int RenderLoop::trafficVehicleType(const std::filesystem::path& vehicleConfigPath,
                                   int defaultVehicleType) const {
    if (mapRenderer_ == nullptr) {
        throw std::logic_error("Cannot query map traffic vehicle types before loading a map");
    }
    const auto resolvedConfig = busConfigurationPathFor(vehicleConfigPath);
    const VehicleFileKind configKind = vehicleFileKindForConfig(resolvedConfig);
    const std::filesystem::path modelConfig =
        configKind == VehicleFileKind::Bus ? modelConfigurationPathForBusFromConfig(resolvedConfig)
                                           : modelConfigurationPathForVehicle(resolvedConfig);
    const auto definition = sharedVehicleDefinition(resolvedConfig, modelConfig, configKind);
    return definition->vehicleConfiguration.vehicleType.value_or(defaultVehicleType);
}

void RenderLoop::SetMapTrafficStartHour(double startHour) {
    if (!std::isfinite(startHour) || startHour < 0.0 || startHour >= 24.0) {
        throw std::invalid_argument("Map traffic start hour must be between 0 and 24");
    }
    trafficFleet_.mapTrafficStartHour = startHour;
    trafficFleet_.mapTrafficStartSimulationTime = 0.0;
}

void RenderLoop::SetMapCalendar(int year, int month, int day, double timeSeconds,
                                double simulationTime) {
    if (!std::isfinite(simulationTime) || simulationTime < 0.0) {
        throw std::invalid_argument("Simulation time is invalid");
    }
    simulationState_.sharedVariables().configureSimulationClock(year, month, day, timeSeconds);
    calendarElapsedSeconds_ = 0.0;
    previousCalendarSimulationTime_ = simulationTime;
    hasPreviousCalendarSimulationTime_ = true;
    rebaseMapTrafficClock(simulationTime, simulationTime, timeSeconds / 3600.0);
}

MapCalendarRequest RenderLoop::currentMapCalendar() const {
    const SystemVariables& variables = simulationState_.sharedVariables();
    return {static_cast<int>(variables.get("year")), static_cast<int>(variables.get("month")),
            static_cast<int>(variables.get("day")), variables.get("time")};
}

void RenderLoop::ResetMapClockEpoch(double simulationTime) {
    ResetMapClockEpoch(simulationTime, simulationTime);
}

void RenderLoop::ResetMapClockEpoch(double previousSimulationTime, double newSimulationTime) {
    if (!std::isfinite(previousSimulationTime) || previousSimulationTime < 0.0 ||
        !std::isfinite(newSimulationTime) || newSimulationTime < 0.0) {
        throw std::invalid_argument("Simulation time is invalid");
    }
    const MapCalendarRequest current = currentMapCalendar();
    simulationState_.sharedVariables().configureSimulationClock(current.year, current.month,
                                                                current.day, current.timeSeconds);
    calendarElapsedSeconds_ = 0.0;
    previousCalendarSimulationTime_ = newSimulationTime;
    hasPreviousCalendarSimulationTime_ = true;
    rebaseMapTrafficClock(previousSimulationTime, newSimulationTime,
                          simulationState_.sharedVariables().get("time") / 3600.0);
}

double RenderLoop::mapTrafficElapsedSeconds(double simulationTime) const {
    return std::max(0.0, simulationTime - trafficFleet_.mapTrafficStartSimulationTime);
}

void RenderLoop::rebaseMapTrafficClock(double previousSimulationTime, double newSimulationTime,
                                       double newStartHour) {
    const double previousElapsedSeconds = mapTrafficElapsedSeconds(previousSimulationTime);
    clearPlayerTripAiPolicy();
    for (TrafficVehicleState& state : trafficFleet_.vehicles) {
        if (!state.bus) {
            continue;
        }
        openbus::app::rebaseScheduledBusClock(*state.bus, newStartHour, previousElapsedSeconds);
    }
    trafficFleet_.mapTrafficStartHour = newStartHour;
    trafficFleet_.mapTrafficStartSimulationTime = newSimulationTime;
    if (playerTimetable_.state &&
        playerTimetable_.state->selection.courseIndex < passengerTimetableCourses_.size()) {
        const auto& trips =
            passengerTimetableCourses_[playerTimetable_.state->selection.courseIndex].trips;
        const std::size_t tripIndex = playerTimetable_.state->selection.courseTripIndex;
        if (tripIndex < trips.size()) {
            applyPlayerTripAiPolicy(trips[tripIndex],
                                    playerTimetable_.state->selection.driveAsAdditionalBus);
        }
    }
}

void RenderLoop::SetMapTrafficSpawnInView(bool enabled) {
    trafficFleet_.mapTrafficSpawnInView = enabled;
}

double RenderLoop::trafficMinimumTurnRadius(const std::filesystem::path& vehicleConfigPath,
                                            bool isBus) const {
    const std::filesystem::path resolvedConfig = busConfigurationPathFor(vehicleConfigPath);
    const VehicleFileKind configKind = isBus ? VehicleFileKind::Bus : VehicleFileKind::Vehicle;
    const std::filesystem::path resolvedModelConfig =
        isBus ? modelConfigurationPathForBusFromConfig(resolvedConfig)
              : modelConfigurationPathForVehicle(resolvedConfig);
    const auto definition =
        sharedVehicleDefinition(resolvedConfig, resolvedModelConfig, configKind);
    return calculateTrafficMinimumTurnRadius(definition->vehicleConfiguration, isBus);
}

bool RenderLoop::AddHumanTrafficActor(int splineId, const std::filesystem::path& humanConfigPath,
                                      double feetDistanceMeters, double heightMeters,
                                      double walkStrideLengthMeters, double speedMetersPerSecond,
                                      double startDistanceMeters, double centerX, double centerY,
                                      double maximumDistanceMeters) {
    if (mapRenderer_ == nullptr) {
        throw std::logic_error("Cannot add human traffic before loading a map");
    }
    if (humanConfigPath.empty() || !std::isfinite(feetDistanceMeters) ||
        feetDistanceMeters <= 0.0 || !std::isfinite(heightMeters) || heightMeters <= 0.0 ||
        !std::isfinite(walkStrideLengthMeters) || walkStrideLengthMeters <= 0.0) {
        throw std::invalid_argument("Human traffic spawn configuration is invalid");
    }

    mapRenderer_->loadHumanTrafficModel(humanConfigPath);
    std::optional<openbus::map::MapTrafficActor> actor = mapRenderer_->createTrafficActor(
        splineId, humanConfigPath.string(), speedMetersPerSecond, 0.0, std::nullopt,
        openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN, humanTrafficActors_.size());
    if (!actor) {
        return false;
    }
    actor->lateralOffsetMeters =
        openbus::map::mapTrafficPedestrianLateralOffset(actor->route, humanTrafficActors_.size());
    if (!openbus::map::placeMapTrafficActorNearLooping(*actor, startDistanceMeters, centerX,
                                                       centerY, maximumDistanceMeters, 0.01)) {
        return false;
    }
    actor->lengthMeters = feetDistanceMeters * 1.25;
    actor->widthMeters = feetDistanceMeters * 2.1;
    humanTrafficActors_.push_back({std::move(*actor),
                                   {},
                                   feetDistanceMeters,
                                   heightMeters,
                                   walkStrideLengthMeters,
                                   {},
                                   false});
    humanTrafficActors_.back().workerActorTemplate =
        std::make_shared<const openbus::map::MapTrafficActor>(humanTrafficActors_.back().actor);
    return true;
}

void RenderLoop::SetScheduledPassengerHumanModels(
    std::vector<std::filesystem::path> humanConfigPaths) {
    TraceScope trace("startup", "RenderLoop::SetScheduledPassengerHumanModels");
    if (mapRenderer_ == nullptr) {
        throw std::logic_error("Cannot load scheduled passenger models before loading a map");
    }
    scheduledPassengerHumanModels_.clear();
    scheduledPassengerHumanAges_.clear();
    scheduledPassengerHumanMassesKg_.clear();
    for (const std::filesystem::path& path : humanConfigPaths) {
        if (path.empty() || !std::filesystem::is_regular_file(path)) {
            continue;
        }
        mapRenderer_->loadHumanTrafficModel(path);
        scheduledPassengerHumanModels_.push_back(path);
        const auto human = openbus::config::loadHumanConfig(path);
        scheduledPassengerHumanAges_.push_back(human.age);
        scheduledPassengerHumanMassesKg_.push_back(
            human.mass ? std::optional<double>{*human.mass * 1000.0} : std::nullopt);
    }
}

void RenderLoop::SetMapTrafficPopulation(
    std::size_t roadVehicleCount, std::size_t busCount,
    std::vector<openbus::map::MapAiRoadTrafficGroupPopulation> roadGroupPopulations,
    bool useGroupRoadPopulation) {
    trafficFleet_.targetRoadTrafficCount = roadVehicleCount;
    trafficFleet_.targetRoadGroupPopulations = std::move(roadGroupPopulations);
    trafficFleet_.useGroupRoadPopulation = useGroupRoadPopulation;
    trafficFleet_.targetBusTrafficCount = busCount;
}

void RenderLoop::SetHumanTrafficPopulation(std::size_t count) {
    targetHumanTrafficCount_ = count;
}

std::vector<int> RenderLoop::trafficSplineIds(int pathTypeCode) const {
    return mapRenderer_ == nullptr ? std::vector<int>{}
                                   : mapRenderer_->trafficSplineIds(pathTypeCode);
}

std::vector<openbus::map::MapTrafficLaneStart> RenderLoop::trafficEntryLanes() const {
    return mapRenderer_ == nullptr ? std::vector<openbus::map::MapTrafficLaneStart>{}
                                   : mapRenderer_->trafficEntryLanes();
}

std::vector<openbus::map::MapTrafficLaneStart>
RenderLoop::trafficLanesForTimetableEntry(int splineId,
                                          std::optional<std::size_t> sceneryPathIndex) const {
    return mapRenderer_ == nullptr
               ? std::vector<openbus::map::MapTrafficLaneStart>{}
               : mapRenderer_->lanesForTimetableEntry(splineId, sceneryPathIndex);
}

std::optional<openbus::map::MapTrafficLaneConnectionGap>
RenderLoop::trafficLaneConnectionGap(int fromSplineId, std::optional<std::size_t> fromPathIndex,
                                     int toSplineId, std::optional<std::size_t> toPathIndex) const {
    return mapRenderer_ == nullptr ? std::nullopt
                                   : mapRenderer_->nearestTrafficLaneConnectionGap(
                                         fromSplineId, fromPathIndex, toSplineId, toPathIndex);
}

std::optional<openbus::map::MapTrafficLaneStart>
RenderLoop::selectTrafficEntryLane(openbus::map::MapTrafficVehicleFilter vehicle,
                                   std::size_t selectionSeed) const {
    return mapRenderer_ == nullptr ? std::nullopt
                                   : mapRenderer_->selectTrafficEntryLane(vehicle, selectionSeed);
}

std::vector<openbus::map::MapTrafficLaneStart> RenderLoop::trafficSpawnLanes() const {
    return mapRenderer_ == nullptr ? std::vector<openbus::map::MapTrafficLaneStart>{}
                                   : mapRenderer_->trafficSpawnLanes();
}

std::optional<openbus::map::MapTrafficLaneStart>
RenderLoop::selectTrafficSpawnLane(openbus::map::MapTrafficVehicleFilter vehicle,
                                   std::size_t selectionSeed) const {
    return mapRenderer_ == nullptr ? std::nullopt
                                   : mapRenderer_->selectTrafficSpawnLane(vehicle, selectionSeed);
}

std::vector<int> RenderLoop::trafficRouteStartSplineIds(int pathTypeCode) const {
    return mapRenderer_ == nullptr ? std::vector<int>{}
                                   : mapRenderer_->trafficRouteStartSplineIds(pathTypeCode);
}

std::vector<openbus::map::MapTrafficRouteRequirement> RenderLoop::trafficRouteSegments(
    int splineId, int pathTypeCode, std::size_t laneSelector, double minimumTurnRadiusMeters,
    std::size_t routeSeed, const std::vector<int>& requiredSplineSequence,
    openbus::map::MapTrafficVehicleFilter vehicle,
    const std::vector<std::optional<std::size_t>>& requiredSceneryPathSequence,
    bool stopAtRequiredSequenceEnd, bool allowIntermediarySegmentsBetweenRequired,
    bool allowReverseTraversalForRequired) const {
    if (mapRenderer_ == nullptr) {
        return {};
    }
    const std::optional<openbus::map::MapTrafficRoute> route =
        pathTypeCode == openbus::map::MAP_SPLINE_PATH_TYPE_ROAD
            ? mapRenderer_->buildDrivingRoute(
                  splineId, laneSelector, routeSeed, minimumTurnRadiusMeters, vehicle,
                  requiredSplineSequence, requiredSceneryPathSequence, stopAtRequiredSequenceEnd,
                  allowIntermediarySegmentsBetweenRequired, allowReverseTraversalForRequired)
            : mapRenderer_->buildTrafficRoute(splineId, pathTypeCode);
    if (!route.has_value()) {
        return {};
    }
    std::vector<openbus::map::MapTrafficRouteRequirement> routeSegments;
    routeSegments.reserve(route->segments.size());
    for (const openbus::map::MapTrafficRouteSegment& segment : route->segments) {
        if (segment.spline.placement.splineId != 0) {
            routeSegments.push_back({segment.spline.placement.splineId, segment.sceneryPathIndex});
        }
    }
    return routeSegments;
}

std::size_t RenderLoop::trafficVehicleCount() const {
    return static_cast<std::size_t>(
        std::count_if(trafficFleet_.vehicles.begin(), trafficFleet_.vehicles.end(),
                      [](const TrafficVehicleState& state) {
                          return state.populationEnabled && state.vehicle != nullptr &&
                                 !state.vehicle->mapTrafficRouteFinished;
                      }));
}
