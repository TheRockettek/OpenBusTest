// Vehicle lifecycle, scripting and simulation state synchronisation.

#include "app/vehicle/Vehicle.h"
#include "app/vehicle/BusOverrides.h"
#include "app/vehicle/PassengerRequestVariables.h"
#include "app/vehicle/VehicleMaterialSelection.h"

#include <numbers>

void Vehicle::updateFrameVariables(bool isAiVehicle, double timeStep) {
    TraceScope trace("frame", "Vehicle::updateFrameVariables");
    // Frame-scoped values are refreshed before simulation and rendering run.
    variables.updateFrame();
    variables.set("ai", isAiVehicle ? 1.0 : 0.0);
    animationTimeStep = timeStep;
}

void Vehicle::attachPassengerServiceSection(Vehicle& section) {
    if (&section == this) {
        throw std::invalid_argument("A vehicle cannot attach itself as a passenger section");
    }
    if (!sharedDefinition || !section.sharedDefinition) {
        throw std::logic_error("Articulated passenger sections require loaded vehicle definitions");
    }
    if (!passengers) {
        passengers = openbus::app::vehicle::makePassengerState(sharedDefinition, true);
        passengers->bindSectionVehicle(0, this);
    }
    for (std::size_t sectionIndex = 1; sectionIndex < passengers->sections.size(); ++sectionIndex) {
        const auto& existingSection = passengers->sections[sectionIndex];
        if (existingSection.definition->cacheKey != section.sharedDefinition->cacheKey) {
            continue;
        }
        if (existingSection.vehicle != nullptr && existingSection.vehicle != &section) {
            throw std::logic_error(
                "Passenger cabin section is already attached to another vehicle");
        }
        passengers->bindSectionVehicle(sectionIndex, &section);
        section.passengers = passengers;
        section.passengerCabinSectionIndex = sectionIndex;
        return;
    }
    const std::size_t sectionIndex = passengers->sections.size();
    passengers->appendSection(section.sharedDefinition, &section);
    section.passengers = passengers;
    section.passengerCabinSectionIndex = sectionIndex;
}

void Vehicle::detachPassengerServiceSection(Vehicle& section) {
    if (!passengers || passengers != section.passengers) {
        return;
    }
    for (std::size_t sectionIndex = 1; sectionIndex < passengers->sections.size(); ++sectionIndex) {
        if (passengers->sectionVehicle(sectionIndex) == &section) {
            passengers->bindSectionVehicle(sectionIndex, nullptr);
        }
    }
    section.passengers.reset();
    section.passengerCabinSectionIndex = 0;
}

void Vehicle::updateScripts(bool isAiVehicle) {
    TraceScope trace("script", "Vehicle::updateScripts");
    openbus::app::vehicle::PassengerRequestVariables requests;
    if (!passengers) {
        variables.set("passengers_onboard", 0.0F);
        variables.set("humans_count", 0.0F);
    } else {
        TraceScope passengerVariables("script", "Vehicle::updateScripts.passengerVariables");
        const auto& cabin = passengers->sectionConfiguration(passengerCabinSectionIndex);
        const auto& cabinSection = passengers->sections.at(passengerCabinSectionIndex);
        for (std::size_t localSeatIndex = 0; localSeatIndex < cabin.passengerPositions.size();
             ++localSeatIndex) {
            const std::size_t seatIndex = cabinSection.firstSeatIndex + localSeatIndex;
            const std::size_t passengerCount = passengers->service.passengerCountOnSeat(seatIndex);
            variables.set("human_count_on_seat_" + std::to_string(localSeatIndex),
                          static_cast<float>(passengerCount));
        }
        for (std::size_t linkIndex = 0; linkIndex < cabin.passengerPathLinks.size(); ++linkIndex) {
            variables.set(
                "human_count_on_path_link_" + std::to_string(linkIndex),
                static_cast<float>(passengers->service.passengerCountOnPathLink(
                    passengers->globalPathLinkIndex(passengerCabinSectionIndex, linkIndex))));
        }
        const float onboardPassengerCount =
            static_cast<float>(passengers->service.onboardPassengerCount());
        variables.set("passengers_onboard", onboardPassengerCount);
        variables.set("humans_count", onboardPassengerCount);
        const auto activeAlightingSeat = passengers->service.alightingSeatIndex();
        const auto sectionExitDoor =
            activeAlightingSeat && passengers->exitSectionIndexForSeat(*activeAlightingSeat) ==
                                       passengerCabinSectionIndex
                ? passengers->exitDoorForSeat(*activeAlightingSeat)
                : std::nullopt;
        requests = openbus::app::vehicle::passengerServiceRequestVariables(
            passengerCabinSectionIndex == 0 ? passengers->entryDoor() : std::nullopt,
            sectionExitDoor, passengers->service);
    }
    openbus::app::vehicle::publishPassengerRequestVariables(variables, requests);
    {
        TraceScope runtime("script", "Vehicle::updateScripts.runtime");
        if (scripts) {
            const std::size_t scriptErrorCount = scripts->errors().size();
            scripts->update(isAiVehicle);
            for (std::size_t index = scriptErrorCount; index < scripts->errors().size(); ++index) {
                gameLog.Error("Lua frame error: " + scripts->errors()[index]);
            }
        }
    }
    openbus::app::vehicle::synchronizePassengerDoorOpenVariables(variables);
}

void Vehicle::applyBusOverrides(const openbus::app::BusOverrideRecord& record) {
    if (!sharedDefinition) {
        throw std::logic_error("Cannot apply Bus Overrides without a shared vehicle definition");
    }

    const auto& base = sharedDefinition->modelConfiguration;
    interiorLights = base.interiorLights;
    enhancedLights = base.enhancedLights;
    spotlights = base.spotlights;
    interiorLightCopies.clear();
    disabledBusLightSourceIds.clear();

    const auto rebuildControllers = [](const auto& lights, auto& controllers) {
        controllers.clear();
        controllers.reserve(lights.size());
        for (const auto& light : lights) {
            char* parsedEnd = nullptr;
            const double numericValue = std::strtod(light.controller.c_str(), &parsedEnd);
            controllers.push_back(
                {parsedEnd != light.controller.c_str() && *parsedEnd == '\0', numericValue});
        }
    };
    rebuildControllers(interiorLights, interiorLightControllers);
    rebuildControllers(enhancedLights, enhancedLightControllers);

    spotlightSourceIds.clear();
    spotlightCopySourceIndices.clear();
    spotlightSourceIds.reserve(spotlights.size());
    spotlightCopySourceIndices.reserve(spotlights.size());
    for (std::size_t index = 0; index < spotlights.size(); ++index) {
        spotlightSourceIds.push_back(openbus::app::busOverrideLightId("spotlight", index));
        spotlightCopySourceIndices.push_back(std::numeric_limits<std::size_t>::max());
    }

    for (DisplayPart& part : displayLists) {
        part.enhancedLightBatches.erase(
            std::remove_if(part.enhancedLightBatches.begin(), part.enhancedLightBatches.end(),
                           [](const DisplayPart::EnhancedLightBatch& batch) {
                               return batch.sourceId.rfind("copy:", 0) == 0;
                           }),
            part.enhancedLightBatches.end());
        part.enhancedLightIndexes.erase(
            std::remove_if(part.enhancedLightIndexes.begin(), part.enhancedLightIndexes.end(),
                           [&](std::size_t index) { return index >= base.enhancedLights.size(); }),
            part.enhancedLightIndexes.end());
        for (DisplayPart::EnhancedLightBatch& batch : part.enhancedLightBatches) {
            batch.sourceId = openbus::app::busOverrideLightId("enhanced", batch.lightIndex);
        }
    }

    for (const auto& [id, pose] : record.lights) {
        const std::size_t separator = id.find(':');
        if (separator == std::string::npos) {
            continue;
        }
        const std::string kind = id.substr(0, separator);
        std::size_t index = 0;
        const char* const first = id.data() + separator + 1;
        const char* const last = id.data() + id.size();
        const auto [parsed, error] = std::from_chars(first, last, index);
        if (error != std::errc{} || parsed != last) {
            continue;
        }

        if (kind == "interior" && index < interiorLights.size()) {
            openbus::app::applyBusLightPoseOverride(interiorLights[index], pose);
        } else if (kind == "enhanced" && index < enhancedLights.size()) {
            openbus::app::applyBusLightPoseOverride(enhancedLights[index], pose);
        } else if (kind == "spotlight" && index < spotlights.size()) {
            openbus::app::applyBusLightPoseOverride(spotlights[index], pose);
        } else {
            continue;
        }
        if (!pose.enabled) {
            disabledBusLightSourceIds.insert(id);
        }
    }

    for (const openbus::app::BusLightCopyOverride& copy : record.copies) {
        const std::size_t separator = copy.sourceId.find(':');
        if (separator == std::string::npos) {
            continue;
        }
        const std::string kind = copy.sourceId.substr(0, separator);
        std::size_t sourceIndex = 0;
        const char* const first = copy.sourceId.data() + separator + 1;
        const char* const last = copy.sourceId.data() + copy.sourceId.size();
        const auto [parsed, error] = std::from_chars(first, last, sourceIndex);
        if (error != std::errc{} || parsed != last) {
            continue;
        }
        if (kind == "interior" && sourceIndex < interiorLights.size()) {
            InteriorLightCopy runtimeCopy;
            runtimeCopy.id = copy.id;
            runtimeCopy.sourceIndex = sourceIndex;
            runtimeCopy.light = interiorLights[sourceIndex];
            openbus::app::applyBusLightPoseOverride(runtimeCopy.light, copy.pose);
            interiorLightCopies.push_back(std::move(runtimeCopy));
        } else if (kind == "enhanced" && sourceIndex < base.enhancedLights.size()) {
            const std::size_t copyIndex = enhancedLights.size();
            ModelEnhancedLight runtimeCopy = enhancedLights[sourceIndex];
            openbus::app::applyBusLightPoseOverride(runtimeCopy, copy.pose);
            enhancedLights.push_back(std::move(runtimeCopy));
            enhancedLightControllers.push_back(enhancedLightControllers[sourceIndex]);
            for (DisplayPart& part : displayLists) {
                std::vector<DisplayPart::EnhancedLightBatch> newBatches;
                for (const DisplayPart::EnhancedLightBatch& sourceBatch :
                     part.enhancedLightBatches) {
                    if (sourceBatch.lightIndex != sourceIndex ||
                        sourceBatch.sourceId !=
                            openbus::app::busOverrideLightId("enhanced", sourceIndex)) {
                        continue;
                    }
                    DisplayPart::EnhancedLightBatch copyBatch = sourceBatch;
                    copyBatch.lightIndex = copyIndex;
                    copyBatch.sourceId = copy.id;
                    newBatches.push_back(std::move(copyBatch));
                }
                if (!newBatches.empty()) {
                    part.enhancedLightIndexes.push_back(copyIndex);
                    part.enhancedLightBatches.insert(part.enhancedLightBatches.end(),
                                                     newBatches.begin(), newBatches.end());
                }
            }
        } else if (kind == "spotlight" && sourceIndex < base.spotlights.size()) {
            ModelSpotlight runtimeCopy = spotlights[sourceIndex];
            openbus::app::applyBusLightPoseOverride(runtimeCopy, copy.pose);
            spotlights.push_back(std::move(runtimeCopy));
            spotlightSourceIds.push_back(copy.id);
            spotlightCopySourceIndices.push_back(sourceIndex);
        } else {
            continue;
        }
        if (!copy.pose.enabled) {
            disabledBusLightSourceIds.insert(copy.id);
        }
    }
}

Vehicle::DeferredTrafficInitializationStep Vehicle::finishDeferredTrafficInitialization() {
    if (!deferredInitializationStarted) {
        if (!deferredDefinition) {
            throw std::logic_error("Deferred traffic vehicle initialization was not requested");
        }
        const std::shared_ptr<const SharedVehicleDefinition> definition =
            std::move(deferredDefinition);
        {
            TraceScope definitionTrace("traffic", "deferredTraffic.loadDefinition");
            for (const std::string& error : scripts->errors()) {
                gameLog.Error("Lua script error: " + error);
            }
            load(*definition);
            if (setupOptions.busOverride) {
                applyBusOverrides(*setupOptions.busOverride);
            }
        }
        {
            TraceScope scriptsTrace("traffic", "deferredTraffic.initializeScripts");
            scripts->initialize();
            for (const std::string& error : scripts->errors()) {
                gameLog.Error("Lua initialization error: " + error);
            }
            scripts->update(false);
        }

        if (hasSharedGeometry || loadingPolicy.modelMode != AssetLoadingMode::Eager) {
            if (hasSharedGeometry) {
                loggedAllObjectsLoaded = true;
            }
            soundEventsEnabled = true;
            deferredInitializationStarted = true;
            return DeferredTrafficInitializationStep::Complete;
        }
        if (deferredObjRequests.size() != pendingParts.size()) {
            throw std::logic_error("Deferred traffic OBJ requests do not match model parts");
        }
        for (std::size_t index = 0; index < pendingParts.size(); ++index) {
            pendingParts[index].objRequest = deferredObjRequests[index];
        }
        deferredInitializationStarted = true;
        return DeferredTrafficInitializationStep::Progressed;
    }

    if (nextDeferredPartIndex < pendingParts.size()) {
        Part& part = pendingParts[nextDeferredPartIndex];
        {
            TraceScope pollTrace("traffic", "deferredTraffic.pollObj");
            if (!part.objRequest || part.objRequest->future.wait_for(std::chrono::milliseconds(
                                        0)) != std::future_status::ready) {
                return DeferredTrafficInitializationStep::Waiting;
            }
        }
        {
            TraceScope loadTrace("traffic", "deferredTraffic.loadObj");
            loadObj(part, part.objRequest->future.get());
        }
        ++nextDeferredPartIndex;
        if (nextDeferredPartIndex < pendingParts.size()) {
            return DeferredTrafficInitializationStep::Progressed;
        }
    }

    {
        TraceScope finalizeTrace("traffic", "deferredTraffic.finishSpawn");
        finishSpawn();
    }
    {
        TraceScope cacheTrace("traffic", "deferredTraffic.cacheSharedDisplayLists");
        cacheSharedDisplayLists();
    }
    if (setupOptions.busOverride) {
        applyBusOverrides(*setupOptions.busOverride);
    }
    soundEventsEnabled = true;
    return DeferredTrafficInitializationStep::Complete;
}

void Vehicle::initializePlayerSystems() {
    if (!scripts) {
        return;
    }
}

void Vehicle::updateSimulationVariables(const BusSimulation& simulation, double throttle,
                                        double steering, double brake) {
    simulation.updateVariables(variables, throttle, steering, brake, odeWheelIndexOffset / 2);
    const double currentX = simulation.positionX();
    const double currentY = simulation.positionY();
    if (!odometerPositionInitialized) {
        odometerPosition = {currentX, currentY};
        odometerPositionInitialized = true;
    } else {
        const double distance =
            std::hypot(currentX - odometerPosition[0], currentY - odometerPosition[1]);
        if (std::isfinite(distance) && distance <= 100.0) {
            odometerMetres += distance;
        }
        odometerPosition = {currentX, currentY};
    }
    odometerMetres = std::max(0.0, odometerMetres);
    variables.set("kmcounter_km", std::floor(odometerMetres / 1000.0));
    variables.set("kmcounter_m", std::fmod(odometerMetres, 1000.0));
}

void Vehicle::updateTrafficWheelAnimations(double traveledDistanceMeters,
                                           double routeCurvaturePerMeter,
                                           double speedMetersPerSecond) {
    constexpr double radiansPerSecondToRpm = 60.0 / (2.0 * std::numbers::pi);
    const double physicalCurvaturePerMeter = -routeCurvaturePerMeter;
    for (std::size_t axleIndex = 0; axleIndex < trafficAxles.size(); ++axleIndex) {
        const BusAxle& axle = trafficAxles[axleIndex];
        const double wheelRadius = axle.wheelDiameter * 0.5;
        if (!std::isfinite(wheelRadius) || wheelRadius <= 0.0) {
            continue;
        }
        const double wheelRotation = traveledDistanceMeters / wheelRadius;
        const double wheelSpeedRpm = speedMetersPerSecond / wheelRadius * radiansPerSecondToRpm;
        for (const char* side : {"l", "r"}) {
            const std::string variableSuffix = "_" + std::to_string(axleIndex) + "_" + side;
            variables.set("wheel_rotation" + variableSuffix, wheelRotation);
            variables.set("wheel_rotationspeed" + variableSuffix, wheelSpeedRpm);
            if (!trafficAxleSteerable[axleIndex]) {
                continue;
            }
            const double sideOffset =
                (side[0] == 'l' ? 1.0 : -1.0) *
                std::max(0.0, axle.trackWidth * 0.5 - trafficWheelHalfWidthMeters);
            const double steeringAngle =
                std::atan2(trafficWheelbaseMeters * physicalCurvaturePerMeter,
                           1.0 - physicalCurvaturePerMeter * sideOffset);
            variables.set("axle_steering" + variableSuffix, std::clamp(steeringAngle, -0.65, 0.65));
        }
    }
}

void Vehicle::setOdeSimulation(const BusSimulation& simulation) {
    odeSimulation = &simulation;
}

void Vehicle::setPassengerMassSimulation(BusSimulation& simulation) {
    passengerMassSimulation = &simulation;
}

void Vehicle::joinTextureWorkers() {
    assets->join();
}

Vehicle::~Vehicle() {
    if (soundPlayback != nullptr) {
        soundBank.stopAll(*soundPlayback);
    }
    joinTextureWorkers();
    const auto deleteBuffers = [](const std::vector<DisplayPart>& parts) {
        for (const DisplayPart& part : parts) {
            for (const Batch& batch : part.batches) {
                if (batch.buffer && !batch.bufferTracked) {
                    openbus::rendering::deleteRendererBuffers(1, &batch.buffer);
                }
            }
        }
    };
    deleteBuffers(displayLists);
#ifdef _WIN32
    if (comInitialized) {
        CoUninitialize();
    }
#endif
}

bool Vehicle::isCaptureReady() const {
    return areObjectsLoaded() && areTexturesLoaded();
}

void Vehicle::spawn() {
    TraceScope trace("obj", "spawn");
    std::vector<std::pair<Part*, std::shared_future<std::shared_ptr<ParsedObj>>>> requests;
    requests.reserve(pendingParts.size());
    {
        TraceScope requestTrace("obj", "Vehicle::spawn.requestModels");
        for (Part& part : pendingParts) {
            requests.emplace_back(&part, parsedObjFuture(part.objPath, part.bundleEntry));
        }
    }
    {
        TraceScope buildTrace("obj", "Vehicle::spawn.waitAndBuildModels");
        for (const auto& request : requests) {
            loadObj(*request.first, request.second.get());
        }
    }
    {
        TraceScope finishTrace("obj", "Vehicle::spawn.finish");
        finishSpawn();
    }
}

void Vehicle::finishSpawn() {
    pendingParts.clear();
    {
        TraceScope orderTrace("obj", "Vehicle::finishSpawn.rebuildDisplayOrder");
        rebuildDisplayOrder();
    }
    {
        TraceScope textureTrace("obj", "Vehicle::finishSpawn.preloadTextures");
        preloadTextures();
    }
    loaded = !displayLists.empty();
    hasLoadedInitialView = true;
    if (!loggedAllObjectsLoaded && loaded) {
        gameLog.Log("All objects loaded. bodyParts=" + std::to_string(displayLists.size()) +
                    " wheelParts=generic");
        loggedAllObjectsLoaded = true;
    }
}

std::string Vehicle::trim(const std::string& value) {
    const std::size_t first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const std::size_t last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

std::string Vehicle::lower(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return value;
}

double Vehicle::parseDouble(const std::string& value, double fallback) {
    try {
        return std::stod(trim(value));
    } catch (const std::exception&) {
        return fallback;
    }
}

void Vehicle::load(const SharedVehicleDefinition& definition) {
    TraceScope trace("startup", "Vehicle::load");
    const openbus::rendering::BusModelLoadResult& result = definition.modelConfiguration;
    if (scripts) {
        scripts->configureScriptTextures(result.scriptTextures);
        scripts->configureTextTextures(result.textTextures);
    }
    interiorLights = result.interiorLights;
    enhancedLights = result.enhancedLights;
    spotlights = result.spotlights;
    variables.set("spot_select", -1.0F);
    interiorLightControllers.clear();
    interiorLightControllers.reserve(interiorLights.size());
    for (const ModelInteriorLight& light : interiorLights) {
        char* parsedEnd = nullptr;
        const double numericValue = std::strtod(light.controller.c_str(), &parsedEnd);
        interiorLightControllers.push_back(
            {parsedEnd != light.controller.c_str() && *parsedEnd == '\0', numericValue});
    }
    enhancedLightControllers.clear();
    enhancedLightControllers.reserve(enhancedLights.size());
    for (const ModelEnhancedLight& light : enhancedLights) {
        char* parsedEnd = nullptr;
        const double numericValue = std::strtod(light.controller.c_str(), &parsedEnd);
        enhancedLightControllers.push_back(
            {parsedEnd != light.controller.c_str() && *parsedEnd == '\0', numericValue});
    }
    lodThresholds = result.lodThresholds;
    ctcTextureReplacements = openbus::app::vehicle::buildCtcTextureReplacements(
        result.ctcTextures, setupOptions.ctcTextureReplacements);
    if (loadSharedDisplayLists()) {
        return;
    }

    std::vector<Part> parts;
    parts.reserve(result.parts.size());
    for (const auto& source : result.parts) {
        Part part;
        static_cast<openbus::rendering::BusModelPart&>(part) = source;
        parts.push_back(std::move(part));
    }
    pendingParts = std::move(parts);
    loaded = !pendingParts.empty();
}
