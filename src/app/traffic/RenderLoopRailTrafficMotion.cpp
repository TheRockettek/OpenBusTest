#include "app/runtime/RenderLoopInternal.h"

#include "app/traffic/RenderLoopRailTrafficInternal.h"

#include <cmath>
#include <stdexcept>

void RenderLoop::advanceRailTrafficMotion(double elapsedSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 || elapsedSeconds > 1.0) {
        throw std::invalid_argument("AI rail traffic timestep is invalid");
    }
    if (elapsedSeconds == 0.0) {
        return;
    }

    for (RailTrafficTrain& train : railTrafficTrains_) {
        if (train.motion.leadMotion.finished) {
            for (RailTrafficUnit& unit : train.units) {
                unit.vehicle->mapTrafficRouteFinished = true;
                unit.vehicle->mapTrafficTileActive = false;
            }
            continue;
        }
        openbus::map::advanceMapRailConsistMotion(train.motion, {0.65, 0.0}, elapsedSeconds);
        for (std::size_t index = 0; index < train.units.size(); ++index) {
            RailTrafficUnit& unit = train.units[index];
            if (train.motion.leadMotion.finished) {
                unit.vehicle->mapTrafficRouteFinished = true;
                unit.vehicle->mapTrafficTileActive = false;
                continue;
            }
            const auto pose = openbus::map::sampleMapRailConsistUnitMotion(train.motion, index);
            if (!pose) {
                throw std::runtime_error("Could not sample an active AI rail vehicle pose");
            }
            VehiclePlacement placement = placementForVehicle(
                unit.configuration, openbus::app::rail_internal::placementForRailPose(*pose), true);
            placement.position[2] += unit.vehicle->aiDeltaHeight;
            unit.vehicle->placement = placement;
            unit.vehicle->trafficRenderPlacement = placement;
            const double speedMetersPerSecond = train.motion.leadMotion.speedMetersPerSecond;
            unit.vehicle->variables.set("velocity", speedMetersPerSecond * 3.6);
            unit.vehicle->variables.set("velocity_ground", speedMetersPerSecond * 3.6);
            unit.vehicle->updateTrafficWheelAnimations(train.motion.wheelTravelDistanceMeters, 0.0,
                                                       speedMetersPerSecond);
        }
    }
}
