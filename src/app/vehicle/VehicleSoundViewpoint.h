#pragma once

#include "core/Viewpoint.h"

namespace openbus::app::vehicle {

[[nodiscard]] constexpr openbus::rendering::ViewpointContext
resolveVehicleSoundViewpoint(bool isPlayerVehicle, bool soundCoupledToPlayer,
                             openbus::rendering::ViewpointContext playerViewpoint) noexcept {
    return isPlayerVehicle || soundCoupledToPlayer
               ? playerViewpoint
               : openbus::rendering::ViewpointContext::NonPlayer;
}

} // namespace openbus::app::vehicle
