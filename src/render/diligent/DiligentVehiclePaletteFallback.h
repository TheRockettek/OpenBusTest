#pragma once

#include <new>
#include <stdexcept>
#include <utility>

namespace openbus::rendering::diligent_detail {

// Only failures while preparing optional palette resources use this exception.
class VehiclePaletteResourceError : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

// Call only around palette resource creation or upload; validation and ordinary
// draws must retain their original exception types.
template <typename Prepare>
decltype(auto) prepareVehiclePaletteResource(bool optionalPalette, Prepare&& prepare) {
    if (!optionalPalette) {
        return std::forward<Prepare>(prepare)();
    }
    try {
        return std::forward<Prepare>(prepare)();
    } catch (const VehiclePaletteResourceError&) {
        throw;
    } catch (const std::bad_alloc&) {
        throw VehiclePaletteResourceError("palette resource allocation failed");
    } catch (const std::runtime_error& error) {
        throw VehiclePaletteResourceError(error.what());
    }
}

// The action must not throw this exception after submitting a draw.
template <typename Action, typename Report>
bool tryVehiclePaletteResource(Action&& action, Report&& report) {
    try {
        std::forward<Action>(action)();
        return true;
    } catch (const VehiclePaletteResourceError& error) {
        std::forward<Report>(report)(error.what());
        return false;
    }
}

} // namespace openbus::rendering::diligent_detail
