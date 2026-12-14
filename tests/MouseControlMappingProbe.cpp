#include "input/MouseControlMapping.h"

#include <cmath>
#include <iostream>

namespace {

bool require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        return false;
    }
    return true;
}

bool isZero(const openbus::input::MouseControlInputs& inputs) {
    return inputs.throttle == 0.0 && inputs.steering == 0.0 && inputs.brake == 0.0;
}

} // namespace

int main() {
    using openbus::input::mouseControlInputs;
    bool valid = true;

    const auto center = mouseControlInputs(50.0, 40.0, 100.0, 80.0);
    valid &= require(center.throttle == 0.0 && center.steering == 0.0 && center.brake == 0.0,
                     "Window-center cursor did not map to neutral controls");

    const auto interior = mouseControlInputs(75.0, 20.0, 100.0, 80.0);
    valid &= require(std::abs(interior.steering - 0.5) <= 1.0e-9 &&
                         std::abs(interior.throttle - 0.5) <= 1.0e-9 &&
                         interior.brake == 0.0,
                     "In-window cursor did not map to mouse controls");

    valid &= require(isZero(mouseControlInputs(-1.0, 40.0, 100.0, 80.0)) &&
                         isZero(mouseControlInputs(100.0, 40.0, 100.0, 80.0)) &&
                         isZero(mouseControlInputs(50.0, -1.0, 100.0, 80.0)) &&
                         isZero(mouseControlInputs(50.0, 80.0, 100.0, 80.0)),
                     "Cursor outside any window edge was not discarded");

    return valid ? 0 : 1;
}
