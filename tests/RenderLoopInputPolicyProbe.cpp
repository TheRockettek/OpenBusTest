#include "app/runtime/RenderLoopInputPolicy.h"

#include <iostream>

namespace {

bool require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        return false;
    }
    return true;
}

} // namespace

int main() {
    using namespace openbus::app::input;
    bool valid = true;

    valid &= require(applicationKeyboardAvailable(false, true, false, false),
                     "Disabled ImGui unexpectedly blocked application keyboard input");
    valid &= require(!applicationKeyboardAvailable(true, true, false, false) &&
                         applicationKeyboardAvailable(true, true, true, false) &&
                         applicationKeyboardAvailable(true, true, false, true),
                     "Pause/debug menus did not retain keyboard handling during UI capture");

    valid &= require(gameplayKeyboardAvailable(false, true, true) &&
                         gameplayKeyboardAvailable(true, false, false),
                     "Gameplay keyboard input was blocked when UI capture was inactive");
    valid &= require(!gameplayKeyboardAvailable(true, true, false) &&
                         !gameplayKeyboardAvailable(true, false, true),
                     "Keyboard or text capture did not suppress gameplay bindings");

    valid &= require(!gameplayMouseCaptured(false, true, false) &&
                         !gameplayMouseCaptured(true, false, false),
                     "Gameplay mouse input was captured without a UI or gizmo request");
    valid &= require(gameplayMouseCaptured(true, true, false) &&
                         gameplayMouseCaptured(false, false, true),
                     "UI or world-gizmo capture did not suppress gameplay mouse input");

    valid &= require(mouseSteeringCursorVisible(true, false, false, false, false, true),
                     "Active mouse steering did not request its crosshair cursor");
    valid &= require(!mouseSteeringCursorVisible(false, false, false, false, false, true) &&
                         !mouseSteeringCursorVisible(true, true, false, false, false, true) &&
                         !mouseSteeringCursorVisible(true, false, true, false, false, true) &&
                         !mouseSteeringCursorVisible(true, false, false, true, false, true) &&
                         !mouseSteeringCursorVisible(true, false, false, false, true, true) &&
                         !mouseSteeringCursorVisible(true, false, false, false, false, false),
                     "Mouse-steering cursor remained visible while gameplay input was unavailable");

    return valid ? 0 : 1;
}
