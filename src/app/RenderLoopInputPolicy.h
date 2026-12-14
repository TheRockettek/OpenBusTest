#pragma once

namespace openbus::app::input {

[[nodiscard]] constexpr bool applicationKeyboardAvailable(bool imguiEnabled, bool wantsKeyboard,
                                                          bool pauseMenuOpen,
                                                          bool debugMenuOpen) noexcept {
    return !imguiEnabled || !wantsKeyboard || pauseMenuOpen || debugMenuOpen;
}

[[nodiscard]] constexpr bool gameplayKeyboardAvailable(bool imguiEnabled, bool wantsKeyboard,
                                                       bool wantsTextInput) noexcept {
    return !imguiEnabled || (!wantsKeyboard && !wantsTextInput);
}

[[nodiscard]] constexpr bool gameplayMouseCaptured(bool imguiEnabled, bool wantsMouse,
                                                   bool worldGizmoDragging) noexcept {
    return (imguiEnabled && wantsMouse) || worldGizmoDragging;
}

} // namespace openbus::app::input
