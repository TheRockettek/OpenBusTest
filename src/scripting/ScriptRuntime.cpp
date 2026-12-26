// Public ScriptRuntime API; forwards to ScriptRuntime::Impl.

#include "scripting/ScriptRuntimeImpl.h"

#include "config/ConfigurationParser.h"
#include "scripting/VehicleCabinThermalFallback.h"
#include "scripting/VehicleWeatherFallback.h"

ScriptRuntime::ScriptRuntime(
    const VehicleConfig& configuration, Variables& localState, SimulationState& sharedState,
    std::function<void(const std::string&, const std::string&, float)> soundTrigger,
    std::function<std::optional<float>(float, float, float)> heightAbovePoint)
    : impl_(std::make_unique<Impl>(configuration, localState, sharedState)) {
    impl_->onSoundTrigger = std::move(soundTrigger);
    impl_->onHeightAbovePoint = std::move(heightAbovePoint);
}

ScriptRuntime::~ScriptRuntime() = default;

const openbus::config::HofData& ScriptRuntime::hofData() const {
    return impl_->hofData;
}

void ScriptRuntime::prepareFontSearch(const std::filesystem::path& sourcePath,
                                      const std::vector<std::string>& fontNames) {
    script_detail::prepareFontSearch(sourcePath, fontNames);
}

void ScriptRuntime::configureScriptTextures(const std::vector<ModelScriptTexture>& definitions) {
    if (!impl_) {
        return;
    }
    for (const ModelScriptTexture& definition : definitions) {
        if (!openbus::scripting::validScriptTextureIndex(definition.slot) ||
            !openbus::scripting::validScriptTextureSize(definition.width, definition.height)) {
            continue;
        }
        const std::size_t byteSize =
            openbus::scripting::scriptTextureByteSize(definition.width, definition.height);
        const auto existing = impl_->scriptTextures.find(definition.slot);
        const std::size_t oldBytes =
            existing == impl_->scriptTextures.end() ? 0U : existing->second.pixels.size();
        if (!impl_->canReplaceTextureBytes(oldBytes, byteSize)) {
            continue;
        }
        impl_->scriptTextureDimensions[definition.slot] = {definition.width, definition.height};
        impl_->scriptTextures[definition.slot] = impl_->configuredScriptTexture(definition.slot);
    }
}

void ScriptRuntime::configureTextTextures(const std::vector<ModelTextTexture>& definitions,
                                          const std::vector<std::string>& placementLabels) {
    if (!impl_) {
        return;
    }
    const std::size_t initializedStringCount =
        std::min(impl_->configuration.stringVariables.size(), placementLabels.size());
    for (std::size_t index = 0; index < initializedStringCount; ++index) {
        impl_->localState.setString(impl_->configuration.stringVariables[index],
                                    placementLabels[index]);
    }
    for (const ModelTextTexture& definition : definitions) {
        const std::size_t minimumValues = definition.placementLabel ? 7U : 4U;
        if (!openbus::scripting::validScriptTextureIndex(definition.slot) ||
            definition.values.size() < minimumValues) {
            continue;
        }
        ScriptRuntime::Impl::TextTextureDefinition configured;
        const std::size_t fontIndex = definition.placementLabel ? 0U : 1U;
        const std::size_t widthIndex = definition.placementLabel ? 1U : 2U;
        const std::size_t heightIndex = definition.placementLabel ? 2U : 3U;
        const std::size_t colorModeIndex = definition.placementLabel ? 3U : 4U;
        const std::size_t colorStartIndex = definition.placementLabel ? 4U : 5U;
        const std::string textureSlot = std::to_string(definition.slot);
        configured.variable = definition.placementLabel
                                  ? "__openbus_placement_label_" + std::to_string(definition.slot)
                                  : definition.values[0];
        configured.font = lower(definition.values[fontIndex]);
        int width = 0;
        int height = 0;
        if (!openbus::config::parseInt(definition.values[widthIndex], width) ||
            !openbus::config::parseInt(definition.values[heightIndex], height)) {
            impl_->log(LogLevel::Warning, "warning: ignoring text texture slot " + textureSlot +
                                              " with invalid dimensions");
            continue;
        }
        configured.width = width;
        configured.height = height;
        if (configured.variable.empty()) {
            impl_->log(LogLevel::Warning, "warning: ignoring text texture slot " + textureSlot +
                                              " with an empty source variable");
            continue;
        }
        if (!openbus::scripting::validScriptTextureSize(configured.width, configured.height)) {
            impl_->log(LogLevel::Warning, "warning: ignoring text texture slot " + textureSlot +
                                              " with out-of-range dimensions");
            continue;
        }
        if (definition.placementLabel) {
            impl_->localState.declareString(configured.variable);
            const std::size_t labelIndex = static_cast<std::size_t>(definition.slot);
            impl_->localState.setString(configured.variable, labelIndex < placementLabels.size()
                                                                 ? placementLabels[labelIndex]
                                                                 : std::string{});
        }
        const std::size_t pixelBytes =
            openbus::scripting::scriptTextureByteSize(configured.width, configured.height);
        const auto existing = impl_->textTextures.find(definition.slot);
        const std::size_t oldBytes =
            existing == impl_->textTextures.end() ? 0U : existing->second.pixels.size();
        if (!impl_->canReplaceTextureBytes(oldBytes, pixelBytes)) {
            impl_->log(LogLevel::Warning, "warning: text texture slot " + textureSlot +
                                              " exceeds the configured texture memory limit");
            continue;
        }
        if (definition.values.size() > colorModeIndex) {
            int colorMode = 0;
            if (openbus::config::parseInt(definition.values[colorModeIndex], colorMode)) {
                configured.useFontColor = colorMode != 0;
            } else {
                impl_->log(LogLevel::Warning, "warning: invalid color mode for text texture slot " +
                                                  textureSlot + "; using explicit color");
            }
        }
        // Modes 3-5 center using font advances; modes 4 and 5 break half-pixel
        // ties toward the left and right respectively.
        if (definition.enhanced && definition.values.size() > 8) {
            int alignment = 0;
            if (!openbus::config::parseInt(definition.values[8], alignment) || alignment < 0 ||
                alignment > 5) {
                configured.alignment = ScriptRuntime::Impl::TextAlignment::Center;
                impl_->log(LogLevel::Warning, "warning: invalid alignment for text texture slot " +
                                                  textureSlot + "; using center alignment");
                alignment = 0;
            }
            switch (alignment) {
            case 1:
                configured.alignment = ScriptRuntime::Impl::TextAlignment::Left;
                break;
            case 2:
                configured.alignment = ScriptRuntime::Impl::TextAlignment::Right;
                break;
            case 0:
            case 3:
                configured.alignment = ScriptRuntime::Impl::TextAlignment::Center;
                break;
            case 4:
                configured.alignment = ScriptRuntime::Impl::TextAlignment::CenterLeftBias;
                break;
            case 5:
                configured.alignment = ScriptRuntime::Impl::TextAlignment::CenterRightBias;
                break;
            default:
                configured.alignment = ScriptRuntime::Impl::TextAlignment::Center;
                break;
            }
        }
        if (definition.enhanced && definition.values.size() > 9) {
            int alignment = 0;
            if (openbus::config::parseInt(definition.values[9], alignment) &&
                (alignment == 0 || alignment == 1)) {
                configured.alignToFontPixels = alignment == 1;
            } else {
                impl_->log(LogLevel::Warning,
                           "warning: invalid font-pixel alignment for text texture "
                           "slot " +
                               textureSlot + "; using grid alignment");
            }
        }
        for (std::size_t channel = 0;
             channel < 3 && channel + colorStartIndex < definition.values.size(); ++channel) {
            float value = 0.0F;
            if (openbus::config::parseFloat(definition.values[channel + colorStartIndex], value)) {
                configured.color[channel] = ScriptRuntime::Impl::colorChannel(value);
            } else {
                impl_->log(LogLevel::Warning, "warning: invalid color channel " +
                                                  std::to_string(channel) +
                                                  " for text texture slot " + textureSlot);
            }
        }
        impl_->textTextureDefinitions[definition.slot] = configured;
        ScriptRuntime::Impl::ScriptTexture texture;
        texture.width = configured.width;
        texture.height = configured.height;
        texture.pixels.assign(pixelBytes, 0);
        texture.revision = ++impl_->revisionCounter;
        impl_->textTextures[definition.slot] = std::move(texture);
    }
}

bool ScriptRuntime::valid() const {
    return impl_ && impl_->errors.empty();
}

const std::vector<std::string>& ScriptRuntime::errors() const {
    return impl_->errors;
}

void ScriptRuntime::initialize() {
    if (impl_ && (impl_->nativeBackend || impl_->state)) {
        impl_->floatStack.clear();
        impl_->stringStack.clear();
        {
            openbus::rendering::TraceScope entryPointTrace("script",
                                                           "ScriptRuntime.initialize.init");
            if (impl_->nativeBackend) {
                impl_->executeNativeFunction("init");
            } else {
                impl_->invoke("init");
            }
        }
        {
            openbus::rendering::TraceScope textTextureTrace(
                "script", "ScriptRuntime.initialize.textTextures");
            impl_->updateTextTextures(true);
        }
    }
}

void ScriptRuntime::invokeEntryPoint(const std::string& functionName) {
    if (impl_ && (impl_->nativeBackend || impl_->state) && !functionName.empty()) {
        impl_->floatStack.clear();
        impl_->stringStack.clear();
        const std::size_t errorCount = impl_->errors.size();
        const bool invoked = impl_->nativeBackend ? impl_->executeNativeFunction(functionName)
                                                  : impl_->invoke(functionName.c_str());
        if (!invoked && impl_->errors.size() == errorCount) {
            impl_->log(LogLevel::Warning, "warning: entry point " + functionName + " not found");
        }
    }
}

float ScriptRuntime::invokeSystemTrigger(const std::string& triggerName) {
    if (!impl_ || (!impl_->nativeBackend && !impl_->state) ||
        !impl_->localState.supportsSystemTrigger(triggerName)) {
        return 0.0F;
    }
    impl_->floatStack.clear();
    impl_->stringStack.clear();
    const std::string functionName = "trigger_" + scriptName(triggerName);
    const std::size_t errorCount = impl_->errors.size();
    const bool invoked = impl_->nativeBackend ? impl_->executeNativeFunction(functionName)
                                              : impl_->invoke(functionName.c_str());
    if (!invoked && impl_->errors.size() == errorCount &&
        impl_->warnedMissingSystemTriggers.insert(lower(triggerName)).second) {
        impl_->log(LogLevel::Warning,
                   "warning: system trigger " + triggerName + " -> " + functionName + " not found");
    }
    return impl_->nativePeekFloat();
}

void ScriptRuntime::invokeInputEvent(const std::string& keyName, bool pressed) {
    if (!impl_ || keyName.empty()) {
        return;
    }
    const std::string normalized = lower(keyName);
    impl_->localState.set("key_pressed", pressed ? 1.0 : 0.0);
    impl_->localState.setString("key_name", normalized);
    const std::string functionName =
        "key_" + scriptName(normalized) + (pressed ? "_pressed" : "_released");
    if (impl_->nativeBackend || impl_->state) {
        impl_->floatStack.clear();
        impl_->stringStack.clear();
        const bool invoked = impl_->nativeBackend ? impl_->executeNativeFunction(functionName)
                                                  : impl_->invoke(functionName.c_str());
        if (!invoked) {
            impl_->log(LogLevel::Warning, "warning: key event " + normalized +
                                              (pressed ? " pressed" : " released") + " -> " +
                                              functionName + " not found");
        }
    }
}

void ScriptRuntime::invokeKeyBinding(const std::string& bindingName, bool pressed, bool logEvent) {
    if (!impl_ || bindingName.empty()) {
        return;
    }
    const std::string normalized = lower(bindingName);
    if (impl_->configuration.scripts.empty() &&
        impl_->localState.objectKind() == ScriptObjectKind::Vehicle) {
        openbus::scripting::dispatchScriptlessVehicleWeatherKey(impl_->localState, normalized,
                                                                pressed);
    }
    impl_->localState.set("key_pressed", pressed ? 1.0 : 0.0);
    impl_->localState.setString("key_name", normalized);
    bool invoked = false;
    const std::string functionName = "trigger_" + scriptName(normalized) + (pressed ? "" : "_off");
    if (impl_->nativeBackend || impl_->state) {
        impl_->floatStack.clear();
        impl_->stringStack.clear();
        invoked = impl_->nativeBackend ? impl_->executeNativeFunction(functionName)
                                       : impl_->invoke(functionName.c_str());
        if (!invoked) {
            if (logEvent && hasScriptEntryPoint(functionName)) {
                impl_->log(LogLevel::Warning, "warning: key binding " + normalized +
                                                  (pressed ? " pressed" : " released") + " -> " +
                                                  functionName + " not found");
            }
        } else if (logEvent) {
            // impl_->log("trigger ran: " + functionName + " (key binding " + normalized +
            //            (pressed ? " pressed)" : " released)"));
        }
    }
}

void ScriptRuntime::invokeMouseEvent(const std::string& eventName) {
    if (!impl_ || eventName.empty()) {
        return;
    }
    const std::string normalized = lower(eventName);
    impl_->localState.setString("mouse_event", normalized);
    if (impl_->nativeBackend || impl_->state) {
        impl_->floatStack.clear();
        impl_->stringStack.clear();
        const std::string functionName = "trigger_" + scriptName(normalized);
        const bool invoked = impl_->nativeBackend ? impl_->executeNativeFunction(functionName)
                                                  : impl_->invoke(functionName.c_str());
        if (!invoked) {
            impl_->log(LogLevel::Warning,
                       "warning: mouse event " + normalized + " -> " + functionName + " not found");
        } else {
            // impl_->log("trigger ran: " + functionName + " (mouse event " + normalized + ")");
        }
    }
}

bool ScriptRuntime::hasScriptEntryPoint(const std::string& functionName) const {
    if (!impl_ || functionName.empty()) {
        return false;
    }
    const std::string normalized = scriptName(functionName);
    if (impl_->nativeBackend) {
        for (const std::shared_ptr<const OscProgram>& program : impl_->nativePrograms) {
            if (program->functions.find(normalized) != program->functions.end()) {
                return true;
            }
        }
        return false;
    }
    if (!impl_->state) {
        return false;
    }
    lua_rawgeti(impl_->state, LUA_REGISTRYINDEX, impl_->scriptEnvironment.reference);
    lua_getfield(impl_->state, -1, normalized.c_str());
    const bool found = lua_isfunction(impl_->state, -1) != 0;
    lua_pop(impl_->state, 2);
    return found;
}

void ScriptRuntime::invokeMouseRelease(const std::string& eventName) {
    if (!impl_ || eventName.empty()) {
        return;
    }
    const std::string normalized = lower(eventName);
    impl_->localState.setString("mouse_event", normalized);
    if (impl_->nativeBackend || impl_->state) {
        impl_->floatStack.clear();
        impl_->stringStack.clear();
        const std::string functionName = "trigger_" + scriptName(normalized) + "_off";
        // Toggle controls need not define a release handler.
        if (!hasScriptEntryPoint(functionName)) {
            return;
        }
        const bool invoked = impl_->nativeBackend ? impl_->executeNativeFunction(functionName)
                                                  : impl_->invoke(functionName.c_str());
        if (!invoked) {
            impl_->log(LogLevel::Warning, "warning: mouse release " + normalized + " -> " +
                                              functionName + " not found");
        } else {
            // impl_->log("trigger ran: " + functionName + " (mouse release " + normalized + ")");
        }
    }
}

void ScriptRuntime::invokeMouseDrag(const std::string& eventName, float deltaX, float deltaY,
                                    float cursorX, float cursorY) {
    if (!impl_ || eventName.empty()) {
        return;
    }
    const std::string normalized = lower(eventName);
    impl_->localState.set("mouse_drag_x", deltaX);
    impl_->localState.set("mouse_drag_y", deltaY);
    impl_->localState.set("mouse_cursor_x", cursorX);
    impl_->localState.set("mouse_cursor_y", cursorY);
    // GLFW and the authored OMSI drag handlers use screen-space Y deltas: positive
    // means moving down. Keep that convention unchanged for every mouse event;
    // object scripts provide any control-specific scale or sign themselves.
    Variables& system = impl_->sharedState.sharedVariables();
    struct ScopedMouseMotion {
        Variables& variables;
        float previousX;
        float previousY;
        ~ScopedMouseMotion() {
            variables.set("mouse_x", previousX);
            variables.set("mouse_y", previousY);
        }
    } motion{system, system.get("mouse_x"), system.get("mouse_y")};
    system.set("mouse_x", deltaX);
    system.set("mouse_y", deltaY);
    impl_->localState.setString("mouse_event", normalized);
    if (impl_->nativeBackend || impl_->state) {
        impl_->floatStack.clear();
        impl_->stringStack.clear();
        const std::string functionName = "trigger_" + scriptName(normalized) + "_drag";
        // _drag is optional, even for a mesh whose button remains held.
        if (!hasScriptEntryPoint(functionName)) {
            return;
        }
        const bool invoked = impl_->nativeBackend ? impl_->executeNativeFunction(functionName)
                                                  : impl_->invoke(functionName.c_str());
        if (!invoked) {
            impl_->log(LogLevel::Warning,
                       "warning: mouse drag " + normalized + " -> " + functionName + " not found");
        }
    }
}

bool ScriptRuntime::copyScriptTexture(int index, ScriptTextureSnapshot& snapshot) const {
    return impl_ && impl_->copyScriptTexture(index, snapshot);
}

bool ScriptRuntime::copyTextTexture(int index, ScriptTextureSnapshot& snapshot) const {
    return impl_ && impl_->copyTextTexture(index, snapshot);
}

bool ScriptRuntime::copyScriptTextureIfChanged(int index, std::uint64_t knownRevision,
                                               ScriptTextureSnapshot& snapshot) const {
    return impl_ && impl_->copyScriptTextureIfChanged(index, knownRevision, snapshot);
}

bool ScriptRuntime::copyTextTextureIfChanged(int index, std::uint64_t knownRevision,
                                             ScriptTextureSnapshot& snapshot) const {
    return impl_ && impl_->copyTextTextureIfChanged(index, knownRevision, snapshot);
}

void ScriptRuntime::update(bool isAiVehicle) {
    if (impl_ && impl_->localState.objectKind() == ScriptObjectKind::Vehicle) {
        const auto& sharedVariables = impl_->sharedState.sharedVariables();
        const bool scriptless = impl_->configuration.scripts.empty();
        // Scripted vehicles see the climate derived from their previous-frame authored cabin air.
        openbus::scripting::updateVehicleCabinClimate(impl_->localState,
                                                      {sharedVariables.get("weather_temperature"),
                                                       sharedVariables.get("weather_abshum"),
                                                       sharedVariables.get("timegap")},
                                                      !scriptless);
        if (scriptless)
            openbus::scripting::updateScriptlessVehicleWeather(impl_->localState,
                                                               sharedVariables.get("timegap"));
    }
    if (impl_ && (impl_->nativeBackend || impl_->state)) {
        impl_->floatStack.clear();
        impl_->stringStack.clear();
        {
            openbus::rendering::TraceScope frameTrace("script", "ScriptRuntime.update.frame");
            if (impl_->nativeBackend) {
                if (isAiVehicle && !impl_->executeNativeFunction("frame_ai")) {
                    impl_->executeNativeFunction("frame");
                } else if (!isAiVehicle) {
                    impl_->executeNativeFunction("frame");
                }
            } else {
                impl_->invokeFrame(isAiVehicle);
            }
        }
        if (impl_->localState.get("refresh_strings") != 0.0 ||
            impl_->localState.stringRevision() != impl_->lastTextTextureStringRevision) {
            openbus::rendering::TraceScope textTextureTrace("script",
                                                            "ScriptRuntime.update.textTextures");
            impl_->updateTextTextures();
        }
    }
}
