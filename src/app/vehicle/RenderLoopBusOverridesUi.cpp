#include "app/runtime/RenderLoopInternal.h"
#include "app/weather/CustomWeatherUi.h"
#include "app/ImGuiScale.h"
#include "app/runtime/ScopedSwapInterval.h"
#include "app/SteamPresence.h"
#include "app/traffic/PlayerTimetableDiagnostics.h"
#include "config/VehicleCatalog.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "map/validation/MapAssetValidation.h"
#include "physics/BusConfiguration.h"
#include "render/AssetRequestManager.h"

#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/render/DiligentFrameRenderer.h"
#include "app/window/DiligentGraphicsPreferences.h"
#endif

#include <imgui.h>

#include <algorithm>
#include <array>

#include <cctype>
#include <cmath>
#include <chrono>
#include <ctime>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <string>
#include <system_error>

void RenderLoop::drawBusOverridesUi(const BusSimulation& simulation,
                                    const openbus::rendering::Matrix4& viewProjection,
                                    const openbus::rendering::PaniniProjection* panini) {
    if (!imguiEnabled_ || !busOverridesEditorOpen_ || renderingReflection_ || captureMode_) {
        return;
    }

    Vehicle* const vehicle = playerVehicle_ != nullptr ? playerVehicle_ : mapBusVehicle_;
    if (vehicle == nullptr || !vehicle->sharedDefinition) {
        closeBusOverridesEditor(false);
        return;
    }

    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + openbus::ui::px(20.0F),
                                   viewport->WorkPos.y + openbus::ui::px(20.0F)),
                            ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(openbus::ui::windowSize(520.0F, 720.0F), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Bus Overrides", &busOverridesEditorOpen_,
                      ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings)) {
        ImGui::End();
        if (!busOverridesEditorOpen_) {
            closeBusOverridesEditor(false);
        }
        return;
    }

    if (ImGui::Button("Back to pause menu")) {
        closeBusOverridesEditor(false);
        ImGui::End();
        return;
    }
    ImGui::SameLine();
    if (ImGui::Button("Resume game")) {
        closeBusOverridesEditor(true);
        ImGui::End();
        return;
    }
    ImGui::Separator();

    if (!busOverridesLoaded_) {
        ImGui::TextWrapped("Bus Overrides could not be loaded from %s.",
                           openbus::pathToUtf8(busOverridesPath_).c_str());
        ImGui::TextWrapped("%s", busOverridesStatus_.c_str());
        ImGui::End();
        if (!busOverridesEditorOpen_) {
            closeBusOverridesEditor(false);
        }
        return;
    }

    const openbus::app::BusOverrideIdentity identity = busOverrideIdentity(*vehicle);
    static constexpr std::array<const char*, 3> scopeNames = {"Model", "Bus configuration",
                                                              "Appearance"};
    busOverridesScopeSelection_ = std::clamp(busOverridesScopeSelection_, 0, 2);
    for (std::size_t index = 0; index < scopeNames.size(); ++index) {
        const auto scope = static_cast<openbus::app::BusOverrideScope>(index);
        const bool available = !openbus::app::busOverrideTargetKey(scope, identity).empty();
        const bool selected = static_cast<int>(index) == busOverridesScopeSelection_;
        ImGui::BeginDisabled(!available);
        if (selected) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18F, 0.38F, 0.62F, 1.0F));
        }
        if (ImGui::Button(scopeNames[index]) && available) {
            busOverridesScopeSelection_ = static_cast<int>(index);
        }
        if (selected) {
            ImGui::PopStyleColor();
        }
        ImGui::EndDisabled();
        if (index + 1 < scopeNames.size()) {
            ImGui::SameLine();
        }
    }
    const auto selectedScope =
        static_cast<openbus::app::BusOverrideScope>(busOverridesScopeSelection_);
    const std::string targetKey = openbus::app::busOverrideTargetKey(selectedScope, identity);
    if (targetKey.empty()) {
        ImGui::TextWrapped("This vehicle does not have an identity for the selected scope.");
        ImGui::End();
        if (!busOverridesEditorOpen_) {
            closeBusOverridesEditor(false);
        }
        return;
    }
    ImGui::TextWrapped("Target: %s", targetKey.c_str());
    const auto* effectiveRecord = openbus::app::findBusOverride(busOverrides_, identity);
    if (effectiveRecord != nullptr) {
        static constexpr std::array<const char*, 3> effectiveScopeNames = {
            "Model", "Bus configuration", "Appearance"};
        ImGui::Text("Effective scope: %s",
                    effectiveScopeNames[static_cast<std::size_t>(effectiveRecord->scope)]);
        if (selectedScope < effectiveRecord->scope) {
            ImGui::TextDisabled(
                "The selected scope is not active; its edits will not affect this vehicle until "
                "the effective override is removed.");
        } else if (selectedScope > effectiveRecord->scope) {
            ImGui::TextDisabled(
                "This more-specific scope will take effect when its first override is created.");
        }
    } else {
        ImGui::TextUnformatted("Effective scope: none");
    }
    ImGui::TextDisabled("One matching scope is applied at a time: Appearance, then Bus "
                        "configuration, then Model. Records do not merge.");

    const auto findSelectedRecord = [&]() -> const openbus::app::BusOverrideRecord* {
        const auto found =
            std::find_if(busOverrides_.records.begin(), busOverrides_.records.end(),
                         [&](const openbus::app::BusOverrideRecord& record) {
                             return record.scope == selectedScope && record.targetKey == targetKey;
                         });
        return found == busOverrides_.records.end() ? nullptr : &*found;
    };
    const auto ensureSelectedRecord = [&]() -> openbus::app::BusOverrideRecord& {
        return openbus::app::getOrCreateBusOverride(busOverrides_, selectedScope, identity);
    };
    const auto applySelectedOverridesToVehicle = [&]() {
        if (vehicle == playerVehicle_) {
            applyCurrentBusOverrides();
            return;
        }
        const openbus::app::BusOverrideRecord* record =
            openbus::app::findBusOverride(busOverrides_, identity);
        if (record != nullptr) {
            vehicle->applyBusOverrides(*record);
            vehicle->setupOptions.busOverride =
                std::make_shared<const openbus::app::BusOverrideRecord>(*record);
        } else {
            vehicle->applyBusOverrides({});
            vehicle->setupOptions.busOverride.reset();
        }
    };
    std::vector<VehicleCamera> cameraEntries;
    for (const VehicleCamera& camera : vehicle->sharedDefinition->vehicleConfiguration.cameras) {
        if (camera.kind == VehicleCameraKind::Driver ||
            camera.kind == VehicleCameraKind::Passenger ||
            camera.kind == VehicleCameraKind::Reflexion ||
            camera.kind == VehicleCameraKind::Reflexion2) {
            cameraEntries.push_back(camera);
        }
    }
    if (const auto* effectiveRecord = openbus::app::findBusOverride(busOverrides_, identity)) {
        for (std::size_t index = 0; index < cameraEntries.size(); ++index) {
            const std::string id =
                openbus::app::busOverrideCameraId(cameraEntries[index], index, cameraEntries);
            const auto found = effectiveRecord->cameras.find(id);
            if (found == effectiveRecord->cameras.end()) {
                continue;
            }
            auto& camera = cameraEntries[index];
            for (std::size_t axis = 0; axis < camera.position.size(); ++axis) {
                camera.position[axis] += found->second.positionOffset[axis];
            }
            camera.pan += found->second.panOffsetDegrees;
            camera.tilt += found->second.tiltOffsetDegrees;
            camera.orbitDistance =
                std::max(0.0, camera.orbitDistance + found->second.orbitDistanceOffset);
            if (found->second.fieldOfView) {
                camera.fieldOfView = *found->second.fieldOfView;
            }
        }
    }
    const auto vehicleFocusTransform = [&]() {
        if (vehicle == playerVehicle_) {
            return openbus::rendering::multiplyMatrix4(
                openbus::rendering::poseMatrix(simulation.chassisPose()),
                openbus::rendering::translationMatrix({0.0, 0.0, vehicle->modelOffsetZ}));
        }
        if (vehicle->odeSimulation != nullptr) {
            return openbus::rendering::multiplyMatrix4(
                openbus::rendering::poseMatrix(vehicle->odeSimulation->chassisPose()),
                openbus::rendering::translationMatrix({0.0, 0.0, vehicle->modelOffsetZ}));
        }
        VehiclePlacement placement = vehicle->trafficRenderPlacement.value_or(vehicle->placement);
        if (mapRenderer_ != nullptr && !vehicle->followsMapTrafficRoute) {
            placement.position[2] =
                mapRenderer_->terrainHeightAt(placement.position[0], placement.position[1])
                    .value_or(placement.position[2]);
        }
        const VehiclePlacement modelRoot =
            openbus::rendering::makeModelRootPlacement(placement, vehicle->modelOffsetZ);
        auto transform = openbus::rendering::translationMatrix(modelRoot.position);
        transform = openbus::rendering::multiplyMatrix4(
            transform, openbus::rendering::rotationMatrix(placement.yawDegrees, 0.0, 0.0, 1.0));
        transform = openbus::rendering::multiplyMatrix4(
            transform, openbus::rendering::rotationMatrix(-placement.pitchDegrees, 0.0, 1.0, 0.0));
        transform = openbus::rendering::multiplyMatrix4(
            transform, openbus::rendering::rotationMatrix(placement.rollDegrees, 1.0, 0.0, 0.0));
        return openbus::rendering::multiplyMatrix4(
            transform, openbus::rendering::translationMatrix({0.0, 0.0, vehicle->modelOffsetZ}));
    };
    const auto focusItem = [&](const std::string& id) {
        std::array<double, 3> localPosition = {};
        std::array<double, 3> localDirection = {1.0, 0.0, 0.0};
        auto sourceTransform = vehicleFocusTransform();
        bool foundSource = false;
        if (id.rfind("camera:", 0) == 0) {
            const std::string cameraId = id.substr(7);
            for (std::size_t index = 0; index < cameraEntries.size(); ++index) {
                if (openbus::app::busOverrideCameraId(cameraEntries[index], index, cameraEntries) !=
                    cameraId) {
                    continue;
                }
                const VehicleCamera& camera = cameraEntries[index];
                const bool mirror = camera.kind == VehicleCameraKind::Reflexion ||
                                    camera.kind == VehicleCameraKind::Reflexion2;
                constexpr double degreesToRadians = std::numbers::pi / 180.0;
                const double pan = (mirror ? 1.0 : -1.0) * camera.pan * degreesToRadians;
                const double tilt = camera.tilt * degreesToRadians;
                localPosition = {camera.position[1], -camera.position[0], camera.position[2]};
                localDirection = {std::cos(tilt) * std::cos(pan), std::cos(tilt) * std::sin(pan),
                                  std::sin(tilt)};
                foundSource = true;
                break;
            }
        } else if (id.rfind("interior:", 0) == 0) {
            const auto found = std::find_if(
                vehicle->interiorLightCopies.begin(), vehicle->interiorLightCopies.end(),
                [&](const Vehicle::InteriorLightCopy& copy) { return copy.id == id; });
            if (found != vehicle->interiorLightCopies.end()) {
                localPosition = {found->light.position[1], -found->light.position[0],
                                 found->light.position[2]};
                foundSource = true;
            } else {
                std::size_t index = 0;
                const auto [end, error] =
                    std::from_chars(id.data() + 9, id.data() + id.size(), index);
                if (error == std::errc{} && end == id.data() + id.size() &&
                    index < vehicle->interiorLights.size()) {
                    const auto& light = vehicle->interiorLights[index];
                    localPosition = {light.position[1], -light.position[0], light.position[2]};
                    foundSource = true;
                }
            }
        } else if (id.rfind("spotlight:", 0) == 0) {
            const auto found = std::find(vehicle->spotlightSourceIds.begin(),
                                         vehicle->spotlightSourceIds.end(), id);
            if (found != vehicle->spotlightSourceIds.end()) {
                const std::size_t index =
                    static_cast<std::size_t>(found - vehicle->spotlightSourceIds.begin());
                if (index < vehicle->spotlights.size()) {
                    const auto& parameters = vehicle->spotlights[index].parameters;
                    localPosition = {parameters[1], -parameters[0], parameters[2]};
                    localDirection = {parameters[4], -parameters[3], parameters[5]};
                    foundSource = true;
                }
            }
        } else if (id.rfind("enhanced:", 0) == 0) {
            std::size_t index = 0;
            const auto [end, error] = std::from_chars(id.data() + 9, id.data() + id.size(), index);
            if (error == std::errc{} && end == id.data() + id.size() &&
                index < vehicle->enhancedLights.size()) {
                const auto& light = vehicle->enhancedLights[index];
                if (light.parameters.size() >= 3) {
                    localPosition = {light.parameters[1], -light.parameters[0],
                                     light.parameters[2]};
                    if (light.enhanced && light.parameters.size() >= 6) {
                        localDirection = {light.parameters[4], -light.parameters[3],
                                          light.parameters[5]};
                    }
                    foundSource = true;
                }
            }
            if (foundSource) {
                for (const auto& part : vehicle->displayLists) {
                    const auto batch = std::find_if(
                        part.enhancedLightBatches.begin(), part.enhancedLightBatches.end(),
                        [&](const auto& candidate) { return candidate.sourceId == id; });
                    if (batch != part.enhancedLightBatches.end()) {
                        sourceTransform = openbus::rendering::multiplyMatrix4(
                            sourceTransform, vehicle->animationTransformForPart(part));
                        break;
                    }
                }
            }
        } else if (id.rfind("copy:", 0) == 0) {
            const auto interiorCopy = std::find_if(
                vehicle->interiorLightCopies.begin(), vehicle->interiorLightCopies.end(),
                [&](const Vehicle::InteriorLightCopy& copy) { return copy.id == id; });
            if (interiorCopy != vehicle->interiorLightCopies.end()) {
                localPosition = {interiorCopy->light.position[1], -interiorCopy->light.position[0],
                                 interiorCopy->light.position[2]};
                foundSource = true;
            } else {
                const auto spotlightCopy = std::find(vehicle->spotlightSourceIds.begin(),
                                                     vehicle->spotlightSourceIds.end(), id);
                if (spotlightCopy != vehicle->spotlightSourceIds.end()) {
                    const std::size_t index = static_cast<std::size_t>(
                        spotlightCopy - vehicle->spotlightSourceIds.begin());
                    if (index < vehicle->spotlights.size()) {
                        const auto& parameters = vehicle->spotlights[index].parameters;
                        localPosition = {parameters[1], -parameters[0], parameters[2]};
                        localDirection = {parameters[4], -parameters[3], parameters[5]};
                        foundSource = true;
                    }
                }
                if (!foundSource) {
                    for (const auto& part : vehicle->displayLists) {
                        const auto batch = std::find_if(
                            part.enhancedLightBatches.begin(), part.enhancedLightBatches.end(),
                            [&](const auto& candidate) { return candidate.sourceId == id; });
                        if (batch == part.enhancedLightBatches.end() ||
                            batch->lightIndex >= vehicle->enhancedLights.size()) {
                            continue;
                        }
                        const auto& light = vehicle->enhancedLights[batch->lightIndex];
                        if (light.parameters.size() >= 3) {
                            localPosition = {light.parameters[1], -light.parameters[0],
                                             light.parameters[2]};
                            if (light.enhanced && light.parameters.size() >= 6) {
                                localDirection = {light.parameters[4], -light.parameters[3],
                                                  light.parameters[5]};
                            }
                            sourceTransform = openbus::rendering::multiplyMatrix4(
                                sourceTransform, vehicle->animationTransformForPart(part));
                            foundSource = true;
                        }
                        break;
                    }
                }
            }
        }
        if (!foundSource) {
            return;
        }
        const auto worldPosition = openbus::rendering::transformPoint(
            sourceTransform, {localPosition[0], localPosition[1], localPosition[2], 1.0});
        auto worldDirection = openbus::rendering::transformPoint(
            sourceTransform, {localDirection[0], localDirection[1], localDirection[2], 0.0});
        const double directionLength =
            std::hypot(worldDirection[0], worldDirection[1], worldDirection[2]);
        if (directionLength <= 1.0e-9) {
            return;
        }
        for (std::size_t axis = 0; axis < 3; ++axis) {
            worldDirection[axis] /= directionLength;
        }
        freeCameraPose_.position = {worldPosition[0] + worldDirection[0],
                                    worldPosition[1] + worldDirection[1],
                                    worldPosition[2] + worldDirection[2]};
        freeCameraPose_.yawRadians = std::atan2(-worldDirection[1], -worldDirection[0]);
        freeCameraPose_.pitchRadians =
            std::atan2(-worldDirection[2], std::hypot(worldDirection[0], worldDirection[1]));
        busOverridesWorldGizmoPosition_ = {worldPosition[0], worldPosition[1], worldPosition[2]};
        busOverridesWorldGizmoItem_ = id;
        busOverridesWorldGizmoPositionValid_ = true;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            std::array<double, 4> axisDirection = {};
            axisDirection[axis] = 1.0;
            const auto transformedAxis = openbus::rendering::transformPoint(
                sourceTransform, {axisDirection[0], axisDirection[1], axisDirection[2], 0.0});
            const double axisLength =
                std::hypot(transformedAxis[0], transformedAxis[1], transformedAxis[2]);
            if (axisLength > 1.0e-9) {
                busOverridesWorldGizmoAxes_[axis] = {transformedAxis[0] / axisLength,
                                                     transformedAxis[1] / axisLength,
                                                     transformedAxis[2] / axisLength};
            }
        }
        freeCameraEnabled_ = true;
    };
    const auto editVector3 = [](const char* label, std::array<double, 3>& value, float speed,
                                float minimum, float maximum) {
        float edited[3] = {static_cast<float>(value[0]), static_cast<float>(value[1]),
                           static_cast<float>(value[2])};
        if (!ImGui::DragFloat3(label, edited, speed, minimum, maximum, "%.3f")) {
            return false;
        }
        for (std::size_t axis = 0; axis < value.size(); ++axis) {
            value[axis] = edited[axis];
        }
        return true;
    };
    const auto positionOffsetToLocal = [](const std::array<double, 3>& offset) {
        return std::array<double, 3>{offset[1], -offset[0], offset[2]};
    };
    const auto localPositionToOffset = [](const std::array<double, 3>& position) {
        return std::array<double, 3>{-position[1], position[0], position[2]};
    };
    const auto shiftWorldGizmoAnchor = [&](const std::array<double, 3>& localDelta) {
        if (!busOverridesWorldGizmoPositionValid_ ||
            busOverridesWorldGizmoItem_ != busOverridesSelectedItem_ ||
            (effectiveRecord != nullptr && selectedScope < effectiveRecord->scope)) {
            return;
        }
        for (std::size_t axis = 0; axis < localDelta.size(); ++axis) {
            for (std::size_t component = 0; component < localDelta.size(); ++component) {
                busOverridesWorldGizmoPosition_[component] +=
                    busOverridesWorldGizmoAxes_[axis][component] * localDelta[axis];
            }
        }
    };
    const auto editOmsiPositionOffset = [&](const char* label, std::array<double, 3>& omsiOffset) {
        auto localOffset = positionOffsetToLocal(omsiOffset);
        const auto previousOffset = localOffset;
        if (!editVector3(label, localOffset, 0.01F, -1000.0F, 1000.0F)) {
            return false;
        }
        omsiOffset = localPositionToOffset(localOffset);
        std::array<double, 3> delta = {};
        for (std::size_t axis = 0; axis < delta.size(); ++axis) {
            delta[axis] = localOffset[axis] - previousOffset[axis];
        }
        shiftWorldGizmoAnchor(delta);
        return true;
    };
    const auto setTemporaryEnabled = [&](const std::string& id) {
        const std::string key = std::to_string(vehicle->motionObjectId) + "|" + id;
        const auto found = temporaryBusLightEnabled_.find(key);
        const bool hasTemporaryValue = found != temporaryBusLightEnabled_.end();
        bool enabled = hasTemporaryValue && found->second;
        if (ImGui::Checkbox("Force enabled temporarily", &enabled)) {
            temporaryBusLightEnabled_.insert_or_assign(key, enabled);
            vehicle->temporaryBusLightEnabled.insert_or_assign(id, enabled);
        }
        if (hasTemporaryValue) {
            ImGui::SameLine();
            if (ImGui::SmallButton("Clear temporary")) {
                temporaryBusLightEnabled_.erase(key);
                vehicle->temporaryBusLightEnabled.erase(id);
            }
        }
    };

    struct EditorItem {
        std::string id;
        std::string label;
        std::string category;
    };
    const auto& model = vehicle->sharedDefinition->modelConfiguration;
    std::vector<EditorItem> items;
    const auto addLightItems = [&](const char* category, const char* kind, std::size_t count) {
        for (std::size_t index = 0; index < count; ++index) {
            items.push_back({openbus::app::busOverrideLightId(kind, index),
                             std::string(category) + " " + std::to_string(index), category});
        }
    };
    addLightItems("Interior", "interior", model.interiorLights.size());
    addLightItems("Enhanced", "enhanced", model.enhancedLights.size());
    addLightItems("Spotlight", "spotlight", model.spotlights.size());
    if (const auto* record = findSelectedRecord()) {
        for (const auto& copy : record->copies) {
            items.push_back({copy.id, "Copy " + copy.id, "Light copies"});
        }
    }
    for (std::size_t index = 0; index < cameraEntries.size(); ++index) {
        const std::string id =
            openbus::app::busOverrideCameraId(cameraEntries[index], index, cameraEntries);
        const bool mirror = cameraEntries[index].kind == VehicleCameraKind::Reflexion ||
                            cameraEntries[index].kind == VehicleCameraKind::Reflexion2;
        items.push_back({"camera:" + id, std::string(mirror ? "Mirror " : "Camera ") + id,
                         "Cameras and mirrors"});
    }
    if (!busOverridesSelectedItem_.empty() &&
        std::none_of(items.begin(), items.end(), [&](const EditorItem& item) {
            return item.id == busOverridesSelectedItem_;
        })) {
        busOverridesSelectedItem_.clear();
    }

    const auto drawItemButtons = [&](std::string_view category) {
        bool first = true;
        for (const auto& item : items) {
            if (item.category != category) {
                continue;
            }
            first = false;
            const bool selected = item.id == busOverridesSelectedItem_;
            ImGui::PushID(item.id.c_str());
            if (selected) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18F, 0.38F, 0.62F, 1.0F));
            }
            if (ImGui::Button(item.label.c_str(), openbus::ui::px(260.0F, 0.0F))) {
                busOverridesSelectedItem_ = item.id;
                focusItem(item.id);
            }
            if (selected) {
                ImGui::PopStyleColor();
            }
            ImGui::PopID();
        }
        if (first) {
            ImGui::TextDisabled("None");
        }
    };

    ImGui::Separator();
    if (ImGui::CollapsingHeader("Vehicle lights", ImGuiTreeNodeFlags_DefaultOpen)) {
        drawItemButtons("Interior");
        drawItemButtons("Enhanced");
        drawItemButtons("Spotlight");
        drawItemButtons("Light copies");
    }
    if (ImGui::CollapsingHeader("Cameras and mirrors", ImGuiTreeNodeFlags_DefaultOpen)) {
        drawItemButtons("Cameras and mirrors");
    }

    bool persistentChanged = false;
    const auto selectedItem = std::find_if(items.begin(), items.end(), [&](const EditorItem& item) {
        return item.id == busOverridesSelectedItem_;
    });
    if (selectedItem != items.end()) {
        ImGui::Separator();
        ImGui::TextWrapped("Selected: %s", selectedItem->label.c_str());
        bool selectedItemIsInterior = selectedItem->id.rfind("interior:", 0) == 0;
        if (selectedItem->id.rfind("copy:", 0) == 0) {
            if (const auto* record = findSelectedRecord()) {
                const auto copy = std::find_if(
                    record->copies.begin(), record->copies.end(),
                    [&](const auto& candidate) { return candidate.id == selectedItem->id; });
                selectedItemIsInterior =
                    copy != record->copies.end() && copy->sourceId.rfind("interior:", 0) == 0;
            }
        }
        if (selectedItemIsInterior) {
            busOverridesWorldGizmoMode_ = 0;
        }
        if (ImGui::Button("Move gizmo")) {
            busOverridesWorldGizmoMode_ = 0;
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(selectedItemIsInterior);
        if (ImGui::Button("Rotate gizmo")) {
            busOverridesWorldGizmoMode_ = 1;
        }
        ImGui::EndDisabled();
        ImGui::TextDisabled(
            "World gizmo: drag red X, green Y, blue Z axes or rings. Numeric fields remain "
            "available below.");
        const auto applyWorldTranslation = [&](std::array<double, 3>& positionOffset,
                                               const std::array<double, 3>& delta) {
            auto localOffset = positionOffsetToLocal(positionOffset);
            for (std::size_t axis = 0; axis < localOffset.size(); ++axis) {
                localOffset[axis] += delta[axis];
            }
            positionOffset = localPositionToOffset(localOffset);
            shiftWorldGizmoAnchor(delta);
        };
        const bool selectedScopeCanEditWorld =
            effectiveRecord == nullptr || selectedScope >= effectiveRecord->scope;
        const auto drawWorldGizmo =
            [&](std::array<bool, 3> rotationAxes) -> BusOverrideWorldGizmoDelta {
            if (!busOverridesWorldGizmoPositionValid_ ||
                busOverridesWorldGizmoItem_ != selectedItem->id) {
                ImGui::TextDisabled("Select this source button to focus it and show its world "
                                    "gizmo.");
                return {};
            }
            return drawBusOverrideWorldGizmo(
                viewProjection, selectedItem->id, busOverridesWorldGizmoPosition_,
                busOverridesWorldGizmoAxes_, busOverridesWorldGizmoMode_, rotationAxes,
                selectedScopeCanEditWorld, panini);
        };
        if (selectedItem->id.rfind("camera:", 0) == 0) {
            const std::string cameraId = selectedItem->id.substr(7);
            const auto cameraIndex = std::find_if(
                cameraEntries.begin(), cameraEntries.end(), [&](const VehicleCamera& camera) {
                    const std::size_t index =
                        static_cast<std::size_t>(&camera - cameraEntries.data());
                    return openbus::app::busOverrideCameraId(camera, index, cameraEntries) ==
                           cameraId;
                });
            if (cameraIndex != cameraEntries.end()) {
                openbus::app::BusCameraOverride cameraOverride;
                if (const auto* currentRecord = findSelectedRecord()) {
                    const auto found = currentRecord->cameras.find(cameraId);
                    if (found != currentRecord->cameras.end()) {
                        cameraOverride = found->second;
                    }
                }
                const std::array<double, 3> effectivePosition = {
                    cameraIndex->position[1], -cameraIndex->position[0], cameraIndex->position[2]};
                ImGui::Text("Effective local position: X %.3f  Y %.3f  Z %.3f",
                            effectivePosition[0], effectivePosition[1], effectivePosition[2]);
                bool changed = editOmsiPositionOffset("Position offset (local X / Y / Z)",
                                                      cameraOverride.positionOffset);
                constexpr double minimumAngleOffset = -36000.0;
                constexpr double maximumAngleOffset = 36000.0;
                constexpr double minimumOrbitOffset = -1000.0;
                constexpr double maximumOrbitOffset = 1000.0;
                changed |= ImGui::DragScalar("Pan / local Z (degrees)", ImGuiDataType_Double,
                                             &cameraOverride.panOffsetDegrees, 0.1F,
                                             &minimumAngleOffset, &maximumAngleOffset, "%.2f");
                changed |= ImGui::DragScalar("Tilt / local Y (degrees)", ImGuiDataType_Double,
                                             &cameraOverride.tiltOffsetDegrees, 0.1F,
                                             &minimumAngleOffset, &maximumAngleOffset, "%.2f");
                changed |= ImGui::DragScalar("Orbit distance offset", ImGuiDataType_Double,
                                             &cameraOverride.orbitDistanceOffset, 0.01F,
                                             &minimumOrbitOffset, &maximumOrbitOffset, "%.3f");
                bool overrideFieldOfView = cameraOverride.fieldOfView.has_value();
                if (ImGui::Checkbox("Override camera FOV", &overrideFieldOfView)) {
                    cameraOverride.fieldOfView =
                        overrideFieldOfView ? std::optional<double>(
                                                  std::clamp(cameraIndex->fieldOfView, 1.0, 179.0))
                                            : std::nullopt;
                    changed = true;
                }
                if (cameraOverride.fieldOfView) {
                    double fieldOfView = *cameraOverride.fieldOfView;
                    if (ImGui::InputDouble("Camera FOV", &fieldOfView, 1.0, 5.0, "%.2f")) {
                        cameraOverride.fieldOfView = std::clamp(fieldOfView, 1.0, 179.0);
                        changed = true;
                    }
                }
                const BusOverrideWorldGizmoDelta gizmoDelta = drawWorldGizmo({false, true, true});
                if (busOverridesWorldGizmoMode_ == 0 &&
                    std::any_of(gizmoDelta.translation.begin(), gizmoDelta.translation.end(),
                                [](double delta) { return delta != 0.0; })) {
                    applyWorldTranslation(cameraOverride.positionOffset, gizmoDelta.translation);
                    changed = true;
                } else if (busOverridesWorldGizmoMode_ == 1) {
                    const bool reflectionCamera =
                        cameraIndex->kind == VehicleCameraKind::Reflexion ||
                        cameraIndex->kind == VehicleCameraKind::Reflexion2;
                    const double panSign = reflectionCamera ? 1.0 : -1.0;
                    cameraOverride.tiltOffsetDegrees -= gizmoDelta.rotationDegrees[1];
                    cameraOverride.panOffsetDegrees += panSign * gizmoDelta.rotationDegrees[2];
                    changed |= gizmoDelta.rotationDegrees[1] != 0.0 ||
                               gizmoDelta.rotationDegrees[2] != 0.0;
                }
                if (changed) {
                    ensureSelectedRecord().cameras.insert_or_assign(cameraId, cameraOverride);
                    persistentChanged = true;
                }
            }
        } else {
            const bool isCopy = selectedItem->id.rfind("copy:", 0) == 0;
            const auto* currentRecord = findSelectedRecord();
            openbus::app::BusLightPoseOverride pose;
            std::string sourceId = selectedItem->id;
            bool hasPose = false;
            if (isCopy && currentRecord != nullptr) {
                const auto copy = std::find_if(
                    currentRecord->copies.begin(), currentRecord->copies.end(),
                    [&](const auto& candidate) { return candidate.id == selectedItem->id; });
                if (copy != currentRecord->copies.end()) {
                    sourceId = copy->sourceId;
                    pose = copy->pose;
                    hasPose = true;
                }
            } else if (currentRecord != nullptr) {
                const auto found = currentRecord->lights.find(selectedItem->id);
                if (found != currentRecord->lights.end()) {
                    pose = found->second;
                    hasPose = true;
                }
            }
            bool changed = ImGui::Checkbox("Persistently enabled", &pose.enabled);
            changed |=
                editOmsiPositionOffset("Position offset (local X / Y / Z)", pose.positionOffset);
            if (sourceId.rfind("interior:", 0) != 0) {
                changed |= editVector3("Rotation X / Y / Z (degrees)", pose.rotationDegrees, 0.1F,
                                       -36000.0F, 36000.0F);
            }
            std::array<bool, 3> rotationAxes = {false, false, false};
            if (sourceId.rfind("interior:", 0) != 0) {
                rotationAxes = {true, true, true};
            }
            const BusOverrideWorldGizmoDelta gizmoDelta = drawWorldGizmo(rotationAxes);
            if (busOverridesWorldGizmoMode_ == 0 &&
                std::any_of(gizmoDelta.translation.begin(), gizmoDelta.translation.end(),
                            [](double delta) { return delta != 0.0; })) {
                applyWorldTranslation(pose.positionOffset, gizmoDelta.translation);
                changed = true;
            } else if (busOverridesWorldGizmoMode_ == 1) {
                for (std::size_t axis = 0; axis < pose.rotationDegrees.size(); ++axis) {
                    pose.rotationDegrees[axis] += gizmoDelta.rotationDegrees[axis];
                }
                changed |= std::any_of(gizmoDelta.rotationDegrees.begin(),
                                       gizmoDelta.rotationDegrees.end(),
                                       [](double delta) { return delta != 0.0; });
            }
            if (changed) {
                auto& record = ensureSelectedRecord();
                if (isCopy) {
                    const auto copy = std::find_if(
                        record.copies.begin(), record.copies.end(),
                        [&](const auto& candidate) { return candidate.id == selectedItem->id; });
                    if (copy != record.copies.end()) {
                        copy->pose = pose;
                    }
                } else {
                    record.lights.insert_or_assign(selectedItem->id, pose);
                }
                persistentChanged = true;
            }
            setTemporaryEnabled(selectedItem->id);
            if (!isCopy && ImGui::Button("Duplicate light")) {
                auto& record = ensureSelectedRecord();
                record.lights.try_emplace(selectedItem->id, pose);
                std::size_t duplicateIndex = 1;
                std::string copyId;
                do {
                    copyId = "copy:" + selectedItem->id + ":" + std::to_string(duplicateIndex++);
                } while (std::any_of(record.copies.begin(), record.copies.end(),
                                     [&](const auto& copy) { return copy.id == copyId; }));
                record.copies.push_back({copyId, selectedItem->id, {}});
                busOverridesSelectedItem_ = copyId;
                persistentChanged = true;
            }
            if (isCopy && ImGui::Button("Remove copy")) {
                auto& record = ensureSelectedRecord();
                const std::string key =
                    std::to_string(vehicle->motionObjectId) + "|" + selectedItem->id;
                temporaryBusLightEnabled_.erase(key);
                vehicle->temporaryBusLightEnabled.erase(selectedItem->id);
                record.copies.erase(
                    std::remove_if(record.copies.begin(), record.copies.end(),
                                   [&](const auto& copy) { return copy.id == selectedItem->id; }),
                    record.copies.end());
                busOverridesSelectedItem_.clear();
                persistentChanged = true;
            }
            if (!isCopy && hasPose && ImGui::Button("Reset light override and its copies")) {
                auto& record = ensureSelectedRecord();
                record.lights.erase(selectedItem->id);
                for (const auto& copy : record.copies) {
                    if (copy.sourceId == selectedItem->id) {
                        const std::string key =
                            std::to_string(vehicle->motionObjectId) + "|" + copy.id;
                        temporaryBusLightEnabled_.erase(key);
                        vehicle->temporaryBusLightEnabled.erase(copy.id);
                    }
                }
                record.copies.erase(std::remove_if(record.copies.begin(), record.copies.end(),
                                                   [&](const auto& copy) {
                                                       return copy.sourceId == selectedItem->id;
                                                   }),
                                    record.copies.end());
                persistentChanged = true;
            }
        }
    } else {
        ImGui::TextDisabled("Select a light or mirror to edit it and focus the camera.");
    }

    auto fov = openbus::app::BusFieldOfViewOverride{};
    if (const auto* currentRecord = findSelectedRecord()) {
        fov = currentRecord->fieldOfView;
    }
    const auto editOptionalFov = [&](const char* label, std::optional<double>& value,
                                     double fallback) {
        ImGui::PushID(label);
        bool overrideValue = value.has_value();
        if (ImGui::Checkbox(label, &overrideValue)) {
            value = overrideValue ? std::optional<double>(fallback) : std::nullopt;
            persistentChanged = true;
        }
        if (value) {
            double edited = *value;
            ImGui::SameLine();
            if (ImGui::InputDouble("##fov", &edited, 1.0, 5.0, "%.1f")) {
                value = std::clamp(edited, 1.0, 179.0);
                persistentChanged = true;
            }
        }
        ImGui::PopID();
    };
    ImGui::Separator();
    ImGui::TextUnformatted("Driver field of view");
    editOptionalFov("Override default FOV", fov.defaultDegrees,
                    openbus::app::DEFAULT_FIELD_OF_VIEW);
    editOptionalFov("Override minimum FOV", fov.minimumDegrees, openbus::app::MIN_FIELD_OF_VIEW);
    editOptionalFov("Override maximum FOV", fov.maximumDegrees, openbus::app::MAX_FIELD_OF_VIEW);
    if (persistentChanged) {
        ensureSelectedRecord().fieldOfView = fov;
    }

    if (persistentChanged) {
        busOverridesDirty_ = true;
        busOverridesStatus_.clear();
        applySelectedOverridesToVehicle();
    }

    ImGui::Separator();
    ImGui::TextWrapped("Settings file: %s", openbus::pathToUtf8(busOverridesPath_).c_str());
    ImGui::BeginDisabled(!busOverridesDirty_);
    if (ImGui::Button("Save overrides")) {
        try {
            saveBusOverridesDraft();
            applySelectedOverridesToVehicle();
        } catch (const std::exception& error) {
            busOverridesStatus_ = error.what();
            busOverridesStatusIsError_ = true;
            gameLog.Error("Bus Overrides could not be saved: " + busOverridesStatus_);
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Revert unsaved changes")) {
        try {
            revertBusOverridesDraft();
            applySelectedOverridesToVehicle();
        } catch (const std::exception& error) {
            busOverridesStatus_ = error.what();
            busOverridesStatusIsError_ = true;
            gameLog.Error("Bus Overrides could not be reverted: " + busOverridesStatus_);
        }
    }
    ImGui::EndDisabled();
    const bool hasSelectedScopeRecord = findSelectedRecord() != nullptr;
    ImGui::BeginDisabled(!hasSelectedScopeRecord);
    if (ImGui::Button("Reset selected scope")) {
        busOverridesResetAllRequested_ = false;
        busOverridesResetConfirmationOpen_ = true;
        ImGui::OpenPopup("Confirm Bus Overrides reset");
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(busOverrides_.records.empty());
    if (ImGui::Button("Reset all overrides")) {
        busOverridesResetAllRequested_ = true;
        busOverridesResetConfirmationOpen_ = true;
        ImGui::OpenPopup("Confirm Bus Overrides reset");
    }
    ImGui::EndDisabled();
    if (ImGui::BeginPopupModal("Confirm Bus Overrides reset", nullptr,
                               ImGuiWindowFlags_AlwaysAutoResize)) {
        if (busOverridesResetAllRequested_) {
            ImGui::TextWrapped("Delete all saved Bus Overrides? This cannot be undone.");
        } else {
            ImGui::TextWrapped(
                "Delete the saved override for this scope? Unsaved edits in this scope will "
                "also be discarded.");
        }
        if (ImGui::Button("Confirm reset")) {
            const auto previousOverrides = busOverrides_;
            const bool previousDirty = busOverridesDirty_;
            if (busOverridesResetAllRequested_) {
                busOverrides_.records.clear();
            } else {
                busOverrides_.records.erase(
                    std::remove_if(busOverrides_.records.begin(), busOverrides_.records.end(),
                                   [&](const openbus::app::BusOverrideRecord& record) {
                                       return record.scope == selectedScope &&
                                              record.targetKey == targetKey;
                                   }),
                    busOverrides_.records.end());
            }
            busOverridesDirty_ = true;
            try {
                saveBusOverridesDraft();
                if (busOverridesResetAllRequested_) {
                    temporaryBusLightEnabled_.clear();
                    vehicle->temporaryBusLightEnabled.clear();
                }
                busOverridesSelectedItem_.clear();
                busOverridesStatus_ = "Overrides reset and saved.";
                busOverridesStatusIsError_ = false;
                applySelectedOverridesToVehicle();
            } catch (const std::exception& error) {
                busOverrides_ = previousOverrides;
                busOverridesDirty_ = previousDirty;
                applySelectedOverridesToVehicle();
                busOverridesStatus_ = error.what();
                busOverridesStatusIsError_ = true;
                gameLog.Error("Bus Overrides could not be reset: " + busOverridesStatus_);
            }
            busOverridesResetConfirmationOpen_ = false;
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            busOverridesResetConfirmationOpen_ = false;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
    if (!busOverridesStatus_.empty()) {
        if (busOverridesStatusIsError_) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.4F, 0.4F, 1.0F));
            ImGui::TextWrapped("%s", busOverridesStatus_.c_str());
            ImGui::PopStyleColor();
        } else {
            ImGui::TextWrapped("%s", busOverridesStatus_.c_str());
        }
    }
    ImGui::End();
    if (!busOverridesEditorOpen_) {
        closeBusOverridesEditor(false);
    }
}
