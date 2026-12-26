#include "app/runtime/RenderLoopInternal.h"
#include "app/ImGuiScale.h"
#include "app/weather/CustomWeatherUi.h"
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
void RenderLoop::drawPlayerTimetableSelectionUi() {
    selectedPlayerTimetableSelection_.reset();
    {
        RefreshPlayerTimetableCatalog();
        const auto& hof = playerVehicle_->scripts->hofData();
        const auto& lines = playerTimetableCatalog_.lines;
        if (!lines.empty()) {
            if (std::ranges::find(lines, selectedPlayerLineName_,
                                  &openbus::app::PlayerTimetableCatalogLine::name) == lines.end()) {
                selectedPlayerLineName_ = lines.front().name;
                selectedPlayerCourseIndex_ = 0;
                selectedPlayerCourseTripIndex_ = 0;
                selectedPlayerFirstStopIndex_ = 0;
            }
            if (ImGui::BeginCombo("Line", selectedPlayerLineName_.c_str())) {
                for (const auto& line : lines) {
                    const bool selected = line.name == selectedPlayerLineName_;
                    if (ImGui::Selectable(line.name.c_str(), selected)) {
                        selectedPlayerLineName_ = line.name;
                        selectedPlayerCourseIndex_ = 0;
                        selectedPlayerCourseTripIndex_ = 0;
                        selectedPlayerFirstStopIndex_ = 0;
                    }
                    if (selected) {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }
            const auto& line = *std::ranges::find(lines, selectedPlayerLineName_,
                                                  &openbus::app::PlayerTimetableCatalogLine::name);
            const auto& courses = line.courses;
            if (!courses.empty()) {
                if (std::ranges::find(courses, selectedPlayerCourseIndex_,
                                      &openbus::app::PlayerTimetableCatalogCourse::courseIndex) ==
                    courses.end()) {
                    selectedPlayerCourseIndex_ = courses.front().courseIndex;
                    selectedPlayerCourseTripIndex_ = 0;
                    selectedPlayerFirstStopIndex_ = 0;
                }
                const auto& displayedCourse =
                    passengerTimetableCourses_[selectedPlayerCourseIndex_];
                if (ImGui::BeginCombo("Tour / course", displayedCourse.name.c_str())) {
                    for (const auto& cachedCourse : courses) {
                        const std::size_t courseIndex = cachedCourse.courseIndex;
                        const auto& option = passengerTimetableCourses_[courseIndex];
                        const bool selected = courseIndex == selectedPlayerCourseIndex_;
                        if (ImGui::Selectable(option.name.c_str(), selected)) {
                            selectedPlayerCourseIndex_ = courseIndex;
                            selectedPlayerCourseTripIndex_ = 0;
                            selectedPlayerFirstStopIndex_ = 0;
                        }
                        if (selected) {
                            ImGui::SetItemDefaultFocus();
                        }
                    }
                    ImGui::EndCombo();
                }
                const auto& course = passengerTimetableCourses_[selectedPlayerCourseIndex_];
                const auto& trips =
                    std::ranges::find(courses, selectedPlayerCourseIndex_,
                                      &openbus::app::PlayerTimetableCatalogCourse::courseIndex)
                        ->trips;
                if (!trips.empty()) {
                    if (std::ranges::find(trips, selectedPlayerCourseTripIndex_,
                                          &openbus::app::PlayerTimetableCatalogTrip::tripIndex) ==
                        trips.end()) {
                        selectedPlayerCourseTripIndex_ = trips.front().tripIndex;
                        selectedPlayerFirstStopIndex_ = 0;
                    }
                    const auto cachedTrip =
                        std::ranges::find(trips, selectedPlayerCourseTripIndex_,
                                          &openbus::app::PlayerTimetableCatalogTrip::tripIndex);
                    {
                        const auto tripDisplayLabel = [](const std::string& tripName,
                                                         double departureMinutes) {
                            const int minuteOfDay = static_cast<int>(std::floor(departureMinutes));
                            const int minute = minuteOfDay % 60;
                            return (tripName.empty() ? std::string("Trip") : tripName) + " (" +
                                   std::to_string((minuteOfDay / 60) % 24) + ":" +
                                   (minute < 10 ? "0" : "") + std::to_string(minute) + ")";
                        };
                        const auto tripOptionLabel = [&](const auto& option) {
                            const auto& optionTrip = course.trips[option.tripIndex];
                            const auto& optionRoute = passengerNetwork_.routes[option.routeIndex];
                            std::string label =
                                tripDisplayLabel(optionRoute.tripName, optionTrip.departureMinutes);
                            const std::size_t duplicateLabelCount = static_cast<std::size_t>(
                                std::ranges::count_if(trips, [&](const auto& candidate) {
                                    const auto& candidateTrip = course.trips[candidate.tripIndex];
                                    const auto& candidateRoute =
                                        passengerNetwork_.routes[candidate.routeIndex];
                                    return tripDisplayLabel(candidateRoute.tripName,
                                                            candidateTrip.departureMinutes) ==
                                           label;
                                }));
                            if (duplicateLabelCount > 1) {
                                label += " [" + optionRoute.timetableKey + " / profile " +
                                         std::to_string(optionTrip.profileIndex) + "]";
                            }
                            return label;
                        };
                        const std::string tripLabel = tripOptionLabel(*cachedTrip);
                        if (ImGui::BeginCombo("Trip", tripLabel.c_str())) {
                            for (const auto& option : trips) {
                                const std::size_t tripIndex = option.tripIndex;
                                const std::string label = tripOptionLabel(option);
                                const bool selected = tripIndex == selectedPlayerCourseTripIndex_;
                                ImGui::PushID(static_cast<int>(tripIndex));
                                if (ImGui::Selectable(label.c_str(), selected)) {
                                    selectedPlayerCourseTripIndex_ = tripIndex;
                                    selectedPlayerFirstStopIndex_ = 0;
                                }
                                if (selected) {
                                    ImGui::SetItemDefaultFocus();
                                }
                                ImGui::PopID();
                            }
                            ImGui::EndCombo();
                        }
                        const auto selectedTrip =
                            std::ranges::find(trips, selectedPlayerCourseTripIndex_,
                                              &openbus::app::PlayerTimetableCatalogTrip::tripIndex);
                        const auto& selectedRoute =
                            passengerNetwork_.routes[selectedTrip->routeIndex];
                        const auto missingStops = std::ranges::count_if(
                            selectedRoute.stopPoses, [](const auto& pose) { return !pose; });
                        if (missingStops != 0) {
                            ImGui::TextWrapped(
                                "%zu stops cannot be located or serviced on this trip.",
                                static_cast<std::size_t>(missingStops));
                        }
                        {
                            const std::size_t selectedStopIndex = std::min(
                                selectedPlayerFirstStopIndex_, selectedRoute.stops.size() - 1);
                            selectedPlayerFirstStopIndex_ = selectedStopIndex;
                            const std::string& stopLabel =
                                selectedRoute.stops[selectedPlayerFirstStopIndex_].name;
                            if (ImGui::BeginCombo("First stop", stopLabel.c_str())) {
                                for (std::size_t stopIndex = 0;
                                     stopIndex < selectedRoute.stops.size(); ++stopIndex) {
                                    const bool selected =
                                        stopIndex == selectedPlayerFirstStopIndex_;
                                    const bool unavailable = !selectedRoute.stopPoses.empty() &&
                                                             !selectedRoute.stopPoses[stopIndex];
                                    const std::string label =
                                        selectedRoute.stops[stopIndex].name +
                                        (unavailable ? " (location unavailable)" : "");
                                    if (ImGui::Selectable(label.c_str(), selected)) {
                                        selectedPlayerFirstStopIndex_ = stopIndex;
                                    }
                                    if (selected) {
                                        ImGui::SetItemDefaultFocus();
                                    }
                                }
                                ImGui::EndCombo();
                            }
                            ImGui::Checkbox("Drive as an additional bus",
                                            &selectedPlayerDriveAsAdditionalBus_);
                            selectedPlayerTimetableSelection_ = SpawnBusRequest::TimetableSelection{
                                selectedTrip->routeIndex, selectedPlayerCourseIndex_,
                                selectedPlayerCourseTripIndex_, selectedPlayerFirstStopIndex_,
                                selectedPlayerDriveAsAdditionalBus_};
                            const auto startingPose =
                                selectedRoute.stopPose(selectedPlayerFirstStopIndex_);
                            ImGui::BeginDisabled(!mapBusVehicle_ || !startingPose);
                            if (ImGui::Button("Teleport bus to selected starting point") &&
                                startingPose) {
                                mapBusTeleportRequestPending_ = VehiclePlacement{
                                    startingPose->position,
                                    openbus::map::mapTrafficHeadingToVehicleYawDegrees(
                                        startingPose->headingRadians),
                                    startingPose->pitchRadians * 180.0 / std::numbers::pi,
                                    startingPose->rollRadians * 180.0 / std::numbers::pi};
                            }
                            ImGui::EndDisabled();
                            if (!startingPose) {
                                ImGui::TextUnformatted(
                                    "The selected starting stop has no usable map position.");
                            } else if (!mapBusVehicle_) {
                                ImGui::TextUnformatted(
                                    "Teleport is available when using the parked map bus.");
                            }
                        }
                    }
                } else {
                    ImGui::TextUnformatted("No selectable trips are available for this line.");
                }
            } else {
                ImGui::TextUnformatted("No tours are available for this line.");
            }
        } else {
            if (playerVehicle_->variables.getString("hof_file").empty()) {
                ImGui::TextUnformatted("Select a compatible Timetable HOF when spawning the bus.");
            } else if (hof.routes.empty()) {
                ImGui::TextUnformatted("The selected HOF has no loaded routes.");
                for (const auto& error : playerVehicle_->scripts->errors()) {
                    ImGui::TextWrapped("%s", error.c_str());
                }
            } else if (passengerNetwork_.routes.empty()) {
                ImGui::TextWrapped(
                    "No player timetable routes were registered from the map schedule; "
                    "see the log for details.");
            } else {
                ImGui::TextWrapped("No player timetable routes match this HOF unambiguously; "
                                   "see the log for details.");
            }
        }
        ImGui::BeginDisabled(!selectedPlayerTimetableSelection_);
        if (ImGui::Button("Start selected trip")) {
            SetPlayerTimetableSelection(selectedPlayerTimetableSelection_);
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Cancel selection")) {
            selectedPlayerTimetableSelection_.reset();
            ImGui::CloseCurrentPopup();
        }
    }
}

void RenderLoop::RefreshPlayerTimetableCatalog() {
    if (playerVehicle_ == nullptr || !playerVehicle_->scripts) {
        playerTimetableCatalog_.invalidate();
        playerTimetableCatalog_.routes.clear();
        playerTimetableCatalog_.lines.clear();
        return;
    }

    const auto& hof = playerVehicle_->scripts->hofData();
    if (playerTimetableCatalog_.update(passengerNetwork_.routes, passengerTimetableCourses_, hof)) {
        openbus::app::logPlayerTimetableCatalog(playerTimetableCatalog_, passengerNetwork_.routes,
                                                passengerTimetableCourses_, playerTimetableMapKeys_,
                                                playerTimetableMapPath_,
                                                playerVehicle_->variables.getString("hof_file"),
                                                hof, playerVehicle_->scripts->errors());
    }
}

void RenderLoop::drawPlayerTimetableUi() {
    if (!imguiEnabled_ || playerVehicle_ == nullptr || renderingReflection_ || captureMode_) {
        return;
    }
    const auto drawTripSelectionPopup = [this] {
        if (openPlayerTimetablePopup_) {
            ImGui::OpenPopup("Drive a scheduled trip");
            openPlayerTimetablePopup_ = false;
        }
        if (ImGui::BeginPopupModal("Drive a scheduled trip", nullptr,
                                   ImGuiWindowFlags_AlwaysAutoResize |
                                       ImGuiWindowFlags_NoCollapse)) {
            drawPlayerTimetableSelectionUi();
            ImGui::EndPopup();
        }
    };
    if (!playerTimetable_.state) {
        drawTripSelectionPopup();
        return;
    }
    ImGui::SetNextWindowPos(openbus::ui::px(20.0F, 20.0F), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.82F);
    ImGui::Begin("Player timetable", nullptr,
                 ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoNav);
    const PlayerTimetableState& state = *playerTimetable_.state;
    if (state.selection.courseIndex >= passengerTimetableCourses_.size() ||
        state.selection.courseTripIndex >=
            passengerTimetableCourses_[state.selection.courseIndex].trips.size() ||
        state.selection.passengerRouteIndex >= passengerNetwork_.routes.size()) {
        throw std::logic_error("Active player timetable selection is outside its catalog");
    }
    const auto& course = passengerTimetableCourses_[state.selection.courseIndex];
    const auto& route = passengerNetwork_.routes[state.selection.passengerRouteIndex];
    ImGui::Text("Line %s | %s", state.lineName.c_str(), course.name.c_str());
    ImGui::Text("Trip: %s to %s", route.tripName.c_str(), route.destinationName.c_str());
    if (state.stopAfterCurrentTrip) {
        ImGui::TextUnformatted("Driving will stop at this trip's terminus.");
    } else if (ImGui::Button("Stop driving after this trip")) {
        playerTimetable_.state->stopAfterCurrentTrip = true;
    }
    if (ImGui::Button("Cancel trip now")) {
        SetPlayerTimetableSelection(std::nullopt);
        selectedPlayerTimetableSelection_.reset();
    }
    ImGui::End();
}
