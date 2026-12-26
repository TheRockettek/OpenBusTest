#include "app/runtime/RenderLoopInternal.h"
#include "app/ImGuiScale.h"

#include "app/DebugOverlayProjection.h"
#include "app/render/DiligentFrameRenderer.h"
#include "app/traffic/TrafficDebugDirection.h"
#include "map/traffic/MapTrafficRuntime.h"
#include "core/PerfTrace.h"
#include "render/math/MatrixMath.h"
#include "render/RendererFramePresenter.h"

#include <imgui.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <numbers>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

namespace {

std::optional<ImVec2> projectDebugOverlayClipPoint(const std::array<double, 4>& clip,
                                                   const ImVec2& displaySize) {
    const auto ndc = openbus::app::debugOverlayClipPointToNdc(clip);
    if (!ndc) {
        return std::nullopt;
    }
    return ImVec2(static_cast<float>(((*ndc)[0] * 0.5 + 0.5) * displaySize.x),
                  static_cast<float>((0.5 - (*ndc)[1] * 0.5) * displaySize.y));
}

std::optional<std::pair<ImVec2, ImVec2>>
clipDebugOverlaySegment(const openbus::rendering::Matrix4& viewProjection,
                        const std::array<double, 3>& start, const std::array<double, 3>& end,
                        const ImVec2& displaySize) {
    std::array<double, 4> first =
        openbus::rendering::transformPoint(viewProjection, {start[0], start[1], start[2], 1.0});
    std::array<double, 4> second =
        openbus::rendering::transformPoint(viewProjection, {end[0], end[1], end[2], 1.0});
    if (!std::all_of(first.begin(), first.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::all_of(second.begin(), second.end(),
                     [](double value) { return std::isfinite(value); })) {
        return std::nullopt;
    }

    constexpr std::array<std::array<double, 4>, 6> clipPlanes = {{
        {1.0, 0.0, 0.0, 1.0},
        {-1.0, 0.0, 0.0, 1.0},
        {0.0, 1.0, 0.0, 1.0},
        {0.0, -1.0, 0.0, 1.0},
        {0.0, 0.0, 1.0, 1.0},
        {0.0, 0.0, -1.0, 1.0},
    }};
    const auto planeDistance = [](const std::array<double, 4>& plane,
                                  const std::array<double, 4>& point) {
        return plane[0] * point[0] + plane[1] * point[1] + plane[2] * point[2] +
               plane[3] * point[3];
    };
    double firstFraction = 0.0;
    double lastFraction = 1.0;
    for (const auto& plane : clipPlanes) {
        const double firstDistance = planeDistance(plane, first);
        const double secondDistance = planeDistance(plane, second);
        if (firstDistance < 0.0 && secondDistance < 0.0) {
            return std::nullopt;
        }
        if ((firstDistance < 0.0) != (secondDistance < 0.0)) {
            const double fraction = firstDistance / (firstDistance - secondDistance);
            if (firstDistance < 0.0) {
                firstFraction = std::max(firstFraction, fraction);
            } else {
                lastFraction = std::min(lastFraction, fraction);
            }
            if (firstFraction > lastFraction) {
                return std::nullopt;
            }
        }
    }
    const auto interpolate = [&first, &second](double fraction) {
        std::array<double, 4> point = {};
        for (std::size_t component = 0; component < point.size(); ++component) {
            point[component] = first[component] + (second[component] - first[component]) * fraction;
        }
        return point;
    };
    const auto projectedFirst =
        projectDebugOverlayClipPoint(interpolate(firstFraction), displaySize);
    const auto projectedSecond =
        projectDebugOverlayClipPoint(interpolate(lastFraction), displaySize);
    if (!projectedFirst || !projectedSecond) {
        return std::nullopt;
    }
    return std::make_pair(*projectedFirst, *projectedSecond);
}

std::optional<ImVec2> projectDebugOverlayPoint(const openbus::rendering::Matrix4& viewProjection,
                                               const std::array<double, 3>& point,
                                               const ImVec2& displaySize) {
    const std::array<double, 4> clip =
        openbus::rendering::transformPoint(viewProjection, {point[0], point[1], point[2], 1.0});
    return projectDebugOverlayClipPoint(clip, displaySize);
}

std::optional<ImVec2>
projectPaniniOverlayPoint(const openbus::rendering::Matrix4& viewProjection,
                          const std::array<double, 3>& point, const ImVec2& displaySize,
                          const openbus::rendering::PaniniProjection* panini) {
    const auto projected = projectDebugOverlayPoint(viewProjection, point, displaySize);
    if (!projected || panini == nullptr || displaySize.x <= 0.0F || displaySize.y <= 0.0F) {
        return projected;
    }
    const auto warped = openbus::app::mapDebugOverlayPoint(*panini, {projected->x, projected->y},
                                                           displaySize.x, displaySize.y);
    return ImVec2(static_cast<float>(warped[0]), static_cast<float>(warped[1]));
}

void drawProjectedDebugOverlayLine(ImDrawList& drawList, const ImVec2& displaySize,
                                   const ImVec2& start, const ImVec2& end, ImU32 color,
                                   float thickness,
                                   const openbus::rendering::PaniniProjection* panini) {
    thickness = openbus::ui::px(thickness);
    if (panini == nullptr || displaySize.x <= 0.0F || displaySize.y <= 0.0F) {
        drawList.AddLine(start, end, color, thickness);
        return;
    }
    openbus::app::forEachPaniniDebugOverlaySegment(
        *panini, {start.x, start.y}, {end.x, end.y}, displaySize.x, displaySize.y,
        [&](const auto& a, const auto& b) {
            drawList.AddLine(ImVec2(static_cast<float>(a[0]), static_cast<float>(a[1])),
                             ImVec2(static_cast<float>(b[0]), static_cast<float>(b[1])), color,
                             thickness);
        });
}

void drawDebugOverlayLine(ImDrawList& drawList, const openbus::rendering::Matrix4& viewProjection,
                          const ImVec2& displaySize, const std::array<double, 3>& start,
                          const std::array<double, 3>& end, ImU32 color, float thickness,
                          const openbus::rendering::PaniniProjection* panini) {
    const auto projected = clipDebugOverlaySegment(viewProjection, start, end, displaySize);
    if (projected) {
        drawProjectedDebugOverlayLine(drawList, displaySize, projected->first, projected->second,
                                      color, thickness, panini);
    }
}

void appendDebugOverlayLine(std::vector<openbus::rendering::PrimitiveVertex>& vertices,
                            const std::array<double, 3>& start, const std::array<double, 3>& end,
                            const std::array<float, 3>& color) {
    for (const double coordinate : start) {
        if (!std::isfinite(coordinate)) {
            return;
        }
    }
    for (const double coordinate : end) {
        if (!std::isfinite(coordinate)) {
            return;
        }
    }
    vertices.push_back({static_cast<float>(start[0]), static_cast<float>(start[1]),
                        static_cast<float>(start[2]), color[0], color[1], color[2]});
    vertices.push_back({static_cast<float>(end[0]), static_cast<float>(end[1]),
                        static_cast<float>(end[2]), color[0], color[1], color[2]});
}

void drawDebugOverlayArrow(ImDrawList& drawList, const ImVec2& start, const ImVec2& end,
                           ImU32 color);

ImVec2 mapProjectedDebugOverlayPoint(const ImVec2& point, const ImVec2& displaySize,
                                     const openbus::rendering::PaniniProjection* panini) {
    if (panini == nullptr || displaySize.x <= 0.0F || displaySize.y <= 0.0F) {
        return point;
    }
    const auto mapped = openbus::app::mapDebugOverlayPoint(*panini, {point.x, point.y},
                                                           displaySize.x, displaySize.y);
    return ImVec2(static_cast<float>(mapped[0]), static_cast<float>(mapped[1]));
}

void drawDebugOverlayVertices(ImDrawList& drawList,
                              const openbus::rendering::Matrix4& viewProjection,
                              const ImVec2& displaySize,
                              const std::vector<openbus::rendering::PrimitiveVertex>& vertices,
                              bool drawDirectionArrows,
                              const openbus::rendering::PaniniProjection* panini) {
    for (std::size_t index = 0; index + 1 < vertices.size(); index += 2) {
        const auto& start = vertices[index];
        const auto& end = vertices[index + 1];
        const std::array<double, 3> startPosition = {start.x, start.y, start.z};
        const std::array<double, 3> endPosition = {end.x, end.y, end.z};
        const auto projected =
            clipDebugOverlaySegment(viewProjection, startPosition, endPosition, displaySize);
        if (!projected) {
            continue;
        }
        const ImU32 color =
            IM_COL32(static_cast<int>(std::clamp(start.r, 0.0F, 1.0F) * 255.0F),
                     static_cast<int>(std::clamp(start.g, 0.0F, 1.0F) * 255.0F),
                     static_cast<int>(std::clamp(start.b, 0.0F, 1.0F) * 255.0F), 235);
        drawProjectedDebugOverlayLine(drawList, displaySize, projected->first, projected->second,
                                      color, 1.5F, panini);
        if (drawDirectionArrows && (index / 2) % 8 == 0) {
            drawDebugOverlayArrow(
                drawList, mapProjectedDebugOverlayPoint(projected->first, displaySize, panini),
                mapProjectedDebugOverlayPoint(projected->second, displaySize, panini), color);
        }
    }
}

void drawTrafficSplineDebugVertices(
    ImDrawList& drawList, const openbus::rendering::Matrix4& viewProjection,
    const ImVec2& displaySize, const std::vector<openbus::app::TrafficSplineDebugVertex>& vertices,
    bool drawDirectionArrows, const openbus::rendering::PaniniProjection* panini) {
    for (std::size_t index = 0; index + 1 < vertices.size(); index += 2) {
        const auto& start = vertices[index];
        const auto& end = vertices[index + 1];
        const auto projected =
            clipDebugOverlaySegment(viewProjection, start.position, end.position, displaySize);
        if (!projected) {
            continue;
        }
        const ImU32 color =
            IM_COL32(static_cast<int>(std::clamp(start.color[0], 0.0F, 1.0F) * 255.0F),
                     static_cast<int>(std::clamp(start.color[1], 0.0F, 1.0F) * 255.0F),
                     static_cast<int>(std::clamp(start.color[2], 0.0F, 1.0F) * 255.0F), 235);
        drawProjectedDebugOverlayLine(drawList, displaySize, projected->first, projected->second,
                                      color, 1.5F, panini);
        if (drawDirectionArrows && start.directionArrow) {
            drawDebugOverlayArrow(
                drawList, mapProjectedDebugOverlayPoint(projected->first, displaySize, panini),
                mapProjectedDebugOverlayPoint(projected->second, displaySize, panini), color);
        }
    }
}

void drawDebugOverlayArrow(ImDrawList& drawList, const ImVec2& start, const ImVec2& end,
                           ImU32 color) {
    const float dx = end.x - start.x;
    const float dy = end.y - start.y;
    const float length = std::sqrt(dx * dx + dy * dy);
    if (length < 1.0F) {
        return;
    }
    const float directionX = dx / length;
    const float directionY = dy / length;
    const float arrowLength = openbus::ui::px(6.0F);
    const float arrowHalfWidth = openbus::ui::px(3.0F);
    const ImVec2 base(end.x - directionX * arrowLength, end.y - directionY * arrowLength);
    const ImVec2 perpendicular(-directionY * arrowHalfWidth, directionX * arrowHalfWidth);
    drawList.AddLine(end, ImVec2(base.x + perpendicular.x, base.y + perpendicular.y), color,
                     openbus::ui::px(1.5F));
    drawList.AddLine(end, ImVec2(base.x - perpendicular.x, base.y - perpendicular.y), color,
                     openbus::ui::px(1.5F));
}

std::array<float, 3> trafficPriorityDebugColor(double priority) {
    const double boundedPriority = std::clamp(priority, 0.0, 255.0);
    constexpr std::array<double, 5> stops = {0.0, 64.0, 128.0, 192.0, 255.0};
    constexpr std::array<std::array<float, 3>, 5> colors = {
        std::array<float, 3>{0.55F, 0.12F, 1.0F},
        {0.05F, 0.38F, 1.0F},
        {0.12F, 1.0F, 0.12F},
        {1.0F, 0.82F, 0.05F},
        {1.0F, 0.08F, 0.05F},
    };
    for (std::size_t index = 1; index < stops.size(); ++index) {
        if (boundedPriority <= stops[index]) {
            const double amount =
                (boundedPriority - stops[index - 1]) / (stops[index] - stops[index - 1]);
            return {
                static_cast<float>(colors[index - 1][0] +
                                   amount * (colors[index][0] - colors[index - 1][0])),
                static_cast<float>(colors[index - 1][1] +
                                   amount * (colors[index][1] - colors[index - 1][1])),
                static_cast<float>(colors[index - 1][2] +
                                   amount * (colors[index][2] - colors[index - 1][2])),
            };
        }
    }
    return colors.back();
}

double trafficPriorityDebugValue(const openbus::map::MapTrafficPathRules& rules) {
    const openbus::map::MapTrafficGroupRules* selectedGroup = nullptr;
    for (const openbus::map::MapTrafficGroupRules& group : rules.groups) {
        if (!group.priority.has_value()) {
            continue;
        }
        if (selectedGroup == nullptr || group.groupIndex < selectedGroup->groupIndex) {
            selectedGroup = &group;
        }
    }
    return selectedGroup != nullptr && selectedGroup->priority.has_value()
               ? *selectedGroup->priority
               : rules.priority;
}

std::string trafficPriorityGroupOverrides(const openbus::map::MapTrafficPathRules& rules) {
    constexpr std::array<const char*, 4> groupNames = {"CAR", "TRK", "COM", "AMB"};
    std::ostringstream overrides;
    for (const openbus::map::MapTrafficGroupRules& group : rules.groups) {
        if (!group.priority.has_value()) {
            continue;
        }
        if (overrides.tellp() > 0) {
            overrides << ' ';
        }
        if (group.groupIndex < groupNames.size()) {
            overrides << groupNames[group.groupIndex];
        } else {
            overrides << "GROUP" << group.groupIndex;
        }
        overrides << '=' << std::fixed << std::setprecision(0) << *group.priority;
    }
    return overrides.str();
}

const char* trafficSignalPhaseName(std::optional<int> phase) {
    if (!phase.has_value() || *phase < 0 || *phase > 12) {
        return "UNKNOWN";
    }
    if (*phase <= 5) {
        return "STOP";
    }
    if (*phase <= 8) {
        return "GO";
    }
    if (*phase <= 11) {
        return "CLEARANCE";
    }
    return "DARK";
}

ImU32 trafficSignalPhaseColor(std::optional<int> phase) {
    if (phase && *phase >= 6 && *phase <= 8) {
        return IM_COL32(70, 255, 100, 255);
    }
    if (phase && *phase >= 9 && *phase <= 11) {
        return IM_COL32(255, 195, 50, 255);
    }
    return IM_COL32(255, 80, 65, 255);
}

} // namespace

RenderLoop::BusOverrideWorldGizmoDelta RenderLoop::drawBusOverrideWorldGizmo(
    const openbus::rendering::Matrix4& viewProjection, const std::string& itemId,
    const std::array<double, 3>& anchor, const std::array<std::array<double, 3>, 3>& axes, int mode,
    std::array<bool, 3> rotationAxes, bool editable,
    const openbus::rendering::PaniniProjection* panini) {
    BusOverrideWorldGizmoDelta result;
    if (!imguiEnabled_ || !busOverridesEditorOpen_ || itemId.empty()) {
        return result;
    }

    if (busOverridesWorldGizmoItem_ != itemId) {
        busOverridesWorldGizmoItem_ = itemId;
        busOverridesWorldGizmoDragging_ = false;
        busOverridesWorldGizmoDragMode_ = -1;
        busOverridesWorldGizmoDragAxis_ = -1;
    }

    const ImGuiIO& io = ImGui::GetIO();
    const ImVec2 displaySize = io.DisplaySize;
    const auto center = projectPaniniOverlayPoint(viewProjection, anchor, displaySize, panini);
    const auto clipCenter =
        openbus::rendering::transformPoint(viewProjection, {anchor[0], anchor[1], anchor[2], 1.0});
    if (!center || !std::isfinite(clipCenter[3]) || clipCenter[3] <= 1.0e-6) {
        busOverridesWorldGizmoDragging_ = false;
        busOverridesWorldGizmoDragMode_ = -1;
        busOverridesWorldGizmoDragAxis_ = -1;
        return result;
    }

    const double worldLength = std::clamp(clipCenter[3] * 0.1, 0.15, 2.5);
    const ImU32 axisColors[] = {IM_COL32(245, 70, 70, 255), IM_COL32(80, 235, 110, 255),
                                IM_COL32(80, 145, 255, 255)};
    const ImU32 mutedAxisColors[] = {IM_COL32(130, 75, 75, 190), IM_COL32(70, 125, 80, 190),
                                     IM_COL32(70, 90, 135, 190)};
    const ImU32 centerColor = IM_COL32(255, 255, 255, 235);
    ImDrawList* drawList = ImGui::GetBackgroundDrawList();
    drawList->AddCircleFilled(*center, openbus::ui::px(5.0F), centerColor);

    const auto distanceToSegment = [](const ImVec2& point, const ImVec2& start, const ImVec2& end) {
        const float dx = end.x - start.x;
        const float dy = end.y - start.y;
        const float lengthSquared = dx * dx + dy * dy;
        if (lengthSquared <= 1.0e-6F) {
            return std::hypot(point.x - start.x, point.y - start.y);
        }
        const float fraction = std::clamp(
            ((point.x - start.x) * dx + (point.y - start.y) * dy) / lengthSquared, 0.0F, 1.0F);
        return std::hypot(point.x - (start.x + fraction * dx), point.y - (start.y + fraction * dy));
    };

    const bool mouseOverUi =
        ImGui::IsAnyItemHovered() || ImGui::IsWindowHovered(ImGuiHoveredFlags_AnyWindow);
    int hoveredAxis = -1;
    float hoveredDistance = openbus::ui::px(11.0F);
    std::array<ImVec2, 3> projectedEndpoints = {};
    std::array<float, 3> projectedAxisLengths = {};
    if (mode == 0) {
        for (std::size_t axis = 0; axis < axes.size(); ++axis) {
            const std::array<double, 3> endpoint = {anchor[0] + axes[axis][0] * worldLength,
                                                    anchor[1] + axes[axis][1] * worldLength,
                                                    anchor[2] + axes[axis][2] * worldLength};
            const auto projectedEndpoint =
                projectPaniniOverlayPoint(viewProjection, endpoint, displaySize, panini);
            if (!projectedEndpoint) {
                continue;
            }
            projectedEndpoints[axis] = *projectedEndpoint;
            projectedAxisLengths[axis] =
                std::hypot(projectedEndpoint->x - center->x, projectedEndpoint->y - center->y);
            const ImU32 color = editable ? axisColors[axis] : mutedAxisColors[axis];
            drawList->AddLine(*center, *projectedEndpoint, color, openbus::ui::px(3.0F));
            drawDebugOverlayArrow(*drawList, *center, *projectedEndpoint, color);
            drawList->AddCircleFilled(*projectedEndpoint, openbus::ui::px(6.0F), color);
            drawList->AddText(ImVec2(projectedEndpoint->x + openbus::ui::px(8.0F),
                                     projectedEndpoint->y - openbus::ui::px(7.0F)),
                              color,
                              axis == 0   ? "X"
                              : axis == 1 ? "Y"
                                          : "Z");
            const float distance = distanceToSegment(io.MousePos, *center, *projectedEndpoint);
            if (distance < hoveredDistance) {
                hoveredDistance = distance;
                hoveredAxis = static_cast<int>(axis);
            }
        }
    } else {
        static constexpr std::array<std::array<std::size_t, 2>, 3> ringAxes = {
            std::array<std::size_t, 2>{1, 2}, std::array<std::size_t, 2>{2, 0},
            std::array<std::size_t, 2>{0, 1}};
        constexpr std::size_t ringSegments = 48;
        const double ringRadius = worldLength * 0.75;
        for (std::size_t axis = 0; axis < ringAxes.size(); ++axis) {
            if (!rotationAxes[axis]) {
                continue;
            }
            std::optional<ImVec2> previous;
            for (std::size_t segment = 0; segment <= ringSegments; ++segment) {
                const double angle = 2.0 * std::numbers::pi * static_cast<double>(segment) /
                                     static_cast<double>(ringSegments);
                const std::size_t firstBasis = ringAxes[axis][0];
                const std::size_t secondBasis = ringAxes[axis][1];
                const std::array<double, 3> point = {
                    anchor[0] + ringRadius * (axes[firstBasis][0] * std::cos(angle) +
                                              axes[secondBasis][0] * std::sin(angle)),
                    anchor[1] + ringRadius * (axes[firstBasis][1] * std::cos(angle) +
                                              axes[secondBasis][1] * std::sin(angle)),
                    anchor[2] + ringRadius * (axes[firstBasis][2] * std::cos(angle) +
                                              axes[secondBasis][2] * std::sin(angle))};
                const auto projected =
                    projectPaniniOverlayPoint(viewProjection, point, displaySize, panini);
                if (previous && projected) {
                    drawList->AddLine(*previous, *projected,
                                      editable ? axisColors[axis] : mutedAxisColors[axis],
                                      openbus::ui::px(2.0F));
                    const float distance = distanceToSegment(io.MousePos, *previous, *projected);
                    if (distance < hoveredDistance) {
                        hoveredDistance = distance;
                        hoveredAxis = static_cast<int>(axis);
                    }
                }
                previous = projected;
            }
        }
    }

    if (editable && !mouseOverUi && hoveredAxis >= 0 &&
        ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        busOverridesWorldGizmoDragging_ = true;
        busOverridesWorldGizmoDragMode_ = mode;
        busOverridesWorldGizmoDragAxis_ = hoveredAxis;
    }
    if (busOverridesWorldGizmoDragging_ && busOverridesWorldGizmoDragMode_ == mode &&
        busOverridesWorldGizmoDragAxis_ >= 0 &&
        busOverridesWorldGizmoDragAxis_ < static_cast<int>(axes.size())) {
        const std::size_t axis = static_cast<std::size_t>(busOverridesWorldGizmoDragAxis_);
        if (!io.MouseDown[ImGuiMouseButton_Left]) {
            busOverridesWorldGizmoDragging_ = false;
            busOverridesWorldGizmoDragMode_ = -1;
            busOverridesWorldGizmoDragAxis_ = -1;
        } else if (editable) {
            if (mode == 0) {
                const float axisLength = projectedAxisLengths[axis];
                if (axisLength > 1.0F) {
                    const ImVec2 direction((projectedEndpoints[axis].x - center->x) / axisLength,
                                           (projectedEndpoints[axis].y - center->y) / axisLength);
                    const double localDelta =
                        (io.MouseDelta.x * direction.x + io.MouseDelta.y * direction.y) *
                        worldLength / axisLength;
                    result.translation[axis] = localDelta;
                }
            } else {
                static constexpr std::array<std::array<std::size_t, 2>, 3> ringAxes = {
                    std::array<std::size_t, 2>{1, 2}, std::array<std::size_t, 2>{2, 0},
                    std::array<std::size_t, 2>{0, 1}};
                const std::size_t firstBasis = ringAxes[axis][0];
                const std::size_t secondBasis = ringAxes[axis][1];
                const double ringRadius = worldLength * 0.75;
                const auto firstPoint =
                    projectPaniniOverlayPoint(viewProjection,
                                              {anchor[0] + axes[firstBasis][0] * ringRadius,
                                               anchor[1] + axes[firstBasis][1] * ringRadius,
                                               anchor[2] + axes[firstBasis][2] * ringRadius},
                                              displaySize, panini);
                const auto secondPoint =
                    projectPaniniOverlayPoint(viewProjection,
                                              {anchor[0] + axes[secondBasis][0] * ringRadius,
                                               anchor[1] + axes[secondBasis][1] * ringRadius,
                                               anchor[2] + axes[secondBasis][2] * ringRadius},
                                              displaySize, panini);
                if (firstPoint && secondPoint) {
                    const double determinant =
                        (firstPoint->x - center->x) * (secondPoint->y - center->y) -
                        (firstPoint->y - center->y) * (secondPoint->x - center->x);
                    if (std::abs(determinant) > 1.0e-5) {
                        const ImVec2 previous(io.MousePos.x - io.MouseDelta.x,
                                              io.MousePos.y - io.MouseDelta.y);
                        double angleDelta =
                            std::atan2(io.MousePos.y - center->y, io.MousePos.x - center->x) -
                            std::atan2(previous.y - center->y, previous.x - center->x);
                        if (angleDelta > std::numbers::pi) {
                            angleDelta -= 2.0 * std::numbers::pi;
                        } else if (angleDelta < -std::numbers::pi) {
                            angleDelta += 2.0 * std::numbers::pi;
                        }
                        result.rotationDegrees[axis] = angleDelta *
                                                       (determinant < 0.0 ? -1.0 : 1.0) * 180.0 /
                                                       std::numbers::pi;
                    }
                }
            }
        }
    }
    if (busOverridesWorldGizmoDragging_) {
        gameMouseInputCaptured_ = true;
    } else if (editable && !mouseOverUi && hoveredAxis >= 0) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    }
    return result;
}

std::optional<openbus::map::MapTrafficPose>
RenderLoop::passengerQueuePose(int stopId, std::size_t queueSlot) const {
    if (mapRenderer_ == nullptr) {
        return std::nullopt;
    }
    const auto authored = authoredPassengerPositions_.find(stopId);
    if (authored != authoredPassengerPositions_.end() && !authored->second.empty()) {
        return authored->second[queueSlot % authored->second.size()];
    }
    const auto pedestrian = passengerPedestrianQueuePositions_.find(stopId);
    if (pedestrian != passengerPedestrianQueuePositions_.end() && !pedestrian->second.empty()) {
        return pedestrian->second[queueSlot % pedestrian->second.size()];
    }
    return std::nullopt;
}

std::optional<openbus::map::MapTrafficPose>
RenderLoop::passengerQueuePose(int stopId, const openbus::app::WaitingPassenger& passenger) const {
    const auto held = passengerHeldQueuePositions_.find({stopId, passenger.modelIndex});
    if (held != passengerHeldQueuePositions_.end()) {
        return held->second;
    }
    return passengerQueuePose(stopId, passenger.queueSlot);
}

void RenderLoop::draw(const BusSimulation& simulation, const World& world) {
    openbus::rendering::TraceScope trace("render", "RenderLoop::draw");
    if (framePresenter_ == nullptr || dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(
                                          framePresenter_.get()) == nullptr) {
        throw std::logic_error("The production scene requires the Diligent frame presenter");
    }
    openbus::rendering::TraceScope assetTrace("render", "RenderLoop::prepareDiligentSceneAssets");
    prepareDiligentSceneAssets(simulation);
    assetTrace.finish();
    openbus::rendering::TraceScope sceneTrace("render", "RenderLoop::drawDiligentScene");
    drawDiligentScene(simulation, world);
}

void RenderLoop::drawDiligentDebugOverlays(const BusSimulation& simulation, const World& world,
                                           const openbus::rendering::Matrix4& view,
                                           const openbus::rendering::Matrix4& viewProjection,
                                           const std::vector<LightDebugSource>& lightSources,
                                           const std::array<double, 3>& sunDirection,
                                           double ambientIntensity, double diffuseIntensity,
                                           const openbus::rendering::PaniniProjection* panini) {
    if (imguiEnabled_) {
        const auto* diligentRenderer =
            dynamic_cast<const openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
        const std::size_t remainingResources =
            diligentRenderer != nullptr ? diligentRenderer->remainingSceneryResourceCount() : 0;
        const bool showInitialSceneryLoadingScreen =
            initialSceneryLoadingScreenPending_ && remainingResources > 0;
        if (initialSceneryLoadingScreenPending_ && remainingResources == 0) {
            initialSceneryLoadingScreenPending_ = false;
        }
        if (showInitialSceneryLoadingScreen) {
            const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
            ImDrawList& drawList = *ImGui::GetForegroundDrawList();
            drawList.AddRectFilled(ImVec2(0.0F, 0.0F), displaySize, IM_COL32(0, 0, 0, 210));

            const float horizontalPadding = openbus::ui::px(24.0F);
            const float verticalPadding = openbus::ui::px(20.0F);
            const float lineSpacing = openbus::ui::px(10.0F);
            constexpr char title[] = "Preparing your session";
            constexpr char status[] = "Loading initial scenery objects...";
            const ImVec2 titleSize = ImGui::CalcTextSize(title);
            const ImVec2 statusSize = ImGui::CalcTextSize(status);
            const float panelWidth = std::max(titleSize.x, statusSize.x) + horizontalPadding * 2.0F;
            const float panelHeight =
                titleSize.y + statusSize.y + lineSpacing + verticalPadding * 2.0F;
            const ImVec2 panelMin(std::max(0.0F, (displaySize.x - panelWidth) * 0.5F),
                                  std::max(0.0F, (displaySize.y - panelHeight) * 0.5F));
            const ImVec2 panelMax(panelMin.x + panelWidth, panelMin.y + panelHeight);
            drawList.AddRectFilled(panelMin, panelMax, IM_COL32(20, 28, 38, 245),
                                   openbus::ui::px(6.0F));
            drawList.AddRect(panelMin, panelMax, IM_COL32(96, 140, 175, 255),
                             openbus::ui::px(6.0F));
            drawList.AddText(ImVec2(panelMin.x + horizontalPadding, panelMin.y + verticalPadding),
                             IM_COL32(255, 255, 255, 255), title);
            drawList.AddText(ImVec2(panelMin.x + horizontalPadding,
                                    panelMin.y + verticalPadding + titleSize.y + lineSpacing),
                             IM_COL32(220, 228, 236, 255), status);
        }
        if (remainingResources > 0) {
            const std::string label =
                "Loading scenery: " + std::to_string(remainingResources) + " remaining";
            const ImVec2 textSize = ImGui::CalcTextSize(label.c_str());
            const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
            const float horizontalPadding = openbus::ui::px(10.0F);
            const float verticalPadding = openbus::ui::px(6.0F);
            const float margin = openbus::ui::px(16.0F);
            const ImVec2 topLeft(
                std::max(0.0F, displaySize.x - textSize.x - horizontalPadding * 2.0F - margin),
                std::max(0.0F, displaySize.y - textSize.y - verticalPadding * 2.0F - margin));
            const ImVec2 bottomRight(topLeft.x + textSize.x + horizontalPadding * 2.0F,
                                     topLeft.y + textSize.y + verticalPadding * 2.0F);
            ImDrawList& drawList = *ImGui::GetForegroundDrawList();
            drawList.AddRectFilled(topLeft, bottomRight, IM_COL32(0, 0, 0, 180),
                                   openbus::ui::px(4.0F));
            drawList.AddText(ImVec2(topLeft.x + horizontalPadding, topLeft.y + verticalPadding),
                             IM_COL32(255, 255, 255, 255), label.c_str());
        }
    }

    if (previousTrafficSplineDebugOverlayState_ && !trafficSplineDebugOverlay_) {
        trafficDebugHotVehicle_ = nullptr;
        trafficDebugHotHoldSeconds_ = 0.0;
        for (TrafficVehicleState& state : trafficFleet_.vehicles) {
            state.debugDisplayedBlockReason = openbus::map::MapTrafficBlockReason::None;
            state.debugCandidateBlockReason = openbus::map::MapTrafficBlockReason::None;
            state.debugCandidateBlockSeconds = 0.0;
            state.debugBlockReasonHoldSeconds = 0.0;
        }
    }
    previousTrafficSplineDebugOverlayState_ = trafficSplineDebugOverlay_;
    if (!imguiEnabled_ ||
        (!clickableDebugOverlay_ && !collisionDebugOverlay_ && !tileBoundaryDebugOverlay_ &&
         !trafficSplineDebugOverlay_ && !lightSourceDebugOverlay_)) {
        return;
    }

    ImDrawList& drawList = *ImGui::GetForegroundDrawList();
    const ImVec2 displaySize = ImGui::GetIO().DisplaySize;
    const ImVec2 overlayLabelPosition = openbus::ui::px(12.0F, 36.0F);
    float overlayLabelOffset = 0.0F;
    const auto addOverlayLabel = [&](const char* label, ImU32 color) {
        drawList.AddText(
            ImVec2(overlayLabelPosition.x, overlayLabelPosition.y + overlayLabelOffset), color,
            label);
        overlayLabelOffset += ImGui::GetTextLineHeightWithSpacing();
    };
    if (mapRenderer_ != nullptr && debugOverlayMapRenderer_ != mapRenderer_.get()) {
        tileBoundaryDebugBuilt_ = false;
        trafficSplineDebugBuilt_ = false;
        debugOverlayMapRenderer_ = mapRenderer_.get();
    }
    const auto drawCachedLines = [&](const std::vector<openbus::rendering::PrimitiveVertex>& lines,
                                     bool drawDirectionArrows = false) {
        drawDebugOverlayVertices(drawList, viewProjection, displaySize, lines, drawDirectionArrows,
                                 panini);
    };

    if (clickableDebugOverlay_) {
        constexpr ImU32 boundsColor = IM_COL32(255, 205, 55, 235);
        constexpr ImU32 triangleColor = IM_COL32(70, 235, 125, 210);
        constexpr std::size_t maximumClickableTriangles = 20000;
        std::size_t partCount = 0;
        std::size_t triangleCount = 0;
        bool triangleLimitReached = false;
        if (playerVehicle_ != nullptr) {
            const openbus::rendering::Matrix4 vehicleToWorld = openbus::rendering::multiplyMatrix4(
                openbus::rendering::poseMatrix(simulation.chassisPose()),
                openbus::rendering::translationMatrix({0.0, 0.0, playerVehicle_->modelOffsetZ}));
            for (const std::size_t partIndex : playerVehicle_->visibleClickablePartIndices) {
                if (partIndex >= playerVehicle_->displayLists.size()) {
                    continue;
                }
                ++partCount;
                const Vehicle::DisplayPart& part = playerVehicle_->displayLists[partIndex];
                const openbus::rendering::Matrix4 partToWorld = openbus::rendering::multiplyMatrix4(
                    vehicleToWorld, playerVehicle_->animationTransformForPart(part));
                const auto transformLocalPoint = [&partToWorld](
                                                     const std::array<double, 3>& point) {
                    const auto transformed = openbus::rendering::transformPoint(
                        partToWorld, {point[0], point[1], point[2], 1.0});
                    return std::array<double, 3>{transformed[0], transformed[1], transformed[2]};
                };
                const std::array<double, 3> halfSize = {std::max(part.size[0] * 0.5, 0.0),
                                                        std::max(part.size[1] * 0.5, 0.0),
                                                        std::max(part.size[2] * 0.5, 0.0)};
                std::array<std::array<double, 3>, 8> corners = {};
                for (int corner = 0; corner < 8; ++corner) {
                    corners[static_cast<std::size_t>(corner)] = {
                        part.center[0] + ((corner & 1) == 0 ? -halfSize[0] : halfSize[0]),
                        part.center[1] + ((corner & 2) == 0 ? -halfSize[1] : halfSize[1]),
                        part.center[2] + ((corner & 4) == 0 ? -halfSize[2] : halfSize[2])};
                }
                constexpr std::array<std::size_t, 3> edgeBits = {1, 2, 4};
                for (std::size_t corner = 0; corner < corners.size(); ++corner) {
                    for (const std::size_t edgeBit : edgeBits) {
                        if ((corner & edgeBit) == 0) {
                            drawDebugOverlayLine(drawList, viewProjection, displaySize,
                                                 transformLocalPoint(corners[corner]),
                                                 transformLocalPoint(corners[corner | edgeBit]),
                                                 boundsColor, 1.5F, panini);
                        }
                    }
                }

                for (const Vehicle::Batch& batch : part.batches) {
                    for (std::size_t index = 0; index + 2 < batch.vertices.size(); index += 3) {
                        if (triangleCount >= maximumClickableTriangles) {
                            triangleLimitReached = true;
                            break;
                        }
                        const auto point = [&](std::size_t vertexIndex) {
                            const Vehicle::Vertex& vertex = batch.vertices[vertexIndex];
                            return transformLocalPoint({vertex.x, vertex.y, vertex.z});
                        };
                        const auto first = point(index);
                        const auto second = point(index + 1);
                        const auto third = point(index + 2);
                        drawDebugOverlayLine(drawList, viewProjection, displaySize, first, second,
                                             triangleColor, 1.5F, panini);
                        drawDebugOverlayLine(drawList, viewProjection, displaySize, second, third,
                                             triangleColor, 1.5F, panini);
                        drawDebugOverlayLine(drawList, viewProjection, displaySize, third, first,
                                             triangleColor, 1.5F, panini);
                        ++triangleCount;
                    }
                    if (triangleLimitReached) {
                        break;
                    }
                }
                if (triangleLimitReached) {
                    break;
                }
            }
        }
        std::ostringstream label;
        label << "Clickable geometry (I): " << partCount << " part(s), " << triangleCount
              << " triangles (yellow bounds, green wireframe)";
        if (triangleLimitReached) {
            label << " - truncated at 20,000 triangles";
        }
        const std::string clickableLabel = label.str();
        addOverlayLabel(clickableLabel.c_str(), boundsColor);
    }

    if (collisionDebugOverlay_) {
        constexpr std::array<float, 3> collisionColor = {0.20F, 0.86F, 1.0F};
        constexpr std::size_t maximumCollisionSegments = 50000;
        const std::uint64_t collisionRevision = world.collisionDebugRevision();
        if (!collisionWireframeBuilt_ || collisionWireframeWorld_ != &world ||
            collisionWireframeRevision_ != collisionRevision) {
            collisionWireframeVertices_.clear();
            for (const StaticCollisionMesh& mesh : world.collisionDebugMeshes()) {
                if (mesh.vertices.size() % 3 != 0) {
                    continue;
                }
                const auto vertex = [&mesh](int index) -> std::optional<std::array<double, 3>> {
                    if (index < 0 || static_cast<std::size_t>(index) >= mesh.vertices.size() / 3) {
                        return std::nullopt;
                    }
                    const std::size_t offset = static_cast<std::size_t>(index) * 3;
                    return std::array<double, 3>{mesh.vertices[offset], mesh.vertices[offset + 1],
                                                 mesh.vertices[offset + 2]};
                };
                for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
                    const auto first = vertex(mesh.indices[index]);
                    const auto second = vertex(mesh.indices[index + 1]);
                    const auto third = vertex(mesh.indices[index + 2]);
                    if (!first || !second || !third) {
                        continue;
                    }
                    appendDebugOverlayLine(collisionWireframeVertices_, *first, *second,
                                           collisionColor);
                    appendDebugOverlayLine(collisionWireframeVertices_, *second, *third,
                                           collisionColor);
                    appendDebugOverlayLine(collisionWireframeVertices_, *third, *first,
                                           collisionColor);
                    if (collisionWireframeVertices_.size() / 2 >= maximumCollisionSegments) {
                        break;
                    }
                }
                if (collisionWireframeVertices_.size() / 2 >= maximumCollisionSegments) {
                    break;
                }
            }
            collisionWireframeBuilt_ = true;
            collisionWireframeRevision_ = collisionRevision;
            collisionWireframeWorld_ = &world;
        }
        drawCachedLines(collisionWireframeVertices_);
        const ImU32 collisionLabelColor = IM_COL32(50, 220, 255, 220);

        for (const MapPoleState& pole : world.mapPoleStates()) {
            const ImU32 color = pole.broken        ? IM_COL32(150, 150, 150, 230)
                                : pole.touchingBus ? IM_COL32(255, 70, 60, 240)
                                                   : collisionLabelColor;
            drawDebugOverlayLine(drawList, viewProjection, displaySize, pole.basePosition,
                                 pole.topPosition, color, 2.0F, panini);
            if (!std::isfinite(pole.radiusMeters) || pole.radiusMeters <= 0.0) {
                continue;
            }
            constexpr std::size_t ringSegments = 12;
            for (std::size_t segment = 0; segment < ringSegments; ++segment) {
                const double angle0 =
                    2.0 * std::numbers::pi * static_cast<double>(segment) / ringSegments;
                const double angle1 =
                    2.0 * std::numbers::pi * static_cast<double>(segment + 1) / ringSegments;
                for (const auto& center : {pole.basePosition, pole.topPosition}) {
                    const std::array<double, 3> start = {
                        center[0] + std::cos(angle0) * pole.radiusMeters,
                        center[1] + std::sin(angle0) * pole.radiusMeters, center[2]};
                    const std::array<double, 3> end = {
                        center[0] + std::cos(angle1) * pole.radiusMeters,
                        center[1] + std::sin(angle1) * pole.radiusMeters, center[2]};
                    drawDebugOverlayLine(drawList, viewProjection, displaySize, start, end, color,
                                         1.5F, panini);
                }
            }
        }
        addOverlayLabel("Collision wireframe (C)", collisionLabelColor);
        if (collisionWireframeVertices_.size() / 2 >= maximumCollisionSegments) {
            addOverlayLabel("Collision overlay truncated at 50,000 segments", collisionLabelColor);
        }
    }

    if (tileBoundaryDebugOverlay_ && mapRenderer_ != nullptr) {
        constexpr ImU32 tileColor = IM_COL32(70, 255, 100, 235);
        const auto& activeTiles = mapRenderer_->activeTileCoordinates();
        const std::uint64_t mapRevision = mapRenderer_->trafficDebugGeometryRevision();
        if (!tileBoundaryDebugBuilt_ || tileBoundaryDebugRevision_ != mapRevision ||
            tileBoundaryDebugTiles_ != activeTiles) {
            tileBoundaryDebugVertices_.clear();
            const auto vertices = mapRenderer_->activeTileBoundaryVertices(0.0);
            constexpr std::array<float, 3> tileRgb = {0.27F, 1.0F, 0.39F};
            for (std::size_t index = 0; index + 1 < vertices.size(); index += 2) {
                appendDebugOverlayLine(tileBoundaryDebugVertices_, vertices[index],
                                       vertices[index + 1], tileRgb);
            }
            tileBoundaryDebugTiles_ = activeTiles;
            tileBoundaryDebugRevision_ = mapRevision;
            tileBoundaryDebugBuilt_ = true;
        }
        drawCachedLines(tileBoundaryDebugVertices_);
        addOverlayLabel("Active map tile boundaries (F11)", tileColor);
    }

    if (trafficSplineDebugOverlay_ && mapRenderer_ != nullptr) {
        constexpr ImU32 humanColor = IM_COL32(255, 80, 220, 235);
        constexpr std::array<float, 3> humanRgb = {1.0F, 0.31F, 0.86F};
        const auto& activeTiles = mapRenderer_->activeTileCoordinates();
        const std::uint64_t mapRevision = mapRenderer_->trafficDebugGeometryRevision();
        const std::set<std::pair<int, int>> activeTileSet(activeTiles.begin(), activeTiles.end());
        std::vector<const openbus::rendering::TrafficPathDebugSegment*> activeScenerySegments;
        const auto& scenerySegments = mapRenderer_->sceneryTrafficPathSegments();
        activeScenerySegments.reserve(scenerySegments.size());
        for (const auto& segment : scenerySegments) {
            if (activeTileSet.contains({segment.tileX, segment.tileY})) {
                activeScenerySegments.push_back(&segment);
            }
        }
        if (!trafficSplineDebugBuilt_ || trafficSplineDebugMapRevision_ != mapRevision ||
            trafficSplineDebugTiles_ != activeTiles) {
            trafficSplineDebugVertices_.clear();
            trafficSplineDebugLabels_.clear();
            std::set<std::tuple<int, int, std::size_t, int, int>> visitedSplines;
            for (const int pathType : {openbus::map::MAP_SPLINE_PATH_TYPE_ROAD,
                                       openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN}) {
                const auto splineIds = mapRenderer_->trafficSplineIdsInTiles(pathType, activeTiles);
                for (const int splineId : splineIds) {
                    const auto route = mapRenderer_->buildTrafficRoute(splineId, pathType);
                    if (!route) {
                        continue;
                    }
                    double segmentStart = 0.0;
                    for (std::size_t segmentIndex = 0;
                         segmentIndex < route->segments.size() &&
                         segmentIndex < route->cumulativeEndDistances.size();
                         ++segmentIndex) {
                        const auto& segment = route->segments[segmentIndex];
                        const double segmentEnd = route->cumulativeEndDistances[segmentIndex];
                        const double segmentLength = segmentEnd - segmentStart;
                        segmentStart = segmentEnd;
                        if (segmentLength <= 0.0 ||
                            !activeTileSet.contains({segment.spline.tileX, segment.spline.tileY})) {
                            continue;
                        }
                        const int splineId = segment.spline.placement.splineId;
                        auto pathOffsets =
                            mapRenderer_->trafficSplinePathOffsets(splineId, pathType);
                        if (pathOffsets.empty()) {
                            pathOffsets.push_back({});
                        }
                        for (const auto& pathOffset : pathOffsets) {
                            if (!visitedSplines
                                     .insert({pathType, splineId, pathOffset.pathIndex,
                                              segment.spline.tileX, segment.spline.tileY})
                                     .second) {
                                continue;
                            }
                            const double splineLength = segment.spline.placement.length;
                            if (!std::isfinite(splineLength) || splineLength <= 0.0) {
                                continue;
                            }
                            const auto pathRoute =
                                openbus::app::trafficDebugSplineRoute(segment, pathOffset);
                            const auto pathRules = openbus::map::mapTrafficRulesForPath(
                                segment.spline.placement.rules, pathOffset.pathIndex);
                            const double priority = trafficPriorityDebugValue(pathRules);
                            const auto color = pathType == openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN
                                                   ? humanRgb
                                                   : trafficPriorityDebugColor(priority);
                            const std::size_t sampleCount =
                                openbus::app::trafficDebugSplineSampleCount(splineLength);
                            std::optional<openbus::map::MapTrafficPose> previousPose =
                                openbus::map::sampleMapTrafficRoute(pathRoute, 0.0, 0.0);
                            std::optional<std::array<double, 3>> labelPosition;
                            for (std::size_t sample = 1; sample <= sampleCount; ++sample) {
                                const double distance = splineLength * static_cast<double>(sample) /
                                                        static_cast<double>(sampleCount);
                                const auto pose =
                                    openbus::map::sampleMapTrafficRoute(pathRoute, distance, 0.0);
                                if (previousPose && pose) {
                                    auto start = previousPose->position;
                                    auto end = pose->position;
                                    start[2] += 0.08;
                                    end[2] += 0.08;
                                    openbus::app::appendTrafficSplineDebugLine(
                                        trafficSplineDebugVertices_, start, end, color, sample - 1);
                                }
                                if (sample == sampleCount / 2 && pose) {
                                    labelPosition = pose->position;
                                    (*labelPosition)[2] += 2.2;
                                }
                                previousPose = pose;
                            }
                            if (labelPosition) {
                                trafficSplineDebugLabels_.push_back(
                                    {splineId, pathType, *labelPosition, pathOffset.bidirectional,
                                     pathOffset.pathIndex, priority,
                                     trafficPriorityGroupOverrides(pathRules)});
                            }
                        }
                    }
                }
            }
            for (const auto* segment : activeScenerySegments) {
                const bool roadPath =
                    segment->pathTypeCode == openbus::map::MAP_SPLINE_PATH_TYPE_ROAD;
                const std::array<float, 3> color =
                    roadPath
                        ? trafficPriorityDebugColor(trafficPriorityDebugValue(segment->pathRules))
                    : segment->pathTypeCode == openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN
                        ? humanRgb
                        : std::array<float, 3>{0.15F, 0.9F, 1.0F};
                for (std::size_t point = 1; point < segment->points.size(); ++point) {
                    auto start = segment->points[point - 1];
                    auto end = segment->points[point];
                    start[2] += 0.08;
                    end[2] += 0.08;
                    openbus::app::appendTrafficSplineDebugLine(trafficSplineDebugVertices_, start,
                                                               end, color, point - 1);
                }
            }
            trafficSplineDebugTiles_ = activeTiles;
            trafficSplineDebugMapRevision_ = mapRevision;
            trafficSplineDebugBuilt_ = true;
            ++trafficSplineDebugRevision_;
        }
        drawTrafficSplineDebugVertices(drawList, viewProjection, displaySize,
                                       trafficSplineDebugVertices_, true, panini);

        const double signalClockSeconds = openbus::app::mapTrafficSignalClockSeconds(
            mapTrafficElapsedSeconds(simulation.simulationTime()),
            trafficFleet_.mapTrafficStartHour);
        const auto signalHeads = mapRenderer_->trafficSignalHeadDebugInfo(signalClockSeconds);
        const auto drawWorldLabel = [&](const std::array<double, 3>& worldPosition,
                                        const std::string& label, ImU32 textColor,
                                        ImU32 backgroundColor) {
            const auto screenPosition =
                projectPaniniOverlayPoint(viewProjection, worldPosition, displaySize, panini);
            if (!screenPosition) {
                return;
            }
            const ImVec2 textSize = ImGui::CalcTextSize(label.c_str());
            const float padding = openbus::ui::px(4.0F);
            const ImVec2 topLeft(screenPosition->x - textSize.x * 0.5F - padding,
                                 screenPosition->y - textSize.y - padding);
            const ImVec2 bottomRight(screenPosition->x + textSize.x * 0.5F + padding,
                                     screenPosition->y + padding * 0.5F);
            drawList.AddRectFilled(topLeft, bottomRight, backgroundColor, openbus::ui::px(3.0F));
            drawList.AddText(ImVec2(screenPosition->x - textSize.x * 0.5F,
                                    screenPosition->y - textSize.y - padding * 0.5F),
                             textColor, label.c_str());
        };
        for (const TrafficSplineDebugLabel& label : trafficSplineDebugLabels_) {
            const std::string text =
                (label.pathTypeCode == openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN ? "H" : "S") +
                std::to_string(label.splineId) + " P" + std::to_string(label.pathIndex) + " " +
                std::to_string(static_cast<int>(std::lround(label.priority))) +
                (label.groupOverrides.empty() ? "" : " " + label.groupOverrides) +
                (label.hasBidirectionalPath ? " [BIDIR]" : "");
            const auto color =
                label.pathTypeCode == openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN
                    ? humanColor
                    : IM_COL32(
                          static_cast<int>(trafficPriorityDebugColor(label.priority)[0] * 255.0F),
                          static_cast<int>(trafficPriorityDebugColor(label.priority)[1] * 255.0F),
                          static_cast<int>(trafficPriorityDebugColor(label.priority)[2] * 255.0F),
                          255);
            drawWorldLabel(label.position, text, color, IM_COL32(15, 30, 38, 210));
        }
        for (const auto* segment : activeScenerySegments) {
            if (!segment->trafficSignal.has_value() ||
                segment->pathTypeCode != openbus::map::MAP_SPLINE_PATH_TYPE_ROAD ||
                segment->points.size() < 2) {
                continue;
            }
            const auto& start = segment->points.front();
            const auto& next = segment->points[1];
            const double dx = next[0] - start[0];
            const double dy = next[1] - start[1];
            const double tangentLength = std::hypot(dx, dy);
            if (!std::isfinite(tangentLength) || tangentLength <= 1.0e-6 ||
                !std::isfinite(segment->widthMeters) || segment->widthMeters <= 0.0) {
                continue;
            }
            const double forwardX = dx / tangentLength;
            const double forwardY = dy / tangentLength;
            const double lateralX = forwardY;
            const double lateralY = -forwardX;
            const std::array<double, 3> stopCenter = {start[0] - forwardX * 0.75,
                                                      start[1] - forwardY * 0.75, start[2] + 0.16};
            const auto phase = openbus::map::mapTrafficSignalStateAtTime(*segment->trafficSignal,
                                                                         signalClockSeconds);
            const bool permissive = phase && openbus::map::mapTrafficSignalPhasePermissive(*phase);
            const bool clearance = phase && openbus::map::mapTrafficSignalPhaseClearance(*phase);
            const ImU32 stopColor = !permissive && !clearance ? IM_COL32(255, 31, 20, 255)
                                    : clearance               ? IM_COL32(255, 184, 13, 255)
                                                              : IM_COL32(20, 255, 46, 255);
            auto lineStart = stopCenter;
            auto lineEnd = stopCenter;
            lineStart[0] -= lateralX * segment->widthMeters * 0.5;
            lineStart[1] -= lateralY * segment->widthMeters * 0.5;
            lineEnd[0] += lateralX * segment->widthMeters * 0.5;
            lineEnd[1] += lateralY * segment->widthMeters * 0.5;
            drawDebugOverlayLine(drawList, viewProjection, displaySize, lineStart, lineEnd,
                                 stopColor, 2.5F, panini);
            auto labelPosition = segment->points[segment->points.size() / 2];
            labelPosition[2] += 2.2;
            const std::string signalLabel = "J" + std::to_string(segment->mapObjectId.value_or(0)) +
                                            " P" + std::to_string(segment->pathIndex) + " L" +
                                            std::to_string(segment->trafficSignal->lightIndex) +
                                            " " + trafficSignalPhaseName(phase);
            drawWorldLabel(labelPosition, signalLabel, trafficSignalPhaseColor(phase),
                           IM_COL32(32, 24, 16, 220));
        }
        for (const auto& head : signalHeads) {
            auto labelPosition = head.position;
            labelPosition[2] += 2.2;
            const std::string label =
                "TL" + (head.objectId ? std::to_string(*head.objectId) : std::string("?")) +
                " -> J" +
                (head.linkedJunctionObjectId ? std::to_string(*head.linkedJunctionObjectId)
                                             : std::string("?")) +
                " L" + (head.lightIndex ? std::to_string(*head.lightIndex) : std::string("?")) +
                " PH" + (head.phase ? std::to_string(*head.phase) : std::string("?")) + " " +
                trafficSignalPhaseName(head.phase);
            drawWorldLabel(labelPosition, label, trafficSignalPhaseColor(head.phase),
                           IM_COL32(20, 24, 28, 230));
        }

        std::size_t clearCount = 0;
        std::size_t followingCount = 0;
        std::size_t yieldCount = 0;
        std::size_t reservationCount = 0;
        std::size_t signalCount = 0;
        std::size_t blockedCount = 0;
        std::size_t junctionCount = 0;
        std::size_t claimCount = 0;
        std::size_t deadlockedCount = 0;
        TrafficVehicleState* hottestBlock = nullptr;
        TrafficVehicleState* heldHotBlock = nullptr;
        int hottestRank = 0;
        const double debugDeltaSeconds = std::clamp(frameTimeStep_, 0.0, 0.25);
        trafficDebugActorPoses_.resize(trafficFleet_.vehicles.size());
        trafficDebugActorOnJunction_.resize(trafficFleet_.vehicles.size());
        for (std::size_t stateIndex = 0; stateIndex < trafficFleet_.vehicles.size(); ++stateIndex) {
            TrafficVehicleState& state = trafficFleet_.vehicles[stateIndex];
            auto& debugPose = trafficDebugActorPoses_[stateIndex];
            debugPose.reset();
            trafficDebugActorOnJunction_[stateIndex] = 0;
            if (!state.populationEnabled || state.vehicle == nullptr ||
                !state.vehicle->mapTrafficTileActive) {
                state.debugDisplayedBlockReason = openbus::map::MapTrafficBlockReason::None;
                state.debugCandidateBlockReason = openbus::map::MapTrafficBlockReason::None;
                state.debugCandidateBlockSeconds = 0.0;
                state.debugBlockReasonHoldSeconds = 0.0;
                continue;
            }
            debugPose =
                openbus::map::sampleMapTrafficActorPose(state.actor, state.actor.distanceMeters);
            const auto currentReason = state.actor.blockReason;
            if (currentReason == state.debugDisplayedBlockReason) {
                state.debugCandidateBlockReason = openbus::map::MapTrafficBlockReason::None;
                state.debugCandidateBlockSeconds = 0.0;
                if (currentReason != openbus::map::MapTrafficBlockReason::None) {
                    state.debugBlockReasonHoldSeconds = 0.6;
                }
            } else if (currentReason == openbus::map::MapTrafficBlockReason::None) {
                state.debugCandidateBlockReason = openbus::map::MapTrafficBlockReason::None;
                state.debugCandidateBlockSeconds = 0.0;
                state.debugBlockReasonHoldSeconds =
                    std::max(0.0, state.debugBlockReasonHoldSeconds - debugDeltaSeconds);
                if (state.debugBlockReasonHoldSeconds == 0.0) {
                    state.debugDisplayedBlockReason = openbus::map::MapTrafficBlockReason::None;
                }
            } else {
                if (state.debugCandidateBlockReason == currentReason) {
                    state.debugCandidateBlockSeconds += debugDeltaSeconds;
                } else {
                    state.debugCandidateBlockReason = currentReason;
                    state.debugCandidateBlockSeconds = 0.0;
                }
                if (state.debugCandidateBlockSeconds >= 0.15) {
                    state.debugDisplayedBlockReason = currentReason;
                    state.debugBlockReasonHoldSeconds = 0.6;
                    state.debugCandidateBlockReason = openbus::map::MapTrafficBlockReason::None;
                    state.debugCandidateBlockSeconds = 0.0;
                }
            }
            switch (currentReason) {
            case openbus::map::MapTrafficBlockReason::None:
                ++clearCount;
                break;
            case openbus::map::MapTrafficBlockReason::Leader:
                ++followingCount;
                break;
            case openbus::map::MapTrafficBlockReason::JunctionTraffic:
                ++yieldCount;
                break;
            case openbus::map::MapTrafficBlockReason::CrossingReservation:
                ++reservationCount;
                break;
            case openbus::map::MapTrafficBlockReason::Signal:
                ++signalCount;
                break;
            case openbus::map::MapTrafficBlockReason::Vehicle:
            case openbus::map::MapTrafficBlockReason::Obstacle:
            case openbus::map::MapTrafficBlockReason::Collision:
                ++blockedCount;
                break;
            }
            const bool onJunction = openbus::map::mapTrafficActorOnJunctionPath(
                state.actor, state.actor.distanceMeters);
            trafficDebugActorOnJunction_[stateIndex] = onJunction ? 1 : 0;
            junctionCount += onJunction ? 1U : 0U;
            claimCount += state.actor.junctionClaimEndMeters.has_value() ? 1U : 0U;
            deadlockedCount += state.deadlocked ? 1U : 0U;
            const bool stoppedWithoutConstraint = state.actor.speedMetersPerSecond <= 0.1 &&
                                                  state.actor.targetSpeedMetersPerSecond <= 0.1;
            const int diagnosticRank =
                state.deadlocked                                                               ? 3
                : state.debugDisplayedBlockReason != openbus::map::MapTrafficBlockReason::None ? 2
                : stoppedWithoutConstraint                                                     ? 1
                                                                                               : 0;
            if (state.vehicle == trafficDebugHotVehicle_ && diagnosticRank > 0) {
                heldHotBlock = &state;
            }
            if (diagnosticRank > hottestRank ||
                (diagnosticRank > 0 && diagnosticRank == hottestRank &&
                 (hottestBlock == nullptr ||
                  state.actor.speedMetersPerSecond < hottestBlock->actor.speedMetersPerSecond))) {
                hottestBlock = &state;
                hottestRank = diagnosticRank;
            }
        }
        const auto debugPoseForTrafficState = [this](std::size_t stateIndex) {
            if (stateIndex >= trafficFleet_.vehicles.size()) {
                return std::optional<openbus::map::MapTrafficPose>{};
            }
            const auto& cachedPose = trafficDebugActorPoses_[stateIndex];
            if (cachedPose) {
                return cachedPose;
            }
            const TrafficVehicleState& state = trafficFleet_.vehicles[stateIndex];
            return openbus::map::sampleMapTrafficActorPose(state.actor, state.actor.distanceMeters);
        };
        if (heldHotBlock != nullptr && trafficDebugHotHoldSeconds_ > 0.0) {
            hottestBlock = heldHotBlock;
            trafficDebugHotHoldSeconds_ =
                std::max(0.0, trafficDebugHotHoldSeconds_ - debugDeltaSeconds);
        } else if (hottestBlock != nullptr) {
            trafficDebugHotVehicle_ = hottestBlock->vehicle;
            trafficDebugHotHoldSeconds_ = 1.5;
        } else {
            trafficDebugHotVehicle_ = nullptr;
            trafficDebugHotHoldSeconds_ = 0.0;
        }
        std::string hotStatus = "HOT=NONE";
        if (hottestBlock != nullptr) {
            const auto hottestIndex =
                static_cast<std::size_t>(hottestBlock - trafficFleet_.vehicles.data());
            const auto& pose = trafficDebugActorPoses_[hottestIndex];
            const char* reason = hottestBlock->deadlocked ? "DEAD" : "HOLD";
            if (!hottestBlock->deadlocked) {
                switch (hottestBlock->debugDisplayedBlockReason) {
                case openbus::map::MapTrafficBlockReason::None:
                    break;
                case openbus::map::MapTrafficBlockReason::Leader:
                    reason = "FOLLOW";
                    break;
                case openbus::map::MapTrafficBlockReason::JunctionTraffic:
                    reason = "YIELD";
                    break;
                case openbus::map::MapTrafficBlockReason::CrossingReservation:
                    reason = "RESV";
                    break;
                case openbus::map::MapTrafficBlockReason::Signal:
                    reason = "SIGNAL";
                    break;
                case openbus::map::MapTrafficBlockReason::Vehicle:
                case openbus::map::MapTrafficBlockReason::Obstacle:
                case openbus::map::MapTrafficBlockReason::Collision:
                    reason = "BLOCK";
                    break;
                }
            }
            std::ostringstream hotText;
            hotText << "HOT=S" << (pose ? pose->splineId : 0) << ' ' << reason << ' ' << std::fixed
                    << std::setprecision(0) << hottestBlock->actor.speedMetersPerSecond * 3.6
                    << "->" << hottestBlock->actor.targetSpeedMetersPerSecond * 3.6 << " km/h";
            hotStatus = hotText.str();
        }

        for (std::size_t stateIndex = 0; stateIndex < trafficFleet_.vehicles.size(); ++stateIndex) {
            TrafficVehicleState& state = trafficFleet_.vehicles[stateIndex];
            if (!state.populationEnabled || state.vehicle == nullptr ||
                !state.vehicle->mapTrafficTileActive) {
                continue;
            }
            const auto& pose = trafficDebugActorPoses_[stateIndex];
            if (!pose) {
                continue;
            }
            const char* status = "GO";
            if (state.deadlocked) {
                status = "DEAD";
            } else {
                switch (state.actor.blockReason) {
                case openbus::map::MapTrafficBlockReason::None:
                    if (state.actor.speedMetersPerSecond <= 0.1 &&
                        state.actor.targetSpeedMetersPerSecond <= 0.1) {
                        status = "HOLD";
                    }
                    break;
                case openbus::map::MapTrafficBlockReason::Leader:
                    status = "FOLLOW";
                    break;
                case openbus::map::MapTrafficBlockReason::Vehicle:
                case openbus::map::MapTrafficBlockReason::Obstacle:
                case openbus::map::MapTrafficBlockReason::Collision:
                    status = "BLOCK";
                    break;
                case openbus::map::MapTrafficBlockReason::CrossingReservation:
                    status = "RESV";
                    break;
                case openbus::map::MapTrafficBlockReason::JunctionTraffic:
                    status = "YIELD";
                    break;
                case openbus::map::MapTrafficBlockReason::Signal:
                    status = "SIGNAL";
                    break;
                }
            }
            std::ostringstream vehicleLabel;
            vehicleLabel << status << " S" << pose->splineId << ' ' << std::fixed
                         << std::setprecision(0) << state.actor.speedMetersPerSecond * 3.6
                         << " km/h T" << state.actor.targetSpeedMetersPerSecond * 3.6;
            if (state.actor.blockingActor != nullptr) {
                bool blockerPoseWritten = false;
                if (state.blockingActorStateIndex.has_value() &&
                    state.blockingActorGeneration.has_value() &&
                    *state.blockingActorStateIndex < trafficFleet_.vehicles.size()) {
                    const TrafficVehicleState& blocker =
                        trafficFleet_.vehicles[*state.blockingActorStateIndex];
                    if (blocker.workerGeneration == *state.blockingActorGeneration &&
                        blocker.vehicle != nullptr) {
                        const auto blockerPose =
                            debugPoseForTrafficState(*state.blockingActorStateIndex);
                        if (blockerPose) {
                            vehicleLabel << " BY S" << blockerPose->splineId;
                            blockerPoseWritten = true;
                        }
                    }
                }
                if (!blockerPoseWritten) {
                    vehicleLabel << " BY ACTOR";
                }
            } else if (state.actor.blockingObstacleIndex.has_value()) {
                vehicleLabel << " BY OBS#" << *state.actor.blockingObstacleIndex;
            }
            const bool isHot = state.vehicle == trafficDebugHotVehicle_;
            if (isHot) {
                vehicleLabel << " HOT";
            }
            const bool onJunction = trafficDebugActorOnJunction_[stateIndex] != 0;
            ImU32 vehicleColor = state.deadlocked ? IM_COL32(255, 13, 13, 235)
                                 : onJunction     ? IM_COL32(45, 115, 255, 235)
                                                  : IM_COL32(65, 245, 90, 235);
            if (!state.deadlocked) {
                switch (state.actor.blockReason) {
                case openbus::map::MapTrafficBlockReason::None:
                    break;
                case openbus::map::MapTrafficBlockReason::Leader:
                    vehicleColor = IM_COL32(255, 217, 13, 235);
                    break;
                case openbus::map::MapTrafficBlockReason::JunctionTraffic:
                    vehicleColor = IM_COL32(230, 38, 255, 235);
                    break;
                case openbus::map::MapTrafficBlockReason::CrossingReservation:
                    vehicleColor = IM_COL32(255, 128, 13, 235);
                    break;
                case openbus::map::MapTrafficBlockReason::Signal:
                case openbus::map::MapTrafficBlockReason::Vehicle:
                case openbus::map::MapTrafficBlockReason::Obstacle:
                case openbus::map::MapTrafficBlockReason::Collision:
                    vehicleColor = IM_COL32(255, 31, 20, 235);
                    break;
                }
            }
            const double rightX = std::cos(pose->headingRadians);
            const double rightY = -std::sin(pose->headingRadians);
            const double forwardX = std::sin(pose->headingRadians);
            const double forwardY = std::cos(pose->headingRadians);
            const double halfLength = std::max(state.actor.lengthMeters, 1.0) * 0.5;
            const double halfWidth = std::max(state.actor.widthMeters, 0.8) * 0.5;
            std::array<std::array<double, 3>, 4> footprint = {};
            for (std::size_t corner = 0; corner < footprint.size(); ++corner) {
                const double longitudinal = corner < 2 ? halfLength : -halfLength;
                const double lateral = corner == 0 || corner == 3 ? halfWidth : -halfWidth;
                footprint[corner] = {pose->position[0] + forwardX * longitudinal + rightX * lateral,
                                     pose->position[1] + forwardY * longitudinal + rightY * lateral,
                                     pose->position[2] + 0.12};
            }
            for (std::size_t corner = 0; corner < footprint.size(); ++corner) {
                drawDebugOverlayLine(drawList, viewProjection, displaySize, footprint[corner],
                                     footprint[(corner + 1) % footprint.size()], vehicleColor, 1.7F,
                                     panini);
            }

            const double routeStart = state.actor.distanceMeters;
            const double routeEnd =
                std::min(state.actor.route.totalLength,
                         routeStart + std::max(state.actor.speedMetersPerSecond, 1.0) * 3.0);
            std::optional<openbus::map::MapTrafficPose> previousRoutePose;
            for (std::size_t sample = 0; sample <= 12 && routeEnd > routeStart; ++sample) {
                const double distance =
                    routeStart + (routeEnd - routeStart) * static_cast<double>(sample) / 12.0;
                const auto routePose = openbus::map::sampleMapTrafficRoute(
                    state.actor.route, distance, state.actor.lateralOffsetMeters);
                if (previousRoutePose && routePose) {
                    drawDebugOverlayLine(drawList, viewProjection, displaySize,
                                         previousRoutePose->position, routePose->position,
                                         IM_COL32(20, 220, 255, 220), 2.0F, panini);
                }
                previousRoutePose = routePose;
            }
            if (state.actor.junctionClaimEndMeters.has_value()) {
                const double claimEnd =
                    std::min(*state.actor.junctionClaimEndMeters, state.actor.route.totalLength);
                std::optional<openbus::map::MapTrafficPose> previousClaimPose;
                for (std::size_t sample = 0; sample <= 8 && claimEnd > routeStart; ++sample) {
                    const double distance =
                        routeStart + (claimEnd - routeStart) * static_cast<double>(sample) / 8.0;
                    const auto claimPose = openbus::map::sampleMapTrafficRoute(
                        state.actor.route, distance, state.actor.lateralOffsetMeters);
                    if (previousClaimPose && claimPose) {
                        drawDebugOverlayLine(drawList, viewProjection, displaySize,
                                             previousClaimPose->position, claimPose->position,
                                             IM_COL32(20, 220, 190, 225), 2.0F, panini);
                    }
                    previousClaimPose = claimPose;
                }
            }

            const auto nextSignalStop =
                openbus::map::mapTrafficNextSignalStopDebugInfo(state.actor, signalClockSeconds);
            if (nextSignalStop && nextSignalStop->distanceAheadMeters <= 50.0 &&
                openbus::map::mapTrafficPoseOnActiveTile(nextSignalStop->pose, activeTiles,
                                                         mapRenderer_->tileSize())) {
                const double signalRightX = std::cos(nextSignalStop->pose.headingRadians);
                const double signalRightY = -std::sin(nextSignalStop->pose.headingRadians);
                const double signalHalfWidth = std::max(state.actor.widthMeters + 1.0, 2.5) * 0.5;
                auto stopStart = nextSignalStop->pose.position;
                auto stopEnd = nextSignalStop->pose.position;
                stopStart[2] += 0.16;
                stopEnd[2] += 0.16;
                stopStart[0] -= signalRightX * signalHalfWidth;
                stopStart[1] -= signalRightY * signalHalfWidth;
                stopEnd[0] += signalRightX * signalHalfWidth;
                stopEnd[1] += signalRightY * signalHalfWidth;
                drawDebugOverlayLine(drawList, viewProjection, displaySize, stopStart, stopEnd,
                                     nextSignalStop->blocked ? IM_COL32(255, 31, 20, 255)
                                                             : IM_COL32(26, 255, 51, 255),
                                     2.5F, panini);
            }
            auto labelPosition = pose->position;
            labelPosition[2] += std::max(state.vehicle->trafficHeightMeters, 2.0) + 0.5;
            drawWorldLabel(labelPosition, vehicleLabel.str(), IM_COL32(255, 255, 255, 255),
                           isHot ? IM_COL32(185, 72, 8, 235) : IM_COL32(20, 24, 30, 220));
            const auto direction =
                openbus::app::trafficDirectionArrow(pose->position, pose->headingRadians, 3.0);
            if (direction) {
                const auto first =
                    projectPaniniOverlayPoint(viewProjection, (*direction)[0], displaySize, panini);
                const auto second =
                    projectPaniniOverlayPoint(viewProjection, (*direction)[1], displaySize, panini);
                if (first && second) {
                    drawDebugOverlayArrow(drawList, *first, *second, IM_COL32(255, 255, 255, 235));
                }
            }
            if (state.blockingActorStateIndex.has_value() &&
                state.blockingActorGeneration.has_value() &&
                *state.blockingActorStateIndex < trafficFleet_.vehicles.size()) {
                const TrafficVehicleState& blocker =
                    trafficFleet_.vehicles[*state.blockingActorStateIndex];
                if (blocker.workerGeneration == *state.blockingActorGeneration &&
                    blocker.vehicle != nullptr) {
                    const auto blockerPose =
                        debugPoseForTrafficState(*state.blockingActorStateIndex);
                    if (blockerPose) {
                        drawDebugOverlayLine(drawList, viewProjection, displaySize, pose->position,
                                             blockerPose->position, IM_COL32(40, 220, 235, 220),
                                             1.5F, panini);
                    }
                }
            }
        }

        ImGui::SetNextWindowPos(openbus::ui::px(12.0F, 12.0F), ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.72F);
        constexpr ImGuiWindowFlags trafficStatusFlags =
            ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoNav |
            ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize;
        ImGui::Begin("OpenBus traffic debug", nullptr, trafficStatusFlags);
        ImGui::Text("F2 C%zu F%zu Y%zu R%zu S%zu B%zu J%zu L%zu D%zu", clearCount, followingCount,
                    yieldCount, reservationCount, signalCount, blockedCount, junctionCount,
                    claimCount, deadlockedCount);
        ImGui::TextUnformatted(hotStatus.c_str());
        ImGui::Text("Splines: road=%zu human=%zu; scenery paths=%zu; signal heads=%zu",
                    static_cast<std::size_t>(std::count_if(
                        trafficSplineDebugLabels_.begin(), trafficSplineDebugLabels_.end(),
                        [](const TrafficSplineDebugLabel& label) {
                            return label.pathTypeCode == openbus::map::MAP_SPLINE_PATH_TYPE_ROAD;
                        })),
                    static_cast<std::size_t>(std::count_if(
                        trafficSplineDebugLabels_.begin(), trafficSplineDebugLabels_.end(),
                        [](const TrafficSplineDebugLabel& label) {
                            return label.pathTypeCode == openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN;
                        })),
                    activeScenerySegments.size(), signalHeads.size());
        ImGui::TextUnformatted("ROAD PRIORITY");
        ImGui::SameLine();
        constexpr std::array<double, 5> priorityLegendValues = {0.0, 64.0, 128.0, 192.0, 255.0};
        for (const double priority : priorityLegendValues) {
            const auto color = trafficPriorityDebugColor(priority);
            ImGui::TextColored(ImVec4(color[0], color[1], color[2], 1.0F), "%.0f", priority);
            ImGui::SameLine();
        }
        ImGui::NewLine();
        ImGui::TextUnformatted("Path arrows = travel direction; white arrows = AI facing");
        ImGui::TextUnformatted("HOT = slowest blocked vehicle; labels show spline, reason, speed");
        ImGui::End();

        const auto signalStats = mapRenderer_->trafficSignalDebugStats();
        ImGui::SetNextWindowPos(
            ImVec2(displaySize.x - openbus::ui::px(12.0F), openbus::ui::px(12.0F)),
            ImGuiCond_Always, ImVec2(1.0F, 0.0F));
        ImGui::SetNextWindowSize(openbus::ui::windowSize(440.0F, 360.0F), ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.82F);
        constexpr ImGuiWindowFlags signalWindowFlags =
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
            ImGuiWindowFlags_NoSavedSettings;
        ImGui::Begin("F2 traffic signs / lights", nullptr, signalWindowFlags);
        ImGui::Text("Signal models: %zu active, %zu controller-driven, %zu without phase",
                    signalStats.activeSignalModels, signalStats.controllerDrivenModels,
                    signalStats.modelsWithoutPhase);
        ImGui::Text("Signal heads (including unresolved links): %zu", signalHeads.size());
        if (ImGui::BeginChild("F2 signal head details", ImVec2(0.0F, 0.0F), false)) {
            for (std::size_t index = 0; index < signalHeads.size(); ++index) {
                const auto& head = signalHeads[index];
                ImGui::PushID(static_cast<int>(index));
                const std::string objectId =
                    head.objectId ? std::to_string(*head.objectId) : std::string("?");
                const std::string parentId = head.linkedJunctionObjectId
                                                 ? std::to_string(*head.linkedJunctionObjectId)
                                                 : std::string("?");
                const std::string lightIndex =
                    head.lightIndex ? std::to_string(*head.lightIndex) : std::string("?");
                ImGui::Text("TL #%s -> J #%s, light %s", objectId.c_str(), parentId.c_str(),
                            lightIndex.c_str());
                ImGui::SameLine();
                ImGui::TextColored(
                    ImGui::ColorConvertU32ToFloat4(trafficSignalPhaseColor(head.phase)),
                    "Phase %s (%s)", head.phase ? std::to_string(*head.phase).c_str() : "?",
                    trafficSignalPhaseName(head.phase));
                ImGui::PopID();
            }
            ImGui::Separator();
            ImGui::TextUnformatted("Signalized paths");
            for (const auto* segment : activeScenerySegments) {
                if (!segment->trafficSignal.has_value() ||
                    segment->pathTypeCode != openbus::map::MAP_SPLINE_PATH_TYPE_ROAD) {
                    continue;
                }
                const auto& schedule = *segment->trafficSignal;
                const auto phase =
                    openbus::map::mapTrafficSignalStateAtTime(schedule, signalClockSeconds);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(trafficSignalPhaseColor(phase)),
                                   "J%d P%zu L%zu PH%s (%s)", segment->mapObjectId.value_or(0),
                                   segment->pathIndex, schedule.lightIndex,
                                   phase ? std::to_string(*phase).c_str() : "?",
                                   trafficSignalPhaseName(phase));
                const auto* phases = &schedule.phases;
                if (schedule.program != nullptr &&
                    schedule.lightIndex < schedule.program->lights.size()) {
                    phases = &schedule.program->lights[schedule.lightIndex];
                }
                std::ostringstream phaseSchedule;
                phaseSchedule << "S C" << std::fixed << std::setprecision(2)
                              << schedule.cycleDurationSeconds << ':';
                for (std::size_t phaseIndex = 0; phaseIndex < phases->size(); ++phaseIndex) {
                    if (phaseIndex > 0) {
                        phaseSchedule << ' ';
                    }
                    phaseSchedule << (*phases)[phaseIndex].state << '/' << std::fixed
                                  << std::setprecision(2) << (*phases)[phaseIndex].durationSeconds;
                }
                ImGui::TextDisabled("%s", phaseSchedule.str().c_str());
                if (schedule.hasConditionalOverrides && schedule.program != nullptr) {
                    for (const auto& point : schedule.program->controlPoints) {
                        if (point.lightIndex != schedule.lightIndex) {
                            continue;
                        }
                        ImGui::TextDisabled("CP %.2f%s%s if_request=%d", point.timeSeconds,
                                            point.jumpToSeconds.has_value() ? " J->" : " S",
                                            point.jumpToSeconds.has_value()
                                                ? std::to_string(*point.jumpToSeconds).c_str()
                                                : "",
                                            point.ifRequest ? 1 : 0);
                    }
                }
                ImGui::Separator();
            }
        }
        ImGui::EndChild();
        ImGui::End();
    }

    if (lightSourceDebugOverlay_) {
        std::array<std::size_t, 4> visibleCounts = {};
        const auto kindIndex = [](LightDebugSource::Kind kind) {
            return static_cast<std::size_t>(kind);
        };
        const auto colorFor = [](LightDebugSource::Kind kind) {
            switch (kind) {
            case LightDebugSource::Kind::VehicleSpotlight:
                return IM_COL32(255, 170, 45, 235);
            case LightDebugSource::Kind::Enhanced:
                return IM_COL32(245, 70, 220, 235);
            case LightDebugSource::Kind::Interior:
                return IM_COL32(60, 220, 255, 235);
            case LightDebugSource::Kind::Scenery:
                return IM_COL32(90, 245, 105, 235);
            }
            return IM_COL32(255, 255, 255, 235);
        };
        const auto normalize =
            [](const std::array<double, 3>& vector) -> std::optional<std::array<double, 3>> {
            const double length = std::hypot(vector[0], vector[1], vector[2]);
            if (!std::isfinite(length) || length <= 1e-8) {
                return std::nullopt;
            }
            return std::array<double, 3>{vector[0] / length, vector[1] / length,
                                         vector[2] / length};
        };
        const auto addScaled = [](const std::array<double, 3>& position,
                                  const std::array<double, 3>& direction, double scale) {
            return std::array<double, 3>{position[0] + direction[0] * scale,
                                         position[1] + direction[1] * scale,
                                         position[2] + direction[2] * scale};
        };
        const auto cross = [](const std::array<double, 3>& first,
                              const std::array<double, 3>& second) {
            return std::array<double, 3>{first[1] * second[2] - first[2] * second[1],
                                         first[2] * second[0] - first[0] * second[2],
                                         first[0] * second[1] - first[1] * second[0]};
        };
        const auto drawArrow = [&](const std::array<double, 3>& start,
                                   const std::array<double, 3>& end, ImU32 color) {
            drawDebugOverlayLine(drawList, viewProjection, displaySize, start, end, color, 1.5F,
                                 panini);
            const auto projectedStart =
                projectPaniniOverlayPoint(viewProjection, start, displaySize, panini);
            const auto projectedEnd =
                projectPaniniOverlayPoint(viewProjection, end, displaySize, panini);
            if (projectedStart && projectedEnd) {
                drawDebugOverlayArrow(drawList, *projectedStart, *projectedEnd, color);
            }
        };

        for (const LightDebugSource& source : lightSources) {
            if (!source.active) {
                continue;
            }
            const std::size_t index = kindIndex(source.kind);
            if (index >= visibleCounts.size()) {
                continue;
            }
            ++visibleCounts[index];
            const ImU32 color = colorFor(source.kind);
            const auto projected =
                projectPaniniOverlayPoint(viewProjection, source.position, displaySize, panini);
            if (projected) {
                drawList.AddCircleFilled(*projected, openbus::ui::px(4.0F), color);
                if (!source.label.empty() && source.kind != LightDebugSource::Kind::Scenery) {
                    drawList.AddText(ImVec2(projected->x + openbus::ui::px(5.0F),
                                            projected->y - openbus::ui::px(7.0F)),
                                     color, source.label.c_str());
                }
            }

            if (source.kind == LightDebugSource::Kind::VehicleSpotlight && source.hasDirection) {
                const auto direction = normalize(source.direction);
                if (!direction) {
                    continue;
                }
                const double length =
                    std::clamp(source.range > 0.0 ? source.range : 10.0, 4.0, 50.0);
                const auto end = addScaled(source.position, *direction, length);
                drawArrow(source.position, end, color);

                const auto reference = std::abs((*direction)[2]) < 0.9
                                           ? std::array<double, 3>{0.0, 0.0, 1.0}
                                           : std::array<double, 3>{0.0, 1.0, 0.0};
                const auto right = normalize(cross(*direction, reference));
                if (!right || source.outerAngleDegrees <= 0.0) {
                    continue;
                }
                const auto up = normalize(cross(*right, *direction));
                if (!up) {
                    continue;
                }
                const double angle =
                    std::clamp(source.outerAngleDegrees, 0.0, 85.0) * std::numbers::pi / 180.0;
                const double radius = length * std::tan(angle);
                constexpr std::size_t coneSegments = 12;
                std::array<std::array<double, 3>, coneSegments> ring = {};
                for (std::size_t segment = 0; segment < coneSegments; ++segment) {
                    const double phase = 2.0 * std::numbers::pi * static_cast<double>(segment) /
                                         static_cast<double>(coneSegments);
                    std::array<double, 3> radial = {
                        (*right)[0] * std::cos(phase) + (*up)[0] * std::sin(phase),
                        (*right)[1] * std::cos(phase) + (*up)[1] * std::sin(phase),
                        (*right)[2] * std::cos(phase) + (*up)[2] * std::sin(phase)};
                    ring[segment] = addScaled(end, radial, radius);
                    drawDebugOverlayLine(drawList, viewProjection, displaySize, source.position,
                                         ring[segment], color, 1.0F, panini);
                    drawDebugOverlayLine(drawList, viewProjection, displaySize, ring[segment],
                                         ring[(segment + 1) % coneSegments], color, 1.0F, panini);
                }
            } else if (source.hasDirection) {
                const auto direction = normalize(source.direction);
                if (direction) {
                    drawArrow(source.position, addScaled(source.position, *direction, 2.5), color);
                }
            } else if (source.kind == LightDebugSource::Kind::Scenery && source.range > 0.0) {
                const double radius = std::clamp(source.range, 0.1, 20.0);
                constexpr std::size_t radiusSegments = 12;
                for (std::size_t segment = 0; segment < radiusSegments; ++segment) {
                    const double firstAngle = 2.0 * std::numbers::pi *
                                              static_cast<double>(segment) /
                                              static_cast<double>(radiusSegments);
                    const double secondAngle = 2.0 * std::numbers::pi *
                                               static_cast<double>(segment + 1) /
                                               static_cast<double>(radiusSegments);
                    drawDebugOverlayLine(
                        drawList, viewProjection, displaySize,
                        {source.position[0] + std::cos(firstAngle) * radius,
                         source.position[1] + std::sin(firstAngle) * radius, source.position[2]},
                        {source.position[0] + std::cos(secondAngle) * radius,
                         source.position[1] + std::sin(secondAngle) * radius, source.position[2]},
                        color, 1.0F, panini);
                }
            }
        }

        std::ostringstream lightSummary;
        lightSummary << "Active lights: spot " << visibleCounts[0] << ", enhanced "
                     << visibleCounts[1] << ", interior " << visibleCounts[2] << ", scenery "
                     << visibleCounts[3];
        addOverlayLabel(lightSummary.str().c_str(), IM_COL32(255, 255, 255, 235));

        std::ostringstream environmentSummary;
        environmentSummary << "Environment: sun direction (" << std::fixed << std::setprecision(2)
                           << sunDirection[0] << ", " << sunDirection[1] << ", " << sunDirection[2]
                           << "), ambient " << ambientIntensity << ", directional "
                           << diffuseIntensity;
        addOverlayLabel(environmentSummary.str().c_str(), IM_COL32(255, 225, 90, 235));

        const auto sunInView = openbus::rendering::transformPoint(
            view, {sunDirection[0], sunDirection[1], sunDirection[2], 0.0});
        std::array<double, 2> sunScreenDirection = {sunInView[0], -sunInView[1]};
        const double sunScreenLength = std::hypot(sunScreenDirection[0], sunScreenDirection[1]);
        if (sunScreenLength > 1e-8 && std::isfinite(sunScreenLength)) {
            sunScreenDirection[0] /= sunScreenLength;
            sunScreenDirection[1] /= sunScreenLength;
        } else {
            sunScreenDirection = {0.0, sunInView[2] <= 0.0 ? -1.0 : 1.0};
        }
        const ImVec2 sunAnchor(displaySize.x - openbus::ui::px(56.0F), openbus::ui::px(54.0F));
        const float sunArrowLength = openbus::ui::px(24.0F);
        const ImVec2 sunTip(
            sunAnchor.x + static_cast<float>(sunScreenDirection[0]) * sunArrowLength,
            sunAnchor.y + static_cast<float>(sunScreenDirection[1]) * sunArrowLength);
        drawDebugOverlayArrow(drawList, sunAnchor, sunTip, IM_COL32(255, 225, 90, 235));
        drawList.AddText(
            ImVec2(sunAnchor.x - openbus::ui::px(23.0F), sunAnchor.y + openbus::ui::px(27.0F)),
            IM_COL32(255, 225, 90, 235), "Sun");

        addOverlayLabel("S=spotlight cone, E=enhanced, I=interior, M=scenery",
                        IM_COL32(220, 220, 220, 235));
    }
}

void RenderLoop::endFrame() {
    auto* diligentRenderer =
        framePresenter_ == nullptr
            ? nullptr
            : dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("Frame pacing requires the Diligent frame presenter");
    }
    if (pendingGraphicsPreferencesApply_) {
        const openbus::core::GraphicsPreferences& preferences = graphicsPreferences_.values;
        auto graphicsOptions = openbus::app::makeDiligentGraphicsOptions(preferences);
        graphicsOptions.verticalSync = vsyncEnabled_;
        diligentRenderer->applyGraphicsOptions(graphicsOptions);
        if (mapRenderer_ != nullptr) {
            mapRenderer_->setActiveTileRadius(preferences.mapChunkRadius);
            mapRenderer_->setShowHelpArrows(preferences.showHelpArrows);
        }

        const bool mipmapsChanged =
            activeGraphicsPreferences_.generateTextureMipmaps != preferences.generateTextureMipmaps;
        const bool textureScaleOverridden =
            openbus::getEnvironment("OPENBUS_TEXTURE_SCALE") != nullptr;
        const bool cullingOverridden =
            openbus::getEnvironment("OPENBUS_FRUSTUM_CULLING") != nullptr;
        for (const std::unique_ptr<Vehicle>& vehicle : vehicles_) {
            if (!vehicle) {
                continue;
            }
            bool rebuildDiligentAsset = mipmapsChanged;
            if (!textureScaleOverridden &&
                vehicle->textureScale != preferences.vehicleTextureScale) {
                vehicle->textureScale = preferences.vehicleTextureScale;
                rebuildDiligentAsset = true;
            }
            if (!cullingOverridden) {
                vehicle->frustumCulling = preferences.vehicleFrustumCulling;
            }
            if (rebuildDiligentAsset) {
                vehicle->invalidateDiligentAsset();
            }
        }
        activeGraphicsPreferences_ = preferences;
        appliedTextureAnisotropy_ = (std::min)(static_cast<float>(preferences.anisotropicFiltering),
                                               maximumTextureAnisotropy_);
        pendingGraphicsPreferencesApply_ = false;
    }
    if (const auto deadline = frameTiming_.deadlineAfterFrame(std::chrono::steady_clock::now())) {
        std::this_thread::sleep_until(*deadline);
    }
}

void RenderLoop::captureViews(const BusSimulation& simulation, const World& world,
                              const std::filesystem::path& directory) {
    if (framePresenter_ == nullptr) {
        throw std::logic_error("Screenshot capture requires an initialized renderer");
    }
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        throw std::logic_error("Screenshot capture requires the Diligent frame presenter");
    }

    std::filesystem::create_directories(directory);
    int width = 1;
    int height = 1;
    glfwGetFramebufferSize(window_, &width, &height);
    framebufferWidth_ = std::max(width, 1);
    framebufferHeight_ = std::max(height, 1);

    const int previousCameraView = cameraView_;
    const double previousCameraYaw = cameraYaw_;
    const double previousCameraPitch = cameraPitch_;
    const double previousCameraDistance = cameraDistance_;
    const double previousViewLookYaw = viewLookYaw_;
    const double previousViewLookPitch = viewLookPitch_;
    const bool previousCaptureMode = captureMode_;
    const auto restoreCaptureState = [&] {
        cameraView_ = previousCameraView;
        cameraYaw_ = previousCameraYaw;
        cameraPitch_ = previousCameraPitch;
        cameraDistance_ = previousCameraDistance;
        viewLookYaw_ = previousViewLookYaw;
        viewLookPitch_ = previousViewLookPitch;
        captureMode_ = previousCaptureMode;
    };

    struct CaptureView {
        const char* name;
        int cameraView;
        double yaw;
        double pitch;
        double distance;
    };
    const int driverCameraView =
        reflectionReferenceCamera_ >= 0 ? reflectionReferenceCamera_ + 1 : 1;
    std::vector<CaptureView> views = {{"dashboard", driverCameraView, 0.0, 0.0, 0.0},
                                      {"three-quarter", 0, 0.55, 0.45, 11.0},
                                      {"front", 0, 0.0, 0.45, 10.5},
                                      {"left", 0, 1.5707963267948966, 0.45, 10.5},
                                      {"right", 0, -1.5707963267948966, 0.45, 10.5}};
    if (const auto panelZoomCamera = vehicleCameraArrayIndexForDriverView(vehicleCameras_, 7)) {
        views.push_back({"driver-view-7", static_cast<int>(*panelZoomCamera) + 1, 0.0, 0.0, 0.0});
    }

    captureMode_ = true;
    try {
        for (const CaptureView& view : views) {
            cameraView_ = view.cameraView;
            cameraYaw_ = view.yaw;
            cameraPitch_ = view.pitch;
            cameraDistance_ = view.distance;
            const std::filesystem::path path = directory / (std::string(view.name) + ".png");
            invalidateTemporalHistory();
            diligentRenderer->captureNextFrame(path);
            draw(simulation, world);
            if (diligentRenderer->hasPendingCapture()) {
                throw std::runtime_error(
                    "Diligent screenshot frame was suspended before composition");
            }
            gameLog.Log("Saved screenshot: " + path.string());
        }
    } catch (...) {
        diligentRenderer->cancelPendingCapture();
        restoreCaptureState();
        throw;
    }
    restoreCaptureState();
}
