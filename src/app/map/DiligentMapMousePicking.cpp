#include "app/map/DiligentMapBridgeTypes.h"

#include "core/Variables.h"
#include "input/MousePickGeometry.h"

#include <cmath>
#include <limits>

namespace openbus::app {

std::optional<DiligentMapSceneryMousePick>
pickDiligentMapSceneryMouseEvent(const DiligentMapSceneryUpdate& update, double cursorX,
                                 double cursorY, int viewportWidth, int viewportHeight,
                                 const openbus::rendering::Matrix4& view,
                                 const openbus::rendering::Matrix4& projection,
                                 const std::array<double, 3>& cameraWorldPosition) {
    if (viewportWidth <= 0 || viewportHeight <= 0) {
        return std::nullopt;
    }

    const double normalizedX = cursorX / static_cast<double>(viewportWidth) * 2.0 - 1.0;
    const double normalizedY = 1.0 - cursorY / static_cast<double>(viewportHeight) * 2.0;
    double closestDepth = std::numeric_limits<double>::max();
    std::optional<DiligentMapSceneryMousePick> closest;
    for (const DiligentMapSceneryPlacement& placement : update.placements) {
        if (placement.motionObjectId == 0 || placement.scriptRuntime == nullptr ||
            placement.configPath == nullptr) {
            continue;
        }
        const auto assetEntry =
            update.resolvedAssetsByPath.find(placement.configPathValue().lexically_normal());
        if (assetEntry == update.resolvedAssetsByPath.end() || assetEntry->second == nullptr) {
            continue;
        }
        const auto& position = placement.worldPosition;
        const double distance =
            std::hypot(position[0] - cameraWorldPosition[0], position[1] - cameraWorldPosition[1],
                       position[2] - cameraWorldPosition[2]);
        const std::size_t activeLod = assetEntry->second->selectLod(distance);
        const auto modelView = openbus::rendering::multiplyMatrix4(view, placement.worldTransform);
        const auto clipFromModel = openbus::rendering::multiplyMatrix4(projection, modelView);
        const auto project = [&](const openbus::rendering::ModelVertex& vertex) {
            const double localX = vertex.x;
            const double localY = vertex.y;
            const double localZ = vertex.z;
            openbus::input::ClipSpacePickVertex result;
            for (std::size_t row = 0; row < result.clip.size(); ++row) {
                result.clip[row] = clipFromModel[row] * localX + clipFromModel[row + 4] * localY +
                                   clipFromModel[row + 8] * localZ + clipFromModel[row + 12];
            }
            const double viewZ = modelView[2] * localX + modelView[6] * localY +
                                 modelView[10] * localZ + modelView[14];
            result.depth = -viewZ;
            return result;
        };
        for (const auto& batch : assetEntry->second->batches()) {
            const auto& source = batch.source.batch;
            if (source.mouseEvent.empty() || source.sceneryLodIndex != activeLod ||
                (!source.visibilityVariable.empty() &&
                 (placement.variables == nullptr ||
                  placement.variables->get(source.visibilityVariable) !=
                      static_cast<float>(source.visibilityValue)))) {
                continue;
            }
            const std::vector<openbus::rendering::ModelVertex>& vertices = batch.mousePickVertices;
            for (std::size_t index = 0; index + 2 < vertices.size(); index += 3) {
                std::array<openbus::input::ClipSpacePickVertex, 3> triangle;
                for (std::size_t vertexIndex = 0; vertexIndex < triangle.size(); ++vertexIndex) {
                    triangle[vertexIndex] = project(vertices[index + vertexIndex]);
                }
                const auto hitDepth = openbus::input::clippedTriangleHitDepth(
                    normalizedX, normalizedY, triangle, source.cullBackFaces);
                if (!hitDepth.has_value() || *hitDepth >= closestDepth) {
                    continue;
                }
                closestDepth = *hitDepth;
                closest = DiligentMapSceneryMousePick{placement.motionObjectId, source.mouseEvent,
                                                      *hitDepth};
            }
        }
    }
    return closest;
}

} // namespace openbus::app
