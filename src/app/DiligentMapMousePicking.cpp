#include "app/DiligentMapBridge.h"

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
        const auto project = [&](const openbus::rendering::ModelVertex& vertex, double& x,
                                 double& y, double& depth) {
            const double localX = vertex.x;
            const double localY = vertex.y;
            const double localZ = vertex.z;
            const double clipW = clipFromModel[3] * localX + clipFromModel[7] * localY +
                                 clipFromModel[11] * localZ + clipFromModel[15];
            if (!std::isfinite(clipW) || clipW <= 1.0e-8) {
                return false;
            }
            const double clipX = clipFromModel[0] * localX + clipFromModel[4] * localY +
                                 clipFromModel[8] * localZ + clipFromModel[12];
            const double clipY = clipFromModel[1] * localX + clipFromModel[5] * localY +
                                 clipFromModel[9] * localZ + clipFromModel[13];
            const double viewZ = modelView[2] * localX + modelView[6] * localY +
                                 modelView[10] * localZ + modelView[14];
            x = clipX / clipW;
            y = clipY / clipW;
            depth = -viewZ;
            return std::isfinite(x) && std::isfinite(y) && std::isfinite(depth);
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
                std::array<openbus::input::ScreenSpacePickVertex, 3> triangle;
                bool projected = true;
                for (std::size_t vertexIndex = 0; vertexIndex < triangle.size(); ++vertexIndex) {
                    projected = project(vertices[index + vertexIndex], triangle[vertexIndex].x,
                                        triangle[vertexIndex].y, triangle[vertexIndex].depth) &&
                                projected;
                }
                if (!projected) {
                    continue;
                }
                const auto hitDepth = openbus::input::screenSpaceTriangleHitDepth(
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
