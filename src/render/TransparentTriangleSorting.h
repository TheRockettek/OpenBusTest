#pragma once

#include "render/math/MatrixMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace openbus::rendering {

struct TransparentTriangleDepth {
    std::size_t index = 0;
    double depth = 0.0;
};

inline std::array<double, 3> transparentTriangleDepthAxis(const Matrix4& modelView) {
    return {modelView[2], modelView[6], modelView[10]};
}

namespace detail {

inline void sortTransparentTriangleDepths(std::vector<TransparentTriangleDepth>& triangles) {
    std::sort(triangles.begin(), triangles.end(),
              [](const TransparentTriangleDepth& first, const TransparentTriangleDepth& second) {
                  const bool firstDepthIsNan = std::isnan(first.depth);
                  const bool secondDepthIsNan = std::isnan(second.depth);
                  if (firstDepthIsNan != secondDepthIsNan) {
                      return !firstDepthIsNan;
                  }
                  if (firstDepthIsNan) {
                      return first.index < second.index;
                  }
                  if (first.depth != second.depth) {
                      return first.depth > second.depth;
                  }
                  return first.index < second.index;
              });
}

} // namespace detail

inline std::vector<std::size_t>
transparentTriangleOrderFromCenters(const std::vector<std::array<double, 3>>& centers,
                                    const Matrix4& modelView) {
    const std::array<double, 3> depthAxis = transparentTriangleDepthAxis(modelView);
    std::vector<TransparentTriangleDepth> triangles;
    triangles.reserve(centers.size());
    for (std::size_t index = 0; index < centers.size(); ++index) {
        const auto& center = centers[index];
        const double depth =
            -(depthAxis[0] * center[0] + depthAxis[1] * center[1] + depthAxis[2] * center[2]);
        triangles.push_back({index, depth});
    }
    detail::sortTransparentTriangleDepths(triangles);
    std::vector<std::size_t> order;
    order.reserve(triangles.size());
    for (const TransparentTriangleDepth& triangle : triangles) {
        order.push_back(triangle.index * 3);
    }
    return order;
}

template <typename VertexContainer>
void transparentTriangleOrder(const VertexContainer& vertices, const Matrix4& modelView,
                              std::vector<TransparentTriangleDepth>& triangles,
                              std::vector<std::size_t>& order) {
    order.clear();
    triangles.clear();
    if (vertices.size() < 6 || vertices.size() % 3 != 0) {
        return;
    }
    const std::array<double, 3> depthAxis = transparentTriangleDepthAxis(modelView);
    triangles.reserve(vertices.size() / 3);
    for (std::size_t index = 0; index < vertices.size(); index += 3) {
        const auto& first = vertices[index];
        const auto& second = vertices[index + 1];
        const auto& third = vertices[index + 2];
        const double centerX = (static_cast<double>(first.x) + second.x + third.x) / 3.0;
        const double centerY = (static_cast<double>(first.y) + second.y + third.y) / 3.0;
        const double centerZ = (static_cast<double>(first.z) + second.z + third.z) / 3.0;
        const double depth =
            -(depthAxis[0] * centerX + depthAxis[1] * centerY + depthAxis[2] * centerZ);
        triangles.push_back({index, depth});
    }
    detail::sortTransparentTriangleDepths(triangles);
    order.reserve(triangles.size());
    for (const TransparentTriangleDepth& triangle : triangles) {
        order.push_back(triangle.index);
    }
}

template <typename VertexContainer>
std::vector<std::size_t> transparentTriangleOrder(const VertexContainer& vertices,
                                                  const Matrix4& modelView) {
    std::vector<TransparentTriangleDepth> triangles;
    std::vector<std::size_t> order;
    transparentTriangleOrder(vertices, modelView, triangles, order);
    return order;
}

} // namespace openbus::rendering
