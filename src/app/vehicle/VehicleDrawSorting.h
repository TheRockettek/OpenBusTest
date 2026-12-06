#pragma once

#include "render/TransparentTriangleSorting.h"

#include <algorithm>
#include <vector>

namespace openbus::app::vehicle {

using openbus::rendering::TransparentTriangleDepth;
using openbus::rendering::transparentTriangleDepthAxis;
using openbus::rendering::transparentTriangleOrder;

template <typename TransparentBatch>
void sortTransparentBatches(std::vector<TransparentBatch>& batches) {
    std::stable_sort(batches.begin(), batches.end(),
                     [](const TransparentBatch& first, const TransparentBatch& second) {
                         if (first.depth != second.depth) {
                             return first.depth > second.depth;
                         }
                         if (first.renderType != second.renderType) {
                             return first.renderType < second.renderType;
                         }
                         return false;
                     });
}

} // namespace openbus::app::vehicle
