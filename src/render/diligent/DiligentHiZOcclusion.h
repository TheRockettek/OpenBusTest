#pragma once

#include "render/math/MatrixMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace openbus::rendering {

struct DiligentHiZLevel {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<float> reversedDepth;
};

struct DiligentHiZBounds {
    std::uint32_t left = 0;
    std::uint32_t top = 0;
    std::uint32_t right = 0;
    std::uint32_t bottom = 0;
    float nearestReversedDepth = 0.0F;
};

[[nodiscard]] inline std::optional<DiligentHiZBounds> projectDiligentHiZBounds(
    const Matrix4& modelView, const Matrix4& projection, const std::array<double, 3>& localCenter,
    double localRadius, std::uint32_t width, std::uint32_t height, double minimumNdcZ,
    double ndcYToTextureVScale = -0.5, double ndcZToDepthScale = 0.0) noexcept {
    if (width == 0 || height == 0 || !std::isfinite(localRadius) || localRadius <= 0.0 ||
        !std::isfinite(minimumNdcZ) || minimumNdcZ >= 1.0 || !std::isfinite(ndcYToTextureVScale) ||
        ndcYToTextureVScale == 0.0 || !std::isfinite(ndcZToDepthScale) || ndcZToDepthScale < 0.0 ||
        !std::all_of(
            modelView.begin(), modelView.end(),
            [](double value) { return std::isfinite(value); }) ||
        !std::all_of(
            projection.begin(), projection.end(),
            [](double value) { return std::isfinite(value); }) ||
        !std::all_of(
            localCenter.begin(), localCenter.end(),
            [](double value) { return std::isfinite(value); })) {
        return std::nullopt;
    }

    const std::array<double, 4> center =
        transformPoint(modelView, {localCenter[0], localCenter[1], localCenter[2], 1.0});
    const double transformScale =
        (std::max)({std::hypot(modelView[0], modelView[1], modelView[2]),
                    std::hypot(modelView[4], modelView[5], modelView[6]),
                    std::hypot(modelView[8], modelView[9], modelView[10])});
    const double viewRadius = localRadius * transformScale;
    if (!std::isfinite(transformScale) || !std::isfinite(viewRadius) ||
        !std::all_of(center.begin(), center.end(),
                     [](double value) { return std::isfinite(value); }) ||
        std::abs(center[3] - 1.0) > 1.0e-8) {
        return std::nullopt;
    }

    double minimumNdcX = (std::numeric_limits<double>::max)();
    double minimumNdcY = (std::numeric_limits<double>::max)();
    double maximumNdcX = std::numeric_limits<double>::lowest();
    double maximumNdcY = std::numeric_limits<double>::lowest();
    double nearestDepth = 0.0;
    for (int corner = 0; corner < 8; ++corner) {
        const std::array<double, 4> viewPoint = {
            center[0] + ((corner & 1) == 0 ? -viewRadius : viewRadius),
            center[1] + ((corner & 2) == 0 ? -viewRadius : viewRadius),
            center[2] + ((corner & 4) == 0 ? -viewRadius : viewRadius), 1.0};
        const std::array<double, 4> clip = transformPoint(projection, viewPoint);
        if (!std::all_of(clip.begin(), clip.end(),
                         [](double value) { return std::isfinite(value); }) ||
            clip[3] <= 1.0e-8) {
            return std::nullopt;
        }
        const double ndcX = clip[0] / clip[3];
        const double ndcY = clip[1] / clip[3];
        const double ndcZ = clip[2] / clip[3];
        if (!std::isfinite(ndcX) || !std::isfinite(ndcY) || !std::isfinite(ndcZ) || ndcX < -1.0 ||
            ndcX > 1.0 || ndcY < -1.0 || ndcY > 1.0 || ndcZ < minimumNdcZ || ndcZ > 1.0) {
            return std::nullopt;
        }
        minimumNdcX = (std::min)(minimumNdcX, ndcX);
        minimumNdcY = (std::min)(minimumNdcY, ndcY);
        maximumNdcX = (std::max)(maximumNdcX, ndcX);
        maximumNdcY = (std::max)(maximumNdcY, ndcY);
        const double depthScale =
            ndcZToDepthScale > 0.0 ? ndcZToDepthScale : 1.0 / (1.0 - minimumNdcZ);
        nearestDepth = (std::max)(nearestDepth, (ndcZ - minimumNdcZ) * depthScale);
    }

    const double leftPixels = (minimumNdcX * 0.5 + 0.5) * width;
    const double rightPixels = (maximumNdcX * 0.5 + 0.5) * width;
    const double firstV = 0.5 + minimumNdcY * ndcYToTextureVScale;
    const double secondV = 0.5 + maximumNdcY * ndcYToTextureVScale;
    const double topPixels = (std::min)(firstV, secondV) * height;
    const double bottomPixels = (std::max)(firstV, secondV) * height;
    if (!std::isfinite(leftPixels) || !std::isfinite(rightPixels) || !std::isfinite(topPixels) ||
        !std::isfinite(bottomPixels) || leftPixels < 0.0 || topPixels < 0.0 ||
        rightPixels > width || bottomPixels > height) {
        return std::nullopt;
    }

    DiligentHiZBounds bounds;
    bounds.left = static_cast<std::uint32_t>(std::floor(leftPixels));
    bounds.top = static_cast<std::uint32_t>(std::floor(topPixels));
    bounds.right = static_cast<std::uint32_t>(std::ceil(rightPixels));
    bounds.bottom = static_cast<std::uint32_t>(std::ceil(bottomPixels));
    if (bounds.right <= bounds.left) {
        bounds.right = bounds.left + 1U;
    }
    if (bounds.bottom <= bounds.top) {
        bounds.bottom = bounds.top + 1U;
    }
    if (bounds.right > width || bounds.bottom > height) {
        return std::nullopt;
    }
    bounds.nearestReversedDepth = static_cast<float>(nearestDepth);
    return bounds;
}

[[nodiscard]] inline std::vector<DiligentHiZLevel>
buildDiligentReversedZHiZ(std::span<const float> depth, std::uint32_t width, std::uint32_t height) {
    if (width == 0 || height == 0 || static_cast<std::uint64_t>(width) * height != depth.size()) {
        throw std::invalid_argument("Invalid Diligent Hi-Z depth dimensions");
    }

    DiligentHiZLevel base;
    base.width = width;
    base.height = height;
    base.reversedDepth.assign(depth.begin(), depth.end());
    for (const float value : base.reversedDepth) {
        if (!std::isfinite(value) || value < 0.0F || value > 1.0F) {
            throw std::invalid_argument("Invalid Diligent reversed-Z depth value");
        }
    }

    std::vector<DiligentHiZLevel> levels;
    levels.push_back(std::move(base));
    while (levels.back().width > 1 || levels.back().height > 1) {
        const DiligentHiZLevel& source = levels.back();
        DiligentHiZLevel destination;
        destination.width = (source.width + 1U) / 2U;
        destination.height = (source.height + 1U) / 2U;
        destination.reversedDepth.resize(static_cast<std::size_t>(destination.width) *
                                         destination.height);
        for (std::uint32_t y = 0; y < destination.height; ++y) {
            for (std::uint32_t x = 0; x < destination.width; ++x) {
                float farthestDepth = 1.0F;
                for (std::uint32_t dy = 0; dy < 2; ++dy) {
                    for (std::uint32_t dx = 0; dx < 2; ++dx) {
                        const std::uint32_t sourceX = 2U * x + dx;
                        const std::uint32_t sourceY = 2U * y + dy;
                        if (sourceX < source.width && sourceY < source.height) {
                            farthestDepth =
                                (std::min)(farthestDepth,
                                           source.reversedDepth[static_cast<std::size_t>(sourceY) *
                                                                    source.width +
                                                                sourceX]);
                        }
                    }
                }
                destination.reversedDepth[static_cast<std::size_t>(y) * destination.width + x] =
                    farthestDepth;
            }
        }
        levels.push_back(std::move(destination));
    }
    return levels;
}

[[nodiscard]] inline bool diligentHiZProvesOccluded(const DiligentHiZBounds& bounds,
                                                    std::span<const DiligentHiZLevel> levels,
                                                    float depthEpsilon = 1.0e-4F) noexcept {
    if (levels.empty() || !std::isfinite(bounds.nearestReversedDepth) ||
        bounds.nearestReversedDepth < 0.0F || bounds.nearestReversedDepth > 1.0F ||
        !std::isfinite(depthEpsilon) || depthEpsilon < 0.0F) {
        return false;
    }

    const DiligentHiZLevel& base = levels.front();
    if (base.width == 0 || base.height == 0 || bounds.left >= bounds.right ||
        bounds.top >= bounds.bottom || bounds.right > base.width || bounds.bottom > base.height) {
        return false;
    }

    std::uint64_t scale = 1;
    std::uint32_t expectedWidth = base.width;
    std::uint32_t expectedHeight = base.height;
    for (const DiligentHiZLevel& level : levels) {
        if (level.width != expectedWidth || level.height != expectedHeight ||
            level.reversedDepth.size() != static_cast<std::size_t>(level.width) * level.height) {
            return false;
        }
        const std::uint64_t left = bounds.left / scale;
        const std::uint64_t top = bounds.top / scale;
        const std::uint64_t right = (static_cast<std::uint64_t>(bounds.right) - 1U) / scale;
        const std::uint64_t bottom = (static_cast<std::uint64_t>(bounds.bottom) - 1U) / scale;
        if (right >= level.width || bottom >= level.height) {
            return false;
        }

        bool allCellsOcclude = true;
        for (std::uint64_t y = top; y <= bottom && allCellsOcclude; ++y) {
            for (std::uint64_t x = left; x <= right; ++x) {
                const float farthestOccluderDepth =
                    level.reversedDepth[static_cast<std::size_t>(y) * level.width +
                                        static_cast<std::size_t>(x)];
                if (!std::isfinite(farthestOccluderDepth) || farthestOccluderDepth < 0.0F ||
                    farthestOccluderDepth > 1.0F ||
                    farthestOccluderDepth <= bounds.nearestReversedDepth + depthEpsilon) {
                    allCellsOcclude = false;
                    break;
                }
            }
        }
        if (allCellsOcclude) {
            return true;
        }
        if (expectedWidth == 1 && expectedHeight == 1) {
            return false;
        }
        if (scale > (std::numeric_limits<std::uint64_t>::max)() / 2U) {
            break;
        }
        scale *= 2U;
        expectedWidth = (expectedWidth + 1U) / 2U;
        expectedHeight = (expectedHeight + 1U) / 2U;
    }
    return false;
}

} // namespace openbus::rendering
