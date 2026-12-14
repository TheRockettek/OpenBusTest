#include "MapModelPositioningValidation.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace openbus::tools {
namespace {

constexpr double SPLINE_SAMPLE_CELL_SIZE_METERS = 10.0;

std::uint64_t splineCellKey(int x, int y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32U) |
           static_cast<std::uint32_t>(y);
}

} // namespace

TerrainClearance
measureTerrainClearance(const std::vector<std::shared_ptr<openbus::rendering::ParsedObj>>& meshes,
                        const openbus::map::MapSceneryPose& pose,
                        const std::function<std::optional<double>(double, double)>& sampleTerrain) {
    TerrainClearance result;
    result.minimumMeters = std::numeric_limits<double>::max();
    result.maximumMeters = std::numeric_limits<double>::lowest();

    for (const auto& mesh : meshes) {
        if (!mesh) {
            continue;
        }
        for (const openbus::rendering::ObjPosition& vertex : mesh->positions) {
            if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) || !std::isfinite(vertex.z)) {
                ++result.invalidVertices;
                continue;
            }
            const auto offset =
                openbus::map::transformMapSceneryVector(pose, {vertex.x, vertex.y, vertex.z});
            const double worldX = pose.x + offset[0];
            const double worldY = pose.y + offset[1];
            const double worldZ = pose.z + offset[2];
            if (!std::isfinite(worldX) || !std::isfinite(worldY) || !std::isfinite(worldZ)) {
                ++result.invalidVertices;
                continue;
            }
            const std::optional<double> terrainHeight = sampleTerrain(worldX, worldY);
            if (!terrainHeight || !std::isfinite(*terrainHeight)) {
                ++result.missingTerrainSamples;
                continue;
            }
            const double clearance = worldZ - *terrainHeight;
            result.minimumMeters = std::min(result.minimumMeters, clearance);
            result.maximumMeters = std::max(result.maximumMeters, clearance);
            ++result.sampledVertices;
        }
    }
    if (result.sampledVertices == 0) {
        result.minimumMeters = 0.0;
        result.maximumMeters = 0.0;
    }
    return result;
}

SplineHeightIndex::SplineHeightIndex(
    const std::vector<openbus::map::MapSplineHeightSample>& samples) {
    for (const openbus::map::MapSplineHeightSample& sample : samples) {
        if (!std::isfinite(sample.x) || !std::isfinite(sample.y) || !std::isfinite(sample.z)) {
            continue;
        }
        const int cellX = static_cast<int>(std::floor(sample.x / SPLINE_SAMPLE_CELL_SIZE_METERS));
        const int cellY = static_cast<int>(std::floor(sample.y / SPLINE_SAMPLE_CELL_SIZE_METERS));
        samplesByCell_[splineCellKey(cellX, cellY)].push_back(sample);
    }
}

SplineAlignment SplineHeightIndex::measure(
    const std::vector<std::shared_ptr<openbus::rendering::ParsedObj>>& meshes,
    const openbus::map::MapSceneryPose& pose, double maximumHorizontalDistanceMeters,
    double verticalToleranceMeters) const {
    SplineAlignment result;
    if (!std::isfinite(maximumHorizontalDistanceMeters) || maximumHorizontalDistanceMeters < 0.0 ||
        !std::isfinite(verticalToleranceMeters) || verticalToleranceMeters < 0.0) {
        return result;
    }

    const int cellRadius = static_cast<int>(
        std::ceil(maximumHorizontalDistanceMeters / SPLINE_SAMPLE_CELL_SIZE_METERS));
    const double maximumDistanceSquared =
        maximumHorizontalDistanceMeters * maximumHorizontalDistanceMeters;
    for (const auto& mesh : meshes) {
        if (!mesh) {
            continue;
        }
        for (const openbus::rendering::ObjPosition& vertex : mesh->positions) {
            if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) || !std::isfinite(vertex.z)) {
                continue;
            }
            const auto offset =
                openbus::map::transformMapSceneryVector(pose, {vertex.x, vertex.y, vertex.z});
            const double worldX = pose.x + offset[0];
            const double worldY = pose.y + offset[1];
            const double worldZ = pose.z + offset[2];
            if (!std::isfinite(worldX) || !std::isfinite(worldY) || !std::isfinite(worldZ)) {
                continue;
            }
            const int cellX = static_cast<int>(std::floor(worldX / SPLINE_SAMPLE_CELL_SIZE_METERS));
            const int cellY = static_cast<int>(std::floor(worldY / SPLINE_SAMPLE_CELL_SIZE_METERS));
            double bestVerticalGap = std::numeric_limits<double>::max();
            for (int offsetY = -cellRadius; offsetY <= cellRadius; ++offsetY) {
                for (int offsetX = -cellRadius; offsetX <= cellRadius; ++offsetX) {
                    const auto cell =
                        samplesByCell_.find(splineCellKey(cellX + offsetX, cellY + offsetY));
                    if (cell == samplesByCell_.end()) {
                        continue;
                    }
                    for (const openbus::map::MapSplineHeightSample& sample : cell->second) {
                        const double dx = worldX - sample.x;
                        const double dy = worldY - sample.y;
                        if (dx * dx + dy * dy > maximumDistanceSquared) {
                            continue;
                        }
                        bestVerticalGap = std::min(bestVerticalGap, std::abs(worldZ - sample.z));
                    }
                }
            }
            if (bestVerticalGap == std::numeric_limits<double>::max()) {
                continue;
            }
            ++result.verticesNearSpline;
            if (!result.minimumVerticalGapMeters ||
                bestVerticalGap < *result.minimumVerticalGapMeters) {
                result.minimumVerticalGapMeters = bestVerticalGap;
            }
            if (bestVerticalGap <= verticalToleranceMeters) {
                ++result.verticesAlignedWithSpline;
            }
        }
    }
    return result;
}

SurfacePositionStatus assessSurfacePosition(const TerrainClearance& clearance,
                                            const SplineAlignment& splineAlignment,
                                            double toleranceMeters,
                                            bool terrainHoleDirectivePresent,
                                            bool visualGeometryAvailable) noexcept {
    if (!visualGeometryAvailable) {
        return SurfacePositionStatus::NoVisualGeometry;
    }
    const bool splineAligned =
        splineAlignment.verticesNearSpline >= 5 &&
        splineAlignment.verticesAlignedWithSpline >=
            std::max<std::size_t>(3, splineAlignment.verticesNearSpline / 20);
    if (clearance.sampledVertices == 0 || !std::isfinite(toleranceMeters) ||
        toleranceMeters < 0.0) {
        if (splineAligned) {
            return SurfacePositionStatus::SplineAligned;
        }
        return terrainHoleDirectivePresent ? SurfacePositionStatus::TerrainHoleIndeterminate
                                           : SurfacePositionStatus::NoTerrainSamples;
    }
    if (terrainHoleDirectivePresent) {
        if (splineAligned) {
            return SurfacePositionStatus::SplineAligned;
        }
        return SurfacePositionStatus::TerrainHoleIndeterminate;
    }
    if (clearance.minimumMeters >= -toleranceMeters && clearance.maximumMeters <= toleranceMeters) {
        return SurfacePositionStatus::Aligned;
    }
    if (splineAligned) {
        return SurfacePositionStatus::SplineAligned;
    }
    if (clearance.minimumMeters > toleranceMeters) {
        return SurfacePositionStatus::PotentiallyFloating;
    }
    if (clearance.maximumMeters < -toleranceMeters) {
        return SurfacePositionStatus::PotentiallyBuried;
    }
    if (clearance.minimumMeters < -toleranceMeters && clearance.maximumMeters > toleranceMeters) {
        return SurfacePositionStatus::TerrainReliefCrossing;
    }
    return SurfacePositionStatus::Aligned;
}

const char* surfacePositionStatusName(SurfacePositionStatus status) noexcept {
    switch (status) {
    case SurfacePositionStatus::Aligned:
        return "ALIGNED";
    case SurfacePositionStatus::SplineAligned:
        return "SPLINE_ALIGNED";
    case SurfacePositionStatus::PotentiallyFloating:
        return "POTENTIALLY_FLOATING";
    case SurfacePositionStatus::PotentiallyBuried:
        return "POTENTIALLY_BURIED";
    case SurfacePositionStatus::TerrainReliefCrossing:
        return "TERRAIN_RELIEF_CROSSING";
    case SurfacePositionStatus::TerrainHoleIndeterminate:
        return "INDETERMINATE_TERRAIN_HOLE";
    case SurfacePositionStatus::NoVisualGeometry:
        return "INDETERMINATE_NO_VISUAL_GEOMETRY";
    case SurfacePositionStatus::NoTerrainSamples:
        return "INDETERMINATE_NO_TERRAIN";
    }
    return "UNKNOWN";
}

} // namespace openbus::tools
