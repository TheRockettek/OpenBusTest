#pragma once

#include "assets/ObjLoader.h"
#include "map/collision/MapCollisionBuilder.h"
#include "map/geometry/MapSceneryPlacement.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace openbus::tools {

struct TerrainClearance {
    double minimumMeters = 0.0;
    double maximumMeters = 0.0;
    std::size_t sampledVertices = 0;
    std::size_t missingTerrainSamples = 0;
    std::size_t invalidVertices = 0;
};

struct SplineAlignment {
    std::optional<double> minimumVerticalGapMeters;
    std::size_t verticesNearSpline = 0;
    std::size_t verticesAlignedWithSpline = 0;
};

class SplineHeightIndex {
  public:
    explicit SplineHeightIndex(const std::vector<openbus::map::MapSplineHeightSample>& samples);

    SplineAlignment
    measure(const std::vector<std::shared_ptr<openbus::rendering::ParsedObj>>& meshes,
            const openbus::map::MapSceneryPose& pose, double maximumHorizontalDistanceMeters,
            double verticalToleranceMeters) const;

  private:
    std::unordered_map<std::uint64_t, std::vector<openbus::map::MapSplineHeightSample>>
        samplesByCell_;
};

enum class SurfacePositionStatus {
    Aligned,
    SplineAligned,
    PotentiallyFloating,
    PotentiallyBuried,
    TerrainReliefCrossing,
    TerrainHoleIndeterminate,
    NoVisualGeometry,
    NoTerrainSamples,
};

TerrainClearance
measureTerrainClearance(const std::vector<std::shared_ptr<openbus::rendering::ParsedObj>>& meshes,
                        const openbus::map::MapSceneryPose& pose,
                        const std::function<std::optional<double>(double, double)>& sampleTerrain);

SurfacePositionStatus assessSurfacePosition(const TerrainClearance& clearance,
                                            const SplineAlignment& splineAlignment,
                                            double toleranceMeters,
                                            bool terrainHoleDirectivePresent,
                                            bool visualGeometryAvailable = true) noexcept;

const char* surfacePositionStatusName(SurfacePositionStatus status) noexcept;

} // namespace openbus::tools
