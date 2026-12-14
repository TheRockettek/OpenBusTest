#include "MapModelPositioningValidation.h"

#include <cmath>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

namespace {

bool expect(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << message << '\n';
        return false;
    }
    return true;
}

} // namespace

int main() {
    bool passed = true;
    auto mesh = std::make_shared<openbus::rendering::ParsedObj>();
    mesh->positions = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.2}};

    openbus::map::MapSceneryPose pose;
    pose.x = 10.0;
    pose.y = 20.0;
    pose.z = 5.0;
    const auto clearance = openbus::tools::measureTerrainClearance(
        {mesh}, pose, [](double x, double y) -> std::optional<double> {
            if (x < 10.0 || y != 20.0) {
                return std::nullopt;
            }
            return 4.0;
        });
    passed &=
        expect(clearance.sampledVertices == 2, "Both finite vertices should have terrain samples");
    passed &= expect(std::abs(clearance.minimumMeters - 1.0) < 1e-9 &&
                         std::abs(clearance.maximumMeters - 1.2) < 1e-9,
                     "Terrain clearance should use translated model-space vertices");
    passed &= expect(openbus::tools::assessSurfacePosition(clearance, {}, 0.5, false) ==
                         openbus::tools::SurfacePositionStatus::PotentiallyFloating,
                     "Clearance above tolerance should be reported as potentially floating");
    passed &= expect(openbus::tools::assessSurfacePosition(clearance, {}, 0.5, true) ==
                         openbus::tools::SurfacePositionStatus::TerrainHoleIndeterminate,
                     "Terrain-hole directives should make terrain comparisons inconclusive");
    passed &= expect(openbus::tools::assessSurfacePosition(clearance, {}, 0.5, false, false) ==
                         openbus::tools::SurfacePositionStatus::NoVisualGeometry,
                     "Collision geometry must not be treated as proof of visual model placement");

    std::vector<openbus::map::MapSplineHeightSample> splineSamples(6, {10.0, 20.0, 5.0});
    const openbus::tools::SplineHeightIndex splineIndex(splineSamples);
    auto roadMesh = std::make_shared<openbus::rendering::ParsedObj>();
    roadMesh->positions = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0},
                           {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    const auto splineAlignment = splineIndex.measure({roadMesh}, pose, 12.0, 1.0);
    passed &=
        expect(splineAlignment.verticesAlignedWithSpline == 6 &&
                   openbus::tools::assessSurfacePosition(clearance, splineAlignment, 0.5, true) ==
                       openbus::tools::SurfacePositionStatus::SplineAligned,
               "Nearby authored spline elevations should disambiguate elevated road surfaces");
    const openbus::tools::TerrainClearance terrainAligned{
        .minimumMeters = -0.1, .maximumMeters = 0.2, .sampledVertices = 6};
    passed &= expect(
        openbus::tools::assessSurfacePosition(terrainAligned, splineAlignment, 0.5, false) ==
            openbus::tools::SurfacePositionStatus::Aligned,
        "Terrain alignment should remain the primary classification when both sources agree");
    const openbus::tools::SplineHeightIndex emptySplineIndex({});
    const auto unavailableSpline = emptySplineIndex.measure({mesh}, pose, 12.0, 1.0);
    passed &= expect(!unavailableSpline.minimumVerticalGapMeters &&
                         unavailableSpline.verticesNearSpline == 0,
                     "Missing nearby spline samples should remain explicitly unavailable");

    const auto missingTerrain = openbus::tools::measureTerrainClearance(
        {mesh}, pose, [](double, double) { return std::optional<double>{}; });
    passed &=
        expect(missingTerrain.sampledVertices == 0 && missingTerrain.missingTerrainSamples == 2 &&
                   openbus::tools::assessSurfacePosition(missingTerrain, {}, 0.5, false) ==
                       openbus::tools::SurfacePositionStatus::NoTerrainSamples,
               "Missing terrain must be counted and classified as inconclusive");

    openbus::tools::TerrainClearance below;
    below.minimumMeters = -2.0;
    below.maximumMeters = -0.75;
    below.sampledVertices = 4;
    passed &= expect(openbus::tools::assessSurfacePosition(below, {}, 0.5, false) ==
                         openbus::tools::SurfacePositionStatus::PotentiallyBuried,
                     "Clearance below negative tolerance should be reported as potentially buried");

    openbus::tools::TerrainClearance crossing;
    crossing.minimumMeters = -1.0;
    crossing.maximumMeters = 2.0;
    crossing.sampledVertices = 4;
    passed &= expect(openbus::tools::assessSurfacePosition(crossing, {}, 0.5, false) ==
                         openbus::tools::SurfacePositionStatus::TerrainReliefCrossing,
                     "Terrain crossing the mesh bounds should have its own classification");
    return passed ? 0 : 1;
}
