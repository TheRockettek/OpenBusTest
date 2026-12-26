#include "app/vehicle/VehiclePartLoading.h"
#include "app/vehicle/VehicleVisibility.h"
#include "app/vehicle/VehicleWheelAnimation.h"
#include "core/Variables.h"
#include "ProbeTempDirectory.h"
#include "render/BusModelLoader.h"
#include "render/math/MatrixMath.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

int main() {
    using openbus::app::vehicle::applyAnimationMeshOrigin;
    using openbus::app::vehicle::cameraEyeFromModelView;
    using openbus::app::vehicle::vehiclePartLoadPriority;
    using openbus::app::vehicle::vehicleReflectionMinimumViewportFraction;
    using openbus::app::vehicle::vehicleTextureDetailLodBias;

    const std::filesystem::path modelRoot =
        openbus::probe::makeProbeDirectory("OpenBusVehicleDetailFactorProbe");
    const std::filesystem::path configPath = modelRoot / "model.cfg";
    {
        std::ofstream config(configPath);
        config << "[detail_factor]\n2.5\n[tex_detail_factor]\n0.5\n[mesh]\nmissing.obj\n";
    }
    openbus::scripting::Vehicle modelVariables;
    const openbus::rendering::BusModelLoadResult model =
        openbus::rendering::loadVehicleModel(configPath, modelRoot, modelVariables);
    openbus::probe::removeProbeDirectory(modelRoot);
    if (model.detailFactor != 2.5 || model.textureDetailFactor != 0.5) {
        std::cerr << "Vehicle model detail factors were not propagated to its load result\n";
        return 1;
    }
    using openbus::app::vehicle::VehiclePartLoadPriority;
    using openbus::app::vehicle::wheelAnimationAxleIndex;
    using openbus::app::vehicle::wheelAnimationSteersAxle;

    const auto steeringAxle = wheelAnimationAxleIndex("axle_steering_0_l", "axle_steering_");
    const auto rotationAxle = wheelAnimationAxleIndex("wheel_rotation_2_r", "wheel_rotation_");
    if (!steeringAxle.has_value() || *steeringAxle != 0 ||
        !wheelAnimationSteersAxle("axle_steering_0_l", 0) ||
        !wheelAnimationSteersAxle("axle_steering_1_r", 1) ||
        wheelAnimationSteersAxle("axle_steering_0_l", 1) ||
        wheelAnimationSteersAxle("axle_steering_0", 0) || !rotationAxle.has_value() ||
        *rotationAxle != 2) {
        std::cerr << "Vehicle wheel animations did not identify their configured steering axles\n";
        return 1;
    }
    ModelAnimation trafficSteering;
    trafficSteering.type = "anim_rot";
    trafficSteering.originOperations.push_back(
        {ModelAnimationOriginType::RotationY, {90.0, 0.0, 0.0}});
    for (const double curvature : {-0.05, 0.05}) {
        const double left = openbus::app::vehicle::trafficWheelSteeringAngle(curvature, 5.0, 1.0);
        const double right = openbus::app::vehicle::trafficWheelSteeringAngle(curvature, 5.0, -1.0);
        const auto transform = openbus::rendering::modelAnimationTransform(
            trafficSteering, left * 180.0 / std::numbers::pi);
        const auto forward = openbus::rendering::transformPoint(transform, {1.0, 0.0, 0.0, 0.0});
        if (forward[1] * curvature >= 0.0 ||
            (curvature > 0.0 ? std::abs(right) <= std::abs(left)
                             : std::abs(left) <= std::abs(right))) {
            std::cerr << "Traffic wheels do not steer into the route curve\n";
            return 1;
        }
    }

    openbus::rendering::ParsedObj mesh;
    mesh.boundsCenter = {4.0, -2.0, 7.0};
    ModelAnimation boundsOriginAnimation;
    boundsOriginAnimation.originFromMesh = true;
    applyAnimationMeshOrigin(boundsOriginAnimation, mesh);
    if (!boundsOriginAnimation.hasMeshTransform ||
        boundsOriginAnimation.meshTransform[12] != mesh.boundsCenter[0] ||
        boundsOriginAnimation.meshTransform[13] != mesh.boundsCenter[1] ||
        boundsOriginAnimation.meshTransform[14] != mesh.boundsCenter[2]) {
        std::cerr << "origin_from_mesh did not use the parsed bounds center fallback\n";
        return 1;
    }

    mesh.hasTransform = true;
    mesh.transform[12] = 2.0;
    mesh.transform[13] = 5.0;
    mesh.transform[14] = 3.0;
    ModelAnimation transformOriginAnimation;
    transformOriginAnimation.originFromMesh = true;
    applyAnimationMeshOrigin(transformOriginAnimation, mesh);
    if (!transformOriginAnimation.hasMeshTransform ||
        transformOriginAnimation.meshTransform[12] != 5.0 ||
        transformOriginAnimation.meshTransform[13] != -2.0 ||
        transformOriginAnimation.meshTransform[14] != 3.0) {
        std::cerr << "origin_from_mesh did not preserve source transform metadata\n";
        return 1;
    }

    if (vehiclePartLoadPriority(true, -1, 2) != VehiclePartLoadPriority::Required) {
        std::cerr << "parts outside [LOD] sections must load for every selected LOD\n";
        return 1;
    }
    if (vehiclePartLoadPriority(true, 1, 1) != VehiclePartLoadPriority::Required ||
        vehiclePartLoadPriority(true, 2, -1) != VehiclePartLoadPriority::Required) {
        std::cerr << "selected-LOD parts must be required\n";
        return 1;
    }
    if (vehiclePartLoadPriority(true, 0, 1) != VehiclePartLoadPriority::Prefetch) {
        std::cerr << "other LODs of the current view must be prefetched so LOD switches never "
                     "draw an unloaded vehicle\n";
        return 1;
    }
    if (vehiclePartLoadPriority(false, 1, 1) != VehiclePartLoadPriority::Skip ||
        vehiclePartLoadPriority(false, -1, 1) != VehiclePartLoadPriority::Skip) {
        std::cerr << "parts for another viewpoint must not be loaded\n";
        return 1;
    }
    if (vehicleReflectionMinimumViewportFraction(0.2, 2.0) != 0.4 ||
        vehicleReflectionMinimumViewportFraction(0.2, 0.5) != 0.1 ||
        vehicleReflectionMinimumViewportFraction(0.2, 10.0) != 1.0 ||
        vehicleReflectionMinimumViewportFraction(0.0, 2.0) != 0.0) {
        std::cerr << "Vehicle detail factor did not scale reflection visibility thresholds\n";
        return 1;
    }
    if (vehicleTextureDetailLodBias(0.5) != -1.0F || vehicleTextureDetailLodBias(1.0) != 0.0F ||
        vehicleTextureDetailLodBias(2.0) != 1.0F) {
        std::cerr << "Vehicle texture-detail factor did not map to expected mip bias\n";
        return 1;
    }
    for (double invalidFactor : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
        bool rejected = false;
        try {
            static_cast<void>(vehicleTextureDetailLodBias(invalidFactor));
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        if (!rejected) {
            std::cerr << "Invalid vehicle texture-detail factor was accepted\n";
            return 1;
        }
    }

    // World-to-eye view rotated 90 degrees about Z, with the eye at (10, 20, 3).
    const openbus::rendering::Matrix4 view = {0.0, 1.0, 0.0, 0.0, -1.0, 0.0,   0.0,  0.0,
                                              0.0, 0.0, 1.0, 0.0, 20.0, -10.0, -3.0, 1.0};
    const auto eye = cameraEyeFromModelView(view);
    if (std::abs(eye[0] - 10.0) > 1.0e-9 || std::abs(eye[1] - 20.0) > 1.0e-9 ||
        std::abs(eye[2] - 3.0) > 1.0e-9) {
        std::cerr << "camera eye was not recovered from the view matrix\n";
        return 1;
    }
    return 0;
}
