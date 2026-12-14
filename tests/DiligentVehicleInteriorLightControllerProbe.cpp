#include "app/vehicle/DiligentVehicleSourceBridge.h"
#include "core/Variables.h"
#include "ProbeTempDirectory.h"
#include "scripting/ScriptRuntime.h"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

bool close(float left, float right) {
    return std::abs(left - right) <= 0.001F;
}

} // namespace

int main() {
    constexpr char controllerName[] = "lights_beleuchtung_oberdeck";
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_vehicle_interior_light_probe");
    std::filesystem::create_directories(root);
    const std::filesystem::path scriptPath = root / "lights.osc";
    std::ofstream script(scriptPath);
    if (!script) {
        std::cerr << "could not create the light-controller script fixture\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }
    script << "{init}\n"
              "(L.L.light_switch) (S.L.lights_beleuchtung_oberdeck)\n"
              "{end}\n"
              "{frame}\n"
              "(L.L.light_switch) (S.L.lights_beleuchtung_oberdeck)\n"
              "{end}\n";
    script.close();
    if (script.fail()) {
        std::cerr << "could not write the light-controller script fixture\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }

    Vehicle::Batch batch;
    batch.interiorLightIndexes = {0, -1, -1, -1};

    const std::vector<ModelInteriorLight> lights = {
        {controllerName, 4.0, {255.0, 128.0, 64.0}, {-0.35, 4.5, 2.4}}};
    const std::vector<Vehicle::InteriorLightController> controllers = {{false, 0.0}};
    openbus::rendering::DiligentMaterialState material;
    const openbus::rendering::Matrix4 vehicleRootModelView = identityMatrix();
    bool passed = true;
    {
        Variables variables(ScriptObjectKind::Vehicle);
        VehicleConfig configuration;
        configuration.sourcePath = root / "vehicle.bus";
        configuration.scripts.push_back(scriptPath.filename().string());
        configuration.floatVariables = {"light_switch", controllerName};
        SimulationState simulation;
        ScriptRuntime runtime(configuration, variables, simulation);
        variables.set("light_switch", 0.0);
        runtime.initialize();
        if (!runtime.valid() || variables.get(controllerName) != 0.0) {
            std::cerr << "the light script did not initialize its controller\n";
            passed = false;
        }

        if (passed) {
            openbus::app::vehicle::populateDiligentVehicleInteriorLights(
                material, batch, lights, controllers, variables, vehicleRootModelView);
            if (material.useInteriorLights || material.interiorLightCount != 0) {
                std::cerr << "an inactive interior-light controller produced draw lighting\n";
                passed = false;
            }
        }

        if (passed) {
            variables.set("light_switch", 0.25);
            runtime.update(false);
            openbus::app::vehicle::populateDiligentVehicleInteriorLights(
                material, batch, lights, controllers, variables, vehicleRootModelView);
            if (variables.get(controllerName) != 0.25 || !material.useInteriorLights ||
                material.interiorLightCount != 1 ||
                !close(material.interiorLightStrengths[0], 1.0F) ||
                !close(material.interiorLightColors[0][0], 1.0F) ||
                !close(material.interiorLightColors[0][1], 128.0F / 255.0F) ||
                !close(material.interiorLightColors[0][2], 64.0F / 255.0F) ||
                !close(material.interiorLightPositionsView[0][0], 4.5F) ||
                !close(material.interiorLightPositionsView[0][1], 0.35F) ||
                !close(material.interiorLightPositionsView[0][2], 2.4F)) {
                std::cerr << "the live controller value did not reach the vehicle draw material\n";
                passed = false;
            }
        }

        if (passed) {
            variables.set("light_switch", 0.0);
            runtime.update(false);
            openbus::app::vehicle::populateDiligentVehicleInteriorLights(
                material, batch, lights, controllers, variables, vehicleRootModelView);
            if (variables.get(controllerName) != 0.0 || material.useInteriorLights ||
                material.interiorLightCount != 0 ||
                !close(material.interiorLightStrengths[0], 0.0F)) {
                std::cerr << "resetting the interior-light controller left stale draw lighting\n";
                passed = false;
            }
        }
    }

    openbus::probe::removeProbeDirectory(root);
    return passed ? 0 : 1;
}
