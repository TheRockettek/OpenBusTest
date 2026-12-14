#include "config/ModelConfigLoader.h"
#include "core/Variables.h"
#include "osc/OscConverter.h"
#include "ProbeTempDirectory.h"
#include "scripting/ScriptRuntime.h"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

int main() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_vehicle_display_integration_probe");
    std::filesystem::create_directories(root);

    const std::filesystem::path modelPath = root / "model.cfg";
    std::ofstream model(modelPath);
    if (!model) {
        std::cerr << "could not create the model configuration fixture\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }
    for (int slot = 0; slot < 10; ++slot) {
        model << "[texttexture]\n"
              << (slot == 9 ? "destination" : "unused_" + std::to_string(slot)) << '\n'
              << "MissingFont\n32\n12\n0\n255\n255\n255\n";
    }
    model << "[mesh]\ndisplay.obj\n[matl]\ndisplay.bmp\n0\n[useTextTexture]\n9\n";
    model.close();
    if (model.fail()) {
        std::cerr << "could not write the model configuration fixture\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }

    const std::filesystem::path meshPath = root / "display.obj";
    std::ofstream mesh(meshPath);
    mesh << "# dynamic display fixture\n";
    mesh.close();
    if (mesh.fail()) {
        std::cerr << "could not write the display mesh fixture\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }

    Variables modelVariables(ScriptObjectKind::Vehicle);
    const ModelConfig modelConfiguration =
        loadModelConfig(modelPath, root, ModelConfigKind::Bus, modelVariables);
    if (modelConfiguration.diagnostics.hasErrors() ||
        modelConfiguration.textTextures.size() != 10 ||
        modelConfiguration.textTextures[9].slot != 9 ||
        modelConfiguration.textTextures[9].values.empty() ||
        modelConfiguration.textTextures[9].values[0] != "destination" ||
        modelConfiguration.parts.size() != 1 ||
        modelConfiguration.parts[0].materialStatesInOrder.empty() ||
        modelConfiguration.parts[0].materialStatesInOrder[0].textTextureIndex != 9) {
        std::cerr << "the configured display slot was not connected to its mesh material\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }

    const std::filesystem::path scriptPath = root / "display.osc";
    std::ofstream script(scriptPath);
    if (!script) {
        std::cerr << "could not create the display script fixture\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }
    script << "{init}\n"
              "\"A\" (S.$.destination)\n"
              "{end}\n"
              "{frame}\n"
              "\"B\" (S.$.destination)\n"
              "{end}\n";
    script.close();
    if (script.fail()) {
        std::cerr << "could not write the display script fixture\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }

    VehicleConfig vehicleConfiguration;
    vehicleConfiguration.sourcePath = root / "display.bus";
    vehicleConfiguration.scripts.push_back(scriptPath.filename().string());
    Variables variables(ScriptObjectKind::Vehicle);
    variables.declareString("destination");
    SimulationState simulation;
    ScriptRuntime runtime(vehicleConfiguration, variables, simulation);
    runtime.configureTextTextures(modelConfiguration.textTextures);
    runtime.initialize();

    ScriptRuntime::ScriptTextureSnapshot initial;
    if (!runtime.valid() || variables.getString("destination") != "A" ||
        !runtime.copyTextTexture(9, initial) || initial.width != 32 || initial.height != 12 ||
        initial.pixels.empty()) {
        std::cerr << "the configured display did not render its initialization script value\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }

    runtime.update(false);
    ScriptRuntime::ScriptTextureSnapshot updated;
    if (variables.getString("destination") != "B" ||
        !runtime.copyTextTexture(9, updated) || updated.revision <= initial.revision ||
        updated.pixels == initial.pixels) {
        std::cerr << "the configured display did not update from its frame script value\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }

    openbus::probe::removeProbeDirectory(root);
    return 0;
}
