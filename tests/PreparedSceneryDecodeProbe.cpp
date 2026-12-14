#include "ProbeTempDirectory.h"
#include "render/map/PreparedMapScenery.h"

#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

using openbus::rendering::PreparedSceneryAsset;
using openbus::rendering::SharedMapTextureImages;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void checkPathOnlyPreparation() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus-path-only-scenery", false);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() { openbus::probe::removeProbeDirectory(path); }
    } cleanup{root};

    const std::filesystem::path configPath = root / "tree.sco";
    const std::filesystem::path texturePath = root / "tree.tga";
    {
        std::ofstream config(configPath, std::ios::binary);
        config << "[tree]\ntree.tga\n10\n10\n1\n1\n";
        require(static_cast<bool>(config), "Failed to write tree scenery configuration");
        std::ofstream texture(texturePath, std::ios::binary);
        texture << "not a valid image";
        require(static_cast<bool>(texture), "Failed to write texture fixture");
        std::ofstream textureConfig(texturePath.string() + ".cfg", std::ios::binary);
        textureConfig << "[NightMapMode]\n3\n";
        require(static_cast<bool>(textureConfig), "Failed to write texture surface CFG");
    }

    SharedMapTextureImages textureImages;
    PreparedSceneryAsset prepared =
        openbus::rendering::prepareSceneryAsset(configPath, root, textureImages, false);
    require(prepared.treeBatches.size() == 1 && prepared.decodedTextures.empty(),
            "Path-only preparation did not retain tree geometry without decoding images");
    require(prepared.treeBatches[0].batch.nightMapMode == 3,
            "Path-only preparation did not apply the texture night-map schedule");
    const auto resolved = prepared.resolvedTexturePaths.find("tree.tga");
    require(resolved != prepared.resolvedTexturePaths.end() && resolved->second == texturePath,
            "Path-only preparation did not retain the resolved texture path");
    require(textureImages.stats().decodeAttempts == 0,
            "Path-only preparation unexpectedly invoked the image decoder");

    bool decodeFailureReported = false;
    try {
        static_cast<void>(
            openbus::rendering::prepareSceneryAsset(configPath, root, textureImages));
    } catch (const std::runtime_error&) {
        decodeFailureReported = true;
    }
    require(decodeFailureReported && textureImages.stats().decodeAttempts == 1,
            "Normal preparation did not preserve image decode error reporting");
}

void checkMetadataOnlyPreparation() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus-metadata-only-scenery", false);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() { openbus::probe::removeProbeDirectory(path); }
    } cleanup{root};

    const std::filesystem::path configPath = root / "metadata.sco";
    {
        std::ofstream config(configPath, std::ios::binary);
        config << "[busstop]\n[mesh]\nmissing.o3d\n";
        require(static_cast<bool>(config), "Failed to write metadata-only scenery fixture");
    }

    SharedMapTextureImages textureImages;
    PreparedSceneryAsset prepared =
        openbus::rendering::prepareSceneryAsset(configPath, root, textureImages, false, false);
    require(prepared.hasModelConfiguration && !prepared.modelConfiguration.parts.empty(),
            "Metadata-only preparation did not retain model runtime configuration");
    require(prepared.meshes.empty() && prepared.batches.empty() && prepared.treeBatches.empty() &&
                prepared.resolvedTexturePaths.empty() && textureImages.stats().decodeAttempts == 0,
            "Metadata-only preparation performed render-asset work");
    require(prepared.objectConfiguration.busStop,
            "Metadata-only preparation did not retain scenery-object behavior");
}

void checkMouseEventPreparation() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus-scenery-mouse-event", false);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() { openbus::probe::removeProbeDirectory(path); }
    } cleanup{root};

    const std::filesystem::path configPath = root / "interactive.sco";
    const std::filesystem::path modelPath = root / "model.cfg";
    const std::filesystem::path meshPath = root / "panel.x";
    {
        std::ofstream config(configPath, std::ios::binary);
        config << "[model]\nmodel.cfg\n";
        require(static_cast<bool>(config), "Failed to write interactive scenery configuration");

        std::ofstream model(modelPath, std::ios::binary);
        model << "[mesh]\npanel.x\n[mouseevent]\nCabinButton\n";
        require(static_cast<bool>(model), "Failed to write interactive model configuration");

        std::ofstream mesh(meshPath, std::ios::binary);
        mesh << "xof 0303txt 0032\n"
                "Frame Root {\n"
                "  Mesh {\n"
                "    3;\n"
                "    0.0; 0.0; 0.0;,\n"
                "    1.0; 0.0; 0.0;,\n"
                "    0.0; 1.0; 0.0;;\n"
                "    1;\n"
                "    3; 0, 1, 2;;\n"
                "    MeshMaterialList {\n"
                "      1;\n"
                "      1;\n"
                "      0;\n"
                "      Material Panel {\n"
                "        1.0; 1.0; 1.0; 1.0;;\n"
                "        8.0;\n"
                "        0.0; 0.0; 0.0;;\n"
                "        0.0; 0.0; 0.0;;\n"
                "      }\n"
                "    }\n"
                "  }\n"
                "}\n";
        require(static_cast<bool>(mesh), "Failed to write interactive scenery mesh");
    }

    SharedMapTextureImages textureImages;
    const PreparedSceneryAsset prepared =
        openbus::rendering::prepareSceneryAsset(configPath, root, textureImages);
    require(prepared.batches.size() == 1 &&
                prepared.batches.front().batch.mouseEvent == "cabinbutton",
            "Scenery mouse-event metadata did not reach its prepared material batch");
}

} // namespace

int main() {
    try {
        checkPathOnlyPreparation();
        checkMetadataOnlyPreparation();
        checkMouseEventPreparation();
        std::cout << "Prepared scenery decode and mouse-event metadata checks passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Prepared scenery decode probe failed: " << error.what() << '\n';
        return 1;
    }
}
