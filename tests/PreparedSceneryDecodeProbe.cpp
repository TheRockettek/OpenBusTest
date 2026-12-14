#include "ProbeTempDirectory.h"
#include "render/map/PreparedMapScenery.h"

#include <algorithm>
#include <cmath>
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
        ~Cleanup() {
            openbus::probe::removeProbeDirectory(path);
        }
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
        static_cast<void>(openbus::rendering::prepareSceneryAsset(configPath, root, textureImages));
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
        ~Cleanup() {
            openbus::probe::removeProbeDirectory(path);
        }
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
        ~Cleanup() {
            openbus::probe::removeProbeDirectory(path);
        }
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

void checkEnhancedLightEffectPreparation() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus-scenery-light-effect", false);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() {
            openbus::probe::removeProbeDirectory(path);
        }
    } cleanup{root};

    const std::filesystem::path configPath = root / "signal.sco";
    const std::filesystem::path meshPath = root / "signal.x";
    const std::filesystem::path textureDirectory = root / "texture" / "Texture";
    std::filesystem::create_directories(textureDirectory);
    {
        std::ofstream config(configPath, std::ios::binary);
        config << "[trafficlight]\n"
                  "[mesh]\nsignal.x\n"
                  "[light_enh_2]\n"
                  "0\n-0.11\n0.274\n"
                  "0\n1\n0\n"
                  "0\n0\n1\n"
                  "0\n0\n"
                  "255\n0\n0\n"
                  "0.25\n20\n50\n"
                  "red\n1\n0.1\n0\n0\n0.1\n";
        require(static_cast<bool>(config), "Failed to write signal scenery configuration");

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
                "  }\n"
                "}\n";
        require(static_cast<bool>(mesh), "Failed to write signal scenery mesh");

        std::ofstream texture(textureDirectory / "light.bmp", std::ios::binary);
        texture << "texture path fixture";
        require(static_cast<bool>(texture), "Failed to write light texture fixture");
    }

    SharedMapTextureImages textureImages;
    const PreparedSceneryAsset prepared =
        openbus::rendering::prepareSceneryAsset(configPath, root, textureImages, false);
    require(prepared.modelConfiguration.enhancedLights.size() == 1 &&
                prepared.modelConfiguration.enhancedLights.front().controller == "red",
            "Scenery [light_enh_2] controller was not parsed");
    const auto effect =
        std::find_if(prepared.batches.begin(), prepared.batches.end(),
                     [](const auto& batch) { return batch.batch.alphaScaleVariable == "red"; });
    require(effect != prepared.batches.end(),
            "Controller-driven scenery light effect was not prepared");
    require(effect->batch.alphaMode == 2 && effect->batch.noZwrite &&
                effect->batch.material.textureAlphaOnly &&
                effect->batch.color == std::array<double, 3>{1.0, 0.0, 0.0},
            "Scenery light effect lost its blend, mask, or color settings");

    const auto effectMesh = prepared.meshes.find(effect->meshKey);
    require(effectMesh != prepared.meshes.end(), "Scenery light effect geometry was not retained");
    const auto effectVertices = effectMesh->second.verticesByMaterial.find(0);
    require(effectVertices != effectMesh->second.verticesByMaterial.end() &&
                effectVertices->second.size() == 24U * 3U,
            "Directional scenery light effect did not produce a disk mesh");
    const openbus::rendering::ModelVertex& center = effectVertices->second.front();
    require(std::abs(center.x + 0.01F) < 1.0e-5F && std::abs(center.y) < 1.0e-5F &&
                std::abs(center.z - 0.274F) < 1.0e-5F,
            "Scenery light position or forward offset was transformed incorrectly");
    require(effect->textureName == "generated scenery light effect" &&
                effect->texturePath ==
                    root / "__openbus_generated__" / "scenery-light-effect-radial.png",
            "Default scenery light effect did not use the generated radial texture");
    const std::string generatedTextureKey =
        openbus::pathToUtf8(effect->texturePath.lexically_normal());
    const auto generatedTexture = prepared.decodedTextures.find(generatedTextureKey);
    require(generatedTexture != prepared.decodedTextures.end() &&
                generatedTexture->second->width == 64 && generatedTexture->second->height == 64,
            "Generated radial light texture was not retained for GPU upload");
}

} // namespace

int main() {
    try {
        checkPathOnlyPreparation();
        checkMetadataOnlyPreparation();
        checkMouseEventPreparation();
        checkEnhancedLightEffectPreparation();
        std::cout << "Prepared scenery decode and mouse-event metadata checks passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Prepared scenery decode probe failed: " << error.what() << '\n';
        return 1;
    }
}
