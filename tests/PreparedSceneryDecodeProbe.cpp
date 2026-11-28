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

} // namespace

int main() {
    try {
        checkPathOnlyPreparation();
        checkMetadataOnlyPreparation();
        std::cout << "Path-only scenery preparation resolved texture paths without decoding\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Prepared scenery decode probe failed: " << error.what() << '\n';
        return 1;
    }
}
