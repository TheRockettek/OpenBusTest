#include "core/AssetPath.h"

#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Expected the map sky texture fixture root\n";
        return 2;
    }
    try {
        const std::filesystem::path fixtureRoot = argv[1];
        const std::filesystem::path mapRoot = fixtureRoot / "map";
        const std::filesystem::path omsiRoot = fixtureRoot / "omsi";
        require(openbus::assets::findMapEnvironmentTexture(mapRoot, omsiRoot, "sky\\day.tga") ==
                    mapRoot / "environment" / "sky" / "day.bmp",
                "map environment sky assets should resolve first with texture extension fallback");
        require(openbus::assets::findMapEnvironmentTexture(mapRoot, omsiRoot, "shared.bmp") ==
                    omsiRoot / "Texture" / "shared.bmp",
                "map sky assets should fall back to the OMSI texture directory");
        require(openbus::assets::findMapEnvironmentTexture(mapRoot, omsiRoot, "missing.bmp")
                        .empty(),
                "missing map sky assets should remain unresolved");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
