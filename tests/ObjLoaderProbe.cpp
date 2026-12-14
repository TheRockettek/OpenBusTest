#include "assets/ObjLoader.h"
#include "ProbeTempDirectory.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void writeText(const std::filesystem::path& path, const std::string& contents) {
    std::ofstream output(path, std::ios::binary);
    output << contents;
    require(static_cast<bool>(output), "Failed to write OBJ fixture");
}

bool near(double actual, double expected) {
    return std::abs(actual - expected) < 1.0e-9;
}

void checkTextObj(const std::filesystem::path& root,
                  const std::filesystem::path& objectPath) {
    writeText(root / "materials.mtl",
              "newmtl matl_7\n"
              "map_Kd body_diffuse.png\n"
              "Kd 0.1 0.2 0.3\n"
              "Ks 0.4 0.5 0.6\n"
              "Ke 0.01 0.02 0.03\n"
              "Ns 32\n"
              "d 0.8\n");
    writeText(objectPath,
              "# openbus_transform 1 0 0 0 0 1 0 0 0 0 1 0 4 5 6 1\n"
              "mtllib materials.mtl\n"
              "v 0 0 0\n"
              "v 2 0 0\n"
              "v 2 3 0\n"
              "v 0 3 0\n"
              "vt 0 0\n"
              "vt 1 0\n"
              "vt 1 1\n"
              "vt 0 1\n"
              "vn 0 1 0\n"
              "usemtl matl_7\n"
              "f 1/1/1 2/2/1 3/3/1 4/4/1\n"
              "f -4//-1 -3//-1 -2//-1 -1//-1\n");

    const auto parsed = openbus::rendering::ObjLoader::parse(objectPath);
    require(parsed != nullptr, "A valid text OBJ did not parse");
    require(parsed->positions.size() == 4 && parsed->texCoords.size() == 4 &&
                parsed->normals.size() == 1,
            "OBJ position, texture-coordinate, or normal records were lost");
    require(parsed->triangles.size() == 4, "Quad faces were not triangulated");
    require(parsed->triangles[0].indices[0].position == 1 &&
                parsed->triangles[0].indices[1].position == 2 &&
                parsed->triangles[0].indices[2].position == 3 &&
                parsed->triangles[1].indices[0].position == 1 &&
                parsed->triangles[1].indices[1].position == 3 &&
                parsed->triangles[1].indices[2].position == 4,
            "Positive-index quad triangulation changed vertex order");
    require(parsed->triangles[0].indices[0].texCoord == 1 &&
                parsed->triangles[0].indices[0].normal == 1,
            "OBJ texture-coordinate or normal indexes were not retained");
    require(parsed->triangles[2].indices[0].position == 1 &&
                parsed->triangles[2].indices[1].position == 2 &&
                parsed->triangles[2].indices[2].position == 3 &&
                parsed->triangles[2].indices[0].texCoord == 0 &&
                parsed->triangles[2].indices[0].normal == 1,
            "Negative relative indexes or omitted texture indexes were not resolved");
    require(parsed->triangles[0].material == "matl_7",
            "The active OBJ material was not assigned to its face");

    const auto material = parsed->materials.find("matl_7");
    require(material != parsed->materials.end(), "Referenced MTL material was not loaded");
    require(material->second.materialIndex == 7 &&
                material->second.textureName == "body_diffuse.png" &&
                near(material->second.color[0], 0.1) &&
                near(material->second.color[1], 0.2) &&
                near(material->second.color[2], 0.3) &&
                near(material->second.specular[1], 0.5) &&
                near(material->second.emission[2], 0.03) &&
                near(material->second.specularPower, 32.0) &&
                near(material->second.alpha, 0.8),
            "Supported MTL material properties were not retained");

    require(parsed->hasTransform && near(parsed->transform[13], 6.0) &&
                near(parsed->transform[14], 5.0),
            "The authored OpenBus transform translation was not axis-converted");
    require(near(parsed->boundsCenter[0], 0.0) && near(parsed->boundsCenter[1], -1.0) &&
                near(parsed->boundsCenter[2], 1.5) && near(parsed->boundsSize[0], 0.0) &&
                near(parsed->boundsSize[1], 2.0) && near(parsed->boundsSize[2], 3.0) &&
                near(parsed->boundsRadius, std::sqrt(3.25)),
            "Converted OBJ bounds changed");
}

void checkBundleRoundTrip(const std::filesystem::path& root,
                          const std::filesystem::path& objectPath) {
    const auto bundlePath = root / "objects.bundle";
    require(openbus::rendering::ObjLoader::writeBundle(bundlePath, root, {objectPath}),
            "A bundle containing a valid OBJ was not written");
    const auto parsed = openbus::rendering::ObjLoader::parse(bundlePath, "vehicle.obj");
    require(parsed != nullptr && parsed->triangles.size() == 4 &&
                parsed->materials.contains("matl_7") && parsed->hasTransform,
            "The bundled OBJ did not preserve parsed geometry and metadata");
    require(!openbus::rendering::ObjLoader::writeBundle(root / "empty.bundle", root, {}),
            "Writing a bundle with no usable objects should fail");
}

void checkEmptyAndMissingInputs(const std::filesystem::path& root) {
    const auto emptyPath = root / "empty.obj";
    writeText(emptyPath, "v 0 0 0\nv 1 0 0\nv 0 1 0\n");
    require(!openbus::rendering::ObjLoader::parse(emptyPath),
            "An OBJ without faces should not produce a parsed model");
    require(!openbus::rendering::ObjLoader::parse(root / "missing.obj"),
            "A missing OBJ should return no parsed model");
}

} // namespace

int main() {
    const auto root = openbus::probe::makeProbeDirectory("openbus_obj_loader_probe", false);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() { openbus::probe::removeProbeDirectory(path); }
    } cleanup{root};

    try {
        const auto objectPath = root / "Vehicle.obj";
        checkTextObj(root, objectPath);
        checkBundleRoundTrip(root, objectPath);
        checkEmptyAndMissingInputs(root);
    } catch (const std::exception& error) {
        std::cerr << "OBJ loader probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
