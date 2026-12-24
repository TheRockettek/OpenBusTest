#include "assets/ObjLoader.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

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

void checkBundleSnapshots(const std::filesystem::path& root,
                          const std::filesystem::path& objectPath) {
    using openbus::rendering::ObjLoader;
    const auto bundlePath = root / "snapshot.bundle";
    require(ObjLoader::writeBundle(bundlePath, root, {objectPath}),
            "Could not write bundle snapshot fixture");
    const auto original = ObjLoader::parse(bundlePath, "vehicle.obj");
    require(original && original->positions.size() == 4, "Could not prime bundle cache");
    std::ifstream originalInput(bundlePath, std::ios::binary);
    auto originalBytes = std::vector<std::uint8_t>(std::istreambuf_iterator<char>(originalInput),
                                                   std::istreambuf_iterator<char>());
    std::string diagnostic;
    const auto originalSnapshot =
        ObjLoader::parseBundleSnapshotForVehicleCache(originalBytes, "vehicle.obj", diagnostic);
    require(originalSnapshot && originalSnapshot->triangles.size() == original->triangles.size() &&
                originalSnapshot->materials.contains("matl_7"),
            "Valid material bundle snapshot did not parse");

    writeText(objectPath, "v 0 0 0\nv 7 0 0\nv 0 1 0\nf 1 2 3\n");
    require(ObjLoader::writeBundle(bundlePath, root, {objectPath}),
            "Could not replace bundle snapshot fixture");
    std::ifstream input(bundlePath, std::ios::binary);
    const std::vector<std::uint8_t> bytes{std::istreambuf_iterator<char>(input),
                                          std::istreambuf_iterator<char>()};
    require(input.eof() || input.good(), "Could not read bundle snapshot fixture");
    const auto snapshot =
        ObjLoader::parseBundleSnapshotForVehicleCache(bytes, "vehicle.obj", diagnostic);
    require(snapshot && diagnostic.empty() && snapshot->positions.size() == 3 &&
                near(snapshot->positions[1].x, 7.0) && snapshot->triangles.size() == 1,
            "Bundle snapshot did not bypass stale path cache");
    require(ObjLoader::parse(bundlePath, "vehicle.obj")->positions.size() == 4,
            "Fixture did not preserve the path cache distinction");
    require(!ObjLoader::parseBundleSnapshotForVehicleCache(bytes, "Vehicle.obj", diagnostic) &&
                !diagnostic.empty(),
            "Bundle entry lookup was not case-sensitive");
    require(!ObjLoader::parseBundleSnapshotForVehicleCache(std::span(bytes).first(bytes.size() - 1),
                                                           "vehicle.obj", diagnostic) &&
                !diagnostic.empty(),
            "Truncated bundle snapshot was accepted");

    auto boundedBytes = bytes;
    boundedBytes.resize(8U * 1024 * 1024);
    require(ObjLoader::parseBundleSnapshotForVehicleCache(boundedBytes, "vehicle.obj",
                                                          diagnostic) != nullptr,
            "Bundle at source-size limit was rejected");
    boundedBytes.push_back(0);
    require(
        !ObjLoader::parseBundleSnapshotForVehicleCache(boundedBytes, "vehicle.obj", diagnostic) &&
            !diagnostic.empty(),
        "Bundle above source-size limit was accepted");

    auto invalidCount = bytes;
    const std::size_t objectOffset = 8 + 4 + 4 + std::string("vehicle.obj").size() + 4;
    require(invalidCount.size() >= objectOffset + 4, "Bundle fixture was unexpectedly short");
    std::fill_n(invalidCount.begin() + objectOffset, 4, 0xff);
    require(
        !ObjLoader::parseBundleSnapshotForVehicleCache(invalidCount, "vehicle.obj", diagnostic) &&
            !diagnostic.empty(),
        "Oversized bundle collection was accepted");

    auto invalidPosition = bytes;
    const std::array<std::uint8_t, 8> nonFinite = {0, 0, 0, 0, 0, 0, 0xf8, 0x7f};
    std::copy(nonFinite.begin(), nonFinite.end(), invalidPosition.begin() + objectOffset + 4);
    require(!ObjLoader::parseBundleSnapshotForVehicleCache(invalidPosition, "vehicle.obj",
                                                           diagnostic) &&
                !diagnostic.empty(),
            "Non-finite snapshot position was accepted");
    const double tooLarge = 1.0e100;
    std::memcpy(invalidPosition.data() + objectOffset + 4, &tooLarge, sizeof(double));
    require(!ObjLoader::parseBundleSnapshotForVehicleCache(invalidPosition, "vehicle.obj",
                                                           diagnostic) &&
                !diagnostic.empty(),
            "Snapshot position outside float range was accepted");

    auto invalidIndex = bytes;
    const std::size_t firstIndex = objectOffset + 4 + 3 * 3 * sizeof(double) + 4 + 4 + 4;
    require(invalidIndex.size() >= firstIndex + 4, "Bundle index fixture was unexpectedly short");
    std::fill_n(invalidIndex.begin() + firstIndex, 4, 0xff);
    require(
        !ObjLoader::parseBundleSnapshotForVehicleCache(invalidIndex, "vehicle.obj", diagnostic) &&
            !diagnostic.empty(),
        "Invalid snapshot triangle index was accepted");

    auto invalidBounds = bytes;
    const double negativeRadius = -1.0;
    std::memcpy(invalidBounds.data() + invalidBounds.size() - sizeof(double), &negativeRadius,
                sizeof(double));
    require(
        !ObjLoader::parseBundleSnapshotForVehicleCache(invalidBounds, "vehicle.obj", diagnostic) &&
            !diagnostic.empty(),
        "Negative snapshot bounds radius was accepted");

    const std::string materialName = "matl_7";
    const auto material = std::find_end(originalBytes.begin(), originalBytes.end(),
                                        materialName.begin(), materialName.end());
    require(material != originalBytes.end(), "Bundle material fixture was not found");
    const std::size_t pathLength = static_cast<std::size_t>(material - originalBytes.begin()) +
                                   materialName.size() + sizeof(int);
    require(originalBytes.size() >= pathLength + 4 &&
                std::all_of(originalBytes.begin() + pathLength,
                            originalBytes.begin() + pathLength + 4,
                            [](std::uint8_t byte) { return byte == 0; }),
            "Bundle path fixture was not empty");
    std::string excessivePath;
    for (int i = 0; i < 257; ++i) {
        excessivePath += "a/";
    }
    auto invalidTextureName = originalBytes;
    const std::string textureName = "body_diffuse.png";
    const auto texture = std::search(invalidTextureName.begin(), invalidTextureName.end(),
                                     textureName.begin(), textureName.end());
    require(texture != invalidTextureName.end(), "Bundle texture name fixture was not found");
    const auto textureOffset = static_cast<std::size_t>(texture - invalidTextureName.begin());
    invalidTextureName.insert(invalidTextureName.begin() + textureOffset, excessivePath.begin(),
                              excessivePath.end());
    const auto writeU32 = [](std::vector<std::uint8_t>& target, std::size_t offset,
                             std::uint32_t value) {
        for (unsigned shift = 0; shift < 32; shift += 8) {
            target[offset + shift / 8] = static_cast<std::uint8_t>(value >> shift);
        }
    };
    const auto readU32 = [](const std::vector<std::uint8_t>& target, std::size_t offset) {
        std::uint32_t result = 0;
        for (unsigned shift = 0; shift < 32; shift += 8) {
            result |= static_cast<std::uint32_t>(target[offset + shift / 8]) << shift;
        }
        return result;
    };
    const std::size_t payloadLength = objectOffset - 4;
    auto grouped = bytes;
    const std::size_t firstTriangleEnd = firstIndex + 9 * sizeof(int) + 4;
    std::vector<std::uint8_t> additionalGroups;
    const auto appendGroup = [&](int index) {
        additionalGroups.insert(additionalGroups.end(), bytes.begin() + firstIndex,
                                bytes.begin() + firstIndex + 9 * sizeof(int));
        const auto groupName = "material_" + std::to_string(index);
        const auto offset = additionalGroups.size();
        additionalGroups.resize(offset + 4);
        writeU32(additionalGroups, offset, static_cast<std::uint32_t>(groupName.size()));
        additionalGroups.insert(additionalGroups.end(), groupName.begin(), groupName.end());
    };
    for (int i = 1; i < 2048; ++i) {
        appendGroup(i);
    }
    grouped.insert(grouped.begin() + firstTriangleEnd, additionalGroups.begin(),
                   additionalGroups.end());
    writeU32(grouped, firstIndex - 4, 2048);
    writeU32(grouped, payloadLength,
             readU32(grouped, payloadLength) + static_cast<std::uint32_t>(additionalGroups.size()));
    require(ObjLoader::parseBundleSnapshotForVehicleCache(grouped, "vehicle.obj", diagnostic) !=
                nullptr,
            "Bundle at material-group limit was rejected");
    additionalGroups.clear();
    appendGroup(2048);
    grouped.insert(grouped.begin() + firstTriangleEnd, additionalGroups.begin(),
                   additionalGroups.end());
    writeU32(grouped, firstIndex - 4, 2049);
    writeU32(grouped, payloadLength,
             readU32(grouped, payloadLength) + static_cast<std::uint32_t>(additionalGroups.size()));
    require(!ObjLoader::parseBundleSnapshotForVehicleCache(grouped, "vehicle.obj", diagnostic) &&
                !diagnostic.empty(),
            "Bundle above material-group limit was accepted");

    writeU32(invalidTextureName, payloadLength,
             readU32(invalidTextureName, payloadLength) +
                 static_cast<std::uint32_t>(excessivePath.size()));
    writeU32(invalidTextureName, textureOffset - 4,
             static_cast<std::uint32_t>(textureName.size() + excessivePath.size()));
    require(!ObjLoader::parseBundleSnapshotForVehicleCache(invalidTextureName, "vehicle.obj",
                                                           diagnostic) &&
                !diagnostic.empty(),
            "Bundle texture name with excessive components was accepted");

    auto repeatedTexture = originalBytes;
    std::size_t cursor = objectOffset;
    for (const std::size_t componentSize :
         {3 * sizeof(double), 3 * sizeof(double), 2 * sizeof(double)}) {
        const auto count = readU32(repeatedTexture, cursor);
        cursor += 4 + count * componentSize;
    }
    const std::size_t triangleCountOffset = cursor;
    const auto triangleCount = readU32(repeatedTexture, cursor);
    cursor += 4;
    const std::size_t firstTriangle = cursor;
    std::size_t firstRepeatedTriangleEnd = 0;
    for (std::uint32_t i = 0; i < triangleCount; ++i) {
        cursor += 9 * sizeof(int);
        const auto materialLength = readU32(repeatedTexture, cursor);
        cursor += 4 + materialLength;
        if (i == 0) {
            firstRepeatedTriangleEnd = cursor;
        }
    }
    require(triangleCount == 4 && firstRepeatedTriangleEnd > firstTriangle,
            "Bundle triangle fixture was unexpected");
    const std::vector<std::uint8_t> triangle(repeatedTexture.begin() + firstTriangle,
                                             repeatedTexture.begin() + firstRepeatedTriangleEnd);
    std::vector<std::uint8_t> extraTriangles;
    for (std::size_t i = triangleCount; i < 1024; ++i) {
        extraTriangles.insert(extraTriangles.end(), triangle.begin(), triangle.end());
    }
    repeatedTexture.insert(repeatedTexture.begin() + cursor, extraTriangles.begin(),
                           extraTriangles.end());
    writeU32(repeatedTexture, triangleCountOffset, 1024);
    writeU32(repeatedTexture, payloadLength,
             readU32(repeatedTexture, payloadLength) +
                 static_cast<std::uint32_t>(extraTriangles.size()));
    const auto originalName = std::search(repeatedTexture.begin(), repeatedTexture.end(),
                                          textureName.begin(), textureName.end());
    require(originalName != repeatedTexture.end(), "Bundle repeated texture fixture was not found");
    const auto nameOffset = static_cast<std::size_t>(originalName - repeatedTexture.begin());
    constexpr std::size_t longNameSize = 64U * 1024;
    repeatedTexture.erase(repeatedTexture.begin() + nameOffset,
                          repeatedTexture.begin() + nameOffset + textureName.size());
    repeatedTexture.insert(repeatedTexture.begin() + nameOffset, longNameSize, 'x');
    writeU32(repeatedTexture, nameOffset - 4, longNameSize);
    writeU32(repeatedTexture, payloadLength,
             readU32(repeatedTexture, payloadLength) +
                 static_cast<std::uint32_t>(longNameSize - textureName.size()));
    require(ObjLoader::parseBundleSnapshotForVehicleCache(repeatedTexture, "vehicle.obj",
                                                          diagnostic) != nullptr,
            "Bundle at repeated texture work limit was rejected");
    repeatedTexture.insert(repeatedTexture.begin() + cursor, triangle.begin(), triangle.end());
    writeU32(repeatedTexture, triangleCountOffset, 1025);
    writeU32(repeatedTexture, payloadLength,
             readU32(repeatedTexture, payloadLength) + static_cast<std::uint32_t>(triangle.size()));
    require(!ObjLoader::parseBundleSnapshotForVehicleCache(repeatedTexture, "vehicle.obj",
                                                           diagnostic) &&
                !diagnostic.empty(),
            "Bundle above repeated texture work limit was accepted");

    originalBytes.insert(originalBytes.begin() + pathLength + 4, excessivePath.begin(),
                         excessivePath.end());
    writeU32(originalBytes, payloadLength,
             readU32(originalBytes, payloadLength) +
                 static_cast<std::uint32_t>(excessivePath.size()));
    writeU32(originalBytes, pathLength, static_cast<std::uint32_t>(excessivePath.size()));
    require(
        !ObjLoader::parseBundleSnapshotForVehicleCache(originalBytes, "vehicle.obj", diagnostic) &&
            !diagnostic.empty(),
        "Bundle texture path with excessive components was accepted");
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
        checkBundleSnapshots(root, objectPath);
        checkEmptyAndMissingInputs(root);
    } catch (const std::exception& error) {
        std::cerr << "OBJ loader probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
