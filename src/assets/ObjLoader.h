#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace openbus::rendering {

struct ObjPosition {
    double x;
    double y;
    double z;
};

using ObjNormal = ObjPosition;

struct ObjTexCoord {
    double u;
    double v;
};

using ObjColor = std::array<double, 4>;

struct ObjIndex {
    int position = 0;
    int texCoord = 0;
    int normal = 0;
};

struct ObjTriangle {
    std::array<ObjIndex, 3> indices;
    std::string material;
};

struct ObjMaterial {
    int materialIndex = -1;
    std::filesystem::path texturePath;
    std::string textureName;
    std::array<double, 3> color = {1.0, 1.0, 1.0};
    std::array<double, 3> specular = {};
    std::array<double, 3> emission = {};
    double specularPower = 8.0;
    double alpha = 1.0;
};

struct ObjBoneWeight {
    // Some authored records use indices outside the decoded vertex array.
    std::uint32_t sourceIndex = 0;
    float weight = 0.0F;
};

struct ObjBone {
    std::string name;
    std::vector<ObjBoneWeight> weights;
};

struct ParsedObj {
    std::vector<ObjPosition> positions;
    std::vector<ObjNormal> normals;
    std::vector<ObjTexCoord> texCoords;
    std::vector<ObjColor> vertexColors;
    std::vector<ObjTriangle> triangles;
    std::unordered_map<std::string, ObjMaterial> materials;
    std::vector<ObjBone> bones;
    std::array<double, 16> transform = {1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                                        0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    bool hasTransform = false;
    bool backFaceCulling = false;
    std::array<double, 3> boundsCenter = {};
    std::array<double, 3> boundsSize = {};
    double boundsRadius = 0.0;
};

class ObjLoader {
  public:
    static std::shared_ptr<ParsedObj> parse(const std::filesystem::path& path,
                                            const std::string& bundleEntry = {});
    // Experimental cache groundwork: reads only the supplied bundle snapshot,
    // bypassing the path-keyed process cache. The input and estimated decoded
    // data are limited, but total allocations are not hard-bounded. This does
    // not verify lookup dependencies or the bundle format's native ABI identity.
    static std::shared_ptr<ParsedObj>
    parseBundleSnapshotForVehicleCache(std::span<const std::uint8_t> bytes,
                                       std::string_view bundleEntry, std::string& diagnostic);
    static bool writeBundle(const std::filesystem::path& output, const std::filesystem::path& root,
                            const std::vector<std::filesystem::path>& objects);
};

} // namespace openbus::rendering
