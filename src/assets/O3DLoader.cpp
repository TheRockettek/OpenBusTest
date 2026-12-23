#include "assets/O3DLoader.h"

#include "core/PerfTrace.h"
#include "core/Utf8Text.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace openbus::rendering {
namespace {

static_assert(sizeof(float) == sizeof(std::uint32_t) && std::numeric_limits<float>::is_iec559,
              "O3D parsing requires IEEE-754 binary32 floats");

constexpr std::uint8_t VertexList = 0x17;
constexpr std::uint8_t TriangleList = 0x49;
constexpr std::uint8_t MaterialList = 0x26;
constexpr std::uint8_t BoneList = 0x54;
constexpr std::uint8_t Transform = 0x79;

class Reader {
  public:
    explicit Reader(std::vector<std::uint8_t> data) : data_(std::move(data)) {}

    std::size_t remaining() const {
        return data_.size() - offset_;
    }

    void requireRecords(std::size_t count, std::size_t minimumBytes) const {
        if (count > remaining() / minimumBytes) {
            throw std::runtime_error("O3D record count exceeds remaining file data");
        }
    }

    std::uint8_t u8() {
        ensure(1);
        return data_[offset_++];
    }

    std::uint16_t u16() {
        ensure(2);
        const std::uint16_t value = static_cast<std::uint16_t>(data_[offset_]) |
                                    (static_cast<std::uint16_t>(data_[offset_ + 1]) << 8);
        offset_ += 2;
        return value;
    }

    std::uint32_t u32() {
        ensure(4);
        const std::uint32_t value = static_cast<std::uint32_t>(data_[offset_]) |
                                    (static_cast<std::uint32_t>(data_[offset_ + 1]) << 8) |
                                    (static_cast<std::uint32_t>(data_[offset_ + 2]) << 16) |
                                    (static_cast<std::uint32_t>(data_[offset_ + 3]) << 24);
        offset_ += 4;
        return value;
    }

    float f32() {
        const std::uint32_t raw = u32();
        float value = 0.0f;
        std::memcpy(&value, &raw, sizeof(value));
        return value;
    }

    std::string string() {
        const std::uint8_t length = u8();
        ensure(length);
        const std::string value(reinterpret_cast<const char*>(data_.data() + offset_), length);
        offset_ += length;
        return value;
    }

  private:
    void ensure(std::size_t length) const {
        if (length > data_.size() - offset_) {
            throw std::runtime_error("Unexpected end of O3D file");
        }
    }

    std::vector<std::uint8_t> data_;
    std::size_t offset_ = 0;
};

std::uint32_t readCount(Reader& reader, bool longHeader) {
    return longHeader ? reader.u32() : static_cast<std::uint32_t>(reader.u16());
}

struct O3DVertexDecodeState {
    bool enabled = false;
    bool alternateSeed = false;
    std::uint32_t productId = 0;
    std::uint16_t productIdSalt = 0;
    std::uint16_t vertexCount = 0;
    std::uint8_t salt = 0;
};

O3DVertexDecodeState makeVertexDecodeState(std::uint8_t version, std::uint8_t options,
                                           std::uint32_t encryptionKey, std::uint32_t vertexCount) {
    O3DVertexDecodeState state;
    if (version <= 3 || encryptionKey == 0xFFFFFFFFu || encryptionKey == 0xFFFFu) {
        return state;
    }

    state.enabled = true;
    state.alternateSeed = (options & 0x2u) != 0;
    state.productId = encryptionKey;
    state.vertexCount = static_cast<std::uint16_t>(vertexCount % 65000u);
    state.productIdSalt = static_cast<std::uint16_t>(encryptionKey + version - 4u);
    state.productIdSalt = static_cast<std::uint16_t>(
        (static_cast<std::uint32_t>(state.productIdSalt) + (state.alternateSeed ? 381u : 0u)) %
        65000u);
    return state;
}

void mixVertexSalt(O3DVertexDecodeState& state) {
    const std::uint32_t mixed =
        (static_cast<std::uint32_t>(state.salt) * state.vertexCount +
         static_cast<std::uint32_t>(state.vertexCount) * state.productIdSalt) %
        8000u;
    state.productIdSalt = static_cast<std::uint16_t>(mixed);
    state.salt = static_cast<std::uint8_t>(mixed / 8000u);
}

void decodeVertex(O3DVertexDecodeState& state, float& x, float& y, float& z, float& normalX,
                  float& normalY, float& normalZ, float& u, float& v) {
    if (!state.enabled) {
        return;
    }

    if (state.productId == 0u) {
        state.productIdSalt = state.alternateSeed ? 304u : 0u;
    }
    mixVertexSalt(state);

    float integral = 0.0f;
    const float fractionalX = std::modf(x, &integral);
    const float fractionalY = std::modf(y, &integral);
    const float fractionalZ = std::modf(z, &integral);
    const float fractionalProduct = std::fabs(fractionalX * fractionalY * fractionalZ) * 600.0f;
    state.salt = static_cast<std::uint8_t>(static_cast<unsigned int>(fractionalProduct));

    if (state.productIdSalt >= 1000u) {
        if (state.productIdSalt < 3000u) {
            std::swap(x, z);
        } else if (state.productIdSalt > 7000u) {
            std::swap(y, z);
        }
    } else {
        std::swap(x, y);
    }

    if ((state.productIdSalt & 3u) == 0u) {
        normalX = -normalX;
    }
    if ((state.productIdSalt % 6u) == 0u) {
        normalY = -normalY;
    }
    if ((state.productIdSalt % 7u) == 0u) {
        normalZ = -normalZ;
    }
    if (state.productIdSalt >= 600u) {
        if (state.productIdSalt > 4500u) {
            std::swap(normalX, normalY);
        }
    } else {
        std::swap(normalY, normalZ);
    }

    if ((state.productIdSalt % 5u) == 0u) {
        const float offset = static_cast<float>(state.productIdSalt % 0x64u);
        u -= offset * offset / 10000.0f;
    }
    if ((state.productIdSalt % 3u) == 0u) {
        const float offset = static_cast<float>(state.productIdSalt % 0x32u);
        v -= offset * offset / 2500.0f;
    }
}

std::array<double, 16> convertTransform(const std::array<float, 16>& source) {
    std::array<double, 16> result = {};
    const auto sourceAxis = [](int axis) { return axis == 1 ? 2 : axis == 2 ? 1 : axis; };
    for (int column = 0; column < 3; ++column) {
        for (int row = 0; row < 3; ++row) {
            result[row + column * 4] = source[sourceAxis(row) + sourceAxis(column) * 4];
        }
    }
    result[3] = source[3];
    result[7] = source[7];
    result[11] = source[11];
    result[12] = source[12];
    result[13] = source[14];
    result[14] = source[13];
    result[15] = source[15];
    return result;
}

double determinant(const std::array<double, 16>& transform) {
    const double a = transform[0];
    const double b = transform[4];
    const double c = transform[8];
    const double d = transform[1];
    const double e = transform[5];
    const double f = transform[9];
    const double g = transform[2];
    const double h = transform[6];
    const double i = transform[10];
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
}

void calculateBounds(ParsedObj& result) {
    std::array<double, 3> minimum = {std::numeric_limits<double>::max(),
                                     std::numeric_limits<double>::max(),
                                     std::numeric_limits<double>::max()};
    std::array<double, 3> maximum = {std::numeric_limits<double>::lowest(),
                                     std::numeric_limits<double>::lowest(),
                                     std::numeric_limits<double>::lowest()};
    for (const ObjPosition& position : result.positions) {
        const std::array<double, 3> converted =
            convertO3DMapPositionToVehicleAxes(position.x, position.y, position.z);
        for (int axis = 0; axis < 3; ++axis) {
            minimum[axis] = std::min(minimum[axis], converted[axis]);
            maximum[axis] = std::max(maximum[axis], converted[axis]);
        }
    }
    for (int axis = 0; axis < 3; ++axis) {
        result.boundsCenter[axis] = (minimum[axis] + maximum[axis]) * 0.5;
        result.boundsSize[axis] = maximum[axis] - minimum[axis];
    }
    for (const ObjPosition& position : result.positions) {
        const std::array<double, 3> converted =
            convertO3DMapPositionToVehicleAxes(position.x, position.y, position.z);
        const double x = converted[0] - result.boundsCenter[0];
        const double y = converted[1] - result.boundsCenter[1];
        const double z = converted[2] - result.boundsCenter[2];
        result.boundsRadius = std::max(result.boundsRadius, std::sqrt(x * x + y * y + z * z));
    }
}

} // namespace

std::array<double, 3> convertO3DPositionToMapAxes(double x, double y, double z) {
    return {x, z, y};
}

std::array<double, 3> convertO3DMapPositionToVehicleAxes(double east, double north, double up) {
    return {north, -east, up};
}

std::shared_ptr<ParsedObj> O3DLoader::parse(const std::filesystem::path& path) {
    TraceScope trace("o3d", "parseO3D");
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return {};
    }
    std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(input)),
                                   std::istreambuf_iterator<char>());
    return parseBytes(std::move(data));
}

std::shared_ptr<ParsedObj> O3DLoader::parseBytes(std::vector<std::uint8_t> data) {
    return parseBytesImpl(std::move(data), nullptr);
}

std::shared_ptr<ParsedObj> O3DLoader::parseBytesForVehicleCache(std::vector<std::uint8_t> data,
                                                                std::string& diagnostic) {
    diagnostic.clear();
    return parseBytesImpl(std::move(data), &diagnostic);
}

std::shared_ptr<ParsedObj> O3DLoader::parseBytesImpl(std::vector<std::uint8_t> data,
                                                     std::string* cacheDiagnostic) {
    constexpr std::size_t cacheMaxVertices = 100'000;
    constexpr std::size_t cacheMaxTriangles = 100'000;
    constexpr std::size_t cacheMaxMaterials = 1'024;
    constexpr std::size_t cacheMaxBones = 4'096;
    constexpr std::size_t cacheMaxWeights = 250'000;
    if (cacheDiagnostic != nullptr && data.size() > vehicleCacheMaxSourceBytes) {
        *cacheDiagnostic = "source exceeds cache parsing byte limit";
        return {};
    }
    if (data.size() < 3) {
        return {};
    }

    try {
        Reader reader(std::move(data));
        if (reader.u8() != 0x84 || reader.u8() != 0x19) {
            return {};
        }
        const std::uint8_t version = reader.u8();
        const bool longHeader = version > 3;
        bool longTriangleIndices = false;
        O3DVertexDecodeState vertexDecodeState;
        if (longHeader) {
            const std::uint8_t options = reader.u8();
            const std::uint32_t encryptionKey = reader.u32();
            longTriangleIndices = (options & 0x1u) != 0;
            vertexDecodeState = makeVertexDecodeState(version, options, encryptionKey, 0);
        }

        auto result = std::make_shared<ParsedObj>();
        unsigned seenCacheSections = 0;
        std::size_t cacheWeights = 0;
        while (reader.remaining() > 0) {
            const std::uint8_t section = reader.u8();
            if (cacheDiagnostic != nullptr) {
                unsigned flag = 0;
                switch (section) {
                case VertexList:
                    flag = 1U;
                    break;
                case TriangleList:
                    flag = 2U;
                    break;
                case MaterialList:
                    flag = 4U;
                    break;
                case BoneList:
                    flag = 8U;
                    break;
                case Transform:
                    flag = 16U;
                    break;
                default:
                    break;
                }
                if ((seenCacheSections & flag) != 0) {
                    *cacheDiagnostic = "repeated O3D section exceeds cache parsing limits";
                    return {};
                }
                seenCacheSections |= flag;
            }
            switch (section) {
            case VertexList: {
                const std::uint32_t count = readCount(reader, longHeader);
                reader.requireRecords(count, 32);
                if (cacheDiagnostic != nullptr && count > cacheMaxVertices) {
                    *cacheDiagnostic = "vertex count exceeds cache parsing limit";
                    return {};
                }
                if (longHeader && vertexDecodeState.enabled) {
                    vertexDecodeState.vertexCount = static_cast<std::uint16_t>(count % 65000u);
                }
                result->positions.reserve(count);
                result->normals.reserve(count);
                result->texCoords.reserve(count);
                for (std::uint32_t index = 0; index < count; ++index) {
                    const std::uint32_t xBits = reader.u32();
                    const std::uint32_t yBits = reader.u32();
                    const std::uint32_t zBits = reader.u32();
                    constexpr std::uint32_t exponentMask = 0x7f800000U;
                    if (vertexDecodeState.enabled && ((xBits & exponentMask) == exponentMask ||
                                                      (yBits & exponentMask) == exponentMask ||
                                                      (zBits & exponentMask) == exponentMask)) {
                        if (cacheDiagnostic != nullptr) {
                            *cacheDiagnostic = "non-finite O3D position cannot be decoded";
                        }
                        return {};
                    }
                    float x = std::bit_cast<float>(xBits);
                    float y = std::bit_cast<float>(yBits);
                    float z = std::bit_cast<float>(zBits);
                    float normalX = reader.f32();
                    float normalY = reader.f32();
                    float normalZ = reader.f32();
                    float u = reader.f32();
                    float v = reader.f32();
                    decodeVertex(vertexDecodeState, x, y, z, normalX, normalY, normalZ, u, v);
                    const std::array<double, 3> mapPosition = convertO3DPositionToMapAxes(x, y, z);
                    result->positions.push_back({mapPosition[0], mapPosition[1], mapPosition[2]});
                    result->normals.push_back({normalX, normalZ, normalY});
                    result->texCoords.push_back({u, 1.0 - v});
                }
                break;
            }
            case TriangleList: {
                const std::uint32_t count = readCount(reader, longHeader);
                reader.requireRecords(count, longTriangleIndices ? 14 : 8);
                if (cacheDiagnostic != nullptr && count > cacheMaxTriangles) {
                    *cacheDiagnostic = "triangle count exceeds cache parsing limit";
                    return {};
                }
                result->triangles.reserve(count);
                for (std::uint32_t index = 0; index < count; ++index) {
                    const auto readIndex = [&] {
                        return longTriangleIndices ? reader.u32() : reader.u16();
                    };
                    const std::uint32_t first = readIndex();
                    const std::uint32_t second = readIndex();
                    const std::uint32_t third = readIndex();
                    const std::uint16_t material = reader.u16();
                    const int firstIndex = static_cast<int>(first + 1);
                    const int secondIndex = static_cast<int>(second + 1);
                    const int thirdIndex = static_cast<int>(third + 1);
                    ObjTriangle triangle;
                    triangle.indices = {{{firstIndex, firstIndex, firstIndex},
                                         {secondIndex, secondIndex, secondIndex},
                                         {thirdIndex, thirdIndex, thirdIndex}}};
                    triangle.material = "matl_" + std::to_string(material);
                    result->triangles.push_back(std::move(triangle));
                }
                break;
            }
            case MaterialList: {
                const std::uint16_t count = reader.u16();
                reader.requireRecords(count, 45);
                if (cacheDiagnostic != nullptr && count > cacheMaxMaterials) {
                    *cacheDiagnostic = "material count exceeds cache parsing limit";
                    return {};
                }
                for (std::uint16_t index = 0; index < count; ++index) {
                    ObjMaterial material;
                    material.materialIndex = index;
                    material.color = {reader.f32(), reader.f32(), reader.f32()};
                    material.alpha = reader.f32();
                    material.specular = {reader.f32(), reader.f32(), reader.f32()};
                    material.emission = {reader.f32(), reader.f32(), reader.f32()};
                    material.specularPower = reader.f32();
                    material.textureName = openbus::decodeUtf8OrWindows1252(reader.string());
                    result->materials.emplace("matl_" + std::to_string(index), std::move(material));
                }
                break;
            }
            case BoneList: {
                const std::uint16_t count = reader.u16();
                reader.requireRecords(count, 3);
                if (cacheDiagnostic != nullptr && count > cacheMaxBones) {
                    *cacheDiagnostic = "bone count exceeds cache parsing limit";
                    return {};
                }
                result->bones.reserve(result->bones.size() + count);
                for (std::uint16_t index = 0; index < count; ++index) {
                    ObjBone bone;
                    bone.name = reader.string();
                    const std::uint16_t weights = reader.u16();
                    reader.requireRecords(weights, longTriangleIndices ? 8 : 6);
                    if (cacheDiagnostic != nullptr) {
                        if (weights > cacheMaxWeights - cacheWeights) {
                            *cacheDiagnostic = "bone weights exceed cache parsing limit";
                            return {};
                        }
                        cacheWeights += weights;
                    }
                    bone.weights.reserve(weights);
                    for (std::uint16_t weight = 0; weight < weights; ++weight) {
                        const std::uint32_t sourceIndex =
                            longTriangleIndices ? reader.u32() : reader.u16();
                        const float value = reader.f32();
                        bone.weights.push_back({sourceIndex, value});
                    }
                    result->bones.push_back(std::move(bone));
                }
                break;
            }
            case Transform: {
                std::array<float, 16> transform = {};
                for (float& value : transform) {
                    value = reader.f32();
                }
                result->transform = convertTransform(transform);
                result->hasTransform = true;
                break;
            }
            default:
                return {};
            }
        }
        if (result->triangles.empty() || result->positions.empty()) {
            return {};
        }
        for (const ObjTriangle& triangle : result->triangles) {
            for (const ObjIndex& index : triangle.indices) {
                if (index.position <= 0 ||
                    static_cast<std::size_t>(index.position) > result->positions.size()) {
                    return {};
                }
            }
        }
        result->backFaceCulling = determinant(result->transform) < 0.0;
        calculateBounds(*result);
        return result;
    } catch (const std::exception&) {
        return {};
    }
}

} // namespace openbus::rendering