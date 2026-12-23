#include "assets/VehicleGeometryCache.h"

#include "assets/ObjLoader.h"
#include "core/PersistentArtifactCache.h"

#include <array>
#include <bit>
#include <cfenv>
#include <cmath>
#include <limits>
#include <string_view>

#if (defined(__i386__) || defined(__x86_64__) || defined(_M_IX86) || defined(_M_X64)) &&           \
    (defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 1))
#include <xmmintrin.h>
#define OPENBUS_GEOMETRY_HAS_MXCSR 1
#endif

namespace openbus::rendering {
namespace {

static_assert(sizeof(double) == 8 && sizeof(float) == 4 && sizeof(int) == 4);
static_assert(std::numeric_limits<double>::is_iec559 && std::numeric_limits<float>::is_iec559);

void append(std::vector<std::byte>& bytes, std::uint64_t value, unsigned count) {
    for (unsigned i = 0; i != count; ++i) {
        bytes.push_back(static_cast<std::byte>((value >> (i * 8)) & 0xff));
    }
}

std::uint64_t readInteger(std::span<const std::byte> bytes, std::size_t offset, unsigned count) {
    std::uint64_t value = 0;
    for (unsigned i = 0; i != count; ++i) {
        value |= std::uint64_t{std::to_integer<unsigned char>(bytes[offset + i])} << (8 * i);
    }
    return value;
}

bool addSize(std::size_t& total, std::size_t count, std::size_t width) {
    const auto maximum = openbus::core::PersistentArtifactCache::maxKeyBytes;
    if (count > (maximum - total) / width) {
        return false;
    }
    total += count * width;
    return true;
}

std::array<float, 13> fields(const ModelVertex& v) {
    return {v.x, v.y, v.z, v.u, v.v, v.layer, v.nx, v.ny, v.nz, v.r, v.g, v.b, v.a};
}

} // namespace

std::optional<VehicleGeometrySnapshot>
snapshotVehicleGeometry(const ParsedObj& model, std::span<const ObjTriangle* const> triangles,
                        std::string& diagnostic) {
    diagnostic.clear();
#if defined(__FAST_MATH__) || defined(_M_FP_FAST)
    diagnostic = "fast-math builds are not supported";
    return std::nullopt;
#endif
#ifndef OPENBUS_GEOMETRY_HAS_MXCSR
    diagnostic = "floating-point mode cannot be identified on this architecture";
    return std::nullopt;
#endif
    if (std::fegetround() != FE_TONEAREST) {
        diagnostic = "non-default floating-point rounding mode";
        return std::nullopt;
    }
#ifndef OPENBUS_VEHICLE_GEOMETRY_ID
    diagnostic = "geometry build identity is unavailable";
    return std::nullopt;
#define OPENBUS_VEHICLE_GEOMETRY_ID "unavailable"
#endif
    // Increment whenever the geometry algorithm, its compilation contract, or
    // this encoding changes. Compiler identity avoids reusing rounded results
    // from a different compiler build.
#if defined(__clang__)
#if defined(_M_X64) || defined(__x86_64__)
#define OPENBUS_GEOMETRY_ARCH "x64 "
#elif defined(_M_ARM64) || defined(__aarch64__)
#define OPENBUS_GEOMETRY_ARCH "arm64 "
#elif defined(_M_IX86) || defined(__i386__)
#define OPENBUS_GEOMETRY_ARCH "x86 "
#else
#define OPENBUS_GEOMETRY_ARCH "other "
#endif
    constexpr std::string_view identity = "vehicle-geometry-v1 " OPENBUS_VEHICLE_GEOMETRY_ID
                                          " " OPENBUS_GEOMETRY_ARCH "clang " __clang_version__;
#elif defined(_MSC_FULL_VER)
#if defined(_M_X64)
#define OPENBUS_GEOMETRY_ARCH "x64 "
#elif defined(_M_ARM64)
#define OPENBUS_GEOMETRY_ARCH "arm64 "
#elif defined(_M_IX86)
#define OPENBUS_GEOMETRY_ARCH "x86 "
#else
#define OPENBUS_GEOMETRY_ARCH "other "
#endif
#define OPENBUS_STRINGIFY_INNER(x) #x
#define OPENBUS_STRINGIFY(x) OPENBUS_STRINGIFY_INNER(x)
    constexpr std::string_view identity =
        "vehicle-geometry-v1 " OPENBUS_VEHICLE_GEOMETRY_ID " " OPENBUS_GEOMETRY_ARCH
        "msvc " OPENBUS_STRINGIFY(_MSC_FULL_VER);
#undef OPENBUS_STRINGIFY
#undef OPENBUS_STRINGIFY_INNER
#elif defined(__VERSION__)
#if defined(__x86_64__)
#define OPENBUS_GEOMETRY_ARCH "x64 "
#elif defined(__aarch64__)
#define OPENBUS_GEOMETRY_ARCH "arm64 "
#elif defined(__i386__)
#define OPENBUS_GEOMETRY_ARCH "x86 "
#else
#define OPENBUS_GEOMETRY_ARCH "other "
#endif
    constexpr std::string_view identity = "vehicle-geometry-v1 " OPENBUS_VEHICLE_GEOMETRY_ID
                                          " " OPENBUS_GEOMETRY_ARCH "compiler " __VERSION__;
#else
    constexpr std::string_view identity = "unsupported compiler";
    diagnostic = "unknown compiler identity";
    return std::nullopt;
#endif
#undef OPENBUS_GEOMETRY_ARCH
    std::size_t size = identity.size() + 4 + 5 * 8;
    if (!addSize(size, model.positions.size(), 24) || !addSize(size, model.normals.size(), 24) ||
        !addSize(size, model.texCoords.size(), 16) ||
        !addSize(size, model.vertexColors.size(), 32) || !addSize(size, triangles.size(), 36)) {
        diagnostic = "geometry snapshot exceeds size limit";
        return std::nullopt;
    }
    VehicleGeometrySnapshot snapshot;
    snapshot.key.reserve(size);
    for (char c : identity) {
        snapshot.key.push_back(static_cast<std::byte>(c));
    }
#ifdef OPENBUS_GEOMETRY_HAS_MXCSR
    // Rounding, flush-to-zero and denormals-are-zero alter float results.
    append(snapshot.key, _mm_getcsr() & 0xe040U, 4);
#else
    append(snapshot.key, 0, 4);
#endif
    auto addDouble = [&](double value) {
        if (!std::isfinite(value)) {
            return false;
        }
        append(snapshot.key, std::bit_cast<std::uint64_t>(value), 8);
        return true;
    };
    auto addPositions = [&](const auto& positions) {
        append(snapshot.key, positions.size(), 8);
        for (const auto& position : positions) {
            if (!addDouble(position.x) || !addDouble(position.y) || !addDouble(position.z)) {
                return false;
            }
        }
        return true;
    };
    if (!addPositions(model.positions) || !addPositions(model.normals)) {
        diagnostic = "non-finite geometry position or normal";
        return std::nullopt;
    }
    append(snapshot.key, model.texCoords.size(), 8);
    for (const auto& uv : model.texCoords) {
        if (!addDouble(uv.u) || !addDouble(uv.v)) {
            diagnostic = "non-finite geometry UV";
            return std::nullopt;
        }
    }
    append(snapshot.key, model.vertexColors.size(), 8);
    for (const auto& color : model.vertexColors) {
        for (double value : color) {
            if (!addDouble(value)) {
                diagnostic = "non-finite geometry color";
                return std::nullopt;
            }
        }
    }
    append(snapshot.key, triangles.size(), 8);
    for (const auto* triangle : triangles) {
        if (!triangle) {
            diagnostic = "null triangle";
            return std::nullopt;
        }
        for (const auto& index : triangle->indices) {
            append(snapshot.key, static_cast<std::uint32_t>(index.position), 4);
            append(snapshot.key, static_cast<std::uint32_t>(index.texCoord), 4);
            append(snapshot.key, static_cast<std::uint32_t>(index.normal), 4);
            if (index.position > 0 &&
                static_cast<std::size_t>(index.position) <= model.positions.size()) {
                ++snapshot.vertexCount;
            }
        }
    }
    if (snapshot.vertexCount >
        (openbus::core::PersistentArtifactCache::maxPayloadBytes - 8) / (13 * 4)) {
        diagnostic = "geometry output exceeds size limit";
        return std::nullopt;
    }
    return snapshot;
}

std::optional<std::vector<std::byte>> encodeVehicleGeometry(std::span<const ModelVertex> vertices,
                                                            std::size_t expectedCount,
                                                            std::string& diagnostic) {
    diagnostic.clear();
    if (vertices.size() != expectedCount ||
        vertices.size() > (openbus::core::PersistentArtifactCache::maxPayloadBytes - 8) / 52) {
        diagnostic = "geometry vertex count is invalid";
        return std::nullopt;
    }
    std::vector<std::byte> bytes;
    bytes.reserve(8 + vertices.size() * 52);
    append(bytes, vertices.size(), 8);
    for (const ModelVertex& vertex : vertices) {
        for (float value : fields(vertex)) {
            if (!std::isfinite(value)) {
                diagnostic = "geometry output is non-finite";
                return std::nullopt;
            }
            append(bytes, std::bit_cast<std::uint32_t>(value), 4);
        }
    }
    return bytes;
}

std::optional<std::vector<ModelVertex>> decodeVehicleGeometry(std::span<const std::byte> bytes,
                                                              std::size_t expectedCount,
                                                              std::string& diagnostic) {
    diagnostic.clear();
    if (bytes.size() < 8 ||
        expectedCount > (openbus::core::PersistentArtifactCache::maxPayloadBytes - 8) / 52 ||
        readInteger(bytes, 0, 8) != expectedCount || bytes.size() != 8 + expectedCount * 52) {
        diagnostic = "cached geometry count or length is invalid";
        return std::nullopt;
    }
    std::vector<ModelVertex> vertices;
    vertices.reserve(expectedCount);
    std::size_t offset = 8;
    for (std::size_t i = 0; i != expectedCount; ++i) {
        std::array<float, 13> value{};
        for (float& field : value) {
            field = std::bit_cast<float>(static_cast<std::uint32_t>(readInteger(bytes, offset, 4)));
            offset += 4;
            if (!std::isfinite(field)) {
                diagnostic = "cached geometry has non-finite values";
                return std::nullopt;
            }
        }
        vertices.push_back({value[0], value[1], value[2], value[3], value[4], value[5], value[6],
                            value[7], value[8], value[9], value[10], value[11], value[12]});
    }
    return vertices;
}

} // namespace openbus::rendering
