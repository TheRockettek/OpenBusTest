#include "assets/VehicleO3DCodec.h"

#include "core/PersistentArtifactCache.h"
#include "core/Utf8Path.h"
#include "core/Utf8Text.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <new>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>

namespace openbus::rendering {
namespace {

static_assert(sizeof(float) == 4 && sizeof(double) == 8 && sizeof(int) == 4);
static_assert(std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559);

constexpr std::array<std::byte, 8> magic = {std::byte{'O'}, std::byte{'B'}, std::byte{'O'},
                                            std::byte{'3'}, std::byte{'D'}, std::byte{'0'},
                                            std::byte{'0'}, std::byte{'1'}};
constexpr std::size_t limit = openbus::core::PersistentArtifactCache::maxPayloadBytes;
constexpr std::size_t maxPathBytes = 64U * 1024;
constexpr std::size_t maxPathComponents = 256;
constexpr std::size_t pathComponentAllowance = 128;

class CodecError : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

std::size_t pathComponents(std::string_view path) {
    if (path.empty()) {
        return 0;
    }
    const auto components =
        1U + static_cast<std::size_t>(std::count_if(path.begin(), path.end(), [](char value) {
            return value == '/' || value == '\\';
        }));
    if (components > maxPathComponents) {
        throw CodecError("O3D cache texture path has too many components");
    }
    return components;
}

class Writer {
  public:
    void integer(std::uint64_t value, unsigned width) {
        grow(width);
        for (unsigned index = 0; index < width; ++index) {
            bytes_.push_back(static_cast<std::byte>((value >> (index * 8)) & 0xffU));
        }
    }

    void count(std::size_t value, std::size_t elementBytes) {
        if (value > std::numeric_limits<std::uint32_t>::max()) {
            throw CodecError("O3D cache collection exceeds format limit");
        }
        claim(value, elementBytes);
        integer(value, 4);
    }

    void claim(std::size_t count, std::size_t elementBytes) {
        if (elementBytes != 0 && count > (limit - allocated_) / elementBytes) {
            throw CodecError("O3D cache decoded data exceeds memory limit");
        }
        allocated_ += count * elementBytes;
    }

    void real(double value) {
        if (!std::isfinite(value)) {
            throw CodecError("O3D cache contains a non-finite value");
        }
        integer(std::bit_cast<std::uint64_t>(value), 8);
    }

    void real(float value) {
        if (!std::isfinite(value)) {
            throw CodecError("O3D cache contains a non-finite value");
        }
        integer(std::bit_cast<std::uint32_t>(value), 4);
    }

    void text(const std::string& value) {
        count(value.size(), 1);
        grow(value.size());
        for (const unsigned char character : value) {
            bytes_.push_back(static_cast<std::byte>(character));
        }
    }

    std::vector<std::byte> finish() {
        return std::move(bytes_);
    }

  private:
    void grow(std::size_t amount) const {
        if (amount > limit - bytes_.size()) {
            throw CodecError("O3D cache payload exceeds size limit");
        }
    }
    std::vector<std::byte> bytes_;
    std::size_t allocated_ = 0;
};

class Reader {
  public:
    explicit Reader(std::span<const std::byte> bytes) : bytes_(bytes) {
        if (bytes.size() > limit) {
            throw CodecError("O3D cache payload exceeds size limit");
        }
    }

    std::uint64_t integer(unsigned width) {
        require(width);
        std::uint64_t value = 0;
        for (unsigned index = 0; index < width; ++index) {
            value |= std::uint64_t{std::to_integer<unsigned char>(bytes_[offset_++])}
                     << (index * 8);
        }
        return value;
    }

    std::size_t count(std::size_t minimumBytes, std::size_t elementBytes) {
        const auto value = static_cast<std::size_t>(integer(4));
        if (minimumBytes != 0 && value > remaining() / minimumBytes) {
            throw CodecError("O3D cache collection exceeds remaining payload");
        }
        claim(value, elementBytes);
        return value;
    }

    double real64() {
        const double value = std::bit_cast<double>(integer(8));
        if (!std::isfinite(value)) {
            throw CodecError("O3D cache contains a non-finite value");
        }
        return value;
    }

    float real32() {
        const float value = std::bit_cast<float>(static_cast<std::uint32_t>(integer(4)));
        if (!std::isfinite(value)) {
            throw CodecError("O3D cache contains a non-finite value");
        }
        return value;
    }

    bool boolean() {
        const auto value = integer(1);
        if (value > 1) {
            throw CodecError("O3D cache contains an invalid boolean");
        }
        return value != 0;
    }

    std::string text(std::size_t maximum = limit) {
        const auto size = count(1, 1);
        if (size > maximum) {
            throw CodecError("O3D cache string exceeds size limit");
        }
        require(size);
        std::string result;
        result.reserve(size);
        for (std::size_t index = 0; index < size; ++index) {
            result.push_back(static_cast<char>(std::to_integer<unsigned char>(bytes_[offset_++])));
        }
        return result;
    }

    std::filesystem::path path() {
        const auto value = text(maxPathBytes);
        if (!openbus::isValidUtf8(value)) {
            throw CodecError("O3D cache contains an invalid texture path");
        }
        claim(value.size(), 3);
        claim(pathComponents(value), pathComponentAllowance);
        return openbus::pathFromUtf8(value);
    }

    std::size_t remaining() const {
        return bytes_.size() - offset_;
    }

  private:
    void require(std::size_t size) const {
        if (size > remaining()) {
            throw CodecError("O3D cache payload is truncated");
        }
    }

    void claim(std::size_t count, std::size_t elementBytes) {
        if (elementBytes != 0 && count > (limit - allocated_) / elementBytes) {
            throw CodecError("O3D cache decoded data exceeds memory limit");
        }
        allocated_ += count * elementBytes;
    }

    std::span<const std::byte> bytes_;
    std::size_t offset_ = 0;
    std::size_t allocated_ = 0;
};

void writePosition(Writer& writer, const ObjPosition& position) {
    writer.real(position.x);
    writer.real(position.y);
    writer.real(position.z);
}

ObjPosition readPosition(Reader& reader) {
    return {reader.real64(), reader.real64(), reader.real64()};
}

template <typename Range, typename Encode>
void writeRange(Writer& writer, const Range& range, Encode encode) {
    writer.count(range.size(), sizeof(typename Range::value_type));
    for (const auto& value : range) {
        encode(value);
    }
}

template <typename T, typename Decode>
std::vector<T> readRange(Reader& reader, std::size_t minimumBytes, Decode decode) {
    const std::size_t count = reader.count(minimumBytes, sizeof(T));
    std::vector<T> values;
    values.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        values.push_back(decode());
    }
    return values;
}

void writeMaterial(Writer& writer, const ObjMaterial& material) {
    writer.integer(std::bit_cast<std::uint32_t>(material.materialIndex), 4);
    if (material.texturePath.native().size() > maxPathBytes) {
        throw CodecError("O3D cache texture path exceeds size limit");
    }
    const auto path = openbus::pathToUtf8(material.texturePath);
    if (path.size() > maxPathBytes || !openbus::isValidUtf8(path)) {
        throw CodecError("O3D cache contains an invalid texture path");
    }
    writer.text(path);
    writer.claim(path.size(), 3);
    writer.claim(pathComponents(path), pathComponentAllowance);
    writer.text(material.textureName);
    for (const auto& components : {material.color, material.specular, material.emission}) {
        for (double value : components) {
            writer.real(value);
        }
    }
    writer.real(material.specularPower);
    writer.real(material.alpha);
}

ObjMaterial readMaterial(Reader& reader) {
    ObjMaterial result;
    result.materialIndex = std::bit_cast<int>(static_cast<std::uint32_t>(reader.integer(4)));
    result.texturePath = reader.path();
    result.textureName = reader.text();
    for (auto* components : {&result.color, &result.specular, &result.emission}) {
        for (double& value : *components) {
            value = reader.real64();
        }
    }
    result.specularPower = reader.real64();
    result.alpha = reader.real64();
    return result;
}

void validateMesh(const ParsedObj& mesh) {
    if (mesh.positions.empty() || mesh.triangles.empty()) {
        throw CodecError("O3D cache contains an empty mesh");
    }
    for (const auto& triangle : mesh.triangles) {
        for (const auto& index : triangle.indices) {
            if (index.position <= 0 ||
                static_cast<std::size_t>(index.position) > mesh.positions.size()) {
                throw CodecError("O3D cache contains an invalid position index");
            }
        }
    }
}

} // namespace

std::optional<std::vector<std::byte>> encodeVehicleO3D(const ParsedObj& mesh,
                                                       std::string& diagnostic) {
    diagnostic.clear();
    try {
        validateMesh(mesh);
        Writer writer;
        for (const auto value : magic) {
            writer.integer(std::to_integer<unsigned char>(value), 1);
        }
        writeRange(writer, mesh.positions,
                   [&](const auto& value) { writePosition(writer, value); });
        writeRange(writer, mesh.normals, [&](const auto& value) { writePosition(writer, value); });
        writeRange(writer, mesh.texCoords, [&](const auto& value) {
            writer.real(value.u);
            writer.real(value.v);
        });
        writeRange(writer, mesh.vertexColors, [&](const auto& value) {
            for (double component : value) {
                writer.real(component);
            }
        });
        writeRange(writer, mesh.triangles, [&](const auto& triangle) {
            for (const auto& index : triangle.indices) {
                writer.integer(std::bit_cast<std::uint32_t>(index.position), 4);
                writer.integer(std::bit_cast<std::uint32_t>(index.texCoord), 4);
                writer.integer(std::bit_cast<std::uint32_t>(index.normal), 4);
            }
            writer.text(triangle.material);
        });
        if (mesh.materials.size() > limit / sizeof(const decltype(mesh.materials)::value_type*)) {
            throw CodecError("O3D cache material collection exceeds size limit");
        }
        std::vector<const decltype(mesh.materials)::value_type*> materials;
        materials.reserve(mesh.materials.size());
        for (const auto& item : mesh.materials) {
            materials.push_back(&item);
        }
        std::sort(materials.begin(), materials.end(), [](const auto* first, const auto* second) {
            return first->first < second->first;
        });
        writer.count(materials.size(),
                     sizeof(decltype(mesh.materials)::value_type) + 2 * sizeof(void*));
        for (const auto* item : materials) {
            writer.text(item->first);
            writeMaterial(writer, item->second);
        }
        writeRange(writer, mesh.bones, [&](const auto& bone) {
            writer.text(bone.name);
            writeRange(writer, bone.weights, [&](const auto& weight) {
                writer.integer(weight.sourceIndex, 4);
                writer.real(weight.weight);
            });
        });
        for (double value : mesh.transform) {
            writer.real(value);
        }
        writer.integer(mesh.hasTransform ? 1 : 0, 1);
        writer.integer(mesh.backFaceCulling ? 1 : 0, 1);
        for (const auto& components : {mesh.boundsCenter, mesh.boundsSize}) {
            for (double value : components) {
                writer.real(value);
            }
        }
        writer.real(mesh.boundsRadius);
        return writer.finish();
    } catch (const CodecError& error) {
        diagnostic = error.what();
        return std::nullopt;
    } catch (const std::system_error& error) {
        diagnostic = std::string("O3D cache path conversion failed: ") + error.what();
        return std::nullopt;
    } catch (const std::range_error& error) {
        diagnostic = std::string("O3D cache path conversion failed: ") + error.what();
        return std::nullopt;
    } catch (const std::bad_alloc&) {
        diagnostic = "O3D cache allocation failed";
        return std::nullopt;
    }
}

std::optional<ParsedObj> decodeVehicleO3D(std::span<const std::byte> bytes,
                                          std::string& diagnostic) {
    diagnostic.clear();
    try {
        Reader reader(bytes);
        for (const auto value : magic) {
            if (reader.integer(1) != std::to_integer<unsigned char>(value)) {
                throw CodecError("O3D cache header or version is invalid");
            }
        }
        ParsedObj mesh;
        mesh.positions = readRange<ObjPosition>(reader, 24, [&] { return readPosition(reader); });
        mesh.normals = readRange<ObjNormal>(reader, 24, [&] { return readPosition(reader); });
        mesh.texCoords = readRange<ObjTexCoord>(
            reader, 16, [&] { return ObjTexCoord{reader.real64(), reader.real64()}; });
        mesh.vertexColors = readRange<ObjColor>(reader, 32, [&] {
            return ObjColor{reader.real64(), reader.real64(), reader.real64(), reader.real64()};
        });
        mesh.triangles = readRange<ObjTriangle>(reader, 40, [&] {
            ObjTriangle triangle;
            for (auto& index : triangle.indices) {
                index.position = std::bit_cast<int>(static_cast<std::uint32_t>(reader.integer(4)));
                index.texCoord = std::bit_cast<int>(static_cast<std::uint32_t>(reader.integer(4)));
                index.normal = std::bit_cast<int>(static_cast<std::uint32_t>(reader.integer(4)));
            }
            triangle.material = reader.text();
            return triangle;
        });
        const auto materialCount =
            reader.count(92, sizeof(decltype(mesh.materials)::value_type) + 2 * sizeof(void*));
        mesh.materials.reserve(materialCount);
        for (std::size_t index = 0; index < materialCount; ++index) {
            auto name = reader.text();
            auto material = readMaterial(reader);
            if (!mesh.materials.emplace(std::move(name), std::move(material)).second) {
                throw CodecError("O3D cache contains duplicate materials");
            }
        }
        mesh.bones = readRange<ObjBone>(reader, 8, [&] {
            ObjBone bone;
            bone.name = reader.text();
            bone.weights = readRange<ObjBoneWeight>(reader, 8, [&] {
                return ObjBoneWeight{static_cast<std::uint32_t>(reader.integer(4)),
                                     reader.real32()};
            });
            return bone;
        });
        for (double& value : mesh.transform) {
            value = reader.real64();
        }
        mesh.hasTransform = reader.boolean();
        mesh.backFaceCulling = reader.boolean();
        for (auto* components : {&mesh.boundsCenter, &mesh.boundsSize}) {
            for (double& value : *components) {
                value = reader.real64();
            }
        }
        mesh.boundsRadius = reader.real64();
        if (reader.remaining() != 0) {
            throw CodecError("O3D cache payload has trailing data");
        }
        validateMesh(mesh);
        return mesh;
    } catch (const CodecError& error) {
        diagnostic = error.what();
        return std::nullopt;
    } catch (const std::system_error& error) {
        diagnostic = std::string("O3D cache path conversion failed: ") + error.what();
        return std::nullopt;
    } catch (const std::range_error& error) {
        diagnostic = std::string("O3D cache path conversion failed: ") + error.what();
        return std::nullopt;
    } catch (const std::bad_alloc&) {
        diagnostic = "O3D cache allocation failed";
        return std::nullopt;
    }
}

} // namespace openbus::rendering
