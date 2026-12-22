#include "assets/TextureLoader.h"
#include "assets/TextureAssetLoader.h"

#include "core/AssetPath.h"
#include "core/Logger.h"
#include "ProbeTempDirectory.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <thread>
#include <vector>

namespace {

template <std::size_t Size>
void writeU32(std::array<std::uint8_t, Size>& header, std::size_t offset, std::uint32_t value) {
    header[offset + 0] = static_cast<std::uint8_t>(value & 0xffU);
    header[offset + 1] = static_cast<std::uint8_t>((value >> 8) & 0xffU);
    header[offset + 2] = static_cast<std::uint8_t>((value >> 16) & 0xffU);
    header[offset + 3] = static_cast<std::uint8_t>((value >> 24) & 0xffU);
}

bool require(bool condition, const char* description) {
    if (!condition) {
        std::cerr << "failed: " << description << '\n';
        return false;
    }
    return true;
}

bool writeBytes(const std::filesystem::path& path, const std::vector<std::uint8_t>& bytes) {
    std::ofstream output(path, std::ios::binary);
    output.write(reinterpret_cast<const char*>(bytes.data()),
                 static_cast<std::streamsize>(bytes.size()));
    return output.good();
}

void appendU16(std::vector<std::uint8_t>& bytes, std::uint16_t value) {
    bytes.push_back(static_cast<std::uint8_t>(value & 0xffU));
    bytes.push_back(static_cast<std::uint8_t>(value >> 8U));
}

void appendU32(std::vector<std::uint8_t>& bytes, std::uint32_t value) {
    for (unsigned int shift = 0; shift < 32; shift += 8) {
        bytes.push_back(static_cast<std::uint8_t>(value >> shift));
    }
}

void appendTiffEntry(std::vector<std::uint8_t>& bytes, std::uint16_t tag, std::uint16_t type,
                     std::uint32_t count, std::uint32_t value) {
    appendU16(bytes, tag);
    appendU16(bytes, type);
    appendU32(bytes, count);
    appendU32(bytes, value);
}

std::vector<std::uint8_t> rgb16Tiff() {
    std::vector<std::uint8_t> bytes = {'I', 'I', 42, 0, 8, 0, 0, 0};
    appendU16(bytes, 10);
    appendTiffEntry(bytes, 256, 3, 1, 1);
    appendTiffEntry(bytes, 257, 3, 1, 1);
    appendTiffEntry(bytes, 258, 3, 3, 134);
    appendTiffEntry(bytes, 259, 3, 1, 1);
    appendTiffEntry(bytes, 262, 3, 1, 2);
    appendTiffEntry(bytes, 273, 4, 1, 140);
    appendTiffEntry(bytes, 277, 3, 1, 3);
    appendTiffEntry(bytes, 278, 4, 1, 1);
    appendTiffEntry(bytes, 279, 4, 1, 6);
    appendTiffEntry(bytes, 284, 3, 1, 1);
    appendU32(bytes, 0);
    appendU16(bytes, 16);
    appendU16(bytes, 16);
    appendU16(bytes, 16);
    appendU16(bytes, 0xffff);
    appendU16(bytes, 0);
    appendU16(bytes, 0x8000);
    return bytes;
}

std::vector<std::uint8_t> rgb565Bmp() {
    constexpr std::uint32_t pixelOffset = 70;
    std::vector<std::uint8_t> bytes(pixelOffset, 0);
    const auto writeBmpU32 = [&bytes](std::size_t offset, std::uint32_t value) {
        bytes[offset + 0] = static_cast<std::uint8_t>(value & 0xffU);
        bytes[offset + 1] = static_cast<std::uint8_t>((value >> 8) & 0xffU);
        bytes[offset + 2] = static_cast<std::uint8_t>((value >> 16) & 0xffU);
        bytes[offset + 3] = static_cast<std::uint8_t>((value >> 24) & 0xffU);
    };
    bytes[0] = 'B';
    bytes[1] = 'M';
    writeBmpU32(2, pixelOffset + 8);
    writeBmpU32(10, pixelOffset);
    writeBmpU32(14, 56);
    writeBmpU32(18, 2);
    writeBmpU32(22, 2);
    bytes[26] = 1;
    bytes[28] = 16;
    writeBmpU32(30, 3);
    writeBmpU32(34, 8);
    writeBmpU32(54, 0xf800U);
    writeBmpU32(58, 0x07e0U);
    writeBmpU32(62, 0x001fU);
    appendU16(bytes, 0x001fU);
    appendU16(bytes, 0xffffU);
    appendU16(bytes, 0xf800U);
    appendU16(bytes, 0x07e0U);
    return bytes;
}

} // namespace

int main(int argc, char** argv) {
    bool valid = true;
    openbus::rendering::Image sourceImage;
    sourceImage.width = 2;
    sourceImage.height = 2;
    sourceImage.rgba = {0, 10, 20, 255, 40, 20, 40, 255, 80, 30, 60, 255, 120, 40, 80, 255};
    openbus::rendering::Image scaledImage;
    valid &= require(openbus::rendering::TextureLoader::scaleImage(sourceImage, 0.5, scaledImage),
                     "area resampler reduces a decoded image");
    valid &= require(scaledImage.width == 1 && scaledImage.height == 1 &&
                         scaledImage.rgba == std::vector<std::uint8_t>({60, 25, 50, 255}),
                     "area resampler averages all source texels");
    valid &= require(!openbus::rendering::TextureLoader::scaleImage(sourceImage, 0.0, scaledImage),
                     "area resampler rejects a zero scale");
    const openbus::rendering::Image roundingImage{99, 99,
                                                  std::vector<std::uint8_t>(99 * 99 * 4, 127)};
    valid &= require(openbus::rendering::TextureLoader::scaleImage(roundingImage, 0.75, scaledImage) &&
                         scaledImage.width == 74 && scaledImage.height == 74 &&
                         scaledImage.rgba.back() == 127,
                     "area resampler keeps rounded edge samples within the image");
    valid &= require(openbus::rendering::preferredMipLevelForScale(0.5, 5) == 1 &&
                         openbus::rendering::preferredMipLevelForScale(0.25, 5) == 2 &&
                         openbus::rendering::preferredMipLevelForScale(0.75, 5) == 0 &&
                         openbus::rendering::preferredMipLevelForScale(0.25, 2) == 1 &&
                         openbus::rendering::preferredMipLevelForScale(0.25, 1) == 0,
                     "compressed texture scaling selects a suitable authored mip");
    openbus::rendering::TextureAsset emptyTextureAsset;
    valid &= require(!openbus::rendering::loadTextureAsset({}, emptyTextureAsset),
                     "texture asset loader rejects an empty path");

    const auto signatureDirectory = openbus::probe::makeProbeDirectory("openbus_texture_signature");
    std::array<std::uint8_t, 148> dx10Header = {};
    dx10Header[0] = 'D';
    dx10Header[1] = 'D';
    dx10Header[2] = 'S';
    dx10Header[3] = ' ';
    writeU32(dx10Header, 4, 124);
    writeU32(dx10Header, 8, 0x21007);
    writeU32(dx10Header, 12, 4);
    writeU32(dx10Header, 16, 4);
    writeU32(dx10Header, 28, 2);
    writeU32(dx10Header, 76, 32);
    writeU32(dx10Header, 80, 4);
    dx10Header[84] = 'D';
    dx10Header[85] = 'X';
    dx10Header[86] = '1';
    dx10Header[87] = '0';
    writeU32(dx10Header, 128, 98);
    writeU32(dx10Header, 132, 3);
    writeU32(dx10Header, 140, 2);
    std::vector<std::uint8_t> dx10Bytes(dx10Header.begin(), dx10Header.end());
    const auto dx10Path = signatureDirectory / "dx10.dds";
    valid &= require(writeBytes(dx10Path, dx10Bytes) &&
                         !openbus::rendering::TextureLoader::isSafeCompressedDds(dx10Path),
                     "header-only DX10 DDS is rejected");
    dx10Bytes.resize(148 + 2 * 2 * 16);
    valid &= require(writeBytes(dx10Path, dx10Bytes) &&
                         openbus::rendering::TextureLoader::isSafeCompressedDds(dx10Path),
                     "complete DX10 array mip chain is accepted");
    openbus::rendering::TextureAsset dx10Asset;
    valid &= require(openbus::rendering::loadTextureAsset(dx10Path, dx10Asset) &&
                         dx10Asset.compressedTexture,
                     "complete DX10 compressed array loads");
    dx10Bytes.pop_back();
    valid &= require(writeBytes(dx10Path, dx10Bytes) &&
                         !openbus::rendering::TextureLoader::isSafeCompressedDds(dx10Path),
                     "truncated DX10 array mip chain is rejected");
    const std::filesystem::path texturePathDirectory =
        openbus::probe::makeProbeDirectory("openbus_texture_path");
    const std::filesystem::path configuredGroundTexture =
        texturePathDirectory / "texture" / "X10_gras.bmp";
    const std::filesystem::path installedGroundTexture =
        texturePathDirectory / "Texture" / "X10_gras.dds";
    std::filesystem::create_directories(installedGroundTexture.parent_path());
    {
        std::ofstream output(installedGroundTexture, std::ios::binary);
        output.put('x');
    }
    const std::filesystem::path resolvedGroundTexture =
        openbus::assets::resolveTexturePath(configuredGroundTexture);
    valid &= require(resolvedGroundTexture.extension() == ".dds" &&
                         std::filesystem::is_regular_file(resolvedGroundTexture),
                     "configured BMP ground texture resolves to installed DDS variant");
    const std::filesystem::path exactTextureDirectory = texturePathDirectory / "Exact";
    std::filesystem::create_directories(exactTextureDirectory);
    {
        std::ofstream output(exactTextureDirectory / "X10_exact.bmp", std::ios::binary);
        output.put('x');
    }
    {
        std::ofstream output(exactTextureDirectory / "X10_exact.dds", std::ios::binary);
        output.put('x');
    }
    const std::filesystem::path exactConfiguredTexture =
        texturePathDirectory / "exact" / "X10_exact.bmp";
    const std::filesystem::path exactResolution =
        openbus::assets::resolveTexturePath(exactConfiguredTexture);
    valid &= require(exactResolution.extension() == ".bmp" &&
                         std::filesystem::is_regular_file(exactResolution),
                     "existing configured ground texture takes priority over alternate formats");

    const std::filesystem::path mixedCaseDirectory = texturePathDirectory / "Assets";
    std::filesystem::create_directories(mixedCaseDirectory);
    {
        std::ofstream output(mixedCaseDirectory / "Model.cfg", std::ios::binary);
        output.put('x');
    }
    const std::filesystem::path mixedCaseRequest = texturePathDirectory / "assets" / "model.cfg";
    const std::filesystem::path initialMixedCaseResolution =
        openbus::assets::resolveCaseInsensitivePath(mixedCaseRequest);
    valid &= require(std::filesystem::is_regular_file(initialMixedCaseResolution) &&
                         openbus::assets::resolveCaseInsensitivePath(mixedCaseRequest) ==
                             initialMixedCaseResolution,
                     "case-insensitive path resolution finds differently-cased files");
    std::atomic<bool> concurrentResolutionSucceeded = true;
    std::vector<std::thread> resolutionWorkers;
    resolutionWorkers.reserve(24);
    for (int worker = 0; worker < 24; ++worker) {
        resolutionWorkers.emplace_back([&] {
            for (int request = 0; request < 128; ++request) {
                if (openbus::assets::resolveCaseInsensitivePath(mixedCaseRequest) !=
                    initialMixedCaseResolution) {
                    concurrentResolutionSucceeded.store(false);
                }
            }
        });
    }
    for (std::thread& worker : resolutionWorkers) {
        worker.join();
    }
    valid &= require(concurrentResolutionSucceeded.load(),
                     "cached case-insensitive paths resolve correctly from concurrent workers");
    const auto originalDirectory = std::filesystem::current_path();
    std::filesystem::current_path(texturePathDirectory);
    const auto relativeResolution =
        openbus::assets::resolveCaseInsensitivePath(std::filesystem::path("assets") / "model.cfg");
    valid &= require(std::filesystem::is_regular_file(relativeResolution),
                     "relative case-insensitive lookup resolves its first component");
    const auto absoluteResolution = openbus::assets::resolveCaseInsensitivePath(
        texturePathDirectory / "assets" / "model.cfg");
    std::filesystem::current_path(originalDirectory);
    valid &= require(absoluteResolution.is_absolute() &&
                         std::filesystem::is_regular_file(absoluteResolution),
                     "absolute lookup remains absolute after a relative lookup");

    const std::filesystem::path missingSiblingPath =
        texturePathDirectory / "assets" / "missing-sibling.cfg";
    const std::filesystem::path anotherMissingSiblingPath =
        texturePathDirectory / "assets" / "another-missing-sibling.cfg";
    valid &= require(
        openbus::assets::resolveCaseInsensitivePath(missingSiblingPath) == missingSiblingPath &&
            openbus::assets::resolveCaseInsensitivePath(anotherMissingSiblingPath) ==
                anotherMissingSiblingPath,
        "distinct missing files in one indexed directory resolve to their requested paths");

    const std::filesystem::path missingPath = texturePathDirectory / "missing" / "model.cfg";
    valid &= require(openbus::assets::resolveCaseInsensitivePath(missingPath) == missingPath &&
                         openbus::assets::resolveCaseInsensitivePath(missingPath) == missingPath,
                     "missing paths are negatively cached and resolve to the requested path");
    openbus::probe::removeProbeDirectory(texturePathDirectory);

    std::size_t bufferSize = 0;
    valid &= require(openbus::rendering::checkedTextureBufferSize(64, 32, 4, bufferSize) &&
                         bufferSize == 8192,
                     "valid texture buffer size");
    valid &= require(!openbus::rendering::checkedTextureBufferSize(
                         std::numeric_limits<std::size_t>::max(), 2, 4, bufferSize),
                     "texture buffer overflow");

    openbus::rendering::Image unicodeImage;
    const std::filesystem::path unicodeImagePath =
        std::filesystem::temp_directory_path() / std::filesystem::path(u8"openbus_\u4e2d.bmp");
    std::array<std::uint8_t, 58> unicodeBmp = {};
    unicodeBmp[0] = 'B';
    unicodeBmp[1] = 'M';
    writeU32(unicodeBmp, 2, static_cast<std::uint32_t>(unicodeBmp.size()));
    writeU32(unicodeBmp, 10, 54);
    writeU32(unicodeBmp, 14, 40);
    writeU32(unicodeBmp, 18, 1);
    writeU32(unicodeBmp, 22, 1);
    unicodeBmp[26] = 1;
    unicodeBmp[28] = 16;
    writeU32(unicodeBmp, 34, 4);
    unicodeBmp[54] = 0xff;
    unicodeBmp[55] = 0xff;
    valid &= require(writeBytes(unicodeImagePath,
                                std::vector<std::uint8_t>(unicodeBmp.begin(), unicodeBmp.end())),
                     "write Unicode-named image");
    valid &= require(openbus::rendering::TextureLoader::readImage(unicodeImagePath, unicodeImage),
                     "stb image loader reads an image with a Unicode path");
    valid &= require(unicodeImage.width == 1 && unicodeImage.height == 1 &&
                         unicodeImage.rgba.size() == 4,
                     "Unicode-named image dimensions are decoded");
    openbus::probe::removeProbeFile(unicodeImagePath);

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "openbus_invalid_dimensions.dds";
    std::array<std::uint8_t, 128> header = {};
    header[0] = 'D';
    header[1] = 'D';
    header[2] = 'S';
    header[3] = ' ';
    writeU32(header, 12, 1);
    writeU32(header, 16, std::numeric_limits<std::uint32_t>::max());
    header[84] = 'D';
    header[85] = 'X';
    header[86] = 'T';
    header[87] = '5';
    {
        std::ofstream output(path, std::ios::binary);
        output.write(reinterpret_cast<const char*>(header.data()),
                     static_cast<std::streamsize>(header.size()));
    }
    openbus::rendering::Image image;
    valid &= require(!openbus::rendering::TextureLoader::readImage(path, image),
                     "DDS dimensions outside Image range");
    openbus::probe::removeProbeFile(path);

    const std::filesystem::path alphaMaskPath =
        std::filesystem::temp_directory_path() / "openbus_alpha_mask.dds";
    std::array<std::uint8_t, 128> alphaMaskHeader = {};
    alphaMaskHeader[0] = 'D';
    alphaMaskHeader[1] = 'D';
    alphaMaskHeader[2] = 'S';
    alphaMaskHeader[3] = ' ';
    writeU32(alphaMaskHeader, 12, 1);
    writeU32(alphaMaskHeader, 16, 2);
    writeU32(alphaMaskHeader, 80, 0x2);
    writeU32(alphaMaskHeader, 88, 8);
    writeU32(alphaMaskHeader, 104, 0xff);
    {
        std::ofstream output(alphaMaskPath, std::ios::binary);
        output.write(reinterpret_cast<const char*>(alphaMaskHeader.data()),
                     static_cast<std::streamsize>(alphaMaskHeader.size()));
        constexpr std::array<std::uint8_t, 2> mask = {255, 0};
        output.write(reinterpret_cast<const char*>(mask.data()),
                     static_cast<std::streamsize>(mask.size()));
    }
    valid &= require(openbus::rendering::TextureLoader::readImage(alphaMaskPath, image),
                     "DDS alpha-only ground-texture mask loads");
    valid &= require(image.width == 2 && image.height == 1 && image.rgba.size() == 8 &&
                         image.rgba[0] == 255 && image.rgba[1] == 255 && image.rgba[2] == 255 &&
                         image.rgba[3] == 255 && image.rgba[7] == 0,
                     "DDS alpha-only mask preserves coverage values");
    openbus::probe::removeProbeFile(alphaMaskPath);

    const std::filesystem::path dxt1Path =
        std::filesystem::temp_directory_path() / "openbus_dxt1_implicit_alpha.dds";
    std::array<std::uint8_t, 128> dxt1Header = {};
    dxt1Header[0] = 'D';
    dxt1Header[1] = 'D';
    dxt1Header[2] = 'S';
    dxt1Header[3] = ' ';
    writeU32(dxt1Header, 12, 4);
    writeU32(dxt1Header, 16, 4);
    writeU32(dxt1Header, 80, 0x4); // FourCC flag only; some OMSI DDS omit alpha-pixels.
    dxt1Header[84] = 'D';
    dxt1Header[85] = 'X';
    dxt1Header[86] = 'T';
    dxt1Header[87] = '1';
    {
        std::ofstream output(dxt1Path, std::ios::binary);
        output.write(reinterpret_cast<const char*>(dxt1Header.data()),
                     static_cast<std::streamsize>(dxt1Header.size()));
        constexpr std::array<std::uint8_t, 8> block = {0x00, 0x00, 0xff, 0xff,
                                                       0xff, 0xff, 0xff, 0xff};
        output.write(reinterpret_cast<const char*>(block.data()),
                     static_cast<std::streamsize>(block.size()));
    }
    valid &= require(openbus::rendering::TextureLoader::readImage(dxt1Path, image),
                     "DXT1 DDS with omitted alpha flag loads");
    valid &= require(image.rgba.size() == 4 * 4 * 4 && image.rgba[3] == 0 &&
                         image.rgba[image.rgba.size() - 1] == 0,
                     "DXT1 three-colour selector preserves implicit transparency");
    openbus::rendering::TextureAsset compressedDxt1;
    valid &= require(openbus::rendering::loadTextureAsset(dxt1Path, compressedDxt1),
                     "texture asset loader accepts a compressed DXT1 DDS");
    valid &= require(compressedDxt1.compressedTexture && !compressedDxt1.compressedDds &&
                         compressedDxt1.image.rgba.empty(),
                     "non-DXT5 DDS remains on the compressed texture path");
    openbus::probe::removeProbeFile(dxt1Path);

    const std::filesystem::path dxt4Path =
        std::filesystem::temp_directory_path() / "openbus_dxt4_alpha.dds";
    std::array<std::uint8_t, 128> dxt4Header = {};
    dxt4Header[0] = 'D';
    dxt4Header[1] = 'D';
    dxt4Header[2] = 'S';
    dxt4Header[3] = ' ';
    writeU32(dxt4Header, 12, 4);
    writeU32(dxt4Header, 16, 4);
    writeU32(dxt4Header, 80, 0x4);
    dxt4Header[84] = 'D';
    dxt4Header[85] = 'X';
    dxt4Header[86] = 'T';
    dxt4Header[87] = '4';
    {
        std::ofstream output(dxt4Path, std::ios::binary);
        output.write(reinterpret_cast<const char*>(dxt4Header.data()),
                     static_cast<std::streamsize>(dxt4Header.size()));
        constexpr std::array<std::uint8_t, 16> block = {255,  0,    0,    0,    0, 0, 0, 0,
                                                        0x00, 0xf8, 0xe0, 0x07, 0, 0, 0, 0};
        output.write(reinterpret_cast<const char*>(block.data()),
                     static_cast<std::streamsize>(block.size()));
    }
    valid &= require(openbus::rendering::TextureLoader::readImage(dxt4Path, image),
                     "DXT4 interpolated-alpha DDS loads");
    valid &= require(image.rgba.size() == 4 * 4 * 4 && image.rgba[3] == 255,
                     "DXT4 interpolated alpha is decoded");
    openbus::probe::removeProbeFile(dxt4Path);

    const std::filesystem::path dxt5Path =
        std::filesystem::temp_directory_path() / "openbus_dxt5_alpha.dds";
    std::array<std::uint8_t, 128> dxt5Header = {};
    dxt5Header[0] = 'D';
    dxt5Header[1] = 'D';
    dxt5Header[2] = 'S';
    dxt5Header[3] = ' ';
    writeU32(dxt5Header, 12, 4);
    writeU32(dxt5Header, 16, 4);
    writeU32(dxt5Header, 80, 0x4);
    dxt5Header[84] = 'D';
    dxt5Header[85] = 'X';
    dxt5Header[86] = 'T';
    dxt5Header[87] = '5';
    std::vector<std::uint8_t> dxt5Bytes(dxt5Header.begin(), dxt5Header.end());
    constexpr std::array<std::uint8_t, 16> dxt5Block = {200,  100,  0x3a, 0,    0, 0, 0, 0,
                                                        0x00, 0xf8, 0xe0, 0x07, 0, 0, 0, 0};
    dxt5Bytes.insert(dxt5Bytes.end(), dxt5Block.begin(), dxt5Block.end());
    valid &= require(writeBytes(dxt5Path, dxt5Bytes), "write DXT5 DDS fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(dxt5Path, image),
                     "DXT5 interpolated-alpha DDS loads");
    valid &= require(image.width == 4 && image.height == 4 && image.rgba.size() == 64 &&
                         image.rgba[0] == 255 && image.rgba[1] == 0 && image.rgba[3] == 185 &&
                         image.rgba[7] == 114,
                     "DXT5 alpha selectors decode interpolated values");
    openbus::rendering::CompressedDds compressedDds;
    valid &= require(
        openbus::rendering::TextureLoader::isSafeCompressedDds(dxt5Path) &&
            openbus::rendering::TextureLoader::isDxt5Dds(dxt5Path) &&
            openbus::rendering::TextureLoader::readDxt5CompressedDds(dxt5Path, compressedDds),
        "DXT5 DDS compressed texture path accepts a valid block");
    valid &= require(compressedDds.width == 4 && compressedDds.height == 4 &&
                         compressedDds.levels.size() == 1 &&
                         compressedDds.levels[0] ==
                             std::vector<std::uint8_t>(dxt5Block.begin(), dxt5Block.end()),
                     "DXT5 compressed block data is retained");
    const auto renamedDdsPath = signatureDirectory / "compressed.data";
    valid &= require(writeBytes(renamedDdsPath, dxt5Bytes), "write renamed DDS fixture");
    openbus::rendering::TextureAsset renamedDds;
    valid &= require(openbus::rendering::loadTextureAsset(renamedDdsPath, renamedDds) &&
                         renamedDds.compressedDds && renamedDds.compressedDds->width == 4 &&
                         renamedDds.compressedDds->levels.size() == 1 &&
                         renamedDds.compressedDds->levels[0] ==
                             std::vector<std::uint8_t>(dxt5Block.begin(), dxt5Block.end()),
                     "DDS signature preserves compressed upload without a DDS extension");
    valid &= require(openbus::rendering::TextureLoader::readImage(renamedDdsPath, image) &&
                         image.width == 4 && image.height == 4 && image.rgba[3] == 185,
                     "DDS signature selects the CPU decoder without a DDS extension");
    openbus::probe::removeProbeFile(dxt5Path);

    const std::filesystem::path mislabeledBmpPath =
        std::filesystem::temp_directory_path() / "openbus_palettized_bmp_payload.dds";
    constexpr std::uint32_t bmpPixelOffset = 14 + 124 + 256 * 4;
    std::vector<std::uint8_t> bmpHeader(bmpPixelOffset, 0);
    const auto writeBmpU32 = [&bmpHeader](std::size_t offset, std::uint32_t value) {
        bmpHeader[offset + 0] = static_cast<std::uint8_t>(value & 0xffU);
        bmpHeader[offset + 1] = static_cast<std::uint8_t>((value >> 8) & 0xffU);
        bmpHeader[offset + 2] = static_cast<std::uint8_t>((value >> 16) & 0xffU);
        bmpHeader[offset + 3] = static_cast<std::uint8_t>((value >> 24) & 0xffU);
    };
    bmpHeader[0] = 'B';
    bmpHeader[1] = 'M';
    writeBmpU32(2, bmpPixelOffset + 4);
    writeBmpU32(10, bmpPixelOffset);
    writeBmpU32(14, 124); // BITMAPV5HEADER used by the installed London textures.
    writeBmpU32(18, 1);
    writeBmpU32(22, 1);
    bmpHeader[26] = 1;
    bmpHeader[28] = 8;
    writeBmpU32(34, 4);
    writeBmpU32(46, 256);
    bmpHeader[138 + 4] = 10; // Palette entry 1: blue.
    bmpHeader[138 + 5] = 20;
    bmpHeader[138 + 6] = 30;
    {
        std::ofstream output(mislabeledBmpPath, std::ios::binary);
        output.write(reinterpret_cast<const char*>(bmpHeader.data()),
                     static_cast<std::streamsize>(bmpHeader.size()));
        constexpr std::array<std::uint8_t, 4> pixel = {1, 0, 0, 0};
        output.write(reinterpret_cast<const char*>(pixel.data()),
                     static_cast<std::streamsize>(pixel.size()));
    }
    valid &= require(openbus::rendering::TextureLoader::readImage(mislabeledBmpPath, image),
                     "8-bit BMP payload with a DDS filename loads");
    valid &= require(image.width == 1 && image.height == 1 && image.rgba.size() == 4 &&
                         image.rgba[0] == 30 && image.rgba[1] == 20 && image.rgba[2] == 10 &&
                         image.rgba[3] == 255,
                     "palettized BMP palette is expanded to opaque RGBA");
    const auto renamedBmpPath = signatureDirectory / "bitmap.png";
    std::vector<std::uint8_t> bmpBytes = bmpHeader;
    bmpBytes.insert(bmpBytes.end(), {1, 0, 0, 0});
    valid &= require(writeBytes(renamedBmpPath, bmpBytes), "write renamed BMP fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(renamedBmpPath, image) &&
                         image.width == 1 && image.height == 1 &&
                         image.rgba == std::vector<std::uint8_t>({30, 20, 10, 255}),
                     "BMP signature overrides a misleading PNG extension");
    openbus::probe::removeProbeFile(mislabeledBmpPath);

    const auto bitFieldsBmpPath = signatureDirectory / "rgb565.bmp";
    const std::vector<std::uint8_t> bitFieldsBmpBytes = rgb565Bmp();
    valid &= require(writeBytes(bitFieldsBmpPath, bitFieldsBmpBytes),
                     "write 16-bit BI_BITFIELDS BMP fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(bitFieldsBmpPath, image) &&
                         image.width == 2 && image.height == 2 &&
                         image.rgba == std::vector<std::uint8_t>({255, 0, 0, 255, 0, 255, 0, 255, 0,
                                                                  0, 255, 255, 255, 255, 255, 255}),
                     "16-bit BMP color masks decode to top-down RGBA");
    auto invalidBitFieldsBmpBytes = bitFieldsBmpBytes;
    invalidBitFieldsBmpBytes[58] = 0x00;
    invalidBitFieldsBmpBytes[59] = 0xf8;
    valid &=
        require(writeBytes(signatureDirectory / "overlapping_masks.bmp", invalidBitFieldsBmpBytes),
                "write overlapping BMP color-mask fixture");
    valid &= require(!openbus::rendering::TextureLoader::readImage(
                         signatureDirectory / "overlapping_masks.bmp", image),
                     "overlapping 16-bit BMP color masks are rejected");

    const std::filesystem::path tgaPath =
        std::filesystem::temp_directory_path() / "openbus_tga_alpha_without_descriptor.tga";
    std::array<std::uint8_t, 18> tgaHeader = {};
    tgaHeader[2] = 2;
    tgaHeader[12] = 1;
    tgaHeader[14] = 1;
    tgaHeader[16] = 32;
    {
        std::ofstream output(tgaPath, std::ios::binary);
        output.write(reinterpret_cast<const char*>(tgaHeader.data()),
                     static_cast<std::streamsize>(tgaHeader.size()));
        constexpr std::array<std::uint8_t, 4> pixel = {0, 255, 0, 0};
        output.write(reinterpret_cast<const char*>(pixel.data()),
                     static_cast<std::streamsize>(pixel.size()));
    }
    valid &= require(openbus::rendering::TextureLoader::readImage(tgaPath, image),
                     "32-bit TGA with zero descriptor attribute bits loads");
    valid &= require(image.rgba.size() == 4 && image.rgba[1] == 255 && image.rgba[3] == 0,
                     "32-bit TGA alpha channel is preserved when descriptor bits are unset");
    std::vector<std::uint8_t> tgaBytes(tgaHeader.begin(), tgaHeader.end());
    tgaBytes.insert(tgaBytes.end(), {0, 255, 0, 0});
    const auto renamedTgaPath = signatureDirectory / "legacy-tga.data";
    valid &= require(writeBytes(renamedTgaPath, tgaBytes), "write renamed legacy TGA fixture");
    valid &= require(!openbus::rendering::TextureLoader::readImage(renamedTgaPath, image),
                     "signatureless TGA is not guessed from an unknown extension");
    tgaBytes.insert(tgaBytes.end(), 8, 0);
    constexpr std::array<std::uint8_t, 18> tgaFooter = {'T', 'R', 'U', 'E', 'V', 'I', 'S', 'I', 'O',
                                                        'N', '-', 'X', 'F', 'I', 'L', 'E', '.', 0};
    tgaBytes.insert(tgaBytes.end(), tgaFooter.begin(), tgaFooter.end());
    valid &= require(writeBytes(renamedTgaPath, tgaBytes), "write TGA 2.0 footer fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(renamedTgaPath, image) &&
                         image.rgba == std::vector<std::uint8_t>({0, 255, 0, 0}),
                     "TGA 2.0 footer selects the TGA decoder without a TGA extension");
    const auto invalidTgaPath = signatureDirectory / "invalid-tga.data";
    valid &= require(
        writeBytes(invalidTgaPath, std::vector<std::uint8_t>(tgaFooter.begin(), tgaFooter.end())),
        "write truncated TGA footer fixture");
    valid &= require(!openbus::rendering::TextureLoader::readImage(invalidTgaPath, image),
                     "TGA footer alone does not decode as a valid image");
    openbus::probe::removeProbeFile(tgaPath);

    const std::filesystem::path pngPath =
        std::filesystem::temp_directory_path() / "openbus_rgba.png";
    const std::vector<std::uint8_t> pngBytes = {
        0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d, 0x49, 0x48,
        0x44, 0x52, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x08, 0x06, 0x00, 0x00,
        0x00, 0x1f, 0x15, 0xc4, 0x89, 0x00, 0x00, 0x00, 0x0d, 0x49, 0x44, 0x41, 0x54, 0x78,
        0x9c, 0x63, 0xe0, 0x51, 0xb2, 0xf0, 0x03, 0x00, 0x01, 0x59, 0x00, 0xb5, 0x46, 0xcb,
        0x2a, 0x07, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};
    valid &= require(writeBytes(pngPath, pngBytes), "write PNG fixture");
    valid &=
        require(openbus::rendering::TextureLoader::readImage(pngPath, image), "PNG image loads");
    valid &= require(image.width == 1 && image.height == 1 && image.rgba.size() == 4 &&
                         image.rgba[0] == 12 && image.rgba[1] == 34 && image.rgba[2] == 56 &&
                         image.rgba[3] == 78,
                     "PNG RGBA channels decode unchanged");
    const auto renamedPngPath = signatureDirectory / "png-as-tga.tga";
    valid &= require(writeBytes(renamedPngPath, pngBytes), "write renamed PNG fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(renamedPngPath, image) &&
                         image.rgba == std::vector<std::uint8_t>({12, 34, 56, 78}),
                     "PNG signature overrides a misleading TGA extension");
    openbus::probe::removeProbeFile(pngPath);

    const std::filesystem::path tiffPath =
        std::filesystem::temp_directory_path() / "openbus_rgb16.tif";
    valid &= require(writeBytes(tiffPath, rgb16Tiff()), "write 16-bit RGB TIFF fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(tiffPath, image),
                     "16-bit RGB TIFF image loads");
    valid &= require(image.width == 1 && image.height == 1 && image.rgba.size() == 4 &&
                         image.rgba[0] == 255 && image.rgba[1] == 0 && image.rgba[2] == 128 &&
                         image.rgba[3] == 255,
                     "16-bit RGB TIFF samples convert to RGBA8");
    const auto renamedTiffPath = signatureDirectory / "tiff-as-jpeg.jpg";
    valid &= require(writeBytes(renamedTiffPath, rgb16Tiff()), "write renamed TIFF fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(renamedTiffPath, image) &&
                         image.rgba == std::vector<std::uint8_t>({255, 0, 128, 255}),
                     "TIFF signature overrides a misleading JPEG extension");
    const auto unicodeTiffPath = signatureDirectory / std::filesystem::path(u8"tiff_\u4e2d.tif");
    valid &= require(writeBytes(unicodeTiffPath, rgb16Tiff()), "write Unicode-named TIFF fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(unicodeTiffPath, image) &&
                         image.rgba == std::vector<std::uint8_t>({255, 0, 128, 255}),
                     "TIFF loader reads a Unicode path");
    std::vector<std::uint8_t> deflateTiff = rgb16Tiff();
    deflateTiff[54] = 8;
    constexpr std::array<std::uint8_t, 14> deflatedPixels = {
        0x78, 0x9c, 0xfb, 0xff, 0x9f, 0x81, 0x81, 0xa1, 0x01, 0x00, 0x0b, 0x7b, 0x02, 0x7f};
    deflateTiff[114] = static_cast<std::uint8_t>(deflatedPixels.size());
    deflateTiff.resize(140);
    deflateTiff.insert(deflateTiff.end(), deflatedPixels.begin(), deflatedPixels.end());
    const auto compressedTiffPath = signatureDirectory / "deflate.data";
    valid &=
        require(writeBytes(compressedTiffPath, deflateTiff), "write ZIP-compressed TIFF fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(compressedTiffPath, image) &&
                         image.rgba == std::vector<std::uint8_t>({255, 0, 128, 255}),
                     "ZIP-compressed TIFF decodes without a TIFF extension");
    std::vector<std::uint8_t> oversizedTiff = rgb16Tiff();
    oversizedTiff[18] = oversizedTiff[19] = 0xff;
    oversizedTiff[30] = oversizedTiff[31] = 0xff;
    const auto oversizedTiffPath = signatureDirectory / "oversized.tif";
    valid &= require(writeBytes(oversizedTiffPath, oversizedTiff), "write oversized TIFF fixture");
    valid &= require(!openbus::rendering::TextureLoader::readImage(oversizedTiffPath, image),
                     "oversized TIFF dimensions are rejected");
    const auto truncatedTiffPath = signatureDirectory / "truncated.tif";
    valid &=
        require(writeBytes(truncatedTiffPath, {'I', 'I', 42, 0}), "write truncated TIFF fixture");
    valid &= require(!openbus::rendering::TextureLoader::readImage(truncatedTiffPath, image),
                     "truncated TIFF fails to decode");
    std::vector<std::uint8_t> truncatedTiffPixels = rgb16Tiff();
    truncatedTiffPixels.resize(142);
    valid &= require(writeBytes(truncatedTiffPath, truncatedTiffPixels),
                     "write TIFF with truncated pixel data");
    valid &= require(!openbus::rendering::TextureLoader::readImage(truncatedTiffPath, image),
                     "TIFF with truncated pixel data fails instead of producing a partial image");
    openbus::probe::removeProbeFile(tiffPath);

    const std::filesystem::path mislabeledPngPath =
        std::filesystem::temp_directory_path() / "openbus_png_payload.dds";
    valid &=
        require(writeBytes(mislabeledPngPath, pngBytes), "write PNG payload with DDS filename");
    openbus::rendering::TextureAsset pngAsset;
    valid &= require(openbus::rendering::loadTextureAsset(mislabeledPngPath, pngAsset),
                     "texture asset loader accepts PNG payload with DDS filename");
    valid &= require(pngAsset.image.width == 1 && pngAsset.image.height == 1 &&
                         pngAsset.image.rgba == std::vector<std::uint8_t>({12, 34, 56, 78}) &&
                         !pngAsset.compressedTexture && !pngAsset.compressedDds,
                     "mislabeled PNG preserves RGBA and is not treated as compressed DDS");
    valid &= require(writeBytes(mislabeledPngPath,
                                std::vector<std::uint8_t>(pngBytes.begin(), pngBytes.begin() + 8)),
                     "write truncated PNG payload");
    openbus::rendering::TextureAsset truncatedPngAsset;
    valid &= require(!openbus::rendering::loadTextureAsset(mislabeledPngPath, truncatedPngAsset),
                     "truncated PNG with DDS filename fails to decode");
    openbus::probe::removeProbeFile(mislabeledPngPath);

    if (argc > 1) {
        openbus::rendering::TextureAsset installedAsset;
        valid &= require(openbus::rendering::loadTextureAsset(argv[1], installedAsset),
                         "specified installed texture loads");
        valid &= require(installedAsset.image.width > 0 && installedAsset.image.height > 0 &&
                             !installedAsset.image.rgba.empty(),
                         "specified installed texture decodes to RGBA");
    }

    const std::filesystem::path jpegPath =
        std::filesystem::temp_directory_path() / "openbus_grayscale.jpg";
    const std::vector<std::uint8_t> jpegBytes = {
        0xff, 0xd8, 0xff, 0xe0, 0x00, 0x10, 0x4a, 0x46, 0x49, 0x46, 0x00, 0x01, 0x01, 0x00, 0x00,
        0x01, 0x00, 0x01, 0x00, 0x00, 0xff, 0xdb, 0x00, 0x43, 0x00, 0x03, 0x02, 0x02, 0x03, 0x02,
        0x02, 0x03, 0x03, 0x03, 0x03, 0x04, 0x03, 0x03, 0x04, 0x05, 0x08, 0x05, 0x05, 0x04, 0x04,
        0x05, 0x0a, 0x07, 0x07, 0x06, 0x08, 0x0c, 0x0a, 0x0c, 0x0c, 0x0b, 0x0a, 0x0b, 0x0b, 0x0d,
        0x0e, 0x12, 0x10, 0x0d, 0x0e, 0x11, 0x0e, 0x0b, 0x0b, 0x10, 0x16, 0x10, 0x11, 0x13, 0x14,
        0x15, 0x15, 0x15, 0x0c, 0x0f, 0x17, 0x18, 0x16, 0x14, 0x18, 0x12, 0x14, 0x15, 0x14, 0xff,
        0xc0, 0x00, 0x0b, 0x08, 0x00, 0x04, 0x00, 0x04, 0x01, 0x01, 0x11, 0x00, 0xff, 0xc4, 0x00,
        0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x07, 0xff, 0xc4, 0x00, 0x14, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff, 0xda, 0x00, 0x08,
        0x01, 0x01, 0x00, 0x00, 0x3f, 0x00, 0x2a, 0x7f, 0xff, 0xd9};
    valid &= require(writeBytes(jpegPath, jpegBytes), "write JPEG fixture");
    valid &=
        require(openbus::rendering::TextureLoader::readImage(jpegPath, image), "JPEG image loads");
    valid &=
        require(image.width == 4 && image.height == 4 && image.rgba.size() == 64 &&
                    image.rgba[0] > 80 && image.rgba[0] < 112 && image.rgba[0] == image.rgba[1] &&
                    image.rgba[1] == image.rgba[2] && image.rgba[3] == 255,
                "JPEG decodes to opaque grayscale RGBA pixels");
    const auto renamedJpegPath = signatureDirectory / "jpeg.110002";
    valid &= require(writeBytes(renamedJpegPath, jpegBytes), "write renamed JPEG fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(renamedJpegPath, image) &&
                         image.width == 4 && image.height == 4 && image.rgba.size() == 64,
                     "JPEG signature selects the decoder for an unknown extension");
    const auto jpegAsDdsPath = signatureDirectory / "jpeg-as-dds.dds";
    auto nonJfifJpeg = jpegBytes;
    nonJfifJpeg[3] = 0xe1;
    valid &= require(writeBytes(jpegAsDdsPath, nonJfifJpeg), "write non-JFIF JPEG fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(jpegAsDdsPath, image) &&
                         image.width == 4 && image.height == 4,
                     "JPEG detection does not require JFIF and overrides a DDS extension");
    valid &=
        require(writeBytes(renamedJpegPath, {0xff, 0xd8, 0xff}), "write truncated JPEG signature");
    valid &= require(!openbus::rendering::TextureLoader::readImage(renamedJpegPath, image),
                     "a JPEG signature alone does not make truncated data valid");
    openbus::probe::removeProbeFile(jpegPath);

    const std::filesystem::path indexedTgaPath =
        std::filesystem::temp_directory_path() / "openbus_indexed_tga.tga";
    std::vector<std::uint8_t> indexedTga(18, 0);
    indexedTga[1] = 1;
    indexedTga[2] = 1;
    indexedTga[5] = 2;
    indexedTga[7] = 24;
    indexedTga[12] = 2;
    indexedTga[14] = 1;
    indexedTga[16] = 8;
    indexedTga[17] = 0x20;
    indexedTga.insert(indexedTga.end(), {0, 0, 255, 0, 255, 0, 0, 1});
    valid &= require(writeBytes(indexedTgaPath, indexedTga), "write indexed TGA fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(indexedTgaPath, image),
                     "indexed TGA loads");
    valid &= require(image.width == 2 && image.height == 1 && image.rgba.size() == 8 &&
                         image.rgba[0] == 255 && image.rgba[1] == 0 && image.rgba[4] == 0 &&
                         image.rgba[5] == 255,
                     "indexed TGA expands color-map entries");
    openbus::probe::removeProbeFile(indexedTgaPath);

    const std::filesystem::path rleIndexedTgaPath =
        std::filesystem::temp_directory_path() / "openbus_rle_indexed_tga.tga";
    std::vector<std::uint8_t> rleIndexedTga(18, 0);
    rleIndexedTga[1] = 1;
    rleIndexedTga[2] = 9;
    rleIndexedTga[5] = 2;
    rleIndexedTga[7] = 24;
    rleIndexedTga[12] = 2;
    rleIndexedTga[14] = 1;
    rleIndexedTga[16] = 8;
    rleIndexedTga[17] = 0x20;
    rleIndexedTga.insert(rleIndexedTga.end(), {0, 0, 255, 0, 255, 0, 0x81, 1});
    valid &= require(writeBytes(rleIndexedTgaPath, rleIndexedTga), "write RLE indexed TGA fixture");
    valid &= require(openbus::rendering::TextureLoader::readImage(rleIndexedTgaPath, image),
                     "RLE indexed TGA loads");
    valid &= require(image.width == 2 && image.height == 1 && image.rgba.size() == 8 &&
                         image.rgba[1] == 255 && image.rgba[5] == 255 && image.rgba[3] == 255 &&
                         image.rgba[7] == 255,
                     "RLE indexed TGA repeats palette indices");
    openbus::probe::removeProbeFile(rleIndexedTgaPath);
    openbus::probe::removeProbeDirectory(signatureDirectory);
    return valid ? 0 : 1;
}
