#include "assets/TextureLoader.h"

#include "core/Environment.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>
#include <tiffio.h>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <string>

#ifdef OPENBUS_TEXTURE_SCALING_PROBE_HOOKS
void textureScalingProbeChunk();
#endif

namespace openbus::rendering {
namespace {

bool checkedBufferSize(std::size_t width, std::size_t height, std::size_t bytesPerPixel,
                       std::size_t& size) {
    if (width == 0 || height == 0 || bytesPerPixel == 0 ||
        width > std::numeric_limits<std::size_t>::max() / height) {
        return false;
    }
    const std::size_t pixelCount = width * height;
    if (pixelCount > std::numeric_limits<std::size_t>::max() / bytesPerPixel) {
        return false;
    }
    size = pixelCount * bytesPerPixel;
    return size <= MAX_TEXTURE_BUFFER_BYTES;
}

bool checkedFileSize(std::streamoff length, std::size_t& size) {
    if (length < 0 || static_cast<std::uintmax_t>(length) > MAX_TEXTURE_BUFFER_BYTES) {
        return false;
    }
    size = static_cast<std::size_t>(length);
    return true;
}

std::string lower(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return value;
}

std::uint16_t readU16(const std::vector<std::uint8_t>& data, std::size_t offset) {
    return static_cast<std::uint16_t>(data[offset]) |
           (static_cast<std::uint16_t>(data[offset + 1]) << 8);
}

std::uint32_t readU32(const std::vector<std::uint8_t>& data, std::size_t offset) {
    return static_cast<std::uint32_t>(data[offset]) |
           (static_cast<std::uint32_t>(data[offset + 1]) << 8) |
           (static_cast<std::uint32_t>(data[offset + 2]) << 16) |
           (static_cast<std::uint32_t>(data[offset + 3]) << 24);
}

bool readStbImage(const std::filesystem::path& path, Image& image) {
    const auto openFile = [&path]() {
#ifdef _WIN32
        return _wfopen(path.c_str(), L"rb");
#else
        return std::fopen(path.c_str(), "rb");
#endif
    };
    int width = 0;
    int height = 0;
    std::FILE* infoFile = openFile();
    if (infoFile == nullptr) {
        return false;
    }
    const int infoLoaded = stbi_info_from_file(infoFile, &width, &height, nullptr);
    std::fclose(infoFile);
    if (infoLoaded == 0) {
        return false;
    }
    std::size_t rgbaSize = 0;
    if (width <= 0 || height <= 0 ||
        !checkedBufferSize(static_cast<std::size_t>(width), static_cast<std::size_t>(height), 4,
                           rgbaSize)) {
        return false;
    }
    std::FILE* imageFile = openFile();
    if (imageFile == nullptr) {
        return false;
    }
    stbi_uc* pixels = stbi_load_from_file(imageFile, &width, &height, nullptr, 4);
    std::fclose(imageFile);
    if (pixels == nullptr || width <= 0 || height <= 0) {
        if (pixels != nullptr) {
            stbi_image_free(pixels);
        }
        return false;
    }
    image.width = width;
    image.height = height;
    image.rgba.assign(pixels, pixels + rgbaSize);
    stbi_image_free(pixels);
    return true;
}

bool readTiffImage(const std::filesystem::path& path, Image& image) {
#ifdef _WIN32
    std::unique_ptr<TIFF, decltype(&TIFFClose)> tiff(TIFFOpenW(path.c_str(), "r"), TIFFClose);
#else
    std::unique_ptr<TIFF, decltype(&TIFFClose)> tiff(TIFFOpen(path.c_str(), "r"), TIFFClose);
#endif
    if (!tiff) {
        return false;
    }

    std::uint32_t width = 0;
    std::uint32_t height = 0;
    if (TIFFGetField(tiff.get(), TIFFTAG_IMAGEWIDTH, &width) != 1 ||
        TIFFGetField(tiff.get(), TIFFTAG_IMAGELENGTH, &height) != 1 || width == 0 || height == 0 ||
        width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
        height > static_cast<std::uint32_t>(std::numeric_limits<int>::max())) {
        return false;
    }

    std::size_t rgbaSize = 0;
    if (!checkedBufferSize(width, height, 4, rgbaSize)) {
        return false;
    }
    std::vector<std::uint32_t> raster(rgbaSize / 4);
    if (TIFFReadRGBAImageOriented(tiff.get(), width, height, raster.data(), ORIENTATION_TOPLEFT,
                                  1) != 1) {
        return false;
    }

    std::vector<std::uint8_t> rgba(rgbaSize);
    for (std::size_t pixel = 0; pixel < raster.size(); ++pixel) {
        rgba[pixel * 4] = TIFFGetR(raster[pixel]);
        rgba[pixel * 4 + 1] = TIFFGetG(raster[pixel]);
        rgba[pixel * 4 + 2] = TIFFGetB(raster[pixel]);
        rgba[pixel * 4 + 3] = TIFFGetA(raster[pixel]);
    }
    image.width = static_cast<int>(width);
    image.height = static_cast<int>(height);
    image.rgba.swap(rgba);
    return true;
}

bool readTgaImage(const std::filesystem::path& path, Image& image) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return false;
    }
    std::array<std::uint8_t, 18> header = {};
    input.read(reinterpret_cast<char*>(header.data()), static_cast<std::streamsize>(header.size()));
    const bool colorMapped = header[2] == 1 || header[2] == 9;
    const bool trueColor = header[2] == 2 || header[2] == 10;
    if (!input || (!colorMapped && !trueColor)) {
        return false;
    }
    input.seekg(header[0], std::ios::cur);
    image.width = header[12] | (header[13] << 8);
    image.height = header[14] | (header[15] << 8);
    if (image.width <= 0 || image.height <= 0) {
        return false;
    }
    const int pixelBytes = (header[16] + 7) / 8;
    if ((trueColor && (header[16] != 24 && header[16] != 32)) ||
        (colorMapped && (header[16] != 8 && header[16] != 16))) {
        return false;
    }
    const int colorMapEntryBytes = (header[7] + 7) / 8;
    const std::size_t colorMapLength = header[5] | (header[6] << 8);
    const std::size_t colorMapFirst = header[3] | (header[4] << 8);
    std::vector<std::uint8_t> colorMap;
    if (colorMapped) {
        if ((header[7] != 24 && header[7] != 32) || colorMapLength == 0) {
            return false;
        }
        std::size_t colorMapSize = 0;
        if (!checkedBufferSize(colorMapLength, 1, colorMapEntryBytes, colorMapSize)) {
            return false;
        }
        colorMap.resize(colorMapSize);
        input.read(reinterpret_cast<char*>(colorMap.data()),
                   static_cast<std::streamsize>(colorMap.size()));
        if (!input) {
            return false;
        }
    }
    const std::size_t pixelCount = static_cast<std::size_t>(image.width) * image.height;
    std::size_t sourceSize = 0;
    std::size_t rgbaSize = 0;
    if (!checkedBufferSize(static_cast<std::size_t>(image.width),
                           static_cast<std::size_t>(image.height),
                           static_cast<std::size_t>(pixelBytes), sourceSize) ||
        !checkedBufferSize(static_cast<std::size_t>(image.width),
                           static_cast<std::size_t>(image.height), 4, rgbaSize)) {
        return false;
    }
    std::vector<std::uint8_t> source(sourceSize);
    if (header[2] == 1 || header[2] == 2) {
        input.read(reinterpret_cast<char*>(source.data()),
                   static_cast<std::streamsize>(source.size()));
        if (!input) {
            return false;
        }
    } else {
        std::size_t pixelIndex = 0;
        while (pixelIndex < pixelCount && input) {
            std::uint8_t packetHeader = 0;
            input.read(reinterpret_cast<char*>(&packetHeader), 1);
            const std::size_t packetCount = static_cast<std::size_t>(packetHeader & 0x7F) + 1;
            if (pixelIndex + packetCount > pixelCount) {
                return false;
            }
            if ((packetHeader & 0x80) != 0) {
                std::array<std::uint8_t, 4> pixel = {};
                input.read(reinterpret_cast<char*>(pixel.data()), pixelBytes);
                if (!input) {
                    return false;
                }
                for (std::size_t count = 0; count < packetCount; ++count) {
                    std::copy_n(pixel.data(), pixelBytes,
                                source.data() + (pixelIndex + count) * pixelBytes);
                }
            } else {
                input.read(reinterpret_cast<char*>(source.data() + pixelIndex * pixelBytes),
                           static_cast<std::streamsize>(packetCount * pixelBytes));
                if (!input) {
                    return false;
                }
            }
            pixelIndex += packetCount;
        }
        if (pixelIndex != pixelCount) {
            return false;
        }
    }
    image.rgba.resize(rgbaSize);
    const bool topOrigin = (header[17] & 0x20) != 0;
    for (int y = 0; y < image.height; ++y) {
        const int sourceY = topOrigin ? y : image.height - y - 1;
        for (int x = 0; x < image.width; ++x) {
            const int sourceX = (header[17] & 0x10) != 0 ? image.width - x - 1 : x;
            const std::size_t sourceIndex =
                (static_cast<std::size_t>(sourceY) * image.width + sourceX) * pixelBytes;
            const std::size_t targetIndex = (static_cast<std::size_t>(y) * image.width + x) * 4;
            if (colorMapped) {
                const std::size_t paletteIndex =
                    (static_cast<std::size_t>(source[sourceIndex]) |
                     (pixelBytes == 2 ? static_cast<std::size_t>(source[sourceIndex + 1]) << 8
                                      : 0)) -
                    colorMapFirst;
                if (paletteIndex >= colorMapLength) {
                    return false;
                }
                const std::size_t paletteOffset = paletteIndex * colorMapEntryBytes;
                image.rgba[targetIndex + 0] = colorMap[paletteOffset + 2];
                image.rgba[targetIndex + 1] = colorMap[paletteOffset + 1];
                image.rgba[targetIndex + 2] = colorMap[paletteOffset + 0];
                image.rgba[targetIndex + 3] =
                    colorMapEntryBytes == 4 ? colorMap[paletteOffset + 3] : 255;
            } else {
                image.rgba[targetIndex + 0] = source[sourceIndex + 2];
                image.rgba[targetIndex + 1] = source[sourceIndex + 1];
                image.rgba[targetIndex + 2] = source[sourceIndex + 0];
                image.rgba[targetIndex + 3] = pixelBytes == 4 ? source[sourceIndex + 3] : 255;
            }
        }
    }
    return true;
}

bool readBmpImage(const std::filesystem::path& path, Image& image) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return false;
    }
    std::array<std::uint8_t, 54> header = {};
    input.read(reinterpret_cast<char*>(header.data()), static_cast<std::streamsize>(header.size()));
    if (!input || header[0] != 'B' || header[1] != 'M') {
        return false;
    }
    const std::uint32_t pixelOffset =
        header[10] | (header[11] << 8) | (header[12] << 16) | (header[13] << 24);
    const auto headerU32 = [&header](std::size_t offset) {
        return static_cast<std::uint32_t>(header[offset]) |
               (static_cast<std::uint32_t>(header[offset + 1]) << 8) |
               (static_cast<std::uint32_t>(header[offset + 2]) << 16) |
               (static_cast<std::uint32_t>(header[offset + 3]) << 24);
    };
    const std::uint32_t dibHeaderSize = headerU32(14);
    const std::int32_t width = static_cast<std::int32_t>(header[18] | (header[19] << 8) |
                                                         (header[20] << 16) | (header[21] << 24));
    const std::int32_t height = static_cast<std::int32_t>(header[22] | (header[23] << 8) |
                                                          (header[24] << 16) | (header[25] << 24));
    const std::uint16_t bitsPerPixel = static_cast<std::uint16_t>(header[28] | (header[29] << 8));
    const std::uint32_t compression = headerU32(30);
    const std::uint32_t colorsUsed = headerU32(46);
    const bool bitFields16 = compression == 3 && bitsPerPixel == 16;
    if (dibHeaderSize < 40 || width <= 0 || height == 0 || (compression != 0 && !bitFields16) ||
        (bitsPerPixel != 8 && bitsPerPixel != 16 && bitsPerPixel != 24 && bitsPerPixel != 32)) {
        return false;
    }
    if (height == std::numeric_limits<std::int32_t>::min()) {
        return false;
    }
    const int absoluteHeight = std::abs(height);
    const int channels = bitsPerPixel / 8;
    struct BmpColorMask {
        std::uint32_t mask = 0;
        unsigned int shift = 0;
        std::uint32_t maximum = 0;
    };
    std::array<BmpColorMask, 3> colorMasks;
    if (bitsPerPixel == 16) {
        std::array<std::uint32_t, 3> rawMasks = {0x7c00U, 0x03e0U, 0x001fU};
        if (bitFields16) {
            const std::uint64_t maskOffset = dibHeaderSize >= 52 ? 54ULL : 14ULL + dibHeaderSize;
            if (maskOffset > pixelOffset || 12ULL > pixelOffset - maskOffset) {
                return false;
            }
            std::array<std::uint8_t, 12> maskBytes = {};
            input.seekg(static_cast<std::streamoff>(maskOffset));
            input.read(reinterpret_cast<char*>(maskBytes.data()),
                       static_cast<std::streamsize>(maskBytes.size()));
            if (!input) {
                return false;
            }
            for (std::size_t channel = 0; channel < rawMasks.size(); ++channel) {
                const std::size_t offset = channel * 4;
                rawMasks[channel] = static_cast<std::uint32_t>(maskBytes[offset]) |
                                    (static_cast<std::uint32_t>(maskBytes[offset + 1]) << 8) |
                                    (static_cast<std::uint32_t>(maskBytes[offset + 2]) << 16) |
                                    (static_cast<std::uint32_t>(maskBytes[offset + 3]) << 24);
            }
        }
        for (std::size_t channel = 0; channel < rawMasks.size(); ++channel) {
            std::uint32_t normalizedMask = rawMasks[channel];
            if (normalizedMask == 0 || normalizedMask > 0xffffU) {
                return false;
            }
            for (std::size_t other = 0; other < channel; ++other) {
                if ((rawMasks[channel] & rawMasks[other]) != 0) {
                    return false;
                }
            }
            unsigned int shift = 0;
            while ((normalizedMask & 1U) == 0) {
                normalizedMask >>= 1;
                ++shift;
            }
            if ((normalizedMask & (normalizedMask + 1U)) != 0) {
                return false;
            }
            colorMasks[channel] = {rawMasks[channel], shift, normalizedMask};
        }
    }
    std::vector<std::array<std::uint8_t, 4>> palette;
    if (bitsPerPixel == 8) {
        const std::uint32_t paletteEntries = colorsUsed == 0 ? 256 : colorsUsed;
        const std::uint64_t paletteOffset = 14ULL + dibHeaderSize;
        if (paletteEntries == 0 || paletteEntries > 256 || paletteOffset > pixelOffset ||
            static_cast<std::uint64_t>(paletteEntries) * 4ULL > pixelOffset - paletteOffset) {
            return false;
        }
        palette.resize(paletteEntries);
        input.seekg(static_cast<std::streamoff>(paletteOffset));
        for (auto& color : palette) {
            std::array<std::uint8_t, 4> bgra = {};
            input.read(reinterpret_cast<char*>(bgra.data()),
                       static_cast<std::streamsize>(bgra.size()));
            if (!input) {
                return false;
            }
            color = {bgra[2], bgra[1], bgra[0], 255};
        }
    }
    if (static_cast<std::size_t>(width) > std::numeric_limits<std::size_t>::max() / channels) {
        return false;
    }
    std::size_t rowBytes = 0;
    if (!checkedBufferSize(static_cast<std::size_t>(width), 1, static_cast<std::size_t>(channels),
                           rowBytes) ||
        rowBytes > std::numeric_limits<std::size_t>::max() - 3) {
        return false;
    }
    const std::size_t rowStride = ((rowBytes + 3) / 4) * 4;
    if (rowStride >
            std::numeric_limits<std::size_t>::max() / static_cast<std::size_t>(absoluteHeight) ||
        rowStride * static_cast<std::size_t>(absoluteHeight) > MAX_TEXTURE_BUFFER_BYTES) {
        return false;
    }
    const std::size_t pixelDataSize = rowStride * static_cast<std::size_t>(absoluteHeight);
    input.seekg(0, std::ios::end);
    const std::streamoff fileSize = input.tellg();
    if (fileSize < 0 || pixelOffset > static_cast<std::uint64_t>(fileSize) ||
        pixelDataSize > static_cast<std::uint64_t>(fileSize) - pixelOffset) {
        return false;
    }
    std::vector<std::uint8_t> source(pixelDataSize);
    input.seekg(pixelOffset);
    input.read(reinterpret_cast<char*>(source.data()), static_cast<std::streamsize>(source.size()));
    if (!input) {
        return false;
    }
    image.width = width;
    image.height = absoluteHeight;
    std::size_t rgbaSize = 0;
    if (!checkedBufferSize(static_cast<std::size_t>(width),
                           static_cast<std::size_t>(absoluteHeight), 4, rgbaSize)) {
        return false;
    }
    image.rgba.resize(rgbaSize);
    for (int y = 0; y < absoluteHeight; ++y) {
        const int sourceY = height > 0 ? absoluteHeight - y - 1 : y;
        for (int x = 0; x < width; ++x) {
            const std::size_t sourceIndex = static_cast<std::size_t>(sourceY) * rowStride +
                                            static_cast<std::size_t>(x) * channels;
            const std::size_t targetIndex = (static_cast<std::size_t>(y) * width + x) * 4;
            if (bitsPerPixel == 8) {
                const std::size_t paletteIndex = source[sourceIndex];
                if (paletteIndex >= palette.size()) {
                    return false;
                }
                std::copy(palette[paletteIndex].begin(), palette[paletteIndex].end(),
                          image.rgba.begin() + static_cast<std::ptrdiff_t>(targetIndex));
            } else if (bitsPerPixel == 16) {
                const std::uint32_t pixel =
                    static_cast<std::uint32_t>(source[sourceIndex]) |
                    (static_cast<std::uint32_t>(source[sourceIndex + 1]) << 8);
                for (std::size_t channel = 0; channel < colorMasks.size(); ++channel) {
                    const BmpColorMask& colorMask = colorMasks[channel];
                    const std::uint32_t value = (pixel & colorMask.mask) >> colorMask.shift;
                    image.rgba[targetIndex + channel] = static_cast<std::uint8_t>(
                        (value * 255U + colorMask.maximum / 2U) / colorMask.maximum);
                }
                image.rgba[targetIndex + 3] = 255;
            } else {
                image.rgba[targetIndex + 0] = source[sourceIndex + 2];
                image.rgba[targetIndex + 1] = source[sourceIndex + 1];
                image.rgba[targetIndex + 2] = source[sourceIndex + 0];
                image.rgba[targetIndex + 3] = channels == 4 ? source[sourceIndex + 3] : 255;
            }
        }
    }
    return true;
}

bool readDdsImage(const std::filesystem::path& path, Image& image) {
    TraceScope trace("texture", "readDdsImage");
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return false;
    }
    input.seekg(0, std::ios::end);
    const std::streamoff length = input.tellg();
    input.seekg(0, std::ios::beg);
    if (length < 128) {
        return false;
    }
    std::size_t dataSize = 0;
    if (!checkedFileSize(length, dataSize)) {
        return false;
    }
    std::vector<std::uint8_t> data(dataSize);
    input.read(reinterpret_cast<char*>(data.data()), length);
    if (!input || std::string(data.begin(), data.begin() + 4) != "DDS ") {
        return false;
    }
    const std::uint32_t width = readU32(data, 16);
    const std::uint32_t height = readU32(data, 12);
    if (width == 0 || height == 0 ||
        width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
        height > static_cast<std::uint32_t>(std::numeric_limits<int>::max())) {
        return false;
    }
    image.width = static_cast<int>(width);
    image.height = static_cast<int>(height);
    const std::uint32_t pixelFormatFlags = readU32(data, 80);
    const std::string fourCC(data.begin() + 84, data.begin() + 88);
    const bool dxt1 = fourCC == "DXT1";
    const bool dxt2 = fourCC == "DXT2";
    const bool dxt3 = fourCC == "DXT3";
    const bool dxt4 = fourCC == "DXT4";
    const bool dxt5 = fourCC == "DXT5";
    const bool interpolatedAlpha = dxt4 || dxt5;
    const bool premultipliedAlpha = dxt2 || dxt4;
    const std::uint32_t rgbBitCount = readU32(data, 88);
    const std::uint32_t redMask = readU32(data, 92);
    const std::uint32_t greenMask = readU32(data, 96);
    const std::uint32_t blueMask = readU32(data, 100);
    const std::uint32_t alphaMask = readU32(data, 104);
    if ((pixelFormatFlags & 0x2U) != 0 && (pixelFormatFlags & 0x40U) == 0 && rgbBitCount == 8 &&
        alphaMask == 0xffU) {
        std::size_t pixelCount = 0;
        if (!checkedBufferSize(static_cast<std::size_t>(image.width),
                               static_cast<std::size_t>(image.height), 1, pixelCount) ||
            data.size() < 128 + pixelCount) {
            return false;
        }
        std::size_t rgbaSize = 0;
        if (!checkedBufferSize(static_cast<std::size_t>(image.width),
                               static_cast<std::size_t>(image.height), 4, rgbaSize)) {
            return false;
        }
        image.rgba.resize(rgbaSize);
        for (std::size_t pixel = 0; pixel < pixelCount; ++pixel) {
            const std::size_t targetOffset = pixel * 4;
            image.rgba[targetOffset + 0] = 255;
            image.rgba[targetOffset + 1] = 255;
            image.rgba[targetOffset + 2] = 255;
            image.rgba[targetOffset + 3] = data[128 + pixel];
        }
        return true;
    }
    if (!dxt1 && !dxt2 && !dxt3 && !interpolatedAlpha) {
        if ((pixelFormatFlags & 0x40U) == 0 || (rgbBitCount != 24 && rgbBitCount != 32)) {
            return false;
        }
        const std::size_t bytesPerPixel = rgbBitCount / 8;
        std::size_t minimumRowPitch = 0;
        if (!checkedBufferSize(static_cast<std::size_t>(image.width), 1, bytesPerPixel,
                               minimumRowPitch)) {
            return false;
        }
        const std::size_t rowPitch = std::max<std::size_t>(readU32(data, 20), minimumRowPitch);
        if (rowPitch > (std::numeric_limits<std::size_t>::max() - 128) /
                           static_cast<std::size_t>(image.height)) {
            return false;
        }
        const std::size_t requiredSize = 128 + rowPitch * static_cast<std::size_t>(image.height);
        if (data.size() < requiredSize) {
            return false;
        }
        const auto decodeChannel = [](std::uint32_t pixel, std::uint32_t mask,
                                      std::uint8_t fallback) {
            if (mask == 0) {
                return fallback;
            }
            unsigned shift = 0;
            while ((mask & 1U) == 0) {
                mask >>= 1;
                ++shift;
            }
            const std::uint32_t component = (pixel >> shift) & mask;
            return static_cast<std::uint8_t>(
                (static_cast<std::uint64_t>(component) * 255 + mask / 2) / mask);
        };
        std::size_t rgbaSize = 0;
        if (!checkedBufferSize(static_cast<std::size_t>(image.width),
                               static_cast<std::size_t>(image.height), 4, rgbaSize)) {
            return false;
        }
        image.rgba.resize(rgbaSize);
        for (int y = 0; y < image.height; ++y) {
            const std::size_t rowOffset = 128 + static_cast<std::size_t>(y) * rowPitch;
            for (int x = 0; x < image.width; ++x) {
                const std::size_t sourceOffset =
                    rowOffset + static_cast<std::size_t>(x) * bytesPerPixel;
                std::uint32_t pixel = data[sourceOffset] |
                                      (static_cast<std::uint32_t>(data[sourceOffset + 1]) << 8) |
                                      (static_cast<std::uint32_t>(data[sourceOffset + 2]) << 16);
                if (bytesPerPixel == 4) {
                    pixel |= static_cast<std::uint32_t>(data[sourceOffset + 3]) << 24;
                }
                const std::size_t targetOffset =
                    (static_cast<std::size_t>(y) * image.width + x) * 4;
                image.rgba[targetOffset + 0] = decodeChannel(pixel, redMask, 0);
                image.rgba[targetOffset + 1] = decodeChannel(pixel, greenMask, 0);
                image.rgba[targetOffset + 2] = decodeChannel(pixel, blueMask, 0);
                image.rgba[targetOffset + 3] = decodeChannel(pixel, alphaMask, 255);
            }
        }
        return true;
    }
    const std::size_t blocksX = (static_cast<std::size_t>(image.width) + 3) / 4;
    const std::size_t blocksY = (static_cast<std::size_t>(image.height) + 3) / 4;
    const bool explicitAlpha = dxt2 || dxt3;
    const std::size_t blockSize = interpolatedAlpha || explicitAlpha ? 16 : 8;
    if (blocksX > std::numeric_limits<std::size_t>::max() / blocksY ||
        blocksX * blocksY > (std::numeric_limits<std::size_t>::max() - 128) / blockSize) {
        return false;
    }
    const std::size_t requiredSize = 128 + blocksX * blocksY * blockSize;
    if (data.size() < requiredSize) {
        return false;
    }
    std::size_t rgbaSize = 0;
    if (!checkedBufferSize(static_cast<std::size_t>(image.width),
                           static_cast<std::size_t>(image.height), 4, rgbaSize)) {
        return false;
    }
    image.rgba.resize(rgbaSize);
    std::size_t sourceOffset = 128;
    for (std::size_t blockY = 0; blockY < blocksY; ++blockY) {
        for (std::size_t blockX = 0; blockX < blocksX; ++blockX) {
            std::array<std::uint8_t, 8> alphaValues = {};
            std::uint64_t alphaIndices = 0;
            if (explicitAlpha) {
                for (int byte = 0; byte < 8; ++byte) {
                    alphaIndices |= static_cast<std::uint64_t>(data[sourceOffset + byte])
                                    << (8 * byte);
                }
            } else if (interpolatedAlpha) {
                const std::uint8_t alpha0 = data[sourceOffset];
                const std::uint8_t alpha1 = data[sourceOffset + 1];
                alphaValues[0] = alpha0;
                alphaValues[1] = alpha1;
                if (alpha0 > alpha1) {
                    for (int index = 1; index <= 6; ++index) {
                        alphaValues[index + 1] =
                            static_cast<std::uint8_t>(((7 - index) * alpha0 + index * alpha1) / 7);
                    }
                } else {
                    for (int index = 1; index <= 4; ++index) {
                        alphaValues[index + 1] =
                            static_cast<std::uint8_t>(((5 - index) * alpha0 + index * alpha1) / 5);
                    }
                    alphaValues[6] = 0;
                    alphaValues[7] = 255;
                }
                for (int byte = 0; byte < 6; ++byte) {
                    alphaIndices |= static_cast<std::uint64_t>(data[sourceOffset + 2 + byte])
                                    << (8 * byte);
                }
            }
            const std::size_t colorOffset =
                sourceOffset + (interpolatedAlpha || explicitAlpha ? 8 : 0);
            const std::uint16_t color0 = readU16(data, colorOffset);
            const std::uint16_t color1 = readU16(data, colorOffset + 2);
            const std::uint32_t indices = readU32(data, colorOffset + 4);
            sourceOffset += blockSize;
            std::array<std::array<std::uint8_t, 4>, 4> colors = {};
            auto decode565 = [](std::uint16_t value, std::uint8_t* color) {
                color[0] = static_cast<std::uint8_t>(((value >> 11) & 0x1F) * 255 / 31);
                color[1] = static_cast<std::uint8_t>(((value >> 5) & 0x3F) * 255 / 63);
                color[2] = static_cast<std::uint8_t>((value & 0x1F) * 255 / 31);
                color[3] = 255;
            };
            decode565(color0, colors[0].data());
            decode565(color1, colors[1].data());
            if (color0 > color1 || interpolatedAlpha || explicitAlpha) {
                for (int channel = 0; channel < 3; ++channel) {
                    colors[2][channel] = static_cast<std::uint8_t>(
                        (2 * colors[0][channel] + colors[1][channel]) / 3);
                    colors[3][channel] = static_cast<std::uint8_t>(
                        (colors[0][channel] + 2 * colors[1][channel]) / 3);
                }
                colors[2][3] = colors[3][3] = 255;
            } else {
                for (int channel = 0; channel < 3; ++channel) {
                    colors[2][channel] =
                        static_cast<std::uint8_t>((colors[0][channel] + colors[1][channel]) / 2);
                }
                colors[2][3] = 255;
                // BC1/DXT1 defines selector 3 as transparent whenever color0 <= color1.
                // Some OMSI-authored DDS files omit DDPF_ALPHAPIXELS despite using that mode.
                colors[3] = {0, 0, 0, 0};
            }
            for (int row = 0; row < 4; ++row) {
                for (int column = 0; column < 4; ++column) {
                    const std::size_t x = blockX * 4 + static_cast<std::size_t>(column);
                    const std::size_t y = blockY * 4 + static_cast<std::size_t>(row);
                    if (x >= static_cast<std::size_t>(image.width) ||
                        y >= static_cast<std::size_t>(image.height)) {
                        continue;
                    }
                    const std::size_t colorIndex = (indices >> (2 * (row * 4 + column))) & 0x3;
                    const std::size_t pixelIndex = static_cast<std::size_t>(row * 4 + column);
                    const std::size_t target = (y * static_cast<std::size_t>(image.width) + x) * 4;
                    std::copy(colors[colorIndex].begin(), colors[colorIndex].end(),
                              image.rgba.begin() + target);
                    if (explicitAlpha) {
                        image.rgba[target + 3] = static_cast<std::uint8_t>(
                            ((alphaIndices >> (4 * pixelIndex)) & 0xF) * 17);
                    } else if (interpolatedAlpha) {
                        image.rgba[target + 3] =
                            alphaValues[(alphaIndices >> (3 * pixelIndex)) & 0x7];
                    }
                    if (premultipliedAlpha && image.rgba[target + 3] != 0) {
                        for (std::size_t channel = 0; channel < 3; ++channel) {
                            image.rgba[target + channel] = static_cast<std::uint8_t>(std::min(
                                255U, (static_cast<unsigned>(image.rgba[target + channel]) * 255U +
                                       image.rgba[target + 3] / 2U) /
                                          image.rgba[target + 3]));
                        }
                    }
                }
            }
        }
    }
    return true;
}

} // namespace

bool checkedTextureBufferSize(std::size_t width, std::size_t height, std::size_t bytesPerPixel,
                              std::size_t& size) {
    return checkedBufferSize(width, height, bytesPerPixel, size);
}

std::size_t preferredMipLevelForScale(double scale, std::size_t levelCount) {
    if (levelCount <= 1 || !std::isfinite(scale) || scale <= 0.0 || scale >= 1.0) {
        return 0;
    }
    const auto nearestLevel =
        static_cast<std::size_t>(std::max(0L, std::lround(std::log2(1.0 / scale))));
    return std::min(nearestLevel, levelCount - 1);
}

bool TextureLoader::scaleImage(const Image& image, double scale, Image& scaledImage) {
    return scaleImage(image, scale, scaledImage, {});
}

bool TextureLoader::scaleImage(const Image& image, double scale, Image& scaledImage,
                               std::stop_token stop) {
    if (stop.stop_requested()) {
        return false;
    }
    if (!std::isfinite(scale) || scale <= 0.0 || scale > 1.0 || image.width <= 0 ||
        image.height <= 0) {
        return false;
    }
    std::size_t sourceSize = 0;
    if (!checkedBufferSize(static_cast<std::size_t>(image.width),
                           static_cast<std::size_t>(image.height), 4, sourceSize) ||
        image.rgba.size() < sourceSize) {
        return false;
    }
    const int width = std::max(1, static_cast<int>(std::lround(image.width * scale)));
    const int height = std::max(1, static_cast<int>(std::lround(image.height * scale)));
    std::size_t outputSize = 0;
    if (!checkedBufferSize(static_cast<std::size_t>(width), static_cast<std::size_t>(height), 4,
                           outputSize)) {
        return false;
    }

    Image result;
    result.width = width;
    result.height = height;
    result.rgba.resize(outputSize);
    const double scaleX = static_cast<double>(image.width) / width;
    const double scaleY = static_cast<double>(image.height) / height;
    for (int y = 0; y < height; ++y) {
        if (stop.stop_requested()) {
            return false;
        }
        const double sourceTop = y * scaleY;
        const double sourceBottom = (y + 1) * scaleY;
        const int firstSourceY = static_cast<int>(std::floor(sourceTop));
        const int lastSourceY = std::min(image.height, static_cast<int>(std::ceil(sourceBottom)));
        for (int x = 0; x < width; ++x) {
            const double sourceLeft = x * scaleX;
            const double sourceRight = (x + 1) * scaleX;
            const int firstSourceX = static_cast<int>(std::floor(sourceLeft));
            const int lastSourceX = std::min(image.width, static_cast<int>(std::ceil(sourceRight)));
            std::array<double, 4> channels = {};
            for (int sourceY = firstSourceY; sourceY < lastSourceY; ++sourceY) {
                const double overlapY =
                    std::max(0.0, std::min(sourceBottom, sourceY + 1.0) -
                                      std::max(sourceTop, static_cast<double>(sourceY)));
                for (int sourceX = firstSourceX; sourceX < lastSourceX;) {
                    if (stop.stop_requested()) {
                        return false;
                    }
#ifdef OPENBUS_TEXTURE_SCALING_PROBE_HOOKS
                    textureScalingProbeChunk();
#endif
                    const int end = sourceX + std::min(lastSourceX - sourceX, 4096);
                    for (; sourceX < end; ++sourceX) {
                        const double overlapX =
                            std::max(0.0, std::min(sourceRight, sourceX + 1.0) -
                                              std::max(sourceLeft, static_cast<double>(sourceX)));
                        const double weight = overlapX * overlapY;
                        const std::size_t sourceOffset =
                            (static_cast<std::size_t>(sourceY) * image.width + sourceX) * 4;
                        for (std::size_t channel = 0; channel < channels.size(); ++channel) {
                            channels[channel] += image.rgba[sourceOffset + channel] * weight;
                        }
                    }
                }
            }
            const double totalArea = scaleX * scaleY;
            const std::size_t targetOffset = (static_cast<std::size_t>(y) * width + x) * 4;
            for (std::size_t channel = 0; channel < channels.size(); ++channel) {
                result.rgba[targetOffset + channel] = static_cast<std::uint8_t>(
                    std::clamp(std::lround(channels[channel] / totalArea), 0L, 255L));
            }
        }
    }
    if (stop.stop_requested()) {
        return false;
    }
    scaledImage = std::move(result);
    return true;
}

TextureFileFormat TextureLoader::detectFormat(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return TextureFileFormat::Unknown;
    }
    std::array<std::uint8_t, 8> magic = {};
    input.read(reinterpret_cast<char*>(magic.data()), static_cast<std::streamsize>(magic.size()));
    const std::streamsize count = input.gcount();
    if (count >= 2 && magic[0] == 'B' && magic[1] == 'M') {
        return TextureFileFormat::Bmp;
    }
    if (count >= 3 && magic[0] == 0xff && magic[1] == 0xd8 && magic[2] == 0xff) {
        return TextureFileFormat::Jpeg;
    }
    if (count >= 4 && magic[0] == 'D' && magic[1] == 'D' && magic[2] == 'S' && magic[3] == ' ') {
        return TextureFileFormat::Dds;
    }
    constexpr std::array<std::uint8_t, 8> pngMagic = {0x89, 0x50, 0x4e, 0x47,
                                                      0x0d, 0x0a, 0x1a, 0x0a};
    if (count == static_cast<std::streamsize>(pngMagic.size()) && magic == pngMagic) {
        return TextureFileFormat::Png;
    }
    if (count >= 4 && ((magic[0] == 'I' && magic[1] == 'I' && (magic[2] == 42 || magic[2] == 43) &&
                        magic[3] == 0) ||
                       (magic[0] == 'M' && magic[1] == 'M' && magic[2] == 0 &&
                        (magic[3] == 42 || magic[3] == 43)))) {
        return TextureFileFormat::Tiff;
    }
    constexpr std::array<char, 18> tgaMagic = {'T', 'R', 'U', 'E', 'V', 'I', 'S', 'I', 'O',
                                               'N', '-', 'X', 'F', 'I', 'L', 'E', '.', '\0'};
    input.clear();
    input.seekg(-static_cast<std::streamoff>(tgaMagic.size()), std::ios::end);
    std::array<char, 18> footer = {};
    if (input.read(footer.data(), static_cast<std::streamsize>(footer.size())) &&
        footer == tgaMagic) {
        return TextureFileFormat::Tga;
    }
    return TextureFileFormat::Unknown;
}

bool TextureLoader::readImage(const std::filesystem::path& path, Image& image) {
    TraceScope trace("texture", "readImage");
    return readImageWithFormat(path, image, detectFormat(path));
}

bool TextureLoader::readImage(const std::filesystem::path& path, Image& image,
                              TextureFileFormat format) {
    TraceScope trace("texture", "readImage");
    return readImageWithFormat(path, image, format);
}

bool TextureLoader::readImageWithFormat(const std::filesystem::path& path, Image& image,
                                        TextureFileFormat format) {
    static const bool verboseTextureReadLogs =
        parseEnabledFlag(openbus::getEnvironment("OPENBUS_VERBOSE_TEXTURE_READ"));
    if (verboseTextureReadLogs) {
        gameLog.Debug("Reading image from path: " + openbus::pathToUtf8(path));
    }
    const std::string extension = lower(openbus::pathToUtf8(path.extension()));
    switch (format) {
    case TextureFileFormat::Bmp:
        if (extension == ".dds" || extension == ".surf") {
            return readBmpImage(path, image);
        }
        return readStbImage(path, image) || readBmpImage(path, image);
    case TextureFileFormat::Dds:
        return readDdsImage(path, image);
    case TextureFileFormat::Jpeg:
    case TextureFileFormat::Png:
        return readStbImage(path, image);
    case TextureFileFormat::Tga:
        return readTgaImage(path, image);
    case TextureFileFormat::Tiff:
        return readTiffImage(path, image);
    case TextureFileFormat::Unknown:
        break;
    }
    if (extension == ".surf") {
        return readBmpImage(path, image);
    }
    if (extension == ".png" || extension == ".jpg" || extension == ".jpeg" || extension == ".bmp") {
        if (readStbImage(path, image)) {
            return true;
        }
    }
    if (extension == ".dds") {
        return readDdsImage(path, image);
    }
    if (extension == ".tif" || extension == ".tiff") {
        return readTiffImage(path, image);
    }
    if (extension == ".tga") {
        return readTgaImage(path, image);
    }
    if (extension != ".bmp") {
        return false;
    }
    return readBmpImage(path, image);
}

static bool isSafeCompressedDdsHeader(std::span<const char> bytes, std::size_t fileSize) {
    if (bytes.size() < 128 || fileSize > MAX_TEXTURE_BUFFER_BYTES ||
        std::string_view(bytes.data(), 4) != "DDS ") {
        return false;
    }
    const auto readHeaderU32 = [&bytes](std::size_t offset) {
        const auto byte = [&bytes](std::size_t index) {
            return static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[index]));
        };
        return byte(offset) | (byte(offset + 1) << 8) | (byte(offset + 2) << 16) |
               (byte(offset + 3) << 24);
    };
    const std::uint32_t width = readHeaderU32(16);
    const std::uint32_t height = readHeaderU32(12);
    const std::string_view fourCC(bytes.data() + 84, 4);
    const std::uint32_t pixelFlags = readHeaderU32(80);
    const std::uint32_t caps2 = readHeaderU32(112);
    if (width == 0 || height == 0 || (pixelFlags & 0x4U) == 0 ||
        ((pixelFlags & (0x1U | 0x2U | 0x40U | 0x200U | 0x20000U)) != 0 && readHeaderU32(88) != 0) ||
        (caps2 & (0x200U | 0x200000U)) != 0 || (readHeaderU32(8) & 0x800000U) != 0) {
        return false;
    }
    std::size_t blockSize = 0;
    std::size_t layers = 1;
    std::size_t requiredSize = 128;
    if (fourCC == "DX10") {
        if (bytes.size() < 148 || readHeaderU32(132) != 3 || readHeaderU32(140) == 0 ||
            (readHeaderU32(136) & 0x4U) != 0 ||
            (readHeaderU32(140) > 1 && (readHeaderU32(8) & 0x2U) == 0)) {
            return false;
        }
        switch (readHeaderU32(128)) {
        case 71:
        case 72:
        case 80:
        case 81:
            blockSize = 8;
            break;
        case 74:
        case 75:
        case 77:
        case 78:
        case 83:
        case 84:
        case 95:
        case 96:
        case 98:
        case 99:
            blockSize = 16;
            break;
        default:
            return false;
        }
        layers = readHeaderU32(140);
        requiredSize = 148;
    } else {
        blockSize =
            fourCC == "DXT1" || fourCC == "ATI1" || fourCC == "AT1N"
                ? 8
                : (fourCC == "DXT3" || fourCC == "DXT5" || fourCC == "ATI2" || fourCC == "AT2N"
                       ? 16
                       : 0);
    }
    if (blockSize == 0) {
        return false;
    }
    const std::uint32_t flags = readHeaderU32(8);
    const std::uint32_t declaredLevels = readHeaderU32(28);
    const std::size_t levelCount = (flags & 0x20000U) != 0 ? declaredLevels : 1;
    std::size_t maximumLevels = 1;
    for (std::uint32_t dimension = std::max(width, height); dimension > 1; dimension >>= 1U) {
        ++maximumLevels;
    }
    if (levelCount == 0 || levelCount > maximumLevels) {
        return false;
    }
    std::size_t layerSize = 0;
    std::uint32_t levelWidth = width;
    std::uint32_t levelHeight = height;
    for (std::size_t level = 0; level < levelCount; ++level) {
        const std::size_t blocksX = (static_cast<std::size_t>(levelWidth) + 3) / 4;
        const std::size_t blocksY = (static_cast<std::size_t>(levelHeight) + 3) / 4;
        if (blocksX > std::numeric_limits<std::size_t>::max() / blocksY ||
            blocksX * blocksY > std::numeric_limits<std::size_t>::max() / blockSize ||
            layerSize > std::numeric_limits<std::size_t>::max() - blocksX * blocksY * blockSize) {
            return false;
        }
        layerSize += blocksX * blocksY * blockSize;
        levelWidth = std::max(1U, levelWidth / 2);
        levelHeight = std::max(1U, levelHeight / 2);
    }
    return fileSize >= requiredSize && layerSize <= (fileSize - requiredSize) / layers &&
           requiredSize + layerSize * layers == fileSize;
}

bool TextureLoader::isSafeCompressedDds(const std::filesystem::path& path) {
    TraceScope trace("texture", "isSafeCompressedDds");
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input) {
        return false;
    }
    std::size_t size = 0;
    if (!checkedFileSize(input.tellg(), size) || size < 128) {
        return false;
    }
    std::array<char, 148> header{};
    const std::size_t headerSize = std::min(size, header.size());
    input.seekg(0);
    return input.read(header.data(), static_cast<std::streamsize>(headerSize)) &&
           isSafeCompressedDdsHeader(std::span<const char>(header.data(), headerSize), size);
}

bool TextureLoader::isSafeCompressedDds(std::span<const char> bytes) {
    return isSafeCompressedDdsHeader(bytes, bytes.size());
}

bool TextureLoader::isDxt5Dds(const std::filesystem::path& path) {
    TraceScope trace("texture", "isDxt5Dds");
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return false;
    }
    std::array<char, 4> fourCC = {};
    input.seekg(84);
    input.read(fourCC.data(), static_cast<std::streamsize>(fourCC.size()));
    return input && std::string(fourCC.data(), fourCC.size()) == "DXT5";
}

bool TextureLoader::isDdsTextureArray(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return false;
    }
    std::array<std::uint8_t, 128> header = {};
    input.read(reinterpret_cast<char*>(header.data()), static_cast<std::streamsize>(header.size()));
    if (!input || std::string(header.data() + 84, header.data() + 88) != "DX10") {
        return false;
    }
    std::array<std::uint8_t, 20> dx10 = {};
    input.read(reinterpret_cast<char*>(dx10.data()), static_cast<std::streamsize>(dx10.size()));
    if (!input) {
        return false;
    }
    const std::uint32_t arraySize =
        static_cast<std::uint32_t>(dx10[12]) | (static_cast<std::uint32_t>(dx10[13]) << 8) |
        (static_cast<std::uint32_t>(dx10[14]) << 16) | (static_cast<std::uint32_t>(dx10[15]) << 24);
    return arraySize > 1;
}

bool TextureLoader::readDxt5CompressedDds(const std::filesystem::path& path, CompressedDds& image) {
    TraceScope trace("texture", "readDxt5CompressedDds");
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return false;
    }
    input.seekg(0, std::ios::end);
    const std::streamoff length = input.tellg();
    input.seekg(0, std::ios::beg);
    if (length < 128) {
        return false;
    }
    std::size_t dataSize = 0;
    if (!checkedFileSize(length, dataSize)) {
        return false;
    }
    std::vector<std::uint8_t> data(dataSize);
    input.read(reinterpret_cast<char*>(data.data()), length);
    if (!input || std::string(data.begin(), data.begin() + 4) != "DDS " ||
        std::string(data.begin() + 84, data.begin() + 88) != "DXT5") {
        return false;
    }
    const std::uint32_t width = readU32(data, 16);
    const std::uint32_t height = readU32(data, 12);
    const std::uint32_t flags = readU32(data, 8);
    const std::uint32_t declaredLevels = readU32(data, 28);
    const std::size_t levelCount = (flags & 0x20000U) != 0 ? declaredLevels : 1;
    if (width == 0 || height == 0 || levelCount == 0 || levelCount > 32 ||
        width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
        height > static_cast<std::uint32_t>(std::numeric_limits<int>::max())) {
        return false;
    }
    image.width = static_cast<int>(width);
    image.height = static_cast<int>(height);
    image.levels.clear();
    image.levels.reserve(levelCount);
    std::size_t sourceOffset = 128;
    std::size_t totalLevelBytes = 0;
    std::uint32_t levelWidth = width;
    std::uint32_t levelHeight = height;
    for (std::size_t level = 0; level < levelCount; ++level) {
        const std::size_t blocksX = (static_cast<std::size_t>(levelWidth) + 3) / 4;
        const std::size_t blocksY = (static_cast<std::size_t>(levelHeight) + 3) / 4;
        if (blocksX > std::numeric_limits<std::size_t>::max() / blocksY ||
            blocksX * blocksY > std::numeric_limits<std::size_t>::max() / 16) {
            return false;
        }
        const std::size_t levelSize = blocksX * blocksY * 16;
        if (levelSize > MAX_TEXTURE_BUFFER_BYTES ||
            totalLevelBytes > MAX_TEXTURE_BUFFER_BYTES - levelSize) {
            return false;
        }
        totalLevelBytes += levelSize;
        if (sourceOffset > data.size() || levelSize > data.size() - sourceOffset) {
            return false;
        }
        image.levels.emplace_back(data.begin() + sourceOffset,
                                  data.begin() + sourceOffset + levelSize);
        sourceOffset += levelSize;
        levelWidth = std::max(1U, levelWidth / 2);
        levelHeight = std::max(1U, levelHeight / 2);
    }
    return true;
}

} // namespace openbus::rendering
