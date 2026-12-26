#pragma once

#include "map/validation/MapAssetValidation.h"
#include "map/baking/MapBakeManifest.h"
#include "map/MapCarparkList.h"
#include "map/MapConfigLoader.h"
#include "assets/ObjLoader.h"
#include "core/Utf8Path.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>


namespace openbus::map_asset_probe_detail {

inline void write(const std::filesystem::path& path, const std::string& content) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!(output << content)) {
        throw std::runtime_error("could not write fixture");
    }
}

inline void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

inline bool hasFinding(const openbus::map::MapAssetValidationReport& report, const std::string& category,
                const std::string& reference) {
    return std::any_of(report.findings.begin(), report.findings.end(), [&](const auto& finding) {
        return finding.category == category &&
               finding.reference.find(reference) != std::string::npos;
    });
}

inline std::string xMesh(const std::string& texture) {
    return "xof 0303txt 0032\nMaterial Surface { 1;1;1;1;; 8; 0;0;0;; 0;0;0;; "
           "TextureFilename { \"" +
           texture +
           "\"; } }\nMesh { 3; 0;0;0;, 1;0;0;, 0;1;0;; 1; 3;0,1,2;; "
           "MeshMaterialList { 1; 1; 0;; { Surface } } }\n";
}

inline std::string pcmWav() {
    std::string bytes = "RIFF";
    const auto append16 = [&](std::uint16_t value) {
        bytes.push_back(static_cast<char>(value & 0xffU));
        bytes.push_back(static_cast<char>(value >> 8));
    };
    const auto append32 = [&](std::uint32_t value) {
        for (unsigned shift = 0; shift < 32; shift += 8) {
            bytes.push_back(static_cast<char>((value >> shift) & 0xffU));
        }
    };
    append32(38);
    bytes.append("WAVEfmt ", 8);
    append32(16);
    append16(1);
    append16(1);
    append32(44100);
    append32(88200);
    append16(2);
    append16(16);
    bytes.append("data", 4);
    append32(2);
    append16(0);
    return bytes;
}

inline std::string onePixelBmp() {
    std::string bytes = "BM";
    const auto append16 = [&](std::uint16_t value) {
        bytes.push_back(static_cast<char>(value & 0xffU));
        bytes.push_back(static_cast<char>(value >> 8));
    };
    const auto append32 = [&](std::uint32_t value) {
        for (unsigned shift = 0; shift < 32; shift += 8) {
            bytes.push_back(static_cast<char>((value >> shift) & 0xffU));
        }
    };
    append32(58);
    append16(0);
    append16(0);
    append32(54);
    append32(40);
    append32(1);
    append32(1);
    append16(1);
    append16(24);
    append32(0);
    append32(4);
    append32(0);
    append32(0);
    append32(0);
    append32(0);
    bytes.append("\0\0\0\0", 4);
    return bytes;
}

inline std::string o3dMesh(std::uint16_t lastIndex = 2) {
    std::string bytes("\x84\x19\x03\x17\x03\x00", 6);
    for (const auto& vertex :
         std::array<std::array<float, 3>, 3>{std::array<float, 3>{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}) {
        for (std::size_t channel = 0; channel < 8; ++channel) {
            const float value = channel < vertex.size() ? vertex[channel] : 0.0F;
            const auto bits = std::bit_cast<std::uint32_t>(value);
            for (unsigned shift = 0; shift < 32; shift += 8) {
                bytes.push_back(static_cast<char>((bits >> shift) & 0xffU));
            }
        }
    }
    bytes.append("\x49\x01\x00\x00\x00\x01\x00", 7);
    bytes.push_back(static_cast<char>(lastIndex & 0xffU));
    bytes.push_back(static_cast<char>(lastIndex >> 8));
    bytes.append(2, '\0');
    return bytes;
}

inline std::string texturedO3dMesh(const std::string& texture) {
    std::string bytes = o3dMesh();
    bytes.append("\x26\x01\x00", 3);
    bytes.append(44, '\0');
    bytes.push_back(static_cast<char>(texture.size()));
    bytes += texture;
    return bytes;
}

} // namespace openbus::map_asset_probe_detail

namespace openbus::map_asset_probe {
openbus::map::MapAssetValidationReport verifyBase(const std::filesystem::path& root);
void verifyScenarios(const std::filesystem::path& root,
                     const openbus::map::MapAssetValidationReport& report);
void run();
} // namespace openbus::map_asset_probe
