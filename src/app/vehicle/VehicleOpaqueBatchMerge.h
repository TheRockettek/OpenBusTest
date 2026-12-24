#pragma once

#include "app/vehicle/Vehicle.h"

#include <cstddef>
#include <filesystem>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

namespace openbus::app::vehicle {

inline bool canMergeOpaqueBatches(const Vehicle::Batch& first, const Vehicle::Batch& second) {
    return first.alphaMode == 0 && second.alphaMode == 0 && !first.noZwrite && !second.noZwrite &&
           !first.noZcheck && !second.noZcheck && first.texturePath == second.texturePath &&
           first.textureRoot == second.textureRoot && first.textureName == second.textureName &&
           first.environmentTextureName == second.environmentTextureName &&
           first.environmentStrength == second.environmentStrength &&
           first.environmentMask.name == second.environmentMask.name &&
           first.color == second.color && first.specularColor == second.specularColor &&
           first.emissionColor == second.emissionColor &&
           first.specularPower == second.specularPower && first.textured == second.textured &&
           first.hasNormals == second.hasNormals &&
           first.textureAddressS == second.textureAddressS &&
           first.textureAddressT == second.textureAddressT &&
           first.lightmap.name == second.lightmap.name &&
           first.nightmap.name == second.nightmap.name &&
           first.transmap.name == second.transmap.name &&
           first.bumpmap.name == second.bumpmap.name &&
           first.bumpmapStrength == second.bumpmapStrength &&
           first.interiorLightIndexes == second.interiorLightIndexes &&
           first.lightmapStrengthVariable == second.lightmapStrengthVariable &&
           first.freeTextureName == second.freeTextureName &&
           first.freeTextureVariable == second.freeTextureVariable &&
           first.scriptTextureIndex == second.scriptTextureIndex &&
           first.textTextureIndex == second.textTextureIndex &&
           first.texcoordTransXVariable == second.texcoordTransXVariable &&
           first.texcoordTransYVariable == second.texcoordTransYVariable &&
           first.alphaScaleVariable == second.alphaScaleVariable &&
           first.baseTextureLayer == second.baseTextureLayer &&
           first.textureLayer == second.textureLayer && first.textureChanges.empty() &&
           second.textureChanges.empty();
}

inline bool isMergeableOpaqueBatch(const Vehicle::Batch& batch) {
    return batch.alphaMode == 0 && !batch.noZwrite && !batch.noZcheck &&
           batch.textureChanges.empty();
}

inline std::size_t opaqueBatchHash(const Vehicle::Batch& batch) {
    std::size_t result = 0;
    const auto mix = [&](std::size_t value) {
        result ^= value + static_cast<std::size_t>(0x9e3779b9U) + (result << 6) + (result >> 2);
    };
    mix(std::hash<std::filesystem::path>{}(batch.texturePath));
    mix(std::hash<std::filesystem::path>{}(batch.textureRoot));
    mix(std::hash<std::string>{}(batch.textureName));
    mix(std::hash<std::string>{}(batch.environmentTextureName));
    mix(std::hash<double>{}(batch.environmentStrength));
    for (const auto& color : {batch.color, batch.specularColor, batch.emissionColor}) {
        for (const double value : color) {
            mix(std::hash<double>{}(value));
        }
    }
    mix(std::hash<double>{}(batch.specularPower));
    return result;
}

// Indices remain valid only while existing batches are not reordered, removed, or reconfigured.
class VehicleOpaqueBatchIndex {
  public:
    explicit VehicleOpaqueBatchIndex(std::vector<Vehicle::Batch>& batches) : batches_(batches) {
        for (std::size_t index = 0; index < batches_.size(); ++index) {
            if (isMergeableOpaqueBatch(batches_[index])) {
                candidates_[opaqueBatchHash(batches_[index])].push_back(index);
            }
        }
    }

    void append(Vehicle::Batch batch) {
        if (isMergeableOpaqueBatch(batch)) {
            const auto key = opaqueBatchHash(batch);
            auto& indices = candidates_[key];
            for (const std::size_t index : indices) {
                if (canMergeOpaqueBatches(batches_[index], batch)) {
                    auto& target = batches_[index];
                    target.vertices.insert(target.vertices.end(), batch.vertices.begin(),
                                           batch.vertices.end());
                    target.vertexCount = target.vertices.size();
                    return;
                }
            }
            const auto index = batches_.size();
            batches_.push_back(std::move(batch));
            indices.push_back(index);
            return;
        }
        batches_.push_back(std::move(batch));
    }

  private:
    std::vector<Vehicle::Batch>& batches_;
    std::unordered_map<std::size_t, std::vector<std::size_t>> candidates_;
};

} // namespace openbus::app::vehicle
