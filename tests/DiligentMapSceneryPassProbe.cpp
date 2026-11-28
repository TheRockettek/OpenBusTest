#include "app/DiligentMapBridge.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

int main() {
    using namespace openbus::app;
    using openbus::rendering::DiligentSceneryPass;

    DiligentOpaqueSceneryBatchGroupKey baseGroupKey;
    baseGroupKey.batchIndex = 3;
    baseGroupKey.visibilityFade = 1.0F;
    std::unordered_map<DiligentOpaqueSceneryBatchGroupKey, std::size_t,
                       DiligentOpaqueSceneryBatchGroupKeyHash>
        groupKeys;
    groupKeys.emplace(baseGroupKey, 1);
    if (groupKeys.find(baseGroupKey) == groupKeys.end()) {
        std::cerr << "Identical opaque batch state did not match its instancing group\n";
        return 1;
    }
    DiligentOpaqueSceneryBatchGroupKey changedGroupKey = baseGroupKey;
    changedGroupKey.weatherBrightness = 0.75;
    if (groupKeys.find(changedGroupKey) != groupKeys.end()) {
        std::cerr << "Opaque batch states with different weather did not split groups\n";
        return 1;
    }
    changedGroupKey = baseGroupKey;
    changedGroupKey.sceneryLodIndex = 1;
    if (groupKeys.find(changedGroupKey) != groupKeys.end()) {
        std::cerr << "Opaque batch states with different LODs did not split groups\n";
        return 1;
    }
    changedGroupKey = baseGroupKey;
    changedGroupKey.texcoordOffsetX = 0.25F;
    if (groupKeys.find(changedGroupKey) != groupKeys.end()) {
        std::cerr << "Opaque batch states with different runtime UVs did not split groups\n";
        return 1;
    }

    std::vector<DiligentMapSceneryPlacement> placements(5);
    placements[0].worldPosition[2] = 5.0;
    placements[1].worldPosition[2] = -2.0;
    placements[4].worldPosition[2] = -2.0;

    std::vector<DiligentMapSceneryPreparedPlacement> prepared(placements.size());
    prepared[0].status = DiligentMapSceneryPlacementDrawResult::Status::Submitted;
    prepared[0].eligiblePassMask =
        diligentMapSceneryPassMask(DiligentSceneryPass::Opaque) |
        diligentMapSceneryPassMask(DiligentSceneryPass::Transparent);
    prepared[1].status = DiligentMapSceneryPlacementDrawResult::Status::Submitted;
    prepared[1].eligiblePassMask = diligentMapSceneryPassMask(DiligentSceneryPass::Transparent);
    prepared[2].status = DiligentMapSceneryPlacementDrawResult::Status::Culled;
    prepared[2].eligiblePassMask =
        diligentMapSceneryPassMask(DiligentSceneryPass::Opaque) |
        diligentMapSceneryPassMask(DiligentSceneryPass::Transparent);
    prepared[3].status = DiligentMapSceneryPlacementDrawResult::Status::RuntimeTexturePending;
    prepared[3].eligiblePassMask = diligentMapSceneryPassMask(DiligentSceneryPass::Transparent);
    prepared[4].status = DiligentMapSceneryPlacementDrawResult::Status::Submitted;
    prepared[4].eligiblePassMask =
        diligentMapSceneryPassMask(DiligentSceneryPass::Transparent) |
        diligentMapSceneryPassMask(DiligentSceneryPass::TransmapDepthPrepass);

    std::array<std::vector<std::size_t>, 3> passIndices;
    for (std::size_t index = 0; index < prepared.size(); ++index) {
        appendDiligentMapSceneryPassIndices(passIndices, index, prepared[index]);
    }

    if (passIndices[0] != std::vector<std::size_t>{0} ||
        passIndices[1] != std::vector<std::size_t>{0, 1, 4} ||
        passIndices[2] != std::vector<std::size_t>{4}) {
        std::cerr << "Pass worklists included an ineligible, culled, or pending placement\n";
        return 1;
    }

    const auto transparentOrder = orderDiligentMapSceneryPlacementIndices(
        placements, passIndices[1], openbus::rendering::identityMatrix());
    if (transparentOrder != std::vector<std::size_t>{1, 4, 0}) {
        std::cerr << "Transparent worklist was not depth-sorted with stable ties\n";
        return 1;
    }

    try {
        const std::array<std::size_t, 1> invalidIndex = {placements.size()};
        static_cast<void>(orderDiligentMapSceneryPlacementIndices(
            placements, invalidIndex, openbus::rendering::identityMatrix()));
        std::cerr << "Out-of-range placement index was accepted\n";
        return 1;
    } catch (const std::out_of_range&) {
    } catch (const std::exception& error) {
        std::cerr << "Unexpected exception for an out-of-range placement index: " << error.what()
                  << '\n';
        return 1;
    }
    return 0;
}
