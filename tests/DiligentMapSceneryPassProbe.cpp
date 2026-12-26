#include "app/map/DiligentMapBridge.h"
#include "render/diligent/DiligentHiZOcclusion.h"

#include <array>
#include <cmath>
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

    openbus::rendering::DiligentLightingParameters mapLighting;
    mapLighting.directionalEnabled = true;
    mapLighting.ambientIntensity = 0.4F;
    mapLighting.diffuseIntensity = 0.5F;
    mapLighting.skyLightIntensity = 0.1F;
    mapLighting.directionalShadowsEnabled = true;
    const auto unlitSceneryLighting =
        openbus::rendering::diligentSceneryLighting(mapLighting, true);
    const auto unchangedSceneryLighting =
        openbus::rendering::diligentSceneryLighting(mapLighting, false);
    if (unlitSceneryLighting.directionalEnabled ||
        unlitSceneryLighting.ambientIntensity != 1.0F ||
        unlitSceneryLighting.diffuseIntensity != 0.0F ||
        unlitSceneryLighting.skyLightIntensity != 0.0F ||
        unlitSceneryLighting.directionalShadowsEnabled ||
        unlitSceneryLighting.weatherFog.density != mapLighting.weatherFog.density ||
        unlitSceneryLighting.weatherBrightness != mapLighting.weatherBrightness ||
        unchangedSceneryLighting.directionalEnabled != mapLighting.directionalEnabled ||
        unchangedSceneryLighting.ambientIntensity != mapLighting.ambientIntensity ||
        unchangedSceneryLighting.diffuseIntensity != mapLighting.diffuseIntensity ||
        unchangedSceneryLighting.skyLightIntensity != mapLighting.skyLightIntensity ||
        unchangedSceneryLighting.directionalShadowsEnabled !=
            mapLighting.directionalShadowsEnabled) {
        std::cerr << "SCO no-map-lighting did not isolate scenery from map lighting\n";
        return 1;
    }

    openbus::rendering::DiligentSceneryBatch depthTestedBatch;
    openbus::rendering::DiligentSceneryBatch noDepthTestBatch;
    noDepthTestBatch.source.batch.noZcheck = true;
    if (!diligentMapSceneryBatchCanUseHiZOcclusion(depthTestedBatch) ||
        diligentMapSceneryBatchCanUseHiZOcclusion(noDepthTestBatch)) {
        std::cerr << "Hi-Z occlusion eligibility ignored scenery noZcheck depth semantics\n";
        return 1;
    }

    std::array<openbus::rendering::DiligentSceneryBatch, 2> transparentBatches{};
    transparentBatches[0].localCenter = {0.0, 0.0, 3.0};
    transparentBatches[1].localCenter = {0.0, 0.0, 1.0};
    std::array<openbus::rendering::DiligentSceneryTreeBatch, 1> transparentTrees{};
    transparentTrees[0].localCenter = {0.0, 0.0, 1.0};
    const std::array<std::size_t, 2> transparentBatchIndices = {0, 1};
    const std::array<std::size_t, 1> transparentTreeIndices = {0};
    const auto transparentSubmissions = openbus::rendering::orderDiligentTransparentScenery(
        transparentBatches, transparentBatchIndices, transparentTrees, transparentTreeIndices,
        openbus::rendering::identityMatrix());
    openbus::rendering::DiligentSceneryTransparentOrderScratch transparentScratch;
    openbus::rendering::orderDiligentTransparentScenery(
        transparentBatches, transparentBatchIndices, transparentTrees, transparentTreeIndices,
        openbus::rendering::identityMatrix(), transparentScratch);
    const std::array<openbus::rendering::DiligentScenerySubmission, 3> expectedSubmissions = {{
        {openbus::rendering::DiligentScenerySubmissionKind::Batch, 1},
        {openbus::rendering::DiligentScenerySubmissionKind::Tree, 0},
        {openbus::rendering::DiligentScenerySubmissionKind::Batch, 0},
    }};
    const std::array<std::size_t, 3> expectedSequences = {1, 2, 0};
    bool transparentOrderMatches =
        transparentSubmissions.size() == expectedSubmissions.size() &&
        transparentScratch.ordered.size() == expectedSubmissions.size();
    for (std::size_t index = 0; transparentOrderMatches && index < expectedSubmissions.size();
         ++index) {
        const auto& expected = expectedSubmissions[index];
        const auto& submission = transparentSubmissions[index];
        const auto& scratchSubmission = transparentScratch.ordered[index];
        transparentOrderMatches =
            submission.kind == expected.kind && submission.index == expected.index &&
            scratchSubmission.sequence == expectedSequences[index] &&
            scratchSubmission.submission.kind == expected.kind &&
            scratchSubmission.submission.index == expected.index;
    }
    if (!transparentOrderMatches) {
        std::cerr << "Transparent scenery ordering did not preserve depth and stable ties\n";
        return 1;
    }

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
    if (isDiligentMapSceneryOpaquePlacementFullyInstanced(false, 1, 0) ||
        !isDiligentMapSceneryOpaquePlacementFullyInstanced(false, 1, 1) ||
        isDiligentMapSceneryOpaquePlacementFullyInstanced(true, 1, 1)) {
        std::cerr << "Opaque placement skipping ignored non-instanced batches or trees\n";
        return 1;
    }
    if (openbus::rendering::diligentSceneryOpaqueDepthTestDisabled(1, true, false) ||
        !openbus::rendering::diligentSceneryOpaqueDepthTestDisabled(0, true, false) ||
        openbus::rendering::diligentSceneryOpaqueDepthTestDisabled(0, true, true)) {
        std::cerr << "Cutout scenery disabled depth testing and became visible through objects\n";
        return 1;
    }
    if (openbus::rendering::diligentSceneryTransparentDepthWrite(2, false, false, false) ||
        openbus::rendering::diligentSceneryTransparentDepthWrite(3, false, false, false) ||
        !openbus::rendering::diligentSceneryTransparentDepthWrite(0, false, false, true) ||
        openbus::rendering::diligentSceneryTransparentDepthWrite(0, true, false, true) ||
        !openbus::rendering::diligentSceneryTransparentDepthWrite(2, false, true, false)) {
        std::cerr << "Transparent scenery depth-write policy hid intersecting glass surfaces\n";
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

    const auto identity = openbus::rendering::identityMatrix();
    const auto testFrustum = openbus::rendering::buildReversedZViewFrustum(identity);
    if (!isDiligentMapScenerySphereVisibleInView(
            testFrustum, identity, 1.0, {0.0, 0.0, 0.5}, 0.1) ||
        isDiligentMapScenerySphereVisibleInView(
            testFrustum, identity, 1.0, {1.5, 0.0, 0.5}, 0.1) ||
        !isDiligentMapScenerySphereVisibleInView(
            testFrustum, identity, 1.0, {1.05, 0.0, 0.5}, 0.1)) {
        std::cerr << "Per-batch frustum culling was not conservative for visible bounds\n";
        return 1;
    }
    DiligentMapSceneryPlacement detailPlacement;
    detailPlacement.motionObjectId = 1;
    detailPlacement.worldPosition = {0.0, 0.0, 0.0};
    detailPlacement.boundingRadius = 1.0;
    auto detailView = identity;
    detailView[14] = -7.0;
    const float ordinaryDetailFade =
        diligentMapSceneryVisibilityFade(detailPlacement, detailView, identity, 0.2);
    detailPlacement.detailFactor = 2.0;
    const float highDetailFade =
        diligentMapSceneryVisibilityFade(detailPlacement, detailView, identity, 0.2);
    detailPlacement.detailFactor = 0.5;
    const float lowDetailFade =
        diligentMapSceneryVisibilityFade(detailPlacement, detailView, identity, 0.2);
    if (!(highDetailFade < ordinaryDetailFade && ordinaryDetailFade < lowDetailFade)) {
        std::cerr << "Model detail factor did not scale the scenery visibility threshold\n";
        return 1;
    }
    const double diagonal = std::sqrt(0.5);
    auto rotatedNonUniformScale = identity;
    rotatedNonUniformScale[0] = diagonal * 2.0;
    rotatedNonUniformScale[1] = diagonal * 2.0;
    rotatedNonUniformScale[4] = -diagonal;
    rotatedNonUniformScale[5] = diagonal;
    if (std::abs(openbus::rendering::maximumLinearTransformScale(rotatedNonUniformScale) - 2.0) >
            1.0e-12 ||
        !isDiligentMapScenerySphereVisibleInView(
        testFrustum, rotatedNonUniformScale, 2.0,
            {diagonal * 1.17 / 2.0, -diagonal * 1.17, 0.5}, 0.1)) {
        std::cerr << "Per-batch culling underestimated rotated non-uniform scale bounds\n";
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

    const std::array<float, 15> reversedDepth = {
        0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F,
        0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F};
    const auto hiZ = openbus::rendering::buildDiligentReversedZHiZ(reversedDepth, 5, 3);
    if (hiZ.size() != 4 || hiZ[1].width != 3 || hiZ[1].height != 2 ||
        hiZ.back().width != 1 || hiZ.back().height != 1) {
        std::cerr << "Reversed-Z Hi-Z pyramid did not preserve odd dimensions\n";
        return 1;
    }
    const openbus::rendering::DiligentHiZBounds hiddenBounds{1, 0, 4, 2, 0.4F};
    if (!openbus::rendering::diligentHiZProvesOccluded(hiddenBounds, hiZ)) {
        std::cerr << "Hi-Z did not cull a bound proven behind opaque depth\n";
        return 1;
    }
    const std::array<float, 15> depthWithHole = {
        0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.2F,
        0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F, 0.75F};
    const auto hiZWithHole = openbus::rendering::buildDiligentReversedZHiZ(depthWithHole, 5, 3);
    if (openbus::rendering::diligentHiZProvesOccluded(hiddenBounds, hiZWithHole)) {
        std::cerr << "Hi-Z culled a bound with a depth-coverage hole\n";
        return 1;
    }
    const openbus::rendering::DiligentHiZBounds visibleBounds{1, 0, 4, 2, 0.8F};
    if (openbus::rendering::diligentHiZProvesOccluded(visibleBounds, hiZ)) {
        std::cerr << "Hi-Z culled a bound that is not behind the opaque depth\n";
        return 1;
    }
    const openbus::rendering::DiligentHiZBounds invalidBounds{4, 0, 6, 2, 0.4F};
    if (openbus::rendering::diligentHiZProvesOccluded(invalidBounds, hiZ)) {
        std::cerr << "Hi-Z did not fail open for out-of-range bounds\n";
        return 1;
    }
    const auto projectedBounds = openbus::rendering::projectDiligentHiZBounds(
        openbus::rendering::identityMatrix(), openbus::rendering::identityMatrix(),
        {0.0, 0.0, 0.5}, 0.1, 100, 100, 0.0);
    if (!projectedBounds || projectedBounds->left > 45 || projectedBounds->top > 45 ||
        projectedBounds->right < 55 || projectedBounds->bottom < 55 ||
        projectedBounds->right - projectedBounds->left > 12 ||
        projectedBounds->bottom - projectedBounds->top > 12 ||
        std::abs(projectedBounds->nearestReversedDepth - 0.6F) > 1.0e-6F) {
        std::cerr << "Projected Hi-Z bounds were not conservative in the simple case\n";
        return 1;
    }
    if (openbus::rendering::projectDiligentHiZBounds(
            openbus::rendering::identityMatrix(), openbus::rendering::identityMatrix(),
            {0.0, 0.0, 0.5}, 0.0, 100, 100, 0.0)) {
        std::cerr << "Projected Hi-Z bounds did not fail open for a zero-radius placement\n";
        return 1;
    }
    if (openbus::rendering::projectDiligentHiZBounds(
            openbus::rendering::identityMatrix(), openbus::rendering::identityMatrix(),
            {0.0, 0.0, 0.05}, 0.1, 100, 100, 0.0)) {
        std::cerr << "Projected Hi-Z bounds did not fail open across the near plane\n";
        return 1;
    }
    return 0;
}
