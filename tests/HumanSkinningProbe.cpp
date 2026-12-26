#include "render/human/HumanRig.h"
#include "render/human/HumanMeshGeometry.h"
#include "render/math/MatrixMath.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

#ifdef near
#undef near
#endif

using namespace openbus::rendering;

namespace {

void require(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

bool near(double first, double second) {
    return std::abs(first - second) < 1.0e-6;
}

void runProbe() {
    ParsedObj mesh;
    mesh.positions.resize(4);
    mesh.bones = {{"left", {{0, 0.25F}, {0, 0.25F}, {1, 1.0F}, {9, 1.0F}}},
                  {"right", {{0, 0.75F}, {2, 0.5F}, {3, -1.0F},
                             {3, std::numeric_limits<float>::quiet_NaN()}}},
                  {"unbound", {{9, 1.0F}}}};
    const auto resolved = resolveHumanSkinWeights(mesh, {{"LEFT", -2}, {"right", -3}});
    require(resolved.hasWeights && resolved.invalidRecords == 3 && resolved.unboundBones == 1 &&
                resolved.unweightedVertices == 1 && !hasCompleteHumanSkinWeights(resolved),
            "weight diagnostics did not report invalid and unweighted records");
    require(near(resolved.vertices[0][humanBoneSlotIndex(HumanBoneSlot::LeftUpperLeg)], 0.25) &&
                near(resolved.vertices[0][humanBoneSlotIndex(HumanBoneSlot::RightUpperLeg)], 0.75) &&
                near(resolved.vertices[1][0], 1.0) && near(resolved.vertices[2][1], 1.0) &&
                near(resolved.vertices[3][0], 0.0),
            "duplicate, normalized, or unweighted vertex influences are incorrect");
    const auto conflict = resolveHumanSkinWeights(mesh, {{"left", -2}, {"LEFT", -3}});
    require(conflict.invalidRecords > 0 && !conflict.hasWeights,
            "conflicting bone bindings were accepted");

    constexpr std::array<const char*, HUMAN_BONE_COUNT> omsiBoneNames = {
        "OS_L", "OS_R", "US_L", "US_R", "OA_L", "OA_R", "UA_L",
        "UA_R", "Hip",  "Main", "Head", "Hand_L", "Hand_R",
    };
    ParsedObj omsiMesh;
    omsiMesh.positions.resize(HUMAN_BONE_COUNT);
    std::vector<ModelBoneBinding> omsiBindings;
    for (std::size_t index = 0; index < HUMAN_BONE_COUNT; ++index) {
        omsiMesh.bones.push_back(
            {omsiBoneNames[index], {{static_cast<std::uint32_t>(index), 1.0F}}});
        omsiBindings.push_back(
            {omsiBoneNames[index], -2 - static_cast<int>(index)});
        const auto slot = humanBoneSlotFromOmsiIndex(-2 - static_cast<int>(index));
        require(slot && humanBoneSlotIndex(*slot) == index,
                "OMSI negative bone indices do not map to the expected palette slots");
    }
    const auto omsiLayout = resolveHumanSkinWeights(omsiMesh, omsiBindings);
    require(hasCompleteHumanSkinWeights(omsiLayout),
            "the OMSI 13-bone layout did not resolve completely");
    for (std::size_t index = 0; index < HUMAN_BONE_COUNT; ++index) {
        require(near(omsiLayout.vertices[index][index], 1.0),
                "an OMSI bone name was assigned to the wrong palette slot");
    }
    require(!humanBoneSlotFromOmsiIndex(-1) && !humanBoneSlotFromOmsiIndex(-15),
            "out-of-range OMSI bone indices were accepted");

    ParsedObj aliasMesh;
    aliasMesh.positions.resize(1);
    aliasMesh.bones = {{"left", {{0, 0.2F}, {0, 0.2F}}},
                       {"left_alias", {{0, 0.3F}}},
                       {"right", {{0, 0.5F}}}};
    const auto aliases = resolveHumanSkinWeights(
        aliasMesh, {{"left", -2}, {"left_alias", -2}, {"right", -3}});
    require(hasCompleteHumanSkinWeights(aliases) &&
                near(aliases.vertices[0][humanBoneSlotIndex(HumanBoneSlot::LeftUpperLeg)], 0.5) &&
                near(aliases.vertices[0][humanBoneSlotIndex(HumanBoneSlot::RightUpperLeg)], 0.5),
            "repeated records or multiple named bones sharing a slot were not combined correctly");
    aliasMesh.bones[0].weights[1].weight = 0.4F;
    const auto conflictingWeights = resolveHumanSkinWeights(
        aliasMesh, {{"left", -2}, {"left_alias", -2}, {"right", -3}});
    require(conflictingWeights.invalidRecords == 1 &&
                conflictingWeights.invalidatedVertices == 1 &&
                conflictingWeights.unweightedVertices == 1 &&
                !conflictingWeights.hasWeights,
            "conflicting duplicate weights were not surfaced as invalid");

    ParsedObj partialMesh;
    partialMesh.positions.resize(3);
    partialMesh.bones = {{"left", {{0, 1.0F}, {7, 1.0F}, {1, 0.4F}, {1, 0.6F}}},
                         {"right", {{1, 0.5F}, {2, 1.0F}}}};
    const auto partial = resolveHumanSkinWeights(partialMesh, {{"left", -2}, {"right", -3}});
    require(partial.hasWeights && partial.invalidRecords == 2 &&
                partial.invalidatedVertices == 1 && partial.unweightedVertices == 1 &&
                near(partial.vertices[0][humanBoneSlotIndex(HumanBoneSlot::LeftUpperLeg)], 1.0) &&
                near(partial.vertices[1][humanBoneSlotIndex(HumanBoneSlot::RightUpperLeg)], 0.0) &&
                near(partial.vertices[2][humanBoneSlotIndex(HumanBoneSlot::RightUpperLeg)], 1.0),
            "invalid records discarded unrelated valid weights or retained an ambiguous vertex");
    partialMesh.bones.push_back({"missing", {{2, 1.0F}}});
    const auto unbound = resolveHumanSkinWeights(partialMesh, {{"left", -2}, {"right", -3}});
    require(unbound.unboundBones == 1 && unbound.invalidatedVertices == 2 &&
                near(unbound.vertices[0][humanBoneSlotIndex(HumanBoneSlot::LeftUpperLeg)], 1.0) &&
                near(unbound.vertices[2][humanBoneSlotIndex(HumanBoneSlot::RightUpperLeg)], 0.0),
            "an unbound influence did not invalidate only its affected vertex");

    ParsedObj completeMesh;
    completeMesh.positions.resize(1);
    completeMesh.bones = {{"root", {{0, 1.0F}}}};
    const auto complete = resolveHumanSkinWeights(completeMesh, {{"root", -2}});
    require(hasCompleteHumanSkinWeights(complete),
            "complete skin weights remain eligible for bone animation");

    ParsedObj geometryMesh;
    geometryMesh.positions = {{1.0, 2.0, 3.0}, {3.0, 2.0, 5.0}, {1.0, 4.0, 5.0}};
    geometryMesh.normals = {{0.0, 3.0, 4.0}};
    geometryMesh.texCoords = {{0.25, 0.75}};
    geometryMesh.vertexColors = {{0.2, 0.3, 0.4, 0.5}};
    geometryMesh.materials["body"].materialIndex = 7;
    geometryMesh.triangles = {
        {{{{1, 1, 1}, {2, 0, 0}, {3, 0, 0}}}, "body"},
        {{{{3, 0, 0}, {1, 1, 1}, {2, 0, 0}}}, "missing"},
        {{{{0, 0, 0}, {4, 0, 0}, {-1, 0, 0}}}, "invalid"}};
    ParsedObj boundsMesh = geometryMesh;
    boundsMesh.positions.push_back({1000.0, -1000.0, 2000.0});
    boundsMesh.triangles.back().indices[1].position = 5;
    const auto renderableBounds = humanRenderablePositionBounds(boundsMesh);
    require(renderableBounds.has_value(),
            "human mesh bounds were absent for a mesh with renderable triangles");
    require(near(renderableBounds->minimum[0], 1.0) &&
                near(renderableBounds->minimum[1], 2.0) &&
                near(renderableBounds->minimum[2], 3.0) &&
                near(renderableBounds->maximum[0], 3.0) &&
                near(renderableBounds->maximum[1], 4.0) &&
                near(renderableBounds->maximum[2], 5.0),
            "unused OBJ positions changed production human normalization bounds");
    const double normalizationHeight = 1.75;
    const double normalizationScale =
        normalizationHeight / (renderableBounds->maximum[2] - renderableBounds->minimum[2]);
    const auto normalizedBoundsGeometry = prepareHumanMeshGeometry(
        boundsMesh, HumanSkinWeights{}, HumanJoints{}, false, normalizationHeight,
        normalizationScale,
        {(renderableBounds->minimum[0] + renderableBounds->maximum[0]) * 0.5,
         (renderableBounds->minimum[1] + renderableBounds->maximum[1]) * 0.5},
        renderableBounds->minimum[2]);
    double normalizedMaximumZ = 0.0;
    for (const auto& [materialIndex, vertices] : normalizedBoundsGeometry.verticesByMaterial) {
        static_cast<void>(materialIndex);
        for (const ModelVertex& vertex : vertices) {
            normalizedMaximumZ = std::max(normalizedMaximumZ, static_cast<double>(vertex.z));
        }
    }
    require(near(normalizedMaximumZ, normalizationHeight),
            "production human normalization did not match configured height");
    HumanSkinWeights geometrySkin;
    geometrySkin.hasWeights = true;
    geometrySkin.vertices.resize(3);
    geometrySkin.vertices[0][0] = 1.0F;
    geometrySkin.vertices[1][1] = 1.0F;
    HumanGaitParameters geometryGait;
    const auto geometry = prepareHumanMeshGeometry(
        geometryMesh, geometrySkin, approximateHumanJoints(geometryGait), true, 2.0, 0.5,
        {2.0, 3.0}, 3.0);
    require(geometry.verticesByMaterial.size() == 2 &&
                geometry.verticesByMaterial.at(7).size() == 3 &&
                geometry.verticesByMaterial.at(0).size() == 3,
            "human material grouping or invalid index handling changed");
    const auto& first = geometry.verticesByMaterial.at(7)[0];
    const auto& second = geometry.verticesByMaterial.at(7)[1];
    require(near(first.x, -0.5) && near(first.y, -0.5) && near(first.z, 0.0) &&
                near(first.u, 0.25) && near(first.v, 0.25) && near(first.ny, 0.6) &&
                near(first.nz, 0.8) && near(first.r, 0.2) && near(first.a, 0.5) &&
                near(second.r, 1.0) && near(second.nz, 1.0),
            "human coordinates, texture coordinates, normals, or color defaults changed");
    require(geometry.weightsByMaterial.at(7)[1][1] == 1.0F &&
                geometry.weightsByMaterial.at(0)[1][0] == 1.0F &&
                geometry.weightsByMaterial.at(7)[2] ==
                    inferHumanSkinWeights({-0.5, 0.5, 1.0}, approximateHumanJoints(geometryGait),
                                          2.0) &&
                geometry.seatedWeightsByMaterial.at(7)[0][0] == 1.0F &&
                geometry.seatedWeightsByMaterial.at(7)[2] ==
                    inferHumanSkinWeights({-0.5, 0.5, 1.0}, approximateHumanJoints(geometryGait),
                                          2.0),
            "human expanded or inferred weights lost source-position alignment");
    const auto unweightedGeometry = prepareHumanMeshGeometry(
        geometryMesh, HumanSkinWeights{}, approximateHumanJoints(geometryGait), true, 2.0, 0.5,
        {2.0, 3.0}, 3.0);
    require(unweightedGeometry.weightsByMaterial.empty() &&
                unweightedGeometry.seatedWeightsByMaterial.at(7).size() == 3 &&
                unweightedGeometry.seatedWeightsByMaterial.at(7)[0] ==
                    inferHumanSkinWeights({-0.5, -0.5, 0.0}, approximateHumanJoints(geometryGait),
                                          2.0),
            "human geometry did not infer seated weights for an unweighted mesh");
    ParsedObj seamMesh;
    seamMesh.positions = {{0.1, 0.0, 0.2}, {0.1, 0.0, 0.2}, {0.2, 0.0, 0.3}};
    seamMesh.triangles = {{{{{1, 0, 0}, {2, 0, 0}, {3, 0, 0}}}, "body"}};
    HumanSkinWeights seamSkin;
    seamSkin.hasWeights = true;
    seamSkin.vertices.resize(3);
    seamSkin.vertices[0][humanBoneSlotIndex(HumanBoneSlot::RightUpperLeg)] = 1.0F;
    seamSkin.vertices[2][humanBoneSlotIndex(HumanBoneSlot::RightUpperLeg)] = 1.0F;
    HumanGaitParameters seamGait;
    seamGait.heightMeters = 2.0;
    const auto seamGeometry =
        prepareHumanMeshGeometry(seamMesh, seamSkin, approximateHumanJoints(seamGait), true, 2.0,
                                 1.0, {0.0, 0.0}, 0.0);
    const auto& seamWeights = seamGeometry.weightsByMaterial.at(0);
    require(seamWeights[0] == seamWeights[1] &&
                seamWeights[0] == inferHumanSkinWeights({0.1, 0.0, 0.2},
                                                        approximateHumanJoints(seamGait), 2.0) &&
                seamWeights[2][humanBoneSlotIndex(HumanBoneSlot::RightUpperLeg)] == 1.0F,
            "inferred weights tore a coincident seam or replaced unrelated authored weights");
    const auto authoredGeometry = prepareHumanMeshGeometry(
        geometryMesh, geometrySkin, HumanJoints{}, false, 2.0, 0.5, {2.0, 3.0}, 3.0);
    require(authoredGeometry.seatedWeightsByMaterial.empty() &&
                authoredGeometry.weightsByMaterial.at(7).size() == 3,
            "human geometry unnecessarily generated seated weights for authored geometry");
    geometrySkin.vertices.pop_back();
    bool mismatchedGeometryWeightsRejected = false;
    try {
        (void)prepareHumanMeshGeometry(geometryMesh, geometrySkin, HumanJoints{}, false, 2.0,
                                       0.5, {2.0, 3.0}, 3.0);
    } catch (const std::invalid_argument&) {
        mismatchedGeometryWeightsRejected = true;
    }
    require(mismatchedGeometryWeightsRejected,
            "human geometry accepted mismatched source-position weights");

    openbus::config::HumanConfig config;
    config.numericRecords.push_back({"links",
                                     {},
                                     {0.1, -0.02, 0.9, 0.12, -0.03, 0.5, -0.04, 1.0,
                                      0.16, -0.02, 1.35, 0.4, -0.05, 1.3, -0.01, 1.5,
                                      0.65, -0.05, 1.25, 0.75, -0.04, 1.2},
                                     true});
    const auto joints = makeHumanJoints(config);
    require(joints && near(joints->hip[1], -0.02) && near(joints->elbow[1], -0.05) &&
                near(joints->hand[0], 0.65) && near(joints->neck[2], 1.5),
            "full authored joint coordinates were not preserved");
    const auto normalizedJoints = normalizeHumanJoints(*joints, 2.0, {0.05, 0.1}, 0.2);
    require(near(normalizedJoints.symmetryCenterX, -0.1) &&
                near(normalizedJoints.shoulder[0], 0.22) &&
                near(normalizedJoints.shoulder[1], -0.24) &&
                near(normalizedJoints.shoulder[2], 2.3) &&
                near(normalizedJoints.neck[0], -0.1),
            "authored joints did not follow the mesh normalization");
    HumanGaitParameters symmetricGait;
    symmetricGait.upperArmBetaDegrees = 90.0;
    const auto symmetricPose = makeHumanBonePalette(normalizedJoints, symmetricGait);
    const auto leftShoulderPoint = transformPoint(
        symmetricPose[humanBoneSlotIndex(HumanBoneSlot::LeftUpperArm)],
        {normalizedJoints.symmetryCenterX -
             (normalizedJoints.shoulder[0] - normalizedJoints.symmetryCenterX) - 0.2,
         normalizedJoints.shoulder[1], normalizedJoints.shoulder[2], 1.0});
    require(near(leftShoulderPoint[0],
                 normalizedJoints.symmetryCenterX -
                     (normalizedJoints.shoulder[0] - normalizedJoints.symmetryCenterX)) &&
                near(leftShoulderPoint[2], normalizedJoints.shoulder[2] - 0.2),
            "normalized left shoulder did not mirror about the shifted model center");
    HumanGaitParameters gait;
    gait.upperArmBetaDegrees = 0.0;
    const auto bind = makeHumanBonePalette(*joints, gait);
    for (const auto& matrix : bind) {
        const auto actual = transformPoint(matrix, {0.2, 0.3, 0.4, 1.0});
        require(near(actual[0], 0.2) && near(actual[1], 0.3) && near(actual[2], 0.4),
                "zero-angle bind pose was not identity");
    }
    gait.upperArmBetaDegrees = 90.0;
    const auto standing = makeHumanBonePalette(*joints, gait);
    const auto rightArm =
        transformPoint(standing[5], {joints->shoulder[0] + 0.2, joints->shoulder[1],
                                     joints->shoulder[2], 1.0});
    const auto leftArm =
        transformPoint(standing[4], {-joints->shoulder[0] - 0.2, joints->shoulder[1],
                                     joints->shoulder[2], 1.0});
    require(near(rightArm[0], joints->shoulder[0]) &&
                near(leftArm[0], -joints->shoulder[0]) &&
                near(rightArm[2], joints->shoulder[2] - 0.2) &&
                near(leftArm[2], joints->shoulder[2] - 0.2),
            "stationary arm lowering was not symmetric about authored shoulders");
    gait.phaseRadians = std::numbers::pi / 2.0;
    gait.weight = 1.0;
    const auto walking = makeHumanBonePalette(*joints, gait);
    const auto leftLeg = transformPoint(walking[0], {-0.1, -0.02, 0.6, 1.0});
    const auto rightLeg = transformPoint(walking[1], {0.1, -0.02, 0.6, 1.0});
    require((leftLeg[1] + 0.02) * (rightLeg[1] + 0.02) < 0.0,
            "walking legs did not swing in opposite directions");
    gait.hipSway = 2.0;
    for (const double phase : {0.0, std::numbers::pi / 2.0, std::numbers::pi,
                               3.0 * std::numbers::pi / 2.0}) {
        gait.phaseRadians = phase;
        const auto stableWalking = makeHumanBonePalette(*joints, gait);
        const auto pelvis = transformPoint(stableWalking[humanBoneSlotIndex(HumanBoneSlot::Hip)],
                                           {0.0, joints->hip[1], joints->hip[2] + 0.5, 1.0});
        require(near(pelvis[0], 0.0) && near(pelvis[1], joints->hip[1]) &&
                    near(pelvis[2], joints->hip[2] + 0.5),
                "walking hip motion tilted the torso sideways");
    }

    gait.weight = 0.0;
    gait.upperArmBetaDegrees = 0.0;
    const auto standingWithoutSeat = makeHumanBonePalette(*joints, gait);
    const auto standingWithSeat = makeHumanBonePalette(*joints, gait, 0.0);
    require(standingWithoutSeat == standingWithSeat,
            "zero seated fraction preserves the existing standing palette");
    const auto seated = makeHumanBonePalette(*joints, gait, 1.0);
    for (std::size_t side = 0; side < 2; ++side) {
        const double x = side == 0 ? -joints->knee[0] : joints->knee[0];
        const auto knee = transformPoint(
            seated[side], {x, joints->knee[1], joints->knee[2], 1.0});
        require(near(knee[2], joints->hip[2] + joints->knee[1] - joints->hip[1]) &&
                    near(knee[1], joints->hip[1] + joints->hip[2] - joints->knee[2]),
                "seated thighs point forward and remain attached at the hip");
        const auto ankle = transformPoint(
            seated[2 + side], {x, joints->knee[1], joints->knee[2] - 0.4, 1.0});
        require(near(ankle[1], knee[1]) && near(ankle[2], knee[2] - 0.4),
                "seated lower legs hang vertically from the knees");
    }
    require(near(humanSeatAnchorOffset(0.45, *joints, 1.0), 0.45 - joints->hip[2]) &&
                near(humanSeatAnchorOffset(0.45, *joints, 0.5),
                     (0.45 - joints->hip[2]) * 0.5) &&
                near(humanSeatAnchorOffset(0.45, *joints, 0.0), 0.0),
            "seated hips align with the cushion while the transition remains continuous");
    require(near(humanConfiguredSeatHeightOffset(0.75, *joints, 1.0),
                 joints->hip[2] - 0.75) &&
                humanConfiguredSeatHeightOffset(0.65, *joints, 1.0) >
                    humanConfiguredSeatHeightOffset(0.75, *joints, 1.0) &&
                near(humanConfiguredSeatHeightOffset(0.65, *joints, 0.5),
                     (joints->hip[2] - 0.65) * 0.5) &&
                near(humanConfiguredSeatHeightOffset(0.65, *joints, 0.0), 0.0),
            "lower human seat heights raise the passenger through the seated transition");
    const auto halfway = makeHumanBonePalette(*joints, gait, 0.5);
    const auto halfwayKnee = transformPoint(
        halfway[1], {joints->knee[0], joints->knee[1], joints->knee[2], 1.0});
    require(halfwayKnee[1] > joints->knee[1] && halfwayKnee[2] < joints->hip[2],
            "sitting transition bends the thigh gradually");

    const auto legWeights = inferHumanSkinWeights({0.1, 0.0, 0.2}, *joints, 1.7);
    const auto bodyWeights = inferHumanSkinWeights({0.0, 0.0, 1.1}, *joints, 1.7);
    const auto armWeights = inferHumanSkinWeights({0.6, 0.0, 1.3}, *joints, 1.7);
    const auto upperArmWeights = inferHumanSkinWeights({0.2, -0.03, 1.34}, *joints, 1.7);
    const auto headWeights = inferHumanSkinWeights({0.0, 0.0, 1.6}, *joints, 1.7);
    require(near(legWeights[humanBoneSlotIndex(HumanBoneSlot::RightLowerLeg)], 1.0) &&
                near(bodyWeights[humanBoneSlotIndex(HumanBoneSlot::Main)], 1.0) &&
                armWeights[humanBoneSlotIndex(HumanBoneSlot::RightLowerArm)] > 0.99F,
            "fallback skinning assigns legs, chest and lower arms to their respective bones");
    require(upperArmWeights[humanBoneSlotIndex(HumanBoneSlot::RightUpperArm)] > 0.99F &&
                headWeights[humanBoneSlotIndex(HumanBoneSlot::Head)] > 0.99F,
            "fallback skinning animates upper arms and head separately from the pelvis");
    const auto blendedWeights = inferHumanSkinWeights({-0.1, 0.0, joints->hip[2]}, *joints, 1.7);
    double weightSum = 0.0;
    for (const float value : blendedWeights) {
        require(value >= 0.0F, "inferred skin weights must not be negative");
        weightSum += value;
    }
    require(near(weightSum, 1.0) &&
                blendedWeights[humanBoneSlotIndex(HumanBoneSlot::LeftUpperLeg)] > 0.0F &&
                blendedWeights[humanBoneSlotIndex(HumanBoneSlot::Hip)] > 0.0F,
            "inferred hip weights blend continuously and sum to one");
    bool invalidHeightRejected = false;
    try {
        (void)inferHumanSkinWeights({}, *joints, 0.0);
    } catch (const std::invalid_argument&) {
        invalidHeightRejected = true;
    }
    require(invalidHeightRejected, "fallback skinning rejects invalid model height");
}

} // namespace

int main() {
    try {
        runProbe();
    } catch (const std::exception& error) {
        std::cerr << "Human skinning probe: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
