#include "map/geometry/MapSceneryPlacement.h"

#include "core/Environment.h"
#include "map/geometry/MapSplineGeometry.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>
#include <unordered_set>

namespace openbus::map {

namespace {

using RotationMatrix = std::array<double, 9>;

RotationMatrix multiplyRotation(const RotationMatrix& left, const RotationMatrix& right) {
    RotationMatrix result = {};
    for (std::size_t column = 0; column < 3; ++column) {
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t inner = 0; inner < 3; ++inner) {
                result[column * 3 + row] += left[inner * 3 + row] * right[column * 3 + inner];
            }
        }
    }
    return result;
}

RotationMatrix rotationX(double degrees) {
    const double radians = degrees * std::numbers::pi / 180.0;
    const double cosine = std::cos(radians);
    const double sine = std::sin(radians);
    return {1.0, 0.0, 0.0, 0.0, cosine, sine, 0.0, -sine, cosine};
}

RotationMatrix rotationY(double degrees) {
    const double radians = degrees * std::numbers::pi / 180.0;
    const double cosine = std::cos(radians);
    const double sine = std::sin(radians);
    return {cosine, 0.0, -sine, 0.0, 1.0, 0.0, sine, 0.0, cosine};
}

RotationMatrix rotationZ(double degrees) {
    const double radians = degrees * std::numbers::pi / 180.0;
    const double cosine = std::cos(radians);
    const double sine = std::sin(radians);
    return {cosine, sine, 0.0, -sine, cosine, 0.0, 0.0, 0.0, 1.0};
}

RotationMatrix mapRotation(const std::array<double, 6>& degrees, std::size_t count) {
    RotationMatrix result = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    const bool hasSplineFrame = count >= 6;
    const std::size_t groups = hasSplineFrame ? 2 : 1;
    for (std::size_t group = 0; group < groups; ++group) {
        const std::size_t offset = group * 3;
        // MapRenderer applies positive pitch/bank for a spline frame, then negative angles for
        // the object's own rotation group. Ordinary scenery has only the latter convention.
        const bool splineFrame = hasSplineFrame && group == 0;
        const double pitchSign = splineFrame ? 1.0 : -1.0;
        const double bankSign = splineFrame ? 1.0 : -1.0;
        const RotationMatrix euler =
            multiplyRotation(multiplyRotation(rotationZ(-degrees[offset]),
                                              rotationY(bankSign * degrees[offset + 2])),
                             rotationX(pitchSign * degrees[offset + 1]));
        result = multiplyRotation(result, euler);
    }
    return result;
}

RotationMatrix poseRotation(const MapSceneryPose& pose) {
    return pose.hasOrientationMatrix ? pose.orientationMatrix
                                     : mapRotation(pose.rotationDegrees, pose.rotationCount);
}

void projectPose(MapSceneryPose& pose, const MapTileTransform& transform) {
    pose.x = transform.originX + (pose.x - transform.originX) * transform.scaleX;
    pose.y = transform.originY + (pose.y - transform.originY) * transform.scaleY;
    if (transform.scaleX == 1.0 && transform.scaleY == 1.0) {
        return;
    }
    pose.orientationMatrix = poseRotation(pose);
    for (std::size_t column = 0; column < 3; ++column) {
        pose.orientationMatrix[column * 3] *= transform.scaleX;
        pose.orientationMatrix[column * 3 + 1] *= transform.scaleY;
    }
    pose.hasOrientationMatrix = true;
}

std::array<double, 3> rotateVector(const RotationMatrix& matrix,
                                   const std::array<double, 3>& vector) {
    return {matrix[0] * vector[0] + matrix[3] * vector[1] + matrix[6] * vector[2],
            matrix[1] * vector[0] + matrix[4] * vector[1] + matrix[7] * vector[2],
            matrix[2] * vector[0] + matrix[5] * vector[1] + matrix[8] * vector[2]};
}

} // namespace

std::optional<MapSceneryPose> placeMapSceneryObject(const MapSceneryPlacement& object, int tileX,
                                                    int tileY, const MapCoordinates& coordinates) {
    if (!object.transformValid) {
        return std::nullopt;
    }
    MapSceneryPose pose;
    pose.x = static_cast<double>(tileX) * coordinates.tileSize + object.localPosition[0];
    pose.y = static_cast<double>(tileY) * coordinates.tileSize + object.localPosition[1];
    pose.z = object.localPosition[2];
    std::copy(object.rotationDegrees.begin(), object.rotationDegrees.end(),
              pose.rotationDegrees.begin());
    pose.rotationCount = object.rotationDegrees.size();
    projectPose(pose, coordinates.tile(tileX, tileY));
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z)) {
        return std::nullopt;
    }
    return pose;
}

bool mapSurfaceHeightFallbackEnabled() {
    constexpr const char* environmentName = "OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK";
    static const bool enabled = [] {
        const char* value = openbus::getEnvironment(environmentName);
        if (value == nullptr || *value == '\0') {
            return true;
        }

        std::string normalized(value);
        std::transform(
            normalized.begin(), normalized.end(), normalized.begin(),
            [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
        if (normalized == "1" || normalized == "true" || normalized == "yes" ||
            normalized == "on") {
            return true;
        }
        if (normalized == "0" || normalized == "false" || normalized == "no" ||
            normalized == "off") {
            return false;
        }
        throw std::invalid_argument(std::string(environmentName) + " must be set to true or false");
    }();
    return enabled;
}

bool mapScenerySurfaceHeightFallbackApplies(double authoredZ, double terrainHeight,
                                            bool absoluteHeight, bool surface,
                                            bool enableSurfaceHeightFallback) {
    constexpr double surfaceHeightMatchToleranceMeters = 0.05;
    constexpr double minimumMeaningfulTerrainHeightMeters = 1.0;
    return enableSurfaceHeightFallback && !absoluteHeight && surface &&
           std::abs(terrainHeight) > minimumMeaningfulTerrainHeightMeters &&
           std::abs(authoredZ - terrainHeight) <= surfaceHeightMatchToleranceMeters;
}

double mapSceneryWorldHeight(double authoredZ, double terrainHeight, bool absoluteHeight,
                             bool surface, bool enableSurfaceHeightFallback) {
    const bool surfaceHeightFallbackApplies = mapScenerySurfaceHeightFallbackApplies(
        authoredZ, terrainHeight, absoluteHeight, surface, enableSurfaceHeightFallback);
    return authoredZ + ((absoluteHeight || surfaceHeightFallbackApplies) ? 0.0 : terrainHeight);
}

std::optional<double> sampleMapTerrainHeight(const TerrainGrid& terrain, double localX,
                                             double localY, double tileSize) {
    if (!std::isfinite(tileSize) || tileSize <= 0.0) {
        throw std::invalid_argument("Terrain tile size must be finite and positive");
    }
    if (terrain.intervals == 0 || !std::isfinite(localX) || !std::isfinite(localY)) {
        return std::nullopt;
    }
    const std::size_t last = terrain.intervals;
    const std::size_t side = last + 1;
    if (terrain.heights.size() < side * side) {
        return std::nullopt;
    }
    const double gridX =
        std::clamp(localX / tileSize * static_cast<double>(last), 0.0, static_cast<double>(last));
    const double gridY =
        std::clamp(localY / tileSize * static_cast<double>(last), 0.0, static_cast<double>(last));
    const std::size_t column = static_cast<std::size_t>(gridX);
    const std::size_t row = static_cast<std::size_t>(gridY);
    const std::size_t nextColumn = std::min(column + 1, last);
    const std::size_t nextRow = std::min(row + 1, last);
    const double fractionX = gridX - static_cast<double>(column);
    const double fractionY = gridY - static_cast<double>(row);
    const auto heightAt = [&](std::size_t sampleRow, std::size_t sampleColumn) {
        return static_cast<double>(terrain.heights[sampleRow * side + sampleColumn]);
    };
    const double lower = std::lerp(heightAt(row, column), heightAt(row, nextColumn), fractionX);
    const double upper =
        std::lerp(heightAt(nextRow, column), heightAt(nextRow, nextColumn), fractionX);
    const double height = std::lerp(lower, upper, fractionY);
    return std::isfinite(height) ? std::optional<double>(height) : std::nullopt;
}

std::optional<std::size_t> mapSceneryAttachmentPointOffset(int attachmentPointNumber,
                                                           std::size_t attachmentPointCount) {
    if (attachmentPointNumber < 0 ||
        static_cast<std::size_t>(attachmentPointNumber) >= attachmentPointCount) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(attachmentPointNumber);
}

std::optional<std::array<double, 3>>
sampleMapTerrainNormal(const TerrainGrid& terrain, double localX, double localY, double tileSize) {
    if (!std::isfinite(tileSize) || tileSize <= 0.0) {
        throw std::invalid_argument("Terrain tile size must be finite and positive");
    }
    if (terrain.intervals == 0 || !std::isfinite(localX) || !std::isfinite(localY)) {
        return std::nullopt;
    }
    const std::size_t last = terrain.intervals;
    const std::size_t side = last + 1;
    if (terrain.heights.size() < side * side) {
        return std::nullopt;
    }
    const double step = tileSize / static_cast<double>(terrain.intervals);
    const double gridX = std::clamp(localX / step, 0.0, static_cast<double>(last));
    const double gridY = std::clamp(localY / step, 0.0, static_cast<double>(last));
    const std::size_t column = std::min(static_cast<std::size_t>(gridX), last - 1);
    const std::size_t row = std::min(static_cast<std::size_t>(gridY), last - 1);
    const double fractionX = gridX - static_cast<double>(column);
    const double fractionY = gridY - static_cast<double>(row);
    const auto heightAt = [&](std::size_t sampleRow, std::size_t sampleColumn) {
        return static_cast<double>(terrain.heights[sampleRow * side + sampleColumn]);
    };
    const double lowerX = heightAt(row, column + 1) - heightAt(row, column);
    const double upperX = heightAt(row + 1, column + 1) - heightAt(row + 1, column);
    const double lowerY = heightAt(row + 1, column) - heightAt(row, column);
    const double upperY = heightAt(row + 1, column + 1) - heightAt(row, column + 1);
    const double dzdx = std::lerp(lowerX, upperX, fractionY) / step;
    const double dzdy = std::lerp(lowerY, upperY, fractionX) / step;
    const double length = std::sqrt(dzdx * dzdx + dzdy * dzdy + 1.0);
    if (!std::isfinite(length) || length <= 1.0e-9) {
        return std::nullopt;
    }
    return std::array<double, 3>{-dzdx / length, -dzdy / length, 1.0 / length};
}

MapSceneryPose composeMapAttachedObjectPose(const MapSceneryPose& parent,
                                            const std::array<double, 3>& attachmentTranslation,
                                            const std::array<double, 3>& attachmentRotationXYZ,
                                            const std::array<double, 3>& childRotationDegrees) {
    const RotationMatrix parentRotation = poseRotation(parent);
    // Scenery [new_attachment] translations share the local X/Y basis of decoded O3D meshes.
    // London TrafficLight_Bracket.o3d extends along local map Y, and its authored CFG-Y mount
    // offset (-0.186 m) lands at that arm's endpoint. Swapping CFG X/Y here moved child lights
    // sideways off the arm and away from the pole's horizontal centerline.
    const std::array<double, 3> mapAttachmentTranslation = {
        attachmentTranslation[0], attachmentTranslation[1], attachmentTranslation[2]};
    const std::array<double, 3> worldOffset =
        rotateVector(parentRotation, mapAttachmentTranslation);

    // Convert CFG attachment rotation axes into map axes as well: CFG x -> map -Y,
    // CFG y -> map +X, and CFG z -> map +Z. OMSI's local attachment rotations use
    // the negative authored angle, matching the scenery model transform convention.
    const RotationMatrix attachmentRotation =
        multiplyRotation(multiplyRotation(rotationZ(-attachmentRotationXYZ[2]),
                                          rotationX(-attachmentRotationXYZ[1])),
                         rotationY(attachmentRotationXYZ[0]));
    const std::array<double, 6> childRotations = {
        childRotationDegrees[0], childRotationDegrees[1], childRotationDegrees[2], 0.0, 0.0, 0.0};

    MapSceneryPose result;
    result.x = parent.x + worldOffset[0];
    result.y = parent.y + worldOffset[1];
    result.z = parent.z + worldOffset[2];
    result.orientationMatrix = multiplyRotation(
        multiplyRotation(parentRotation, attachmentRotation), mapRotation(childRotations, 3));
    result.hasOrientationMatrix = true;
    return result;
}

std::array<double, 3> transformMapSceneryVector(const MapSceneryPose& pose,
                                                const std::array<double, 3>& localVector) {
    return rotateVector(poseRotation(pose), localVector);
}

bool alignMapSceneryPoseToTerrainNormal(MapSceneryPose& pose,
                                        const std::array<double, 3>& terrainNormal) {
    const double length =
        std::sqrt(terrainNormal[0] * terrainNormal[0] + terrainNormal[1] * terrainNormal[1] +
                  terrainNormal[2] * terrainNormal[2]);
    if (!std::isfinite(length) || length <= 1.0e-9) {
        return false;
    }
    const std::array<double, 3> normal = {terrainNormal[0] / length, terrainNormal[1] / length,
                                          terrainNormal[2] / length};
    // The shortest rotation from model-up (0,0,1) to the terrain normal. Terrain normals
    // are expected to point upward; the antiparallel fallback keeps malformed inputs finite.
    const double cosineHalfAngle = std::sqrt(std::max(0.0, (1.0 + normal[2]) * 0.5));
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = cosineHalfAngle;
    if (cosineHalfAngle <= 1.0e-9) {
        qx = 1.0;
    } else {
        const double scale = 0.5 / cosineHalfAngle;
        qx = -normal[1] * scale;
        qy = normal[0] * scale;
    }
    const RotationMatrix align = {1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy + qz * qw),
                                  2.0 * (qx * qz - qy * qw),       2.0 * (qx * qy - qz * qw),
                                  1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz + qx * qw),
                                  2.0 * (qx * qz + qy * qw),       2.0 * (qy * qz - qx * qw),
                                  1.0 - 2.0 * (qx * qx + qy * qy)};
    pose.orientationMatrix = multiplyRotation(align, poseRotation(pose));
    pose.hasOrientationMatrix = true;
    return true;
}

std::size_t selectMapSceneryLod(const std::vector<double>& thresholds, double distance) noexcept {
    if (!std::isfinite(distance) || distance < 0.0) {
        return 0;
    }
    if (thresholds.empty()) {
        return 0;
    }
    std::size_t selected = thresholds.size() - 1;
    for (std::size_t level = 0; level < thresholds.size(); ++level) {
        const double threshold = thresholds[level];
        if (!std::isfinite(threshold)) {
            continue;
        }
        const double boundary = 25.0 / std::max(threshold, 0.001);
        if (distance <= boundary) {
            selected = level;
            break;
        }
    }
    return selected;
}

std::size_t selectMapSceneryLod(const std::vector<double>& thresholds, double distance,
                                std::span<const std::size_t> availableLods) noexcept {
    const std::size_t selected = selectMapSceneryLod(thresholds, distance);
    if (availableLods.empty() ||
        std::find(availableLods.begin(), availableLods.end(), selected) != availableLods.end()) {
        return selected;
    }

    std::size_t closest = availableLods.front();
    const auto indexDistance = [selected](std::size_t index) {
        return index > selected ? index - selected : selected - index;
    };
    for (const std::size_t candidate : availableLods.subspan(1)) {
        const std::size_t candidateDistance = indexDistance(candidate);
        const std::size_t closestDistance = indexDistance(closest);
        if (candidateDistance < closestDistance ||
            (candidateDistance == closestDistance && candidate < closest)) {
            closest = candidate;
        }
    }
    return closest;
}

namespace {

std::uint64_t mixCarparkSeed(std::uint64_t value) noexcept {
    value += 0x9E3779B97F4A7C15ULL;
    value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ULL;
    value = (value ^ (value >> 27)) * 0x94D049BB133111EBULL;
    return value ^ (value >> 31);
}

} // namespace

bool mapSceneryComplexityVisible(std::optional<int> authoredComplexity,
                                 std::optional<int> complexityLimit) noexcept {
    return !complexityLimit.has_value() || !authoredComplexity.has_value() ||
           *authoredComplexity <= *complexityLimit;
}

std::optional<std::size_t> selectMapCarparkVehicle(double occupancyPercent,
                                                   std::size_t candidateCount, int tileX, int tileY,
                                                   int objectId,
                                                   std::uint64_t placementSeed) noexcept {
    if (!std::isfinite(occupancyPercent) || occupancyPercent < 0.0 || occupancyPercent > 100.0 ||
        occupancyPercent == 0.0 || candidateCount == 0) {
        return std::nullopt;
    }

    std::uint64_t seed = mixCarparkSeed(static_cast<std::uint32_t>(tileX));
    seed = mixCarparkSeed(seed ^
                          (static_cast<std::uint64_t>(static_cast<std::uint32_t>(tileY)) << 32));
    seed = mixCarparkSeed(seed ^ static_cast<std::uint32_t>(objectId));
    seed = mixCarparkSeed(seed ^ placementSeed);
    constexpr std::uint64_t probabilityScale = 1'000'000;
    const std::uint64_t occupancyRoll =
        mixCarparkSeed(seed ^ 0xA0761D6478BD642FULL) % probabilityScale;
    const double threshold = occupancyPercent * static_cast<double>(probabilityScale) / 100.0;
    if (static_cast<double>(occupancyRoll) >= threshold) {
        return std::nullopt;
    }

    const std::uint64_t vehicleRoll = mixCarparkSeed(seed ^ 0xE7037ED1A0B428DBULL);
    return static_cast<std::size_t>(vehicleRoll % candidateCount);
}

namespace {

std::vector<MapSceneryPose> placeMapSplineAttachmentImpl(
    const MapSplineAttachment& attachment, const std::vector<MapSplinePlacement>& splines,
    int tileX, int tileY, const MapSplineChainResolver& chainResolver, bool firstPlacementOnly,
    const MapSplineCantWidthResolver& cantWidth, const MapCoordinates& coordinates,
    bool* incompleteChain = nullptr, bool* hasRequestedRows = nullptr) {
    std::vector<MapSceneryPose> placements;
    if (incompleteChain != nullptr) {
        *incompleteChain = false;
    }
    if (hasRequestedRows != nullptr) {
        *hasRequestedRows = false;
    }
    if (!attachment.transformValid || attachment.splineIndex < 0 ||
        static_cast<std::size_t>(attachment.splineIndex) >= splines.size()) {
        return placements;
    }
    const std::size_t ownerIndex = static_cast<std::size_t>(attachment.splineIndex);
    const MapSplinePlacement& owner = splines[ownerIndex];
    if (!owner.geometryValid || owner.length <= 0.0) {
        return placements;
    }
    const double interval = std::max(0.0, attachment.interval);
    const double range = std::max(0.0, attachment.range);
    const double rowCountValue = interval > 0.0 ? std::floor(range / interval) + 1.0 : 1.0;
    const std::size_t rowCount = static_cast<std::size_t>(std::clamp(rowCountValue, 1.0, 4096.0));
    const std::size_t firstRowIndex = attachment.repeater ? attachment.repeaterFirstObjectIndex : 0;
    if (firstRowIndex >= rowCount) {
        return placements;
    }
    if (hasRequestedRows != nullptr) {
        *hasRequestedRows = true;
    }

    const double ownerChainOffset = owner.chainOffsetValid ? owner.chainOffset : 0.0;
    const double lastRequestedDistance =
        attachment.offset[2] + static_cast<double>(rowCount - 1) * interval - ownerChainOffset;
    MapSplinePlacementReference current{owner, tileX, tileY};
    double accumulatedLength = 0.0;
    const auto reportInterruptedChain = [&] {
        if (incompleteChain != nullptr && lastRequestedDistance > accumulatedLength + 1.0e-6) {
            *incompleteChain = true;
        }
    };
    bool backwards = false;
    std::unordered_set<int> visited;
    visited.insert(owner.splineId);

    for (std::size_t segmentCount = 0; segmentCount < 100000; ++segmentCount) {
        const MapSplinePlacement& spline = current.placement;
        if (!spline.geometryValid || spline.length <= 0.0) {
            break;
        }
        const std::optional<double> cantHalfWidth = cantWidth ? cantWidth(spline) : std::nullopt;
        for (std::size_t rowIndex = firstRowIndex; rowIndex < rowCount; ++rowIndex) {
            const double distanceFromChainStart =
                attachment.offset[2] + static_cast<double>(rowIndex) * interval;
            const double distanceOnChainDirection =
                distanceFromChainStart - ownerChainOffset - accumulatedLength;
            if (distanceOnChainDirection < -1.0e-6 ||
                distanceOnChainDirection > spline.length + 1.0e-6 ||
                (segmentCount != 0 && distanceOnChainDirection <= 1.0e-6)) {
                continue;
            }
            const double along = std::clamp(distanceOnChainDirection, 0.0, spline.length);
            const double segmentDistance = backwards ? spline.length - along : along;
            const double segmentOriginX = static_cast<double>(current.tileX) * coordinates.tileSize;
            const double segmentOriginY = static_cast<double>(current.tileY) * coordinates.tileSize;
            const auto center = sampleMapSpline(
                segmentOriginX + spline.localX, segmentOriginY + spline.localY,
                spline.rotationDegrees, spline.length, spline.radius, segmentDistance);
            if (!center) {
                continue;
            }

            const double lateral = backwards ? -attachment.offset[0] : attachment.offset[0];
            const double headingDegrees = center->headingRadians * 180.0 / std::numbers::pi;
            const auto lateralOffset = mapSplineRightOffset(center->headingRadians, lateral);
            // Interpolate against the authored segment length directly; radius only affects
            // the sampled centerline position and heading, not transition progress.
            const double segmentProgress = std::clamp(segmentDistance / spline.length, 0.0, 1.0);
            const double cantPercent =
                spline.cantStart + (spline.cantEnd - spline.cantStart) * segmentProgress;
            const double cantLift = mapSplineCantHeightOffset(lateral, cantPercent, cantHalfWidth);
            const double elevation = mapSplineElevation(
                spline.elevation, spline.length, spline.gradientStart, spline.gradientEnd,
                spline.elevated ? std::optional<double>(spline.heightDelta) : std::nullopt,
                segmentDistance);
            const double pitch =
                attachment.tilt
                    ? std::atan((spline.gradientStart +
                                 (spline.gradientEnd - spline.gradientStart) * segmentProgress) /
                                100.0) *
                          180.0 / std::numbers::pi
                    : 0.0;
            const double bank =
                attachment.tilt && (cantHalfWidth.has_value() || std::abs(lateral) <= 10.0)
                    ? mapSplineCantBankRadians(lateral, cantPercent, cantHalfWidth) * 180.0 /
                          std::numbers::pi
                    : 0.0;
            const double reverseTurn = backwards ? 180.0 : 0.0;
            placements.push_back(
                {center->x + lateralOffset[0],
                 center->y + lateralOffset[1],
                 elevation + attachment.offset[1] + cantLift,
                 {headingDegrees, pitch, bank, attachment.rotationDegrees[0] + reverseTurn,
                  attachment.rotationDegrees[1], attachment.rotationDegrees[2]},
                 6});
            projectPose(placements.back(), coordinates.tile(current.tileX, current.tileY));
            if (firstPlacementOnly) {
                return placements;
            }
        }

        accumulatedLength += spline.length;
        const int nextId = backwards ? spline.previousSplineId : spline.nextSplineId;
        if (nextId == 0) {
            break;
        }
        if (visited.contains(nextId) || !chainResolver) {
            reportInterruptedChain();
            break;
        }
        const std::optional<MapSplinePlacementReference> next = chainResolver(nextId);
        if (!next.has_value() || !next->placement.geometryValid || next->placement.length <= 0.0) {
            reportInterruptedChain();
            break;
        }
        if (next->placement.previousSplineId == spline.splineId) {
            backwards = false;
        } else if (next->placement.nextSplineId == spline.splineId) {
            backwards = true;
        } else {
            reportInterruptedChain();
            break;
        }
        if (segmentCount + 1 == 100000) {
            reportInterruptedChain();
            break;
        }
        visited.insert(nextId);
        current = *next;
    }
    return placements;
}

} // namespace

std::vector<MapSceneryPose> placeMapSplineAttachment(const MapSplineAttachment& attachment,
                                                     const std::vector<MapSplinePlacement>& splines,
                                                     int tileX, int tileY,
                                                     const MapSplineCantWidthResolver& cantWidth,
                                                     const MapCoordinates& coordinates) {
    const MapSplineChainResolver localResolver =
        [&splines, tileX, tileY](int splineId) -> std::optional<MapSplinePlacementReference> {
        const auto found = std::find_if(splines.begin(), splines.end(),
                                        [splineId](const MapSplinePlacement& candidate) {
                                            return candidate.splineId == splineId;
                                        });
        if (found == splines.end()) {
            return std::nullopt;
        }
        return MapSplinePlacementReference{*found, tileX, tileY};
    };
    return placeMapSplineAttachmentImpl(attachment, splines, tileX, tileY, localResolver, false,
                                        cantWidth, coordinates);
}

std::vector<MapSceneryPose> placeMapSplineAttachment(
    const MapSplineAttachment& attachment, const std::vector<MapSplinePlacement>& sourceTileSplines,
    int tileX, int tileY, const MapSplineChainResolver& chainResolver,
    const MapSplineCantWidthResolver& cantWidth, const MapCoordinates& coordinates,
    bool* incompleteChain, bool* hasRequestedRows) {
    return placeMapSplineAttachmentImpl(attachment, sourceTileSplines, tileX, tileY, chainResolver,
                                        false, cantWidth, coordinates, incompleteChain,
                                        hasRequestedRows);
}

std::optional<MapSceneryPose>
placeMapSplineAttachmentParent(const MapSplineAttachment& attachment,
                               const std::vector<MapSplinePlacement>& splines, int tileX, int tileY,
                               const MapSplineCantWidthResolver& cantWidth,
                               const MapCoordinates& coordinates) {
    const std::vector<MapSceneryPose> placements = placeMapSplineAttachmentImpl(
        attachment, splines, tileX, tileY,
        [&splines, tileX, tileY](int splineId) -> std::optional<MapSplinePlacementReference> {
            const auto found = std::find_if(splines.begin(), splines.end(),
                                            [splineId](const MapSplinePlacement& candidate) {
                                                return candidate.splineId == splineId;
                                            });
            if (found == splines.end()) {
                return std::nullopt;
            }
            return MapSplinePlacementReference{*found, tileX, tileY};
        },
        true, cantWidth, coordinates);
    if (placements.empty()) {
        return std::nullopt;
    }
    return placements.front();
}

std::optional<MapSceneryPose> placeMapSplineAttachmentParent(
    const MapSplineAttachment& attachment, const std::vector<MapSplinePlacement>& sourceTileSplines,
    int tileX, int tileY, const MapSplineChainResolver& chainResolver,
    const MapSplineCantWidthResolver& cantWidth, const MapCoordinates& coordinates) {
    const std::vector<MapSceneryPose> placements = placeMapSplineAttachmentImpl(
        attachment, sourceTileSplines, tileX, tileY, chainResolver, true, cantWidth, coordinates);
    if (placements.empty()) {
        return std::nullopt;
    }
    return placements.front();
}

} // namespace openbus::map
