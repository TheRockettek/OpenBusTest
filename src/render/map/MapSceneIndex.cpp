#include "render/map/MapSceneLoader.h"

#include "core/Utf8Path.h"
#include "map/geometry/MapSceneryGeometry.h"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace openbus::rendering {

void MapSceneLoader::resolveTrafficLightVariableParents() {
    std::unordered_map<int, const Impl::SceneryScriptState*> statesByObjectId;
    std::unordered_set<int> ambiguousStateObjectIds = ambiguousMapObjectIds;
    for (const std::unique_ptr<Impl::SceneryScriptState>& scriptState :
         impl_->sceneryScriptStates) {
        if (!scriptState->mapObjectId.has_value() ||
            ambiguousStateObjectIds.contains(*scriptState->mapObjectId)) {
            continue;
        }
        const auto [existing, inserted] =
            statesByObjectId.try_emplace(*scriptState->mapObjectId, scriptState.get());
        if (!inserted) {
            statesByObjectId.erase(existing);
            ambiguousStateObjectIds.insert(*scriptState->mapObjectId);
        }
    }

    for (const std::unique_ptr<Impl::SceneryScriptState>& scriptState :
         impl_->sceneryScriptStates) {
        const bool resolveInheritedTrafficHead = scriptState->trafficLightModel &&
                                                 scriptState->variableParentId.has_value() &&
                                                 scriptState->trafficSignalsByLightIndex.empty();
        if (resolveInheritedTrafficHead) {
            // SCO paths can arrive in later tile-content updates, so earlier matches are
            // provisional.
            scriptState->trafficSignal.reset();
            scriptState->resolvedSignalParentObjectId = scriptState->variableParentId;
        } else if (scriptState->trafficSignal.has_value() ||
                   !scriptState->variableParentId.has_value()) {
            continue;
        }
        std::optional<int> parentObjectId = scriptState->variableParentId;
        std::vector<int> parentChain;
        std::unordered_set<int> visitedParentIds;
        while (parentObjectId.has_value() && visitedParentIds.insert(*parentObjectId).second &&
               !ambiguousStateObjectIds.contains(*parentObjectId)) {
            parentChain.push_back(*parentObjectId);
            const auto parentState = statesByObjectId.find(*parentObjectId);
            if (parentState != statesByObjectId.end()) {
                const auto& parentSchedules = parentState->second->trafficSignalsByLightIndex;
                if (parentSchedules.empty() && parentState->second->trafficSignal.has_value()) {
                    scriptState->trafficSignal = parentState->second->trafficSignal;
                } else if (parentSchedules.size() == 1) {
                    scriptState->trafficSignal = parentSchedules.begin()->second;
                } else {
                    for (const std::string& label : scriptState->placementLabels) {
                        int lightIndex = -1;
                        const auto [end, error] =
                            std::from_chars(label.data(), label.data() + label.size(), lightIndex);
                        if (error != std::errc{} || end != label.data() + label.size() ||
                            lightIndex < 0) {
                            continue;
                        }
                        const auto schedule =
                            parentSchedules.find(static_cast<std::size_t>(lightIndex));
                        if (schedule != parentSchedules.end()) {
                            scriptState->trafficSignal = schedule->second;
                            break;
                        }
                    }
                }
                if (scriptState->trafficSignal.has_value()) {
                    scriptState->resolvedSignalParentObjectId = *parentObjectId;
                    break;
                }
                if (!parentSchedules.empty()) {
                    break;
                }
            }

            const auto attachedParent = attachedObjectsById.find(*parentObjectId);
            if (attachedParent != attachedObjectsById.end()) {
                parentObjectId = attachedParent->second.parentId;
            } else {
                const auto variableParent = mapObjectVariableParentsById.find(*parentObjectId);
                parentObjectId = variableParent == mapObjectVariableParentsById.end()
                                     ? std::nullopt
                                     : std::optional<int>(variableParent->second);
            }
        }
        if (!scriptState->trafficSignal.has_value() &&
            (scriptState->trafficLightModel || scriptState->variableParentId.has_value())) {
            constexpr double maxSignalHeadPathDistanceMeters = 30.0;
            constexpr double ambiguousSignalPathDistanceMeters = 1.0;
            struct NearbySignalPath {
                const TrafficPathDebugSegment* segment = nullptr;
                double distanceSquared = std::numeric_limits<double>::infinity();
            };
            std::vector<NearbySignalPath> nearbySignalPaths;
            for (const TrafficPathDebugSegment& segment : impl_->sceneryTrafficPathSegments) {
                if (!segment.trafficSignal.has_value() ||
                    segment.pathTypeCode != openbus::map::MAP_SPLINE_PATH_TYPE_ROAD ||
                    segment.points.size() < 2) {
                    continue;
                }
                double distanceSquared = std::numeric_limits<double>::infinity();
                for (std::size_t pointIndex = 1; pointIndex < segment.points.size(); ++pointIndex) {
                    const auto& start = segment.points[pointIndex - 1];
                    const auto& end = segment.points[pointIndex];
                    const double dx = end[0] - start[0];
                    const double dy = end[1] - start[1];
                    const double lengthSquared = dx * dx + dy * dy;
                    const double projection =
                        lengthSquared > 1.0e-12
                            ? std::clamp(((scriptState->worldPosition[0] - start[0]) * dx +
                                          (scriptState->worldPosition[1] - start[1]) * dy) /
                                             lengthSquared,
                                         0.0, 1.0)
                            : 0.0;
                    const double offsetX =
                        scriptState->worldPosition[0] - start[0] - projection * dx;
                    const double offsetY =
                        scriptState->worldPosition[1] - start[1] - projection * dy;
                    distanceSquared =
                        std::min(distanceSquared, offsetX * offsetX + offsetY * offsetY);
                }
                nearbySignalPaths.push_back({&segment, distanceSquared});
            }
            const auto belongsToParentChain = [&](const TrafficPathDebugSegment& segment) {
                return segment.mapObjectId.has_value() &&
                       std::find(parentChain.begin(), parentChain.end(), *segment.mapObjectId) !=
                           parentChain.end();
            };
            const bool hasParentOwnedSignalPaths =
                std::any_of(nearbySignalPaths.begin(), nearbySignalPaths.end(),
                            [&](const NearbySignalPath& candidate) {
                                return belongsToParentChain(*candidate.segment);
                            });
            if (hasParentOwnedSignalPaths) {
                std::erase_if(nearbySignalPaths, [&](const NearbySignalPath& candidate) {
                    return !belongsToParentChain(*candidate.segment);
                });
            }
            std::sort(nearbySignalPaths.begin(), nearbySignalPaths.end(),
                      [](const NearbySignalPath& first, const NearbySignalPath& second) {
                          return first.distanceSquared < second.distanceSquared;
                      });
            if (!nearbySignalPaths.empty() &&
                (hasParentOwnedSignalPaths ||
                 nearbySignalPaths.front().distanceSquared <=
                     maxSignalHeadPathDistanceMeters * maxSignalHeadPathDistanceMeters)) {
                const TrafficPathDebugSegment& nearest = *nearbySignalPaths.front().segment;
                const auto sameSignal = [&](const TrafficPathDebugSegment& candidate) {
                    const auto& nearestSignal = *nearest.trafficSignal;
                    const auto& candidateSignal = *candidate.trafficSignal;
                    return nearestSignal.lightIndex == candidateSignal.lightIndex &&
                           ((nearestSignal.controller != nullptr &&
                             nearestSignal.controller == candidateSignal.controller) ||
                            (nearestSignal.controller == nullptr &&
                             candidateSignal.controller == nullptr &&
                             nearest.mapObjectId == candidate.mapObjectId));
                };
                const double nearestDistance = std::sqrt(nearbySignalPaths.front().distanceSquared);
                bool ambiguous = false;
                for (std::size_t index = 1; index < nearbySignalPaths.size(); ++index) {
                    const NearbySignalPath& candidate = nearbySignalPaths[index];
                    if (std::sqrt(candidate.distanceSquared) - nearestDistance >=
                        ambiguousSignalPathDistanceMeters) {
                        break;
                    }
                    if (!sameSignal(*candidate.segment)) {
                        ambiguous = true;
                        break;
                    }
                }
                if (!ambiguous) {
                    scriptState->trafficSignal = nearest.trafficSignal;
                    scriptState->resolvedSignalParentObjectId = nearest.mapObjectId;
                }
            }
        }
        if (!scriptState->trafficSignal.has_value()) {
            const int unresolvedParentId = parentChain.empty() ? 0 : parentChain.back();
            const auto parentTile = mapObjectTileKeysById.find(unresolvedParentId);
            if (parentTile != mapObjectTileKeysById.end() &&
                !ambiguousStateObjectIds.contains(unresolvedParentId) &&
                !loadedContentTileKeys.contains(parentTile->second)) {
                continue;
            }
            std::ostringstream chain;
            for (const int id : parentChain) {
                if (chain.tellp() > 0) {
                    chain << " -> ";
                }
                chain << id;
            }
            if (scriptState->trafficLightModel) {
                recordSkipped(skipped,
                              "[trafficlight] variable parents without a matching schedule",
                              "object ID=" +
                                  (scriptState->mapObjectId.has_value()
                                       ? std::to_string(*scriptState->mapObjectId)
                                       : std::string("unknown")) +
                                  " parent chain=" + chain.str());
            }
        }
    }
}

void MapSceneLoader::indexMapContent() {
    TraceScope trace("map", "MapSceneLoader::indexMapContent.work");
    const auto indexStart = std::chrono::steady_clock::now();
    const char* configuredDirectionPolicy =
        openbus::getEnvironment("OPENBUS_MIRRORED_ROAD_DIRECTIONS");
    const auto mirroredRoadPolicy = openbus::map::parseMirroredRoadDirectionPolicy(
        configuredDirectionPolicy == nullptr ? "" : configuredDirectionPolicy);
    if (!mirroredRoadPolicy) {
        throw std::runtime_error(
            "OPENBUS_MIRRORED_ROAD_DIRECTIONS must be 'correct' or 'authored'");
    }
    if (*mirroredRoadPolicy == openbus::map::MirroredRoadDirectionPolicy::Authored) {
        gameLog.Log("Mirrored road directions use authored values "
                    "(OPENBUS_MIRRORED_ROAD_DIRECTIONS=authored).");
    }
    std::unordered_set<int> requiredSplineAttachmentIds;
    std::unordered_map<std::string, bool> splineAttachmentTrafficPathsByAsset;
    std::unordered_map<std::string, const openbus::map::MapSplineProfile*> indexedSplineProfiles;
    std::size_t splineProfileLookups = 0;
    const auto registerObjectId = [&](int objectId, MapObjectRecordKind kind,
                                      const std::string& tileName, int tileX, int tileY) {
        mapObjectTileKeysById.try_emplace(objectId, tileKey(tileX, tileY));
        const auto [existing, inserted] = mapObjectRecordKindsById.try_emplace(objectId, kind);
        if (!inserted) {
            ambiguousMapObjectIds.insert(objectId);
            if (existing->second != kind) {
                recordSkipped(skipped, "map object IDs reused across record types",
                              tileName + " object ID=" + std::to_string(objectId));
            }
        }
    };
    std::size_t submergedTrafficLaneCount = 0;
    for (std::size_t tileReferenceIndex = 0; tileReferenceIndex < map.tiles.size();
         ++tileReferenceIndex) {
        const openbus::map::MapTileReference& tileReference = map.tiles[tileReferenceIndex];
        gameLog.Trace("Map index tile " + std::to_string(tileReferenceIndex + 1) + "/" +
                      std::to_string(map.tiles.size()) + ": " +
                      openbus::pathToUtf8(tileReference.textPath) +
                      "; elapsed=" + std::to_string(elapsedMilliseconds(indexStart)) + " ms.");
        openbus::map::MapTileData tile = openbus::map::loadMapTile(tileReference);
        TraceScope tileTrace("map", "MapSceneLoader.indexMapContent.indexTile");
        const std::string tileName = tileLabel(tileReference.x, tileReference.y);
        std::optional<openbus::map::WaterData> trafficWater;
        if (tile.hasWaterMarker && tileReference.hasWaterFile) {
            try {
                trafficWater = openbus::map::loadWaterData(tileReference.waterPath);
            } catch (const std::exception& error) {
                recordSkipped(skipped, "water sidecars unavailable for traffic clearance",
                              tileName + ": " + error.what());
            }
        }
        if (trafficWater) {
            indexedTrafficWaterByTile.emplace(tileKey(tileReference.x, tileReference.y),
                                              *trafficWater);
        }
        impl_->trafficRouteNetwork.addTileSplines(tile.splines, tileReference.x, tileReference.y,
                                                  map.coordinates);
        std::vector<openbus::map::MapSplinePlacement> roadTrafficSplines;
        std::vector<openbus::map::MapSplinePlacement> humanTrafficSplines;
        std::vector<openbus::map::MapSplinePlacement> railTrafficSplines;
        TraceScope splineTrace("map", "MapSceneLoader.indexMapContent.indexSplines");
        for (const auto& spline : tile.splines) {
            ++splineProfileLookups;
            auto profileEntry = indexedSplineProfiles.find(spline.assetPath);
            if (profileEntry == indexedSplineProfiles.end()) {
                TraceScope resolveTrace("map",
                                        "MapSceneLoader.indexMapContent.resolveSplineProfile");
                const auto* resolved =
                    cachedSplineProfile(resolveSplineProfile(map, omsiRoot, spline.assetPath));
                profileEntry = indexedSplineProfiles.emplace(spline.assetPath, resolved).first;
            }
            const auto* profile = profileEntry->second;
            if (profile != nullptr) {
                if (openbus::map::mapSplineProfileHasPathType(
                        *profile, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD)) {
                    roadTrafficSplines.push_back(spline);
                    impl_->roadTrafficSplinePathOffsets[spline.splineId] =
                        openbus::map::mapSplineProfilePathOffsets(
                            *profile, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD, spline.mirrored,
                            *mirroredRoadPolicy);
                    if (spline.geometryValid && std::isfinite(spline.length) &&
                        spline.length > 0.0) {
                        for (const auto& lane :
                             impl_->roadTrafficSplinePathOffsets[spline.splineId]) {
                            openbus::map::MapTrafficRouteSegment segment;
                            segment.spline = {spline, tileReference.x, tileReference.y,
                                              map.coordinates};
                            segment.reversed = lane.reversed;
                            segment.pathLateralMeters = lane.lateralMeters;
                            segment.pathHeightMeters = lane.heightMeters;
                            segment.pathRules =
                                openbus::map::mapTrafficRulesForPath(spline.rules, lane.pathIndex);
                            if (trafficWater &&
                                !openbus::map::mapTrafficRouteSegmentClearsWater(
                                    segment, *trafficWater, map.coordinates.tileSize)) {
                                ++submergedTrafficLaneCount;
                                continue;
                            }
                            if (lane.bidirectional) {
                                impl_->roadTrafficLaneNetwork.addSegment(segment);
                                impl_->roadTrafficLaneNetwork.addSegment(
                                    openbus::map::reverseMapTrafficRouteSegment(segment,
                                                                                spline.length));
                            } else {
                                impl_->roadTrafficLaneNetwork.addSegment(std::move(segment));
                            }
                        }
                    }
                }
                if (openbus::map::mapSplineProfileHasPathType(
                        *profile, openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN)) {
                    humanTrafficSplines.push_back(spline);
                    auto pathOffsets = openbus::map::mapSplineProfilePathOffsets(
                        *profile, openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN, spline.mirrored);
                    impl_->humanTrafficSplinePathOffsets[spline.splineId] = pathOffsets;
                    if (spline.geometryValid && std::isfinite(spline.length) &&
                        spline.length > 0.0) {
                        for (const auto& pathOffset : pathOffsets) {
                            openbus::map::MapTrafficRouteSegment segment;
                            segment.spline = {spline, tileReference.x, tileReference.y,
                                              map.coordinates};
                            segment.reversed = pathOffset.reversed;
                            segment.pathLateralMeters = pathOffset.lateralMeters;
                            segment.pathHeightMeters = pathOffset.heightMeters;
                            segment.pathWidthMeters = 1.0;
                            impl_->humanTrafficLaneNetwork.addSegment(segment);
                            if (pathOffset.bidirectional) {
                                impl_->humanTrafficLaneNetwork.addSegment(
                                    openbus::map::reverseMapTrafficRouteSegment(std::move(segment),
                                                                                spline.length));
                            }
                        }
                    }
                }
                if (openbus::map::mapSplineProfileHasPathType(
                        *profile, openbus::map::MAP_SPLINE_PATH_TYPE_RAIL)) {
                    railTrafficSplines.push_back(spline);
                    auto pathOffsets = openbus::map::mapSplineProfilePathOffsets(
                        *profile, openbus::map::MAP_SPLINE_PATH_TYPE_RAIL, spline.mirrored);
                    impl_->railTrafficSplinePathOffsets[spline.splineId] = pathOffsets;
                    if (spline.geometryValid && std::isfinite(spline.length) &&
                        spline.length > 0.0) {
                        for (const auto& pathOffset : pathOffsets) {
                            openbus::map::MapTrafficRouteSegment segment;
                            segment.spline = {spline, tileReference.x, tileReference.y,
                                              map.coordinates};
                            segment.reversed = pathOffset.reversed;
                            segment.pathLateralMeters = pathOffset.lateralMeters;
                            segment.pathHeightMeters = pathOffset.heightMeters;
                            segment.pathRules = openbus::map::mapTrafficRulesForPath(
                                spline.rules, pathOffset.pathIndex);
                            if (pathOffset.bidirectional) {
                                impl_->railTrafficLaneNetwork.addSegment(segment);
                                impl_->railTrafficLaneNetwork.addSegment(
                                    openbus::map::reverseMapTrafficRouteSegment(std::move(segment),
                                                                                spline.length));
                            } else {
                                impl_->railTrafficLaneNetwork.addSegment(std::move(segment));
                            }
                        }
                    }
                }
            }
            roadConnections->addSpline(spline, tileReference.x, tileReference.y,
                                       spline.geometryValid ? splineCantWidth(spline)
                                                            : std::nullopt);
            if (spline.splineId != 0 && !ambiguousMapSplineIds.contains(spline.splineId)) {
                const auto [existing, inserted] = mapSplinesById.try_emplace(
                    spline.splineId,
                    openbus::map::MapSplinePlacementReference{spline, tileReference.x,
                                                              tileReference.y, map.coordinates});
                if (!inserted) {
                    mapSplinesById.erase(existing);
                    ambiguousMapSplineIds.insert(spline.splineId);
                }
            }
        }
        splineTrace.finish();
        impl_->roadTrafficRouteNetwork.addTileSplines(roadTrafficSplines, tileReference.x,
                                                      tileReference.y, map.coordinates);
        impl_->humanTrafficRouteNetwork.addTileSplines(humanTrafficSplines, tileReference.x,
                                                       tileReference.y, map.coordinates);
        impl_->railTrafficRouteNetwork.addTileSplines(railTrafficSplines, tileReference.x,
                                                      tileReference.y, map.coordinates);
        for (const openbus::map::MapSceneryPlacement& object : tile.sceneryObjects) {
            registerObjectId(object.id, MapObjectRecordKind::Scenery, tileName, tileReference.x,
                             tileReference.y);
            mapObjectAssetPathsById.try_emplace(object.id, object.assetPath);
            if (object.variableParentId.has_value()) {
                mapObjectVariableParentsById.try_emplace(object.id, *object.variableParentId);
                requiredSplineAttachmentIds.insert(*object.variableParentId);
            }
            IndexedSceneryObject indexed;
            indexed.assetPath = object.assetPath;
            indexed.labels = object.labels;
            indexed.rules = object.rules;
            indexed.tileX = tileReference.x;
            indexed.tileY = tileReference.y;
            indexed.transformValid = object.transformValid;
            indexed.splineTerrainAlign = object.splineTerrainAlign;
            if (const auto pose = openbus::map::placeMapSceneryObject(
                    object, tileReference.x, tileReference.y, map.coordinates)) {
                indexed.pose = *pose;
            }
            if (!sceneryObjectsById.try_emplace(object.id, std::move(indexed)).second) {
                recordSkipped(skipped, "map placements with duplicate object IDs",
                              tileLabel(tileReference.x, tileReference.y) +
                                  " object ID=" + std::to_string(object.id));
            }
        }
        for (const openbus::map::MapAttachedObject& object : tile.attachedObjects) {
            requiredSplineAttachmentIds.insert(object.attachedToObjectId);
            registerObjectId(object.id, MapObjectRecordKind::Attached, tileName, tileReference.x,
                             tileReference.y);
            mapObjectAssetPathsById.try_emplace(object.id, object.assetPath);
            if (object.variableParentId.has_value()) {
                mapObjectVariableParentsById.try_emplace(object.id, *object.variableParentId);
                requiredSplineAttachmentIds.insert(*object.variableParentId);
            }
            IndexedAttachedObject indexed;
            indexed.assetPath = object.assetPath;
            indexed.parentId = object.attachedToObjectId;
            indexed.attachmentIndex = object.attachPointIndexValue;
            indexed.rotationDegrees = object.rotationDegrees;
            indexed.labels = object.labels;
            indexed.rules = object.rules;
            indexed.tileX = tileReference.x;
            indexed.tileY = tileReference.y;
            indexed.transformValid = object.transformValid;
            indexed.splineTerrainAlign = object.splineTerrainAlign;
            if (!attachedObjectsById.try_emplace(object.id, std::move(indexed)).second) {
                recordSkipped(skipped, "map placements with duplicate object IDs",
                              tileLabel(tileReference.x, tileReference.y) +
                                  " attached object ID=" + std::to_string(object.id));
            }
        }
        for (const openbus::map::MapSplineAttachment& attachment : tile.splineAttachments) {
            registerObjectId(attachment.id, MapObjectRecordKind::SplineAttachment, tileName,
                             tileReference.x, tileReference.y);
            mapObjectAssetPathsById.try_emplace(attachment.id, attachment.assetPath);
            if (attachment.variableParentId.has_value()) {
                mapObjectVariableParentsById.try_emplace(attachment.id,
                                                         *attachment.variableParentId);
                requiredSplineAttachmentIds.insert(*attachment.variableParentId);
            }
            const auto [trafficPaths, inserted] =
                splineAttachmentTrafficPathsByAsset.try_emplace(attachment.assetPath, false);
            if (inserted) {
                const SceneryObjectConfig* metadata =
                    loadSceneryObjectMetadata(attachment.assetPath);
                trafficPaths->second = metadata != nullptr && !metadata->trafficPaths.empty();
            }
            const SceneryObjectConfig* metadata = loadSceneryObjectMetadata(attachment.assetPath);
            if (trafficPaths->second || (metadata != nullptr && !metadata->mapLights.empty())) {
                requiredSplineAttachmentIds.insert(attachment.id);
            }
            if (!splineAttachmentTileById.try_emplace(attachment.id, tileReferenceIndex).second) {
                recordSkipped(
                    skipped,
                    "duplicate spline-attachment ID index entries "
                    "(visual placements processed independently; ID references ambiguous)",
                    tileLabel(tileReference.x, tileReference.y) +
                        " spline attachment ID=" + std::to_string(attachment.id));
            }
        }
        if (!tile.splineAttachments.empty()) {
            openbus::map::MapTileData parentData;
            parentData.reference = tile.reference;
            parentData.splines = tile.splines;
            parentData.splineAttachments = tile.splineAttachments;
            splineAttachmentParentTiles.emplace(tileReferenceIndex, std::move(parentData));
        }
        const std::uint64_t key = tileKey(tileReference.x, tileReference.y);
        if (initialTileParseCacheKeys_.contains(key)) {
            initialTileParseCache_.try_emplace(key, std::move(tile));
        }
    }
    for (auto tile = splineAttachmentParentTiles.begin();
         tile != splineAttachmentParentTiles.end();) {
        auto& attachments = tile->second.splineAttachments;
        std::erase_if(attachments, [&requiredSplineAttachmentIds](
                                       const openbus::map::MapSplineAttachment& attachment) {
            return !requiredSplineAttachmentIds.contains(attachment.id);
        });
        if (attachments.empty()) {
            tile = splineAttachmentParentTiles.erase(tile);
        } else {
            ++tile;
        }
    }
    TraceScope attachmentTrace("map", "MapSceneLoader.indexMapContent.sceneryTrafficPaths");
    indexSceneryTrafficPathsMapWide();
    attachmentTrace.finish();
    indexSceneryLightsMapWide();
    gameLog.Log("Map tile index parsed; connecting road, rail, and human route networks.");
    TraceScope finalizeTrace("map", "MapSceneLoader.indexMapContent.finalizeNetworks");
    roadConnections->finalize();
    roadConnectionIndexReady_.store(true, std::memory_order_release);
    impl_->trafficRouteNetwork.finalize();
    impl_->roadTrafficRouteNetwork.finalize();
    impl_->humanTrafficRouteNetwork.finalize();
    impl_->railTrafficRouteNetwork.finalize();
    finalizeTrace.finish();
    roadTrafficLaneNetworkDirty = true;
    humanTrafficLaneNetworkDirty = true;
    railTrafficLaneNetworkDirty = true;
    if (submergedTrafficLaneCount > 0) {
        gameLog.Log("Map traffic excluded " + std::to_string(submergedTrafficLaneCount) +
                    " road lanes without 0.25 m of clearance above water.");
    }
    gameLog.Log("Map index phase complete: " + std::to_string(map.tiles.size()) + " tiles in " +
                std::to_string(elapsedMilliseconds(indexStart)) +
                " ms; spline profile lookups=" + std::to_string(splineProfileLookups) +
                ", unique asset paths=" + std::to_string(indexedSplineProfiles.size()) + ".");
}

void MapSceneLoader::logSummary() const {
    const auto sceneryTextureStats = sharedSceneryTextureImages_->stats();
    const std::size_t retainedSceneryBatches =
        impl_->sceneryBatches.size() - impl_->freeSceneryBatchIndexes.size();
    gameLog.Log(
        "Map render result: terrain tiles=" + std::to_string(impl_->terrainBuffers.size()) +
        ", scenery instances=" + std::to_string(impl_->sceneryInstanceCount) +
        ", scenery batches=" + std::to_string(retainedSceneryBatches) +
        ", scenery variable states=" + std::to_string(impl_->sceneryScriptStates.size()) +
        ", scenery script runtimes=" + std::to_string(impl_->sceneryScriptRuntimeCount) +
        ", road batches=0, water batches=0" +
        ", scenery image decode attempts=" + std::to_string(sceneryTextureStats.decodeAttempts) +
        ", shared scenery image uses=" + std::to_string(sceneryTextureStats.sharedImageUses) +
        ", scenery key collections=" + std::to_string(sceneryAssetCollectionPasses) +
        ", scenery path resolutions=" + std::to_string(sceneryAssetPathResolutions) +
        ", scenery request batches=" + std::to_string(sceneryAssetRequestBatches) +
        ", scenery texture lookups=" + std::to_string(sceneryTextureLookups) +
        ", scenery texture resolutions=" + std::to_string(sceneryTextureResolutions) + ".");
    logSkipped(skipped);
    gameLog.Log("Map loading complete in " + std::to_string(elapsedMilliseconds(mapLoadStart)) +
                " ms.");
}

} // namespace openbus::rendering
