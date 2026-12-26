#include "app/render/detail/DiligentFrameRendererImpl.h"

namespace openbus::rendering {

bool DiligentFrameRenderer::requestSceneryAsset(const std::filesystem::path& configPath,
                                                const std::filesystem::path& omsiRoot) {
    return impl_->sceneryAssets.request(configPath, omsiRoot);
}

bool DiligentFrameRenderer::requestSeasonalSceneryTexture(
    const std::filesystem::path& texturePath) {
    return impl_->sceneryAssets.requestSeasonalTexture(texturePath);
}

const DiligentSceneryAsset*
DiligentFrameRenderer::sceneryAsset(const std::filesystem::path& configPath,
                                    const std::filesystem::path& omsiRoot) const {
    return impl_->sceneryAssets.find(configPath, omsiRoot);
}

const DiligentTexture2D*
DiligentFrameRenderer::seasonalSceneryTexture(const std::filesystem::path& texturePath) const {
    return impl_->sceneryAssets.seasonalTexture(texturePath);
}

const std::filesystem::path& DiligentFrameRenderer::resolveMapSceneryFreeTexturePath(
    std::uint64_t motionObjectId, std::size_t batchIndex,
    const std::filesystem::path& textureObjectRoot, const std::filesystem::path& textureModelRoot,
    const std::filesystem::path& omsiRoot, std::string_view textureName,
    std::string_view* retentionKey) {
    if (motionObjectId == 0) {
        throw std::invalid_argument("Map scenery free textures require a stable object ID");
    }
    if (textureName.empty()) {
        if (retentionKey != nullptr) {
            *retentionKey = {};
        }
        const auto record = impl_->mapSceneryRuntimeTextures.find(motionObjectId);
        if (record != impl_->mapSceneryRuntimeTextures.end()) {
            record->second.freeTexturePaths.erase(batchIndex);
        }
        static const std::filesystem::path emptyPath;
        return emptyPath;
    }

    Impl::MapSceneryRuntimeTextureRecord& record = impl_->mapSceneryRuntimeTextures[motionObjectId];
    auto selection = record.freeTexturePaths.find(batchIndex);
    if (selection != record.freeTexturePaths.end() &&
        std::string_view(selection->second.name) == textureName &&
        selection->second.rawObjectRoot == textureObjectRoot &&
        selection->second.rawModelRoot == textureModelRoot &&
        selection->second.rawOmsiRoot == omsiRoot) {
        if (retentionKey != nullptr) {
            *retentionKey = selection->second.retentionKey;
        }
        return selection->second.resolvedPath;
    }

    const std::string ownedTextureName(textureName);
    const std::filesystem::path normalizedObjectRoot = textureObjectRoot.lexically_normal();
    const std::filesystem::path normalizedModelRoot = textureModelRoot.lexically_normal();
    const std::filesystem::path normalizedOmsiRoot = omsiRoot.lexically_normal();
    Impl::MapSceneryRuntimeTextureRecord::FreeTexturePath resolved;
    resolved.name = ownedTextureName;
    resolved.rawObjectRoot = textureObjectRoot;
    resolved.rawModelRoot = textureModelRoot;
    resolved.rawOmsiRoot = omsiRoot;
    const Impl::FreeTexturePathKey sharedKey{normalizedObjectRoot, normalizedModelRoot,
                                             normalizedOmsiRoot, ownedTextureName};
    const auto sharedPath = impl_->resolvedMapSceneryFreeTexturePaths.find(sharedKey);
    if (sharedPath != impl_->resolvedMapSceneryFreeTexturePaths.end()) {
        resolved.resolvedPath = sharedPath->second;
    } else {
        resolved.resolvedPath = openbus::assets::findSceneryTexture(
            normalizedObjectRoot, normalizedModelRoot, normalizedOmsiRoot, ownedTextureName);
        if (impl_->resolvedMapSceneryFreeTexturePaths.size() >= 4096) {
            impl_->resolvedMapSceneryFreeTexturePaths.clear();
        }
        impl_->resolvedMapSceneryFreeTexturePaths.emplace(sharedKey, resolved.resolvedPath);
    }
    if (!resolved.resolvedPath.empty()) {
        resolved.retentionKey = openbus::pathToUtf8(resolved.resolvedPath.lexically_normal());
#if defined(_WIN32) || defined(WIN32)
        std::transform(resolved.retentionKey.begin(), resolved.retentionKey.end(),
                       resolved.retentionKey.begin(), [](unsigned char character) {
                           return static_cast<char>(std::tolower(character));
                       });
#endif
    }
    const auto resolvedSelection =
        record.freeTexturePaths.insert_or_assign(batchIndex, std::move(resolved)).first;
    if (retentionKey != nullptr) {
        *retentionKey = resolvedSelection->second.retentionKey;
    }
    return resolvedSelection->second.resolvedPath;
}

bool DiligentFrameRenderer::mapSceneryFreeTextureSelectionsCurrent(
    std::uint64_t motionObjectId, const Variables& variables,
    const std::filesystem::path& configPath) const {
    const auto record = impl_->mapSceneryRuntimeTextures.find(motionObjectId);
    return record != impl_->mapSceneryRuntimeTextures.end() &&
           record->second.hasFreeTextureVariableRevision &&
           record->second.freeTextureConfigPath == configPath &&
           record->second.freeTextureVariableIdentity == variables.stringIdentity() &&
           record->second.freeTextureVariableRevision == variables.stringRevision();
}

void DiligentFrameRenderer::markMapSceneryFreeTextureSelectionsCurrent(
    std::uint64_t motionObjectId, const Variables& variables,
    const std::filesystem::path& configPath) {
    auto& record = impl_->mapSceneryRuntimeTextures[motionObjectId];
    record.freeTextureVariableIdentity = variables.stringIdentity();
    record.freeTextureVariableRevision = variables.stringRevision();
    record.freeTextureConfigPath = configPath;
    record.hasFreeTextureVariableRevision = true;
}

const std::filesystem::path& DiligentFrameRenderer::cachedMapSceneryFreeTexturePath(
    std::uint64_t motionObjectId, std::size_t batchIndex,
    std::string_view* retentionKey) const noexcept {
    const auto record = impl_->mapSceneryRuntimeTextures.find(motionObjectId);
    if (record != impl_->mapSceneryRuntimeTextures.end()) {
        const auto selection = record->second.freeTexturePaths.find(batchIndex);
        if (selection != record->second.freeTexturePaths.end()) {
            if (retentionKey != nullptr) {
                *retentionKey = selection->second.retentionKey;
            }
            return selection->second.resolvedPath;
        }
    }
    if (retentionKey != nullptr) {
        *retentionKey = {};
    }
    static const std::filesystem::path emptyPath;
    return emptyPath;
}

bool DiligentFrameRenderer::synchronizeMapSceneryRuntimeTextures(
    std::uint64_t motionObjectId, const DiligentSceneryAsset& asset, ScriptRuntime* scripts,
    const Variables* variables, const std::filesystem::path& omsiRoot,
    std::vector<Diligent::ITextureView*>& dynamicBatchTextures,
    std::vector<Diligent::ITextureView*>& textBatchTextures,
    std::span<const std::uint8_t> visibleBatchMask) {
    impl_->requireActiveScene("Map scenery runtime texture update");
    if (motionObjectId == 0) {
        throw std::invalid_argument("Map scenery runtime textures require a stable object ID");
    }

    dynamicBatchTextures.clear();
    textBatchTextures.clear();
    const auto batches = asset.batches();
    if (!visibleBatchMask.empty() && visibleBatchMask.size() != batches.size()) {
        throw std::invalid_argument(
            "Map scenery runtime texture visibility mask does not match the asset");
    }
    bool usesScriptTextures = false;
    bool usesFreeTextureVariables = false;
    for (std::size_t index = 0; index < batches.size(); ++index) {
        if (!visibleBatchMask.empty() && visibleBatchMask[index] == 0U) {
            continue;
        }
        const openbus::map::MapSceneryBatch& source = batches[index].source.batch;
        usesScriptTextures =
            usesScriptTextures || source.scriptTextureIndex >= 0 || source.textTextureIndex >= 0;
        usesFreeTextureVariables = usesFreeTextureVariables || !source.freeTextureVariable.empty();
    }
    const bool usesRuntimeTextures = usesScriptTextures || usesFreeTextureVariables;
    if (!usesRuntimeTextures) {
        return true;
    }
    if (usesScriptTextures && scripts == nullptr) {
        return false;
    }

    Impl::MapSceneryRuntimeTextureRecord* record = nullptr;
    if (usesScriptTextures) {
        Impl::MapSceneryRuntimeTextureRecord& runtimeRecord =
            impl_->mapSceneryRuntimeTextures[motionObjectId];
        if (runtimeRecord.scriptRuntime != scripts) {
            runtimeRecord.textures.clear();
            runtimeRecord.scriptRuntime = scripts;
        }
        record = &runtimeRecord;
    }

    dynamicBatchTextures.assign(batches.size(), nullptr);
    textBatchTextures.assign(batches.size(), nullptr);
    const auto clearOutputTextures = [&] {
        dynamicBatchTextures.clear();
        textBatchTextures.clear();
    };
    bool hasDynamicTextures = false;
    bool hasTextTextures = false;
    const auto synchronizeSlot = [&](openbus::app::DiligentScriptTextureKind kind, int index) {
        const auto key = std::pair{kind, index};
        auto texture = record->textures.find(key);
        if (texture == record->textures.end()) {
            texture = record->textures
                          .emplace(key, std::make_unique<openbus::app::DiligentScriptTexture>(
                                            impl_->frame.device(), kind, index))
                          .first;
        }
        openbus::app::DiligentScriptTexture& scriptTexture = *texture->second;
        const bool synchronized =
            scriptTexture.synchronize(*scripts, impl_->frame.immediateContext());
        if (!synchronized && !scriptTexture.texture().initialized()) {
            return static_cast<Diligent::ITextureView*>(nullptr);
        }
        return scriptTexture.texture().shaderResourceView();
    };

    for (std::size_t index = 0; index < batches.size(); ++index) {
        if (!visibleBatchMask.empty() && visibleBatchMask[index] == 0U) {
            continue;
        }
        const openbus::map::MapSceneryBatch& source = batches[index].source.batch;
        if (source.scriptTextureIndex >= 0) {
            hasDynamicTextures = true;
            dynamicBatchTextures[index] = synchronizeSlot(
                openbus::app::DiligentScriptTextureKind::Script, source.scriptTextureIndex);
            if (dynamicBatchTextures[index] == nullptr) {
                clearOutputTextures();
                return false;
            }
        } else if (!source.freeTextureVariable.empty()) {
            hasDynamicTextures = true;
            const std::string_view selectedTexture =
                variables == nullptr ? std::string_view{}
                                     : variables->getStringView(source.freeTextureVariable);
            if (!selectedTexture.empty()) {
                const std::filesystem::path& texturePath = resolveMapSceneryFreeTexturePath(
                    motionObjectId, index, source.textureObjectRoot, source.textureModelRoot,
                    omsiRoot, selectedTexture);
                if (!texturePath.empty()) {
                    const DiligentTexture2D* texture =
                        impl_->sceneryAssets.seasonalTexture(texturePath);
                    if (texture != nullptr) {
                        dynamicBatchTextures[index] = &texture->shaderResourceView();
                    }
                }
            }
            if (dynamicBatchTextures[index] == nullptr &&
                batches[index].textures.freeTexture != nullptr) {
                dynamicBatchTextures[index] =
                    &batches[index].textures.freeTexture->shaderResourceView();
            }
            if (dynamicBatchTextures[index] == nullptr) {
                clearOutputTextures();
                return false;
            }
        }
        if (source.textTextureIndex >= 0) {
            hasTextTextures = true;
            textBatchTextures[index] = synchronizeSlot(
                openbus::app::DiligentScriptTextureKind::Text, source.textTextureIndex);
            if (textBatchTextures[index] == nullptr) {
                clearOutputTextures();
                return false;
            }
        }
    }

    if (!hasDynamicTextures) {
        dynamicBatchTextures.clear();
    }
    if (!hasTextTextures) {
        textBatchTextures.clear();
    }
    return true;
}

std::size_t DiligentFrameRenderer::retainMapSceneryRuntimeTextures(
    std::span<const std::uint64_t> motionObjectIds) {
    if (impl_->sceneActive) {
        throw std::logic_error(
            "Cannot evict Diligent map scenery runtime textures during scene drawing");
    }
    if (impl_->hasRetainedMapSceneryRuntimeTextureIds &&
        motionObjectIds.size() == impl_->retainedMapSceneryRuntimeTextureIds.size() &&
        std::equal(motionObjectIds.begin(), motionObjectIds.end(),
                   impl_->retainedMapSceneryRuntimeTextureIds.begin())) {
        return 0;
    }
    std::unordered_set<std::uint64_t> retained;
    retained.reserve(motionObjectIds.size());
    for (const std::uint64_t objectId : motionObjectIds) {
        if (objectId == 0) {
            throw std::invalid_argument("Map scenery runtime texture IDs must be non-zero");
        }
        retained.insert(objectId);
    }

    std::size_t removed = 0;
    for (auto record = impl_->mapSceneryRuntimeTextures.begin();
         record != impl_->mapSceneryRuntimeTextures.end();) {
        if (!retained.contains(record->first)) {
            record = impl_->mapSceneryRuntimeTextures.erase(record);
            ++removed;
        } else {
            ++record;
        }
    }
    impl_->retainedMapSceneryRuntimeTextureIds.assign(motionObjectIds.begin(),
                                                      motionObjectIds.end());
    impl_->hasRetainedMapSceneryRuntimeTextureIds = true;
    return removed;
}

std::size_t DiligentFrameRenderer::publishReadySceneryAssets() {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot upload Diligent scenery assets during scene drawing");
    }
    return impl_->sceneryAssets.publishReady();
}

std::size_t DiligentFrameRenderer::remainingSceneryResourceCount() const noexcept {
    return impl_->sceneryAssets.remainingResourceCount();
}

std::size_t DiligentFrameRenderer::residentSceneryTextureBytes() const noexcept {
    return impl_->sceneryAssets.residentTextureBytes();
}

std::uint64_t DiligentFrameRenderer::sceneryTextureQualityRevision() const noexcept {
    return impl_->sceneryAssets.textureQualityRevision();
}

bool DiligentFrameRenderer::hasIncompleteSceneryResources() const noexcept {
    return impl_->sceneryAssets.hasIncompleteResources();
}

bool DiligentFrameRenderer::hasRetryableSceneryResources() const noexcept {
    return impl_->sceneryAssets.hasRetryableResources();
}

std::size_t DiligentFrameRenderer::retainSceneryAssets(
    std::span<const std::pair<std::filesystem::path, std::filesystem::path>> assets,
    std::span<const std::filesystem::path> seasonalTextures) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot evict Diligent scenery assets during scene drawing");
    }
    return impl_->sceneryAssets.retain(assets, seasonalTextures);
}

void DiligentFrameRenderer::configureMapSkyTexture(const openbus::map::MapDefinition& map,
                                                   const std::filesystem::path& omsiRoot) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot configure the Diligent map sky during scene drawing");
    }
    impl_->configureMapSkyBackground(map, omsiRoot);
}

std::size_t DiligentFrameRenderer::requestMapTileWindow(
    const openbus::map::MapDefinition& map, double worldX, double worldY, int radius,
    const std::filesystem::path& omsiRoot, std::size_t baseGroundTextureIndex,
    std::shared_ptr<const openbus::map::MapRoadConnectionIndex> roadConnections) {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot update Diligent map tiles during scene drawing");
    }
    configureMapSkyTexture(map, omsiRoot);
    const std::filesystem::path mapRoot = map.rootPath.lexically_normal();
    const std::filesystem::path normalizedOmsiRoot = omsiRoot.lexically_normal();
    const int outerRadius =
        radius > (std::numeric_limits<int>::max)() - DILIGENT_DISTANT_TERRAIN_TILE_MARGIN
            ? (std::numeric_limits<int>::max)()
            : radius + DILIGENT_DISTANT_TERRAIN_TILE_MARGIN;
    const bool sourceChanged =
        !impl_->mapTiles || !impl_->mapCoordinates.has_value() ||
        impl_->mapCoordinates->tileSize != map.coordinates.tileSize ||
        impl_->mapCoordinates->worldCoordinates != map.coordinates.worldCoordinates ||
        impl_->mapRoot != mapRoot || impl_->omsiRoot != normalizedOmsiRoot;
    if (sourceChanged) {
        auto replacement = std::make_unique<DiligentMapTileSet>(
            impl_->frame.device(), map.coordinates, impl_->generateMipmaps, impl_->mapTextureScale);
        const std::size_t scheduled =
            replacement->requestTerrainWindow(map, worldX, worldY, radius, outerRadius, omsiRoot,
                                              baseGroundTextureIndex, std::move(roadConnections));
        impl_->mapTiles = std::move(replacement);
        impl_->pendingMapTiles.reset();
        impl_->mapTileQualityRefreshPending = false;
        impl_->mapCoordinates = map.coordinates;
        impl_->mapRoot = mapRoot;
        impl_->omsiRoot = normalizedOmsiRoot;
        return scheduled;
    }
    std::size_t scheduled = 0;
    if (impl_->mapTileQualityRefreshPending) {
        if (!impl_->pendingMapTiles) {
            impl_->pendingMapTiles = std::make_unique<DiligentMapTileSet>(
                impl_->frame.device(), map.coordinates, impl_->generateMipmaps,
                impl_->mapTextureScale);
        }
        scheduled += impl_->pendingMapTiles->requestTerrainWindow(
            map, worldX, worldY, radius, outerRadius, omsiRoot, baseGroundTextureIndex,
            roadConnections);
    }
    scheduled +=
        impl_->mapTiles->requestTerrainWindow(map, worldX, worldY, radius, outerRadius, omsiRoot,
                                              baseGroundTextureIndex, std::move(roadConnections));
    return scheduled;
}

std::size_t DiligentFrameRenderer::publishReadyMapTiles() {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot upload Diligent map tiles during scene drawing");
    }
    constexpr std::size_t maxPublicationsPerFrame = 1;
    std::size_t published =
        impl_->mapTiles ? impl_->mapTiles->publishReadyTerrainTiles(maxPublicationsPerFrame) : 0;
    if (impl_->pendingMapTiles) {
        if (published < maxPublicationsPerFrame) {
            published += impl_->pendingMapTiles->publishReadyTerrainTiles(maxPublicationsPerFrame -
                                                                          published);
        }
        if (impl_->pendingMapTiles->terrainWindowReady()) {
            impl_->mapTiles = std::move(impl_->pendingMapTiles);
            impl_->mapTileQualityRefreshPending = false;
        }
    }
    return published;
}

std::size_t DiligentFrameRenderer::removeInactiveMapTiles() {
    if (impl_->sceneActive) {
        throw std::logic_error("Cannot evict Diligent map tiles during scene drawing");
    }
    constexpr std::size_t maxRemovalsPerFrame = 1;
    std::size_t removed =
        impl_->mapTiles ? impl_->mapTiles->removeInactiveTiles(8, maxRemovalsPerFrame) : 0;
    if (impl_->pendingMapTiles && removed < maxRemovalsPerFrame) {
        removed += impl_->pendingMapTiles->removeInactiveTiles(8, maxRemovalsPerFrame - removed);
    }
    return removed;
}

const DiligentMapTileSet& DiligentFrameRenderer::mapTiles() const {
    impl_->requireActiveScene("Map tile access");
    if (!impl_->mapTiles) {
        throw std::logic_error("Diligent map tiles have not been requested");
    }
    return *impl_->mapTiles;
}

std::size_t DiligentFrameRenderer::drawMapTerrain(Diligent::ITextureView& fallbackTexture,
                                                  const Matrix4& viewProjection,
                                                  const DiligentMaterialState* materialOverride,
                                                  const DiligentLightingParameters& lighting,
                                                  const DiligentMotionParameters* motion,
                                                  const DiligentMapWeather* weather) {
    const DiligentMapTileSet& tiles = mapTiles();
    const MotionDataFrame* motionFrame =
        impl_->activeMotionHistory != nullptr ? &impl_->scene.frameData() : nullptr;
    return tiles.drawTerrain(impl_->scene.meshes(), impl_->frame.immediateContext(),
                             fallbackTexture, viewProjection, materialOverride, lighting, motion,
                             motionFrame, impl_->activeMotionHistory, weather);
}

std::size_t DiligentFrameRenderer::drawMapWater(Diligent::ITextureView& fallbackTexture,
                                                const Matrix4& viewProjection,
                                                const DiligentMaterialState* materialOverride,
                                                const DiligentLightingParameters& lighting,
                                                const DiligentMotionParameters* motion) {
    const DiligentMapTileSet& tiles = mapTiles();
    const MotionDataFrame* motionFrame =
        impl_->activeMotionHistory != nullptr ? &impl_->scene.frameData() : nullptr;
    return tiles.drawWater(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                           viewProjection, materialOverride, lighting, motion, motionFrame,
                           impl_->activeMotionHistory);
}

std::size_t DiligentFrameRenderer::drawMapRoads(DiligentMapRoadPass pass,
                                                Diligent::ITextureView& fallbackTexture,
                                                const Matrix4& viewProjection,
                                                const DiligentMaterialState* materialOverride,
                                                const DiligentLightingParameters& lighting,
                                                const DiligentMotionParameters* motion,
                                                const DiligentMapWeather* weather) {
    const DiligentMapTileSet& tiles = mapTiles();
    const MotionDataFrame* motionFrame =
        impl_->activeMotionHistory != nullptr ? &impl_->scene.frameData() : nullptr;
    return tiles.drawRoads(pass, impl_->scene.meshes(), impl_->frame.immediateContext(),
                           fallbackTexture, viewProjection, materialOverride, lighting, motion,
                           motionFrame, impl_->activeMotionHistory, weather);
}

bool DiligentFrameRenderer::drawSceneryBatch(const DiligentSceneryBatch& batch,
                                             DiligentSceneryPass pass,
                                             Diligent::ITextureView& fallbackTexture,
                                             const Matrix4& modelViewProjection,
                                             const DiligentSceneryOpaqueDraw& draw,
                                             const DiligentLightingParameters& lighting,
                                             const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Scenery batch draw");
    switch (pass) {
    case DiligentSceneryPass::Opaque:
        return batch.drawOpaque(impl_->scene.meshes(), impl_->frame.immediateContext(),
                                fallbackTexture, modelViewProjection, draw, lighting, motion);
    case DiligentSceneryPass::Transparent:
        return batch.drawTransparent(impl_->scene.meshes(), impl_->frame.immediateContext(),
                                     fallbackTexture, modelViewProjection, draw, lighting, motion);
    case DiligentSceneryPass::TransmapDepthPrepass:
        return batch.drawTransmapDepthPrepass(impl_->scene.meshes(),
                                              impl_->frame.immediateContext(), fallbackTexture,
                                              modelViewProjection, draw, lighting);
    }
    throw std::invalid_argument("Unknown Diligent scenery render pass");
}

bool DiligentFrameRenderer::drawSceneryBatchInstances(
    const DiligentSceneryBatch& batch, Diligent::ITextureView& fallbackTexture,
    std::span<const DiligentSceneryBatchInstance> instances, const DiligentSceneryOpaqueDraw& draw,
    std::uint64_t viewId, bool geometryHistoryValid, const DiligentLightingParameters& lighting) {
    impl_->requireActiveScene("Instanced scenery batch draw");
    if (instances.size() < 2) {
        return false;
    }

    try {
        std::vector<DiligentMeshInstanceTransform> transforms;
        transforms.reserve(instances.size());
        std::optional<DiligentMotionParameters> motion;
        const MotionDataFrame& frame = impl_->scene.frameData();
        for (const DiligentSceneryBatchInstance& instance : instances) {
            if (instance.motionObjectId == 0) {
                throw std::invalid_argument(
                    "Instanced Diligent scenery requires stable motion object identifiers");
            }
            DiligentMeshInstanceTransform transform;
            transform.modelViewProjection = instance.modelViewProjection;
            const DiligentLightingParameters objectLighting =
                diligentLightingForObject(lighting, instance.modelView);
            transform.objectToView = objectLighting.objectToView;
            transform.normalTransform = objectLighting.normalTransform;
            if (impl_->activeMotionHistory != nullptr) {
                const MotionTransform previous = impl_->activeMotionHistory->previousModelView(
                    instance.modelView, {instance.motionObjectId, viewId}, geometryHistoryValid);
                const DiligentMotionParameters instanceMotion =
                    DiligentMotionParameters::fromHistory(frame, previous);
                transform.previousModelViewProjection = instanceMotion.previousModelViewProjection;
                transform.motionHistoryValid = instanceMotion.historyValid;
                if (!motion) {
                    motion = instanceMotion;
                }
            } else {
                transform.previousModelViewProjection = instance.modelViewProjection;
            }
            transforms.push_back(transform);
        }
        openbus::rendering::TraceScope submissionTrace(
            "render", "DiligentFrameRenderer::drawSceneryBatchInstances.submit");
        return batch.drawOpaqueInstanced(impl_->scene.meshes(), impl_->frame.immediateContext(),
                                         fallbackTexture, transforms, draw, lighting,
                                         motion ? &*motion : nullptr);
    } catch (...) {
        if (impl_->activeMotionHistory != nullptr) {
            impl_->activeMotionHistory->invalidate();
            impl_->activeMotionHistory = nullptr;
            impl_->invalidateMotionHistoryOnNextFrame = true;
        }
        throw;
    }
}

Diligent::IBuffer* DiligentFrameRenderer::buildSceneryOcclusionArguments(
    std::span<const DiligentHiZCandidateDraws> candidates, std::span<const DiligentHiZDraw> draws) {
    impl_->requireActiveScene("Scenery Hi-Z occlusion");
    auto& targets = impl_->scene.targets();
    const char* attemptName =
        targets.samples() != 1
            ? "DiligentFrameRenderer::buildSceneryOcclusionArguments.unsupportedSamples"
            : (candidates.empty() || draws.empty()
                   ? "DiligentFrameRenderer::buildSceneryOcclusionArguments.noDraws"
                   : "DiligentFrameRenderer::buildSceneryOcclusionArguments.eligible");
    TraceScope occlusionAttempt("render", attemptName);
    if (targets.samples() != 1) {
        return nullptr;
    }
    if (candidates.empty() || draws.empty()) {
        return nullptr;
    }
    const char* hiZOverride = openbus::getEnvironment("OPENBUS_DILIGENT_HIZ_OCCLUSION");
    if (hiZOverride != nullptr && !parseEnabledFlag(hiZOverride)) {
        return nullptr;
    }
    TraceScope occlusionTrace("render", "DiligentFrameRenderer::buildSceneryOcclusionArguments");
    if (impl_->sceneryOcclusion == nullptr) {
        impl_->sceneryOcclusion = std::make_unique<DiligentHiZOcclusionGpu>(impl_->frame.device());
    }
    return impl_->sceneryOcclusion->buildIndirectArgs(
        impl_->frame.immediateContext(), targets.depthTexture(), targets.width(), targets.height(),
        targets.samples(), candidates, draws);
}

bool DiligentFrameRenderer::drawSceneryTreeBatch(const DiligentSceneryTreeBatch& batch,
                                                 Diligent::ITextureView& fallbackTexture,
                                                 const Matrix4& modelViewProjection,
                                                 const DiligentSceneryOpaqueDraw& draw,
                                                 const DiligentLightingParameters& lighting,
                                                 const DiligentMotionParameters* motion) {
    impl_->requireActiveScene("Scenery tree draw");
    return batch.draw(impl_->scene.meshes(), impl_->frame.immediateContext(), fallbackTexture,
                      modelViewProjection, draw, lighting, motion);
}

DiligentSceneryDrawResult DiligentFrameRenderer::drawSceneryAsset(
    const DiligentSceneryAsset& asset, DiligentSceneryPass pass,
    Diligent::ITextureView& fallbackTexture, const Matrix4& modelViewProjection,
    const Matrix4& modelView, std::span<const DiligentSceneryOpaqueDraw> batchDraws,
    std::span<const DiligentSceneryOpaqueDraw> treeDraws, MotionObjectKey motionKey,
    bool geometryHistoryValid, const DiligentLightingParameters& lighting,
    const ::Variables* variables, std::span<const std::size_t> instancedBatchIndices) {
    impl_->requireActiveScene("Scenery asset draw");
    const auto batches = asset.batches();
    const auto trees = asset.trees();
    const bool transparentTrees =
        pass == DiligentSceneryPass::Transparent &&
        (std::any_of(trees.begin(), trees.end(),
                     [](const auto& tree) { return tree.source.noZwrite; }) ||
         (treeDraws.size() == trees.size() &&
          std::any_of(treeDraws.begin(), treeDraws.end(),
                      [](const auto& draw) { return draw.visibilityFade < 1.0F; })));
    if (batchDraws.size() != batches.size() ||
        ((pass == DiligentSceneryPass::Opaque || transparentTrees) &&
         treeDraws.size() != trees.size())) {
        throw std::invalid_argument("Diligent scenery draw state count does not match the asset");
    }
    const DiligentLightingParameters objectLighting = diligentLightingForObject(
        diligentSceneryLighting(lighting, asset.noMapLighting()), modelView);
    const char* prepareTraceName =
        pass == DiligentSceneryPass::Opaque
            ? "DiligentFrameRenderer::drawSceneryAsset.opaque.prepareSubmissions"
        : pass == DiligentSceneryPass::Transparent
            ? "DiligentFrameRenderer::drawSceneryAsset.transparent.prepareSubmissions"
            : "DiligentFrameRenderer::drawSceneryAsset.transmapDepth.prepareSubmissions";
    const char* submitTraceName =
        pass == DiligentSceneryPass::Opaque
            ? "DiligentFrameRenderer::drawSceneryAsset.opaque.submitBatchesAndTrees"
        : pass == DiligentSceneryPass::Transparent
            ? "DiligentFrameRenderer::drawSceneryAsset.transparent.submitBatchesAndTrees"
            : "DiligentFrameRenderer::drawSceneryAsset.transmapDepth.submitBatchesAndTrees";

    auto& drawScratch = impl_->sceneryDrawScratch;
    auto& order = drawScratch.batchOrder;
    auto& opaqueTreeOrder = drawScratch.opaqueTreeOrder;
    auto& transparentTreeOrder = drawScratch.transparentTreeOrder;
    order.clear();
    opaqueTreeOrder.clear();
    transparentTreeOrder.clear();

    DiligentSceneryDrawResult result;
    std::optional<double> modelViewScale;
    const auto isVisibleInView = [&](const std::array<double, 3>& localCenter, double localRadius) {
        if (!modelViewScale.has_value()) {
            modelViewScale = maximumLinearTransformScale(modelView);
        }
        return isSphereVisibleInView(modelView, localCenter, localRadius, *modelViewScale);
    };
    try {
        openbus::rendering::TraceScope preparationTrace("render", prepareTraceName);
        order.reserve(batches.size());
        for (std::size_t index = 0; index < batches.size(); ++index) {
            if (std::find(instancedBatchIndices.begin(), instancedBatchIndices.end(), index) !=
                instancedBatchIndices.end()) {
                continue;
            }
            const DiligentSceneryOpaqueDraw& draw = batchDraws[index];
            if (!std::isfinite(draw.visibilityFade) || draw.visibilityFade < 0.0F ||
                draw.visibilityFade > 1.0F) {
                throw std::invalid_argument(
                    "Diligent scenery visibility fade must be finite and in [0, 1]");
            }
            if (draw.viewBoundsTested && !draw.viewBoundsVisible) {
                continue;
            }
            const auto& batch = batches[index].source.batch;
            const bool usesTextTexture = batch.textTextureIndex >= 0;
            const bool fadingOpaqueBatch = !usesTextTexture && !batch.noZwrite &&
                                           draw.visibilityFade < 1.0F &&
                                           (batch.alphaMode == 0 || batch.alphaMode == 1);
            const bool matchesPass =
                (pass == DiligentSceneryPass::Opaque && !usesTextTexture && !batch.noZwrite &&
                 (batch.alphaMode == 0 || batch.alphaMode == 1) && !fadingOpaqueBatch) ||
                (pass == DiligentSceneryPass::Transparent &&
                 (usesTextTexture || batch.noZwrite || batch.alphaMode == 2 ||
                  batch.alphaMode == 3 || fadingOpaqueBatch)) ||
                (pass == DiligentSceneryPass::TransmapDepthPrepass && batch.alphaMode == 2);
            if (!matchesPass) {
                continue;
            }
            const ::Variables* selectedVariables =
                variables != nullptr ? variables : draw.variables;
            if (draw.visibilityFade == 0.0F ||
                (!batch.visibilityVariable.empty() &&
                 (selectedVariables != nullptr
                      ? selectedVariables->get(batch.visibilityVariable)
                      : 0.0F) != static_cast<float>(batch.visibilityValue))) {
                continue;
            }
            if (batches[index].mesh != nullptr && !draw.viewBoundsTested &&
                !isVisibleInView(batches[index].localCenter, batches[index].localRadius)) {
                continue;
            }
            order.push_back(index);
        }
        bool drawsTrees = false;
        if (pass == DiligentSceneryPass::Opaque || transparentTrees) {
            opaqueTreeOrder.reserve(trees.size());
            transparentTreeOrder.reserve(trees.size());
            for (std::size_t index = 0; index < trees.size(); ++index) {
                const float visibilityFade = treeDraws[index].visibilityFade;
                if (!std::isfinite(visibilityFade) || visibilityFade < 0.0F ||
                    visibilityFade > 1.0F) {
                    throw std::invalid_argument(
                        "Diligent tree visibility fade must be finite and in [0, 1]");
                }
                if (treeDraws[index].viewBoundsTested && !treeDraws[index].viewBoundsVisible) {
                    continue;
                }
                const bool transparentTree = trees[index].source.noZwrite || visibilityFade < 1.0F;
                if (transparentTree != (pass == DiligentSceneryPass::Transparent)) {
                    continue;
                }
                if (visibilityFade == 0.0F || trees[index].mesh == nullptr ||
                    (!treeDraws[index].viewBoundsTested &&
                     !isVisibleInView(trees[index].localCenter, trees[index].localRadius))) {
                    continue;
                }
                drawsTrees = true;
                if (pass == DiligentSceneryPass::Transparent) {
                    transparentTreeOrder.push_back(index);
                } else {
                    opaqueTreeOrder.push_back(index);
                }
            }
        }
        if (pass == DiligentSceneryPass::Transparent) {
            orderDiligentTransparentScenery(batches, order, trees, transparentTreeOrder, modelView,
                                            drawScratch.transparentOrder);
        }
        if (order.empty() && !drawsTrees) {
            return result;
        }

        std::optional<DiligentMotionParameters> motion;
        if (impl_->activeMotionHistory != nullptr) {
            const MotionTransform transform = impl_->activeMotionHistory->previousModelView(
                modelView, motionKey, geometryHistoryValid);
            motion = DiligentMotionParameters::fromHistory(impl_->scene.frameData(), transform);
            result.motionHistoryValid = motion->historyValid;
        }

        const auto drawBatch = [&](std::size_t index) {
            DiligentSceneryOpaqueDraw draw = batchDraws[index];
            if (variables != nullptr) {
                draw.variables = variables;
            }
            result.batchesDrawn +=
                drawSceneryBatch(batches[index], pass, fallbackTexture, modelViewProjection, draw,
                                 objectLighting, motion ? &*motion : nullptr)
                    ? 1U
                    : 0U;
        };
        const auto drawTree = [&](std::size_t index) {
            DiligentSceneryOpaqueDraw draw = treeDraws[index];
            if (variables != nullptr) {
                draw.variables = variables;
            }
            result.treesDrawn +=
                drawSceneryTreeBatch(trees[index], fallbackTexture, modelViewProjection, draw,
                                     objectLighting, motion ? &*motion : nullptr)
                    ? 1U
                    : 0U;
        };
        preparationTrace.finish();
        openbus::rendering::TraceScope submissionTrace("render", submitTraceName);
        if (pass == DiligentSceneryPass::Transparent) {
            for (const auto& ordered : drawScratch.transparentOrder.ordered) {
                const DiligentScenerySubmission& submission = ordered.submission;
                if (submission.kind == DiligentScenerySubmissionKind::Batch) {
                    drawBatch(submission.index);
                } else {
                    drawTree(submission.index);
                }
            }
        } else {
            for (const std::size_t index : order) {
                drawBatch(index);
            }
        }
        if (pass == DiligentSceneryPass::Opaque) {
            for (const std::size_t index : opaqueTreeOrder) {
                drawTree(index);
            }
        }
        submissionTrace.finish();
    } catch (...) {
        if (impl_->activeMotionHistory != nullptr) {
            impl_->activeMotionHistory->invalidate();
            impl_->activeMotionHistory = nullptr;
            impl_->invalidateMotionHistoryOnNextFrame = true;
        }
        throw;
    }
    return result;
}

DiligentSceneryDrawResult DiligentFrameRenderer::drawSceneryPlacement(
    const DiligentSceneryAsset& asset, const Matrix4& worldTransform, double boundingRadius,
    DiligentSceneryPass pass, Diligent::ITextureView& fallbackTexture,
    std::span<const DiligentSceneryOpaqueDraw> batchDraws,
    std::span<const DiligentSceneryOpaqueDraw> treeDraws, std::uint64_t motionObjectId,
    std::uint64_t viewId, bool geometryHistoryValid, const DiligentLightingParameters& lighting,
    const ::Variables* variables) {
    if (!std::isfinite(boundingRadius) || boundingRadius < 0.0) {
        throw std::invalid_argument(
            "Diligent scenery placement radius must be finite and non-negative");
    }
    if (motionObjectId == 0) {
        throw std::invalid_argument(
            "Diligent scenery placement requires a stable motion object identifier");
    }
    const MotionDataFrame& frame = frameData();
    validateSceneryPlacement(worldTransform, boundingRadius);
    const Matrix4 modelView = multiplyMatrix4(frame.currentView, worldTransform);
    if (!isSphereVisibleInView(modelView, {0.0, 0.0, 0.0}, boundingRadius)) {
        DiligentSceneryDrawResult result;
        result.culled = true;
        return result;
    }
    const Matrix4 modelViewProjection = multiplyMatrix4(frame.currentProjection, modelView);
    return drawSceneryAsset(asset, pass, fallbackTexture, modelViewProjection, modelView,
                            batchDraws, treeDraws, {motionObjectId, viewId}, geometryHistoryValid,
                            lighting, variables);
}

bool DiligentFrameRenderer::isSceneryPlacementVisible(const Matrix4& worldTransform,
                                                      double boundingRadius) const {
    impl_->requireActiveScene("Scenery placement visibility test");
    const MotionDataFrame& frame = frameData();
    validateSceneryPlacement(worldTransform, boundingRadius);
    return isSphereVisibleInView(multiplyMatrix4(frame.currentView, worldTransform),
                                 {0.0, 0.0, 0.0}, boundingRadius);
}

bool DiligentFrameRenderer::isSphereVisibleInView(const Matrix4& modelView,
                                                  const std::array<double, 3>& localCenter,
                                                  double localRadius) const {
    return isSphereVisibleInView(modelView, localCenter, localRadius,
                                 maximumLinearTransformScale(modelView));
}

bool DiligentFrameRenderer::isSphereVisibleInView(const Matrix4& modelView,
                                                  const std::array<double, 3>& localCenter,
                                                  double localRadius, double transformScale) const {
    impl_->requireActiveScene("View-space sphere visibility test");
    if (!std::isfinite(localRadius) || localRadius < 0.0 || !std::isfinite(transformScale) ||
        transformScale < 0.0 ||
        !std::all_of(
            modelView.begin(), modelView.end(),
            [](double value) { return std::isfinite(value); }) ||
        !std::all_of(
            localCenter.begin(), localCenter.end(),
            [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent view-space sphere bounds must be finite");
    }
    const std::array<double, 4> center =
        transformPoint(modelView, {localCenter[0], localCenter[1], localCenter[2], 1.0});
    const double viewRadius = localRadius * transformScale;
    if (!std::isfinite(transformScale) || !std::isfinite(viewRadius) ||
        !std::all_of(center.begin(), center.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent view-space sphere exceeds numeric range");
    }
    const Matrix4& projection = frameData().currentProjection;
    if (!impl_->cachedVisibilityProjection || !impl_->cachedVisibilityFrustum ||
        *impl_->cachedVisibilityProjection != projection) {
        impl_->cachedVisibilityFrustum = buildReversedZViewFrustum(projection);
        impl_->cachedVisibilityProjection = projection;
    }
    return !sphereOutsideFrustum(*impl_->cachedVisibilityFrustum, center, viewRadius);
}

} // namespace openbus::rendering
