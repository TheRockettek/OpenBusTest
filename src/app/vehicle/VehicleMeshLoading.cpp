// Mesh parsing, display-list construction and the shared display cache.

#include "app/vehicle/Vehicle.h"
#include "app/vehicle/VehiclePartLoading.h"
#include "assets/VehicleGeometryCache.h"
#include "assets/VehicleMeshGeometry.h"
#include "config/ScriptTextureLimits.h"
#include "core/PersistentArtifactCache.h"

#include <atomic>
#include <chrono>
#include <optional>
#include <thread>

namespace {

struct GeometryCacheSettings {
    bool enabled = false;
    std::filesystem::path directory;
    std::uint64_t budget = openbus::core::PersistentArtifactCache::defaultBudget;
};

void logGeometryCacheWarning(const std::string& message) {
    static std::atomic<unsigned> count{0};
    const unsigned index = count.fetch_add(1, std::memory_order_relaxed);
    if (index < 20) {
        gameLog.Warning(message);
    } else if (index == 20) {
        gameLog.Warning("Further vehicle geometry cache warnings suppressed");
    }
}

const GeometryCacheSettings& geometryCacheSettings() {
    static const GeometryCacheSettings settings = [] {
        GeometryCacheSettings result;
        const std::string enabled = openbus::environmentValue("OPENBUS_VEHICLE_RENDER_CACHE");
        if (enabled.empty()) {
            return result;
        }
        if (!parseEnabledFlag(enabled.c_str())) {
            gameLog.Info("Vehicle geometry cache disabled by OPENBUS_VEHICLE_RENDER_CACHE");
            return result;
        }
        const std::string budget = openbus::environmentValue("OPENBUS_VEHICLE_CACHE_BUDGET_BYTES");
        if (!budget.empty()) {
            const auto parsed =
                std::from_chars(budget.data(), budget.data() + budget.size(), result.budget);
            if (parsed.ec != std::errc{} || parsed.ptr != budget.data() + budget.size()) {
                gameLog.Warning("Vehicle geometry cache disabled: invalid "
                                "OPENBUS_VEHICLE_CACHE_BUDGET_BYTES");
                return result;
            }
        }
        if (result.budget == 0) {
            gameLog.Info("Vehicle geometry cache disabled by zero budget");
            return result;
        }
#ifdef _WIN32
        const std::string root = openbus::environmentValue("LOCALAPPDATA");
        if (!root.empty()) {
            result.directory =
                std::filesystem::path(root) / "OpenBus" / "Cache" / "VehicleGeometry";
        }
#elif defined(__APPLE__)
        const std::string root = openbus::environmentValue("HOME");
        if (!root.empty()) {
            result.directory =
                std::filesystem::path(root) / "Library" / "Caches" / "OpenBus" / "VehicleGeometry";
        }
#else
        const std::string xdg = openbus::environmentValue("XDG_CACHE_HOME");
        const std::string home = openbus::environmentValue("HOME");
        if (!xdg.empty() && std::filesystem::path(xdg).is_absolute()) {
            result.directory = std::filesystem::path(xdg) / "openbus" / "vehicle-geometry";
        } else if (!home.empty()) {
            result.directory =
                std::filesystem::path(home) / ".cache" / "openbus" / "vehicle-geometry";
        }
#endif
        if (result.directory.empty() || !result.directory.is_absolute()) {
            gameLog.Warning("Vehicle geometry cache disabled: no absolute user-cache directory");
            return result;
        }
        result.enabled = true;
        gameLog.Info("Vehicle geometry cache: " + result.directory.string() +
                     ", budget=" + std::to_string(result.budget) + " bytes");
        return result;
    }();
    return settings;
}

std::atomic<std::size_t> geometryPublicationsBytes{0};
constexpr std::size_t maxQueuedGeometryBytes = 128U * 1024 * 1024;

struct GeometryPublication {
    std::size_t reservation = 0;
    openbus::rendering::VehicleGeometrySnapshot snapshot;
    std::vector<openbus::rendering::ModelVertex> vertices;
    ~GeometryPublication() {
        geometryPublicationsBytes.fetch_sub(reservation, std::memory_order_relaxed);
    }
};

std::vector<openbus::rendering::ModelVertex>
tryPrepareCachedGeometry(AssetRequestManager& assets, const ParsedObj& model,
                         const std::vector<const ObjTriangle*>& triangles) {
    using namespace openbus::rendering;
    TraceScope cacheTrace("vehicle_cache", "prepareGeometry");
    const auto& settings = geometryCacheSettings();
    if (!settings.enabled) {
        return prepareVehicleMeshGeometry(model, triangles);
    }
    const auto start = std::chrono::steady_clock::now();
    std::string reason;
    auto snapshot = snapshotVehicleGeometry(model, triangles, reason);
    if (!snapshot) {
        logGeometryCacheWarning("Vehicle geometry cache bypass: " + reason);
        return prepareVehicleMeshGeometry(model, triangles);
    }
    openbus::core::PersistentArtifactCache cache(settings.directory, settings.budget);
    auto bytes = cache.read(snapshot->key, reason);
    if (bytes) {
        auto vertices = decodeVehicleGeometry(*bytes, snapshot->vertexCount, reason);
        if (vertices) {
            auto after = snapshotVehicleGeometry(model, triangles, reason);
            if (after && after->key == snapshot->key) {
                const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                                         std::chrono::steady_clock::now() - start)
                                         .count();
                gameLog.Debug("Vehicle geometry cache hit bytes=" + std::to_string(bytes->size()) +
                              " us=" + std::to_string(elapsed));
                return std::move(*vertices);
            }
            reason = "parsed geometry changed during cache lookup";
        }
    }
    if (reason == "miss" || reason == "cache busy" || reason == "key collision") {
        gameLog.Debug("Vehicle geometry cache source fallback: " + reason);
    } else {
        logGeometryCacheWarning("Vehicle geometry cache source fallback: " + reason);
    }
    auto vertices = prepareVehicleMeshGeometry(model, triangles);
    const auto sourceElapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                                   std::chrono::steady_clock::now() - start)
                                   .count();
    gameLog.Debug("Vehicle geometry cache source bytes=" +
                  std::to_string(vertices.size() * sizeof(ModelVertex)) +
                  " us=" + std::to_string(sourceElapsed));
    if (reason == "cache busy" || reason == "cache maintenance incomplete; retry later") {
        // Neither result establishes a miss; the entry may still be warm.
        return vertices;
    }
    auto after = snapshotVehicleGeometry(model, triangles, reason);
    if (!after || after->key != snapshot->key) {
        logGeometryCacheWarning("Vehicle geometry cache not published: parsed geometry changed or "
                                "is unsupported during preparation: " +
                                reason);
        return vertices;
    }
    const std::size_t reservation = snapshot->key.size() + vertices.size() * sizeof(ModelVertex);
    std::size_t current = geometryPublicationsBytes.load(std::memory_order_relaxed);
    while (current <= maxQueuedGeometryBytes && reservation <= maxQueuedGeometryBytes - current) {
        if (geometryPublicationsBytes.compare_exchange_weak(current, current + reservation,
                                                            std::memory_order_relaxed)) {
            struct ReservationGuard {
                std::size_t bytes;
                ~ReservationGuard() {
                    if (bytes != 0) {
                        geometryPublicationsBytes.fetch_sub(bytes, std::memory_order_relaxed);
                    }
                }
            } guard{reservation};
            try {
                auto publication = std::make_shared<GeometryPublication>();
                publication->reservation = reservation;
                guard.bytes = 0;
                publication->snapshot = std::move(*snapshot);
                publication->vertices = vertices;
                assets.submit([publication, settings] {
                    try {
                        const auto started = std::chrono::steady_clock::now();
                        std::string diagnostic;
                        auto payload = encodeVehicleGeometry(
                            publication->vertices, publication->snapshot.vertexCount, diagnostic);
                        if (!payload) {
                            logGeometryCacheWarning("Vehicle geometry cache not published: " +
                                                    diagnostic);
                            return;
                        }
                        openbus::core::PersistentArtifactCache writer(settings.directory,
                                                                      settings.budget);
                        bool written = false;
                        bool maintenanceStarted = false;
                        constexpr int maxMaintenanceAttempts = 8;
                        for (int attempt = 0; attempt < maxMaintenanceAttempts; ++attempt) {
                            if (writer.write(publication->snapshot.key, *payload, diagnostic)) {
                                written = true;
                                break;
                            }
                            if (diagnostic == "cache maintenance incomplete; retry later") {
                                maintenanceStarted = true;
                                continue;
                            }
                            if (maintenanceStarted && diagnostic == "cache busy" &&
                                attempt + 1 < maxMaintenanceAttempts) {
                                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                                continue;
                            }
                            break;
                        }
                        if (!written) {
                            logGeometryCacheWarning("Vehicle geometry cache not published: " +
                                                    diagnostic);
                        } else {
                            const auto elapsed =
                                std::chrono::duration_cast<std::chrono::microseconds>(
                                    std::chrono::steady_clock::now() - started)
                                    .count();
                            gameLog.Debug("Vehicle geometry cache stored bytes=" +
                                          std::to_string(payload->size()) +
                                          " us=" + std::to_string(elapsed));
                        }
                    } catch (const std::exception& error) {
                        logGeometryCacheWarning(
                            std::string("Vehicle geometry cache worker failed: ") + error.what());
                    }
                });
            } catch (const std::exception& error) {
                logGeometryCacheWarning(std::string("Vehicle geometry cache queue failed: ") +
                                        error.what());
            }
            return vertices;
        }
    }
    gameLog.Debug("Vehicle geometry cache not published: worker memory limit");
    return vertices;
}

std::vector<openbus::rendering::ModelVertex>
prepareCachedGeometry(AssetRequestManager& assets, const ParsedObj& model,
                      const std::vector<const ObjTriangle*>& triangles) {
    try {
        return tryPrepareCachedGeometry(assets, model, triangles);
    } catch (const std::exception& error) {
        logGeometryCacheWarning(std::string("Vehicle geometry cache failed; using source: ") +
                                error.what());
        return openbus::rendering::prepareVehicleMeshGeometry(model, triangles);
    }
}

} // namespace

bool Vehicle::areObjectsLoaded() const {
    return loaded && pendingParts.empty();
}

std::mutex& Vehicle::sharedDisplayCacheMutex() {
    static std::mutex mutex;
    return mutex;
}

std::unordered_map<std::string, std::vector<Vehicle::DisplayPart>>& Vehicle::sharedDisplayCache() {
    static std::unordered_map<std::string, std::vector<DisplayPart>> cache;
    return cache;
}

bool Vehicle::loadSharedDisplayLists() {
    std::lock_guard<std::mutex> lock(sharedDisplayCacheMutex());
    const auto cached = sharedDisplayCache().find(modelCacheKey);
    if (cached == sharedDisplayCache().end()) {
        return false;
    }
    displayLists = cached->second;
    for (DisplayPart& part : displayLists) {
        part.animationStates.assign(part.animations.size(), {});
        part.animationCacheGeneration = 0;
        part.cachedAnimationTransform = identityMatrix();
        part.viewDepthCacheGeneration = 0;
        part.cachedViewDepth = 0.0;
        for (Batch& batch : part.batches) {
            batch.transparentSortCache = {};
            batch.transparentSortCacheReplacementIndex = 0;
            batch.freeTextureIndex = -1;
            batch.freeTextureWidth = 0;
            batch.freeTextureHeight = 0;
            batch.freeTextureRevision = 0;
            batch.freeTextureAsset = {};
            for (AuxiliaryTexture* auxiliary : {&batch.lightmap, &batch.nightmap, &batch.transmap,
                                                &batch.bumpmap, &batch.environmentMask}) {
                if (openbus::scripting::scriptTextureReferenceIndex(auxiliary->name) >= 0) {
                    auxiliary->width = 0;
                    auxiliary->height = 0;
                    auxiliary->revision = 0;
                }
            }
            batch.selectedMaterialItem = false;
            batch.materialSelectionGeneration = 0;
        }
        for (DisplayPart::EnhancedLightBatch& light : part.enhancedLightBatches) {
            light.currentBrightness = 0.0;
            light.brightnessInitialized = false;
            light.batch.vertices = std::vector<Vertex>{};
            light.batch.vertexCount = 0;
            light.batch.textureArray = false;
            light.batch.textureLoadAttempted = false;
            light.batch.textureLoadStarted = false;
            light.batch.textureRequest.reset();
            light.batch.textureCacheEntry.reset();
            light.batch.texturePath.clear();
            light.batch.textured = false;
            light.batch.materialSelectionGeneration = 0;
        }
    }
    loaded = !displayLists.empty();
    hasSharedGeometry = loaded;
    sharedDisplayListsCached = loaded;
    hasLoadedInitialView = loaded;
    loggedAllObjectsLoaded = loaded;
    if (loaded) {
        rebuildDisplayOrder();
        preloadTextures();
    }
    return loaded;
}

void Vehicle::cacheSharedDisplayLists() {
    if (displayLists.empty() || sharedDisplayListsCached) {
        return;
    }
    std::lock_guard<std::mutex> lock(sharedDisplayCacheMutex());
    sharedDisplayCache().try_emplace(modelCacheKey, displayLists);
    sharedDisplayListsCached = true;
}

void Vehicle::clearSharedDisplayCache() {
    std::lock_guard<std::mutex> lock(sharedDisplayCacheMutex());
    sharedDisplayCache().clear();
}

std::shared_future<std::shared_ptr<ParsedObj>>
Vehicle::parsedObjFuture(const std::filesystem::path& path, const std::string& bundleEntry) {
    return assets->requestObj(path, bundleEntry);
}

void Vehicle::loadObj(const Part& part, const std::shared_ptr<ParsedObj>& parsed) {
    TraceScope trace("obj", "loadObj");
    static const bool verboseObjLoadLogs =
        parseEnabledFlag(openbus::getEnvironment("OPENBUS_VERBOSE_OBJ_LOAD"));
    static const bool materialBatchingEnabled =
        parseEnabledFlag(openbus::getEnvironment("OPENBUS_MATERIAL_BATCHING"));
    if (verboseObjLoadLogs) {
        gameLog.Debug("Loading OBJ model from path: " + part.objPath.generic_string());
    }
    if (!parsed) {
        return;
    }
    const auto& triangles = parsed->triangles;
    const auto& materials = parsed->materials;
    const auto& boundsCenter = parsed->boundsCenter;
    const auto& boundsSize = parsed->boundsSize;
    const double boundsRadius = parsed->boundsRadius;

    std::vector<ModelAnimation> animations = part.animations;
    for (ModelAnimation& animation : animations) {
        animation.variable = lower(animation.variable);
        openbus::app::vehicle::applyAnimationMeshOrigin(animation, *parsed);
    }
    if (verboseObjLoadLogs && !animations.empty()) {
        for (const ModelAnimation& animation : animations) {
            gameLog.Debug(
                "Model animation: " + part.objPath.filename().string() + " type=" + animation.type +
                " variable=" + animation.variable + " scale=" + std::to_string(animation.scale) +
                " origin=(" + std::to_string(animation.origin[0]) + ',' +
                std::to_string(animation.origin[1]) + ',' + std::to_string(animation.origin[2]) +
                ") hasOrigin=" + (animation.hasOrigin ? "true" : "false") +
                " value=" + std::to_string(variables.get(animation.variable)));
        }
    }

    std::vector<DisplayPart>* destination = &displayLists;
    auto makeBatch =
        [&](const std::vector<const ObjTriangle*>& source, const std::filesystem::path& texturePath,
            const std::string& textureName, const std::array<double, 3>& color,
            const std::array<double, 3>& specularColor, const std::array<double, 3>& emissionColor,
            double specularPower, const std::string& environmentTextureName,
            double environmentStrength, int alphaMode, bool noZwrite, bool noZcheck,
            const std::string& alphaScaleVariable,
            const std::vector<MaterialState::TextureChange>& textureChanges,
            const MaterialState& materialState) {
            TraceScope batchTrace("obj", "loadObj.makeBatch");
            std::vector<Vertex> vertices;
            {
                TraceScope vertexTrace("obj", "loadObj.buildVertices");
                vertices = prepareCachedGeometry(*assets, *parsed, source);
            }
            if (vertices.empty())
                return;
            Batch batch;
            batch.vertices = std::move(vertices);
            batch.baseTexturePath = texturePath;
            batch.baseTextureName = resolveCtcTextureName(textureName);
            batch.texturePath = texturePath;
            batch.textureRoot = part.objPath.parent_path();
            batch.sourceMeshPath = part.objPath;
            batch.textureName = batch.baseTextureName;
            batch.environmentTextureName = environmentTextureName;
            batch.environmentStrength = environmentStrength;
            batch.lightmap.name = materialState.lightmapTextureName;
            batch.nightmap.name = materialState.nightmapTextureName;
            batch.transmap.name = materialState.transmapTextureName;
            batch.bumpmap.name = materialState.bumpmapTextureName;
            batch.environmentMask.name = materialState.environmentMaskTextureName;
            batch.bumpmapStrength = materialState.bumpmapStrength;
            batch.interiorLightIndexes = part.interiorLightIndexes;
            batch.lightmapStrengthVariable = lower(materialState.lightmapStrengthVariable);
            batch.freeTextureName = materialState.freeTextureName;
            batch.freeTextureVariable = lower(materialState.freeTextureVariable);
            batch.scriptTextureIndex = materialState.scriptTextureIndex;
            batch.textTextureIndex = materialState.textTextureIndex;
            batch.texcoordTransXVariable = lower(materialState.texcoordTransXVariable);
            batch.texcoordTransYVariable = lower(materialState.texcoordTransYVariable);
            batch.color = color;
            batch.specularColor = specularColor;
            batch.emissionColor = emissionColor;
            batch.specularPower = specularPower;
            batch.hasNormals = true;
            batch.textureAddressS = materialState.textureAddressS;
            batch.textureAddressT = materialState.textureAddressT;
            batch.alphaMode = alphaMode;
            batch.noZwrite = noZwrite;
            batch.noZcheck = noZcheck;
            batch.alphaScaleVariable = lower(alphaScaleVariable);
            batch.textureChanges = textureChanges;
            batch.baseMaterial = materialState;
            for (MaterialState::TextureChange& change : batch.textureChanges) {
                change.activationVariable = lower(change.activationVariable);
            }
            batch.vertexCount = batch.vertices.size();

            const auto canMergeOpaqueBatches = [](const Batch& first, const Batch& second) {
                return first.alphaMode == 0 && second.alphaMode == 0 && !first.noZwrite &&
                       !second.noZwrite && !first.noZcheck && !second.noZcheck &&
                       first.texturePath == second.texturePath &&
                       first.textureRoot == second.textureRoot &&
                       first.textureName == second.textureName &&
                       first.environmentTextureName == second.environmentTextureName &&
                       first.environmentStrength == second.environmentStrength &&
                       first.environmentMask.name == second.environmentMask.name &&
                       first.color == second.color && first.specularColor == second.specularColor &&
                       first.emissionColor == second.emissionColor &&
                       first.specularPower == second.specularPower &&
                       first.textured == second.textured && first.hasNormals == second.hasNormals &&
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
            };
            std::vector<Batch>& batches = destination->back().batches;
            const auto compatibleBatch =
                std::find_if(batches.begin(), batches.end(), [&](const Batch& existing) {
                    return canMergeOpaqueBatches(existing, batch);
                });
            if (compatibleBatch != batches.end()) {
                Batch& merged = *compatibleBatch;
                merged.vertices.insert(merged.vertices.end(), batch.vertices.begin(),
                                       batch.vertices.end());
                merged.vertexCount = merged.vertices.size();
                return;
            }
            batches.push_back(std::move(batch));
        };

    const auto canUseMaterialBatch = [](const Batch& batch) {
        return batch.alphaMode == 0 && !batch.noZwrite && !batch.noZcheck && !batch.textureArray &&
               batch.textureChanges.empty() &&
               batch.textureAddressS == TextureAddressMode::Repeat &&
               batch.textureAddressT == TextureAddressMode::Repeat && batch.lightmap.name.empty() &&
               batch.nightmap.name.empty() && batch.transmap.name.empty() &&
               batch.freeTextureVariable.empty() && batch.bumpmap.name.empty() &&
               batch.environmentMask.name.empty() &&
               std::all_of(batch.interiorLightIndexes.begin(), batch.interiorLightIndexes.end(),
                           [](int index) { return index < 0; }) &&
               batch.freeTextureName.empty() && batch.scriptTextureIndex < 0 &&
               batch.textTextureIndex < 0 && batch.texcoordTransXVariable.empty() &&
               batch.texcoordTransYVariable.empty() && batch.alphaScaleVariable.empty() &&
               batch.specularColor == std::array<double, 3>{} &&
               batch.emissionColor == std::array<double, 3>{} && batch.specularPower == 8.0;
    };
    const auto makeMaterialTexture = [](const Batch& source) {
        MaterialTextureSource result;
        result.texturePath = source.texturePath;
        result.textureRoot = source.textureRoot;
        result.textureName = source.textureName;
        return result;
    };
    const auto sameMaterialBatch = [&](const Batch& first, const Batch& second) {
        return canUseMaterialBatch(first) && canUseMaterialBatch(second) &&
               first.environmentTextureName == second.environmentTextureName &&
               first.environmentStrength == second.environmentStrength &&
               first.environmentMask.name == second.environmentMask.name &&
               first.textured == second.textured && first.hasNormals == second.hasNormals &&
               first.baseTextureLayer == second.baseTextureLayer &&
               first.textureLayer == second.textureLayer && second.materialColors.empty() &&
               second.materialTextures.empty();
    };
    const auto consolidateMaterialBatches = [&](std::vector<Batch>& batches) {
        if (!materialBatchingEnabled) {
            return;
        }
        std::vector<Batch> consolidated;
        consolidated.reserve(batches.size());
        for (Batch& source : batches) {
            auto target =
                std::find_if(consolidated.begin(), consolidated.end(), [&](const Batch& candidate) {
                    return candidate.materialTextures.size() < 8 &&
                           sameMaterialBatch(candidate, source);
                });
            if (target == consolidated.end()) {
                if (canUseMaterialBatch(source)) {
                    for (Vertex& vertex : source.vertices) {
                        vertex.layer = 0.0f;
                    }
                    source.materialColors.push_back({static_cast<float>(source.color[0]),
                                                     static_cast<float>(source.color[1]),
                                                     static_cast<float>(source.color[2]), 1.0f});
                    source.materialTextures.push_back(makeMaterialTexture(source));
                }
                consolidated.push_back(std::move(source));
                continue;
            }

            const std::size_t materialIndex = target->materialColors.size();
            for (Vertex& vertex : source.vertices) {
                vertex.layer = static_cast<float>(materialIndex);
            }
            target->vertices.insert(target->vertices.end(), source.vertices.begin(),
                                    source.vertices.end());
            target->vertexCount = target->vertices.size();
            target->materialColors.push_back({static_cast<float>(source.color[0]),
                                              static_cast<float>(source.color[1]),
                                              static_cast<float>(source.color[2]), 1.0f});
            target->materialTextures.push_back(makeMaterialTexture(source));
        }
        batches = std::move(consolidated);
        for (Batch& batch : batches) {
            if (batch.materialColors.size() < 2) {
                batch.materialColors.clear();
                batch.materialTextures.clear();
            }
        }
        const std::size_t materialBatchCount = static_cast<std::size_t>(
            std::count_if(batches.begin(), batches.end(),
                          [](const Batch& batch) { return batch.materialColors.size() >= 2; }));
        if (verboseObjLoadLogs && materialBatchCount != 0) {
            gameLog.Log("Material batches: " + std::to_string(materialBatchCount) + " from " +
                        std::to_string(batches.size()) + " total batches");
        }
    };

    std::unordered_map<std::string, std::vector<const ObjTriangle*>> groups;
    std::unordered_map<std::string, std::filesystem::path> groupTextures;
    std::unordered_map<std::string, std::string> groupTextureNames;
    std::unordered_map<std::string, std::string> groupEnvironmentNames;
    std::unordered_map<std::string, double> groupEnvironmentStrengths;
    std::unordered_map<std::string, std::array<double, 3>> groupColors;
    std::unordered_map<std::string, std::array<double, 3>> groupSpecularColors;
    std::unordered_map<std::string, std::array<double, 3>> groupEmissionColors;
    std::unordered_map<std::string, double> groupSpecularPowers;
    std::unordered_map<std::string, MaterialState> groupStates;
    std::vector<std::string> groupOrder;
    std::unordered_map<std::string, const MaterialState*> materialStatesByFilename;
    std::unordered_map<std::string, const MaterialState*> materialStatesByStem;
    std::unordered_map<std::string, std::vector<const MaterialState*>>
        materialStatesByStemOccurrence;
    std::unordered_map<int, const MaterialState*> implicitMaterialStatesByIndex;
    materialStatesByFilename.reserve(part.materialStates.size());
    materialStatesByStem.reserve(part.materialStates.size());
    for (const auto& entry : part.materialStates) {
        materialStatesByFilename.emplace(
            lower(std::filesystem::path(entry.first).filename().string()), &entry.second);
        materialStatesByStem.emplace(lower(std::filesystem::path(entry.first).stem().string()),
                                     &entry.second);
    }
    for (const MaterialState& state : part.materialStatesInOrder) {
        const std::filesystem::path statePath = state.textureName.empty()
                                                    ? state.texturePath
                                                    : std::filesystem::path(state.textureName);
        if (state.textureName.empty() && state.texturePath.empty() && state.materialIndex >= 0) {
            implicitMaterialStatesByIndex.emplace(state.materialIndex, &state);
        }
        std::vector<const MaterialState*>& states =
            materialStatesByStemOccurrence[lower(statePath.stem().string())];
        if (state.materialIndex > 10000) {
            gameLog.Warning("Ignoring out-of-range material index " +
                            std::to_string(state.materialIndex));
            continue;
        }
        if (state.materialIndex >= 0) {
            if (states.size() <= static_cast<std::size_t>(state.materialIndex)) {
                states.resize(static_cast<std::size_t>(state.materialIndex) + 1, nullptr);
            }
            states[static_cast<std::size_t>(state.materialIndex)] = &state;
        } else {
            states.push_back(&state);
        }
    }
    std::vector<std::pair<int, std::string>> indexedMaterials;
    indexedMaterials.reserve(materials.size());
    for (const auto& entry : materials) {
        if (entry.second.materialIndex >= 0) {
            const std::filesystem::path materialPath =
                entry.second.textureName.empty() ? entry.second.texturePath
                                                 : std::filesystem::path(entry.second.textureName);
            indexedMaterials.push_back(
                {entry.second.materialIndex, lower(materialPath.stem().string())});
        }
    }
    std::sort(indexedMaterials.begin(), indexedMaterials.end(),
              [](const auto& first, const auto& second) { return first.first < second.first; });
    std::unordered_map<std::string, int> textureOccurrences;
    std::unordered_map<int, int> materialOccurrenceByIndex;
    for (const auto& indexedMaterial : indexedMaterials) {
        const int occurrence = textureOccurrences[indexedMaterial.second]++;
        materialOccurrenceByIndex[indexedMaterial.first] = occurrence;
    }
    const std::filesystem::path fallbackTexturePath = part.texturePath;
    const std::string fallbackTextureName = part.textureName;
    bool hasTransparentMaterial = false;
    {
        TraceScope materialTrace("obj", "loadObj.groupMaterials");
        for (const auto& triangle : triangles) {
            const auto material = materials.find(triangle.material);
            std::filesystem::path texturePath =
                material != materials.end() && !material->second.texturePath.empty()
                    ? material->second.texturePath
                    : fallbackTexturePath;
            std::string textureName =
                material != materials.end() && !material->second.textureName.empty()
                    ? material->second.textureName
                    : fallbackTextureName;
            std::array<double, 3> color =
                material != materials.end() ? material->second.color : part.color;
            const std::array<double, 3> specularColor =
                material != materials.end() ? material->second.specular : std::array<double, 3>{};
            const std::array<double, 3> emissionColor =
                material != materials.end() ? material->second.emission : std::array<double, 3>{};
            const double specularPower =
                material != materials.end() ? material->second.specularPower : 8.0;
            const std::string key = triangle.material.empty() ? "__fallback__" : triangle.material;
            if (groups.find(key) == groups.end()) {
                groupOrder.push_back(key);
            }
            MaterialState state;
            bool matchedMaterialState = false;
            if (material != materials.end() && !part.materialStatesInOrder.empty() &&
                material->second.materialIndex >= 0) {
                const auto occurrence =
                    materialOccurrenceByIndex.find(material->second.materialIndex);
                const std::filesystem::path materialPath =
                    material->second.textureName.empty()
                        ? material->second.texturePath
                        : std::filesystem::path(material->second.textureName);
                const auto states =
                    materialStatesByStemOccurrence.find(lower(materialPath.stem().string()));
                if (occurrence != materialOccurrenceByIndex.end() &&
                    states != materialStatesByStemOccurrence.end() && occurrence->second >= 0 &&
                    static_cast<std::size_t>(occurrence->second) < states->second.size() &&
                    states->second[static_cast<std::size_t>(occurrence->second)] != nullptr) {
                    state = *states->second[static_cast<std::size_t>(occurrence->second)];
                } else {
                    const auto implicitState =
                        implicitMaterialStatesByIndex.find(material->second.materialIndex);
                    if (implicitState != implicitMaterialStatesByIndex.end()) {
                        state = *implicitState->second;
                    }
                }
                matchedMaterialState = true;
            }
            if (!textureName.empty() || !texturePath.empty()) {
                const std::filesystem::path statePath =
                    textureName.empty() ? texturePath : std::filesystem::path(textureName);
                const std::string stateKey = lower(statePath.filename().string());
                if (!matchedMaterialState) {
                    const auto exactState = materialStatesByFilename.find(stateKey);
                    if (exactState != materialStatesByFilename.end()) {
                        state = *exactState->second;
                    } else {
                        const std::string stateStem = lower(statePath.stem().string());
                        const auto matchingState = materialStatesByStem.find(stateStem);
                        if (matchingState != materialStatesByStem.end()) {
                            state = *matchingState->second;
                        } else {
                            const auto matchingMaterial =
                                materialStatesByStem.find(lower(triangle.material));
                            if (matchingMaterial != materialStatesByStem.end()) {
                                state = *matchingMaterial->second;
                            }
                        }
                    }
                }
            }
            if (part.isShadow && state.alphaMode == 0) {
                state.alphaMode = 2;
            }
            if (!state.textureName.empty()) {
                textureName = state.textureName;
            }
            groups[key].push_back(&triangle);
            groupTextures[key] = texturePath;
            groupTextureNames[key] = textureName;
            groupEnvironmentNames[key] = state.environmentTextureName;
            groupEnvironmentStrengths[key] = state.environmentStrength;
            groupColors[key] = color;
            groupSpecularColors[key] = specularColor;
            groupEmissionColors[key] = emissionColor;
            groupSpecularPowers[key] = specularPower;
            groupStates[key] = state;
            hasTransparentMaterial =
                hasTransparentMaterial || state.alphaMode != 0 || state.noZwrite || state.noZcheck;
        }
    }
    DisplayPart displayPart;
    displayPart.viewpoint = part.viewpoint;
    displayPart.renderType = part.renderType;
    displayPart.fixed = part.fixed;
    displayPart.isShadow = part.isShadow;
    displayPart.castsShadow = part.castsShadow;
    displayPart.transparent = hasTransparentMaterial;
    displayPart.lodIndex = part.lodIndex;
    displayPart.meshName =
        part.bundleEntry.empty() ? part.objPath.filename().string() : part.bundleEntry;
    displayPart.visibleVariable = lower(part.visibleVariable);
    displayPart.visibleValue = part.visibleValue;
    displayPart.meshIdentifier = part.meshIdentifier;
    displayPart.animationParent = part.animationParent;
    displayPart.mouseEvent = part.mouseEvent;
    displayPart.backFaceCulling = parsed->backFaceCulling;
    displayPart.center = boundsCenter;
    displayPart.size = boundsSize;
    displayPart.radius = boundsRadius;
    displayPart.animations = std::move(animations);
    displayPart.interiorLightIndexes = part.interiorLightIndexes;
    displayPart.enhancedLightIndexes = part.enhancedLightIndexes;
    for (const std::size_t lightIndex : part.enhancedLightIndexes) {
        if (lightIndex >= enhancedLights.size()) {
            continue;
        }
        const ModelEnhancedLight& light = enhancedLights[lightIndex];
        const std::size_t requiredParameters = light.enhanced ? 22 : 11;
        if (light.parameters.size() < requiredParameters) {
            continue;
        }
        DisplayPart::EnhancedLightBatch lightBatch;
        lightBatch.lightIndex = lightIndex;
        lightBatch.sourceId = openbus::app::busOverrideLightId("enhanced", lightIndex);
        lightBatch.batch.baseTextureName =
            light.textureName.empty() ? "Texture/light.bmp" : light.textureName;
        lightBatch.batch.textureName = lightBatch.batch.baseTextureName;
        lightBatch.batch.textureRoot = part.objPath.parent_path();
        lightBatch.batch.sourceMeshPath = part.objPath;
        lightBatch.batch.textureAlphaOnly = true;
        lightBatch.batch.alphaMode = 2;
        lightBatch.batch.noZwrite = true;
        lightBatch.batch.emissionColor = {1.0, 1.0, 1.0};
        displayPart.enhancedLightBatches.push_back(std::move(lightBatch));
    }
    const std::string wheelVariable = lower(part.wheelAnimation.rotationVariable);
    if (wheelVariable.rfind("wheel_rotation_", 0) == 0) {
        const std::size_t axleStart = std::string("wheel_rotation_").size();
        const std::size_t sideSeparator = wheelVariable.find('_', axleStart);
        if (sideSeparator != std::string::npos) {
            try {
                const int axleIndex =
                    std::stoi(wheelVariable.substr(axleStart, sideSeparator - axleStart));
                const std::string side = wheelVariable.substr(sideSeparator + 1);
                if (axleIndex >= 0 && (side == "l" || side == "r")) {
                    displayPart.odeWheelIndex = axleIndex * 2 + (side == "r" ? 1 : 0);
                }
            } catch (const std::exception&) {
                displayPart.odeWheelIndex = -1;
            }
        }
    }
    destination->push_back(std::move(displayPart));
    for (const std::string& key : groupOrder) {
        const MaterialState& state = groupStates[key];
        makeBatch(groups[key], groupTextures[key], groupTextureNames[key], groupColors[key],
                  groupSpecularColors[key], groupEmissionColors[key], groupSpecularPowers[key],
                  groupEnvironmentNames[key], groupEnvironmentStrengths[key], state.alphaMode,
                  state.noZwrite, state.noZcheck, state.alphaScaleVariable, state.textureChanges,
                  state);
    }
    consolidateMaterialBatches(destination->back().batches);
    for (Batch& batch : destination->back().batches) {
        batch.visibilitySwitched = !destination->back().visibleVariable.empty();
    }
    cacheReflectionTextureIndices(destination->back());
    invalidateDiligentAsset();
    if (verboseObjLoadLogs) {
        for (const Batch& batch : destination->back().batches) {
            gameLog.Debug("OBJ batch: " + part.objPath.filename().string() +
                          " vertices=" + std::to_string(batch.vertexCount) +
                          " alpha=" + std::to_string(batch.alphaMode) +
                          " noZwrite=" + (batch.noZwrite ? "true" : "false") +
                          " texture=" + batch.textureName + " transmap=" + batch.transmap.name);
        }
    }
}

void Vehicle::ensureLoaded(RenderViewContext context, double viewDistance,
                           std::chrono::steady_clock::time_point frameDeadline) {
    TraceScope trace("obj", "ensureLoaded");
    const int selectedLod = lodForDistance(viewDistance);
    activeLod = selectedLod;
    bool loadedPart = false;
    const bool immediateLoad = loadingPolicy.modelMode == AssetLoadingMode::Eager;
    static const std::size_t maxObjWorkers = [] {
        if (const char* value = openbus::getEnvironment("OPENBUS_OBJ_WORKERS")) {
            try {
                return static_cast<std::size_t>(std::clamp(std::stoi(value), 1, 64));
            } catch (const std::exception&) {
            }
        }
        const unsigned int concurrency = std::thread::hardware_concurrency();
        if (concurrency == 0) {
            return static_cast<std::size_t>(8);
        }
        return static_cast<std::size_t>(std::clamp(static_cast<int>(concurrency), 4, 32));
    }();
    static const std::size_t maxObjLoadsPerFrame = [] {
        if (const char* value = openbus::getEnvironment("OPENBUS_OBJ_LOADS_PER_FRAME")) {
            try {
                return static_cast<std::size_t>(std::clamp(std::stoi(value), 1, 128));
            } catch (const std::exception&) {
            }
        }
        return static_cast<std::size_t>(8);
    }();
    const std::size_t maxLoadsThisFrame = immediateLoad ? pendingParts.size() : maxObjLoadsPerFrame;
    const auto budgetReached = [&] {
        return !immediateLoad && std::chrono::steady_clock::now() >= frameDeadline;
    };

    std::size_t activeObjWorkers = 0;
    for (const Part& part : pendingParts) {
        if (!part.objRequest) {
            continue;
        }
        if (part.objRequest->future.wait_for(std::chrono::milliseconds(0)) !=
            std::future_status::ready) {
            ++activeObjWorkers;
        }
    }

    using openbus::app::vehicle::VehiclePartLoadPriority;
    const auto loadPriority = [&](const Part& candidate) {
        return openbus::app::vehicle::vehiclePartLoadPriority(
            openbus::rendering::viewpointMatches(candidate.viewpoint, context), candidate.lodIndex,
            selectedLod);
    };
    // Eager loads parse required parts synchronously, so only the rest are queued; deferred
    // loads queue required parts before prefetching the other LODs of this view.
    const auto requestParts = [&](auto shouldRequest) {
        for (Part& part : pendingParts) {
            if (part.objRequest || activeObjWorkers >= maxObjWorkers || !shouldRequest(part)) {
                continue;
            }
            part.objRequest = std::make_shared<ObjRequest>();
            part.objRequest->future = parsedObjFuture(part.objPath, part.bundleEntry);
            ++activeObjWorkers;
        }
    };
    if (immediateLoad) {
        requestParts([&](const Part& part) {
            return loadPriority(part) != VehiclePartLoadPriority::Required;
        });
    } else {
        requestParts([&](const Part& part) {
            return loadPriority(part) == VehiclePartLoadPriority::Required;
        });
        requestParts([&](const Part& part) {
            return loadPriority(part) == VehiclePartLoadPriority::Prefetch;
        });
    }

    std::size_t loadedThisFrame = 0;
    auto part = pendingParts.begin();
    while (part != pendingParts.end() && loadedThisFrame < maxLoadsThisFrame) {
        if (budgetReached()) {
            break;
        }
        if (loadPriority(*part) != VehiclePartLoadPriority::Required) {
            ++part;
            continue;
        }
        std::shared_ptr<ParsedObj> parsed;
        if (part->objRequest) {
            if (!immediateLoad && part->objRequest->future.wait_for(std::chrono::milliseconds(0)) !=
                                      std::future_status::ready) {
                ++part;
                continue;
            }
            parsed = part->objRequest->future.get();
        } else if (immediateLoad) {
            parsed = parsedObjFuture(part->objPath, part->bundleEntry).get();
        } else {
            ++part;
            continue;
        }
        loadObj(*part, parsed);
        part = pendingParts.erase(part);
        loadedPart = true;
        ++loadedThisFrame;
    }

    auto backgroundPart = pendingParts.begin();
    while (backgroundPart != pendingParts.end() && loadedThisFrame < maxLoadsThisFrame) {
        if (budgetReached()) {
            break;
        }
        if (loadPriority(*backgroundPart) == VehiclePartLoadPriority::Required ||
            !backgroundPart->objRequest ||
            backgroundPart->objRequest->future.wait_for(std::chrono::milliseconds(0)) !=
                std::future_status::ready) {
            ++backgroundPart;
            continue;
        }
        const std::shared_ptr<ParsedObj> parsed = backgroundPart->objRequest->future.get();
        loadObj(*backgroundPart, parsed);
        backgroundPart = pendingParts.erase(backgroundPart);
        loadedPart = true;
        ++loadedThisFrame;
    }
    hasLoadedInitialView = true;
    if (loadedPart) {
        rebuildDisplayOrder();
    }
    if (pendingParts.empty() && !displayLists.empty() && !sharedDisplayListsCached) {
        cacheSharedDisplayLists();
    }
    loaded = !displayLists.empty() || !pendingParts.empty();
    if (!loggedAllObjectsLoaded && pendingParts.empty() && loaded) {
        gameLog.Log("All objects loaded. bodyParts=" + std::to_string(displayLists.size()) +
                    " wheelParts=generic");
        loggedAllObjectsLoaded = true;
    }
}
