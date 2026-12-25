#include "render/diligent/DiligentSceneryAssetCache.h"

#include "core/Environment.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "core/PerfTrace.h"
#include "render/map/PreparedMapScenery.h"
#include "render/diligent/DiligentTexture2D.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <ThirdParty/Vulkan-Headers/include/vulkan/vulkan.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngineVulkan/interface/RenderDeviceVk.h>

#include <algorithm>
#include <cfenv>
#include <bit>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <exception>
#include <future>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#elif defined(__linux__)
#include <dlfcn.h>
#endif

namespace openbus::rendering {
namespace {

constexpr auto activeSceneryUploadBudget = std::chrono::milliseconds(4);
constexpr auto initialSceneryWarmupUploadBudget = std::chrono::milliseconds(12);
#ifdef OPENBUS_SCENERY_ALLOCATION_RETRY_TEST_DELAY_MS
constexpr auto sceneryAllocationRetryDelay =
    std::chrono::milliseconds(OPENBUS_SCENERY_ALLOCATION_RETRY_TEST_DELAY_MS);
#else
constexpr auto sceneryAllocationRetryDelay = std::chrono::seconds(30);
#endif
constexpr std::size_t minAsyncSceneryMipSourceBytes = std::size_t{1} << 20;
constexpr std::size_t maxAsyncSceneryMipBytes = std::size_t{128} << 20;

std::optional<std::uint64_t> queryVulkanDeviceLocalMemory(Diligent::IRenderDevice& device) {
    Diligent::RefCntAutoPtr<Diligent::IRenderDeviceVk> vulkanDevice{&device,
                                                                    Diligent::IID_RenderDeviceVk};
    if (!vulkanDevice) {
        return std::nullopt;
    }

#if defined(_WIN32)
    struct VulkanLoader {
        HMODULE module = LoadLibraryW(L"vulkan-1.dll");
        ~VulkanLoader() {
            if (module != nullptr) {
                FreeLibrary(module);
            }
        }
    } loader;
    if (loader.module == nullptr) {
        return std::nullopt;
    }
    const auto getInstanceProcAddr = reinterpret_cast<PFN_vkGetInstanceProcAddr>(
        GetProcAddress(loader.module, "vkGetInstanceProcAddr"));
#elif defined(__linux__)
    struct VulkanLoader {
        void* module = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
        ~VulkanLoader() {
            if (module != nullptr) {
                dlclose(module);
            }
        }
    } loader;
    if (loader.module == nullptr) {
        return std::nullopt;
    }
    const auto getInstanceProcAddr =
        reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(loader.module, "vkGetInstanceProcAddr"));
#else
    return std::nullopt;
#endif
    if (getInstanceProcAddr == nullptr) {
        return std::nullopt;
    }
    const auto getPhysicalDeviceProperties = reinterpret_cast<PFN_vkGetPhysicalDeviceProperties>(
        getInstanceProcAddr(vulkanDevice->GetVkInstance(), "vkGetPhysicalDeviceProperties"));
    const auto getPhysicalDeviceMemoryProperties =
        reinterpret_cast<PFN_vkGetPhysicalDeviceMemoryProperties>(getInstanceProcAddr(
            vulkanDevice->GetVkInstance(), "vkGetPhysicalDeviceMemoryProperties"));
    if (getPhysicalDeviceProperties == nullptr || getPhysicalDeviceMemoryProperties == nullptr) {
        return std::nullopt;
    }

    VkPhysicalDevice physicalDevice = vulkanDevice->GetVkPhysicalDevice();
    VkPhysicalDeviceProperties deviceProperties{};
    getPhysicalDeviceProperties(physicalDevice, &deviceProperties);
    if (deviceProperties.deviceType != VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
        return std::nullopt;
    }

    VkPhysicalDeviceMemoryProperties memoryProperties{};
    getPhysicalDeviceMemoryProperties(physicalDevice, &memoryProperties);
    std::uint64_t localMemory = 0;
    for (std::uint32_t index = 0; index < memoryProperties.memoryHeapCount; ++index) {
        const VkMemoryHeap& heap = memoryProperties.memoryHeaps[index];
        if ((heap.flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0 &&
            localMemory <= std::numeric_limits<std::uint64_t>::max() - heap.size) {
            localMemory += heap.size;
        }
    }
    return localMemory == 0 ? std::nullopt : std::optional<std::uint64_t>{localMemory};
}

} // namespace

DiligentSceneryAssetCache::DiligentSceneryAssetCache(Diligent::IRenderDevice& device,
                                                     bool generateMipmaps, double textureScale)
    : device_(device), generateMipmaps_(generateMipmaps), textureScale_(textureScale),
      stagedUploads_(parseEnabledFlag(openbus::getEnvironment("OPENBUS_STAGED_SCENERY_UPLOADS"))),
      asyncSceneryMips_(stagedUploads_ &&
                        parseEnabledFlag(openbus::getEnvironment("OPENBUS_ASYNC_SCENERY_MIPS"))),
      workerPool_(openbus::AssetWorkerPool::acquireShared()),
      workerCount_(workerPool_->workerCount()) {
    diligent_detail::validateTextureScale(textureScale_);
    constexpr std::size_t fallbackBudgetBytes = std::size_t{4} << 30;
    const std::uint64_t reportedLocalMemory = device_.GetAdapterInfo().Memory.LocalMemory;
    const std::optional<std::uint64_t> vulkanLocalMemory =
        reportedLocalMemory == 0 ? queryVulkanDeviceLocalMemory(device_) : std::nullopt;
    const std::uint64_t localMemory =
        reportedLocalMemory != 0 ? reportedLocalMemory : vulkanLocalMemory.value_or(0);
    const std::uint64_t requestedBudget =
        localMemory != 0 ? localMemory - localMemory / 10 : fallbackBudgetBytes;
    textureBudgetBytes_ = static_cast<std::size_t>(
        std::min<std::uint64_t>(requestedBudget, std::numeric_limits<std::size_t>::max()));
    textureLog.Info("Diligent scenery texture cache budget: " +
                    std::to_string(textureBudgetBytes_ / (1024U * 1024U)) + " MiB (90% of " +
                    (localMemory != 0 ? std::to_string(localMemory / (1024U * 1024U)) +
                                            " MiB device-local "
                                            "memory from " +
                                            (reportedLocalMemory != 0 ? "Diligent" : "Vulkan")
                                      : "fallback budget; device-local memory unavailable") +
                    ", adapter local memory reported: " +
                    std::to_string(reportedLocalMemory / (1024U * 1024U)) + " MiB)");
    textureLog.Info("Diligent scenery asset worker count: " + std::to_string(workerCount_));
}

void DiligentSceneryAssetCache::requireOwnerThread() const {
    ownerThread_.requireOwnerThread(
        "Diligent scenery cache must be accessed on its owning render thread");
}

DiligentSceneryAssetCache::~DiligentSceneryAssetCache() {
    if (!ownerThread_.isOwnerThread()) {
        textureLog.Error("Diligent scenery cache must be destroyed on its owning render thread");
        std::terminate();
    }
    for (auto& [key, pending] : pending_) {
        (void)key;
        pending.preparation.wait();
    }
    for (auto& [key, pending] : pendingSeasonalTextures_) {
        (void)key;
        pending.decoded.wait();
    }
    if (pendingMipPreparation_) {
        stagedAsset_.reset();
        discardStaleMipPreparation();
        if (pendingMipPreparation_) {
            pendingMipPreparation_->preparation.wait();
            discardStaleMipPreparation();
        }
    }
}

std::string DiligentSceneryAssetCache::makeKey(const std::filesystem::path& configPath,
                                               const std::filesystem::path& omsiRoot) {
    std::string config = openbus::pathToUtf8(configPath.lexically_normal());
    std::string root = openbus::pathToUtf8(omsiRoot.lexically_normal());
#if defined(_WIN32) || defined(WIN32)
    const auto normalizeCase = [](std::string& value) {
        std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
            return static_cast<char>(std::tolower(character));
        });
    };
    normalizeCase(config);
    normalizeCase(root);
#endif
    return std::to_string(config.size()) + ":" + config + std::to_string(root.size()) + ":" + root;
}

std::string DiligentSceneryAssetCache::makeTextureKey(const std::filesystem::path& texturePath) {
    std::string key = openbus::pathToUtf8(texturePath.lexically_normal());
#if defined(_WIN32) || defined(WIN32)
    std::transform(key.begin(), key.end(), key.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
#endif
    return key;
}

std::string DiligentSceneryAssetCache::makeGpuTextureKey(const std::filesystem::path& texturePath,
                                                         bool generateMipmaps,
                                                         double textureScale) {
    return makeTextureKey(texturePath) + "|" + (generateMipmaps ? "m|" : "n|") +
           std::to_string(std::bit_cast<std::uint64_t>(textureScale));
}

void DiligentSceneryAssetCache::pruneUnusedTextures() {
    for (auto texture = sharedTextures_.begin(); texture != sharedTextures_.end();) {
        if (!texture->second.texture.expired()) {
            ++texture;
            continue;
        }
        residentTextureBytes_ -= texture->second.estimatedBytes;
        texture = sharedTextures_.erase(texture);
    }
    for (auto texture = retiredTextures_.begin(); texture != retiredTextures_.end();) {
        if (!texture->resource.texture.expired()) {
            ++texture;
            continue;
        }
        residentTextureBytes_ -= texture->resource.estimatedBytes;
        texture = retiredTextures_.erase(texture);
    }
}

void DiligentSceneryAssetCache::restoreRetiredTexture(const std::string& key) {
    if (sharedTextures_.contains(key)) {
        return;
    }
    auto best = retiredTextures_.end();
    double bestScale = 0.0;
    for (auto entry = retiredTextures_.begin(); entry != retiredTextures_.end(); ++entry) {
        if (entry->key != key) {
            continue;
        }
        const auto texture = entry->resource.texture.lock();
        if (texture && texture->effectiveTextureScale() > bestScale) {
            best = entry;
            bestScale = texture->effectiveTextureScale();
        }
    }
    if (best != retiredTextures_.end()) {
        sharedTextures_.emplace(key, best->resource);
        retiredTextures_.erase(best);
    }
}

bool DiligentSceneryAssetCache::hasReadyTexture(const std::vector<std::string>& keys) const {
    return std::any_of(keys.begin(), keys.end(), [this](const std::string& key) {
        const auto cached = sharedTextures_.find(key);
        const auto texture =
            cached == sharedTextures_.end() ? nullptr : cached->second.texture.lock();
        return texture && texture->effectiveTextureScale() >= textureScale_;
    });
}

std::vector<std::string> DiligentSceneryAssetCache::unreadyStagedTextures() const {
    std::vector<std::string> keys;
    for (const auto& [path, texture] : stagedAsset_->textures) {
        if (!texture || texture->effectiveTextureScale() < textureScale_) {
            keys.push_back(
                makeGpuTextureKey(openbus::pathFromUtf8(path), generateMipmaps_, textureScale_));
        }
    }
    return keys;
}

void DiligentSceneryAssetCache::deferAssetReplacement(const std::string& key,
                                                      std::vector<std::string> textureKeys,
                                                      bool allocationFailed) {
    pruneUnusedTextures();
    staleAssetKeys_.erase(key);
    incompleteAssetKeys_.insert(key);
    incompleteAssetRetryBytes_.insert_or_assign(key, residentTextureBytes_);
    incompleteAssetTextureKeys_.insert_or_assign(key, std::move(textureKeys));
    if (allocationFailed) {
        incompleteAssetAllocationRetry_.insert_or_assign(key, std::chrono::steady_clock::now() +
                                                                  sceneryAllocationRetryDelay);
    } else {
        incompleteAssetAllocationRetry_.erase(key);
    }
    textureLog.Warning("Keeping the previous scenery asset because its replacement could not "
                       "allocate all textures at the requested quality; it will be retried if "
                       "texture memory becomes available, the quality changes, or a failed "
                       "allocation is retried.");
}

void DiligentSceneryAssetCache::discardStaleMipPreparation() {
    if (!pendingMipPreparation_) {
        return;
    }
    const auto& pending = *pendingMipPreparation_;
    bool cancelled = false;
    {
        std::lock_guard lock(pending.state->mutex);
        cancelled = pending.state->cancelled;
    }
    if (!cancelled && stagedAsset_ && pending.assetKey == stagedAsset_->key &&
        pending.qualityRevision == textureQualityRevision_ &&
        stagedAsset_->nextTexture < stagedAsset_->texturePaths.size() &&
        pending.textureKey ==
            openbus::pathToUtf8(
                stagedAsset_->texturePaths[stagedAsset_->nextTexture].lexically_normal())) {
        const auto image = stagedAsset_->prepared.decodedTextures.find(pending.textureKey);
        if (image != stagedAsset_->prepared.decodedTextures.end() &&
            image->second == pending.source.lock()) {
            return;
        }
    }
    {
        std::lock_guard lock(pendingMipPreparation_->state->mutex);
        pendingMipPreparation_->state->cancelled = true;
        pendingMipPreparation_->state->stop.request_stop();
        pendingMipPreparation_->state->result.reset();
    }
    if (pendingMipPreparation_->preparation.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready) {
        return;
    }
    auto preparation = std::move(pendingMipPreparation_->preparation);
    pendingMipPreparation_.reset();
    try {
        (void)preparation.get();
    } catch (const std::exception& error) {
        textureLog.Warning(std::string("Discarded stale scenery mip preparation failed: ") +
                           error.what());
    }
}

std::shared_ptr<DiligentTexture2D> DiligentSceneryAssetCache::getOrCreateTexture(
    const std::filesystem::path& path, const Image& image,
    std::optional<diligent_detail::PreparedRgbaMipChain>* prepared, bool* uploadAttempted,
    bool* allocationFailed) {
    if (uploadAttempted) {
        *uploadAttempted = false;
    }
    if (allocationFailed) {
        *allocationFailed = false;
    }
    const std::string requestedKey = makeGpuTextureKey(path, generateMipmaps_, textureScale_);
    auto cached = sharedTextures_.find(requestedKey);
    if (cached != sharedTextures_.end()) {
        if (auto texture = cached->second.texture.lock();
            texture && texture->effectiveTextureScale() >= textureScale_) {
            return texture;
        }
    }
    pruneUnusedTextures();
    restoreRetiredTexture(requestedKey);
    cached = sharedTextures_.find(requestedKey);
    std::shared_ptr<DiligentTexture2D> reducedCachedTexture;
    if (cached != sharedTextures_.end()) {
        if (std::shared_ptr<DiligentTexture2D> texture = cached->second.texture.lock()) {
            if (texture->effectiveTextureScale() >= textureScale_) {
                return texture;
            }
            reducedCachedTexture = std::move(texture);
        } else {
            residentTextureBytes_ -= cached->second.estimatedBytes;
            sharedTextures_.erase(cached);
        }
    }
    cached = sharedTextures_.find(requestedKey);

    const std::size_t availableBytes =
        textureBudgetBytes_ - std::min(textureBudgetBytes_, residentTextureBytes_);
    const std::optional<double> selectedScale = diligent_detail::selectRgbaTextureScale(
        image.width, image.height, textureScale_, generateMipmaps_, availableBytes);
    if (reducedCachedTexture && (!selectedScale || *selectedScale < textureScale_)) {
        return reducedCachedTexture;
    }
    if (!selectedScale) {
        textureLog.Warning("Diligent scenery texture omitted because its VRAM budget is full: " +
                           openbus::pathToUtf8(path));
        return {};
    }
    const double uploadScale = *selectedScale;
    std::size_t estimatedBytes = diligent_detail::estimateRgbaTextureBytes(
        image.width, image.height, uploadScale, generateMipmaps_);

    std::shared_ptr<DiligentTexture2D> texture;
    try {
        if (prepared && *prepared && (*prepared)->source.get() != &image) {
            throw std::logic_error("Prepared scenery mips do not match the source image");
        }
        if (prepared && *prepared && (*prepared)->textureScale != uploadScale) {
            prepared->reset();
        }
        if (uploadAttempted) {
            *uploadAttempted = true;
        }
        if (prepared && *prepared && generateMipmaps_) {
            texture = std::make_shared<DiligentTexture2D>(device_, std::move(**prepared));
            prepared->reset();
        } else {
            texture =
                std::make_shared<DiligentTexture2D>(device_, image, generateMipmaps_, uploadScale);
        }
    } catch (const DiligentTextureCreationError& error) {
        if (prepared) {
            prepared->reset();
        }
        if (allocationFailed) {
            *allocationFailed = true;
        }
        textureLog.Warning("Diligent scenery texture could not be allocated: " +
                           openbus::pathToUtf8(path) + ": " + error.what());
        return reducedCachedTexture;
    }
    if (allocationFailed && texture->effectiveTextureScale() < uploadScale) {
        *allocationFailed = true;
    }
    estimatedBytes = texture->estimatedGpuBytes();
    if (estimatedBytes >
        textureBudgetBytes_ - std::min(textureBudgetBytes_, residentTextureBytes_)) {
        textureLog.Warning("Diligent scenery texture exceeded its remaining VRAM budget: " +
                           openbus::pathToUtf8(path));
        return reducedCachedTexture;
    }
    if (reducedCachedTexture && texture->effectiveTextureScale() < textureScale_) {
        return reducedCachedTexture;
    }
    if (reducedCachedTexture) {
        retiredTextures_.push_back({requestedKey, cached->second});
        cached->second = SharedTextureEntry{texture, estimatedBytes};
    } else {
        sharedTextures_.emplace(requestedKey, SharedTextureEntry{texture, estimatedBytes});
    }
    residentTextureBytes_ += estimatedBytes;
    if (texture->effectiveTextureScale() < textureScale_) {
        textureLog.Warning("Diligent scenery texture uploaded at reduced scale " +
                           std::to_string(texture->effectiveTextureScale()) + ": " +
                           openbus::pathToUtf8(path));
    }
    return texture;
}

bool DiligentSceneryAssetCache::request(const std::filesystem::path& configPath,
                                        const std::filesystem::path& omsiRoot) {
    requireOwnerThread();
    TraceScope trace("filesystem", "DiligentSceneryAssetCache.requestAsset");
    const std::string key = makeKey(configPath, omsiRoot);
    if (retentionEnabled_ && !retainedAssetKeys_.contains(key)) {
        throw std::logic_error("Diligent scenery asset was not included in the retained set");
    }
    if (pending_.contains(key) || queuedKeys_.contains(key) ||
        (stagedAsset_ && stagedAsset_->key == key)) {
        return false;
    }
    if (assets_.contains(key) && !staleAssetKeys_.contains(key)) {
        const auto retryAt = incompleteAssetRetryBytes_.find(key);
        const auto textures = incompleteAssetTextureKeys_.find(key);
        const auto allocationRetry = incompleteAssetAllocationRetry_.find(key);
        const bool allocationRetryDue = allocationRetry != incompleteAssetAllocationRetry_.end() &&
                                        std::chrono::steady_clock::now() >= allocationRetry->second;
        const bool sharedReady =
            textures != incompleteAssetTextureKeys_.end() && hasReadyTexture(textures->second);
        if (!incompleteAssetKeys_.contains(key) || retryAt == incompleteAssetRetryBytes_.end() ||
            (allocationRetry != incompleteAssetAllocationRetry_.end()
                 ? !allocationRetryDue
                 : !sharedReady && residentTextureBytes_ >= retryAt->second)) {
            return false;
        }
        staleAssetKeys_.insert(key);
    }
    queued_.push_back({key, configPath, omsiRoot});
    queuedKeys_.insert(key);
    incompleteAssetAllocationRetry_.erase(key);
    scheduleQueued();
    return true;
}

bool DiligentSceneryAssetCache::requestSeasonalTexture(const std::filesystem::path& texturePath) {
    requireOwnerThread();
    TraceScope trace("filesystem", "DiligentSceneryAssetCache.requestTexture");
    const std::string key = makeTextureKey(texturePath);
    if (retentionEnabled_ && !retainedSeasonalTextureKeys_.contains(key)) {
        throw std::logic_error("Diligent seasonal texture was not included in the retained set");
    }
    if (pendingSeasonalTextures_.contains(key) || queuedSeasonalTextureKeys_.contains(key)) {
        return false;
    }
    if (seasonalTextures_.contains(key) && !staleSeasonalTextureKeys_.contains(key)) {
        const auto retryAt = incompleteSeasonalTextureRetryBytes_.find(key);
        const auto textures = incompleteSeasonalTextureKeys_.find(key);
        const auto allocationRetry = incompleteSeasonalAllocationRetry_.find(key);
        const bool allocationRetryDue =
            allocationRetry != incompleteSeasonalAllocationRetry_.end() &&
            std::chrono::steady_clock::now() >= allocationRetry->second;
        const bool sharedReady =
            textures != incompleteSeasonalTextureKeys_.end() && hasReadyTexture(textures->second);
        if (retryAt == incompleteSeasonalTextureRetryBytes_.end() ||
            (allocationRetry != incompleteSeasonalAllocationRetry_.end()
                 ? !allocationRetryDue
                 : !sharedReady && residentTextureBytes_ >= retryAt->second)) {
            return false;
        }
        staleSeasonalTextureKeys_.insert(key);
    }
    queuedSeasonalTextures_.push_back({key, texturePath});
    queuedSeasonalTextureKeys_.insert(key);
    incompleteSeasonalAllocationRetry_.erase(key);
    scheduleSeasonalTextures();
    return true;
}

std::size_t DiligentSceneryAssetCache::scheduleQueued() {
    std::size_t scheduled = 0;
    while (!queued_.empty() && pending_.size() < workerCount_) {
        const Request request = queued_.front();
        std::future<PreparedSceneryAsset> preparation =
            submit([this, configPath = request.configPath, omsiRoot = request.omsiRoot] {
                TraceScope trace("filesystem", "DiligentSceneryAssetCache.prepareAsset");
                textureLog.Trace("Preparing Diligent scenery asset: " +
                                 openbus::pathToUtf8(configPath));
                if (!std::filesystem::is_regular_file(configPath)) {
                    throw std::runtime_error("Diligent scenery config is not a regular file: " +
                                             openbus::pathToUtf8(configPath));
                }
                const auto prepareStart = std::chrono::steady_clock::now();
                PreparedSceneryAsset prepared =
                    prepareSceneryAsset(configPath, omsiRoot, textureImages_);
                const auto prepareTime = std::chrono::duration_cast<std::chrono::milliseconds>(
                                             std::chrono::steady_clock::now() - prepareStart)
                                             .count();
                textureLog.Trace(
                    "Prepared Diligent scenery asset: " + openbus::pathToUtf8(configPath) + " in " +
                    std::to_string(prepareTime) + " ms");
                return prepared;
            });
        pending_.emplace(request.key,
                         PendingAssetPreparation{request.configPath, std::move(preparation)});
        pendingOrder_.push_back(request.key);
        queuedKeys_.erase(request.key);
        queued_.pop_front();
        ++scheduled;
    }
    return scheduled;
}

std::size_t DiligentSceneryAssetCache::scheduleSeasonalTextures() {
    std::size_t scheduled = 0;
    while (!queuedSeasonalTextures_.empty() && pendingSeasonalTextures_.size() < workerCount_) {
        const SeasonalTextureRequest request = queuedSeasonalTextures_.front();
        std::future<std::shared_ptr<Image>> decoded = submit([this, path = request.path] {
            TraceScope trace("filesystem", "DiligentSceneryAssetCache.decodeTexture");
            if (!std::filesystem::is_regular_file(path)) {
                throw std::runtime_error("Diligent seasonal texture is not a regular file: " +
                                         openbus::pathToUtf8(path));
            }
            const std::string imageKey = openbus::pathToUtf8(path.lexically_normal());
            return textureImages_.getOrDecode(imageKey, path, [&path] {
                textureLog.Trace("Reading Diligent seasonal scenery image: " +
                                 openbus::pathToUtf8(path));
                auto image = std::make_shared<Image>();
                if (!TextureLoader::readImage(path, *image)) {
                    throw std::runtime_error("Could not decode Diligent seasonal texture: " +
                                             openbus::pathToUtf8(path));
                }
                return image;
            });
        });
        pendingSeasonalTextures_.emplace(request.key,
                                         PendingSeasonalTexture{request.path, std::move(decoded)});
        pendingSeasonalTextureOrder_.push_back(request.key);
        queuedSeasonalTextureKeys_.erase(request.key);
        queuedSeasonalTextures_.pop_front();
        ++scheduled;
    }
    return scheduled;
}

void DiligentSceneryAssetCache::beginStagedUpload(std::string key, PreparedSceneryAsset prepared) {
    if (prepared.preparationError) {
        std::rethrow_exception(prepared.preparationError);
    }
    StagedAssetUpload upload;
    upload.key = std::move(key);
    upload.prepared = std::move(prepared);
    std::unordered_set<std::string> seen;
    const auto add = [&](const std::filesystem::path& path) {
        if (!path.empty() && seen.insert(openbus::pathToUtf8(path.lexically_normal())).second) {
            upload.texturePaths.push_back(path);
        }
    };
    for (const auto& source : upload.prepared.batches) {
        add(source.texturePath);
        add(source.transmapTexturePath);
        add(source.lightmap.path);
        add(source.nightmap.path);
        add(source.bumpmap.path);
        add(source.environment.path);
        add(source.environmentMask.path);
        add(source.freeTexturePath);
        for (const auto& texture : source.itemLightmaps) {
            add(texture.path);
        }
        for (const auto& texture : source.itemNightmaps) {
            add(texture.path);
        }
    }
    for (const auto& source : upload.prepared.treeBatches) {
        add(source.texturePath);
    }
    stagedAsset_.emplace(std::move(upload));
}

bool DiligentSceneryAssetCache::advanceStagedUpload() {
    if (!stagedAsset_) {
        throw std::logic_error("No Diligent scenery upload is staged");
    }
    try {
        const auto uploadTexture = [&](const std::filesystem::path& path, const std::string& key,
                                       std::optional<diligent_detail::PreparedRgbaMipChain>* mips =
                                           nullptr) {
            TraceScope trace("render", "DiligentSceneryAssetCache.uploadStagedTexture");
            const auto image = stagedAsset_->prepared.decodedTextures.find(key);
            if (image == stagedAsset_->prepared.decodedTextures.end() || !image->second) {
                throw std::invalid_argument("Prepared scenery texture has no decoded image: " +
                                            key);
            }
            bool needsUpload = false;
            bool allocationFailed = false;
            auto texture =
                getOrCreateTexture(path, *image->second, mips, &needsUpload, &allocationFailed);
            stagedAsset_->allocationFailed = stagedAsset_->allocationFailed || allocationFailed;
            if (!texture) {
                stagedAsset_->incompleteRetryBytes.insert_or_assign(key, residentTextureBytes_);
            } else {
                stagedAsset_->incompleteRetryBytes.erase(key);
            }
            stagedAsset_->textures.insert_or_assign(key, std::move(texture));
            return needsUpload;
        };
        const auto ensureMipPreparation = [&](const std::filesystem::path& path,
                                              const std::string& key) {
            if (!asyncSceneryMips_ || !generateMipmaps_) {
                return false;
            }
            discardStaleMipPreparation();
            const auto image = stagedAsset_->prepared.decodedTextures.find(key);
            if (image == stagedAsset_->prepared.decodedTextures.end() || !image->second) {
                throw std::invalid_argument("Prepared scenery texture has no decoded image: " +
                                            key);
            }
            const auto cached =
                sharedTextures_.find(makeGpuTextureKey(path, generateMipmaps_, textureScale_));
            const auto cachedTexture =
                cached == sharedTextures_.end() ? nullptr : cached->second.texture.lock();
            if ((cachedTexture && cachedTexture->effectiveTextureScale() >= textureScale_) ||
                (image->second->width == 1 && image->second->height == 1)) {
                return false;
            }
            pruneUnusedTextures();
            const std::size_t available =
                textureBudgetBytes_ - std::min(textureBudgetBytes_, residentTextureBytes_);
            const auto selectedScale = diligent_detail::selectRgbaTextureScale(
                image->second->width, image->second->height, textureScale_, true, available);
            std::size_t sourceBytes = 0;
            if (!checkedTextureBufferSize(static_cast<std::size_t>(image->second->width),
                                          static_cast<std::size_t>(image->second->height), 4,
                                          sourceBytes) ||
                image->second->rgba.size() != sourceBytes) {
                throw std::invalid_argument("Prepared scenery texture has invalid RGBA data: " +
                                            key);
            }
            const std::size_t sourceCapacity = image->second->rgba.capacity();
            if (!selectedScale || (cachedTexture && *selectedScale < textureScale_) ||
                sourceBytes < minAsyncSceneryMipSourceBytes ||
                sourceCapacity > maxAsyncSceneryMipBytes) {
                return false;
            }
            if (*selectedScale != 1.0 && std::fegetround() != FE_TONEAREST) {
                textureLog.Warning("Scenery scaling uses the render thread because its "
                                   "floating-point rounding mode is unsupported.");
                return false;
            }
            const std::size_t estimatedBytes = diligent_detail::estimateRgbaTextureBytes(
                image->second->width, image->second->height, *selectedScale, true);
            const std::size_t preparedBytes =
                *selectedScale == 1.0 ? estimatedBytes - sourceBytes : estimatedBytes;
            if (preparedBytes > maxAsyncSceneryMipBytes - sourceCapacity) {
                return false;
            }
            if (!pendingMipPreparation_) {
                std::shared_ptr<const Image> source = image->second;
                auto state = std::make_shared<MipPreparationState>();
                const double uploadScale = *selectedScale;
                auto preparation = submit([source, state, uploadScale] {
                    TraceScope trace("render", "DiligentSceneryAssetCache.prepareTextureMips");
                    std::optional<diligent_detail::PreparedRgbaMipChain> prepared;
                    try {
                        prepared = diligent_detail::prepareRgbaMipChainOnWorker(
                            source, uploadScale, state->stop.get_token());
                    } catch (const diligent_detail::MipPreparationEnvironmentError&) {
                        std::lock_guard lock(state->mutex);
                        state->unsupportedRounding = true;
                        return;
                    }
                    std::lock_guard lock(state->mutex);
                    if (!state->cancelled && prepared) {
                        state->result = std::move(prepared);
                    }
                });
                pendingMipPreparation_.emplace(PendingMipPreparation{
                    stagedAsset_->key, key, textureQualityRevision_, std::move(source),
                    std::move(state), std::move(preparation)});
            }
            return true;
        };
        while (stagedAsset_->nextTexture < stagedAsset_->texturePaths.size()) {
            const auto& path = stagedAsset_->texturePaths[stagedAsset_->nextTexture];
            const std::string key = openbus::pathToUtf8(path.lexically_normal());
            std::optional<diligent_detail::PreparedRgbaMipChain> preparedMips;
            std::shared_ptr<DiligentTexture2D> readyTexture;
            const bool preparingMips = ensureMipPreparation(path, key);
            if (!preparingMips && pendingMipPreparation_) {
                {
                    std::lock_guard lock(pendingMipPreparation_->state->mutex);
                    pendingMipPreparation_->state->cancelled = true;
                }
                discardStaleMipPreparation();
                if (pendingMipPreparation_) {
                    const auto cached = sharedTextures_.find(
                        makeGpuTextureKey(path, generateMipmaps_, textureScale_));
                    if (cached != sharedTextures_.end()) {
                        readyTexture = cached->second.texture.lock();
                    }
                    if (!readyTexture || readyTexture->effectiveTextureScale() < textureScale_) {
                        return false;
                    }
                }
            }
            if (preparingMips) {
                if (pendingMipPreparation_->preparation.wait_for(std::chrono::seconds(0)) !=
                    std::future_status::ready) {
                    return false;
                }
                discardStaleMipPreparation();
                if (!pendingMipPreparation_) {
                    (void)ensureMipPreparation(path, key);
                    return false;
                }
                auto preparation = std::move(pendingMipPreparation_->preparation);
                auto state = std::move(pendingMipPreparation_->state);
                pendingMipPreparation_.reset();
                preparation.get();
                {
                    std::lock_guard lock(state->mutex);
                    if (state->unsupportedRounding) {
                        textureLog.Warning("Scenery scaling uses the render thread because the "
                                           "worker floating-point rounding mode is unsupported.");
                    } else if (!state->result) {
                        throw std::logic_error("Ready scenery mip preparation has no result");
                    } else if (state->result->textureScale != 1.0 &&
                               std::fegetround() != FE_TONEAREST) {
                        textureLog.Warning("Scenery scaling uses the render thread because its "
                                           "floating-point rounding mode changed.");
                    } else {
                        preparedMips = std::move(state->result);
                    }
                }
            }
            const bool needsUpload =
                uploadTexture(path, key, preparedMips ? &preparedMips : nullptr);
            ++stagedAsset_->nextTexture;
            if (needsUpload) {
                if (stagedAsset_->nextTexture < stagedAsset_->texturePaths.size()) {
                    const auto& next = stagedAsset_->texturePaths[stagedAsset_->nextTexture];
                    (void)ensureMipPreparation(next, openbus::pathToUtf8(next.lexically_normal()));
                }
                return false;
            }
        }
        for (const auto& path : stagedAsset_->texturePaths) {
            const std::string key = openbus::pathToUtf8(path.lexically_normal());
            auto texture = stagedAsset_->textures.find(key);
            if (texture == stagedAsset_->textures.end()) {
                continue;
            }
            const auto cached =
                sharedTextures_.find(makeGpuTextureKey(path, generateMipmaps_, textureScale_));
            if (cached != sharedTextures_.end()) {
                if (auto shared = cached->second.texture.lock()) {
                    if (!texture->second || shared->effectiveTextureScale() >
                                                texture->second->effectiveTextureScale()) {
                        texture->second = std::move(shared);
                        stagedAsset_->incompleteRetryBytes.erase(key);
                    }
                }
            }
            if (texture->second) {
                continue;
            }
            auto& retryBytes = stagedAsset_->incompleteRetryBytes.at(key);
            if (residentTextureBytes_ < retryBytes) {
                const auto image = stagedAsset_->prepared.decodedTextures.at(key);
                const std::size_t available =
                    textureBudgetBytes_ - std::min(textureBudgetBytes_, residentTextureBytes_);
                const std::size_t minimumBytes = diligent_detail::estimateRgbaTextureBytes(
                    image->width, image->height, 0.25, generateMipmaps_);
                if (available < minimumBytes) {
                    retryBytes = residentTextureBytes_;
                } else if (!stagedAsset_->allocationFailed &&
                           !stagedAsset_->retriedTextures.contains(key)) {
                    discardStaleMipPreparation();
                    if (pendingMipPreparation_) {
                        return false;
                    }
                    stagedAsset_->retriedTextures.insert(key);
                    (void)uploadTexture(path, key);
                    return false;
                }
            }
        }

        if (assets_.contains(stagedAsset_->key) &&
            std::any_of(stagedAsset_->textures.begin(), stagedAsset_->textures.end(),
                        [this](const auto& entry) {
                            return entry.second &&
                                   entry.second->effectiveTextureScale() < textureScale_;
                        })) {
            const std::string key = stagedAsset_->key;
            auto textureKeys = unreadyStagedTextures();
            const bool allocationFailed = stagedAsset_->allocationFailed;
            stagedAsset_.reset();
            discardStaleMipPreparation();
            deferAssetReplacement(key, std::move(textureKeys), allocationFailed);
            return false;
        }

        while (stagedAsset_->nextBatch < stagedAsset_->prepared.batches.size()) {
            const auto& source = stagedAsset_->prepared.batches[stagedAsset_->nextBatch];
            const auto preparedMesh = stagedAsset_->prepared.meshes.find(source.meshKey);
            if (preparedMesh == stagedAsset_->prepared.meshes.end()) {
                throw std::invalid_argument("Prepared scenery batch references a missing mesh: " +
                                            source.meshKey);
            }
            if (preparedMesh->second.preparationError) {
                std::rethrow_exception(preparedMesh->second.preparationError);
            }
            const auto vertices =
                preparedMesh->second.verticesByMaterial.find(source.materialIndex);
            if (vertices == preparedMesh->second.verticesByMaterial.end() ||
                vertices->second.size() != source.batch.vertexCount) {
                throw std::invalid_argument(
                    "Prepared scenery batch has missing or inconsistent geometry: " +
                    source.meshKey);
            }
            ++stagedAsset_->nextBatch;
            if (!stagedAsset_->meshes.contains(&vertices->second)) {
                TraceScope trace("render", "DiligentSceneryAssetCache.uploadStagedMesh");
                stagedAsset_->meshes.emplace(
                    &vertices->second,
                    std::make_shared<DiligentTexturedMesh>(device_, vertices->second));
                return false;
            }
        }
        while (stagedAsset_->nextTree < stagedAsset_->prepared.treeBatches.size()) {
            const auto& source = stagedAsset_->prepared.treeBatches[stagedAsset_->nextTree++];
            if (source.texturePath.empty()) {
                continue;
            }
            if (source.vertices.size() != source.batch.vertexCount) {
                throw std::invalid_argument("Prepared scenery tree has inconsistent geometry");
            }
            TraceScope trace("render", "DiligentSceneryAssetCache.uploadStagedMesh");
            stagedAsset_->meshes.emplace(
                &source.vertices, std::make_shared<DiligentTexturedMesh>(device_, source.vertices));
            return false;
        }
    } catch (...) {
        stagedAsset_.reset();
        discardStaleMipPreparation();
        pruneUnusedTextures();
        throw;
    }

    bool omittedTexture = false;
    bool reducedTexture = false;
    const auto textureProvider =
        [this, &omittedTexture, &reducedTexture](const std::filesystem::path& path, const Image&) {
            const auto texture =
                stagedAsset_->textures.find(openbus::pathToUtf8(path.lexically_normal()));
            if (texture == stagedAsset_->textures.end()) {
                throw std::logic_error("Prepared scenery texture was not staged: " +
                                       openbus::pathToUtf8(path));
            }
            omittedTexture = omittedTexture || !texture->second;
            reducedTexture =
                reducedTexture ||
                (texture->second && texture->second->effectiveTextureScale() < textureScale_);
            return texture->second;
        };
    const auto meshProvider = [this](const std::vector<ModelVertex>& vertices) {
        const auto mesh = stagedAsset_->meshes.find(&vertices);
        if (mesh == stagedAsset_->meshes.end()) {
            throw std::logic_error("Prepared scenery mesh was not staged");
        }
        return mesh->second;
    };
    TraceScope uploadTrace("render", "DiligentSceneryAssetCache.uploadPreparedAsset");
    std::unique_ptr<DiligentSceneryAsset> asset;
    try {
        asset = std::make_unique<DiligentSceneryAsset>(device_, stagedAsset_->prepared,
                                                       generateMipmaps_, textureScale_,
                                                       textureProvider, meshProvider);
    } catch (...) {
        stagedAsset_.reset();
        discardStaleMipPreparation();
        pruneUnusedTextures();
        throw;
    }
    if (omittedTexture && assets_.contains(stagedAsset_->key)) {
        const std::string key = stagedAsset_->key;
        auto textureKeys = unreadyStagedTextures();
        const bool allocationFailed = stagedAsset_->allocationFailed;
        asset.reset();
        stagedAsset_.reset();
        discardStaleMipPreparation();
        deferAssetReplacement(key, std::move(textureKeys), allocationFailed);
        return false;
    }
    StagedAssetUpload upload = std::move(*stagedAsset_);
    stagedAsset_.reset();
    discardStaleMipPreparation();
    assets_.insert_or_assign(upload.key, std::move(asset));
    staleAssetKeys_.erase(upload.key);
    if (omittedTexture || reducedTexture) {
        incompleteAssetKeys_.insert(upload.key);
        std::size_t retryBytes = residentTextureBytes_;
        for (const auto& [key, bytes] : upload.incompleteRetryBytes) {
            (void)key;
            retryBytes = std::max(retryBytes, bytes);
        }
        incompleteAssetRetryBytes_.insert_or_assign(upload.key, retryBytes);
        std::vector<std::string> textureKeys;
        for (const auto& [path, texture] : upload.textures) {
            if (!texture || texture->effectiveTextureScale() < textureScale_) {
                textureKeys.push_back(makeGpuTextureKey(openbus::pathFromUtf8(path),
                                                        generateMipmaps_, textureScale_));
            }
        }
        incompleteAssetTextureKeys_.insert_or_assign(upload.key, std::move(textureKeys));
        if (upload.allocationFailed) {
            incompleteAssetAllocationRetry_.insert_or_assign(
                upload.key, std::chrono::steady_clock::now() + sceneryAllocationRetryDelay);
        } else {
            incompleteAssetAllocationRetry_.erase(upload.key);
        }
    } else {
        incompleteAssetKeys_.erase(upload.key);
        incompleteAssetRetryBytes_.erase(upload.key);
        incompleteAssetTextureKeys_.erase(upload.key);
        incompleteAssetAllocationRetry_.erase(upload.key);
    }
    return true;
}

bool DiligentSceneryAssetCache::publishOneReadySeasonalTexture(std::size_t& published) {
    for (auto key = pendingSeasonalTextureOrder_.begin();
         key != pendingSeasonalTextureOrder_.end();) {
        const auto pending = pendingSeasonalTextures_.find(*key);
        if (pending == pendingSeasonalTextures_.end()) {
            key = pendingSeasonalTextureOrder_.erase(key);
            continue;
        }
        if (pending->second.decoded.wait_for(std::chrono::seconds(0)) !=
            std::future_status::ready) {
            ++key;
            continue;
        }
        const std::string textureKey = *key;
        const std::filesystem::path path = pending->second.path;
        std::future<std::shared_ptr<Image>> decoded = std::move(pending->second.decoded);
        pendingSeasonalTextures_.erase(pending);
        key = pendingSeasonalTextureOrder_.erase(key);
        std::shared_ptr<Image> image = decoded.get();
        if (retentionEnabled_ && !retainedSeasonalTextureKeys_.contains(textureKey)) {
            continue;
        }
        TraceScope uploadTrace("render", "DiligentSceneryAssetCache.uploadSeasonalTexture");
        bool allocationFailed = false;
        std::shared_ptr<DiligentTexture2D> texture =
            getOrCreateTexture(path, *image, nullptr, nullptr, &allocationFailed);
        const auto previous = seasonalTextures_.find(textureKey);
        if ((!texture || texture->effectiveTextureScale() < textureScale_) &&
            previous != seasonalTextures_.end() && previous->second) {
            texture.reset();
            pruneUnusedTextures();
            staleSeasonalTextureKeys_.erase(textureKey);
            incompleteSeasonalTextureRetryBytes_.insert_or_assign(textureKey,
                                                                  residentTextureBytes_);
            incompleteSeasonalTextureKeys_.insert_or_assign(
                textureKey,
                std::vector<std::string>{makeGpuTextureKey(path, generateMipmaps_, textureScale_)});
            if (allocationFailed) {
                incompleteSeasonalAllocationRetry_.insert_or_assign(
                    textureKey, std::chrono::steady_clock::now() + sceneryAllocationRetryDelay);
            } else {
                incompleteSeasonalAllocationRetry_.erase(textureKey);
            }
            textureLog.Warning("Keeping the previous seasonal scenery texture because its "
                               "replacement could not be allocated at the requested quality: " +
                               openbus::pathToUtf8(path));
            return true;
        }
        seasonalTextures_.insert_or_assign(textureKey, texture);
        pruneUnusedTextures();
        if (!texture || texture->effectiveTextureScale() < textureScale_) {
            incompleteSeasonalTextureRetryBytes_.insert_or_assign(textureKey,
                                                                  residentTextureBytes_);
            incompleteSeasonalTextureKeys_.insert_or_assign(
                textureKey,
                std::vector<std::string>{makeGpuTextureKey(path, generateMipmaps_, textureScale_)});
            if (allocationFailed) {
                incompleteSeasonalAllocationRetry_.insert_or_assign(
                    textureKey, std::chrono::steady_clock::now() + sceneryAllocationRetryDelay);
            } else {
                incompleteSeasonalAllocationRetry_.erase(textureKey);
            }
        } else {
            incompleteSeasonalTextureRetryBytes_.erase(textureKey);
            incompleteSeasonalTextureKeys_.erase(textureKey);
            incompleteSeasonalAllocationRetry_.erase(textureKey);
        }
        staleSeasonalTextureKeys_.erase(textureKey);
        ++published;
        return true;
    }
    return false;
}

std::size_t DiligentSceneryAssetCache::publishReady() {
    requireOwnerThread();
    discardStaleMipPreparation();
    const auto gpuUploadBudget = initialWarmupStarted_ && !initialWarmupComplete_
                                     ? initialSceneryWarmupUploadBudget
                                     : activeSceneryUploadBudget;
    const auto publishStart = std::chrono::steady_clock::now();
    std::size_t published = 0;
    bool didWork = false;
    if (stagedUploads_ && preferSeasonal_ && publishOneReadySeasonalTexture(published)) {
        didWork = true;
        preferSeasonal_ = false;
    }
    if (stagedAsset_ &&
        (!didWork || std::chrono::steady_clock::now() - publishStart < gpuUploadBudget)) {
        if (advanceStagedUpload()) {
            ++published;
            pruneUnusedTextures();
        }
        didWork = true;
        preferSeasonal_ = true;
    }
    for (auto key = pendingOrder_.begin(); key != pendingOrder_.end();) {
        if (stagedAsset_) {
            break;
        }
        if (didWork && std::chrono::steady_clock::now() - publishStart >= gpuUploadBudget) {
            break;
        }
        const auto pending = pending_.find(*key);
        if (pending == pending_.end()) {
            key = pendingOrder_.erase(key);
            continue;
        }
        if (pending->second.preparation.wait_for(std::chrono::seconds(0)) !=
            std::future_status::ready) {
            ++key;
            continue;
        }
        const std::string assetKey = *key;
        std::future<PreparedSceneryAsset> preparation = std::move(pending->second.preparation);
        pending_.erase(pending);
        key = pendingOrder_.erase(key);
        PreparedSceneryAsset prepared = preparation.get();
        if (!retentionEnabled_ || retainedAssetKeys_.contains(assetKey)) {
            if (stagedUploads_) {
                beginStagedUpload(assetKey, std::move(prepared));
                if (advanceStagedUpload()) {
                    ++published;
                    pruneUnusedTextures();
                }
                didWork = true;
                preferSeasonal_ = true;
                continue;
            }
            bool omittedTexture = false;
            bool reducedTexture = false;
            bool allocationFailed = false;
            std::vector<std::string> unreadyTextures;
            const auto trackedTextureProvider =
                [this, &omittedTexture, &reducedTexture, &allocationFailed,
                 &unreadyTextures](const std::filesystem::path& path, const Image& image) {
                    bool textureAllocationFailed = false;
                    std::shared_ptr<DiligentTexture2D> texture =
                        getOrCreateTexture(path, image, nullptr, nullptr, &textureAllocationFailed);
                    allocationFailed = allocationFailed || textureAllocationFailed;
                    omittedTexture = omittedTexture || texture == nullptr;
                    reducedTexture = reducedTexture ||
                                     (texture && texture->effectiveTextureScale() < textureScale_);
                    if (!texture || texture->effectiveTextureScale() < textureScale_) {
                        unreadyTextures.push_back(
                            makeGpuTextureKey(path, generateMipmaps_, textureScale_));
                    }
                    return texture;
                };
            TraceScope uploadTrace("render", "DiligentSceneryAssetCache.uploadPreparedAsset");
            std::unique_ptr<DiligentSceneryAsset> asset;
            try {
                asset = std::make_unique<DiligentSceneryAsset>(
                    device_, prepared, generateMipmaps_, textureScale_, trackedTextureProvider);
            } catch (...) {
                pruneUnusedTextures();
                throw;
            }
            if ((omittedTexture || reducedTexture) && assets_.contains(assetKey)) {
                asset.reset();
                deferAssetReplacement(assetKey, std::move(unreadyTextures), allocationFailed);
                didWork = true;
                preferSeasonal_ = true;
                continue;
            }
            assets_.insert_or_assign(assetKey, std::move(asset));
            staleAssetKeys_.erase(assetKey);
            pruneUnusedTextures();
            if (omittedTexture || reducedTexture) {
                incompleteAssetKeys_.insert(assetKey);
                incompleteAssetRetryBytes_.insert_or_assign(assetKey, residentTextureBytes_);
                incompleteAssetTextureKeys_.insert_or_assign(assetKey, std::move(unreadyTextures));
                if (allocationFailed) {
                    incompleteAssetAllocationRetry_.insert_or_assign(
                        assetKey, std::chrono::steady_clock::now() + sceneryAllocationRetryDelay);
                } else {
                    incompleteAssetAllocationRetry_.erase(assetKey);
                }
            } else {
                incompleteAssetKeys_.erase(assetKey);
                incompleteAssetRetryBytes_.erase(assetKey);
                incompleteAssetTextureKeys_.erase(assetKey);
                incompleteAssetAllocationRetry_.erase(assetKey);
            }
            ++published;
            didWork = true;
            preferSeasonal_ = true;
        }
    }
    while ((!didWork || std::chrono::steady_clock::now() - publishStart < gpuUploadBudget) &&
           publishOneReadySeasonalTexture(published)) {
        didWork = true;
        preferSeasonal_ = false;
    }
    scheduleQueued();
    scheduleSeasonalTextures();
    updateInitialWarmupState();
    logProgressIfDue();
    return published;
}

void DiligentSceneryAssetCache::updateInitialWarmupState() {
    if (initialWarmupComplete_ || !initialWarmupStarted_ || !queued_.empty() || !pending_.empty() ||
        stagedAsset_ || !queuedSeasonalTextures_.empty() || !pendingSeasonalTextures_.empty() ||
        remainingResourceCount() != 0) {
        return;
    }
    initialWarmupComplete_ = true;
    textureLog.Info("Diligent scenery initial warm-up complete.");
}

void DiligentSceneryAssetCache::logProgressIfDue() {
    const bool hasPendingWork = !queued_.empty() || !pending_.empty() || stagedAsset_ ||
                                !queuedSeasonalTextures_.empty() ||
                                !pendingSeasonalTextures_.empty();
    if (!hasPendingWork && !loadingWasActive_) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    if (hasPendingWork && now < nextProgressLog_) {
        return;
    }

    std::size_t readyAssets = 0;
    for (const auto& [key, pending] : pending_) {
        (void)key;
        if (pending.preparation.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            ++readyAssets;
        }
    }
    std::size_t readySeasonalTextures = 0;
    for (const auto& [key, pending] : pendingSeasonalTextures_) {
        (void)key;
        if (pending.decoded.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            ++readySeasonalTextures;
        }
    }

    const SharedMapTextureImages::Stats imageStats = textureImages_.stats();
    const std::size_t targetAssets =
        retentionEnabled_
            ? retainedAssetKeys_.size()
            : assets_.size() + pending_.size() + queued_.size() + (stagedAsset_ ? 1 : 0);
    const std::size_t targetSeasonalTextures =
        retentionEnabled_ ? retainedSeasonalTextureKeys_.size()
                          : seasonalTextures_.size() + pendingSeasonalTextures_.size() +
                                queuedSeasonalTextures_.size();
    const std::size_t residentMiB = residentTextureBytes_ / (1024U * 1024U);
    const std::size_t budgetMiB = textureBudgetBytes_ / (1024U * 1024U);
    std::string message = hasPendingWork ? "Diligent scenery loading progress: "
                                         : "Diligent scenery loading complete: ";
    message +=
        "assets " + std::to_string(assets_.size()) + "/" + std::to_string(targetAssets) +
        " cached, " + std::to_string(queued_.size()) + " queued, " +
        std::to_string(pending_.size() - readyAssets) + " preparing, " +
        std::to_string(readyAssets + (stagedAsset_ ? 1 : 0)) +
        " ready to upload; seasonal "
        "textures " +
        std::to_string(seasonalTextures_.size()) + "/" + std::to_string(targetSeasonalTextures) +
        " cached, " + std::to_string(queuedSeasonalTextures_.size()) + " queued, " +
        std::to_string(pendingSeasonalTextures_.size() - readySeasonalTextures) + " decoding, " +
        std::to_string(readySeasonalTextures) + " ready; GPU textures " +
        std::to_string(residentMiB) + "/" + std::to_string(budgetMiB) + " MiB; image decodes " +
        std::to_string(imageStats.decodeAttempts) + ", shared image uses " +
        std::to_string(imageStats.sharedImageUses) + ", decoded-image cache " +
        std::to_string(imageStats.cachedImageCount) + " images / " +
        std::to_string(imageStats.cachedImageBytes / (1024U * 1024U)) + "/" +
        std::to_string(SharedMapTextureImages::defaultImageCacheBudgetBytes / (1024U * 1024U)) +
        " MiB (evictions " + std::to_string(imageStats.imageCacheEvictions) +
        "), incomplete assets " + std::to_string(incompleteAssetKeys_.size()) + "; asset workers " +
        std::to_string(workerCount_) + "; renderer upload budget " +
        std::to_string(initialWarmupStarted_ && !initialWarmupComplete_
                           ? initialSceneryWarmupUploadBudget.count()
                           : activeSceneryUploadBudget.count()) +
        " ms";

    std::size_t listedAssets = 0;
    for (const std::string& key : pendingOrder_) {
        const auto pending = pending_.find(key);
        if (pending == pending_.end()) {
            continue;
        }
        message += "; asset " + openbus::pathToUtf8(pending->second.configPath) +
                   (pending->second.preparation.wait_for(std::chrono::seconds(0)) ==
                            std::future_status::ready
                        ? " ready for upload"
                        : " preparing");
        if (++listedAssets == 2) {
            break;
        }
    }
    if (!queued_.empty()) {
        message += "; next queued asset " + openbus::pathToUtf8(queued_.front().configPath);
    }
    std::size_t listedTextures = 0;
    for (const std::string& key : pendingSeasonalTextureOrder_) {
        const auto pending = pendingSeasonalTextures_.find(key);
        if (pending == pendingSeasonalTextures_.end()) {
            continue;
        }
        message +=
            "; seasonal texture " + openbus::pathToUtf8(pending->second.path) +
            (pending->second.decoded.wait_for(std::chrono::seconds(0)) == std::future_status::ready
                 ? " ready for upload"
                 : " decoding");
        if (++listedTextures == 2) {
            break;
        }
    }

    textureLog.Info(message);
    loadingWasActive_ = hasPendingWork;
    if (hasPendingWork) {
        nextProgressLog_ = now + std::chrono::seconds(10);
    }
}

void DiligentSceneryAssetCache::setTextureQuality(bool generateMipmaps, double textureScale) {
    requireOwnerThread();
    diligent_detail::validateTextureScale(textureScale);
    if (generateMipmaps_ == generateMipmaps && textureScale_ == textureScale) {
        return;
    }
    generateMipmaps_ = generateMipmaps;
    textureScale_ = textureScale;
    ++textureQualityRevision_;
    if (stagedAsset_) {
        stagedAsset_->textures.clear();
        stagedAsset_->nextTexture = 0;
        stagedAsset_->incompleteRetryBytes.clear();
        stagedAsset_->retriedTextures.clear();
        stagedAsset_->allocationFailed = false;
        pruneUnusedTextures();
    }
    discardStaleMipPreparation();
    for (const auto& [key, asset] : assets_) {
        (void)asset;
        staleAssetKeys_.insert(key);
    }
    for (const auto& [key, texture] : seasonalTextures_) {
        (void)texture;
        staleSeasonalTextureKeys_.insert(key);
    }
    incompleteAssetKeys_.clear();
    incompleteAssetRetryBytes_.clear();
    incompleteAssetTextureKeys_.clear();
    incompleteAssetAllocationRetry_.clear();
    incompleteSeasonalTextureRetryBytes_.clear();
    incompleteSeasonalTextureKeys_.clear();
    incompleteSeasonalAllocationRetry_.clear();
}

std::size_t DiligentSceneryAssetCache::retain(
    std::span<const std::pair<std::filesystem::path, std::filesystem::path>> assets,
    std::span<const std::filesystem::path> seasonalTextures) {
    requireOwnerThread();
    const bool sameAssets = assets.size() == retainedAssetPaths_.size() &&
                            std::equal(assets.begin(), assets.end(), retainedAssetPaths_.begin());
    const bool sameTextures = seasonalTextures.size() == retainedSeasonalTexturePaths_.size() &&
                              std::equal(seasonalTextures.begin(), seasonalTextures.end(),
                                         retainedSeasonalTexturePaths_.begin());
    if (retentionEnabled_ && sameAssets && sameTextures) {
        return 0;
    }

    std::unordered_set<std::string> retainedAssets;
    retainedAssets.reserve(assets.size());
    for (const auto& [configPath, omsiRoot] : assets) {
        retainedAssets.insert(makeKey(configPath, omsiRoot));
    }
    std::unordered_set<std::string> retainedTextures;
    retainedTextures.reserve(seasonalTextures.size());
    for (const std::filesystem::path& path : seasonalTextures) {
        retainedTextures.insert(makeTextureKey(path));
    }

    retentionEnabled_ = true;
    retainedAssetKeys_ = std::move(retainedAssets);
    retainedSeasonalTextureKeys_ = std::move(retainedTextures);
    retainedAssetPaths_.assign(assets.begin(), assets.end());
    retainedSeasonalTexturePaths_.assign(seasonalTextures.begin(), seasonalTextures.end());
    if (stagedAsset_ && !retainedAssetKeys_.contains(stagedAsset_->key)) {
        staleAssetKeys_.erase(stagedAsset_->key);
        incompleteAssetKeys_.erase(stagedAsset_->key);
        incompleteAssetRetryBytes_.erase(stagedAsset_->key);
        incompleteAssetTextureKeys_.erase(stagedAsset_->key);
        incompleteAssetAllocationRetry_.erase(stagedAsset_->key);
        stagedAsset_.reset();
        discardStaleMipPreparation();
    }
    if (!initialWarmupComplete_ &&
        (!retainedAssetKeys_.empty() || !retainedSeasonalTextureKeys_.empty())) {
        initialWarmupStarted_ = true;
    }
    std::size_t removed = 0;
    for (auto asset = assets_.begin(); asset != assets_.end();) {
        if (retainedAssetKeys_.contains(asset->first)) {
            ++asset;
        } else {
            staleAssetKeys_.erase(asset->first);
            incompleteAssetKeys_.erase(asset->first);
            incompleteAssetRetryBytes_.erase(asset->first);
            incompleteAssetTextureKeys_.erase(asset->first);
            incompleteAssetAllocationRetry_.erase(asset->first);
            asset = assets_.erase(asset);
            ++removed;
        }
    }
    for (auto texture = seasonalTextures_.begin(); texture != seasonalTextures_.end();) {
        if (retainedSeasonalTextureKeys_.contains(texture->first)) {
            ++texture;
        } else {
            staleSeasonalTextureKeys_.erase(texture->first);
            incompleteSeasonalTextureRetryBytes_.erase(texture->first);
            incompleteSeasonalTextureKeys_.erase(texture->first);
            incompleteSeasonalAllocationRetry_.erase(texture->first);
            texture = seasonalTextures_.erase(texture);
            ++removed;
        }
    }
    pruneUnusedTextures();
    for (auto request = queued_.begin(); request != queued_.end();) {
        if (retainedAssetKeys_.contains(request->key)) {
            ++request;
        } else {
            queuedKeys_.erase(request->key);
            request = queued_.erase(request);
        }
    }
    for (auto request = queuedSeasonalTextures_.begin();
         request != queuedSeasonalTextures_.end();) {
        if (retainedSeasonalTextureKeys_.contains(request->key)) {
            ++request;
        } else {
            queuedSeasonalTextureKeys_.erase(request->key);
            request = queuedSeasonalTextures_.erase(request);
        }
    }
    scheduleQueued();
    scheduleSeasonalTextures();
    return removed;
}

const DiligentSceneryAsset*
DiligentSceneryAssetCache::find(const std::filesystem::path& configPath,
                                const std::filesystem::path& omsiRoot) const {
    requireOwnerThread();
    const auto asset = assets_.find(makeKey(configPath, omsiRoot));
    return asset == assets_.end() ? nullptr : asset->second.get();
}

const DiligentTexture2D*
DiligentSceneryAssetCache::seasonalTexture(const std::filesystem::path& texturePath) const {
    requireOwnerThread();
    const auto texture = seasonalTextures_.find(makeTextureKey(texturePath));
    return texture == seasonalTextures_.end() ? nullptr : texture->second.get();
}

std::size_t DiligentSceneryAssetCache::assetCount() const {
    requireOwnerThread();
    return assets_.size();
}

std::size_t DiligentSceneryAssetCache::remainingResourceCount() const {
    requireOwnerThread();
    if (!retentionEnabled_) {
        return queued_.size() + pending_.size() + (stagedAsset_ ? 1 : 0) +
               queuedSeasonalTextures_.size() + pendingSeasonalTextures_.size();
    }

    const std::size_t missingAssets =
        retainedAssetKeys_.size() > assets_.size() ? retainedAssetKeys_.size() - assets_.size() : 0;
    const std::size_t missingSeasonalTextures =
        retainedSeasonalTextureKeys_.size() > seasonalTextures_.size()
            ? retainedSeasonalTextureKeys_.size() - seasonalTextures_.size()
            : 0;
    return missingAssets + missingSeasonalTextures + staleAssetKeys_.size() +
           staleSeasonalTextureKeys_.size();
}

std::size_t DiligentSceneryAssetCache::residentTextureBytes() const {
    requireOwnerThread();
    return residentTextureBytes_;
}

std::size_t DiligentSceneryAssetCache::textureBudgetBytes() const {
    requireOwnerThread();
    return textureBudgetBytes_;
}

std::uint64_t DiligentSceneryAssetCache::textureQualityRevision() const {
    requireOwnerThread();
    return textureQualityRevision_;
}

bool DiligentSceneryAssetCache::hasIncompleteResources() const {
    requireOwnerThread();
    return !incompleteAssetKeys_.empty() || !incompleteSeasonalTextureRetryBytes_.empty();
}

bool DiligentSceneryAssetCache::hasRetryableResources() const {
    requireOwnerThread();
    const auto now = std::chrono::steady_clock::now();
    const auto retryable = [this, now](const auto& entry, const auto& textureKeys,
                                       const auto& allocationRetries) {
        const auto allocation = allocationRetries.find(entry.first);
        if (allocation != allocationRetries.end()) {
            return allocation->second <= now;
        }
        const auto keys = textureKeys.find(entry.first);
        if (keys != textureKeys.end() && hasReadyTexture(keys->second)) {
            return true;
        }
        return residentTextureBytes_ < entry.second;
    };
    return std::any_of(incompleteAssetRetryBytes_.begin(), incompleteAssetRetryBytes_.end(),
                       [this, &retryable](const auto& entry) {
                           return !pending_.contains(entry.first) &&
                                  !queuedKeys_.contains(entry.first) &&
                                  (!stagedAsset_ || stagedAsset_->key != entry.first) &&
                                  retryable(entry, incompleteAssetTextureKeys_,
                                            incompleteAssetAllocationRetry_);
                       }) ||
           std::any_of(incompleteSeasonalTextureRetryBytes_.begin(),
                       incompleteSeasonalTextureRetryBytes_.end(),
                       [this, &retryable](const auto& entry) {
                           return !pendingSeasonalTextures_.contains(entry.first) &&
                                  !queuedSeasonalTextureKeys_.contains(entry.first) &&
                                  retryable(entry, incompleteSeasonalTextureKeys_,
                                            incompleteSeasonalAllocationRetry_);
                       });
}

} // namespace openbus::rendering
