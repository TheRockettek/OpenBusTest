#include "render/diligent/DiligentSceneryAssetCache.h"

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

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

namespace openbus::rendering {
namespace {

constexpr auto activeSceneryUploadBudget = std::chrono::milliseconds(4);
constexpr auto initialSceneryWarmupUploadBudget = std::chrono::milliseconds(12);

std::optional<std::uint64_t> queryVulkanDeviceLocalMemory(Diligent::IRenderDevice& device) {
    Diligent::RefCntAutoPtr<Diligent::IRenderDeviceVk> vulkanDevice{&device,
                                                                    Diligent::IID_RenderDeviceVk};
    if (!vulkanDevice) {
        return std::nullopt;
    }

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
}

std::shared_ptr<DiligentTexture2D>
DiligentSceneryAssetCache::getOrCreateTexture(const std::filesystem::path& path,
                                              const Image& image) {
    const std::string requestedKey = makeGpuTextureKey(path, generateMipmaps_, textureScale_);
    const auto cached = sharedTextures_.find(requestedKey);
    if (cached != sharedTextures_.end()) {
        if (std::shared_ptr<DiligentTexture2D> texture = cached->second.texture.lock()) {
            return texture;
        }
        residentTextureBytes_ -= cached->second.estimatedBytes;
        sharedTextures_.erase(cached);
    }
    pruneUnusedTextures();

    const std::size_t availableBytes =
        textureBudgetBytes_ - std::min(textureBudgetBytes_, residentTextureBytes_);
    const std::optional<double> selectedScale = diligent_detail::selectRgbaTextureScale(
        image.width, image.height, textureScale_, generateMipmaps_, availableBytes);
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
        texture =
            std::make_shared<DiligentTexture2D>(device_, image, generateMipmaps_, uploadScale);
    } catch (const DiligentTextureCreationError& error) {
        textureLog.Warning("Diligent scenery texture could not be allocated: " +
                           openbus::pathToUtf8(path) + ": " + error.what());
        return {};
    }
    estimatedBytes = texture->estimatedGpuBytes();
    if (estimatedBytes >
        textureBudgetBytes_ - std::min(textureBudgetBytes_, residentTextureBytes_)) {
        textureLog.Warning("Diligent scenery texture exceeded its remaining VRAM budget: " +
                           openbus::pathToUtf8(path));
        return {};
    }
    sharedTextures_.emplace(requestedKey, SharedTextureEntry{texture, estimatedBytes});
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
    if (pending_.contains(key) || queuedKeys_.contains(key)) {
        return false;
    }
    if (assets_.contains(key) && !staleAssetKeys_.contains(key)) {
        const auto retryAt = incompleteAssetRetryBytes_.find(key);
        if (!incompleteAssetKeys_.contains(key) || retryAt == incompleteAssetRetryBytes_.end() ||
            residentTextureBytes_ >= retryAt->second) {
            return false;
        }
        staleAssetKeys_.insert(key);
    }
    queued_.push_back({key, configPath, omsiRoot});
    queuedKeys_.insert(key);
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
        if (seasonalTextures_.at(key)) {
            return false;
        }
        const auto retryAt = incompleteSeasonalTextureRetryBytes_.find(key);
        if (retryAt == incompleteSeasonalTextureRetryBytes_.end() ||
            residentTextureBytes_ >= retryAt->second) {
            return false;
        }
        seasonalTextures_.erase(key);
    }
    queuedSeasonalTextures_.push_back({key, texturePath});
    queuedSeasonalTextureKeys_.insert(key);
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

std::size_t DiligentSceneryAssetCache::publishReady() {
    requireOwnerThread();
    const auto gpuUploadBudget = initialWarmupStarted_ && !initialWarmupComplete_
                                     ? initialSceneryWarmupUploadBudget
                                     : activeSceneryUploadBudget;
    const auto publishStart = std::chrono::steady_clock::now();
    std::size_t published = 0;
    for (auto key = pendingOrder_.begin(); key != pendingOrder_.end();) {
        if (published != 0 && std::chrono::steady_clock::now() - publishStart >= gpuUploadBudget) {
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
            if (staleAssetKeys_.contains(assetKey)) {
                assets_.erase(assetKey);
                pruneUnusedTextures();
            }
            bool omittedTexture = false;
            const auto trackedTextureProvider =
                [this, &omittedTexture](const std::filesystem::path& path, const Image& image) {
                    std::shared_ptr<DiligentTexture2D> texture = getOrCreateTexture(path, image);
                    omittedTexture = omittedTexture || texture == nullptr;
                    return texture;
                };
            TraceScope uploadTrace("render", "DiligentSceneryAssetCache.uploadPreparedAsset");
            auto asset = std::make_unique<DiligentSceneryAsset>(
                device_, prepared, generateMipmaps_, textureScale_, trackedTextureProvider);
            assets_.insert_or_assign(assetKey, std::move(asset));
            staleAssetKeys_.erase(assetKey);
            pruneUnusedTextures();
            if (omittedTexture) {
                incompleteAssetKeys_.insert(assetKey);
                incompleteAssetRetryBytes_.insert_or_assign(assetKey, residentTextureBytes_);
            } else {
                incompleteAssetKeys_.erase(assetKey);
                incompleteAssetRetryBytes_.erase(assetKey);
            }
            ++published;
        }
    }
    for (auto key = pendingSeasonalTextureOrder_.begin();
         key != pendingSeasonalTextureOrder_.end();) {
        if (published != 0 && std::chrono::steady_clock::now() - publishStart >= gpuUploadBudget) {
            break;
        }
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
        if (!retentionEnabled_ || retainedSeasonalTextureKeys_.contains(textureKey)) {
            if (staleSeasonalTextureKeys_.contains(textureKey)) {
                seasonalTextures_.erase(textureKey);
                pruneUnusedTextures();
            }
            TraceScope uploadTrace("render", "DiligentSceneryAssetCache.uploadSeasonalTexture");
            std::shared_ptr<DiligentTexture2D> texture = getOrCreateTexture(path, *image);
            seasonalTextures_.insert_or_assign(textureKey, texture);
            if (texture == nullptr) {
                incompleteSeasonalTextureRetryBytes_.insert_or_assign(textureKey,
                                                                      residentTextureBytes_);
            } else {
                incompleteSeasonalTextureRetryBytes_.erase(textureKey);
            }
            staleSeasonalTextureKeys_.erase(textureKey);
            ++published;
        }
    }
    scheduleQueued();
    scheduleSeasonalTextures();
    updateInitialWarmupState();
    logProgressIfDue();
    return published;
}

void DiligentSceneryAssetCache::updateInitialWarmupState() {
    if (initialWarmupComplete_ || !initialWarmupStarted_ || !queued_.empty() || !pending_.empty() ||
        !queuedSeasonalTextures_.empty() || !pendingSeasonalTextures_.empty() ||
        remainingResourceCount() != 0) {
        return;
    }
    initialWarmupComplete_ = true;
    textureLog.Info("Diligent scenery initial warm-up complete.");
}

void DiligentSceneryAssetCache::logProgressIfDue() {
    const bool hasPendingWork = !queued_.empty() || !pending_.empty() ||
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
    const std::size_t targetAssets = retentionEnabled_
                                         ? retainedAssetKeys_.size()
                                         : assets_.size() + pending_.size() + queued_.size();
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
        std::to_string(readyAssets) +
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
    incompleteSeasonalTextureRetryBytes_.clear();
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
        return queued_.size() + pending_.size() + queuedSeasonalTextures_.size() +
               pendingSeasonalTextures_.size();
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

} // namespace openbus::rendering
