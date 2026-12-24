#pragma once

#include "assets/ObjLoader.h"
#include "assets/TextureAssetLoader.h"
#include "core/AssetWorkerPool.h"

#include <cstddef>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>

namespace openbus::rendering {

class AssetRequestManager {
  public:
    using TextureHandle = unsigned int;
    using TextureResolver = std::function<std::filesystem::path(
        const std::filesystem::path&, const std::filesystem::path&, const std::string&)>;

    struct QueueStats {
        std::size_t queuedTasks = 0;
        std::size_t activeWorkers = 0;
        std::size_t workerCount = 0;
        std::size_t peakQueuedTasks = 0;
        std::size_t peakActiveWorkers = 0;
    };

    struct TextureRequest {
        std::filesystem::path root;
        std::filesystem::path path;
        std::string name;
        TextureResolver resolver;
        std::filesystem::path resolvedPath;
        std::shared_ptr<Image> image;
        std::shared_ptr<gli::texture> compressedTexture;
        std::shared_ptr<CompressedDds> compressedDds;
        bool complete = false;
        bool started = false;
        bool fallbackDecodeStarted = false;
        bool fallbackDecodeComplete = false;
        std::mutex mutex;
        std::shared_future<void> task;
        std::shared_future<void> fallbackTask;
    };

    struct TextureCacheEntry {
        std::shared_ptr<TextureRequest> request;
        TextureHandle texture = 0;
        bool textureArray = false;
        std::size_t textureArrayLayers = 1;
        bool uploadAttempted = false;
        bool compressedUploadAttempted = false;
        bool decodeFailureLogged = false;
    };

    AssetRequestManager();
    ~AssetRequestManager();

    AssetRequestManager(const AssetRequestManager&) = delete;
    AssetRequestManager& operator=(const AssetRequestManager&) = delete;

    template <typename Function>
    auto submit(Function&& function) -> std::future<std::invoke_result_t<Function>> {
        return workerPool_->submit(std::forward<Function>(function),
                                   openbus::AssetWorkerPool::WorkClass::AssetRequest);
    }

    // Shares requests with the same path spelling and bundle entry. Cached results do not
    // automatically invalidate when source files change.
    std::shared_future<std::shared_ptr<ParsedObj>> requestObj(const std::filesystem::path& path,
                                                              const std::string& bundleEntry = {});
    std::shared_ptr<TextureCacheEntry> requestTexture(const std::filesystem::path& root,
                                                      const std::filesystem::path& path,
                                                      const std::string& name,
                                                      TextureResolver resolver);
    void startTextureRequest(const std::shared_ptr<TextureCacheEntry>& entry);
    void requestDxt5Fallback(const std::shared_ptr<TextureRequest>& request);
    void join();
    QueueStats queueStats() const;

  private:
    struct ObjCacheKey {
        std::string path;
        std::string bundleEntry;
        bool operator==(const ObjCacheKey&) const = default;
    };
    struct ObjCacheKeyHash {
        std::size_t operator()(const ObjCacheKey& key) const noexcept {
            const std::size_t pathHash = std::hash<std::string>{}(key.path);
            const std::size_t entryHash = std::hash<std::string>{}(key.bundleEntry);
            return pathHash ^ (entryHash + 0x9e3779b9U + (pathHash << 6) + (pathHash >> 2));
        }
    };

    struct DecodedTexture {
        std::shared_ptr<Image> image;
        std::shared_ptr<gli::texture> compressedTexture;
        std::shared_ptr<CompressedDds> compressedDds;
    };

    static std::string normalizedPathKey(const std::filesystem::path& path);
    static std::string textureKey(const std::filesystem::path& root,
                                  const std::filesystem::path& path, const std::string& name);
    static std::string textureAliasKey(const std::filesystem::path& root,
                                       const std::filesystem::path& path, const std::string& name);
    void loadTextureRequest(const std::shared_ptr<TextureRequest>& request);

    std::shared_ptr<openbus::AssetWorkerPool> workerPool_;
    std::mutex parsedObjMutex_;
    std::unordered_map<ObjCacheKey, std::shared_future<std::shared_ptr<ParsedObj>>, ObjCacheKeyHash>
        parsedObjCache_;
    std::mutex textureMutex_;
    std::unordered_map<std::string, std::shared_ptr<TextureCacheEntry>> textureCache_;
    std::unordered_map<std::string, std::shared_ptr<TextureCacheEntry>> textureAliases_;
    std::mutex decodedTextureMutex_;
    std::unordered_map<std::string, std::shared_ptr<DecodedTexture>> decodedTextureCache_;
};

} // namespace openbus::rendering
