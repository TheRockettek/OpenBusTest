#pragma once

#include "core/AssetWorkerPool.h"
#include "core/ThreadAffinity.h"
#include "render/diligent/DiligentSceneryAsset.h"
#include "render/diligent/DiligentTexture2D.h"
#include "render/map/SharedMapTextureImages.h"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stop_token>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace Diligent {
struct IRenderDevice;
}

namespace openbus::rendering {

class DiligentTexture2D;

class DiligentSceneryAssetCache final {
  public:
    explicit DiligentSceneryAssetCache(Diligent::IRenderDevice& device,
                                       bool generateMipmaps = false, double textureScale = 1.0);
    ~DiligentSceneryAssetCache();
    DiligentSceneryAssetCache(const DiligentSceneryAssetCache&) = delete;
    DiligentSceneryAssetCache& operator=(const DiligentSceneryAssetCache&) = delete;

    // Queues CPU-only asset preparation and uploads completed assets on the calling thread.
    // Returns false when this configuration is already cached, pending, or queued.
    bool request(const std::filesystem::path& configPath, const std::filesystem::path& omsiRoot);
    bool requestSeasonalTexture(const std::filesystem::path& texturePath);
    // Publishes prepared scenery assets and decoded seasonal textures on the caller's thread.
    std::size_t publishReady();
    void setTextureQuality(bool generateMipmaps, double textureScale);
    // Sets the exact retained asset/texture set. Call between scene frames before requesting its
    // members; pending stale work completes on its worker but is discarded instead of uploaded.
    std::size_t
    retain(std::span<const std::pair<std::filesystem::path, std::filesystem::path>> assets,
           std::span<const std::filesystem::path> seasonalTextures);

    [[nodiscard]] const DiligentSceneryAsset* find(const std::filesystem::path& configPath,
                                                   const std::filesystem::path& omsiRoot) const;
    [[nodiscard]] const DiligentTexture2D*
    seasonalTexture(const std::filesystem::path& texturePath) const;
    [[nodiscard]] std::size_t assetCount() const;
    [[nodiscard]] std::size_t remainingResourceCount() const;
    [[nodiscard]] std::size_t residentTextureBytes() const;
    [[nodiscard]] std::size_t textureBudgetBytes() const;
    [[nodiscard]] std::uint64_t textureQualityRevision() const;
    [[nodiscard]] bool hasIncompleteResources() const;
    [[nodiscard]] bool hasRetryableResources() const;

  private:
    friend struct DiligentSceneryAssetCacheProbe;

    struct Request {
        std::string key;
        std::filesystem::path configPath;
        std::filesystem::path omsiRoot;
    };

    struct SeasonalTextureRequest {
        std::string key;
        std::filesystem::path path;
    };

    struct PendingSeasonalTexture {
        std::filesystem::path path;
        std::future<std::shared_ptr<Image>> decoded;
    };

    struct PendingAssetPreparation {
        std::filesystem::path configPath;
        std::future<PreparedSceneryAsset> preparation;
    };

    struct StagedAssetUpload {
        std::string key;
        PreparedSceneryAsset prepared;
        std::vector<std::filesystem::path> texturePaths;
        std::size_t nextTexture = 0;
        std::unordered_map<std::string, std::shared_ptr<DiligentTexture2D>> textures;
        std::unordered_map<std::string, std::size_t> incompleteRetryBytes;
        std::unordered_set<std::string> retriedTextures;
        bool allocationFailed = false;
        std::size_t nextBatch = 0;
        std::size_t nextTree = 0;
        // Keys identify vectors in prepared, which remains in place until publication.
        std::unordered_map<const std::vector<ModelVertex>*, std::shared_ptr<DiligentTexturedMesh>>
            meshes;
    };

    struct MipPreparationState {
        std::mutex mutex;
        bool cancelled = false;
        bool unsupportedRounding = false;
        std::stop_source stop;
        std::optional<diligent_detail::PreparedRgbaMipChain> result;
    };

    struct PendingMipPreparation {
        std::string assetKey;
        std::string textureKey;
        std::uint64_t qualityRevision = 0;
        std::weak_ptr<const Image> source;
        std::shared_ptr<MipPreparationState> state;
        std::future<void> preparation;
    };

    struct SharedTextureEntry {
        std::weak_ptr<DiligentTexture2D> texture;
        std::size_t estimatedBytes = 0;
    };

    struct RetiredTextureEntry {
        std::string key;
        SharedTextureEntry resource;
    };

    [[nodiscard]] static std::string makeKey(const std::filesystem::path& configPath,
                                             const std::filesystem::path& omsiRoot);
    [[nodiscard]] static std::string makeTextureKey(const std::filesystem::path& texturePath);
    [[nodiscard]] static std::string makeGpuTextureKey(const std::filesystem::path& texturePath,
                                                       bool generateMipmaps, double textureScale);
    void requireOwnerThread() const;
    std::size_t scheduleQueued();
    std::size_t scheduleSeasonalTextures();
    void updateInitialWarmupState();
    void logProgressIfDue();
    void pruneUnusedTextures();
    void restoreRetiredTexture(const std::string& key);
    void discardStaleMipPreparation();
    [[nodiscard]] bool hasReadyTexture(const std::vector<std::string>& keys) const;
    [[nodiscard]] std::vector<std::string> unreadyStagedTextures() const;
    void deferAssetReplacement(const std::string& key, std::vector<std::string> textureKeys,
                               bool allocationFailed);
    std::shared_ptr<DiligentTexture2D>
    getOrCreateTexture(const std::filesystem::path& path, const Image& image,
                       std::optional<diligent_detail::PreparedRgbaMipChain>* prepared = nullptr,
                       bool* uploadAttempted = nullptr, bool* allocationFailed = nullptr);
    void beginStagedUpload(std::string key, PreparedSceneryAsset prepared);
    bool advanceStagedUpload();
    bool publishOneReadySeasonalTexture(std::size_t& published);

    openbus::ThreadAffinity ownerThread_;
    Diligent::IRenderDevice& device_;
    bool generateMipmaps_;
    double textureScale_;
    bool stagedUploads_;
    bool asyncSceneryMips_;
    std::shared_ptr<openbus::AssetWorkerPool> workerPool_;
    std::size_t workerCount_ = 0;
    std::size_t textureBudgetBytes_ = 0;
    std::size_t residentTextureBytes_ = 0;
    std::uint64_t textureQualityRevision_ = 0;
    SharedMapTextureImages textureImages_;
    std::unordered_map<std::string, std::unique_ptr<DiligentSceneryAsset>> assets_;
    std::unordered_map<std::string, std::shared_ptr<DiligentTexture2D>> seasonalTextures_;
    std::unordered_map<std::string, SharedTextureEntry> sharedTextures_;
    std::vector<RetiredTextureEntry> retiredTextures_;
    std::unordered_map<std::string, PendingAssetPreparation> pending_;
    std::optional<StagedAssetUpload> stagedAsset_;
    std::optional<PendingMipPreparation> pendingMipPreparation_;
    std::unordered_map<std::string, PendingSeasonalTexture> pendingSeasonalTextures_;
    std::deque<std::string> pendingOrder_;
    std::deque<std::string> pendingSeasonalTextureOrder_;
    std::deque<Request> queued_;
    std::unordered_set<std::string> queuedKeys_;
    std::deque<SeasonalTextureRequest> queuedSeasonalTextures_;
    std::unordered_set<std::string> queuedSeasonalTextureKeys_;
    bool retentionEnabled_ = false;
    std::unordered_set<std::string> retainedAssetKeys_;
    std::unordered_set<std::string> retainedSeasonalTextureKeys_;
    std::vector<std::pair<std::filesystem::path, std::filesystem::path>> retainedAssetPaths_;
    std::vector<std::filesystem::path> retainedSeasonalTexturePaths_;
    std::unordered_set<std::string> staleAssetKeys_;
    std::unordered_set<std::string> staleSeasonalTextureKeys_;
    std::unordered_set<std::string> incompleteAssetKeys_;
    std::unordered_map<std::string, std::size_t> incompleteAssetRetryBytes_;
    std::unordered_map<std::string, std::vector<std::string>> incompleteAssetTextureKeys_;
    std::unordered_map<std::string, std::chrono::steady_clock::time_point>
        incompleteAssetAllocationRetry_;
    std::unordered_map<std::string, std::size_t> incompleteSeasonalTextureRetryBytes_;
    std::unordered_map<std::string, std::vector<std::string>> incompleteSeasonalTextureKeys_;
    std::unordered_map<std::string, std::chrono::steady_clock::time_point>
        incompleteSeasonalAllocationRetry_;
    std::chrono::steady_clock::time_point nextProgressLog_{};
    bool loadingWasActive_ = false;
    bool initialWarmupStarted_ = false;
    bool initialWarmupComplete_ = false;
    bool preferSeasonal_ = false;

    template <typename Function>
    auto submit(Function&& function) -> std::future<std::invoke_result_t<Function>> {
        return workerPool_->submit(std::forward<Function>(function),
                                   openbus::AssetWorkerPool::WorkClass::SceneryPreparation);
    }
};

} // namespace openbus::rendering
