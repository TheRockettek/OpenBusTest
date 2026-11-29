#pragma once

#include "assets/TextureLoader.h"
#include "core/AssetPath.h"
#include "render/map/TreeSeason.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <list>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>

namespace openbus::rendering {

class SharedMapTextureImages {
  public:
    static constexpr std::size_t defaultImageCacheBudgetBytes = std::size_t{128} << 20;
    using SeasonalPaths =
        std::array<std::filesystem::path, map_detail::treeSeasonDirectories.size()>;

    struct Stats {
        std::size_t decodeAttempts;
        std::size_t sharedImageUses;
        std::size_t cachedImageBytes;
        std::size_t cachedImageCount;
        std::size_t imageCacheEvictions;
    };

    explicit SharedMapTextureImages(
        std::size_t imageCacheBudgetBytes = defaultImageCacheBudgetBytes)
        : imageCacheBudgetBytes_(imageCacheBudgetBytes) {}

    Stats stats() const {
        std::lock_guard lock(imageCacheMutex_);
        return {decodeAttempts_.load(std::memory_order_relaxed),
                sharedImageUses_.load(std::memory_order_relaxed), cachedImageBytes_,
                cachedImages_.size(), imageCacheEvictions_};
    }

    template <typename Decode>
    std::shared_ptr<Image> getOrDecode(const std::string& key, Decode&& decode) {
        return getOrDecodeVersioned(key, std::forward<Decode>(decode));
    }

    template <typename Decode>
    std::shared_ptr<Image> getOrDecode(const std::string& key,
                                       const std::filesystem::path& sourcePath, Decode&& decode) {
        std::string versionedKey = key;
        std::error_code error;
        const std::uintmax_t sourceSize = std::filesystem::file_size(sourcePath, error);
        versionedKey += "|size:";
        versionedKey += error ? "unavailable" : std::to_string(sourceSize);
        error.clear();
        const auto modified = std::filesystem::last_write_time(sourcePath, error);
        versionedKey += "|mtime:";
        versionedKey += error ? "unavailable" : std::to_string(modified.time_since_epoch().count());
        return getOrDecodeVersioned(versionedKey, std::forward<Decode>(decode));
    }

    std::shared_ptr<const SeasonalPaths> seasonalPaths(const std::filesystem::path& texture) {
        if (texture.empty()) {
            return {};
        }
        const std::string textureKey = openbus::pathToUtf8(texture.lexically_normal());
        SeasonalPaths folders;
        {
            std::lock_guard lock(seasonalMutex_);
            const auto cached = seasonalPaths_.find(textureKey);
            if (cached != seasonalPaths_.end()) {
                return cached->second;
            }
            const auto parent = texture.parent_path();
            const std::string folderKey = openbus::pathToUtf8(parent.lexically_normal());
            auto found = seasonalFolders_.find(folderKey);
            if (found == seasonalFolders_.end()) {
                SeasonalPaths discovered;
                for (std::size_t index = 0; index < discovered.size(); ++index) {
                    auto candidate = openbus::assets::resolveCaseInsensitivePath(
                        parent / map_detail::treeSeasonDirectories[index]);
                    if (index == 0 && !std::filesystem::is_directory(candidate)) {
                        candidate =
                            openbus::assets::resolveCaseInsensitivePath(parent / "Summer");
                    }
                    if (std::filesystem::is_directory(candidate)) {
                        discovered[index] = std::move(candidate);
                    }
                }
                found = seasonalFolders_.emplace(folderKey, std::move(discovered)).first;
            }
            folders = found->second;
        }
        SeasonalPaths discovered;
        bool any = false;
        for (std::size_t index = 0; index < folders.size(); ++index) {
            if (folders[index].empty()) {
                continue;
            }
            auto candidate =
                openbus::assets::resolveTexturePath(folders[index] / texture.filename());
            if (index == 0 && !std::filesystem::is_regular_file(candidate)) {
                const auto legacySummer =
                    openbus::assets::resolveCaseInsensitivePath(texture.parent_path() / "Summer");
                if (std::filesystem::is_directory(legacySummer)) {
                    candidate =
                        openbus::assets::resolveTexturePath(legacySummer / texture.filename());
                }
            }
            if (std::filesystem::is_regular_file(candidate)) {
                discovered[index] = std::move(candidate);
                any = true;
            }
        }
        std::shared_ptr<const SeasonalPaths> result;
        if (any) {
            result = std::make_shared<SeasonalPaths>(std::move(discovered));
        }
        std::lock_guard lock(seasonalMutex_);
        return seasonalPaths_.emplace(textureKey, std::move(result)).first->second;
    }

  private:
    struct Entry {
        std::mutex mutex;
        std::weak_ptr<Image> image;
    };

    struct CachedImage {
        std::shared_ptr<Image> image;
        std::size_t bytes = 0;
        std::list<std::string>::iterator recency;
    };

    template <typename Decode>
    std::shared_ptr<Image> getOrDecodeVersioned(const std::string& key, Decode&& decode) {
        {
            std::lock_guard lock(imageCacheMutex_);
            const auto cached = cachedImages_.find(key);
            if (cached != cachedImages_.end()) {
                imageRecency_.splice(imageRecency_.end(), imageRecency_, cached->second.recency);
                cached->second.recency = std::prev(imageRecency_.end());
                sharedImageUses_.fetch_add(1, std::memory_order_relaxed);
                return cached->second.image;
            }
        }

        std::shared_ptr<Entry> entry;
        {
            std::lock_guard lock(mutex_);
            auto position = entries_.find(key);
            const bool inserted = position == entries_.end();
            if (inserted) {
                position = entries_.emplace(key, std::make_shared<Entry>()).first;
            }
            entry = position->second;
            if (inserted && ++insertionsSinceCleanup_ == 128) {
                insertionsSinceCleanup_ = 0;
                for (auto it = entries_.begin(); it != entries_.end();) {
                    bool expired = false;
                    if (it->second.use_count() == 1) {
                        std::lock_guard entryLock(it->second->mutex);
                        expired = it->second->image.expired();
                    }
                    if (expired) {
                        it = entries_.erase(it);
                    } else {
                        ++it;
                    }
                }
            }
        }

        std::unique_lock entryLock(entry->mutex);
        if (auto image = entry->image.lock()) {
            sharedImageUses_.fetch_add(1, std::memory_order_relaxed);
            entryLock.unlock();
            retainImage(key, image);
            return image;
        }
        decodeAttempts_.fetch_add(1, std::memory_order_relaxed);
        auto image = std::forward<Decode>(decode)();
        if (!image) {
            throw std::runtime_error("Texture decoder returned no image for " + key);
        }
        entry->image = image;
        entryLock.unlock();
        retainImage(key, image);
        return image;
    }

    void retainImage(const std::string& key, const std::shared_ptr<Image>& image) {
        const std::size_t bytes = image->rgba.capacity();
        if (bytes == 0 || bytes > imageCacheBudgetBytes_) {
            return;
        }
        std::lock_guard lock(imageCacheMutex_);
        if (const auto cached = cachedImages_.find(key); cached != cachedImages_.end()) {
            cachedImageBytes_ -= cached->second.bytes;
            imageRecency_.erase(cached->second.recency);
            cachedImages_.erase(cached);
        }
        while (cachedImageBytes_ > imageCacheBudgetBytes_ - bytes) {
            const std::string& oldestKey = imageRecency_.front();
            const auto oldest = cachedImages_.find(oldestKey);
            if (oldest == cachedImages_.end()) {
                imageRecency_.pop_front();
                continue;
            }
            cachedImageBytes_ -= oldest->second.bytes;
            cachedImages_.erase(oldest);
            imageRecency_.pop_front();
            ++imageCacheEvictions_;
        }
        imageRecency_.push_back(key);
        cachedImages_.emplace(key, CachedImage{image, bytes, std::prev(imageRecency_.end())});
        cachedImageBytes_ += bytes;
    }

    std::mutex mutex_;
    std::unordered_map<std::string, std::shared_ptr<Entry>> entries_;
    const std::size_t imageCacheBudgetBytes_;
    mutable std::mutex imageCacheMutex_;
    std::unordered_map<std::string, CachedImage> cachedImages_;
    std::list<std::string> imageRecency_;
    std::size_t cachedImageBytes_ = 0;
    std::size_t imageCacheEvictions_ = 0;
    std::mutex seasonalMutex_;
    std::unordered_map<std::string, SeasonalPaths> seasonalFolders_;
    std::unordered_map<std::string, std::shared_ptr<const SeasonalPaths>> seasonalPaths_;
    std::size_t insertionsSinceCleanup_ = 0;
    std::atomic<std::size_t> decodeAttempts_ = 0;
    std::atomic<std::size_t> sharedImageUses_ = 0;
};

} // namespace openbus::rendering
