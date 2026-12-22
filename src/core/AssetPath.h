#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <mutex>
#include <memory>
#include <shared_mutex>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>
#include <vector>

#include "core/PerfTrace.h"
#include "core/Utf8Path.h"

namespace openbus::assets {

inline std::filesystem::path textureSubdirectoryPath(const std::filesystem::path& root,
                                                     const std::filesystem::path& relative) {
    if (relative.parent_path().empty()) {
        return {};
    }
    return root / relative.parent_path() / "texture" / relative.filename();
}

inline std::filesystem::path resolveCaseInsensitivePath(const std::filesystem::path& requestedPath,
                                                        bool strictAccess = false) {
    openbus::rendering::TraceScope trace("filesystem", "AssetPath.resolveCaseInsensitivePath");
    const std::filesystem::path requested = requestedPath.lexically_normal();
    if (requested.empty()) {
        return requested;
    }
    const bool useResolutionCache = !strictAccess && requested.is_absolute();
    const std::filesystem::path cacheKey = std::filesystem::absolute(requested).lexically_normal();
    struct DirectoryIndex {
        std::unordered_map<std::string, std::filesystem::path> pathsByLowercaseName;
    };
    static std::shared_mutex cacheMutex;
    static std::unordered_map<std::filesystem::path, std::filesystem::path> cachedResolutions;
    static std::shared_mutex directoryCacheMutex;
    static std::unordered_map<std::filesystem::path, std::shared_ptr<const DirectoryIndex>>
        cachedDirectoryIndexes;
    static std::size_t cachedDirectoryEntryCount = 0;
    const auto cacheResolution = [&](const std::filesystem::path& key,
                                     const std::filesystem::path& resolved) {
        std::unique_lock<std::shared_mutex> lock(cacheMutex);
        constexpr std::size_t maximumCachedPaths = 65536;
        if (cachedResolutions.size() >= maximumCachedPaths &&
            cachedResolutions.find(key) == cachedResolutions.end()) {
            cachedResolutions.clear();
        }
        cachedResolutions.insert_or_assign(key, resolved);
    };
    std::error_code error;
    if (useResolutionCache) {
        std::shared_lock<std::shared_mutex> lock(cacheMutex);
        const auto entry = cachedResolutions.find(cacheKey);
        if (entry != cachedResolutions.end()) {
            return entry->second;
        }
    }

    error.clear();
    if (std::filesystem::exists(requested, error) && !error) {
        if (useResolutionCache) {
            cacheResolution(cacheKey, requested);
        }
        return requested;
    }
    const auto checkError = [&](const std::filesystem::path& path) {
        if (strictAccess && error && error != std::errc::no_such_file_or_directory) {
            throw std::filesystem::filesystem_error("Could not resolve path", path, error);
        }
    };
    checkError(requested);

    const auto lowercase = [](std::string value) {
        std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
            return static_cast<char>(std::tolower(character));
        });
        return value;
    };

    const auto findCaseInsensitiveChild = [&](const std::filesystem::path& directory,
                                              const std::string& targetName) {
        const auto directoryKey = std::filesystem::absolute(directory).lexically_normal();
        if (!strictAccess) {
            std::shared_ptr<const DirectoryIndex> index;
            {
                std::shared_lock<std::shared_mutex> lock(directoryCacheMutex);
                const auto entry = cachedDirectoryIndexes.find(directoryKey);
                if (entry != cachedDirectoryIndexes.end()) {
                    index = entry->second;
                }
            }
            if (!index) {
                auto newIndex = std::make_shared<DirectoryIndex>();
                std::filesystem::directory_iterator entry(directory, error), end;
                for (; !error && entry != end; entry.increment(error)) {
                    const std::string candidateName = openbus::pathToUtf8(entry->path().filename());
                    const std::string lowercaseName = lowercase(candidateName);
                    auto [candidate, inserted] = newIndex->pathsByLowercaseName.emplace(
                        lowercaseName, entry->path().filename());
                    if (!inserted &&
                        candidateName < openbus::pathToUtf8(candidate->second.filename())) {
                        candidate->second = entry->path().filename();
                    }
                }
                if (error) {
                    checkError(directory);
                    return std::filesystem::path{};
                }

                std::shared_ptr<const DirectoryIndex> builtIndex = std::move(newIndex);
                {
                    std::unique_lock<std::shared_mutex> lock(directoryCacheMutex);
                    constexpr std::size_t maximumCachedDirectories = 4096;
                    constexpr std::size_t maximumCachedDirectoryEntries = 262144;
                    const auto existing = cachedDirectoryIndexes.find(directoryKey);
                    if (existing != cachedDirectoryIndexes.end()) {
                        index = existing->second;
                    } else if (builtIndex->pathsByLowercaseName.size() <=
                               maximumCachedDirectoryEntries) {
                        if (cachedDirectoryIndexes.size() >= maximumCachedDirectories ||
                            cachedDirectoryEntryCount + builtIndex->pathsByLowercaseName.size() >
                                maximumCachedDirectoryEntries) {
                            cachedDirectoryIndexes.clear();
                            cachedDirectoryEntryCount = 0;
                        }
                        const auto cached =
                            cachedDirectoryIndexes.emplace(directoryKey, builtIndex).first;
                        cachedDirectoryEntryCount += cached->second->pathsByLowercaseName.size();
                        index = cached->second;
                    } else {
                        index = std::move(builtIndex);
                    }
                }
            }
            const auto child = index->pathsByLowercaseName.find(targetName);
            return child == index->pathsByLowercaseName.end() ? std::filesystem::path{}
                                                              : directory / child->second;
        }

        std::filesystem::path matchedPath;
        std::filesystem::directory_iterator entry(directory, error), end;
        for (; !error && entry != end; entry.increment(error)) {
            const std::string candidateName = openbus::pathToUtf8(entry->path().filename());
            if (lowercase(candidateName) != targetName) {
                continue;
            }
            if (matchedPath.empty() ||
                candidateName < openbus::pathToUtf8(matchedPath.filename())) {
                matchedPath = entry->path();
            }
        }
        checkError(directory);
        return error ? std::filesystem::path{} : matchedPath;
    };

    std::filesystem::path resolved = requested.root_path();
    if (resolved.empty()) {
        resolved = ".";
    }
    for (const std::filesystem::path& component : requested.relative_path()) {
        const std::filesystem::path exact = resolved / component;
        error.clear();
        if (std::filesystem::exists(exact, error) && !error) {
            resolved = exact;
            continue;
        }
        checkError(exact);

        error.clear();
        const bool directory = std::filesystem::is_directory(resolved, error);
        checkError(resolved);
        if (!directory || error) {
            if (useResolutionCache) {
                cacheResolution(cacheKey, requested);
            }
            return requested;
        }
        const std::string targetName = lowercase(openbus::pathToUtf8(component));
        std::filesystem::path matchedPath = findCaseInsensitiveChild(resolved, targetName);
        if (matchedPath.empty()) {
            if (useResolutionCache) {
                cacheResolution(cacheKey, requested);
            }
            return requested;
        }
        resolved = std::move(matchedPath);
    }

    error.clear();
    const bool exists = std::filesystem::exists(resolved, error);
    checkError(resolved);
    if (!exists || error) {
        if (useResolutionCache) {
            cacheResolution(cacheKey, requested);
        }
        return requested;
    }
    if (useResolutionCache) {
        cacheResolution(cacheKey, resolved);
    }
    return resolved;
}

inline std::filesystem::path resolveTexturePath(const std::filesystem::path& requestedPath) {
    openbus::rendering::TraceScope trace("filesystem", "AssetPath.resolveTexturePath");
    const std::filesystem::path resolved = resolveCaseInsensitivePath(requestedPath);
    if (std::filesystem::is_regular_file(resolved)) {
        return resolved;
    }

    std::string extension = requestedPath.extension().string();
    std::transform(
        extension.begin(), extension.end(), extension.begin(),
        [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    constexpr std::array<const char*, 6> textureExtensions = {".dds", ".bmp", ".tga",
                                                              ".png", ".jpg", ".jpeg"};
    const bool supportedExtension =
        std::any_of(textureExtensions.begin(), textureExtensions.end(),
                    [&extension](const char* supported) { return extension == supported; });
    if (!supportedExtension) {
        return requestedPath;
    }

    for (const char* alternativeExtension : textureExtensions) {
        if (extension == alternativeExtension) {
            continue;
        }
        std::filesystem::path alternatePath = requestedPath;
        alternatePath.replace_extension(alternativeExtension);
        const std::filesystem::path alternate = resolveCaseInsensitivePath(alternatePath);
        if (std::filesystem::is_regular_file(alternate)) {
            return alternate;
        }
    }
    return requestedPath;
}

inline std::array<std::filesystem::path, 13>
sceneryTextureCandidates(const std::filesystem::path& objectRoot,
                         const std::filesystem::path& modelRoot,
                         const std::filesystem::path& omsiRoot, const std::string& textureName) {
    std::string normalized = textureName;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    const std::filesystem::path relative = openbus::pathFromUtf8(normalized);
    const auto packageRoot = objectRoot.parent_path();
    const auto modelPackageRoot = modelRoot.parent_path();
    return {objectRoot / "texture" / relative,
            objectRoot / relative,
            modelRoot / relative,
            packageRoot / "texture" / relative,
            packageRoot / relative,
            modelPackageRoot / "texture" / relative,
            modelPackageRoot / relative,
            textureSubdirectoryPath(objectRoot, relative),
            textureSubdirectoryPath(modelRoot, relative),
            textureSubdirectoryPath(packageRoot, relative),
            textureSubdirectoryPath(modelPackageRoot, relative),
            omsiRoot / relative,
            omsiRoot / "Texture" / relative};
}

inline std::filesystem::path findSceneryTexture(const std::filesystem::path& objectRoot,
                                                const std::filesystem::path& modelRoot,
                                                const std::filesystem::path& omsiRoot,
                                                const std::string& textureName) {
    openbus::rendering::TraceScope trace("filesystem", "AssetPath.findSceneryTexture");
    const auto candidates = sceneryTextureCandidates(objectRoot, modelRoot, omsiRoot, textureName);
    for (const auto& candidate : candidates) {
        if (!candidate.empty()) {
            const auto resolved = resolveTexturePath(candidate);
            if (std::filesystem::is_regular_file(resolved)) {
                return resolved;
            }
        }
    }
    return {};
}

inline std::array<std::filesystem::path, 4>
mapEnvironmentTextureCandidates(const std::filesystem::path& mapRoot,
                                const std::filesystem::path& omsiRoot,
                                const std::string& textureName) {
    std::string normalized = textureName;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    const std::filesystem::path relative = openbus::pathFromUtf8(normalized);
    return {mapRoot / "environment" / relative, omsiRoot / "Texture" / relative,
            omsiRoot / relative, mapRoot / relative};
}

inline std::filesystem::path findMapEnvironmentTexture(const std::filesystem::path& mapRoot,
                                                       const std::filesystem::path& omsiRoot,
                                                       const std::string& textureName) {
    openbus::rendering::TraceScope trace("filesystem", "AssetPath.findMapEnvironmentTexture");
    const auto candidates = mapEnvironmentTextureCandidates(mapRoot, omsiRoot, textureName);
    for (const auto& candidate : candidates) {
        const auto resolved = resolveTexturePath(candidate);
        if (std::filesystem::is_regular_file(resolved)) {
            return resolved;
        }
    }
    return {};
}

inline std::filesystem::path resolveReferencedPath(const std::filesystem::path& configPath,
                                                   const std::string& referencedPath,
                                                   bool strictAccess = false) {
    openbus::rendering::TraceScope trace("filesystem", "AssetPath.resolveReferencedPath");
    std::string normalized = referencedPath;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    return resolveCaseInsensitivePath(configPath.parent_path() / openbus::pathFromUtf8(normalized),
                                      strictAccess);
}

} // namespace openbus::assets
