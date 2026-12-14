#pragma once

#include "map/MapAssetValidation.h"
#include "map/MapConfigLoader.h"

#include <filesystem>
#include <string>

namespace openbus::map::detail {

[[nodiscard]] std::string cacheKey(const std::filesystem::path& path);
[[nodiscard]] std::string chronoFilenameKey(const std::filesystem::path& path);
[[nodiscard]] std::filesystem::path assetPath(const std::string& reference);
[[nodiscard]] std::filesystem::path findAsset(const std::vector<std::filesystem::path>& roots,
                                              const std::string& reference, bool texture = false,
                                              bool strictAccess = false,
                                              MapAssetValidationReport* report = nullptr);
void recordSourceFile(MapAssetValidationReport& report, const std::filesystem::path& path);
void recordExistingSourceFile(MapAssetValidationReport& report, const std::filesystem::path& path);
void checkReference(MapAssetValidationReport& report, const std::string& category,
                    const std::filesystem::path& source, const std::string& reference,
                    const std::vector<std::filesystem::path>& roots, bool texture = false);
void checkTileLightmap(MapAssetValidationReport& report, const std::filesystem::path& tilePath,
                       const std::filesystem::path& lightmapPath);
void checkGroundTextureSidecars(MapAssetValidationReport& report,
                                const std::filesystem::path& tilePath,
                                const std::vector<MapGroundTextureSidecar>& sidecars,
                                std::size_t groundTextureCount);
void checkGroundTextureSidecarIssues(MapAssetValidationReport& report,
                                     const std::filesystem::path& tilePath,
                                     const std::vector<MapGroundTextureSidecarIssue>& issues);
void checkMapWaterTextures(MapAssetValidationReport& report, const std::filesystem::path& mapRoot);
void checkMapCarUseFiles(MapAssetValidationReport& report, const std::filesystem::path& mapRoot);
void checkMapDescriptionFile(MapAssetValidationReport& report, const std::filesystem::path& path);
void checkOpaqueMapCompanions(MapAssetValidationReport& report,
                              const std::filesystem::path& mapRoot);

} // namespace openbus::map::detail
