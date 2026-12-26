#include "map/validation/MapAssetValidationInternal.h"

#include "assets/TextureLoader.h"
#include "core/AssetPath.h"
#include "core/Utf8Path.h"

#include <exception>
#include <system_error>

namespace openbus::map::detail {
namespace {

void checkOptionalMapWaterTexture(MapAssetValidationReport& report,
                                  const std::filesystem::path& mapRoot,
                                  const std::string& filename) {
    const auto requestedPath = mapRoot / "texture" / filename;
    std::filesystem::path resolvedPath;
    try {
        resolvedPath = assets::resolveCaseInsensitivePath(requestedPath, true);
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back(
            {"water texture", mapRoot / "global.cfg", filename,
             "Could not inspect map water texture: " + std::string(error.what())});
        return;
    }

    std::error_code statusError;
    const bool exists = std::filesystem::exists(resolvedPath, statusError);
    if (statusError) {
        report.findings.push_back(
            {"water texture", mapRoot / "global.cfg", filename,
             "Could not inspect map water texture: " + statusError.message()});
        return;
    }
    if (!exists) {
        return;
    }
    if (!std::filesystem::is_regular_file(resolvedPath, statusError)) {
        report.findings.push_back(
            {"water texture", mapRoot / "global.cfg", filename,
             statusError ? "Could not inspect map water texture: " + statusError.message()
                         : "Map water texture is not a regular file"});
        return;
    }

    recordSourceFile(report, resolvedPath);
    try {
        rendering::Image image;
        if (!rendering::TextureLoader::readImage(resolvedPath, image)) {
            report.findings.push_back({"water texture", mapRoot / "global.cfg", filename,
                                       "Map water texture could not be decoded as an image"});
        }
    } catch (const std::exception& error) {
        report.findings.push_back(
            {"water texture", mapRoot / "global.cfg", filename, error.what()});
    }
}

} // namespace

void checkTileLightmap(MapAssetValidationReport& report, const std::filesystem::path& tilePath,
                       const std::filesystem::path& lightmapPath) {
    std::error_code statusError;
    const bool exists = std::filesystem::exists(lightmapPath, statusError);
    if (statusError) {
        report.findings.push_back({"lightmap", tilePath, pathToUtf8(lightmapPath),
                                   "Could not inspect tile lightmap: " + statusError.message()});
        return;
    }
    if (!exists) {
        return;
    }
    if (!std::filesystem::is_regular_file(lightmapPath, statusError)) {
        report.findings.push_back({"lightmap", tilePath, pathToUtf8(lightmapPath),
                                   statusError
                                       ? "Could not inspect tile lightmap: " + statusError.message()
                                       : "Tile lightmap is not a regular file"});
        return;
    }

    recordSourceFile(report, lightmapPath);
    try {
        rendering::Image lightmap;
        if (!rendering::TextureLoader::readImage(lightmapPath, lightmap)) {
            report.findings.push_back({"lightmap", tilePath, pathToUtf8(lightmapPath),
                                       "Tile lightmap could not be decoded as an image"});
        }
    } catch (const std::exception& error) {
        report.findings.push_back({"lightmap", tilePath, pathToUtf8(lightmapPath), error.what()});
    }
}

void checkGroundTextureSidecars(MapAssetValidationReport& report,
                                const std::filesystem::path& tilePath,
                                const std::vector<MapGroundTextureSidecar>& sidecars,
                                std::size_t groundTextureCount) {
    for (const auto& sidecar : sidecars) {
        recordSourceFile(report, sidecar.path);
        if (!resolveMapGroundTextureSidecarIndex(sidecar.ordinalSuffix, groundTextureCount)) {
            report.findings.push_back(
                {"ground texture sidecar", tilePath, pathToUtf8(sidecar.path),
                 "Sidecar suffix does not resolve to a configured non-base ground-texture layer"});
            continue;
        }
        try {
            rendering::Image image;
            if (!rendering::TextureLoader::readImage(sidecar.path, image)) {
                report.findings.push_back(
                    {"ground texture sidecar", tilePath, pathToUtf8(sidecar.path),
                     "Ground-texture sidecar could not be decoded as an image"});
            }
        } catch (const std::exception& error) {
            report.findings.push_back(
                {"ground texture sidecar", tilePath, pathToUtf8(sidecar.path), error.what()});
        }
    }
}

void checkGroundTextureSidecarIssues(MapAssetValidationReport& report,
                                     const std::filesystem::path& tilePath,
                                     const std::vector<MapGroundTextureSidecarIssue>& issues) {
    const std::string tileFilename = chronoFilenameKey(tilePath);
    for (const auto& issue : issues) {
        if (issue.tileFilename == tileFilename) {
            report.findings.push_back(
                {"ground texture sidecar", tilePath, pathToUtf8(issue.path), issue.detail});
        }
    }
}

void checkMapWaterTextures(MapAssetValidationReport& report, const std::filesystem::path& mapRoot) {
    for (const auto* filename : {"water.tga", "water_bump.bmp", "water_envmap.bmp"}) {
        checkOptionalMapWaterTexture(report, mapRoot, filename);
    }
}

} // namespace openbus::map::detail
