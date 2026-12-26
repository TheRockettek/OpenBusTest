#include "map/validation/MapAssetValidationInternal.h"

#include "assets/TextureLoader.h"
#include "core/AssetPath.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <exception>
#include <system_error>

namespace openbus::map::detail {

std::filesystem::path findAsset(const std::vector<std::filesystem::path>& roots,
                                const std::string& reference, bool texture, bool strictAccess,
                                MapAssetValidationReport* report) {
    openbus::rendering::TraceScope trace("filesystem", "MapAssetValidation.findAsset");
    const auto relative = assetPath(reference);
    for (const auto& root : roots) {
        const auto candidate = root / relative;
        const auto resolved = texture ? assets::resolveTexturePath(candidate)
                                      : assets::resolveCaseInsensitivePath(candidate, strictAccess);
        if (std::filesystem::is_regular_file(resolved)) {
            if (report) {
                recordSourceFile(*report, resolved);
            }
            return resolved;
        }
    }
    return {};
}

std::filesystem::path assetPath(const std::string& reference) {
    std::string normalized = reference;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    return openbus::pathFromUtf8(normalized);
}

void recordExistingSourceFile(MapAssetValidationReport& report, const std::filesystem::path& path) {
    openbus::rendering::TraceScope trace("filesystem",
                                         "MapAssetValidation.recordExistingSourceFile");
    if (path.empty()) {
        return;
    }

    std::error_code statusError;
    const bool exists = std::filesystem::exists(path, statusError);
    if (statusError) {
        report.findings.push_back({"map input", path, pathToUtf8(path),
                                   "Could not inspect source path: " + statusError.message()});
        return;
    }
    if (!exists) {
        return;
    }

    const bool regularFile = std::filesystem::is_regular_file(path, statusError);
    if (statusError) {
        report.findings.push_back({"map input", path, pathToUtf8(path),
                                   "Could not inspect source path: " + statusError.message()});
    } else if (!regularFile) {
        report.findings.push_back(
            {"map input", path, pathToUtf8(path), "Source path exists but is not a regular file"});
    } else {
        recordSourceFile(report, path);
    }
}

void checkReference(MapAssetValidationReport& report, const std::string& category,
                    const std::filesystem::path& source, const std::string& reference,
                    const std::vector<std::filesystem::path>& roots, bool texture) {
    if (reference.empty()) {
        return;
    }

    std::filesystem::path resolved;
    try {
        resolved = findAsset(roots, reference, texture, false, &report);
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back(
            {category, source, reference,
             "Could not inspect referenced file: " + std::string(error.what())});
        return;
    }
    if (resolved.empty()) {
        const auto relative = assetPath(reference);
        for (const auto& root : roots) {
            const auto candidate = root / relative;
            std::error_code statusError;
            const bool exists = std::filesystem::exists(candidate, statusError);
            if (statusError) {
                report.findings.push_back(
                    {category, source, reference,
                     "Could not inspect referenced path: " + statusError.message()});
                return;
            }
            if (!exists) {
                continue;
            }
            const bool regularFile = std::filesystem::is_regular_file(candidate, statusError);
            if (statusError) {
                report.findings.push_back(
                    {category, source, reference,
                     "Could not inspect referenced path: " + statusError.message()});
                return;
            }
            if (!regularFile) {
                report.findings.push_back(
                    {category, source, reference,
                     "Referenced path exists but is not a regular file: " + pathToUtf8(candidate)});
                return;
            }
        }
        report.findings.push_back({category, source, reference, "Referenced file was not found"});
    } else if (texture) {
        try {
            rendering::Image image;
            if (!rendering::TextureLoader::readImage(resolved, image)) {
                report.findings.push_back(
                    {category, source, reference,
                     "Resolved texture could not be decoded as an image: " + pathToUtf8(resolved)});
            }
        } catch (const std::exception& error) {
            report.findings.push_back({category, source, reference,
                                       "Could not decode resolved texture " + pathToUtf8(resolved) +
                                           ": " + error.what()});
        }
    }
}

} // namespace openbus::map::detail
