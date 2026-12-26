#include "map/validation/MapAssetValidationInternal.h"

#include "core/Utf8Path.h"

#include <algorithm>
#include <exception>
#include <filesystem>
#include <string>
#include <system_error>

namespace openbus::map::detail {

void checkUnclassifiedDirectoryFiles(
    MapAssetValidationReport& report, const std::filesystem::path& directory,
    const std::string& category, const std::string& location,
    const std::function<void(const MapAssetValidationProgress&)>& onProgress) {
    const std::string phase = "Auditing " + location + " files";
    try {
        std::size_t entriesScanned = 0;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(directory)) {
            ++entriesScanned;
            if (onProgress && entriesScanned % 32 == 0) {
                onProgress({phase, entriesScanned, 0});
            }
            std::error_code statusError;
            const bool regularFile = entry.is_regular_file(statusError);
            if (statusError) {
                report.findings.push_back(
                    {"map inventory", entry.path(), pathToUtf8(entry.path().filename()),
                     "Could not inspect map-root entry: " + statusError.message()});
                continue;
            }
            if (!regularFile) {
                std::error_code linkError;
                const auto linkStatus = entry.symlink_status(linkError);
                if (linkError) {
                    report.findings.push_back(
                        {"map inventory", entry.path(), pathToUtf8(entry.path().filename()),
                         "Could not inspect map-root entry: " + linkError.message()});
                } else if (std::filesystem::is_symlink(linkStatus)) {
                    std::error_code targetError;
                    const bool directoryTarget =
                        std::filesystem::is_directory(entry.path(), targetError);
                    report.findings.push_back(
                        {"map inventory", entry.path(), pathToUtf8(entry.path().filename()),
                         targetError
                             ? "Could not inspect map-root symlink target: " + targetError.message()
                         : directoryTarget
                             ? location + " directory symlink is not traversed; its contents were "
                                          "not validated"
                             : "Map-root symlink does not resolve to a regular file"});
                }
                continue;
            }

            const auto key = cacheKey(entry.path());
            const bool alreadyInventoried =
                std::any_of(report.sourceFiles.begin(), report.sourceFiles.end(),
                            [&](const auto& source) { return cacheKey(source) == key; });
            const bool alreadyReported = std::any_of(
                report.findings.begin(), report.findings.end(), [&](const auto& finding) {
                    if (cacheKey(finding.source) == key) {
                        return true;
                    }
                    if (finding.reference.empty()) {
                        return false;
                    }
                    return cacheKey(pathFromUtf8(finding.reference)) == key;
                });
            if (!alreadyInventoried && !alreadyReported) {
                recordSourceFile(report, entry.path());
                if (chronoFilenameKey(entry.path().extension()) == ".dsc") {
                    checkMapDescriptionFile(report, entry.path());
                } else {
                    report.findings.push_back(
                        {category,
                         entry.path(),
                         pathToUtf8(entry.path().filename()),
                         location + " file is inventoried, but its format or runtime role is not "
                                    "interpreted",
                         {},
                         true});
                }
            }
        }
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back({"map inventory",
                                   directory,
                                   {},
                                   "Could not enumerate " + location + " files: " + error.what()});
    }
}

void checkUnclassifiedMapRootFiles(
    MapAssetValidationReport& report, const std::filesystem::path& mapRoot,
    const std::function<void(const MapAssetValidationProgress&)>& onProgress) {
    checkUnclassifiedDirectoryFiles(report, mapRoot, "unclassified map file", "Map-root",
                                    onProgress);
}

} // namespace openbus::map::detail
