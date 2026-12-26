#include "map/validation/MapAssetValidationInternal.h"

#include "core/Utf8Path.h"

#include <algorithm>
#include <cctype>
#include <exception>
#include <system_error>

namespace openbus::map::detail {
namespace {

void checkOpaqueMapCompanion(MapAssetValidationReport& report, const std::filesystem::path& path) {
    try {
        if (!std::filesystem::exists(path)) {
            return;
        }
        if (!std::filesystem::is_regular_file(path)) {
            report.findings.push_back(
                {"map companion", path, pathToUtf8(path), "Map companion is not a regular file"});
            return;
        }
        recordSourceFile(report, path);
        report.findings.push_back(
            {"unsupported map companion",
             path,
             pathToUtf8(path.filename()),
             "This companion file is inventoried, but its format or runtime role is not "
             "interpreted",
             {},
             true});
    } catch (const std::exception& error) {
        report.findings.push_back({"map companion", path, pathToUtf8(path), error.what()});
    }
}

} // namespace

std::string cacheKey(const std::filesystem::path& path) {
    std::string key = pathToUtf8(std::filesystem::absolute(path).lexically_normal());
#ifdef _WIN32
    std::transform(key.begin(), key.end(), key.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
#endif
    return key;
}

std::string chronoFilenameKey(const std::filesystem::path& path) {
    std::string name = pathToUtf8(path.filename());
    std::transform(name.begin(), name.end(), name.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return name;
}

void recordSourceFile(MapAssetValidationReport& report, const std::filesystem::path& path) {
    if (!path.empty()) {
        report.sourceFiles.push_back(std::filesystem::absolute(path).lexically_normal());
    }
}

void checkOpaqueMapCompanions(MapAssetValidationReport& report,
                              const std::filesystem::path& mapRoot) {
    for (const auto* filename : {"timeline.prt.cfg", "laststn.osn", "laststn.osn.owt",
                                 "signalroutes.cfg", "registrations.txt"}) {
        checkOpaqueMapCompanion(report, mapRoot / filename);
    }

    try {
        for (const auto& entry : std::filesystem::directory_iterator(mapRoot)) {
            const std::string filename = chronoFilenameKey(entry.path());
            const std::string extension = chronoFilenameKey(entry.path().extension());
            if (!((filename.starts_with("laststn.osn_") && extension == ".dds") ||
                  (filename.starts_with("holidays") && extension == ".txt"))) {
                continue;
            }
            std::error_code statusError;
            const bool regularFile = entry.is_regular_file(statusError);
            if (statusError) {
                report.findings.push_back(
                    {"map companion", entry.path(), pathToUtf8(entry.path().filename()),
                     "Could not inspect map companion: " + statusError.message()});
            } else if (regularFile) {
                if (cacheKey(entry.path()) == cacheKey(mapRoot / "Holidays.txt")) {
                    continue;
                }
                checkOpaqueMapCompanion(report, entry.path());
            } else {
                report.findings.push_back({"map companion", entry.path(),
                                           pathToUtf8(entry.path().filename()),
                                           "Map companion is not a regular file"});
            }
        }
    } catch (const std::exception& error) {
        report.findings.push_back(
            {"map companion",
             mapRoot,
             {},
             "Could not inspect map-root companion files: " + std::string(error.what())});
    }
}

} // namespace openbus::map::detail
