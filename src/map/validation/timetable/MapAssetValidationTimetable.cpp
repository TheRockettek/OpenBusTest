#include "map/validation/MapAssetValidationInternal.h"

#include "core/Utf8Path.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <set>
#include <string>
#include <system_error>

namespace openbus::map::detail {

void recordTimetableSources(MapAssetValidationReport& report,
                            const std::filesystem::path& directory) {
    std::error_code statusError;
    const bool exists = std::filesystem::exists(directory, statusError);
    if (statusError) {
        report.findings.push_back(
            {"timetable source",
             directory,
             {},
             "Could not inspect timetable source path: " + statusError.message()});
        return;
    }
    if (!exists) {
        return;
    }

    const bool isDirectory = std::filesystem::is_directory(directory, statusError);
    if (statusError) {
        report.findings.push_back(
            {"timetable source",
             directory,
             {},
             "Could not inspect timetable source path: " + statusError.message()});
        return;
    }
    if (!isDirectory) {
        report.findings.push_back({"timetable source",
                                   directory,
                                   {},
                                   "Timetable source path exists but is not a directory"});
        return;
    }

    std::error_code iterationError;
    std::filesystem::directory_iterator entry(directory, iterationError), end;
    if (iterationError) {
        report.findings.push_back(
            {"timetable source",
             directory,
             {},
             "Could not enumerate timetable source directory: " + iterationError.message()});
        return;
    }
    while (entry != end) {
        const auto path = entry->path();
        std::error_code entryError;
        const bool regularFile = entry->is_regular_file(entryError);
        if (entryError) {
            report.findings.push_back(
                {"timetable source",
                 path,
                 {},
                 "Could not inspect timetable source entry: " + entryError.message()});
        } else {
            std::string extension = pathToUtf8(path.extension());
            std::transform(extension.begin(), extension.end(), extension.begin(),
                           [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
            const std::string filename = chronoFilenameKey(path);
            const bool recognized = extension == ".ttr" || extension == ".ttp" ||
                                    extension == ".ttl" || filename == "busstops.cfg" ||
                                    filename == "stnlinks.cfg";
            if (recognized && !regularFile) {
                report.findings.push_back(
                    {"timetable source", path, pathToUtf8(path.filename()),
                     "Recognized timetable source path is not a regular file"});
            } else if (recognized) {
                recordSourceFile(report, path);
            }
        }

        entry.increment(iterationError);
        if (iterationError) {
            report.findings.push_back(
                {"timetable source",
                 directory,
                 {},
                 "Could not enumerate timetable source directory: " + iterationError.message()});
            return;
        }
    }
}

void checkTimetableTrackReferences(
    MapAssetValidationReport& report, const std::vector<MapAiTimetableRoute>& routes,
    const std::unordered_set<int>& mapPlacementIds,
    std::set<std::pair<std::string, int>>& checkedTimetableTrackReferences) {
    for (const auto& route : routes) {
        if (route.trackFilePath.empty()) {
            continue;
        }
        recordSourceFile(report, route.trackFilePath);
        for (const auto& entry : route.trackEntries) {
            if (mapPlacementIds.contains(entry.splineId) ||
                !checkedTimetableTrackReferences
                     .emplace(cacheKey(route.trackFilePath), entry.splineId)
                     .second) {
                continue;
            }
            report.findings.push_back(
                {"timetable track", route.trackFilePath, std::to_string(entry.splineId),
                 "TTR track entry ID was not found among scanned base or Chrono tile placement "
                 "IDs (line " +
                     std::to_string(entry.sourceLine) + ")"});
        }
    }
}

} // namespace openbus::map::detail
