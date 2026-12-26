#include "map/validation/MapAssetValidationInternal.h"

#include <exception>
#include <filesystem>
#include <string>
#include <unordered_set>
#include <vector>

namespace openbus::map::detail {

void checkTrainConsist(MapAssetValidationReport& report, const TrainReference& item,
                       const std::filesystem::path& omsiRoot,
                       std::unordered_set<std::string>& checkedTrains,
                       std::vector<VehicleReference>& pendingVehicles) {
    const std::vector<std::filesystem::path> roots = {omsiRoot / "Trains", omsiRoot};
    const auto path = findAsset(roots, item.reference, false, false, &report);
    if (path.empty()) {
        checkReference(report, item.category, item.source, item.reference, roots);
        return;
    }
    if (!checkedTrains.insert(cacheKey(path)).second) {
        return;
    }
    try {
        const auto consist = loadMapTrainConsistDefinition(path);
        appendUnsupportedSections(report, path, consist.unsupportedSections, "AI train consist");
        for (const auto& diagnostic : consist.diagnostics.entries) {
            report.findings.push_back(
                {"AI train consist", path, diagnostic.keyword,
                 diagnostic.message + " (line " + std::to_string(diagnostic.line) + ")"});
        }
        for (const auto& entry : consist.entries) {
            if (entry.assetPath) {
                pendingVehicles.push_back({path, *entry.assetPath, item.category + " vehicle"});
            }
        }
    } catch (const std::exception& error) {
        report.findings.push_back({item.category, path, {}, error.what()});
    }
}

} // namespace openbus::map::detail
