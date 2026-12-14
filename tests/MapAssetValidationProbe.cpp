#include "MapAssetValidationProbeSupport.h"

#include <map>
#include <vector>

namespace openbus::map_asset_probe {

void verifyCancellation(const std::filesystem::path& root) {
    using namespace openbus::map_asset_probe_detail;
    const auto map = root / "Maps" / "Fixture";

    openbus::map::MapAssetValidationOptions immediateOptions;
    immediateOptions.shouldCancel = [] { return true; };
    const auto immediate = openbus::map::validateMapAssets(map, root, immediateOptions);
    require(immediate.cancelled && !immediate.complete,
            "an immediately cancelled audit was not reported as partial");

    bool cancellationRequested = false;
    bool completionReported = false;
    openbus::map::MapAssetValidationOptions midScanOptions;
    midScanOptions.shouldCancel = [&] { return cancellationRequested; };
    midScanOptions.onProgress = [&](const openbus::map::MapAssetValidationProgress& progress) {
        if (progress.phase == "Checking base tiles" && progress.completed == 1) {
            cancellationRequested = true;
        }
        if (progress.phase.starts_with("Complete")) {
            completionReported = true;
        }
    };
    const auto midScan = openbus::map::validateMapAssets(map, root, midScanOptions);
    require(midScan.cancelled && !midScan.complete && !completionReported,
            "a mid-scan cancellation returned a complete-looking report");
    require(std::any_of(midScan.sourceFiles.begin(), midScan.sourceFiles.end(),
                        [&](const auto& source) {
                            return source.lexically_normal() ==
                                   (map / "global.cfg").lexically_normal();
                        }),
            "the cancelled audit did not retain dependencies found before cancellation");

    bool firstBaseTileStarted = false;
    std::size_t tileCancellationChecks = 0;
    bool tileCompletionReported = false;
    openbus::map::MapAssetValidationOptions tileOptions;
    tileOptions.shouldCancel = [&] {
        return firstBaseTileStarted && ++tileCancellationChecks >= 12;
    };
    tileOptions.onProgress = [&](const openbus::map::MapAssetValidationProgress& progress) {
        if (progress.phase == "Checking base tiles" && progress.completed == 0) {
            firstBaseTileStarted = true;
        }
        if (progress.phase.starts_with("Complete")) {
            tileCompletionReported = true;
        }
    };
    const auto tileCancelled = openbus::map::validateMapAssets(map, root, tileOptions);
    require(tileCancelled.cancelled && !tileCancelled.complete && !tileCompletionReported,
            "cancellation during tile asset checks returned a complete-looking report");
    require(std::any_of(tileCancelled.sourceFiles.begin(), tileCancelled.sourceFiles.end(),
                        [&](const auto& source) { return source.filename() == "scene.cfg"; }),
            "cancellation during nested model validation did not retain discovered dependencies");
}

void run() {
    const auto root = openbus::probe::makeProbeDirectory("openbus-map-asset-validation", false);
    try {
        const auto report = verifyBase(root);
        verifyCancellation(root);
        verifyScenarios(root, report);
        openbus::probe::removeProbeDirectory(root);
    } catch (...) {
        openbus::probe::removeProbeDirectory(root);
        throw;
    }
}

} // namespace openbus::map_asset_probe

namespace {

void runMapAudit(const std::filesystem::path& mapDirectory, const std::filesystem::path& omsiRoot) {
    const auto report = openbus::map::validateMapAssets(mapDirectory, omsiRoot);
    std::map<std::string, std::vector<const openbus::map::MapAssetFinding*>> findingsByCategory;
    for (const auto& finding : report.findings) {
        findingsByCategory[finding.category].push_back(&finding);
    }

    std::cout << "map=" << openbus::pathToUtf8(mapDirectory) << '\n'
              << "complete=" << std::boolalpha << report.complete
              << " cancelled=" << report.cancelled << " tiles=" << report.tilesScanned
              << " chronoTiles=" << report.chronoTilesScanned
              << " sources=" << report.sourceFiles.size() << " findings=" << report.findings.size()
              << '\n';
    for (const auto& [category, findings] : findingsByCategory) {
        std::cout << '[' << category << "] count=" << findings.size() << '\n';
        for (std::size_t index = 0; index < std::min<std::size_t>(findings.size(), 3); ++index) {
            const auto& finding = *findings[index];
            std::cout << "  " << openbus::pathToUtf8(finding.source) << " | " << finding.reference
                      << " | " << finding.detail << '\n';
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 4 && std::string_view(argv[1]) == "--audit") {
            runMapAudit(openbus::pathFromUtf8(argv[2]), openbus::pathFromUtf8(argv[3]));
            return 0;
        }
        if (argc != 1) {
            throw std::invalid_argument(
                "usage: OpenBusMapAssetValidationProbe [--audit <map-directory> <omsi-root>]");
        }
        openbus::map_asset_probe::run();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}