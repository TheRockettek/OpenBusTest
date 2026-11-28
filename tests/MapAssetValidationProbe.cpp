#include "MapAssetValidationProbeSupport.h"

namespace openbus::map_asset_probe {

void run() {
    const auto root = openbus::probe::makeProbeDirectory("openbus-map-asset-validation", false);
    try {
        const auto report = verifyBase(root);
        verifyScenarios(root, report);
        openbus::probe::removeProbeDirectory(root);
    } catch (...) {
        openbus::probe::removeProbeDirectory(root);
        throw;
    }
}

} // namespace openbus::map_asset_probe

int main() {
    try {
        openbus::map_asset_probe::run();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}