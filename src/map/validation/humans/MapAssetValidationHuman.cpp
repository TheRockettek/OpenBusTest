#include "map/validation/MapAssetValidationInternal.h"

#include "config/HumanConfigLoader.h"
#include "core/AssetPath.h"

#include <exception>
#include <string>
#include <unordered_set>

namespace openbus::map::detail {

void checkHuman(MapAssetValidationReport& report, const std::filesystem::path& source,
                const std::string& reference, const std::filesystem::path& omsiRoot,
                std::unordered_set<std::string>& checkedHumans, const std::string& category,
                const std::function<void()>& checkCancellation) {
    if (checkCancellation) {
        checkCancellation();
    }
    const auto path = findAsset({omsiRoot}, reference, false, false, &report);
    if (path.empty()) {
        checkReference(report, category, source, reference, {omsiRoot});
        return;
    }
    if (!checkedHumans.insert(cacheKey(path)).second) {
        return;
    }
    try {
        if (checkCancellation) {
            checkCancellation();
        }
        const auto human = config::loadHumanConfig(path);
        appendErrors(report, category, path, human.diagnostics);
        appendUnsupportedKeywordWarnings(report, path, human.diagnostics, "unknown human keyword",
                                         "human config");
        if (human.modelConfigPath.empty()) {
            return;
        }
        const auto modelPath = assets::resolveReferencedPath(path, human.modelConfigPath);
        if (!checkResolvedRegularFile(report, "model", path, human.modelConfigPath, modelPath,
                                      "Referenced model configuration was not found")) {
            return;
        }
        recordSourceFile(report, modelPath);
        checkModel(report, modelPath, modelPath.parent_path(), ModelConfigKind::SceneryObject,
                   modelPath.parent_path(), omsiRoot, true, {}, nullptr, nullptr, nullptr,
                   checkCancellation);
    } catch (const std::exception& error) {
        report.findings.push_back({category, path, {}, error.what()});
    }
}

} // namespace openbus::map::detail
