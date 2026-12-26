#include "map/validation/MapAssetValidationInternal.h"

#include "core/AssetPath.h"

#include <exception>
#include <string>
#include <unordered_set>
#include <vector>

namespace openbus::map::detail {

void checkScripts(MapAssetValidationReport& report, const VehicleConfig& configuration) {
    for (const auto& script : configuration.scripts) {
        if (script.empty()) {
            continue;
        }
        try {
            const auto path = assets::resolveReferencedPath(configuration.sourcePath, script, true);
            if (checkResolvedRegularFile(report, "script", configuration.sourcePath, script, path,
                                         "Referenced script was not found")) {
                recordSourceFile(report, path);
            }
        } catch (const std::filesystem::filesystem_error& error) {
            report.findings.push_back({"script", configuration.sourcePath, script,
                                       "Could not resolve script: " + std::string(error.what())});
        }
    }
}

void appendScriptOwnerErrors(MapAssetValidationReport& report, const std::string& category,
                             const std::filesystem::path& source,
                             const ConfigurationDiagnostics& diagnostics,
                             const VehicleConfig& configuration) {
    struct ScriptList {
        const char* keyword;
        const char* category;
        const std::vector<std::string>& references;
    };
    const ScriptList lists[] = {
        {"varnamelist", "variable list", configuration.variableLists},
        {"stringvarnamelist", "string variable list", configuration.stringVariableLists},
        {"constfile", "constant file", configuration.constantFiles},
    };
    std::unordered_set<std::string> unavailable;
    for (const auto& list : lists) {
        for (const auto& reference : list.references) {
            const std::string key = std::string(list.keyword) + "\n" + reference;
            if (unavailable.contains(key)) {
                continue;
            }
            try {
                const auto strictPath =
                    assets::resolveReferencedPath(configuration.sourcePath, reference, true);
                if (!checkResolvedRegularFile(report, list.category, source, reference, strictPath,
                                              "Referenced file was not found")) {
                    unavailable.insert(key);
                } else {
                    recordSourceFile(report, strictPath);
                }
            } catch (const std::filesystem::filesystem_error& error) {
                if (unavailable.insert(key).second) {
                    report.findings.push_back(
                        {list.category, source, reference,
                         "Could not inspect referenced file: " + std::string(error.what())});
                }
            }
        }
    }
    for (const auto& diagnostic : diagnostics.entries) {
        if (diagnostic.severity != ConfigurationDiagnostic::Severity::Error) {
            continue;
        }
        bool handled = false;
        if (!diagnostic.referencedPath.empty()) {
            for (const auto& list : lists) {
                if (diagnostic.keyword != list.keyword) {
                    continue;
                }
                if (!unavailable.contains(diagnostic.keyword + "\n" + diagnostic.referencedPath)) {
                    report.findings.push_back(
                        {list.category, source, diagnostic.referencedPath, diagnostic.message});
                }
                handled = true;
                break;
            }
        }
        if (!handled) {
            appendDiagnostic(report, category, source, diagnostic);
        }
    }
}

} // namespace openbus::map::detail
