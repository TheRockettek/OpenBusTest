#include "map/validation/MapAssetValidationInternal.h"

#include "core/PerfTrace.h"
#include "core/Utf8Path.h"

#include <algorithm>

namespace openbus::map::detail {

void appendDiagnostic(MapAssetValidationReport& report, const std::string& category,
                      const std::filesystem::path& source,
                      const ConfigurationDiagnostic& diagnostic) {
    const auto location =
        diagnostic.line == 0 ? std::string{} : " (line " + std::to_string(diagnostic.line) + ")";
    const auto prefix =
        diagnostic.severity == ConfigurationDiagnostic::Severity::Warning ? "Parser warning: " : "";
    report.findings.push_back(
        {category, source, diagnostic.keyword, prefix + diagnostic.message + location});
}

bool checkResolvedRegularFile(MapAssetValidationReport& report, const std::string& category,
                              const std::filesystem::path& source, const std::string& reference,
                              const std::filesystem::path& resolvedPath,
                              const std::string& missingDetail) {
    openbus::rendering::TraceScope trace("filesystem",
                                         "MapAssetValidation.checkResolvedRegularFile");
    std::error_code statusError;
    const bool exists = std::filesystem::exists(resolvedPath, statusError);
    if (statusError) {
        report.findings.push_back({category, source, reference,
                                   "Could not inspect referenced path: " + statusError.message()});
        return false;
    }
    if (!exists) {
        report.findings.push_back({category, source, reference, missingDetail});
        return false;
    }
    const bool regularFile = std::filesystem::is_regular_file(resolvedPath, statusError);
    if (statusError) {
        report.findings.push_back({category, source, reference,
                                   "Could not inspect referenced path: " + statusError.message()});
        return false;
    }
    if (!regularFile) {
        report.findings.push_back(
            {category, source, reference,
             "Referenced path exists but is not a regular file: " + pathToUtf8(resolvedPath)});
        return false;
    }
    return true;
}

void appendUnsupportedKeywordWarnings(MapAssetValidationReport& report,
                                      const std::filesystem::path& source,
                                      const ConfigurationDiagnostics& diagnostics,
                                      const std::string& warningMessage,
                                      const std::string& configType) {
    for (const auto& diagnostic : diagnostics.entries) {
        if (diagnostic.severity != ConfigurationDiagnostic::Severity::Warning ||
            diagnostic.message != warningMessage) {
            continue;
        }
        report.findings.push_back({"unsupported section",
                                   source,
                                   diagnostic.keyword,
                                   "OpenBus does not implement this " + configType +
                                       " keyword (line " + std::to_string(diagnostic.line) + ")",
                                   {},
                                   true});
    }
}

void appendErrors(MapAssetValidationReport& report, const std::string& category,
                  const std::filesystem::path& source, const ConfigurationDiagnostics& diagnostics,
                  bool includeWarnings, std::string_view skippedWarning) {
    for (const auto& diagnostic : diagnostics.entries) {
        if (diagnostic.severity == ConfigurationDiagnostic::Severity::Warning &&
            !skippedWarning.empty() && diagnostic.message == skippedWarning) {
            continue;
        }
        if (includeWarnings || diagnostic.severity == ConfigurationDiagnostic::Severity::Error) {
            appendDiagnostic(report, category, source, diagnostic);
        }
    }
}

ConfigurationDiagnostics excludingDiagnostics(const ConfigurationDiagnostics& diagnostics,
                                              const ConfigurationDiagnostics& excluded) {
    ConfigurationDiagnostics result = diagnostics;
    for (const auto& excludedDiagnostic : excluded.entries) {
        const auto match =
            std::find_if(result.entries.begin(), result.entries.end(),
                         [&](const ConfigurationDiagnostic& diagnostic) {
                             return diagnostic.severity == excludedDiagnostic.severity &&
                                    diagnostic.line == excludedDiagnostic.line &&
                                    diagnostic.keyword == excludedDiagnostic.keyword &&
                                    diagnostic.message == excludedDiagnostic.message &&
                                    diagnostic.referencedPath == excludedDiagnostic.referencedPath;
                         });
        if (match != result.entries.end()) {
            result.entries.erase(match);
        }
    }
    return result;
}

void checkReferencedConfig(MapAssetValidationReport& report, const std::string& category,
                           const std::filesystem::path& source,
                           const std::filesystem::path& configPath,
                           const ConfigurationDiagnostics& diagnostics,
                           const std::string& openDiagnosticKeyword) {
    if (configPath.empty()) {
        return;
    }

    const auto findingsBeforeReferenceCheck = report.findings.size();
    checkReference(report, category, source, pathToUtf8(configPath), {configPath.root_path()});
    const bool referenceFindingReported = report.findings.size() != findingsBeforeReferenceCheck;
    for (const auto& diagnostic : diagnostics.entries) {
        if (diagnostic.severity != ConfigurationDiagnostic::Severity::Error) {
            continue;
        }
        if (referenceFindingReported && diagnostic.keyword == openDiagnosticKeyword &&
            diagnostic.message.rfind("unable to open ", 0) == 0) {
            continue;
        }
        appendDiagnostic(report, category, configPath, diagnostic);
    }
}

void appendUnsupportedSections(MapAssetValidationReport& report,
                               const std::filesystem::path& source,
                               const std::vector<MapOpaqueSection>& sections,
                               const std::string& sectionType) {
    for (const auto& section : sections) {
        const auto findingSource = section.sourcePath.empty() ? source : section.sourcePath;
        report.findings.push_back({"unsupported section",
                                   findingSource,
                                   section.keyword,
                                   "OpenBus does not implement this " + sectionType +
                                       " section (line " + std::to_string(section.sectionLine) +
                                       ")",
                                   {},
                                   true});
    }
}

} // namespace openbus::map::detail
