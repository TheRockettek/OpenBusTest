#include "map/validation/MapAssetValidationInternal.h"

#include "config/ConfigurationParser.h"

#include <string>

namespace openbus::map::detail {
namespace {

void appendParserDiagnostics(MapAssetValidationReport& report, const std::filesystem::path& path,
                             const ::ConfigurationDiagnostics& diagnostics) {
    for (const auto& diagnostic : diagnostics.entries) {
        const std::string prefix =
            diagnostic.severity == ::ConfigurationDiagnostic::Severity::Warning ? "Parser warning: "
                                                                                : "";
        const std::string location =
            diagnostic.line == 0 ? "" : " (line " + std::to_string(diagnostic.line) + ")";
        report.findings.push_back(
            {"map description", path, diagnostic.keyword, prefix + diagnostic.message + location});
    }
}

void checkNameSection(MapAssetValidationReport& report, config::Reader& reader,
                      const std::filesystem::path& path, const config::Line& section) {
    ::ConfigurationDiagnostics diagnostics;
    config::Line value;
    if (!reader.readPayload(value, diagnostics, section.keyword())) {
        appendParserDiagnostics(report, path, diagnostics);
    } else if (config::trim(value.text).empty()) {
        report.findings.push_back(
            {"map description", path, section.keyword(),
             "Display name is empty (line " + std::to_string(value.number) + ")"});
    }
}

void checkDescriptionSection(MapAssetValidationReport& report, config::Reader& reader,
                             const std::filesystem::path& path, const config::Line& section) {
    bool hasEnd = false;
    config::Line line;
    while (reader.nextIncludingBlank(line)) {
        if (line.isKeyword()) {
            if (config::lower(line.keyword()) == "end") {
                hasEnd = true;
            } else {
                reader.pushBack(std::move(line));
            }
            break;
        }
    }
    if (!hasEnd) {
        report.findings.push_back(
            {"map description", path, section.keyword(),
             "Description section is missing [end] (line " + std::to_string(section.number) + ")"});
    }
}

} // namespace

void checkMapDescriptionFile(MapAssetValidationReport& report, const std::filesystem::path& path) {
    config::Reader reader(path);
    if (!reader.isOpen()) {
        const std::string detail = reader.errorMessage().empty()
                                       ? "Could not open map description file"
                                       : reader.errorMessage();
        report.findings.push_back({"map description", path, {}, detail});
        return;
    }

    bool hasDisplayName = false;
    bool hasDescription = false;
    config::Line section;
    while (reader.next(section)) {
        if (!section.isKeyword()) {
            report.findings.push_back({"map description",
                                       path,
                                       {},
                                       "Unexpected value outside a display section (line " +
                                           std::to_string(section.number) + ")"});
            continue;
        }

        const std::string keyword = config::lower(section.keyword());
        if (keyword == "end") {
            continue;
        }
        if (keyword == "name" || keyword == "friendlyname") {
            hasDisplayName = true;
            config::logConfigurationTagStatus(
                "Map description", path, section.number, section.keyword(),
                config::ConfigurationTagStatus::Active,
                "display-name payload is inventoried for dependency auditing");
            checkNameSection(report, reader, path, section);
        } else if (keyword == "description") {
            hasDescription = true;
            config::logConfigurationTagStatus(
                "Map description", path, section.number, section.keyword(),
                config::ConfigurationTagStatus::Active,
                "description payload is inventoried for dependency auditing");
            checkDescriptionSection(report, reader, path, section);
        } else {
            config::logConfigurationTagStatus("Map description", path, section.number,
                                              section.keyword(),
                                              config::ConfigurationTagStatus::Ignored,
                                              "map description section is not interpreted");
            report.findings.push_back({"unsupported section",
                                       path,
                                       section.keyword(),
                                       "Map description section is not interpreted (line " +
                                           std::to_string(section.number) + ")",
                                       {},
                                       true});
            reader.skipSectionPayload();
        }
    }

    if (!hasDisplayName || !hasDescription) {
        report.findings.push_back(
            {"unsupported map description",
             path,
             {},
             "File does not contain both a recognized display-name and description section",
             {},
             true});
    } else {
        report.findings.push_back(
            {"unsupported map description",
             path,
             {},
             "Localized display selection and runtime effects have not been verified",
             {},
             true});
    }
}

} // namespace openbus::map::detail
