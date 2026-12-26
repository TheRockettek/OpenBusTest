#include "map/validation/MapAssetValidationInternal.h"

#include "config/ConfigurationParser.h"

#include <algorithm>
#include <cctype>
#include <string>
#include <system_error>

namespace openbus::map::detail {
namespace {

bool hasOcuDatePrefix(const std::string& value) {
    return value.size() >= 8 &&
           std::all_of(value.begin(), value.begin() + 8,
                       [](unsigned char character) { return std::isdigit(character) != 0; });
}

void appendParserDiagnostics(MapAssetValidationReport& report, const std::filesystem::path& path,
                             const ::ConfigurationDiagnostics& diagnostics) {
    for (const auto& diagnostic : diagnostics.entries) {
        const std::string prefix =
            diagnostic.severity == ::ConfigurationDiagnostic::Severity::Warning ? "Parser warning: "
                                                                                : "";
        const std::string location =
            diagnostic.line == 0 ? "" : " (line " + std::to_string(diagnostic.line) + ")";
        report.findings.push_back(
            {"car-use config", path, diagnostic.keyword, prefix + diagnostic.message + location});
    }
}

void validateOcuFile(MapAssetValidationReport& report, const std::filesystem::path& path) {
    config::Reader reader(path);
    if (!reader.isOpen()) {
        report.findings.push_back({"car-use config", path, {}, "Could not open OCU car-use file"});
        return;
    }

    bool hasLine = false;
    config::Line section;
    while (reader.next(section)) {
        if (!section.isKeyword()) {
            report.findings.push_back({"car-use config",
                                       path,
                                       {},
                                       "Unexpected value outside a recognized OCU section (line " +
                                           std::to_string(section.number) + ")"});
            continue;
        }

        const std::string keyword = config::lower(section.keyword());
        if (keyword == "end") {
            continue;
        }
        if (keyword == "valid") {
            config::logConfigurationTagStatus(
                "Chrono car-use", path, section.number, section.keyword(),
                config::ConfigurationTagStatus::Active,
                "date fields are checked for the native eight-digit prefix");
            ::ConfigurationDiagnostics diagnostics;
            config::Line start;
            config::Line end;
            if (!reader.readPayload(start, diagnostics, section.keyword()) ||
                !reader.readPayload(end, diagnostics, section.keyword())) {
                appendParserDiagnostics(report, path, diagnostics);
                continue;
            }
            if (!hasOcuDatePrefix(start.text)) {
                report.findings.push_back({"car-use config", path, section.keyword(),
                                           "Start date must begin with eight digits (line " +
                                               std::to_string(start.number) + ")"});
            }
            if (!hasOcuDatePrefix(end.text)) {
                report.findings.push_back({"car-use config", path, section.keyword(),
                                           "End date must begin with eight digits (line " +
                                               std::to_string(end.number) + ")"});
            }
            continue;
        }
        if (keyword == "line") {
            hasLine = true;
            config::logConfigurationTagStatus(
                "Chrono car-use", path, section.number, section.keyword(),
                config::ConfigurationTagStatus::Active,
                "line values are inventoried but not resolved to a runtime context");
            ::ConfigurationDiagnostics diagnostics;
            config::Line line;
            if (!reader.readPayload(line, diagnostics, section.keyword())) {
                appendParserDiagnostics(report, path, diagnostics);
            }
            continue;
        }

        config::logConfigurationTagStatus("Chrono car-use", path, section.number, section.keyword(),
                                          config::ConfigurationTagStatus::Ignored,
                                          "OCU payload semantics are not implemented");
        report.findings.push_back(
            {"unsupported section",
             path,
             section.keyword(),
             "OCU section payload is not interpreted (line " + std::to_string(section.number) + ")",
             {},
             true});
        reader.skipSectionPayload();
    }

    if (!hasLine) {
        report.findings.push_back(
            {"car-use config", path, "line",
             "OCU file has no [line] value; native notes say the record is ignored"});
    }
    report.findings.push_back({"unsupported car-use behavior",
                               path,
                               {},
                               "Runtime date gating and tour/vehicle selection are not implemented",
                               {},
                               true});
}

} // namespace

void checkMapCarUseFiles(MapAssetValidationReport& report, const std::filesystem::path& mapRoot) {
    const auto carUseDirectory = mapRoot / "car_use";
    std::error_code statusError;
    const bool exists = std::filesystem::exists(carUseDirectory, statusError);
    if (statusError) {
        report.findings.push_back(
            {"map inventory",
             carUseDirectory,
             {},
             "Could not inspect car-use directory: " + statusError.message()});
        return;
    }
    if (!exists) {
        return;
    }

    const bool isDirectory = std::filesystem::is_directory(carUseDirectory, statusError);
    if (statusError || !isDirectory) {
        report.findings.push_back(
            {"map inventory",
             carUseDirectory,
             {},
             statusError ? "Could not inspect car-use directory: " + statusError.message()
                         : "Car-use path is not a directory"});
        return;
    }

    try {
        for (const auto& entry : std::filesystem::directory_iterator(carUseDirectory)) {
            if (chronoFilenameKey(entry.path().extension()) != ".ocu") {
                continue;
            }
            std::error_code entryError;
            const bool regularFile = entry.is_regular_file(entryError);
            if (entryError) {
                report.findings.push_back(
                    {"car-use config",
                     entry.path(),
                     {},
                     "Could not inspect OCU car-use file: " + entryError.message()});
            } else if (!regularFile) {
                report.findings.push_back(
                    {"car-use config", entry.path(), {}, "OCU car-use path is not a regular file"});
            } else {
                recordSourceFile(report, entry.path());
                validateOcuFile(report, entry.path());
            }
        }
    } catch (const std::filesystem::filesystem_error& error) {
        report.findings.push_back(
            {"map inventory",
             carUseDirectory,
             {},
             "Could not enumerate car-use files: " + std::string(error.what())});
    }
}

} // namespace openbus::map::detail
