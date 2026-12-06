#include "config/ModelConfigLoader.h"
#include "config/SceneryObjectConfigLoader.h"
#include "config/TextureSurfaceConfigLoader.h"
#include "config/VehicleConfigLoader.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "core/Variables.h"
#include "osc/OscConverter.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <system_error>
#include <unordered_set>
#include <vector>

namespace {

enum class Status { Valid, Invalid, Unsupported };

struct Finding {
    Status status = Status::Valid;
    std::string kind;
    std::vector<ConfigurationDiagnostic> diagnostics;
};

struct AuditResult {
    std::filesystem::path path;
    Finding finding;
};

std::string lower(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    return value;
}

std::string trim(std::string value) {
    const auto first = std::find_if_not(value.begin(), value.end(), [](unsigned char ch) {
        return std::isspace(ch) != 0;
    });
    value.erase(value.begin(), first);
    const auto last = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char ch) {
        return std::isspace(ch) != 0;
    }).base();
    value.erase(last, value.end());
    return value;
}

bool hasModelSignature(const std::filesystem::path& path) {
    static const std::unordered_set<std::string> modelKeywords = {
        "absheight", "alphascale", "animparent", "boundingbox", "collision_mesh", "ctc",
        "ctctexture", "fixed", "illumination_interior", "interiorlight", "isshadow",
        "light_enh", "light_enh_2", "lod", "matl", "matl_alpha", "matl_bumpmap",
        "matl_change", "matl_envmap", "matl_envmap_mask", "matl_freetex", "matl_item",
        "matl_lightmap",
        "matl_nightmap", "matl_nozcheck", "matl_nozwrite", "matl_texadress_border",
        "matl_texadress_clamp", "matl_texadress_mirror", "matl_texadress_mirroronce",
        "matl_transmap", "mesh", "mesh_ident", "mouseevent", "newanim", "new_attachment",
        "nocollision", "rendertype", "scripttexture", "shadow", "smoke", "spotlight",
        "tcoordtransx", "tcoordtransy", "tex_detail_factor", "texcoordtransx",
        "texcoordtransy", "texttexture", "texttexture_enh", "usescripttexture",
        "usetexttexture", "vfdmaxmin", "visible"};
    std::ifstream input(path);
    std::string line;
    while (std::getline(input, line)) {
        line = trim(line);
        if (!line.empty() && line.front() == '[') {
            const std::size_t close = line.find(']');
            if (close != std::string::npos &&
                modelKeywords.find(lower(trim(line.substr(1, close - 1)))) != modelKeywords.end()) {
                return true;
            }
        }
    }
    return false;
}

bool hasPassengerCabinSignature(const std::filesystem::path& path) {
    static const std::unordered_set<std::string> passengerCabinKeywords = {
        "drivpos", "entry", "exit", "passpos", "stamper", "ticket_sale",
        "ticket_sale_change_point", "ticket_sale_money_point"};
    std::unordered_set<std::string> foundKeywords;
    std::ifstream input(path);
    std::string line;
    while (std::getline(input, line)) {
        line = trim(line);
        if (line.empty() || line.front() != '[') {
            continue;
        }
        const std::size_t close = line.find(']');
        if (close == std::string::npos) {
            continue;
        }
        const std::string keyword = lower(trim(line.substr(1, close - 1)));
        if (passengerCabinKeywords.find(keyword) != passengerCabinKeywords.end() &&
            foundKeywords.insert(keyword).second &&
            foundKeywords.size() >= 2) {
            return true;
        }
    }
    return false;
}

bool hasTextureSurfaceSignature(const std::filesystem::path& path) {
    static const std::unordered_set<std::string> textureSurfaceKeywords = {
        "moisture", "nightmapmode", "puddles", "surface", "terrainmapping"};
    std::ifstream input(path);
    std::string line;
    while (std::getline(input, line)) {
        line = trim(line);
        if (line.empty() || line.front() != '[') {
            continue;
        }
        const std::size_t close = line.find(']');
        if (close != std::string::npos &&
            textureSurfaceKeywords.find(lower(trim(line.substr(1, close - 1)))) !=
                textureSurfaceKeywords.end()) {
            return true;
        }
    }
    return false;
}

ModelConfigKind modelKindForPath(const std::filesystem::path& path) {
    bool sceneryObjectPath = false;
    bool vehiclePath = false;
    for (const auto& component : path) {
        const std::string name = lower(openbus::pathToUtf8(component));
        if (name == "sceneryobjects" || name == "scenery_objects") {
            sceneryObjectPath = true;
        } else if (name == "vehicles") {
            vehiclePath = true;
        }
    }
    return sceneryObjectPath && !vehiclePath ? ModelConfigKind::SceneryObject
                                              : ModelConfigKind::Bus;
}

std::filesystem::path modelRootFor(const std::filesystem::path& configPath) {
    for (std::filesystem::path directory = configPath.parent_path(); !directory.empty();) {
        if (lower(openbus::pathToUtf8(directory.filename())) == "model") {
            return directory;
        }
        const std::filesystem::path parent = directory.parent_path();
        if (parent == directory) {
            break;
        }
        directory = parent;
    }
    return configPath.parent_path();
}

void appendDiagnostics(Finding& finding, const ConfigurationDiagnostics& diagnostics) {
    finding.diagnostics.insert(finding.diagnostics.end(), diagnostics.entries.begin(),
                               diagnostics.entries.end());
    if (diagnostics.hasErrors()) {
        finding.status = Status::Invalid;
    }
}

Finding validateVehicle(const std::filesystem::path& path, const std::filesystem::path& root) {
    Finding finding;
    finding.kind = "bus";
    const VehicleConfig vehicle = loadVehicleConfig(path, VehicleFileKind::Bus, false);
    appendDiagnostics(finding, vehicle.diagnostics);
    if (vehicle.massTonnes <= 0.0) {
        finding.status = Status::Invalid;
        finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Error, 0, "mass",
                                       "bus configuration has no positive [mass]"});
    }
    if (!vehicle.hasBoundingBox || vehicle.boundingBox[0] <= 0.0 ||
        vehicle.boundingBox[1] <= 0.0 || vehicle.boundingBox[2] <= 0.0) {
        finding.status = Status::Invalid;
        finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Error, 0, "boundingbox",
                                       "bus configuration has no valid [boundingbox]"});
    }
    if (!vehicle.hasCenterOfGravityHeight || vehicle.centerOfGravityHeight <= 0.0) {
        finding.status = Status::Invalid;
        finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Error, 0, "schwerpunkt",
                                       "bus configuration has no positive [schwerpunkt]"});
    }
    if (vehicle.axles.empty()) {
        finding.status = Status::Invalid;
        finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Error, 0, "newachse",
                                       "bus configuration contains no valid [newachse] entries"});
    }

    if (!vehicle.modelPath.empty()) {
        std::filesystem::path modelPath = vehicle.modelPath;
        if (modelPath.is_relative()) {
            const std::filesystem::path busRelative = path.parent_path() / modelPath;
            const std::filesystem::path rootRelative = root / modelPath;
            if (std::filesystem::exists(busRelative)) {
                modelPath = busRelative;
            } else if (std::filesystem::exists(rootRelative)) {
                modelPath = rootRelative;
            } else {
                modelPath = busRelative;
            }
        }
        if (!std::filesystem::exists(modelPath)) {
            finding.status = Status::Invalid;
            finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Error, 0, "model",
                                           "configured model file was not found: " +
                                               openbus::pathToUtf8(modelPath)});
        } else {
            openbus::scripting::Vehicle variables;
            const ModelConfig model = loadModelConfig(modelPath, modelRootFor(modelPath),
                                                       ModelConfigKind::Bus, variables);
            appendDiagnostics(finding, model.diagnostics);
        }
    }
    return finding;
}

Finding validateModel(const std::filesystem::path& path) {
    Finding finding;
    finding.kind = "model-cfg";
    openbus::scripting::Vehicle variables;
    const ModelConfig model =
        loadModelConfig(path, modelRootFor(path), modelKindForPath(path), variables);
    appendDiagnostics(finding, model.diagnostics);
    return finding;
}

Finding validatePassengerCabin(const std::filesystem::path& path) {
    Finding finding;
    finding.kind = "passenger-cabin";
    VehicleConfig configuration;
    configuration.passengerCabinConfigPath = path;
    loadPassengerCabinConfiguration(configuration);
    appendDiagnostics(finding, configuration.passengerCabinDiagnostics);
    return finding;
}

Finding validateTextureSurface(const std::filesystem::path& path) {
    Finding finding;
    finding.kind = "texture-surface-cfg";
    const std::filesystem::path texturePath = path.parent_path() / path.stem();
    const openbus::config::TextureSurfaceConfiguration configuration =
        openbus::config::loadTextureSurfaceConfiguration(texturePath);
    appendDiagnostics(finding, configuration.diagnostics);
    return finding;
}

Finding validateSceneryObject(const std::filesystem::path& path) {
    Finding finding;
    finding.kind = "sco";
    const SceneryObjectConfig configuration = loadSceneryObjectFile(path, false);
    appendDiagnostics(finding, configuration.diagnostics);
    if (configuration.modelPath.empty()) {
        return finding;
    }

    const std::filesystem::path modelPath = resolveSceneryObjectModelConfigPath(configuration);
    if (!std::filesystem::exists(modelPath)) {
        finding.status = Status::Invalid;
        finding.diagnostics.push_back(
            {ConfigurationDiagnostic::Severity::Error, 0, "model",
             "configured scenery model was not found: " + openbus::pathToUtf8(modelPath)});
        return finding;
    }
    if (lower(modelPath.extension().string()) == ".cfg") {
        openbus::scripting::SceneryObject variables;
        const ModelConfig model =
            loadSceneryObjectConfig(modelPath, modelRootFor(modelPath), variables);
        appendDiagnostics(finding, model.diagnostics);
    }
    return finding;
}

Finding validateMap(const std::filesystem::path& path) {
    Finding finding;
    finding.kind = "map";
    finding.status = Status::Unsupported;
    finding.diagnostics.push_back(
        {ConfigurationDiagnostic::Severity::Warning, 0, "global.cfg",
         "full map loading is not performed by this config audit; use map-asset validation and "
         "HTTP runtime checks for " +
             openbus::pathToUtf8(path)});
    return finding;
}

Finding validateOsc(const std::filesystem::path& path) {
    Finding finding;
    finding.kind = "osc";
    OscProgram program;
    std::string error;
    if (!compileOscToBytecode(path, program, error)) {
        const std::string message = error.empty() ? "OSC compilation failed" : error;
        const bool unsupported = lower(message).find("unsupported") != std::string::npos;
        finding.status = unsupported ? Status::Unsupported : Status::Invalid;
        std::size_t line = 0;
        const std::string marker = " at line ";
        const std::size_t markerAt = message.rfind(marker);
        if (markerAt != std::string::npos) {
            try {
                line = static_cast<std::size_t>(std::stoul(message.substr(markerAt + marker.size())));
            } catch (...) {
                line = 0;
            }
        }
        finding.diagnostics.push_back({unsupported ? ConfigurationDiagnostic::Severity::Warning
                                                    : ConfigurationDiagnostic::Severity::Error,
                                       line, "osc", message});
    }
    return finding;
}

Finding validate(const std::filesystem::path& path, const std::filesystem::path& root) {
    const std::string extension = lower(openbus::pathToUtf8(path.extension()));
    if (extension == ".bus") {
        return validateVehicle(path, root);
    }
    if (extension == ".sco") {
        return validateSceneryObject(path);
    }
    if (extension == ".osc") {
        return validateOsc(path);
    }
    if (extension == ".cfg") {
        std::ifstream input(path);
        if (!input) {
            Finding finding;
            finding.status = Status::Invalid;
            finding.kind = "cfg";
            finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Error, 0, "file",
                                           "unable to open CFG file"});
            return finding;
        }
        if (hasPassengerCabinSignature(path)) {
            return validatePassengerCabin(path);
        }
        if (hasModelSignature(path)) {
            return validateModel(path);
        }
        if (hasTextureSurfaceSignature(path)) {
            return validateTextureSurface(path);
        }
        Finding finding;
        finding.status = Status::Unsupported;
        finding.kind = "cfg-unrecognized";
        finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Warning, 0, "cfg",
                                       "CFG family not recognized; file was not parsed"});
        return finding;
    }
    return {};
}

const char* statusName(Status status) {
    switch (status) {
    case Status::Valid:
        return "VALID";
    case Status::Invalid:
        return "INVALID";
    case Status::Unsupported:
        return "UNSUPPORTED";
    }
    return "UNKNOWN";
}

bool excludedDirectory(const std::filesystem::path& path) {
    static const std::unordered_set<std::string> excluded = {
        ".git", ".venv", "venv", "env", "build", "build-benchmark", "build-ode",
        "cmakefiles", "node_modules", "third_party", "screenshots",
        "render-benchmark-results"};
        const std::string name = lower(openbus::pathToUtf8(path.filename()));
        return excluded.find(name) != excluded.end() || name.rfind("build-", 0) == 0 ||
            name.rfind("build_", 0) == 0;
}

void printFinding(const std::filesystem::path& path, const Finding& finding) {
    std::string output(statusName(finding.status));
    output += "\t" + finding.kind + "\t" + openbus::pathToUtf8(path) + '\n';
    for (const ConfigurationDiagnostic& diagnostic : finding.diagnostics) {
        output += "  ";
        output += diagnostic.severity == ConfigurationDiagnostic::Severity::Error ? "error"
                                                                                   : "warning";
        if (diagnostic.line != 0) {
            output += " line " + std::to_string(diagnostic.line);
        }
        output += " [" + diagnostic.keyword + "]: " + diagnostic.message + '\n';
    }
    std::cout << output;
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: OpenBusConfigAudit <OMSI-root-or-directory-or-file>\n";
        return 2;
    }

    const std::filesystem::path root = std::filesystem::absolute(argv[1]);
    std::error_code error;
    if (std::filesystem::is_regular_file(root, error) && !error) {
        std::size_t files = 0;
        std::size_t maps = 0;
        std::size_t invalid = 0;
        std::size_t unsupported = 0;
        Finding finding;
        if (lower(openbus::pathToUtf8(root.filename())) == "global.cfg") {
            finding = validateMap(root.parent_path());
            ++maps;
        } else {
            const std::string extension = lower(openbus::pathToUtf8(root.extension()));
            if (extension != ".bus" && extension != ".cfg" && extension != ".osc" &&
                extension != ".sco") {
                std::cerr << "Unsupported file type: " << openbus::pathToUtf8(root) << '\n';
                return 2;
            }
            finding = validate(root, root.parent_path());
            ++files;
        }
        Logger::Flush();
        printFinding(root, finding);
        invalid += finding.status == Status::Invalid ? 1U : 0U;
        unsupported += finding.status == Status::Unsupported ? 1U : 0U;
        std::cout << "\nScanned " << files << " file(s) and " << maps << " map(s): " << invalid
                  << " invalid, " << unsupported << " unsupported/unrecognized.\n";
        return invalid == 0 ? 0 : 1;
    }

    error.clear();
    if (!std::filesystem::is_directory(root, error) || error) {
        std::cerr << "Not a readable directory or file: " << openbus::pathToUtf8(root) << '\n';
        return 2;
    }

    std::size_t files = 0;
    std::size_t maps = 0;
    std::size_t invalid = 0;
    std::size_t unsupported = 0;
    std::vector<AuditResult> results;
    std::filesystem::recursive_directory_iterator iterator(
        root, std::filesystem::directory_options::skip_permission_denied, error);
    const std::filesystem::recursive_directory_iterator end;
    for (; iterator != end; iterator.increment(error)) {
        if (error) {
            std::cerr << "Warning: " << error.message() << '\n';
            error.clear();
            continue;
        }
        if (iterator->is_directory(error)) {
            if (excludedDirectory(iterator->path())) {
                iterator.disable_recursion_pending();
            }
            continue;
        }
        if (error) {
            error.clear();
            continue;
        }
        if (lower(openbus::pathToUtf8(iterator->path().filename())) == "global.cfg") {
            ++maps;
            try {
                const Finding finding = validateMap(iterator->path());
                results.push_back({iterator->path().parent_path(), finding});
                invalid += finding.status == Status::Invalid ? 1U : 0U;
                unsupported += finding.status == Status::Unsupported ? 1U : 0U;
            } catch (const std::exception& exception) {
                Finding finding;
                finding.status = Status::Invalid;
                finding.kind = "map";
                finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Error, 0,
                                               "global.cfg", exception.what()});
                results.push_back({iterator->path().parent_path(), std::move(finding)});
                ++invalid;
            }
        }
        const std::string extension = lower(openbus::pathToUtf8(iterator->path().extension()));
        if (extension == ".cfg" &&
            lower(openbus::pathToUtf8(iterator->path().filename())) == "global.cfg") {
            continue;
        }
        if (extension != ".bus" && extension != ".cfg" && extension != ".osc" &&
            extension != ".sco") {
            continue;
        }
        ++files;
        try {
            const Finding finding = validate(iterator->path(), root);
            results.push_back({iterator->path(), finding});
            invalid += finding.status == Status::Invalid ? 1U : 0U;
            unsupported += finding.status == Status::Unsupported ? 1U : 0U;
        } catch (const std::exception& exception) {
            Finding finding;
            finding.status = Status::Invalid;
            finding.kind = extension.substr(1);
            finding.diagnostics.push_back({ConfigurationDiagnostic::Severity::Error, 0, "file",
                                           exception.what()});
            results.push_back({iterator->path(), std::move(finding)});
            ++invalid;
        }
    }

    Logger::Flush();
    for (const AuditResult& result : results) {
        printFinding(result.path, result.finding);
    }

    std::cout << "\nScanned " << files << " file(s) and " << maps << " map(s): " << invalid
              << " invalid, " << unsupported << " unsupported/unrecognized.\n";
    return invalid == 0 ? 0 : 1;
}
