#include "config/ModelConfigLoader.h"

#include "core/AssetPath.h"
#include "core/Utf8Path.h"
#include "config/ConfigurationParser.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "config/ScriptTextureLimits.h"
#include "core/Variables.h"

#ifdef OPENBUS_VEHICLE_MESH_LOOKUP_PROBE
#include "config/VehicleMeshLookupProbe.h"
#endif

#include <algorithm>
#include <array>
#include <filesystem>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

using openbus::config::Line;
using openbus::config::lower;
using openbus::config::parseDouble;
using openbus::config::parseInt;
using openbus::config::Reader;
using openbus::config::trim;

#ifdef OPENBUS_VEHICLE_MESH_LOOKUP_PROBE
thread_local bool observingVehicleMesh = false;

struct VehicleMeshProbeScope {
    bool active;
    explicit VehicleMeshProbeScope(ModelConfigKind kind)
        : active(kind != ModelConfigKind::SceneryObject) {
        if (active) {
            openbus::app::vehicle::vehicleMeshLookupBegin();
            observingVehicleMesh = true;
        }
    }
    ~VehicleMeshProbeScope() {
        if (active) {
            observingVehicleMesh = false;
        }
    }
};

bool observedBundleExists(const std::filesystem::path& requested,
                          const std::filesystem::path& resolved) {
    const bool exists = std::filesystem::exists(resolved);
    if (observingVehicleMesh) {
        openbus::app::vehicle::vehicleMeshLookupObserved(
            openbus::app::vehicle::VehicleMeshLookupKind::BundleExists, requested, resolved,
            exists);
    }
    return exists;
}
#endif

std::string kindName(ModelConfigKind kind) {
    switch (kind) {
    case ModelConfigKind::Vehicle:
        return "Vehicle";
    case ModelConfigKind::Bus:
        return "Bus";
    case ModelConfigKind::SceneryObject:
        return "SceneryObject";
    }
    return "Model";
}

bool isKnownKeyword(const std::string& keyword) {
    // Keep this list synchronized with the dispatch table below so unsupported
    // records produce diagnostics instead of being silently ignored.
    static const std::unordered_set<std::string> keywords = {"absheight",
                                                             "alphascale",
                                                             "animparent",
                                                             "boundingbox",
                                                             "collision_mesh",
                                                             "ctc",
                                                             "ctctexture",
                                                             "detail_factor",
                                                             "fixed",
                                                             "friendlyname",
                                                             "groups",
                                                             "helparrow",
                                                             "illumination_interior",
                                                             "interiorlight",
                                                             "isshadow",
                                                             "lightmapmapping",
                                                             "light_enh",
                                                             "light_enh_2",
                                                             "lod",
                                                             "matl",
                                                             "matl_alpha",
                                                             "matl_allcolor",
                                                             "matl_bumpmap",
                                                             "matl_change",
                                                             "matl_envmap",
                                                             "matl_envmap_mask",
                                                             "matl_freetex",
                                                             "matl_item",
                                                             "matl_lightmap",
                                                             "matl_nightmap",
                                                             "matl_nozread",
                                                             "matl_nozcheck",
                                                             "matl_nozwrite",
                                                             "matl_texadress_border",
                                                             "matl_texadress_clamp",
                                                             "matl_texadress_mirror",
                                                             "matl_texadress_mirroronce",
                                                             "matl_transmap",
                                                             "mesh",
                                                             "mesh_ident",
                                                             "mass",
                                                             "momentofintertia",
                                                             "mouseevent",
                                                             "newanim",
                                                             "new_attachment",
                                                             "nomaplighting",
                                                             "nocollision",
                                                             "onlyeditor",
                                                             "particle_emitter",
                                                             "ps_attachto",
                                                             "crossingproblem",
                                                             "crashmode_pole",
                                                             "collisionmesh",
                                                             "joinable",
                                                             "sound",
                                                             "splinehelper",
                                                             "tree",
                                                             "petrolstation",
                                                             "maplight",
                                                             "passengercabin",
                                                             "carpark_p",
                                                             "entrypoint",
                                                             "busstop",
                                                             "groups]",
                                                             "rendertype",
                                                             "scripttexture",
                                                             "setbone",
                                                             "shadow",
                                                             "smoothskin",
                                                             "smoke",
                                                             "spotlight",
                                                             "tcoordtransx",
                                                             "tcoordtransy",
                                                             "tex_detail_factor",
                                                             "texcoordtransx",
                                                             "texcoordtransy",
                                                             "texttexture",
                                                             "texttexture_enh",
                                                             "terrainmapping",
                                                             "texchanges",
                                                             "newtexchangemaster",
                                                             "entries",
                                                             "usescripttexture",
                                                             "usetexttexture",
                                                             "usrinfo",
                                                             "vfdmaxmin",
                                                             "viewpoint",
                                                             "visible"};
    return keywords.find(keyword) != keywords.end();
}

bool validForKind(const std::string& keyword, ModelConfigKind kind) {
    // Some CFG records are legal only for bus, vehicle, or scenery models.
    if ((keyword == "animparent" || keyword == "mesh_ident") && kind != ModelConfigKind::Bus) {
        return false;
    }
    if ((keyword == "illumination_interior" || keyword == "interiorlight" ||
         keyword == "spotlight") &&
        kind != ModelConfigKind::Bus) {
        return false;
    }
    if (keyword == "new_attachment" && kind != ModelConfigKind::SceneryObject) {
        return false;
    }
    if (keyword == "crashmode_pole" && kind != ModelConfigKind::SceneryObject) {
        return false;
    }
    if ((keyword == "friendlyname" || keyword == "groups" || keyword == "helparrow") &&
        kind != ModelConfigKind::SceneryObject) {
        return false;
    }
    if (keyword == "viewpoint" && kind == ModelConfigKind::SceneryObject) {
        return false;
    }
    if (keyword == "mouseevent" && kind == ModelConfigKind::Vehicle) {
        return false;
    }
    return true;
}

bool isCompatibilityOnlyKeyword(const std::string& keyword) {
    static const std::unordered_set<std::string> compatibilityOnlyKeywords = {"lightmapmapping",
                                                                              "crossingproblem",
                                                                              "onlyeditor",
                                                                              "tree",
                                                                              "matl_nozread",
                                                                              "particle_emitter",
                                                                              "ps_attachto",
                                                                              "sound",
                                                                              "joinable",
                                                                              "collisionmesh",
                                                                              "splinehelper",
                                                                              "matl_allcolor",
                                                                              "nomaplighting",
                                                                              "petrolstation",
                                                                              "maplight",
                                                                              "passengercabin",
                                                                              "carpark_p",
                                                                              "entrypoint",
                                                                              "busstop",
                                                                              "groups]",
                                                                              "mass",
                                                                              "momentofintertia"};
    return compatibilityOnlyKeywords.contains(keyword);
}

const char* ignoredKeywordReason(const std::string& keyword) {
    if (keyword == "usrinfo") {
        return "installation/user metadata is not consumed";
    }
    if (isCompatibilityOnlyKeyword(keyword)) {
        return "recognized configuration record is not applied by the model loader";
    }
    if (keyword == "friendlyname" || keyword == "groups") {
        return "scenery metadata is not consumed by the model loader";
    }
    if (keyword == "smoothskin") {
        return "generic model skeletal skinning is not implemented";
    }
    if (keyword == "smoke") {
        return "smoke rendering is not implemented";
    }
    if (keyword == "vfdmaxmin") {
        return "VFD display-region behavior is not implemented";
    }
    if (keyword == "tex_detail_factor") {
        return "texture-detail rendering is not implemented";
    }
    if (keyword == "terrainmapping") {
        return "terrain-mapping rendering is not implemented";
    }
    if (keyword == "texchanges" || keyword == "newtexchangemaster" || keyword == "entries") {
        return "texture-change replacement is not implemented";
    }
    return nullptr;
}

bool isSeparatorLine(const std::string& text) {
    if (text.empty()) {
        return false;
    }
    const char separator = text.front();
    if (separator != '-' && separator != '=' && separator != '+' && separator != '*') {
        return false;
    }
    return text.find_first_not_of(separator) == std::string::npos;
}

bool readValues(Reader& reader, std::size_t line, const std::string& keyword, std::size_t count,
                std::vector<std::string>& values, ConfigurationDiagnostics& diagnostics) {
    // Read fixed-width records through the shared reader so missing payloads
    // are reported with the keyword and source location.
    if (!reader.readPayloads(count, values, diagnostics, keyword)) {
        return false;
    }
    if (values.size() != count) {
        diagnostics.error(line, keyword, "incomplete record");
        return false;
    }
    return true;
}

bool readDoubleValue(Reader& reader, const std::string& keyword, double& value,
                     ConfigurationDiagnostics& diagnostics) {
    Line valueLine;
    if (!reader.readPayload(valueLine, diagnostics, keyword)) {
        return false;
    }
    if (!parseDouble(valueLine.text, value)) {
        diagnostics.error(valueLine.number, keyword, "expected a numeric value");
        return false;
    }
    return true;
}

bool readIntValue(Reader& reader, const std::string& keyword, int& value,
                  ConfigurationDiagnostics& diagnostics) {
    Line valueLine;
    if (!reader.readPayload(valueLine, diagnostics, keyword)) {
        return false;
    }
    if (!parseInt(valueLine.text, value)) {
        diagnostics.error(valueLine.number, keyword, "expected an integer value");
        return false;
    }
    return true;
}

void declareIfVariable(const std::string& value, Variables& variables) {
    // Configuration records mix numeric constants and script-variable names.
    const std::string normalized = lower(trim(value));
    double numericValue = 0.0;
    if (!normalized.empty() && !parseDouble(normalized, numericValue)) {
        variables.declare(normalized);
    }
}

std::filesystem::path resolveMesh(const std::filesystem::path& modelRoot,
                                  const std::string& meshValue, bool includeO3D = true,
                                  bool includeX = false) {
    // Prefer the named source X mesh for scenery; otherwise use converted OBJ
    // files and fall back to source O3D/X meshes.
    std::string normalized = trim(meshValue);
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    const std::filesystem::path source = normalized;
    const bool preferX = includeX && lower(source.extension().string()) == ".x";
    std::vector<const char*> extensions;
    if (preferX) {
        extensions.push_back(".x");
    }
    extensions.push_back(".obj");
    if (includeO3D) {
        extensions.push_back(".o3d");
    }
    if (includeX && !preferX) {
        extensions.push_back(".x");
    }
    std::vector<std::filesystem::path> roots = {modelRoot};
    if (!modelRoot.parent_path().empty()) {
        roots.push_back(modelRoot.parent_path());
        std::filesystem::path sourceDirectory = modelRoot.filename();
        const std::string directoryName = openbus::pathToUtf8(sourceDirectory);
        if (directoryName.size() > 4 && directoryName.substr(directoryName.size() - 4) == "_obj") {
            sourceDirectory =
                openbus::pathFromUtf8(directoryName.substr(0, directoryName.size() - 4));
            roots.push_back(modelRoot.parent_path() / sourceDirectory);
        }
    }
    for (const char* extension : extensions) {
        std::filesystem::path relative = source;
        relative.replace_extension(extension);
        for (const std::filesystem::path& root : roots) {
            for (const std::filesystem::path& candidate :
                 {root / relative, root / relative.filename()}) {
                const std::filesystem::path resolved =
                    openbus::assets::resolveCaseInsensitivePath(candidate);
#ifdef OPENBUS_VEHICLE_MESH_LOOKUP_PROBE
                const bool regular = std::filesystem::is_regular_file(resolved);
                if (observingVehicleMesh) {
                    openbus::app::vehicle::vehicleMeshLookupObserved(
                        openbus::app::vehicle::VehicleMeshLookupKind::RegularFile, candidate,
                        resolved, regular);
                }
                if (regular) {
#else
                if (std::filesystem::is_regular_file(resolved)) {
#endif
                    return resolved;
                }
            }
        }
    }
    return {};
}

bool parseNewAnimation(Reader& reader, const std::filesystem::path& configPath,
                       const Line& keywordLine, ModelPart& part, Variables& variables,
                       ConfigurationDiagnostics& diagnostics) {
    // [newanim] is a variable-length block terminated by the next keyword or '--'.
    static_cast<void>(keywordLine);
    const auto isAnimationBoundary = [](const Line& line) {
        static const std::unordered_set<std::string> animationFields = {
            "origin_from_mesh", "origin_trans", "origin_rot_x", "origin_rot_y",
            "origin_rot_z",     "delay",        "maxspeed",     "offset",
            "anim_rot",         "anim_trans"};
        return line.isKeyword() || animationFields.contains(lower(line.text)) ||
               line.text.starts_with("--") || isSeparatorLine(line.text) ||
               (!line.text.empty() && (line.text.front() == '#' || line.text.front() == '\''));
    };
    ModelAnimation animation;
    std::vector<ModelAnimation> drivenAnimations;
    Line field;
    while (reader.next(field)) {
        if (field.isKeyword()) {
            reader.pushBack(std::move(field));
            break;
        }
        if (field.text.starts_with("--") || isSeparatorLine(field.text)) {
            break;
        }
        if (!field.text.empty() && (field.text.front() == '#' || field.text.front() == '\'')) {
            break;
        }
        const std::string name = lower(field.text);
        if (name == "origin_from_mesh") {
            animation.originFromMesh = true;
            animation.originOperations.push_back({ModelAnimationOriginType::FromMesh, {}});
            continue;
        }
        if (name == "origin_trans") {
            std::vector<std::string> values;
            if (!readValues(reader, field.number, "origin_trans", 3, values, diagnostics)) {
                return false;
            }
            std::array<double, 3> sourceOrigin = {};
            for (std::size_t index = 0; index < sourceOrigin.size(); ++index) {
                if (!parseDouble(values[index], sourceOrigin[index])) {
                    diagnostics.error(field.number, "origin_trans", "expected numeric coordinates");
                    return false;
                }
            }
            animation.origin = {sourceOrigin[1], -sourceOrigin[0], sourceOrigin[2]};
            animation.hasOrigin = true;
            animation.originOperations.push_back(
                {ModelAnimationOriginType::Translation, animation.origin});
            continue;
        }
        if (name == "origin_rot_x" || name == "origin_rot_y" || name == "origin_rot_z" ||
            name == "delay" || name == "maxspeed" || name == "offset") {
            Line value;
            if (!reader.readPayload(value, diagnostics, name)) {
                return false;
            }
            double ignored = 0.0;
            if (!parseDouble(value.text, ignored)) {
                diagnostics.error(value.number, name, "expected a numeric value");
                return false;
            }
            if (name == "origin_rot_x") {
                animation.originRotation[0] = ignored;
                animation.originOperations.push_back(
                    {ModelAnimationOriginType::RotationX, {ignored, 0.0, 0.0}});
            } else if (name == "origin_rot_y") {
                animation.originRotation[1] = ignored;
                animation.originOperations.push_back(
                    {ModelAnimationOriginType::RotationY, {ignored, 0.0, 0.0}});
            } else if (name == "origin_rot_z") {
                animation.originRotation[2] = ignored;
                animation.originOperations.push_back(
                    {ModelAnimationOriginType::RotationZ, {ignored, 0.0, 0.0}});
            } else if (name == "maxspeed") {
                animation.maxSpeed = ignored;
            } else if (name == "delay") {
                animation.delay = ignored;
            } else if (name == "offset") {
                animation.offset = ignored;
            }
            continue;
        }
        if (name == "anim_rot" || name == "anim_trans") {
            Line variableLine;
            if (!reader.next(variableLine)) {
                diagnostics.warning(field.number, name,
                                    "ignored animation operation without a variable and scale");
                break;
            }
            if (isAnimationBoundary(variableLine)) {
                reader.pushBack(std::move(variableLine));
                diagnostics.warning(field.number, name,
                                    "ignored animation operation without a variable and scale");
                continue;
            }

            Line scaleLine;
            if (!reader.next(scaleLine)) {
                diagnostics.warning(field.number, name,
                                    "ignored animation operation without a numeric scale");
                break;
            }
            if (isAnimationBoundary(scaleLine)) {
                reader.pushBack(std::move(scaleLine));
                diagnostics.warning(field.number, name,
                                    "ignored animation operation without a numeric scale");
                continue;
            }
            const std::string variable = lower(trim(variableLine.text));
            double scale = 0.0;
            if (variable.empty() || !parseDouble(scaleLine.text, scale)) {
                diagnostics.warning(
                    field.number, name,
                    "ignored animation operation with an invalid variable or scale");
                continue;
            }
            ModelAnimation driven;
            driven.type = name;
            driven.variable = variable;
            driven.scale = scale;
            drivenAnimations.push_back(std::move(driven));
            variables.declare(variable);
            continue;
        }
        if (openbus::config::isConfigurationIdentifier(field.text)) {
            if (name == "scheiben") {
                gameLog.Log(LogLevel::Info,
                            "Configuration Unsupported model.cfg animation operation [Scheiben] "
                            "in " +
                                openbus::pathToUtf8(configPath) +
                                " line=" + std::to_string(field.number));
            } else {
                openbus::config::logUnhandledConfigurationTag(
                    "model.cfg animation", configPath, field.number, field.text,
                    "animation operation is not implemented");
            }
            break;
        }
    }
    if (drivenAnimations.empty()) {
        drivenAnimations.push_back({});
    }
    for (const ModelAnimation& driven : drivenAnimations) {
        ModelAnimation parsed = animation;
        if (!driven.type.empty()) {
            parsed.type = driven.type;
            parsed.variable = driven.variable;
            parsed.scale = driven.scale;
        }
        part.animations.push_back(parsed);
        const std::string variable = lower(parsed.variable);
        if (variable.rfind("wheel_rotation_", 0) == 0) {
            part.wheelAnimation.rotationVariable = parsed.variable;
            part.wheelAnimation.rotationScale = parsed.scale;
            if (parsed.hasOrigin) {
                part.wheelAnimation.origin = parsed.origin;
                part.wheelAnimation.hasOrigin = true;
            }
        } else if (variable.rfind("axle_suspension_", 0) == 0) {
            part.wheelAnimation.suspensionVariable = parsed.variable;
            part.wheelAnimation.suspensionScale = parsed.scale;
        } else if (variable.rfind("axle_steering_", 0) == 0) {
            part.wheelAnimation.steeringVariable = parsed.variable;
            part.wheelAnimation.steeringScale = parsed.scale;
        }
    }
    return true;
}

} // namespace

ModelConfig loadModelConfig(const std::filesystem::path& configPath,
                            const std::filesystem::path& modelRoot, ModelConfigKind kind,
                            Variables& variables) {
    openbus::rendering::TraceScope trace("config", "loadModelConfig");
    ModelConfig result;
    openbus::config::Reader reader(configPath);
    if (!reader.isOpen()) {
        result.diagnostics.error(0, "file", "unable to open " + openbus::pathToUtf8(configPath));
        return result;
    }

    std::size_t currentPartIndex = static_cast<std::size_t>(-1);
    std::string currentMaterialKey;
    std::size_t currentMaterialIndex = static_cast<std::size_t>(-1);
    ModelMaterialState* currentItem = nullptr;
    int currentLodIndex = -1;
    std::optional<int> pendingRenderType;
    bool pendingFixed = false;
    // OMSI meshes inherit the previous illumination assignment.  The first
    // mesh receives the first four interior lights when no assignment exists.
    std::array<int, 4> inheritedInteriorLightIndexes = {0, 1, 2, 3};
    std::array<int, 4> pendingInteriorLightIndexes = {-1, -1, -1, -1};
    bool hasPendingInteriorLightIndexes = false;
    std::unordered_set<std::string> meshIdentifiers;
    Line line;
    Line previousLine;
    while (reader.next(line)) {
        const Line precedingLine = previousLine;
        previousLine = line;
        if (!line.isKeyword()) {
            continue;
        }
        const std::string keyword = lower(line.keyword());
        if (kind == ModelConfigKind::SceneryObject &&
            lower(configPath.extension().string()) == ".sco") {
            if (keyword == "description") {
                const std::size_t descriptionLine = line.number;
                bool terminated = false;
                while (reader.nextIncludingBlank(line)) {
                    if (line.isKeyword() && lower(line.keyword()) == "end") {
                        terminated = true;
                        break;
                    }
                }
                previousLine = line;
                if (!terminated) {
                    result.diagnostics.error(descriptionLine, keyword, "missing [end]");
                }
                continue;
            }
            // SCO object directives are parsed and diagnosed by loadSceneryObjectFile.
            static const std::unordered_set<std::string> sceneryObjectDirectives = {
                "complexity",
                "nightmapmode",
                "surface",
                "trafficlight",
                "traffic_lights_group",
                "traffic_light",
                "phase",
                "approachdist",
                "path",
                "use_traffic_light",
                "traffic_light_stop",
                "traffic_light_jump",
                "crashmode_pole",
                "model",
                "script",
                "varnamelist",
                "stringvarnamelist",
                "constfile"};
            if (sceneryObjectDirectives.contains(keyword)) {
                continue;
            }
        }
        if (!isKnownKeyword(keyword)) {
            openbus::config::logUnhandledConfigurationTag("model.cfg", configPath, line.number,
                                                          line.keyword(), "unknown keyword");
            result.diagnostics.warning(line.number, line.keyword(), "unknown keyword");
            continue;
        }
        const char* ignoredReason = ignoredKeywordReason(keyword);
        openbus::config::logConfigurationTagStatus(
            "model.cfg", configPath, line.number, line.keyword(),
            ignoredReason == nullptr ? openbus::config::ConfigurationTagStatus::Active
                                     : openbus::config::ConfigurationTagStatus::Ignored,
            ignoredReason == nullptr ? "model CFG record has runtime handling" : ignoredReason);
        if (keyword == "usrinfo") {
            reader.skipSectionPayload();
            continue;
        }
        if (isCompatibilityOnlyKeyword(keyword)) {
            continue;
        }
        if (!validForKind(keyword, kind)) {
            result.diagnostics.error(line.number, line.keyword(),
                                     "keyword is not valid in a " + kindName(kind) + " model");
        }
        if (keyword == "helparrow") {
            result.helpArrow = true;
            continue;
        }
        if (keyword == "friendlyname" || keyword == "groups") {
            // Scenery metadata is not a model directive. [friendlyname] is a variable-length
            // payload, so leave it to the line-oriented parser to ignore.
            continue;
        }

        const auto part = [&]() -> ModelPart* {
            if (currentPartIndex >= result.parts.size()) {
                return nullptr;
            }
            return &result.parts[currentPartIndex];
        };
        const auto requirePart = [&]() -> ModelPart* {
            ModelPart* current = part();
            if (current == nullptr) {
                result.diagnostics.error(line.number, line.keyword(), "keyword must follow [mesh]");
            }
            return current;
        };
        const auto material = [&]() -> ModelMaterialState* {
            if (currentItem != nullptr) {
                return currentItem;
            }
            ModelPart* current = part();
            if (current == nullptr) {
                return nullptr;
            }
            if (currentMaterialIndex != static_cast<std::size_t>(-1) &&
                currentMaterialIndex < current->materialStatesInOrder.size()) {
                return &current->materialStatesInOrder[currentMaterialIndex];
            }
            if (currentMaterialKey.empty()) {
                return nullptr;
            }
            const auto found = current->materialStates.find(currentMaterialKey);
            return found == current->materialStates.end() ? nullptr : &found->second;
        };
        const auto requireMaterial = [&]() -> ModelMaterialState* {
            ModelMaterialState* current = material();
            if (current != nullptr) {
                return current;
            }
            ModelPart* currentPart = part();
            if (currentPart == nullptr) {
                result.diagnostics.error(line.number, line.keyword(),
                                         "material keyword must follow [mesh]");
                return nullptr;
            }
            // Some OMSI meshes carry their base material in the O3D and omit
            // [matl] in the CFG. Bind modifiers to the first mesh material.
            currentMaterialIndex = currentPart->materialStatesInOrder.size();
            currentMaterialKey = "#implicit#" + std::to_string(currentMaterialIndex);
            ModelMaterialState implicitMaterial;
            implicitMaterial.materialIndex = 0;
            currentPart->materialStatesInOrder.push_back(implicitMaterial);
            currentPart->materialStates.emplace(currentMaterialKey, implicitMaterial);
            result.diagnostics.warning(
                line.number, line.keyword(),
                "no preceding [matl]; applying modifier to material index 0");
            return &currentPart->materialStatesInOrder.back();
        };

        // The parser keeps the current mesh, material, and LOD as context for
        // subsequent records in the configuration stream.
        // LOD records change the default LOD for following meshes and reset the
        // current mesh/material context.
        // [lod]: one threshold; subsequent meshes use the new LOD index.
        if (keyword == "lod") {
            currentItem = nullptr;
            double threshold = 0.0;
            if (!readDoubleValue(reader, "LOD", threshold, result.diagnostics)) {
                continue;
            }
            currentLodIndex = static_cast<int>(result.lodThresholds.size());
            result.lodThresholds.push_back(threshold);
            currentPartIndex = static_cast<std::size_t>(-1);
            currentMaterialKey.clear();
            currentMaterialIndex = static_cast<std::size_t>(-1);
            continue;
        }
        // [mesh]: prefer a converted OBJ, with direct O3D loading as fallback.
        if (keyword == "mesh") {
            currentItem = nullptr;
            Line meshLine;
            const std::size_t diagnosticStart = result.diagnostics.entries.size();
            if (!reader.readPayload(meshLine, result.diagnostics, "mesh")) {
                for (std::size_t index = diagnosticStart; index < result.diagnostics.entries.size();
                     ++index) {
                    result.meshDiagnosticContexts.push_back({index, currentLodIndex});
                }
                continue;
            }
            const std::string meshValue = trim(meshLine.text);
#ifdef OPENBUS_VEHICLE_MESH_LOOKUP_PROBE
            VehicleMeshProbeScope probeScope(kind);
#endif
            std::filesystem::path objPath;
            std::string bundleEntry;
            const std::filesystem::path bundlePath =
                openbus::assets::resolveCaseInsensitivePath(modelRoot / "openbus.obx");
            // OMSI vehicle models may reference native text .x meshes too; the
            // shared XLoader handles those for every model configuration kind.
            const bool allowXMesh = true;
            const bool preferSourceX =
                allowXMesh && lower(std::filesystem::path(meshValue).extension().string()) == ".x";
            const std::filesystem::path resolvedMesh =
                resolveMesh(modelRoot, meshValue, false, preferSourceX);
            if (!resolvedMesh.empty()) {
                objPath = resolvedMesh;
#ifdef OPENBUS_VEHICLE_MESH_LOOKUP_PROBE
            } else if (observedBundleExists(modelRoot / "openbus.obx", bundlePath)) {
#else
            } else if (std::filesystem::exists(bundlePath)) {
#endif
                std::filesystem::path relativeMesh = meshValue;
                relativeMesh.replace_extension(".obj");
                bundleEntry = lower(openbus::pathToUtf8(relativeMesh));
                objPath = bundlePath;
            } else {
                objPath = resolveMesh(modelRoot, meshValue, true, allowXMesh);
            }
            if (objPath.empty()) {
                bundleEntry.clear();
            }
#ifdef OPENBUS_VEHICLE_MESH_LOOKUP_PROBE
            if (probeScope.active) {
                openbus::app::vehicle::vehicleMeshLookupEnd(objPath, bundleEntry);
            }
#endif
            if (objPath.empty()) {
                result.diagnostics.warning(meshLine.number, "mesh",
                                           "mesh was not found: " + meshValue);
            }
            ModelPart newPart;
            // Store both source text and resolved path for diagnostics and export.
            newPart.objPath = objPath;
            newPart.bundleEntry = std::move(bundleEntry);
            newPart.sourceMeshPath = meshValue;
            newPart.lodIndex = currentLodIndex;
            if (pendingRenderType.has_value()) {
                newPart.renderType = *pendingRenderType;
                newPart.hasRenderType = true;
                pendingRenderType.reset();
            }
            newPart.fixed = pendingFixed;
            pendingFixed = false;
            if (hasPendingInteriorLightIndexes) {
                newPart.interiorLightIndexes = pendingInteriorLightIndexes;
                hasPendingInteriorLightIndexes = false;
            } else {
                newPart.interiorLightIndexes = inheritedInteriorLightIndexes;
            }
            result.parts.push_back(std::move(newPart));
            currentPartIndex = result.parts.size() - 1;
            currentMaterialKey.clear();
            currentMaterialIndex = static_cast<std::size_t>(-1);
            continue;
        }
        // [smoothskin] enables bone-weighted deformation for the current mesh.
        if (keyword == "smoothskin") {
            if (ModelPart* current = requirePart()) {
                current->smoothSkin = true;
            }
            continue;
        }
        // OMSI pedestrian models may use negative bone indices.
        if (keyword == "setbone") {
            ModelPart* current = requirePart();
            std::vector<std::string> values;
            if (current != nullptr &&
                readValues(reader, line.number, keyword, 2, values, result.diagnostics)) {
                int boneIndex = -1;
                if (trim(values[0]).empty() || !parseInt(values[1], boneIndex)) {
                    result.diagnostics.error(line.number, keyword,
                                             "expected a bone name and integer bone index");
                } else {
                    current->boneBindings.push_back({trim(values[0]), boneIndex});
                    if (boneIndex > -2 || boneIndex < -14) {
                        openbus::config::logUnhandledConfigurationTag(
                            "model.cfg", configPath, line.number, line.keyword(),
                            "generic model bone bindings are not implemented");
                    }
                }
            }
            continue;
        }
        // [mesh_ident]: identifier used by [animparent] records. OMSI configs
        // may reuse one across mutually exclusive mesh variants.
        if (keyword == "mesh_ident") {
            ModelPart* current = requirePart();
            Line value;
            if (current != nullptr && reader.readPayload(value, result.diagnostics, "mesh_ident")) {
                const std::string identifier = trim(value.text);
                if (identifier.empty()) {
                    result.diagnostics.error(value.number, "mesh_ident",
                                             "identifier cannot be empty");
                } else {
                    meshIdentifiers.insert(identifier);
                    current->meshIdentifier = identifier;
                }
            }
            continue;
        }
        // [animparent]: a [mesh_ident] to inherit transforms from.
        if (keyword == "animparent") {
            ModelPart* current = requirePart();
            Line value;
            if (current != nullptr && reader.readPayload(value, result.diagnostics, "animparent")) {
                current->animationParent = trim(value.text);
                if (current->animationParent.empty()) {
                    result.diagnostics.error(value.number, "animparent",
                                             "parent identifier cannot be empty");
                }
            }
            continue;
        }
        // [viewpoint]: one mask from 0 through 7 selecting exterior/interior views.
        if (keyword == "viewpoint") {
            ModelPart* current = requirePart();
            int viewpoint = 0;
            if (current != nullptr &&
                readIntValue(reader, "viewpoint", viewpoint, result.diagnostics)) {
                if (viewpoint < 0 || viewpoint > 7) {
                    result.diagnostics.error(line.number, "viewpoint",
                                             "value must be between 0 and 7");
                }
                current->viewpoint = viewpoint;
            }
            continue;
        }
        // [rendertype]: one numeric render mode or a named scenery render category.
        if (keyword == "rendertype") {
            if (kind == ModelConfigKind::SceneryObject &&
                lower(configPath.extension().string()) == ".sco") {
                // Inline SCO files use this at object scope; loadSceneryObjectFile
                // retains the value for all of their model parts.
                Line value;
                reader.readPayload(value, result.diagnostics, "rendertype");
                continue;
            }
            Line value;
            if (!reader.readPayload(value, result.diagnostics, "rendertype")) {
                continue;
            }
            int renderType = 2;
            const std::string type = lower(trim(value.text));
            if (kind == ModelConfigKind::SceneryObject && type == "presurface") {
                renderType = -1;
            } else if (type == "surface") {
                // Vehicle-model "surface" retains its legacy numeric mode;
                // scenery uses the named render pass also accepted by SCOs.
                renderType = kind == ModelConfigKind::SceneryObject ? -2 : 2;
            } else if (kind == ModelConfigKind::SceneryObject && type == "on_surface") {
                renderType = -3;
            } else if (!parseInt(type, renderType)) {
                result.diagnostics.error(value.number, "rendertype",
                                         "expected a render type or named render category");
                continue;
            }
            if (ModelPart* current = part()) {
                current->renderType = renderType;
                current->hasRenderType = true;
            } else {
                pendingRenderType = renderType;
            }
            continue;
        }
        // [visible]: script variable followed by the integer value that permits drawing.
        if (keyword == "visible") {
            ModelPart* current = requirePart();
            std::vector<std::string> values;
            if (current != nullptr &&
                readValues(reader, line.number, "visible", 2, values, result.diagnostics)) {
                int value = 0;
                if (!parseInt(values[1], value)) {
                    result.diagnostics.error(line.number, "visible", "expected an integer value");
                } else {
                    // The renderer compares this variable with the target at frame time.
                    current->visibleVariable = lower(trim(values[0]));
                    current->visibleValue = value;
                    variables.declare(current->visibleVariable);
                }
            }
            continue;
        }
        // [illumination_interior]: four integer light-group indexes; -1 disables a slot.
        if (keyword == "illumination_interior") {
            std::vector<std::string> values;
            if (readValues(reader, line.number, keyword, 4, values, result.diagnostics)) {
                // -1 means that an illumination slot is unused; other values
                // identify the corresponding light group.
                std::array<int, 4> indexes = {-1, -1, -1, -1};
                for (std::size_t index = 0; index < values.size(); ++index) {
                    int value = -1;
                    if (!parseInt(values[index], value)) {
                        result.diagnostics.error(line.number, keyword,
                                                 "expected integer light indexes");
                        break;
                    }
                    if (value < -1) {
                        result.diagnostics.error(line.number, keyword,
                                                 "light indexes must be -1 or greater");
                    }
                    indexes[index] = value;
                }
                if (ModelPart* current = part(); current != nullptr) {
                    current->interiorLightIndexes = indexes;
                } else {
                    pendingInteriorLightIndexes = indexes;
                    hasPendingInteriorLightIndexes = true;
                }
                inheritedInteriorLightIndexes = indexes;
            }
            continue;
        }
        // [interiorlight]: controller, intensity, RGB colour, and local x/y/z.
        if (keyword == "interiorlight") {
            std::vector<std::string> values;
            if (readValues(reader, line.number, keyword, 8, values, result.diagnostics)) {
                ModelInteriorLight light;
                light.controller = lower(trim(values[0]));
                declareIfVariable(light.controller, variables);
                bool valid = true;
                std::array<double, 7> parameters = {};
                for (std::size_t index = 1; index < values.size(); ++index) {
                    if (!parseDouble(values[index], parameters[index - 1])) {
                        result.diagnostics.error(line.number, keyword,
                                                 "expected numeric light parameters");
                        valid = false;
                    }
                }
                if (valid) {
                    light.intensity = parameters[0];
                    light.color = {parameters[1], parameters[2], parameters[3]};
                    light.position = {parameters[4], parameters[5], parameters[6]};
                    result.interiorLights.push_back(std::move(light));
                }
            }
            continue;
        }
        // [light_enh]: 12 mandatory fields and an optional trailing alpha-map path;
        // [light_enh_2]: 23 mandatory fields and an optional bitmap.
        if (keyword == "light_enh" || keyword == "light_enh_2") {
            std::vector<std::string> values;
            const std::size_t count = keyword == "light_enh" ? 12 : 23;
            if (readValues(reader, line.number, keyword, count, values, result.diagnostics)) {
                std::string optionalTextureName;
                Line optionalTexture;
                if (reader.next(optionalTexture)) {
                    if (optionalTexture.isKeyword()) {
                        reader.pushBack(std::move(optionalTexture));
                    } else {
                        optionalTextureName = trim(optionalTexture.text);
                    }
                }
                const std::size_t controllerIndex = keyword == "light_enh" ? 7 : 17;
                ModelEnhancedLight light;
                light.enhanced = keyword == "light_enh_2";
                light.textureName = std::move(optionalTextureName);
                light.controller = lower(trim(values[controllerIndex]));
                declareIfVariable(light.controller, variables);
                bool valid = true;
                for (std::size_t index = 0; index < values.size(); ++index) {
                    if (index == controllerIndex) {
                        continue;
                    }
                    double value = 0.0;
                    if (!parseDouble(values[index], value)) {
                        result.diagnostics.error(line.number, keyword,
                                                 "expected numeric light parameters");
                        valid = false;
                    } else {
                        light.parameters.push_back(value);
                    }
                }
                if (valid) {
                    const std::size_t lightIndex = result.enhancedLights.size();
                    if (ModelPart* current = part()) {
                        current->enhancedLightIndexes.push_back(lightIndex);
                        light.meshPartIndex = currentPartIndex;
                    } else {
                        result.diagnostics.warning(
                            line.number, keyword,
                            "enhanced light is not associated with a preceding mesh");
                    }
                    result.enhancedLights.push_back(std::move(light));
                }
            }
            continue;
        }
        if (keyword == "spotlight") {
            std::vector<std::string> values;
            if (readValues(reader, line.number, keyword, 12, values, result.diagnostics)) {
                ModelSpotlight spotlight;
                bool valid = true;
                for (std::size_t index = 0; index < values.size(); ++index) {
                    if (!parseDouble(values[index], spotlight.parameters[index])) {
                        result.diagnostics.error(line.number, keyword,
                                                 "expected numeric spotlight parameters");
                        valid = false;
                    }
                }
                if (valid) {
                    result.spotlights.push_back(std::move(spotlight));
                }
            }
            continue;
        }
        // [smoke]: nineteen position, direction, controller, and appearance fields.
        if (keyword == "smoke") {
            ModelPart* current = requirePart();
            std::vector<std::string> values;
            if (readValues(reader, line.number, keyword, 19, values, result.diagnostics)) {
                if (current != nullptr) {
                    ModelSmoke smoke;
                    for (std::size_t index = 0; index < smoke.fields.size(); ++index) {
                        smoke.fields[index] = std::move(values[index]);
                    }
                    result.smokes.push_back(std::move(smoke));
                }
            }
            continue;
        }
        // [newanim]: a variable-length block containing origin fields and anim_rot/
        // anim_trans pairs of controller variable plus scale.
        if (keyword == "newanim") {
            ModelPart* current = requirePart();
            if (current != nullptr) {
                parseNewAnimation(reader, configPath, line, *current, variables,
                                  result.diagnostics);
            }
            continue;
        }
        // [new_attachment]: optional name followed by local translation/rotation operations.
        if (keyword == "new_attachment") {
            ModelAttachmentPoint attachment;
            bool sawOperation = false;
            Line entry;
            while (reader.next(entry)) {
                if (entry.isKeyword()) {
                    reader.pushBack(std::move(entry));
                    break;
                }
                const std::string operation = lower(trim(entry.text));
                std::size_t valueCount = 0;
                if (operation == "attach_trans") {
                    valueCount = 3;
                    attachment.hasTranslation = true;
                } else if (operation == "attach_rot_x" || operation == "attach_rot_y" ||
                           operation == "attach_rot_z") {
                    valueCount = 1;
                    attachment.hasRotation = true;
                } else {
                    if (attachment.name.empty() && !sawOperation) {
                        const std::string attachmentName = trim(entry.text);
                        if (!openbus::config::isConfigurationIdentifier(attachmentName)) {
                            continue;
                        }
                        attachment.name = attachmentName;
                    } else if (openbus::config::isConfigurationIdentifier(entry.text)) {
                        openbus::config::logUnhandledConfigurationTag(
                            "model.cfg attachment", configPath, entry.number, entry.text,
                            "attachment operation is not implemented");
                    }
                    continue;
                }
                sawOperation = true;
                for (std::size_t index = 0; index < valueCount; ++index) {
                    Line value;
                    if (!reader.readPayload(value, result.diagnostics, keyword)) {
                        break;
                    }
                    double parsed = 0.0;
                    if (!parseDouble(value.text, parsed)) {
                        result.diagnostics.error(value.number, keyword,
                                                 "attachment transform must be numeric");
                        continue;
                    }
                    if (operation == "attach_trans") {
                        attachment.translation[index] = parsed;
                    } else {
                        const std::size_t axis = operation == "attach_rot_x"   ? 0
                                                 : operation == "attach_rot_y" ? 1
                                                                               : 2;
                        attachment.rotationDegrees[axis] = parsed;
                    }
                }
            }
            result.attachmentPoints.push_back(std::move(attachment));
            continue;
        }
        // [mouseevent]: one event identifier; the event behavior is script-defined.
        if (keyword == "mouseevent") {
            ModelPart* current = requirePart();
            if (current != nullptr) {
                Line value;
                if (reader.readPayload(value, result.diagnostics, keyword)) {
                    current->mouseEvent = lower(trim(value.text));
                }
            }
            continue;
        }
        // [matl]: texture name plus material mode; the texture name keys following
        // material modifiers and supplies the part fallback texture.
        if (keyword == "matl") {
            currentItem = nullptr;
            ModelPart* current = requirePart();
            std::vector<std::string> values;
            if (current != nullptr &&
                readValues(reader, line.number, keyword, 2, values, result.diagnostics)) {
                const std::string textureName = trim(values[0]);
                // Material modifiers that follow are associated with this key.
                currentMaterialIndex = current->materialStatesInOrder.size();
                currentMaterialKey = lower(std::filesystem::path(textureName).filename().string()) +
                                     "#" + std::to_string(currentMaterialIndex);
                ModelMaterialState state;
                state.textureName = textureName;
                state.texturePath = textureName;
                if (!parseInt(values[1], state.materialIndex) || state.materialIndex < 0) {
                    result.diagnostics.error(line.number, keyword,
                                             "expected a non-negative material index");
                }
                current->materialStatesInOrder.push_back(state);
                current->materialStates[currentMaterialKey] = std::move(state);
                if (current->textureName.empty()) {
                    current->textureName = textureName;
                }
            }
            continue;
        }
        // [matl_alpha]: one mode, where 0 is opaque and 1/2 select alpha modes.
        if (keyword == "matl_alpha") {
            ModelMaterialState* current = requireMaterial();
            int alphaMode = 0;
            if (current != nullptr &&
                readIntValue(reader, keyword, alphaMode, result.diagnostics)) {
                if (alphaMode < 0 || alphaMode > 2) {
                    result.diagnostics.error(line.number, keyword, "mode must be 0, 1, or 2");
                }
                // Preserve the parsed value so diagnostics do not discard source data.
                current->alphaMode = alphaMode;
            }
            continue;
        }
        // [alphascale]: one script variable controlling the material alpha factor.
        if (keyword == "alphascale") {
            ModelMaterialState* current = requireMaterial();
            Line value;
            if (current != nullptr && reader.readPayload(value, result.diagnostics, keyword)) {
                current->alphaScaleVariable = lower(trim(value.text));
                variables.declare(current->alphaScaleVariable);
            }
            continue;
        }
        // [matl_nozwrite]: marker with no payload; disables depth-buffer writes.
        if (keyword == "matl_nozwrite") {
            ModelMaterialState* current = requireMaterial();
            if (current != nullptr) {
                current->noZwrite = true;
            }
            continue;
        }
        if (keyword == "matl_nozcheck") {
            ModelMaterialState* current = requireMaterial();
            if (current != nullptr) {
                current->noZcheck = true;
            }
            continue;
        }
        // [matl_envmap]: environment texture name followed by reflection strength.
        if (keyword == "matl_envmap") {
            ModelMaterialState* current = requireMaterial();
            std::vector<std::string> values;
            if (current != nullptr &&
                readValues(reader, line.number, keyword, 2, values, result.diagnostics)) {
                current->environmentTextureName = trim(values[0]);
                if (!parseDouble(values[1], current->environmentStrength)) {
                    result.diagnostics.error(line.number, keyword, "expected numeric strength");
                }
            }
            continue;
        }
        if (keyword == "matl_envmap_mask") {
            ModelMaterialState* current = requireMaterial();
            Line texture;
            if (current != nullptr && reader.readPayload(texture, result.diagnostics, keyword)) {
                current->environmentMaskTextureName = trim(texture.text);
            }
            continue;
        }
        if (keyword == "matl_transmap") {
            ModelMaterialState* current = requireMaterial();
            if (current != nullptr) {
                Line value;
                const bool hasValue = reader.nextIncludingBlank(value);
                if (!hasValue || value.text.empty() || value.isKeyword() ||
                    isSeparatorLine(value.text)) {
                    if (hasValue && !value.text.empty()) {
                        reader.pushBack(std::move(value));
                    }
                    current->transmapTextureName.clear();
                    result.diagnostics.warning(line.number, keyword,
                                               "empty transparency map; no map is applied");
                } else {
                    current->transmapTextureName = trim(value.text);
                }
            }
            continue;
        }
        // [matl_bumpmap]: texture plus strength; [matl_nightmap]: one texture.
        if (keyword == "matl_bumpmap" || keyword == "matl_nightmap") {
            ModelMaterialState* current = requireMaterial();
            if (current != nullptr) {
                const std::size_t count = keyword == "matl_bumpmap" ? 2 : 1;
                std::vector<std::string> values;
                if (readValues(reader, line.number, keyword, count, values, result.diagnostics)) {
                    if (keyword == "matl_bumpmap") {
                        current->bumpmapTextureName = trim(values[0]);
                        if (!parseDouble(values[1], current->bumpmapStrength)) {
                            result.diagnostics.error(line.number, keyword,
                                                     "expected numeric strength");
                        }
                    } else {
                        current->nightmapTextureName = trim(values[0]);
                    }
                }
            }
            continue;
        }
        // [matl_lightmap]/[matl_freetex]: texture name followed by an optional
        // script variable controlling the generated or free texture.
        if (keyword == "matl_lightmap" || keyword == "matl_freetex") {
            ModelMaterialState* current = requireMaterial();
            if (current != nullptr) {
                Line texture;
                if (reader.readPayload(texture, result.diagnostics, keyword)) {
                    if (keyword == "matl_lightmap") {
                        current->lightmapTextureName = trim(texture.text);
                    } else {
                        current->freeTextureName = trim(texture.text);
                    }
                    Line variable;
                    // Push keywords back because the optional variable may be absent.
                    if (reader.next(variable)) {
                        if (variable.isKeyword()) {
                            reader.pushBack(std::move(variable));
                        } else if (variable.text != "--") {
                            if (keyword == "matl_lightmap") {
                                current->lightmapStrengthVariable = lower(trim(variable.text));
                            } else {
                                current->freeTextureVariable = lower(trim(variable.text));
                            }
                            declareIfVariable(variable.text, variables);
                        }
                    } else if (keyword == "matl_freetex") {
                        result.diagnostics.error(line.number, keyword,
                                                 "missing free-text variable");
                    }
                }
            }
            continue;
        }
        // [matl_change]: texture occurrence, material index, item-selector variable.
        if (keyword == "matl_change") {
            currentItem = nullptr;
            ModelPart* current = requirePart();
            if (current != nullptr) {
                std::vector<std::string> values;
                if (reader.readPayloads(2, values, result.diagnostics, keyword)) {
                    Line activation;
                    bool hasActivation = reader.next(activation);
                    while (hasActivation && isSeparatorLine(trim(activation.text))) {
                        hasActivation = reader.next(activation);
                    }
                    if (!hasActivation || activation.isKeyword()) {
                        if (hasActivation) {
                            reader.pushBack(std::move(activation));
                        }
                        result.diagnostics.warning(line.number, keyword,
                                                   "expected 3 values; discarded 2-value record");
                        continue;
                    }
                    values.push_back(std::move(activation.text));
                    const std::string textureName = trim(values[0]);
                    int layer = 0;
                    if (!parseInt(values[1], layer) || layer < 0) {
                        result.diagnostics.error(line.number, keyword,
                                                 "expected a non-negative material index");
                        continue;
                    }
                    const std::string activationVariable = lower(trim(values[2]));
                    if (textureName.empty() || activationVariable.empty()) {
                        result.diagnostics.error(
                            line.number, keyword,
                            "texture name and activation variable are required");
                        continue;
                    }
                    const std::string filename =
                        lower(std::filesystem::path(textureName).filename().string());
                    auto& states = current->materialStatesInOrder;
                    auto target = std::find_if(
                        states.begin(), states.end(), [&](const ModelMaterialState& state) {
                            return state.materialIndex == layer &&
                                   lower(std::filesystem::path(state.textureName)
                                             .filename()
                                             .string()) == filename;
                        });
                    // A change can identify an earlier material, or introduce an
                    // unmodified base without a preceding [matl] declaration.
                    if (target == states.end()) {
                        ModelMaterialState base;
                        base.textureName = textureName;
                        base.texturePath = textureName;
                        base.materialIndex = layer;
                        states.push_back(std::move(base));
                        currentMaterialIndex = states.size() - 1;
                    } else {
                        currentMaterialIndex = static_cast<std::size_t>(target - states.begin());
                    }
                    currentMaterialKey = filename + "#" + std::to_string(currentMaterialIndex);
                    states[currentMaterialIndex].textureChanges.push_back(
                        {{}, textureName, layer, activationVariable, {}});
                    declareIfVariable(activationVariable, variables);
                }
            }
            continue;
        }
        // These material flags have no payload; their presence changes renderer state
        // or is accepted for compatibility with the source format.
        if (keyword == "matl_item") {
            currentItem = nullptr;
            ModelPart* current = requirePart();
            ModelMaterialState* base = current == nullptr ? nullptr : material();
            if (current != nullptr && base == nullptr) {
                base = requireMaterial();
            }
            if (base != nullptr) {
                if (base->textureChanges.empty()) {
                    result.diagnostics.warning(
                        line.number, keyword,
                        "standalone item has no controller; subsequent modifiers apply to the "
                        "base material");
                } else {
                    auto item = std::make_shared<ModelMaterialState>(*base);
                    item->textureChanges.clear();
                    base->textureChanges.back().items.push_back(item);
                    currentItem = item.get();
                }
            }
            continue;
        }
        if (keyword == "matl_texadress_border" || keyword == "matl_texadress_clamp" ||
            keyword == "matl_texadress_mirror" || keyword == "matl_texadress_mirroronce") {
            ModelMaterialState* current = requireMaterial();
            if (current != nullptr) {
                const TextureAddressMode mode =
                    keyword == "matl_texadress_border"   ? TextureAddressMode::Border
                    : keyword == "matl_texadress_clamp"  ? TextureAddressMode::Clamp
                    : keyword == "matl_texadress_mirror" ? TextureAddressMode::Mirror
                                                         : TextureAddressMode::MirrorOnce;
                current->textureAddressS = mode;
                current->textureAddressT = mode;
            }
            continue;
        }
        // [texcoordtransx]/[texcoordtransy]: one script variable for UV translation.
        if (keyword == "texcoordtransx" || keyword == "texcoordtransy") {
            ModelMaterialState* current = requireMaterial();
            if (current != nullptr) {
                Line value;
                if (reader.readPayload(value, result.diagnostics, keyword)) {
                    if (keyword == "texcoordtransx") {
                        current->texcoordTransXVariable = lower(trim(value.text));
                    } else {
                        current->texcoordTransYVariable = lower(trim(value.text));
                    }
                    declareIfVariable(value.text, variables);
                }
            }
            continue;
        }
        // [usetexttexture]/[usescripttexture]: one numeric texture-slot index.
        if (keyword == "usetexttexture" || keyword == "usescripttexture") {
            ModelMaterialState* current = requireMaterial();
            if (current != nullptr) {
                int index = 0;
                if (readIntValue(reader, keyword, index, result.diagnostics)) {
                    if (index < 0) {
                        result.diagnostics.error(line.number, keyword,
                                                 "texture slot must be non-negative");
                    } else if (keyword == "usescripttexture") {
                        current->scriptTextureIndex = index;
                    } else {
                        current->textTextureIndex = index;
                    }
                }
            }
            continue;
        }
        if (keyword == "isshadow") {
            ModelPart* current = requirePart();
            if (current != nullptr) {
                current->isShadow = true;
            }
            continue;
        }
        if (keyword == "shadow") {
            ModelPart* current = requirePart();
            if (current != nullptr) {
                current->castsShadow = true;
            }
            continue;
        }
        // [fixed]/[absheight]: marker records with no payload consumed here.
        if (keyword == "fixed" || keyword == "absheight") {
            if (keyword == "absheight") {
                if (kind == ModelConfigKind::SceneryObject) {
                    result.absoluteHeight = true;
                }
                continue;
            }
            if (ModelPart* current = part()) {
                current->fixed = true;
            } else {
                pendingFixed = true;
            }
            continue;
        }
        // [boundingbox]: collision box size X/Y/Z followed by center X/Y/Z.
        if (keyword == "boundingbox") {
            std::vector<std::string> values;
            if (readValues(reader, line.number, keyword, 6, values, result.diagnostics)) {
                std::array<double, 6> bounds = {};
                bool valid = true;
                for (std::size_t index = 0; index < values.size(); ++index) {
                    if (!parseDouble(values[index], bounds[index]) ||
                        !std::isfinite(bounds[index])) {
                        valid = false;
                        break;
                    }
                }
                const bool invalidSize =
                    kind == ModelConfigKind::SceneryObject
                        ? bounds[0] < 0.0 || bounds[1] < 0.0 || bounds[2] < 0.0
                        : bounds[0] <= 0.0 || bounds[1] <= 0.0 || bounds[2] <= 0.0;
                if (!valid || invalidSize) {
                    result.diagnostics.error(
                        line.number, keyword,
                        kind == ModelConfigKind::SceneryObject
                            ? "expected non-negative finite box sizes and finite center coordinates"
                            : "expected positive finite box sizes and finite center coordinates");
                } else {
                    result.boundingBox = bounds;
                    result.hasBoundingBox = true;
                }
            }
            continue;
        }
        if (keyword == "crashmode_pole") {
            std::vector<std::string> values;
            if (readValues(reader, line.number, keyword, 2, values, result.diagnostics)) {
                std::array<double, 2> parsed = {};
                const bool valid = parseDouble(values[0], parsed[0]) && std::isfinite(parsed[0]) &&
                                   parsed[0] > 0.0 && parseDouble(values[1], parsed[1]) &&
                                   std::isfinite(parsed[1]) && parsed[1] > 0.0;
                if (!valid) {
                    result.diagnostics.error(
                        line.number, keyword,
                        "resistance and break angle must both be finite and greater than zero");
                } else {
                    result.poleCrash = SceneryPoleCrashConfiguration{parsed[0], parsed[1]};
                }
            }
            continue;
        }
        // [collision_mesh]: one dedicated collision mesh path.
        if (keyword == "collision_mesh") {
            Line value;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                ModelCollisionMesh collisionMesh;
                collisionMesh.sourcePath = trim(value.text);
                if (ModelPart* current = part(); current != nullptr) {
                    collisionMesh.partIndex = currentPartIndex;
                    collisionMesh.hasPart = true;
                }
                collisionMesh.resolvedPath = resolveMesh(modelRoot, value.text);
                if (collisionMesh.resolvedPath.empty()) {
                    const std::filesystem::path bundlePath =
                        openbus::assets::resolveCaseInsensitivePath(modelRoot / "openbus.obx");
                    if (std::filesystem::exists(bundlePath)) {
                        std::filesystem::path relativeMesh = collisionMesh.sourcePath;
                        relativeMesh.replace_extension(".obj");
                        collisionMesh.bundleEntry = lower(openbus::pathToUtf8(relativeMesh));
                        collisionMesh.resolvedPath = bundlePath;
                    }
                }
                if (collisionMesh.resolvedPath.empty()) {
                    result.diagnostics.warning(value.number, keyword,
                                               "collision mesh was not found: " + value.text);
                }
                result.collisionMeshes.push_back(std::move(collisionMesh));
            }
            continue;
        }
        // [nocollision]: marker disables collision contribution from the current mesh.
        if (keyword == "nocollision") {
            if (kind == ModelConfigKind::SceneryObject &&
                lower(configPath.extension().string()) == ".sco" && part() == nullptr) {
                // The SCO loader handles object-level collision markers.
                continue;
            }
            if (ModelPart* current = requirePart(); current != nullptr) {
                current->noCollision = true;
            }
            continue;
        }
        // [vfdmaxmin]: six numeric display limits for VFD/text rendering.
        if (keyword == "vfdmaxmin") {
            std::vector<std::string> values;
            if (!readValues(reader, line.number, keyword, 6, values, result.diagnostics)) {
                continue;
            }
            ModelDisplayBounds bounds;
            bool validBounds = true;
            for (std::size_t index = 0; index < bounds.minimumAndMaximum.size(); ++index) {
                if (!parseDouble(values[index], bounds.minimumAndMaximum[index])) {
                    result.diagnostics.error(line.number, keyword,
                                             "expected six finite display-bound values");
                    validBounds = false;
                    break;
                }
            }
            Line viewContextLine;
            if (reader.next(viewContextLine)) {
                if (!viewContextLine.isKeyword() && !viewContextLine.text.empty()) {
                    bounds.viewContextFlag = std::move(viewContextLine.text);
                } else {
                    reader.pushBack(std::move(viewContextLine));
                }
            }
            if (validBounds) {
                result.vfdDisplayBounds.push_back(std::move(bounds));
                result.diagnostics.warning(
                    line.number, keyword,
                    "bounds retained; VFD display-region behavior is not implemented");
            }
            continue;
        }
        if (keyword == "detail_factor") {
            double value = 0.0;
            if (readDoubleValue(reader, keyword, value, result.diagnostics)) {
                if (value <= 0.0) {
                    result.diagnostics.error(line.number, keyword,
                                             "expected a finite value greater than zero");
                } else {
                    result.detailFactor = value;
                }
            }
            continue;
        }
        if (keyword == "tex_detail_factor") {
            double value = 0.0;
            if (readDoubleValue(reader, keyword, value, result.diagnostics)) {
                if (value <= 0.0) {
                    result.diagnostics.error(line.number, keyword,
                                             "expected a finite value greater than zero");
                } else {
                    result.textureDetailFactor = value;
                    result.diagnostics.warning(
                        line.number, keyword,
                        "factor retained; texture-detail rendering is not implemented");
                }
            }
            continue;
        }
        // [terrainmapping]: retain the model-specific payload without assigning
        // meaning to its version-dependent texture/mapping fields.
        if (keyword == "terrainmapping") {
            ModelTerrainMapping mapping;
            mapping.sourceLine = line.number;
            Line value;
            while (reader.nextIncludingBlank(value)) {
                if (value.isKeyword()) {
                    reader.pushBack(std::move(value));
                    break;
                }
                mapping.payload.push_back(value.raw);
            }
            result.terrainMappings.push_back(std::move(mapping));
            result.diagnostics.warning(
                line.number, keyword,
                "payload retained; terrain-mapping rendering is not implemented");
            continue;
        }
        if (keyword == "texchanges" || keyword == "newtexchangemaster" || keyword == "entries") {
            ModelTextureChangeRecord record;
            record.keyword = line.keyword();
            record.sourceLine = line.number;
            Line value;
            while (reader.nextIncludingBlank(value)) {
                if (value.isKeyword()) {
                    reader.pushBack(std::move(value));
                    break;
                }
                record.payload.push_back(value.raw);
            }
            if (keyword == "entries") {
                bool hasCount = false;
                bool validCount = true;
                int declaredCount = 0;
                std::size_t actualCount = 0;
                for (const std::string& rawValue : record.payload) {
                    const std::string valueText = trim(rawValue);
                    if (valueText.empty()) {
                        continue;
                    }
                    if (!hasCount) {
                        hasCount = true;
                        if (!parseInt(valueText, declaredCount) || declaredCount < 0) {
                            result.diagnostics.error(line.number, keyword,
                                                     "expected a non-negative entry count");
                            validCount = false;
                            break;
                        }
                    } else {
                        ++actualCount;
                    }
                }
                if (validCount && !hasCount) {
                    result.diagnostics.error(line.number, keyword, "missing entry count");
                } else if (validCount && actualCount != static_cast<std::size_t>(declaredCount)) {
                    result.diagnostics.error(
                        line.number, keyword,
                        "declared entry count does not match the number of entries");
                }
            }
            result.textureChangeRecords.push_back(std::move(record));
            result.diagnostics.warning(
                line.number, keyword,
                keyword == "entries"
                    ? "payload retained; texture replacement is not implemented"
                    : "payload retained; texture-change count validation and replacement are "
                      "not implemented");
            continue;
        }
        // [ctc]: template name and source texture path, with an optional mode flag.
        if (keyword == "ctc") {
            std::vector<std::string> values;
            if (readValues(reader, line.number, keyword, 2, values, result.diagnostics)) {
                ModelCtcTemplate ctc;
                ctc.name = trim(values[0]);
                ctc.texturePath = trim(values[1]);
                Line optionalMode;
                bool hasOptionalMode = reader.next(optionalMode);
                while (hasOptionalMode && isSeparatorLine(trim(optionalMode.text))) {
                    hasOptionalMode = reader.next(optionalMode);
                }
                if (hasOptionalMode && optionalMode.isKeyword()) {
                    reader.pushBack(std::move(optionalMode));
                } else if (hasOptionalMode && !parseInt(optionalMode.text, ctc.index)) {
                    result.diagnostics.error(line.number, keyword,
                                             "expected an integer mode flag after template name "
                                             "and texture path");
                    continue;
                }
                if (ctc.name.empty() || ctc.texturePath.empty() || ctc.index < 0) {
                    result.diagnostics.error(line.number, keyword,
                                             "expected template name, texture path, and a "
                                             "non-negative optional mode flag");
                    continue;
                }
                result.ctcTemplates.push_back(std::move(ctc));
            }
            continue;
        }
        // [ctctexture]: texture slot plus replacement texture name.
        if (keyword == "ctctexture") {
            std::vector<std::string> values;
            if (readValues(reader, line.number, keyword, 2, values, result.diagnostics)) {
                ModelCtcTexture texture;
                texture.slot = lower(trim(values[0]));
                texture.textureName = trim(values[1]);
                if (texture.slot.empty() || texture.textureName.empty()) {
                    result.diagnostics.error(line.number, keyword,
                                             "expected texture slot and replacement name");
                } else {
                    result.ctcTextures.push_back(std::move(texture));
                }
            }
            continue;
        }
        // [scripttexture]: dimensions followed by model-version-specific options.
        if (keyword == "scripttexture") {
            ModelScriptTexture texture;
            texture.slot = static_cast<int>(result.scriptTextures.size());
            Line value;
            while (reader.next(value)) {
                if (value.isKeyword()) {
                    reader.pushBack(std::move(value));
                    break;
                }
                texture.options.push_back(trim(value.text));
            }
            if (texture.options.size() < 2 || !parseInt(texture.options[0], texture.width) ||
                !parseInt(texture.options[1], texture.height) ||
                !openbus::scripting::validScriptTextureSize(texture.width, texture.height)) {
                result.diagnostics.error(line.number, keyword,
                                         "dimensions exceed the supported script-texture limits");
            } else if (result.scriptTextures.size() >=
                       static_cast<std::size_t>(openbus::scripting::maxScriptTextureCount)) {
                result.diagnostics.error(line.number, keyword,
                                         "script-texture slot limit exceeded");
            } else {
                result.scriptTextures.push_back(std::move(texture));
            }
            continue;
        }
        // [texttexture]/[texttexture_enh]: retain variable-length display metadata;
        // font rasterization is applied by the text-display runtime later.
        if (keyword == "texttexture" || keyword == "texttexture_enh") {
            ModelTextTexture texture;
            texture.slot = static_cast<int>(result.textTextures.size());
            int explicitSlot = -1;
            if (parseInt(precedingLine.text, explicitSlot) && explicitSlot >= 0) {
                texture.slot = explicitSlot;
            }
            texture.enhanced = keyword == "texttexture_enh";
            Line value;
            while (reader.next(value)) {
                if (value.isKeyword()) {
                    reader.pushBack(std::move(value));
                    break;
                }
                texture.values.push_back(trim(value.text));
            }
            if (kind == ModelConfigKind::SceneryObject &&
                lower(configPath.extension().string()) == ".sco" && texture.values.size() >= 8) {
                int inlineSlot = -1;
                int width = 0;
                int height = 0;
                int colorMode = 0;
                if (parseInt(texture.values[0], inlineSlot) && inlineSlot >= 0 &&
                    parseInt(texture.values[2], width) && parseInt(texture.values[3], height) &&
                    parseInt(texture.values[4], colorMode) &&
                    openbus::scripting::validScriptTextureSize(width, height)) {
                    texture.slot = inlineSlot;
                    texture.values.erase(texture.values.begin());
                    texture.placementLabel = true;
                }
            }
            if (!texture.placementLabel && kind == ModelConfigKind::SceneryObject &&
                lower(configPath.extension().string()) == ".sco" && texture.values.size() >= 7) {
                int width = 0;
                int height = 0;
                int colorMode = 0;
                texture.placementLabel = parseInt(texture.values[1], width) &&
                                         parseInt(texture.values[2], height) &&
                                         parseInt(texture.values[3], colorMode) &&
                                         openbus::scripting::validScriptTextureSize(width, height);
            }
            if (!texture.values.empty()) {
                texture.values[0] = lower(texture.values[0]);
            }
            result.textTextures.push_back(std::move(texture));
            continue;
        }
    }

    for (ModelPart& part : result.parts) {
        for (std::size_t index = 0; index < part.materialStatesInOrder.size(); ++index) {
            const ModelMaterialState& state = part.materialStatesInOrder[index];
            const std::filesystem::path texturePath =
                state.textureName.empty() ? state.texturePath
                                          : std::filesystem::path(state.textureName);
            const std::string key =
                lower(openbus::pathToUtf8(texturePath.filename())) + "#" + std::to_string(index);
            part.materialStates[key] = state;
        }
    }

    // Parent references can only be checked after all mesh identifiers are known.
    for (const ModelPart& part : result.parts) {
        if (!part.animationParent.empty() &&
            meshIdentifiers.find(part.animationParent) == meshIdentifiers.end()) {
            result.diagnostics.error(0, "animparent",
                                     "unknown parent mesh identifier: " + part.animationParent);
        }
    }
    if (result.parts.empty()) {
        result.diagnostics.error(0, "mesh", "model contains no loadable meshes");
    }
    return result;
}
