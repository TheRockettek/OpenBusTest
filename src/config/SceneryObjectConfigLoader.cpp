#include "config/SceneryObjectConfigLoader.h"

#include "core/AssetPath.h"
#include "config/ConfigurationParser.h"
#include "config/ModelConfigLoader.h"
#include "core/Utf8Path.h"
#include "core/Variables.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace {

using openbus::config::Line;
using openbus::config::lower;
using openbus::config::parseDouble;
using openbus::config::parseInt;
using openbus::config::Reader;

bool readList(Reader& reader, const std::string& keyword, std::vector<std::string>& destination,
              ConfigurationDiagnostics& diagnostics) {
    Line countLine;
    int count = 0;
    if (!reader.readPayload(countLine, diagnostics, keyword) || !parseInt(countLine.text, count) ||
        count < 0) {
        diagnostics.error(countLine.number, keyword, "expected a non-negative entry count");
        return false;
    }
    return reader.readPayloads(static_cast<std::size_t>(count), destination, diagnostics, keyword);
}

bool readDoubles(Reader& reader, const std::string& keyword, std::size_t count,
                 std::vector<double>& values, ConfigurationDiagnostics& diagnostics) {
    std::vector<std::string> raw;
    if (!reader.readPayloads(count, raw, diagnostics, keyword)) {
        return false;
    }
    values.clear();
    values.reserve(raw.size());
    for (const std::string& text : raw) {
        std::string valueText = text;
        if (const std::size_t commentStart = valueText.find("--");
            commentStart != std::string::npos) {
            valueText = openbus::config::trim(valueText.substr(0, commentStart));
        }
        double value = 0.0;
        if (!parseDouble(valueText, value)) {
            diagnostics.error(0, keyword, "expected numeric values");
            return false;
        }
        values.push_back(value);
    }
    return true;
}

const char* unsupportedSceneryObjectKeywordReason(const std::string& keyword) {
    static const std::unordered_map<std::string, std::string> unsupported = {
        {"lightmapmapping", "light-map mapping is not applied to scenery objects"},
        {"crossingproblem", "crossing-problem metadata has no runtime behavior"},
        {"matl_nozread", "material depth-read overrides are not implemented"},
        {"particle_emitter", "particle emitters are not implemented"},
        {"ps_attachto", "particle attachment directives are not implemented"},
        {"detail_factor", "scenery detail-factor filtering is not implemented"},
        {"sound", "scenery-object sound playback is not implemented"},
        {"joinable", "scenery-object join behavior is not implemented"},
        {"collisionmesh", "legacy collision-mesh directives are not applied"},
        {"splinehelper", "spline-helper directives are not applied"},
        {"mass", "scenery-object mass metadata has no runtime behavior"},
        {"momentofintertia", "scenery-object inertia metadata has no runtime behavior"},
        {"newanim", "scenery-object animation directives are not implemented"},
        {"matl_allcolor", "material color overrides are not implemented"},
        {"light_enh_2", "enhanced-light variant 2 is not implemented for scenery objects"},
        {"petrolstation", "petrol-station behavior is not implemented"},
        {"ctc", "scenery-object texture-change selection is not implemented"},
        {"ctctexture", "scenery-object texture-change selection is not implemented"},
        {"vfdmaxmin", "VFD display-region behavior is not implemented"},
        {"illumination_interior", "interior lighting is not implemented for scenery objects"},
        {"smoke", "smoke rendering is not implemented"},
        {"tex_detail_factor", "texture-detail rendering is not implemented"},
        {"groups]", "malformed editor metadata has no runtime behavior"}};
    const auto found = unsupported.find(keyword);
    return found == unsupported.end() ? nullptr : found->second.c_str();
}

} // namespace

SceneryObjectConfig loadSceneryObjectFile(const std::filesystem::path& configPath,
                                          bool convertScripts) {
    SceneryObjectConfig result;
    result.sourcePath = configPath;
    Reader reader(configPath);
    if (!reader.isOpen()) {
        result.diagnostics.error(0, "file", "unable to open " + openbus::pathToUtf8(configPath));
        return result;
    }

    static const std::unordered_set<std::string> inlineModelKeywords = {"mesh_ident",
                                                                        "lod",
                                                                        "alphascale",
                                                                        "matl",
                                                                        "matl_alpha",
                                                                        "matl_bumpmap",
                                                                        "matl_change",
                                                                        "matl_envmap",
                                                                        "matl_envmap_mask",
                                                                        "matl_item",
                                                                        "matl_freetex",
                                                                        "matl_lightmap",
                                                                        "matl_nightmap",
                                                                        "matl_nozcheck",
                                                                        "matl_nozwrite",
                                                                        "matl_texadress_border",
                                                                        "matl_texadress_clamp",
                                                                        "matl_texadress_mirror",
                                                                        "matl_texadress_mirroronce",
                                                                        "matl_transmap",
                                                                        "scripttexture",
                                                                        "texttexture",
                                                                        "texttexture_enh",
                                                                        "texcoordtransx",
                                                                        "texcoordtransy",
                                                                        "usescripttexture",
                                                                        "usetexttexture",
                                                                        "visible",
                                                                        "fixed",
                                                                        "isshadow",
                                                                        "viewpoint",
                                                                        "shadow"};
    static const std::unordered_set<std::string> knownSceneryObjectKeywords = {
        "description",
        "helparrow",
        "trafficlight",
        "busstop",
        "passengercabin",
        "groups",
        "friendlyname",
        "usrinfo",
        "model",
        "mesh",
        "new_attachment",
        "path",
        "traffic_lights_group",
        "traffic_light",
        "phase",
        "approachdist",
        "use_traffic_light",
        "traffic_light_stop",
        "traffic_light_jump",
        "tree",
        "boundingbox",
        "collision_mesh",
        "nocollision",
        "onlyeditor",
        "carpark_p",
        "entrypoint",
        "absheight",
        "surface",
        "crashmode_pole",
        "maplight",
        "nomaplighting",
        "complexity",
        "nightmapmode",
        "rendertype",
        "script",
        "varnamelist",
        "stringvarnamelist",
        "constfile"};

    Line line;
    bool hasInlineModel = false;
    while (reader.next(line)) {
        if (!line.isKeyword()) {
            continue;
        }
        const std::string keyword = lower(line.keyword());
        const char* unsupportedReason = unsupportedSceneryObjectKeywordReason(keyword);
        if (keyword != "end" && !inlineModelKeywords.contains(keyword) &&
            (knownSceneryObjectKeywords.contains(keyword) || unsupportedReason != nullptr)) {
            const char* ignoredReason = nullptr;
            if (unsupportedReason != nullptr) {
                ignoredReason = unsupportedReason;
            } else if (keyword == "groups") {
                ignoredReason = "editor metadata is not used at runtime";
            } else if (keyword == "usrinfo") {
                ignoredReason = "installation/user metadata is not consumed";
            }
            openbus::config::logConfigurationTagStatus(
                "scenery object (.sco)", configPath, line.number, line.keyword(),
                ignoredReason == nullptr ? openbus::config::ConfigurationTagStatus::Active
                                         : openbus::config::ConfigurationTagStatus::Ignored,
                ignoredReason == nullptr ? "scenery-object record has runtime handling"
                                         : ignoredReason);
        }
        if (unsupportedReason != nullptr) {
            continue;
        }
        if (keyword == "end") {
            continue;
        }
        if (keyword == "description") {
            const std::size_t descriptionLine = line.number;
            bool terminated = false;
            bool firstLine = true;
            result.description.clear();
            while (reader.nextIncludingBlank(line)) {
                if (line.isKeyword() && lower(line.keyword()) == "end") {
                    terminated = true;
                    break;
                }
                if (!firstLine) {
                    result.description.push_back('\n');
                }
                result.description += line.raw;
                firstLine = false;
            }
            if (!terminated) {
                result.diagnostics.error(descriptionLine, "description", "missing [end]");
            }
            continue;
        }
        if (keyword == "friendlyname") {
            Line value;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                result.friendlyName = value.text;
            }
            continue;
        }
        if (keyword == "usrinfo") {
            reader.skipSectionPayload();
            continue;
        }
        if (keyword == "helparrow") {
            result.helpArrow = true;
            continue;
        }
        if (keyword == "trafficlight") {
            result.trafficLight = true;
            continue;
        }
        if (keyword == "busstop") {
            result.busStop = true;
            continue;
        }
        if (keyword == "passengercabin") {
            result.hasPassengerCabin = true;
            Line value;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                VehicleConfig cabin;
                result.passengerCabinConfigPath =
                    openbus::assets::resolveReferencedPath(configPath, value.text);
                cabin.passengerCabinConfigPath = result.passengerCabinConfigPath;
                loadPassengerCabinConfiguration(cabin);
                result.passengerPositions = std::move(cabin.passengerPositions);
                result.passengerCabinDiagnostics = cabin.passengerCabinDiagnostics;
                for (const ConfigurationDiagnostic& diagnostic : cabin.diagnostics.entries) {
                    result.diagnostics.entries.push_back(diagnostic);
                }
            }
            continue;
        }
        if (keyword == "groups") {
            // This editor metadata field does not affect static model rendering.
            continue;
        }
        if (keyword == "model") {
            Line value;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                result.modelPath = value.text;
            }
            continue;
        }
        if (keyword == "mesh") {
            hasInlineModel = true;
            continue;
        }
        if (inlineModelKeywords.contains(keyword)) {
            continue;
        }
        if (keyword == "new_attachment") {
            ModelAttachmentPoint attachment;
            bool sawOperation = false;
            Line entry;
            while (reader.next(entry)) {
                if (entry.isKeyword()) {
                    reader.pushBack(std::move(entry));
                    break;
                }
                const std::string operation = lower(entry.text);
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
                        if (!openbus::config::isConfigurationIdentifier(entry.text)) {
                            continue;
                        }
                        attachment.name = entry.text;
                    } else if (openbus::config::isConfigurationIdentifier(entry.text)) {
                        openbus::config::logUnhandledConfigurationTag(
                            "scenery object attachment", configPath, entry.number, entry.text,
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
        if (keyword == "path") {
            std::vector<double> values;
            if (readDoubles(reader, keyword, 12, values, result.diagnostics) &&
                values.size() == 12) {
                SceneryObjectTrafficPath path;
                path.pathIndex = result.trafficPaths.size();
                std::copy_n(values.begin(), 3, path.startPosition.begin());
                path.headingDegrees = values[3];
                path.radius = values[4];
                path.length = values[5];
                path.gradientStartPercent = values[6];
                path.gradientEndPercent = values[7];
                path.pathTypeCode = values[8];
                path.widthMeters = values[9];
                result.trafficPaths.push_back(path);
            }
            continue;
        }
        if (keyword == "traffic_lights_group") {
            Line value;
            double cycleDuration = 0.0;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                if (parseDouble(value.text, cycleDuration) && std::isfinite(cycleDuration) &&
                    cycleDuration >= 0.0) {
                    result.trafficLightsGroupDurationSeconds = cycleDuration;
                } else {
                    result.diagnostics.warning(value.number, keyword,
                                               "expected a non-negative cycle duration");
                }
            }
            continue;
        }
        if (keyword == "traffic_light") {
            Line value;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                result.trafficLights.push_back({value.text, {}, std::nullopt});
            }
            continue;
        }
        if (keyword == "phase") {
            Line stateLine;
            Line durationLine;
            int state = 0;
            double duration = 0.0;
            if (reader.readPayload(stateLine, result.diagnostics, keyword) &&
                reader.readPayload(durationLine, result.diagnostics, keyword)) {
                if (!result.trafficLights.empty() && parseInt(stateLine.text, state) &&
                    state >= 0 && state <= 12 && parseDouble(durationLine.text, duration) &&
                    std::isfinite(duration) && duration >= 0.0) {
                    result.trafficLights.back().phases.push_back({state, duration});
                } else {
                    result.diagnostics.warning(
                        stateLine.number, keyword,
                        "expected a phase state in [0, 12], a non-negative duration, and a "
                        "preceding [traffic_light]");
                }
            }
            continue;
        }
        if (keyword == "approachdist") {
            Line value;
            double distance = 0.0;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                if (!result.trafficLights.empty() && parseDouble(value.text, distance) &&
                    std::isfinite(distance) && distance >= 0.0) {
                    result.trafficLights.back().approachDistanceMeters = distance;
                } else {
                    result.diagnostics.warning(
                        value.number, keyword,
                        "expected a non-negative distance after a [traffic_light]");
                }
            }
            continue;
        }
        if (keyword == "use_traffic_light") {
            Line value;
            int lightIndex = -1;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                if (result.trafficPaths.empty() || !parseInt(value.text, lightIndex) ||
                    lightIndex < -1) {
                    result.diagnostics.warning(value.number, keyword,
                                               "expected a light index for a preceding [path]");
                } else {
                    result.trafficPaths.back().trafficLightIndex = lightIndex;
                }
            }
            continue;
        }
        if (keyword == "traffic_light_stop" || keyword == "traffic_light_jump") {
            const std::size_t valueCount = keyword == "traffic_light_stop" ? 3 : 4;
            std::vector<double> values;
            if (readDoubles(reader, keyword, valueCount, values, result.diagnostics) &&
                values.size() == valueCount) {
                if (keyword == "traffic_light_stop") {
                    std::array<double, 3> stop{};
                    std::copy(values.begin(), values.end(), stop.begin());
                    result.trafficLightStops.push_back(stop);
                } else {
                    if (values[0] < 0.0 || std::floor(values[0]) != values[0] || values[1] < 0.0 ||
                        values[3] < 0.0) {
                        result.diagnostics.warning(line.number, keyword,
                                                   "expected a light index and non-negative times");
                    } else {
                        std::array<double, 4> jump{};
                        std::copy(values.begin(), values.end(), jump.begin());
                        result.trafficLightJumps.push_back(jump);
                    }
                }
            }
            continue;
        }
        if (keyword == "tree") {
            std::vector<std::string> values;
            if (reader.readPayloads(5, values, result.diagnostics, keyword) && values.size() == 5) {
                SceneryTreeDefinition tree;
                tree.texturePath = values[0];
                if (parseDouble(values[1], tree.minimumHeight) &&
                    parseDouble(values[2], tree.maximumHeight) &&
                    parseDouble(values[3], tree.minimumRatio) &&
                    parseDouble(values[4], tree.maximumRatio) && tree.minimumHeight > 0.0 &&
                    tree.maximumHeight >= tree.minimumHeight && tree.minimumRatio > 0.0 &&
                    tree.maximumRatio >= tree.minimumRatio) {
                    result.trees.push_back(std::move(tree));
                } else {
                    result.diagnostics.error(line.number, keyword,
                                             "expected valid height and ratio ranges");
                }
            }
            continue;
        }
        if (keyword == "boundingbox") {
            std::vector<double> values;
            if (readDoubles(reader, keyword, 6, values, result.diagnostics)) {
                for (std::size_t index = 0; index < values.size(); ++index) {
                    result.boundingBox[index] = values[index];
                }
                result.hasBoundingBox = true;
            }
            continue;
        }
        if (keyword == "collision_mesh") {
            Line value;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                result.collisionMesh = value.text;
            }
            continue;
        }
        if (keyword == "nocollision") {
            result.noCollision = true;
            continue;
        }
        if (keyword == "nomaplighting") {
            result.noMapLighting = true;
            continue;
        }
        if (keyword == "onlyeditor") {
            result.onlyEditor = true;
            continue;
        }
        if (keyword == "carpark_p") {
            result.carPark = true;
            continue;
        }
        if (keyword == "entrypoint") {
            result.entryPoint = true;
            continue;
        }
        if (keyword == "absheight") {
            result.absoluteHeight = true;
            continue;
        }
        if (keyword == "surface") {
            result.surface = true;
            continue;
        }
        if (keyword == "crashmode_pole") {
            std::vector<double> values;
            if (readDoubles(reader, keyword, 2, values, result.diagnostics)) {
                if (!std::isfinite(values[0]) || !std::isfinite(values[1]) || values[0] <= 0.0 ||
                    values[1] <= 0.0) {
                    result.diagnostics.error(
                        line.number, keyword,
                        "resistance and break angle must both be finite and greater than zero");
                } else {
                    result.poleCrash = SceneryPoleCrashConfiguration{values[0], values[1]};
                }
            }
            continue;
        }
        if (keyword == "maplight") {
            std::vector<double> values;
            if (readDoubles(reader, keyword, 7, values, result.diagnostics)) {
                const bool validPosition =
                    std::all_of(values.begin(), values.begin() + 3,
                                [](double value) { return std::isfinite(value); });
                const bool validColor =
                    std::all_of(values.begin() + 3, values.begin() + 6,
                                [](double value) { return std::isfinite(value) && value >= 0.0; });
                if (!validPosition || !validColor || !std::isfinite(values[6]) ||
                    values[6] <= 0.0) {
                    result.diagnostics.error(
                        line.number, keyword,
                        "position must be finite, RGB values must be finite and non-negative, "
                        "and radius must be finite and greater than zero");
                } else {
                    result.mapLights.push_back({{values[0], values[1], values[2]},
                                                {values[3], values[4], values[5]},
                                                values[6]});
                }
            }
            continue;
        }
        if (keyword == "complexity" || keyword == "nightmapmode") {
            Line value;
            int mode = 0;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                if (!parseInt(value.text, mode)) {
                    result.diagnostics.error(value.number, keyword, "expected an integer value");
                } else {
                    if (keyword == "complexity") {
                        result.complexity = mode;
                    } else if (mode < 0 || mode > 4) {
                        result.diagnostics.error(value.number, keyword,
                                                 "expected a mode from 0 through 4");
                    } else {
                        result.nightMapMode = mode;
                    }
                }
            }
            continue;
        }
        if (keyword == "rendertype") {
            Line value;
            if (reader.readPayload(value, result.diagnostics, keyword)) {
                const std::string type = lower(value.text);
                if (type == "presurface") {
                    result.renderType = -1;
                } else if (type == "surface") {
                    result.renderType = -2;
                } else if (type == "on_surface") {
                    result.renderType = -3;
                } else if (!parseInt(type, result.renderType)) {
                    result.diagnostics.error(value.number, keyword,
                                             "expected a render type or named render category");
                }
            }
            continue;
        }
        if (keyword == "script" || keyword == "varnamelist" || keyword == "stringvarnamelist" ||
            keyword == "constfile") {
            std::vector<std::string> values;
            if (readList(reader, keyword, values, result.diagnostics)) {
                if (keyword == "script") {
                    result.scripts = std::move(values);
                } else if (keyword == "varnamelist") {
                    result.variableLists = std::move(values);
                } else if (keyword == "stringvarnamelist") {
                    result.stringVariableLists = std::move(values);
                } else {
                    result.constantFiles = std::move(values);
                }
            }
            continue;
        }
        result.diagnostics.warning(line.number, line.keyword(), "unknown SceneryObject keyword");
        openbus::config::logUnhandledConfigurationTag("scenery object (.sco)", configPath,
                                                      line.number, line.keyword(),
                                                      "unknown scenery-object keyword");
    }

    double effectiveCycleDuration = result.trafficLightsGroupDurationSeconds;
    if (effectiveCycleDuration <= 0.0) {
        for (const SceneryObjectTrafficLight& light : result.trafficLights) {
            double phaseDuration = 0.0;
            for (const openbus::map::MapTrafficSignalPhase& phase : light.phases) {
                phaseDuration += phase.durationSeconds;
            }
            effectiveCycleDuration = std::max(effectiveCycleDuration, phaseDuration);
        }
        result.trafficLightsGroupDurationSeconds = effectiveCycleDuration;
    }

    const std::size_t originalTrafficLightCount = result.trafficLights.size();
    const std::size_t unreferencedLight = (std::numeric_limits<std::size_t>::max)();
    std::vector<std::size_t> trafficLightIndexRemap(originalTrafficLightCount, unreferencedLight);
    for (const SceneryObjectTrafficPath& path : result.trafficPaths) {
        if (path.trafficLightIndex >= 0 &&
            static_cast<std::size_t>(path.trafficLightIndex) < originalTrafficLightCount) {
            trafficLightIndexRemap[static_cast<std::size_t>(path.trafficLightIndex)] = 0;
        }
    }
    std::vector<SceneryObjectTrafficLight> referencedTrafficLights;
    referencedTrafficLights.reserve(result.trafficLights.size());
    for (std::size_t lightIndex = 0; lightIndex < originalTrafficLightCount; ++lightIndex) {
        if (trafficLightIndexRemap[lightIndex] == unreferencedLight) {
            continue;
        }
        trafficLightIndexRemap[lightIndex] = referencedTrafficLights.size();
        referencedTrafficLights.push_back(std::move(result.trafficLights[lightIndex]));
    }
    result.trafficLights = std::move(referencedTrafficLights);
    for (SceneryObjectTrafficPath& path : result.trafficPaths) {
        if (path.trafficLightIndex >= 0 &&
            static_cast<std::size_t>(path.trafficLightIndex) < trafficLightIndexRemap.size() &&
            trafficLightIndexRemap[static_cast<std::size_t>(path.trafficLightIndex)] !=
                unreferencedLight) {
            path.trafficLightIndex = static_cast<int>(
                trafficLightIndexRemap[static_cast<std::size_t>(path.trafficLightIndex)]);
        }
    }

    auto signalProgram = std::make_shared<openbus::map::MapTrafficSignalProgram>();
    signalProgram->cycleDurationSeconds = effectiveCycleDuration;
    for (const SceneryObjectTrafficLight& light : result.trafficLights) {
        signalProgram->lights.push_back(light.phases);
        signalProgram->approachDistancesMeters.push_back(light.approachDistanceMeters);
    }
    const auto addControlPoint = [&](double rawLightIndex, double timeSeconds, double ifRequest,
                                     std::optional<double> jumpToSeconds, const char* keyword) {
        if (!std::isfinite(rawLightIndex) || rawLightIndex < 0.0 ||
            std::floor(rawLightIndex) != rawLightIndex ||
            rawLightIndex >= static_cast<double>(originalTrafficLightCount) ||
            !std::isfinite(timeSeconds) || timeSeconds < 0.0 || !std::isfinite(ifRequest) ||
            (jumpToSeconds.has_value() &&
             (!std::isfinite(*jumpToSeconds) || *jumpToSeconds < 0.0))) {
            result.diagnostics.warning(
                0, keyword,
                "expected an existing light index, non-negative times, and finite if_request");
            return;
        }
        const std::size_t originalLightIndex = static_cast<std::size_t>(rawLightIndex);
        const std::size_t lightIndex = trafficLightIndexRemap[originalLightIndex];
        if (lightIndex == unreferencedLight) {
            return;
        }
        signalProgram->controlPoints.push_back(
            {lightIndex, timeSeconds, ifRequest > 0.5, jumpToSeconds});
    };
    for (const std::array<double, 3>& stop : result.trafficLightStops) {
        addControlPoint(stop[0], stop[1], stop[2], std::nullopt, "traffic_light_stop");
    }
    for (const std::array<double, 4>& jump : result.trafficLightJumps) {
        addControlPoint(jump[0], jump[1], jump[2], jump[3], "traffic_light_jump");
    }
    const bool signalProgramValid =
        !result.trafficLights.empty() && openbus::map::mapTrafficSignalProgramValid(*signalProgram);
    if (!signalProgramValid &&
        (!result.trafficLightStops.empty() || !result.trafficLightJumps.empty())) {
        const char* keyword =
            result.trafficLightStops.empty() ? "traffic_light_jump" : "traffic_light_stop";
        result.diagnostics.warning(0, keyword,
                                   "conditional signal program is invalid and will be ignored");
    }

    result.trafficLightSchedules.resize(result.trafficLights.size());
    for (std::size_t lightIndex = 0; lightIndex < result.trafficLights.size(); ++lightIndex) {
        if (effectiveCycleDuration <= 0.0) {
            continue;
        }
        const SceneryObjectTrafficLight& light = result.trafficLights[lightIndex];
        openbus::map::MapTrafficSignalSchedule schedule;
        schedule.cycleDurationSeconds = effectiveCycleDuration;
        schedule.phases = light.phases;
        schedule.lightIndex = lightIndex;
        schedule.approachDistanceMeters = light.approachDistanceMeters;
        schedule.program = signalProgramValid ? signalProgram : nullptr;
        schedule.hasConditionalOverrides =
            signalProgramValid && !signalProgram->controlPoints.empty();
        if (openbus::map::mapTrafficSignalStateAtTime(schedule, 0.0).has_value()) {
            result.trafficLightSchedules[lightIndex] = std::move(schedule);
        }
    }
    std::vector<std::array<double, 3>> referencedTrafficLightStops;
    referencedTrafficLightStops.reserve(result.trafficLightStops.size());
    for (std::array<double, 3> stop : result.trafficLightStops) {
        if (!std::isfinite(stop[0]) || stop[0] < 0.0 || std::floor(stop[0]) != stop[0] ||
            stop[0] >= static_cast<double>(trafficLightIndexRemap.size())) {
            continue;
        }
        const std::size_t originalLightIndex = static_cast<std::size_t>(stop[0]);
        const std::size_t lightIndex = trafficLightIndexRemap[originalLightIndex];
        if (lightIndex == unreferencedLight) {
            continue;
        }
        stop[0] = static_cast<double>(lightIndex);
        referencedTrafficLightStops.push_back(stop);
    }
    result.trafficLightStops = std::move(referencedTrafficLightStops);
    std::vector<std::array<double, 4>> referencedTrafficLightJumps;
    referencedTrafficLightJumps.reserve(result.trafficLightJumps.size());
    for (std::array<double, 4> jump : result.trafficLightJumps) {
        if (!std::isfinite(jump[0]) || jump[0] < 0.0 || std::floor(jump[0]) != jump[0] ||
            jump[0] >= static_cast<double>(trafficLightIndexRemap.size())) {
            continue;
        }
        const std::size_t originalLightIndex = static_cast<std::size_t>(jump[0]);
        const std::size_t lightIndex = trafficLightIndexRemap[originalLightIndex];
        if (lightIndex == unreferencedLight) {
            continue;
        }
        jump[0] = static_cast<double>(lightIndex);
        referencedTrafficLightJumps.push_back(jump);
    }
    result.trafficLightJumps = std::move(referencedTrafficLightJumps);

    for (SceneryObjectTrafficPath& path : result.trafficPaths) {
        if (path.trafficLightIndex < 0) {
            continue;
        }
        if (static_cast<std::size_t>(path.trafficLightIndex) >= result.trafficLights.size()) {
            result.diagnostics.warning(0, "use_traffic_light",
                                       "path references a missing traffic light");
            continue;
        }
        if (effectiveCycleDuration <= 0.0) {
            result.diagnostics.warning(0, "traffic_lights_group",
                                       "signalized path has no valid group cycle duration");
            continue;
        }
        const std::size_t lightIndex = static_cast<std::size_t>(path.trafficLightIndex);
        if (lightIndex >= result.trafficLightSchedules.size() ||
            !result.trafficLightSchedules[lightIndex].has_value()) {
            result.diagnostics.warning(0, "traffic_light",
                                       "signalized path has an invalid phase schedule");
            continue;
        }
        path.trafficSignal = *result.trafficLightSchedules[lightIndex];
    }

    const bool hasStandaloneSceneryData = result.onlyEditor || !result.trafficPaths.empty() ||
                                          !result.trafficLights.empty() ||
                                          !result.mapLights.empty();
    if (result.modelPath.empty() && !hasInlineModel && result.trees.empty() &&
        !hasStandaloneSceneryData) {
        result.diagnostics.error(0, "model", "SceneryObject configuration has no [model] entry");
    }
    result.scriptConfiguration.sourcePath = configPath;
    result.scriptConfiguration.scripts = result.scripts;
    result.scriptConfiguration.variableLists = result.variableLists;
    result.scriptConfiguration.stringVariableLists = result.stringVariableLists;
    result.scriptConfiguration.constantFiles = result.constantFiles;
    prepareScriptConfiguration(result.scriptConfiguration, convertScripts);
    result.diagnostics.entries.insert(result.diagnostics.entries.end(),
                                      result.scriptConfiguration.diagnostics.entries.begin(),
                                      result.scriptConfiguration.diagnostics.entries.end());
    return result;
}

std::filesystem::path
resolveSceneryObjectModelConfigPath(const SceneryObjectConfig& configuration) {
    if (configuration.modelPath.empty()) {
        return configuration.sourcePath.lexically_normal();
    }

    std::string modelPathText = openbus::pathToUtf8(configuration.modelPath);
    std::replace(modelPathText.begin(), modelPathText.end(), '\\', '/');
    const std::filesystem::path modelPath = openbus::pathFromUtf8(modelPathText).lexically_normal();
    if (modelPath.is_absolute()) {
        return openbus::assets::resolveCaseInsensitivePath(modelPath);
    }
    return openbus::assets::resolveCaseInsensitivePath(configuration.sourcePath.parent_path() /
                                                       modelPath);
}

ModelConfig loadSceneryObjectConfig(const std::filesystem::path& configPath,
                                    const std::filesystem::path& modelRoot,
                                    openbus::scripting::SceneryObject& variables) {
    return loadModelConfig(configPath, modelRoot, ModelConfigKind::SceneryObject, variables);
}
