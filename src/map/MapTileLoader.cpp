#include "map/MapConfigLoader.h"

#include "config/ConfigurationParser.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <bit>
#include <charconv>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "map/MapConfigLoaderInternal.h"

namespace openbus::map {
using detail::appendUtf8;
using detail::checkedIndexToInt;
using detail::decodeActiveCodePageText;
using detail::decodeText;
using detail::parseEditorObjectNumber;
using detail::parseInteger;
using detail::parseReal;
using detail::parseSize;
using detail::pathFromUtf8;
using detail::pathWithSuffix;
using detail::readField;
using detail::readU32;
using detail::splitLines;
using detail::trim;
using openbus::pathToUtf8;

static MapTileData loadMapTileInternal(const MapTileReference& tile,
                                       MapChronoTileData* chronoData) {
    openbus::rendering::TraceScope trace("map", "MapConfigLoader::loadMapTile");
    MapTileData data;
    data.reference = tile;
    openbus::rendering::TraceScope readTrace("map", "MapConfigLoader::loadMapTile.readAndDecode");
    const std::vector<std::string> lines = splitLines(decodeText(tile.textPath));
    readTrace.finish();
    if (chronoData != nullptr) {
        chronoData->rawLines = lines;
        if (!lines.empty()) {
            chronoData->initialComment = lines.front();
        }
    }
    const auto isChronoRecordBoundary = [](const std::string& line) {
        constexpr std::array<std::string_view, 10> boundaries = {"[selspline]",
                                                                 "[selobject]",
                                                                 "[spline_terrain_align_2]",
                                                                 "[spline]",
                                                                 "[spline_h]",
                                                                 "[spline_terrain_align]",
                                                                 "[object]",
                                                                 "[attachObj]",
                                                                 "[splineAttachement]",
                                                                 "[splineAttachement_repeater]"};
        return std::find(boundaries.begin(), boundaries.end(), line) != boundaries.end();
    };
    std::size_t automaticRecordId = 0;
    const auto nextAutomaticRecordId = [&]() {
        if (automaticRecordId >= static_cast<std::size_t>((std::numeric_limits<int>::max)())) {
            throw std::overflow_error("Automatic map record IDs exceed the supported range in " +
                                      pathToUtf8(tile.textPath));
        }
        return -static_cast<int>(++automaticRecordId);
    };
    const auto currentTileVersion = [&]() {
        int tileVersion = 0;
        if (!data.version.empty() &&
            (!parseInteger(data.version, tileVersion) || tileVersion < 0)) {
            throw std::runtime_error("Invalid [version] in " + pathToUtf8(tile.textPath));
        }
        return tileVersion;
    };
    static const std::unordered_set<std::string> knownTileSections = {
        "[version]",
        "[terrain]",
        "[water]",
        "[variable_terrain]",
        "[variable_terrainlightmap]",
        "[spline]",
        "[spline_h]",
        "[object]",
        "[attachObj]",
        "[splineAttachement]",
        "[splineAttachement_repeater]",
        "[varparent]",
        "[spline_terrain_align]",
        "[spline_terrain_align_2]",
        "[rule]",
        "[kill_rule]",
        "[selobject]",
        "[selspline]"};
    enum class ModifierTarget { None, SceneryObject, AttachedObject, SplineAttachment, Spline };
    ModifierTarget modifierTarget = ModifierTarget::None;
    std::size_t modifierTargetIndex = 0;
    for (std::size_t cursor = 0; cursor < lines.size(); ++cursor) {
        const std::string section = trim(lines[cursor]);
        if (section.size() > 2 && section.front() == '[' && section.back() == ']') {
            const std::string keyword = section.substr(1, section.size() - 2);
            if (knownTileSections.contains(section)) {
                const char* ignoredReason = nullptr;
                if (section == "[variable_terrain]") {
                    ignoredReason = "dynamic terrain behavior is not implemented";
                } else if (section == "[variable_terrainlightmap]") {
                    ignoredReason = "dynamic terrain lightmap behavior is not implemented";
                } else if (section == "[spline_terrain_align_2]") {
                    ignoredReason =
                        "record is retained but its runtime behavior is not implemented";
                } else if ((section == "[selobject]" || section == "[selspline]") &&
                           chronoData == nullptr) {
                    ignoredReason = "Chrono selector records are only applied to Chrono map tiles";
                }
                openbus::config::logConfigurationTagStatus(
                    "map tile", tile.textPath, cursor + 1, keyword,
                    ignoredReason == nullptr ? openbus::config::ConfigurationTagStatus::Active
                                             : openbus::config::ConfigurationTagStatus::Ignored,
                    ignoredReason == nullptr ? "map tile record has runtime handling"
                                             : ignoredReason);
            } else {
                openbus::config::logConfigurationTagStatus(
                    "map tile", tile.textPath, cursor + 1, keyword,
                    openbus::config::ConfigurationTagStatus::Unknown, "unknown map tile section");
            }
        }
        const bool isModifier = section == "[varparent]" || section == "[spline_terrain_align]" ||
                                section == "[spline_terrain_align_2]" || section == "[rule]" ||
                                section == "[kill_rule]";
        if (!isModifier && section.size() > 2 && section.front() == '[' && section.back() == ']') {
            modifierTarget = ModifierTarget::None;
        }
        if (section == "[version]") {
            if (cursor + 1 >= lines.size()) {
                throw std::runtime_error("Truncated [version] in " + pathToUtf8(tile.textPath));
            }
            data.version = trim(lines[++cursor]);
            if (chronoData != nullptr) {
                chronoData->version = data.version;
            }
        } else if (chronoData != nullptr &&
                   (section == "[selobject]" || section == "[selspline]")) {
            MapChronoSelector selector;
            selector.keyword = section.substr(1, section.size() - 2);
            selector.sectionLine = cursor + 1;
            std::size_t field = cursor + 1;
            if (field < lines.size() && !isChronoRecordBoundary(trim(lines[field]))) {
                selector.rawId = lines[field];
                selector.idLine = field + 1;
                int selectorId = 0;
                if (parseInteger(trim(selector.rawId), selectorId)) {
                    selector.id = selectorId;
                } else {
                    data.diagnostics.warning(selector.idLine, selector.keyword,
                                             "selector ID is not an integer; raw text retained");
                }
                ++field;
            } else {
                data.diagnostics.warning(selector.sectionLine, selector.keyword,
                                         "selector ID is missing; source lines retained");
            }
            while (field < lines.size() && !isChronoRecordBoundary(trim(lines[field]))) {
                selector.followingLines.push_back(lines[field++]);
            }
            chronoData->selectors.push_back(std::move(selector));
            cursor = field - 1;
        } else if (section == "[terrain]") {
            data.hasTerrainMarker = true;
        } else if (section == "[water]") {
            data.hasWaterMarker = true;
        } else if (section == "[variable_terrain]") {
            data.hasVariableTerrainMarker = true;
        } else if (section == "[variable_terrainlightmap]") {
            data.hasVariableTerrainLightmapMarker = true;
        } else if (section == "[spline]" || section == "[spline_h]") {
            const bool elevated = section == "[spline_h]";
            const int tileVersion = currentTileVersion();
            const auto hasField = [tileVersion](int version) {
                return tileVersion == 0 || tileVersion >= version;
            };
            std::size_t field = cursor + 1;
            MapSplinePlacement spline;
            spline.elevated = elevated;
            std::size_t rawFieldCount = 0;
            const auto readSplineField = [&](bool allowBracketedText =
                                                 false) -> const std::string& {
                if (field >= lines.size()) {
                    throw std::runtime_error("Truncated " + section + " record in " +
                                             pathToUtf8(tile.textPath));
                }
                std::string trimmed = trim(lines[field]);
                if (knownTileSections.contains(trimmed) ||
                    (!allowBracketedText && trimmed.size() > 2 && trimmed.front() == '[' &&
                     trimmed.back() == ']')) {
                    throw std::runtime_error("Truncated " + section + " record in " +
                                             pathToUtf8(tile.textPath));
                }
                if (allowBracketedText && trimmed.size() > 2 && trimmed.front() == '[' &&
                    trimmed.back() == ']') {
                    data.diagnostics.warning(field + 1, "spline",
                                             "bracketed text field may be a section header");
                }
                const std::string& value = lines[field++];
                if (rawFieldCount < spline.rawFields.size()) {
                    spline.rawFields[rawFieldCount++] = std::move(trimmed);
                }
                return value;
            };
            if (hasField(9)) {
                readSplineField(true); // detail level
            }
            spline.assetPath = trim(readSplineField(true));
            if (hasField(6)) {
                if (!parseInteger(trim(readSplineField()), spline.splineId)) {
                    throw std::runtime_error("Invalid spline ID in " + pathToUtf8(tile.textPath));
                }
            } else {
                spline.splineId = nextAutomaticRecordId();
            }
            if (hasField(11)) {
                if (!parseInteger(trim(readSplineField()), spline.previousSplineId) ||
                    !parseInteger(trim(readSplineField()), spline.nextSplineId)) {
                    throw std::runtime_error("Invalid spline links in " +
                                             pathToUtf8(tile.textPath));
                }
            } else {
                int linkedToPrevious = -1;
                if (!parseInteger(trim(readSplineField()), linkedToPrevious)) {
                    throw std::runtime_error("Invalid legacy spline link in " +
                                             pathToUtf8(tile.textPath));
                }
                if (linkedToPrevious != -1 && !data.splines.empty()) {
                    spline.previousSplineId = data.splines.back().splineId;
                    data.splines.back().nextSplineId = spline.splineId;
                }
            }
            bool numericFieldsValid = true;
            const auto readSplineReal = [&](double& destination) {
                const bool valid = parseReal(trim(readSplineField()), destination);
                numericFieldsValid = valid && numericFieldsValid;
                return valid;
            };
            readSplineReal(spline.localX);
            readSplineReal(spline.elevation);
            readSplineReal(spline.localY);
            readSplineReal(spline.rotationDegrees);
            readSplineReal(spline.length);
            readSplineReal(spline.radius);
            readSplineReal(spline.gradientStart);
            readSplineReal(spline.gradientEnd);
            if (elevated) {
                readSplineReal(spline.heightDelta);
            }
            if (hasField(5)) {
                // The map editor serializes cant directly in percentage points.
                readSplineReal(spline.cantStart);
                readSplineReal(spline.cantEnd);
            }
            // Versions 14+ add skew at both ends before the v11+ chain texture offset.
            if (hasField(14)) {
                readSplineReal(spline.skewStart);
                readSplineReal(spline.skewEnd);
            }
            if (hasField(11)) {
                spline.chainOffsetValid = parseReal(trim(readSplineField()), spline.chainOffset);
                spline.chainOffsetMalformed = !spline.chainOffsetValid;
            }
            spline.geometryValid = numericFieldsValid;
            if (!numericFieldsValid) {
                data.diagnostics.warning(cursor + 1, elevated ? "spline_h" : "spline",
                                         "spline geometry contains invalid numeric fields");
            }
            // [mirror] is a bare marker after the numeric record, not a fixed-width field.
            if (hasField(7) && field < lines.size() && trim(lines[field]) == "mirror") {
                spline.mirrored = true;
                readSplineField();
            }
            if (elevated) {
                ++data.elevatedSplineCount;
            } else {
                ++data.splineCount;
            }
            data.splines.push_back(std::move(spline));
            modifierTarget = ModifierTarget::Spline;
            modifierTargetIndex = data.splines.size() - 1;
            cursor = field - 1;
        } else if (section == "[object]") {
            ++data.objectCount;
            const int tileVersion = currentTileVersion();
            const auto hasField = [tileVersion](int version) {
                return tileVersion == 0 || tileVersion >= version;
            };
            std::size_t field = cursor + 1;
            const auto requireObjectField = [&](std::size_t at) -> const std::string& {
                if (at >= lines.size()) {
                    throw std::runtime_error("Truncated [object] record in " +
                                             pathToUtf8(tile.textPath));
                }
                return lines[at];
            };
            MapSceneryPlacement object;
            object.label = cursor == 0 ? std::string{} : trim(lines[cursor - 1]);
            object.editorObjectNumber = parseEditorObjectNumber(object.label);
            object.line1 = trim(requireObjectField(field));
            if (hasField(9)) {
                if (!parseInteger(trim(requireObjectField(field++)), object.detailLevel)) {
                    throw std::runtime_error("Invalid [object] detail level in " +
                                             pathToUtf8(tile.textPath));
                }
            }
            object.assetPath = trim(requireObjectField(field++));
            if (hasField(6)) {
                if (!parseInteger(trim(requireObjectField(field++)), object.id)) {
                    throw std::runtime_error("Invalid [object] ID in " + pathToUtf8(tile.textPath));
                }
            } else {
                object.id = nextAutomaticRecordId();
            }
            object.transformValid = true;
            for (std::size_t axis = 0; axis < object.localPosition.size(); ++axis) {
                object.rawTransformFields[axis] = trim(requireObjectField(field++));
                object.transformValid =
                    parseReal(object.rawTransformFields[axis], object.localPosition[axis]) &&
                    object.transformValid;
            }
            const std::size_t rotationFields = hasField(12) ? 3 : (hasField(8) ? 1 : 0);
            for (std::size_t axis = 0; axis < rotationFields; ++axis) {
                object.rawTransformFields[axis + 3] = trim(requireObjectField(field++));
                object.transformValid =
                    parseReal(object.rawTransformFields[axis + 3], object.rotationDegrees[axis]) &&
                    object.transformValid;
            }
            for (std::size_t axis = rotationFields; axis < object.rotationDegrees.size(); ++axis) {
                object.rawTransformFields[axis + 3] = "0";
                object.rotationDegrees[axis] = 0.0;
            }
            if (hasField(4)) {
                std::size_t labelCount = 0;
                object.trailingField = trim(requireObjectField(field++));
                if (!parseSize(object.trailingField, labelCount) || labelCount > 4096 ||
                    labelCount > lines.size() - std::min(field, lines.size())) {
                    throw std::runtime_error("Invalid [object] label count in " +
                                             pathToUtf8(tile.textPath));
                }
                object.labels.reserve(labelCount);
                for (std::size_t index = 0; index < labelCount; ++index) {
                    object.labels.push_back(requireObjectField(field++));
                }
            }
            data.sceneryObjects.push_back(std::move(object));
            modifierTarget = ModifierTarget::SceneryObject;
            modifierTargetIndex = data.sceneryObjects.size() - 1;
            cursor = field - 1;
        } else if (section == "[attachObj]") {
            const int tileVersion = currentTileVersion();
            std::size_t field = cursor + 1;
            const auto requireField = [&](std::size_t at) -> const std::string& {
                if (at >= lines.size()) {
                    throw std::runtime_error("Truncated [attachObj] record in " +
                                             pathToUtf8(tile.textPath));
                }
                return lines[at];
            };
            MapAttachedObject object;
            object.label = cursor == 0 ? std::string{} : trim(lines[cursor - 1]);
            object.editorObjectNumber = parseEditorObjectNumber(object.label);
            object.line1 = trim(requireField(field++));
            object.assetPath = trim(requireField(field++));
            object.hasExplicitId = tileVersion >= 6;
            if (object.hasExplicitId) {
                if (!parseInteger(trim(requireField(field++)), object.id)) {
                    throw std::runtime_error("Invalid [attachObj] ID in " +
                                             pathToUtf8(tile.textPath));
                }
            } else {
                object.id = nextAutomaticRecordId();
            }
            if (!parseInteger(trim(requireField(field++)), object.attachedToObjectId)) {
                throw std::runtime_error("Invalid [attachObj] parent object ID in " +
                                         pathToUtf8(tile.textPath));
            }
            object.line5 = trim(requireField(field++));
            object.attachPointIndex = trim(requireField(field++));
            object.transformValid =
                parseInteger(object.attachPointIndex, object.attachPointIndexValue);
            for (std::size_t axis = 0; axis < object.rotationFields.size(); ++axis) {
                object.rotationFields[axis] = trim(requireField(field++));
                object.transformValid =
                    parseReal(object.rotationFields[axis], object.rotationDegrees[axis]) &&
                    object.transformValid;
            }
            object.labelCount = trim(requireField(field++));
            std::size_t labelCount = 0;
            if (parseSize(object.labelCount, labelCount) && labelCount <= 4096 &&
                labelCount <= lines.size() - std::min(field, lines.size())) {
                object.labels.reserve(labelCount);
                for (std::size_t index = 0; index < labelCount; ++index) {
                    object.labels.push_back(requireField(field++));
                }
            }
            // Preserve any remaining object-specific tail while leaving the next record's
            // description for its parser.
            while (field < lines.size()) {
                const std::string candidate = trim(lines[field]);
                if (candidate.size() > 2 && candidate.front() == '[' && candidate.back() == ']') {
                    break;
                }
                if (field + 1 < lines.size()) {
                    const std::string next = trim(lines[field + 1]);
                    if (next == "[object]" || next == "[attachObj]" ||
                        next == "[splineAttachement]" || next == "[splineAttachement_repeater]") {
                        break;
                    }
                }
                object.optionalLines.push_back(lines[field++]);
            }
            data.attachedObjects.push_back(std::move(object));
            modifierTarget = ModifierTarget::AttachedObject;
            modifierTargetIndex = data.attachedObjects.size() - 1;
            cursor = field - 1;
        } else if (section == "[splineAttachement]" || section == "[splineAttachement_repeater]") {
            const bool repeater = section == "[splineAttachement_repeater]";
            if (repeater) {
                ++data.splineRepeaterCount;
            } else {
                ++data.splineAttachmentCount;
            }
            const int tileVersion = currentTileVersion();
            if (tileVersion < 6) {
                static_cast<void>(nextAutomaticRecordId());
            }
            const bool hasDetail = tileVersion == 0 || tileVersion >= 9;
            const bool modernRotation = tileVersion == 0 || tileVersion >= 12;
            const bool hasStrings = tileVersion == 0 || tileVersion >= 4;
            std::size_t field = cursor + 1 + (hasDetail ? 1 : 0);
            const auto requireField = [&](std::size_t at) -> const std::string& {
                if (at >= lines.size()) {
                    throw std::runtime_error("Truncated " + section + " record in " +
                                             pathToUtf8(tile.textPath));
                }
                return lines[at];
            };
            MapSplineAttachment attachment;
            attachment.label = cursor == 0 ? std::string{} : trim(lines[cursor - 1]);
            attachment.editorObjectNumber = parseEditorObjectNumber(attachment.label);
            attachment.repeater = repeater;
            if (repeater) {
                if (!parseInteger(trim(requireField(field++)),
                                  attachment.repeaterMasterTileIndex) ||
                    !parseSize(trim(requireField(field++)), attachment.repeaterFirstObjectIndex)) {
                    throw std::runtime_error("Invalid repeater index in " +
                                             pathToUtf8(tile.textPath));
                }
            }
            attachment.assetPath = trim(requireField(field++));
            if (!parseInteger(trim(requireField(field++)), attachment.id) ||
                !parseInteger(trim(requireField(field++)), attachment.splineIndex)) {
                throw std::runtime_error("Invalid ID or spline index in " + section + " in " +
                                         pathToUtf8(tile.textPath));
            }
            attachment.transformValid = true;
            for (double& offset : attachment.offset) {
                attachment.transformValid =
                    parseReal(trim(requireField(field++)), offset) && attachment.transformValid;
            }
            const std::size_t rotationCount = modernRotation ? 3 : 1;
            for (std::size_t axis = 0; axis < rotationCount; ++axis) {
                attachment.transformValid =
                    parseReal(trim(requireField(field++)), attachment.rotationDegrees[axis]) &&
                    attachment.transformValid;
            }
            if (!parseReal(trim(requireField(field++)), attachment.interval) ||
                !parseReal(trim(requireField(field++)), attachment.range)) {
                attachment.transformValid = false;
            }
            if (modernRotation) {
                int tilt = 0;
                attachment.transformValid =
                    parseInteger(trim(requireField(field++)), tilt) && attachment.transformValid;
                attachment.tilt = tilt != 0;
            }
            if (hasStrings) {
                std::size_t stringCount = 0;
                if (!parseSize(trim(requireField(field++)), stringCount) || stringCount > 4096 ||
                    stringCount > lines.size() - std::min(field, lines.size())) {
                    throw std::runtime_error("Invalid label count in " + section + " in " +
                                             pathToUtf8(tile.textPath));
                }
                attachment.labels.reserve(stringCount);
                for (std::size_t index = 0; index < stringCount; ++index) {
                    attachment.labels.push_back(requireField(field++));
                }
            }
            data.splineAttachments.push_back(std::move(attachment));
            modifierTarget = ModifierTarget::SplineAttachment;
            modifierTargetIndex = data.splineAttachments.size() - 1;
            cursor = field - 1;
        } else if (section == "[varparent]") {
            if (cursor + 1 >= lines.size()) {
                throw std::runtime_error("Truncated [varparent] in " + pathToUtf8(tile.textPath));
            }
            int parentId = 0;
            if (!parseInteger(trim(lines[cursor + 1]), parentId)) {
                throw std::runtime_error("Invalid [varparent] ID in " + pathToUtf8(tile.textPath));
            }
            switch (modifierTarget) {
            case ModifierTarget::SceneryObject:
                data.sceneryObjects[modifierTargetIndex].variableParentId = parentId;
                break;
            case ModifierTarget::AttachedObject:
                data.attachedObjects[modifierTargetIndex].variableParentId = parentId;
                break;
            case ModifierTarget::SplineAttachment:
                data.splineAttachments[modifierTargetIndex].variableParentId = parentId;
                break;
            case ModifierTarget::None:
                data.diagnostics.warning(cursor + 1, "varparent",
                                         "modifier has no supported preceding tile object");
                break;
            case ModifierTarget::Spline:
                data.diagnostics.warning(cursor + 1, "varparent",
                                         "modifier is not valid for a spline record");
                break;
            }
            ++cursor;
        } else if (section == "[spline_terrain_align]") {
            switch (modifierTarget) {
            case ModifierTarget::SceneryObject:
                data.sceneryObjects[modifierTargetIndex].splineTerrainAlign = true;
                break;
            case ModifierTarget::AttachedObject:
                data.attachedObjects[modifierTargetIndex].splineTerrainAlign = true;
                break;
            case ModifierTarget::SplineAttachment:
                data.splineAttachments[modifierTargetIndex].splineTerrainAlign = true;
                break;
            case ModifierTarget::None:
            case ModifierTarget::Spline:
                data.diagnostics.warning(cursor + 1, "spline_terrain_align",
                                         "marker has no supported preceding object record");
                break;
            }
        } else if (section == "[spline_terrain_align_2]") {
            if (cursor + 1 >= lines.size()) {
                throw std::runtime_error("Truncated [spline_terrain_align_2] in " +
                                         pathToUtf8(tile.textPath));
            }
            if (modifierTarget == ModifierTarget::Spline) {
                data.splines[modifierTargetIndex].splineTerrainAlign2 = lines[cursor + 1];
            } else {
                data.diagnostics.warning(cursor + 1, "spline_terrain_align_2",
                                         "record has no supported preceding spline");
            }
            ++cursor;
        } else if (section == "[rule]" || section == "[kill_rule]") {
            MapTileRule rule;
            rule.kill = section == "[kill_rule]";
            for (std::size_t index = 0; index < rule.fields.size(); ++index) {
                const std::size_t field = cursor + index + 1;
                if (field >= lines.size()) {
                    throw std::runtime_error("Truncated " + section + " record in " +
                                             pathToUtf8(tile.textPath));
                }
                rule.fields[index] = lines[field];
            }
            switch (modifierTarget) {
            case ModifierTarget::SceneryObject:
                data.sceneryObjects[modifierTargetIndex].rules.push_back(std::move(rule));
                break;
            case ModifierTarget::AttachedObject:
                data.attachedObjects[modifierTargetIndex].rules.push_back(std::move(rule));
                break;
            case ModifierTarget::SplineAttachment:
                data.splineAttachments[modifierTargetIndex].rules.push_back(std::move(rule));
                break;
            case ModifierTarget::Spline:
                data.splines[modifierTargetIndex].rules.push_back(std::move(rule));
                break;
            case ModifierTarget::None:
                data.diagnostics.warning(cursor + 1, section.substr(1, section.size() - 2),
                                         "modifier has no supported preceding tile record");
                break;
            }
            cursor += rule.fields.size();
        } else if (section.size() > 2 && section.front() == '[' && section.back() == ']') {
            openbus::config::logUnhandledConfigurationTag("map tile", tile.textPath, cursor + 1,
                                                          section.substr(1, section.size() - 2),
                                                          "section is not implemented");
            data.diagnostics.warning(cursor + 1, section.substr(1, section.size() - 2),
                                     "map tile section is not implemented");
            MapOpaqueSection opaqueSection;
            opaqueSection.keyword = section.substr(1, section.size() - 2);
            opaqueSection.sectionLine = cursor + 1;
            opaqueSection.sourcePath = tile.textPath;
            std::size_t field = cursor + 1;
            while (field < lines.size()) {
                const std::string candidate = trim(lines[field]);
                if (candidate.size() > 2 && candidate.front() == '[' && candidate.back() == ']') {
                    break;
                }
                opaqueSection.payloadLines.push_back(lines[field++]);
            }
            data.unsupportedSections.push_back(std::move(opaqueSection));
            cursor = field - 1;
        }
    }
    if (data.version.empty()) {
        throw std::runtime_error("No [version] section found in " + pathToUtf8(tile.textPath));
    }
    if (chronoData == nullptr && !data.hasTerrainMarker) {
        throw std::runtime_error("No [terrain] section found in " + pathToUtf8(tile.textPath));
    }
    for (auto& diagnostic : data.diagnostics.entries) {
        diagnostic.sourcePath = pathToUtf8(tile.textPath);
    }
    if (chronoData != nullptr) {
        chronoData->diagnostics = data.diagnostics;
    }
    return data;
}

MapTileData loadMapTile(const MapTileReference& tile) {
    if (!tile.chronoBaseAssets.has_value()) {
        return loadMapTileInternal(tile, nullptr);
    }

    std::vector<std::filesystem::path> overlayPaths = tile.chronoOverlayPaths;
    if (overlayPaths.empty() && tile.textPath != tile.chronoBaseAssets->textPath) {
        overlayPaths.push_back(tile.textPath);
    }
    if (overlayPaths.empty()) {
        return loadMapTileInternal(tile, nullptr);
    }

    MapTileReference baseReference = tile;
    baseReference.textPath = tile.chronoBaseAssets->textPath;
    baseReference.chronoBaseAssets.reset();
    baseReference.chronoOverlayPaths.clear();
    MapTileData baseData = loadMapTileInternal(baseReference, nullptr);

    for (const std::filesystem::path& overlayPath : overlayPaths) {
        MapTileReference overlayReference = tile;
        overlayReference.textPath = overlayPath;
        overlayReference.chronoBaseAssets.reset();
        overlayReference.chronoOverlayPaths.clear();
        MapChronoTileData chronoData;
        MapTileData overlayData = loadMapTileInternal(overlayReference, &chronoData);
        for (const MapSplinePlacement& spline : overlayData.splines) {
            const auto existing = std::find_if(baseData.splines.begin(), baseData.splines.end(),
                                               [&](const MapSplinePlacement& candidate) {
                                                   return candidate.splineId == spline.splineId;
                                               });
            if (existing == baseData.splines.end()) {
                baseData.splines.push_back(spline);
            } else {
                *existing = spline;
            }
        }
        for (const MapSceneryPlacement& object : overlayData.sceneryObjects) {
            const auto matches = [&](const auto& candidate) { return candidate.id == object.id; };
            std::erase_if(baseData.attachedObjects, matches);
            std::erase_if(baseData.splineAttachments, matches);
            const auto existing = std::find_if(baseData.sceneryObjects.begin(),
                                               baseData.sceneryObjects.end(), matches);
            if (existing == baseData.sceneryObjects.end()) {
                baseData.sceneryObjects.push_back(object);
            } else {
                *existing = object;
            }
        }
        for (const MapAttachedObject& object : overlayData.attachedObjects) {
            const auto matches = [&](const auto& candidate) { return candidate.id == object.id; };
            std::erase_if(baseData.sceneryObjects, matches);
            std::erase_if(baseData.splineAttachments, matches);
            const auto existing = std::find_if(baseData.attachedObjects.begin(),
                                               baseData.attachedObjects.end(), matches);
            if (existing == baseData.attachedObjects.end()) {
                baseData.attachedObjects.push_back(object);
            } else {
                *existing = object;
            }
        }
        for (const MapSplineAttachment& attachment : overlayData.splineAttachments) {
            const auto matches = [&](const auto& candidate) {
                return candidate.id == attachment.id;
            };
            std::erase_if(baseData.sceneryObjects, matches);
            std::erase_if(baseData.attachedObjects, matches);
            const auto existing = std::find_if(baseData.splineAttachments.begin(),
                                               baseData.splineAttachments.end(), matches);
            if (existing == baseData.splineAttachments.end()) {
                baseData.splineAttachments.push_back(attachment);
            } else {
                *existing = attachment;
            }
        }
        for (const MapChronoSelector& selector : chronoData.selectors) {
            const std::size_t firstDiagnostic = baseData.diagnostics.entries.size();
            applyMapChronoSelector(baseData, selector, overlayPath);
            for (std::size_t i = firstDiagnostic; i < baseData.diagnostics.entries.size(); ++i) {
                baseData.diagnostics.entries[i].sourcePath = pathToUtf8(overlayPath);
            }
        }

        baseData.unsupportedSections.insert(baseData.unsupportedSections.end(),
                                            overlayData.unsupportedSections.begin(),
                                            overlayData.unsupportedSections.end());
        baseData.diagnostics.entries.insert(baseData.diagnostics.entries.end(),
                                            overlayData.diagnostics.entries.begin(),
                                            overlayData.diagnostics.entries.end());
    }
    baseData.splineCount = static_cast<std::size_t>(
        std::count_if(baseData.splines.begin(), baseData.splines.end(),
                      [](const MapSplinePlacement& spline) { return !spline.elevated; }));
    baseData.elevatedSplineCount = baseData.splines.size() - baseData.splineCount;
    baseData.objectCount = baseData.sceneryObjects.size();
    baseData.splineAttachmentCount = static_cast<std::size_t>(
        std::count_if(baseData.splineAttachments.begin(), baseData.splineAttachments.end(),
                      [](const MapSplineAttachment& attachment) { return !attachment.repeater; }));
    baseData.splineRepeaterCount =
        baseData.splineAttachments.size() - baseData.splineAttachmentCount;
    baseData.reference = tile;
    return baseData;
}

MapChronoTileData loadChronoTile(const std::filesystem::path& chronoTilePath) {
    MapTileReference tile;
    tile.textPath = chronoTilePath;
    MapChronoTileData chronoData;
    static_cast<void>(loadMapTileInternal(tile, &chronoData));
    return chronoData;
}

TerrainGrid loadTerrainGrid(const std::filesystem::path& terrainPath) {
    openbus::rendering::TraceScope trace("map", "MapConfigLoader::loadTerrainGrid");
    std::ifstream input(terrainPath, std::ios::binary);
    if (!input) {
        throw std::runtime_error("Could not open terrain file: " + pathToUtf8(terrainPath));
    }
    const std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(input)),
                                           std::istreambuf_iterator<char>());
    if (bytes.size() < 4) {
        throw std::runtime_error("Terrain file is shorter than its header: " +
                                 pathToUtf8(terrainPath));
    }
    const std::uint32_t intervals = readU32(bytes, 0);
    if (intervals == 0 || intervals > 1024U) {
        throw std::runtime_error("Invalid terrain grid interval count in " +
                                 pathToUtf8(terrainPath));
    }
    const std::uint64_t vertexCount = static_cast<std::uint64_t>(intervals + 1U) * (intervals + 1U);
    const std::uint64_t expectedBytes = 4U + vertexCount * 4U;
    if (expectedBytes != bytes.size()) {
        throw std::runtime_error("Terrain file size does not match its grid header: " +
                                 pathToUtf8(terrainPath));
    }

    TerrainGrid grid;
    grid.intervals = intervals;
    grid.heights.reserve(static_cast<std::size_t>(vertexCount));
    for (std::size_t offset = 4; offset < bytes.size(); offset += 4) {
        const float height = std::bit_cast<float>(readU32(bytes, offset));
        if (!std::isfinite(height)) {
            throw std::runtime_error("Non-finite terrain height in " + pathToUtf8(terrainPath));
        }
        grid.heights.push_back(height);
    }
    return grid;
}

WaterData loadWaterData(const std::filesystem::path& waterPath) {
    openbus::rendering::TraceScope trace("map", "MapConfigLoader::loadWaterData");
    std::ifstream input(waterPath, std::ios::binary);
    if (!input) {
        throw std::runtime_error("Could not open water file: " + pathToUtf8(waterPath));
    }
    const std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(input)),
                                           std::istreambuf_iterator<char>());
    if (bytes.size() < 4) {
        throw std::runtime_error("Water file is shorter than its header: " + pathToUtf8(waterPath));
    }
    const std::uint32_t surfaceCount = readU32(bytes, 0);
    constexpr std::uint32_t MAX_WATER_SURFACES = 1'000'000;
    if (surfaceCount > MAX_WATER_SURFACES) {
        throw std::runtime_error("Water surface count exceeds the supported limit in " +
                                 pathToUtf8(waterPath));
    }
    const std::uint64_t expectedBytes = 4U + static_cast<std::uint64_t>(surfaceCount) * 16U;
    if (bytes.size() != expectedBytes) {
        throw std::runtime_error("Water file size does not match its surface count: " +
                                 pathToUtf8(waterPath));
    }

    WaterData water;
    water.surfaces.reserve(surfaceCount);
    std::size_t offset = 4;
    for (std::uint32_t index = 0; index < surfaceCount; ++index) {
        WaterSurface surface;
        for (float& height : surface.heights) {
            height = std::bit_cast<float>(readU32(bytes, offset));
            offset += 4;
            if (!std::isfinite(height)) {
                throw std::runtime_error("Non-finite water height in " + pathToUtf8(waterPath));
            }
        }
        water.surfaces.push_back(surface);
    }
    return water;
}

} // namespace openbus::map
