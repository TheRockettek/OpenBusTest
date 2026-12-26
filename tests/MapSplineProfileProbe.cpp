#include "map/geometry/MapSplineProfile.h"
#include "map/geometry/MapRoadRenderGeometry.h"
#include "core/Logger.h"
#include "ProbeTempDirectory.h"

#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void requireNear(double actual, double expected, const char* message) {
    if (std::abs(actual - expected) > 1.0e-9) {
        throw std::runtime_error(std::string(message) + ": got " + std::to_string(actual));
    }
}

void runProbe(const std::filesystem::path& fixture) {
    const openbus::map::MapSplineProfile profile = openbus::map::loadMapSplineProfile(fixture);
    require(!profile.editorOnly, "runtime profile is not editor-only");
    require(profile.textures.size() == 2, "both profile textures are loaded");
    require(profile.textures[0] == "sidewalk.bmp", "first texture order is preserved");
    require(profile.textures[1] == "road.bmp", "second texture order is preserved");
    require(profile.textureAlphaModes.size() == 2 && profile.textureAlphaModes[0] == 0 &&
                profile.textureAlphaModes[1] == 1,
            "[matl_alpha] is retained for its preceding texture");
        require(profile.heightProfiles.size() == 4,
            "complete, malformed, and truncated height-profile records are retained");
    require(profile.heightProfiles[0].valid &&
                profile.heightProfiles[0].values ==
                    std::array<double, 4>{-4.0, -3.0, 0.25, 0.1} &&
                profile.heightProfiles[0].rawFields ==
                    std::array<std::string, 4>{"-4.0", "-3.0", "0.25", "0.10"},
            "height profile preserves four source fields and their numeric values");
    require(profile.heightProfiles[1].valid &&
                profile.heightProfiles[1].values ==
                    std::array<double, 4>{-3.0, 3.0, 0.1, 0.1},
            "second height-profile range is parsed in order");
    const std::optional<double> cantHalfWidth = mapSplineProfileCantHalfWidth(profile);
    require(cantHalfWidth.has_value(), "valid height-profile ranges provide a cant half-width");
    requireNear(*cantHalfWidth, 4.0,
                "cant half-width is the maximum absolute lateral height-profile extent");
    require(!profile.heightProfiles[2].valid &&
                profile.heightProfiles[2].rawFields[2] == "not-a-number",
            "malformed height values are retained but marked invalid");
    require(!profile.heightProfiles[3].valid &&
                profile.heightProfiles[3].rawFields[0] == "4.0" &&
                profile.heightProfiles[3].rawFields[1] == "5.0",
            "truncated height-profile records remain visible as invalid records");
    require(!profile.explicitCantHalfWidth.has_value(),
            "profiles without [halfcantwidth] retain the height-profile fallback");
    require(profile.sections.size() == 2, "both cross-section lanes are loaded");
    require(profile.sections[0].textureIndex == 0, "first lane uses texture zero");
    require(profile.sections[1].textureIndex == 1, "second lane uses texture one");
    require(!profile.sections[0].scaleTextureByLength &&
                profile.sections[1].scaleTextureByLength,
            "[scaleTexByLength] applies to profile sections using its preceding texture");
    require(profile.sections[0].points.size() == 2, "first lane has both profile points");
    require(profile.sections[1].points.size() == 2, "second lane has both profile points");
    requireNear(profile.sections[1].points[0].lateral, -3.0, "profile lateral offset");
    requireNear(profile.sections[1].points[0].height, 0.1, "profile height");
    requireNear(profile.sections[1].points[0].textureU, 0.995, "profile U coordinate");
    requireNear(profile.sections[1].points[0].textureVPerMeter, 0.167,
                "profile V repeat per meter");
    requireNear(profile.sections[1].points[1].lateral, 3.0,
                "leading plus sign is accepted on OMSI profile coordinates");
    require(profile.paths.size() == 2 &&
                profile.paths[0].rawFields ==
                    std::vector<std::string>{"1", "0", "-2", "0", "2"} &&
                profile.paths[0].numericFieldsValid &&
                profile.paths[0].pathTypeCode == 1 &&
                profile.paths[0].numericFields == std::vector<double>{1.0, 0.0, -2.0, 0.0, 2.0},
            "[path] payload fields and leading type code are retained");
    require(!profile.paths[1].numericFieldsValid &&
                profile.paths[1].rawFields ==
                    std::vector<std::string>{"0", "human", "2"} &&
                profile.paths[1].pathTypeCode == 0,
            "the leading path type remains available when trailing fields are nonnumeric");
    require(mapSplineProfileHasPathType(profile, 0) &&
                mapSplineProfileHasPathType(profile, 1) &&
                !mapSplineProfileHasPathType(profile, 2),
            "path-type lookup checks all records without interpreting other path fields");
    const std::vector<openbus::map::MapSplinePathOffset> humanPathOffsets =
        mapSplineProfilePathOffsets(profile, 1);
    require(humanPathOffsets.size() == 1, "valid typed path offsets are extracted");
    require(humanPathOffsets.front().pathIndex == 0,
            "path offsets retain the original [path] record index");
    requireNear(humanPathOffsets.front().lateralMeters, 0.0,
                "path lateral offset is read from the second path field");
    requireNear(humanPathOffsets.front().heightMeters, -2.0,
                "path height offset is read from the third path field");

    openbus::map::MapSplineProfile railPathProfile;
    railPathProfile.paths = {
        {{"2", "8.1", "6", "2.5", "0"}, {2.0, 8.1, 6.0, 2.5, 0.0}, true, 2},
        {{"2", "2.9", "6", "2.5", "1"}, {2.0, 2.9, 6.0, 2.5, 1.0}, true, 2},
        {{"2", "-2.9", "6", "2.5", "0"}, {2.0, -2.9, 6.0, 2.5, 0.0}, true, 2},
        {{"2", "-8.1", "6", "2.5", "1"}, {2.0, -8.1, 6.0, 2.5, 1.0}, true, 2},
    };
    require(mapSplineProfileHasPathType(railPathProfile,
                                        openbus::map::MAP_SPLINE_PATH_TYPE_RAIL),
            "rail profile paths use the authored path-type code");
    const auto railPathOffsets = mapSplineProfilePathOffsets(
        railPathProfile, openbus::map::MAP_SPLINE_PATH_TYPE_RAIL);
    require(railPathOffsets.size() == 4 && railPathOffsets[0].pathIndex == 0 &&
                railPathOffsets[3].pathIndex == 3,
            "rail path offsets preserve authored track order and path indices");
    requireNear(railPathOffsets[0].lateralMeters, 8.1, "first rail track lateral offset");
    requireNear(railPathOffsets[0].heightMeters, 6.0, "rail track height offset");
    require(!railPathOffsets[0].reversed && railPathOffsets[1].reversed &&
                !railPathOffsets[2].reversed && railPathOffsets[3].reversed,
            "rail paths retain their authored travel directions");

    openbus::map::MapSplineProfile pairedPathProfile;
    pairedPathProfile.paths = {
        {{"0", "-1.9", "0.1", "3.5", "0"}, {0.0, -1.9, 0.1, 3.5, 0.0}, true, 0},
        {{"0", "1.9", "0.1", "3.5", "1"}, {0.0, 1.9, 0.1, 3.5, 1.0}, true, 0},
        {{"0", "0", "0.1", "3.5", "2"}, {0.0, 0.0, 0.1, 3.5, 2.0}, true, 0},
        {{"0", "2.5", "0.1"}, {0.0, 2.5, 0.1}, true, 0},
        {{"1", "3", "0.2", "1", "1"}, {1.0, 3.0, 0.2, 1.0, 1.0}, true, 1},
    };
    const std::vector<openbus::map::MapSplinePathOffset> roadPathOffsets =
        mapSplineProfilePathOffsets(pairedPathProfile, 0);
    require(roadPathOffsets.size() == 4,
            "both authored lane paths are retained for a shared road spline");
    require(roadPathOffsets[0].pathIndex == 0 && roadPathOffsets[1].pathIndex == 1,
            "filtered road paths retain their original indices among all path types");
    requireNear(roadPathOffsets[0].lateralMeters, -1.9, "first lane lateral offset");
    requireNear(roadPathOffsets[1].lateralMeters, 1.9, "second lane lateral offset");
    require(!roadPathOffsets[0].reversed && roadPathOffsets[1].reversed,
            "authored forward and reverse lane direction flags are retained");
    const std::vector<openbus::map::MapSplinePathOffset> mirroredRoadPathOffsets =
        mapSplineProfilePathOffsets(pairedPathProfile, 0, true);
    requireNear(mirroredRoadPathOffsets[0].lateralMeters, 1.9,
                "mirrored spline moves the first traffic lane across the centerline");
    requireNear(mirroredRoadPathOffsets[1].lateralMeters, -1.9,
                "mirrored spline moves the second traffic lane across the centerline");
    require(mirroredRoadPathOffsets[0].reversed && !mirroredRoadPathOffsets[1].reversed,
            "mirroring reverses both directional road lanes");
    require(mirroredRoadPathOffsets[2].bidirectional && !mirroredRoadPathOffsets[2].reversed &&
                !mirroredRoadPathOffsets[3].reversed,
            "bidirectional and unspecified directions remain unchanged");
    const auto mirroredHumanPaths = mapSplineProfilePathOffsets(pairedPathProfile, 1, true);
    require(mirroredHumanPaths.size() == 1 && mirroredHumanPaths[0].reversed &&
                mirroredHumanPaths[0].lateralMeters == -3.0,
            "mirrored pedestrian path retains its authored direction");
    const auto authoredPaths = mapSplineProfilePathOffsets(
        pairedPathProfile, 0, true, openbus::map::MirroredRoadDirectionPolicy::Authored);
    require(!authoredPaths[0].reversed && authoredPaths[1].reversed &&
                authoredPaths[0].lateralMeters == 1.9,
            "authored mode retains prior mirrored road directions");
    openbus::map::MapSplineProfile oneWayProfile;
    oneWayProfile.paths = {pairedPathProfile.paths[0], pairedPathProfile.paths[2]};
    const auto oneWay = mapSplineProfilePathOffsets(oneWayProfile, 0, true);
    require(oneWay.size() == 2 && oneWay[0].reversed && oneWay[1].bidirectional,
            "mirrored one-way roads reverse while bidirectional paths remain unchanged");
    const auto oneWayAuthored = mapSplineProfilePathOffsets(
        oneWayProfile, 0, true, openbus::map::MirroredRoadDirectionPolicy::Authored);
    require(!oneWayAuthored[0].reversed && oneWayAuthored[1].bidirectional,
            "authored mode preserves mirrored one-way road directions");
    using openbus::map::MirroredRoadDirectionPolicy;
    using openbus::map::parseMirroredRoadDirectionPolicy;
    require(parseMirroredRoadDirectionPolicy("") == MirroredRoadDirectionPolicy::Correct &&
                parseMirroredRoadDirectionPolicy("correct") ==
                    MirroredRoadDirectionPolicy::Correct &&
                parseMirroredRoadDirectionPolicy("authored") ==
                    MirroredRoadDirectionPolicy::Authored &&
                !parseMirroredRoadDirectionPolicy("invalid"),
            "mirrored road policy accepts documented values and rejects invalid ones");
}

void runExplicitCantWidthProbe(const std::filesystem::path& fixture) {
    const openbus::map::MapSplineProfile profile = openbus::map::loadMapSplineProfile(fixture);
    require(profile.explicitCantHalfWidth.has_value(), "explicit cant half-width is parsed");
    requireNear(*profile.explicitCantHalfWidth, 2.5, "explicit cant half-width value");
    require(profile.heightProfiles.size() == 1 && profile.heightProfiles.front().valid,
            "height-profile fallback data is retained alongside the explicit width");
    const std::optional<double> cantHalfWidth = mapSplineProfileCantHalfWidth(profile);
    require(cantHalfWidth.has_value(), "explicit cant half-width is effective");
    requireNear(*cantHalfWidth, 2.5,
                "explicit [halfcantwidth] overrides the wider height-profile extent");
}

void runNoCollisionProbe(const std::filesystem::path& fixture) {
    const openbus::map::MapSplineProfile profile = openbus::map::loadMapSplineProfile(fixture);
    require(profile.noCollision, "[nocollision] is retained as a spline-profile flag");
    require(profile.sections.size() == 1 && profile.sections.front().points.size() == 2,
            "[nocollision] does not discard the profile's renderable cross-section");
    require(profile.textures.size() == 1 && profile.textures.front() == "road.bmp",
            "[nocollision] leaves the profile texture mapping intact");
}

void runMixedCaseAndDisabledProbe(const std::filesystem::path& fixture) {
    const openbus::map::MapSplineProfile profile = openbus::map::loadMapSplineProfile(fixture);
    require(!profile.noCollision, "disabled profile markers do not affect collision");
    require(profile.textures.size() == 1 && profile.textures.front() == "RoadMixedCase.BMP",
            "mixed-case directives retain the authored texture name");
    require(profile.textureAlphaModes.size() == 1 && profile.textureAlphaModes.front() == 2,
            "mixed-case alpha directive applies to the texture");
    require(profile.explicitCantHalfWidth == 2.5, "mixed-case cant width is parsed");
    require(profile.sections.size() == 1 && profile.sections.front().textureIndex == 0 &&
                profile.sections.front().scaleTextureByLength &&
                profile.sections.front().points.size() == 2,
            "mixed-case profile records are parsed while disabled geometry is excluded");
    requireNear(profile.sections.front().points.front().lateral, -2.0,
                "enabled profile geometry remains intact");
    require(profile.paths.size() == 1 && profile.paths.front().pathTypeCode == 0 &&
                profile.paths.front().numericFieldsValid,
            "mixed-case path directives retain their payload");
}

void runMalformedProfileProbe(const std::filesystem::path& fixture) {
    const openbus::map::MapSplineProfile profile = openbus::map::loadMapSplineProfile(fixture);
    require(profile.sections.size() == 2 && profile.sections[0].points.size() == 2 &&
                profile.sections[1].points.size() == 1,
            "malformed points and strips are ignored without losing following records");
    requireNear(profile.sections[0].points[1].lateral, 2.0,
                "parsing resumes at the next directive after a truncated point");
    requireNear(profile.sections[1].points[0].lateral, 4.0,
                "a valid strip following an invalid index is retained");
}

void runPatchworkFallbackProbe(const std::filesystem::path& fixture) {
    {
        std::ofstream output(fixture);
        output << "[texture]\n"
                  "asphalt_atlas.bmp\n"
                  "[patchwork_chain]\n"
                  "5\n"
                  "AAAABBAACAAADAAAA\n"
                  "0011311111111133\n"
                  "0000000000000000\n"
                  "[matl]\n"
                  "asphalt_base.bmp\n"
                  "0\n"
                  "[matl_alpha]\n"
                  "2\n"
                  "[profile]\n"
                  "0\n"
                  "[profilepnt]\n"
                  "-4\n"
                  "0.1\n"
                  "0\n"
                  "0.2\n"
                  "[profilepnt]\n"
                  "4\n"
                  "0.1\n"
                  "1\n"
                  "0.2\n";
        require(output.good(), "patchwork fallback fixture is written");
    }

    const openbus::map::MapSplineProfile profile = openbus::map::loadMapSplineProfile(fixture);
    require(profile.textures.size() == 1 && profile.textures.front() == "asphalt_base.bmp",
            "unsupported patchwork uses the declared base material texture");
    require(profile.textureAlphaModes.size() == 1 && profile.textureAlphaModes.front() == 2,
            "the base material keeps its authored alpha mode");
    require(profile.sections.size() == 1 && profile.sections.front().textureIndex == 0 &&
                profile.sections.front().points.size() == 2,
            "patchwork fallback preserves the road profile strip");
    require(profile.unsupportedDirectives.size() == 1 &&
                profile.unsupportedDirectives.front().keyword == "patchwork_chain",
            "unsupported patchwork variation remains explicitly diagnosed");

    const std::filesystem::path textureDirectory = fixture.parent_path() / "texture";
    std::filesystem::create_directories(textureDirectory);
    const std::filesystem::path baseTexture = textureDirectory / "asphalt_base.bmp";
    {
        std::ofstream output(baseTexture, std::ios::binary);
        output.put('x');
        require(output.good(), "base asphalt texture fixture is written");
    }

    openbus::map::MapRoadSplineRenderInput input;
    input.spline.geometryValid = true;
    input.spline.splineId = 1;
    input.spline.length = 5.0;
    input.profilePath = fixture;
    input.profile = &profile;
    const auto batches = openbus::map::prepareMapRoadRenderBatches(
        0, 0, openbus::map::MapCoordinates{}, fixture.parent_path(),
        std::span<const openbus::map::MapRoadSplineRenderInput>(&input, 1));
    require(batches.size() == 1 && batches.begin()->second.textured &&
                batches.begin()->second.texturePath == baseTexture,
            "road rendering resolves the patchwork base material texture");
}

void runExtendedPathProbe(const std::filesystem::path& fixture) {
    {
        std::ofstream output(fixture);
        output << "[path]\n0\n-3\n0.2\n2.5\n0\n"
                  "[path_2]\n0\n-1.5\n0.2\n2.5\n1\n-0.05\n"
                  "[path_2]\n0\n1.5\ninvalid\n2.5\n0\n0.05\n"
                  "[path_2]\n0\n1.5\nnan\n2.5\n0\n0.05\n"
                  "[path_2]\n0\n2\n[path]\n0\n3\n0.2\n2.5\n0\n"
                  "[texture]\nroad.bmp\n";
        require(output.good(), "extended path fixture is written");
    }
    const auto profile = openbus::map::loadMapSplineProfile(fixture);
    require(profile.extendedPaths.size() == 4 && profile.extendedPaths[0].valid &&
                profile.extendedPaths[0].values ==
                    std::array<double, 6>{0.0, -1.5, 0.2, 2.5, 1.0, -0.05},
            "extended path retains the six native parser fields");
    require(!profile.extendedPaths[1].valid &&
                profile.extendedPaths[1].rawFields[2] == "invalid" &&
                !profile.extendedPaths[2].valid &&
                profile.extendedPaths[2].rawFields[2] == "nan" &&
                !profile.extendedPaths[3].valid &&
                profile.extendedPaths[3].rawFields[1] == "2" &&
                profile.extendedPaths[3].rawFields[2].empty() &&
                profile.extendedPaths[3].sourceLine == 28 &&
                profile.extendedPaths[0].sourcePathIndex == 1 &&
                profile.extendedPaths[3].sourcePathIndex == 4,
            "malformed and truncated extended paths remain visible but invalid");
    const auto offsets = mapSplineProfilePathOffsets(profile, 0);
    require(profile.paths.size() == 2 && profile.paths[0].numericFieldsValid &&
                profile.paths[1].numericFieldsValid && profile.textures.size() == 1 &&
                offsets.size() == 2 && offsets[0].pathIndex == 0 && offsets[1].pathIndex == 5,
            "extended paths preserve authored indices without entering runtime paths");
    require(profile.unsupportedDirectives.size() == 4,
            "every extended path remains diagnosed as unsupported");
}

void runPathRecordBoundaryProbe(const std::filesystem::path& fixture) {
    {
        std::ofstream output(fixture);
        output << "[path]\n0\n-1.5\n0.1\n3\n1\n\n"
                  "Pedestrians on the right:\n42\n"
                  "[path]\n1\n2\n0.2\n1\n0\n\nNext section\n"
                  "[path]\n0\n3\n0.3\n"
                  "[texture]\nroad.bmp\n";
        require(output.good(), "path boundary fixture is written");
    }
    const auto profile = openbus::map::loadMapSplineProfile(fixture);
    require(profile.paths.size() == 3 && profile.paths[0].numericFieldsValid &&
                profile.paths[0].rawFields.size() == 5 &&
                profile.paths[1].numericFieldsValid && profile.paths[1].rawFields.size() == 5,
            "text after five authored path fields is not part of the record");
    require(profile.paths[2].numericFieldsValid && profile.paths[2].rawFields.size() == 3 &&
                profile.textures.size() == 1,
            "short-path compatibility and the following section are preserved");
    const auto roads = mapSplineProfilePathOffsets(profile, 0);
    const auto pedestrians = mapSplineProfilePathOffsets(profile, 1);
    require(roads.size() == 2 && roads[0].pathIndex == 0 && roads[1].pathIndex == 2 &&
                pedestrians.size() == 1 && pedestrians[0].pathIndex == 1 &&
                roads[0].reversed,
            "paths followed by labels retain their authored offsets, indices, and direction");
}

void runInstalledProfileSmoke(const std::filesystem::path& path) {
    const openbus::map::MapSplineProfile profile = openbus::map::loadMapSplineProfile(path);
    require(!profile.editorOnly, "selected installed road profile is runtime-visible");
    require(!profile.textures.empty(), "installed profile provides textures");
        require(profile.textureAlphaModes.size() == profile.textures.size(),
            "installed profile retains one alpha mode per texture");
    for (const openbus::map::MapSplineHeightProfile& heightProfile : profile.heightProfiles) {
        require(heightProfile.valid, "installed profile height records are numeric and complete");
    }
    std::size_t validExtendedPaths = 0;
    for (const auto& path : profile.extendedPaths) {
        validExtendedPaths += path.valid ? 1 : 0;
    }
    std::cout << "extended paths retained: " << profile.extendedPaths.size()
              << ", complete and numeric: " << validExtendedPaths << '\n';
    std::cout << "ordinary paths retained: " << profile.paths.size()
              << ", routable road: "
              << mapSplineProfilePathOffsets(profile, openbus::map::MAP_SPLINE_PATH_TYPE_ROAD)
                     .size()
              << ", human: "
              << mapSplineProfilePathOffsets(profile, openbus::map::MAP_SPLINE_PATH_TYPE_HUMAN)
                     .size()
              << ", rail: "
              << mapSplineProfilePathOffsets(profile, openbus::map::MAP_SPLINE_PATH_TYPE_RAIL)
                     .size()
              << '\n';
    std::size_t renderableSections = 0;
    std::size_t shortSections = 0;
    std::size_t invalidTextureSections = 0;
    for (const openbus::map::MapSplineProfileSection& section : profile.sections) {
        if (section.points.size() < 2) {
            ++shortSections;
        } else if (section.textureIndex < 0 ||
                   static_cast<std::size_t>(section.textureIndex) >= profile.textures.size()) {
            ++invalidTextureSections;
        } else {
            ++renderableSections;
        }
    }
    Logger::Flush();
    std::cout << "profile strips: " << profile.sections.size()
              << ", renderable: " << renderableSections << ", fewer than two points: "
              << shortSections << ", invalid texture index: " << invalidTextureSections << '\n';
    require(renderableSections != 0, "installed profile has a textured cross-section strip");
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 4 && std::string(argv[1]) != "--inspect") {
            const std::filesystem::path diagnosticsDirectory =
                openbus::probe::makeProbeDirectory("openbus-map-spline-profile-probe");
            try {
                const std::filesystem::path logPath = diagnosticsDirectory / "diagnostics.log";
                const std::string logPathText = logPath.string();
#ifdef _WIN32
                if (_putenv_s("OPENBUS_LOG_FILE", logPathText.c_str()) != 0) {
#else
                if (setenv("OPENBUS_LOG_FILE", logPathText.c_str(), 1) != 0) {
#endif
                    throw std::runtime_error("could not configure spline-profile diagnostic log");
                }

                runProbe(argv[1]);
                runExplicitCantWidthProbe(argv[2]);
                runNoCollisionProbe(argv[3]);
                runMixedCaseAndDisabledProbe(
                    std::filesystem::path(argv[1]).parent_path() / "map_spline_profile_mixed_case.sli");
                runMalformedProfileProbe(
                    std::filesystem::path(argv[1]).parent_path() / "map_spline_profile_malformed.sli");
                runPatchworkFallbackProbe(diagnosticsDirectory / "patchwork_fallback.sli");
                runExtendedPathProbe(diagnosticsDirectory / "extended_path.sli");
                runPathRecordBoundaryProbe(diagnosticsDirectory / "path_record_boundary.sli");

                const std::filesystem::path statusPath = diagnosticsDirectory / "status.sli";
                {
                    std::ofstream statusFile(statusPath);
                    statusFile << "[profilepnt]\n0\n0\n0\n0\n"
                                  "[onlyeditor]\n[nocollision]\n"
                                  "[texture]\nroad.bmp\n[matl]\nroad.bmp\n0\n"
                                  "[matl_alpha]\n1\n[texture]\nroad2.bmp\n"
                                  "[matl]\nother.bmp\n0\n"
                                  "[scaletexbylength]\n[profile]\n0\n"
                                  "[profilepnt]\n-1\n0\n0\n0\n"
                                  "[unknown_spline_profile]\n";
                }
                static_cast<void>(openbus::map::loadMapSplineProfile(statusPath));
                Logger::Flush();
                std::ifstream logInput(logPath);
                const std::string log((std::istreambuf_iterator<char>(logInput)),
                                      std::istreambuf_iterator<char>());
                require(logInput.is_open() &&
                            log.find("Configuration tag [onlyeditor] recognized and active") !=
                                std::string::npos &&
                            log.find("Configuration tag [matl] recognized and active") !=
                                std::string::npos &&
                            log.find("Configuration tag [matl] recognized but ignored") !=
                                std::string::npos &&
                            log.find("Configuration tag [matl_alpha] recognized and active") !=
                                std::string::npos &&
                            log.find("Configuration tag [profilepnt] recognized but ignored") !=
                                std::string::npos &&
                            log.find("Configuration tag [profilepnt] recognized and active") !=
                                std::string::npos &&
                            log.find("Unhandled configuration tag [unknown_spline_profile]:") !=
                                std::string::npos &&
                            log.find("Unhandled configuration tag [unknown_spline_profile]:") ==
                                log.rfind("Unhandled configuration tag "
                                          "[unknown_spline_profile]:") &&
                            log.find("Configuration tag [unknown_spline_profile] unknown") ==
                                std::string::npos,
                        "spline-profile unknowns get one source-located warning");
            } catch (...) {
                openbus::probe::removeProbeDirectory(diagnosticsDirectory);
                throw;
            }
            openbus::probe::removeProbeDirectory(diagnosticsDirectory);
        } else if (argc == 3 && std::string(argv[1]) == "--inspect") {
            runInstalledProfileSmoke(argv[2]);
        } else if (argc == 3 && std::string(argv[1]) == "--malformed") {
            runMalformedProfileProbe(argv[2]);
        } else {
            throw std::runtime_error(
                "expected <fixture> <explicit-width-fixture> <no-collision-fixture> or "
                "--inspect <installed-profile> or --malformed <fixture>");
        }
    } catch (const std::exception& error) {
        std::cerr << "map spline profile probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
