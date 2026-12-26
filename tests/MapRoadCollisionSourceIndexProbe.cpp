#include "map/collision/MapRoadCollisionSourceIndex.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

using namespace openbus::map;
using Verification = MapRoadSourceVerification;
using State = MapRoadSourceIndexState;
using Index = MapRoadCollisionSourceIndex;
constexpr auto verified = Verification::IndependentlyVerified; // Fixture-only evidence.

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void writeText(const std::filesystem::path& path, const std::string& text) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output || !(output << text)) {
        throw std::runtime_error("failed to write road index fixture");
    }
}

bool hasSource(const MapRoadSourceQuery& query, Index::Tile source) {
    return std::find(query.sources.begin(), query.sources.end(), source) != query.sources.end();
}

MapRoadCollisionResult triangle(double x0, double y0, double x1, double y1) {
    MapRoadCollisionResult result;
    result.splineSourceTile = Index::Tile{0, 0};
    result.tilesVisited = 1;
    result.splineSectionsAdded = 1;
    result.connectionIndexFinalized = true;
    StaticCollisionMesh mesh;
    mesh.vertices = {x0, y0, 0.0, x1, y0, 0.0, x0, y1, 0.0};
    mesh.indices = {0, 1, 2};
    result.meshes.push_back(std::move(mesh));
    return result;
}

void actualGeometryFixture(const std::filesystem::path& root) {
    const auto mapRoot = root / "map";
    const auto omsiRoot = root / "omsi";
    writeText(omsiRoot / "Splines" / "Test.sli",
              "[texture]\nroad.bmp\n[profile]\n0\n"
              "[profilepnt]\n-2\n0\n0\n0.2\n[profilepnt]\n2\n0\n1\n0.2\n");
    MapDefinition map;
    map.rootPath = mapRoot;
    MapTileReference road;
    road.textPath = mapRoot / "road.map";
    MapTileReference empty;
    empty.x = -1;
    empty.textPath = mapRoot / "empty.map";
    writeText(road.textPath, "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Test.sli\n"
                             "10\n0\n0\n290\n0\n20\n90\n1220\n0\n0\n0\n0\n0\n0\n0\n0\n");
    writeText(empty.textPath, "[version]\n12\n[terrain]\n");
    map.tiles = {road, empty};
    const auto connections = loadMapRoadConnections(map, omsiRoot);
    const auto built = buildMapSplineCollisionTile(map, omsiRoot, 0, 0, &connections);
    const auto emptyResult = buildMapSplineCollisionTile(map, omsiRoot, -1, 0, &connections);
    require(built.splineSourceTile == Index::Tile{0, 0} && !built.meshes.empty() &&
                built.skippedSplines == 0 && built.skippedProfiles == 0 &&
                built.profilesWithCollisionInputIssues == 0,
            "long road fixture must produce source-tagged collision");
    require(emptyResult.splineSourceTile == Index::Tile{-1, 0} && emptyResult.meshes.empty(),
            "empty fixture must produce an empty source-tagged result");
    MapTileReference unknownSection;
    unknownSection.x = 21;
    unknownSection.textPath = mapRoot / "unknown-section.map";
    writeText(unknownSection.textPath,
              "[version]\n12\n[terrain]\n[future_section]\nopaque payload\n");
    map.tiles.push_back(unknownSection);
    const auto unknownResult =
        buildMapSplineCollisionTile(map, omsiRoot, unknownSection.x, 0, &connections);
    Index unknownIndex(map.coordinates.tileSize, {{unknownSection.x, 0}}, verified);
    unknownIndex.report({unknownSection.x, 0}, &unknownResult, verified);
    require(unknownResult.unsupportedTileSections == 1 &&
                unknownResult.firstUnsupportedTileSection.find("[future_section]") !=
                    std::string::npos &&
                unknownIndex.query({100, 100}).globallyUnknown,
            "unknown tile sections cannot be treated as an empty verified road source");
    MapTileReference ambiguousText;
    ambiguousText.x = 22;
    ambiguousText.textPath = mapRoot / "ambiguous-text.map";
    writeText(ambiguousText.textPath,
              "[version]\n14\n[terrain]\n[spline]\n[future_section]\nSplines/Test.sli\n"
              "10\n0\n0\n290\n0\n20\n90\n10\n0\n0\n0\n0\n0\n0\n0\n0\n");
    map.tiles.push_back(ambiguousText);
    const auto ambiguousResult =
        buildMapSplineCollisionTile(map, omsiRoot, ambiguousText.x, 0, &connections);
    Index ambiguousIndex(map.coordinates.tileSize, {{ambiguousText.x, 0}}, verified);
    ambiguousIndex.report({ambiguousText.x, 0}, &ambiguousResult, verified);
    require(!ambiguousResult.meshes.empty() && ambiguousResult.tileInputDiagnostics == 1 &&
                ambiguousIndex.query({100, 100}).globallyUnknown,
            "ambiguous bracketed spline text retains geometry but remains unknown");

    MapTileReference chrono;
    chrono.x = 23;
    chrono.textPath = mapRoot / "chrono.map";
    chrono.chronoBaseAssets = MapChronoBaseAssets{};
    chrono.chronoBaseAssets->textPath = road.textPath;
    chrono.chronoOverlayPaths.push_back(chrono.textPath);
    writeText(chrono.textPath, "[version]\n14\n[selspline]\n10\n[future_op]\n");
    map.tiles.push_back(chrono);
    const auto chronoResult = buildMapSplineCollisionTile(map, omsiRoot, chrono.x, 0, &connections);
    Index chronoIndex(map.coordinates.tileSize, {{chrono.x, 0}}, verified);
    chronoIndex.report({chrono.x, 0}, &chronoResult, verified);
    require(chronoResult.unsupportedTileSections == 0 && chronoResult.tileInputDiagnostics != 0 &&
                chronoResult.firstTileInputDiagnostic.find("[future_op]") != std::string::npos &&
                chronoResult.firstTileInputDiagnostic.find("chrono.map:") != std::string::npos &&
                chronoIndex.query({100, 100}).globallyUnknown,
            "unimplemented Chrono selector operations remain globally unknown");

    writeText(omsiRoot / "Splines" / "Unsupported.sli",
              "[texture]\nroad.bmp\n[profile]\n0\n"
              "[profilepnt]\n-2\n0\n0\n0.2\n[profilepnt]\n2\n0\n1\n0.2\n"
              "[future_profile_directive]\n");
    MapTileReference unsupportedProfile;
    unsupportedProfile.x = 24;
    unsupportedProfile.textPath = mapRoot / "unsupported-profile.map";
    writeText(unsupportedProfile.textPath,
              "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Unsupported.sli\n"
              "10\n0\n0\n290\n0\n20\n90\n10\n0\n0\n0\n0\n0\n0\n0\n0\n");
    map.tiles.push_back(unsupportedProfile);
    const auto unsupportedResult =
        buildMapSplineCollisionTile(map, omsiRoot, unsupportedProfile.x, 0, &connections);
    Index unsupportedIndex(map.coordinates.tileSize, {{unsupportedProfile.x, 0}}, verified);
    unsupportedIndex.report({unsupportedProfile.x, 0}, &unsupportedResult, verified);
    require(!unsupportedResult.meshes.empty() &&
                unsupportedResult.profilesWithUnsupportedDirectives == 1 &&
                unsupportedResult.firstUnsupportedProfileDirective.find(
                    "[future_profile_directive]") != std::string::npos &&
                unsupportedIndex.query({100, 100}).globallyUnknown,
            "unsupported profile directives preserve geometry but remain globally unknown");
    const auto& roadVertices = built.meshes.front().vertices;
    double farthestX = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < roadVertices.size(); i += 3) {
        farthestX = std::max(farthestX, roadVertices[i]);
    }
    require(farthestX > 1500.0, "fixture geometry must actually extend past four tiles");

    Index index(map.coordinates.tileSize, {{0, 0}, {-1, 0}}, verified);
    index.report({0, 0}, &built, verified);
    require(index.query({4, 0}).globallyUnknown, "unreported source is globally unknown");
    index.report({-1, 0}, &emptyResult, verified);
    require(index.sourceState({-1, 0}) == State::Empty &&
                index.sourceState({0, 0}) == State::Indexed,
            "empty and indexed sources must be distinct");
    for (int x = 0; x <= 4; ++x) {
        const auto query = index.query({x, 0});
        require(!query.globallyUnknown && hasSource(query, {0, 0}),
                "long road must map its source across more than a fixed halo");
    }
    require(!hasSource(index.query({7, 0}), {0, 0}), "distant tile should be outside bounds");
    for (const auto& mesh : built.meshes) {
        for (std::size_t i = 0; i < mesh.vertices.size(); i += 3) {
            const int x = static_cast<int>(std::floor(mesh.vertices[i] / map.coordinates.tileSize));
            const int y =
                static_cast<int>(std::floor(mesh.vertices[i + 1] / map.coordinates.tileSize));
            require(hasSource(index.query({x, y}), {0, 0}),
                    "every actual collision vertex must map back to its authored source");
        }
    }
    MapTileReference missing;
    missing.x = 2;
    missing.textPath = mapRoot / "missing.map";
    map.tiles.push_back(missing);
    bool failed = false;
    try {
        (void)buildMapSplineCollisionTile(map, omsiRoot, 2, 0, &connections);
    } catch (const std::exception&) {
        failed = true;
    }
    require(failed, "missing source must fail the builder");
    Index failedIndex(map.coordinates.tileSize, {{0, 0}, {2, 0}}, verified);
    failedIndex.report({0, 0}, &built, verified);
    failedIndex.report({2, 0}, nullptr, verified);
    require(failedIndex.sourceState({2, 0}) == State::Unknown &&
                failedIndex.query({100, 100}).globallyUnknown &&
                hasSource(failedIndex.query({4, 0}), {0, 0}),
            "failed source is globally unknown without losing known mappings");
    MapDefinition missingNeighborMap;
    missingNeighborMap.rootPath = mapRoot;
    missingNeighborMap.tiles = {road, missing};
    const auto incompleteConnections = loadMapRoadConnections(missingNeighborMap, omsiRoot);
    const auto withIncompleteConnections =
        buildMapSplineCollisionTile(missingNeighborMap, omsiRoot, 0, 0, &incompleteConnections);
    Index incompleteConnectionsIndex(map.coordinates.tileSize, {{0, 0}}, verified);
    incompleteConnectionsIndex.report({0, 0}, &withIncompleteConnections, verified);
    require(withIncompleteConnections.connectionInputIssues != 0 &&
                withIncompleteConnections.firstConnectionInputIssue.find("missing.map") !=
                    std::string::npos &&
                incompleteConnectionsIndex.query({100, 100}).globallyUnknown,
            "a failed connection-source tile makes even other road sources unknown");
    const auto invalidBasePath = mapRoot / "invalid-base.map";
    const auto validOverlayPath = mapRoot / "valid-overlay.map";
    writeText(invalidBasePath,
              "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Test.sli\n"
              "10\n0\n0\ninvalid\n0\n20\n90\n10\n0\n0\n0\n0\n0\n0\n0\n0\n");
    writeText(validOverlayPath, "[version]\n14\n");
    MapTileReference invalidChrono;
    invalidChrono.textPath = validOverlayPath;
    invalidChrono.chronoBaseAssets = MapChronoBaseAssets{};
    invalidChrono.chronoBaseAssets->textPath = invalidBasePath;
    invalidChrono.chronoOverlayPaths.push_back(validOverlayPath);
    MapDefinition invalidChronoMap;
    invalidChronoMap.rootPath = mapRoot;
    invalidChronoMap.tiles = {invalidChrono};
    const auto invalidChronoConnections = loadMapRoadConnections(invalidChronoMap, omsiRoot);
    require(invalidChronoConnections.inputIssueCount() != 0 &&
                invalidChronoConnections.firstInputIssue().find("invalid-base.map:") !=
                    std::string::npos,
            "connection diagnostics identify invalid base geometry under a Chrono overlay");

    MapRoadConnectionIndex unresolvedConnections;
    auto unresolvedSpline = loadMapTile(road).splines.front();
    unresolvedSpline.nextSplineId = 999;
    unresolvedConnections.addSpline(unresolvedSpline, 0, 0);
    unresolvedConnections.finalize();
    const auto withUnresolvedConnections =
        buildMapSplineCollisionTile(map, omsiRoot, 0, 0, &unresolvedConnections);
    Index unresolvedIndex(map.coordinates.tileSize, {{0, 0}}, verified);
    unresolvedIndex.report({0, 0}, &withUnresolvedConnections, verified);
    require(withUnresolvedConnections.unresolvedConnections != 0 &&
                unresolvedIndex.query({100, 100}).globallyUnknown,
            "an unmatched authored spline connection prevents verified coverage");
    MapRoadConnectionIndex unfinalizedConnections;
    const auto unfinalizedResult =
        buildMapSplineCollisionTile(map, omsiRoot, 0, 0, &unfinalizedConnections);
    Index unfinalizedIndex(map.coordinates.tileSize, {{0, 0}}, verified);
    unfinalizedIndex.report({0, 0}, &unfinalizedResult, verified);
    require(!unfinalizedResult.connectionIndexFinalized &&
                unfinalizedIndex.query({100, 100}).globallyUnknown,
            "an unfinalized connection index prevents verified coverage");
    MapRoadConnectionIndex duplicateConnections;
    duplicateConnections.addSpline(unresolvedSpline, 0, 0);
    duplicateConnections.addSpline(unresolvedSpline, 1, 0);
    duplicateConnections.finalize();
    require(duplicateConnections.unresolvedConnectionCount() != 0,
            "duplicate spline identities remain explicitly unresolved");
    MapRoadConnectionIndex zeroIdConnections;
    unresolvedSpline.splineId = 0;
    zeroIdConnections.addSpline(unresolvedSpline, 0, 0);
    zeroIdConnections.finalize();
    const auto zeroIdCount = zeroIdConnections.unresolvedConnectionCount();
    zeroIdConnections.finalize();
    require(zeroIdCount != 0 && zeroIdConnections.unresolvedConnectionCount() == zeroIdCount,
            "linked zero-ID splines remain unresolved across repeated finalization");
    require(!buildMapSplineCollisionTile(map, omsiRoot, 99, 99, &connections)
                 .splineSourceTile.has_value(),
            "missing coordinate cannot masquerade as an empty source");

    MapTileReference malformed;
    malformed.x = 3;
    malformed.textPath = mapRoot / "malformed.map";
    writeText(malformed.textPath, "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Test.sli\n"
                                  "10\n0\n0\n290\n0\n20\ninvalid\n10\n0\n0\n0\n0\n0\n0\n0\n0\n");
    map.tiles.push_back(malformed);
    const auto malformedResult = buildMapSplineCollisionTile(map, omsiRoot, 3, 0, &connections);
    Index malformedIndex(map.coordinates.tileSize, {{3, 0}}, verified);
    malformedIndex.report({3, 0}, &malformedResult, verified);
    require(malformedResult.skippedSplines != 0 &&
                malformedIndex.sourceState({3, 0}) == State::Unknown &&
                malformedIndex.query({100, 100}).globallyUnknown,
            "malformed source must not look empty or be localized to its source tile");

    MapTileReference malformedOffset;
    malformedOffset.x = 20;
    malformedOffset.textPath = mapRoot / "malformed-offset.map";
    writeText(malformedOffset.textPath,
              "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Test.sli\n"
              "10\n0\n0\n290\n0\n20\n90\n10\n0\n0\n0\n0\n0\n0\n0\ninvalid\n");
    map.tiles.push_back(malformedOffset);
    const auto offsetResult =
        buildMapSplineCollisionTile(map, omsiRoot, malformedOffset.x, 0, &connections);
    Index offsetIndex(map.coordinates.tileSize, {{malformedOffset.x, 0}}, verified);
    offsetIndex.report({malformedOffset.x, 0}, &offsetResult, verified);
    require(!offsetResult.meshes.empty() && offsetResult.malformedSplineChainOffsets == 1 &&
                offsetIndex.query({100, 100}).globallyUnknown,
            "malformed authored texture offset must retain fallback geometry but remain unknown");

    MapTileReference missingProfile;
    missingProfile.x = 4;
    missingProfile.textPath = mapRoot / "missing-profile.map";
    writeText(missingProfile.textPath,
              "[version]\n14\n[terrain]\n[spline]\n0\nSplines/Missing.sli\n"
              "10\n0\n0\n290\n0\n20\n90\n10\n0\n0\n0\n0\n0\n0\n0\n0\n");
    map.tiles.push_back(missingProfile);
    const auto missingProfileResult =
        buildMapSplineCollisionTile(map, omsiRoot, 4, 0, &connections);
    Index missingProfileIndex(map.coordinates.tileSize, {{4, 0}}, verified);
    missingProfileIndex.report({4, 0}, &missingProfileResult, verified);
    require(missingProfileResult.skippedProfiles != 0 &&
                missingProfileIndex.query({100, 100}).globallyUnknown,
            "omitted profile must be globally unknown");

    const std::string validStrip =
        "[texture]\nroad.bmp\n[profile]\n0\n"
        "[profilepnt]\n-2\n0\n0\n0.2\n[profilepnt]\n2\n0\n1\n0.2\n";
    const std::vector<std::string> incompleteProfiles = {
        validStrip + "[profilepnt]\ninvalid\n0\n0\n0\n",
        validStrip + "[halfcantwidth]\ninvalid\n",
        "[texture]\nroad.bmp\n[profile]\ninvalid\n",
        "[nocollision]\n" + validStrip + "[heightprofile]\ninvalid\n0\n0\n0\n",
        validStrip + "[profilepnt]\n1\n2\n[onlyeditor]\n",
        "[texture]\nroad.bmp\n[profile]\n2\n"
        "[profilepnt]\n-2\n0\n0\n0\n[profilepnt]\n2\n0\n1\n0\n",
        "[texture]\nroad.bmp\n[profile]\n0\n[profilepnt]\n-2\n0\n0\n0\n",
        "[profilepnt]\n1\n2\n3\n4\n" + validStrip,
        validStrip + "[halfcantwidth]\n2\n[halfcantwidth]\n4\n",
        "[texture]\nroad.bmp\n[profile]\n4\n"
        "[profilepnt]\n-2\n0\n0\n0\n[profilepnt]\n2\n0\n1\n0\n"
        "[halfcantwidth]\ninvalid\n",
    };
    for (std::size_t i = 0; i < incompleteProfiles.size(); ++i) {
        const auto name = "Incomplete" + std::to_string(i) + ".sli";
        writeText(omsiRoot / "Splines" / name, incompleteProfiles[i]);
        MapTileReference incomplete;
        incomplete.x = static_cast<int>(5 + i);
        incomplete.textPath = mapRoot / ("incomplete" + std::to_string(i) + ".map");
        const std::string spline =
            "[spline]\n0\nSplines/" + name +
            "\n10\n0\n0\n290\n0\n20\n90\n10\n0\n0\n0\n0\n0\n0\n0\n0\n";
        writeText(incomplete.textPath, "[version]\n14\n[terrain]\n" + spline +
                                           (i == 0 ? spline : ""));
        map.tiles.push_back(incomplete);
        const auto incompleteResult =
            buildMapSplineCollisionTile(map, omsiRoot, incomplete.x, 0, &connections);
        Index incompleteIndex(map.coordinates.tileSize, {{incomplete.x, 0}}, verified);
        incompleteIndex.report({incomplete.x, 0}, &incompleteResult, verified);
        require(incompleteResult.profilesWithCollisionInputIssues == 1 &&
                    !incompleteResult.firstProfileCollisionInputIssue.empty() &&
                    incompleteIndex.query({100, 100}).globallyUnknown,
                "malformed collision profile must remain globally unknown");
        if (i == incompleteProfiles.size() - 1) {
            require(incompleteResult.firstProfileCollisionInputIssue.find("[profile]") !=
                        std::string::npos,
                    "the earliest malformed profile directive is reported first");
        }
    }
}

void invalidFixture() {
    const auto checkUnknown = [](const MapRoadCollisionResult& result) {
        Index index(300.0, {{0, 0}}, verified);
        index.report({0, 0}, &result, verified);
        require(index.sourceState({0, 0}) == State::Unknown && index.query({0, 0}).globallyUnknown,
                "invalid source must remain globally unknown");
    };
    auto result = triangle(1, 1, 2, 2);
    result.splineSourceTile = Index::Tile{1, 0};
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.splineSourceTile.reset();
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.skippedProfiles = 1;
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.skippedSplines = 1;
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.tilesVisited = 2;
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.failedSurfaceHeightMaps = 1;
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.meshes[0].vertices[0] = std::numeric_limits<double>::quiet_NaN();
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.meshes[0].vertices[1] = -std::numeric_limits<double>::infinity();
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.meshes[0].vertices[2] = std::numeric_limits<double>::infinity();
    checkUnknown(result);
    result = triangle(1e30, 1, 1e30, 2);
    checkUnknown(result);
    result = triangle(0, 0, 300.0 * 200000.0, 2);
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.meshes[0].indices[1] = 3;
    checkUnknown(result);
    result = triangle(1, 1, 2, 2);
    result.meshes[0].vertices.pop_back();
    checkUnknown(result);

    result = triangle(300, 301, 300, 302);
    Index boundary(300.0, {{0, 0}}, verified);
    boundary.report({0, 0}, &result, verified);
    require(!boundary.query({0, 1}).globallyUnknown && hasSource(boundary.query({0, 1}), {0, 0}) &&
                hasSource(boundary.query({1, 1}), {0, 0}),
            "geometry exactly on a boundary must include both tiles");
    const double nonIntegralSize = 611.4962249436915;
    const double roundedBoundary = -15.0 * nonIntegralSize;
    result = triangle(roundedBoundary, 1, roundedBoundary, 2);
    Index rounded(nonIntegralSize, {{0, 0}}, verified);
    rounded.report({0, 0}, &result, verified);
    require(!rounded.query({-16, 0}).globallyUnknown &&
                hasSource(rounded.query({-16, 0}), {0, 0}) &&
                hasSource(rounded.query({-15, 0}), {0, 0}),
            "rounded non-integral boundary must include both neighboring tiles");

    auto other = triangle(300, 301, 302, 302);
    other.splineSourceTile = Index::Tile{10, 10};
    Index overlapping(300.0, {{0, 0}, {10, 10}}, verified);
    overlapping.report({0, 0}, &result, verified);
    overlapping.report({10, 10}, &other, verified);
    require(!overlapping.query({1, 1}).globallyUnknown &&
                hasSource(overlapping.query({1, 1}), {10, 10}),
            "a remote source must map to its actual geometry rather than its source tile");
    result = triangle(300, 301, 300, 302);
    Index multiple(300.0, {{0, 0}, {10, 10}}, verified);
    multiple.report({0, 0}, &result, verified);
    multiple.report({10, 10}, &other, verified);
    const auto candidates = multiple.query({1, 1});
    require(!candidates.globallyUnknown && candidates.sources.size() == 2 &&
                hasSource(candidates, {0, 0}) && hasSource(candidates, {10, 10}),
            "overlapping geometry must return every distinct authored source");
    const auto region = multiple.queryBounds(299.0, 300.0, 602.0, 602.0);
    require(!region.globallyUnknown && region.sources.size() == 2 &&
                hasSource(region, {0, 0}) && hasSource(region, {10, 10}),
            "region query must deduplicate all intersecting source dependencies");
    require(multiple.queryBounds(5000.0, 5000.0, 5001.0, 5001.0).sources.empty(),
            "a distant region must not report unrelated sources");
    require(hasSource(rounded.queryBounds(roundedBoundary, 1, roundedBoundary, 2), {0, 0}),
            "a region on a rounded tile boundary must retain the overlapping source");
    require(multiple.queryBounds(1, 0, 0, 1).globallyUnknown &&
                multiple.queryBounds(0, 0, std::numeric_limits<double>::quiet_NaN(), 1)
                    .globallyUnknown &&
                multiple.queryBounds(0, 0, std::numeric_limits<double>::infinity(), 1)
                    .globallyUnknown &&
                multiple.queryBounds(0, 0, 300.0 * Index::maxQueryTiles, 1).globallyUnknown &&
                multiple.queryBounds(0, 0, std::numeric_limits<double>::max(), 1).globallyUnknown,
            "invalid, unrepresentable or oversized regions must remain unknown");
    Index empty(300.0, {}, verified);
    require(!empty.queryBounds(0, 0, 125.0 * 300, 125.0 * 300).globallyUnknown &&
                empty.queryBounds(0, 0, 126.0 * 300, 125.0 * 300).globallyUnknown,
            "region tile limit must accept its boundary and reject larger queries");
    Index partial(300.0, {{0, 0}, {10, 10}}, verified);
    partial.report({0, 0}, &result, verified);
    const auto partialRegion = partial.queryBounds(299, 300, 302, 302);
    require(partialRegion.globallyUnknown && hasSource(partialRegion, {0, 0}),
            "an unreported source must keep region results globally unknown");

    Index unverified(300.0, {{0, 0}});
    unverified.report({0, 0}, &result, verified);
    require(unverified.query({0, 0}).globallyUnknown &&
                unverified.queryBounds(0, 0, 1, 1).globallyUnknown,
            "unverified inventory is unknown");
    Index unverifiedSource(300.0, {{0, 0}}, verified);
    unverifiedSource.report({0, 0}, &result);
    require(unverifiedSource.query({0, 0}).globallyUnknown, "unverified source is unknown");
    Index duplicate(300.0, {{0, 0}, {0, 0}}, verified);
    require(duplicate.query({0, 0}).globallyUnknown, "duplicate source identity is unknown");
    Index unexpected(300.0, {{0, 0}}, verified);
    unexpected.report({1, 0}, &result, verified);
    unexpected.report({0, 0}, &result, verified);
    require(unexpected.query({0, 0}).globallyUnknown, "unexpected source invalidates inventory");
    Index repeated(300.0, {{0, 0}}, verified);
    repeated.report({0, 0}, &result, verified);
    repeated.report({0, 0}, &result, verified);
    require(repeated.query({0, 0}).globallyUnknown, "duplicate report is unknown");
    Index badSize(0.0, {}, verified);
    require(badSize.query({0, 0}).globallyUnknown, "invalid tile size is unknown");
    Index nonFiniteSize(std::numeric_limits<double>::quiet_NaN(), {}, verified);
    require(nonFiniteSize.queryBounds(0, 0, 1, 1).globallyUnknown,
            "non-finite tile size must make region queries unknown");
    Index tinySize(std::numeric_limits<double>::denorm_min(), {}, verified);
    require(tinySize.queryBounds(1, 1, 1, 1).globallyUnknown,
            "overflowing region-to-tile coordinates must remain unknown");
    Index tooMany(300.0, std::vector<Index::Tile>(Index::maxSources + 1), verified);
    require(tooMany.query({0, 0}).globallyUnknown, "oversized inventory is unknown");
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 3) {
            const auto map = loadMapDefinition(argv[1]);
            if (map.tiles.empty()) {
                throw std::runtime_error("map contains no tiles");
            }
            const auto connections = loadMapRoadConnections(map, argv[2]);
            const std::array<std::size_t, 3> samples = {0, map.tiles.size() / 2,
                                                         map.tiles.size() - 1};
            for (std::size_t i = 0; i < samples.size(); ++i) {
                if (i != 0 && samples[i] == samples[i - 1]) {
                    continue;
                }
                const auto& tile = map.tiles[samples[i]];
                const auto result =
                    buildMapSplineCollisionTile(map, argv[2], tile.x, tile.y, &connections);
                std::cout << "tile=" << tile.x << ',' << tile.y
                          << " sections=" << result.splineSectionsAdded
                          << " skippedProfiles=" << result.skippedProfiles
                          << " skippedSplines=" << result.skippedSplines
                          << " profileIssues=" << result.profilesWithCollisionInputIssues
                          << " malformedOffsets=" << result.malformedSplineChainOffsets
                          << " unsupportedTileSections=" << result.unsupportedTileSections
                          << " tileDiagnostics=" << result.tileInputDiagnostics
                          << " unsupportedProfiles=" << result.profilesWithUnsupportedDirectives
                          << " connectionInputs=" << result.connectionInputIssues
                          << " unresolvedConnections=" << result.unresolvedConnections
                          << " failedHeightMaps=" << result.failedSurfaceHeightMaps
                          << " firstIssue=" << result.firstProfileCollisionInputIssue
                          << " firstUnsupported=" << result.firstUnsupportedTileSection
                          << " firstTileDiagnostic=" << result.firstTileInputDiagnostic
                          << " firstUnsupportedProfile=" << result.firstUnsupportedProfileDirective
                          << " firstConnectionIssue=" << result.firstConnectionInputIssue
                          << '\n';
            }
            return 0;
        }
        if (argc != 1) {
            std::cerr << "usage: OpenBusMapRoadCollisionSourceIndexProbe [map-directory omsi-root]\n";
            return 2;
        }
        const auto root = openbus::probe::makeProbeDirectory("OpenBusRoadSourceIndexProbe");
        actualGeometryFixture(root);
        invalidFixture();
        openbus::probe::removeProbeDirectory(root);
        std::cout << "map road collision source index probe passed\n";
    } catch (const std::exception& error) {
        std::cerr << "map road collision source index probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
