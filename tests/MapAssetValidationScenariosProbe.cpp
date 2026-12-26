#include "MapAssetValidationProbeSupport.h"

namespace openbus::map_asset_probe {

void verifyScenarios(const std::filesystem::path& root,
                     const openbus::map::MapAssetValidationReport& report) {
    using namespace openbus::map_asset_probe_detail;
    const auto map = root / "Maps" / "Fixture";
    const auto cleanMap = root / "Maps" / "Clean";
    write(cleanMap / "global.cfg",
          "[map]\n0\n0\ntile_0_0.map\n"
          "[ticketpack]\nticketpacks\\GOOD.otp\n[moneysystem]\nmoney\\GOOD.cfg\n");
    write(root / "TicketPacks" / "good.otp", "[ticketpack]\n0.5\n");
    write(root / "Money" / "good.cfg", "[currency]\nCredits\n2\n[coin]\ncoins\\GOOD.o3d\n0.1\n"
                                       "[bill]\nnotes\\GOOD.o3d\n5\n");
    write(root / "Money" / "coins" / "good.o3d", texturedO3dMesh("good-coin.bmp"));
    write(root / "Money" / "coins" / "good-coin.bmp", onePixelBmp());
    write(root / "Money" / "notes" / "good.o3d", texturedO3dMesh("good-bill.bmp"));
    write(root / "Money" / "notes" / "good-bill.bmp", onePixelBmp());
    write(cleanMap / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    const std::string validTerrain = std::string("\x01\x00\x00\x00", 4) + std::string(16, '\0');
    const std::string validWater(4, '\0');
    write(cleanMap / "tile_0_0.map.terrain", validTerrain);
    const auto cleanReport = openbus::map::validateMapAssets(cleanMap, root);
    require(cleanReport.findings.empty(), "complete direct fixture has unexpected findings");
    require(!cleanReport.complete, "clean partial report must remain incomplete");

    const auto invalidInputTypeMap = root / "Maps" / "InvalidInputType";
    write(invalidInputTypeMap / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n");
    write(invalidInputTypeMap / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    std::filesystem::create_directories(invalidInputTypeMap / "drivers.txt");
    std::filesystem::create_directories(invalidInputTypeMap / "tile_0_0.map.terrain");
    std::filesystem::create_directories(invalidInputTypeMap / "tile_0_0.map.terrain_0.rdy");
    const auto invalidInputTypeReport =
        openbus::map::validateMapAssets(invalidInputTypeMap, root);
    require(invalidInputTypeReport.tilesScanned == 1 &&
                std::any_of(invalidInputTypeReport.findings.begin(),
                            invalidInputTypeReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.category == "map input" &&
                                       finding.source == invalidInputTypeMap / "drivers.txt" &&
                                       finding.detail.find("not a regular file") !=
                                           std::string::npos;
                            }),
            "non-file optional map inputs must be reported without aborting tile scanning");
    require(std::any_of(invalidInputTypeReport.findings.begin(),
                        invalidInputTypeReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "tile sidecar" &&
                                   finding.source == invalidInputTypeMap / "tile_0_0.map" &&
                                   finding.reference.ends_with(".terrain_0.rdy") &&
                                   finding.detail == "Tile sidecar is not a regular file";
                        }),
            "non-file terrain-readiness sidecar was reported as a different sidecar type");
    require(std::any_of(invalidInputTypeReport.findings.begin(),
                                    invalidInputTypeReport.findings.end(),
                                    [&](const auto& finding) {
                                        return finding.category == "terrain" &&
                                               finding.reference.ends_with(".map.terrain") &&
                                               finding.detail ==
                                                   "Sidecar path exists but is not a regular file";
                                    }) &&
                            std::none_of(invalidInputTypeReport.sourceFiles.begin(),
                                         invalidInputTypeReport.sourceFiles.end(),
                                         [&](const auto& source) {
                                             return source.lexically_normal() ==
                                                    (invalidInputTypeMap / "tile_0_0.map.terrain")
                                                        .lexically_normal();
                                         }),
                        "non-file terrain sidecar was treated as missing or inventoried as a source file");

    const auto groundTextureSidecarMap = root / "Maps" / "GroundTextureSidecar";
    write(groundTextureSidecarMap / "global.cfg",
          "[map]\n0\n0\ntile_0_0.map\n"
          "[groundtex]\nTexture\\sky\\day.bmp\nTexture\\sky\\day.bmp\n0\n1\n60\n"
          "[groundtex]\nTexture\\sky\\day.bmp\nTexture\\sky\\day.bmp\n0\n1\n60\n");
    write(groundTextureSidecarMap / "tile_0_0.map", "[version]\n14\n");
    write(groundTextureSidecarMap / "texture" / "map" / "tile_0_0.map.0.dds",
          onePixelBmp());
    write(groundTextureSidecarMap / "texture" / "map" / "tile_0_0.map.1.dds",
          onePixelBmp());
    write(groundTextureSidecarMap / "texture" / "map" / "tile_0_0.map.2.dds",
          "invalid image");
    write(groundTextureSidecarMap / "texture" / "map" / "tile_0_0.map.3.dds",
          onePixelBmp());
    write(groundTextureSidecarMap / "texture" / "map" / "tile_0_0.map.bad.dds",
          onePixelBmp());
    write(groundTextureSidecarMap / "texture" / "map" / "tile_0_0.map..dds",
          onePixelBmp());
    const auto groundTextureDefinition =
        openbus::map::loadMapDefinition(groundTextureSidecarMap);
    require(groundTextureDefinition.groundTextures.size() == 2,
            "ground-texture sidecar fixture did not load both layers");
    require(groundTextureDefinition.tiles.front().groundTextureSidecars.size() == 4,
            "ground-texture sidecar fixture did not discover all files");
    const auto groundTextureSidecarReport =
        openbus::map::validateMapAssets(groundTextureSidecarMap, root);
    require(std::any_of(groundTextureSidecarReport.sourceFiles.begin(),
                        groundTextureSidecarReport.sourceFiles.end(),
                        [&](const auto& source) {
                            return std::filesystem::equivalent(
                                source, groundTextureSidecarMap / "texture" / "map" /
                                            "tile_0_0.map.1.dds");
                        }) &&
                !hasFinding(groundTextureSidecarReport, "ground texture sidecar",
                            "tile_0_0.map.0.dds") &&
                !hasFinding(groundTextureSidecarReport, "ground texture sidecar",
                            "tile_0_0.map.1.dds") &&
                hasFinding(groundTextureSidecarReport, "ground texture sidecar",
                           "tile_0_0.map.2.dds") &&
                hasFinding(groundTextureSidecarReport, "ground texture sidecar",
                           "tile_0_0.map.3.dds"),
            "ground-texture sidecar decoding or layer-suffix validation failed");
    require(hasFinding(groundTextureSidecarReport, "ground texture sidecar",
                       "tile_0_0.map.bad.dds") &&
                std::none_of(groundTextureSidecarReport.sourceFiles.begin(),
                             groundTextureSidecarReport.sourceFiles.end(),
                             [&](const auto& source) {
                                 return source.lexically_normal() ==
                                        (groundTextureSidecarMap / "texture" / "map" /
                                         "tile_0_0.map.bad.dds")
                                            .lexically_normal();
                             }),
            "non-numeric ground-texture sidecar suffix was ignored or inventoried as an asset");
    require(std::any_of(groundTextureSidecarReport.findings.begin(),
                        groundTextureSidecarReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "ground texture sidecar" &&
                                   finding.reference.ends_with("tile_0_0.map..dds") &&
                                   finding.detail == "Ground-texture sidecar suffix is empty";
                        }),
            "empty ground-texture sidecar suffix was ignored");

    const auto unsupportedSupportMap = root / "Maps" / "UnsupportedSupport";
    write(unsupportedSupportMap / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n"
                                                "[backgroundimage]\n0\n\n0\n0\n0\n0\n"
                                                "[ticketpack]\nTicketPacks\\unsupported.otp\n"
                                                "[moneysystem]\nMoney\\unsupported.cfg\n");
    write(unsupportedSupportMap / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(unsupportedSupportMap / "tile_0_0.map.terrain", validTerrain);
    write(root / "TicketPacks" / "unsupported.otp",
          "[ticketpack]\n0.5\n[future_ticket_section]\nFuture payload\n");
    write(root / "Money" / "unsupported.cfg",
          "[currency]\nCredits\n2\n[future_currency_section]\nFuture payload\n");
    const auto unsupportedSupportReport =
        openbus::map::validateMapAssets(unsupportedSupportMap, root);
    require(
        std::any_of(unsupportedSupportReport.findings.begin(),
                    unsupportedSupportReport.findings.end(),
                    [&](const auto& finding) {
                        return finding.unsupported && finding.category == "unsupported section" &&
                               finding.source == root / "TicketPacks" / "unsupported.otp" &&
                               finding.reference == "future_ticket_section";
                    }) &&
            std::any_of(unsupportedSupportReport.findings.begin(),
                        unsupportedSupportReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "unsupported section" &&
                                   finding.source == root / "Money" / "unsupported.cfg" &&
                                   finding.reference == "future_currency_section";
                        }) &&
            std::any_of(
                unsupportedSupportReport.findings.begin(), unsupportedSupportReport.findings.end(),
                [&](const auto& finding) {
                    return finding.unsupported && finding.category == "unsupported section" &&
                           finding.source == unsupportedSupportMap / "global.cfg" &&
                           finding.reference == "backgroundimage" &&
                           finding.detail.find("rendering is not implemented") != std::string::npos;
                }),
        "unsupported support-config or background-image rendering status was not reported");

    const auto backgroundImageMap = root / "Maps" / "BackgroundImage";
    const auto backgroundImagePath = root / "External" / "map-background.bmp";
    write(backgroundImageMap / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n[backgroundimage]\n0\n" +
                                                 openbus::pathToUtf8(backgroundImagePath) +
                                                 "\n100\n100\n0\n0\n");
    write(backgroundImageMap / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(backgroundImageMap / "tile_0_0.map.terrain", validTerrain);
    write(backgroundImagePath, onePixelBmp());
    const auto backgroundImageReport = openbus::map::validateMapAssets(backgroundImageMap, root);
    require(std::find(backgroundImageReport.sourceFiles.begin(),
                      backgroundImageReport.sourceFiles.end(),
                      std::filesystem::absolute(backgroundImagePath).lexically_normal()) !=
                    backgroundImageReport.sourceFiles.end() &&
                std::none_of(
                    backgroundImageReport.findings.begin(), backgroundImageReport.findings.end(),
                    [](const auto& finding) { return finding.category == "background image"; }),
            "absolute background-image path was not resolved, decoded, and inventoried");
    std::filesystem::remove(backgroundImagePath);
    const auto missingBackgroundImageReport =
        openbus::map::validateMapAssets(backgroundImageMap, root);
    require(std::any_of(missingBackgroundImageReport.findings.begin(),
                        missingBackgroundImageReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "background image" &&
                                   finding.reference == openbus::pathToUtf8(backgroundImagePath) &&
                                   finding.detail == "Referenced file was not found";
                        }),
            "missing background-image path was not reported");

    const auto relativeBackgroundImageMap = root / "Maps" / "RelativeBackgroundImage";
    const auto relativeBackgroundImagePath = relativeBackgroundImageMap / "map-background.bmp";
    write(relativeBackgroundImageMap / "global.cfg",
          "[map]\n0\n0\ntile_0_0.map\n[backgroundimage]\n0\nmap-background.bmp\n100\n100\n0\n0\n");
    write(relativeBackgroundImageMap / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(relativeBackgroundImageMap / "tile_0_0.map.terrain", validTerrain);
    write(relativeBackgroundImagePath, onePixelBmp());
    const auto relativeBackgroundImageReport =
        openbus::map::validateMapAssets(relativeBackgroundImageMap, root);
    require(std::any_of(relativeBackgroundImageReport.findings.begin(),
                        relativeBackgroundImageReport.findings.end(),
                        [](const auto& finding) {
                            return finding.category == "background image" &&
                                   finding.detail.find("search roots are unverified") !=
                                       std::string::npos;
                        }),
            "relative background-image path was resolved using an unverified root");

    const auto malformedSourceMap = root / "Maps" / "MalformedSourceInventory";
    write(malformedSourceMap / "global.cfg",
          "[map]\n0\n0\ntile_0_0.map\n[unsupported_global_section]\nvalue\n");
    write(malformedSourceMap / "tile_0_0.map",
          "[version]\n14\n[terrain]\n[water]\n[unsupported_tile_section]\nvalue\n");
    write(malformedSourceMap / "tile_0_0.map.terrain", "bad terrain");
    write(malformedSourceMap / "tile_0_0.map.water", "bad water");
    write(malformedSourceMap / "tile_0_0.map.LM.bmp", "bad bitmap");
    const auto malformedSourceReport = openbus::map::validateMapAssets(malformedSourceMap, root);
    const auto hasSourcePath = [&](const std::filesystem::path& path) {
        return std::any_of(malformedSourceReport.sourceFiles.begin(),
                           malformedSourceReport.sourceFiles.end(), [&](const auto& source) {
                               return std::filesystem::equivalent(source, path);
                           });
    };
    require(hasSourcePath(malformedSourceMap / "tile_0_0.map") &&
                hasSourcePath(malformedSourceMap / "tile_0_0.map.terrain") &&
                hasSourcePath(malformedSourceMap / "tile_0_0.map.water") &&
                hasSourcePath(malformedSourceMap / "tile_0_0.map.LM.bmp"),
            "source inventory omitted malformed tile or sidecar inputs");
    require(hasFinding(malformedSourceReport, "terrain", "tile_0_0.map.terrain") &&
                hasFinding(malformedSourceReport, "water", "tile_0_0.map.water") &&
                hasFinding(malformedSourceReport, "lightmap",
                           "tile_0_0.map.LM.bmp"),
            "malformed tile sidecars or lightmaps were not reported");
    const auto hasUnsupportedSection = [&](const std::filesystem::path& source,
                                            const std::string& reference) {
        return std::any_of(malformedSourceReport.findings.begin(),
                           malformedSourceReport.findings.end(), [&](const auto& finding) {
                               return finding.unsupported && finding.source == source &&
                                      finding.reference == reference;
                           });
    };
    require(hasUnsupportedSection(malformedSourceMap / "global.cfg",
                                  "unsupported_global_section") &&
                hasUnsupportedSection(malformedSourceMap / "tile_0_0.map",
                                      "unsupported_tile_section"),
            "unsupported map sections were not explicitly classified");
    require(std::any_of(report.findings.begin(), report.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "unsupported section" &&
                                   finding.source == map / "environment" / "clouds.cfg" &&
                                   finding.reference == "unsupported_environment";
                        }),
            "unsupported environment configuration section was not reported");

    const auto supportMap = root / "Maps" / "Support";
    write(supportMap / "global.cfg",
          "[map]\n0\n0\ntile_0_0.map\n"
          "[ticketpack]\nTicketPacks\\broken.otp\n[moneysystem]\nMoney\\broken.cfg\n");
    write(supportMap / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(supportMap / "tile_0_0.map.terrain", validTerrain);
    write(root / "TicketPacks" / "broken.otp", std::string("\xff\xfe\x41", 3));
    write(root / "Money" / "broken.cfg",
          "[coin]\ncoin.o3d\ninvalid\n[bill]\ninvalid-bill.o3d\ninvalid\n"
          "[coin]\nmissing-coin.o3d\n1\n[coin]\nmissing-coin.o3d\n1\n"
          "[coin]\ncoins\\broken-texture.o3d\n2\n"
          "[bill]\nmissing-bill.o3d\n5\n[bill]\nnotes\\GOOD.o3d\n10\n");
    write(root / "missing-coin.o3d", "not next to currency");
    write(root / "Money" / "missing-coin.obj", "not the authored model");
    write(root / "Money" / "coins" / "broken-texture.o3d",
          texturedO3dMesh("missing-currency.bmp"));
    const auto supportReport = openbus::map::validateMapAssets(supportMap, root);
    require(supportReport.tilesScanned == 1, "support-config failure prevented tile scan");
    require(std::any_of(supportReport.findings.begin(), supportReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "ticket pack" &&
                                   finding.source == root / "TicketPacks" / "broken.otp" &&
                                   finding.detail.find("Odd-length UTF-16LE") !=
                                       std::string::npos;
                        }),
            "unreadable ticket pack was not reported");
    require(std::any_of(supportReport.findings.begin(), supportReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "currency" &&
                                   finding.source == root / "Money" / "broken.cfg" &&
                                   finding.reference == "coin" &&
                                   finding.detail.find("Parser warning:") != std::string::npos;
                        }),
            "invalid currency entry was not reported with parser warning");
    require(std::any_of(supportReport.findings.begin(), supportReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "currency" &&
                                   finding.reference == "bill" &&
                                   finding.detail.find("Parser warning:") != std::string::npos;
                        }),
            "invalid bill entry was not reported with parser warning");
    require(hasFinding(supportReport, "currency model", "missing-coin.o3d") &&
                hasFinding(supportReport, "currency model", "missing-bill.o3d") &&
                !hasFinding(supportReport, "currency model", "GOOD.o3d"),
            "currency coin and bill model references were not resolved correctly");
    require(hasFinding(supportReport, "model texture", "missing-currency.bmp") &&
                !hasFinding(supportReport, "model texture", "good-coin.bmp") &&
                !hasFinding(supportReport, "model texture", "good-bill.bmp"),
            "currency model material textures were not validated");
    require(std::count_if(supportReport.findings.begin(), supportReport.findings.end(),
                          [&](const auto& finding) {
                              return finding.category == "currency model" &&
                                     finding.source == root / "Money" / "broken.cfg" &&
                                     finding.reference == "missing-coin.o3d";
                          }) == 1,
            "duplicate currency model finding was not deduplicated");

    const auto sidecars = root / "Maps" / "Sidecars";
    write(sidecars / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n[map]\n1\n0\ntile_1_0.map\n"
                                   "[map]\n2\n0\ntile_2_0.map\n[map]\n3\n0\ntile_3_0.map\n"
                                   "[map]\n4\n0\ntile_4_0.map\n[map]\n5\n0\ntile_5_0.map\n"
                                   "[map]\n6\n0\ntile_6_0.map\n");
    write(sidecars / "tile_0_0.map", "[version]\n14\n[terrain]\n[water]\n");
    write(sidecars / "tile_0_0.map.terrain", validTerrain);
    write(sidecars / "tile_0_0.map.water", validWater);
    write(sidecars / "tile_1_0.map", "[version]\n14\n[terrain]\n");
    write(sidecars / "tile_1_0.map.terrain", "bad");
    write(sidecars / "tile_2_0.map", "[version]\n14\n[terrain]\n[water]\n");
    write(sidecars / "tile_2_0.map.terrain", validTerrain);
    write(sidecars / "tile_2_0.map.water", std::string("\x01\x00\x00\x00", 4));
    write(sidecars / "tile_3_0.map", "[version]\n14\n[terrain]\n[water]\n");
    write(sidecars / "tile_3_0.map.terrain", validTerrain);
    write(sidecars / "tile_4_0.map", "[version]\n14\n[terrain]\n[water]\n");
    const std::string nonFinite("\x00\x00\xc0\x7f", 4);
    write(sidecars / "tile_4_0.map.terrain",
          std::string("\x01\x00\x00\x00", 4) + nonFinite + std::string(12, '\0'));
    write(sidecars / "tile_4_0.map.water",
          std::string("\x01\x00\x00\x00", 4) + nonFinite + std::string(12, '\0'));
    write(sidecars / "tile_5_0.map", "[version]\n14\n[terrain]\n");
    write(sidecars / "tile_5_0.map.terrain", validTerrain);
    write(sidecars / "tile_6_0.map", "[version]\ninvalid\n");
    write(sidecars / "tile_6_0.map.terrain", "bad");
    write(sidecars / "tile_6_0.map.water", "bad");
    std::filesystem::create_directories(
        sidecars / "texture" / "map" / "tile_0_0.map.4.dds");
    write(sidecars / "texture" / "water.tga", onePixelBmp());
    write(sidecars / "texture" / "water_bump.bmp", onePixelBmp());
    const auto sidecarReport = openbus::map::validateMapAssets(sidecars, root);
    const auto sidecarFinding = [&](const std::string& category, const std::string& tile,
                                    const std::string& detail) {
        return std::any_of(sidecarReport.findings.begin(), sidecarReport.findings.end(),
                           [&](const auto& finding) {
                               return finding.category == category &&
                                      finding.source == sidecars / tile &&
                                      finding.detail.find(detail) != std::string::npos;
                           });
    };
    require(sidecarReport.tilesScanned == 6, "sidecar failures prevented later tile scans");
    require(!hasFinding(sidecarReport, "terrain", "tile_0_0.map.terrain") &&
                !hasFinding(sidecarReport, "water", "tile_0_0.map.water"),
            "valid sidecars were reported as invalid");
    require(hasFinding(sidecarReport, "terrain", "tile_1_0.map.terrain") &&
                sidecarFinding("terrain", "tile_1_0.map", "shorter than its header"),
            "truncated terrain was not reported");
    require(hasFinding(sidecarReport, "water", "tile_2_0.map.water") &&
                sidecarFinding("water", "tile_2_0.map", "size does not match"),
            "truncated water was not reported");
    require(hasFinding(sidecarReport, "water", "tile_3_0.map.water") &&
                sidecarFinding("water", "tile_3_0.map", "Water file was not found"),
            "missing water sidecar was not reported");
    require(hasFinding(sidecarReport, "terrain", "tile_4_0.map.terrain") &&
                hasFinding(sidecarReport, "water", "tile_4_0.map.water") &&
                sidecarFinding("terrain", "tile_4_0.map", "Non-finite terrain height") &&
                sidecarFinding("water", "tile_4_0.map", "Non-finite water height"),
            "non-finite sidecar heights were not reported");
    require(!hasFinding(sidecarReport, "water", "tile_5_0.map.water"),
            "optional water sidecar was incorrectly required");
    require(hasFinding(sidecarReport, "terrain", "tile_6_0.map.terrain") &&
                hasFinding(sidecarReport, "water", "tile_6_0.map.water"),
            "sidecars were not checked when their tile could not be parsed");
    require(std::any_of(sidecarReport.findings.begin(), sidecarReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "ground texture sidecar" &&
                                   finding.source == sidecars / "tile_0_0.map" &&
                                   finding.reference.ends_with("tile_0_0.map.4.dds") &&
                                   finding.detail.find("not a regular file") !=
                                       std::string::npos;
                        }) &&
                std::none_of(sidecarReport.sourceFiles.begin(), sidecarReport.sourceFiles.end(),
                             [&](const auto& source) {
                                 return source.lexically_normal() ==
                                        (sidecars / "texture" / "map" /
                                         "tile_0_0.map.4.dds")
                                            .lexically_normal();
                             }),
            "non-file base ground-texture sidecar was ignored or inventoried as an asset");
    const auto containsSidecarSource = [&](const std::filesystem::path& path) {
        return std::any_of(sidecarReport.sourceFiles.begin(), sidecarReport.sourceFiles.end(),
                           [&](const auto& source) {
                               return source.lexically_normal() == path.lexically_normal();
                           });
    };
    require(containsSidecarSource(sidecars / "texture" / "water.tga") &&
                containsSidecarSource(sidecars / "texture" / "water_bump.bmp") &&
                !containsSidecarSource(sidecars / "texture" / "water_envmap.bmp") &&
                !hasFinding(sidecarReport, "water texture", "water.tga") &&
                !hasFinding(sidecarReport, "water texture", "water_bump.bmp") &&
                !hasFinding(sidecarReport, "water texture", "water_envmap.bmp"),
            "map water textures were not inventoried or absent optional textures were reported");
    const auto sidecarManifestSources = openbus::map::makeMapBakeSourceFiles(
        sidecarReport.sourceFiles, sidecars, root);
    require(std::any_of(sidecarManifestSources.begin(), sidecarManifestSources.end(),
                        [](const auto& source) {
                            return source.key == "map/texture/water.tga";
                        }) &&
                std::any_of(sidecarManifestSources.begin(), sidecarManifestSources.end(),
                            [](const auto& source) {
                                return source.key == "map/texture/water_bump.bmp";
                            }),
            "map water textures were omitted from bake manifest inputs");
    write(sidecars / "texture" / "water_bump.bmp", "invalid image");
    const auto invalidWaterTextureReport =
        openbus::map::validateMapAssets(sidecars, root);
    require(hasFinding(invalidWaterTextureReport, "water texture", "water_bump.bmp"),
            "invalid map water texture was not reported");

    const auto invalidTimetableDirectory = root / "Maps" / "InvalidTimetableDirectory";
    write(invalidTimetableDirectory / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n");
    write(invalidTimetableDirectory / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(invalidTimetableDirectory / "TTData", "not a directory");
    const auto invalidTimetableReport =
        openbus::map::validateMapAssets(invalidTimetableDirectory, root);
    require(invalidTimetableReport.tilesScanned == 1,
            "invalid timetable source path stopped the tile scan");
    require(std::any_of(invalidTimetableReport.findings.begin(),
                        invalidTimetableReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "timetable source" &&
                                   finding.source == invalidTimetableDirectory / "TTData" &&
                                   finding.detail.find("not a directory") != std::string::npos;
                        }),
            "invalid timetable source path was silently ignored");

    const auto invalidGroundTextureDirectory = root / "Maps" / "InvalidGroundTextureDirectory";
    write(invalidGroundTextureDirectory / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n");
    write(invalidGroundTextureDirectory / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(invalidGroundTextureDirectory / "texture" / "map", "not a directory");
    const auto invalidGroundTextureReport =
        openbus::map::validateMapAssets(invalidGroundTextureDirectory, root);
    require(invalidGroundTextureReport.tilesScanned == 1 &&
                std::any_of(invalidGroundTextureReport.findings.begin(),
                            invalidGroundTextureReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.category == "ground texture sidecar" &&
                                       finding.source ==
                                           invalidGroundTextureDirectory / "texture" / "map" &&
                                       finding.detail.find(
                                           "Could not enumerate base ground-texture sidecars") ==
                                           0;
                            }),
            "invalid base ground-texture directory was silently ignored or stopped the scan");

    const auto chronoMap = root / "Maps" / "ChronoFixture";
    const auto scenario = chronoMap / "Chrono" / "Event";
    write(chronoMap / "global.cfg",
          "[map]\n0\n0\ntile_0_0.map\n"
          "[groundtex]\nTexture\\sky\\day.bmp\nTexture\\sky\\day.bmp\n0\n1\n60\n"
          "[groundtex]\nTexture\\sky\\day.bmp\nTexture\\sky\\day.bmp\n0\n1\n60\n");
    write(chronoMap / "ailists.cfg",
          "[aigroup_2]\nBase invalid HOF group\nAbsentChronoGroupHof\n"
          "Vehicles\\hofcheck\\bus.bus\n[end]\n");
    write(chronoMap / "tile_0_0.map",
          "[version]\n14\n[terrain]\n[object]\n0\nScenery\\present.sco\n101\n"
          "1\n2\n3\n0\n0\n0\n0\n0\n"
          "[object]\n0\nScenery\\park.sco\n102\n"
          "1\n2\n3\n0\n0\n0\n0\n0\n"
          "[spline]\n0\nSplines\\road.sli\n200\n0\n0\n0\n0\n0\n0\n"
          "10\n0\n0\n0\n0\n0\n0\n0\n0\n");
    write(chronoMap / "tile_0_0.map.terrain", validTerrain);
    write(chronoMap / "parklist_p.txt", "Scenery\\parked.sco\n");
    write(chronoMap / "TTData" / "TrackRefs.ttp",
          "[trip]\nTrackRefs\nDestination\nLine\n"
          "[station]\n19003\n0\nStop\n0\n0\n0\n0\n0\n");
    write(chronoMap / "TTData" / "TrackRefs.ttr",
          "[track_entry]\n101\n0\n1\n1\n10\n0\n"
          "[track_entry]\n200\n0\n1\n2\n10\n0\n"
          "[track_entry]\n103\n0\n1\n3\n10\n0\n"
          "[track_entry]\n201\n0\n1\n4\n10\n0\n"
          "[track_entry]\n9999\n0\n1\n5\n10\n0\n");
    write(scenario / "Chrono.cfg",
          "[startdate]\n20990101\n[ticketpack]\nTicketPacks\\missing-chrono.otp\n"
          "[moneysystem]\nMoney\\missing-chrono.cfg\n"
          "[unsupported_chrono_setting]\nopaque value\n");
    write(scenario / "parklist_p_7.txt", "Scenery\\missing-chrono-parked.sco\n");
    write(scenario / "TTData" / "event.ttl", "[addtrip]\nChronoMissingTrip\n0\n400\n");
    write(scenario / "TTData" / "track.ttl",
          "[addtrip]\nChronoTrackTrip\n0\n410\n");
    write(scenario / "TTData" / "ChronoTrackTrip.ttp",
          "[trip]\nChronoTrackTrip\nDestination\nLine\n"
          "[station]\n19004\n0\nStop\n0\n0\n0\n0\n0\n");
    write(scenario / "TTData" / "ChronoTrackTrip.ttr",
          "[track_entry]\n103\n0\n1\n1\n10\n0\n"
          "[track_entry]\n201\n0\n1\n2\n10\n0\n"
          "[track_entry]\n9998\n0\n1\n3\n10\n0\n");
    write(scenario / "ailists_#upd.cfg", "[aigroup_2]\nChrono cars\n"
                                         "Vehicles\\missing-chrono-group.bus 2\n"
                                         "Vehicles\\missing-chrono-group.ovh 1\n[end]\n"
                                         "[ailist]\n"
                                         "Vehicles\\missing-chrono-ailist.bus\t3\n[end]\n"
                                         "[aigroup_2]\nChrono valid group\nExpectedHof\n"
                                         "Vehicles\\hofcheck\\bus.bus\n[end]\n"
                                         "[aigroup_2]\nChrono missing HOF group\n"
                                         "AbsentChronoGroupHof\n"
                                         "Vehicles\\hofcheck\\bus.bus\n[end]\n"
                                         "[aigroup_depot]\nChrono depot\n"
                                         "AbsentChronoDepotHof\n"
                                         "[aigroup_depot_typgroup_2]\n"
                                         "Vehicles\\hofcheck\\bus.bus\n[end]\n"
                                         "[aigroup_depot_typgroup_2]\n"
                                         "Vehicles\\missing-chrono-depot.bus\n"
                                         "123\tadvertisement\t20200101\n[end]\n"
                                         "[unsupported_chrono_ai]\nopaque payload\n"
                                         "[aigroup_2]\nChrono trains\n"
                                         "Trains\\fixture.zug\n"
                                         "Trains\\missing-chrono-train.zug\n[end]\n"
                                         "[ailist]\nTrains\\missing-chrono-ailist.zug\n[end]\n");
    write(scenario / "chrono_#upd.cfg", "[traffic_update]\nopaque payload\n");
    write(scenario / "humans_#upd.cfg", "Humans\\missing-chrono-human.hum\n");
    write(scenario / "drivers_#upd.cfg", "Humans\\missing-chrono-driver.hum\n");
    write(scenario / "humans.txt",
          "Humans\\missing-chrono-scenario-human.hum\nnot-a-scenario-human-reference\n");
    write(scenario / "drivers.txt", "Humans\\missing-chrono-scenario-driver.hum\n");
    write(root / "Trains" / "fixture.zug", "Vehicles\\missing-chrono-train-car.ovh\n0\n");
    write(scenario / "tile_0_0.map",
          "[version]\n14\n[selobject]\n101\n[typ]\nScenery\\chrono-replacement.sco\n"
          "[selobject]\n102\n[relabel]\n1\n7\n"
          "[selobject]\nbad-id\n[typ]\nScenery\\unreachable.sco\n"
          "[selspline]\n200\n[typ]\nSplines\\chrono-replacement.sli\n"
          "[object]\n0\nScenery\\chrono-added.sco\n103\n"
          "1\n2\n3\n0\n0\n0\n0\n0\n"
          "[object]\n0\nScenery\\present.sco\n999\n"
          "1\n2\n3\n0\n0\n0\n0\n0\n"
          "[object]\n0\nScenery\\park.sco\n998\n"
          "1\n2\n3\n0\n0\n0\n0\n0\n"
          "[spline]\n0\nSplines\\chrono-added.sli\n201\n0\n0\n0\n0\n0\n0\n"
          "10\n0\n0\n0\n0\n0\n0\n0\n0\n"
          "[unsupported_chrono_tile]\nvalue\n");
    write(scenario / "tile_0_0.map.terrain", "bad");
    write(scenario / "tile_0_0.map.water", "bad");
    write(scenario / "tile_0_0.map.LM.bmp", "bad bitmap");
    write(chronoMap / "texture" / "water.tga", onePixelBmp());
    write(scenario / "tile_0_0.map.prt", "opaque Chrono tile companion\n");
    write(scenario / "tile_0_0.map.terrain_0.rdy", "opaque Chrono readiness companion\n");
    write(scenario / "texture" / "map" / "tile_0_0.map.1.dds", onePixelBmp());
    write(scenario / "texture" / "map" / "tile_0_0.map.2.dds", "invalid image");
    write(scenario / "texture" / "map" / "tile_0_0.map.3.dds", onePixelBmp());
    std::filesystem::create_directories(
        scenario / "texture" / "map" / "tile_0_0.map.4.dds");
    write(scenario / "unlisted.map", "[version]\n14\n[object]\n0\nScenery\\unlisted.sco\n103\n"
                                     "1\n2\n3\n0\n0\n0\n0\n0\n");
    write(chronoMap / "Chrono" / "NoConfig" / "tile_0_0.map",
          "[version]\n14\n[object]\n0\nScenery\\no-config.sco\n103\n"
          "1\n2\n3\n0\n0\n0\n0\n0\n");
    const auto brokenScenario = chronoMap / "Chrono" / "Broken";
    write(brokenScenario / "Chrono.cfg", "[startdate]\n20200101\n[enddate]\n20200101\n");
    write(brokenScenario / "tile_0_0.map", "[version]\n14\n[object]\n");
    write(brokenScenario / "tile_0_0.map.water", "bad");
    const auto dependentScenario = chronoMap / "Chrono" / "ZDependent";
    write(dependentScenario / "Chrono.cfg", "[startdate]\n20990101\n");
    write(dependentScenario / "parklist_p_8.txt",
          "Scenery\\missing-combined-chrono-parked.sco\n");
    write(dependentScenario / "tile_0_0.map",
          "[version]\n14\n[selobject]\n101\n[typ]\n"
          "[selobject]\n999\n[typ]\nScenery\\depends-on-other.sco\n"
          "[selobject]\n998\n[relabel]\n1\n8\n"
          "[selspline]\n201\n[typ]\nSplines\\depends-on-other.sli\n");
    const auto labelScenario = chronoMap / "Chrono" / "ZZLabels";
    write(labelScenario / "Chrono.cfg", "[startdate]\n20990101\n");
    write(labelScenario / "tile_0_0.map",
          "[version]\n14\n[selobject]\n999\n[relabel]\n1\nNew label\n");
    const auto transientScenario = chronoMap / "Chrono" / "Mid";
    write(transientScenario / "Chrono.cfg", "[startdate]\n20990101\n[enddate]\n20990101\n");
    write(transientScenario / "tile_0_0.map",
          "[version]\n14\n[selobject]\n999\n[delete]\n"
          "[selobject]\n998\n[delete]\n[selspline]\n201\n[delete]\n");
    const auto disjointScenario = chronoMap / "Chrono" / "AOld";
    write(disjointScenario / "Chrono.cfg", "[startdate]\n20900101\n[enddate]\n20900101\n");
    write(disjointScenario / "tile_0_0.map",
          "[version]\n14\n[selobject]\n999\n[typ]\nScenery\\disjoint.sco\n");
    const auto invalidDateScenario = chronoMap / "Chrono" / "InvalidDate";
    write(invalidDateScenario / "Chrono.cfg", "[startdate]\ninvalid\n");
    write(invalidDateScenario / "tile_0_0.map",
          "[version]\n14\n[object]\n0\nScenery\\invalid-date.sco\n104\n"
          "1\n2\n3\n0\n0\n0\n0\n0\n");
    const auto noOverlayScenario = chronoMap / "Chrono" / "NoOverlay";
    write(noOverlayScenario / "Chrono.cfg", "[startdate]\n20990101\n");
    write(noOverlayScenario / "parklist_p.txt",
          "Scenery\\missing-no-overlay-chrono-parked.sco\n");
    const auto chronoReport = openbus::map::validateMapAssets(chronoMap, root);
    const auto chronoDirectoryTileMap = root / "Maps" / "ChronoDirectoryTile";
    const auto chronoDirectoryTileScenario = chronoDirectoryTileMap / "Chrono" / "Scenario";
    write(chronoDirectoryTileMap / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n");
    write(chronoDirectoryTileMap / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(chronoDirectoryTileScenario / "Chrono.cfg", "[startdate]\n20990101\n");
    std::filesystem::create_directories(chronoDirectoryTileScenario / "tile_0_0.map");
    std::filesystem::create_directories(chronoDirectoryTileScenario / "humans.txt");
    std::filesystem::create_directories(chronoDirectoryTileScenario / "TTData" / "invalid.ttp");
    const auto chronoDirectoryConfig =
        chronoDirectoryTileMap / "Chrono" / "DirectoryConfig" / "Chrono.cfg";
    std::filesystem::create_directories(chronoDirectoryConfig);
    const auto chronoDirectoryTileReport =
        openbus::map::validateMapAssets(chronoDirectoryTileMap, root);
    require(std::any_of(chronoDirectoryTileReport.findings.begin(),
                        chronoDirectoryTileReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "chrono tile" &&
                                   finding.source ==
                                       chronoDirectoryTileScenario / "tile_0_0.map" &&
                                   finding.detail.find("not a regular file") !=
                                       std::string::npos;
                        }),
            "Chrono tile directory was silently treated as an absent overlay");
    require(std::any_of(chronoDirectoryTileReport.findings.begin(),
                        chronoDirectoryTileReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "chrono" &&
                                   finding.source == chronoDirectoryConfig &&
                                   finding.detail.find("not a regular file") !=
                                       std::string::npos;
                        }),
            "Chrono.cfg directory was silently skipped during scenario discovery");
    require(std::any_of(chronoDirectoryTileReport.findings.begin(),
                                    chronoDirectoryTileReport.findings.end(),
                                    [&](const auto& finding) {
                                        return finding.category == "human list" &&
                                               finding.source == chronoDirectoryTileScenario / "humans.txt" &&
                                               finding.detail.find("not a regular file") !=
                                                   std::string::npos;
                                    }) &&
                            std::any_of(chronoDirectoryTileReport.findings.begin(),
                                        chronoDirectoryTileReport.findings.end(),
                                        [&](const auto& finding) {
                                            return finding.category == "timetable source" &&
                                                   finding.source ==
                                                       chronoDirectoryTileScenario / "TTData" /
                                                           "invalid.ttp" &&
                                                   finding.detail.find("not a regular file") !=
                                                       std::string::npos;
                                        }),
                        "Chrono human-list or timetable directories were silently skipped");
    const auto invalidChronoGroundTextureMap =
        root / "Maps" / "InvalidChronoGroundTextureDirectory";
    const auto invalidChronoGroundTextureScenario =
        invalidChronoGroundTextureMap / "Chrono" / "Scenario";
    write(invalidChronoGroundTextureMap / "global.cfg",
          "[map]\n0\n0\ntile_0_0.map\n");
    write(invalidChronoGroundTextureMap / "tile_0_0.map",
          "[version]\n14\n[terrain]\n");
    write(invalidChronoGroundTextureScenario / "Chrono.cfg", "[startdate]\n20990101\n");
    write(invalidChronoGroundTextureScenario / "texture" / "map", "not a directory");
    const auto invalidChronoGroundTextureReport =
        openbus::map::validateMapAssets(invalidChronoGroundTextureMap, root);
    require(std::any_of(invalidChronoGroundTextureReport.findings.begin(),
                        invalidChronoGroundTextureReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "ground texture sidecar" &&
                                   finding.source == invalidChronoGroundTextureScenario &&
                                   finding.detail.find(
                                       "Could not enumerate Chrono ground-texture sidecars") ==
                                       0;
                        }),
            "invalid Chrono ground-texture directory was silently ignored");
    const auto chronoSourceFinding = [&](const std::string& category,
                                         const std::string& reference) {
        return std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                           [&](const auto& finding) {
                               return finding.category == category &&
                                      finding.source == scenario / "tile_0_0.map" &&
                                      finding.reference.find(reference) != std::string::npos;
                           });
    };
    require(chronoReport.tilesScanned == 1 && chronoReport.chronoTilesScanned == 6 &&
                chronoReport.chronoCombinedTilesScanned == 2 &&
                chronoReport.chronoTimetableDatesScanned >= 1,
            ("Chrono variants must not change the base tile count (tiles=" +
                std::to_string(chronoReport.tilesScanned) +
                ", chrono=" + std::to_string(chronoReport.chronoTilesScanned) +
                ", combined=" + std::to_string(chronoReport.chronoCombinedTilesScanned) +
                ", dates=" + std::to_string(chronoReport.chronoTimetableDatesScanned) + ")")
                .c_str());
    require(std::any_of(chronoReport.sourceFiles.begin(), chronoReport.sourceFiles.end(),
                        [&](const auto& source) {
                            return source.lexically_normal() ==
                                   (chronoMap / "texture" / "water.tga").lexically_normal();
                        }) &&
                !hasFinding(chronoReport, "water texture", "water.tga"),
            "Chrono water sidecars must trigger validation of present map water textures");
    const auto chronoManifestSources = openbus::map::makeMapBakeSourceFiles(
        chronoReport.sourceFiles, chronoMap, root);
    require(std::any_of(chronoManifestSources.begin(), chronoManifestSources.end(),
                        [](const auto& source) {
                            return source.key == "map/texture/water.tga";
                        }),
            "Chrono-triggered map water texture was omitted from bake manifest inputs");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "unsupported tile sidecar" &&
                                   finding.source == scenario / "tile_0_0.map.prt";
                        }),
            "uninterpreted Chrono tile .prt sidecars must be reported");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "unsupported tile sidecar" &&
                                   finding.source ==
                                       scenario / "tile_0_0.map.terrain_0.rdy";
                        }),
            "uninterpreted Chrono terrain-readiness sidecars must be reported");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "lightmap" &&
                                   finding.source == scenario / "tile_0_0.map" &&
                                   finding.reference.find("tile_0_0.map.LM.bmp") !=
                                       std::string::npos;
                        }),
            "undecodable Chrono lightmap was not reported");
    require(std::any_of(chronoReport.sourceFiles.begin(), chronoReport.sourceFiles.end(),
                        [&](const auto& source) {
                            return std::filesystem::equivalent(
                                source, scenario / "texture" / "map" /
                                            "tile_0_0.map.1.dds");
                        }) &&
                !hasFinding(chronoReport, "ground texture sidecar", "tile_0_0.map.1.dds") &&
                hasFinding(chronoReport, "ground texture sidecar", "tile_0_0.map.2.dds") &&
                hasFinding(chronoReport, "ground texture sidecar", "tile_0_0.map.3.dds"),
            "Chrono ground-texture sidecars were not decoded and validated by layer suffix");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "ground texture sidecar" &&
                                   finding.source == scenario / "tile_0_0.map" &&
                                   finding.reference.ends_with("tile_0_0.map.4.dds") &&
                                   finding.detail.find("not a regular file") !=
                                       std::string::npos;
                        }) &&
                std::none_of(chronoReport.sourceFiles.begin(), chronoReport.sourceFiles.end(),
                             [&](const auto& source) {
                                 return source.lexically_normal() ==
                                        (scenario / "texture" / "map" /
                                         "tile_0_0.map.4.dds")
                                            .lexically_normal();
                             }),
            "non-file Chrono ground-texture sidecar was ignored or inventoried as an asset");
    require(hasFinding(chronoReport, "timetable track", "9999") &&
                std::none_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                             [](const auto& finding) {
                                 return finding.category == "timetable track" &&
                                        (finding.reference == "101" ||
                                         finding.reference == "200" ||
                                         finding.reference == "103" ||
                                         finding.reference == "201");
                             }),
            "timetable track IDs in base and Chrono placements were not resolved correctly");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "timetable track" &&
                                   finding.source ==
                                       scenario / "TTData" / "ChronoTrackTrip.ttr" &&
                                   finding.reference == "9998" &&
                                   finding.detail.find("line 16") != std::string::npos;
                        }) &&
                std::none_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                             [&](const auto& finding) {
                                 return finding.category == "timetable track" &&
                                        finding.source ==
                                            scenario / "TTData" / "ChronoTrackTrip.ttr" &&
                                        (finding.reference == "103" ||
                                         finding.reference == "201");
                             }),
            "Chrono timetable track IDs were not checked against overlay placements");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "chrono timetable" &&
                                   finding.reference == "addtrip" &&
                                   finding.detail.find("ChronoMissingTrip") !=
                                       std::string::npos;
                        }),
            "date-selected Chrono timetable dependencies were not checked");
    require(
        hasFinding(chronoReport, "Chrono AI vehicle", "missing-chrono-group.bus") &&
            hasFinding(chronoReport, "Chrono AI vehicle", "missing-chrono-group.ovh") &&
        hasFinding(chronoReport, "Chrono AI vehicle", "missing-chrono-ailist.bus") &&
        hasFinding(chronoReport, "Chrono AI vehicle", "missing-chrono-depot.bus") &&
            hasFinding(chronoReport, "Chrono AI train", "missing-chrono-train.zug") &&
        hasFinding(chronoReport, "Chrono AI train", "missing-chrono-ailist.zug") &&
        hasFinding(chronoReport, "Chrono AI train vehicle", "missing-chrono-train-car.ovh") &&
        hasFinding(chronoReport, "human", "missing-chrono-scenario-human.hum") &&
        hasFinding(chronoReport, "driver", "missing-chrono-scenario-driver.hum") &&
        hasFinding(chronoReport, "human", "missing-chrono-human.hum") &&
        hasFinding(chronoReport, "driver", "missing-chrono-driver.hum"),
        "Chrono AI vehicle update references were not checked");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "unsupported list entry" &&
                                   finding.source == scenario / "humans.txt" &&
                                   finding.reference == "not-a-scenario-human-reference";
                        }),
            "non-path entries in scenario-local human lists were silently ignored");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                    [&](const auto& finding) {
                        return finding.category == "human" &&
                               finding.source == scenario / "humans_#upd.cfg" &&
                               finding.reference == "Humans\\missing-chrono-human.hum";
                    }) &&
            std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "driver" &&
                                   finding.source == scenario / "drivers_#upd.cfg" &&
                                   finding.reference ==
                                       "Humans\\missing-chrono-driver.hum";
                        }),
        "Chrono human/driver update paths lost their source attribution");
    require(hasFinding(chronoReport, "AI group HOF", "AbsentChronoGroupHof") &&
                hasFinding(chronoReport, "AI depot HOF", "AbsentChronoDepotHof") &&
                std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.category == "AI group HOF" &&
                                       finding.source == scenario / "ailists_#upd.cfg" &&
                                       finding.reference == "AbsentChronoGroupHof";
                            }) &&
                std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.category == "AI group HOF" &&
                                       finding.source == chronoMap / "ailists.cfg" &&
                                       finding.reference == "AbsentChronoGroupHof";
                            }) &&
                std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.category == "AI depot HOF" &&
                                       finding.source == scenario / "ailists_#upd.cfg" &&
                                       finding.reference == "AbsentChronoDepotHof";
                            }) &&
                std::none_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                             [&](const auto& finding) {
                                 return (finding.category == "AI group HOF" ||
                                         finding.category == "AI depot HOF") &&
                                        finding.source == scenario / "ailists_#upd.cfg" &&
                                        finding.reference == "ExpectedHof";
                             }),
            "Chrono AI group HOF associations were not checked against the update source");
    require(hasFinding(chronoReport, "Chrono ticket pack", "missing-chrono.otp") &&
                std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.category == "currency" &&
                                       finding.source == scenario / "Chrono.cfg" &&
                                       finding.reference == "Money\\missing-chrono.cfg";
                            }),
            "Chrono ticket-pack and currency overrides were not checked");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "unsupported section" &&
                                   finding.source == scenario / "Chrono.cfg" &&
                                   finding.reference == "unsupported_chrono_setting";
                        }),
            "unsupported Chrono.cfg section was silently ignored");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "unsupported section" &&
                                   finding.source == scenario / "ailists_#upd.cfg" &&
                                   finding.reference == "unsupported_chrono_ai";
                        }),
            "unsupported Chrono AI-list sections were not reported");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "Chrono traffic update" &&
                                   finding.source == scenario / "chrono_#upd.cfg" &&
                                   finding.detail.find("references in the file are not checked") !=
                                       std::string::npos;
                        }),
            "unsupported Chrono traffic update was not identified");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "Chrono update" &&
                                   finding.source == scenario / "humans_#upd.cfg" &&
                                   finding.detail.find("full update semantics are not validated") !=
                                       std::string::npos;
                        }),
            "partially interpreted Chrono human update was not marked unsupported");
    require(hasFinding(chronoReport, "human", "missing-chrono-human.hum"),
            "Chrono human update references were not checked");
    require(chronoSourceFinding("object", "chrono-replacement.sco") &&
                chronoSourceFinding("object", "chrono-added.sco") &&
                chronoSourceFinding("spline", "chrono-replacement.sli") &&
                chronoSourceFinding("spline", "chrono-added.sli"),
            "Chrono additive and selector dependencies were not checked");
    require(hasFinding(chronoReport, "parked object", "missing-chrono-parked.sco") &&
                !std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                             [&](const auto& finding) {
                                 return finding.category == "park list" &&
                                        finding.source == scenario / "tile_0_0.map" &&
                                        finding.reference == "parklist_p_7.txt" &&
                                        finding.detail.find("not found") != std::string::npos;
                             }),
            "Chrono-specific car-park list was not preferred over the base list");
    require(hasFinding(chronoReport, "parked object", "missing-no-overlay-chrono-parked.sco"),
            "Chrono car-park lists without a matching tile overlay were not checked");
    require(chronoSourceFinding("chrono tile", "selobject") &&
                chronoSourceFinding("terrain", "tile_0_0.map.terrain") &&
                chronoSourceFinding("water", "tile_0_0.map.water"),
            "Chrono selector and sidecar errors were not reported");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.unsupported &&
                                   finding.category == "unsupported section" &&
                                   finding.source == scenario / "tile_0_0.map" &&
                                   finding.reference == "unsupported_chrono_tile";
                        }),
            "unsupported section in a Chrono tile was not reported");
    const auto containsChronoSource = [&](const std::filesystem::path& path) {
        return std::any_of(chronoReport.sourceFiles.begin(), chronoReport.sourceFiles.end(),
                          [&](const auto& source) {
                              return std::filesystem::equivalent(source, path);
                          });
    };
    require(containsChronoSource(scenario / "tile_0_0.map") &&
               containsChronoSource(scenario / "tile_0_0.map.terrain") &&
               containsChronoSource(scenario / "tile_0_0.map.water"),
            "source inventory omitted malformed Chrono source files");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "chrono tile" &&
                                   finding.source == brokenScenario / "tile_0_0.map";
                        }),
            "malformed Chrono tile was not reported");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.source == brokenScenario / "tile_0_0.map" &&
                                   finding.category == "water";
                        }),
            "Chrono sidecars must be checked even when the overlay is malformed");
    const auto independentWarning = [&](const std::string& detail) {
        return std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                           [&](const auto& finding) {
                               return finding.source == dependentScenario / "tile_0_0.map" &&
                                      finding.category == "chrono tile" &&
                                      finding.detail.find("Independent scenario check") !=
                                          std::string::npos &&
                                      finding.detail.find(detail) != std::string::npos;
                           });
    };
    require(independentWarning("missing its value") && independentWarning("did not match"),
            "malformed and cross-scenario selectors must be reported as independent checks");
    require(std::count_if(chronoReport.findings.begin(), chronoReport.findings.end(),
                          [&](const auto& finding) {
                              return finding.source == dependentScenario / "tile_0_0.map" &&
                                     finding.category == "chrono tile" &&
                                     finding.detail.find("Active Chrono combination") !=
                                         std::string::npos &&
                                     finding.detail.find("missing its value") !=
                                         std::string::npos;
                          }) == 1,
            "repeated combination diagnostics should retain one example date");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.source == invalidDateScenario / "tile_0_0.map" &&
                                   finding.category == "object" &&
                                   finding.reference.find("invalid-date.sco") !=
                                       std::string::npos;
                        }),
            "independent validation should include invalid-date scenarios");
    const auto combinedSourceFinding = [&](const std::string& category,
                                           const std::string& reference) {
        return std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                           [&](const auto& finding) {
                               return finding.source == dependentScenario / "tile_0_0.map" &&
                                      finding.category == category &&
                                      finding.reference.find(reference) != std::string::npos;
                           });
    };
    require(combinedSourceFinding("object", "depends-on-other.sco") &&
                combinedSourceFinding("spline", "depends-on-other.sli") &&
                hasFinding(chronoReport, "parked object", "missing-combined-chrono-parked.sco"),
            "overlap after a scenario ends did not validate dependent selector assets");
    require(std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.source == invalidDateScenario / "Chrono.cfg" &&
                                   finding.category == "chrono" &&
                                   finding.detail.find("scenario is inactive") !=
                                       std::string::npos;
                        }),
            "invalid Chrono dates must produce configuration diagnostics");
    require(!hasFinding(chronoReport, "object", "unlisted.sco") &&
                !hasFinding(chronoReport, "object", "no-config.sco") &&
                !hasFinding(chronoReport, "object", "unreachable.sco") &&
                !hasFinding(chronoReport, "object", "disjoint.sco"),
            "unmatched, unconfigured or nonoverlapping Chrono records were treated as active");
    require(std::any_of(chronoReport.sourceFiles.begin(), chronoReport.sourceFiles.end(),
                        [&](const auto& source) {
                            return source.lexically_normal() ==
                                   (scenario / "unlisted.map").lexically_normal();
                        }) &&
                std::any_of(chronoReport.findings.begin(), chronoReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.unsupported &&
                                       finding.category == "unclassified Chrono file" &&
                                       finding.source == scenario / "unlisted.map";
                            }),
            "unlisted Chrono scenario file was not inventoried as unsupported");
    const auto badConfigMap = root / "Maps" / "BadChronoConfig";
    write(badConfigMap / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n");
    write(badConfigMap / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(badConfigMap / "tile_0_0.map.terrain", validTerrain);
    const auto badConfig = badConfigMap / "Chrono" / "Broken" / "Chrono.cfg";
    write(badConfig, std::string("\xff\xfe\x41", 3));
    write(badConfig.parent_path() / "tile_0_0.map",
          "[version]\n14\n[object]\n0\nScenery\\bad-config-added.sco\n101\n"
          "1\n2\n3\n0\n0\n0\n0\n0\n");
    const auto badConfigReport = openbus::map::validateMapAssets(badConfigMap, root);
    require(badConfigReport.chronoTilesScanned == 1 &&
                badConfigReport.chronoCombinedTilesScanned == 0 &&
                hasFinding(badConfigReport, "object", "bad-config-added.sco") &&
                std::any_of(badConfigReport.findings.begin(), badConfigReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.source == badConfig &&
                                       finding.category == "chrono" &&
                                       finding.detail.find("UTF-16") != std::string::npos;
                            }) &&
                std::any_of(badConfigReport.findings.begin(), badConfigReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.source == badConfigMap / "Chrono" &&
                                       finding.category == "chrono" &&
                                       finding.detail.find("combinations were not checked") !=
                                           std::string::npos;
                            }),
            "unreadable Chrono dates must not stop independent validation or imply coverage");
    const auto invalidChronoRoot = root / "Maps" / "InvalidChronoRoot";
    write(invalidChronoRoot / "global.cfg", "[map]\n0\n0\ntile_0_0.map\n");
    write(invalidChronoRoot / "tile_0_0.map", "[version]\n14\n[terrain]\n");
    write(invalidChronoRoot / "tile_0_0.map.terrain", validTerrain);
    write(invalidChronoRoot / "Chrono", "not a directory");
    const auto invalidChronoReport = openbus::map::validateMapAssets(invalidChronoRoot, root);
    require(std::any_of(invalidChronoReport.findings.begin(),
                        invalidChronoReport.findings.end(),
                        [&](const auto& finding) {
                            return finding.category == "chrono" &&
                                   finding.source == invalidChronoRoot / "Chrono" &&
                                   finding.detail.find("not a directory") != std::string::npos;
                        }) &&
                std::any_of(invalidChronoReport.findings.begin(),
                            invalidChronoReport.findings.end(),
                            [&](const auto& finding) {
                                return finding.category == "chrono" &&
                                       finding.source == invalidChronoRoot / "Chrono" &&
                                       finding.detail.find("combinations were not checked") !=
                                           std::string::npos;
                            }),
            "invalid Chrono directory was not reported");

    const auto absentMap = root / "Maps" / "Absent";
    write(absentMap / "global.cfg", "[worldcoordinates]\n[map]\n0\n0\ntile_0_0.map\n"
                                    "[map]\n1\n0\ntile_1_0.map\n");
    write(absentMap / "humans.txt", "Humans\\absent.hum\n");
    std::filesystem::create_directories(absentMap / "tile_1_0.map");
    const auto absentReport = openbus::map::validateMapAssets(absentMap, root);
    require(absentReport.tilesScanned == 0 &&
                hasFinding(absentReport, "tile", "tile_0_0.map") &&
                hasFinding(absentReport, "tile", "tile_1_0.map") &&
                std::any_of(absentReport.findings.begin(), absentReport.findings.end(),
                            [](const auto& finding) {
                                return finding.category == "tile" &&
                                       finding.reference.find("tile_1_0.map") !=
                                           std::string::npos &&
                                       finding.detail.find("not a regular file") !=
                                           std::string::npos;
                            }) &&
                hasFinding(absentReport, "human", "absent.hum"),
            "missing or non-regular tiles should not prevent dependency reporting");
    bool defaultLoaderRejectedMissingTiles = false;
    try {
        (void)openbus::map::loadMapDefinition(absentMap);
    } catch (const std::runtime_error&) {
        defaultLoaderRejectedMissingTiles = true;
    }
    require(defaultLoaderRejectedMissingTiles,
            "normal map loader must still reject missing tiles");

    const auto missingGlobalMap = root / "Maps" / "MissingGlobal";
    std::filesystem::create_directories(missingGlobalMap);
    const auto missingGlobalReport =
        openbus::map::validateMapAssets(missingGlobalMap, root);
    require(missingGlobalReport.findings.size() == 1 &&
                missingGlobalReport.findings.front().category == "map configuration" &&
                missingGlobalReport.findings.front().source ==
                    missingGlobalMap / "global.cfg" &&
                missingGlobalReport.findings.front().detail.find("not found") !=
                    std::string::npos &&
                !missingGlobalReport.complete,
            "missing global.cfg did not produce an explicit incomplete validation report");

    const auto directoryGlobalMap = root / "Maps" / "DirectoryGlobal";
    std::filesystem::create_directories(directoryGlobalMap / "global.cfg");
    const auto directoryGlobalReport =
        openbus::map::validateMapAssets(directoryGlobalMap, root);
    require(directoryGlobalReport.findings.size() == 1 &&
                directoryGlobalReport.findings.front().detail.find("not a regular file") !=
                    std::string::npos &&
                !directoryGlobalReport.complete,
            "non-file global.cfg did not produce an explicit incomplete report");

    const auto malformedGlobalMap = root / "Maps" / "MalformedGlobal";
    write(malformedGlobalMap / "global.cfg", "[map]\ninvalid-x\n0\ntile_0_0.map\n");
    const auto malformedGlobalReport =
        openbus::map::validateMapAssets(malformedGlobalMap, root);
    require(malformedGlobalReport.findings.size() == 1 &&
                malformedGlobalReport.findings.front().category == "map configuration" &&
                malformedGlobalReport.findings.front().detail.find("Could not parse") == 0 &&
                malformedGlobalReport.sourceFiles.size() == 1 &&
                malformedGlobalReport.sourceFiles.front() ==
                    std::filesystem::absolute(malformedGlobalMap / "global.cfg")
                        .lexically_normal() &&
                !malformedGlobalReport.complete,
            "malformed global.cfg did not produce an incomplete report with its source inventoried");

    const auto nonDirectoryMap = root / "Maps" / "NotAMapDirectory";
    write(nonDirectoryMap, "not a map directory");
    const auto nonDirectoryMapReport = openbus::map::validateMapAssets(nonDirectoryMap, root);
    require(nonDirectoryMapReport.findings.size() == 1 &&
                nonDirectoryMapReport.findings.front().category == "map input" &&
                nonDirectoryMapReport.findings.front().detail == "Map path is not a directory" &&
                !nonDirectoryMapReport.complete,
            "non-directory map input did not produce an explicit incomplete report");

    const auto invalidOmsiRoot = root / "NotAnOmsiRoot";
    write(invalidOmsiRoot, "not a directory");
    const auto invalidOmsiRootReport =
        openbus::map::validateMapAssets(map, invalidOmsiRoot);
    require(invalidOmsiRootReport.findings.size() == 1 &&
                invalidOmsiRootReport.findings.front().category == "OMSI root" &&
                invalidOmsiRootReport.findings.front().detail == "OMSI root is not a directory" &&
                !invalidOmsiRootReport.complete,
            "invalid OMSI root did not produce an explicit incomplete report");

}

} // namespace openbus::map_asset_probe
