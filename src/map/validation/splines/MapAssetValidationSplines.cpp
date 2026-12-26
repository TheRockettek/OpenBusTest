#include "map/validation/MapAssetValidationInternal.h"

#include "core/AssetPath.h"
#include "core/Utf8Path.h"
#include "map/collision/MapCollisionBuilder.h"
#include "map/geometry/MapSplineProfile.h"
#include "assets/TextureLoader.h"

#include <exception>
#include <string>
#include <unordered_set>
#include <vector>

namespace openbus::map::detail {

void checkSpline(MapAssetValidationReport& report, const std::filesystem::path& source,
                 const std::string& reference, const std::filesystem::path& mapRoot,
                 const std::filesystem::path& omsiRoot,
                 std::unordered_set<std::string>& checkedProfiles) {
    const std::vector<std::filesystem::path> roots = {omsiRoot, mapRoot};
    const auto profilePath = findAsset(roots, reference, false, false, &report);
    if (profilePath.empty()) {
        checkReference(report, "spline", source, reference, roots);
        return;
    }
    if (!checkedProfiles.insert(cacheKey(profilePath)).second) {
        return;
    }
    try {
        const auto profile = loadMapSplineProfile(profilePath);
        for (const auto& directive : profile.unsupportedDirectives) {
            report.findings.push_back(
                {"unsupported section",
                 profilePath,
                 directive.keyword,
                 "OpenBus does not implement this spline-profile directive (line " +
                     std::to_string(directive.line) + ")",
                 {},
                 true});
        }
        const auto profileRoot = profilePath.parent_path();
        for (const auto& texture : profile.textures) {
            try {
                const auto surfacePath =
                    resolveRoadSurfaceHeightMap(mapRoot, omsiRoot, profilePath, texture, true);
                if (!surfacePath.empty()) {
                    recordSourceFile(report, surfacePath);
                    rendering::Image surface;
                    if (!rendering::TextureLoader::readImage(surfacePath, surface)) {
                        report.findings.push_back(
                            {"spline surface height map", profilePath, pathToUtf8(surfacePath),
                             "Collision surface height map could not be decoded as an image"});
                    }
                }
            } catch (const std::exception& error) {
                report.findings.push_back(
                    {"spline surface height map", profilePath, texture, error.what()});
            }
            const auto relative = assetPath(texture);
            const std::vector<std::filesystem::path> textureRoots = {
                profileRoot / "texture", profileRoot, omsiRoot / "Texture", omsiRoot};
            const bool hasSubdirectoryTexture =
                relative.has_parent_path() &&
                !findAsset({profileRoot / relative.parent_path() / "texture"},
                           pathToUtf8(relative.filename()), false, false, &report)
                     .empty();
            if (!hasSubdirectoryTexture) {
                checkReference(report, "spline texture", profilePath, texture, textureRoots, true);
            } else {
                checkReference(report, "spline texture", profilePath,
                               pathToUtf8(relative.filename()),
                               {profileRoot / relative.parent_path() / "texture"}, true);
            }
        }
    } catch (const std::exception& error) {
        report.findings.push_back({"spline", profilePath, {}, error.what()});
    }
}

} // namespace openbus::map::detail
