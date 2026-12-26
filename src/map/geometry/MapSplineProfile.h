#pragma once

#include <array>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace openbus::map {

inline constexpr int MAP_SPLINE_PATH_TYPE_ROAD = 0;
inline constexpr int MAP_SPLINE_PATH_TYPE_HUMAN = 1;
// Observed in installed rail profiles; native parser/consumer semantics are unconfirmed.
inline constexpr int MAP_SPLINE_PATH_TYPE_RAIL = 2;

struct MapSplineProfilePoint {
    double lateral = 0.0;
    double height = 0.0;
    double textureU = 0.0;
    double textureVPerMeter = 0.0;
};

struct MapSplineProfileSection {
    int textureIndex = -1;
    bool scaleTextureByLength = false;
    std::vector<MapSplineProfilePoint> points;
};

struct MapSplineHeightProfile {
    // Source fields are retained in order; valid lateral extents can bound cant geometry.
    std::array<std::string, 4> rawFields;
    std::array<double, 4> values = {};
    bool valid = false;
};

struct MapSplinePathDefinition {
    // The first fields identify path type and lateral/height offsets; retain the rest verbatim.
    std::vector<std::string> rawFields;
    std::vector<double> numericFields;
    bool numericFieldsValid = false;
    std::optional<int> pathTypeCode;
    // Ordinal in the authored sequence of [path] and [path_2] records.
    std::optional<std::size_t> sourcePathIndex;
};

struct MapSplineExtendedPath {
    std::array<std::string, 6> rawFields;
    std::array<double, 6> values = {};
    std::size_t sourceLine = 0;
    std::size_t sourcePathIndex = 0;
    // Completeness and finite numeric parsing only, not native semantic validation.
    bool valid = false;
};

struct MapSplinePathOffset {
    std::size_t pathIndex = 0;
    double lateralMeters = 0.0;
    double heightMeters = 0.0;
    bool reversed = false;
    bool bidirectional = false;
};

struct MapSplineUnsupportedDirective {
    std::string keyword;
    std::size_t line = 0;
};

struct MapSplineCollisionInputIssue {
    std::size_t line = 0;
    std::string directive;
};

enum class MirroredRoadDirectionPolicy {
    Correct,
    Authored,
};

struct MapSplineProfile {
    std::vector<std::string> textures;
    std::vector<int> textureAlphaModes;
    std::vector<MapSplineProfileSection> sections;
    std::vector<MapSplineHeightProfile> heightProfiles;
    std::vector<MapSplinePathDefinition> paths;
    // Retained separately until the sixth field and runtime semantics are verified.
    std::vector<MapSplineExtendedPath> extendedPaths;
    std::optional<double> explicitCantHalfWidth;
    bool editorOnly = false;
    // Preserve the spline for rendering; omit its profile strips from map collision.
    bool noCollision = false;
    std::vector<MapSplineUnsupportedDirective> unsupportedDirectives;
    // Known malformed inputs affecting collision; zero does not prove completeness.
    std::size_t collisionInputIssueCount = 0;
    std::optional<MapSplineCollisionInputIssue> firstCollisionInputIssue;
};

// Reads text-based StreetCreator/OMSI .sli cross-sections, UVs, height profiles,
// path records, texture references, [scaleTexByLength], [halfcantwidth], and [nocollision].
// Unsupported [patchwork_chain] textures use their declared base [matl] texture.
MapSplineProfile loadMapSplineProfile(const std::filesystem::path& path);

// Returns [halfcantwidth] when valid, otherwise the maximum absolute x extent
// across valid [heightprofile] records. A missing result means no usable width
// was authored.
std::optional<double> mapSplineProfileCantHalfWidth(const MapSplineProfile& profile) noexcept;

bool mapSplineProfileHasPathType(const MapSplineProfile& profile, int pathTypeCode) noexcept;
std::optional<MirroredRoadDirectionPolicy>
parseMirroredRoadDirectionPolicy(std::string_view value) noexcept;

// Correct mirrored unidirectional road paths by default; bidirectional and
// human paths retain their authored directions. Authored mode restores legacy behavior.
std::vector<MapSplinePathOffset> mapSplineProfilePathOffsets(
    const MapSplineProfile& profile, int pathTypeCode, bool mirrored = false,
    MirroredRoadDirectionPolicy policy = MirroredRoadDirectionPolicy::Correct);

} // namespace openbus::map
