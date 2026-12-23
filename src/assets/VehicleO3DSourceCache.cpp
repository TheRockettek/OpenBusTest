#include "assets/VehicleO3DSourceCache.h"

#include "assets/O3DLoader.h"
#include "assets/VehicleO3DCodec.h"

#include <algorithm>
#include <array>
#include <cfenv>
#include <cstddef>
#include <fstream>
#include <mutex>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
// Defined only by the isolated probe executable.
void vehicleO3DSourceCacheProbePoint(const char* stage);
#endif

#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__SSE__) || defined(_M_X64))
#include <xmmintrin.h>
#define OPENBUS_O3D_CACHE_HAS_MXCSR 1
#endif

namespace openbus::rendering {
namespace {

// This bounds cache-owned snapshots and limits the additional parseBytes copy.
constexpr std::size_t maxSourceBytes = O3DLoader::vehicleCacheMaxSourceBytes;
constexpr std::size_t chunkSize = 64U * 1024;
std::mutex admission;

std::optional<std::vector<std::uint8_t>> readSnapshot(const std::filesystem::path& path,
                                                      std::string& diagnostic) {
    std::error_code error;
    if (!std::filesystem::is_regular_file(path, error) || error) {
        diagnostic = "source is unavailable or not a regular file";
        return std::nullopt;
    }
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        diagnostic = "cannot open source snapshot";
        return std::nullopt;
    }
    std::vector<std::uint8_t> bytes;
    std::array<char, chunkSize> buffer{};
    for (;;) {
        input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
        const auto count = static_cast<std::size_t>(input.gcount());
        if (count > maxSourceBytes - bytes.size()) {
            diagnostic = "source snapshot exceeds cache memory limit";
            return std::nullopt;
        }
        bytes.insert(bytes.end(), buffer.data(), buffer.data() + count);
        if (input.bad() || (input.fail() && !input.eof())) {
            diagnostic = "source snapshot read failed";
            return std::nullopt;
        }
        if (input.eof()) {
            return bytes;
        }
    }
}

std::optional<std::string_view> buildIdentity(std::string& diagnostic) {
#if !defined(OPENBUS_VEHICLE_O3D_BUILD_ID)
    diagnostic = "O3D parser and codec build identity is unavailable";
    return std::nullopt;
#elif defined(__FAST_MATH__) || defined(_M_FP_FAST)
    diagnostic = "fast-math builds are unsupported";
    return std::nullopt;
#elif !defined(OPENBUS_O3D_CACHE_HAS_MXCSR)
    diagnostic = "floating-point mode cannot be identified on this architecture";
    return std::nullopt;
#else
    constexpr std::string_view identity = OPENBUS_VEHICLE_O3D_BUILD_ID;
    if (identity.empty() || identity.size() > 4096) {
        diagnostic = "O3D parser and codec build identity is invalid";
        return std::nullopt;
    }
    // Restrict reuse to the default rounding and denormal modes. The build
    // identity must additionally cover compiler options and target features.
    if (std::fegetround() != FE_TONEAREST || (_mm_getcsr() & 0xe040U) != 0) {
        diagnostic = "floating-point mode is unsupported";
        return std::nullopt;
    }
    return identity;
#endif
}

std::vector<std::byte> makeKey(std::string_view identity, std::span<const std::uint8_t> source) {
    constexpr std::string_view tag = "openbus-vehicle-o3d-source-v1";
    std::vector<std::byte> key;
    key.reserve(tag.size() + 4 + identity.size() + source.size());
    for (const char value : tag) {
        key.push_back(static_cast<std::byte>(value));
    }
    const auto length = static_cast<std::uint32_t>(identity.size());
    for (unsigned shift = 0; shift < 32; shift += 8) {
        key.push_back(static_cast<std::byte>((length >> shift) & 0xffU));
    }
    for (const char value : identity) {
        key.push_back(static_cast<std::byte>(value));
    }
    for (const auto value : source) {
        key.push_back(static_cast<std::byte>(value));
    }
    return key;
}

VehicleO3DSourceCacheResult fallback(const std::filesystem::path& path, std::string diagnostic) {
#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
    vehicleO3DSourceCacheProbePoint("before-fallback-parse");
#endif
    return {O3DLoader::parse(path), false, std::move(diagnostic)};
}

using CacheAttempt = std::variant<VehicleO3DSourceCacheResult, std::string>;

CacheAttempt load(const std::filesystem::path& path,
                  const VehicleO3DSourceCacheSettings& settings) {
    if (!settings.enabled || settings.budget == 0) {
        return std::string("cache disabled");
    }
    if (settings.directory.empty() || !settings.directory.is_absolute()) {
        return std::string("cache directory is unavailable or not absolute");
    }
    std::string diagnostic;
    const auto identity = buildIdentity(diagnostic);
    if (!identity) {
        return diagnostic;
    }
    std::unique_lock lock(admission, std::try_to_lock);
    if (!lock.owns_lock()) {
        return std::string("cache busy");
    }
    auto snapshot = readSnapshot(path, diagnostic);
    if (!snapshot) {
        return diagnostic;
    }
    const auto key = makeKey(*identity, *snapshot);
    openbus::core::PersistentArtifactCache cache(settings.directory, settings.budget);
    auto payload = cache.read(key, diagnostic);
    if (payload) {
        auto mesh = decodeVehicleO3D(*payload, diagnostic);
        if (!mesh) {
            return "cached O3D is invalid: " + diagnostic;
        }
#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
        vehicleO3DSourceCacheProbePoint("before-hit-recheck");
#endif
        if (!detail::vehicleO3DSourceMatches(path, *snapshot)) {
            return std::string("source changed during cache lookup");
        }
        return VehicleO3DSourceCacheResult{std::make_shared<ParsedObj>(std::move(*mesh)), true,
                                           "hit"};
    }
    if (diagnostic != "miss") {
        return "cache lookup failed: " + diagnostic;
    }
    // Parse the same bytes that form the complete key.
    auto mesh = O3DLoader::parseBytesForVehicleCache(*snapshot, diagnostic);
    if (!mesh) {
        return diagnostic.empty() ? std::string("source snapshot could not be parsed") : diagnostic;
    }
    auto encoded = encodeVehicleO3D(*mesh, diagnostic);
    if (!encoded) {
        return "source is unsupported by cache codec: " + diagnostic;
    }
#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
    vehicleO3DSourceCacheProbePoint("before-publication-recheck");
#endif
    if (!detail::vehicleO3DSourceMatches(path, *snapshot)) {
        return std::string("source changed during cache preparation");
    }
    if (!cache.write(key, *encoded, diagnostic)) {
        return "cache publication failed: " + diagnostic;
    }
#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
    vehicleO3DSourceCacheProbePoint("after-publication");
#endif
    if (!detail::vehicleO3DSourceMatches(path, *snapshot)) {
        return std::string("source changed during cache publication");
    }
    return VehicleO3DSourceCacheResult{std::move(mesh), false, "miss; stored"};
}

} // namespace

namespace detail {
bool vehicleO3DSourceMatches(const std::filesystem::path& path,
                             std::span<const std::uint8_t> snapshot) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return false;
    }
    std::array<char, chunkSize> buffer{};
    std::size_t offset = 0;
    while (offset < snapshot.size()) {
        const auto count = std::min(buffer.size(), snapshot.size() - offset);
        input.read(buffer.data(), static_cast<std::streamsize>(count));
        if (input.gcount() != static_cast<std::streamsize>(count) ||
            !std::equal(buffer.begin(), buffer.begin() + count, snapshot.begin() + offset,
                        [](char left, std::uint8_t right) {
                            return static_cast<unsigned char>(left) == right;
                        })) {
            return false;
        }
        offset += count;
    }
    char extra = 0;
    input.read(&extra, 1);
    return input.eof() && input.gcount() == 0 && !input.bad();
}
} // namespace detail

VehicleO3DSourceCacheResult
loadVehicleO3DSourceCached(const std::filesystem::path& path,
                           const VehicleO3DSourceCacheSettings& settings) {
    std::string diagnostic;
    try {
        auto attempt = load(path, settings);
        if (auto* result = std::get_if<VehicleO3DSourceCacheResult>(&attempt)) {
            return std::move(*result);
        }
        diagnostic = std::move(std::get<std::string>(attempt));
    } catch (const std::exception& error) {
        diagnostic = std::string("cache failed: ") + error.what();
    }
    return fallback(path, std::move(diagnostic));
}

} // namespace openbus::rendering
