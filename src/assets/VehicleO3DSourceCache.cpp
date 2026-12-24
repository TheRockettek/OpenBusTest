#include "assets/VehicleO3DSourceCache.h"

#include "assets/O3DLoader.h"
#include "assets/VehicleO3DCodec.h"
#include "assets/VehicleO3DFloatingPointMode.h"
#include "core/RegularFileReader.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <mutex>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
// Defined only by the isolated probe executable.
void vehicleO3DSourceCacheProbePoint(const char* stage);
#endif

namespace openbus::rendering {
namespace {

// This bounds cache-owned snapshots and limits the additional parseBytes copy.
constexpr std::size_t maxSourceBytes = O3DLoader::vehicleCacheMaxSourceBytes;
constexpr std::size_t chunkSize = 64U * 1024;
std::mutex admission;

std::optional<std::vector<std::uint8_t>> readSnapshot(const std::filesystem::path& path,
                                                      std::string& diagnostic) {
#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
    vehicleO3DSourceCacheProbePoint("before-source-open");
#endif
    openbus::RegularFileReader input(path);
    if (!input.valid()) {
        diagnostic =
            "source is unavailable or not a regular file, or verified reads are unsupported";
        return std::nullopt;
    }
    std::vector<std::uint8_t> bytes;
    std::array<char, chunkSize> buffer{};
    for (;;) {
        std::size_t count = 0;
        if (!input.read(buffer.data(), buffer.size(), count)) {
            diagnostic = "source snapshot read failed";
            return std::nullopt;
        }
        if (count > maxSourceBytes - bytes.size()) {
            diagnostic = "source snapshot exceeds cache memory limit";
            return std::nullopt;
        }
        bytes.insert(bytes.end(), buffer.data(), buffer.data() + count);
        if (count == 0) {
            return bytes;
        }
    }
}

std::optional<std::string_view> buildIdentity(std::string& diagnostic) {
#if !defined(OPENBUS_VEHICLE_O3D_BUILD_ID)
    diagnostic = "O3D parser and codec build identity is unavailable";
    return std::nullopt;
#else
    constexpr std::string_view identity = OPENBUS_VEHICLE_O3D_BUILD_ID;
    if (identity.empty() || identity.size() > 4096) {
        diagnostic = "O3D parser and codec build identity is invalid";
        return std::nullopt;
    }
    // The build identity must additionally cover compiler options and target features.
    if (!detail::supportsVehicleO3DCacheFloatingPointMode()) {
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

std::optional<std::string_view> cacheIdentity(const VehicleO3DSourceCacheSettings& settings,
                                              std::string& diagnostic) {
    if (!settings.enabled || settings.budget == 0) {
        diagnostic = "cache disabled";
        return std::nullopt;
    }
    if (settings.directory.empty() || !settings.directory.is_absolute()) {
        diagnostic = "cache directory is unavailable or not absolute";
        return std::nullopt;
    }
    return buildIdentity(diagnostic);
}

CacheAttempt loadSnapshot(std::span<const std::uint8_t> snapshot,
                          const VehicleO3DSourceCacheSettings& settings, std::string_view identity,
                          const std::filesystem::path* path) {
    std::string diagnostic;
    const auto key = makeKey(identity, snapshot);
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
        if (path && !detail::vehicleO3DSourceMatches(*path, snapshot)) {
            return std::string("source changed during cache lookup");
        }
        return VehicleO3DSourceCacheResult{std::make_shared<ParsedObj>(std::move(*mesh)), true,
                                           "hit"};
    }
    if (diagnostic != "miss") {
        return "cache lookup failed: " + diagnostic;
    }
    // Parse the same bytes that form the complete key.
    std::vector<std::uint8_t> parserInput(snapshot.size());
    std::copy(snapshot.begin(), snapshot.end(), parserInput.begin());
    auto mesh = O3DLoader::parseBytesForVehicleCache(std::move(parserInput), diagnostic);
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
    if (path && !detail::vehicleO3DSourceMatches(*path, snapshot)) {
        return std::string("source changed during cache preparation");
    }
    if (!cache.write(key, *encoded, diagnostic)) {
        return "cache publication failed: " + diagnostic;
    }
#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
    vehicleO3DSourceCacheProbePoint("after-publication");
#endif
    if (path && !detail::vehicleO3DSourceMatches(*path, snapshot)) {
        return std::string("source changed during cache publication");
    }
    return VehicleO3DSourceCacheResult{std::move(mesh), false, "miss; stored"};
}

CacheAttempt load(const std::filesystem::path& path,
                  const VehicleO3DSourceCacheSettings& settings) {
    std::string diagnostic;
    const auto identity = cacheIdentity(settings, diagnostic);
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
    return loadSnapshot(*snapshot, settings, *identity, &path);
}

CacheAttempt loadOwnedSnapshot(std::span<const std::uint8_t> snapshot,
                               const VehicleO3DSourceCacheSettings& settings) {
    std::string diagnostic;
    const auto identity = cacheIdentity(settings, diagnostic);
    if (!identity) {
        return diagnostic;
    }
    std::unique_lock lock(admission, std::try_to_lock);
    if (!lock.owns_lock()) {
        return std::string("cache busy");
    }
    return loadSnapshot(snapshot, settings, *identity, nullptr);
}

} // namespace

namespace detail {
bool vehicleO3DSourceMatches(const std::filesystem::path& path,
                             std::span<const std::uint8_t> snapshot) {
    openbus::RegularFileReader input(path);
    if (!input.valid()) {
        return false;
    }
    std::array<char, chunkSize> buffer{};
    std::size_t offset = 0;
    while (offset < snapshot.size()) {
        const auto count = std::min(buffer.size(), snapshot.size() - offset);
        std::size_t actual = 0;
        if (!input.read(buffer.data(), count, actual) || actual == 0 ||
            !std::equal(buffer.begin(), buffer.begin() + actual, snapshot.begin() + offset,
                        [](char left, std::uint8_t right) {
                            return static_cast<unsigned char>(left) == right;
                        })) {
            return false;
        }
        offset += actual;
    }
    char extra = 0;
    std::size_t count = 0;
    return input.read(&extra, 1, count) && count == 0;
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

VehicleO3DSourceCacheResult
loadVehicleO3DSnapshotCached(std::span<const std::uint8_t> snapshot,
                             const VehicleO3DSourceCacheSettings& settings) {
    if (snapshot.size() > maxSourceBytes) {
        return {{}, false, "source snapshot exceeds cache memory limit"};
    }
    std::string diagnostic;
    try {
        auto attempt = loadOwnedSnapshot(snapshot, settings);
        if (auto* result = std::get_if<VehicleO3DSourceCacheResult>(&attempt)) {
            return std::move(*result);
        }
        diagnostic = std::move(std::get<std::string>(attempt));
    } catch (const std::exception& error) {
        diagnostic = std::string("cache failed: ") + error.what();
    }
    if (!detail::supportsVehicleO3DCacheFloatingPointMode()) {
        return {{},
                false,
                diagnostic + "; snapshot fallback rejected: unsupported floating-point mode"};
    }
    std::vector<std::uint8_t> parserInput(snapshot.size());
    std::copy(snapshot.begin(), snapshot.end(), parserInput.begin());
    std::string parseDiagnostic;
    auto mesh = O3DLoader::parseBytesForVehicleCache(std::move(parserInput), parseDiagnostic);
    if (!mesh) {
        diagnostic += "; snapshot fallback rejected: " +
                      (parseDiagnostic.empty() ? std::string("invalid source") : parseDiagnostic);
    } else {
        std::string validationDiagnostic;
        if (!encodeVehicleO3D(*mesh, validationDiagnostic)) {
            mesh.reset();
            diagnostic += "; snapshot fallback rejected: " + validationDiagnostic;
        }
    }
    return {std::move(mesh), false, std::move(diagnostic)};
}

} // namespace openbus::rendering
