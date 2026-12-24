#include "ProbeTempDirectory.h"
#include "assets/O3DLoader.h"
#include "assets/VehicleO3DCodec.h"
#include "assets/VehicleO3DSnapshotRequests.h"
#include "assets/VehicleO3DSourceCache.h"
#include "core/RegularFileReader.h"
#include "core/Utf8Path.h"

#include <bit>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__SSE__) || defined(_M_X64)) &&           \
    !defined(__FAST_MATH__) && !defined(_M_FP_FAST) &&                                             \
    ((defined(_WIN32) && defined(_MSC_VER)) || (defined(__GLIBC__) && defined(__USE_GNU)))
#define OPENBUS_SNAPSHOT_PROBE_SUPPORTED 1
#endif

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace {
using namespace openbus::rendering;
using openbus::core::PersistentArtifactCache;

#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
std::string changeAt;
std::filesystem::path changePath;
std::vector<std::uint8_t> replacement;
bool replaceSourceWithDirectory = false;
bool restoreSourceBeforeFallback = false;
bool reenterBeforeFallback = false;
std::filesystem::path reentrySource;
VehicleO3DSourceCacheSettings reentrySettings;
std::optional<VehicleO3DSourceCacheResult> reentryResult;
std::mutex snapshotProbeMutex;
std::condition_variable snapshotProbeCondition;
bool holdSnapshotWorkers = false;
std::size_t snapshotWorkersWaiting = 0;
#endif

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void integer(std::vector<std::uint8_t>& bytes, std::uint32_t value, unsigned width) {
    for (unsigned index = 0; index < width; ++index) {
        bytes.push_back(static_cast<std::uint8_t>(value >> (index * 8)));
    }
}

void real(std::vector<std::uint8_t>& bytes, float value) {
    integer(bytes, std::bit_cast<std::uint32_t>(value), 4);
}

std::vector<std::uint8_t> fixture(float x, float weight = 0.25F) {
    std::vector<std::uint8_t> bytes = {0x84, 0x19, 3, 0x17, 3, 0};
    for (int vertex = 0; vertex < 3; ++vertex) {
        for (int component = 0; component < 8; ++component) {
            real(bytes, component == 0 ? x + vertex : component == 4 ? 1.0F : 0.0F);
        }
    }
    bytes.push_back(0x49);
    integer(bytes, 1, 2);
    for (std::uint32_t index = 0; index < 3; ++index) {
        integer(bytes, index, 2);
    }
    integer(bytes, 0, 2);
    bytes.push_back(0x54);
    integer(bytes, 1, 2);
    bytes.push_back(4);
    bytes.insert(bytes.end(), {'b', 'o', 'n', 'e'});
    integer(bytes, 1, 2);
    integer(bytes, 2, 2);
    real(bytes, weight);
    return bytes;
}

void writeSource(const std::filesystem::path& path, const std::vector<std::uint8_t>& bytes) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output.write(reinterpret_cast<const char*>(bytes.data()),
                 static_cast<std::streamsize>(bytes.size()));
    require(static_cast<bool>(output), "could not write fixture");
}

void equivalent(const std::shared_ptr<ParsedObj>& expected,
                const std::shared_ptr<ParsedObj>& actual, const char* context) {
    if (!expected || !actual) {
        throw std::runtime_error(std::string(context) + ": expected parsed meshes");
    }
    std::string diagnostic;
    const auto first = encodeVehicleO3D(*expected, diagnostic);
    const auto second = encodeVehicleO3D(*actual, diagnostic);
    if (!first || !second || *first != *second) {
        throw std::runtime_error(std::string(context) + ": parsed mesh contents differ");
    }
}

std::filesystem::path entryPath(const std::filesystem::path& directory) {
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        if (entry.path().extension() == ".vrc") {
            return entry.path();
        }
    }
    throw std::runtime_error("cache entry not found");
}

void corrupt(const std::filesystem::path& path) {
    std::fstream file(path, std::ios::in | std::ios::out | std::ios::binary);
    require(static_cast<bool>(file), "cannot open entry");
    file.seekg(-1, std::ios::end);
    char byte = 0;
    file.read(&byte, 1);
    require(static_cast<bool>(file), "cannot read entry");
    byte ^= 1;
    file.seekp(-1, std::ios::end);
    file.write(&byte, 1);
    require(static_cast<bool>(file), "cannot corrupt entry");
}

std::vector<std::byte> entryKey(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    char header[28]{};
    file.read(header, sizeof(header));
    require(static_cast<bool>(file), "cannot read cache header");
    std::uint64_t size = 0;
    for (unsigned index = 0; index < 8; ++index) {
        size |= std::uint64_t{static_cast<unsigned char>(header[8 + index])} << (8 * index);
    }
    require(size <= PersistentArtifactCache::maxKeyBytes, "invalid cached key size");
    std::vector<std::byte> key(static_cast<std::size_t>(size));
    file.read(reinterpret_cast<char*>(key.data()), static_cast<std::streamsize>(key.size()));
    require(static_cast<bool>(file), "cannot read cached key");
    return key;
}

void testFallbacks(const std::filesystem::path& root, const std::filesystem::path& source) {
    VehicleO3DSourceCacheSettings settings;
    settings.directory = root / "disabled";
    const auto expected = O3DLoader::parse(source);
    auto result = loadVehicleO3DSourceCached(source, settings);
    require(!result.cacheHit && result.diagnostic == "cache disabled" &&
                !std::filesystem::exists(settings.directory),
            "disabled cache did not bypass disk");
    equivalent(expected, result.mesh, "disabled");
    const auto bytes = fixture(1.0F);
    result = loadVehicleO3DSnapshotCached(bytes, settings);
    require(!result.cacheHit && result.diagnostic.find("cache disabled") != std::string::npos &&
                !std::filesystem::exists(settings.directory),
            "disabled snapshot cache did not bypass disk");
#ifdef OPENBUS_SNAPSHOT_PROBE_SUPPORTED
    equivalent(O3DLoader::parseBytes(bytes), result.mesh, "disabled snapshot");
    auto repeated = bytes;
    repeated.insert(repeated.end(), {0x54, 0, 0});
    const auto unsupported = loadVehicleO3DSnapshotCached(repeated, settings);
    require(!unsupported.mesh &&
                unsupported.diagnostic.find("repeated O3D section") != std::string::npos,
            "snapshot fallback parsed beyond the supported cache limits");
    const auto nonfinite =
        loadVehicleO3DSnapshotCached(fixture(1.0F, std::numeric_limits<float>::quiet_NaN()),
                                     settings);
    require(!nonfinite.mesh &&
                nonfinite.diagnostic.find("snapshot fallback rejected") != std::string::npos,
            "snapshot fallback accepted codec-rejected values");
#else
    require(!result.mesh &&
                result.diagnostic.find("floating-point mode") != std::string::npos,
            "unsupported floating-point mode did not reject snapshot fallback");
#endif

    settings.enabled = true;
    settings.budget = 0;
    result = loadVehicleO3DSourceCached(source, settings);
    require(!result.cacheHit && result.diagnostic == "cache disabled",
            "zero budget did not disable cache");
    equivalent(expected, result.mesh, "zero budget");
}

#ifdef OPENBUS_SNAPSHOT_PROBE_SUPPORTED
std::vector<std::uint8_t> readSource(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    require(static_cast<bool>(input), "cannot open snapshot fixture");
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

void equivalentSnapshot(const std::vector<std::uint8_t>& bytes,
                        const std::shared_ptr<const ParsedObj>& actual) {
    std::string diagnostic;
    const auto expected = O3DLoader::parseBytesForVehicleCache(bytes, diagnostic);
    require(expected && actual, "snapshot parse failed");
    const auto first = encodeVehicleO3D(*expected, diagnostic);
    const auto second = encodeVehicleO3D(*actual, diagnostic);
    require(first && second && *first == *second, "parsed snapshot differs from its bytes");
}

void testSnapshotRequests(const std::filesystem::path& root) {
    VehicleO3DSnapshotRequests requests;
    const auto path = root / "snapshot.o3d";
    const auto otherPath = root / "snapshot-copy.o3d";
    const auto firstBytes = fixture(1.0F);
    const auto secondBytes = fixture(7.0F);
    writeSource(path, firstBytes);
    writeSource(otherPath, firstBytes);
    const auto firstTime = std::filesystem::last_write_time(path);
    auto mutableBytes = readSource(path);
    std::string diagnostic;
    auto first = requests.request(mutableBytes, diagnostic);
    require(first && first->work, "first snapshot was not admitted");
    mutableBytes[0] ^= 0xff; // The worker must not retain an alias to caller memory.
    auto duplicate = requests.request(readSource(otherPath), diagnostic);
    require(duplicate && !duplicate->work, "equal bytes at another path were not shared");

    writeSource(path, secondBytes);
    std::filesystem::last_write_time(path, firstTime);
    auto changed = requests.request(readSource(path), diagnostic);
    require(changed && changed->work, "same-path changed bytes reused an old future");
    std::thread changedWorker([work = std::move(*changed->work)]() mutable { work.run(); });
    changedWorker.join();
    std::thread firstWorker([work = std::move(*first->work)]() mutable { work.run(); });
    firstWorker.join();
    const auto& originalResult = first->future.get();
    const auto& duplicateResult = duplicate->future.get();
    const auto& changedResult = changed->future.get();
    require(originalResult.mesh == duplicateResult.mesh &&
                originalResult.mesh != changedResult.mesh,
            "snapshot futures returned incorrect shared results");
    equivalentSnapshot(firstBytes, originalResult.mesh);
    equivalentSnapshot(secondBytes, changedResult.mesh);

    auto retry = requests.request(firstBytes, diagnostic);
    require(retry && retry->work, "completed future was retained by snapshot requests");
    retry->work->run();
    equivalentSnapshot(firstBytes, retry->future.get().mesh);
}

void testSnapshotConcurrencyAndLimits() {
    VehicleO3DSnapshotRequests requests;
    const auto bytes = fixture(2.0F);
    constexpr std::size_t callers = 8;
    std::vector<std::optional<VehicleO3DSnapshotRequests::Request>> results(callers);
    std::vector<std::thread> threads;
    threads.reserve(callers);
    for (std::size_t index = 0; index < callers; ++index) {
        threads.emplace_back([&, index] {
            std::string diagnostic;
            results[index] = requests.request(bytes, diagnostic);
        });
    }
    for (auto& thread : threads) {
        thread.join();
    }
    std::size_t owners = 0;
    for (auto& result : results) {
        require(result.has_value(), "concurrent snapshot request was rejected");
        if (result->work) {
            ++owners;
            result->work->run();
        }
    }
    require(owners == 1, "concurrent identical snapshots had multiple workers");
    for (const auto& result : results) {
        equivalentSnapshot(bytes, result->future.get().mesh);
    }

    std::string diagnostic;
    std::vector<std::uint8_t> smallBytes(64, 0);
    std::vector<std::optional<VehicleO3DSnapshotRequests::Request>> held;
    for (std::size_t index = 0; index < VehicleO3DSnapshotRequests::maxInFlight; ++index) {
        smallBytes[0] = static_cast<std::uint8_t>(index);
        held.push_back(requests.request(smallBytes, diagnostic));
        require(held.back() && held.back()->work, "within-limit snapshot was rejected");
    }
    auto shared = requests.request(smallBytes, diagnostic);
    require(shared && !shared->work, "duplicate was rejected at the admission limit");
    smallBytes[0] = 100;
    require(!requests.request(smallBytes, diagnostic) && diagnostic == "snapshot admission limit",
            "in-flight admission limit was exceeded");
    held.front()->work.reset();
    auto afterRelease = requests.request(smallBytes, diagnostic);
    require(afterRelease && afterRelease->work, "abandoned reservation was not released");
    held.clear();
    afterRelease.reset();

    std::vector<std::uint8_t> large(VehicleO3DSnapshotRequests::maxSourceBytes, 0);
    auto firstLarge = requests.request(large, diagnostic);
    large[0] = 1;
    auto secondLarge = requests.request(large, diagnostic);
    require(firstLarge && firstLarge->work && secondLarge && secondLarge->work,
            "snapshot byte budget rejected its exact limit");
    auto duplicateLarge = requests.request(large, diagnostic);
    require(duplicateLarge && !duplicateLarge->work, "byte limit rejected a duplicate");
    large[0] = 2;
    require(!requests.request(large, diagnostic) && diagnostic == "snapshot admission limit",
            "snapshot byte budget was exceeded");
    firstLarge->work.reset();
    auto releasedLarge = requests.request(large, diagnostic);
    require(releasedLarge && releasedLarge->work, "snapshot byte budget was not released");
    large.push_back(0);
    require(!requests.request(large, diagnostic) && diagnostic == "source snapshot exceeds limit",
            "oversized source was admitted");
}

void testSnapshotLimitsAcrossCoordinators() {
    std::string diagnostic;
    std::vector<std::unique_ptr<VehicleO3DSnapshotRequests>> coordinators;
    std::vector<std::optional<VehicleO3DSnapshotRequests::Request>> held;
    for (std::size_t index = 0; index < VehicleO3DSnapshotRequests::maxInFlight; ++index) {
        coordinators.push_back(std::make_unique<VehicleO3DSnapshotRequests>());
        held.push_back(coordinators.back()->request(fixture(static_cast<float>(index)), diagnostic));
        require(held.back() && held.back()->work, "global snapshot limit rejected valid work");
    }
    VehicleO3DSnapshotRequests extra;
    auto shared = coordinators.front()->request(fixture(0.0F), diagnostic);
    require(shared && !shared->work, "global limit rejected an existing duplicate");
    require(!extra.request(fixture(8.0F), diagnostic) &&
                diagnostic == "process-wide snapshot admission limit",
            "multiple coordinators exceeded the process-wide in-flight limit");
    held.front()->work->run();
    auto afterRun = extra.request(fixture(8.0F), diagnostic);
    require(afterRun && afterRun->work, "finished work did not release process-wide admission");
    held.clear();
    afterRun.reset();

    VehicleO3DSnapshotRequests first;
    VehicleO3DSnapshotRequests second;
    VehicleO3DSnapshotRequests third;
    std::vector<std::uint8_t> large(VehicleO3DSnapshotRequests::maxSourceBytes, 0);
    auto firstLarge = first.request(large, diagnostic);
    auto secondLarge = second.request(large, diagnostic);
    require(firstLarge && firstLarge->work && secondLarge && secondLarge->work,
            "process-wide byte budget rejected its exact limit");
    require(!third.request(fixture(9.0F), diagnostic) &&
                diagnostic == "process-wide snapshot admission limit",
            "multiple coordinators exceeded the process-wide byte budget");
    firstLarge->work.reset();
    auto afterAbandon = third.request(fixture(9.0F), diagnostic);
    require(afterAbandon && afterAbandon->work,
            "abandoned work did not release process-wide byte reservation");
    secondLarge.reset();
    afterAbandon.reset();

    constexpr std::size_t callers = VehicleO3DSnapshotRequests::maxInFlight * 2;
    std::vector<std::unique_ptr<VehicleO3DSnapshotRequests>> concurrentCoordinators;
    std::vector<std::optional<VehicleO3DSnapshotRequests::Request>> results(callers);
    std::vector<std::string> diagnostics(callers);
    std::vector<std::thread> threads;
    for (std::size_t index = 0; index < callers; ++index) {
        concurrentCoordinators.push_back(std::make_unique<VehicleO3DSnapshotRequests>());
    }
    for (std::size_t index = 0; index < callers; ++index) {
        threads.emplace_back([&, index] {
            results[index] =
                concurrentCoordinators[index]->request(fixture(static_cast<float>(index)),
                                                        diagnostics[index]);
        });
    }
    for (auto& thread : threads) {
        thread.join();
    }
    std::size_t admitted = 0;
    for (std::size_t index = 0; index < callers; ++index) {
        if (results[index]) {
            require(results[index]->work.has_value(), "new coordinator unexpectedly shared work");
            ++admitted;
        } else {
            require(diagnostics[index] == "process-wide snapshot admission limit",
                    "concurrent global admission reported an unexpected failure");
        }
    }
    require(admitted == VehicleO3DSnapshotRequests::maxInFlight,
            "concurrent coordinators did not enforce the process-wide in-flight limit");
}

#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
void testSnapshotRunningWork() {
    VehicleO3DSnapshotRequests requests;
    const auto firstBytes = fixture(4.0F);
    const auto secondBytes = fixture(5.0F);
    std::string diagnostic;
    auto first = requests.request(firstBytes, diagnostic);
    require(first && first->work, "running snapshot fixture was not admitted");
    {
        std::lock_guard lock(snapshotProbeMutex);
        holdSnapshotWorkers = true;
        snapshotWorkersWaiting = 0;
    }
    struct ReleaseWorkers {
        ~ReleaseWorkers() {
            std::lock_guard lock(snapshotProbeMutex);
            holdSnapshotWorkers = false;
            snapshotProbeCondition.notify_all();
        }
    } releaseWorkers;
    std::jthread firstWorker([work = std::move(*first->work)]() mutable { work.run(); });
    {
        std::unique_lock lock(snapshotProbeMutex);
        require(snapshotProbeCondition.wait_for(lock, std::chrono::seconds(5), [] {
                    return snapshotWorkersWaiting == 1;
                }),
                "first snapshot worker did not start");
    }
    auto duplicate = requests.request(firstBytes, diagnostic);
    auto second = requests.request(secondBytes, diagnostic);
    require(duplicate && !duplicate->work && second && second->work,
            "running identical work must be shared and changed bytes must not");
    std::jthread secondWorker([work = std::move(*second->work)]() mutable { work.run(); });
    {
        std::unique_lock lock(snapshotProbeMutex);
        require(snapshotProbeCondition.wait_for(lock, std::chrono::seconds(5), [] {
                    return snapshotWorkersWaiting == 2;
                }),
                "independent snapshot workers did not overlap");
        holdSnapshotWorkers = false;
        snapshotProbeCondition.notify_all();
    }
    firstWorker.join();
    secondWorker.join();
    require(first->future.get().mesh == duplicate->future.get().mesh &&
                first->future.get().mesh != second->future.get().mesh,
            "overlapping snapshot work returned incorrect shared results");
    equivalentSnapshot(firstBytes, first->future.get().mesh);
    equivalentSnapshot(secondBytes, second->future.get().mesh);
}
#endif

void testSnapshotFailureAndLifetime() {
    std::string diagnostic;
    const auto bytes = fixture(3.0F);
    VehicleO3DSnapshotRequests requests;
    auto abandoned = requests.request(bytes, diagnostic);
    require(abandoned && abandoned->work, "abandoned fixture was not admitted");
    auto waiting = requests.request(bytes, diagnostic);
    require(waiting && !waiting->work, "abandoned fixture was not shared");
    abandoned->work.reset();
    require(waiting->future.wait_for(std::chrono::seconds(1)) == std::future_status::ready,
            "abandoned work did not become ready");
    bool broken = false;
    try {
        waiting->future.get();
    } catch (const std::future_error& error) {
        broken = error.code() == std::make_error_code(std::future_errc::broken_promise);
    }
    require(broken, "abandoned work did not wake its waiters");
    auto retry = requests.request(bytes, diagnostic);
    require(retry && retry->work, "abandoned work prevented retry");
    retry->work->run();
    equivalentSnapshot(bytes, retry->future.get().mesh);

    const std::vector<std::uint8_t> invalid{0};
    auto bad = requests.request(invalid, diagnostic);
    require(bad && bad->work, "invalid-source fixture was not admitted");
    bad->work->run();
    require(!bad->future.get().mesh && !bad->future.get().diagnostic.empty(),
            "invalid snapshot did not report failure");
    auto badRetry = requests.request(invalid, diagnostic);
    require(badRetry && badRetry->work, "failed parse was retained");
    badRetry->work.reset();

    const auto nonfinite = fixture(1.0F, std::numeric_limits<float>::quiet_NaN());
    auto invalidMesh = requests.request(nonfinite, diagnostic);
    require(invalidMesh && invalidMesh->work, "codec-invalid fixture was not admitted");
    invalidMesh->work->run();
    require(!invalidMesh->future.get().mesh && !invalidMesh->future.get().diagnostic.empty(),
            "uncached snapshot returned a codec-invalid mesh");

    std::optional<VehicleO3DSnapshotRequests::Request> survivor;
    {
        VehicleO3DSnapshotRequests temporary;
        survivor = temporary.request(bytes, diagnostic);
    }
    require(survivor && survivor->work, "coordinator destruction lost pending work");
    survivor->work->run();
    equivalentSnapshot(bytes, survivor->future.get().mesh);

    auto wrongMode = requests.request(bytes, diagnostic);
    require(wrongMode && wrongMode->work, "floating-point fixture was not admitted");
    const int previous = std::fegetround();
    require(previous != -1 && std::fesetround(FE_DOWNWARD) == 0, "cannot change rounding mode");
    const auto refused = requests.request(bytes, diagnostic);
    wrongMode->work->run();
    const bool restored = std::fesetround(previous) == 0;
    require(restored, "cannot restore rounding mode");
    require(!refused && !wrongMode->future.get().mesh &&
                wrongMode->future.get().diagnostic.find("floating-point") != std::string::npos,
            "unsupported floating-point mode was accepted");
}
#endif

#ifdef OPENBUS_VEHICLE_O3D_TEST_IDENTITY
void testBusy(const std::filesystem::path& root, const std::filesystem::path& source) {
    VehicleO3DSourceCacheSettings settings;
    settings.enabled = true;
    settings.directory = root / "busy";
    PersistentArtifactCache cache(settings.directory, settings.budget);
    std::string diagnostic;
    const std::vector<std::byte> key{std::byte{1}}, data{std::byte{2}};
    require(cache.write(key, data, diagnostic), "cannot initialize busy fixture");
    const auto lockPath = settings.directory / "cache.lock";
#ifdef _WIN32
    HANDLE handle = CreateFileW(lockPath.c_str(), GENERIC_READ | GENERIC_WRITE,
                                FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING,
                                FILE_ATTRIBUTE_NORMAL, nullptr);
    OVERLAPPED overlap{};
    require(handle != INVALID_HANDLE_VALUE &&
                LockFileEx(handle, LOCKFILE_EXCLUSIVE_LOCK | LOCKFILE_FAIL_IMMEDIATELY, 0, 1, 0,
                           &overlap),
            "cannot lock cache");
#else
    const int handle = open(lockPath.c_str(), O_RDWR);
    require(handle >= 0 && flock(handle, LOCK_EX | LOCK_NB) == 0, "cannot lock cache");
#endif
    const auto result = loadVehicleO3DSourceCached(source, settings);
    const auto snapshotBytes = fixture(3.0F);
    const auto snapshotResult = loadVehicleO3DSnapshotCached(snapshotBytes, settings);
#ifdef _WIN32
    UnlockFileEx(handle, 0, 1, 0, &overlap);
    CloseHandle(handle);
#else
    flock(handle, LOCK_UN);
    close(handle);
#endif
    require(!result.cacheHit && result.diagnostic.find("cache busy") != std::string::npos,
            "busy cache did not fall back");
    equivalent(O3DLoader::parse(source), result.mesh, "busy");
    require(!snapshotResult.cacheHit &&
                snapshotResult.diagnostic.find("cache busy") != std::string::npos,
            "busy cache did not fall back to the snapshot");
    equivalent(O3DLoader::parseBytes(snapshotBytes), snapshotResult.mesh, "busy snapshot");
}

void testCache(const std::filesystem::path& root, const std::filesystem::path& source) {
    VehicleO3DSourceCacheSettings settings;
    settings.enabled = true;
    settings.directory = root / "cache";
    settings.budget = 1024 * 1024;
    const auto first = fixture(1.0F);
    writeSource(source, first);
    const auto expected = O3DLoader::parse(source);
    auto cold = loadVehicleO3DSourceCached(source, settings);
    require(!cold.cacheHit && cold.diagnostic == "miss; stored", "cold parse was not stored");
    equivalent(expected, cold.mesh, "cold");
    auto warm = loadVehicleO3DSourceCached(source, settings);
    require(warm.cacheHit && warm.diagnostic == "hit", "warm parse was not reused");
    equivalent(expected, warm.mesh, "warm");

    const auto timestamp = std::filesystem::last_write_time(source);
    const auto changed = fixture(5.0F);
    require(changed.size() == first.size(), "fixture sizes differ");
    writeSource(source, changed);
    std::filesystem::last_write_time(source, timestamp);
    require(!detail::vehicleO3DSourceMatches(source, first) &&
                detail::vehicleO3DSourceMatches(source, changed),
            "byte-for-byte source recheck failed");
    auto updated = loadVehicleO3DSourceCached(source, settings);
    require(!updated.cacheHit && updated.diagnostic == "miss; stored",
            "same-size and same-mtime change reused stale entry");
    equivalent(O3DLoader::parse(source), updated.mesh, "changed");
    require(updated.mesh->positions[0].x != cold.mesh->positions[0].x,
            "changed source did not alter output");

    // Isolate the current key so corruption definitely affects the next read.
    settings.directory = root / "corrupt";
    require(loadVehicleO3DSourceCached(source, settings).diagnostic == "miss; stored",
            "corruption fixture was not stored");
    corrupt(entryPath(settings.directory));
    auto damaged = loadVehicleO3DSourceCached(source, settings);
    require(!damaged.cacheHit &&
                damaged.diagnostic.find("cache lookup failed") != std::string::npos,
            "corrupt cache did not fall back");
    equivalent(O3DLoader::parse(source), damaged.mesh, "corrupt");

    settings.directory = root / "invalid-payload";
    require(loadVehicleO3DSourceCached(source, settings).diagnostic == "miss; stored",
            "invalid payload fixture was not stored");
    const auto key = entryKey(entryPath(settings.directory));
    PersistentArtifactCache writer(settings.directory, settings.budget);
    std::string diagnostic;
    const std::vector<std::byte> invalidPayload{std::byte{1}};
    require(writer.write(key, invalidPayload, diagnostic), "cannot write valid-checksum payload");
    const auto invalid = loadVehicleO3DSourceCached(source, settings);
    require(!invalid.cacheHit &&
                invalid.diagnostic.find("cached O3D is invalid") != std::string::npos,
            "invalid payload with valid checksum did not fall back");
    equivalent(O3DLoader::parse(source), invalid.mesh, "invalid payload");

    settings.directory = root / "small-budget";
    settings.budget = 28;
    const auto tooSmall = loadVehicleO3DSourceCached(source, settings);
    require(!tooSmall.cacheHit &&
                tooSmall.diagnostic.find("cache publication failed") != std::string::npos,
            "insufficient cache budget did not fall back");
    equivalent(O3DLoader::parse(source), tooSmall.mesh, "small budget");
    settings.budget = 1024 * 1024;

    settings.directory = root / "not-a-directory";
    {
        std::ofstream blocker(settings.directory);
        blocker << "file";
    }
    auto unavailable = loadVehicleO3DSourceCached(source, settings);
    require(!unavailable.cacheHit &&
                unavailable.diagnostic.find("cache lookup failed") != std::string::npos,
            "unavailable cache did not fall back");
    equivalent(O3DLoader::parse(source), unavailable.mesh, "unavailable");

    settings.directory = root / "unsupported";
    writeSource(source, fixture(1.0F, std::numeric_limits<float>::quiet_NaN()));
    auto unsupported = loadVehicleO3DSourceCached(source, settings);
    require(!unsupported.cacheHit &&
                unsupported.diagnostic.find("unsupported by cache codec") != std::string::npos &&
                unsupported.mesh && std::isnan(unsupported.mesh->bones[0].weights[0].weight),
            "unsupported mesh did not fall back");

    auto repeatedSection = fixture(1.0F);
    repeatedSection.insert(repeatedSection.end(), {0x54, 0, 0});
    writeSource(source, repeatedSection);
    settings.directory = root / "repeated-section";
    reentrySource = root / "reentry-source.o3d";
    writeSource(reentrySource, fixture(2.0F));
    require(loadVehicleO3DSourceCached(reentrySource, settings).diagnostic == "miss; stored",
            "could not prepare reentrant warm cache fixture");
    reentrySettings = settings;
    reentryResult.reset();
    reenterBeforeFallback = true;
    const auto repeated = loadVehicleO3DSourceCached(source, settings);
    require(!repeated.cacheHit &&
                repeated.diagnostic.find("repeated O3D section") != std::string::npos,
            "repeated section did not bypass cache parsing");
    require(!reenterBeforeFallback && reentryResult && reentryResult->cacheHit,
            "cache admission remained held during source fallback");
    equivalent(O3DLoader::parse(source), repeated.mesh, "repeated section fallback");

    auto boneFixture = fixture(1.0F);
    boneFixture.resize(6 + 3 * 32 + 3 + 8);
    const auto withBones = [&](std::uint16_t count) {
        auto bytes = boneFixture;
        bytes.push_back(0x54);
        integer(bytes, count, 2);
        for (std::uint16_t i = 0; i < count; ++i) {
            bytes.insert(bytes.end(), {0, 0, 0});
        }
        return bytes;
    };
    std::string parseDiagnostic;
    const auto atLimit = O3DLoader::parseBytesForVehicleCache(withBones(4096), parseDiagnostic);
    require(atLimit && atLimit->bones.size() == 4096 && parseDiagnostic.empty(),
            "bone count at the cache parsing limit was rejected");
    writeSource(source, withBones(4097));
    settings.directory = root / "bone-limit";
    const auto tooManyBones = loadVehicleO3DSourceCached(source, settings);
    require(!tooManyBones.cacheHit &&
                tooManyBones.diagnostic.find("bone count exceeds") != std::string::npos &&
                tooManyBones.mesh && tooManyBones.mesh->bones.size() == 4097,
            "excessive bone count did not use the unmodified source loader");

    const auto longMesh = [&](std::uint32_t vertices, std::uint32_t triangles) {
        std::vector<std::uint8_t> bytes = {0x84, 0x19, 4, 1, 0xff, 0xff, 0xff, 0xff, 0x17};
        integer(bytes, vertices, 4);
        bytes.insert(bytes.end(), static_cast<std::size_t>(vertices) * 32, 0);
        bytes.push_back(0x49);
        integer(bytes, triangles, 4);
        bytes.insert(bytes.end(), static_cast<std::size_t>(triangles) * 14, 0);
        return bytes;
    };
    auto vertexLimit = O3DLoader::parseBytesForVehicleCache(longMesh(100000, 1), parseDiagnostic);
    require(vertexLimit && vertexLimit->positions.size() == 100000 && parseDiagnostic.empty(),
            "vertex count at the cache parsing limit was rejected");
    vertexLimit.reset();
    require(!O3DLoader::parseBytesForVehicleCache(longMesh(100001, 1), parseDiagnostic) &&
                parseDiagnostic.find("vertex count exceeds") != std::string::npos,
            "excessive vertex count was not rejected");
    auto triangleLimit = O3DLoader::parseBytesForVehicleCache(longMesh(3, 100000), parseDiagnostic);
    require(triangleLimit && triangleLimit->triangles.size() == 100000 && parseDiagnostic.empty(),
            "triangle count at the cache parsing limit was rejected");
    triangleLimit.reset();
    require(!O3DLoader::parseBytesForVehicleCache(longMesh(3, 100001), parseDiagnostic) &&
                parseDiagnostic.find("triangle count exceeds") != std::string::npos,
            "excessive triangle count was not rejected");

    const auto withMaterials = [&](std::uint16_t count) {
        auto bytes = boneFixture;
        bytes.push_back(0x26);
        integer(bytes, count, 2);
        bytes.insert(bytes.end(), static_cast<std::size_t>(count) * 45, 0);
        return bytes;
    };
    auto materialLimit = O3DLoader::parseBytesForVehicleCache(withMaterials(1024), parseDiagnostic);
    require(materialLimit && materialLimit->materials.size() == 1024 && parseDiagnostic.empty(),
            "material count at the cache parsing limit was rejected");
    materialLimit.reset();
    require(!O3DLoader::parseBytesForVehicleCache(withMaterials(1025), parseDiagnostic) &&
                parseDiagnostic.find("material count exceeds") != std::string::npos,
            "excessive material count was not rejected");

    const auto withWeights = [&](std::uint16_t lastCount) {
        auto bytes = boneFixture;
        bytes.push_back(0x54);
        integer(bytes, 4, 2);
        for (int i = 0; i < 4; ++i) {
            const auto count = i == 3 ? lastCount : std::uint16_t{62500};
            bytes.push_back(0);
            integer(bytes, count, 2);
            bytes.insert(bytes.end(), static_cast<std::size_t>(count) * 6, 0);
        }
        return bytes;
    };
    auto weightLimit = O3DLoader::parseBytesForVehicleCache(withWeights(62500), parseDiagnostic);
    require(weightLimit && weightLimit->bones.size() == 4 &&
                weightLimit->bones.back().weights.size() == 62500 && parseDiagnostic.empty(),
            "aggregate weights at the cache parsing limit were rejected");
    weightLimit.reset();
    require(!O3DLoader::parseBytesForVehicleCache(withWeights(62501), parseDiagnostic) &&
                parseDiagnostic.find("bone weights exceed") != std::string::npos,
            "excessive aggregate bone weights were not rejected");

    std::vector<std::uint8_t> maxBytes(O3DLoader::vehicleCacheMaxSourceBytes, 0);
    maxBytes[0] = 0x84;
    maxBytes[1] = 0x19;
    maxBytes[2] = 3;
    require(!O3DLoader::parseBytesForVehicleCache(maxBytes, parseDiagnostic) &&
                parseDiagnostic.empty(),
            "source at the byte limit was rejected before normal format validation");
    maxBytes.push_back(0);
    require(!O3DLoader::parseBytesForVehicleCache(std::move(maxBytes), parseDiagnostic) &&
                parseDiagnostic.find("source exceeds cache parsing byte limit") !=
                    std::string::npos,
            "source beyond the byte limit was not rejected");

    writeSource(source, changed);
    settings.directory = root / "rounding";
    const int previous = std::fegetround();
    require(previous != -1 && std::fesetround(FE_DOWNWARD) == 0, "cannot set rounding mode");
    const auto roundingExpected = O3DLoader::parse(source);
    auto rounding = loadVehicleO3DSourceCached(source, settings);
    require(std::fesetround(previous) == 0, "cannot restore rounding mode");
    require(!rounding.cacheHit &&
                rounding.diagnostic.find("floating-point mode") != std::string::npos,
            "unsupported floating-point mode did not fall back");
    equivalent(roundingExpected, rounding.mesh, "rounding");
    testBusy(root, source);
}

void testSharedBudget(const std::filesystem::path& root, const std::filesystem::path& source) {
    VehicleO3DSourceCacheSettings settings;
    settings.enabled = true;
    settings.directory = root / "shared-budget";
    const std::vector<std::byte> key{std::byte{0x42}};
    const std::vector<std::byte> payload(65536, std::byte{0x43});
    settings.budget = 28 + key.size() + payload.size() + 1;
    PersistentArtifactCache other(settings.directory, settings.budget);
    std::string diagnostic;
    require(other.write(key, payload, diagnostic), "cannot write shared-budget fixture");
    const auto result = loadVehicleO3DSourceCached(source, settings);
    require(result.diagnostic == "miss; stored", "cannot store within shared budget");
    require(!other.read(key, diagnostic) && diagnostic == "miss",
            "other cache entry was not evicted within the shared budget");
}

void testPersistentSnapshot(const std::filesystem::path& root,
                            const std::filesystem::path& source) {
    VehicleO3DSourceCacheSettings settings;
    settings.enabled = true;
    settings.directory = root / "persistent-snapshot";
    const auto original = fixture(1.0F);
    const auto changed = fixture(7.0F);
    writeSource(source, original);
    const auto expected = O3DLoader::parseBytes(original);
    const auto cold = loadVehicleO3DSnapshotCached(original, settings);
    require(!cold.cacheHit && cold.diagnostic == "miss; stored",
            "snapshot cold load did not publish");
    equivalent(expected, cold.mesh, "snapshot cold");
    const auto pathHit = loadVehicleO3DSourceCached(source, settings);
    require(pathHit.cacheHit, "path load did not share the snapshot cache entry");
    equivalent(expected, pathHit.mesh, "snapshot path hit");
    writeSource(source, changed);
    const auto warm = loadVehicleO3DSnapshotCached(original, settings);
    require(warm.cacheHit, "source mutation invalidated an owned snapshot");
    equivalent(expected, warm.mesh, "snapshot warm after source mutation");
    const auto updated = loadVehicleO3DSnapshotCached(changed, settings);
    require(!updated.cacheHit && updated.diagnostic == "miss; stored",
            "different snapshot reused stale cache entry");
    equivalent(O3DLoader::parseBytes(changed), updated.mesh, "changed snapshot");

    settings.directory = root / "corrupt-snapshot";
    require(loadVehicleO3DSnapshotCached(original, settings).diagnostic == "miss; stored",
            "snapshot corruption fixture was not stored");
    corrupt(entryPath(settings.directory));
    const auto damaged = loadVehicleO3DSnapshotCached(original, settings);
    require(!damaged.cacheHit && damaged.diagnostic.find("cache lookup failed") != std::string::npos,
            "corrupt snapshot cache did not fall back");
    equivalent(expected, damaged.mesh, "corrupt snapshot fallback");

    settings.directory = root / "oversized-snapshot";
    const std::vector<std::uint8_t> oversized(O3DLoader::vehicleCacheMaxSourceBytes + 1);
    const auto rejected = loadVehicleO3DSnapshotCached(oversized, settings);
    require(!rejected.mesh && !rejected.cacheHit &&
                rejected.diagnostic.find("exceeds") != std::string::npos &&
                !std::filesystem::exists(settings.directory),
            "oversized snapshot was not rejected before cache access");
}

#ifdef OPENBUS_SNAPSHOT_PROBE_SUPPORTED
void testCoordinatedPersistentSnapshot(const std::filesystem::path& root) {
    VehicleO3DSourceCacheSettings settings;
    settings.enabled = true;
    settings.directory = root / "coordinated-snapshot-cache";
    VehicleO3DSnapshotRequests requests(settings);
    const auto bytes = fixture(1.0F);
    std::string diagnostic;
    auto cold = requests.request(bytes, diagnostic);
    auto duplicate = requests.request(bytes, diagnostic);
    require(cold && cold->work && duplicate && !duplicate->work,
            "persistent snapshot requests were not deduplicated");
    cold->work->run();
    const auto& coldResult = cold->future.get();
    require(coldResult.mesh && !coldResult.cacheHit &&
                coldResult.diagnostic == "miss; stored" &&
                duplicate->future.get().mesh == coldResult.mesh,
            "deduplicated snapshot did not share its cold cached result");
    equivalentSnapshot(bytes, coldResult.mesh);
    auto warm = requests.request(bytes, diagnostic);
    require(warm && warm->work, "completed snapshot request was retained in flight");
    warm->work->run();
    const auto& warmResult = warm->future.get();
    require(warmResult.mesh && warmResult.cacheHit && warmResult.diagnostic == "hit",
            "new snapshot request did not use the persistent cache");
    equivalentSnapshot(bytes, warmResult.mesh);

    auto unsupported = bytes;
    unsupported.insert(unsupported.end(), {0x54, 0, 0});
    auto rejected = requests.request(unsupported, diagnostic);
    require(rejected && rejected->work, "unsupported snapshot was not admitted for parsing");
    rejected->work->run();
    require(!rejected->future.get().mesh &&
                rejected->future.get().diagnostic.find("repeated O3D section") != std::string::npos,
            "persistent snapshot coordinator bypassed its parser limits");
}
#endif

#if defined(_WIN32) && defined(_MSC_VER) && (defined(__x86_64__) || defined(_M_X64))
void testUnmaskedFloatingPointException(const std::filesystem::path& root,
                                        const std::filesystem::path& source) {
    VehicleO3DSourceCacheSettings settings;
    settings.enabled = true;
    settings.directory = root / "unmasked-exception";
    writeSource(source, fixture(1.0F));
    const auto expected = O3DLoader::parse(source);
    const auto loadUnmasked = [&] {
        const unsigned original = _mm_getcsr();
        std::feclearexcept(FE_ALL_EXCEPT);
        _mm_setcsr(_mm_getcsr() & ~_MM_MASK_DIV_ZERO);
        VehicleO3DSourceCacheResult result;
        VehicleO3DSourceCacheResult snapshotResult;
        try {
            result = loadVehicleO3DSourceCached(source, settings);
            snapshotResult = loadVehicleO3DSnapshotCached(fixture(1.0F), settings);
        } catch (...) {
            _mm_setcsr(original);
            throw;
        }
        _mm_setcsr(original);
        require(!snapshotResult.mesh && !snapshotResult.cacheHit &&
                    snapshotResult.diagnostic.find("floating-point mode") != std::string::npos,
                "unmasked floating-point mode parsed a snapshot fallback");
        return result;
    };
    auto result = loadUnmasked();
    require(!result.cacheHit && result.diagnostic.find("floating-point mode") != std::string::npos &&
                !std::filesystem::exists(settings.directory),
            "unmasked floating-point exception did not bypass the cache");
    equivalent(expected, result.mesh, "unmasked floating-point exception");
    require(loadVehicleO3DSourceCached(source, settings).diagnostic == "miss; stored",
            "could not prepare cached unmasked-exception fixture");
    result = loadUnmasked();
    require(!result.cacheHit && result.diagnostic.find("floating-point mode") != std::string::npos,
            "unmasked floating-point exception reused a cached parse");
    equivalent(expected, result.mesh, "unmasked floating-point exception on warm cache");
}
#endif

void testSourceChangesDuringLoad(const std::filesystem::path& root,
                                 const std::filesystem::path& source) {
    VehicleO3DSourceCacheSettings settings;
    settings.enabled = true;
    const auto first = fixture(1.0F);
    replacement = fixture(7.0F);
    changePath = source;

    settings.directory = root / "changed-before-hit";
    writeSource(source, first);
    require(loadVehicleO3DSourceCached(source, settings).diagnostic == "miss; stored",
            "cannot prepare hit race fixture");
    changeAt = "before-hit-recheck";
    auto result = loadVehicleO3DSourceCached(source, settings);
    require(changeAt.empty() && !result.cacheHit &&
                result.diagnostic == "source changed during cache lookup",
            "changed source was accepted on a cache hit");
    equivalent(O3DLoader::parse(source), result.mesh, "changed during hit");

    settings.directory = root / "changed-before-publish";
    writeSource(source, first);
    changeAt = "before-publication-recheck";
    result = loadVehicleO3DSourceCached(source, settings);
    require(changeAt.empty() && !result.cacheHit &&
                result.diagnostic == "source changed during cache preparation",
            "changed source was published");
    equivalent(O3DLoader::parse(source), result.mesh, "changed before publish");
    for (const auto& entry : std::filesystem::directory_iterator(settings.directory)) {
        require(entry.path().extension() != ".vrc", "stale entry was published");
    }

    settings.directory = root / "changed-after-publish";
    writeSource(source, first);
    changeAt = "after-publication";
    result = loadVehicleO3DSourceCached(source, settings);
    require(changeAt.empty() && !result.cacheHit &&
                result.diagnostic == "source changed during cache publication",
            "source change after publication was accepted");
    equivalent(O3DLoader::parse(source), result.mesh, "changed after publish");
    result = loadVehicleO3DSourceCached(source, settings);
    require(!result.cacheHit && result.diagnostic == "miss; stored",
            "old published snapshot matched changed source");
    equivalent(O3DLoader::parse(source), result.mesh, "after changed publication");

    settings.directory = root / "changed-before-open";
    writeSource(source, first);
    changeAt = "before-source-open";
    replaceSourceWithDirectory = true;
    restoreSourceBeforeFallback = true;
    result = loadVehicleO3DSourceCached(source, settings);
    require(changeAt.empty() && !replaceSourceWithDirectory && !restoreSourceBeforeFallback &&
                !result.cacheHit && result.mesh &&
                result.diagnostic.find("not a regular file") != std::string::npos,
            "non-regular replacement was accepted as an O3D source snapshot");
    equivalent(O3DLoader::parse(source), result.mesh, "restored source fallback");

#ifndef _WIN32
    require(std::filesystem::remove(source), "could not remove restored source fixture");
    require(::mkfifo(source.c_str(), 0600) == 0, "could not create source FIFO fixture");
    require(!detail::vehicleO3DSourceMatches(source, first),
            "source recheck accepted a replacement FIFO");
    require(std::filesystem::remove(source), "could not remove source FIFO fixture");
#endif
}
#endif
} // namespace

#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
void vehicleO3DSnapshotProbePoint() {
    std::unique_lock lock(snapshotProbeMutex);
    if (!holdSnapshotWorkers) {
        return;
    }
    ++snapshotWorkersWaiting;
    snapshotProbeCondition.notify_all();
    snapshotProbeCondition.wait_for(lock, std::chrono::seconds(5), [] {
        return !holdSnapshotWorkers;
    });
    --snapshotWorkersWaiting;
}

void vehicleO3DSourceCacheProbePoint(const char* stage) {
    if (restoreSourceBeforeFallback && std::string_view(stage) == "before-fallback-parse") {
        restoreSourceBeforeFallback = false;
        require(std::filesystem::remove(changePath), "could not remove replacement directory");
        writeSource(changePath, replacement);
    }
    if (reenterBeforeFallback && std::string_view(stage) == "before-fallback-parse") {
        reenterBeforeFallback = false;
        reentryResult = loadVehicleO3DSourceCached(reentrySource, reentrySettings);
    }
    if (changeAt == stage) {
        changeAt.clear();
        if (replaceSourceWithDirectory) {
            replaceSourceWithDirectory = false;
            require(std::filesystem::remove(changePath) &&
                        std::filesystem::create_directory(changePath),
                    "could not replace source with a directory");
        } else {
            writeSource(changePath, replacement);
        }
    }
}
#endif

#ifdef _WIN32
int wmain(int argc, wchar_t** argv) {
#else
int main(int argc, char** argv) {
#endif
    const auto root = openbus::probe::makeProbeDirectory("openbus-vehicle-o3d-cache", false);
    int result = 0;
    try {
#ifdef OPENBUS_VEHICLE_O3D_TEST_IDENTITY
        if (argc > 1) {
            VehicleO3DSourceCacheSettings settings;
            settings.enabled = true;
            settings.budget = 128U * 1024 * 1024;
            for (int i = 1; i < argc; ++i) {
                const std::filesystem::path source = argv[i];
                settings.directory = root / ("real-source-cache-" + std::to_string(i));
                const auto expected = O3DLoader::parse(source);
                require(expected != nullptr, "real source could not be parsed");
                const auto cold = loadVehicleO3DSourceCached(source, settings);
                require(cold.mesh != nullptr && !cold.cacheHit,
                        "real source cold load failed");
                std::cout << openbus::pathToUtf8(source) << ": " << cold.diagnostic << '\n';
                if (cold.diagnostic == "miss; stored") {
                    equivalent(expected, cold.mesh, "real source cold");
                    const auto warm = loadVehicleO3DSourceCached(source, settings);
                    require(warm.cacheHit, "real source did not produce a warm cache hit");
                    equivalent(expected, warm.mesh, "real source warm");
                }
                openbus::probe::removeProbeDirectory(settings.directory);
                std::error_code error;
                if (std::filesystem::exists(settings.directory, error) || error) {
                    throw std::runtime_error("real-source cache directory could not be removed");
                }
            }
            openbus::probe::removeProbeDirectory(root);
            return 0;
        }
#else
        if (argc > 1) {
            throw std::runtime_error("real-source mode requires the probe-only test identity");
        }
#endif
        const auto source = root / "fixture.o3d";
        writeSource(source, fixture(1.0F));
        testFallbacks(root, source);
#ifdef OPENBUS_SNAPSHOT_PROBE_SUPPORTED
        testSnapshotRequests(root);
        testSnapshotConcurrencyAndLimits();
        testSnapshotLimitsAcrossCoordinators();
#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
        testSnapshotRunningWork();
#endif
        testSnapshotFailureAndLifetime();
#else
        VehicleO3DSnapshotRequests unsupportedSnapshots;
        std::string snapshotDiagnostic;
        require(!unsupportedSnapshots.request(fixture(1.0F), snapshotDiagnostic) &&
                    !snapshotDiagnostic.empty(),
                "unsupported snapshot platform was accepted");
#endif
#ifdef OPENBUS_VEHICLE_O3D_TEST_IDENTITY
#ifdef OPENBUS_SNAPSHOT_PROBE_SUPPORTED
        if (openbus::RegularFileReader(source).valid()) {
            testCache(root, source);
            testSharedBudget(root, source);
            testPersistentSnapshot(root, source);
#if defined(_WIN32) && defined(_MSC_VER) && (defined(__x86_64__) || defined(_M_X64))
            testUnmaskedFloatingPointException(root, source);
#endif
            testSourceChangesDuringLoad(root, source);
        } else {
            VehicleO3DSourceCacheSettings settings;
            settings.enabled = true;
            settings.directory = root / "unsupported-reader";
            const auto loaded = loadVehicleO3DSourceCached(source, settings);
            require(!loaded.cacheHit && loaded.mesh &&
                        loaded.diagnostic.find("not a regular file") != std::string::npos,
                    "unavailable regular-file reader did not fall back");
        }
        testCoordinatedPersistentSnapshot(root);
#else
        VehicleO3DSourceCacheSettings settings;
        settings.enabled = true;
        settings.directory = root / "unsupported-build";
        const auto loaded = loadVehicleO3DSourceCached(source, settings);
        require(!loaded.cacheHit && loaded.mesh && !loaded.diagnostic.empty() &&
                    !std::filesystem::exists(settings.directory),
                "unsupported build did not fall back");
#endif
#else
        VehicleO3DSourceCacheSettings settings;
        settings.enabled = true;
        settings.directory = root / "no-identity";
        const auto loaded = loadVehicleO3DSourceCached(source, settings);
        require(!loaded.cacheHit &&
                    loaded.diagnostic.find("identity is unavailable") != std::string::npos &&
                    !std::filesystem::exists(settings.directory),
                "missing build identity did not disable cache");
        equivalent(O3DLoader::parse(source), loaded.mesh, "missing identity");
        const auto snapshot = loadVehicleO3DSnapshotCached(fixture(1.0F), settings);
        require(!snapshot.cacheHit &&
                    snapshot.diagnostic.find("identity is unavailable") != std::string::npos &&
                    !std::filesystem::exists(settings.directory),
                "missing build identity did not disable snapshot caching");
#ifdef OPENBUS_SNAPSHOT_PROBE_SUPPORTED
        equivalent(O3DLoader::parseBytes(fixture(1.0F)), snapshot.mesh, "snapshot missing identity");
#else
        require(!snapshot.mesh, "unsupported floating-point mode accepted snapshot fallback");
#endif
#endif
    } catch (const std::exception& error) {
        std::cerr << "Vehicle O3D source cache probe failed: " << error.what() << '\n';
        result = 1;
    }
    openbus::probe::removeProbeDirectory(root);
    return result;
}
