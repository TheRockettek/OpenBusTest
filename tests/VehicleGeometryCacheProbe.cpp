#include "ProbeTempDirectory.h"
#include "assets/ObjLoader.h"
#include "assets/VehicleGeometryCache.h"
#include "assets/VehicleMeshGeometry.h"
#include "assets/VehicleO3DCodec.h"
#include "core/PersistentArtifactCache.h"

#include <algorithm>
#include <bit>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <latch>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace {

using namespace openbus::rendering;
using openbus::core::PersistentArtifactCache;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::filesystem::path entryPath(const std::filesystem::path& directory) {
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        if (entry.path().extension() == ".vrc") {
            return entry.path();
        }
    }
    throw std::runtime_error("entry not found");
}

void corruptByte(const std::filesystem::path& path, std::streamoff offset) {
    std::fstream file(path, std::ios::in | std::ios::out | std::ios::binary);
    require(static_cast<bool>(file), "cannot open entry to corrupt");
    file.seekg(offset);
    char value = 0;
    file.read(&value, 1);
    require(static_cast<bool>(file), "cannot read byte to corrupt");
    value ^= 1;
    file.seekp(offset);
    file.write(&value, 1);
    require(static_cast<bool>(file), "cannot corrupt entry");
}

std::uint64_t ownedBytes(const std::filesystem::path& directory) {
    std::uint64_t total = 0;
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        const auto name = entry.path().filename().string();
        if (name.starts_with("entry-") &&
            (name.ends_with(".vrc") || name.ends_with(".tmp"))) {
            total += entry.file_size();
        }
    }
    return total;
}

void testAtomicReplacement(const std::filesystem::path& root, const std::vector<std::byte>& key,
                           const std::vector<std::byte>& original) {
    const auto size = static_cast<std::uint64_t>(28 + key.size() + original.size());
    auto replacement = original;
    replacement.back() ^= std::byte{1};
    std::string diagnostic;
    PersistentArtifactCache oneEntry(root, size);
    require(oneEntry.write(key, original, diagnostic), "initial replacement entry failed");
    {
        std::ofstream interrupted(root / "entry-replacement-interrupted.tmp", std::ios::binary);
        interrupted << "partial";
    }

    PersistentArtifactCache almostTwo(root, 2 * size - 1);
    require(!almostTwo.write(key, replacement, diagnostic),
            "replacement without room for temporary succeeded");
    require(diagnostic == "insufficient budget for atomic replacement",
            "replacement failure was not a budget rejection");
    auto result = almostTwo.read(key, diagnostic);
    require(result && *result == original, "budget rejection lost the original entry");
    require(ownedBytes(root) == size, "budget rejection left a temporary or lost the entry");

    PersistentArtifactCache twoEntries(root, 2 * size);
    require(twoEntries.write(key, replacement, diagnostic), "atomic replacement failed");
    result = twoEntries.read(key, diagnostic);
    require(result && *result == replacement, "atomic replacement did not publish new payload");
    require(ownedBytes(root) == size, "replacement left a temporary behind");

    const auto crowdedRoot = root / "crowded";
    auto otherKey = key;
    otherKey.push_back(std::byte{1});
    PersistentArtifactCache crowded(crowdedRoot, 2 * size + 1);
    require(crowded.write(key, original, diagnostic), "crowded original write failed");
    require(crowded.write(otherKey, original, diagnostic), "crowded other write failed");
    PersistentArtifactCache crowdedReduced(crowdedRoot, size + 1);
    require(!crowdedReduced.write(key, replacement, diagnostic),
            "crowded replacement without temporary space succeeded");
    result = crowdedReduced.read(key, diagnostic);
    require(result && *result == original, "budget enforcement evicted protected entry");
    require(ownedBytes(crowdedRoot) == size, "budget enforcement retained unrelated entries");

#ifdef _WIN32
    // Sharing without DELETE permits the scan/read but makes replacement fail.
    const auto path = entryPath(root);
    HANDLE blocker = CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                 nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    require(blocker != INVALID_HANDLE_VALUE, "cannot lock destination against replacement");
    const bool written = twoEntries.write(key, original, diagnostic);
    CloseHandle(blocker);
    require(!written && diagnostic != "cache busy" &&
                diagnostic != "insufficient budget for atomic replacement",
            "blocked replacement unexpectedly succeeded");
    result = twoEntries.read(key, diagnostic);
    require(result && *result == replacement, "failed replacement lost the original entry");
    require(ownedBytes(root) == size, "failed replacement left a temporary behind");
#endif

    // A reduced budget smaller than the existing entry cannot retain it while
    // enforcing the budget; this is eviction, not an attempted replacement.
    PersistentArtifactCache reduced(root, size - 1);
    require(!reduced.write(key, original, diagnostic), "oversized replacement succeeded");
    require(ownedBytes(root) <= size - 1, "reduced budget was not enforced");
}

void testSharedReadLock(const std::filesystem::path& root, const std::vector<std::byte>& key,
                        const std::vector<std::byte>& payload) {
    PersistentArtifactCache cache(root, 1024 * 1024);
    std::string diagnostic;
    require(cache.write(key, payload, diagnostic), "shared-read fixture write failed");
    const auto lockPath = root / "cache.lock";
    {
#ifdef _WIN32
        struct SharedLock {
            HANDLE handle = INVALID_HANDLE_VALUE;
            OVERLAPPED overlap{};
            ~SharedLock() {
                if (handle != INVALID_HANDLE_VALUE) {
                    UnlockFileEx(handle, 0, 1, 0, &overlap);
                    CloseHandle(handle);
                }
            }
        } lock;
        lock.handle = CreateFileW(lockPath.c_str(), GENERIC_READ | GENERIC_WRITE,
                                  FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING,
                                  FILE_ATTRIBUTE_NORMAL, nullptr);
        require(lock.handle != INVALID_HANDLE_VALUE &&
                    LockFileEx(lock.handle, LOCKFILE_FAIL_IMMEDIATELY, 0, 1, 0, &lock.overlap),
                "cannot acquire shared OS cache lock");
#else
        struct SharedLock {
            int handle = -1;
            ~SharedLock() {
                if (handle >= 0) {
                    flock(handle, LOCK_UN);
                    close(handle);
                }
            }
        } lock;
        lock.handle = open(lockPath.c_str(), O_RDWR);
        require(lock.handle >= 0 && flock(lock.handle, LOCK_SH | LOCK_NB) == 0,
                "cannot acquire shared OS cache lock");
#endif
        const auto result = cache.read(key, diagnostic);
        require(result && *result == payload, "an independent shared lock blocked a cache read");
        require(!cache.write(key, payload, diagnostic) && diagnostic == "cache busy",
                "a writer bypassed an independent shared lock");
        PersistentArtifactCache reduced(root, 1);
        require(!reduced.read(key, diagnostic) && diagnostic == "cache busy",
                "a reader bypassed exclusive maintenance for a reduced budget");
    }
    PersistentArtifactCache reduced(root, 1);
    require(!reduced.read(key, diagnostic) && ownedBytes(root) == 0,
            "reduced budget was not enforced after the shared lock was released");
}

void testConcurrentReaders(const std::filesystem::path& root,
                           const std::vector<std::byte>& key) {
    PersistentArtifactCache cache(root, 2 * 1024 * 1024);
    const std::vector<std::byte> payload(512 * 1024, std::byte{0x42});
    std::string diagnostic;
    require(cache.write(key, payload, diagnostic), "concurrent-reader fixture write failed");
    constexpr int readerCount = 8;
    std::latch start(readerCount);
    std::atomic<bool> failed{false};
    std::vector<std::thread> readers;
    for (int id = 0; id < readerCount; ++id) {
        readers.emplace_back([&] {
            start.count_down();
            start.wait();
            for (int attempt = 0; attempt < 8; ++attempt) {
                std::string message;
                const auto result = cache.read(key, message);
                if (!result || *result != payload) {
                    failed = true;
                }
            }
        });
    }
    for (auto& reader : readers) {
        reader.join();
    }
    require(!failed, "independent cache readers blocked each other or received invalid data");
}

void testBatchedEviction(const std::filesystem::path& root) {
    const auto now = std::filesystem::file_time_type::clock::now();
    const auto populate = [&](const std::filesystem::path& directory) {
        std::filesystem::create_directories(directory);
        for (int index = 0; index < 300; ++index) {
            const auto path = directory / ("entry-batch-" + std::to_string(index) + ".vrc");
            {
                std::ofstream file(path, std::ios::binary);
                file.put('x');
                require(static_cast<bool>(file), "cannot create batched eviction fixture");
            }
            std::filesystem::last_write_time(path, now - std::chrono::seconds(300 - index));
        }
    };
    populate(root);
    PersistentArtifactCache cache(root, 44);
    const std::vector<std::byte> key{std::byte{1}};
    std::string diagnostic;
    require(!cache.read(key, diagnostic) &&
                diagnostic == "cache maintenance incomplete; retry later",
            "oversized maintenance did not yield for a later retry");
    require(!cache.read(key, diagnostic) && diagnostic == "miss",
            "batched eviction did not complete maintenance");
    for (int index = 0; index < 300; ++index) {
        const auto path = root / ("entry-batch-" + std::to_string(index) + ".vrc");
        require(std::filesystem::exists(path) == (index >= 256),
                "batched eviction did not retain the newest entries");
    }

    const auto publishRoot = root / "publication";
    populate(publishRoot);
    PersistentArtifactCache publishingCache(publishRoot, 300);
    const std::vector<std::byte> payload(251, std::byte{2});
    for (int attempt = 0; attempt < 2; ++attempt) {
        require(!publishingCache.write(key, payload, diagnostic) &&
                    diagnostic == "cache maintenance incomplete; retry later",
                "oversized publication did not yield for maintenance");
    }
    require(publishingCache.write(key, payload, diagnostic),
            "publication did not succeed after incremental eviction");
    const auto result = publishingCache.read(key, diagnostic);
    require(result && *result == payload, "incremental publication was not retained");

    const auto emptyRoot = root / "empty";
    std::filesystem::create_directories(emptyRoot);
    for (int index = 0; index < 330; ++index) {
        const auto path = emptyRoot / ("entry-empty-" + std::to_string(index) + ".vrc");
        {
            std::ofstream file(path, std::ios::binary);
            if (index >= 200) {
                file << std::string(20, 'x');
            }
            require(static_cast<bool>(file), "cannot create zero-byte eviction fixture");
        }
        std::filesystem::last_write_time(path, now - std::chrono::seconds(330 - index));
    }
    PersistentArtifactCache emptyCache(emptyRoot, 40);
    require(!emptyCache.read(key, diagnostic) && diagnostic == "miss",
            "zero-byte entries delayed budget-reducing eviction");
}

void testO3DCodec() {
    ParsedObj mesh;
    mesh.positions = {{1.0, 2.0, 3.0}, {-4.0, 5.0, 6.0}};
    mesh.normals = {{0.0, 0.0, 1.0}};
    mesh.texCoords = {{0.25, 0.75}};
    mesh.vertexColors = {{{0.1, 0.2, 0.3, 0.4}}};
    ObjTriangle triangle;
    triangle.indices = {{{1, 1, 1}, {2, -1, 0}, {1, 0, 1}}};
    triangle.material = "glass";
    mesh.triangles.push_back(triangle);
    ObjMaterial material;
    material.materialIndex = 7;
    material.texturePath = std::filesystem::path("texture") / "display.png";
    material.textureName = "display.png";
    material.color = {0.25, 0.5, 0.75};
    material.specular = {0.1, 0.2, 0.3};
    material.emission = {0.4, 0.5, 0.6};
    material.specularPower = 4.0;
    material.alpha = 0.8;
    mesh.materials.emplace("glass", material);
    mesh.bones.push_back({"door", {{1, 0.5F}, {7, 0.25F}}});
    mesh.transform[12] = 8.0;
    mesh.hasTransform = true;
    mesh.backFaceCulling = true;
    mesh.boundsCenter = {1.0, 2.0, 3.0};
    mesh.boundsSize = {4.0, 5.0, 6.0};
    mesh.boundsRadius = 7.0;
    std::string diagnostic;
    const auto encoded = encodeVehicleO3D(mesh, diagnostic);
    require(encoded.has_value(), "valid O3D mesh could not be encoded");
    const auto decoded = decodeVehicleO3D(*encoded, diagnostic);
    require(decoded && decoded->positions.size() == 2 && decoded->positions[0].x == 1.0 &&
                decoded->positions[0].y == 2.0 && decoded->positions[0].z == 3.0 &&
                decoded->positions[1].x == -4.0 && decoded->positions[1].y == 5.0 &&
                decoded->positions[1].z == 6.0 && decoded->normals.size() == 1 &&
                decoded->normals[0].x == 0.0 && decoded->normals[0].y == 0.0 &&
                decoded->normals[0].z == 1.0 && decoded->texCoords.size() == 1 &&
                decoded->texCoords[0].u == 0.25 && decoded->texCoords[0].v == 0.75 &&
                decoded->vertexColors == mesh.vertexColors && decoded->triangles.size() == 1 &&
                decoded->triangles[0].indices[0].position == 1 &&
                decoded->triangles[0].indices[0].texCoord == 1 &&
                decoded->triangles[0].indices[0].normal == 1 &&
                decoded->triangles[0].indices[1].position == 2 &&
                decoded->triangles[0].indices[1].texCoord == -1 &&
                decoded->triangles[0].indices[1].normal == 0 &&
                decoded->triangles[0].indices[2].position == 1 &&
                decoded->triangles[0].indices[2].texCoord == 0 &&
                decoded->triangles[0].indices[2].normal == 1 &&
                decoded->triangles[0].material == "glass" &&
                decoded->materials.at("glass").materialIndex == material.materialIndex &&
                decoded->materials.at("glass").texturePath == material.texturePath &&
                decoded->materials.at("glass").textureName == material.textureName &&
                decoded->materials.at("glass").color == material.color &&
                decoded->materials.at("glass").specular == material.specular &&
                decoded->materials.at("glass").emission == material.emission &&
                decoded->materials.at("glass").specularPower == material.specularPower &&
                decoded->materials.at("glass").alpha == material.alpha &&
                decoded->bones.size() == 1 && decoded->bones[0].name == "door" &&
                decoded->bones[0].weights.size() == 2 &&
                decoded->bones[0].weights[0].sourceIndex == 1 &&
                decoded->bones[0].weights[0].weight == 0.5F &&
                decoded->bones[0].weights[1].sourceIndex == 7 &&
                decoded->bones[0].weights[1].weight == 0.25F &&
                decoded->transform == mesh.transform && decoded->hasTransform &&
                decoded->backFaceCulling && decoded->boundsCenter == mesh.boundsCenter &&
                decoded->boundsSize == mesh.boundsSize && decoded->boundsRadius == 7.0,
            "O3D cache codec did not preserve mesh and animation data");
    const auto reencoded = encodeVehicleO3D(*decoded, diagnostic);
    require(reencoded && *reencoded == *encoded, "O3D cache codec was not stable on round-trip");
    auto invalid = *encoded;
    invalid.pop_back();
    require(!decodeVehicleO3D(invalid, diagnostic), "truncated O3D cache payload was accepted");
    invalid = *encoded;
    invalid[0] ^= std::byte{1};
    require(!decodeVehicleO3D(invalid, diagnostic), "invalid O3D cache version was accepted");
    invalid = *encoded;
    for (std::size_t offset = 8; offset < 12; ++offset) {
        invalid[offset] = std::byte{0xff};
    }
    require(!decodeVehicleO3D(invalid, diagnostic), "oversized O3D cache collection was accepted");
    invalid = *encoded;
    invalid[invalid.size() - 58] = std::byte{2};
    require(!decodeVehicleO3D(invalid, diagnostic), "invalid O3D cache boolean was accepted");
    invalid = *encoded;
    invalid[148] = std::byte{0};
    require(!decodeVehicleO3D(invalid, diagnostic), "invalid O3D position index was accepted");
    invalid = *encoded;
    const std::string pathPart = "display.png";
    const auto pathStart = std::search(invalid.begin(), invalid.end(), pathPart.begin(),
                                       pathPart.end(), [](std::byte first, char second) {
                                           return std::to_integer<unsigned char>(first) ==
                                                  static_cast<unsigned char>(second);
                                       });
    require(pathStart != invalid.end(), "O3D texture path not found in cache payload");
    *pathStart = std::byte{0xff};
    require(!decodeVehicleO3D(invalid, diagnostic), "invalid UTF-8 cache path was accepted");
    invalid = *encoded;
    const auto infinity = std::bit_cast<std::uint64_t>(std::numeric_limits<double>::infinity());
    for (unsigned index = 0; index < 8; ++index) {
        invalid[12 + index] = static_cast<std::byte>((infinity >> (index * 8)) & 0xffU);
    }
    require(!decodeVehicleO3D(invalid, diagnostic), "non-finite O3D cache value was accepted");

    mesh.materials.emplace("other", material);
    const auto twoMaterials = encodeVehicleO3D(mesh, diagnostic);
    auto reordered = mesh;
    reordered.materials.clear();
    reordered.materials.emplace("other", material);
    reordered.materials.emplace("glass", material);
    const auto reorderedBytes = encodeVehicleO3D(reordered, diagnostic);
    require(twoMaterials && reorderedBytes && *twoMaterials == *reorderedBytes,
            "O3D material encoding depends on insertion order");
    invalid = *twoMaterials;
    const std::string otherName = "other";
    const auto otherStart = std::search(invalid.begin(), invalid.end(), otherName.begin(),
                                        otherName.end(), [](std::byte first, char second) {
                                            return std::to_integer<unsigned char>(first) ==
                                                   static_cast<unsigned char>(second);
                                        });
    require(otherStart != invalid.end(), "second O3D material not found in cache payload");
    const std::string duplicateName = "glass";
    std::transform(duplicateName.begin(), duplicateName.end(), otherStart,
                   [](char value) { return static_cast<std::byte>(value); });
    require(!decodeVehicleO3D(invalid, diagnostic), "duplicate O3D materials were accepted");
    mesh.materials.erase("other");
    mesh.triangles[0].indices[0].position = 0;
    require(!encodeVehicleO3D(mesh, diagnostic), "invalid source position index was encoded");
    mesh.triangles[0].indices[0].position = 1;
    mesh.materials.at("glass").texturePath = std::filesystem::path(std::string(65537, 'x'));
    require(!encodeVehicleO3D(mesh, diagnostic), "oversized cache path was encoded");
    std::string componentPath = "a";
    for (int index = 1; index < 256; ++index) {
        componentPath += "/a";
    }
    mesh.materials.at("glass").texturePath = std::filesystem::path(componentPath);
    const auto componentPayload = encodeVehicleO3D(mesh, diagnostic);
    require(componentPayload && decodeVehicleO3D(*componentPayload, diagnostic),
            "supported cache path was rejected");
    invalid = *componentPayload;
    const auto componentStart =
        std::search(invalid.begin(), invalid.end(), componentPath.begin(), componentPath.end(),
                    [](std::byte first, char second) {
                        return std::to_integer<unsigned char>(first) ==
                               static_cast<unsigned char>(second);
                    });
    require(componentStart != invalid.end(), "component test path not found in cache payload");
    *componentStart = std::byte{'/'};
    require(!decodeVehicleO3D(invalid, diagnostic), "excessive cache path components were accepted");
    mesh.materials.at("glass").texturePath = std::filesystem::path(componentPath + "/a");
    require(!encodeVehicleO3D(mesh, diagnostic), "excessive source path components were encoded");
    mesh.materials.at("glass").texturePath = material.texturePath;
    mesh.bones[0].weights[0].weight = std::numeric_limits<float>::quiet_NaN();
    require(!encodeVehicleO3D(mesh, diagnostic), "non-finite O3D cache value was accepted");
}

void run(const std::filesystem::path& root) {
    testO3DCodec();
    testBatchedEviction(root / "batches");
    ParsedObj model;
    model.positions = {{1, 2, 3}, {4, 5, 6}, {0, 0, 2}};
    model.normals = {{0, 0, 1}};
    model.texCoords = {{0.25, 0.75}};
    model.vertexColors = {{{0.2, 0.3, 0.4, 1.0}}};
    ObjTriangle triangle;
    triangle.indices = {{{1, 1, 1}, {2, 0, 0}, {3, 0, 0}}};
    const std::vector<const ObjTriangle*> triangles{&triangle};
    std::string diagnostic;
    auto key = snapshotVehicleGeometry(model, triangles, diagnostic);
    require(key.has_value(), "valid geometry snapshot rejected");
    auto source = prepareVehicleMeshGeometry(model, triangles);
    auto payload = encodeVehicleGeometry(source, key->vertexCount, diagnostic);
    require(payload.has_value(), "valid geometry payload rejected");

    PersistentArtifactCache cache(root, 1024 * 1024);
    require(!cache.read(key->key, diagnostic), "cold entry unexpectedly hit");
    require(cache.write(key->key, *payload, diagnostic), "cache write failed");
    auto cached = cache.read(key->key, diagnostic);
    require(cached.has_value(), "warm entry did not hit");
    auto restored = decodeVehicleGeometry(*cached, key->vertexCount, diagnostic);
    require(restored.has_value(), "valid cached geometry rejected");
    auto reencoded = encodeVehicleGeometry(*restored, key->vertexCount, diagnostic);
    require(reencoded && *reencoded == *payload, "source and cached geometry differ");
    testSharedReadLock(root / "shared-read", key->key, *payload);
    testConcurrentReaders(root / "concurrent-readers", key->key);

    model.positions[0].x += 1;
    auto changed = snapshotVehicleGeometry(model, triangles, diagnostic);
    require(changed && changed->key != key->key, "changed geometry did not invalidate snapshot");
    require(!cache.read(changed->key, diagnostic), "changed geometry used old entry");
    model.positions[0].x -= 1;
    triangle.indices[0].texCoord = 0;
    changed = snapshotVehicleGeometry(model, triangles, diagnostic);
    require(changed && changed->key != key->key, "changed selection did not invalidate snapshot");
    triangle.indices[0].texCoord = 1;
    triangle.material = "different material";
    changed = snapshotVehicleGeometry(model, triangles, diagnostic);
    require(changed && changed->key == key->key, "unconsumed material changed geometry identity");

    const auto path = entryPath(root);
    corruptByte(path, 0);
    require(!cache.read(key->key, diagnostic) && diagnostic != "hit",
            "incompatible version was accepted");
    require(cache.write(key->key, *payload, diagnostic), "replacement write failed");
    corruptByte(path, static_cast<std::streamoff>(std::filesystem::file_size(path) - 1));
    require(!cache.read(key->key, diagnostic) && diagnostic != "hit",
            "corrupt payload was accepted");
    require(cache.write(key->key, *payload, diagnostic), "second replacement failed");
    std::filesystem::resize_file(path, 12);
    require(!cache.read(key->key, diagnostic), "truncated entry was accepted");

    auto invalidPayload = *payload;
    invalidPayload[0] = std::byte{0xff};
    require(!decodeVehicleGeometry(invalidPayload, key->vertexCount, diagnostic),
            "invalid vertex count was accepted");
    invalidPayload = *payload;
    // First float is +infinity, encoded little-endian.
    invalidPayload[8] = std::byte{0};
    invalidPayload[9] = std::byte{0};
    invalidPayload[10] = std::byte{0x80};
    invalidPayload[11] = std::byte{0x7f};
    require(!decodeVehicleGeometry(invalidPayload, key->vertexCount, diagnostic),
            "non-finite vertex was accepted");
    model.positions[0].x = std::numeric_limits<double>::quiet_NaN();
    require(!snapshotVehicleGeometry(model, triangles, diagnostic),
            "non-finite source was cacheable");

    PersistentArtifactCache tooSmall(root, 1);
    require(!tooSmall.write(key->key, *payload, diagnostic), "oversized entry was accepted");
    require(!tooSmall.read(key->key, diagnostic), "zero-capacity cache read succeeded");
    {
        std::ofstream interrupted(root / "entry-interrupted.tmp", std::ios::binary);
        interrupted << "partial";
    }
    require(cache.write(key->key, *payload, diagnostic), "write after interruption failed");
    require(!std::filesystem::exists(root / "entry-interrupted.tmp"),
            "interrupted temporary was not cleaned");

    const auto secondRoot = root / "eviction";
    const auto size = static_cast<std::uint64_t>(28 + key->key.size() + payload->size());
    testAtomicReplacement(root / "replacement", key->key, *payload);
    PersistentArtifactCache limited(secondRoot, size);
    require(limited.write(key->key, *payload, diagnostic), "first limited write failed");
    auto otherKey = key->key;
    otherKey.push_back(std::byte{1});
    // The second artifact fits on its own but not alongside the first.
    PersistentArtifactCache eviction(secondRoot, size + 1);
    require(eviction.write(otherKey, *payload, diagnostic), "evicting write failed");
    require(!eviction.read(key->key, diagnostic), "old entry was not evicted");
    require(eviction.read(otherKey, diagnostic).has_value(), "new entry missing after eviction");
    const auto evictedByRead = entryPath(secondRoot);

    {
        std::ofstream interrupted(secondRoot / "entry-read-interrupted.tmp", std::ios::binary);
        interrupted << "partial";
        std::ofstream foreign(secondRoot / "unrelated.dat", std::ios::binary);
        foreign << "keep";
    }
    PersistentArtifactCache reduced(secondRoot, size - 1);
    require(!reduced.read(otherKey, diagnostic), "read ignored reduced budget");
    require(!std::filesystem::exists(secondRoot / "entry-read-interrupted.tmp"),
            "read did not remove interrupted temporary");
    require(!std::filesystem::exists(evictedByRead),
            "read did not evict over-budget entry");
    require(std::filesystem::exists(secondRoot / "unrelated.dat"),
            "read removed an unrelated file");

    // Concurrent replacements of the same key must produce a complete old or
    // new payload, including when validation runs after the lock is released.
    const auto concurrentRoot = root / "concurrent";
    PersistentArtifactCache concurrent(concurrentRoot, 4 * 1024 * 1024);
    const std::vector<std::byte> first(256 * 1024, std::byte{0x21});
    const std::vector<std::byte> second(256 * 1024, std::byte{0x68});
    require(concurrent.write(key->key, first, diagnostic), "initial concurrent write failed");
    std::atomic<bool> bad{false};
    std::atomic<int> successfulReads{0};
    std::atomic<int> successfulWrites{0};
    std::vector<std::thread> writers;
    for (int id = 0; id < 4; ++id) {
        writers.emplace_back([&, id] {
            for (int attempt = 0; attempt < 30; ++attempt) {
                std::string message;
                if (concurrent.write(key->key, id % 2 == 0 ? first : second, message)) {
                    ++successfulWrites;
                } else if (message != "cache busy") {
                    bad = true;
                }
                auto result = concurrent.read(key->key, message);
                if (result) {
                    ++successfulReads;
                    if (*result != first && *result != second) {
                        bad = true;
                    }
                } else if (message != "cache busy") {
                    bad = true;
                }
                std::this_thread::yield();
            }
        });
    }
    for (auto& writer : writers) {
        writer.join();
    }
    require(!bad, "concurrent cache operation exposed invalid data or failed");
    require(successfulReads > 0 && successfulWrites > 0,
            "concurrent cache test did not exercise reads and writes");
}

} // namespace

int main() {
    const auto root = openbus::probe::makeProbeDirectory("openbus_vehicle_geometry_cache", false);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() { openbus::probe::removeProbeDirectory(path); }
    } cleanup{root};
    try {
        run(root);
    } catch (const std::exception& error) {
        std::cerr << "Vehicle geometry cache probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
