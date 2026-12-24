#include "ProbeTempDirectory.h"
#include "app/vehicle/VehicleFileDependencies.h"
#include "assets/ObjLoader.h"
#include "assets/VehicleO3DSnapshotRequests.h"
#include "assets/VehicleO3DSourceCache.h"
#include "config/ModelConfigLoader.h"
#include "config/VehicleMeshLookupProbe.h"
#include "core/AssetPath.h"
#include "core/RegularFileReader.h"
#include "core/Variables.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <sys/stat.h>
#if defined(__linux__)
#include <fcntl.h>
#include <linux/filter.h>
#include <linux/seccomp.h>
#include <sched.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#endif
#endif

namespace {
using openbus::app::vehicle::VehicleFileDependencies;
using openbus::app::vehicle::VehicleMeshLookupKind;
using openbus::app::vehicle::VehicleMeshLookupTrace;
namespace fs = std::filesystem;

std::vector<VehicleMeshLookupTrace> lookupTraces;
std::string changeAt;
fs::path changePath;
std::string replacement;
#ifndef _WIN32
bool replaceWithFifo = false;
#endif

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void write(const fs::path& path, std::string_view contents) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output.write(contents.data(), static_cast<std::streamsize>(contents.size()));
    require(static_cast<bool>(output), "cannot write fixture");
}

void testSelection(const fs::path& root) {
    const auto higher = root / "converted" / "bus.obj";
    const auto selected = root / "native" / "bus.o3d";
    const auto lower = root / "other" / "bus.o3d";
    write(selected, "source");
    const std::vector<fs::path> candidates{higher, selected, lower};
    std::string diagnostic;
    auto witness = VehicleFileDependencies::capture(candidates, selected, diagnostic);
    require(witness.has_value() && witness->selectedPath() == selected &&
                std::string(witness->selectedBytes().begin(), witness->selectedBytes().end()) ==
                    "source" &&
                witness->matches(diagnostic),
            "initial selection failed");

    write(lower, "ignored");
    require(witness->matches(diagnostic), "lower-priority candidate changed selection");
    write(higher, "converted");
    require(!witness->matches(diagnostic), "new higher-priority candidate was ignored");
    require(!VehicleFileDependencies::capture(candidates, selected, diagnostic),
            "different fresh selection was accepted");
    fs::remove(higher);
    require(witness->matches(diagnostic), "restored lookup did not match");

    const auto originalTime = fs::last_write_time(selected);
    write(selected, "change");
    fs::last_write_time(selected, originalTime);
    require(!witness->matches(diagnostic), "same-size and same-time mutation was ignored");
    write(selected, "source!");
    require(!witness->matches(diagnostic), "source growth was ignored");
    write(selected, "sourc");
    require(!witness->matches(diagnostic), "source truncation was ignored");
    write(selected, "source");
    require(witness->matches(diagnostic), "restored source did not match");
    fs::remove(selected);
    require(!witness->matches(diagnostic), "source removal was ignored");
}

void testMissingAndResolution(const fs::path& root) {
    const auto missing = root / "case" / "subdir" / "missing.obj";
    const std::vector<fs::path> candidates{missing};
    std::string diagnostic;
    auto witness = VehicleFileDependencies::capture(candidates, {}, diagnostic);
    require(witness && witness->selectedPath().empty() && witness->matches(diagnostic),
            "all-missing lookup failed");
    const auto actual = root / "CASE" / "SubDir" / "MISSING.OBJ";
    write(actual, "case");
    require(!witness->matches(diagnostic), "case-insensitive candidate appearance was ignored");
    const auto resolved = openbus::assets::resolveCaseInsensitivePath(missing, true);
    auto present = VehicleFileDependencies::capture(candidates, resolved, diagnostic);
    require(present && present->matches(diagnostic), "case-insensitive selection failed");
    require(!VehicleFileDependencies::capture(candidates, missing.parent_path() / "other.obj",
                                              diagnostic),
            "incorrect loader selection was accepted");

    const auto directory = root / "directory.obj";
    fs::create_directories(directory);
    const std::vector<fs::path> unsupported{directory};
    require(!VehicleFileDependencies::capture(unsupported, {}, diagnostic),
            "non-regular candidate was accepted");
    require(!VehicleFileDependencies::capture(candidates, fs::path("relative.obj"), diagnostic),
            "relative expected path was accepted");
    const std::vector<fs::path> relative{fs::path("relative.obj")};
    require(!VehicleFileDependencies::capture(relative, {}, diagnostic),
            "relative candidate was accepted");
}

void testThreadLocalReader(const fs::path& root) {
#if defined(__linux__) && defined(CLONE_FILES)
    const auto source = root / "thread-reader.o3d";
    write(source, "source");
    int unshareError = 0;
    bool matched = false;
    std::thread worker([&] {
        if (::unshare(CLONE_FILES) != 0) {
            unshareError = errno;
            return;
        }
        openbus::RegularFileReader input(source);
        std::array<char, 6> buffer{};
        std::size_t count = 0;
        matched = input.valid() && input.read(buffer.data(), buffer.size(), count) &&
                  count == buffer.size() && std::string_view(buffer.data(), count) == "source";
    });
    worker.join();
    if (unshareError == EPERM || unshareError == ENOSYS) {
        std::cerr << "Skipping unshared-descriptor probe: unshare is unavailable\n";
        return;
    }
    require(unshareError == 0 && matched, "reader failed with an unshared descriptor table");
#else
    (void)root;
#endif
}

void testReaderReopenBlocked(const fs::path& source) {
#if defined(__linux__) && defined(O_PATH) && defined(SYS_openat) &&                                \
    defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    int setupError = 0;
    bool reopened = true;
    std::thread worker([&] {
        sock_filter filter[] = {
            BPF_STMT(BPF_LD | BPF_W | BPF_ABS, offsetof(seccomp_data, nr)),
            BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, SYS_openat, 0, 3),
            BPF_STMT(BPF_LD | BPF_W | BPF_ABS,
                     offsetof(seccomp_data, args) + 2 * sizeof(std::uint64_t)),
            BPF_JUMP(BPF_JMP | BPF_JSET | BPF_K, O_PATH, 1, 0),
            BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_ERRNO | EACCES),
            BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_ALLOW),
        };
        sock_fprog program{static_cast<unsigned short>(std::size(filter)), filter};
        if (::prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) != 0 ||
            ::prctl(PR_SET_SECCOMP, SECCOMP_MODE_FILTER, &program) != 0) {
            setupError = errno;
            return;
        }
        reopened = openbus::RegularFileReader(source).valid();
    });
    worker.join();
    if (setupError != 0) {
        std::cerr << "Skipping restricted-open probe: seccomp setup failed (" << setupError << ")\n";
        return;
    }
    require(!reopened, "reader reopened a file when the operation was blocked");
#else
    (void)source;
#endif
}

void testVehicleMeshFallback(const fs::path& root) {
    const auto directory = root / "vehicle";
    const auto model = directory / "model";
    const auto config = model / "model.cfg";
    const auto converted = model / "bus.obj";
    const auto native = model / "bus.o3d";
    const auto bundle = model / "openbus.obx";
    write(config, "[mesh]\nbus.o3d\n");
    write(native, "native");
    lookupTraces.clear();
    Variables variables(ScriptObjectKind::Vehicle);
    const auto loaded = loadModelConfig(config, model, ModelConfigKind::Bus, variables);
    require(loaded.parts.size() == 1 && loaded.parts[0].objPath == native &&
                loaded.parts[0].bundleEntry.empty(),
            "fixture did not load the native vehicle mesh");

    require(lookupTraces.size() == 1 && lookupTraces[0].complete &&
                std::any_of(lookupTraces[0].observations.begin(),
                            lookupTraces[0].observations.end(),
                            [&](const auto& item) {
                                return item.kind == VehicleMeshLookupKind::BundleExists &&
                                       item.requested == bundle && !item.matched;
                            }),
            "loader did not observe the missing bundle");
    std::string diagnostic;
    auto witness = VehicleFileDependencies::captureObserved(lookupTraces[0], diagnostic);
    require(witness && witness->matches(diagnostic), "native mesh lookup was not captured");
    auto incomplete = lookupTraces[0];
    incomplete.complete = false;
    require(!VehicleFileDependencies::captureObserved(incomplete, diagnostic),
            "incomplete loader observation was accepted");
    auto changed = lookupTraces[0];
    changed.observations.pop_back();
    require(!VehicleFileDependencies::captureObserved(changed, diagnostic),
            "truncated loader observation was accepted");
    write(converted, "converted");
    require(!witness->matches(diagnostic), "converted mesh appearance was ignored");
    require(!VehicleFileDependencies::captureObserved(lookupTraces[0], diagnostic),
            "changed loader observation was accepted");
    Variables reloadedVariables(ScriptObjectKind::Vehicle);
    const auto reloaded = loadModelConfig(config, model, ModelConfigKind::Bus, reloadedVariables);
    require(reloaded.parts.size() == 1 && reloaded.parts[0].objPath == converted,
            "vehicle loader did not select the converted mesh");
}

void testPersistentObservedSnapshot(const fs::path& root) {
#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__SSE__) || defined(_M_X64)) &&           \
    !defined(__FAST_MATH__) && !defined(_M_FP_FAST) &&                                             \
    ((defined(_WIN32) && defined(_MSC_VER)) || (defined(__GLIBC__) && defined(__USE_GNU)))
    const auto model = root / "cached-vehicle" / "model";
    const auto config = model / "model.cfg";
    const auto native = model / "bus.o3d";
    const auto converted = model / "bus.obj";
    std::string bytes = {static_cast<char>(0x84), 0x19, 3, 0x17, 3, 0};
    bytes.resize(bytes.size() + 3 * 32, '\0');
    bytes.append({0x49, 1, 0, 0, 0, 1, 0, 2, 0, 0, 0});
    write(config, "[mesh]\nbus.o3d\n");
    write(native, bytes);
    lookupTraces.clear();
    Variables variables(ScriptObjectKind::Vehicle);
    const auto loaded = loadModelConfig(config, model, ModelConfigKind::Bus, variables);
    require(loaded.parts.size() == 1 && loaded.parts[0].objPath == native &&
                lookupTraces.size() == 1,
            "cached snapshot fixture did not select the native mesh");
    std::string diagnostic;
    const auto witness = VehicleFileDependencies::captureObserved(lookupTraces[0], diagnostic);
    require(witness && witness->matches(diagnostic), "native mesh witness was not captured");
    openbus::rendering::VehicleO3DSourceCacheSettings settings;
    settings.enabled = true;
    settings.directory = root / "observed-snapshot-cache";
    openbus::rendering::VehicleO3DSnapshotRequests requests(settings);
    auto coldRequest = requests.request(witness->selectedBytes(), diagnostic);
    auto duplicate = requests.request(witness->selectedBytes(), diagnostic);
    require(coldRequest && coldRequest->work && duplicate && !duplicate->work,
            "observed snapshot requests were not deduplicated");
    coldRequest->work->run();
    const auto cold = coldRequest->future.get();
    require(cold.mesh && !cold.cacheHit && cold.diagnostic == "miss; stored" &&
                duplicate->future.get().mesh == cold.mesh && cold.mesh->positions.size() == 3 &&
                witness->matches(diagnostic),
            "observed mesh snapshot was not compiled");

    write(converted, "v 0 0 0\n");
    auto warmRequest = requests.request(witness->selectedBytes(), diagnostic);
    require(warmRequest && warmRequest->work, "warm observed snapshot was not scheduled");
    warmRequest->work->run();
    const auto warm = warmRequest->future.get();
    require(warm.mesh && warm.cacheHit && !witness->matches(diagnostic),
            "a newly preferred mesh did not invalidate the cached witness");
    fs::remove(converted);
    require(witness->matches(diagnostic), "restored lookup did not match the witness");
    bytes[8] = static_cast<char>(0x80);
    bytes[9] = static_cast<char>(0x3f);
    write(native, bytes);
    auto oldRequest = requests.request(witness->selectedBytes(), diagnostic);
    require(oldRequest && oldRequest->work, "old observed snapshot was not scheduled");
    oldRequest->work->run();
    const auto old = oldRequest->future.get();
    require(old.mesh && old.cacheHit && old.mesh->positions[0].x == cold.mesh->positions[0].x &&
                !witness->matches(diagnostic),
            "changed mesh was accepted through the old snapshot witness");
#else
    (void)root;
#endif
}

void testObservedBranches(const fs::path& root) {
    const auto model = root / "observed-branches" / "model";
    const auto config = model / "model.cfg";
    write(config, "[mesh]\nconverted.o3d\n[mesh]\nsource.x\n[mesh]\nmissing.o3d\n");
    write(model / "converted.obj", "obj");
    write(model / "source.x", "x");
    write(model / "source.obj", "other");
    lookupTraces.clear();
    Variables variables(ScriptObjectKind::Vehicle);
    const auto loaded = loadModelConfig(config, model, ModelConfigKind::Bus, variables);
    require(loaded.parts.size() == 3 && lookupTraces.size() == 3,
            "mesh observations were not separated");
    require(loaded.parts[0].objPath == model / "converted.obj" &&
                loaded.parts[1].objPath == model / "source.x" && loaded.parts[2].objPath.empty(),
            "fixture selected unexpected mesh paths");
    std::string diagnostic;
    std::vector<VehicleFileDependencies> witnesses;
    for (const auto& trace : lookupTraces) {
        auto witness = VehicleFileDependencies::captureObserved(trace, diagnostic);
        require(witness && witness->matches(diagnostic), "loader observation was not captured");
        witnesses.push_back(std::move(*witness));
    }
    for (std::size_t index = 0; index < 2; ++index) {
        require(std::none_of(lookupTraces[index].observations.begin(),
                             lookupTraces[index].observations.end(),
                             [](const auto& item) {
                                 return item.kind == VehicleMeshLookupKind::BundleExists;
                             }),
                "bundle existence was observed on an early mesh match");
    }
    write(model / "openbus.obx", "bundle");
    require(witnesses[0].matches(diagnostic) && witnesses[1].matches(diagnostic) &&
                !witnesses[2].matches(diagnostic),
            "bundle appearance invalidated the wrong mesh lookups");
    fs::remove(model / "openbus.obx");
    write(model / "missing.o3d", "new");
    require(!VehicleFileDependencies::captureObserved(lookupTraces[2], diagnostic),
            "new mesh after missing lookup was ignored");
}

void testBundlePredicates(const fs::path& root) {
    for (const bool directoryBundle : {false, true}) {
        const auto model = root / (directoryBundle ? "bundle-directory" : "bundle-file") / "model";
        const auto config = model / "model.cfg";
        const auto bundle = model / "openbus.obx";
        write(config, "[mesh]\nbus.o3d\n");
        write(model / "bus.o3d", "native");
        if (directoryBundle) {
            fs::create_directories(bundle);
        } else {
            write(bundle, "bundle");
        }
        lookupTraces.clear();
        Variables variables(ScriptObjectKind::Vehicle);
        const auto loaded = loadModelConfig(config, model, ModelConfigKind::Bus, variables);
        require(loaded.parts.size() == 1 && loaded.parts[0].objPath == bundle &&
                    !loaded.parts[0].bundleEntry.empty() && lookupTraces.size() == 1,
                "fixture did not select existing bundle");
        require(!lookupTraces[0].observations.empty() &&
                    lookupTraces[0].observations.back().kind ==
                        VehicleMeshLookupKind::BundleExists &&
                    lookupTraces[0].observations.back().matched,
                "bundle existence predicate was not observed");
        std::string diagnostic;
        auto witness = VehicleFileDependencies::captureObserved(lookupTraces[0], diagnostic);
        if (directoryBundle) {
            require(!witness, "bundle directory was accepted as a regular source");
        } else {
            require(witness && witness->selectedPath() == bundle &&
                        witness->selectedBundleEntry() == loaded.parts[0].bundleEntry &&
                        std::string(witness->selectedBytes().begin(),
                                    witness->selectedBytes().end()) == "bundle" &&
                        witness->matches(diagnostic),
                    "selected bundle lookup was not captured");
            const auto originalTime = fs::last_write_time(bundle);
            write(bundle, "change");
            fs::last_write_time(bundle, originalTime);
            require(!witness->matches(diagnostic), "bundle byte mutation was ignored");
            write(bundle, "bundle");
            require(witness->matches(diagnostic), "restored bundle did not match");
            write(model / "bus.obj", "converted");
            require(!witness->matches(diagnostic), "higher-priority mesh was ignored");
            fs::remove(model / "bus.obj");
            require(witness->matches(diagnostic), "restored bundle selection did not match");

            auto invalidTrace = lookupTraces[0];
            invalidTrace.bundleEntry.clear();
            require(!VehicleFileDependencies::captureObserved(invalidTrace, diagnostic),
                    "bundle selection without an entry was accepted");
            invalidTrace = lookupTraces[0];
            invalidTrace.bundleEntry.assign(VehicleFileDependencies::maxPathUnits + 1, 'x');
            require(!VehicleFileDependencies::captureObserved(invalidTrace, diagnostic),
                    "oversized bundle entry was accepted");
            invalidTrace = lookupTraces[0];
            invalidTrace.bundleEntry.push_back('\0');
            require(!VehicleFileDependencies::captureObserved(invalidTrace, diagnostic),
                    "bundle entry containing a null was accepted");
            auto alternateTrace = lookupTraces[0];
            alternateTrace.bundleEntry = "different.obj";
            const auto alternate =
                VehicleFileDependencies::captureObserved(alternateTrace, diagnostic);
            require(alternate && alternate->selectedBundleEntry() == "different.obj" &&
                        alternate->selectedBytes().size() == witness->selectedBytes().size(),
                    "distinct bundle entry identity was not retained");
        }
    }
    for (const bool directoryBundle : {false, true}) {
        const auto model =
            root / (directoryBundle ? "appeared-bundle-directory" : "appeared-bundle-file") /
            "model";
        const auto config = model / "model.cfg";
        write(config, "[mesh]\nbus.o3d\n");
        write(model / "bus.o3d", "native");
        lookupTraces.clear();
        Variables variables(ScriptObjectKind::Vehicle);
        loadModelConfig(config, model, ModelConfigKind::Bus, variables);
        require(lookupTraces.size() == 1, "missing bundle lookup was not observed");
        std::string diagnostic;
        auto witness = VehicleFileDependencies::captureObserved(lookupTraces[0], diagnostic);
        require(witness.has_value(), "missing bundle lookup was not captured");
        if (directoryBundle) {
            fs::create_directories(model / "openbus.obx");
        } else {
            write(model / "openbus.obx", "bundle");
        }
        require(!witness->matches(diagnostic), "new bundle was ignored");
        require(!VehicleFileDependencies::captureObserved(lookupTraces[0], diagnostic),
                "bundle created after observation was ignored");
    }
}

void testBundleSnapshotSelection(const fs::path& root) {
    using openbus::rendering::ObjLoader;
    const auto model = root / "bundle-snapshot" / "model";
    const auto bundle = model / "openbus.obx";
    const auto entries = root / "bundle-snapshot" / "entries";
    const auto object = entries / "bus.obj";
    const auto config = model / "model.cfg";
    write(config, "[mesh]\nbus.o3d\n");
    write(object, "v 0 0 0\nv 3 0 0\nv 0 1 0\nf 1 2 3\n");
    require(ObjLoader::writeBundle(bundle, entries, {object}), "could not create fixture bundle");
    lookupTraces.clear();
    Variables variables(ScriptObjectKind::Vehicle);
    const auto loaded = loadModelConfig(config, model, ModelConfigKind::Bus, variables);
    require(loaded.parts.size() == 1 && lookupTraces.size() == 1 &&
                loaded.parts[0].objPath == bundle && loaded.parts[0].bundleEntry == "bus.obj",
            "fixture did not select bundled vehicle mesh");
    std::string diagnostic;
    auto witness = VehicleFileDependencies::captureObserved(lookupTraces[0], diagnostic);
    require(witness && witness->matches(diagnostic), "bundle snapshot was not captured");
    write(object, "v 0 0 0\nv 9 0 0\nv 0 1 0\nf 1 2 3\n");
    require(ObjLoader::writeBundle(bundle, entries, {object}), "could not replace fixture bundle");
    const auto parsed = ObjLoader::parseBundleSnapshotForVehicleCache(
        witness->selectedBytes(), witness->selectedBundleEntry(), diagnostic);
    require(parsed && parsed->positions.size() == 3 && parsed->positions[1].x == 3.0 &&
                !witness->matches(diagnostic),
            "bundle snapshot did not retain and detect replacement of the observed bytes");
}

void testBoundsAndRecheck(const fs::path& root) {
    const auto source = root / "bounded.o3d";
    const std::vector<fs::path> candidates{source};
    std::string diagnostic;
    const std::vector<fs::path> empty;
    require(!VehicleFileDependencies::capture(empty, {}, diagnostic), "empty lookup was accepted");
    std::vector<fs::path> tooMany(VehicleFileDependencies::maxCandidates + 1, source);
    require(!VehicleFileDependencies::capture(tooMany, {}, diagnostic),
            "too many candidates were accepted");
    const fs::path oversized = root / std::string(VehicleFileDependencies::maxPathUnits, 'a');
    const std::vector<fs::path> longPath{oversized};
    require(!VehicleFileDependencies::capture(longPath, {}, diagnostic),
            "oversized path was accepted");

    write(source, "");
    auto emptyFile = VehicleFileDependencies::capture(candidates, source, diagnostic);
    require(emptyFile && emptyFile->selectedBytes().empty() && emptyFile->matches(diagnostic),
            "empty selected source was rejected");
    write(source, "x");
    require(!emptyFile->matches(diagnostic), "nonempty replacement of empty source was ignored");

    write(source, std::string(VehicleFileDependencies::maxSourceBytes, 'x'));
    auto atLimit = VehicleFileDependencies::capture(candidates, source, diagnostic);
    require(atLimit && atLimit->selectedBytes().size() == VehicleFileDependencies::maxSourceBytes &&
                atLimit->matches(diagnostic),
            "source at byte limit was rejected");
    write(source, std::string(VehicleFileDependencies::maxSourceBytes + 1, 'x'));
    require(!VehicleFileDependencies::capture(candidates, source, diagnostic),
            "oversized source was accepted");

    write(source, "before");
    changeAt = "before-capture-recheck";
    changePath = source;
    replacement = "after!";
    require(!VehicleFileDependencies::capture(candidates, source, diagnostic) && changeAt.empty(),
            "mutation during capture was accepted");
    const auto earlier = root / "earlier.obj";
    const std::vector<fs::path> ordered{earlier, source};
    changeAt = "before-capture-recheck";
    changePath = earlier;
    replacement = "new";
    require(!VehicleFileDependencies::capture(ordered, source, diagnostic) && changeAt.empty(),
            "new candidate during capture was accepted");
#ifndef _WIN32
    changeAt = "before-open";
    changePath = source;
    replaceWithFifo = true;
    require(!VehicleFileDependencies::capture(candidates, source, diagnostic) && changeAt.empty(),
            "replacement FIFO was accepted");
#endif
}
} // namespace

namespace openbus::app::vehicle {
void vehicleMeshLookupBegin() {
    lookupTraces.emplace_back();
}
void vehicleMeshLookupObserved(VehicleMeshLookupKind kind, const fs::path& requested,
                               const fs::path& resolved, bool matched) {
    lookupTraces.back().observations.push_back({kind, requested, resolved, matched});
}
void vehicleMeshLookupEnd(const fs::path& selectedPath, const std::string& bundleEntry) {
    auto& trace = lookupTraces.back();
    trace.selectedPath = selectedPath;
    trace.bundleEntry = bundleEntry;
    trace.complete = true;
}
} // namespace openbus::app::vehicle

void vehicleDependenciesProbePoint(const char* stage) {
    if (changeAt == stage) {
        changeAt.clear();
#ifndef _WIN32
        if (replaceWithFifo) {
            replaceWithFifo = false;
            fs::remove(changePath);
            require(::mkfifo(changePath.c_str(), 0600) == 0, "cannot create FIFO fixture");
            return;
        }
#endif
        write(changePath, replacement);
    }
}

int main() {
    const auto root = openbus::probe::makeProbeDirectory("openbus-vehicle-dependencies", false);
    int result = 0;
    try {
        const auto readerFixture = root / "reader-availability.o3d";
        write(readerFixture, "source");
        if (openbus::RegularFileReader(readerFixture).valid()) {
            testSelection(root);
            testMissingAndResolution(root);
            testThreadLocalReader(root);
            testReaderReopenBlocked(readerFixture);
            testVehicleMeshFallback(root);
            testPersistentObservedSnapshot(root);
            testObservedBranches(root);
            testBundlePredicates(root);
            testBundleSnapshotSelection(root);
            testBoundsAndRecheck(root);
        } else {
            const std::vector<fs::path> candidates{readerFixture};
            std::string diagnostic;
            require(!VehicleFileDependencies::capture(candidates, readerFixture, diagnostic) &&
                        !diagnostic.empty(),
                    "unsupported regular-file reader did not fail closed");
        }
    } catch (const std::exception& error) {
        std::cerr << "Vehicle file dependencies probe failed: " << error.what() << '\n';
        result = 1;
    }
    openbus::probe::removeProbeDirectory(root);
    return result;
}
