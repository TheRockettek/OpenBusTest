#include "ProbeTempDirectory.h"
#include "app/vehicle/VehicleFileDependencies.h"
#include "config/ModelConfigLoader.h"
#include "config/VehicleMeshLookupProbe.h"
#include "core/AssetPath.h"
#include "core/Variables.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <sys/stat.h>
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
        require(!VehicleFileDependencies::captureObserved(lookupTraces[0], diagnostic),
                "selected bundle was accepted");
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
        testSelection(root);
        testMissingAndResolution(root);
        testVehicleMeshFallback(root);
        testObservedBranches(root);
        testBundlePredicates(root);
        testBoundsAndRecheck(root);
    } catch (const std::exception& error) {
        std::cerr << "Vehicle file dependencies probe failed: " << error.what() << '\n';
        result = 1;
    }
    openbus::probe::removeProbeDirectory(root);
    return result;
}
