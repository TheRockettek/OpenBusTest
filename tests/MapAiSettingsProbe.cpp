#include "map/MapConfigLoader.h"
#include "map/traffic/MapTrafficRuntime.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void writeUtf16Le(const std::filesystem::path& path, const std::string& text) {
    std::ofstream output(path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("could not create UTF-16 fixture");
    }
    output.put(static_cast<char>(0xff));
    output.put(static_cast<char>(0xfe));
    for (const unsigned char character : text) {
        output.put(static_cast<char>(character));
        output.put('\0');
    }
    if (!output) {
        throw std::runtime_error("could not write UTF-16 fixture");
    }
}

void createMap(const std::filesystem::path& directory, bool useLowAiList,
               const std::string& priorityValue = {}) {
    std::filesystem::create_directories(directory);
    std::string global;
    if (useLowAiList) {
        global += "[useLowAIList]\n";
    }
    if (!priorityValue.empty()) {
        global += "[AIPriorityScheduled]\n" + priorityValue + "\n";
    }
    global += "[map]\n0\n0\ntile_0_0.map\n";
    writeUtf16Le(directory / "global.cfg", global);
    writeUtf16Le(directory / "tile_0_0.map", "");
}

void writeAiList(const std::filesystem::path& directory, const std::string& filename,
                 const std::string& assetPath) {
    writeUtf16Le(directory / filename,
                 "[ailist]\n0\n-1\n1\n" + assetPath + "\n");
}

std::vector<std::string> loadedRoadAssets(const std::filesystem::path& directory) {
    const auto definition = openbus::map::loadMapDefinition(directory);
    return openbus::map::mapAiRoadVehicleAssetPaths(definition.aiTraffic);
}

void run() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus-map-ai-settings-probe", false);
    try {
        const auto standardDirectory = root / "standard";
        createMap(standardDirectory, false);
        writeAiList(standardDirectory, "ailists.cfg", "vehicles\\standard.bus");
        writeAiList(standardDirectory, "ailists_#upd.cfg", "vehicles\\standard_updated.bus");
        writeAiList(standardDirectory, "ailists_#low.cfg", "vehicles\\low.bus");
        writeAiList(standardDirectory, "ailists_#low_#upd.cfg",
                    "vehicles\\low_updated.bus");
        const std::vector<std::pair<std::string, std::string>> standardOrder{
            {"ailists.cfg", "vehicles\\standard.bus"},
            {"ailists_#upd.cfg", "vehicles\\standard_updated.bus"},
            {"ailists_#low.cfg", "vehicles\\low.bus"},
            {"ailists_#low_#upd.cfg", "vehicles\\low_updated.bus"}};
        for (const auto& [filename, expectedAsset] : standardOrder) {
            require(loadedRoadAssets(standardDirectory) ==
                        std::vector<std::string>{expectedAsset},
                    "standard AI-list precedence selected an unexpected file");
            std::filesystem::remove(standardDirectory / filename);
        }

        const auto lowDirectory = root / "low-preference";
        createMap(lowDirectory, true);
        writeAiList(lowDirectory, "ailists.cfg", "vehicles\\standard.bus");
        writeAiList(lowDirectory, "ailists_#upd.cfg", "vehicles\\standard_updated.bus");
        writeAiList(lowDirectory, "ailists_#low.cfg", "vehicles\\low.bus");
        writeAiList(lowDirectory, "ailists_#low_#upd.cfg", "vehicles\\low_updated.bus");
        const std::vector<std::pair<std::string, std::string>> lowOrder{
            {"ailists_#low.cfg", "vehicles\\low.bus"},
            {"ailists_#low_#upd.cfg", "vehicles\\low_updated.bus"},
            {"ailists.cfg", "vehicles\\standard.bus"},
            {"ailists_#upd.cfg", "vehicles\\standard_updated.bus"}};
        for (const auto& [filename, expectedAsset] : lowOrder) {
            require(loadedRoadAssets(lowDirectory) == std::vector<std::string>{expectedAsset},
                    "low-preference AI-list fallback selected an unexpected file");
            std::filesystem::remove(lowDirectory / filename);
        }

        const auto defaultPriorityDirectory = root / "default-priority";
        createMap(defaultPriorityDirectory, false);
        require(openbus::map::loadMapDefinition(defaultPriorityDirectory)
                        .metadata.aiPriorityScheduled == 1,
                "scheduled priority defaults to one");
        for (const int priority : {0, 1, 255}) {
            const auto directory = root / ("priority-" + std::to_string(priority));
            createMap(directory, false, std::to_string(priority));
            require(openbus::map::loadMapDefinition(directory).metadata.aiPriorityScheduled ==
                        priority,
                    "valid scheduled priority was not retained");
        }
        for (const std::string invalidValue : {"-1", "256", "not-a-number"}) {
            const auto directory = root / ("invalid-priority-" + invalidValue);
            createMap(directory, false, invalidValue);
            const auto definition = openbus::map::loadMapDefinition(directory);
            require(definition.metadata.aiPriorityScheduled == 1 &&
                        std::any_of(definition.diagnostics.entries.begin(),
                                    definition.diagnostics.entries.end(),
                                    [](const auto& diagnostic) {
                                        return diagnostic.keyword == "AIPriorityScheduled";
                                    }),
                    "invalid scheduled priority did not warn and retain its default");
        }

        require(openbus::map::mapTrafficScheduledDepartureIndices({0, 1, 2, 255}, 2) ==
                    std::vector<std::size_t>{1, 2},
                "priority cap did not filter timetable departures in source order");
        require(openbus::map::mapTrafficAllocateScheduledBuses({5, 4, 3}, {2, 1, 1}, 2) ==
                    std::vector<std::size_t>{0, 1, 1},
                "constrained scheduled-bus allocation did not favor lower priorities");
    } catch (...) {
        openbus::probe::removeProbeDirectory(root);
        throw;
    }
    openbus::probe::removeProbeDirectory(root);
}

} // namespace

int main() {
    try {
        run();
        std::cout << "Map AI settings probe passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Map AI settings probe failed: " << error.what() << '\n';
        return 1;
    }
}
