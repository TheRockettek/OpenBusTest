#include "app/runtime/RenderLoopInternal.h"
#include "app/ImGuiScale.h"
#include "app/weather/CustomWeatherUi.h"
#include "app/control/GameControlApi.h"
#include "app/runtime/ScopedSwapInterval.h"
#include "app/SteamPresence.h"
#include "app/traffic/PlayerTimetableDiagnostics.h"
#include "config/VehicleCatalog.h"
#include "core/Environment.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "map/validation/MapAssetValidation.h"
#include "physics/BusConfiguration.h"
#include "render/AssetRequestManager.h"

#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/render/DiligentFrameRenderer.h"
#include "app/window/DiligentGraphicsPreferences.h"
#endif

#include <imgui.h>

#include <algorithm>
#include <array>
#include <atomic>

#include <cctype>
#include <chrono>
#include <ctime>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <string>
#include <system_error>
namespace {
using openbus::pathToUtf8;
struct AssetValidationProgressState {
    std::mutex mutex;
    openbus::map::MapAssetValidationProgress progress;
    std::atomic_bool cancelRequested = false;
};
std::vector<std::filesystem::path> discoverMaps(const std::filesystem::path& omsiRoot) {
    openbus::rendering::TraceScope trace("startup", "startup.discoverMaps");
    const std::filesystem::path mapsDirectory = omsiRoot / "maps";
    std::error_code error;
    if (!std::filesystem::is_directory(mapsDirectory, error) || error) {
        throw std::runtime_error("OMSI maps directory is unavailable: " +
                                 pathToUtf8(mapsDirectory));
    }

    std::vector<std::filesystem::path> maps;
    std::filesystem::directory_iterator map(mapsDirectory, error), end;
    for (; !error && map != end; map.increment(error)) {
        std::error_code entryError;
        if (map->is_directory(entryError) && !entryError &&
            std::filesystem::is_regular_file(map->path() / "global.cfg", entryError) &&
            !entryError) {
            maps.push_back(map->path());
        }
    }
    if (error) {
        throw std::runtime_error("Failed to list OMSI maps directory '" +
                                 pathToUtf8(mapsDirectory) + "': " + error.message());
    }
    std::sort(maps.begin(), maps.end());
    return maps;
}
std::string spawnLabel(std::size_t index, const openbus::map::MapEntryPoint& entryPoint) {
    return "[" + std::to_string(index) + "] " +
           (entryPoint.name.empty() ? std::string("(unnamed)") : entryPoint.name);
}
std::string environmentValue(const char* name) {
    const char* value = openbus::getEnvironment(name);
    return value == nullptr ? std::string{} : std::string(value);
}

} // namespace

bool RenderLoop::runStartupMenu(const std::filesystem::path& omsiRoot, StartupSelection& selection,
                                GameControlApi* controlApi) {
    const openbus::app::ScopedSwapInterval menuVsync(*framePresenter_, true, vsyncEnabled_);
    imguiEnabled_ = true;
    mainMenuGraphicsOpen_ = false;
    glfwSetInputMode(window_, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    const std::vector<std::filesystem::path> maps = discoverMaps(omsiRoot);
    if (maps.empty()) {
        throw std::runtime_error("No OMSI maps containing global.cfg were found under '" +
                                 pathToUtf8(omsiRoot / "maps") + "'");
    }
    const std::filesystem::path vehiclesDirectory = omsiRoot / "Vehicles";
    vehiclesDirectory_ = vehiclesDirectory;
    {
        TraceScope catalogTrace("startup", "startup.discoverVehicleCatalog");
        vehicleCatalog_ = openbus::config::discoverVehicleCatalog(vehiclesDirectory);
        vehicleDepotCatalog_ = openbus::config::discoverAllVehicleDepots(vehiclesDirectory);
    }
    if (vehicleCatalog_.empty()) {
        throw std::runtime_error("No OMSI .bus files were found under '" +
                                 pathToUtf8(vehiclesDirectory) + "'");
    }
    if (!vehicleDepotCatalog_.empty()) {
        selectedMapDepotIndex_ = std::min(selectedMapDepotIndex_, vehicleDepotCatalog_.size() - 1);
    } else if (mapHofSelectionMode_ == MapHofSelectionMode::Manual) {
        mapHofSelectionMode_ = MapHofSelectionMode::Automatic;
    }

    std::size_t selectedMapIndex = 0;
    const std::string configuredMap = environmentValue("OPENBUS_MAP_PATH");
    if (!configuredMap.empty()) {
        const auto configured =
            std::find_if(maps.begin(), maps.end(), [&](const std::filesystem::path& path) {
                return pathToUtf8(path.filename()) == configuredMap;
            });
        if (configured != maps.end()) {
            selectedMapIndex = static_cast<std::size_t>(configured - maps.begin());
        }
    }

    const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm localTime = {};
#ifdef _WIN32
    localtime_s(&localTime, &now);
#else
    localtime_r(&now, &localTime);
#endif
    int year = localTime.tm_year + 1900;
    int month = localTime.tm_mon + 1;
    int day = localTime.tm_mday;
    int hour = localTime.tm_hour;
    int minute = localTime.tm_min;
    int selectedSpawn = 0;
    std::optional<openbus::map::MapDefinition> selectedDefinition;
    std::string mapLoadError;
    std::future<openbus::map::MapAssetValidationReport> assetValidationRequest;
    std::filesystem::path assetValidationMap;
    std::optional<openbus::map::MapAssetValidationReport> assetValidationReport;
    std::shared_ptr<AssetValidationProgressState> assetValidationProgress;
    std::string assetValidationError;
    bool showAssetValidationWindow = false;
    int selectedAssetFinding = -1;
    bool waitingForInitialMapWindow = false;
    std::optional<TraceScope> initialMapWaitTrace;
    bool restoreSetupDialogSize = false;

    const auto requestAssetValidationCancellation = [&] {
        if (assetValidationProgress) {
            assetValidationProgress->cancelRequested.store(true, std::memory_order_relaxed);
        }
    };

    const auto loadSelectedMap = [&] {
        selectedDefinition.reset();
        selectedSpawn = 0;
        mapLoadError.clear();
        try {
            TraceScope mapTrace("startup", "startup.loadSelectedMapDefinition");
            selectedDefinition = openbus::map::loadMapDefinition(maps[selectedMapIndex]);
            if (selectedDefinition->environment.startDateYyyyMmDd.has_value()) {
                const int startDate = *selectedDefinition->environment.startDateYyyyMmDd;
                year = startDate / 10000;
                month = (startDate / 100) % 100;
                day = startDate % 100;
            }
        } catch (const std::exception& error) {
            mapLoadError = error.what();
            gameLog.Error("Unable to load map '" + pathToUtf8(maps[selectedMapIndex]) +
                          "': " + error.what());
        }
    };
    loadSelectedMap();

    while (!shouldClose()) {
        steamPresence_.runCallbacks();
        glfwPollEvents();
        if (shouldClose()) {
            requestAssetValidationCancellation();
            if (controlApi != nullptr && !selection.controlJobId.empty()) {
                controlApi->complete(selection.controlJobId, false,
                                     "startup menu closed before the scenario became ready");
                selection.controlJobId.clear();
            }
            return false;
        }
        if (assetValidationRequest.valid() &&
            assetValidationRequest.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            try {
                assetValidationReport = assetValidationRequest.get();
                if (!assetValidationReport->complete && !assetValidationReport->cancelled) {
                    gameLog.Warning("Map asset check is incomplete for '" +
                                    pathToUtf8(assetValidationMap) + "'.");
                }
            } catch (const std::exception& error) {
                assetValidationError = error.what();
                gameLog.Error("Map asset check failed for '" + pathToUtf8(assetValidationMap) +
                              "': " + error.what());
            }
        }
        const auto [framebufferWidth, framebufferHeight] = framebufferSize();
        const auto [windowWidth, windowHeight] = windowSize();
        clearUiOnlyFrame(framebufferWidth, framebufferHeight);
        beginUiFrame();

        if (waitingForInitialMapWindow) {
            try {
                const VehiclePlacement& spawn =
                    selection.mapDefinition.entryPoints[selection.spawnEntryPoint].placement;
                updateMapStreaming(spawn.position[0], spawn.position[1]);
                if (initialMapWindowReady()) {
                    if (initialMapWaitTrace.has_value()) {
                        initialMapWaitTrace->finish();
                        initialMapWaitTrace.reset();
                    }
                    ImGui::SetNextWindowSize(openbus::ui::windowSize(480.0F, 120.0F),
                                             ImGuiCond_Always);
                    ImGui::SetNextWindowPos(ImVec2(static_cast<float>(windowWidth) * 0.5F,
                                                   static_cast<float>(windowHeight) * 0.5F),
                                            ImGuiCond_Always, ImVec2(0.5F, 0.5F));
                    ImGui::Begin("OpenBus setup", nullptr,
                                 ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize);
                    ImGui::TextUnformatted("Initial map tiles are ready.");
                    ImGui::End();
                    presentUiOnlyFrame();
                    requestAssetValidationCancellation();
                    return true;
                }
            } catch (const std::exception& error) {
                if (initialMapWaitTrace.has_value()) {
                    initialMapWaitTrace->finish();
                    initialMapWaitTrace.reset();
                }
                waitingForInitialMapWindow = false;
                restoreSetupDialogSize = true;
                mapLoadError = error.what();
                selectedDefinition = selection.mapDefinition;
                if (controlApi != nullptr && !selection.controlJobId.empty()) {
                    controlApi->complete(selection.controlJobId, false, mapLoadError);
                    selection.controlJobId.clear();
                }
                gameLog.Error("Initial map tile loading failed: " + mapLoadError);
            }
            if (waitingForInitialMapWindow) {
                ImGui::SetNextWindowSize(openbus::ui::windowSize(480.0F, 120.0F), ImGuiCond_Always);
                ImGui::SetNextWindowPos(ImVec2(static_cast<float>(windowWidth) * 0.5F,
                                               static_cast<float>(windowHeight) * 0.5F),
                                        ImGuiCond_Always, ImVec2(0.5F, 0.5F));
                ImGui::Begin("OpenBus setup", nullptr,
                             ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize);
                ImGui::TextUnformatted(
                    "Preparing map index, shared textures, and spawn-area assets...");
                ImGui::TextUnformatted("The setup menu will close when the spawn area is ready.");
                ImGui::End();
                presentUiOnlyFrame();
                continue;
            }
        }

        ImGui::SetNextWindowSize(openbus::ui::windowSize(700.0F, 760.0F),
                                 restoreSetupDialogSize ? ImGuiCond_Always : ImGuiCond_Once);
        restoreSetupDialogSize = false;
        ImGui::SetNextWindowPos(
            ImVec2(static_cast<float>(windowWidth) * 0.5F, static_cast<float>(windowHeight) * 0.5F),
            ImGuiCond_Always, ImVec2(0.5F, 0.5F));
        ImGui::Begin("OpenBus setup", nullptr,
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize);
        ImGui::TextUnformatted("Choose where and when to start. Select your bus in the map.");
        ImGui::Spacing();

        ImGui::Spacing();
        const std::string selectedMapName = pathToUtf8(maps[selectedMapIndex].filename());
        if (ImGui::BeginCombo("Map", selectedMapName.c_str())) {
            for (std::size_t index = 0; index < maps.size(); ++index) {
                const std::string label = pathToUtf8(maps[index].filename());
                const bool selected = index == selectedMapIndex;
                if (ImGui::Selectable(label.c_str(), selected) && !selected) {
                    selectedMapIndex = index;
                    loadSelectedMap();
                }
                if (selected) {
                    ImGui::SetItemDefaultFocus();
                }
            }
            ImGui::EndCombo();
        }
        if (selectedDefinition && !selectedDefinition->metadata.description.empty()) {
            ImGui::TextUnformatted("Map description");
            ImGui::BeginChild("Map description content", ImVec2(0.0F, openbus::ui::px(72.0F)),
                              true);
            ImGui::TextWrapped("%s", selectedDefinition->metadata.description.c_str());
            ImGui::EndChild();
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(assetValidationRequest.valid());
        if (ImGui::Button("Check assets")) {
            assetValidationMap = maps[selectedMapIndex];
            assetValidationReport.reset();
            assetValidationError.clear();
            selectedAssetFinding = -1;
            showAssetValidationWindow = true;
            try {
                const auto mapDirectory = assetValidationMap;
                const auto rootDirectory = omsiRoot;
                assetValidationProgress = std::make_shared<AssetValidationProgressState>();
                const auto progressState = assetValidationProgress;
                assetValidationRequest = assetRequestManager_->submit([mapDirectory, rootDirectory,
                                                                       progressState] {
                    openbus::map::MapAssetValidationOptions options;
                    options.onProgress = [progressState](const auto& progress) {
                        std::lock_guard lock(progressState->mutex);
                        progressState->progress = progress;
                    };
                    options.shouldCancel = [progressState] {
                        return progressState->cancelRequested.load(std::memory_order_relaxed);
                    };
                    return openbus::map::validateMapAssets(mapDirectory, rootDirectory, options);
                });
            } catch (const std::exception& error) {
                assetValidationError = error.what();
                gameLog.Error("Could not start map asset check: " + assetValidationError);
            }
        }
        ImGui::EndDisabled();
        ImGui::TextUnformatted("Date");
        ImGui::SetNextItemWidth(openbus::ui::px(125.0F));
        ImGui::InputInt("Year", &year, 1, 1);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(openbus::ui::px(105.0F));
        ImGui::InputInt("Month", &month, 1, 1);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(openbus::ui::px(95.0F));
        ImGui::InputInt("Day", &day, 1, 1);
        ImGui::TextUnformatted("Time (24-hour)");
        ImGui::SetNextItemWidth(openbus::ui::px(105.0F));
        ImGui::InputInt("Hour", &hour, 1, 1);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(openbus::ui::px(105.0F));
        ImGui::InputInt("Minute", &minute, 1, 1);

        if (!mapLoadError.empty()) {
            ImGui::Spacing();
            ImGui::TextWrapped("Unable to load this map: %s", mapLoadError.c_str());
        } else if (selectedDefinition.has_value() && selectedDefinition->entryPoints.empty()) {
            ImGui::Spacing();
            ImGui::TextWrapped("This map does not define any spawn locations.");
        } else if (selectedDefinition.has_value()) {
            const auto& entryPoints = selectedDefinition->entryPoints;
            selectedSpawn = std::clamp(selectedSpawn, 0, static_cast<int>(entryPoints.size()) - 1);
            const std::string currentSpawn =
                spawnLabel(static_cast<std::size_t>(selectedSpawn),
                           entryPoints[static_cast<std::size_t>(selectedSpawn)]);
            if (ImGui::BeginCombo("Spawn location", currentSpawn.c_str())) {
                for (std::size_t index = 0; index < entryPoints.size(); ++index) {
                    const std::string label = spawnLabel(index, entryPoints[index]);
                    const bool selected = static_cast<int>(index) == selectedSpawn;
                    if (ImGui::Selectable(label.c_str(), selected)) {
                        selectedSpawn = static_cast<int>(index);
                    }
                    if (selected) {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }
        }

        const std::chrono::year_month_day selectedDate{
            std::chrono::year{std::clamp(year, 1, 9999)},
            std::chrono::month{static_cast<unsigned>(std::clamp(month, 1, 12))},
            std::chrono::day{static_cast<unsigned>(std::clamp(day, 1, 31))}};
        const bool validDateTime = year >= 1 && year <= 9999 && month >= 1 && month <= 12 &&
                                   day >= 1 && day <= 31 && selectedDate.ok() && hour >= 0 &&
                                   hour < 24 && minute >= 0 && minute < 60;
        const bool canStart = selectedDefinition.has_value() &&
                              !selectedDefinition->entryPoints.empty() && validDateTime;
        if (!validDateTime) {
            ImGui::TextColored(ImVec4(1.0F, 0.45F, 0.35F, 1.0F), "Enter a valid date and time.");
        }
        ImGui::Spacing();
        ImGui::BeginDisabled(!canStart || displayPreviewPending_);
        const auto saveSelection = [&] {
            selection.mapDirectory = maps[selectedMapIndex];
            selection.mapDefinition = std::move(*selectedDefinition);
            selection.initialSimulationBusConfigPath = vehicleCatalog_.front().configurationPath;
            selection.simulationBusConfigCandidates.clear();
            selection.simulationBusConfigCandidates.reserve(vehicleCatalog_.size());
            for (const auto& vehicle : vehicleCatalog_) {
                selection.simulationBusConfigCandidates.push_back(vehicle.configurationPath);
            }
            selection.vehicleSetup = {};
            selection.spawnEntryPoint = static_cast<std::size_t>(selectedSpawn);
            selection.year = year;
            selection.month = month;
            selection.day = day;
            selection.timeSeconds = static_cast<double>(hour * 3600 + minute * 60);
        };
        const auto startSelectedMap = [&] {
            mainMenuGraphicsOpen_ = false;
            try {
                TraceScope mapTrace("startup", "startup.beginInitialMapSceneLoad");
                SetMap(selection.mapDefinition, selection.spawnEntryPoint,
                       openbus::map::selectMapGroundTextureIndex(
                           selection.mapDefinition, environmentValue("OPENBUS_MAP_GROUNDTEX")),
                       omsiRoot, true);
                initialMapWaitTrace.emplace("startup", "startup.waitForInitialMapWindow");
                waitingForInitialMapWindow = true;
                mapLoadError.clear();
            } catch (const std::exception& error) {
                mapLoadError = error.what();
                selectedDefinition = selection.mapDefinition;
                if (controlApi != nullptr && !selection.controlJobId.empty()) {
                    controlApi->complete(selection.controlJobId, false, mapLoadError);
                    selection.controlJobId.clear();
                }
                gameLog.Error("Unable to start map loading: " + mapLoadError);
            }
        };
        if (controlApi != nullptr) {
            if (const auto command = controlApi->takeScenarioRequest(); command.has_value()) {
                const auto& request = std::get<ControlScenarioRequest>(command->payload);
                try {
                    const auto map = std::find_if(
                        maps.begin(), maps.end(), [&](const std::filesystem::path& path) {
                            return pathToUtf8(path.filename()) == request.mapName;
                        });
                    if (map == maps.end()) {
                        throw std::invalid_argument(
                            "requested map is not in the discovered map catalog");
                    }
                    selectedMapIndex = static_cast<std::size_t>(map - maps.begin());
                    loadSelectedMap();
                    if (!selectedDefinition || selectedDefinition->entryPoints.empty()) {
                        throw std::invalid_argument(
                            "requested map has no valid definition or spawn entry points");
                    }

                    const std::filesystem::path requestedBus =
                        std::filesystem::weakly_canonical(omsiRoot / request.busConfiguration);
                    const auto bus =
                        std::find_if(vehicleCatalog_.begin(), vehicleCatalog_.end(),
                                     [&](const openbus::config::VehicleCatalogEntry& entry) {
                                         return std::filesystem::weakly_canonical(
                                                    entry.configurationPath) == requestedBus;
                                     });
                    if (bus == vehicleCatalog_.end()) {
                        throw std::invalid_argument(
                            "requested bus configuration is not in the discovered vehicle catalog");
                    }

                    if (!request.spawnEntryPoint.empty()) {
                        const auto spawn =
                            std::find_if(selectedDefinition->entryPoints.begin(),
                                         selectedDefinition->entryPoints.end(),
                                         [&](const openbus::map::MapEntryPoint& entry) {
                                             return entry.name == request.spawnEntryPoint;
                                         });
                        if (spawn == selectedDefinition->entryPoints.end()) {
                            throw std::invalid_argument(
                                "requested spawn entry point was not found on the map");
                        }
                        selectedSpawn =
                            static_cast<int>(spawn - selectedDefinition->entryPoints.begin());
                    } else {
                        selectedSpawn = static_cast<int>(
                            openbus::map::selectMapSpawnPoint(*selectedDefinition, {}));
                    }

                    year = request.year;
                    month = request.month;
                    day = request.day;
                    hour = static_cast<int>(request.timeSeconds / 3600.0);
                    minute = static_cast<int>(std::fmod(request.timeSeconds, 3600.0) / 60.0);
                    saveSelection();
                    selection.initialSimulationBusConfigPath = bus->configurationPath;
                    selection.simulationBusConfigCandidates = {bus->configurationPath};
                    if (!request.hofConfigurationPath.empty()) {
                        selection.vehicleSetup.depotPath = request.hofConfigurationPath;
                        selection.vehicleSetup.depotName =
                            pathToUtf8(request.hofConfigurationPath.stem());
                    }
                    selection.controlJobId = command->jobId;
                    selection.spawnInBus = request.spawnInBus;
                    selection.timeSeconds = request.timeSeconds;
                    startSelectedMap();
                    if (!mapLoadError.empty()) {
                        controlApi->complete(command->jobId, false, mapLoadError);
                        selection.controlJobId.clear();
                    }
                } catch (const std::exception& error) {
                    controlApi->complete(command->jobId, false, error.what());
                    mapLoadError = error.what();
                    gameLog.Error("Unable to apply HTTP scenario request: " + mapLoadError);
                }
            }
        }
        bool controlScenarioStarted = false;
        if (controlApi != nullptr && !selection.controlJobId.empty()) {
            controlScenarioStarted = mapLoadError.empty();
        }
        if (!controlScenarioStarted &&
            ImGui::Button("Start map", ImVec2(-1.0F, openbus::ui::px(42.0F)))) {
            saveSelection();
            startSelectedMap();
        }
        ImGui::EndDisabled();
        if (ImGui::Button("Graphics settings", ImVec2(-1.0F, openbus::ui::px(36.0F)))) {
            mainMenuGraphicsOpen_ = true;
        }
        ImGui::End();

        if (showAssetValidationWindow) {
            ImGui::SetNextWindowSize(openbus::ui::windowSize(760.0F, 600.0F),
                                     ImGuiCond_FirstUseEver);
            if (ImGui::Begin("Map asset check", &showAssetValidationWindow)) {
                ImGui::Text("Map: %s", pathToUtf8(assetValidationMap).c_str());
                if (assetValidationRequest.valid()) {
                    openbus::map::MapAssetValidationProgress progress;
                    if (assetValidationProgress) {
                        std::lock_guard lock(assetValidationProgress->mutex);
                        progress = assetValidationProgress->progress;
                    }
                    ImGui::Text("%s", progress.phase.empty() ? "Checking map assets..."
                                                             : progress.phase.c_str());
                    if (progress.total > 0) {
                        const float fraction = std::clamp(static_cast<float>(progress.completed) /
                                                              static_cast<float>(progress.total),
                                                          0.0F, 1.0F);
                        ImGui::ProgressBar(fraction, ImVec2(-1.0F, 0.0F));
                    } else if (progress.completed > 0) {
                        ImGui::Text("Processed %zu items", progress.completed);
                    }
                    ImGui::SameLine();
                    const bool cancelRequested =
                        assetValidationProgress &&
                        assetValidationProgress->cancelRequested.load(std::memory_order_relaxed);
                    ImGui::BeginDisabled(cancelRequested);
                    if (ImGui::Button(cancelRequested ? "Cancelling..." : "Cancel scan")) {
                        requestAssetValidationCancellation();
                    }
                    ImGui::EndDisabled();
                } else if (!assetValidationError.empty()) {
                    ImGui::TextColored(ImVec4(1.0F, 0.4F, 0.3F, 1.0F), "Check failed");
                    ImGui::TextWrapped("%s", assetValidationError.c_str());
                } else if (assetValidationReport.has_value()) {
                    const auto& report = *assetValidationReport;
                    ImGui::Text("Scanned %zu base tiles, %zu independent Chrono tiles, "
                                "%zu combined Chrono tiles, and %zu timetable dates.",
                                report.tilesScanned, report.chronoTilesScanned,
                                report.chronoCombinedTilesScanned,
                                report.chronoTimetableDatesScanned);
                    if (report.cancelled) {
                        ImGui::TextColored(ImVec4(1.0F, 0.75F, 0.25F, 1.0F),
                                           "Cancelled: results are partial.");
                        ImGui::Text("%zu finding(s) collected before cancellation.",
                                    report.findings.size());
                    } else if (report.complete) {
                        ImGui::TextColored(ImVec4(0.35F, 0.85F, 0.4F, 1.0F),
                                           "Scan complete: %zu finding(s).",
                                           report.findings.size());
                    } else {
                        ImGui::TextColored(
                            ImVec4(1.0F, 0.75F, 0.25F, 1.0F),
                            "INCOMPLETE: a clean result does not certify full OMSI coverage.");
                        ImGui::Text("%zu finding(s).", report.findings.size());
                    }

                    std::map<std::string, std::size_t> findingCounts;
                    for (const auto& finding : report.findings) {
                        ++findingCounts[finding.category];
                    }
                    for (const auto& [category, count] : findingCounts) {
                        ImGui::SameLine();
                        ImGui::Text("%s: %zu", category.c_str(), count);
                    }

                    const int findingCount = static_cast<int>(
                        std::min(report.findings.size(),
                                 static_cast<std::size_t>((std::numeric_limits<int>::max)())));
                    ImGui::BeginChild("asset-check-findings",
                                      ImVec2(0.0F, openbus::ui::px(-150.0F)), true);
                    ImGuiListClipper clipper;
                    clipper.Begin(findingCount);
                    while (clipper.Step()) {
                        for (int index = clipper.DisplayStart; index < clipper.DisplayEnd;
                             ++index) {
                            const auto& finding = report.findings[static_cast<std::size_t>(index)];
                            const std::string label =
                                std::string(finding.unsupported ? "UNSUPPORTED " : "") +
                                finding.category + ": " +
                                (finding.reference.empty() ? finding.detail : finding.reference);
                            if (ImGui::Selectable(label.c_str(), selectedAssetFinding == index)) {
                                selectedAssetFinding = index;
                            }
                        }
                    }
                    ImGui::EndChild();
                    if (selectedAssetFinding >= 0 &&
                        static_cast<std::size_t>(selectedAssetFinding) < report.findings.size()) {
                        const auto& finding =
                            report.findings[static_cast<std::size_t>(selectedAssetFinding)];
                        if (finding.unsupported) {
                            ImGui::TextColored(ImVec4(1.0F, 0.75F, 0.25F, 1.0F),
                                               "UNSUPPORTED BY OPENBUS");
                        }
                        ImGui::TextWrapped("%s", finding.detail.c_str());
                        if (!finding.reference.empty()) {
                            ImGui::TextWrapped("Reference: %s", finding.reference.c_str());
                        }
                        ImGui::TextWrapped("Source: %s", pathToUtf8(finding.source).c_str());
                        if (!finding.context.empty()) {
                            ImGui::TextWrapped("Context: %s", pathToUtf8(finding.context).c_str());
                        }
                    }
                } else {
                    ImGui::TextWrapped(
                        "Select a map and click Check assets. This scan does not yet cover every "
                        "OMSI format; the README lists known unsupported content.");
                }
                if (ImGui::TreeNode("Known OpenBus support gaps")) {
                    ImGui::BulletText(
                        "Animated or skinned .x content, complete .sli semantics, cross-tile "
                        "repeater and attachment behavior, and scenery scripting are partial.");
                    ImGui::BulletText(
                        "Water rendering, dynamic terrain and lightmaps, and tile or seasonal "
                        "ground-texture rendering are not implemented.");
                    ImGui::BulletText(
                        "Chrono and timetable parity is incomplete; the checker also misses some "
                        "runtime repaint/free-texture variants, sound directives, and audio "
                        "formats beyond WAV.");
                    ImGui::TextWrapped(
                        "Unknown sections retained from global.cfg and tile files are shown as "
                        "UNSUPPORTED findings. This does not discover every unsupported "
                        "reference or certify complete OMSI compatibility. See the README for "
                        "the detailed support notes.");
                    ImGui::TreePop();
                }
            }
            ImGui::End();
        }
        if (!showAssetValidationWindow && assetValidationRequest.valid()) {
            requestAssetValidationCancellation();
        }
        drawPauseMenuUi();
        presentUiOnlyFrame();
    }
    mainMenuGraphicsOpen_ = false;
    requestAssetValidationCancellation();
    return false;
}
