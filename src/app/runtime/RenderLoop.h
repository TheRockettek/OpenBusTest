#pragma once

#include "app/BenchmarkGpuPass.h"
#include "core/BusTypes.h"
#include "app/AdaptiveReflectionQuality.h"
#include "app/runtime/FrameTiming.h"
#include "app/runtime/ScriptTickScheduler.h"
#include "app/weather/MetarStationUi.h"
#include "app/vehicle/AiSpotlightScheduler.h"
#include "app/traffic/PassengerNetwork.h"
#include "app/traffic/PassengerApproach.h"
#include "app/traffic/PlayerTimetableController.h"
#include "app/traffic/ReflectionTrafficViews.h"
#include "app/traffic/TrafficFleet.h"
#include "app/traffic/TrafficDebugDirection.h"
#include "render/camera/CameraMath.h"
#include "render/camera/PaniniProjection.h"
#include "render/motion/MotionData.h"
#include "render/camera/SpotlightShadowCamera.h"
#include "render/camera/DirectionalShadowCamera.h"
#include "render/ReflectionSettings.h"
#include "map/MapConfigLoader.h"
#include "map/traffic/MapRailConsistRuntime.h"
#include "map/traffic/MapRailVehicleRuntime.h"
#include "map/traffic/MapTrafficRuntime.h"
#include "input/MouseInteraction.h"
#include "render/human/HumanGait.h"
#include "render/PrimitiveVertex.h"
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "render/diligent/DiligentColorPresent.h"
#endif
#include "audio/SoundEngine.h"
#include "config/VehicleConfigLoader.h"
#include "config/VehicleCatalog.h"
#include "config/WeatherPresetLoader.h"
#include "app/vehicle/BusOverrides.h"
#include "app/vehicle/VehiclePreferences.h"
#include "core/Viewpoint.h"
#include "core/Variables.h"
#include "core/ActiveMetarStations.h"
#include "core/GraphicsPreferences.h"
#include "core/MapGeoAnchor.h"
#include "core/WeatherSelection.h"
#include "physics/BusSimulation.h"
#include "physics/World.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <unordered_map>
#include <unordered_set>
#include <vector>

struct GLFWmonitor;

struct GLFWwindow;
struct GLFWcursor;
struct Vehicle;

namespace openbus::rendering {
class AssetRequestManager;
class MapRenderer;
class RendererFramePresenter;
struct HumanTrafficRenderSource;
} // namespace openbus::rendering

namespace openbus::app {
class MapTrafficWorker;
class SteamPresence;
struct DiligentMapSceneryUpdate;
} // namespace openbus::app

namespace openbus::app {
class GameControlApi;
}

enum class AssetLoadingMode {
    Eager,
    Deferred,
};

struct ModelLoadingPolicy {
    AssetLoadingMode modelMode = AssetLoadingMode::Deferred;
    AssetLoadingMode textureMode = AssetLoadingMode::Deferred;
};

struct VehicleSetupOptions {
    std::unordered_map<std::string, std::string> ctcTextureReplacements;
    std::unordered_map<std::string, float> appearanceVariableReplacements;
    std::string appearanceKey;
    std::optional<std::string> vehicleNumber;
    std::optional<std::string> registration;
    std::filesystem::path vehicleConfigurationPath;
    std::optional<double> initialOdometerMetres;
    std::filesystem::path depotPath;
    std::string depotName;
    std::shared_ptr<const openbus::app::BusOverrideRecord> busOverride;
};

enum class RenderBenchmarkPhase {
    Baseline,
    CameraCycle,
    ThirdPersonZoom,
    DrivingControls,
    DashboardInteraction,
};

struct RenderBenchmarkInput {
    double throttle = 0.0;
    double steering = 0.0;
    double brake = 0.0;
};

struct RenderBenchmarkCommandCounts {
    std::array<std::uint32_t, 8> drawCalls = {};
    std::uint32_t pipelineSets = 0;
    std::uint32_t shaderCommits = 0;
    std::uint32_t vertexBufferSets = 0;
};

struct StartupSelection {
    std::filesystem::path mapDirectory;
    openbus::map::MapDefinition mapDefinition;
    std::filesystem::path initialSimulationBusConfigPath;
    std::vector<std::filesystem::path> simulationBusConfigCandidates;
    VehicleSetupOptions vehicleSetup;
    std::size_t spawnEntryPoint = 0;
    std::string controlJobId;
    bool spawnInBus = false;
    int year = 0;
    int month = 0;
    int day = 0;
    double timeSeconds = 0.0;
};

struct SpawnBusRequest {
    std::filesystem::path configurationPath;
    VehiclePlacement placement;
    VehicleSetupOptions setupOptions;
    bool spawnInBus = true;
    using TimetableSelection = openbus::app::PlayerTimetableSelection;
};

struct SpawnTramRequest {
    std::string configurationPath;
};

struct MapCalendarRequest {
    int year = 0;
    int month = 0;
    int day = 0;
    double timeSeconds = 0.0;
};

enum class MapHofSelectionMode { Automatic, None, Manual };

struct TrafficSplineDebugLabel {
    int splineId = 0;
    int pathTypeCode = 0;
    std::array<double, 3> position = {};
    bool hasBidirectionalPath = false;
    std::size_t pathIndex = 0;
    double priority = 128.0;
    std::string groupOverrides;
};

class RenderLoop {
  public:
    RenderLoop(int width, int height, const char* title,
               openbus::app::SteamPresence& steamPresence);
    ~RenderLoop();

    RenderLoop(const RenderLoop&) = delete;
    RenderLoop& operator=(const RenderLoop&) = delete;

    bool shouldClose() const;
    void updateOnFoot(const World& world, double elapsedSeconds);
    std::array<double, 3> streamingPosition(const BusSimulation& simulation) const;
    void requestClose();
    std::array<int, 2> windowSize() const;
    std::array<int, 2> framebufferSize() const;
    RenderBenchmarkInput setBenchmarkFrame(RenderBenchmarkPhase phase, int frameInPhase,
                                           int phaseFrameCount);
    [[nodiscard]] bool benchmarkGpuTimingSupported() const noexcept;
    [[nodiscard]] std::uint64_t benchmarkLastFrameId() const noexcept {
        return diligentFrameId_;
    }
    // Bracket scene drawing inside beginFrame/endFrame; consuming a sample waits for the GPU.
    void beginBenchmarkGpuFrameTiming();
    void endBenchmarkGpuFrameTiming();
    [[nodiscard]] double consumeBenchmarkGpuFrameTimeMilliseconds();
    void setBenchmarkGpuPassTimingEnabled(bool enabled);
    [[nodiscard]] bool tryBeginBenchmarkGpuPassTiming(std::size_t tag);
    void endBenchmarkGpuPassTiming();
    bool cancelBenchmarkGpuPassTiming() noexcept;
    [[nodiscard]] openbus::app::BenchmarkGpuPassTimingCounts
    benchmarkGpuPassTimingCounts(openbus::app::BenchmarkGpuPass pass) const;
    [[nodiscard]] bool tryBeginAsyncBenchmarkGpuFrameTiming(std::size_t tag);
    [[nodiscard]] bool finishAsyncBenchmarkGpuFrameTiming();
    [[nodiscard]] std::vector<std::pair<std::size_t, double>>
    collectAsyncBenchmarkGpuFrameTimings();
    [[nodiscard]] std::size_t pendingAsyncBenchmarkGpuFrameTimings() const;
    [[nodiscard]] RenderBenchmarkCommandCounts benchmarkCommandCounts() const;
    bool benchmarkClickTargetFound() const;
    Vehicle* AddVehicle(const std::filesystem::path& vehicleConfigPath,
                        const std::filesystem::path& modelConfigPath,
                        const VehiclePlacement& placement, ModelLoadingPolicy loadingPolicy = {},
                        bool isAiVehicle = false, VehicleSetupOptions setupOptions = {},
                        bool configurePlayerView = true);
    void RemoveCoupledVehicle(Vehicle* vehicle);
    bool AddTrafficVehicle(
        int splineId, int pathTypeCode, const std::filesystem::path& busConfigPath,
        std::optional<std::string> driverModelPath, double speedMetersPerSecond,
        ModelLoadingPolicy loadingPolicy = {}, bool isBus = false, std::size_t laneSelector = 0,
        std::size_t routeSeed = 1, std::vector<double> scheduledDepartureMinutes = {},
        std::optional<std::size_t> unscheduledGroupIndex = std::nullopt, int defaultVehicleType = 0,
        std::vector<int> requiredRouteSplineIds = {},
        std::vector<std::optional<std::size_t>> requiredSceneryPathSequence = {},
        bool stopAtRequiredSequenceEnd = false,
        bool allowIntermediarySegmentsBetweenRequired = false,
        bool allowReverseTraversalForRequired = false,
        std::vector<openbus::map::MapTrafficPassengerStop> passengerStops = {},
        std::string timetableLineName = {}, std::string timetableDestinationName = {},
        std::optional<std::size_t> trafficRuleGroupIndex = std::nullopt,
        bool registerPassengerRouteOnly = false,
        std::optional<std::size_t> passengerRouteIndex = std::nullopt,
        std::size_t* registeredPassengerRouteIndex = nullptr,
        bool requireActiveTileSpawnCandidate = false,
        std::vector<int> scheduledDepartureProfileIndices = {},
        std::shared_ptr<const std::vector<openbus::map::MapAiTimetableProfile>> timetableProfiles =
            {},
        std::string timetableKey = {}, std::string timetableTripName = {});
    void RegisterPlayerTimetableRoutes(const openbus::map::MapAiTrafficData& traffic,
                                       double scheduledHumanScale);
    void RegisterAiRailTraffic(const openbus::map::MapAiTrafficData& traffic);
    std::optional<std::size_t> playerTimetableRouteIndex(const std::string& key) const;
    int trafficVehicleType(const std::filesystem::path& vehicleConfigPath,
                           int defaultVehicleType) const;
    double trafficMinimumTurnRadius(const std::filesystem::path& vehicleConfigPath,
                                    bool isBus) const;
    void SetMapCalendar(int year, int month, int day, double timeSeconds,
                        double simulationTime = 0.0);
    MapCalendarRequest currentMapCalendar() const;
    void ResetMapClockEpoch(double simulationTime);
    void ResetMapClockEpoch(double previousSimulationTime, double newSimulationTime);
    void invalidateTemporalHistory();
    void SetMapTrafficStartHour(double startHour);
    void SetMapTrafficSpawnInView(bool enabled);
    bool AddHumanTrafficActor(int splineId, const std::filesystem::path& humanConfigPath,
                              double feetDistanceMeters, double heightMeters,
                              double walkStrideLengthMeters, double speedMetersPerSecond,
                              double startDistanceMeters, double centerX, double centerY,
                              double maximumDistanceMeters);
    void SetScheduledPassengerHumanModels(std::vector<std::filesystem::path> humanConfigPaths);
    void SetMapTrafficPopulation(
        std::size_t roadVehicleCount, std::size_t busCount,
        std::vector<openbus::map::MapAiRoadTrafficGroupPopulation> roadGroupPopulations = {},
        bool useGroupRoadPopulation = false);
    void SetHumanTrafficPopulation(std::size_t count);
    std::vector<int> trafficSplineIds(int pathTypeCode) const;
    std::vector<openbus::map::MapTrafficLaneStart>
    trafficLanesForTimetableEntry(int splineId, std::optional<std::size_t> sceneryPathIndex) const;
    std::optional<openbus::map::MapTrafficLaneConnectionGap>
    trafficLaneConnectionGap(int fromSplineId, std::optional<std::size_t> fromPathIndex,
                             int toSplineId, std::optional<std::size_t> toPathIndex) const;
    std::vector<openbus::map::MapTrafficLaneStart> trafficEntryLanes() const;
    std::optional<openbus::map::MapTrafficLaneStart>
    selectTrafficEntryLane(openbus::map::MapTrafficVehicleFilter vehicle,
                           std::size_t selectionSeed) const;
    std::vector<openbus::map::MapTrafficLaneStart> trafficSpawnLanes() const;
    std::optional<openbus::map::MapTrafficLaneStart>
    selectTrafficSpawnLane(openbus::map::MapTrafficVehicleFilter vehicle,
                           std::size_t selectionSeed) const;
    std::vector<int> trafficRouteStartSplineIds(int pathTypeCode) const;
    std::vector<openbus::map::MapTrafficRouteRequirement> trafficRouteSegments(
        int splineId, int pathTypeCode, std::size_t laneSelector = 0,
        double minimumTurnRadiusMeters = 0.0, std::size_t routeSeed = 0,
        const std::vector<int>& requiredSplineSequence = {},
        openbus::map::MapTrafficVehicleFilter vehicle = {},
        const std::vector<std::optional<std::size_t>>& requiredSceneryPathSequence = {},
        bool stopAtRequiredSequenceEnd = false,
        bool allowIntermediarySegmentsBetweenRequired = false,
        bool allowReverseTraversalForRequired = false) const;
    std::size_t trafficVehicleCount() const;
    std::size_t passengerRouteCount() const noexcept;
    std::size_t waitingPassengerCount() const noexcept;
    std::size_t playerTimetableLineCount() const noexcept;
    std::size_t playerTimetableCourseCount() const noexcept;
    std::size_t playerTimetableTripCount() const noexcept;
    std::string selectedPlayerTimetableLine() const;
    std::vector<openbus::app::PlayerTimetableCatalogLine> playerTimetableCatalog() const;
    void RefreshPlayerTimetableCatalog();
    void SetWeather(int precipitationType, double precipitationRate);
    void SetWeather(int precipitationType, double precipitationRate, double temperatureCelsius,
                    double absoluteHumidityGramsPerCubicMeter);
    void SetWeather(const openbus::WeatherState& weather);
    // Use for runtime requests; SetWeather remains immediate for startup configuration.
    void TransitionWeather(const openbus::WeatherState& weather);
    openbus::WeatherState currentWeather() const;
    void EnableMetarRefresh(const std::string& station,
                            const openbus::WeatherState& initialWeather);
    void SetAutoClutch(bool enabled);
    void ConfigureDayNight(double latitudeDegrees);
    void SetMapGeoAnchor(const std::optional<openbus::MapGeoAnchor>& anchor);
    void SetSunAltitude(double altitudeDegrees);
    bool selectDriverViewForControl(int driverViewIndex);
    void setPausedForControl(bool paused);
    void setPlayerControlsForControl(double steering, double throttle, double brake);
    void releasePlayerControlsForControl();
    void setPlayerEngineKeyForControl(bool pressed);
    void togglePlayerCockpitKeyForControl();
    void selectPlayerTimetableForControl(const std::string& line, std::size_t courseIndex,
                                         std::size_t tripIndex);

    void SetPlayerVehicle(Vehicle* vehicle);
    void SetParkedPlayerBus(Vehicle* vehicle);
    void SetPlayerTimetableSelection(std::optional<SpawnBusRequest::TimetableSelection> selection);
    bool runStartupMenu(const std::filesystem::path& omsiRoot, StartupSelection& selection,
                        openbus::app::GameControlApi* controlApi = nullptr);
    void SetNoBusSpawnPoint(const VehiclePlacement& placement);
    std::optional<SpawnBusRequest> consumeSpawnBusRequest();
    bool consumeEnterMapBusRequest();
    bool consumeLeaveMapBusRequest();
    std::optional<VehiclePlacement> consumeMapBusTeleportRequest();
    bool consumeRemovePlayerBusRequest();
    std::optional<MapCalendarRequest> consumeMapCalendarRequest();
    bool consumeQuitToMenuRequest();
    std::optional<SpawnTramRequest> consumeSpawnTramRequest();
    void SpawnPlayerTram(const std::string& configurationPath);
    void SetPlayerTramDriving(bool driving);
    void ResetForStartupMenu();
    void RemovePlayerVehicle();
    void SetMap(const openbus::map::MapDefinition& map, std::size_t spawnEntryPointIndex,
                std::size_t groundTextureIndex, const std::filesystem::path& omsiRoot,
                bool prepareInitialWindowAsync = false);
    void showStartupStatus(const std::string& status);
    void updateMapStreaming(double worldX, double worldY);
    [[nodiscard]] int activeMapTileRadius() const noexcept;
    bool initialMapWindowReady() const noexcept;
    void updateMapPoleStates(const std::vector<MapPoleState>& states);
    std::vector<std::pair<int, int>> loadedMapTiles() const;
    std::vector<std::pair<int, int>> activeMapTiles() const;

    void beginFrame(double fixedTimeStep = -1.0);
    bool isPaused() const noexcept {
        return paused_;
    }
    void updatePlayerVariables(BusSimulation& simulation, double throttle, double steering,
                               double brake);
    void updatePostPhysicsVariables(BusSimulation& simulation);
    void draw(const BusSimulation& simulation, const World& world);
    void endFrame();
    void captureViews(const BusSimulation& simulation, const World& world,
                      const std::filesystem::path& directory);
    bool consumeCaptureRequest();
    bool consumeRaisePlayerRequest();
    bool isCaptureReady() const;
    void SetSpawnBusError(std::string error);
    double throttle() const;
    double steering() const;
    double brake() const;
    double physicsThrottle() const;
    double physicsWheelTorque() const;
    double physicsSteering() const;
    std::vector<double> physicsWheelBrakeForces(std::size_t axleCount) const;
    void physicsWheelBrakeForces(std::size_t axleCount, std::vector<double>& forces) const;
    std::vector<double> physicsWheelBrakeForces(const Vehicle& vehicle,
                                                std::size_t axleCount) const;
    void physicsWheelBrakeForces(const Vehicle& vehicle, std::size_t axleCount,
                                 std::vector<double>& forces) const;
    std::vector<double> physicsAxleSpringFactors(std::size_t axleCount) const;
    void physicsAxleSpringFactors(std::size_t axleCount, std::vector<double>& factors) const;
    std::vector<double> physicsAxleSpringFactors(const Vehicle& vehicle,
                                                 std::size_t axleCount) const;
    void physicsAxleSpringFactors(const Vehicle& vehicle, std::size_t axleCount,
                                  std::vector<double>& factors) const;

  private:
    struct LightDebugSource {
        enum class Kind : std::uint8_t { VehicleSpotlight, Enhanced, Interior, Scenery };
        Kind kind = Kind::VehicleSpotlight;
        std::array<double, 3> position = {};
        std::array<double, 3> direction = {};
        double range = 0.0;
        double outerAngleDegrees = 0.0;
        bool hasDirection = false;
        bool active = true;
        std::string label;
    };
    struct BusOverrideWorldGizmoDelta {
        std::array<double, 3> translation = {};
        std::array<double, 3> rotationDegrees = {};
    };

    static void scrollCallback(GLFWwindow* window, double xOffset, double yOffset);
    bool isExteriorView() const;
    void updateNonPlayerSoundListenerGain();
    const VehicleCamera* currentVehicleCamera() const;
    void selectVehicleCamera(int direction);
    bool selectDriverCameraView(int driverViewIndex);
    void setFreeCameraEnabled(bool enabled);
    void updateScripts();
    void logDiagnosticVariables() const;
    void logDrivetrainDiagnosticVariables() const;
    double currentFieldOfView() const;
    double mapTrafficElapsedSeconds(double simulationTime) const;
    void refreshPassengerWaitingPositions();
    void cancelMovingPlayerPassengerService(const BusSimulation& simulation);
    void updatePlayerPassengerService(BusSimulation& simulation);
    void updatePassengerServiceTraffic(BusSimulation& simulation);
    void updatePassengerMass(BusSimulation& simulation);
    void updatePassengerCoinAnimations(BusSimulation& simulation);
    void updateTrafficWheelAnimations();
    std::optional<openbus::map::MapTrafficPose> passengerQueuePose(int stopId,
                                                                   std::size_t queueSlot) const;
    std::optional<openbus::map::MapTrafficPose>
    passengerQueuePose(int stopId, const openbus::app::WaitingPassenger& passenger) const;
    void rebaseMapTrafficClock(double previousSimulationTime, double newSimulationTime,
                               double newStartHour);
    void drawOnFootUi();
    void drawPlayerTimetableUi();
    void drawPlayerTimetableSelectionUi();
    void drawPauseMenuUi();
    void drawGraphicsSettingsUi(bool graphicsSettingsOnly);
    void drawWeatherMenuUi();
    void beginUiFrame(bool manageMouseCursor = true);
    void clearUiOnlyFrame(int framebufferWidth, int framebufferHeight);
    void presentUiOnlyFrame();
    void previewDisplaySettings();
    void revertDisplaySettingsPreview();
    void drawDebugMenuUi();
    void drawMirrorDebugUi();
    void drawBusOverridesUi(const BusSimulation& simulation,
                            const openbus::rendering::Matrix4& viewProjection,
                            const openbus::rendering::PaniniProjection* panini = nullptr);
    BusOverrideWorldGizmoDelta
    drawBusOverrideWorldGizmo(const openbus::rendering::Matrix4& viewProjection,
                              const std::string& itemId, const std::array<double, 3>& anchor,
                              const std::array<std::array<double, 3>, 3>& axes, int mode,
                              std::array<bool, 3> rotationAxes, bool editable,
                              const openbus::rendering::PaniniProjection* panini = nullptr);
    void openBusOverridesEditor();
    void closeBusOverridesEditor(bool resumeGame);
    openbus::app::BusOverrideIdentity busOverrideIdentity(const Vehicle& vehicle) const;
    void applyBusOverrideCameras(const openbus::app::BusOverrideRecord& record);
    void applyCurrentBusOverrides();
    void saveBusOverridesDraft();
    void revertBusOverridesDraft();
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    void initializeDiligentBackend();
    void drawDiligentDebugOverlays(const BusSimulation& simulation, const World& world,
                                   const openbus::rendering::Matrix4& view,
                                   const openbus::rendering::Matrix4& viewProjection,
                                   const std::vector<LightDebugSource>& lightSources,
                                   const std::array<double, 3>& sunDirection,
                                   double ambientIntensity, double diffuseIntensity,
                                   const openbus::rendering::PaniniProjection* panini);
#endif
    void shutdownRendererBackend();
    void prepareDiligentSceneAssets(const BusSimulation& simulation);
    void prepareDiligentHumanAssets();
    void drawDiligentScene(const BusSimulation& simulation, const World& world);
    openbus::rendering::Matrix4 buildCameraViewMatrix(const BusSimulation& simulation,
                                                      const BodyPose& chassis) const;
    void setPausedState(bool paused);
    void applyPlayerTripAiPolicy(const openbus::map::MapAiTimetableCourseTrip& trip,
                                 bool additionalBus);
    void clearPlayerTripAiPolicy();
    void advancePlayerTimetableTrip();
    void loadMapVehicleOptions();
    void updateAutomaticMapHofSelection();
    bool mapBusIsNearby() const;
    void restoreMapVehiclePreference();
    void persistMapVehiclePreference();
    void persistPlayerOdometer(bool force = false);

    openbus::app::SteamPresence& steamPresence_;
    GLFWwindow* window_;
    std::unique_ptr<openbus::rendering::RendererFramePresenter> framePresenter_;
    bool benchmarkGpuPassTimingEnabled_ = false;
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    openbus::rendering::DiligentDebugView diligentDebugView_ =
        openbus::rendering::DiligentDebugView::None;
#endif
    bool vsyncEnabled_ = true;
    openbus::core::GraphicsPreferencesFile graphicsPreferences_;
    openbus::core::GraphicsPreferences graphicsPreferencesBaseline_;
    openbus::core::GraphicsPreferences activeGraphicsPreferences_;
    std::optional<int> sceneryLightLimitOverride_;
    openbus::core::GraphicsPreferences displayPreviewPreviousPreferences_;
    bool displayPreviewPending_ = false;
    double displayPreviewDeadline_ = 0.0;
    int displayPreviewPreviousX_ = 0;
    int displayPreviewPreviousY_ = 0;
    int displayPreviewPreviousWidth_ = 0;
    int displayPreviewPreviousHeight_ = 0;
    int displayPreviewPreviousRefreshRate_ = 0;
    bool displayPreviewPreviousDecorated_ = true;
    GLFWmonitor* displayPreviewPreviousMonitor_ = nullptr;
    std::string displayPreviewError_;
    std::filesystem::path graphicsPreferencesPath_;
    std::string graphicsPreferencesError_;
    bool graphicsPreferencesLoaded_ = false;
    bool pendingGraphicsPreferencesApply_ = false;
    float maximumTextureAnisotropy_ = 1.0F;
    float appliedTextureAnisotropy_ = 1.0F;
    bool textureAnisotropySupported_ = false;
    bool imguiEnabled_ = false;
    bool gameKeyboardInputCaptured_ = false;
    bool gameMouseInputCaptured_ = false;
    bool spawnBusRequestPending_ = false;
    bool spawnTramRequestPending_ = false;
    bool enterMapBusRequestPending_ = false;
    bool leaveMapBusRequestPending_ = false;
    std::optional<VehiclePlacement> mapBusTeleportRequestPending_;
    bool removePlayerBusRequestPending_ = false;
    bool openSpawnPopup_ = false;
    bool openPlayerTimetablePopup_ = false;
    bool pauseMenuOpen_ = false;
    bool mainMenuGraphicsOpen_ = false;
    bool debugMenuOpen_ = false;
    bool mirrorDebugView_ = false;
    bool debugCalendarInitialized_ = false;
    bool debugFastMapClock_ = false;
    openbus::WeatherSelection weatherSelection_;
    openbus::ActiveMetarStations activeMetarStations_;
    std::vector<openbus::MetarStation> weatherStations_;
    std::vector<openbus::MetarStation> recentWeatherStations_;
    bool recentWeatherStationsAvailable_ = false;
    bool weatherStationsLoaded_ = false;
    std::string weatherStationError_;
    std::size_t selectedWeatherPreset_ = 0;
    std::filesystem::path weatherPresetRoot_;
    std::vector<openbus::config::WeatherPresetFile> weatherPresets_;
    bool weatherPresetsLoaded_ = false;
    std::string weatherPresetError_;
    openbus::MetarStationPicker weatherStationPicker_;
    std::string weatherUiMessage_;
    bool weatherUiError_ = false;
    openbus::WeatherState customWeatherDraft_;
    std::string customWeatherError_;
    bool quitToMenuRequested_ = false;
    std::optional<MapCalendarRequest> mapCalendarRequestPending_;
    int debugCalendarYear_ = 0;
    int debugCalendarMonth_ = 1;
    int debugCalendarDay_ = 1;
    int debugCalendarHour_ = 12;
    int debugCalendarMinute_ = 0;
    std::string spawnBusError_;
    std::string playerTramError_;
    std::array<char, 512> tramConfigurationPathInput_{};
    std::vector<openbus::config::VehicleCatalogEntry> vehicleCatalog_;
    std::filesystem::path vehiclesDirectory_;
    std::size_t selectedMapVehicleIndex_ = 0;
    std::array<char, 256> mapVehicleSearchInput_{};
    std::vector<openbus::map::MapEntryPoint> mapEntryPoints_;
    std::size_t selectedMapSpawnEntryPointIndex_ = 0;
    bool mapSpawnInBus_ = true;
    std::optional<std::size_t> loadedMapVehicleIndex_;
    std::optional<VehicleConfig> mapVehicleConfig_;
    std::vector<openbus::config::VehicleAppearance> mapVehicleAppearances_;
    std::vector<openbus::config::VehicleDepot> vehicleDepotCatalog_;
    std::size_t selectedMapAppearanceIndex_ = 0;
    MapHofSelectionMode mapHofSelectionMode_ = MapHofSelectionMode::Automatic;
    std::size_t selectedMapDepotIndex_ = 0;
    std::optional<std::size_t> autoMapDepotIndex_;
    std::size_t autoMapDepotMatchedRouteCount_ = 0;
    bool autoMapDepotVehicleMatch_ = false;
    bool autoMapDepotStandardMatch_ = false;
    bool autoMapDepotEvaluated_ = false;
    std::size_t selectedMapRegistrationIndex_ = 0;
    std::array<char, 256> mapRegistrationInput_{};
    std::array<char, 256> mapVehicleNumberInput_{};
    std::string mapVehicleLoadError_;
    openbus::app::VehicleRegistrationPreferences vehicleRegistrationPreferences_;
    std::filesystem::path vehicleRegistrationPreferencesPath_ = "OpenBus_vehicle_preferences.txt";
    bool vehicleRegistrationPreferencesLoaded_ = true;
    std::string vehicleRegistrationPreferencesError_;
    openbus::app::VehicleOdometerPreferences vehicleOdometerPreferences_;
    openbus::app::VehicleOdometerMode vehicleOdometerMode_ =
        openbus::app::VehicleOdometerMode::Global;
    std::filesystem::path vehicleOdometerPreferencesPath_ = "OpenBus_odometer_preferences.txt";
    bool vehicleOdometerPreferencesLoaded_ = true;
    std::string vehicleOdometerPreferencesError_;
    openbus::app::BusOverrides busOverrides_;
    openbus::app::BusOverrides savedBusOverrides_;
    std::filesystem::path busOverridesPath_;
    bool busOverridesLoaded_ = true;
    bool busOverridesDirty_ = false;
    bool busOverridesEditorOpen_ = false;
    int busOverridesScopeSelection_ = 0;
    std::string busOverridesSelectedItem_;
    std::string busOverridesWorldGizmoItem_;
    std::array<double, 3> busOverridesWorldGizmoPosition_ = {};
    std::array<std::array<double, 3>, 3> busOverridesWorldGizmoAxes_ = {};
    bool busOverridesWorldGizmoPositionValid_ = false;
    bool busOverridesWorldGizmoDragging_ = false;
    int busOverridesWorldGizmoDragMode_ = -1;
    int busOverridesWorldGizmoDragAxis_ = -1;
    int busOverridesWorldGizmoMode_ = 0;
    bool busOverridesCameraStateSaved_ = false;
    bool busOverridesPreviousFreeCameraEnabled_ = false;
    openbus::rendering::FreeCameraPose busOverridesPreviousFreeCameraPose_{};
    int busOverridesPreviousCameraView_ = 0;
    bool busOverridesResetConfirmationOpen_ = false;
    bool busOverridesResetAllRequested_ = false;
    std::string busOverridesStatus_;
    bool busOverridesStatusIsError_ = false;
    std::unordered_map<std::string, bool> temporaryBusLightEnabled_;
    std::chrono::steady_clock::time_point lastOdometerPreferenceSave_ =
        std::chrono::steady_clock::now();
    double cameraYaw_ = -2.3;
    double cameraPitch_ = 0.45;
    double fieldOfViewOffset_ = 0.0;
    double defaultFieldOfViewDegrees_ = 60.0;
    double minimumFieldOfViewDegrees_ = 20.0;
    double maximumFieldOfViewDegrees_ = 120.0;
    double viewLookYaw_ = 0.0;
    double viewLookPitch_ = 0.0;
    double lastStatsTitleTime_ = 0.0;
    openbus::app::FrameTiming frameTiming_;
    openbus::app::AdaptiveReflectionQuality adaptiveReflectionQuality_;
    std::optional<openbus::app::AdaptiveReflectionDecision> reflectionQualityDecision_;
    std::vector<bool> reflectionPreviouslyNeeded_;
    openbus::rendering::MotionHistory diligentMotionHistory_;
    std::uint64_t diligentFrameId_ = 0;
    double cameraDistance_ = 24.0;
    openbus::rendering::FreeCameraPose freeCameraPose_{};
    OnFootState onFootState_{};
    bool previousJumpKeyState_ = false;
    openbus::rendering::FreeCameraPose lastMainCameraPose_{};
    double freeCameraSpeed_ = 12.0;
    double previousVariableTime_ = 0.0;
    int cameraView_ = 0;
    double previousCursorX_ = 0.0;
    double previousCursorY_ = 0.0;
    bool draggingCamera_ = false;
    double previousFovCursorY_ = 0.0;
    bool draggingFov_ = false;
    bool freeCameraEnabled_ = false;
    bool mouseLookEnabled_ = false;
    bool lastMainCameraPoseValid_ = false;
    // Main-camera projection * view, used to admit traffic only at off-screen entries.
    openbus::rendering::Matrix4 trafficCameraViewProjection_ = {};
    std::vector<openbus::map::MapTrafficCameraView> trafficReflectionCameraViews_;
    openbus::app::ReflectionTrafficViews trafficReflectionViewsByIndex_;
    // Main-view eye in vehicle-local space, used to aim viewer-following reflection cameras.
    std::array<double, 3> reflectionViewerEyeLocal_ = {};
    bool reflectionViewerEyeLocalValid_ = false;
    // Driver camera whose eye position the authored reflection directions are designed for.
    int reflectionReferenceCamera_ = -1;
    bool previousFreeCameraToggleState_ = false;
    bool previousPauseToggleState_ = false;
    bool previousPauseMenuToggleState_ = false;
    bool previousProfileToggleState_ = false;
    bool previousMouseLookToggleState_ = false;
    bool paused_ = false;
    std::optional<RenderBenchmarkInput> playerControlInputOverride_;
    bool playerEngineKeyPressedForControl_ = false;
    double calendarElapsedSeconds_ = 0.0;
    double previousCalendarSimulationTime_ = 0.0;
    bool hasPreviousCalendarSimulationTime_ = false;
    bool mouseControlEnabled_ = false;
    double mouseThrottle_ = 0.0;
    double mouseSteering_ = 0.0;
    double mouseBrake_ = 0.0;
    std::vector<bool> previousVehicleKeyStates_;
    std::vector<bool> dispatchedVehicleKeyStates_;
    std::array<bool, 10> previousViewKeyStates_ = {};
    std::array<bool, 2> previousCameraNavigationStates_ = {};
    bool previousCaptureKeyState_ = false;
    bool previousRaisePlayerKeyState_ = false;
    bool raisePlayerRequestPending_ = false;
    bool previousLeftMouseState_ = false;
    bool leftMousePressed_ = false;
    bool previousClickableDebugKeyState_ = false;
    bool clickableDebugOverlay_ = false;
    bool previousCollisionDebugKeyState_ = false;
    bool collisionDebugOverlay_ = false;
    bool previousTileBoundaryDebugKeyState_ = false;
    bool tileBoundaryDebugOverlay_ = false;
    bool tileBoundaryDebugBuilt_ = false;
    bool lightSourceDebugOverlay_ = false;
    std::uint64_t tileBoundaryDebugRevision_ = 0;
    std::uint64_t lightingFrameIndex_ = 0;
    struct DiligentSpotlightShadowSlot {
        std::uint64_t vehicleId = 0;
        std::size_t sourceIndex = 0;
        double selection = -1.0;
        std::uint64_t lastUpdateFrame = 0;
        std::optional<openbus::rendering::SpotlightShadowCamera> camera;
        float visibility = 0.0F;
        bool valid = false;
    };
    std::array<DiligentSpotlightShadowSlot, 4> diligentSpotlightShadowSlots_ = {};
    std::optional<std::array<openbus::rendering::DirectionalShadowCascadeCamera,
                             openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT>>
        diligentDirectionalShadowCameras_;
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    struct DiligentDirectionalShadowRefresh;
    std::shared_ptr<DiligentDirectionalShadowRefresh> diligentDirectionalShadowRefresh_;
    std::optional<std::array<openbus::rendering::DirectionalShadowCascadeCamera,
                             openbus::rendering::DIRECTIONAL_SHADOW_CASCADE_COUNT>>
        diligentDirectionalShadowActiveCameras_;
#endif
    bool diligentDirectionalShadowUsesMoon_ = false;
    std::uint64_t diligentDirectionalShadowLastUpdateFrame_ = 0;
    std::size_t spotlightShadowUpdateBudget_ = 8;
    std::uint64_t aiSpotlightRefreshesSinceLog_ = 0;
    std::uint64_t aiSpotlightIntervalFramesSinceLog_ = 0;
    std::uint64_t aiSpotlightIntervalSamplesSinceLog_ = 0;
    std::uint64_t aiSpotlightMinimumIntervalFramesSinceLog_ =
        std::numeric_limits<std::uint64_t>::max();
    std::uint64_t aiSpotlightMaximumIntervalFramesSinceLog_ = 0;
    double aiSpotlightScheduleLogTime_ = -1.0;
    openbus::app::vehicle::AiSpotlightScheduleConfig aiSpotlightScheduleConfig_;
    std::vector<std::pair<int, int>> tileBoundaryDebugTiles_;
    bool previousTrafficSplineDebugKeyState_ = false;
    bool trafficSplineDebugOverlay_ = false;
    bool previousTrafficSplineDebugOverlayState_ = false;
    std::vector<std::optional<openbus::map::MapTrafficPose>> trafficDebugActorPoses_;
    std::vector<std::uint8_t> trafficDebugActorOnJunction_;
    Vehicle* trafficDebugHotVehicle_ = nullptr;
    double trafficDebugHotHoldSeconds_ = 0.0;
    bool trafficSplineDebugBuilt_ = false;
    std::uint64_t trafficSplineDebugMapRevision_ = 0;
    double trafficSplineDebugOriginX_ = 0.0;
    double trafficSplineDebugOriginY_ = 0.0;
    std::vector<std::pair<int, int>> trafficSplineDebugTiles_;
    std::vector<TrafficSplineDebugLabel> trafficSplineDebugLabels_;
    std::uint64_t trafficSplineDebugRevision_ = 0;
    bool collisionWireframeBuilt_ = false;
    std::uint64_t collisionWireframeRevision_ = 0;
    const World* collisionWireframeWorld_ = nullptr;
    const void* debugOverlayMapRenderer_ = nullptr;
    double clickableHoverRefreshInterval_ = 0.075;
    bool clickableHoverCacheValid_ = false;
    bool clickableHoverCacheHit_ = false;
    double clickableHoverCacheX_ = 0.0;
    double clickableHoverCacheY_ = 0.0;
    int clickableHoverCacheWidth_ = 0;
    int clickableHoverCacheHeight_ = 0;
    int clickableHoverCacheContext_ = 0;
    int clickableHoverCacheCameraView_ = -1;
    double clickableHoverCacheCameraYaw_ = 0.0;
    double clickableHoverCacheCameraPitch_ = 0.0;
    double clickableHoverCacheLookYaw_ = 0.0;
    double clickableHoverCacheLookPitch_ = 0.0;
    bool clickableHoverCachePaniniEnabled_ = false;
    double clickableHoverCachePaniniStrength_ = 0.0;
    std::uint64_t clickableHoverCacheRevision_ = 0;
    std::uint64_t clickableHoverCacheSceneryRevision_ = 0;
    double clickableHoverCacheTimestamp_ = 0.0;
    bool renderingReflection_ = false;
    bool benchmarkClickDiscoveryPending_ = false;
    bool benchmarkClickDiscoveryComplete_ = false;
    bool benchmarkClickTargetFound_ = false;
    bool benchmarkClickQueued_ = false;
    double benchmarkClickFramebufferX_ = 0.0;
    double benchmarkClickFramebufferY_ = 0.0;
    bool hasPreviousVariableTime_ = false;
    bool captureRequested_ = false;
    bool captureMode_ = false;
    bool mouseInteractionPending_ = false;
    bool pendingMouseClick_ = false;
    double pendingMouseClickX_ = 0.0;
    double pendingMouseClickY_ = 0.0;
    bool mouseDragDiagnosticLogged_ = false;
    std::uint64_t activeSceneryMouseMotionObjectId_ = 0;
    openbus::input::MouseInteraction mouseInteraction_;
    double frameTimeStep_ = 0.0;
    double lastDrivetrainDiagnosticTime_ = -1.0;
    bool drivetrainDiagnosticsEnabled_ = false;
    double lastScriptDiagnosticTime_ = -1.0;
    int scriptTicksSinceDiagnostic_ = 0;
    int droppedScriptTicksSinceDiagnostic_ = 0;
    double droppedScriptTimeSinceDiagnostic_ = 0.0;
    int framebufferWidth_ = 1;
    int framebufferHeight_ = 1;
    double mainViewMinimumObjectViewportFraction_ = 0.0;
    double reflectionMinimumObjectViewportFraction_ = 0.0;
    std::vector<openbus::rendering::PrimitiveVertex> collisionWireframeVertices_;
    std::vector<openbus::rendering::PrimitiveVertex> collisionSurfaceWireframeVertices_;
    std::vector<openbus::rendering::PrimitiveVertex> tileBoundaryDebugVertices_;
    std::vector<openbus::app::TrafficSplineDebugVertex> trafficSplineDebugVertices_;
    double sceneryScriptRateHz_ = openbus::app::DEFAULT_SCENERY_SCRIPT_RATE_HZ;
    double sceneryScriptAccumulator_ = 0.0;
    double scriptRateHz_ = 0.0;
    double scriptAccumulator_ = 0.0;
    double aiScriptAccumulator_ = 0.0;
    double steeringSmoothingRate_ = 0.0;
    bool steeringSmoothingOverride_ = false;
    double smoothedSteering_ = 0.0;
    std::vector<VehicleCamera> vehicleCameras_;
    std::vector<VehicleViewEntry> vehicleScheduleViews_;
    std::vector<VehicleViewEntry> vehicleTicketSellingViews_;
    SimulationState simulationState_;
    std::unique_ptr<openbus::rendering::AssetRequestManager> assetRequestManager_;
    std::unique_ptr<openbus::rendering::MapRenderer> mapRenderer_;
    bool initialSceneryLoadingScreenPending_ = false;
    std::unique_ptr<openbus::app::DiligentMapSceneryUpdate> diligentMapSceneryUpdateCache_;
    SoundEngine soundEngine_;
    openbus::rendering::ViewpointContext soundViewpoint_ =
        openbus::rendering::ViewpointContext::PlayerExterior;
    std::vector<std::unique_ptr<Vehicle>> vehicles_;
    using TrafficVehicleState = openbus::app::TrafficVehicleState;
    using PassengerStopRouteState = openbus::app::PassengerStopRouteState;
    openbus::app::TrafficFleet trafficFleet_;
    openbus::app::PassengerNetwork passengerNetwork_;
    std::vector<openbus::map::MapAiTimetableCourse> passengerTimetableCourses_;
    openbus::app::PlayerTimetableCatalog playerTimetableCatalog_;
    std::vector<std::string> playerTimetableMapKeys_;
    std::string playerTimetableMapPath_;
    std::string selectedPlayerLineName_;
    std::size_t selectedPlayerCourseIndex_ = 0;
    std::size_t selectedPlayerCourseTripIndex_ = 0;
    std::size_t selectedPlayerFirstStopIndex_ = 0;
    bool selectedPlayerDriveAsAdditionalBus_ = false;
    std::optional<SpawnBusRequest::TimetableSelection> selectedPlayerTimetableSelection_;
    using PlayerTimetableState = openbus::app::PlayerTimetableState;
    openbus::app::PlayerTimetableController playerTimetable_;
    bool playerPassengerServiceEnabled_ = true;
    std::map<int, std::vector<openbus::map::MapTrafficPose>> authoredPassengerPositions_;
    std::map<int, std::size_t> authoredPassengerQueueCounts_;
    std::size_t authoredPassengerObjectCount_ = 0;
    std::unordered_set<int> reportedPassengerAreaStops_;
    std::unordered_set<int> reportedPassengerJourneyStops_;
    std::unordered_set<int> reportedPassengerPedestrianStops_;
    std::unordered_set<int> reportedPassengerHandoffStops_;
    std::unordered_set<int> reportedPassengerDriftStops_;
    std::unordered_set<int> reportedPassengerTicketStops_;
    std::map<int, std::vector<openbus::map::MapTrafficPose>> passengerPedestrianQueuePositions_;
    bool passengerPedestrianQueuePositionsPrepared_ = false;
    std::map<std::pair<std::size_t, std::size_t>, openbus::map::MapPassengerPedestrianJourney>
        passengerPedestrianPaths_;
    std::optional<int> playerPassengerStopLatch_;
    std::optional<std::size_t> playerPassengerStopLatchRouteIndex_;
    std::optional<std::size_t> playerPassengerStopLatchIndex_;
    std::optional<int> activePlayerPassengerStop_;
    std::optional<std::size_t> activePlayerPassengerStopRouteIndex_;
    std::optional<std::size_t> activePlayerPassengerStopIndex_;
    struct PassengerApproachProgress {
        int stopId = 0;
        std::size_t modelIndex = 0;
        std::size_t routeIndex = 0;
        std::size_t stopCallIndex = 0;
        double elapsedSeconds = 0.0;
        bool ticketSaleStarted = false;
        bool ticketBought = false;
        bool ticketSaleComplete = false;
        bool ticketPaymentStarted = false;
        bool ticketPaymentRequired = false;
        bool ticketMoneyPointReached = false;
        bool ticketChangePointReached = false;
        bool ticketPrinted = false;
        bool ticketStamped = false;
        std::optional<std::size_t> ticketMachineConfigurationIndex;
        std::optional<std::size_t> ticketStamperConfigurationIndex;
        double changeDue = 0.0;
        double cashDispensedAtSaleStart = 0.0;
        double ticketMachineApproachSeconds = 0.0;
        double ticketMachineReturnSeconds = 0.0;
        double ticketMoneyPointApproachSeconds = 0.0;
        double ticketChangePointApproachSeconds = 0.0;
        double ticketStamperApproachSeconds = 0.0;
        double ticketStamperWaitSeconds = 0.0;
        double ticketStamperReturnSeconds = 0.0;
        double ticketWaitSeconds = 0.0;
    };
    std::unordered_map<Vehicle*, PassengerApproachProgress> passengerApproachProgress_;
    struct PassengerQueueApproachProgress {
        int stopId = 0;
        std::size_t routeIndex = 0;
        std::size_t stopCallIndex = 0;
        double elapsedSeconds = 0.0;
        std::optional<openbus::app::PassengerRoadApproach> roadApproach;
        bool roadApproachAttempted = false;
        openbus::map::MapTrafficPose originPose;
        openbus::map::MapTrafficPose destinationPose;
        bool posesInitialized = false;
        bool returningToSpawn = false;
    };
    std::unordered_map<Vehicle*, std::unordered_map<std::size_t, PassengerQueueApproachProgress>>
        passengerQueueApproachProgress_;
    std::map<std::pair<int, std::size_t>, openbus::map::MapTrafficPose>
        passengerHeldQueuePositions_;
    std::map<std::pair<int, std::size_t>, openbus::map::MapTrafficPose>
        passengerRenderedQueuePositions_;
    std::optional<std::size_t> playerPassengerServiceRouteIndex_;
    std::size_t playerPassengerServiceNextStopIndex_ = 0;
    std::optional<openbus::app::PlayerTimetableStopVisitLatch> playerTimetableStopVisitLatch_;
    std::uint64_t playerPassengerServiceGeneration_ = 0;
    std::uint64_t activePlayerPassengerStopServiceGeneration_ = 0;
    void publishTrafficTimetableData(Vehicle& vehicle, const TrafficVehicleState& state,
                                     std::size_t departureIndex) const;
    void finishPendingTrafficVehicleLoads();
    void updateTrafficDriving(const BusSimulation& simulation, double elapsedSeconds);
    void updateRailTraffic(double elapsedSeconds);
    void advanceRailTrafficMotion(double elapsedSeconds);
    void updatePlayerTram(openbus::map::MapRailVehicleControl control, double elapsedSeconds);
    struct RailTrafficUnit {
        Vehicle* vehicle = nullptr;
        VehicleConfig configuration;
    };
    struct RailTrafficTrain {
        openbus::map::MapRailConsistMotion motion;
        std::vector<RailTrafficUnit> units;
    };
    std::vector<RailTrafficTrain> railTrafficTrains_;
    std::vector<std::string> pendingRailTrainAssetPaths_;
    bool railTrafficRegistrationPending_ = false;
    Vehicle* playerTramVehicle_ = nullptr;
    std::optional<openbus::map::MapRailVehicleMotion> playerTramMotion_;
    std::optional<VehicleConfig> playerTramConfiguration_;
    bool playerTramDriving_ = false;
    struct HumanTrafficState {
        openbus::map::MapTrafficActor actor;
        std::shared_ptr<const openbus::map::MapTrafficActor> workerActorTemplate;
        double feetDistanceMeters = 0.2;
        double heightMeters = 1.7;
        double walkStrideLengthMeters = 1.4;
        openbus::rendering::HumanGaitState gait;
        bool populationEnabled = false;
        bool advanceWhileInactive = false;
        std::uint64_t workerGeneration = 0;
        std::uint64_t motionObjectId = openbus::rendering::allocateMotionObjectId();
    };
    std::vector<HumanTrafficState> humanTrafficActors_;
    std::vector<openbus::app::PassengerPedestrianHandoff> alightedPassengers_;
    std::vector<std::filesystem::path> scheduledPassengerHumanModels_;
    std::unordered_map<std::string,
                       std::shared_ptr<const openbus::rendering::HumanTrafficRenderSource>>
        diligentHumanRenderSources_;
    std::unordered_map<std::string, double> diligentHumanBoundingRadii_;
    std::vector<std::optional<double>> scheduledPassengerHumanAges_;
    std::vector<std::optional<double>> scheduledPassengerHumanMassesKg_;
    openbus::map::MapTicketPackDefinition passengerTicketPack_;
    openbus::map::MapCurrencyDefinition passengerCurrency_;
    struct PassengerCoinAnimation {
        std::array<double, 3> position = {};
        double headingRadians = 0.0;
        double startedAtSeconds = 0.0;
        std::size_t coinIndex = 0;
    };
    std::vector<PassengerCoinAnimation> passengerCoinAnimations_;
    std::unordered_map<Vehicle*, std::vector<double>> observedPassengerCoinCounts_;
    std::mt19937 passengerTransactionRandom_{0x4f70656eU};
    std::size_t targetHumanTrafficCount_ = 0;
    std::unordered_set<std::string> controlCablePairingWarningsLogged_;
    std::unordered_set<std::string> mapTrafficDriverWarningsLogged_;
    Vehicle* playerVehicle_ = nullptr;
    Vehicle* mapBusVehicle_ = nullptr;
    GLFWcursor* clickableCursor_ = nullptr;
    GLFWcursor* mouseSteeringCursor_ = nullptr;
};
