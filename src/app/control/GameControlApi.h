#pragma once

#include "core/WeatherState.h"

#include <array>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <variant>
#include <vector>

namespace httplib {
class Server;
}

namespace openbus::app {

struct ControlScenarioRequest {
    std::string mapName;
    std::string busConfiguration;
    std::filesystem::path hofConfigurationPath;
    std::string spawnEntryPoint;
    bool spawnInBus = true;
    int year = 0;
    int month = 0;
    int day = 0;
    double timeSeconds = 0.0;
};

struct ControlCalendarRequest {
    int year = 0;
    int month = 0;
    int day = 0;
    double timeSeconds = 0.0;
};

struct ControlWeatherRequest {
    openbus::WeatherState weather;
    std::optional<double> sunAltitudeDegrees;
};

struct ControlCameraRequest {
    int driverViewIndex = 0;
};

struct ControlPauseRequest {
    bool paused = false;
};

struct ControlCaptureRequest {};

struct ControlPlayerInputRequest {
    double steering = 0.0;
    double throttle = 0.0;
    double brake = 0.0;
};

struct ControlPlayerInputReleaseRequest {};

struct ControlPlayerEngineKeyRequest {
    bool pressed = false;
};

struct ControlPlayerCockpitKeyToggleRequest {};

struct ControlPlayerTimetableRequest {
    std::string line;
    std::size_t courseIndex = 0;
    std::size_t tripIndex = 0;
};

struct ControlTimetableTrip {
    std::string line;
    std::size_t courseIndex = 0;
    std::size_t tripIndex = 0;
};

struct ControlWheelTelemetrySnapshot {
    std::optional<std::array<double, 3>> positionMeters;
    std::optional<std::array<double, 9>> orientationMatrixRowMajor;
    std::optional<double> steeringAngleRadians;
    std::optional<double> rotationAngleRadians;
    std::optional<double> suspensionSliderTravelMeters;
};

struct ControlPlayerBusTelemetrySnapshot {
    std::optional<std::array<double, 3>> positionMeters;
    std::optional<std::array<double, 9>> orientationMatrixRowMajor;
    std::optional<double> speedMetersPerSecond;
    std::optional<std::array<double, 3>> velocityMetersPerSecond;
    std::optional<double> steeringTargetAngleRadians;
    bool physicsFrozen = false;
    std::vector<ControlWheelTelemetrySnapshot> wheels;
};

using ControlCommandPayload =
    std::variant<ControlScenarioRequest, ControlCalendarRequest, ControlWeatherRequest,
                 ControlCameraRequest, ControlPauseRequest, ControlCaptureRequest,
                 ControlPlayerInputRequest, ControlPlayerInputReleaseRequest,
                 ControlPlayerEngineKeyRequest, ControlPlayerCockpitKeyToggleRequest,
                 ControlPlayerTimetableRequest>;

struct ControlCommand {
    std::string jobId;
    ControlCommandPayload payload;
};

enum class ControlJobStatus {
    Queued,
    Running,
    Succeeded,
    Failed,
};

struct ControlJob {
    std::string id;
    ControlJobStatus status = ControlJobStatus::Queued;
    std::string message;
};

struct ControlStateSnapshot {
    bool ready = false;
    std::string phase = "starting";
    std::string mapName;
    std::string mapYearMetadataStart;
    std::string mapYearMetadataEnd;
    std::string busConfiguration;
    std::string hofConfiguration;
    bool captureReady = false;
    int year = 0;
    int month = 0;
    int day = 0;
    double timeSeconds = 0.0;
    double simulationTimeSeconds = 0.0;
    bool paused = false;
    std::size_t trafficVehicleCount = 0;
    std::size_t passengerRouteCount = 0;
    std::size_t waitingPassengerCount = 0;
    std::size_t timetableLineCount = 0;
    std::size_t timetableCourseCount = 0;
    std::size_t timetableTripCount = 0;
    std::string selectedTimetableLine;
    std::vector<ControlTimetableTrip> selectableTimetableTrips;
    std::optional<ControlPlayerBusTelemetrySnapshot> playerBus;
    std::optional<bool> mainDisplayPowered;
    openbus::WeatherState weather;
    std::string lastError;
};

class GameControlApi {
  public:
    GameControlApi(std::filesystem::path omsiRoot, std::filesystem::path captureRoot);
    ~GameControlApi();

    GameControlApi(const GameControlApi&) = delete;
    GameControlApi& operator=(const GameControlApi&) = delete;

    bool startFromEnvironment();
    void start(std::uint16_t port);
    void stop();

    bool enabled() const noexcept;
    std::uint16_t port() const noexcept;
    const std::filesystem::path& omsiRoot() const noexcept;
    const std::filesystem::path& captureRoot() const noexcept;

    void publishState(ControlStateSnapshot snapshot);
    ControlStateSnapshot state() const;

    bool hasPendingScenario() const;
    std::optional<ControlCommand> takeScenarioRequest();
    std::optional<ControlCommand> takeRuntimeCommand();
    void markRunning(const std::string& jobId);
    void complete(const std::string& jobId, bool succeeded, std::string message);
    std::optional<ControlJob> job(const std::string& jobId) const;

    std::filesystem::path captureDirectoryForJob(const std::string& jobId) const;
    void writeCaptureManifest(const std::string& jobId) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace openbus::app
