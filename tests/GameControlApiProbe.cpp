#include "app/control/GameControlApi.h"

#include <httplib.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

using Json = nlohmann::json;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

class TemporaryDirectory {
  public:
    TemporaryDirectory() {
        path_ = std::filesystem::temp_directory_path() /
                ("OpenBusGameControlApiProbe-" +
                 std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(path_ / "maps" / "Fixture");
        std::filesystem::create_directories(path_ / "Vehicles" / "Test");
        std::ofstream(path_ / "maps" / "Fixture" / "global.cfg") << "[name]\nFixture\n";
        std::ofstream(path_ / "Vehicles" / "Test" / "Test.bus") << "[friendlyname]\nTest\n";
        std::ofstream(path_ / "Vehicles" / "Test" / "Test.hof") << "[name]\nTest\n";
    }

    ~TemporaryDirectory() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }

    const std::filesystem::path& path() const {
        return path_;
    }

  private:
    std::filesystem::path path_;
};

class ScopedControlHttpEnvironment {
  public:
    ScopedControlHttpEnvironment() {
#ifdef _WIN32
        char* value = nullptr;
        std::size_t length = 0;
        if (_dupenv_s(&value, &length, "OPENBUS_CONTROL_HTTP") == 0 && value != nullptr) {
            previous_ = value;
            std::free(value);
        }
        value = nullptr;
        length = 0;
        if (_dupenv_s(&value, &length, "OPENBUS_CONTROL_HTTP_PORT") == 0 &&
            value != nullptr) {
            previousPort_ = value;
            std::free(value);
        }
#else
        if (const char* value = std::getenv("OPENBUS_CONTROL_HTTP")) {
            previous_ = value;
        }
        if (const char* value = std::getenv("OPENBUS_CONTROL_HTTP_PORT")) {
            previousPort_ = value;
        }
#endif
#ifdef _WIN32
        _putenv_s("OPENBUS_CONTROL_HTTP", "");
        _putenv_s("OPENBUS_CONTROL_HTTP_PORT", "");
#else
        unsetenv("OPENBUS_CONTROL_HTTP");
        unsetenv("OPENBUS_CONTROL_HTTP_PORT");
#endif
    }

    ~ScopedControlHttpEnvironment() {
#ifdef _WIN32
        _putenv_s("OPENBUS_CONTROL_HTTP", previous_.value_or("").c_str());
        _putenv_s("OPENBUS_CONTROL_HTTP_PORT", previousPort_.value_or("").c_str());
#else
        if (previous_) {
            setenv("OPENBUS_CONTROL_HTTP", previous_->c_str(), 1);
        } else {
            unsetenv("OPENBUS_CONTROL_HTTP");
        }
        if (previousPort_) {
            setenv("OPENBUS_CONTROL_HTTP_PORT", previousPort_->c_str(), 1);
        } else {
            unsetenv("OPENBUS_CONTROL_HTTP_PORT");
        }
#endif
    }

    void enable() {
#ifdef _WIN32
        _putenv_s("OPENBUS_CONTROL_HTTP", "true");
#else
        setenv("OPENBUS_CONTROL_HTTP", "true", 1);
#endif
    }

  private:
    std::optional<std::string> previous_;
    std::optional<std::string> previousPort_;
};

std::string responseJobId(const httplib::Result& response) {
    require(response != nullptr, "HTTP request should return a response");
    const Json body = Json::parse(response->body);
    require(body.contains("id") && body["id"].is_string(), "accepted command should include a job id");
    return body["id"].get<std::string>();
}

} // namespace

int main() {
    try {
        ScopedControlHttpEnvironment controlHttpEnvironment;
        TemporaryDirectory fixture;
        const auto captureRoot = fixture.path() / "captures";
        openbus::app::GameControlApi api(fixture.path(), captureRoot);
        require(!api.enabled(), "HTTP API should be disabled until explicitly started");
        require(!api.startFromEnvironment() && !api.enabled(),
                "HTTP API must remain disabled unless explicitly opted in");
        controlHttpEnvironment.enable();
        require(api.startFromEnvironment(),
                "HTTP API should start when its explicit opt-in environment flag is enabled");
        require(api.enabled() && api.port() != 0, "HTTP API should bind an ephemeral loopback port");

        httplib::Client client("127.0.0.1", api.port());
        client.set_connection_timeout(1, 0);
        client.set_read_timeout(1, 0);

        const auto health = client.Get("/api/v1/health");
        require(health && health->status == 200, "health endpoint should respond");
        require(Json::parse(health->body)["enabled"] == true,
                "health endpoint should report that the service is enabled");

        const httplib::Headers hostileHost{{"Host", "attacker.example"}};
        const auto rejectedHost = client.Get("/api/v1/state", hostileHost);
        require(rejectedHost && rejectedHost->status == 403,
                "non-loopback Host values should be rejected");
        const httplib::Headers hostileOrigin{{"Origin", "https://attacker.example"}};
        const auto rejectedOrigin = client.Get("/api/v1/state", hostileOrigin);
        require(rejectedOrigin && rejectedOrigin->status == 403,
                "browser-origin requests should be rejected");
        const auto initialState = client.Get("/api/v1/state");
        require(initialState && initialState->status == 200 &&
                    Json::parse(initialState->body)["player_bus"].is_null() &&
                    Json::parse(initialState->body)["main_display_powered"].is_null(),
                "unavailable player-bus and display-power state should be explicit nulls");

        const std::string scenarioBody =
            R"({"map":"Fixture","bus_configuration":"Vehicles/Test/Test.bus","hof_configuration":"Vehicles/Test/Test.hof","spawn_entry_point":"Depot","year":2026,"month":12,"day":6,"time_seconds":43200})";
        const auto scenarioResponse =
            client.Post("/api/v1/scenario", scenarioBody, "application/json");
        require(scenarioResponse && scenarioResponse->status == 202,
                "valid scenario request should be queued");
        const std::string scenarioJobId = responseJobId(scenarioResponse);
        const auto scenarioCommand = api.takeScenarioRequest();
        require(scenarioCommand.has_value() &&
                    scenarioCommand->jobId == scenarioJobId &&
                    std::holds_alternative<openbus::app::ControlScenarioRequest>(
                        scenarioCommand->payload),
                "scenario request should be delivered to the main-thread consumer");
        const auto& scenario =
            std::get<openbus::app::ControlScenarioRequest>(scenarioCommand->payload);
        require(scenario.mapName == "Fixture" && scenario.year == 2026 &&
                    scenario.busConfiguration == "Vehicles/Test/Test.bus" &&
                    scenario.hofConfigurationPath ==
                        std::filesystem::weakly_canonical(
                            fixture.path() / "Vehicles" / "Test" / "Test.hof") &&
                    scenario.spawnInBus,
                "scenario and HOF fields should be preserved");
        const auto runningScenarioJob = api.job(scenarioJobId);
        require(runningScenarioJob &&
                    runningScenarioJob->status == openbus::app::ControlJobStatus::Running,
                "scenario jobs should remain running after selection until app initialization completes");
        api.complete(scenarioJobId, true, "scenario loaded and runtime state is ready");

        const auto invalidDate =
            client.Post("/api/v1/scenario",
                        R"({"map":"Fixture","bus_configuration":"Vehicles/Test/Test.bus","year":2026,"month":2,"day":30,"time_seconds":0})",
                        "application/json");
        require(invalidDate && invalidDate->status == 400,
                "invalid scenario dates should be rejected");
        const auto traversal =
            client.Post("/api/v1/scenario",
                        R"({"map":"Fixture","bus_configuration":"../outside.bus","year":2026,"month":12,"day":6,"time_seconds":0})",
                        "application/json");
        require(traversal && traversal->status == 400,
                "bus paths escaping the OMSI root should be rejected");
        const auto windowsTraversal =
            client.Post("/api/v1/scenario",
                        R"({"map":"Fixture","bus_configuration":"..\\outside.bus","year":2026,"month":12,"day":6,"time_seconds":0})",
                        "application/json");
        require(windowsTraversal && windowsTraversal->status == 400,
                "Windows-style path traversal should be rejected on every platform");
        const auto hofTraversal =
            client.Post("/api/v1/scenario",
                        R"({"map":"Fixture","bus_configuration":"Vehicles/Test/Test.bus","hof_configuration":"../outside.hof","year":2026,"month":12,"day":6,"time_seconds":0})",
                        "application/json");
        require(hofTraversal && hofTraversal->status == 400,
                "HOF paths escaping the OMSI root should be rejected");
        const auto invalidHof =
            client.Post("/api/v1/scenario",
                        R"({"map":"Fixture","bus_configuration":"Vehicles/Test/Test.bus","hof_configuration":"Vehicles/Test/Test.bus","year":2026,"month":12,"day":6,"time_seconds":0})",
                        "application/json");
        require(invalidHof && invalidHof->status == 400,
                "HOF selections should identify existing .hof files");
        const auto oversized =
            client.Post("/api/v1/commands", std::string(16 * 1024 + 1, ' '),
                        "application/json");
        require(oversized && oversized->status == 413,
                "request bodies above the configured limit should be rejected");
        const auto malformed =
            client.Post("/api/v1/commands", "{", "application/json");
        require(malformed && malformed->status == 400,
                "malformed JSON should produce an explicit client error");

        openbus::app::ControlStateSnapshot state;
        state.ready = true;
        state.phase = "running";
        state.mapName = "Fixture";
        state.mapYearMetadataStart = "2005";
        state.mapYearMetadataEnd = "2016";
        state.hofConfiguration = "Vehicles/Test/Test.hof";
        state.captureReady = false;
        state.year = 2026;
        state.month = 12;
        state.day = 6;
        state.selectableTimetableTrips.push_back({"42", 3, 5});
        openbus::app::ControlPlayerBusTelemetrySnapshot playerBus;
        playerBus.positionMeters = std::array<double, 3>{1.25, -2.0, 3.5};
        playerBus.orientationMatrixRowMajor =
            std::array<double, 9>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        playerBus.speedMetersPerSecond = 4.5;
        playerBus.velocityMetersPerSecond = std::array<double, 3>{4.0, -1.0, 0.5};
        playerBus.steeringTargetAngleRadians = 0.3;
        playerBus.physicsFrozen = true;
        openbus::app::ControlWheelTelemetrySnapshot wheel;
        wheel.positionMeters = std::array<double, 3>{1.0, 0.5, 0.75};
        wheel.orientationMatrixRowMajor =
            std::array<double, 9>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        wheel.steeringAngleRadians = 0.15;
        wheel.rotationAngleRadians = 1.2;
        wheel.suspensionSliderTravelMeters = 0.025;
        playerBus.wheels.push_back(wheel);
        openbus::app::ControlWheelTelemetrySnapshot unavailableWheel;
        unavailableWheel.positionMeters =
            std::array<double, 3>{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
        unavailableWheel.steeringAngleRadians =
            std::numeric_limits<double>::quiet_NaN();
        unavailableWheel.suspensionSliderTravelMeters = std::nullopt;
        playerBus.wheels.push_back(unavailableWheel);
        state.playerBus = playerBus;
        state.mainDisplayPowered = false;
        api.publishState(state);
        const auto stateResponse = client.Get("/api/v1/state");
        const Json stateJson =
            stateResponse ? Json::parse(stateResponse->body) : Json::object();
        const Json playerBusJson = stateJson.value("player_bus", Json(nullptr));
        require(stateResponse && stateResponse->status == 200 &&
                    stateJson["map_year_metadata"] ==
                        Json::array({"2005", "2016"}) &&
                    stateJson["hof_configuration"] ==
                        "Vehicles/Test/Test.hof" &&
                    stateJson["capture_ready"] == false &&
                    stateJson["timetable"]["selectable_trips"] ==
                        Json::array({{{"line", "42"}, {"course_index", 3}, {"trip_index", 5}}}),
                "state should expose map metadata and selected HOF configuration");
        require(playerBusJson.is_object() &&
                    playerBusJson["position_meters"].size() == 3 &&
                    playerBusJson["orientation_matrix_row_major"].size() == 9 &&
                    playerBusJson["velocity_meters_per_second"].size() == 3 &&
                    playerBusJson["speed_meters_per_second"].is_number() &&
                    std::isfinite(playerBusJson["speed_meters_per_second"].get<double>()) &&
                    playerBusJson["steering_target_angle_radians"] == 0.3 &&
                    playerBusJson["physics_frozen"] == true &&
                    playerBusJson["wheels"].size() == 2 &&
                    playerBusJson["wheels"][0]["position_meters"].size() == 3 &&
                    playerBusJson["wheels"][0]["orientation_matrix_row_major"].size() == 9 &&
                    playerBusJson["wheels"][0]["steering_angle_radians"] == 0.15 &&
                    playerBusJson["wheels"][0]["rotation_angle_radians"] == 1.2 &&
                    playerBusJson["wheels"][0]["suspension_slider_travel_meters"] == 0.025 &&
                    playerBusJson["wheels"][1]["position_meters"].is_null() &&
                    playerBusJson["wheels"][1]["steering_angle_radians"].is_null() &&
                    playerBusJson["wheels"][1]["rotation_angle_radians"].is_null() &&
                    playerBusJson["wheels"][1]["suspension_slider_travel_meters"].is_null() &&
                    stateJson["main_display_powered"] == false,
                "state should expose bounded typed bus telemetry and explicit unavailable values");
        for (const auto& field : {"position_meters", "orientation_matrix_row_major",
                                  "velocity_meters_per_second"}) {
            for (const Json& value : playerBusJson[field]) {
                require(value.is_number() && std::isfinite(value.get<double>()),
                        "player-bus pose and velocity components should be finite numbers");
            }
        }
        for (const Json& wheelJson : playerBusJson["wheels"]) {
            for (const auto& field : {"position_meters", "orientation_matrix_row_major"}) {
                if (wheelJson[field].is_null()) {
                    continue;
                }
                for (const Json& value : wheelJson[field]) {
                    require(value.is_number() && std::isfinite(value.get<double>()),
                            "wheel transform components should be finite numbers");
                }
            }
            if (!wheelJson["suspension_slider_travel_meters"].is_null()) {
                const double travel =
                    wheelJson["suspension_slider_travel_meters"].get<double>();
                require(std::isfinite(travel),
                        "available suspension travel should be a finite number");
            }
            for (const auto& field : {"steering_angle_radians", "rotation_angle_radians"}) {
                if (!wheelJson[field].is_null()) {
                    require(std::isfinite(wheelJson[field].get<double>()),
                            "available wheel angles should be finite numbers");
                }
            }
        }
        playerBus.steeringTargetAngleRadians = std::numeric_limits<double>::quiet_NaN();
        state.playerBus = playerBus;
        api.publishState(state);
        const auto unavailableSteeringResponse = client.Get("/api/v1/state");
        const Json unavailableSteeringState =
            unavailableSteeringResponse ? Json::parse(unavailableSteeringResponse->body)
                                            : Json::object();
        require(unavailableSteeringResponse && unavailableSteeringResponse->status == 200 &&
                        unavailableSteeringState["player_bus"]["steering_target_angle_radians"]
                            .is_null(),
                    "non-finite steering target angles should be reported as unavailable");
        const auto captureNotReady =
            client.Post("/api/v1/commands", R"({"type":"capture_views"})",
                        "application/json");
        require(captureNotReady && captureNotReady->status == 409,
                "capture requests without a ready player bus should fail rather than remain pending");

        const auto clockResponse =
            client.Post("/api/v1/commands",
                        R"({"type":"set_clock","year":2026,"month":12,"day":6,"time_seconds":3600})",
                        "application/json");
        require(clockResponse && clockResponse->status == 202,
                "valid runtime commands should be queued after readiness");
        const auto unknownField =
            client.Post("/api/v1/commands",
                        R"({"type":"set_paused","paused":true,"pause":true})",
                        "application/json");
        require(unknownField && unknownField->status == 400,
                "unknown fields should be rejected rather than silently ignored");
        const std::string clockJobId = responseJobId(clockResponse);
        const auto clockCommand = api.takeRuntimeCommand();
        require(clockCommand && clockCommand->jobId == clockJobId &&
                    std::holds_alternative<openbus::app::ControlCalendarRequest>(
                        clockCommand->payload),
                "runtime command should be delivered to the game thread");
        api.complete(clockJobId, true, "simulation clock updated");
        const auto jobResponse = client.Get("/api/v1/jobs?id=" + clockJobId);
        require(jobResponse && jobResponse->status == 200 &&
                    Json::parse(jobResponse->body)["status"] == "succeeded",
                "job endpoint should report command completion");

        int controlsStatus = 0;
        std::string controlsResponseBody;
        std::thread::id requestThread;
        const std::thread::id gameThread = std::this_thread::get_id();
        std::thread requestProducer([&] {
            requestThread = std::this_thread::get_id();
            httplib::Client producerClient("127.0.0.1", api.port());
            producerClient.set_connection_timeout(1, 0);
            producerClient.set_read_timeout(1, 0);
            const auto response =
                producerClient.Post("/api/v1/commands",
                                    R"({"type":"set_player_controls","steering":-0.75,"throttle":0.6,"brake":0.2})",
                                    "application/json");
            if (response) {
                controlsStatus = response->status;
                controlsResponseBody = response->body;
            }
        });
        requestProducer.join();
        require(controlsStatus == 202 && requestThread != gameThread,
                "bounded player controls should be queued");
        const std::string controlsJobId = Json::parse(controlsResponseBody)["id"].get<std::string>();
        const auto controlsCommand = api.takeRuntimeCommand();
        require(controlsCommand && controlsCommand->jobId == controlsJobId &&
                    std::this_thread::get_id() == gameThread &&
                    std::holds_alternative<openbus::app::ControlPlayerInputRequest>(
                        controlsCommand->payload),
                "HTTP controls should be immutable queue values consumed by the game thread");
        const auto& controls =
            std::get<openbus::app::ControlPlayerInputRequest>(controlsCommand->payload);
        require(controls.steering == -0.75 && controls.throttle == 0.6 && controls.brake == 0.2,
                "accepted controls should preserve their exact validated values");
        api.complete(controlsJobId, true, "controls applied");

        for (const std::string& invalidControls : {
                 R"({"type":"set_player_controls","steering":1.01,"throttle":0,"brake":0})",
                 R"({"type":"set_player_controls","steering":0,"throttle":-0.01,"brake":0})",
                 R"({"type":"set_player_controls","steering":0,"throttle":0,"brake":1.01})",
                 R"({"type":"set_player_controls","steering":1e309,"throttle":0,"brake":0})",
                 R"({"type":"set_player_controls","steering":0,"throttle":"0.5","brake":0})",
                 R"({"type":"set_player_controls","steering":0,"throttle":0})"}) {
            const auto invalid = client.Post("/api/v1/commands", invalidControls,
                                             "application/json");
            require(invalid && invalid->status == 400,
                    "invalid player control ranges and missing values should be rejected");
        }
        const auto releaseControls =
            client.Post("/api/v1/commands", R"({"type":"release_player_controls"})",
                        "application/json");
        require(releaseControls && releaseControls->status == 202,
                "physical player controls should be restorable");
        const auto releaseCommand = api.takeRuntimeCommand();
        require(releaseCommand &&
                    std::holds_alternative<openbus::app::ControlPlayerInputReleaseRequest>(
                        releaseCommand->payload),
                "control release should be delivered as a distinct game-thread command");
        api.complete(releaseCommand->jobId, true, "controls released");

        const auto engineKey =
            client.Post("/api/v1/commands",
                        R"({"type":"set_player_engine_key","pressed":true})",
                        "application/json");
        require(engineKey && engineKey->status == 202,
                "the fixed player engine key state should be accepted");
        const auto engineKeyCommand = api.takeRuntimeCommand();
        require(engineKeyCommand &&
                    std::get<openbus::app::ControlPlayerEngineKeyRequest>(
                        engineKeyCommand->payload)
                        .pressed,
                "engine key state should be queued without accepting arbitrary script actions");
        api.complete(engineKeyCommand->jobId, true, "engine key state applied");
        const auto engineKeyRelease =
            client.Post("/api/v1/commands",
                        R"({"type":"set_player_engine_key","pressed":false})",
                        "application/json");
        require(engineKeyRelease && engineKeyRelease->status == 202,
                "the fixed player engine key should support an explicit release");
        const auto engineKeyReleaseCommand = api.takeRuntimeCommand();
        require(engineKeyReleaseCommand &&
                    !std::get<openbus::app::ControlPlayerEngineKeyRequest>(
                         engineKeyReleaseCommand->payload)
                         .pressed,
                "engine key releases should be delivered through the same game-thread path");
        api.complete(engineKeyReleaseCommand->jobId, true, "engine key released");
        const auto invalidEngineKey =
            client.Post("/api/v1/commands",
                        R"({"type":"set_player_engine_key","pressed":"yes"})",
                        "application/json");
        require(invalidEngineKey && invalidEngineKey->status == 400,
                "engine key state must be an explicit boolean");

        const auto cockpitKey =
            client.Post("/api/v1/commands",
                        R"({"type":"toggle_player_cockpit_key"})",
                        "application/json");
        require(cockpitKey && cockpitKey->status == 202,
                "the fixed cockpit-key toggle should be accepted");
        const auto cockpitKeyCommand = api.takeRuntimeCommand();
        require(cockpitKeyCommand &&
                    std::holds_alternative<
                        openbus::app::ControlPlayerCockpitKeyToggleRequest>(
                        cockpitKeyCommand->payload),
                "the fixed cockpit-key event should be queued as a typed game-thread command");
        api.complete(cockpitKeyCommand->jobId, true, "cockpit key toggled");
        const auto cockpitKeyWithExtraField =
            client.Post("/api/v1/commands",
                        R"({"type":"toggle_player_cockpit_key","event":"arbitrary"})",
                        "application/json");
        require(cockpitKeyWithExtraField && cockpitKeyWithExtraField->status == 400,
                "the fixed cockpit-key command must reject extra event fields");

        const auto tripResponse =
            client.Post("/api/v1/commands",
                        R"({"type":"select_player_trip","line":"42","course_index":3,"trip_index":5})",
                        "application/json");
        require(tripResponse && tripResponse->status == 202,
                "a currently eligible map-schedule/HOF trip should be queued");
        const auto tripCommand = api.takeRuntimeCommand();
        require(tripCommand &&
                    std::holds_alternative<openbus::app::ControlPlayerTimetableRequest>(
                        tripCommand->payload),
                "trip selection should be delivered using an immutable controller selection");
        const auto& trip =
            std::get<openbus::app::ControlPlayerTimetableRequest>(tripCommand->payload);
        require(trip.line == "42" && trip.courseIndex == 3 && trip.tripIndex == 5,
                "trip selection should preserve existing catalog indices");
        api.complete(tripCommand->jobId, true, "trip selection applied");
        const auto unavailableTrip =
            client.Post("/api/v1/commands",
                        R"({"type":"select_player_trip","line":"99","course_index":3,"trip_index":5})",
                        "application/json");
        require(unavailableTrip && unavailableTrip->status == 409,
                "unavailable trips must be rejected against the published eligibility catalog");
        const auto negativeTripIndex =
            client.Post("/api/v1/commands",
                        R"({"type":"select_player_trip","line":"42","course_index":-1,"trip_index":5})",
                        "application/json");
        require(negativeTripIndex && negativeTripIndex->status == 400,
                "trip indices must be non-negative integers");
        state.selectableTimetableTrips.push_back({"42", 3, 5});
        api.publishState(state);
        const auto ambiguousTrip =
            client.Post("/api/v1/commands",
                        R"({"type":"select_player_trip","line":"42","course_index":3,"trip_index":5})",
                        "application/json");
        require(ambiguousTrip && ambiguousTrip->status == 409 &&
                    Json::parse(ambiguousTrip->body)["error"].get<std::string>().find(
                        "ambiguous") != std::string::npos,
                "ambiguous trip selectors must be rejected with an actionable error");

        const auto weatherResponse =
            client.Post("/api/v1/commands",
                        R"({"type":"set_weather","precipitation_type":1,"precipitation_rate":0.5,"temperature_celsius":12,"absolute_humidity_grams_per_cubic_meter":8,"sun_altitude_degrees":95})",
                        "application/json");
        require(weatherResponse && weatherResponse->status == 400,
                "out-of-range sun altitude should be rejected");
        const auto contentTypeResponse = client.Post("/api/v1/commands", "{}", "text/plain");
        require(contentTypeResponse && contentTypeResponse->status == 415,
                "non-JSON command bodies should be rejected");
        const auto jsonCharsetResponse =
            client.Post("/api/v1/commands",
                        R"({"type":"set_paused","paused":true})",
                        "application/json; charset=utf-8");
        require(jsonCharsetResponse && jsonCharsetResponse->status == 202,
                "JSON content types with a charset should be accepted");
        const auto queuedPauseJobId = responseJobId(jsonCharsetResponse);
        const auto pendingScenarioResponse =
            client.Post(
                "/api/v1/scenario",
                R"({"map":"Fixture","bus_configuration":"Vehicles/Test/Test.bus","spawn_in_bus":false,"year":2026,"month":12,"day":6,"time_seconds":43200})",
                "application/json");
        require(pendingScenarioResponse && pendingScenarioResponse->status == 202,
                "scenario request should be accepted while a runtime command is queued");
        const std::string pendingScenarioJobId = responseJobId(pendingScenarioResponse);
        const auto cancelledPauseJob = client.Get("/api/v1/jobs?id=" + queuedPauseJobId);
        require(cancelledPauseJob && cancelledPauseJob->status == 200 &&
                    Json::parse(cancelledPauseJob->body)["status"] == "failed",
                "queued runtime commands should fail explicitly when superseded by a scenario change");
        require(!api.takeRuntimeCommand(),
                "queued runtime commands must not be deferred into a replacement scenario");
        const auto pendingScenarioCommand = api.takeScenarioRequest();
        require(pendingScenarioCommand &&
                    pendingScenarioCommand->jobId == pendingScenarioJobId,
                "the pending scenario request should remain available to the menu");
        require(!std::get<openbus::app::ControlScenarioRequest>(
                    pendingScenarioCommand->payload)
                     .spawnInBus,
                "scenario requests should allow explicitly starting on foot");
        const std::string initialMapFailure =
            "Could not resolve Diligent map spline profile: missing.sli";
        api.complete(pendingScenarioJobId, false, initialMapFailure);
        const auto failedScenarioJob = client.Get("/api/v1/jobs?id=" + pendingScenarioJobId);
        require(failedScenarioJob && failedScenarioJob->status == 200 &&
                    Json::parse(failedScenarioJob->body)["status"] == "failed" &&
                    Json::parse(failedScenarioJob->body)["message"] == initialMapFailure,
                "initial map-load errors should be reported as failed scenario jobs");

        bool rejectedCapturePath = false;
        try {
            static_cast<void>(api.captureDirectoryForJob("../escape"));
        } catch (const std::invalid_argument&) {
            rejectedCapturePath = true;
        }
        require(rejectedCapturePath, "capture job IDs must not allow path traversal");

        api.stop();
        require(!api.enabled(), "HTTP API should stop cleanly");
        for (int iteration = 0; iteration < 20; ++iteration) {
            openbus::app::GameControlApi shortLived(fixture.path(), captureRoot);
            shortLived.start(0);
            shortLived.stop();
            require(!shortLived.enabled(), "immediate shutdown should complete");
        }
        std::cout << "Game control API probe passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Game control API probe failed: " << error.what() << '\n';
        return 1;
    }
}
