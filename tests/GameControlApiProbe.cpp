#include "app/GameControlApi.h"

#include <httplib.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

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

std::string responseJobId(const httplib::Result& response) {
    require(response != nullptr, "HTTP request should return a response");
    const Json body = Json::parse(response->body);
    require(body.contains("id") && body["id"].is_string(), "accepted command should include a job id");
    return body["id"].get<std::string>();
}

} // namespace

int main() {
    try {
        TemporaryDirectory fixture;
        const auto captureRoot = fixture.path() / "captures";
        openbus::app::GameControlApi api(fixture.path(), captureRoot);
        require(!api.enabled(), "HTTP API should be disabled until explicitly started");
        api.start(0);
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
        api.publishState(state);
        const auto stateResponse = client.Get("/api/v1/state");
        require(stateResponse && stateResponse->status == 200 &&
                    Json::parse(stateResponse->body)["map_year_metadata"] ==
                        Json::array({"2005", "2016"}) &&
                    Json::parse(stateResponse->body)["hof_configuration"] ==
                        "Vehicles/Test/Test.hof" &&
                    Json::parse(stateResponse->body)["capture_ready"] == false,
                "state should expose map metadata and selected HOF configuration");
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
        std::cout << "Game control API probe passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Game control API probe failed: " << error.what() << '\n';
        return 1;
    }
}
