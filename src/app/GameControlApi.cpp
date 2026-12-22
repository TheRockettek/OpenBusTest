#include "app/GameControlApi.h"

#include "core/WeatherState.h"

#include <httplib.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <system_error>

namespace openbus::app {
namespace {

using Json = nlohmann::json;

constexpr std::size_t kMaximumRequestBytes = 16 * 1024;
constexpr std::size_t kMaximumQueuedCommands = 32;
constexpr std::size_t kMaximumStoredJobs = 128;

std::string environmentValue(const char* name) {
    const char* value = std::getenv(name);
    return value == nullptr ? std::string{} : std::string(value);
}

bool enabledEnvironmentValue(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return value == "1" || value == "true" || value == "yes" || value == "on";
}

std::uint16_t configuredPort() {
    const std::string value = environmentValue("OPENBUS_CONTROL_HTTP_PORT");
    if (value.empty()) {
        return 0;
    }

    unsigned int parsed = 0;
    const auto [end, error] = std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (error != std::errc{} || end != value.data() + value.size() || parsed > 65535) {
        throw std::invalid_argument("OPENBUS_CONTROL_HTTP_PORT must be an integer from 0 to 65535");
    }
    return static_cast<std::uint16_t>(parsed);
}

bool validMapName(std::string_view value) {
    return !value.empty() && value != "." && value != ".." && value.size() <= 128 &&
           value.find_first_of("/\\:") == std::string_view::npos &&
           std::none_of(value.begin(), value.end(),
                        [](unsigned char ch) { return ch < 0x20 || ch == 0x7f; });
}

std::filesystem::path validatedRelativePath(const std::string& value,
                                            const std::filesystem::path& root,
                                            std::string_view label) {
    if (value.empty() || value.size() > 512 || value.find('\\') != std::string::npos) {
        throw std::invalid_argument(std::string(label) +
                                    " must be a non-empty relative path using '/' separators");
    }
    std::u8string utf8Value;
    utf8Value.reserve(value.size());
    for (const unsigned char ch : value) {
        utf8Value.push_back(static_cast<char8_t>(ch));
    }
    const std::filesystem::path relative(utf8Value);
    if (relative.is_absolute() || relative.has_root_name() || relative.has_root_directory()) {
        throw std::invalid_argument(std::string(label) + " must be relative to the OMSI root");
    }
    for (const auto& component : relative) {
        if (component == "..") {
            throw std::invalid_argument(std::string(label) + " cannot contain '..'");
        }
    }

    const std::filesystem::path rootCanonical = std::filesystem::weakly_canonical(root);
    const std::filesystem::path resolved = std::filesystem::weakly_canonical(root / relative);
    auto rootIt = rootCanonical.begin();
    auto resolvedIt = resolved.begin();
    for (; rootIt != rootCanonical.end() && resolvedIt != resolved.end(); ++rootIt, ++resolvedIt) {
        if (*rootIt != *resolvedIt) {
            throw std::invalid_argument(std::string(label) + " resolves outside the OMSI root");
        }
    }
    if (rootIt != rootCanonical.end()) {
        throw std::invalid_argument(std::string(label) + " resolves outside the OMSI root");
    }
    return resolved;
}

void requireDateTime(int year, int month, int day, double timeSeconds) {
    const std::chrono::year_month_day date{std::chrono::year{year},
                                           std::chrono::month{static_cast<unsigned>(month)},
                                           std::chrono::day{static_cast<unsigned>(day)}};
    if (year < 1 || year > 9999 || !date.ok() || !std::isfinite(timeSeconds) || timeSeconds < 0.0 ||
        timeSeconds >= 86400.0) {
        throw std::invalid_argument(
            "date/time must be a valid calendar date and seconds in [0, 86400)");
    }
}

bool jsonNumber(const Json& value) {
    return value.is_number() && value.get<double>() == value.get<double>() &&
           std::isfinite(value.get<double>());
}

double numberField(const Json& body, const char* field) {
    const auto it = body.find(field);
    if (it == body.end() || !jsonNumber(*it)) {
        throw std::invalid_argument(std::string(field) + " must be a finite number");
    }
    return it->get<double>();
}

int integerField(const Json& body, const char* field) {
    const auto it = body.find(field);
    if (it == body.end() || !it->is_number_integer()) {
        throw std::invalid_argument(std::string(field) + " must be an integer");
    }
    const auto value = it->get<std::int64_t>();
    if (value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max()) {
        throw std::invalid_argument(std::string(field) + " is outside the supported integer range");
    }
    return static_cast<int>(value);
}

std::size_t indexField(const Json& body, const char* field) {
    const auto it = body.find(field);
    if (it == body.end() || (!it->is_number_unsigned() && !it->is_number_integer())) {
        throw std::invalid_argument(std::string(field) + " must be a non-negative integer");
    }
    if (it->is_number_unsigned()) {
        const auto value = it->get<std::uint64_t>();
        if (value > std::numeric_limits<std::size_t>::max()) {
            throw std::invalid_argument(std::string(field) + " is outside the supported range");
        }
        return static_cast<std::size_t>(value);
    }
    const auto value = it->get<std::int64_t>();
    if (value < 0 || static_cast<std::uint64_t>(value) > std::numeric_limits<std::size_t>::max()) {
        throw std::invalid_argument(std::string(field) + " is outside the supported range");
    }
    return static_cast<std::size_t>(value);
}

bool isJsonContentType(std::string value) {
    const auto separator = value.find(';');
    value.resize(separator == std::string::npos ? value.size() : separator);
    const auto first = value.find_first_not_of(" \t");
    const auto last = value.find_last_not_of(" \t");
    if (first == std::string::npos) {
        return false;
    }
    value = value.substr(first, last - first + 1);
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return value == "application/json";
}

void requireOnlyFields(const Json& body, std::initializer_list<std::string_view> allowed) {
    for (auto field = body.begin(); field != body.end(); ++field) {
        const auto name = field.key();
        if (std::find(allowed.begin(), allowed.end(), name) == allowed.end()) {
            throw std::invalid_argument("unsupported field '" + name + "'");
        }
    }
}

std::string stringField(const Json& body, const char* field, std::size_t maximumLength) {
    const auto it = body.find(field);
    if (it == body.end() || !it->is_string()) {
        throw std::invalid_argument(std::string(field) + " must be a string");
    }
    const std::string value = it->get<std::string>();
    if (value.empty() || value.size() > maximumLength ||
        std::any_of(value.begin(), value.end(),
                    [](unsigned char ch) { return ch < 0x20 || ch == 0x7f; })) {
        throw std::invalid_argument(std::string(field) +
                                    " is empty, too long, or contains control characters");
    }
    return value;
}

void optionalNumber(const Json& body, const char* field, std::optional<double>& output) {
    const auto it = body.find(field);
    if (it == body.end() || it->is_null()) {
        return;
    }
    if (!jsonNumber(*it)) {
        throw std::invalid_argument(std::string(field) + " must be a finite number or null");
    }
    output = it->get<double>();
}

template <std::size_t Size>
Json optionalArrayJson(const std::optional<std::array<double, Size>>& value) {
    if (!value.has_value() || std::any_of(value->begin(), value->end(), [](double component) {
            return !std::isfinite(component);
        })) {
        return nullptr;
    }
    return *value;
}

Json toJson(const ControlStateSnapshot& state) {
    const auto optionalNumberJson = [](const std::optional<double>& value) -> Json {
        return value.has_value() && std::isfinite(*value) ? Json(*value) : Json(nullptr);
    };
    Json selectableTrips = Json::array();
    for (const ControlTimetableTrip& trip : state.selectableTimetableTrips) {
        selectableTrips.push_back({{"line", trip.line},
                                   {"course_index", trip.courseIndex},
                                   {"trip_index", trip.tripIndex}});
    }
    Json playerBus = nullptr;
    if (state.playerBus.has_value()) {
        Json wheels = Json::array();
        for (const ControlWheelTelemetrySnapshot& wheel : state.playerBus->wheels) {
            wheels.push_back(
                {{"position_meters", optionalArrayJson(wheel.positionMeters)},
                 {"orientation_matrix_row_major",
                  optionalArrayJson(wheel.orientationMatrixRowMajor)},
                 {"steering_angle_radians", optionalNumberJson(wheel.steeringAngleRadians)},
                 {"rotation_angle_radians", optionalNumberJson(wheel.rotationAngleRadians)},
                 {"suspension_slider_travel_meters",
                  optionalNumberJson(wheel.suspensionSliderTravelMeters)}});
        }
        playerBus = {
            {"position_meters", optionalArrayJson(state.playerBus->positionMeters)},
            {"orientation_matrix_row_major",
             optionalArrayJson(state.playerBus->orientationMatrixRowMajor)},
            {"speed_meters_per_second", optionalNumberJson(state.playerBus->speedMetersPerSecond)},
            {"velocity_meters_per_second",
             optionalArrayJson(state.playerBus->velocityMetersPerSecond)},
            {"steering_target_angle_radians",
             optionalNumberJson(state.playerBus->steeringTargetAngleRadians)},
            {"physics_frozen", state.playerBus->physicsFrozen},
            {"wheels", std::move(wheels)}};
    }
    return Json{
        {"ready", state.ready},
        {"phase", state.phase},
        {"map", state.mapName},
        {"map_year_metadata", Json::array({state.mapYearMetadataStart, state.mapYearMetadataEnd})},
        {"bus_configuration", state.busConfiguration},
        {"hof_configuration", state.hofConfiguration},
        {"capture_ready", state.captureReady},
        {"calendar",
         {{"year", state.year},
          {"month", state.month},
          {"day", state.day},
          {"time_seconds", state.timeSeconds}}},
        {"simulation_time_seconds", state.simulationTimeSeconds},
        {"paused", state.paused},
        {"traffic_vehicle_count", state.trafficVehicleCount},
        {"passenger_route_count", state.passengerRouteCount},
        {"waiting_passenger_count", state.waitingPassengerCount},
        {"timetable",
         {{"line_count", state.timetableLineCount},
          {"course_count", state.timetableCourseCount},
          {"trip_count", state.timetableTripCount},
          {"selected_line", state.selectedTimetableLine},
          {"selectable_trips", std::move(selectableTrips)}}},
        {"player_bus", std::move(playerBus)},
        {"main_display_powered",
         state.mainDisplayPowered.has_value() ? Json(*state.mainDisplayPowered) : Json(nullptr)},
        {"weather",
         {{"precipitation_type", state.weather.precipitationType},
          {"precipitation_rate", state.weather.precipitationRate},
          {"temperature_celsius", state.weather.temperatureCelsius},
          {"absolute_humidity_grams_per_cubic_meter",
           state.weather.absoluteHumidityGramsPerCubicMeter},
          {"visibility_meters", optionalNumberJson(state.weather.visibilityMeters)},
          {"brightness", optionalNumberJson(state.weather.brightness)},
          {"wind_direction_degrees", optionalNumberJson(state.weather.windDirectionDegrees)},
          {"wind_speed_meters_per_second",
           optionalNumberJson(state.weather.windSpeedMetersPerSecond)},
          {"cloud_base_above_ground_meters",
           optionalNumberJson(state.weather.cloudBaseAboveGroundMeters)},
          {"fog_top_above_ground_meters",
           optionalNumberJson(state.weather.fogTopAboveGroundMeters)}}},
        {"last_error", state.lastError}};
}

Json toJson(const ControlJob& job) {
    const char* status = "queued";
    switch (job.status) {
    case ControlJobStatus::Queued:
        status = "queued";
        break;
    case ControlJobStatus::Running:
        status = "running";
        break;
    case ControlJobStatus::Succeeded:
        status = "succeeded";
        break;
    case ControlJobStatus::Failed:
        status = "failed";
        break;
    }
    return Json{{"id", job.id}, {"status", status}, {"message", job.message}};
}

bool matchesLoopbackHost(const httplib::Request& request, std::uint16_t port) {
    if (request.has_header("Origin")) {
        return false;
    }
    const std::string host = request.get_header_value("Host");
    const std::string portSuffix = ":" + std::to_string(port);
    return host == "127.0.0.1" || host == "localhost" || host == "127.0.0.1" + portSuffix ||
           host == "localhost" + portSuffix;
}

} // namespace

struct GameControlApi::Impl {
    explicit Impl(std::filesystem::path root, std::filesystem::path captures)
        : omsiRoot(std::move(root)), captureRoot(std::move(captures)) {}

    std::filesystem::path omsiRoot;
    std::filesystem::path captureRoot;
    mutable std::mutex mutex;
    std::deque<ControlCommand> commands;
    std::map<std::string, ControlJob, std::less<>> jobs;
    ControlStateSnapshot currentState;
    std::uint64_t nextJobNumber = 1;
    std::uint16_t boundPort = 0;
    bool isRunning = false;
    std::atomic<bool> listenerExited{false};
    httplib::Server server;
    std::thread listener;
};

GameControlApi::GameControlApi(std::filesystem::path omsiRoot, std::filesystem::path captureRoot)
    : impl_(std::make_unique<Impl>(std::move(omsiRoot), std::move(captureRoot))) {}

GameControlApi::~GameControlApi() {
    stop();
}

bool GameControlApi::startFromEnvironment() {
    if (!enabledEnvironmentValue(environmentValue("OPENBUS_CONTROL_HTTP"))) {
        return false;
    }
    start(configuredPort());
    return true;
}

void GameControlApi::start(std::uint16_t requestedPort) {
    if (impl_->isRunning) {
        throw std::logic_error("game control HTTP service is already running");
    }
    impl_->server.set_payload_max_length(kMaximumRequestBytes);
    impl_->server.set_read_timeout(5, 0);
    impl_->server.set_write_timeout(5, 0);
    impl_->server.new_task_queue = [] { return new httplib::ThreadPool(2); };

    const auto setJson = [](httplib::Response& response, int status, const Json& body) {
        response.status = status;
        response.set_content(body.dump(), "application/json; charset=utf-8");
        response.set_header("Cache-Control", "no-store");
    };
    const auto rejectHost = [this, setJson](const httplib::Request& request,
                                            httplib::Response& response) {
        if (matchesLoopbackHost(request, impl_->boundPort)) {
            return false;
        }
        setJson(response, 403, Json{{"error", "request host/origin is not allowed"}});
        return true;
    };
    const auto enqueue = [this](ControlCommandPayload payload) -> std::optional<ControlJob> {
        std::lock_guard lock(impl_->mutex);
        const bool isScenario = std::holds_alternative<ControlScenarioRequest>(payload);
        const auto pendingScenario =
            std::find_if(impl_->commands.begin(), impl_->commands.end(), [](const auto& command) {
                return std::holds_alternative<ControlScenarioRequest>(command.payload);
            });
        if (isScenario && pendingScenario != impl_->commands.end()) {
            return ControlJob{"", ControlJobStatus::Failed,
                              "a scenario request is already pending"};
        }
        if (!isScenario && pendingScenario != impl_->commands.end()) {
            return ControlJob{
                "", ControlJobStatus::Failed,
                "runtime commands are unavailable while a scenario change is pending"};
        }
        if (isScenario) {
            for (auto command = impl_->commands.begin(); command != impl_->commands.end();) {
                const auto job = impl_->jobs.find(command->jobId);
                if (job != impl_->jobs.end()) {
                    job->second.status = ControlJobStatus::Failed;
                    job->second.message = "cancelled because a scenario change was requested";
                }
                command = impl_->commands.erase(command);
            }
        }
        if (impl_->commands.size() >= kMaximumQueuedCommands) {
            return std::nullopt;
        }
        if (!isScenario && !impl_->currentState.ready) {
            return ControlJob{"", ControlJobStatus::Failed,
                              "runtime controls require a loaded scenario"};
        }
        if (std::holds_alternative<ControlCaptureRequest>(payload) &&
            !impl_->currentState.captureReady) {
            return ControlJob{"", ControlJobStatus::Failed, "capture requires a ready player bus"};
        }
        const std::string id = "job-" + std::to_string(impl_->nextJobNumber++);
        ControlJob job{id, ControlJobStatus::Queued, "command queued for the game thread"};
        impl_->commands.push_back(ControlCommand{id, std::move(payload)});
        impl_->jobs.emplace(id, job);
        while (impl_->jobs.size() > kMaximumStoredJobs) {
            const auto oldest =
                std::find_if(impl_->jobs.begin(), impl_->jobs.end(), [](const auto& entry) {
                    return entry.second.status == ControlJobStatus::Succeeded ||
                           entry.second.status == ControlJobStatus::Failed;
                });
            if (oldest == impl_->jobs.end()) {
                break;
            }
            impl_->jobs.erase(oldest);
        }
        return job;
    };

    impl_->server.Get("/api/v1/health",
                      [this, rejectHost, setJson](const auto& request, auto& response) {
                          if (rejectHost(request, response)) {
                              return;
                          }
                          const auto snapshot = state();
                          setJson(response, 200,
                                  Json{{"status", snapshot.ready ? "ready" : snapshot.phase},
                                       {"enabled", true},
                                       {"port", impl_->boundPort}});
                      });
    impl_->server.Get("/api/v1/state",
                      [this, rejectHost, setJson](const auto& request, auto& response) {
                          if (rejectHost(request, response)) {
                              return;
                          }
                          setJson(response, 200, toJson(state()));
                      });
    impl_->server.Get(
        "/api/v1/jobs", [this, rejectHost, setJson](const auto& request, auto& response) {
            if (rejectHost(request, response)) {
                return;
            }
            const std::string id = request.get_param_value("id");
            if (id.empty()) {
                setJson(response, 400, Json{{"error", "query parameter 'id' is required"}});
                return;
            }
            const auto result = job(id);
            if (!result) {
                setJson(response, 404, Json{{"error", "job not found"}});
                return;
            }
            setJson(response, 200, toJson(*result));
        });
    impl_->server.Post("/api/v1/scenario", [this, rejectHost, setJson, enqueue](const auto& request,
                                                                                auto& response) {
        if (rejectHost(request, response)) {
            return;
        }
        try {
            if (!isJsonContentType(request.get_header_value("Content-Type"))) {
                setJson(response, 415, Json{{"error", "Content-Type must be application/json"}});
                return;
            }
            const Json body = Json::parse(request.body);
            if (!body.is_object()) {
                throw std::invalid_argument("request body must be a JSON object");
            }
            requireOnlyFields(body,
                              {"map", "bus_configuration", "hof_configuration", "spawn_entry_point",
                               "year", "spawn_in_bus", "month", "day", "time_seconds"});
            ControlScenarioRequest scenario;
            scenario.mapName = stringField(body, "map", 128);
            if (!validMapName(scenario.mapName)) {
                throw std::invalid_argument("map must be a single safe directory name");
            }
            const auto mapDirectory =
                validatedRelativePath("maps/" + scenario.mapName, impl_->omsiRoot, "map");
            if (!std::filesystem::is_regular_file(mapDirectory / "global.cfg")) {
                throw std::invalid_argument("map must contain maps/<map>/global.cfg");
            }
            scenario.busConfiguration = stringField(body, "bus_configuration", 512);
            const auto busPath = validatedRelativePath(scenario.busConfiguration, impl_->omsiRoot,
                                                       "bus_configuration");
            if (busPath.extension() != ".bus" || !std::filesystem::is_regular_file(busPath)) {
                throw std::invalid_argument(
                    "bus_configuration must identify an installed .bus file");
            }
            if (body.contains("hof_configuration") && !body["hof_configuration"].is_null()) {
                const std::string hofConfiguration = stringField(body, "hof_configuration", 512);
                scenario.hofConfigurationPath =
                    validatedRelativePath(hofConfiguration, impl_->omsiRoot, "hof_configuration");
                if (scenario.hofConfigurationPath.extension() != ".hof" ||
                    !std::filesystem::is_regular_file(scenario.hofConfigurationPath)) {
                    throw std::invalid_argument(
                        "hof_configuration must identify an installed .hof file");
                }
            }
            if (body.contains("spawn_entry_point") && !body["spawn_entry_point"].is_null()) {
                scenario.spawnEntryPoint = stringField(body, "spawn_entry_point", 128);
            }
            if (body.contains("spawn_in_bus")) {
                if (!body["spawn_in_bus"].is_boolean()) {
                    throw std::invalid_argument("spawn_in_bus must be a boolean");
                }
                scenario.spawnInBus = body["spawn_in_bus"].get<bool>();
            }
            scenario.year = integerField(body, "year");
            scenario.month = integerField(body, "month");
            scenario.day = integerField(body, "day");
            scenario.timeSeconds = numberField(body, "time_seconds");
            requireDateTime(scenario.year, scenario.month, scenario.day, scenario.timeSeconds);
            auto created = enqueue(std::move(scenario));
            if (!created) {
                setJson(response, 503, Json{{"error", "command queue is full"}});
                return;
            }
            if (created->id.empty()) {
                setJson(response, 409, Json{{"error", created->message}});
                return;
            }
            setJson(response, 202, toJson(*created));
        } catch (const std::exception& error) {
            setJson(response, 400, Json{{"error", error.what()}});
        }
    });
    impl_->server.Post("/api/v1/commands", [this, rejectHost, setJson, enqueue](const auto& request,
                                                                                auto& response) {
        if (rejectHost(request, response)) {
            return;
        }
        try {
            if (!isJsonContentType(request.get_header_value("Content-Type"))) {
                setJson(response, 415, Json{{"error", "Content-Type must be application/json"}});
                return;
            }
            const Json body = Json::parse(request.body);
            if (!body.is_object() || !body.contains("type") || !body["type"].is_string()) {
                throw std::invalid_argument("request body must contain a string 'type'");
            }
            const std::string type = body["type"].get<std::string>();
            ControlCommandPayload payload;
            if (type == "set_clock") {
                requireOnlyFields(body, {"type", "year", "month", "day", "time_seconds"});
                ControlCalendarRequest clock;
                clock.year = integerField(body, "year");
                clock.month = integerField(body, "month");
                clock.day = integerField(body, "day");
                clock.timeSeconds = numberField(body, "time_seconds");
                requireDateTime(clock.year, clock.month, clock.day, clock.timeSeconds);
                payload = clock;
            } else if (type == "set_weather") {
                requireOnlyFields(body,
                                  {"type", "precipitation_type", "precipitation_rate",
                                   "temperature_celsius", "absolute_humidity_grams_per_cubic_meter",
                                   "visibility_meters", "brightness", "wind_direction_degrees",
                                   "wind_speed_meters_per_second", "cloud_base_above_ground_meters",
                                   "fog_top_above_ground_meters", "sun_altitude_degrees"});
                ControlWeatherRequest weather;
                weather.weather.precipitationType = integerField(body, "precipitation_type");
                weather.weather.precipitationRate = numberField(body, "precipitation_rate");
                weather.weather.temperatureCelsius = numberField(body, "temperature_celsius");
                weather.weather.absoluteHumidityGramsPerCubicMeter =
                    numberField(body, "absolute_humidity_grams_per_cubic_meter");
                optionalNumber(body, "visibility_meters", weather.weather.visibilityMeters);
                optionalNumber(body, "brightness", weather.weather.brightness);
                optionalNumber(body, "wind_direction_degrees",
                               weather.weather.windDirectionDegrees);
                optionalNumber(body, "wind_speed_meters_per_second",
                               weather.weather.windSpeedMetersPerSecond);
                optionalNumber(body, "cloud_base_above_ground_meters",
                               weather.weather.cloudBaseAboveGroundMeters);
                optionalNumber(body, "fog_top_above_ground_meters",
                               weather.weather.fogTopAboveGroundMeters);
                std::optional<double> sunAltitude;
                optionalNumber(body, "sun_altitude_degrees", sunAltitude);
                if (sunAltitude && (*sunAltitude < -90.0 || *sunAltitude > 90.0)) {
                    throw std::invalid_argument("sun_altitude_degrees must be in [-90, 90]");
                }
                weather.sunAltitudeDegrees = sunAltitude;
                openbus::validateWeatherState(weather.weather);
                payload = std::move(weather);
            } else if (type == "set_driver_view") {
                requireOnlyFields(body, {"type", "view_index"});
                const int viewIndex = integerField(body, "view_index");
                if (viewIndex < 0 || viewIndex > 255) {
                    throw std::invalid_argument("view_index must be in [0, 255]");
                }
                payload = ControlCameraRequest{viewIndex};
            } else if (type == "set_paused") {
                requireOnlyFields(body, {"type", "paused"});
                const auto it = body.find("paused");
                if (it == body.end() || !it->is_boolean()) {
                    throw std::invalid_argument("paused must be a boolean");
                }
                payload = ControlPauseRequest{it->get<bool>()};
            } else if (type == "capture_views") {
                requireOnlyFields(body, {"type"});
                payload = ControlCaptureRequest{};
            } else if (type == "set_player_controls") {
                requireOnlyFields(body, {"type", "steering", "throttle", "brake"});
                ControlPlayerInputRequest controls;
                controls.steering = numberField(body, "steering");
                controls.throttle = numberField(body, "throttle");
                controls.brake = numberField(body, "brake");
                if (controls.steering < -1.0 || controls.steering > 1.0) {
                    throw std::invalid_argument("steering must be in [-1, 1]");
                }
                if (controls.throttle < 0.0 || controls.throttle > 1.0) {
                    throw std::invalid_argument("throttle must be in [0, 1]");
                }
                if (controls.brake < 0.0 || controls.brake > 1.0) {
                    throw std::invalid_argument("brake must be in [0, 1]");
                }
                payload = controls;
            } else if (type == "release_player_controls") {
                requireOnlyFields(body, {"type"});
                payload = ControlPlayerInputReleaseRequest{};
            } else if (type == "set_player_engine_key") {
                requireOnlyFields(body, {"type", "pressed"});
                const auto pressed = body.find("pressed");
                if (pressed == body.end() || !pressed->is_boolean()) {
                    throw std::invalid_argument("pressed must be a boolean");
                }
                payload = ControlPlayerEngineKeyRequest{pressed->get<bool>()};
            } else if (type == "toggle_player_cockpit_key") {
                requireOnlyFields(body, {"type"});
                payload = ControlPlayerCockpitKeyToggleRequest{};
            } else if (type == "select_player_trip") {
                requireOnlyFields(body, {"type", "line", "course_index", "trip_index"});
                ControlPlayerTimetableRequest selection;
                selection.line = stringField(body, "line", 128);
                selection.courseIndex = indexField(body, "course_index");
                selection.tripIndex = indexField(body, "trip_index");
                const ControlStateSnapshot snapshot = state();
                const auto matches = std::count_if(
                    snapshot.selectableTimetableTrips.begin(),
                    snapshot.selectableTimetableTrips.end(), [&](const ControlTimetableTrip& trip) {
                        return trip.line == selection.line &&
                               trip.courseIndex == selection.courseIndex &&
                               trip.tripIndex == selection.tripIndex;
                    });
                if (matches == 0) {
                    setJson(response, 409,
                            Json{{"error",
                                  "trip is unavailable or ambiguous for the current map schedules "
                                  "and selected bus HOF; refresh /api/v1/state and choose a listed "
                                  "line/course_index/trip_index"}});
                    return;
                }
                if (matches != 1) {
                    setJson(response, 409,
                            Json{{"error",
                                  "trip selection is ambiguous in the current timetable catalog"}});
                    return;
                }
                payload = std::move(selection);
            } else {
                throw std::invalid_argument("unsupported command type");
            }

            auto created = enqueue(std::move(payload));
            if (!created) {
                setJson(response, 503, Json{{"error", "command queue is full"}});
                return;
            }
            if (created->id.empty()) {
                setJson(response, 409, Json{{"error", created->message}});
                return;
            }
            setJson(response, 202, toJson(*created));
        } catch (const std::exception& error) {
            setJson(response, 400, Json{{"error", error.what()}});
        }
    });
    impl_->server.set_error_handler([setJson](const auto&, auto& response) {
        if (response.status == 404) {
            setJson(response, 404, Json{{"error", "endpoint not found"}});
        }
    });

    int boundPort = 0;
    if (requestedPort == 0) {
        boundPort = impl_->server.bind_to_any_port("127.0.0.1");
    } else {
        if (!impl_->server.bind_to_port("127.0.0.1", requestedPort)) {
            throw std::runtime_error("could not bind game control HTTP service to 127.0.0.1:" +
                                     std::to_string(requestedPort));
        }
        boundPort = requestedPort;
    }
    if (boundPort <= 0 || boundPort > 65535) {
        throw std::runtime_error("could not bind game control HTTP service to loopback");
    }
    impl_->boundPort = static_cast<std::uint16_t>(boundPort);
    impl_->isRunning = true;
    impl_->listenerExited = false;
    impl_->listener = std::thread([this] {
        if (!impl_->server.listen_after_bind()) {
            std::lock_guard lock(impl_->mutex);
            impl_->currentState.lastError = "game control HTTP listener stopped unexpectedly";
            impl_->currentState.phase = "listener_error";
        }
        impl_->listenerExited.store(true, std::memory_order_release);
    });
    while (!impl_->server.is_running() &&
           !impl_->listenerExited.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    if (impl_->listenerExited.load(std::memory_order_acquire)) {
        impl_->listener.join();
        impl_->isRunning = false;
        impl_->boundPort = 0;
        throw std::runtime_error("game control HTTP listener failed to start");
    }
}

void GameControlApi::stop() {
    if (!impl_ || !impl_->isRunning) {
        return;
    }
    impl_->server.stop();
    if (impl_->listener.joinable()) {
        impl_->listener.join();
    }
    impl_->isRunning = false;
    impl_->boundPort = 0;
}

bool GameControlApi::enabled() const noexcept {
    return impl_->isRunning;
}

std::uint16_t GameControlApi::port() const noexcept {
    return impl_->boundPort;
}

const std::filesystem::path& GameControlApi::omsiRoot() const noexcept {
    return impl_->omsiRoot;
}

const std::filesystem::path& GameControlApi::captureRoot() const noexcept {
    return impl_->captureRoot;
}

void GameControlApi::publishState(ControlStateSnapshot snapshot) {
    std::lock_guard lock(impl_->mutex);
    impl_->currentState = std::move(snapshot);
}

ControlStateSnapshot GameControlApi::state() const {
    std::lock_guard lock(impl_->mutex);
    return impl_->currentState;
}

bool GameControlApi::hasPendingScenario() const {
    std::lock_guard lock(impl_->mutex);
    return std::any_of(impl_->commands.begin(), impl_->commands.end(), [](const auto& command) {
        return std::holds_alternative<ControlScenarioRequest>(command.payload);
    });
}

std::optional<ControlCommand> GameControlApi::takeScenarioRequest() {
    std::lock_guard lock(impl_->mutex);
    const auto found =
        std::find_if(impl_->commands.begin(), impl_->commands.end(), [](const auto& command) {
            return std::holds_alternative<ControlScenarioRequest>(command.payload);
        });
    if (found == impl_->commands.end()) {
        return std::nullopt;
    }
    ControlCommand result = std::move(*found);
    impl_->commands.erase(found);
    auto job = impl_->jobs.find(result.jobId);
    if (job != impl_->jobs.end()) {
        job->second.status = ControlJobStatus::Running;
        job->second.message = "scenario selection is being applied";
    }
    return result;
}

std::optional<ControlCommand> GameControlApi::takeRuntimeCommand() {
    std::lock_guard lock(impl_->mutex);
    if (std::any_of(impl_->commands.begin(), impl_->commands.end(), [](const auto& command) {
            return std::holds_alternative<ControlScenarioRequest>(command.payload);
        })) {
        return std::nullopt;
    }
    const auto found =
        std::find_if(impl_->commands.begin(), impl_->commands.end(), [](const auto& command) {
            return !std::holds_alternative<ControlScenarioRequest>(command.payload);
        });
    if (found == impl_->commands.end()) {
        return std::nullopt;
    }
    ControlCommand result = std::move(*found);
    impl_->commands.erase(found);
    auto job = impl_->jobs.find(result.jobId);
    if (job != impl_->jobs.end()) {
        job->second.status = ControlJobStatus::Running;
        job->second.message = "command is being applied on the game thread";
    }
    return result;
}

void GameControlApi::markRunning(const std::string& jobId) {
    std::lock_guard lock(impl_->mutex);
    const auto found = impl_->jobs.find(jobId);
    if (found != impl_->jobs.end()) {
        found->second.status = ControlJobStatus::Running;
        found->second.message = "command is being applied";
    }
}

void GameControlApi::complete(const std::string& jobId, bool succeeded, std::string message) {
    std::lock_guard lock(impl_->mutex);
    const auto found = impl_->jobs.find(jobId);
    if (found != impl_->jobs.end()) {
        found->second.status = succeeded ? ControlJobStatus::Succeeded : ControlJobStatus::Failed;
        found->second.message = std::move(message);
    }
}

std::optional<ControlJob> GameControlApi::job(const std::string& jobId) const {
    std::lock_guard lock(impl_->mutex);
    const auto found = impl_->jobs.find(jobId);
    if (found == impl_->jobs.end()) {
        return std::nullopt;
    }
    return found->second;
}

std::filesystem::path GameControlApi::captureDirectoryForJob(const std::string& jobId) const {
    if (jobId.empty() || std::any_of(jobId.begin(), jobId.end(), [](unsigned char ch) {
            return !std::isalnum(ch) && ch != '-';
        })) {
        throw std::invalid_argument("invalid capture job identifier");
    }
    return impl_->captureRoot / jobId;
}

void GameControlApi::writeCaptureManifest(const std::string& jobId) const {
    const auto directory = captureDirectoryForJob(jobId);
    std::error_code error;
    std::filesystem::create_directories(directory, error);
    if (error) {
        throw std::runtime_error("failed to create capture directory: " + error.message());
    }
    std::ofstream output(directory / "manifest.json", std::ios::binary | std::ios::trunc);
    if (!output) {
        throw std::runtime_error("failed to open capture manifest for writing");
    }
    output << Json{{"job_id", jobId},
                   {"state", toJson(state())},
                   {"omsi_root", impl_->omsiRoot.string()},
                   {"capture_directory", directory.string()}}
                  .dump(2)
           << '\n';
    output.flush();
    if (!output) {
        throw std::runtime_error("failed to write capture manifest");
    }
}

} // namespace openbus::app
