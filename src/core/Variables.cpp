#include "core/Variables.h"
#include "core/PassengerVariables.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <ctime>
#include <limits>
#include <stdexcept>
#include <unordered_set>

namespace {

std::uint64_t nextStringIdentity() {
    static std::atomic<std::uint64_t> identity{1};
    return identity.fetch_add(1, std::memory_order_relaxed);
}

} // namespace

namespace {

std::optional<double> interpolateOptionalWeatherValue(const std::optional<double>& from,
                                                      const std::optional<double>& to,
                                                      double amount) {
    if (from && to) {
        return *from + (*to - *from) * amount;
    }
    return amount < 1.0 ? from : to;
}

std::optional<double> interpolateWindDirection(const std::optional<double>& from,
                                               const std::optional<double>& to, double amount) {
    if (!from || !to) {
        return amount < 1.0 ? from : to;
    }
    const double delta = std::remainder(*to - *from, 360.0);
    double direction = std::fmod(*from + delta * amount, 360.0);
    if (direction < 0.0) {
        direction += 360.0;
    }
    return direction;
}

openbus::WeatherState interpolateWeather(const openbus::WeatherState& from,
                                         const openbus::WeatherState& to, double amount) {
    const bool complete = amount >= 1.0;
    openbus::WeatherState result = from;
    result.precipitationType = complete ? to.precipitationType : from.precipitationType;
    result.precipitationRate =
        from.precipitationRate + (to.precipitationRate - from.precipitationRate) * amount;
    result.temperatureCelsius =
        from.temperatureCelsius + (to.temperatureCelsius - from.temperatureCelsius) * amount;
    result.absoluteHumidityGramsPerCubicMeter =
        from.absoluteHumidityGramsPerCubicMeter +
        (to.absoluteHumidityGramsPerCubicMeter - from.absoluteHumidityGramsPerCubicMeter) * amount;
    result.visibilityMeters =
        interpolateOptionalWeatherValue(from.visibilityMeters, to.visibilityMeters, amount);
    result.brightness = interpolateOptionalWeatherValue(from.brightness, to.brightness, amount);
    result.windDirectionDegrees =
        interpolateWindDirection(from.windDirectionDegrees, to.windDirectionDegrees, amount);
    result.windSpeedMetersPerSecond = interpolateOptionalWeatherValue(
        from.windSpeedMetersPerSecond, to.windSpeedMetersPerSecond, amount);
    result.cloudBaseAboveGroundMeters = interpolateOptionalWeatherValue(
        from.cloudBaseAboveGroundMeters, to.cloudBaseAboveGroundMeters, amount);
    result.fogTopAboveGroundMeters = interpolateOptionalWeatherValue(
        from.fogTopAboveGroundMeters, to.fogTopAboveGroundMeters, amount);
    result.cloudType = complete ? to.cloudType : from.cloudType;
    result.atmosphericPressureHectopascals = interpolateOptionalWeatherValue(
        from.atmosphericPressureHectopascals, to.atmosphericPressureHectopascals, amount);
    if (complete) {
        result.omsiFogHeight = to.omsiFogHeight;
        result.omsiPrecipitationParameters = to.omsiPrecipitationParameters;
        result.omsiGroundWetness = to.omsiGroundWetness;
        result.omsiSnow = to.omsiSnow;
        result.omsiSnowOnRoad = to.omsiSnowOnRoad;
    }
    openbus::validateWeatherState(result);
    return result;
}

} // namespace

Variables::Variables(ScriptObjectKind objectKind)
    : objectKind_(objectKind), stringIdentity_(nextStringIdentity()) {}

Variables::Variables(const Variables& other)
    : values_(other.values_), strings_(other.strings_), objectKind_(other.objectKind_),
      stringIdentity_(nextStringIdentity()),
      explicitSceneryNightlight_(other.explicitSceneryNightlight_) {}

Variables::Variables(Variables&& other)
    : values_(std::move(other.values_)), strings_(std::move(other.strings_)),
      objectKind_(other.objectKind_), stringIdentity_(nextStringIdentity()),
      explicitSceneryNightlight_(other.explicitSceneryNightlight_) {
    ++other.stringRevision_;
}

Variables& Variables::operator=(const Variables& other) {
    if (this == &other) {
        return *this;
    }
    const bool stringsChanged = strings_ != other.strings_;
    values_ = other.values_;
    strings_ = other.strings_;
    objectKind_ = other.objectKind_;
    explicitSceneryNightlight_ = other.explicitSceneryNightlight_;
    if (stringsChanged) {
        ++stringRevision_;
    }
    return *this;
}

Variables& Variables::operator=(Variables&& other) {
    if (this == &other) {
        return *this;
    }
    const bool stringsChanged = strings_ != other.strings_;
    values_ = std::move(other.values_);
    strings_ = std::move(other.strings_);
    objectKind_ = other.objectKind_;
    explicitSceneryNightlight_ = other.explicitSceneryNightlight_;
    if (stringsChanged) {
        ++stringRevision_;
    }
    ++other.stringRevision_;
    return *this;
}

// void Variables::configure(std::initializer_list<VariableDefinition> definitions) {
//     for (const VariableDefinition& definition : definitions) {
//         if (!definition.name.empty()) {
//             values_.try_emplace(definition.name, definition.value);
//         }
//     }
// }

void Variables::declare(const std::string& name) {
    if (name.empty()) {
        return;
    }
    values_.try_emplace(name, 0.0);
}

void Variables::declareString(const std::string& name) {
    if (name.empty()) {
        return;
    }
    if (strings_.try_emplace(name).second) {
        ++stringRevision_;
    }
}

bool Variables::has(const std::string& name) const {
    return values_.find(name) != values_.end();
}

bool Variables::hasExplicitSceneryNightlight() const {
    return explicitSceneryNightlight_;
}

bool Variables::hasString(const std::string& name) const {
    return strings_.find(name) != strings_.end();
}

float Variables::get(const std::string& name) const {
    const auto found = values_.find(name);
    return found == values_.end() ? 0.0 : found->second;
}

std::string Variables::getString(const std::string& name) const {
    const auto found = strings_.find(name);
    return found == strings_.end() ? std::string() : found->second;
}

std::string_view Variables::getStringView(const std::string& name) const {
    const auto found = strings_.find(name);
    return found == strings_.end() ? std::string_view{} : found->second;
}

void Variables::set(const std::string& name, float value) {
    values_[name] = value;
    if (objectKind_ == ScriptObjectKind::SceneryObject && name == "nightlighta")
        explicitSceneryNightlight_ = true;
}

const std::unordered_map<std::string, float>& Variables::numericValues() const {
    return values_;
}

void Variables::setValues(std::initializer_list<VariableDefinition> values) {
    for (const VariableDefinition& value : values) {
        if (!value.name.empty()) {
            values_[value.name] = value.value;
        }
    }
}

void Variables::setString(const std::string& name, const std::string& value) {
    auto [storedValue, inserted] = strings_.try_emplace(name);
    if (inserted || storedValue->second != value) {
        storedValue->second = value;
        ++stringRevision_;
    }
}

std::uint64_t Variables::stringIdentity() const noexcept {
    return stringIdentity_;
}

std::uint64_t Variables::stringRevision() const noexcept {
    return stringRevision_;
}

const std::unordered_map<std::string, std::string>& Variables::stringValues() const {
    return strings_;
}

ScriptObjectKind Variables::objectKind() const {
    return objectKind_;
}

bool Variables::supportsSystemMacro(const std::string& name) const {
    static const std::unordered_set<std::string> vehicleMacros = {
        "getterminusindex",      "getterminuscode",     "getterminusstring",
        "getbusstopindex",       "getbusstopstring",    "getrouteindex",
        "getrouteterminusindex", "getbusstopcount",     "getroutebusstopident",
        "getttlinestring",       "getttterminusindex",  "getttbusstopcount",
        "getttbusstopindex",     "getttdelay",          "getttbusstopname",
        "getttbusstoparr",       "getttbusstopdep",     "givechangecoin",
        "getticketname",         "getticketvalue",      "gethumancountonpathlink",
        "nrspecrandom",          "getheightabovepoint", "getdepotstringglobal",
        "gethumancountonseat",
    };
    static const std::unordered_set<std::string> sceneryMacros = {
        "getarrbusline",
        "getarrbusterminus",
        "getarrbustimediff",
    };
    static const std::unordered_set<std::string> scriptTextureMacros = {
        "stnewtex",   "stlock",    "stunlock",    "stfilter",     "stsetcolor", "stdrawpixel",
        "stdrawrect", "sttextout", "streadpixel", "stcopycolor",  "stloadtex",  "stgetr",
        "stgetg",     "stgetb",    "stgeta",      "getfontindex", "textlength",
    };

    if (objectKind_ == ScriptObjectKind::Vehicle) {
        return vehicleMacros.count(name) != 0 || scriptTextureMacros.count(name) != 0;
    }
    if (objectKind_ == ScriptObjectKind::SceneryObject) {
        return sceneryMacros.count(name) != 0 || scriptTextureMacros.count(name) != 0;
    }
    return false;
}

bool Variables::supportsSystemTrigger(const std::string& name) const {
    std::string normalized = name;
    std::transform(
        normalized.begin(), normalized.end(), normalized.begin(),
        [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    static const std::unordered_set<std::string> vehicleTriggers = {
        "collision",
        "int_haltewunsch",
        "ai_scheduled_settarget",
        "ai_scheduled_setbusstop",
        "malfunction_gettime",
        "malfunction_reset",
        "veh_tank",
    };
    const bool railBondTrigger = normalized.size() == 10 &&
                                 normalized.compare(0, 9, "railbond_") == 0 &&
                                 normalized.back() >= '0' && normalized.back() <= '3';
    if (objectKind_ == ScriptObjectKind::Vehicle) {
        return vehicleTriggers.count(normalized) != 0 || railBondTrigger;
    }
    if (objectKind_ == ScriptObjectKind::Human) {
        return normalized == "int_haltewunsch" || railBondTrigger;
    }
    return false;
}

SystemVariables::SystemVariables() : Variables(ScriptObjectKind::System) {
    const std::time_t now = std::time(nullptr);
    std::tm localDate = {};
#ifdef _WIN32
    localtime_s(&localDate, &now);
#else
    localtime_r(&now, &localDate);
#endif
    setValues({
        {"timegap", 0.0},
        {"gettime", 0.0},
        {"nosound", 1.0},
        {"pause", 0.0},
        {"time", 43200.0},
        {"day", static_cast<float>(localDate.tm_mday)},
        {"month", static_cast<float>(localDate.tm_mon + 1)},
        {"year", static_cast<float>(localDate.tm_year + 1900)},
        {"dayofyear", static_cast<float>(localDate.tm_yday + 1)},
        // Drag motion is scoped to interaction callbacks, not absolute cursor position.
        {"mouse_x", 0.0},
        {"mouse_y", 0.0},
        {"mouse_cursor_x", 0.0},
        {"mouse_cursor_y", 0.0},
        {"preciptype", 0.0},
        {"preciprate", 0.0},
        {"weather_temperature", 20.0},
        {"weather_abshum", 10.0},
        {"autoclutch", 0.0},
        {"sunalt", 60.0},
    });
    configureSimulationClock(localDate.tm_year + 1900, localDate.tm_mon + 1, localDate.tm_mday,
                             43200.0);
    updateSimulationClock(0.0);
}

void SystemVariables::configureSimulationClock(int year, int month, int day, double timeSeconds) {
    const std::chrono::year_month_day date{std::chrono::year{year},
                                           std::chrono::month{static_cast<unsigned>(month)},
                                           std::chrono::day{static_cast<unsigned>(day)}};
    if (!date.ok() || !std::isfinite(timeSeconds) || timeSeconds < 0.0 || timeSeconds >= 86400.0) {
        throw std::invalid_argument("Simulation calendar date or time is invalid");
    }
    clockStartYear_ = year;
    clockStartMonth_ = month;
    clockStartDay_ = day;
    clockStartTimeSeconds_ = timeSeconds;
    updateSimulationClock(0.0);
}

void SystemVariables::updateSimulationClock(double elapsedSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        elapsedSeconds > static_cast<double>(std::numeric_limits<long long>::max() / 2)) {
        throw std::invalid_argument("Simulation clock elapsed time is invalid");
    }

    using namespace std::chrono;
    const year_month_day startDate{year{clockStartYear_},
                                   month{static_cast<unsigned>(clockStartMonth_)},
                                   day{static_cast<unsigned>(clockStartDay_)}};
    const auto current =
        sys_days{startDate} +
        seconds{static_cast<long long>(std::floor(clockStartTimeSeconds_ + elapsedSeconds))};
    const sys_days currentDate = floor<days>(current);
    const year_month_day calendarDate{currentDate};
    const year_month_day firstDayOfYear{calendarDate.year(), January, day{1}};
    const double timeOfDay =
        duration<double>{current - time_point_cast<seconds>(currentDate)}.count();
    setValues({
        {"time", static_cast<float>(timeOfDay)},
        {"day", static_cast<float>(static_cast<unsigned>(calendarDate.day()))},
        {"month", static_cast<float>(static_cast<unsigned>(calendarDate.month()))},
        {"year", static_cast<float>(static_cast<int>(calendarDate.year()))},
        {"dayofyear", static_cast<float>((currentDate - sys_days{firstDayOfYear}).count() + 1)},
        {"dayofweek", static_cast<float>(weekday{currentDate}.c_encoding())},
    });
    if (solarLatitude_) {
        solarLighting_ = openbus::solarLighting(
            static_cast<int>((currentDate - sys_days{firstDayOfYear}).count() + 1), timeOfDay,
            *solarLatitude_);
        if (solarAltitudeOverride_)
            solarLighting_ =
                openbus::solarLightingWithAltitude(*solarLighting_, *solarAltitudeOverride_);
        set("sunalt", static_cast<float>(solarLighting_->altitudeDegrees));
    }
}

void SystemVariables::setPrecipitation(int type, double rate) {
    setWeather(type, rate, get("weather_temperature"), get("weather_abshum"));
}

void SystemVariables::setWeather(int type, double rate, double temperatureCelsius,
                                 double absoluteHumidityGramsPerCubicMeter) {
    openbus::WeatherState updated = weather_;
    updated.precipitationType = type;
    updated.precipitationRate = rate;
    updated.temperatureCelsius = temperatureCelsius;
    updated.absoluteHumidityGramsPerCubicMeter = absoluteHumidityGramsPerCubicMeter;
    setWeather(updated);
}

void SystemVariables::setWeather(const openbus::WeatherState& weather) {
    openbus::validateWeatherState(weather);
    weather_ = weather;
    weatherTransitionStart_ = weather;
    weatherTransitionTarget_ = weather;
    weatherTransitionElapsedSeconds_ = 0.0;
    weatherTransitionDurationSeconds_ = 0.0;
    weatherTransitionActive_ = false;
    seedPresetRoadWeatherAtTransitionEnd_ = false;
    publishWeatherState();
}

void SystemVariables::transitionWeather(const openbus::WeatherState& target,
                                        double durationSeconds) {
    openbus::validateWeatherState(target);
    if (!std::isfinite(durationSeconds) || durationSeconds < 0.0) {
        throw std::invalid_argument("Weather transition duration must be finite and non-negative");
    }
    if (durationSeconds == 0.0) {
        setWeather(target);
        return;
    }
    const openbus::WeatherState current = weather();
    seedPresetRoadWeatherAtTransitionEnd_ = false;
    weatherTransitionStart_ = current;
    weatherTransitionTarget_ = target;
    weatherTransitionElapsedSeconds_ = 0.0;
    weatherTransitionDurationSeconds_ = durationSeconds;
    weatherTransitionActive_ = true;
    weather_ = weatherTransitionStart_;
    publishWeatherState();
}

void SystemVariables::publishWeatherState() {
    setValues({
        {"preciptype", static_cast<float>(weather_.precipitationType)},
        {"preciprate", static_cast<float>(weather_.precipitationRate)},
        {"weather_temperature", static_cast<float>(weather_.temperatureCelsius)},
        {"weather_abshum", static_cast<float>(weather_.absoluteHumidityGramsPerCubicMeter)},
    });
}

openbus::WeatherState SystemVariables::weather() const {
    openbus::WeatherState current = weather_;
    const float type = get("preciptype");
    if (!std::isfinite(type) || type < 0.0F || type > 2.0F || std::floor(type) != type) {
        throw std::invalid_argument("System precipitation type is invalid");
    }
    current.precipitationType = static_cast<int>(type);
    current.precipitationRate = get("preciprate");
    current.temperatureCelsius = get("weather_temperature");
    current.absoluteHumidityGramsPerCubicMeter = get("weather_abshum");
    openbus::validateWeatherState(current);
    return current;
}

void SystemVariables::resetRoadWeather() {
    roadWeather_ = {};
}

void SystemVariables::seedRoadWeatherFromPreset() {
    if (weatherTransitionActive_) {
        seedPresetRoadWeatherAtTransitionEnd_ = true;
        return;
    }
    roadWeather_ = openbus::roadWeatherFromPreset(weather());
}

void SystemVariables::advanceRoadWeather(double elapsedSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0) {
        throw std::invalid_argument("Road weather elapsed time must be finite and non-negative");
    }
    if (!weatherTransitionActive_ || elapsedSeconds == 0.0) {
        openbus::advanceRoadWeather(roadWeather_, weather(), elapsedSeconds);
        return;
    }

    double remainingSeconds = elapsedSeconds;
    while (weatherTransitionActive_ && remainingSeconds > 0.0) {
        const double transitionRemaining =
            weatherTransitionDurationSeconds_ - weatherTransitionElapsedSeconds_;
        const double stepSeconds = std::min(remainingSeconds, transitionRemaining);
        const double midpointElapsed = weatherTransitionElapsedSeconds_ + stepSeconds * 0.5;
        const auto midpointWeather =
            interpolateWeather(weatherTransitionStart_, weatherTransitionTarget_,
                               midpointElapsed / weatherTransitionDurationSeconds_);
        openbus::advanceRoadWeather(roadWeather_, midpointWeather, stepSeconds);

        weatherTransitionElapsedSeconds_ += stepSeconds;
        remainingSeconds -= stepSeconds;
        const bool complete = stepSeconds >= transitionRemaining;
        weather_ = interpolateWeather(
            weatherTransitionStart_, weatherTransitionTarget_,
            complete ? 1.0 : weatherTransitionElapsedSeconds_ / weatherTransitionDurationSeconds_);
        if (complete) {
            const bool seedPreset = seedPresetRoadWeatherAtTransitionEnd_;
            setWeather(weatherTransitionTarget_);
            if (seedPreset) {
                seedRoadWeatherFromPreset();
            }
        } else {
            publishWeatherState();
        }
    }

    if (remainingSeconds > 0.0) {
        openbus::advanceRoadWeather(roadWeather_, weather(), remainingSeconds);
    }
}

void SystemVariables::applySurfaceWeatherAction(openbus::SurfaceWeatherAction action) {
    switch (action) {
    case openbus::SurfaceWeatherAction::DryRoadWater:
        roadWeather_.water = 0.0;
        return;
    case openbus::SurfaceWeatherAction::ClearRoadSnow:
        roadWeather_.snow = 0.0;
        return;
    case openbus::SurfaceWeatherAction::ClearAllSnow:
        roadWeather_.snow = 0.0;
        roadWeather_.groundSnow = 0.0;
        return;
    }
    throw std::invalid_argument("Unknown surface weather action");
}

std::optional<double> SystemVariables::effectiveWeatherVisibilityMeters() const {
    const double type = get("preciptype");
    const double rate = get("preciprate");
    if (!std::isfinite(type) || type < 0.0 || type > 2.0 || std::floor(type) != type ||
        !std::isfinite(rate) || rate < 0.0 || rate > 1.0) {
        throw std::invalid_argument("System precipitation type or rate is invalid");
    }
    if (!weather_.visibilityMeters || type == 0.0 || rate == 0.0)
        return weather_.visibilityMeters;
    const double nativeIntensity = rate * 255.0;
    const double precipitationLimit = (type == 1.0 ? 100000.0 : 20000.0) / nativeIntensity;
    return std::min(*weather_.visibilityMeters, precipitationLimit);
}

void SystemVariables::setAutoClutch(bool enabled) {
    set("autoclutch", enabled ? 1.0F : 0.0F);
}

void SystemVariables::setSunAltitude(double altitudeDegrees) {
    if (!std::isfinite(altitudeDegrees) || altitudeDegrees < -90.0 || altitudeDegrees > 90.0) {
        throw std::invalid_argument("Sun altitude must be finite and between -90 and 90 degrees");
    }
    solarAltitudeOverride_ = altitudeDegrees;
    if (solarLighting_)
        solarLighting_ = openbus::solarLightingWithAltitude(*solarLighting_, altitudeDegrees);
    set("sunalt", static_cast<float>(altitudeDegrees));
}

void SystemVariables::configureDayNight(double latitudeDegrees) {
    if (!std::isfinite(latitudeDegrees) || latitudeDegrees < -90 || latitudeDegrees > 90)
        throw std::invalid_argument("Solar latitude must be between -90 and 90 degrees");
    const auto lighting =
        openbus::solarLighting(static_cast<int>(get("dayofyear")), get("time"), latitudeDegrees);
    solarLatitude_ = latitudeDegrees;
    solarAltitudeOverride_.reset();
    solarLighting_ = lighting;
    set("sunalt", static_cast<float>(solarLighting_->altitudeDegrees));
}

std::optional<double> SystemVariables::environmentBrightness() const {
    if (!solarLighting_)
        return weather_.brightness;
    return solarLighting_->brightness * weather_.brightness.value_or(1.0);
}

std::optional<std::array<double, 3>> SystemVariables::sunDirection() const {
    return solarLighting_ ? std::optional{solarLighting_->direction} : std::nullopt;
}

std::optional<openbus::LunarLighting> SystemVariables::moonLighting() const {
    if (!solarLatitude_) {
        return std::nullopt;
    }

    const double yearValue = get("year");
    const double dayOfYearValue = get("dayofyear");
    const double timeSeconds = get("time");
    if (!std::isfinite(yearValue) || std::floor(yearValue) != yearValue || yearValue < 1800.0 ||
        yearValue > 2200.0 || !std::isfinite(dayOfYearValue) ||
        std::floor(dayOfYearValue) != dayOfYearValue || dayOfYearValue < 1.0 ||
        dayOfYearValue > 366.0) {
        throw std::invalid_argument("System lunar calendar values are invalid");
    }
    return openbus::lunarLighting(static_cast<int>(yearValue), static_cast<int>(dayOfYearValue),
                                  timeSeconds, *solarLatitude_);
}

void SystemVariables::setPaused(bool paused) {
    set("pause", paused ? 1.0F : 0.0F);
}

void SystemVariables::setSoundAvailable(bool available) {
    set("nosound", available ? 0.0F : 1.0F);
}

void SystemVariables::updateFrame(float timegap, float getTime, float cursorX, float cursorY) {
    setValues({
        {"timegap", timegap},
        {"gettime", getTime},
        {"mouse_x", 0.0},
        {"mouse_y", 0.0},
        {"mouse_cursor_x", cursorX},
        {"mouse_cursor_y", cursorY},
    });
}

namespace openbus::scripting {

namespace {

void configureVehicle(Variables& variables) {
    variables.setValues({
        {"envir_brightness", 1.0},
        {"streetcond", 0.0},
        {"spot_select", -1.0},
        {"colorscheme", 0.0},
        {"m_wheel", 0.0},
        {"n_wheel", 0.0},
        {"throttle", 0.0},
        {"brake", 0.0},
        {"clutch", 0.0},
        {"brakeforce", 0.0},
        {"velocity", 0.0},
        {"velocity_ground", 0.0},
        {"tank_percent", 1.0},
        {"kmcounter_km", 0.0},
        {"kmcounter_m", 0.0},
        {"relrange", 0.0},
        {"driver_seat_verttransl", 0.0},
        {"ai", 0.0},
        {"ai_blinker_l", 0.0},
        {"ai_blinker_r", 0.0},
        {"ai_light", 0.0},
        {"ai_interiorlight", 0.0},
        {"ai_brakelight", 0.0},
        {"ai_engine", 0.0},
        {"ai_target_index", 0.0},
        {"target_index_int", 0.0},
        {"ai_scheduled_atstation", 0.0},
        {"ai_scheduled_atstation_side", 0.0},
        {"coll_pos_x", 0.0},
        {"coll_pos_y", 0.0},
        {"coll_pos_z", 0.0},
        {"coll_energy", 0.0},
        {"giventicket", -1.0},
        {"humans_count", 0.0},
        {"ff_vib_period", 0.0},
        {"ff_vib_amp", 0.0},
        {"snd_outsidevol", 0.0},
        {"snd_microphone", 0.0},
        {"snd_radio", 0.0},
        {"cabinair_temp", 20.0},
        {"cabinair_abshum", 10.0},
        {"cabinair_relhum", 0.0},
        // OpenBus HVAC inputs; mode 0 = off, 1 = automatic climate. Defrost -1 = automatic,
        // otherwise a manual 0..1 demister blower level. Window opening is a 0..1 fraction.
        {"openbus_hvac_mode", 1.0},
        {"openbus_hvac_setpoint", 20.0},
        {"openbus_hvac_defrost", -1.0},
        {"openbus_cabin_window_open", 0.0},
        {"preciptype", 0.0},
        {"preciprate", 0.0},
        {"dirt_norm", 0.0},
        {"dirtrate", 0.0},
        {"schedule_active", 0.0},
        {"train_frontcoupling", 0.0},
        {"train_backcoupling", 0.0},
        {"train_me_reverse", 0.0},
        {"trafficpriority", 0.0},
        {"trafficprioritywarningneeded", 0.0},
        {"wearlifespan", 1.0},
        {"steering", 0.0},
        {"steeringangle", 0.0},
    });
    for (int index = 0; index < 6; ++index) {
        variables.setValues({{"debug_" + std::to_string(index), 0.0}});
    }
    for (int index = 0; index < 4; ++index) {
        for (const char* side : {"l", "r"}) {
            variables.setValues({
                {"wheel_rotation_" + std::to_string(index) + "_" + side, 0.0},
                {"wheel_rotationspeed_" + std::to_string(index) + "_" + side, 0.0},
                {"axle_suspension_" + std::to_string(index) + "_" + side, 0.0},
                {"axle_steering_" + std::to_string(index) + "_" + side, 0.0},
                {"axle_springfactor_" + std::to_string(index) + "_" + side, 1.0},
                {"axle_brakeforce_" + std::to_string(index) + "_" + side, 0.0},
                {"axle_brakeforce_actual_" + std::to_string(index) + "_" + side, 0.0},
                {"axle_surfaceid_" + std::to_string(index) + "_" + side, 0.0},
            });
        }
        variables.setValues({
            {"articulation_" + std::to_string(index) + "_alpha", 0.0},
            {"articulation_" + std::to_string(index) + "_beta", 0.0},
            {"boogie_" + std::to_string(index) + "_wheel_at_limit", 0.0},
            {"boogie_" + std::to_string(index) + "_invradius", 0.0},
            {"contactshoe_" + std::to_string(index) + "_rail_pos_x", 0.0},
            {"contactshoe_" + std::to_string(index) + "_rail_pos_y", 0.0},
            {"contactshoe_" + std::to_string(index) + "_rail_index", 0.0},
            {"contactshoe_" + std::to_string(index) + "_volt_rail", 0.0},
            {"contactshoe_" + std::to_string(index) + "_volt_veh", 0.0},
            {"contactshoe_" + std::to_string(index) + "_freq", 0.0},
        });
    }
    for (int index = 0; index < 8; ++index) {
        variables.set("door_" + std::to_string(index), 0.0F);
    }
    for (std::size_t index = 0; index < openbus::scripting::passengerDoorSlotCount; ++index) {
        variables.setValues({
            {"pax_entry" + std::to_string(index) + "_open", 0.0},
            {"pax_exit" + std::to_string(index) + "_open", 0.0},
            {"pax_entry" + std::to_string(index) + "_req", 0.0},
            {"pax_exit" + std::to_string(index) + "_req", 0.0},
        });
    }
    for (const char* name :
         {"ident", "number", "act_route", "act_busstop", "setlineto", "yard", "file_schedule"}) {
        variables.declareString(name);
    }
}

} // namespace

Vehicle::Vehicle() : Variables(ScriptObjectKind::Vehicle) {
    configureVehicle(*this);
}

Vehicle::Environment Vehicle::captureEnvironment(const SystemVariables& system) {
    const auto brightness = system.environmentBrightness();
    return {system.get("preciptype"), system.get("preciprate"),
            brightness ? std::optional<float>(static_cast<float>(*brightness)) : std::nullopt};
}

void Vehicle::updateEnvironment(const SystemVariables& system) {
    updateEnvironment(captureEnvironment(system));
}

void Vehicle::updateEnvironment(const Environment& environment) {
    if (environment.brightness &&
        (!std::isfinite(*environment.brightness) || *environment.brightness < 0.0F ||
         *environment.brightness > 1.0F)) {
        throw std::invalid_argument(
            "Vehicle weather brightness must be finite and between 0 and 1");
    }
    setValues({
        {"preciptype", environment.precipitationType},
        {"preciprate",
         environment.precipitationType == 0.0F ? 0.0F : environment.precipitationRate},
    });
    if (environment.brightness) {
        set("envir_brightness", *environment.brightness);
        weatherBrightnessOwned_ = true;
    } else if (weatherBrightnessOwned_) {
        set("envir_brightness", 1.0F);
        weatherBrightnessOwned_ = false;
    }
}

void Vehicle::updateFrame() {
    // Local variables persist; host-owned values are overwritten by their
    // simulation or system update paths before scripts run.
}

Human::Human() : Variables(ScriptObjectKind::Human) {
    setValues({
        {"lastmoveddist", 0.0},
        {"pax_state", 0.0},
        {"heightofseat", 0.0},
        {"colorscheme", 0.0},
    });
}

SceneryObject::SceneryObject() : Variables(ScriptObjectKind::SceneryObject) {
    setValues({
        {"nightlighta", 0.0},
        {"inuse", 1.0},
        {"trafficlightphase", 0.0},
        {"trafficlightapproach", 0.0},
        {"colorscheme", 0.0},
        {"signal", 0.0},
        {"nextsignal", 0.0},
        {"refresh_strings", 0.0},
        {"switch", 0.0},
    });
}

} // namespace openbus::scripting