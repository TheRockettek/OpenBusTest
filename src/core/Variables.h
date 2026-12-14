#pragma once

#include "core/WeatherState.h"
#include "core/SolarLighting.h"

#include <initializer_list>
#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>

struct VariableDefinition {
    std::string name;
    float value;
};

enum class ScriptObjectKind {
    Generic,
    System,
    Vehicle,
    Human,
    SceneryObject,
};

class Variables {
  public:
    explicit Variables(ScriptObjectKind objectKind = ScriptObjectKind::Generic);
    Variables(const Variables& other);
    Variables(Variables&& other);
    Variables& operator=(const Variables& other);
    Variables& operator=(Variables&& other);

    void setValues(std::initializer_list<VariableDefinition> values);

    void declare(const std::string& name);
    void declareString(const std::string& name);

    bool has(const std::string& name) const;
    bool hasExplicitSceneryNightlight() const;
    float get(const std::string& name) const;
    void set(const std::string& name, float value);
    const std::unordered_map<std::string, float>& numericValues() const;

    bool hasString(const std::string& name) const;
    std::string getString(const std::string& name) const;
    std::string_view getStringView(const std::string& name) const;
    void setString(const std::string& name, const std::string& value);
    std::uint64_t stringIdentity() const noexcept;
    std::uint64_t stringRevision() const noexcept;
    const std::unordered_map<std::string, std::string>& stringValues() const;

    ScriptObjectKind objectKind() const;
    bool supportsSystemMacro(const std::string& name) const;
    bool supportsSystemTrigger(const std::string& name) const;

  private:
    // TODO: Add synchronization for shared/non-local variables if threaded access is introduced.
    std::unordered_map<std::string, float> values_;
    std::unordered_map<std::string, std::string> strings_;
    ScriptObjectKind objectKind_;
    std::uint64_t stringIdentity_ = 0;
    std::uint64_t stringRevision_ = 0;
    bool explicitSceneryNightlight_ = false;
};

class SystemVariables : public Variables {
  public:
    SystemVariables();

    void configureSimulationClock(int year, int month, int day, double timeSeconds);
    void updateSimulationClock(double elapsedSeconds);
    void setPrecipitation(int type, double rate);
    void setWeather(int type, double rate, double temperatureCelsius,
                    double absoluteHumidityGramsPerCubicMeter);
    void setWeather(const openbus::WeatherState& weather);
    // Blends numeric observations; discrete types and preset metadata change at completion.
    // Optional numeric observations blend only when both states provide a value.
    void transitionWeather(const openbus::WeatherState& weather,
                           double durationSeconds = openbus::WEATHER_TRANSITION_DURATION_SECONDS);
    openbus::WeatherState weather() const;
    const openbus::RoadWeatherConditions& roadWeather() const {
        return roadWeather_;
    }
    void resetRoadWeather();
    // Defers preset surface seeding until an active weather transition completes.
    void seedRoadWeatherFromPreset();
    void advanceRoadWeather(double elapsedSeconds);
    void applySurfaceWeatherAction(openbus::SurfaceWeatherAction action);
    std::optional<double> weatherVisibilityMeters() const {
        return weather_.visibilityMeters;
    }
    std::optional<double> effectiveWeatherVisibilityMeters() const;
    std::optional<double> weatherFogTopAboveGroundMeters() const {
        return weather_.fogTopAboveGroundMeters;
    }
    std::optional<double> weatherBrightness() const {
        return weather_.brightness;
    }
    std::optional<double> environmentBrightness() const;
    std::optional<std::array<double, 3>> sunDirection() const;
    std::optional<openbus::LunarLighting> moonLighting() const;
    std::optional<openbus::WeatherCloudType> weatherCloudType() const {
        return weather_.cloudType;
    }
    std::optional<double> weatherCloudBaseAboveGroundMeters() const {
        return weather_.cloudBaseAboveGroundMeters;
    }
    std::optional<double> weatherWindDirectionDegrees() const {
        return weather_.windDirectionDegrees;
    }
    std::optional<double> weatherWindSpeedMetersPerSecond() const {
        return weather_.windSpeedMetersPerSecond;
    }
    void setAutoClutch(bool enabled);
    void setSunAltitude(double altitudeDegrees);
    void configureDayNight(double latitudeDegrees);
    void setPaused(bool paused);
    void setSoundAvailable(bool available);

    // Cursor position is separate from handler-scoped OMSI mouse_x/y deltas.
    void updateFrame(float timegap, float getTime, float cursorX, float cursorY);

  private:
    int clockStartYear_ = 0;
    int clockStartMonth_ = 0;
    int clockStartDay_ = 0;
    double clockStartTimeSeconds_ = 0.0;
    void publishWeatherState();
    openbus::WeatherState weather_;
    openbus::WeatherState weatherTransitionStart_;
    openbus::WeatherState weatherTransitionTarget_;
    double weatherTransitionElapsedSeconds_ = 0.0;
    double weatherTransitionDurationSeconds_ = 0.0;
    bool weatherTransitionActive_ = false;
    bool seedPresetRoadWeatherAtTransitionEnd_ = false;
    openbus::RoadWeatherConditions roadWeather_;
    std::optional<double> solarLatitude_;
    std::optional<double> solarAltitudeOverride_;
    std::optional<openbus::SolarLighting> solarLighting_;
};

class SimulationState {
  public:
    SystemVariables& sharedVariables() {
        return variables_;
    }
    const SystemVariables& sharedVariables() const {
        return variables_;
    }

  private:
    SystemVariables variables_;
};

namespace openbus::scripting {

class Vehicle : public ::Variables {
  public:
    struct Environment {
        float precipitationType;
        float precipitationRate;
        std::optional<float> brightness;
    };

    Vehicle();

    static Environment captureEnvironment(const SystemVariables& system);
    void updateFrame();
    void updateEnvironment(const SystemVariables& system);
    void updateEnvironment(const Environment& environment);

  private:
    bool weatherBrightnessOwned_ = false;
};

class Human : public ::Variables {
  public:
    Human();
};

class SceneryObject : public ::Variables {
  public:
    SceneryObject();
};

} // namespace openbus::scripting
