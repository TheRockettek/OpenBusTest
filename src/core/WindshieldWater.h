#pragma once

// Exterior water on a vehicle window: a Lagrangian droplet model with contact-line pinning,
// gravity and airflow driven runoff, coalescence, wiper sweeps, washer spray, snow melt,
// evaporation and a thin residual film. Coordinates are glass-plane metres: s grows to the
// right as seen from inside, t grows upwards. Rendering produces straight-alpha RGBA8 with
// row 0 at the top edge (t = height).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace openbus {

struct WindshieldWiperBlade {
    double pivotS = 0.0;
    double pivotT = 0.0;
    double innerRadius = 0.0;
    double outerRadius = 0.0;
    // Blade angle (radians, counter-clockwise from +s) when the wiper control value is 0.
    double parkAngle = 0.0;
    // Signed angle added per unit of wiper control value.
    double sweepAngle = 0.0;
};

enum class WindshieldAirflow {
    // Forward-facing glass: flow spreads upwards and outwards from a low stagnation point.
    Frontal,
    // Glass parallel to travel: flow runs along -s.
    Tangential,
};

struct WindshieldWaterSurface {
    double widthMetres = 1.0;
    double heightMetres = 1.0;
    int textureWidth = 256;
    int textureHeight = 128;
    // Sine of the glass inclination from horizontal (1 for vertical glass).
    double gravityAlongGlass = 1.0;
    // Share of free-fall precipitation flux reaching the glass with the vehicle at rest.
    double restExposure = 0.15;
    // Multiplier on the speed / terminal-velocity flux term caused by driving into rain.
    double impactExposure = 1.0;
    WindshieldAirflow airflow = WindshieldAirflow::Frontal;
    // Surface airflow speed as a fraction of vehicle speed.
    double airflowFraction = 0.5;
    bool renderInteriorFog = true;
    std::vector<WindshieldWiperBlade> wipers;
    std::uint64_t seed = 1;
    std::size_t maximumDroplets = 12000;
};

struct WindshieldWaterInputs {
    double timeStep = 0.0;
    // OMSI precipitation convention: 0 none, 1 rain, 2 snow; intensity is normalised 0..1.
    int precipitationType = 0;
    double precipitationIntensity = 0.0;
    double vehicleSpeed = 0.0; // m/s
    // One control value per wiper blade; missing entries keep the blade parked.
    std::vector<double> wiperPositions;
    bool washer = false;
    double airTemperatureCelsius = 10.0;
    double airAbsoluteHumidity = 7.0; // g/m3
    double glassTemperatureCelsius = 10.0;
    double interiorFog = 0.0; // 0..1
};

struct WindshieldDroplet {
    double s = 0.0;
    double t = 0.0;
    double water = 0.0; // kg of liquid
    double ice = 0.0;   // kg of unmelted snow
    double trailDistance = 0.0;
    float pinning = 1.0F;
    float wander = 0.0F;
    bool moving = false;
    bool alive = true;
};

class WindshieldWater final {
  public:
    explicit WindshieldWater(WindshieldWaterSurface surface);

    void step(const WindshieldWaterInputs& inputs);
    // Places a drop directly (scenario seeding and tests); out-of-glass positions are ignored.
    void addDroplet(double s, double t, double waterKilograms, double iceKilograms = 0.0);
    // Resizes rgba to width * height * 4 and writes straight-alpha RGBA8.
    void render(std::vector<std::uint8_t>& rgba) const;

    [[nodiscard]] const WindshieldWaterSurface& surface() const noexcept;
    [[nodiscard]] std::span<const WindshieldDroplet> droplets() const noexcept;
    [[nodiscard]] double dropletWaterMass() const noexcept;
    [[nodiscard]] double dropletIceMass() const noexcept;
    [[nodiscard]] double filmWaterMass() const noexcept;
    [[nodiscard]] double wiperAngle(std::size_t blade) const;
    [[nodiscard]] double interiorFog() const noexcept;
    // Increments whenever simulated state changes.
    [[nodiscard]] std::uint64_t revision() const noexcept;

    // Equivalent liquid rain rate for an OMSI intensity (light 0.25 ~ 1 mm/h, heavy 0.75 ~ 9).
    static double precipitationRateMillimetresPerHour(double intensity);
    // Contact radius of a sessile drop with a 70 degree contact angle.
    static double contactRadius(double massKilograms);
    // Furmidge pinning force for a contact radius, before per-drop heterogeneity.
    static double pinningForce(double contactRadiusMetres);
    // Smallest mass tracked as a drop; smaller amounts join the film.
    static constexpr double minimumDropletMass = 2.0e-9;

  private:
    struct Random {
        std::uint64_t state;
        std::uint64_t next();
        double uniform();
    };

    void deposit(double dt, const WindshieldWaterInputs& inputs);
    void washer(double dt);
    void move(double dt, const WindshieldWaterInputs& inputs);
    void coalesce();
    void wipe(std::size_t blade, double fromAngle, double toAngle);
    void releaseBladeLoad(std::size_t blade, double angle);
    void exchange(double dt, const WindshieldWaterInputs& inputs);
    void compact();
    void spawn(double s, double t, double water, double ice);
    void addFilm(double s, double t, double mass);
    [[nodiscard]] double airSpeedAt(double s, double t, double vehicleSpeed, double& ds,
                                    double& dt) const;
    [[nodiscard]] std::size_t filmIndex(double s, double t) const;

    WindshieldWaterSurface surface_;
    Random random_;
    std::vector<WindshieldDroplet> droplets_;
    std::vector<std::uint32_t> movedIndices_;
    std::vector<double> movedFromS_;
    std::vector<double> movedFromT_;
    std::vector<std::uint32_t> gridStart_;
    std::vector<std::uint32_t> gridEntries_;
    std::vector<float> film_; // kg/m2
    int filmWidth_ = 1;
    int filmHeight_ = 1;
    std::vector<double> bladeAngles_;
    std::vector<double> bladeLoad_;
    std::vector<int> bladeDirection_;
    std::vector<float> streakNoise_;
    std::size_t trailStart_ = static_cast<std::size_t>(-1);
    double depositBudget_ = 0.0;
    double washerBudget_ = 0.0;
    double interiorFog_ = 0.0;
    bool initialized_ = false;
    std::uint64_t revision_ = 0;
};

} // namespace openbus
