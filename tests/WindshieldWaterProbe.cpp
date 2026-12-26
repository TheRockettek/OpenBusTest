#include "core/WindshieldWater.h"
#include "core/CabinClimate.h"

#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace {

bool passed = true;

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        passed = false;
    }
}

openbus::WindshieldWaterSurface glass() {
    openbus::WindshieldWaterSurface surface;
    surface.widthMetres = 2.0;
    surface.heightMetres = 1.2;
    surface.textureWidth = 400;
    surface.textureHeight = 240;
    surface.seed = 7;
    return surface;
}

openbus::WindshieldWaterInputs still(double dt) {
    openbus::WindshieldWaterInputs inputs;
    inputs.timeStep = dt;
    inputs.airTemperatureCelsius = 10.0;
    inputs.glassTemperatureCelsius = 10.0;
    // Saturated air at 10 C: no evaporation.
    inputs.airAbsoluteHumidity = 9.4;
    return inputs;
}

void run(openbus::WindshieldWater& water, const openbus::WindshieldWaterInputs& inputs,
         double seconds) {
    const int steps = static_cast<int>(std::round(seconds / inputs.timeStep));
    for (int step = 0; step < steps; ++step) {
        water.step(inputs);
    }
}

} // namespace

int main() {
    using namespace openbus;

    check(std::abs(WindshieldWater::precipitationRateMillimetresPerHour(0.5) - 4.0) < 1e-9,
          "moderate intensity should map to 4 mm/h");
    check(WindshieldWater::precipitationRateMillimetresPerHour(-1.0) == 0.0,
          "negative intensity must clamp to dry");

    {
        auto surface = glass();
        surface.widthMetres = 0.0;
        bool threw = false;
        try {
            WindshieldWater invalid(surface);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw, "zero-width glass must be rejected");
    }

    {
        WindshieldWater water(glass());
        water.addDroplet(1.0, 0.6, 3.0e-5);
        const auto revision = water.revision();
        water.step(still(0.0));
        water.step(still(-1.0));
        check(water.revision() == revision, "non-positive time steps must not change state");
        check(water.droplets().size() == 1 && water.droplets()[0].t == 0.6,
              "non-positive time steps must not move drops");
    }

    {
        // Deterministic for a fixed seed and input sequence.
        WindshieldWater first(glass());
        WindshieldWater second(glass());
        auto inputs = still(1.0 / 60.0);
        inputs.precipitationType = 1;
        inputs.precipitationIntensity = 0.5;
        inputs.vehicleSpeed = 12.0;
        run(first, inputs, 5.0);
        run(second, inputs, 5.0);
        bool same = first.droplets().size() == second.droplets().size();
        for (std::size_t index = 0; same && index < first.droplets().size(); ++index) {
            same = first.droplets()[index].s == second.droplets()[index].s &&
                   first.droplets()[index].water == second.droplets()[index].water;
        }
        check(same, "simulation must be deterministic");
        check(!first.droplets().empty(), "rain must leave drops on the glass");
    }

    {
        // Small drops stay pinned; heavy drops overcome contact-angle hysteresis and run down.
        WindshieldWater water(glass());
        water.addDroplet(0.5, 1.0, 5.0e-7);
        water.addDroplet(1.5, 1.0, 3.0e-5);
        run(water, still(1.0 / 60.0), 2.0);
        bool smallStill = false;
        bool largeFell = true;
        for (const auto& droplet : water.droplets()) {
            if (std::abs(droplet.s - 0.5) < 0.01) {
                smallStill = std::abs(droplet.t - 1.0) < 1e-9;
            }
            if (droplet.water > 1.0e-5 && droplet.t > 0.95) {
                largeFell = false;
            }
        }
        check(smallStill, "a 0.5 mg drop must remain pinned on vertical glass");
        check(largeFell, "a 30 mg drop must slide down vertical glass");
    }

    {
        // Fast airflow pushes mid-sized drops up the windscreen against gravity.
        WindshieldWater water(glass());
        water.addDroplet(1.0, 1.0, 5.0e-6);
        auto inputs = still(1.0 / 60.0);
        inputs.vehicleSpeed = 30.0;
        run(water, inputs, 0.5);
        bool rose = water.droplets().empty();
        for (const auto& droplet : water.droplets()) {
            rose = rose || droplet.t > 1.0;
        }
        check(rose, "airflow at 30 m/s must drive a 5 mg drop upwards");
    }

    {
        // Two drops on a collision course merge, conserving mass.
        WindshieldWater water(glass());
        water.addDroplet(1.0, 0.8, 3.0e-5);
        for (int index = -2; index <= 2; ++index) {
            water.addDroplet(1.0 + index * 0.003, 0.79, 1.0e-6);
        }
        const double before = water.dropletWaterMass();
        run(water, still(1.0 / 60.0), 1.0);
        int untouched = 0;
        for (const auto& droplet : water.droplets()) {
            untouched += droplet.t == 0.79 && droplet.water == 1.0e-6 ? 1 : 0;
        }
        check(untouched < 5, "a sliding drop must absorb drops in its path");
        check(std::abs(water.dropletWaterMass() + water.filmWaterMass() - before) < 0.05 * before ||
                  water.dropletWaterMass() < before,
              "coalescence must not create water");
    }

    {
        // A wiper sweep clears its sector and leaves the water bank at the reversal edge.
        auto surface = glass();
        WindshieldWiperBlade blade;
        blade.pivotS = 1.0;
        blade.pivotT = 0.0;
        blade.innerRadius = 0.2;
        blade.outerRadius = 1.0;
        blade.parkAngle = 0.0;
        blade.sweepAngle = std::numbers::pi * 0.9;
        surface.wipers.push_back(blade);
        WindshieldWater water(surface);
        for (int index = 0; index < 40; ++index) {
            const double angle = 0.2 + 2.0 * index / 40.0;
            water.addDroplet(1.0 + std::cos(angle) * 0.6, std::sin(angle) * 0.6, 1.0e-6);
        }
        auto inputs = still(1.0 / 60.0);
        for (int step = 0; step <= 60; ++step) {
            inputs.wiperPositions = {step / 60.0};
            water.step(inputs);
        }
        inputs.wiperPositions = {1.0};
        run(water, inputs, 0.1);
        int remainingInSector = 0;
        for (const auto& droplet : water.droplets()) {
            const double reach = std::hypot(droplet.s - 1.0, droplet.t);
            const double angle = std::atan2(droplet.t, droplet.s - 1.0);
            if (reach > 0.25 && reach < 0.95 && angle > 0.15 && angle < blade.sweepAngle - 0.15) {
                ++remainingInSector;
            }
        }
        check(remainingInSector == 0, "wiper must clear drops inside its swept sector");
        check(std::abs(water.wiperAngle(0) - blade.sweepAngle) < 1e-9,
              "wiper angle must follow its control value");
        for (int step = 60; step >= 0; --step) {
            inputs.wiperPositions = {step / 60.0};
            water.step(inputs);
        }
        check(std::abs(water.wiperAngle(0)) < 1e-9, "wiper must return to park");
    }

    {
        // Dry air evaporates drops; warm glass melts snow; frozen glass keeps it.
        WindshieldWater dry(glass());
        dry.addDroplet(1.0, 0.6, 1.0e-6);
        auto inputs = still(0.1);
        inputs.airAbsoluteHumidity = 3.0;
        inputs.glassTemperatureCelsius = 20.0;
        run(dry, inputs, 600.0);
        check(dry.dropletWaterMass() < 0.6e-6, "warm dry air must evaporate a drop");

        WindshieldWater humid(glass());
        humid.addDroplet(1.0, 0.6, 1.0e-6);
        run(humid, still(0.1), 120.0);
        check(std::abs(humid.dropletWaterMass() - 1.0e-6) < 1e-12,
              "saturated air must not evaporate drops");

        WindshieldWater warm(glass());
        warm.addDroplet(1.0, 0.6, 0.0, 2.0e-6);
        inputs = still(0.1);
        inputs.glassTemperatureCelsius = 15.0;
        inputs.airAbsoluteHumidity = saturationVapourDensity(15.0);
        run(warm, inputs, 300.0);
        check(warm.dropletIceMass() < 1.0e-6, "warm glass must melt snow");

        WindshieldWater frozen(glass());
        frozen.addDroplet(1.0, 0.6, 0.0, 2.0e-6);
        inputs = still(0.1);
        inputs.glassTemperatureCelsius = -5.0;
        inputs.airTemperatureCelsius = -5.0;
        inputs.airAbsoluteHumidity = 3.2;
        run(frozen, inputs, 300.0);
        check(std::abs(frozen.dropletIceMass() - 2.0e-6) < 1e-12, "frozen glass must keep snow");
    }

    {
        // Heavy rain at speed stays bounded and renders.
        auto surface = glass();
        surface.maximumDroplets = 4000;
        WindshieldWater water(surface);
        auto inputs = still(1.0 / 30.0);
        inputs.precipitationType = 1;
        inputs.precipitationIntensity = 1.0;
        inputs.vehicleSpeed = 25.0;
        run(water, inputs, 30.0);
        check(water.droplets().size() <= 4000, "droplet count must respect the limit");
        const double total = water.dropletWaterMass() + water.filmWaterMass();
        check(std::isfinite(total) && total > 0.0 && total < 2.0,
              "glass water mass must stay finite and plausible");
        std::vector<std::uint8_t> rgba;
        water.render(rgba);
        check(rgba.size() == 400U * 240U * 4U, "render must fill the texture");
        std::size_t covered = 0;
        for (std::size_t index = 3; index < rgba.size(); index += 4) {
            covered += rgba[index] > 0 ? 1U : 0U;
        }
        check(covered > rgba.size() / 4 / 20, "a wet windscreen must render visible water");
    }

    {
        WindshieldWater water(glass());
        std::vector<std::uint8_t> rgba;
        water.render(rgba);
        bool clear = true;
        for (std::size_t index = 3; index < rgba.size(); index += 4) {
            clear = clear && rgba[index] == 0;
        }
        check(clear, "dry glass must render fully transparent");
        auto inputs = still(0.1);
        inputs.interiorFog = 1.0;
        water.step(inputs);
        water.render(rgba);
        bool fogged = true;
        for (std::size_t index = 3; index < rgba.size(); index += 4) {
            fogged = fogged && rgba[index] > 100;
        }
        check(fogged, "interior fog must haze the whole pane");
    }

    if (!passed) {
        return 1;
    }
    std::cout << "Windshield water probe passed\n";
    return 0;
}
