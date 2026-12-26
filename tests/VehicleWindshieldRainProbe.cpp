// Checks how the windshield rain binding derives glass domains, projections and wiper blades
// from vehicle rain batches and animated wiper arms, and that it renders simulated water.

#include "app/vehicle/VehicleWindshieldRain.h"

#include <chrono>
#include <cmath>
#include <thread>
#include <cstdlib>
#include <iostream>
#include <numbers>
#include <vector>

namespace {

int failures = 0;

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        ++failures;
    }
}

using openbus::app::vehicle::VehicleWindshieldRain;
using openbus::app::vehicle::WindshieldRainChannelKind;

Vehicle::Vertex vertex(double x, double y, double z) {
    return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), 0.0F, 0.0F, 0.0F,
            1.0F, 0.0F, 0.0F};
}

// Two triangles spanning a quad given in counter-clockwise order.
std::vector<Vehicle::Vertex> quad(const std::array<std::array<double, 3>, 4>& corners) {
    return {vertex(corners[0][0], corners[0][1], corners[0][2]),
            vertex(corners[1][0], corners[1][1], corners[1][2]),
            vertex(corners[2][0], corners[2][1], corners[2][2]),
            vertex(corners[0][0], corners[0][1], corners[0][2]),
            vertex(corners[2][0], corners[2][1], corners[2][2]),
            vertex(corners[3][0], corners[3][1], corners[3][2])};
}

Vehicle::DisplayPart glassPart(const std::string& variable,
                               const std::array<std::array<double, 3>, 4>& corners) {
    Vehicle::DisplayPart part{};
    part.meshName = "glass.o3d";
    Vehicle::Batch batch;
    batch.alphaScaleVariable = variable;
    batch.vertices = quad(corners);
    part.batches.push_back(std::move(batch));
    return part;
}

std::vector<Vehicle::DisplayPart> busParts(bool withArm) {
    std::vector<Vehicle::DisplayPart> parts;
    // Windscreen at the front (x = 5), 2.4 m wide and 1.4 m tall, split into wiped and unwiped.
    parts.push_back(glassPart("rain_window_wiped_wetness",
                              {{{5.0, 1.2, 0.8}, {5.0, -1.2, 0.8}, {5.0, -1.2, 1.9}, {5.0, 1.2, 1.9}}}));
    parts.push_back(glassPart("rain_window_front_wetness",
                              {{{5.0, 1.2, 1.9}, {5.0, -1.2, 1.9}, {5.0, -1.2, 2.2}, {5.0, 1.2, 2.2}}}));
    parts.push_back(glassPart("rain_window_norm_wetness",
                              {{{-5.0, 1.25, 1.0}, {4.0, 1.25, 1.0}, {4.0, 1.25, 2.0}, {-5.0, 1.25, 2.0}}}));
    Vehicle::DisplayPart switchPart{};
    switchPart.meshName = "wischerschalter.o3d";
    parts.push_back(std::move(switchPart));
    if (withArm) {
        // Arm parked horizontally towards the vehicle's right from a pivot 0.6 m left of centre;
        // anim_rot spins about the model X axis, which the origin turns to point forwards.
        Vehicle::DisplayPart arm{};
        arm.meshName = "SD81_wischerarm1_R.o3d";
        Vehicle::Batch batch;
        batch.vertices = std::vector<Vehicle::Vertex>{
            vertex(5.02, 0.6, 0.84), vertex(5.02, -0.35, 0.85), vertex(5.02, -0.35, 0.87)};
        arm.batches.push_back(std::move(batch));
        ModelAnimation animation;
        animation.type = "anim_rot";
        animation.variable = "wiperpos";
        animation.scale = 84.0;
        animation.originOperations.push_back(
            {ModelAnimationOriginType::Translation, {5.02, 0.6, 0.85}});
        animation.originOperations.push_back({ModelAnimationOriginType::RotationZ, {-90.0, 0.0, 0.0}});
        arm.animations.push_back(animation);
        parts.push_back(std::move(arm));
    }
    return parts;
}

double projectU(const std::array<float, 4>& row, double x, double y, double z) {
    return row[0] * x + row[1] * y + row[2] * z + row[3];
}

void runRain(VehicleWindshieldRain& rain, std::span<const Vehicle::DisplayPart> parts,
             ::Variables& variables, double seconds) {
    for (double time = 0.0; time < seconds; time += 1.0 / 60.0) {
        rain.update(variables, parts, 1.0 / 60.0);
    }
}

std::size_t coveredTexels(const std::vector<std::uint8_t>& pixels) {
    std::size_t covered = 0;
    for (std::size_t index = 3; index < pixels.size(); index += 4) {
        covered += pixels[index] > 24 ? 1 : 0;
    }
    return covered;
}

} // namespace

int main() {
    {
        std::vector<Vehicle::DisplayPart> parts;
        parts.push_back(glassPart("", {{{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}}}));
        check(VehicleWindshieldRain::analyse(parts) == nullptr,
              "vehicles without rain batches need no windshield simulation");
    }

    const std::vector<Vehicle::DisplayPart> parts = busParts(true);
    auto rain = VehicleWindshieldRain::analyse(parts);
    check(rain != nullptr, "rain batches must produce a windshield simulation");
    if (!rain) {
        return EXIT_FAILURE;
    }
    check(rain->channels().size() == 2, "windscreen and side glass are separate channels");
    check(rain->batches().size() == 3, "every rain batch is bound to a channel");
    const auto& windscreen = rain->channels()[0];
    const auto& side = rain->channels()[1];
    check(windscreen.kind == WindshieldRainChannelKind::Windscreen &&
              side.kind == WindshieldRainChannelKind::Side,
          "channel kinds follow the OMSI rain variables");
    {
        const auto& surface = windscreen.water->surface();
        check(std::abs(surface.widthMetres - 2.42) < 0.01 &&
                  std::abs(surface.heightMetres - 1.42) < 0.01,
              "windscreen domain covers the glass with a small margin");
        const double texelU = surface.widthMetres / surface.textureWidth;
        const double texelV = surface.heightMetres / surface.textureHeight;
        check(std::abs(texelU - texelV) < 0.0002 && texelU < 0.0025,
              "windscreen texels are square and millimetre scale");
        // Inside, the right-hand top corner (y = -1.2, z = 2.2) is u ~ 1, v ~ 0.
        const double u = projectU(windscreen.projection[0], 5.0, -1.2, 2.2);
        const double v = projectU(windscreen.projection[1], 5.0, -1.2, 2.2);
        check(std::abs(u - (1.0 - 0.01 / 2.42)) < 1e-3 && std::abs(v - 0.01 / 1.42) < 1e-3,
              "windscreen projection maps the glass into the texture");
        check(std::abs(surface.gravityAlongGlass - 1.0) < 1e-6,
              "vertical glass feels full gravity along its surface");
        check(surface.wipers.size() == 1, "the animated arm defines one wiper blade");
        if (!surface.wipers.empty()) {
            const auto& blade = surface.wipers[0];
            // Pivot y = 0.6 is s = -0.6, i.e. 0.61 m from the domain's left edge at s = -1.21.
            check(std::abs(blade.pivotS - 0.61) < 0.01 && std::abs(blade.pivotT - 0.06) < 0.01,
                  "wiper pivot comes from the animation origin");
            check(std::abs(std::abs(blade.sweepAngle) - 84.0 * std::numbers::pi / 180.0) < 0.02,
                  "wiper sweep matches the arm rotation per control unit");
            check(std::abs(blade.parkAngle) < 0.05, "parked arm lies along the glass bottom");
            check(blade.outerRadius > 0.85 && blade.outerRadius < 1.05 &&
                      blade.innerRadius > 0.0 && blade.innerRadius < 0.5,
                  "blade radii follow the swept glass and arm reach");
        }
    }
    {
        const auto& surface = side.water->surface();
        check(surface.wipers.empty() && surface.airflow == openbus::WindshieldAirflow::Tangential,
              "side glass has tangential flow and no wipers");
        const double u = projectU(side.projection[0], 4.0, 1.25, 1.5);
        check(std::abs(u - (1.0 - 0.01 / 9.02)) < 1e-3, "side projection runs along the vehicle");
    }

    {
        auto fallback = VehicleWindshieldRain::analyse(busParts(false));
        check(fallback && fallback->channels()[0].water->surface().wipers.size() == 2 &&
                  fallback->channels()[0].wipers[0].variable == "wiperpos",
              "wide swept glass without arms falls back to two wiperpos blades");
    }

    ::Variables variables;
    variables.set("preciptype", 1.0F);
    variables.set("preciprate", 0.75F);
    variables.set("weather_temperature", 12.0F);
    variables.set("weather_abshum", 10.0F);
    variables.set("velocity", 30.0F);
    runRain(*rain, parts, variables, 4.0);
    check(windscreen.rendered && windscreen.pixelRevision > 0, "rain renders the windscreen");
    const auto& surface = windscreen.water->surface();
    check(windscreen.pixels.size() ==
              static_cast<std::size_t>(surface.textureWidth) * surface.textureHeight * 4U,
          "rendered pixels match the texture size");
    const std::size_t wetCoverage = coveredTexels(windscreen.pixels);
    check(wetCoverage > windscreen.pixels.size() / 4 / 50, "heavy rain visibly wets the glass");
    const auto sectorMass = [&]() {
        const auto& blade = surface.wipers.at(0);
        double mass = 0.0;
        for (const auto& droplet : windscreen.water->droplets()) {
            const double reach = std::hypot(droplet.s - blade.pivotS, droplet.t - blade.pivotT);
            const double angle = std::atan2(droplet.t - blade.pivotT, droplet.s - blade.pivotS);
            if (reach > blade.innerRadius + 0.03 && reach < blade.outerRadius - 0.03 &&
                angle > 0.1 && angle < std::abs(blade.sweepAngle) - 0.1) {
                mass += droplet.water;
            }
        }
        return mass;
    };
    const double wetMass = sectorMass();
    check(wetMass > 0.0, "rain lands inside the wiper sector");
    variables.set("preciptype", 0.0F);

    // The control value is read from the smoothed animation state when available.
    std::vector<Vehicle::DisplayPart> sweeping = parts;
    auto& armPart = sweeping.back();
    armPart.animationStates.resize(1);
    armPart.animationStates[0].initialized = true;
    for (int cycle = 0; cycle < 3; ++cycle) {
        for (int frame = 0; frame <= 60; ++frame) {
            armPart.animationStates[0].currentAmount = 84.0 * frame / 60.0;
            rain->update(variables, sweeping, 1.0 / 60.0);
        }
        for (int frame = 60; frame >= 0; --frame) {
            armPart.animationStates[0].currentAmount = 84.0 * frame / 60.0;
            rain->update(variables, sweeping, 1.0 / 60.0);
        }
    }
    check(sectorMass() < wetMass * 0.1,
          "wiper strokes driven by the arm animation clear the windscreen");

    {
        openbus::app::vehicle::WindshieldRainAnalysisOptions options;
        options.asynchronous = true;
        auto background = VehicleWindshieldRain::analyse(parts, options);
        variables.set("preciptype", 1.0F);
        std::uint64_t published = 0;
        for (int frame = 0; frame < 400 && published < 3; ++frame) {
            background->update(variables, parts, 1.0 / 60.0);
            published = background->channels()[0].pixelRevision;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        check(published >= 3 && background->channels()[0].rendered,
              "the background worker publishes rendered frames");
    }

    if (failures != 0) {
        return EXIT_FAILURE;
    }
    std::cout << "windshield rain probe passed\n";
    return EXIT_SUCCESS;
}
