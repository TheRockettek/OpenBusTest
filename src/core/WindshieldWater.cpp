#include "core/WindshieldWater.h"

#include "core/CabinClimate.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace openbus {
namespace {

constexpr double waterDensity = 1000.0;
constexpr double airDensity = 1.2;
constexpr double gravity = 9.81;
constexpr double surfaceTension = 0.072;
// cos(receding) - cos(advancing) for weathered automotive glass (roughly 50 and 75 degrees).
constexpr double contactAngleHysteresis = 0.3;
// Spherical cap volume factor for a 70 degree contact angle: V = k * pi * a^3.
constexpr double capVolumeFactor = 0.4074;
// Frontal silhouette area of the same cap relative to a^2.
constexpr double capSilhouetteFactor = 0.93;
constexpr double dragCoefficient = 1.0;
constexpr double latentHeatFusion = 334000.0;
constexpr double snowContactConductance = 60.0; // W/m2K between warm glass and a snow crystal
constexpr double gridCellMetres = 0.008;
constexpr double vapourDiffusivity = 2.5e-5; // m2/s, water vapour in air
constexpr double dynamicPinningShare = 0.55;
constexpr double filmSheetLimit = 0.04; // kg/m2 (40 um) before excess beads up into drops
constexpr double filmSheetResidual = 0.03;
constexpr double washerMassRate = 0.012; // kg/s, two nozzles at roughly 0.7 l/min

std::uint32_t hash32(std::uint32_t value) {
    value ^= value >> 16U;
    value *= 0x7feb352dU;
    value ^= value >> 15U;
    value *= 0x846ca68bU;
    value ^= value >> 16U;
    return value;
}

double hashUnit(std::uint32_t x, std::uint32_t y) {
    return static_cast<double>(hash32(x * 0x9e3779b1U ^ hash32(y + 0x632be5abU))) / 4294967295.0;
}

double smoothstep(double edge0, double edge1, double value) {
    const double x = std::clamp((value - edge0) / (edge1 - edge0), 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

double wrapPositive(double angle) {
    constexpr double tau = 2.0 * std::numbers::pi;
    angle = std::fmod(angle, tau);
    return angle < 0.0 ? angle + tau : angle;
}

double distanceToSegment(double px, double py, double ax, double ay, double bx, double by) {
    const double vx = bx - ax;
    const double vy = by - ay;
    const double lengthSquared = vx * vx + vy * vy;
    double u = 0.0;
    if (lengthSquared > 0.0) {
        u = std::clamp(((px - ax) * vx + (py - ay) * vy) / lengthSquared, 0.0, 1.0);
    }
    return std::hypot(px - (ax + u * vx), py - (ay + u * vy));
}

struct Rgba {
    double r = 0.0;
    double g = 0.0;
    double b = 0.0;
    double a = 0.0;
};

void blendOver(std::uint8_t* pixel, const Rgba& source) {
    if (source.a <= 0.0) {
        return;
    }
    const double destinationAlpha = pixel[3] / 255.0;
    const double alpha = source.a + destinationAlpha * (1.0 - source.a);
    if (alpha <= 0.0) {
        return;
    }
    const double destinationWeight = destinationAlpha * (1.0 - source.a);
    const auto channel = [&](double sourceValue, std::uint8_t destinationValue) {
        const double value =
            (sourceValue * source.a + (destinationValue / 255.0) * destinationWeight) / alpha;
        return static_cast<std::uint8_t>(std::lround(std::clamp(value, 0.0, 1.0) * 255.0));
    };
    pixel[0] = channel(source.r, pixel[0]);
    pixel[1] = channel(source.g, pixel[1]);
    pixel[2] = channel(source.b, pixel[2]);
    pixel[3] = static_cast<std::uint8_t>(std::lround(std::clamp(alpha, 0.0, 1.0) * 255.0));
}

} // namespace

std::uint64_t WindshieldWater::Random::next() {
    state += 0x9e3779b97f4a7c15ULL;
    std::uint64_t z = state;
    z = (z ^ (z >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27U)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31U);
}

double WindshieldWater::Random::uniform() {
    return static_cast<double>(next() >> 11U) * (1.0 / 9007199254740992.0);
}

double WindshieldWater::precipitationRateMillimetresPerHour(double intensity) {
    if (!std::isfinite(intensity)) {
        return 0.0;
    }
    const double clamped = std::clamp(intensity, 0.0, 1.0);
    return 16.0 * clamped * clamped;
}

double WindshieldWater::contactRadius(double massKilograms) {
    if (!(massKilograms > 0.0)) {
        return 0.0;
    }
    return std::cbrt(massKilograms / (waterDensity * capVolumeFactor * std::numbers::pi));
}

double WindshieldWater::pinningForce(double contactRadiusMetres) {
    return 2.0 * contactRadiusMetres * surfaceTension * contactAngleHysteresis;
}

WindshieldWater::WindshieldWater(WindshieldWaterSurface surface)
    : surface_(std::move(surface)), random_{surface_.seed} {
    if (!std::isfinite(surface_.widthMetres) || !std::isfinite(surface_.heightMetres) ||
        surface_.widthMetres <= 0.0 || surface_.heightMetres <= 0.0 || surface_.textureWidth < 4 ||
        surface_.textureHeight < 4 || surface_.textureWidth > 4096 ||
        surface_.textureHeight > 4096) {
        throw std::invalid_argument("Windshield water surface dimensions are invalid");
    }
    for (const WindshieldWiperBlade& blade : surface_.wipers) {
        if (!std::isfinite(blade.pivotS) || !std::isfinite(blade.pivotT) ||
            !std::isfinite(blade.parkAngle) || !std::isfinite(blade.sweepAngle) ||
            !(blade.outerRadius > blade.innerRadius) || blade.innerRadius < 0.0) {
            throw std::invalid_argument("Windshield wiper blade geometry is invalid");
        }
    }
    filmWidth_ = std::max(8, surface_.textureWidth / 3);
    filmHeight_ = std::max(4, surface_.textureHeight / 3);
    film_.assign(static_cast<std::size_t>(filmWidth_) * static_cast<std::size_t>(filmHeight_),
                 0.0F);
    bladeAngles_.resize(surface_.wipers.size());
    for (std::size_t index = 0; index < surface_.wipers.size(); ++index) {
        bladeAngles_[index] = surface_.wipers[index].parkAngle;
    }
    bladeLoad_.assign(surface_.wipers.size(), 0.0);
    bladeDirection_.assign(surface_.wipers.size(), 0);
    // Worn rubber leaves a few heavier streaks among an otherwise thin residual film.
    streakNoise_.resize(256);
    for (std::size_t index = 0; index < streakNoise_.size(); ++index) {
        const double base = 0.25 + 0.2 * random_.uniform();
        const double streak = random_.uniform() < 0.08 ? 0.8 + 1.4 * random_.uniform() : 0.0;
        streakNoise_[index] = static_cast<float>(base + streak);
    }
    for (std::size_t pass = 0; pass < 2; ++pass) {
        std::vector<float> smoothed = streakNoise_;
        for (std::size_t index = 1; index + 1 < streakNoise_.size(); ++index) {
            smoothed[index] = 0.25F * streakNoise_[index - 1] + 0.5F * streakNoise_[index] +
                              0.25F * streakNoise_[index + 1];
        }
        streakNoise_ = std::move(smoothed);
    }
}

const WindshieldWaterSurface& WindshieldWater::surface() const noexcept {
    return surface_;
}

std::span<const WindshieldDroplet> WindshieldWater::droplets() const noexcept {
    return droplets_;
}

double WindshieldWater::dropletWaterMass() const noexcept {
    double total = 0.0;
    for (const WindshieldDroplet& droplet : droplets_) {
        total += droplet.alive ? droplet.water : 0.0;
    }
    return total;
}

double WindshieldWater::dropletIceMass() const noexcept {
    double total = 0.0;
    for (const WindshieldDroplet& droplet : droplets_) {
        total += droplet.alive ? droplet.ice : 0.0;
    }
    return total;
}

double WindshieldWater::filmWaterMass() const noexcept {
    const double cellArea = surface_.widthMetres / filmWidth_ * surface_.heightMetres / filmHeight_;
    double total = 0.0;
    for (const float value : film_) {
        total += value;
    }
    return total * cellArea;
}

double WindshieldWater::wiperAngle(std::size_t blade) const {
    return bladeAngles_.at(blade);
}

double WindshieldWater::interiorFog() const noexcept {
    return interiorFog_;
}

std::uint64_t WindshieldWater::revision() const noexcept {
    return revision_;
}

std::size_t WindshieldWater::filmIndex(double s, double t) const {
    const int x =
        std::clamp(static_cast<int>(s / surface_.widthMetres * filmWidth_), 0, filmWidth_ - 1);
    const int y =
        std::clamp(static_cast<int>(t / surface_.heightMetres * filmHeight_), 0, filmHeight_ - 1);
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(filmWidth_) +
           static_cast<std::size_t>(x);
}

void WindshieldWater::addDroplet(double s, double t, double waterKilograms, double iceKilograms) {
    if (!std::isfinite(s) || !std::isfinite(t) || !std::isfinite(waterKilograms) ||
        !std::isfinite(iceKilograms) || waterKilograms < 0.0 || iceKilograms < 0.0) {
        throw std::invalid_argument("Windshield droplet must be finite and non-negative");
    }
    spawn(s, t, waterKilograms, iceKilograms);
    ++revision_;
}

void WindshieldWater::addFilm(double s, double t, double mass) {
    if (!(mass > 0.0) || s < 0.0 || t < 0.0 || s > surface_.widthMetres ||
        t > surface_.heightMetres) {
        return;
    }
    const double cellArea = surface_.widthMetres / filmWidth_ * surface_.heightMetres / filmHeight_;
    float& cell = film_[filmIndex(s, t)];
    cell = static_cast<float>(std::min(0.2, cell + mass / cellArea));
}

void WindshieldWater::spawn(double s, double t, double water, double ice) {
    if (s < 0.0 || t < 0.0 || s > surface_.widthMetres || t > surface_.heightMetres) {
        return;
    }
    if (water + ice < minimumDropletMass) {
        addFilm(s, t, water);
        return;
    }
    if (droplets_.size() >= surface_.maximumDroplets) {
        addFilm(s, t, water + ice);
        return;
    }
    WindshieldDroplet droplet;
    droplet.s = s;
    droplet.t = t;
    droplet.water = water;
    droplet.ice = ice;
    // Contamination and micro-roughness make pinning vary from drop to drop.
    droplet.pinning = static_cast<float>(0.7 + 0.6 * random_.uniform());
    droplets_.push_back(droplet);
    const auto index = static_cast<std::uint32_t>(droplets_.size() - 1);
    movedIndices_.push_back(index);
    movedFromS_.push_back(s);
    movedFromT_.push_back(t);
}

double WindshieldWater::airSpeedAt(double s, double t, double vehicleSpeed, double& ds,
                                   double& dt) const {
    const double speed = std::max(0.0, vehicleSpeed) * surface_.airflowFraction;
    if (surface_.airflow == WindshieldAirflow::Tangential) {
        ds = -1.0;
        dt = 0.0;
        return speed;
    }
    // Flow over a bluff front leaves a stagnation zone low on the glass and accelerates
    // upwards and outwards towards the roof and pillars.
    const double lateral = (s / surface_.widthMetres - 0.5) * 2.0;
    const double height = std::clamp(t / surface_.heightMetres, 0.0, 1.0);
    const double vx = lateral * 0.7;
    const double vy = 1.0;
    const double length = std::hypot(vx, vy);
    ds = vx / length;
    dt = vy / length;
    return speed * (0.3 + 0.7 * std::max(height, std::abs(lateral)));
}

void WindshieldWater::deposit(double dt, const WindshieldWaterInputs& inputs) {
    const bool snow = inputs.precipitationType == 2;
    const double rate = inputs.precipitationType == 0
                            ? 0.0
                            : precipitationRateMillimetresPerHour(inputs.precipitationIntensity);
    if (rate <= 0.0) {
        depositBudget_ = 0.0;
        return;
    }
    const double verticalFlux = rate / 3600.0; // 1 mm of water is 1 kg/m2
    const double terminalVelocity = snow ? 1.0 : 6.5;
    const double flux = verticalFlux * (surface_.restExposure +
                                        surface_.impactExposure *
                                            std::max(0.0, inputs.vehicleSpeed) / terminalVelocity);
    depositBudget_ += flux * surface_.widthMetres * surface_.heightMetres * dt;
    // Bound per-step work; when impacts outpace the budget the arriving water is grouped into
    // fewer, larger drops, which is what immediate coalescence would produce anyway.
    const auto spawnLimit = static_cast<std::size_t>(std::ceil(3000.0 * dt)) + 1;
    for (std::size_t spawned = 0; spawned < spawnLimit && depositBudget_ > 0.0; ++spawned) {
        const double meanRadius = snow ? 1.1e-3 : 0.35e-3;
        const double radius = std::clamp(-meanRadius * std::log(std::max(1e-9, random_.uniform())),
                                         snow ? 0.4e-3 : 0.12e-3, snow ? 3.0e-3 : 1.4e-3);
        double mass = waterDensity * capVolumeFactor * std::numbers::pi * radius * radius * radius *
                      (snow ? 0.35 : 1.0);
        mass = std::max(mass, depositBudget_ / static_cast<double>(spawnLimit - spawned));
        if (mass > depositBudget_) {
            break;
        }
        depositBudget_ -= mass;
        const double s = random_.uniform() * surface_.widthMetres;
        const double t = random_.uniform() * surface_.heightMetres;
        if (snow) {
            spawn(s, t, 0.0, mass);
        } else {
            spawn(s, t, mass, 0.0);
        }
    }
}

void WindshieldWater::washer(double dt) {
    washerBudget_ += washerMassRate * dt;
    while (washerBudget_ > 0.0) {
        const double radius = 0.6e-3 + 1.0e-3 * random_.uniform();
        const double mass =
            waterDensity * capVolumeFactor * std::numbers::pi * radius * radius * radius;
        if (mass > washerBudget_) {
            break;
        }
        washerBudget_ -= mass;
        double s = 0.0;
        double t = 0.0;
        if (surface_.wipers.empty()) {
            s = random_.uniform() * surface_.widthMetres;
            t = (0.5 + 0.5 * random_.uniform()) * surface_.heightMetres;
        } else {
            const std::size_t bladeIndex = static_cast<std::size_t>(
                random_.next() % static_cast<std::uint64_t>(surface_.wipers.size()));
            const WindshieldWiperBlade& blade = surface_.wipers[bladeIndex];
            const double angle = blade.parkAngle + blade.sweepAngle * random_.uniform();
            const double reach = blade.innerRadius + (blade.outerRadius - blade.innerRadius) *
                                                         (0.4 + 0.6 * random_.uniform());
            s = blade.pivotS + std::cos(angle) * reach;
            t = blade.pivotT + std::sin(angle) * reach;
        }
        spawn(s, t, mass * 0.7, 0.0);
        addFilm(s, t, mass * 0.3);
    }
}

void WindshieldWater::move(double dt, const WindshieldWaterInputs& inputs) {
    const std::size_t originalCount = droplets_.size();
    trailStart_ = originalCount;
    for (std::size_t index = 0; index < originalCount; ++index) {
        WindshieldDroplet& droplet = droplets_[index];
        if (!droplet.alive) {
            continue;
        }
        const double total = droplet.water + droplet.ice;
        if (droplet.ice > 0.3 * total) {
            droplet.moving = false; // snow crystals interlock with the glass until mostly melted
            continue;
        }
        const double radius = contactRadius(total);
        double airS = 0.0;
        double airT = 0.0;
        const double air = airSpeedAt(droplet.s, droplet.t, inputs.vehicleSpeed, airS, airT);
        const double drag =
            0.5 * airDensity * dragCoefficient * capSilhouetteFactor * radius * radius * air * air;
        const double forceS = drag * airS;
        const double forceT = drag * airT - total * gravity * surface_.gravityAlongGlass;
        const double force = std::hypot(forceS, forceT);
        const double pinning = pinningForce(radius) * droplet.pinning;
        const double threshold = droplet.moving ? pinning * dynamicPinningShare : pinning;
        if (!(force > threshold) || force <= 0.0) {
            droplet.moving = false;
            continue;
        }
        droplet.moving = true;
        // Over-damped contact-line motion: speed grows with the excess over the pinning force.
        const double speed = std::min(0.8, 0.05 * (force / threshold - 1.0) + 0.01);
        droplet.wander = static_cast<float>(std::clamp(
            droplet.wander + (random_.uniform() - 0.5) * 3.0 * std::sqrt(dt), -0.5, 0.5));
        const double angle = std::atan2(forceT, forceS) + droplet.wander * 0.6;
        const double fromS = droplet.s;
        const double fromT = droplet.t;
        droplet.s += std::cos(angle) * speed * dt;
        droplet.t += std::sin(angle) * speed * dt;
        droplet.trailDistance += speed * dt;
        movedIndices_.push_back(static_cast<std::uint32_t>(index));
        movedFromS_.push_back(fromS);
        movedFromT_.push_back(fromT);
        if (droplet.s < 0.0 || droplet.t < 0.0 || droplet.s > surface_.widthMetres ||
            droplet.t > surface_.heightMetres) {
            droplet.alive = false;
            continue;
        }
        // Sliding drops shed small pearls behind them.
        const double spacing = 3.0 * radius;
        // Re-fetch by index each iteration because push_back may reallocate.
        while (droplets_[index].trailDistance > spacing &&
               droplets_[index].water > 40.0 * minimumDropletMass) {
            WindshieldDroplet& current = droplets_[index];
            current.trailDistance -= spacing;
            const double pearl = current.water * 0.025;
            current.water -= pearl;
            const double backS = current.s - std::cos(angle) * radius * 1.3;
            const double backT = current.t - std::sin(angle) * radius * 1.3;
            if (droplets_.size() < surface_.maximumDroplets) {
                WindshieldDroplet trail;
                trail.s = backS;
                trail.t = backT;
                trail.water = pearl;
                trail.pinning = 1.3F;
                droplets_.push_back(trail);
            } else {
                addFilm(backS, backT, pearl);
            }
        }
    }
}

void WindshieldWater::coalesce() {
    const int gridWidth =
        std::max(1, static_cast<int>(std::ceil(surface_.widthMetres / gridCellMetres)));
    const int gridHeight =
        std::max(1, static_cast<int>(std::ceil(surface_.heightMetres / gridCellMetres)));
    const std::size_t cellCount =
        static_cast<std::size_t>(gridWidth) * static_cast<std::size_t>(gridHeight);
    const auto cellOf = [&](double s, double t) {
        const int x = std::clamp(static_cast<int>(s / gridCellMetres), 0, gridWidth - 1);
        const int y = std::clamp(static_cast<int>(t / gridCellMetres), 0, gridHeight - 1);
        return static_cast<std::size_t>(y) * static_cast<std::size_t>(gridWidth) +
               static_cast<std::size_t>(x);
    };
    gridStart_.assign(cellCount + 1, 0U);
    double maximumRadius = 0.0;
    for (const WindshieldDroplet& droplet : droplets_) {
        if (droplet.alive) {
            ++gridStart_[cellOf(droplet.s, droplet.t) + 1];
            maximumRadius = std::max(maximumRadius, contactRadius(droplet.water + droplet.ice));
        }
    }
    for (std::size_t cell = 0; cell < cellCount; ++cell) {
        gridStart_[cell + 1] += gridStart_[cell];
    }
    gridEntries_.assign(gridStart_[cellCount], 0U);
    std::vector<std::uint32_t> cursor(gridStart_.begin(), gridStart_.end() - 1);
    for (std::size_t index = 0; index < droplets_.size(); ++index) {
        if (droplets_[index].alive) {
            gridEntries_[cursor[cellOf(droplets_[index].s, droplets_[index].t)]++] =
                static_cast<std::uint32_t>(index);
        }
    }

    for (std::size_t movedIndex = 0; movedIndex < movedIndices_.size(); ++movedIndex) {
        const std::uint32_t index = movedIndices_[movedIndex];
        if (index >= droplets_.size() || !droplets_[index].alive) {
            continue;
        }
        const double fromS = movedFromS_[movedIndex];
        const double fromT = movedFromT_[movedIndex];
        double radius = contactRadius(droplets_[index].water + droplets_[index].ice);
        const double reach = radius + maximumRadius;
        const int x0 = std::clamp(
            static_cast<int>((std::min(fromS, droplets_[index].s) - reach) / gridCellMetres), 0,
            gridWidth - 1);
        const int x1 = std::clamp(
            static_cast<int>((std::max(fromS, droplets_[index].s) + reach) / gridCellMetres), 0,
            gridWidth - 1);
        const int y0 = std::clamp(
            static_cast<int>((std::min(fromT, droplets_[index].t) - reach) / gridCellMetres), 0,
            gridHeight - 1);
        const int y1 = std::clamp(
            static_cast<int>((std::max(fromT, droplets_[index].t) + reach) / gridCellMetres), 0,
            gridHeight - 1);
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const std::size_t cell = static_cast<std::size_t>(y) * gridWidth + x;
                for (std::uint32_t entry = gridStart_[cell]; entry < gridStart_[cell + 1];
                     ++entry) {
                    const std::uint32_t other = gridEntries_[entry];
                    // Fresh trail pearls sit on the path just travelled and must stay behind.
                    if (other == index || other >= trailStart_ || !droplets_[other].alive ||
                        !droplets_[index].alive) {
                        continue;
                    }
                    WindshieldDroplet& self = droplets_[index];
                    WindshieldDroplet& neighbour = droplets_[other];
                    const double otherRadius = contactRadius(neighbour.water + neighbour.ice);
                    const double distance =
                        distanceToSegment(neighbour.s, neighbour.t, fromS, fromT, self.s, self.t);
                    if (distance >= 0.85 * (radius + otherRadius)) {
                        continue;
                    }
                    const double selfMass = self.water + self.ice;
                    const double otherMass = neighbour.water + neighbour.ice;
                    const double mass = selfMass + otherMass;
                    self.s = (self.s * selfMass + neighbour.s * otherMass) / mass;
                    self.t = (self.t * selfMass + neighbour.t * otherMass) / mass;
                    self.water += neighbour.water;
                    self.ice += neighbour.ice;
                    self.pinning = std::min(self.pinning, neighbour.pinning);
                    self.moving = self.moving || neighbour.moving;
                    neighbour.alive = false;
                    radius = contactRadius(mass);
                }
            }
        }
    }
    movedIndices_.clear();
    movedFromS_.clear();
    movedFromT_.clear();
    trailStart_ = static_cast<std::size_t>(-1);
}

void WindshieldWater::wipe(std::size_t bladeIndex, double fromAngle, double toAngle) {
    const WindshieldWiperBlade& blade = surface_.wipers[bladeIndex];
    const double low = std::min(fromAngle, toAngle);
    const double span = std::abs(toAngle - fromAngle);
    if (span <= 1e-9) {
        return;
    }
    const auto swept = [&](double s, double t, double margin, double& reach) {
        const double ds = s - blade.pivotS;
        const double dt = t - blade.pivotT;
        reach = std::hypot(ds, dt);
        if (reach < blade.innerRadius - margin || reach > blade.outerRadius + margin ||
            reach <= 1e-6) {
            return false;
        }
        const double offset = wrapPositive(std::atan2(dt, ds) - low);
        const double angularMargin = margin / reach;
        return offset <= span + angularMargin || offset >= 2.0 * std::numbers::pi - angularMargin;
    };
    for (WindshieldDroplet& droplet : droplets_) {
        double reach = 0.0;
        const double radius = contactRadius(droplet.water + droplet.ice);
        if (!droplet.alive || !swept(droplet.s, droplet.t, radius, reach)) {
            continue;
        }
        const double total = droplet.water + droplet.ice;
        bladeLoad_[bladeIndex] += total * 0.96;
        addFilm(droplet.s, droplet.t, total * 0.04);
        droplet.alive = false;
    }
    const double cellWidth = surface_.widthMetres / filmWidth_;
    const double cellHeight = surface_.heightMetres / filmHeight_;
    const double cellArea = cellWidth * cellHeight;
    const double wetness = std::clamp(bladeLoad_[bladeIndex] / 0.002, 0.0, 1.0);
    for (int y = 0; y < filmHeight_; ++y) {
        for (int x = 0; x < filmWidth_; ++x) {
            double reach = 0.0;
            if (!swept((x + 0.5) * cellWidth, (y + 0.5) * cellHeight, 0.0, reach)) {
                continue;
            }
            float& cell = film_[static_cast<std::size_t>(y) * filmWidth_ + x];
            const double ring = std::clamp(
                (reach - blade.innerRadius) / (blade.outerRadius - blade.innerRadius), 0.0, 1.0);
            const double streak = streakNoise_[std::min<std::size_t>(
                streakNoise_.size() - 1, static_cast<std::size_t>(ring * 255.0))];
            const double residual = std::min(0.25 * cell + 0.6e-3 * streak * wetness,
                                             static_cast<double>(cell) + 0.6e-3 * streak * wetness);
            bladeLoad_[bladeIndex] += std::max(0.0, cell - residual) * cellArea;
            cell = static_cast<float>(residual);
        }
    }
}

void WindshieldWater::releaseBladeLoad(std::size_t bladeIndex, double angle) {
    const WindshieldWiperBlade& blade = surface_.wipers[bladeIndex];
    double& load = bladeLoad_[bladeIndex];
    if (load < minimumDropletMass) {
        load = 0.0;
        return;
    }
    const int count = std::clamp(static_cast<int>(load / 6.0e-6), 1, 16);
    const double mass = load / count;
    const double radius = contactRadius(mass);
    const double outward = bladeDirection_[bladeIndex] >= 0 ? 1.0 : -1.0;
    for (int index = 0; index < count; ++index) {
        const double reach = blade.innerRadius + (blade.outerRadius - blade.innerRadius) *
                                                     ((index + random_.uniform()) / count);
        const double placed = angle + outward * (radius * 1.5) / std::max(reach, 1e-3);
        spawn(blade.pivotS + std::cos(placed) * reach, blade.pivotT + std::sin(placed) * reach,
              mass, 0.0);
    }
    load = 0.0;
}

void WindshieldWater::exchange(double dt, const WindshieldWaterInputs& inputs) {
    const double air = std::max(0.3, surface_.airflowFraction * std::max(0.0, inputs.vehicleSpeed));
    // Lewis analogy: mass transfer coefficient from the convective film coefficient.
    const double massTransfer = (5.7 + 3.8 * air) / 1200.0;
    const double saturation = saturationVapourDensity(inputs.glassTemperatureCelsius) * 1.0e-3;
    const double ambient = std::max(0.0, inputs.airAbsoluteHumidity) * 1.0e-3;
    const double vapourDeficit = saturation - ambient;
    const double meltPower =
        std::max(0.0, inputs.glassTemperatureCelsius) * snowContactConductance / latentHeatFusion;
    for (WindshieldDroplet& droplet : droplets_) {
        if (!droplet.alive) {
            continue;
        }
        const double radius = contactRadius(droplet.water + droplet.ice);
        const double area = std::numbers::pi * radius * radius;
        if (droplet.ice > 0.0 && meltPower > 0.0) {
            const double melted = std::min(droplet.ice, meltPower * area * dt);
            droplet.ice -= melted;
            droplet.water += melted;
        }
        if (vapourDeficit > 0.0) {
            // Diffusion-limited loss of a flat sessile drop (Picknett-Bexon disc, 4 a D) plus
            // forced convection over its cap; the first dominates for small drops in still air.
            const double loss =
                vapourDeficit * (4.0 * radius * vapourDiffusivity + massTransfer * area) * dt;
            droplet.water = std::max(0.0, droplet.water - loss);
            if (droplet.water <= 0.0 && droplet.ice > 0.0 && inputs.airTemperatureCelsius > 0.0) {
                droplet.ice = std::max(0.0, droplet.ice - loss);
            }
        }
        if (droplet.water + droplet.ice < minimumDropletMass) {
            addFilm(droplet.s, droplet.t, droplet.water);
            droplet.alive = false;
        }
    }
    const double filmChange = massTransfer * vapourDeficit * dt; // kg/m2, negative is dew
    const double cellWidth = surface_.widthMetres / filmWidth_;
    const double cellHeight = surface_.heightMetres / filmHeight_;
    for (int y = 0; y < filmHeight_; ++y) {
        for (int x = 0; x < filmWidth_; ++x) {
            float& cell = film_[static_cast<std::size_t>(y) * filmWidth_ + x];
            cell = static_cast<float>(std::clamp(cell - filmChange, 0.0, 0.2));
            if (cell > filmSheetLimit) {
                const double excess = (cell - filmSheetResidual) * cellWidth * cellHeight;
                cell = static_cast<float>(filmSheetResidual);
                spawn((x + random_.uniform()) * cellWidth, (y + random_.uniform()) * cellHeight,
                      excess, 0.0);
            }
        }
    }
}

void WindshieldWater::compact() {
    constexpr auto removed = static_cast<std::uint32_t>(-1);
    std::vector<std::uint32_t> remap(droplets_.size(), removed);
    std::size_t write = 0;
    for (std::size_t read = 0; read < droplets_.size(); ++read) {
        if (!droplets_[read].alive) {
            continue;
        }
        remap[read] = static_cast<std::uint32_t>(write);
        if (write != read) {
            droplets_[write] = droplets_[read];
        }
        ++write;
    }
    droplets_.resize(write);
    std::size_t kept = 0;
    for (std::size_t index = 0; index < movedIndices_.size(); ++index) {
        const std::uint32_t mapped = remap[movedIndices_[index]];
        if (mapped == removed) {
            continue;
        }
        movedIndices_[kept] = mapped;
        movedFromS_[kept] = movedFromS_[index];
        movedFromT_[kept] = movedFromT_[index];
        ++kept;
    }
    movedIndices_.resize(kept);
    movedFromS_.resize(kept);
    movedFromT_.resize(kept);
}

void WindshieldWater::step(const WindshieldWaterInputs& inputs) {
    if (!std::isfinite(inputs.timeStep) || inputs.timeStep <= 0.0) {
        return;
    }
    const double fog =
        std::isfinite(inputs.interiorFog) ? std::clamp(inputs.interiorFog, 0.0, 1.0) : 0.0;
    interiorFog_ = fog;
    const double timeStep = std::min(inputs.timeStep, 0.5);
    const int substeps = std::clamp(static_cast<int>(std::ceil(timeStep * 30.0)), 1, 16);
    const double dt = timeStep / substeps;

    std::vector<double> targets(surface_.wipers.size());
    for (std::size_t blade = 0; blade < surface_.wipers.size(); ++blade) {
        const double control =
            blade < inputs.wiperPositions.size() && std::isfinite(inputs.wiperPositions[blade])
                ? std::clamp(inputs.wiperPositions[blade], -0.5, 1.5)
                : 0.0;
        targets[blade] =
            surface_.wipers[blade].parkAngle + surface_.wipers[blade].sweepAngle * control;
    }
    if (!initialized_) {
        bladeAngles_ = targets;
        initialized_ = true;
    }
    const std::vector<double> starts = bladeAngles_;
    for (int substep = 0; substep < substeps; ++substep) {
        deposit(dt, inputs);
        if (inputs.washer) {
            washer(dt);
        }
        move(dt, inputs);
        coalesce();
        const double progress = static_cast<double>(substep + 1) / substeps;
        for (std::size_t blade = 0; blade < surface_.wipers.size(); ++blade) {
            const double from = bladeAngles_[blade];
            const double to = starts[blade] + (targets[blade] - starts[blade]) * progress;
            const double delta = to - from;
            const int direction = std::abs(delta) < 1e-6 ? 0 : (delta > 0.0 ? 1 : -1);
            if (bladeDirection_[blade] != 0 && direction != bladeDirection_[blade]) {
                // Reversal or stop: the water bank carried by the blade is left at its edge.
                releaseBladeLoad(blade, from);
            }
            wipe(blade, from, to);
            bladeAngles_[blade] = to;
            if (direction != 0) {
                bladeDirection_[blade] = direction;
            } else if (bladeDirection_[blade] != 0) {
                bladeDirection_[blade] = 0;
            }
            // Water also streams off the blade ends while it moves.
            bladeLoad_[blade] *= std::exp(-dt / 3.0);
        }
        exchange(dt, inputs);
        compact();
    }
    ++revision_;
}

void WindshieldWater::render(std::vector<std::uint8_t>& rgba) const {
    const int width = surface_.textureWidth;
    const int height = surface_.textureHeight;
    rgba.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4U, 0U);
    const double fog = surface_.renderInteriorFog ? interiorFog_ : 0.0;

    // Film and condensation are low-frequency; shade them at film resolution.
    std::vector<std::array<std::uint8_t, 4>> base(film_.size());
    bool anyBase = false;
    for (int y = 0; y < filmHeight_; ++y) {
        for (int x = 0; x < filmWidth_; ++x) {
            const std::size_t index = static_cast<std::size_t>(y) * filmWidth_ + x;
            const double filmAlpha =
                0.28 * std::pow(std::clamp(film_[index] / 1.5e-3, 0.0, 1.0), 0.7);
            const double height01 = (y + 0.5) / filmHeight_;
            const double noise =
                hashUnit(static_cast<std::uint32_t>(x / 2), static_cast<std::uint32_t>(y / 2));
            // The demister jets clear the lower glass first, so fog lingers higher up.
            const double fogAlpha =
                fog * std::clamp(0.6 + 0.18 * (height01 - 0.5) + 0.08 * (noise - 0.5), 0.0, 0.92);
            const double alpha = 1.0 - (1.0 - filmAlpha) * (1.0 - fogAlpha);
            if (alpha <= 0.002) {
                base[index] = {0, 0, 0, 0};
                continue;
            }
            anyBase = true;
            const auto channel = [&](double filmColor, double fogColor) {
                const double value =
                    (fogColor * fogAlpha + filmColor * filmAlpha * (1.0 - fogAlpha)) / alpha;
                return static_cast<std::uint8_t>(std::lround(std::clamp(value, 0.0, 1.0) * 255.0));
            };
            base[index] = {channel(0.80, 0.86), channel(0.84, 0.87), channel(0.88, 0.88),
                           static_cast<std::uint8_t>(std::lround(alpha * 255.0))};
        }
    }
    if (anyBase) {
        std::vector<int> columns(static_cast<std::size_t>(width));
        for (int x = 0; x < width; ++x) {
            columns[x] = std::min(filmWidth_ - 1, x * filmWidth_ / width);
        }
        for (int y = 0; y < height; ++y) {
            const int filmRow = std::min(filmHeight_ - 1, (height - 1 - y) * filmHeight_ / height);
            std::uint8_t* row = rgba.data() + static_cast<std::size_t>(y) * width * 4U;
            const std::array<std::uint8_t, 4>* source =
                base.data() + static_cast<std::size_t>(filmRow) * filmWidth_;
            for (int x = 0; x < width; ++x) {
                std::copy_n(source[columns[x]].data(), 4, row + static_cast<std::size_t>(x) * 4U);
            }
        }
    }

    const double pixelsPerMetreS = width / surface_.widthMetres;
    const double pixelsPerMetreT = height / surface_.heightMetres;
    for (const WindshieldDroplet& droplet : droplets_) {
        if (!droplet.alive) {
            continue;
        }
        const double total = droplet.water + droplet.ice;
        const double iceShare = total > 0.0 ? droplet.ice / total : 0.0;
        const bool snowy = iceShare > 0.3;
        const double radius = contactRadius(total) * (snowy ? 1.8 : 1.0);
        const double centreX = droplet.s * pixelsPerMetreS;
        const double centreY = (surface_.heightMetres - droplet.t) * pixelsPerMetreT;
        const double radiusX = radius * pixelsPerMetreS;
        const double radiusY = radius * pixelsPerMetreT;
        const double radiusPixels = std::max(radiusX, radiusY);
        if (radiusPixels < 0.9) {
            const int x = static_cast<int>(centreX);
            const int y = static_cast<int>(centreY);
            if (x < 0 || y < 0 || x >= width || y >= height) {
                continue;
            }
            const double coverage = std::min(1.0, std::numbers::pi * radiusX * radiusY);
            blendOver(rgba.data() + (static_cast<std::size_t>(y) * width + x) * 4U,
                      snowy ? Rgba{0.95, 0.96, 0.98, 0.8 * coverage}
                            : Rgba{0.9, 0.93, 0.96, 0.45 * coverage});
            continue;
        }
        const int x0 = std::max(0, static_cast<int>(std::floor(centreX - radiusX - 1.0)));
        const int x1 = std::min(width - 1, static_cast<int>(std::ceil(centreX + radiusX + 1.0)));
        const int y0 = std::max(0, static_cast<int>(std::floor(centreY - radiusY - 1.0)));
        const int y1 = std::min(height - 1, static_cast<int>(std::ceil(centreY + radiusY + 1.0)));
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const double dx = (x + 0.5 - centreX) / radiusX;
                const double dy = (y + 0.5 - centreY) / radiusY;
                const double distance = std::hypot(dx, dy);
                const double coverage = std::clamp((1.0 - distance) * radiusPixels + 0.5, 0.0, 1.0);
                if (coverage <= 0.0) {
                    continue;
                }
                Rgba color;
                if (snowy) {
                    const double noise =
                        hashUnit(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
                    color = {0.95, 0.96, 0.98,
                             std::min(1.0, iceShare * 1.1) * (0.7 + 0.3 * noise) * coverage};
                } else {
                    // A sessile drop acts as a small inverted lens: a darker refracting rim,
                    // a translucent body, a specular highlight and a bright caustic opposite.
                    const double rim = smoothstep(0.55, 1.0, distance);
                    const double highlight = std::pow(
                        std::clamp(1.0 - std::hypot(dx + 0.32, dy + 0.38) / 0.3, 0.0, 1.0), 2.0);
                    const double caustic =
                        std::pow(
                            std::clamp(1.0 - std::hypot(dx - 0.15, dy - 0.45) / 0.35, 0.0, 1.0),
                            2.0) *
                        (1.0 - rim);
                    const double bodyAlpha = 0.16 + 0.5 * rim;
                    double r = 0.72 + (0.16 - 0.72) * rim;
                    double g = 0.78 + (0.18 - 0.78) * rim;
                    double b = 0.84 + (0.20 - 0.84) * rim;
                    const double lift = std::clamp(highlight + 0.5 * caustic, 0.0, 1.0);
                    r += (1.0 - r) * lift;
                    g += (1.0 - g) * lift;
                    b += (1.0 - b) * lift;
                    color = {r, g, b,
                             std::min(1.0, bodyAlpha + 0.8 * highlight + 0.3 * caustic) * coverage};
                }
                blendOver(rgba.data() + (static_cast<std::size_t>(y) * width + x) * 4U, color);
            }
        }
    }
}

} // namespace openbus
