#include "app/vehicle/VehicleWindshieldRain.h"

#include "core/CabinClimate.h"
#include "render/math/MatrixMath.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>

namespace openbus::app::vehicle {
namespace {

constexpr std::string_view rainVariablePrefix = "rain_window_";

std::string lowercase(std::string_view text) {
    std::string result(text);
    std::transform(result.begin(), result.end(), result.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return result;
}

bool contains(std::string_view text, std::string_view token) {
    return text.find(token) != std::string_view::npos;
}

std::array<double, 2> planeCoordinates(WindshieldRainChannelKind kind,
                                       const std::array<double, 3>& point) {
    // Windscreen: s grows to the right as seen from inside (-y); side glass: s grows forwards.
    return kind == WindshieldRainChannelKind::Windscreen
               ? std::array<double, 2>{-point[1], point[2]}
               : std::array<double, 2>{point[0], point[2]};
}

std::array<double, 3> vertexPosition(const Vehicle::Vertex& vertex) {
    return {vertex.x, vertex.y, vertex.z};
}

std::array<double, 3> transformPosition(const Matrix4& matrix, const std::array<double, 3>& point) {
    const auto result =
        openbus::rendering::transformPoint(matrix, {point[0], point[1], point[2], 1.0});
    return {result[0], result[1], result[2]};
}

double wrapAngle(double angle) {
    while (angle > std::numbers::pi) {
        angle -= 2.0 * std::numbers::pi;
    }
    while (angle <= -std::numbers::pi) {
        angle += 2.0 * std::numbers::pi;
    }
    return angle;
}

bool isWiperArmPart(const Vehicle::DisplayPart& part) {
    const std::string name = lowercase(part.meshName);
    if (!contains(name, "wisch") && !contains(name, "wiper")) {
        return false;
    }
    for (const std::string_view excluded :
         {"schalter", "panel", "hebel", "switch", "lever", "knopf", "button", "lamp", "licht"}) {
        if (contains(name, excluded)) {
            return false;
        }
    }
    return true;
}

struct ChannelGeometry {
    double minimumS = std::numeric_limits<double>::infinity();
    double maximumS = -std::numeric_limits<double>::infinity();
    double minimumT = std::numeric_limits<double>::infinity();
    double maximumT = -std::numeric_limits<double>::infinity();
    double area = 0.0;
    double weightedVerticalNormal = 0.0;
    // Triangles of batches swept by wipers (rain_window_wiped_*), in plane coordinates.
    std::vector<std::array<std::array<double, 2>, 3>> wipedTriangles;

    [[nodiscard]] bool valid() const {
        return maximumS - minimumS > 0.05 && maximumT - minimumT > 0.05;
    }
};

struct WiperCandidate {
    std::array<double, 2> pivot = {};
    double reach = 0.0;
    double parkAngle = 0.0;
    double sweepAngle = 0.0;
    std::size_t displayPartIndex = 0;
    std::size_t animationIndex = 0;
};

std::optional<WiperCandidate> analyseWiperArm(std::span<const Vehicle::DisplayPart> parts,
                                              std::size_t partIndex,
                                              WindshieldRainChannelKind kind) {
    const Vehicle::DisplayPart& part = parts[partIndex];
    for (std::size_t animationIndex = 0; animationIndex < part.animations.size();
         ++animationIndex) {
        const ModelAnimation& animation = part.animations[animationIndex];
        if (animation.type != "anim_rot" || animation.variable.empty() ||
            !(std::abs(animation.scale) > 1.0e-6)) {
            continue;
        }
        const Matrix4 origin = openbus::rendering::modelAnimationOriginMatrix(animation);
        const std::array<double, 2> pivot =
            planeCoordinates(kind, {origin[12], origin[13], origin[14]});
        const Matrix4 parked =
            openbus::rendering::modelAnimationTransform(animation, animation.offset);
        const Matrix4 extended = openbus::rendering::modelAnimationTransform(
            animation, animation.offset + animation.scale);
        double reach = 0.0;
        std::array<double, 2> parkedTip = pivot;
        std::array<double, 2> extendedTip = pivot;
        for (const Vehicle::Batch& batch : part.batches) {
            for (const Vehicle::Vertex& vertex : batch.vertices) {
                const std::array<double, 3> position = vertexPosition(vertex);
                const auto atPark = planeCoordinates(kind, transformPosition(parked, position));
                const double distance = std::hypot(atPark[0] - pivot[0], atPark[1] - pivot[1]);
                if (distance > reach) {
                    reach = distance;
                    parkedTip = atPark;
                    extendedTip = planeCoordinates(kind, transformPosition(extended, position));
                }
            }
        }
        if (reach < 0.15) {
            continue;
        }
        WiperCandidate candidate;
        candidate.pivot = pivot;
        candidate.reach = reach;
        candidate.parkAngle = std::atan2(parkedTip[1] - pivot[1], parkedTip[0] - pivot[0]);
        candidate.sweepAngle = wrapAngle(
            std::atan2(extendedTip[1] - pivot[1], extendedTip[0] - pivot[0]) - candidate.parkAngle);
        candidate.displayPartIndex = partIndex;
        candidate.animationIndex = animationIndex;
        if (std::abs(candidate.sweepAngle) < 0.05) {
            continue;
        }
        return candidate;
    }
    return std::nullopt;
}

// Distances from the pivot of wiped-glass sample points inside the blade's sector.
std::vector<double> sectorDistances(const ChannelGeometry& geometry, const WiperCandidate& wiper) {
    std::vector<double> distances;
    constexpr double sampleSpacing = 0.02;
    const double sectorStart = std::min(0.0, wiper.sweepAngle);
    const double sectorEnd = std::max(0.0, wiper.sweepAngle);
    for (const auto& triangle : geometry.wipedTriangles) {
        const double edgeA =
            std::hypot(triangle[1][0] - triangle[0][0], triangle[1][1] - triangle[0][1]);
        const double edgeB =
            std::hypot(triangle[2][0] - triangle[0][0], triangle[2][1] - triangle[0][1]);
        const int steps =
            std::clamp(static_cast<int>(std::ceil(std::max(edgeA, edgeB) / sampleSpacing)), 1, 200);
        for (int i = 0; i <= steps; ++i) {
            for (int j = 0; j <= steps - i; ++j) {
                const double a = static_cast<double>(i) / steps;
                const double b = static_cast<double>(j) / steps;
                const double s = triangle[0][0] + a * (triangle[1][0] - triangle[0][0]) +
                                 b * (triangle[2][0] - triangle[0][0]);
                const double t = triangle[0][1] + a * (triangle[1][1] - triangle[0][1]) +
                                 b * (triangle[2][1] - triangle[0][1]);
                const double relative =
                    wrapAngle(std::atan2(t - wiper.pivot[1], s - wiper.pivot[0]) - wiper.parkAngle);
                if (relative < sectorStart - 0.02 || relative > sectorEnd + 0.02) {
                    continue;
                }
                distances.push_back(std::hypot(s - wiper.pivot[0], t - wiper.pivot[1]));
            }
        }
    }
    return distances;
}

double percentile(std::vector<double>& values, double fraction) {
    const std::size_t index = std::min(
        values.size() - 1, static_cast<std::size_t>(fraction * static_cast<double>(values.size())));
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(index),
                     values.end());
    return values[index];
}

void addTriangle(ChannelGeometry& geometry, WindshieldRainChannelKind kind,
                 const std::array<std::array<double, 3>, 3>& triangle, bool wiped) {
    std::array<std::array<double, 2>, 3> plane;
    for (std::size_t corner = 0; corner < 3; ++corner) {
        plane[corner] = planeCoordinates(kind, triangle[corner]);
        geometry.minimumS = std::min(geometry.minimumS, plane[corner][0]);
        geometry.maximumS = std::max(geometry.maximumS, plane[corner][0]);
        geometry.minimumT = std::min(geometry.minimumT, plane[corner][1]);
        geometry.maximumT = std::max(geometry.maximumT, plane[corner][1]);
    }
    const std::array<double, 3> edgeA = {triangle[1][0] - triangle[0][0],
                                         triangle[1][1] - triangle[0][1],
                                         triangle[1][2] - triangle[0][2]};
    const std::array<double, 3> edgeB = {triangle[2][0] - triangle[0][0],
                                         triangle[2][1] - triangle[0][1],
                                         triangle[2][2] - triangle[0][2]};
    const std::array<double, 3> normal = {edgeA[1] * edgeB[2] - edgeA[2] * edgeB[1],
                                          edgeA[2] * edgeB[0] - edgeA[0] * edgeB[2],
                                          edgeA[0] * edgeB[1] - edgeA[1] * edgeB[0]};
    const double doubleArea = std::hypot(normal[0], normal[1], normal[2]);
    if (doubleArea > 0.0) {
        geometry.area += 0.5 * doubleArea;
        geometry.weightedVerticalNormal += 0.5 * std::abs(normal[2]);
    }
    if (wiped) {
        geometry.wipedTriangles.push_back(plane);
    }
}

} // namespace

std::unique_ptr<VehicleWindshieldRain>
VehicleWindshieldRain::analyse(std::span<const Vehicle::DisplayPart> parts,
                               const WindshieldRainAnalysisOptions& options) {
    if (!(options.texelMetres > 0.0) || options.maximumDimension < 16 ||
        options.maximumPixels < 256) {
        throw std::invalid_argument("Windshield rain analysis options are out of range");
    }
    std::array<ChannelGeometry, 2> geometry;
    std::vector<WindshieldRainBatchReference> references;
    for (std::size_t partIndex = 0; partIndex < parts.size(); ++partIndex) {
        const Vehicle::DisplayPart& part = parts[partIndex];
        if (part.isShadow) {
            continue;
        }
        for (std::size_t batchIndex = 0; batchIndex < part.batches.size(); ++batchIndex) {
            const Vehicle::Batch& batch = part.batches[batchIndex];
            const std::string variable = lowercase(batch.alphaScaleVariable);
            if (!variable.starts_with(rainVariablePrefix) || batch.vertices.size() < 3 ||
                batch.vertices.size() % 3 != 0) {
                continue;
            }
            const auto kind = contains(variable, "norm") ? WindshieldRainChannelKind::Side
                                                         : WindshieldRainChannelKind::Windscreen;
            const std::size_t channelIndex = kind == WindshieldRainChannelKind::Windscreen ? 0 : 1;
            const bool wiped = contains(variable, "wiped");
            for (std::size_t vertex = 0; vertex + 2 < batch.vertices.size(); vertex += 3) {
                addTriangle(geometry[channelIndex], kind,
                            {vertexPosition(batch.vertices[vertex]),
                             vertexPosition(batch.vertices[vertex + 1]),
                             vertexPosition(batch.vertices[vertex + 2])},
                            wiped);
            }
            references.push_back({partIndex, batchIndex, channelIndex});
        }
    }
    if (references.empty()) {
        return nullptr;
    }

    auto result = std::unique_ptr<VehicleWindshieldRain>(new VehicleWindshieldRain());
    result->asynchronous_ = options.asynchronous;
    std::array<std::optional<std::size_t>, 2> channelSlots;
    for (std::size_t channelIndex = 0; channelIndex < geometry.size(); ++channelIndex) {
        const ChannelGeometry& channelGeometry = geometry[channelIndex];
        if (!channelGeometry.valid()) {
            continue;
        }
        const auto kind = channelIndex == 0 ? WindshieldRainChannelKind::Windscreen
                                            : WindshieldRainChannelKind::Side;
        // Pad slightly so edge texels never clamp onto visible glass.
        const double margin = 0.01;
        const double minimumS = channelGeometry.minimumS - margin;
        const double minimumT = channelGeometry.minimumT - margin;
        const double width = channelGeometry.maximumS - channelGeometry.minimumS + 2.0 * margin;
        const double height = channelGeometry.maximumT - channelGeometry.minimumT + 2.0 * margin;
        const double texel =
            std::max({options.texelMetres, width / options.maximumDimension,
                      height / options.maximumDimension,
                      std::sqrt(width * height / static_cast<double>(options.maximumPixels))});

        openbus::WindshieldWaterSurface surface;
        surface.widthMetres = width;
        surface.heightMetres = height;
        surface.textureWidth = std::max(16, static_cast<int>(std::ceil(width / texel)));
        surface.textureHeight = std::max(16, static_cast<int>(std::ceil(height / texel)));
        const double verticalNormal =
            channelGeometry.area > 0.0
                ? std::clamp(channelGeometry.weightedVerticalNormal / channelGeometry.area, 0.0,
                             1.0)
                : 0.0;
        surface.gravityAlongGlass =
            std::sqrt(std::max(0.05, 1.0 - verticalNormal * verticalNormal));
        surface.airflow = kind == WindshieldRainChannelKind::Windscreen
                              ? openbus::WindshieldAirflow::Frontal
                              : openbus::WindshieldAirflow::Tangential;
        // Side glass sits in the attached boundary layer and sees much less direct impact.
        surface.impactExposure = kind == WindshieldRainChannelKind::Windscreen ? 1.0 : 0.3;
        surface.airflowFraction = kind == WindshieldRainChannelKind::Windscreen ? 0.5 : 0.8;
        surface.seed = options.seed * 2654435761ULL + channelIndex + 1;
        surface.maximumDroplets = kind == WindshieldRainChannelKind::Windscreen ? 12000 : 9000;

        WindshieldRainChannel channel;
        channel.kind = kind;
        // Local blade coordinates are relative to the texture domain's lower-left corner.
        const auto toLocal = [&](const std::array<double, 2>& point) {
            return std::array<double, 2>{point[0] - minimumS, point[1] - minimumT};
        };
        if (kind == WindshieldRainChannelKind::Windscreen) {
            std::vector<WiperCandidate> wipers;
            for (std::size_t partIndex = 0; partIndex < parts.size(); ++partIndex) {
                if (!isWiperArmPart(parts[partIndex])) {
                    continue;
                }
                const std::string& parent = parts[partIndex].animationParent;
                const bool parentIsWiper =
                    !parent.empty() &&
                    std::any_of(parts.begin(), parts.end(), [&](const Vehicle::DisplayPart& other) {
                        return other.meshIdentifier == parent && isWiperArmPart(other);
                    });
                if (parentIsWiper) {
                    continue;
                }
                auto candidate = analyseWiperArm(parts, partIndex, kind);
                if (!candidate) {
                    continue;
                }
                candidate->pivot = toLocal(candidate->pivot);
                // Pivots outside the glass domain belong to another surface (e.g. rear wipers).
                if (candidate->pivot[0] < -0.3 || candidate->pivot[0] > width + 0.3 ||
                    candidate->pivot[1] < -0.5 || candidate->pivot[1] > height + 0.3) {
                    continue;
                }
                const auto duplicate =
                    std::find_if(wipers.begin(), wipers.end(), [&](const WiperCandidate& other) {
                        return std::hypot(other.pivot[0] - candidate->pivot[0],
                                          other.pivot[1] - candidate->pivot[1]) < 0.1;
                    });
                if (duplicate != wipers.end()) {
                    duplicate->reach = std::max(duplicate->reach, candidate->reach);
                    continue;
                }
                wipers.push_back(*candidate);
            }

            ChannelGeometry localGeometry;
            for (const auto& triangle : channelGeometry.wipedTriangles) {
                localGeometry.wipedTriangles.push_back(
                    {toLocal(triangle[0]), toLocal(triangle[1]), toLocal(triangle[2])});
            }
            for (const WiperCandidate& wiper : wipers) {
                openbus::WindshieldWiperBlade blade;
                blade.pivotS = wiper.pivot[0];
                blade.pivotT = wiper.pivot[1];
                blade.parkAngle = wiper.parkAngle;
                blade.sweepAngle = wiper.sweepAngle;
                std::vector<double> distances = sectorDistances(localGeometry, wiper);
                if (distances.size() >= 32) {
                    blade.innerRadius = percentile(distances, 0.05);
                    blade.outerRadius = std::min(percentile(distances, 0.99), wiper.reach * 1.05);
                }
                if (!(blade.outerRadius > blade.innerRadius + 0.1)) {
                    blade.outerRadius = wiper.reach;
                    blade.innerRadius = 0.3 * wiper.reach;
                }
                surface.wipers.push_back(blade);
                channel.wipers.push_back({wiper.displayPartIndex, wiper.animationIndex, {}});
            }
            if (surface.wipers.empty() && !localGeometry.wipedTriangles.empty()) {
                // No animated arm: centre pivots below the swept area and drive them from wiperpos.
                double minS = std::numeric_limits<double>::infinity();
                double maxS = -minS;
                double minT = minS;
                double maxT = -minS;
                for (const auto& triangle : localGeometry.wipedTriangles) {
                    for (const auto& corner : triangle) {
                        minS = std::min(minS, corner[0]);
                        maxS = std::max(maxS, corner[0]);
                        minT = std::min(minT, corner[1]);
                        maxT = std::max(maxT, corner[1]);
                    }
                }
                const double sweptWidth = maxS - minS;
                const double sweptHeight = maxT - minT;
                const int bladeCount = sweptWidth > 1.6 * sweptHeight ? 2 : 1;
                for (int index = 0; index < bladeCount; ++index) {
                    openbus::WindshieldWiperBlade blade;
                    blade.pivotS = minS + sweptWidth * (bladeCount == 1 ? 0.5 : 0.25 + 0.5 * index);
                    blade.pivotT = minT;
                    blade.outerRadius =
                        std::min(sweptHeight, sweptWidth / (2.0 * bladeCount)) * 0.95;
                    blade.innerRadius = 0.25 * blade.outerRadius;
                    blade.parkAngle = 0.0;
                    blade.sweepAngle = std::numbers::pi * 0.9;
                    if (blade.outerRadius > 0.1) {
                        surface.wipers.push_back(blade);
                        channel.wipers.push_back({0, 0, "wiperpos"});
                    }
                }
            }
        }

        const float inverseWidth = static_cast<float>(1.0 / width);
        const float inverseHeight = static_cast<float>(1.0 / height);
        if (kind == WindshieldRainChannelKind::Windscreen) {
            channel.projection[0] = {0.0F, -inverseWidth, 0.0F,
                                     static_cast<float>(-minimumS / width)};
        } else {
            channel.projection[0] = {inverseWidth, 0.0F, 0.0F,
                                     static_cast<float>(-minimumS / width)};
        }
        channel.projection[1] = {0.0F, 0.0F, -inverseHeight,
                                 static_cast<float>(1.0 + minimumT / height)};
        channel.water = std::make_unique<openbus::WindshieldWater>(std::move(surface));
        channelSlots[channelIndex] = result->channels_.size();
        result->channels_.push_back(std::move(channel));
    }
    for (const WindshieldRainBatchReference& reference : references) {
        if (const auto slot = channelSlots[reference.channelIndex]) {
            result->batches_.push_back({reference.displayPartIndex, reference.batchIndex, *slot});
        }
    }
    if (result->channels_.empty() || result->batches_.empty()) {
        return nullptr;
    }
    return result;
}

VehicleWindshieldRain::~VehicleWindshieldRain() {
    if (worker_.joinable()) {
        {
            std::lock_guard lock(mutex_);
            stopping_ = true;
        }
        condition_.notify_all();
        worker_.join();
    }
}

void VehicleWindshieldRain::runJob() {
    for (std::size_t index = 0; index < channels_.size(); ++index) {
        WindshieldRainChannel& channel = channels_[index];
        channel.water->step(jobInputs_[index]);
        const std::uint64_t waterRevision = channel.water->revision();
        const bool firstFrame = !channel.rendered && !channel.backRendered;
        if (firstFrame || (jobRender_ && waterRevision != channel.renderedWaterRevision)) {
            channel.water->render(channel.backPixels);
            channel.renderedWaterRevision = waterRevision;
            channel.backRendered = true;
        }
    }
}

void VehicleWindshieldRain::publish() {
    for (WindshieldRainChannel& channel : channels_) {
        if (!channel.backRendered) {
            continue;
        }
        channel.pixels.swap(channel.backPixels);
        channel.backRendered = false;
        channel.rendered = true;
        ++channel.pixelRevision;
    }
}

void VehicleWindshieldRain::update(const ::Variables& variables,
                                   std::span<const Vehicle::DisplayPart> parts, double timeStep) {
    if (!std::isfinite(timeStep) || timeStep < 0.0) {
        throw std::invalid_argument("Windshield rain time step must be finite and non-negative");
    }
    pendingTime_ += timeStep;
    renderClock_ += timeStep;
    if (asynchronous_) {
        std::lock_guard lock(mutex_);
        if (jobQueued_ || jobRunning_) {
            // The worker is still busy; its elapsed time is folded into the next job.
            return;
        }
        if (jobFinished_) {
            publish();
            jobFinished_ = false;
        }
    }

    const auto get = [&](const char* name) {
        const double value = variables.get(name);
        return std::isfinite(value) ? value : 0.0;
    };
    const double airTemperature = get("weather_temperature");
    const double absoluteHumidity = get("weather_abshum");
    const double windscreenTemperature =
        variables.has("openbus_windscreen_temp") ? get("openbus_windscreen_temp") : airTemperature;

    openbus::WindshieldWaterInputs inputs;
    // Large frame hitches are simulated as at most a quarter-second step.
    inputs.timeStep = std::min(pendingTime_, 0.25);
    pendingTime_ = 0.0;
    inputs.precipitationType = static_cast<int>(std::lround(get("preciptype")));
    inputs.precipitationIntensity = std::clamp(get("preciprate"), 0.0, 1.0);
    inputs.vehicleSpeed = std::abs(get("velocity")) / 3.6;
    inputs.washer = get("wiper_wascher_sw") > 0.0 || get("cp_wischer_wascher_sw") > 0.0;
    inputs.airTemperatureCelsius = airTemperature;
    inputs.airAbsoluteHumidity = absoluteHumidity > 0.0
                                     ? absoluteHumidity
                                     : 0.7 * openbus::saturationVapourDensity(airTemperature);

    jobInputs_.resize(channels_.size());
    for (std::size_t channelIndex = 0; channelIndex < channels_.size(); ++channelIndex) {
        const WindshieldRainChannel& channel = channels_[channelIndex];
        inputs.wiperPositions.clear();
        for (const WindshieldRainWiperBinding& wiper : channel.wipers) {
            if (!wiper.variable.empty()) {
                inputs.wiperPositions.push_back(get(wiper.variable.c_str()));
                continue;
            }
            double control = 0.0;
            if (wiper.displayPartIndex < parts.size()) {
                const Vehicle::DisplayPart& part = parts[wiper.displayPartIndex];
                if (wiper.animationIndex < part.animations.size()) {
                    const ModelAnimation& animation = part.animations[wiper.animationIndex];
                    const double amount =
                        wiper.animationIndex < part.animationStates.size() &&
                                part.animationStates[wiper.animationIndex].initialized
                            ? part.animationStates[wiper.animationIndex].currentAmount
                            : variables.get(animation.variable) * animation.scale +
                                  animation.offset;
                    control = (amount - animation.offset) / animation.scale;
                }
            }
            inputs.wiperPositions.push_back(std::isfinite(control) ? control : 0.0);
        }
        const bool windscreen = channel.kind == WindshieldRainChannelKind::Windscreen;
        // The cabin climate model tracks the windscreen; other glass has no defrost outlets and
        // follows the outside air, fogging slightly more readily.
        inputs.glassTemperatureCelsius = windscreen ? windscreenTemperature : airTemperature;
        inputs.interiorFog = std::min(1.0, std::clamp(get("openbus_windscreen_fog"), 0.0, 1.0) *
                                               (windscreen ? 1.0 : 1.15));
        jobInputs_[channelIndex] = inputs;
    }

    jobRender_ = renderClock_ >= renderInterval;
    if (jobRender_) {
        renderClock_ = std::fmod(renderClock_, renderInterval);
    }

    if (!asynchronous_) {
        runJob();
        publish();
        return;
    }
    if (!worker_.joinable()) {
        worker_ = std::thread([this] {
            std::unique_lock lock(mutex_);
            while (true) {
                condition_.wait(lock, [this] { return stopping_ || jobQueued_; });
                if (stopping_) {
                    return;
                }
                jobQueued_ = false;
                jobRunning_ = true;
                lock.unlock();
                runJob();
                lock.lock();
                jobRunning_ = false;
                jobFinished_ = true;
            }
        });
    }
    {
        std::lock_guard lock(mutex_);
        jobQueued_ = true;
    }
    condition_.notify_one();
}

std::span<const WindshieldRainChannel> VehicleWindshieldRain::channels() const noexcept {
    return channels_;
}

std::span<const WindshieldRainBatchReference> VehicleWindshieldRain::batches() const noexcept {
    return batches_;
}

} // namespace openbus::app::vehicle
