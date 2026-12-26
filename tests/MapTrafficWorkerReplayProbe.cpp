#include "app/traffic/MapTrafficWorker.h"

#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace {

using Worker = openbus::app::MapTrafficWorker;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

openbus::map::MapTrafficActor makeActor(double distance, double speed, double routeLength) {
    openbus::map::MapSplinePlacement spline;
    spline.splineId = 1;
    spline.length = routeLength;
    spline.geometryValid = true;

    openbus::map::MapTrafficRouteSegment segment;
    segment.spline = {spline, 0, 0};

    openbus::map::MapTrafficActor actor;
    actor.modelPath = "worker-replay-probe";
    actor.route.segments.push_back(std::move(segment));
    actor.route.cumulativeEndDistances = {routeLength};
    actor.route.totalLength = routeLength;
    actor.distanceMeters = distance;
    actor.speedMetersPerSecond = speed;
    actor.cruiseSpeedMetersPerSecond = speed;
    actor.targetSpeedMetersPerSecond = speed;
    return actor;
}

Worker::ActorInput makeInput(std::size_t stateIndex, double distance, double speed,
                             double routeLength) {
    auto actor = makeActor(distance, speed, routeLength);
    Worker::ActorMotion motion;
    motion.distanceMeters = distance;
    motion.speedMetersPerSecond = speed;
    motion.targetSpeedMetersPerSecond = speed;
    return {stateIndex,
            1,
            std::make_shared<const openbus::map::MapTrafficActor>(std::move(actor)),
            motion,
            std::nullopt,
            std::nullopt,
            false};
}

void mix(std::uint64_t& hash, std::uint64_t value) {
    hash ^= value;
    hash *= 1099511628211ULL;
}

void mixDouble(std::uint64_t& hash, double value) {
    mix(hash, std::bit_cast<std::uint64_t>(value));
}

void mixOptionalDouble(std::uint64_t& hash, const std::optional<double>& value) {
    mix(hash, value.has_value());
    if (value) {
        mixDouble(hash, *value);
    }
}

void mixResult(std::uint64_t& hash, const Worker::ActorResult& actor) {
    mix(hash, actor.stateIndex);
    mix(hash, actor.generation);
    mixDouble(hash, actor.motion.distanceMeters);
    mixDouble(hash, actor.motion.speedMetersPerSecond);
    mixDouble(hash, actor.motion.targetSpeedMetersPerSecond);
    mixDouble(hash, actor.motion.lateralOffsetMeters);
    mixDouble(hash, actor.motion.junctionWaitSeconds);
    mixOptionalDouble(hash, actor.motion.scheduledStopDistanceMeters);
    mix(hash, static_cast<std::uint64_t>(actor.motion.blockReason));
    mix(hash, actor.motion.blockingObstacleIndex.has_value());
    if (actor.motion.blockingObstacleIndex) {
        mix(hash, *actor.motion.blockingObstacleIndex);
    }
    mixOptionalDouble(hash, actor.motion.junctionClaimEndMeters);
    mix(hash, actor.motion.committedSignalSegmentIndex.has_value());
    if (actor.motion.committedSignalSegmentIndex) {
        mix(hash, *actor.motion.committedSignalSegmentIndex);
    }
    mix(hash, actor.blockingActorStateIndex.has_value());
    if (actor.blockingActorStateIndex) {
        mix(hash, *actor.blockingActorStateIndex);
    }
    mix(hash, actor.blockingActorGeneration.has_value());
    if (actor.blockingActorGeneration) {
        mix(hash, *actor.blockingActorGeneration);
    }
    for (const double coordinate : actor.pose.position) {
        mixDouble(hash, coordinate);
    }
    mixDouble(hash, actor.pose.headingRadians);
    mix(hash, static_cast<std::uint64_t>(actor.pose.splineId));
    mixDouble(hash, actor.pose.pitchRadians);
    mixDouble(hash, actor.pose.rollRadians);
    mixDouble(hash, actor.travelHeadingRadians);
}

std::uint64_t runReplay(std::size_t actorCount) {
    constexpr int tickCount = 120;
    constexpr double stepSeconds = 1.0 / 50.0;
    const double routeLength = actorCount > 2 ? 10000.0 : 100.0;
    Worker worker;
    worker.setSimulationRateHz(50.0);
    std::vector<Worker::ActorInput> inputs;
    inputs.reserve(actorCount);
    for (std::size_t index = 0; index < actorCount; ++index) {
        const double distance = index == 0 ? 10.0 : index == 1 ? 16.0 : 40.0 + (index - 2) * 12.0;
        const double speed = index == 1 || index + 1 == actorCount ? 0.0 : 5.0;
        inputs.push_back(makeInput(index, distance, speed, routeLength));
    }

    std::uint64_t hash = 14695981039346656037ULL;
    bool observedFollowingBlocker = false;
    for (int tick = 0; tick < tickCount; ++tick) {
        worker.submit(inputs, {}, {}, {}, {}, {}, stepSeconds,
                      static_cast<double>(tick + 1) * stepSeconds);

        std::optional<Worker::UpdateResults> results;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!results && std::chrono::steady_clock::now() < deadline) {
            results = worker.takeLatestResults();
            if (!results) {
                std::this_thread::yield();
            }
        }
        require(results.has_value(), "traffic worker replay tick timed out");
        require(results->actors.size() == inputs.size() &&
                    std::abs(results->elapsedSeconds - stepSeconds) < 1.0e-9,
                "replay must produce exactly one result per fixed simulation tick");
        observedFollowingBlocker |=
            results->actors[0].blockingActorStateIndex == std::optional<std::size_t>{1} &&
            results->actors[0].blockingActorGeneration == std::optional<std::uint64_t>{1};
        mixDouble(hash, results->elapsedSeconds);

        for (std::size_t index = 0; index < results->actors.size(); ++index) {
            const Worker::ActorResult& actor = results->actors[index];
            mixResult(hash, actor);
            inputs[index].motion = actor.motion;
            inputs[index].blockingActorStateIndex = actor.blockingActorStateIndex;
            inputs[index].blockingActorGeneration = actor.blockingActorGeneration;
        }
    }
    require(observedFollowingBlocker,
            "replay must exercise the follower's blocker resolution against the stopped vehicle");
    return hash;
}

void runProbe() {
    const std::uint64_t firstPairReplay = runReplay(2);
    const std::uint64_t secondPairReplay = runReplay(2);
    require(firstPairReplay == secondPairReplay,
            "identical traffic-worker inputs must produce identical tick-by-tick outputs");
    const std::uint64_t firstStressReplay = runReplay(64);
    const std::uint64_t secondStressReplay = runReplay(64);
    require(firstStressReplay == secondStressReplay,
            "identical traffic-worker stress inputs must produce identical tick-by-tick outputs");
    std::cout << "Map traffic worker pair hash: " << std::hex << firstPairReplay
              << " stress hash: " << firstStressReplay << '\n';
}

} // namespace

int main() {
    try {
        runProbe();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "map traffic worker replay probe failed: " << error.what() << '\n';
        return 1;
    }
}
