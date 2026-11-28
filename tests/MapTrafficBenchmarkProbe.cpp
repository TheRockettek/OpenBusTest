#include "MapTrafficRuntimeProbeSupport.h"

namespace openbus::traffic_probe {

void benchmarkDrivingLookahead(std::size_t actorCount, double spacingMeters,
                               bool reducedSpeedLookahead, bool sharedDirectedRoute) {
    using namespace openbus::map;
    std::vector<MapTrafficActor> actors(actorCount);
    std::vector<MapTrafficActor*> pointers;
    for (std::size_t index = 0; index < actors.size(); ++index) {
        auto& actor = actors[index];
        for (int segmentIndex = 0; segmentIndex < 20; ++segmentIndex) {
            MapTrafficRouteSegment segment;
            segment.spline.placement = makeSpline(
                10000 + static_cast<int>(sharedDirectedRoute ? 0 : index) * 20 + segmentIndex, 0,
                0, segmentIndex * (sharedDirectedRoute ? 5000.0 : 10.0));
            segment.spline.placement.length = sharedDirectedRoute ? 5000.0 : 10.0;
            segment.spline.placement.localX =
                sharedDirectedRoute ? 0.0 : static_cast<double>(index) * spacingMeters;
            actor.route.segments.push_back(segment);
            actor.route.cumulativeEndDistances.push_back(
                (segmentIndex + 1) * (sharedDirectedRoute ? 5000.0 : 10.0));
        }
        actor.route.totalLength = sharedDirectedRoute ? 100000.0 : 200.0;
        actor.distanceMeters = 20.0 + (sharedDirectedRoute ? index * spacingMeters : 0.0);
        actor.speedMetersPerSecond = 10.0;
        actor.cruiseSpeedMetersPerSecond = 12.0;
        actor.reducedSpeedLookahead = reducedSpeedLookahead;
        pointers.push_back(&actor);
    }
    // Warm up outside the timed region; actors have distinct, non-conflicting routes.
    advanceMapTrafficDriving(pointers, {}, 0.016);
    const auto start = std::chrono::steady_clock::now();
    constexpr int updates = 30;
    for (int update = 0; update < updates; ++update) {
        advanceMapTrafficDriving(pointers, {}, 0.016);
    }
    const double milliseconds =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    double distanceSum = 0.0;
    double speedSum = 0.0;
    for (const auto& actor : actors) {
        require(actor.blockReason == MapTrafficBlockReason::None,
                "distant movement reservations must not block free-flowing traffic");
        requireNear(actor.speedMetersPerSecond, 10.0 + 31.0 * 0.016 * 1.6,
                    "free-flowing benchmark actors accelerate without reservation constraints");
        distanceSum += actor.distanceMeters;
        speedSum += actor.speedMetersPerSecond;
    }
    std::cout << std::setprecision(17) << "TRAFFIC_LOOKAHEAD_BENCHMARK actors=" << actors.size()
              << " updates=" << updates << " reduced_speed_lookahead="
              << reducedSpeedLookahead << " shared_route=" << sharedDirectedRoute
              << " ms_per_update=" << milliseconds / updates
              << " distance_sum=" << distanceSum << " speed_sum=" << speedSum << '\n';
}

void benchmarkDrivingQueue(bool verify, bool mixedDimensions) {
    using namespace openbus::map;
    MapTrafficRouteSegment segment;
    segment.spline.placement = makeSpline(99000, 0, 0, 0.0);
    segment.spline.placement.localX = 0.0;
    segment.spline.placement.elevation = 0.0;
    segment.spline.placement.length = 1000.0;
    MapTrafficRoute route;
    route.segments = {segment};
    route.cumulativeEndDistances = {1000.0};
    route.totalLength = 1000.0;
    std::vector<MapTrafficActor> actors(104);
    std::vector<MapTrafficActor*> pointers;
    for (std::size_t index = 0; index < actors.size(); ++index) {
        auto& actor = actors[index];
        actor.route = route;
        actor.distanceMeters = 20.0 + index * 7.0;
        actor.speedMetersPerSecond = 3.0;
        actor.cruiseSpeedMetersPerSecond = 10.0;
        if (mixedDimensions) {
            actor.lengthMeters = index % 3 == 0 ? 6.0 : 4.0;
            actor.widthMeters = index % 2 == 0 ? 2.4 : 1.8;
            actor.rearAxleOffsetMeters = index % 4 == 0 ? -1.0 : 0.0;
        }
        pointers.push_back(&actor);
    }
    actors.back().speedMetersPerSecond = 0.0;
    actors.back().cruiseSpeedMetersPerSecond = 0.0;
    std::uint64_t stateHash = 1469598103934665603ULL;
    const auto mix = [&](std::uint64_t value) {
        stateHash ^= value;
        stateHash *= 1099511628211ULL;
    };
    const auto mixDouble = [&](double value) {
        std::uint64_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        mix(bits);
    };
    constexpr int updates = 120;
    double milliseconds = 0.0;
    for (int update = 0; update < updates; ++update) {
        const auto start = std::chrono::steady_clock::now();
        advanceMapTrafficDriving(pointers, {}, 0.05, update * 0.05);
        milliseconds += std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - start)
                            .count();
        if (verify) {
            for (std::size_t index = 1; index < actors.size(); ++index) {
                const double gap = actors[index].distanceMeters - actors[index - 1].distanceMeters -
                                   (actors[index].lengthMeters + actors[index - 1].lengthMeters) *
                                       0.5;
                require(gap >= -1.0e-8, "dense same-route queue preserves physical clearance");
            }
        }
        for (const auto& actor : actors) {
            mixDouble(actor.distanceMeters);
            mixDouble(actor.speedMetersPerSecond);
            mixDouble(actor.targetSpeedMetersPerSecond);
            mixDouble(actor.junctionWaitSeconds);
            mix(static_cast<std::uint64_t>(actor.blockReason));
            mix(actor.blockingActor == nullptr
                    ? actors.size()
                    : static_cast<std::size_t>(actor.blockingActor - actors.data()));
            mixDouble(actor.junctionClaimEndMeters.value_or(-1.0));
        }
    }
    if (verify && (actors.back().speedMetersPerSecond != 0.0 ||
                   actors[actors.size() - 2].speedMetersPerSecond > 1.0)) {
        throw std::runtime_error(
            "dense queue did not slow behind its leader: leader=" +
            std::to_string(actors.back().speedMetersPerSecond) + " follower=" +
            std::to_string(actors[actors.size() - 2].speedMetersPerSecond));
    }
    std::cout << std::setprecision(17) << "TRAFFIC_QUEUE_BENCHMARK actors=" << actors.size()
              << " updates=" << updates << " mixed_dimensions=" << mixedDimensions
              << " ms_per_update=" << milliseconds / updates
              << " state_hash=" << std::hex << stateHash << std::dec << '\n';
}

void benchmarkDrivingJunctionGrid(bool multiSubstep) {
    using namespace openbus::map;
    std::vector<MapTrafficActor> actors = makeJunctionGridActors();
    // Covers every actor's state after every update for before/after checks.
    std::uint64_t stateHash = 1469598103934665603ULL;
    const auto mix = [&](std::uint64_t value) {
        stateHash ^= value;
        stateHash *= 1099511628211ULL;
    };
    const auto mixDouble = [&](double value) {
        std::uint64_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        mix(bits);
    };
    const int updates = multiSubstep ? 80 : 600;
    const double stepSeconds = multiSubstep ? 0.2 : 1.0 / 60.0;
    double movingMilliseconds = 0.0;
    for (int update = 0; update < updates; ++update) {
        std::vector<MapTrafficActor*> pointers;
        for (auto& actor : actors) {
            if (actor.distanceMeters < actor.route.totalLength) {
                pointers.push_back(&actor);
            } else {
                actor.speedMetersPerSecond = 0.0;
            }
        }
        const auto start = std::chrono::steady_clock::now();
        advanceMapTrafficDriving(pointers, {}, stepSeconds, update * stepSeconds);
        movingMilliseconds +=
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                .count();
        for (const auto& actor : actors) {
            mixDouble(actor.distanceMeters);
            mixDouble(actor.speedMetersPerSecond);
            mixDouble(actor.junctionWaitSeconds);
            mix(static_cast<std::uint64_t>(actor.blockReason));
            mixDouble(actor.junctionClaimEndMeters.value_or(-1.0));
        }
    }
    double distanceSum = 0.0;
    std::size_t finished = 0;
    for (const auto& actor : actors) {
        distanceSum += actor.distanceMeters;
        finished += actor.distanceMeters >= actor.route.totalLength ? 1U : 0U;
    }
    std::cout << std::setprecision(17) << "TRAFFIC_JUNCTION_BENCHMARK actors=" << actors.size()
              << " updates=" << updates << " ms_per_update=" << movingMilliseconds / updates
              << " step_seconds=" << stepSeconds
              << " finished=" << finished << " distance_sum=" << distanceSum
              << " state_hash=" << std::hex << stateHash << std::dec << '\n';
}

} // namespace openbus::traffic_probe
