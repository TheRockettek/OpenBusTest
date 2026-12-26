#pragma once

#include "map/traffic/MapTrafficRuntimeInternal.h"

namespace openbus::map::detail {

struct TrafficSignalApproach {
    const MapTrafficSignalSchedule* schedule = nullptr;
    double distanceToStopMeters = 0.0;
    std::size_t segmentIndex = 0;
    double distanceToEntryMeters = 0.0;
};

inline std::optional<TrafficSignalApproach>
nextTrafficSignalApproach(const MapTrafficActor& actor) {
    const MapTrafficRoute& route = actor.route;
    if (route.segments.size() != route.cumulativeEndDistances.size() ||
        !std::isfinite(actor.distanceMeters) || actor.distanceMeters < 0.0) {
        return std::nullopt;
    }

    std::optional<TrafficSignalApproach> nearest;
    double segmentStart = 0.0;
    for (std::size_t index = 0; index < route.segments.size(); ++index) {
        const MapTrafficRouteSegment& segment = route.segments[index];
        const double segmentEnd = route.cumulativeEndDistances[index];
        if (!segment.trafficSignal.has_value() || !std::isfinite(segmentEnd) ||
            segmentEnd <= segmentStart) {
            segmentStart = segmentEnd;
            continue;
        }

        double distanceToSegmentStart = 0.0;
        if (segmentStart <= 1.0e-9 && actor.distanceMeters <= 1.0e-9) {
            distanceToSegmentStart = 0.0;
        } else if (actor.distanceMeters < segmentStart) {
            distanceToSegmentStart = segmentStart - actor.distanceMeters;
        } else if (actor.distanceMeters <= segmentEnd) {
            if (route.closed) {
                distanceToSegmentStart = route.totalLength - actor.distanceMeters + segmentStart;
            } else if (route.loopStartDistance.has_value() &&
                       segmentStart >= *route.loopStartDistance) {
                distanceToSegmentStart = route.totalLength - actor.distanceMeters + segmentStart -
                                         *route.loopStartDistance;
            } else {
                segmentStart = segmentEnd;
                continue;
            }
        } else if (route.closed) {
            distanceToSegmentStart = route.totalLength - actor.distanceMeters + segmentStart;
        } else if (route.loopStartDistance.has_value() &&
                   segmentStart >= *route.loopStartDistance) {
            distanceToSegmentStart =
                route.totalLength - actor.distanceMeters + segmentStart - *route.loopStartDistance;
        } else {
            segmentStart = segmentEnd;
            continue;
        }

        const double stopOffset = actor.lengthMeters * 0.5 + 0.75;
        const double distanceToStop = std::max(0.0, distanceToSegmentStart - stopOffset);
        if (!nearest.has_value() || distanceToStop < nearest->distanceToStopMeters) {
            nearest = TrafficSignalApproach{&*segment.trafficSignal, distanceToStop, index,
                                            distanceToSegmentStart};
        }
        segmentStart = segmentEnd;
    }
    return nearest;
}

inline std::optional<int> trafficSignalStateAtTime(const MapTrafficSignalSchedule& schedule,
                                                   double elapsedSeconds) {
    return mapTrafficSignalStateAtTime(schedule, elapsedSeconds);
}

inline bool trafficSignalBlocksActor(const MapTrafficActor& actor,
                                     const TrafficSignalApproach& approach,
                                     double signalClockSeconds) {
    const auto state = trafficSignalStateAtTime(*approach.schedule, signalClockSeconds);
    if (!state.has_value()) {
        return true;
    }
    return !mapTrafficSignalPhasePermissive(*state) &&
           actor.committedSignalSegmentIndex != approach.segmentIndex;
}

inline bool updateTrafficSignalStopDecision(MapTrafficActor& actor,
                                            const std::optional<TrafficSignalApproach>& approach,
                                            double signalClockSeconds) {
    if (!approach.has_value()) {
        actor.committedSignalSegmentIndex.reset();
        return false;
    }
    if (actor.committedSignalSegmentIndex != approach->segmentIndex) {
        actor.committedSignalSegmentIndex.reset();
    }
    const auto state = trafficSignalStateAtTime(*approach->schedule, signalClockSeconds);
    if (!state.has_value()) {
        return true;
    }
    if (mapTrafficSignalPhasePermissive(*state)) {
        actor.committedSignalSegmentIndex.reset();
        return false;
    }
    const double stoppingDistance = actor.speedMetersPerSecond * actor.speedMetersPerSecond /
                                    (2.0 * trafficBrakingDeceleration);
    // Do not hard-clamp a moving vehicle at a newly blocking signal it cannot brake for.
    // Once committed, slowing for another vehicle must not revoke the entry decision.
    if (approach->distanceToEntryMeters > 0.0 && actor.speedMetersPerSecond > 0.5 &&
        approach->distanceToStopMeters + 1.0e-9 < stoppingDistance) {
        actor.committedSignalSegmentIndex = approach->segmentIndex;
    }
    return actor.committedSignalSegmentIndex != approach->segmentIndex;
}

} // namespace openbus::map::detail
