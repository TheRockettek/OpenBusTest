#include "map/collision/MapCollisionStreamer.h"

#include "core/PerfTrace.h"
#include "core/Logger.h"
#include "physics/World.h"
#include "map/collision/MapCollisionBuilder.h"
#include "map/MapTileWindow.h"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <exception>
#include <future>
#include <iostream>
#include <mutex>
#include <string>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <unordered_set>
#include <utility>

namespace openbus::map {
#ifdef OPENBUS_COLLISION_STREAMER_PROBE_HOOKS
void collisionStreamerProbePoint(const MapDefinition* map, const char* point,
                                 bool terrainRetryUnscheduled);
#endif
namespace {

constexpr std::size_t kMaximumBuildAttempts = 3;
constexpr std::size_t kMaximumScheduledJobsPerKind = 64;
constexpr auto kBuildRetryDelay = std::chrono::milliseconds(100);

std::uint64_t tileKey(int x, int y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32U) |
           static_cast<std::uint32_t>(y);
}

std::string tileLabel(int x, int y) {
    return "tile (" + std::to_string(x) + "," + std::to_string(y) + ")";
}

template <typename RetryStates>
bool hasReachedRetryLimit(const RetryStates& retryStates, std::uint64_t key) {
    const auto retry = retryStates.find(key);
    return retry != retryStates.end() && retry->second.attempts >= kMaximumBuildAttempts;
}

template <typename RetryStates>
bool isRetryDue(const RetryStates& retryStates, std::uint64_t key,
                std::chrono::steady_clock::time_point now) {
    const auto retry = retryStates.find(key);
    return retry == retryStates.end() ||
           (retry->second.attempts < kMaximumBuildAttempts && now >= retry->second.retryAt);
}

template <typename RetryStates>
std::size_t recordBuildFailure(RetryStates& retryStates, std::uint64_t key) {
    auto& retry = retryStates[key];
    ++retry.attempts;
    if (retry.attempts < kMaximumBuildAttempts) {
        retry.retryAt =
            std::chrono::steady_clock::now() + kBuildRetryDelay * static_cast<int>(retry.attempts);
    }
    return retry.attempts;
}

} // namespace

struct MapCollisionStreamer::WorkerState {
    struct Job {
        std::uint64_t key = 0;
        int tileX = 0;
        int tileY = 0;
    };

    struct Result {
        std::uint64_t key = 0;
        int tileX = 0;
        int tileY = 0;
        std::optional<TerrainCollisionGrid> terrain;
        PreparedMapTileCollision staticCollision;
        std::vector<MapPoleCollision> poles;
        MapCollisionStaticBuildDiagnostics staticDiagnostics;
        std::exception_ptr error;
        bool terrainOnly = false;
    };

    WorkerState(const MapDefinition& mapDefinition, std::filesystem::path root,
                World& collisionWorld,
                const std::vector<std::pair<int, int>>& preloadedTerrainTiles)
        : map(mapDefinition), omsiRoot(std::move(root)), world(collisionWorld) {
        for (const auto& [tileX, tileY] : preloadedTerrainTiles) {
            preloadedTerrainKeys.insert(tileKey(tileX, tileY));
        }
        connectionsFuture = std::async(std::launch::async, [this] {
                                openbus::rendering::TraceScope trace(
                                    "map_collision", "MapCollisionStreamer.loadRoadConnections");
                                return loadMapRoadConnections(map, omsiRoot);
                            }).share();
        sceneryFuture = std::async(std::launch::async, [this] {
                            openbus::rendering::TraceScope trace(
                                "map_collision", "MapCollisionStreamer.buildSceneryCollisionIndex");
                            return buildMapSceneryCollisionIndex(map, omsiRoot);
                        }).share();
        terrainThread = std::thread([this] { runTerrain(); });
        thread = std::thread([this] { run(); });
    }

    ~WorkerState() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
            pending.clear();
            terrainPending.clear();
        }
        condition.notify_all();
        if (thread.joinable()) {
            thread.join();
        }
        if (terrainThread.joinable()) {
            terrainThread.join();
        }
    }

    void run() {
        while (true) {
            Job job;
            {
                std::unique_lock<std::mutex> lock(mutex);
                condition.wait(lock, [this] { return stopping || !pending.empty(); });
                if (stopping) {
                    break;
                }
                job = pending.front();
                pending.pop_front();
                if (!desiredKeys.contains(job.key)) {
                    scheduledKeys.erase(job.key);
                    condition.notify_all();
                    continue;
                }
                collisionBusy = true;
            }

            Result result;
            result.key = job.key;
            result.tileX = job.tileX;
            result.tileY = job.tileY;
            try {
#ifdef OPENBUS_COLLISION_STREAMER_PROBE_HOOKS
                collisionStreamerProbePoint(&map, "before-static-build", false);
#endif
                openbus::rendering::TraceScope buildTileTrace(
                    "map_collision", "MapCollisionStreamer.buildCollisionTile");
                const auto tile =
                    std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& ref) {
                        return ref.x == job.tileX && ref.y == job.tileY;
                    });
                if (tile == map.tiles.end()) {
                    throw std::runtime_error("Collision request references a missing map tile");
                }
                const auto& scenery = sceneryCollisions();
                if (!scenery.tileLoadFailures.empty()) {
                    std::call_once(sceneryFailureWarning, [&scenery] {
                        const auto& first = scenery.tileLoadFailures.front();
                        gameLog.Warning("Map scenery collision index omitted " +
                                        std::to_string(scenery.tileLoadFailures.size()) +
                                        " tile(s); first failure at " +
                                        tileLabel(first.tileX, first.tileY) + ": " + first.detail);
                    });
                }
                if (scenery.firstUnresolvedCollisionPlacement) {
                    std::call_once(sceneryPlacementWarning, [&scenery] {
                        const auto& first = *scenery.firstUnresolvedCollisionPlacement;
                        gameLog.Warning("Map scenery collision index has " +
                                        std::to_string(scenery.unresolvedCollisionPlacements) +
                                        " unresolved placement issue(s); first object ID=" +
                                        std::to_string(first.mapObjectId) + " at " +
                                        tileLabel(first.sourceTileX, first.sourceTileY) +
                                        ", asset=" + first.assetPath + ": " + first.detail);
                    });
                }
                if (scenery.firstTerrainPositionUncertainty) {
                    std::call_once(sceneryTerrainWarning, [&scenery] {
                        const auto& first = *scenery.firstTerrainPositionUncertainty;
                        gameLog.Warning(
                            "Map scenery collision index has " +
                            std::to_string(scenery.terrainPositionUncertainPlacements) +
                            " terrain-dependent placement(s) with uncertain positions; first "
                            "object ID=" +
                            std::to_string(first.mapObjectId) + " at " +
                            tileLabel(first.sourceTileX, first.sourceTileY) +
                            ", asset=" + first.assetPath + ": " + first.detail);
                    });
                }
                MapRoadCollisionResult roadCollision = buildMapRoadCollisionTile(
                    map, omsiRoot, job.tileX, job.tileY, &roadConnections(), &scenery);
                if (!roadCollision.connectionIndexFinalized ||
                    roadCollision.connectionInputIssues != 0 ||
                    roadCollision.unresolvedConnections != 0) {
                    std::call_once(roadConnectionWarning, [&roadCollision] {
                        gameLog.Warning(
                            "Map road collision connection index is unverified: finalized=" +
                            std::string(roadCollision.connectionIndexFinalized ? "yes" : "no") +
                            ", input issues=" +
                            std::to_string(roadCollision.connectionInputIssues) +
                            ", unresolved connections=" +
                            std::to_string(roadCollision.unresolvedConnections) +
                            (roadCollision.firstConnectionInputIssue.empty()
                                 ? ""
                                 : ", first=" + roadCollision.firstConnectionInputIssue));
                    });
                }
                result.staticDiagnostics = {
                    roadCollision.skippedProfiles,
                    roadCollision.skippedSplines,
                    roadCollision.sceneryCollisionMeshesMissing,
                    scenery.tileLoadFailures.size(),
                    scenery.unresolvedCollisionPlacements,
                    roadCollision.failedSurfaceHeightMaps,
                    scenery.terrainPositionUncertainPlacements,
                    roadCollision.profilesWithCollisionInputIssues,
                    roadCollision.firstProfileCollisionInputIssue,
                    roadCollision.malformedSplineChainOffsets,
                    roadCollision.unsupportedTileSections,
                    roadCollision.firstUnsupportedTileSection,
                    roadCollision.tileInputDiagnostics,
                    roadCollision.firstTileInputDiagnostic,
                    roadCollision.profilesWithUnsupportedDirectives,
                    roadCollision.firstUnsupportedProfileDirective,
                    roadCollision.connectionIndexFinalized,
                    roadCollision.connectionInputIssues,
                    roadCollision.firstConnectionInputIssue,
                    roadCollision.unresolvedConnections,
                };
                result.staticCollision =
                    world.prepareMapTileStaticCollision(std::move(roadCollision.meshes));
                result.poles = std::move(roadCollision.poles);
            } catch (...) {
                result.error = std::current_exception();
            }

            {
                std::lock_guard<std::mutex> lock(mutex);
                completed.push_back(std::move(result));
                collisionBusy = false;
            }
            condition.notify_all();
#ifdef OPENBUS_COLLISION_STREAMER_PROBE_HOOKS
            collisionStreamerProbePoint(&map, "after-static-enqueued", false);
#endif
        }
    }

    void runTerrain() {
        while (true) {
            Job job;
            {
                std::unique_lock<std::mutex> lock(mutex);
                condition.wait(lock, [this] { return stopping || !terrainPending.empty(); });
                if (stopping) {
                    break;
                }
                job = terrainPending.front();
                terrainPending.pop_front();
                if (!desiredKeys.contains(job.key)) {
                    terrainScheduledKeys.erase(job.key);
                    condition.notify_all();
                    continue;
                }
                terrainBusy = true;
            }

            Result result;
            result.key = job.key;
            result.tileX = job.tileX;
            result.tileY = job.tileY;
            result.terrainOnly = true;
            try {
                const auto tile =
                    std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& ref) {
                        return ref.x == job.tileX && ref.y == job.tileY;
                    });
                if (tile == map.tiles.end()) {
                    throw std::runtime_error("Terrain request references a missing map tile");
                }
                if (tile->hasTerrainFile && !preloadedTerrainKeys.contains(job.key)) {
                    const TerrainGrid grid = loadTerrainGrid(tile->terrainPath);
                    result.terrain =
                        TerrainCollisionGrid{job.tileX, job.tileY, map.coordinates.tileSize,
                                             grid.intervals, grid.heights};
                }
            } catch (...) {
                result.error = std::current_exception();
            }

            {
                std::lock_guard<std::mutex> lock(mutex);
                completed.push_back(std::move(result));
                terrainBusy = false;
            }
            condition.notify_all();
        }
    }

    const MapRoadConnectionIndex& roadConnections() const {
        return connectionsFuture.get();
    }

    const MapSceneryCollisionIndex& sceneryCollisions() const {
        return *sceneryFuture.get();
    }

    const MapDefinition& map;
    std::filesystem::path omsiRoot;
    World& world;
    std::unordered_set<std::uint64_t> preloadedTerrainKeys;
    std::shared_future<MapRoadConnectionIndex> connectionsFuture;
    std::shared_future<std::shared_ptr<const MapSceneryCollisionIndex>> sceneryFuture;
    std::once_flag sceneryFailureWarning;
    std::once_flag sceneryPlacementWarning;
    std::once_flag sceneryTerrainWarning;
    std::once_flag roadConnectionWarning;
    std::mutex mutex;
    std::condition_variable condition;
    std::deque<Job> pending;
    std::deque<Job> terrainPending;
    std::deque<Result> completed;
    std::unordered_set<std::uint64_t> desiredKeys;
    std::unordered_set<std::uint64_t> scheduledKeys;
    std::unordered_set<std::uint64_t> terrainScheduledKeys;
    bool collisionBusy = false;
    bool terrainBusy = false;
    bool stopping = false;
    std::thread thread;
    std::thread terrainThread;
};

MapCollisionStreamer::MapCollisionStreamer(const MapDefinition& map,
                                           const std::filesystem::path& omsiRoot, World& world,
                                           int loadRadius, int unloadRadius,
                                           std::vector<std::pair<int, int>> preloadedTerrainTiles)
    : map_(map), omsiRoot_(omsiRoot), world_(world), loadRadius_(loadRadius),
      unloadRadius_(unloadRadius) {
    if (loadRadius_ < 0 || unloadRadius_ < loadRadius_) {
        throw std::invalid_argument("Map collision unload radius must be at least the load radius");
    }
    for (const auto& [tileX, tileY] : preloadedTerrainTiles) {
        const std::uint64_t key = tileKey(tileX, tileY);
        preloadedTerrainKeys_.insert(key);
        terrainLoadedKeys_.insert(key);
    }
    worker_ = std::make_unique<WorkerState>(map, omsiRoot, world, preloadedTerrainTiles);
}

MapCollisionStreamer::~MapCollisionStreamer() = default;

void MapCollisionStreamer::setRadius(int radius) {
    if (radius < 0 || radius > 5) {
        throw std::invalid_argument("Map collision radius must be between 0 and 5");
    }
    if (loadRadius_ == radius) {
        return;
    }
    loadRadius_ = radius;
    unloadRadius_ = radius + 1;
}

void MapCollisionStreamer::update(double worldX, double worldY,
                                  const std::vector<MapTileCoordinate>& loadedGeometryTiles,
                                  const std::vector<MapTileCoordinate>& requestedCollisionTiles) {
    requestedCollisionTiles_ = requestedCollisionTiles;
    const int centerX = mapWorldTile(worldX, map_.coordinates.tileSize);
    const int centerY = mapWorldTile(worldY, map_.coordinates.tileSize);

    std::unordered_set<std::uint64_t> loadedGeometryTileKeys;
    loadedGeometryTileKeys.reserve(loadedGeometryTiles.size());
    for (const auto& [tileX, tileY] : loadedGeometryTiles) {
        loadedGeometryTileKeys.insert(tileKey(tileX, tileY));
    }
    std::unordered_set<std::uint64_t> requestedCollisionKeys;
    requestedCollisionKeys.reserve(requestedCollisionTiles.size());
    for (const auto& [tileX, tileY] : requestedCollisionTiles) {
        requestedCollisionKeys.insert(tileKey(tileX, tileY));
    }
    std::unordered_set<std::uint64_t> desiredCollisionKeys;
    desiredCollisionKeys.reserve(loadedGeometryTileKeys.size());
    std::vector<const MapTileReference*> desiredTiles;
    desiredTiles.reserve(loadedGeometryTileKeys.size());
    for (const MapTileReference& tile : map_.tiles) {
        const std::uint64_t key = tileKey(tile.x, tile.y);
        if (requestedCollisionKeys.contains(key) ||
            (loadedGeometryTileKeys.contains(key) &&
             mapTileWithinRadius(tile.x, tile.y, centerX, centerY, loadRadius_))) {
            desiredCollisionKeys.insert(key);
            desiredTiles.push_back(&tile);
        }
    }
    const auto discardRetriesOutsideWindow = [&desiredCollisionKeys](auto& retries) {
        for (auto retry = retries.begin(); retry != retries.end();) {
            if (!desiredCollisionKeys.contains(retry->first)) {
                retry = retries.erase(retry);
            } else {
                ++retry;
            }
        }
    };
    discardRetriesOutsideWindow(collisionRetries_);
    discardRetriesOutsideWindow(terrainRetries_);

    const std::uint64_t centerKey = tileKey(centerX, centerY);
    const auto tilePriority = [centerX, centerY, centerKey, &requestedCollisionKeys](int x, int y) {
        const auto dx = std::abs(static_cast<std::int64_t>(x) - centerX);
        const auto dy = std::abs(static_cast<std::int64_t>(y) - centerY);
        const auto key = tileKey(x, y);
        const int priority = key == centerKey ? 0 : (requestedCollisionKeys.contains(key) ? 1 : 2);
        return std::tuple{priority, std::max(dx, dy), dx + dy, x, y};
    };
    std::sort(desiredTiles.begin(), desiredTiles.end(),
              [&tilePriority](const auto* left, const auto* right) {
                  return tilePriority(left->x, left->y) < tilePriority(right->x, right->y);
              });
    const auto sooner = [&desiredCollisionKeys, &tilePriority](const auto& left,
                                                               const auto& right) {
        const bool leftDesired = desiredCollisionKeys.contains(left.key);
        const bool rightDesired = desiredCollisionKeys.contains(right.key);
        if (leftDesired != rightDesired) {
            return leftDesired;
        }
        return tilePriority(left.tileX, left.tileY) < tilePriority(right.tileX, right.tileY);
    };

    std::deque<WorkerState::Result> completed;
    {
        std::lock_guard<std::mutex> lock(worker_->mutex);
        worker_->desiredKeys = desiredCollisionKeys;
        for (auto job = worker_->pending.begin(); job != worker_->pending.end();) {
            if (desiredCollisionKeys.contains(job->key)) {
                ++job;
                continue;
            }
            worker_->scheduledKeys.erase(job->key);
            job = worker_->pending.erase(job);
        }
        for (auto job = worker_->terrainPending.begin(); job != worker_->terrainPending.end();) {
            if (desiredCollisionKeys.contains(job->key)) {
                ++job;
                continue;
            }
            worker_->terrainScheduledKeys.erase(job->key);
            job = worker_->terrainPending.erase(job);
        }
        std::sort(worker_->pending.begin(), worker_->pending.end(), sooner);
        std::sort(worker_->terrainPending.begin(), worker_->terrainPending.end(), sooner);
        if (!worker_->completed.empty()) {
            const auto next =
                std::min_element(worker_->completed.begin(), worker_->completed.end(), sooner);
            completed.push_back(std::move(*next));
            worker_->completed.erase(next);
            if (completed.front().terrainOnly) {
                worker_->terrainScheduledKeys.erase(completed.front().key);
            } else {
                worker_->scheduledKeys.erase(completed.front().key);
            }
        }
        bool collisionQueueFull = false;
        bool terrainQueueFull = false;
        for (const MapTileReference* tile : desiredTiles) {
            const std::uint64_t key = tileKey(tile->x, tile->y);
            const auto now = std::chrono::steady_clock::now();
            const WorkerState::Job candidate{key, tile->x, tile->y};
            const auto makeRoom = [&](auto& pending, auto& scheduled) {
                while (scheduled.size() >= kMaximumScheduledJobsPerKind) {
                    const auto leastUrgent =
                        std::max_element(pending.begin(), pending.end(), sooner);
                    if (leastUrgent == pending.end() || !sooner(candidate, *leastUrgent)) {
                        return false;
                    }
                    scheduled.erase(leastUrgent->key);
                    pending.erase(leastUrgent);
                }
                return true;
            };
            const bool publishingCollision = !completed.empty() && completed.front().key == key &&
                                             !completed.front().terrainOnly;
            const bool publishingTerrain =
                !completed.empty() && completed.front().key == key && completed.front().terrainOnly;
            if (!collisionQueueFull && !publishingCollision &&
                !completedCollisionDiagnostics_.contains(key) &&
                !hasReachedRetryLimit(collisionRetries_, key) &&
                isRetryDue(collisionRetries_, key, now) && !worker_->scheduledKeys.contains(key)) {
                if (makeRoom(worker_->pending, worker_->scheduledKeys)) {
                    if (worker_->scheduledKeys.insert(key).second) {
                        worker_->pending.insert(std::upper_bound(worker_->pending.begin(),
                                                                 worker_->pending.end(), candidate,
                                                                 sooner),
                                                candidate);
                    }
                } else {
                    collisionQueueFull = true;
                }
            }
            if (!terrainQueueFull && !publishingTerrain && tile->hasTerrainFile &&
                !preloadedTerrainKeys_.contains(key) && !terrainLoadedKeys_.contains(key) &&
                !hasReachedRetryLimit(terrainRetries_, key) &&
                isRetryDue(terrainRetries_, key, now) &&
                !worker_->terrainScheduledKeys.contains(key)) {
                if (makeRoom(worker_->terrainPending, worker_->terrainScheduledKeys)) {
                    if (worker_->terrainScheduledKeys.insert(key).second) {
                        worker_->terrainPending.insert(
                            std::upper_bound(worker_->terrainPending.begin(),
                                             worker_->terrainPending.end(), candidate, sooner),
                            candidate);
                    }
                } else {
                    terrainQueueFull = true;
                }
            }
        }
    }
    worker_->condition.notify_all();

    for (WorkerState::Result& result : completed) {
        if (!desiredCollisionKeys.contains(result.key)) {
            continue;
        }
        if (result.error != nullptr) {
#ifdef OPENBUS_COLLISION_STREAMER_PROBE_HOOKS
            if (result.terrainOnly) {
                collisionStreamerProbePoint(&map_, "before-terrain-failure", false);
            }
#endif
            std::size_t attempt = 0;
            try {
                std::rethrow_exception(result.error);
            } catch (const std::exception& error) {
                attempt = result.terrainOnly ? recordBuildFailure(terrainRetries_, result.key)
                                             : recordBuildFailure(collisionRetries_, result.key);
                std::cerr << (result.terrainOnly ? "Map terrain collision load failed at "
                                                 : "Map collision tile build failed at ")
                          << tileLabel(result.tileX, result.tileY) << " (attempt " << attempt << "/"
                          << kMaximumBuildAttempts << "): " << error.what() << '\n';
            } catch (...) {
                attempt = result.terrainOnly ? recordBuildFailure(terrainRetries_, result.key)
                                             : recordBuildFailure(collisionRetries_, result.key);
                std::cerr << (result.terrainOnly ? "Map terrain collision load failed at "
                                                 : "Map collision tile build failed at ")
                          << tileLabel(result.tileX, result.tileY) << " (attempt " << attempt << "/"
                          << kMaximumBuildAttempts << ") with an unknown error\n";
            }
            continue;
        }
        try {
            const auto loaded = loadedTiles_.find(result.key);
            const bool newPrefetchOnly =
                loaded == loadedTiles_.end() && requestedCollisionKeys.contains(result.key) &&
                !(loadedGeometryTileKeys.contains(result.key) &&
                  mapTileWithinRadius(result.tileX, result.tileY, centerX, centerY, loadRadius_));
            if (result.terrainOnly) {
                if (result.terrain.has_value() && !terrainLoadedKeys_.contains(result.key)) {
                    if (loaded == loadedTiles_.end()) {
                        world_.addMapTileCollision(result.tileX, result.tileY,
                                                   std::move(result.terrain), {});
                        loadedTiles_.emplace(result.key, std::pair{result.tileX, result.tileY});
                    } else {
                        world_.addMapTileTerrainCollision(result.tileX, result.tileY,
                                                          std::move(*result.terrain));
                    }
                    terrainLoadedKeys_.insert(result.key);
                    terrainRetries_.erase(result.key);
                }
            } else {
#ifdef OPENBUS_COLLISION_STREAMER_PROBE_HOOKS
                bool terrainRetryUnscheduled;
                {
                    std::lock_guard lock(worker_->mutex);
                    terrainRetryUnscheduled = terrainRetries_.contains(result.key) &&
                                              !worker_->terrainScheduledKeys.contains(result.key);
                }
                collisionStreamerProbePoint(&map_, "before-static-publication",
                                            terrainRetryUnscheduled);
#endif
                if (loaded != loadedTiles_.end()) {
                    world_.addMapTileStaticCollisionPrepared(result.tileX, result.tileY,
                                                             std::move(result.staticCollision),
                                                             std::move(result.poles));
                } else {
                    world_.addMapTileCollisionPrepared(result.tileX, result.tileY, std::nullopt,
                                                       std::move(result.staticCollision),
                                                       std::move(result.poles));
                    loadedTiles_.emplace(result.key, std::pair{result.tileX, result.tileY});
                }
                completedCollisionDiagnostics_.insert_or_assign(result.key,
                                                                result.staticDiagnostics);
                const auto& diagnostics = result.staticDiagnostics;
                if (diagnostics.skippedProfiles != 0 || diagnostics.skippedSplines != 0 ||
                    diagnostics.sceneryCollisionMeshesMissing != 0 ||
                    diagnostics.failedSurfaceHeightMaps != 0 ||
                    diagnostics.profilesWithCollisionInputIssues != 0 ||
                    diagnostics.malformedSplineChainOffsets != 0 ||
                    diagnostics.unsupportedTileSections != 0 ||
                    diagnostics.tileInputDiagnostics != 0 ||
                    diagnostics.profilesWithUnsupportedDirectives != 0) {
                    gameLog.Warning(
                        "Map collision publication has incomplete or unverified inputs at " +
                        tileLabel(result.tileX, result.tileY) +
                        ": skipped profiles=" + std::to_string(diagnostics.skippedProfiles) +
                        ", skipped splines=" + std::to_string(diagnostics.skippedSplines) +
                        ", missing scenery meshes=" +
                        std::to_string(diagnostics.sceneryCollisionMeshesMissing) +
                        ", failed road height maps=" +
                        std::to_string(diagnostics.failedSurfaceHeightMaps) +
                        ", profile paths with collision input issues=" +
                        std::to_string(diagnostics.profilesWithCollisionInputIssues) +
                        (diagnostics.firstProfileCollisionInputIssue.empty()
                             ? ""
                             : ", first=" + diagnostics.firstProfileCollisionInputIssue) +
                        ", malformed spline texture offsets=" +
                        std::to_string(diagnostics.malformedSplineChainOffsets) +
                        ", unsupported tile sections=" +
                        std::to_string(diagnostics.unsupportedTileSections) +
                        (diagnostics.firstUnsupportedTileSection.empty()
                             ? ""
                             : ", first=" + diagnostics.firstUnsupportedTileSection) +
                        ", tile input diagnostics=" +
                        std::to_string(diagnostics.tileInputDiagnostics) +
                        (diagnostics.firstTileInputDiagnostic.empty()
                             ? ""
                             : ", first=" + diagnostics.firstTileInputDiagnostic) +
                        ", profiles with unsupported directives=" +
                        std::to_string(diagnostics.profilesWithUnsupportedDirectives) +
                        (diagnostics.firstUnsupportedProfileDirective.empty()
                             ? ""
                             : ", first=" + diagnostics.firstUnsupportedProfileDirective));
                }
                collisionRetries_.erase(result.key);
            }
            if (newPrefetchOnly && loadedTiles_.contains(result.key)) {
                prefetchOnlyKeys_.insert(result.key);
            }
        } catch (const std::exception& error) {
            const std::size_t attempt = result.terrainOnly
                                            ? recordBuildFailure(terrainRetries_, result.key)
                                            : recordBuildFailure(collisionRetries_, result.key);
            std::cerr << "Map collision tile publication failed at "
                      << tileLabel(result.tileX, result.tileY) << " (attempt " << attempt << "/"
                      << kMaximumBuildAttempts << "): " << error.what() << '\n';
        }
    }

    const auto centerTile =
        std::find_if(map_.tiles.begin(), map_.tiles.end(), [&](const MapTileReference& tile) {
            return tile.x == centerX && tile.y == centerY;
        });
    const bool centerTileExists = centerTile != map_.tiles.end();
    const bool centerGeometryReady =
        loadedGeometryTileKeys.contains(centerKey) || requestedCollisionKeys.contains(centerKey);
    const bool centerTerrainReady =
        !centerTileExists || !centerTile->hasTerrainFile || terrainLoadedKeys_.contains(centerKey);
    const bool preserveCollisionUntilCenterReady =
        centerTileExists &&
        (!centerGeometryReady || !completedCollisionDiagnostics_.contains(centerKey) ||
         !centerTerrainReady);
    for (const MapTileReference* tile : desiredTiles) {
        const std::uint64_t key = tileKey(tile->x, tile->y);
        if ((loadedGeometryTileKeys.contains(key) &&
             mapTileWithinRadius(tile->x, tile->y, centerX, centerY, loadRadius_)) ||
            (key == centerKey && requestedCollisionKeys.contains(key))) {
            prefetchOnlyKeys_.erase(key);
        }
    }
    const auto tile =
        std::find_if(loadedTiles_.begin(), loadedTiles_.end(), [&](const auto& loadedTile) {
            const auto [tileX, tileY] = loadedTile.second;
            if (requestedCollisionKeys.contains(loadedTile.first)) {
                return false;
            }
            if (preserveCollisionUntilCenterReady) {
                return prefetchOnlyKeys_.contains(loadedTile.first);
            }
            return !loadedGeometryTileKeys.contains(loadedTile.first) ||
                   !mapTileWithinRadius(tileX, tileY, centerX, centerY, unloadRadius_);
        });
    if (tile != loadedTiles_.end()) {
        const auto [tileX, tileY] = tile->second;
        world_.removeMapTileCollision(tileX, tileY);
        completedCollisionDiagnostics_.erase(tile->first);
        prefetchOnlyKeys_.erase(tile->first);
        if (!preloadedTerrainKeys_.contains(tile->first)) {
            terrainLoadedKeys_.erase(tile->first);
        }
        collisionRetries_.erase(tile->first);
        terrainRetries_.erase(tile->first);
        loadedTiles_.erase(tile);
    }
}

void MapCollisionStreamer::waitForPendingBuilds() {
    std::unique_lock<std::mutex> lock(worker_->mutex);
    worker_->condition.wait(lock, [this] {
        return worker_->pending.empty() && worker_->terrainPending.empty() &&
               !worker_->collisionBusy && !worker_->terrainBusy;
    });
}

void MapCollisionStreamer::waitForTileCollision(
    double worldX, double worldY, const std::vector<MapTileCoordinate>& loadedGeometryTiles) {
    openbus::rendering::TraceScope waitTrace("map_collision",
                                             "MapCollisionStreamer.waitForTileCollision");
    const int centerX = mapWorldTile(worldX, map_.coordinates.tileSize);
    const int centerY = mapWorldTile(worldY, map_.coordinates.tileSize);
    const std::uint64_t key = tileKey(centerX, centerY);
    const auto geometryTile = std::find(loadedGeometryTiles.begin(), loadedGeometryTiles.end(),
                                        MapTileCoordinate{centerX, centerY});
    if (geometryTile == loadedGeometryTiles.end()) {
        throw std::runtime_error("Spawn map geometry is not resident for tile (" +
                                 std::to_string(centerX) + "," + std::to_string(centerY) + ")");
    }
    const auto mapTile = std::find_if(map_.tiles.begin(), map_.tiles.end(), [&](const auto& tile) {
        return tile.x == centerX && tile.y == centerY;
    });
    if (mapTile == map_.tiles.end()) {
        throw std::runtime_error("Spawn position references missing map tile (" +
                                 std::to_string(centerX) + "," + std::to_string(centerY) + ")");
    }

    const std::vector<MapTileCoordinate> retainedRequests = requestedCollisionTiles_;
    update(worldX, worldY, loadedGeometryTiles, retainedRequests);
    while (true) {
        if (hasReachedRetryLimit(collisionRetries_, key)) {
            throw std::runtime_error("Spawn collision could not be built for tile (" +
                                     std::to_string(centerX) + "," + std::to_string(centerY) + ")");
        }
        if (mapTile->hasTerrainFile && hasReachedRetryLimit(terrainRetries_, key)) {
            throw std::runtime_error("Spawn terrain collision could not be loaded for tile (" +
                                     std::to_string(centerX) + "," + std::to_string(centerY) + ")");
        }
        if (completedCollisionDiagnostics_.contains(key) &&
            (!mapTile->hasTerrainFile || terrainLoadedKeys_.contains(key))) {
            return;
        }

        {
            std::unique_lock<std::mutex> lock(worker_->mutex);
            openbus::rendering::TraceScope blockedTrace("map_collision",
                                                        "MapCollisionStreamer.waitForWorkerResult");
            const auto hasResult = [this] {
                return worker_->stopping || !worker_->completed.empty();
            };
            std::optional<std::chrono::steady_clock::time_point> retryAt;
            bool needsScheduling = false;
            const auto now = std::chrono::steady_clock::now();
            const auto consider = [&](bool ready, const auto& scheduled, const auto& retries) {
                if (ready || scheduled.contains(key)) {
                    return;
                }
                const auto retry = retries.find(key);
                if (retry == retries.end() || retry->second.retryAt <= now) {
                    needsScheduling = true;
                } else if (!retryAt || retry->second.retryAt < *retryAt) {
                    retryAt = retry->second.retryAt;
                }
            };
            consider(completedCollisionDiagnostics_.contains(key), worker_->scheduledKeys,
                     collisionRetries_);
            if (mapTile->hasTerrainFile) {
                consider(terrainLoadedKeys_.contains(key), worker_->terrainScheduledKeys,
                         terrainRetries_);
            }
            if (needsScheduling) {
                lock.unlock();
                update(worldX, worldY, loadedGeometryTiles, retainedRequests);
                continue;
            }
            if (retryAt) {
                worker_->condition.wait_until(lock, *retryAt, hasResult);
            } else {
                worker_->condition.wait(lock, hasResult);
            }
            if (worker_->stopping) {
                throw std::runtime_error(
                    "Map collision streaming stopped before spawn tile was ready");
            }
        }
        update(worldX, worldY, loadedGeometryTiles, retainedRequests);
    }
}

MapCollisionTilePublication MapCollisionStreamer::tilePublication(
    int tileX, int tileY, const std::vector<MapTileCoordinate>& loadedGeometryTiles) const {
    MapCollisionTilePublication publication;
    publication.geometryResident =
        std::find(loadedGeometryTiles.begin(), loadedGeometryTiles.end(),
                  MapTileCoordinate{tileX, tileY}) != loadedGeometryTiles.end();
    const auto tile =
        std::find_if(map_.tiles.begin(), map_.tiles.end(), [&](const auto& reference) {
            return reference.x == tileX && reference.y == tileY;
        });
    if (tile == map_.tiles.end()) {
        return publication;
    }

    publication.mapTileExists = true;
    const std::uint64_t key = tileKey(tileX, tileY);
    const auto state = [key](const auto& published, const auto& retries) {
        if (published.contains(key)) {
            return MapCollisionPublicationState::Published;
        }
        return hasReachedRetryLimit(retries, key) ? MapCollisionPublicationState::Failed
                                                  : MapCollisionPublicationState::Pending;
    };
    publication.sourceTileStatic = state(completedCollisionDiagnostics_, collisionRetries_);
    const auto diagnostics = completedCollisionDiagnostics_.find(key);
    if (diagnostics != completedCollisionDiagnostics_.end()) {
        publication.staticBuildDiagnostics = diagnostics->second;
    }
    if (terrainLoadedKeys_.contains(key) || tile->hasTerrainFile) {
        publication.terrain = state(terrainLoadedKeys_, terrainRetries_);
    }
    return publication;
}

std::size_t MapCollisionStreamer::loadedTileCount() const {
    std::size_t count = preloadedTerrainKeys_.size();
    for (const auto& [key, coordinates] : loadedTiles_) {
        static_cast<void>(coordinates);
        if (!preloadedTerrainKeys_.contains(key)) {
            ++count;
        }
    }
    return count;
}

} // namespace openbus::map
