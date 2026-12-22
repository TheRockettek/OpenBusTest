#include "map/MapCollisionStreamer.h"

#include "core/PerfTrace.h"
#include "physics/World.h"
#include "map/MapCollisionBuilder.h"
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
#include <unordered_set>
#include <utility>

namespace openbus::map {
namespace {

constexpr std::size_t kMaximumBuildAttempts = 3;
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
                openbus::rendering::TraceScope buildTileTrace(
                    "map_collision", "MapCollisionStreamer.buildCollisionTile");
                const auto tile =
                    std::find_if(map.tiles.begin(), map.tiles.end(), [&](const auto& ref) {
                        return ref.x == job.tileX && ref.y == job.tileY;
                    });
                if (tile == map.tiles.end()) {
                    throw std::runtime_error("Collision request references a missing map tile");
                }
                MapRoadCollisionResult roadCollision = buildMapRoadCollisionTile(
                    map, omsiRoot, job.tileX, job.tileY, &roadConnections(), &sceneryCollisions());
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
                                  const std::vector<MapTileCoordinate>& loadedGeometryTiles) {
    const int centerX = mapWorldTile(worldX, map_.coordinates.tileSize);
    const int centerY = mapWorldTile(worldY, map_.coordinates.tileSize);

    std::unordered_set<std::uint64_t> loadedGeometryTileKeys;
    loadedGeometryTileKeys.reserve(loadedGeometryTiles.size());
    for (const auto& [tileX, tileY] : loadedGeometryTiles) {
        loadedGeometryTileKeys.insert(tileKey(tileX, tileY));
    }
    std::unordered_set<std::uint64_t> desiredCollisionKeys;
    desiredCollisionKeys.reserve(loadedGeometryTileKeys.size());
    std::vector<const MapTileReference*> desiredTiles;
    desiredTiles.reserve(loadedGeometryTileKeys.size());
    for (const MapTileReference& tile : map_.tiles) {
        const std::uint64_t key = tileKey(tile.x, tile.y);
        if (loadedGeometryTileKeys.contains(key) &&
            mapTileWithinRadius(tile.x, tile.y, centerX, centerY, loadRadius_)) {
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

    std::sort(desiredTiles.begin(), desiredTiles.end(),
              [centerX, centerY](const auto* left, const auto* right) {
                  const int leftX = std::abs(left->x - centerX);
                  const int leftY = std::abs(left->y - centerY);
                  const int rightX = std::abs(right->x - centerX);
                  const int rightY = std::abs(right->y - centerY);
                  const int leftChebyshev = std::max(leftX, leftY);
                  const int rightChebyshev = std::max(rightX, rightY);
                  if (leftChebyshev != rightChebyshev) {
                      return leftChebyshev < rightChebyshev;
                  }
                  const int leftManhattan = leftX + leftY;
                  const int rightManhattan = rightX + rightY;
                  if (leftManhattan != rightManhattan) {
                      return leftManhattan < rightManhattan;
                  }
                  return std::pair{left->x, left->y} < std::pair{right->x, right->y};
              });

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
        if (!worker_->completed.empty()) {
            completed.push_back(std::move(worker_->completed.front()));
            worker_->completed.pop_front();
            if (completed.front().terrainOnly) {
                worker_->terrainScheduledKeys.erase(completed.front().key);
            } else {
                worker_->scheduledKeys.erase(completed.front().key);
            }
        }
    }

    for (WorkerState::Result& result : completed) {
        if (!desiredCollisionKeys.contains(result.key) ||
            !loadedGeometryTileKeys.contains(result.key)) {
            continue;
        }
        if (result.error != nullptr) {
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
                completedCollisionKeys_.insert(result.key);
                collisionRetries_.erase(result.key);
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

    for (const MapTileReference* tile : desiredTiles) {
        const std::uint64_t key = tileKey(tile->x, tile->y);
        std::lock_guard<std::mutex> lock(worker_->mutex);
        const auto now = std::chrono::steady_clock::now();
        if (!completedCollisionKeys_.contains(key) &&
            !hasReachedRetryLimit(collisionRetries_, key) &&
            isRetryDue(collisionRetries_, key, now) && worker_->scheduledKeys.insert(key).second) {
            worker_->pending.push_back({key, tile->x, tile->y});
        }
        if (tile->hasTerrainFile && !preloadedTerrainKeys_.contains(key) &&
            !terrainLoadedKeys_.contains(key) && !hasReachedRetryLimit(terrainRetries_, key) &&
            isRetryDue(terrainRetries_, key, now) &&
            worker_->terrainScheduledKeys.insert(key).second) {
            worker_->terrainPending.push_back({key, tile->x, tile->y});
        }
    }
    worker_->condition.notify_all();

    const std::uint64_t centerKey = tileKey(centerX, centerY);
    const auto centerTile =
        std::find_if(map_.tiles.begin(), map_.tiles.end(), [&](const MapTileReference& tile) {
            return tile.x == centerX && tile.y == centerY;
        });
    const bool centerTileExists = centerTile != map_.tiles.end();
    const bool centerGeometryReady = loadedGeometryTileKeys.contains(centerKey);
    const bool centerTerrainReady =
        !centerTileExists || !centerTile->hasTerrainFile || terrainLoadedKeys_.contains(centerKey);
    const bool preserveCollisionUntilCenterReady =
        centerTileExists && (!centerGeometryReady || !completedCollisionKeys_.contains(centerKey) ||
                             !centerTerrainReady);
    if (!preserveCollisionUntilCenterReady) {
        const auto tile =
            std::find_if(loadedTiles_.begin(), loadedTiles_.end(), [&](const auto& loadedTile) {
                const auto [tileX, tileY] = loadedTile.second;
                return !loadedGeometryTileKeys.contains(loadedTile.first) ||
                       !mapTileWithinRadius(tileX, tileY, centerX, centerY, unloadRadius_);
            });
        if (tile != loadedTiles_.end()) {
            const auto [tileX, tileY] = tile->second;
            world_.removeMapTileCollision(tileX, tileY);
            completedCollisionKeys_.erase(tile->first);
            if (!preloadedTerrainKeys_.contains(tile->first)) {
                terrainLoadedKeys_.erase(tile->first);
            }
            collisionRetries_.erase(tile->first);
            terrainRetries_.erase(tile->first);
            loadedTiles_.erase(tile);
        }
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

    update(worldX, worldY, loadedGeometryTiles);
    while (true) {
        if (hasReachedRetryLimit(collisionRetries_, key)) {
            throw std::runtime_error("Spawn collision could not be built for tile (" +
                                     std::to_string(centerX) + "," + std::to_string(centerY) + ")");
        }
        if (mapTile->hasTerrainFile && hasReachedRetryLimit(terrainRetries_, key)) {
            throw std::runtime_error("Spawn terrain collision could not be loaded for tile (" +
                                     std::to_string(centerX) + "," + std::to_string(centerY) + ")");
        }
        if (completedCollisionKeys_.contains(key) &&
            (!mapTile->hasTerrainFile || terrainLoadedKeys_.contains(key))) {
            return;
        }

        {
            std::unique_lock<std::mutex> lock(worker_->mutex);
            openbus::rendering::TraceScope blockedTrace("map_collision",
                                                        "MapCollisionStreamer.waitForWorkerResult");
            const auto hasResult = [this, key] {
                return worker_->stopping ||
                       std::any_of(
                           worker_->completed.begin(), worker_->completed.end(),
                           [key](const WorkerState::Result& result) { return result.key == key; });
            };
            std::optional<std::chrono::steady_clock::time_point> retryAt;
            const auto collisionRetry = collisionRetries_.find(key);
            if (collisionRetry != collisionRetries_.end() &&
                collisionRetry->second.attempts < kMaximumBuildAttempts) {
                retryAt = collisionRetry->second.retryAt;
            }
            const auto terrainRetry = terrainRetries_.find(key);
            if (mapTile->hasTerrainFile && terrainRetry != terrainRetries_.end() &&
                terrainRetry->second.attempts < kMaximumBuildAttempts &&
                (!retryAt || terrainRetry->second.retryAt < *retryAt)) {
                retryAt = terrainRetry->second.retryAt;
            }
            if (retryAt && *retryAt > std::chrono::steady_clock::now()) {
                worker_->condition.wait_until(lock, *retryAt, hasResult);
            } else {
                worker_->condition.wait(lock, hasResult);
            }
            if (worker_->stopping) {
                throw std::runtime_error(
                    "Map collision streaming stopped before spawn tile was ready");
            }
        }
        update(worldX, worldY, loadedGeometryTiles);
    }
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
