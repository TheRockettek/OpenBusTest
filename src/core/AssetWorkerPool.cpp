#include "core/AssetWorkerPool.h"

#include <algorithm>
#include <stdexcept>

namespace openbus {

std::shared_ptr<AssetWorkerPool> AssetWorkerPool::acquireShared() {
    static std::mutex sharedPoolMutex;
    static std::weak_ptr<AssetWorkerPool> sharedPool;
    std::lock_guard<std::mutex> lock(sharedPoolMutex);
    std::shared_ptr<AssetWorkerPool> pool = sharedPool.lock();
    if (!pool) {
        pool = std::shared_ptr<AssetWorkerPool>(new AssetWorkerPool());
        sharedPool = pool;
    }
    return pool;
}

AssetWorkerPool::AssetWorkerPool() {
    const std::size_t workerCount = assetWorkerCountFromEnvironment();
    workers_.reserve(workerCount);
    try {
        for (std::size_t index = 0; index < workerCount; ++index) {
            workers_.emplace_back([this] { workerLoop(); });
        }
    } catch (...) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        condition_.notify_all();
        for (std::thread& worker : workers_) {
            if (worker.joinable()) {
                worker.join();
            }
        }
        throw;
    }
}

AssetWorkerPool::~AssetWorkerPool() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    condition_.notify_all();
    for (std::thread& worker : workers_) {
        if (worker.joinable()) {
            worker.join();
        }
    }
}

std::size_t AssetWorkerPool::workerCount() const noexcept {
    return workers_.size();
}

AssetWorkerPool::Stats AssetWorkerPool::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {assetRequestQueue_.size() + sceneryPreparationQueue_.size(), activeWorkers_,
            workers_.size(), peakQueuedTasks_, peakActiveWorkers_};
}

void AssetWorkerPool::enqueue(std::function<void()> task, WorkClass workClass) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_) {
            throw std::runtime_error("shared asset worker pool is stopping");
        }
        switch (workClass) {
        case WorkClass::AssetRequest:
            assetRequestQueue_.push(std::move(task));
            break;
        case WorkClass::SceneryPreparation:
            sceneryPreparationQueue_.push(std::move(task));
            break;
        }
        const std::size_t queuedTasks = assetRequestQueue_.size() + sceneryPreparationQueue_.size();
        peakQueuedTasks_ = (std::max)(peakQueuedTasks_, queuedTasks);
    }
    condition_.notify_one();
}

void AssetWorkerPool::workerLoop() {
    while (true) {
        std::function<void()> task;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            condition_.wait(lock, [this] {
                return stopping_ || !assetRequestQueue_.empty() ||
                       !sceneryPreparationQueue_.empty();
            });
            if (stopping_ && assetRequestQueue_.empty() && sceneryPreparationQueue_.empty()) {
                return;
            }
            if (!assetRequestQueue_.empty() && !sceneryPreparationQueue_.empty()) {
                if (nextWorkClass_ == WorkClass::AssetRequest) {
                    task = std::move(assetRequestQueue_.front());
                    assetRequestQueue_.pop();
                    nextWorkClass_ = WorkClass::SceneryPreparation;
                } else {
                    task = std::move(sceneryPreparationQueue_.front());
                    sceneryPreparationQueue_.pop();
                    nextWorkClass_ = WorkClass::AssetRequest;
                }
            } else if (!assetRequestQueue_.empty()) {
                task = std::move(assetRequestQueue_.front());
                assetRequestQueue_.pop();
                nextWorkClass_ = WorkClass::SceneryPreparation;
            } else {
                task = std::move(sceneryPreparationQueue_.front());
                sceneryPreparationQueue_.pop();
                nextWorkClass_ = WorkClass::AssetRequest;
            }
            ++activeWorkers_;
            peakActiveWorkers_ = (std::max)(peakActiveWorkers_, activeWorkers_);
        }
        task();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            --activeWorkers_;
        }
    }
}

} // namespace openbus
