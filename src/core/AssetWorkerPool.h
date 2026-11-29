#pragma once

#include "core/AssetWorkerCount.h"

#include <condition_variable>
#include <cstddef>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace openbus {

class AssetWorkerPool final {
  public:
    enum class WorkClass { AssetRequest, SceneryPreparation };

    struct Stats {
        std::size_t queuedTasks = 0;
        std::size_t activeWorkers = 0;
        std::size_t workerCount = 0;
        std::size_t peakQueuedTasks = 0;
        std::size_t peakActiveWorkers = 0;
    };

    static std::shared_ptr<AssetWorkerPool> acquireShared();
    ~AssetWorkerPool();

    AssetWorkerPool(const AssetWorkerPool&) = delete;
    AssetWorkerPool& operator=(const AssetWorkerPool&) = delete;

    template <typename Function>
    auto submit(Function&& function, WorkClass workClass)
        -> std::future<std::invoke_result_t<Function>> {
        using Result = std::invoke_result_t<Function>;
        auto task =
            std::make_shared<std::packaged_task<Result()>>(std::forward<Function>(function));
        std::future<Result> result = task->get_future();
        enqueue([task] { (*task)(); }, workClass);
        return result;
    }

    [[nodiscard]] std::size_t workerCount() const noexcept;
    [[nodiscard]] Stats stats() const;

  private:
    AssetWorkerPool();
    void enqueue(std::function<void()> task, WorkClass workClass);
    void workerLoop();

    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::queue<std::function<void()>> assetRequestQueue_;
    std::queue<std::function<void()>> sceneryPreparationQueue_;
    std::size_t activeWorkers_ = 0;
    std::size_t peakQueuedTasks_ = 0;
    std::size_t peakActiveWorkers_ = 0;
    WorkClass nextWorkClass_ = WorkClass::AssetRequest;
    bool stopping_ = false;
    std::vector<std::thread> workers_;
};

} // namespace openbus
