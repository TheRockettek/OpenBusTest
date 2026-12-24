#include "render/AssetRequestManager.h"
#include "core/AssetWorkerCount.h"
#include "core/AssetWorkerPool.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <future>
#include <iostream>
#include <mutex>
#include <system_error>
#include <thread>
#include <vector>

namespace {

bool writeTinyTga(const std::filesystem::path& path) {
    std::array<std::uint8_t, 22> data = {};
    data[2] = 2;
    data[12] = 1;
    data[14] = 1;
    data[16] = 32;
    data[17] = 8;
    data[18] = 20;
    data[19] = 40;
    data[20] = 60;
    data[21] = 255;
    std::ofstream output(path, std::ios::binary);
    output.write(reinterpret_cast<const char*>(data.data()),
                 static_cast<std::streamsize>(data.size()));
    return output.good();
}

bool writeTinyObj(const std::filesystem::path& path, int x) {
    std::ofstream output(path, std::ios::binary);
    output << "v " << x << " 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\n";
    return output.good();
}

bool testObjRequestIdentity(openbus::rendering::AssetRequestManager& assets,
                            const std::filesystem::path& directory) {
    using openbus::rendering::ObjLoader;
    const auto source = directory / "part.obj";
    const auto bundle = directory / "parts.obx";
    if (!writeTinyObj(source, 1) || !ObjLoader::writeBundle(bundle, directory, {source})) {
        std::cerr << "could not create model request identity fixture\n";
        return false;
    }
    const auto firstRequest = assets.requestObj(bundle, "part.obj");
    const auto repeatedRequest = assets.requestObj(bundle, "part.obj");
    const auto actual = firstRequest.get();
    const auto repeated = repeatedRequest.get();
    const auto wrongCase = assets.requestObj(bundle, "PART.OBJ").get();
    if (!actual || actual != repeated || wrongCase) {
        std::cerr << "model request cache confused case-sensitive bundle entries\n";
        return false;
    }
    const auto otherBundle = directory / "other-parts.obx";
    if (!ObjLoader::writeBundle(otherBundle, directory, {source})) {
        std::cerr << "could not create reverse-order bundle fixture\n";
        return false;
    }
    const auto missingFirst = assets.requestObj(otherBundle, "PART.OBJ").get();
    const auto foundSecond = assets.requestObj(otherBundle, "part.obj").get();
    if (missingFirst || !foundSecond) {
        std::cerr << "missing bundle entry poisoned a differently cased valid request\n";
        return false;
    }
#ifndef _WIN32
    const auto lowerPath = directory / "case.obj";
    const auto upperPath = directory / "CASE.obj";
    if (!writeTinyObj(lowerPath, 2) || !writeTinyObj(upperPath, 3)) {
        std::cerr << "could not create case-sensitive model fixture\n";
        return false;
    }
    if (!std::filesystem::equivalent(lowerPath, upperPath)) {
        const auto lower = assets.requestObj(lowerPath).get();
        const auto upper = assets.requestObj(upperPath).get();
        if (!lower || !upper || lower->positions.empty() || upper->positions.empty() ||
            lower->positions[0].x != 2 || upper->positions[0].x != 3) {
            std::cerr << "model request cache confused distinct case-sensitive paths\n";
            return false;
        }
    } else {
        std::cerr << "Skipping model path case test on a case-insensitive filesystem\n";
    }

    const auto nestedDirectory = directory / "nested";
    std::filesystem::create_directories(nestedDirectory / "child");
    const auto directPath = directory / "linked.obj";
    const auto nestedPath = nestedDirectory / "linked.obj";
    if (!writeTinyObj(directPath, 6) || !writeTinyObj(nestedPath, 7)) {
        std::cerr << "could not create linked model fixture\n";
        return false;
    }
    const auto link = directory / "link";
    std::error_code linkError;
    std::filesystem::create_directory_symlink(std::filesystem::path("nested") / "child", link,
                                              linkError);
    if (linkError) {
        if (linkError != std::errc::operation_not_supported &&
            linkError != std::errc::function_not_supported &&
            linkError != std::errc::operation_not_permitted &&
            linkError != std::errc::permission_denied) {
            std::cerr << "could not create symbolic-link fixture: " << linkError.message() << '\n';
            return false;
        }
        std::cerr << "Skipping symbolic-link model tests: " << linkError.message() << '\n';
    } else {
        const auto linked = assets.requestObj(link / ".." / "linked.obj").get();
        const auto direct = assets.requestObj(directPath).get();
        if (!linked || !direct || linked->positions.empty() || direct->positions.empty() ||
            linked->positions[0].x != 7 || direct->positions[0].x != 6) {
            std::cerr << "model request cache normalized through a symbolic link\n";
            return false;
        }
        const auto directSource = directory / "direct-source";
        const auto nestedSource = nestedDirectory / "nested-source";
        std::filesystem::create_directories(directSource);
        std::filesystem::create_directories(nestedSource);
        if (!writeTinyObj(directSource / "entry.obj", 8) ||
            !writeTinyObj(nestedSource / "entry.obj", 9) ||
            !ObjLoader::writeBundle(directory / "linked.obx", directSource,
                                    {directSource / "entry.obj"}) ||
            !ObjLoader::writeBundle(nestedDirectory / "linked.obx", nestedSource,
                                    {nestedSource / "entry.obj"})) {
            std::cerr << "could not create linked bundle fixtures\n";
            return false;
        }
        const auto linkedBundle = assets.requestObj(link / ".." / "linked.obx", "entry.obj").get();
        const auto directBundle = assets.requestObj(directory / "linked.obx", "entry.obj").get();
        if (!linkedBundle || !directBundle || linkedBundle->positions.empty() ||
            directBundle->positions.empty() || linkedBundle->positions[0].x != 9 ||
            directBundle->positions[0].x != 8) {
            std::cerr << "bundle cache normalized through a symbolic link\n";
            return false;
        }
    }

    const auto firstSource = directory / "b|c";
    const auto secondSource = directory / "c";
    const auto firstBundle = directory / "a";
    const auto secondBundle = directory / "a|b";
    errno = 0;
    if (!writeTinyObj(firstSource, 4)) {
        if (errno == EINVAL) {
            std::cerr << "Skipping delimiter model test on a filesystem that rejects '|'\n";
            return true;
        }
        std::cerr << "could not create delimiter model source: "
                  << std::error_code(errno, std::generic_category()).message() << '\n';
        return false;
    }
    if (!writeTinyObj(secondSource, 5) ||
        !ObjLoader::writeBundle(firstBundle, directory, {firstSource}) ||
        !ObjLoader::writeBundle(secondBundle, directory, {secondSource})) {
        std::cerr << "could not create delimiter model fixture\n";
        return false;
    }
    const auto first = assets.requestObj(firstBundle, "b|c").get();
    const auto second = assets.requestObj(secondBundle, "c").get();
    if (!first || !second || first->positions.empty() || second->positions.empty() ||
        first->positions[0].x != 4 || second->positions[0].x != 5) {
        std::cerr << "model request cache confused path and bundle entry boundaries\n";
        return false;
    }
#endif
    return true;
}

bool waitForCompletion(const std::shared_ptr<openbus::rendering::AssetRequestManager::
                                                TextureCacheEntry>& entry) {
    using namespace std::chrono_literals;
    return entry->request->task.valid() &&
           entry->request->task.wait_for(5s) == std::future_status::ready;
}

} // namespace

int main() {
    using namespace std::chrono_literals;
    const std::filesystem::path directory =
        openbus::probe::makeProbeDirectory("openbus_asset_request_probe");
    const std::filesystem::path imagePath = directory / "recovery.tga";
    if (!writeTinyTga(imagePath)) {
        std::cerr << "could not create async texture fixture\n";
        openbus::probe::removeProbeDirectory(directory);
        return 1;
    }

    bool passed = true;
    {
        openbus::rendering::AssetRequestManager assets;
        if (!testObjRequestIdentity(assets, directory)) {
            passed = false;
        }
        const std::size_t hardwareWorkers =
            std::max<std::size_t>(1, std::thread::hardware_concurrency());
        const std::size_t expectedWorkerCount = std::min<std::size_t>(24, hardwareWorkers);
        if (openbus::assetWorkerCountFromEnvironment() != expectedWorkerCount) {
            std::cerr << "shared asset worker setting did not resolve to the expected capacity\n";
            passed = false;
        }
        const std::size_t workerCount = assets.queueStats().workerCount;
        if (workerCount != expectedWorkerCount) {
            std::cerr << "model worker setting did not size the shared asset pool: expected "
                      << expectedWorkerCount << ", got " << workerCount << '\n';
            passed = false;
        }
        std::promise<void> taskEntered;
        std::promise<void> releaseTask;
        const std::shared_future<void> taskRelease = releaseTask.get_future().share();
        std::future<int> task = assets.submit([&] {
            taskEntered.set_value();
            taskRelease.wait();
            return 42;
        });
        if (taskEntered.get_future().wait_for(5s) != std::future_status::ready) {
            std::cerr << "asset worker task did not start asynchronously\n";
            passed = false;
        } else if (task.wait_for(0s) != std::future_status::timeout) {
            std::cerr << "asset worker task completed before its release signal\n";
            passed = false;
        }
        releaseTask.set_value();
        if (task.wait_for(5s) != std::future_status::ready || task.get() != 42) {
            std::cerr << "asset worker task did not publish its result\n";
            passed = false;
        }

        std::atomic<std::size_t> enteredWorkers = 0;
        std::promise<void> releaseWorkers;
        const std::shared_future<void> workersRelease = releaseWorkers.get_future().share();
        std::vector<std::future<void>> blockedTasks;
        blockedTasks.reserve(workerCount);
        for (std::size_t index = 0; index < workerCount; ++index) {
            blockedTasks.push_back(assets.submit([&] {
                enteredWorkers.fetch_add(1, std::memory_order_release);
                workersRelease.wait();
            }));
        }
        const auto workersStartedBy = std::chrono::steady_clock::now() + 5s;
        while (enteredWorkers.load(std::memory_order_acquire) < workerCount &&
               std::chrono::steady_clock::now() < workersStartedBy) {
            std::this_thread::sleep_for(1ms);
        }
        std::future<int> queuedTask = assets.submit([] { return 7; });
        const auto saturatedStats = assets.queueStats();
        if (enteredWorkers.load(std::memory_order_acquire) != workerCount ||
            saturatedStats.activeWorkers != workerCount || saturatedStats.queuedTasks == 0 ||
            saturatedStats.peakActiveWorkers < workerCount || saturatedStats.peakQueuedTasks == 0) {
            std::cerr << "asset worker queue statistics did not report saturation\n";
            passed = false;
        }
        releaseWorkers.set_value();
        for (std::future<void>& blockedTask : blockedTasks) {
            if (blockedTask.wait_for(5s) != std::future_status::ready) {
                std::cerr << "blocked asset worker task did not complete after release\n";
                passed = false;
            }
        }
        if (queuedTask.wait_for(5s) != std::future_status::ready || queuedTask.get() != 7) {
            std::cerr << "queued asset worker task did not complete after release\n";
            passed = false;
        }

        auto sharedPool = openbus::AssetWorkerPool::acquireShared();
        std::atomic<std::size_t> overlappingWorkers = 0;
        std::atomic<std::size_t> peakOverlappingWorkers = 0;
        std::atomic<std::size_t> startedOverlappingTasks = 0;
        std::promise<void> releaseOverlappingTasks;
        const std::shared_future<void> overlappingRelease =
            releaseOverlappingTasks.get_future().share();
        const auto blockOverlappingTask = [&] {
            const std::size_t active =
                overlappingWorkers.fetch_add(1, std::memory_order_acq_rel) + 1;
            std::size_t peak = peakOverlappingWorkers.load(std::memory_order_relaxed);
            while (peak < active &&
                   !peakOverlappingWorkers.compare_exchange_weak(
                       peak, active, std::memory_order_relaxed)) {
            }
            startedOverlappingTasks.fetch_add(1, std::memory_order_release);
            overlappingRelease.wait();
            overlappingWorkers.fetch_sub(1, std::memory_order_acq_rel);
        };
        std::vector<std::future<void>> overlappingTasks;
        overlappingTasks.reserve(workerCount * 2);
        for (std::size_t index = 0; index < workerCount; ++index) {
            overlappingTasks.push_back(assets.submit(blockOverlappingTask));
        }
        for (std::size_t index = 0; index < workerCount; ++index) {
            overlappingTasks.push_back(sharedPool->submit(
                blockOverlappingTask, openbus::AssetWorkerPool::WorkClass::SceneryPreparation));
        }
        const auto sharedPoolStartedBy = std::chrono::steady_clock::now() + 5s;
        while (startedOverlappingTasks.load(std::memory_order_acquire) < workerCount &&
               std::chrono::steady_clock::now() < sharedPoolStartedBy) {
            std::this_thread::sleep_for(1ms);
        }
        std::this_thread::sleep_for(200ms);
        const std::size_t observedPeakOverlappingWorkers =
            peakOverlappingWorkers.load(std::memory_order_acquire);
        releaseOverlappingTasks.set_value();
        for (std::future<void>& overlappingTask : overlappingTasks) {
            if (overlappingTask.wait_for(5s) != std::future_status::ready) {
                std::cerr << "shared asset/scenery worker task did not finish\n";
                passed = false;
            }
        }
        if (observedPeakOverlappingWorkers > workerCount ||
            startedOverlappingTasks.load(std::memory_order_acquire) != workerCount * 2) {
            std::cerr << "asset requests and scenery preparation exceeded the shared worker cap\n";
            passed = false;
        }

        std::promise<void> resolverEntered;
        std::promise<void> releaseResolver;
        const std::shared_future<void> release = releaseResolver.get_future().share();
        auto delayed = assets.requestTexture(
            directory, {}, "delayed.tga",
            [&](const auto&, const auto&, const auto&) {
                resolverEntered.set_value();
                release.wait();
                return imagePath;
            });
        assets.startTextureRequest(delayed);
        if (resolverEntered.get_future().wait_for(5s) != std::future_status::ready) {
            std::cerr << "texture worker did not enter the delayed resolver\n";
            passed = false;
        } else {
            std::lock_guard<std::mutex> lock(delayed->request->mutex);
            if (!delayed->request->started || delayed->request->complete) {
                std::cerr << "delayed texture request did not remain pending\n";
                passed = false;
            }
        }
        releaseResolver.set_value();
        if (!waitForCompletion(delayed)) {
            std::cerr << "delayed texture request did not complete\n";
            passed = false;
        } else {
            std::lock_guard<std::mutex> lock(delayed->request->mutex);
            if (!delayed->request->complete || delayed->request->resolvedPath != imagePath ||
                delayed->request->image == nullptr) {
                std::cerr << "delayed texture request did not publish its decoded image\n";
                passed = false;
            }
        }

        auto failed = assets.requestTexture(
            directory, {}, "missing.tga",
            [&](const auto&, const auto&, const auto&) { return directory / "missing.tga"; });
        assets.startTextureRequest(failed);
        if (!waitForCompletion(failed)) {
            std::cerr << "failed texture request did not reach a terminal state\n";
            passed = false;
        } else {
            std::lock_guard<std::mutex> lock(failed->request->mutex);
            if (!failed->request->complete || !failed->request->resolvedPath.empty() ||
                failed->request->image != nullptr) {
                std::cerr << "failed texture request published invalid decoded state\n";
                passed = false;
            }
        }

        auto recovered = assets.requestTexture(
            directory, {}, "recovery.tga",
            [&](const auto&, const auto&, const auto&) { return imagePath; });
        assets.startTextureRequest(recovered);
        if (!waitForCompletion(recovered)) {
            std::cerr << "valid texture request after a failure did not complete\n";
            passed = false;
        } else {
            std::lock_guard<std::mutex> lock(recovered->request->mutex);
            if (!recovered->request->complete ||
                recovered->request->resolvedPath != imagePath ||
                recovered->request->image == nullptr) {
                std::cerr << "valid texture request after a failure did not recover\n";
                passed = false;
            }
        }

        {
            std::lock_guard<std::mutex> lock(recovered->request->mutex);
            recovered->request->image.reset();
            recovered->request->compressedDds =
                std::make_shared<openbus::rendering::CompressedDds>();
        }
        assets.requestDxt5Fallback(recovered->request);
        std::shared_future<void> fallbackTask;
        {
            std::lock_guard<std::mutex> lock(recovered->request->mutex);
            fallbackTask = recovered->request->fallbackTask;
        }
        if (!fallbackTask.valid() || fallbackTask.wait_for(5s) != std::future_status::ready) {
            std::cerr << "DXT5 fallback decode did not complete asynchronously\n";
            passed = false;
        } else {
            std::lock_guard<std::mutex> lock(recovered->request->mutex);
            if (!recovered->request->fallbackDecodeStarted ||
                !recovered->request->fallbackDecodeComplete || !recovered->request->image ||
                recovered->request->image->width != 1 ||
                recovered->request->image->height != 1) {
                std::cerr << "DXT5 fallback decode did not publish its image\n";
                passed = false;
            }
        }
    }
    openbus::probe::removeProbeDirectory(directory);
    return passed ? 0 : 1;
}
