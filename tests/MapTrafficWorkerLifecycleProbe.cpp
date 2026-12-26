#include "app/traffic/MapTrafficWorker.h"

#include <chrono>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void verifyWorkerFailureAndShutdown() {
    using Worker = openbus::app::MapTrafficWorker;

    Worker worker;
    auto invalidActor = std::make_shared<openbus::map::MapTrafficActor>();
    invalidActor->modelPath = "worker-lifecycle-probe";
    Worker::ActorInput actorInput;
    actorInput.actorTemplate = std::move(invalidActor);
    worker.submit({std::move(actorInput)}, {}, {}, {}, {}, {}, 1.0 / 60.0, 1.0 / 60.0);

    std::string workerError;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (workerError.empty() && std::chrono::steady_clock::now() < deadline) {
        try {
            const auto results = worker.takeLatestResults();
            require(!results.has_value(), "invalid route unexpectedly produced worker results");
        } catch (const std::exception& error) {
            workerError = error.what();
        }
        if (workerError.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    require(!workerError.empty(), "worker failure was not propagated to the owner thread");

    bool submitRejected = false;
    try {
        worker.submit({}, {}, {}, {}, {}, {}, 0.0, 1.0 / 60.0);
    } catch (const std::exception& error) {
        submitRejected = workerError == error.what();
    }
    require(submitRejected, "subsequent submissions must report the original worker failure");

    bool populationRequestRejected = false;
    try {
        worker.submitPopulationPlan({}, 0, 0, 0, {}, false);
    } catch (const std::exception& error) {
        populationRequestRejected = workerError == error.what();
    }
    require(populationRequestRejected,
            "population requests must report the original worker failure");
}

void verifyIdleShutdown() {
    for (int iteration = 0; iteration < 8; ++iteration) {
        openbus::app::MapTrafficWorker worker;
    }
}

} // namespace

int main() {
    try {
        verifyWorkerFailureAndShutdown();
        verifyIdleShutdown();
        std::cout << "Map traffic worker lifecycle probe passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Map traffic worker lifecycle probe failed: " << error.what() << '\n';
        return 1;
    }
}
