#include "core/ThreadAffinity.h"

#include <atomic>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

} // namespace

int main() {
    try {
        openbus::ThreadAffinity affinity;
        require(affinity.isOwnerThread(), "constructing thread owns its affinity");
        affinity.requireOwnerThread("owner-thread access");

        constexpr const char* rejectionMessage = "off-owner access";
        std::atomic<bool> observedAsNonOwner = false;
        std::atomic<bool> rejectedWithMessage = false;
        std::atomic<bool> workerOwnsItsAffinity = false;
        std::thread worker([&] {
            observedAsNonOwner = !affinity.isOwnerThread();
            try {
                affinity.requireOwnerThread(rejectionMessage);
            } catch (const std::logic_error& error) {
                rejectedWithMessage = std::string(error.what()) == rejectionMessage;
            }

            const openbus::ThreadAffinity workerAffinity;
            workerOwnsItsAffinity = workerAffinity.isOwnerThread();
        });
        worker.join();

        require(observedAsNonOwner.load(), "a different thread is not the owner");
        require(rejectedWithMessage.load(),
                "off-owner access throws the supplied diagnostic");
        require(workerOwnsItsAffinity.load(),
                "affinity captures the thread that constructs it");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "thread affinity probe failed: " << error.what() << '\n';
        return 1;
    }
}
