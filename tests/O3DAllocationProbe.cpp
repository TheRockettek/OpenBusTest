#include "assets/O3DLoader.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <new>
#include <utility>
#include <vector>

namespace {
std::atomic<bool> watching{false};
std::atomic<bool> largeAllocationAttempted{false};
}

void* operator new(std::size_t size) {
    if (watching.load(std::memory_order_relaxed) && size >= 65536) {
        largeAllocationAttempted.store(true, std::memory_order_relaxed);
        throw std::bad_alloc();
    }
    if (void* memory = std::malloc(size == 0 ? 1 : size)) {
        return memory;
    }
    throw std::bad_alloc();
}

void operator delete(void* memory) noexcept {
    std::free(memory);
}

void operator delete(void* memory, std::size_t) noexcept {
    std::free(memory);
}

namespace {
bool rejectsBeforeLargeAllocation(std::vector<std::uint8_t> bytes) {
    largeAllocationAttempted.store(false, std::memory_order_relaxed);
    watching.store(true, std::memory_order_relaxed);
    const auto parsed = openbus::rendering::O3DLoader::parseBytes(std::move(bytes));
    watching.store(false, std::memory_order_relaxed);
    return !parsed && !largeAllocationAttempted.load(std::memory_order_relaxed);
}

bool rejectsCacheBoneLimitBeforeAllocation() {
    std::vector<std::uint8_t> bytes = {0x84, 0x19, 3, 0x54, 0x01, 0x10};
    bytes.insert(bytes.end(), 4097 * 3, 0);
    std::string diagnostic;
    largeAllocationAttempted.store(false, std::memory_order_relaxed);
    watching.store(true, std::memory_order_relaxed);
    const auto parsed =
        openbus::rendering::O3DLoader::parseBytesForVehicleCache(std::move(bytes), diagnostic);
    watching.store(false, std::memory_order_relaxed);
    return !parsed && diagnostic.find("bone count exceeds") != std::string::npos &&
           !largeAllocationAttempted.load(std::memory_order_relaxed);
}
} // namespace

int main() {
    const std::vector<std::vector<std::uint8_t>> malformed = {
        {0x84, 0x19, 4, 0, 0xff, 0xff, 0xff, 0xff, 0x17, 0x40, 0x42, 0x0f, 0},
        {0x84, 0x19, 4, 0, 0xff, 0xff, 0xff, 0xff, 0x49, 0x40, 0x42, 0x0f, 0},
        {0x84, 0x19, 3, 0x54, 0xff, 0xff},
        {0x84, 0x19, 3, 0x54, 1, 0, 0, 0xff, 0xff},
    };
    for (const auto& fixture : malformed) {
        if (!rejectsBeforeLargeAllocation(fixture)) {
            std::cerr << "truncated O3D record attempted an excessive allocation\n";
            return 1;
        }
    }
    if (!rejectsCacheBoneLimitBeforeAllocation()) {
        std::cerr << "cache O3D bone limit did not prevent an excessive allocation\n";
        return 1;
    }
    return 0;
}
