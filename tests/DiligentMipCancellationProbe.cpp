#include "render/diligent/DiligentTexture2D.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <future>
#include <iostream>
#include <memory>
#include <stop_token>
#include <utility>
#include <vector>

namespace {
std::promise<void>* started = nullptr;
std::shared_future<void>* resume = nullptr;
int chunks = 0;
} // namespace

void mipCancellationProbeChunk() {
    if (!started) {
        return;
    }
    ++chunks;
    if (chunks == 1) {
        started->set_value();
        resume->wait();
    }
}

int main() {
    using openbus::rendering::Image;
    using openbus::rendering::diligent_detail::prepareRgbaMipChainOnWorker;
    for (const auto [width, height] : {std::pair{32768, 2}, std::pair{32769, 1}}) {
        auto source = std::make_shared<const Image>(
            Image{width, height,
                  std::vector<std::uint8_t>(static_cast<std::size_t>(width) * height * 4, 17)});
        std::stop_source stop;
        chunks = 0;
        std::promise<void> entered;
        std::promise<void> release;
        auto enteredFuture = entered.get_future();
        auto releaseFuture = release.get_future().share();
        started = &entered;
        resume = &releaseFuture;
        auto work = std::async(std::launch::async, [&] {
            return prepareRgbaMipChainOnWorker(source, 1.0, stop.get_token());
        });
        const bool active =
            enteredFuture.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
        stop.request_stop();
        release.set_value();
        const auto result = work.get();
        if (!active || result || chunks != 1) {
            std::cerr << "mip preparation did not stop inside a wide row\n";
            return 1;
        }
        started = nullptr;
        const auto prepared = openbus::rendering::diligent_detail::prepareRgbaMipChain(source);
        for (const Image& mip : prepared.levels) {
            if (!std::all_of(mip.rgba.begin(), mip.rgba.end(),
                             [](std::uint8_t pixel) { return pixel == 17; })) {
                std::cerr << "wide mip generation changed uniform pixels\n";
                return 1;
            }
        }
    }
    return 0;
}
