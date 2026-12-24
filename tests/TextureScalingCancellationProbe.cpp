#include "assets/TextureLoader.h"

#include <chrono>
#include <cstdint>
#include <future>
#include <iostream>
#include <stop_token>
#include <vector>

namespace {
std::promise<void>* started = nullptr;
std::shared_future<void>* resume = nullptr;
int chunks = 0;
} // namespace

void textureScalingProbeChunk() {
    ++chunks;
    if (chunks == 1) {
        started->set_value();
        resume->wait();
    }
}

int main() {
    using openbus::rendering::Image;
    using openbus::rendering::TextureLoader;
    for (const Image source : {Image{8193, 1, std::vector<std::uint8_t>(8193 * 4, 17)},
                               Image{1, 8193, std::vector<std::uint8_t>(8193 * 4, 17)}}) {
        std::stop_source stop;
        chunks = 0;
        std::promise<void> entered;
        std::promise<void> release;
        auto enteredFuture = entered.get_future();
        auto releaseFuture = release.get_future().share();
        started = &entered;
        resume = &releaseFuture;
        Image output{1, 1, {1, 2, 3, 4}};
        auto work = std::async(std::launch::async, [&] {
            return TextureLoader::scaleImage(source, 0.00001, output, stop.get_token());
        });
        const bool active =
            enteredFuture.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
        stop.request_stop();
        release.set_value();
        const bool completed = work.get();
        if (!active || completed || chunks != 1 || output.width != 1 || output.height != 1 ||
            output.rgba != std::vector<std::uint8_t>({1, 2, 3, 4})) {
            std::cerr << "scaling did not stop inside a large source region\n";
            return 1;
        }
    }
    return 0;
}
