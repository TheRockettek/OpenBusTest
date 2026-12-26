#include "app/runtime/FrameTiming.h"
#include "app/AdaptiveReflectionQuality.h"

#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

} // namespace

int main() {
    try {
        openbus::app::FrameTiming timing;
        timing.sampleFrameStart(0.0);
        require(timing.averageRenderFps() == 0.0, "one frame has no measurable rate");
        timing.sampleFrameStart(0.5);
        timing.sampleFrameStart(1.0);
        require(timing.averageRenderFps() == 2.0, "rolling frame rate counts intervals");
        timing.sampleFrameStart(4.5);
        require(timing.averageRenderFps() == 0.0, "expired samples leave no measurable rate");
        timing.sampleFrameStart(5.0);
        require(timing.averageRenderFps() == 2.0, "rolling frame rate recovers after a gap");

        timing.sampleDisplayFrame(10.0);
        timing.sampleDisplayFrame(10.5);
        require(timing.displayedFps() == 0.0, "display rate waits for a one-second sample");
        timing.sampleDisplayFrame(11.0);
        require(timing.displayedFps() == 3.0, "display rate counts frames in its sample");

        using Clock = openbus::app::FrameTiming::Clock;
        const Clock::time_point start{};
        require(!timing.deadlineAfterFrame(start), "uncapped frames have no deadline");
        timing.setFrameRateCap(10.0);
        const auto first = timing.deadlineAfterFrame(start);
        require(first && *first == start + std::chrono::milliseconds(100),
                "first frame deadline is one period ahead");
        const auto second = timing.deadlineAfterFrame(start + std::chrono::milliseconds(100));
        require(second && *second == start + std::chrono::milliseconds(200),
                "frame deadlines remain aligned");
        require(!timing.deadlineAfterFrame(start + std::chrono::milliseconds(500)),
                "late frames do not sleep");
        const auto resumed = timing.deadlineAfterFrame(start + std::chrono::milliseconds(500));
        require(resumed && *resumed == start + std::chrono::milliseconds(600),
                "late frames restart pacing from the current time");

        openbus::app::AdaptiveReflectionQuality reflections;
        auto quality = reflections.update(0.0, 80.0, 144.0, true, 1024, 1, 0.0);
        require(quality.size == 1024 && quality.interval == 1,
                "adaptive reflections must wait for sustained pressure");
        quality = reflections.update(3.0, 80.0, 144.0, true, 1024, 1, 0.0);
        require(quality.size == 512 && quality.interval == 2 && quality.stagger,
                "adaptive reflections did not reduce sustained high-rate workload");
        quality = reflections.update(4.0, 0.0, 144.0, true, 256, 4, 0.0);
        require(quality.size == 256 && quality.interval == 4 && !quality.stagger,
                "adaptive reflections did not respect explicit limits without a rate sample");
        quality = reflections.update(5.0, 80.0, 144.0, true, 1024, 1, 30.0);
        require(quality.interval == 1 && !quality.stagger,
                "adaptive reflections compounded an explicit reflection rate cap");
        quality = reflections.update(6.0, 60.0, 144.0, true, 1024, 1, 0.0);
        require(quality.interval == 1 && !quality.stagger,
                "adaptive reflections reduced cadence below the best-effort refresh floor");
        static_cast<void>(reflections.update(7.0, 100.0, 100.0, true, 1024, 1, 0.0));
        quality = reflections.update(17.0, 100.0, 100.0, true, 1024, 1, 0.0);
        require(quality.size == 1024 && quality.interval == 1 && !quality.reduced,
                "adaptive reflections did not recover after sustained headroom");
        static_cast<void>(reflections.update(18.0, 40.0, 144.0, true, 1024, 1, 0.0));
        static_cast<void>(reflections.update(21.0, 40.0, 144.0, true, 1024, 1, 0.0));
        quality = reflections.update(22.0, 40.0, 144.0, false, 1024, 1, 0.0);
        require(quality.size == 1024 && quality.interval == 1 && !quality.reduced,
                "disabling adaptive reflections must restore the user settings");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "frame timing probe failed: " << error.what() << '\n';
        return 1;
    }
}
