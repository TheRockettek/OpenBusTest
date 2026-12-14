#include "app/RenderBenchmarkStats.h"

#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void testEmptyAndSingleFrameSummaries() {
    openbus::app::RenderBenchmarkStats emptyStats;
    const auto emptySummary = emptyStats.summary();
    require(emptySummary.frameCount == 0, "empty summary has no frames");
    require(emptySummary.p50Milliseconds == 0.0 && emptySummary.p95Milliseconds == 0.0 &&
                emptySummary.p99Milliseconds == 0.0,
            "empty summary reports zero percentiles");

    openbus::app::RenderBenchmarkStats singleFrameStats;
    singleFrameStats.addFrame(4.5);
    const auto singleFrameSummary = singleFrameStats.summary();
    require(singleFrameSummary.frameCount == 1, "single-frame summary counts its sample");
    require(singleFrameSummary.p50Milliseconds == 4.5 &&
                singleFrameSummary.p95Milliseconds == 4.5 &&
                singleFrameSummary.p99Milliseconds == 4.5,
            "single-frame percentiles use the only sample");
}

void testNearestRankPercentiles() {
    openbus::app::RenderBenchmarkStats oddSampleStats;
    oddSampleStats.reserve(5);
    oddSampleStats.addFrame(9.0);
    oddSampleStats.addFrame(1.0);
    oddSampleStats.addFrame(5.0);
    oddSampleStats.addFrame(3.0);
    oddSampleStats.addFrame(7.0);

    const auto oddSummary = oddSampleStats.summary();
    require(oddSummary.frameCount == 5, "summary reports all odd-sized samples");
    require(oddSummary.p50Milliseconds == 5.0, "odd sample p50 uses nearest rank");
    require(oddSummary.p95Milliseconds == 9.0 && oddSummary.p99Milliseconds == 9.0,
            "upper percentiles use the nearest rank");

    openbus::app::RenderBenchmarkStats evenSampleStats;
    evenSampleStats.addFrame(20.0);
    evenSampleStats.addFrame(10.0);
    const auto evenSummary = evenSampleStats.summary();
    require(evenSummary.frameCount == 2, "summary reports all even-sized samples");
    require(evenSummary.p50Milliseconds == 10.0,
            "even sample p50 uses the lower nearest-rank value");
    require(evenSummary.p95Milliseconds == 20.0 && evenSummary.p99Milliseconds == 20.0,
            "small-sample upper percentiles select the maximum");
}

} // namespace

int main() {
    try {
        testEmptyAndSingleFrameSummaries();
        testNearestRankPercentiles();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "render benchmark stats probe failed: " << error.what() << '\n';
        return 1;
    }
}
