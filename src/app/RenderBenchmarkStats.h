#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace openbus::app {

struct RenderBenchmarkFrameSummary {
    std::size_t frameCount = 0;
    double p50Milliseconds = 0.0;
    double p95Milliseconds = 0.0;
    double p99Milliseconds = 0.0;
};

class RenderBenchmarkStats final {
  public:
    void reserve(std::size_t frameCount) {
        frameTimesMilliseconds_.reserve(frameCount);
    }

    void addFrame(double elapsedMilliseconds) {
        frameTimesMilliseconds_.push_back(elapsedMilliseconds);
    }

    [[nodiscard]] RenderBenchmarkFrameSummary summary() const {
        if (frameTimesMilliseconds_.empty()) {
            return {};
        }

        std::vector<double> sortedFrameTimes = frameTimesMilliseconds_;
        std::sort(sortedFrameTimes.begin(), sortedFrameTimes.end());
        return {sortedFrameTimes.size(), nearestRankPercentile(sortedFrameTimes, 0.50),
                nearestRankPercentile(sortedFrameTimes, 0.95),
                nearestRankPercentile(sortedFrameTimes, 0.99)};
    }

  private:
    static double nearestRankPercentile(const std::vector<double>& sortedValues,
                                        double percentile) {
        const std::size_t rank = static_cast<std::size_t>(
            std::ceil(percentile * static_cast<double>(sortedValues.size())));
        return sortedValues[(std::max)(rank, std::size_t{1}) - 1];
    }

    std::vector<double> frameTimesMilliseconds_;
};

} // namespace openbus::app
