#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace openbus::app {

struct AdaptiveReflectionDecision {
    int size = 1024;
    std::uint64_t interval = 1;
    bool stagger = false;
    bool reduced = false;

    bool operator==(const AdaptiveReflectionDecision&) const = default;
};

// Uses sustained frame-rate pressure and separate recovery thresholds to avoid frequent
// reflection-target reallocations. Input rates are measured over the frame timing window.
class AdaptiveReflectionQuality {
  public:
    [[nodiscard]] AdaptiveReflectionDecision update(double now, double measuredFps,
                                                    double targetFps, bool enabled, int maximumSize,
                                                    std::uint64_t userInterval, double userMaxFps) {
        if (!enabled) {
            reduced_ = false;
            stagger_ = false;
            lowSince_.reset();
            highSince_.reset();
        } else if (std::isfinite(now) && std::isfinite(measuredFps) && std::isfinite(targetFps) &&
                   measuredFps > 0.0 && targetFps > 0.0) {
            if (!reduced_) {
                highSince_.reset();
                if (measuredFps < targetFps * 0.90) {
                    if (!lowSince_) {
                        lowSince_ = now;
                    } else if (now - *lowSince_ >= 3.0) {
                        reduced_ = true;
                        lowSince_.reset();
                    }
                } else {
                    lowSince_.reset();
                }
            } else {
                lowSince_.reset();
                if (measuredFps >= targetFps * 0.97) {
                    if (!highSince_) {
                        highSince_ = now;
                    } else if (now - *highSince_ >= 10.0) {
                        reduced_ = false;
                        stagger_ = false;
                        highSince_.reset();
                    }
                } else {
                    highSince_.reset();
                }
            }
            if (reduced_ && userInterval == 1 && userMaxFps == 0.0) {
                if (measuredFps >= 70.0) {
                    stagger_ = true;
                } else if (measuredFps < 65.0) {
                    stagger_ = false;
                }
            } else {
                stagger_ = false;
            }
        }
        if (!reduced_ || userInterval != 1 || userMaxFps != 0.0) {
            stagger_ = false;
        }
        return {reduced_ ? std::min(maximumSize, 512) : maximumSize,
                stagger_ ? std::uint64_t{2} : userInterval, stagger_, reduced_};
    }

  private:
    bool reduced_ = false;
    bool stagger_ = false;
    std::optional<double> lowSince_;
    std::optional<double> highSince_;
};

} // namespace openbus::app
