#pragma once

#include "audio/SoundPlayback.h"

#include <array>
#include <cstddef>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace openbus::app {

struct PassengerStepSoundMotion {
    std::size_t seatIndex = 0;
    double progress = 0.0;
    const std::vector<std::string>* soundPack = nullptr;
};

class PassengerStepSoundRuntime {
  public:
    void update(SoundPlayback& playback, const std::vector<PassengerStepSoundMotion>& motions,
                const std::array<double, 3>& sourcePosition, double elapsedSeconds);
    void reset() noexcept;

  private:
    struct MotionState {
        double lastProgress = 0.0;
        double elapsedSinceStep = 0.0;
    };

    std::unordered_map<std::size_t, MotionState> motionStates_;
    std::unordered_map<const std::vector<std::string>*, std::size_t> nextSampleByPack_;
    std::unordered_set<std::string> warnedReferences_;
};

} // namespace openbus::app
