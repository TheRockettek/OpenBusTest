#include "app/traffic/PassengerStepSoundRuntime.h"
#include "ProbeTempDirectory.h"

#include <array>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <cstdlib>

namespace {

struct PlaybackCall {
    std::filesystem::path path;
    bool looped = false;
    SoundPlaybackParameters parameters;
};

class MockPlayback final : public SoundPlayback {
  public:
    SoundPlaybackHandle play(const std::filesystem::path& path, bool looped,
                             const SoundPlaybackParameters& parameters) override {
        calls.push_back({path, looped, parameters});
        return static_cast<SoundPlaybackHandle>(calls.size());
    }

    bool isPlaying(SoundPlaybackHandle) override {
        return false;
    }

    void update(SoundPlaybackHandle, const SoundPlaybackParameters&) override {}

    void stop(SoundPlaybackHandle) override {}

    std::vector<PlaybackCall> calls;
};

bool require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "failed: " << message << '\n';
    }
    return condition;
}

bool setOmsiRoot(const std::filesystem::path& root) {
    const std::string path = root.string();
#ifdef _WIN32
    return _putenv_s("OPENBUS_OMSI_ROOT", path.c_str()) == 0;
#else
    return setenv("OPENBUS_OMSI_ROOT", path.c_str(), 1) == 0;
#endif
}

} // namespace

int main() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_passenger_step_sound_probe");
    const std::filesystem::path soundRoot = root / "Sounds" / "Passengers";
    std::filesystem::create_directories(soundRoot);
    std::ofstream(soundRoot / "step_a.wav").put('\0');
    std::ofstream(soundRoot / "step_b.wav").put('\0');
    if (!setOmsiRoot(root)) {
        std::cerr << "failed: configure OMSI root for step-sound probe\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }

    MockPlayback playback;
    openbus::app::PassengerStepSoundRuntime runtime;
    const std::vector<std::string> soundPack = {"step_a.wav", "step_b.wav"};
    std::vector<openbus::app::PassengerStepSoundMotion> motions = {{4, 0.1, &soundPack}};
    const std::array<double, 3> sourcePosition = {2.0, 3.0, 4.0};

    bool valid = true;
    runtime.update(playback, motions, sourcePosition, 0.0);
    valid &= require(playback.calls.empty(), "no footstep plays before passenger movement");
    motions[0].progress = 0.2;
    runtime.update(playback, motions, sourcePosition, 0.25);
    valid &= require(playback.calls.empty(), "step cadence accumulates while path progress advances");
    motions[0].progress = 0.3;
    runtime.update(playback, motions, sourcePosition, 0.25);
    valid &= require(playback.calls.size() == 1 &&
                         playback.calls[0].path == soundRoot / "step_a.wav" &&
                         !playback.calls[0].looped &&
                         playback.calls[0].parameters.position == sourcePosition &&
                         playback.calls[0].parameters.gain == 0.6F &&
                         playback.calls[0].parameters.maxDistance == 16.0 &&
                         playback.calls[0].parameters.referenceDistance == 1.0F &&
                         playback.calls[0].parameters.rolloffFactor == 1.0F,
                     "first configured sample plays as a positioned one-shot");
    runtime.update(playback, motions, sourcePosition, 0.5);
    valid &= require(playback.calls.size() == 1,
                     "stationary passengers do not emit repeated footsteps");
    motions[0].progress = 0.4;
    runtime.update(playback, motions, sourcePosition, 0.25);
    motions[0].progress = 0.5;
    runtime.update(playback, motions, sourcePosition, 0.25);
    valid &= require(playback.calls.size() == 2 &&
                         playback.calls[1].path == soundRoot / "step_b.wav",
                     "samples cycle deterministically within the selected sound pack");

    const std::vector<std::string> invalidPack = {"../step_a.wav"};
    motions = {{5, 0.1, &invalidPack}};
    runtime.update(playback, motions, sourcePosition, 0.0);
    motions[0].progress = 0.3;
    runtime.update(playback, motions, sourcePosition, 0.5);
    valid &= require(playback.calls.size() == 2, "path traversal cannot escape passenger sounds");

    runtime.reset();
    motions = {{4, 0.1, &soundPack}};
    runtime.update(playback, motions, sourcePosition, 0.0);
    motions[0].progress = 0.3;
    runtime.update(playback, motions, sourcePosition, 0.5);
    valid &= require(playback.calls.size() == 3 &&
                         playback.calls.back().path == soundRoot / "step_a.wav",
                     "reset clears per-vehicle sample and movement state");

    openbus::probe::removeProbeDirectory(root);
    return valid ? 0 : 1;
}
