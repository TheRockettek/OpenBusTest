#include "app/traffic/PassengerStepSoundRuntime.h"

#include "core/AssetPath.h"
#include "core/Logger.h"
#include "core/OmsiRoot.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <unordered_set>

namespace openbus::app {

namespace {

constexpr double passengerStepIntervalSeconds = 0.48;

void warnOnce(std::unordered_set<std::string>& warnedReferences, const std::string& reference,
              const std::string& message) {
    if (warnedReferences.insert(reference).second) {
        gameLog.Warning(message);
    }
}

bool validPassengerSoundReference(const std::filesystem::path& reference) {
    if (reference.empty() || reference.is_absolute() || reference.has_root_name()) {
        return false;
    }
    return std::ranges::none_of(
        reference, [](const std::filesystem::path& component) { return component == ".."; });
}

} // namespace

void PassengerStepSoundRuntime::update(SoundPlayback& playback,
                                       const std::vector<PassengerStepSoundMotion>& motions,
                                       const std::array<double, 3>& sourcePosition,
                                       double elapsedSeconds) {
    if (!std::isfinite(elapsedSeconds) || elapsedSeconds < 0.0 ||
        !std::ranges::all_of(sourcePosition, [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument(
            "Passenger step-sound update requires finite time and position");
    }

    std::unordered_set<std::size_t> activeSeats;
    activeSeats.reserve(motions.size());
    const std::filesystem::path passengerSoundRoot = omsiRootPath() / "Sounds" / "Passengers";
    for (const PassengerStepSoundMotion& motion : motions) {
        if (!activeSeats.insert(motion.seatIndex).second) {
            throw std::logic_error("Passenger step-sound update contains a duplicate seat");
        }
        if (!std::isfinite(motion.progress) || motion.progress < 0.0 || motion.progress > 1.0) {
            throw std::invalid_argument(
                "Passenger step-sound progress must be between zero and one");
        }
        if (motion.soundPack == nullptr || motion.soundPack->empty()) {
            motionStates_.erase(motion.seatIndex);
            continue;
        }

        MotionState& state = motionStates_[motion.seatIndex];
        if (motion.progress + 1.0e-9 < state.lastProgress) {
            state.elapsedSinceStep = 0.0;
        } else if (motion.progress > state.lastProgress + 1.0e-9) {
            state.elapsedSinceStep += elapsedSeconds;
        }
        state.lastProgress = motion.progress;
        if (state.elapsedSinceStep < passengerStepIntervalSeconds) {
            continue;
        }
        state.elapsedSinceStep -= passengerStepIntervalSeconds;

        std::size_t& nextSample = nextSampleByPack_[motion.soundPack];
        const std::string& soundName = (*motion.soundPack)[nextSample % motion.soundPack->size()];
        ++nextSample;
        std::filesystem::path relativePath = openbus::pathFromUtf8(soundName);
        const std::string referenceKey = soundName.empty() ? "<empty>" : soundName;
        if (!validPassengerSoundReference(relativePath)) {
            warnOnce(warnedReferences_, referenceKey,
                     "Ignoring invalid passenger step-sound path: " + soundName);
            continue;
        }

        const std::filesystem::path soundPath =
            openbus::assets::resolveReferencedPath(passengerSoundRoot / "paths.cfg", soundName);
        std::error_code fileError;
        if (!std::filesystem::is_regular_file(soundPath, fileError)) {
            warnOnce(warnedReferences_, referenceKey,
                     "Passenger step-sound file is unavailable: " + openbus::pathToUtf8(soundPath));
            continue;
        }

        SoundPlaybackParameters parameters;
        parameters.gain = 0.6F;
        parameters.position = sourcePosition;
        parameters.maxDistance = 16.0;
        parameters.referenceDistance = 1.0F;
        parameters.rolloffFactor = 1.0F;
        static_cast<void>(playback.play(soundPath, false, parameters));
    }

    std::erase_if(motionStates_,
                  [&activeSeats](const auto& entry) { return !activeSeats.contains(entry.first); });
}

void PassengerStepSoundRuntime::reset() noexcept {
    motionStates_.clear();
    nextSampleByPack_.clear();
}

} // namespace openbus::app
