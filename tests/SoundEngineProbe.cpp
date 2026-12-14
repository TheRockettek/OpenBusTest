#include "audio/VehicleSoundBank.h"
#include "app/vehicle/VehicleSoundViewpoint.h"
#include "core/Logger.h"
#include "core/Utf8Path.h"
#include "core/Variables.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <system_error>
#include <thread>
#include <unordered_set>
#include <vector>

struct RecordedPlayback {
    SoundPlaybackHandle handle = 0;
    std::filesystem::path path;
    bool looped = false;
    SoundPlaybackParameters parameters;
};

class FakePlayback final : public SoundPlayback {
  public:
    SoundPlaybackHandle play(const std::filesystem::path& path, bool looped,
                             const SoundPlaybackParameters& parameters) override {
        ++playAttempts;
        if (failuresRemaining != 0) {
            --failuresRemaining;
            std::this_thread::sleep_for(failureDelay);
            return 0;
        }
        const SoundPlaybackHandle handle = ++nextHandle;
        started.push_back({handle, path, looped, parameters});
        active.insert(handle);
        return handle;
    }

    bool isPlaying(SoundPlaybackHandle handle) override {
        queried.push_back(handle);
        return active.contains(handle);
    }

    void update(SoundPlaybackHandle handle,
                const SoundPlaybackParameters& parameters) override {
        if (!active.contains(handle)) {
            return;
        }
        updated.push_back(handle);
        for (RecordedPlayback& playback : started) {
            if (playback.handle == handle) {
                playback.parameters = parameters;
            }
        }
    }

    void stop(SoundPlaybackHandle handle) override {
        if (active.erase(handle) != 0) {
            stopped.push_back(handle);
        }
    }

    // Completion is explicit: no sleeping, wall-clock windows or real audio device.
    void complete(SoundPlaybackHandle handle) { active.erase(handle); }

    SoundPlaybackHandle nextHandle = 0;
    std::size_t playAttempts = 0;
    std::size_t failuresRemaining = 0;
    std::chrono::milliseconds failureDelay{0};
    std::unordered_set<SoundPlaybackHandle> active;
    std::vector<RecordedPlayback> started;
    std::vector<SoundPlaybackHandle> queried;
    std::vector<SoundPlaybackHandle> updated;
    std::vector<SoundPlaybackHandle> stopped;
};

namespace {

constexpr auto exterior = openbus::rendering::ViewpointContext::PlayerExterior;
constexpr auto interior = openbus::rendering::ViewpointContext::PlayerInterior;

bool expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
    }
    return condition;
}

bool close(float actual, float expected) {
    return std::abs(actual - expected) < 0.0001F;
}

bool checkKnownAssetEvents(const std::filesystem::path& configPath) {
    constexpr std::array<const char*, 4> eventNames = {
        "ev_bremse_hup", "ev_bremszischen", "ev_kompressor_ein", "ev_schluessel_steck"};
    VehicleSoundBank bank;
    bank.load(configPath);
    Variables variables;
    FakePlayback playback;
    for (const char* name : eventNames) {
        if (!expect(bank.hasTrigger(name), "installed vehicle sound event was not configured")) {
            return false;
        }
        bank.trigger(playback, name, {}, 0.0F, variables, exterior);
    }
    return expect(playback.started.size() == eventNames.size(),
                  "configured installed vehicle events must reach sound playback");
}

bool checkCoupledSoundViewpointRouting() {
    using openbus::app::vehicle::resolveVehicleSoundViewpoint;
    using openbus::rendering::ViewpointContext;
    return expect(resolveVehicleSoundViewpoint(true, false, ViewpointContext::PlayerInterior) ==
                       ViewpointContext::PlayerInterior,
                   "player sound viewpoint must be preserved") &&
           expect(resolveVehicleSoundViewpoint(false, true, ViewpointContext::PlayerInterior) ==
                      ViewpointContext::PlayerInterior,
                  "open-coupled rear sound must use the player's interior viewpoint") &&
           expect(resolveVehicleSoundViewpoint(false, true, ViewpointContext::PlayerExterior) ==
                      ViewpointContext::PlayerExterior,
                  "open-coupled rear sound must follow the player's exterior viewpoint") &&
           expect(resolveVehicleSoundViewpoint(false, false, ViewpointContext::PlayerInterior) ==
                      ViewpointContext::NonPlayer,
                  "unlinked vehicle sound must remain non-player");
}

bool checkOneShotLifecycle(const std::filesystem::path& configPath) {
    VehicleSoundBank first;
    VehicleSoundBank second;
    first.load(configPath);
    second.load(configPath);
    Variables variables;
    FakePlayback playback;
    first.trigger(playback, "ev_not_configured", {}, 0.0F, variables, exterior);
    first.trigger(playback, "ev_not_configured", {}, 0.0F, variables, exterior);
    if (!expect(!first.hasTrigger("ev_not_configured") && playback.playAttempts == 0 &&
                    playback.started.empty(),
                "unknown sound triggers must not start playback")) {
        return false;
    }
    first.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    for (int repeat = 0; repeat < 32; ++repeat) {
        first.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    }
    if (!expect(playback.started.size() == 1 && playback.active.size() == 1 &&
                    playback.updated.size() == 32 && playback.stopped.empty(),
                "same live clip must remain bounded to one updated voice")) {
        return false;
    }
    const SoundPlaybackHandle firstHandle = playback.started[0].handle;
    second.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    if (!expect(playback.started.size() == 2 && playback.active.size() == 2 &&
                    playback.started[0].path == playback.started[1].path &&
                    playback.started[0].handle != playback.started[1].handle,
                "one-shot ownership must be per vehicle, not global")) {
        return false;
    }
    const SoundPlaybackHandle secondHandle = playback.started[1].handle;

    playback.complete(firstHandle);
    first.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    bool passed = expect(playback.started.size() == 3 && playback.active.size() == 2 &&
                             playback.active.contains(secondHandle) && playback.stopped.empty(),
                         "completed one-shot must replay immediately without a timer");
    for (int repeat = 0; repeat < 8; ++repeat) {
        first.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior,
                      SoundRetriggerPolicy::Restart);
    }
    passed &= expect(playback.started.size() == 11 && playback.stopped.size() == 8 &&
                         playback.active.size() == 2 && playback.active.contains(secondHandle),
                     "explicit Restart must restart every rapid same-file request");
    first.stop(playback, "ev_one_shot");
    passed &= expect(playback.stopped.size() == 9 && playback.active.size() == 1 &&
                         playback.active.contains(secondHandle),
                     "stop(name) must cancel one-shots without touching another vehicle");

    first.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    const SoundPlaybackHandle completedHandle = playback.started.back().handle;
    playback.complete(completedHandle);
    const std::size_t queriesBeforePrune = playback.queried.size();
    first.updateAmbient(playback, variables, exterior);
    passed &= expect(playback.queried.size() == queriesBeforePrune + 1 &&
                         playback.queried.back() == completedHandle,
                     "ambient update must inspect completed one-shot ownership");
    const std::size_t queriesAfterPrune = playback.queried.size();
    first.updateAmbient(playback, variables, exterior);
    first.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    passed &= expect(playback.queried.size() == queriesAfterPrune &&
                         playback.started.size() == 13 && playback.active.size() == 2,
                     "pruned handles must not be retained or delay immediate replay");
    first.stopAll(playback);
    second.stopAll(playback);
    return passed && expect(playback.active.empty(), "lifecycle cleanup must stop all owned voices");
}

bool checkDefinitionOwnership(const std::filesystem::path& configPath) {
    VehicleSoundBank bank;
    bank.load(configPath);
    Variables variables;
    FakePlayback playback;
    bank.trigger(playback, "ev_shared_a", {}, 0.0F, variables, exterior);
    bank.trigger(playback, "ev_shared_b", {}, 0.0F, variables, exterior);
    if (!expect(playback.started.size() == 2 && playback.active.size() == 2 &&
                    playback.started[0].path == playback.started[1].path &&
                    close(playback.started[0].parameters.gain, 0.25F) &&
                    close(playback.started[1].parameters.gain, 0.75F),
                "separate sound definitions sharing a filename must stay independent")) {
        return false;
    }
    const SoundPlaybackHandle sharedA = playback.started[0].handle;
    const SoundPlaybackHandle sharedB = playback.started[1].handle;
    bank.trigger(playback, "ev_shared_a", {}, 0.0F, variables, exterior);
    bank.stop(playback, "ev_shared_a");
    bool passed = expect(playback.started.size() == 2 && playback.updated.size() == 1 &&
                             playback.updated[0] == sharedA && playback.active.size() == 1 &&
                             playback.active.contains(sharedB),
                         "same-file definition update/stop must not affect its neighbor");
    bank.stopAll(playback);

    bank.trigger(playback, "ev_multiple", {}, 0.0F, variables, exterior);
    if (!expect(playback.started.size() == 4 && playback.active.size() == 2 &&
                    close(playback.started[2].parameters.gain, 0.2F) &&
                    close(playback.started[3].parameters.gain, 0.7F) &&
                    playback.started[2].parameters.position == std::array<double, 3>{} &&
                    playback.started[3].parameters.position == std::array<double, 3>{2, -1, 3} &&
                    playback.started[3].parameters.maxDistance == 60 &&
                    close(playback.started[3].parameters.referenceDistance, 4.0F),
                "multiple same-file blocks on one trigger must retain distinct metadata and IDs")) {
        return false;
    }
    const SoundPlaybackHandle multipleA = playback.started[2].handle;
    const SoundPlaybackHandle multipleB = playback.started[3].handle;
    for (int repeat = 0; repeat < 16; ++repeat) {
        bank.trigger(playback, "ev_multiple", {}, 0.0F, variables, exterior);
        bank.trigger(playback, "ev_multiple_alias", {}, 0.0F, variables, exterior);
    }
    passed &= expect(playback.started.size() == 4 && playback.active.size() == 2,
                     "multiple definitions and aliases must not accumulate voices");
    bank.stop(playback, "ev_multiple_alias");
    passed &= expect(playback.active.size() == 1 && playback.active.contains(multipleA) &&
                         !playback.active.contains(multipleB),
                     "alias stop must cancel only the block owning that alias");
    bank.trigger(playback, "ev_multiple_alias", {}, 0.0F, variables, exterior);
    bank.trigger(playback, "ev_multiple", {}, 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == 5 && playback.active.size() == 2,
                     "triggering through an alias and primary name must share block ownership");
    bank.stop(playback, "ev_multiple");
    passed &= expect(playback.active.empty(), "stop(name) must cancel all definitions on that name");

    bank.trigger(playback, "ev_alias_a", {}, 0.0F, variables, exterior);
    const SoundPlaybackHandle aliasHandle = playback.started.back().handle;
    const std::size_t startsBeforeAlias = playback.started.size();
    bank.trigger(playback, "EV_ALIAS_B", {}, 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == startsBeforeAlias &&
                         playback.updated.back() == aliasHandle && playback.active.size() == 1,
                     "two case-insensitive aliases on a sound block must share one live voice");
    bank.stop(playback, "ev_alias_b");
    passed &= expect(playback.active.empty(), "either alias must stop the shared one-shot");
    bank.trigger(playback, "ev_alias_b", {}, 0.0F, variables, exterior);
    bank.trigger(playback, "ev_alias_a", {}, 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == startsBeforeAlias + 1 &&
                         playback.active.size() == 1,
                     "alias ownership must work regardless of which name triggers first");
    bank.stopAll(playback);
    return passed;
}

bool checkFileOverrides(const std::filesystem::path& configPath) {
    VehicleSoundBank bank;
    bank.load(configPath);
    Variables variables;
    FakePlayback playback;
    variables.set("enabled", 1.0F);
    bank.trigger(playback, "ev_configured", "replacement_loop.wav", 0.5F, variables, exterior);
    variables.set("enabled", 0.0F);
    bank.trigger(playback, "ev_configured", "replacement_loop.wav", 0.5F, variables, interior);
    bool passed = expect(playback.playAttempts == 0,
                         "T.F must preserve viewpoint and condition gating");
    variables.set("enabled", 1.0F);
    bank.trigger(playback, "ev_configured", {}, 0.0F, variables, interior);
    passed &= expect(playback.playAttempts == 0, "silent new one-shots must remain skipped");
    bank.trigger(playback, "ev_configured", {}, 0.5F, variables, interior);
    if (!expect(playback.started.size() == 1 &&
                    close(playback.started[0].parameters.gain, 0.4F),
                "configured one-shot must apply base gain and volume curve")) {
        return false;
    }
    const SoundPlaybackHandle originalHandle = playback.started[0].handle;
    bank.trigger(playback, "ev_configured", "replacement_loop.wav", 0.25F, variables, interior);
    if (!expect(playback.started.size() == 2 && playback.stopped.size() == 1 &&
                    playback.stopped[0] == originalHandle && playback.active.size() == 1 &&
                    playback.started[1].path == configPath.parent_path() / "replacement_loop.wav" &&
                    !playback.started[1].looped &&
                    close(playback.started[1].parameters.gain, 0.2F) &&
                    playback.started[1].parameters.position == std::array<double, 3>{2, -1, 3} &&
                    playback.started[1].parameters.maxDistance == 60 &&
                    close(playback.started[1].parameters.referenceDistance, 4.0F),
                "T.F must replace its owned voice and retain gain, curve, 3d and one-shot mode")) {
        return false;
    }
    const SoundPlaybackHandle replacementHandle = playback.started[1].handle;
    bank.trigger(playback, "ev_configured_alias", "./replacement_loop.wav", 0.75F, variables,
                 interior);
    passed &= expect(playback.started.size() == 2 && playback.updated.size() == 1 &&
                         playback.updated[0] == replacementHandle &&
                         close(playback.started[1].parameters.gain, 0.6F),
                     "same normalized override through an alias must update the stable-ID voice");
    variables.set("enabled", 0.0F);
    bank.trigger(playback, "ev_configured_alias", "blocked.wav", 0.5F, variables, interior);
    variables.set("enabled", 1.0F);
    bank.trigger(playback, "ev_configured", "blocked.wav", 0.5F, variables, exterior);
    passed &= expect(playback.started.size() == 2 && playback.stopped.size() == 1 &&
                         playback.active.contains(replacementHandle),
                     "ineligible override must not replace a playing configured voice");
    bank.trigger(playback, "ev_configured_alias", "replacement_loop.wav", 0.0F, variables, interior);
    passed &= expect(playback.started.size() == 2 && playback.active.contains(replacementHandle) &&
                         close(playback.started[1].parameters.gain, 0.0F),
                     "KeepPlaying must update a live one-shot even when its gain becomes zero");
    bank.trigger(playback, "ev_configured_alias", "replacement_loop.wav", 0.75F, variables, interior);
    passed &= expect(playback.started.size() == 2 && playback.active.contains(replacementHandle) &&
                         close(playback.started[1].parameters.gain, 0.6F),
                     "KeepPlaying must restore gain on the same still-active voice without restarting");
    bank.trigger(playback, "ev_configured", "replacement_loop.wav", 0.25F, variables, interior,
                 SoundRetriggerPolicy::Restart);
    passed &= expect(playback.started.size() == 3 && playback.stopped.size() == 2 &&
                         playback.active.size() == 1,
                     "explicit Restart must also restart a same-file T.F override");
    bank.trigger(playback, "ev_configured", {}, 0.5F, variables, interior);
    passed &= expect(playback.started.size() == 4 && playback.stopped.size() == 3 &&
                         playback.started.back().path == configPath.parent_path() / "Configured.wav" &&
                         close(playback.started.back().parameters.gain, 0.4F),
                     "returning to the configured file must replace the override on the same ID");
    bank.stop(playback, "ev_configured_alias");
    passed &= expect(playback.active.empty(), "alias stop must cancel an overridden one-shot");

    const std::size_t startsBeforeMultiple = playback.started.size();
    bank.trigger(playback, "ev_multiple", "multi_override_loop.wav", 0.0F, variables, exterior);
    if (!expect(playback.started.size() == startsBeforeMultiple + 2 && playback.active.size() == 2,
                "T.F on a multi-definition trigger must preserve all configured channels")) {
        return false;
    }
    const RecordedPlayback& first = playback.started[startsBeforeMultiple];
    const RecordedPlayback& second = playback.started[startsBeforeMultiple + 1];
    passed &= expect(!first.looped && !second.looped && first.path == second.path &&
                         close(first.parameters.gain, 0.2F) && close(second.parameters.gain, 0.7F) &&
                         second.parameters.maxDistance == 60,
                     "same override file must not merge definitions or infer a loop from its name");
    bank.trigger(playback, "ev_multiple", "multi_override_loop.wav", 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == startsBeforeMultiple + 2 &&
                         playback.active.size() == 2,
                     "same active multi-definition override must stay bounded");
    bank.stopAll(playback);
    return passed;
}

bool checkTriggeredLoops(const std::filesystem::path& configPath) {
    VehicleSoundBank bank;
    bank.load(configPath);
    Variables variables;
    FakePlayback playback;
    bank.trigger(playback, "ev_loop_a", {}, 0.0F, variables, exterior);
    bank.trigger(playback, "ev_loop_b", {}, 0.0F, variables, exterior);
    if (!expect(playback.started.size() == 2 && playback.active.size() == 2 &&
                    playback.started[0].looped && playback.started[1].looped &&
                    playback.started[0].path == playback.started[1].path &&
                    close(playback.started[0].parameters.gain, 0.3F) &&
                    close(playback.started[1].parameters.gain, 0.6F),
                "triggered loop definitions sharing a file must own independent handles")) {
        return false;
    }
    const SoundPlaybackHandle firstLoop = playback.started[0].handle;
    const SoundPlaybackHandle secondLoop = playback.started[1].handle;
    bank.trigger(playback, "ev_loop_a_alias", {}, 0.0F, variables, exterior);
    bool passed = expect(playback.started.size() == 2 && playback.updated.size() == 1 &&
                             playback.updated[0] == firstLoop,
                         "triggered loop aliases must update the same definition");
    bank.trigger(playback, "ev_loop_a_alias", "replacement.wav", 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == 3 && playback.stopped.size() == 1 &&
                         playback.stopped[0] == firstLoop && playback.started.back().looped &&
                         playback.active.size() == 2 && playback.active.contains(secondLoop),
                     "loop file change must stop only its old source and preserve configured looping");
    bank.trigger(playback, "ev_loop_a", "replacement.wav", 0.0F, variables, exterior,
                 SoundRetriggerPolicy::Restart);
    passed &= expect(playback.started.size() == 3 && playback.stopped.size() == 1,
                     "one-shot Restart policy must not change existing same-file loop behavior");
    bank.stop(playback, "ev_loop_a");
    passed &= expect(playback.active.size() == 1 && playback.active.contains(secondLoop),
                     "stop(name) must find an overridden loop by ID rather than configured filename");
    bank.stopAllLoops(playback);
    passed &= expect(playback.active.empty(), "stopAllLoops must cancel remaining triggered loops");

    bank.trigger(playback, "ev_explicit_loop", {}, 0.0F, variables, exterior);
    const SoundPlaybackHandle explicitLoop = playback.started.back().handle;
    bank.trigger(playback, "ev_explicit_loop", {}, 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == 4 && playback.started.back().looped &&
                         playback.updated.back() == explicitLoop,
                     "explicit loopsound blocks must also have stable ownership IDs");
    bank.trigger(playback, "ev_explicit_loop", "changed.wav", 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == 5 && playback.started.back().looped &&
                         playback.active.size() == 1 && !playback.active.contains(explicitLoop),
                     "explicit loopsound file override must replace the old source without changing mode");
    bank.stopAll(playback);
    return passed;
}

bool checkFailuresAndUnknownTriggers(const std::filesystem::path& configPath) {
    VehicleSoundBank bank;
    bank.load(configPath);
    Variables variables;
    FakePlayback playback;
    for (int index = 0; index < 32; ++index) {
        bank.trigger(playback, "unknown_" + std::to_string(index), "unconfigured.wav", 1.0F,
                     variables, exterior);
    }
    bank.trigger(playback, "unknown", {}, 1.0F, variables, exterior);
    bank.trigger(playback, "UNKNOWN", {}, 1.0F, variables, exterior);
    for (int repeat = 0; repeat < 32; ++repeat) {
        bank.trigger(playback, "unknown", {}, 1.0F, variables, exterior);
        bank.trigger(playback, "UNKNOWN", {}, 1.0F, variables, exterior);
    }
    bool passed = expect(playback.playAttempts == 0 && playback.active.empty() &&
                             playback.queried.empty(),
                         "unknown triggers must remain silent with repeated case-insensitive lookups");

    playback.failuresRemaining = 2;
    bank.trigger(playback, "ev_shared_a", {}, 0.0F, variables, exterior);
    bank.trigger(playback, "ev_shared_a", {}, 0.0F, variables, exterior);
    passed &= expect(playback.playAttempts == 2 && playback.started.empty() &&
                         playback.queried.empty() && playback.updated.empty(),
                     "failed one-shot handles must not be retained or queried");
    bank.trigger(playback, "ev_shared_a", {}, 0.0F, variables, exterior);
    if (!expect(playback.playAttempts == 3 && playback.started.size() == 1 &&
                    playback.active.size() == 1,
                "failed one-shot playback must retry immediately")) {
        return false;
    }
    const SoundPlaybackHandle original = playback.started[0].handle;
    playback.failuresRemaining = 1;
    bank.trigger(playback, "ev_shared_a", "replacement.wav", 0.0F, variables, exterior);
    passed &= expect(playback.playAttempts == 4 && playback.started.size() == 1 &&
                         playback.active.empty() && playback.stopped.size() == 1 &&
                         playback.stopped[0] == original,
                     "failed replacement must release the old voice without retaining handle zero");
    bank.trigger(playback, "ev_shared_a", "replacement.wav", 0.0F, variables, exterior);
    passed &= expect(playback.playAttempts == 5 && playback.started.size() == 2 &&
                         playback.active.size() == 1,
                     "failed T.F replacement must retry immediately");

    playback.failuresRemaining = 1;
    bank.trigger(playback, "ev_loop_a", {}, 0.0F, variables, exterior);
    bank.trigger(playback, "ev_loop_a_alias", {}, 0.0F, variables, exterior);
    std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    bank.trigger(playback, "ev_loop_a", {}, 0.0F, variables, exterior);
    passed &= expect(playback.playAttempts == 7 && playback.started.size() == 3 &&
                         playback.started.back().looped && playback.active.size() == 2,
                     "failed triggered loops must retry through aliases after the cooldown");
    bank.trigger(playback, "unknown_active", "replacement.wav", 0.0F, variables, exterior);
    bank.stop(playback, "unknown_active");
    passed &= expect(playback.playAttempts == 7 && playback.active.size() == 2 &&
                         std::none_of(playback.queried.begin(), playback.queried.end(),
                                      [](SoundPlaybackHandle handle) { return handle == 0; }),
                     "unknown file triggers must not affect configured voices or create ownership");
    bank.stopAll(playback);
    return passed && expect(playback.active.empty(), "failure probe must leave no active sources");
}

bool checkScopedStopAll(const std::filesystem::path& configPath) {
    VehicleSoundBank first;
    VehicleSoundBank second;
    first.load(configPath);
    second.load(configPath);
    Variables variables;
    variables.set("ambientlevel", 1.0F);
    FakePlayback playback;
    first.trigger(playback, "ev_horn", {}, 0.0F, variables, exterior);
    second.trigger(playback, "ev_horn", {}, 0.0F, variables, exterior);
    first.updateAmbient(playback, variables, exterior);
    second.updateAmbient(playback, variables, exterior);
    first.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    second.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    if (!expect(playback.started.size() == 6 && playback.active.size() == 6,
                "scoped cancellation fixture must start all three source types for each vehicle")) {
        return false;
    }
    const SoundPlaybackHandle firstOneShot = playback.started[4].handle;
    const SoundPlaybackHandle secondTriggered = playback.started[1].handle;
    const SoundPlaybackHandle secondAmbient = playback.started[3].handle;
    const SoundPlaybackHandle secondOneShot = playback.started[5].handle;
    first.stopAllLoops(playback);
    bool passed = expect(playback.active.size() == 4 && playback.active.contains(firstOneShot) &&
                             playback.active.contains(secondTriggered) &&
                             playback.active.contains(secondAmbient) &&
                             playback.active.contains(secondOneShot),
                         "stopAllLoops must leave one-shots and other vehicles alone");
    first.stopAll(playback);
    passed &= expect(playback.active.size() == 3 && playback.stopped.size() == 3 &&
                         playback.active.contains(secondTriggered) &&
                         playback.active.contains(secondAmbient) &&
                         playback.active.contains(secondOneShot),
                     "stopAll must cancel only this vehicle's remaining owned sources");
    first.stopAll(playback);
    passed &= expect(playback.stopped.size() == 3, "stopAll must be idempotent");
    second.stopAll(playback);
    passed &= expect(playback.active.empty() && playback.stopped.size() == 6,
                     "stopAll must cancel triggered loops, ambient loops and one-shots");
    // Follow the reload contract: stopAll first, since load has no playback argument.
    first.load(configPath);
    first.trigger(playback, "ev_one_shot", {}, 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == 7 && playback.active.size() == 1,
                     "reload after explicit cancellation must start fresh ownership");
    first.stopAll(playback);
    return passed;
}

bool checkFilenameHeuristics(const std::filesystem::path& configPath) {
    VehicleSoundBank bank;
    bank.load(configPath);
    Variables variables;
    FakePlayback playback;
    // Preserve OpenBus filename heuristics without asserting native OMSI parity.
    bank.trigger(playback, "ev_motor_start", {}, 0.0F, variables, exterior);
    bank.updateAmbient(playback, variables, exterior);
    if (!expect(playback.started.size() == 3 && !playback.started[0].looped &&
                    playback.started[1].looped && playback.started[2].looped,
                "existing start-family and ambient loop heuristics must remain available")) {
        return false;
    }
    const SoundPlaybackHandle inferredLoop = playback.started[1].handle;
    const SoundPlaybackHandle ambientLoop = playback.started[2].handle;
    bank.trigger(playback, "ev_motor_end", {}, 0.0F, variables, exterior);
    bool passed = expect(playback.started.size() == 4 && playback.stopped.size() == 2 &&
                             !playback.active.contains(inferredLoop) &&
                             !playback.active.contains(ambientLoop),
                         "end-family heuristic must cancel ID-owned inferred and ambient loops");
    bank.stop(playback, "ev_motor_start");
    bank.stop(playback, "ev_motor_end");
    passed &= expect(playback.active.empty(), "family trigger stops must cancel owned one-shots too");

    const std::size_t startsBeforeOverride = playback.started.size();
    bank.trigger(playback, "ev_motor_start", "different.wav", 0.0F, variables, exterior);
    passed &= expect(playback.started.size() == startsBeforeOverride + 1 &&
                         !playback.started.back().looped && playback.active.size() == 1,
                     "T.F must not infer additional start-family loops");
    bank.stop(playback, "ev_motor_start");
    bank.trigger(playback, "ev_motor_start", {}, 0.0F, variables, exterior);
    passed &= expect(playback.active.size() == 2, "ordinary start trigger must still infer its loop");
    bank.stop(playback, "ev_motor_start");
    return passed && expect(playback.active.empty(), "stop(start) must cancel its inferred ID-owned loop");
}

} // namespace

bool checkOpenWindowSound(const std::filesystem::path& root) {
    const auto path = root / "open_window.cfg";
    std::ofstream config(path);
    config << "[sound]\nexterior_engine.wav\n0.8\n[viewpoint]\n5\n[loop]\n"
              "[volcurve]\nengine_on\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
              "[sound]\nexterior_horn.wav\n0.8\n[viewpoint]\n5\n[trigger]\nwindow_horn\n"
              "[sound]\ninterior_bell.wav\n1\n[viewpoint]\n2\n[trigger]\ncabin_bell\n";
    config.close();
    VehicleSoundBank bank;
    bank.load(path);
    Variables variables;
    variables.set("engine_on", 1.0);
    FakePlayback playback;
    bank.updateAmbient(playback, variables, interior);
    bank.trigger(playback, "window_horn", {}, 1.0F, variables, interior);
    if (!expect(playback.started.empty(), "closed window admitted exterior audio")) {
        return false;
    }
    variables.set("snd_outsidevol", 0.5);
    bank.updateAmbient(playback, variables, interior);
    bank.trigger(playback, "window_horn", {}, 1.0F, variables, interior);
    bank.trigger(playback, "cabin_bell", {}, 1.0F, variables, interior);
    if (!expect(playback.started.size() == 3 &&
                    std::abs(playback.started[0].parameters.gain - 0.4F) < 0.001F &&
                    std::abs(playback.started[1].parameters.gain - 0.4F) < 0.001F &&
                    playback.started[2].parameters.gain == 1.0F,
                "open window did not mix exterior audio without attenuating cabin sounds")) {
        return false;
    }
    const auto loop = playback.started[0].handle;
    variables.set("snd_outsidevol", 0.25);
    bank.updateAmbient(playback, variables, interior);
    if (!expect(playback.started[0].handle == loop &&
                    std::abs(playback.started[0].parameters.gain - 0.2F) < 0.001F,
                "moving window restarted the engine loop or failed to update gain")) {
        return false;
    }
    variables.set("snd_outsidevol", 0.0);
    bank.updateAmbient(playback, variables, interior);
    if (!expect(!playback.active.contains(loop), "closing window retained exterior engine loop")) {
        return false;
    }
    bank.updateAmbient(playback, variables, exterior);
    const bool result = expect(playback.started.back().parameters.gain == 0.8F,
                               "closed window attenuated the exterior camera");
    bank.stopAll(playback);
    return result;
}

bool checkNonPlayerSoundsRespectListenerWindow(const std::filesystem::path& root) {
    const auto path = root / "non_player_window_mix.cfg";
    {
        std::ofstream config(path);
        config << "[sound]\ntraffic_engine.wav\n0.8\n[viewpoint]\n4\n[loop]\n"
                  "[trigger]\nev_traffic_engine\n"
                  "[sound]\ntraffic_horn.wav\n0.6\n[viewpoint]\n4\n"
                  "[trigger]\nev_traffic_horn\n"
                  "[loopsound]\ntraffic_ambient.wav\n0.4\nrpm\n1000\n[viewpoint]\n4\n";
    }
    VehicleSoundBank bank;
    bank.load(path);
    Variables variables;
    variables.set("rpm", 1000.0F);
    FakePlayback playback;
    constexpr auto nonPlayer = openbus::rendering::ViewpointContext::NonPlayer;

    bank.setListenerOutsideGain(0.0F);
    bank.trigger(playback, "ev_traffic_engine", {}, 1.0F, variables, nonPlayer);
    bank.trigger(playback, "ev_traffic_horn", {}, 1.0F, variables, nonPlayer);
    bank.updateAmbient(playback, variables, nonPlayer);
    if (!expect(playback.started.size() == 1 && playback.started[0].looped &&
                    playback.started[0].parameters.gain == 0.0F,
                "closed player windows must mute non-player sounds without losing triggered loops")) {
        return false;
    }

    bank.setListenerOutsideGain(0.25F);
    bank.updateAmbient(playback, variables, nonPlayer);
    bank.trigger(playback, "ev_traffic_horn", {}, 1.0F, variables, nonPlayer);
    if (!expect(playback.started.size() == 3 &&
                    close(playback.started[0].parameters.gain, 0.2F) &&
                    close(playback.started[1].parameters.gain, 0.25F) &&
                    close(playback.started[2].parameters.gain, 0.15F),
                "opening the player window must restore and scale traffic loops and one-shots")) {
        return false;
    }

    bank.setListenerOutsideGain(0.75F);
    bank.updateAmbient(playback, variables, nonPlayer);
    const bool result =
        expect(close(playback.started[0].parameters.gain, 0.6F) &&
                   close(playback.started[1].parameters.gain, 0.75F) &&
                   close(playback.started[2].parameters.gain, 0.45F),
               "changing the player window mix must update active traffic sounds in place");
    bank.stopAll(playback);
    return result;
}

bool checkIndependentSpatialAmbientLoops(const std::filesystem::path& root) {
    const auto path = root / "spatial_ambient.cfg";
    {
        std::ofstream config(path);
        config << "[sound]\npaired_loop.wav\n1\n[3d]\n1\n2\n3\n10\n"
                  "[volcurve]\nfirst_level\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
                  "[sound]\npaired_loop.wav\n0.8\n[3d]\n-1\n-2\n4\n20\n"
                  "[volcurve]\nsecond_level\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
                  "[sound]\npaired_end.wav\n1\n[trigger]\nev_paired_end\n";
    }
    VehicleSoundBank bank;
    bank.load(path);
    Variables variables;
    variables.set("first_level", 0.5F);
    variables.set("second_level", 1.0F);
    FakePlayback playback;
    bank.updateAmbient(playback, variables, exterior);
    if (!expect(playback.started.size() == 2, "same-file spatial ambient loops must both start")) {
        return false;
    }
    const auto first = std::find_if(playback.started.begin(), playback.started.end(),
                                    [](const RecordedPlayback& sound) {
                                        return sound.parameters.position ==
                                               std::array<double, 3>{2, -1, 3};
                                    });
    const auto second = std::find_if(playback.started.begin(), playback.started.end(),
                                     [](const RecordedPlayback& sound) {
                                         return sound.parameters.position ==
                                                std::array<double, 3>{-2, 1, 4};
                                     });
    if (!expect(first != playback.started.end() && second != playback.started.end() &&
                    first->looped && second->looped && first->path == second->path &&
                    close(first->parameters.gain, 0.5F) && close(second->parameters.gain, 0.8F) &&
                    first->parameters.maxDistance == 60 &&
                    second->parameters.maxDistance == 60,
                "same-file ambient loops must retain individual positions, distances and gains")) {
        return false;
    }
    const SoundPlaybackHandle firstHandle = first->handle;
    const SoundPlaybackHandle secondHandle = second->handle;
    const std::size_t firstIndex = static_cast<std::size_t>(first - playback.started.begin());
    variables.set("first_level", 0.75F);
    variables.set("second_level", 0.0F);
    bank.updateAmbient(playback, variables, exterior);
    if (!expect(playback.started.size() == 2 && playback.active.contains(firstHandle) &&
                    !playback.active.contains(secondHandle) &&
                    close(playback.started[firstIndex].parameters.gain, 0.75F),
                "ambient controls must update or stop each definition independently")) {
        return false;
    }
    variables.set("second_level", 1.0F);
    bank.updateAmbient(playback, variables, exterior);
    if (!expect(playback.started.size() == 3 && playback.active.contains(firstHandle) &&
                    playback.active.contains(playback.started.back().handle),
                "reactivating one same-file loop must not restart the other")) {
        return false;
    }
    const SoundPlaybackHandle restartedSecond = playback.started.back().handle;
    bank.trigger(playback, "ev_paired_end", {}, 0.0F, variables, exterior);
    const bool stoppedFamily = !playback.active.contains(firstHandle) &&
                               !playback.active.contains(restartedSecond) &&
                               playback.started.size() == 4;
    bank.stopAll(playback);
    return expect(stoppedFamily && playback.active.empty(),
                  "end-family triggers and stopAll must cancel every owned spatial loop");
}

bool checkTriggeredVariableVolumeCurves(const std::filesystem::path& root) {
    const auto path = root / "triggered_volume_curves.cfg";
    {
        std::ofstream config(path);
        config << "[sound]\nshift.wav\n0.8\n"
                  "[volcurve]\nThrottle\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
                  "[volcurve]\nWeather\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
                  "[trigger]\nev_shift\n";
    }
    VehicleSoundBank bank;
    bank.load(path);
    Variables variables;
    variables.set("throttle", 0.5F);
    variables.set("weather", 0.25F);
    FakePlayback playback;
    bank.trigger(playback, "ev_shift", {}, 0.9F, variables, exterior);
    if (!expect(playback.started.size() == 1 && close(playback.started[0].parameters.gain, 0.1F),
                "triggered named volume curves must use and multiply their own variables")) {
        return false;
    }
    const SoundPlaybackHandle handle = playback.started[0].handle;
    variables.set("throttle", 0.75F);
    variables.set("weather", 0.5F);
    bank.updateActiveSounds(playback, variables, exterior);
    if (!expect(playback.started.size() == 1 && playback.active.contains(handle) &&
                    close(playback.started[0].parameters.gain, 0.3F),
                "active one-shot gain must follow named curve variables without retriggering")) {
        return false;
    }
    const std::size_t updates = playback.updated.size();
    bank.updateActiveSounds(playback, variables, exterior);
    if (!expect(playback.updated.size() == updates,
                "unchanged active curve gain must not issue redundant updates")) {
        return false;
    }
    variables.set("throttle", 0.5F);
    bank.trigger(playback, "ev_shift", {}, 0.0F, variables, exterior);
    if (!expect(playback.started.size() == 1 && playback.active.contains(handle) &&
                    close(playback.started[0].parameters.gain, 0.2F),
                "retriggering must update the same voice from current curve variables")) {
        return false;
    }
    variables.set("weather", 0.0F);
    bank.trigger(playback, "ev_shift", {}, 1.0F, variables, exterior);
    const bool silent = playback.started.size() == 1 && playback.active.contains(handle) &&
                        close(playback.started[0].parameters.gain, 0.0F);
    playback.complete(handle);
    const std::size_t updatesBeforeCompletion = playback.updated.size();
    bank.updateActiveSounds(playback, variables, exterior);
    const std::size_t queriesAfterCompletion = playback.queried.size();
    variables.set("weather", 1.0F);
    bank.updateActiveSounds(playback, variables, exterior);
    const bool pruned = playback.updated.size() == updatesBeforeCompletion &&
                        playback.queried.size() == queriesAfterCompletion;
    bank.stopAll(playback);
    return expect(silent && pruned && playback.active.empty(),
                  "silent voices and completed dynamic one-shots must be handled correctly");
}

bool checkActiveTriggeredLoopCurves(const std::filesystem::path& root) {
    const auto path = root / "triggered_loop_curves.cfg";
    {
        std::ofstream config(path);
        config << "[sound]\nengine_loop.wav\n0.8\n[viewpoint]\n1\n"
                  "[volcurve]\nthrottle\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
                  "[volcurve]\n-1\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
                  "[trigger]\nev_engine\n";
    }
    VehicleSoundBank bank;
    bank.load(path);
    Variables variables;
    variables.set("throttle", 0.5F);
    FakePlayback playback;
    bank.trigger(playback, "ev_engine", {}, 0.5F, variables, exterior);
    if (!expect(playback.started.size() == 1 && playback.started[0].looped &&
                    close(playback.started[0].parameters.gain, 0.2F),
                "triggered loop must initially apply named and legacy curves")) {
        return false;
    }
    const SoundPlaybackHandle handle = playback.started[0].handle;
    variables.set("throttle", 0.8F);
    bank.updateActiveSounds(playback, variables, exterior);
    bool passed = expect(playback.started.size() == 1 && playback.active.contains(handle) &&
                             close(playback.started[0].parameters.gain, 0.32F),
                         "active loop must update without losing its trigger control value");
    bank.trigger(playback, "ev_engine", {}, 0.25F, variables, exterior);
    variables.set("throttle", 0.4F);
    bank.updateActiveSounds(playback, variables, exterior);
    passed &= expect(playback.started.size() == 1 && close(playback.started[0].parameters.gain, 0.08F),
                     "loop updates must retain the latest retrigger control value");
    bank.updateActiveSounds(playback, variables, interior);
    passed &= expect(playback.active.contains(handle) &&
                         close(playback.started[0].parameters.gain, 0.0F),
                     "active loop must respect viewpoint changes without being restarted");
    bank.updateActiveSounds(playback, variables, exterior);
    passed &= expect(playback.active.contains(handle) &&
                         close(playback.started[0].parameters.gain, 0.08F),
                     "returning to the matching viewpoint must restore loop gain");
    bank.trigger(playback, "ev_engine", {}, 0.0F, variables, exterior);
    variables.set("throttle", 0.8F);
    bank.updateActiveSounds(playback, variables, exterior);
    passed &= expect(playback.active.contains(handle) &&
                         close(playback.started[0].parameters.gain, 0.0F),
                     "zero retrigger control must silence the live loop and remain applied");
    bank.stopAll(playback);
    return passed && expect(playback.active.empty(), "active curve loop cleanup must stop playback");
}

bool checkMovingVehicleSources(const std::filesystem::path& root) {
    const auto path = root / "moving_vehicle.cfg";
    {
        std::ofstream config(path);
        config << "[sound]\nhorn.wav\n1\n[3d]\n1\n2\n3\n4.5\n"
                  "[viewpoint]\n4\n[trigger]\nev_horn\n"
                  "[sound]\nengine_loop.wav\n1\n[3d]\n1\n2\n3\n80\n"
                  "[viewpoint]\n4\n[trigger]\nev_engine\n"
                  "[sound]\nengine_cabin.wav\n1\n[3d]\n1\n2\n3\n4.5\n"
                  "[trigger]\nev_engine_cabin\n"
                  "[loopsound]\nambient.wav\n1\nrpm\n1000\n"
                  "[3d]\n1\n2\n3\n80\n[viewpoint]\n4\n";
    }
    VehicleSoundBank first;
    VehicleSoundBank second;
    first.load(path);
    second.load(path);
    BodyPose firstPose{{10.0, 20.0, 30.0}, {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0}};
    BodyPose secondPose{{100.0, 200.0, 300.0}, {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
    first.setPose(firstPose);
    second.setPose(secondPose);
    Variables variables;
    variables.set("rpm", 1000.0F);
    FakePlayback playback;
    constexpr auto nonPlayer = openbus::rendering::ViewpointContext::NonPlayer;
    first.trigger(playback, "ev_horn", {}, 0.0F, variables, nonPlayer);
    first.trigger(playback, "ev_engine", {}, 0.0F, variables, nonPlayer);
    first.trigger(playback, "ev_engine_cabin", {}, 0.0F, variables, nonPlayer);
    first.updateAmbient(playback, variables, nonPlayer);
    second.trigger(playback, "ev_horn", {}, 0.0F, variables, nonPlayer);
    if (!expect(playback.started.size() == 5,
                "non-player one-shots, triggered loops, and ambient loops must start")) {
        return false;
    }
    bool passed = true;
    for (std::size_t index = 0; index < 4; ++index) {
        passed &= expect(playback.started[index].parameters.position ==
                             std::array<double, 3>{11.0, 22.0, 33.0} &&
                             close(playback.started[index].parameters.referenceDistance, 4.0F),
                         "vehicle sources rotate and translate their configured local positions");
    }
    passed &= expect(playback.started[0].parameters.maxDistance == 60.0 &&
                         playback.started[1].parameters.maxDistance == 80.0 &&
                         playback.started[2].parameters.maxDistance == 60.0,
                     "exterior distance profile expands short ranges but preserves longer authored ranges");
    passed &= expect(playback.started[4].parameters.position ==
                         std::array<double, 3>{102.0, 199.0, 303.0},
                     "two vehicles using the same sounds retain distinct world positions");
    firstPose.position[0] += 50.0;
    first.setPose(firstPose);
    first.updateAmbient(playback, variables, nonPlayer);
    for (std::size_t index = 0; index < 4; ++index) {
        passed &= expect(playback.started[index].parameters.position ==
                             std::array<double, 3>{61.0, 22.0, 33.0},
                         "moving a vehicle updates all live sounds even without volume curves");
    }
    passed &= expect(playback.started.size() == 5,
                     "moving sources must not restart their playback");
    passed &= expect(playback.started[4].parameters.position ==
                         std::array<double, 3>{102.0, 199.0, 303.0},
                     "moving one bus must not move another bus's sources");
    first.updateActiveSounds(playback, variables, interior);
    passed &= expect(close(playback.started[0].parameters.gain, 0.0F) &&
                         close(playback.started[1].parameters.gain, 0.0F) &&
                         close(playback.started[0].parameters.rolloffFactor, 0.0F) &&
    close(playback.started[0].parameters.referenceDistance, 4.0F) &&
    close(playback.started[2].parameters.gain, 1.0F) &&
                         close(playback.started[2].parameters.rolloffFactor, 0.0F) &&
                         playback.started[0].parameters.position ==
                             std::array<double, 3>{61.0, 22.0, 33.0},
                     "interior mixing preserves source positions and updates rolloff without gain changes");
    first.updateActiveSounds(playback, variables, nonPlayer);
    passed &= expect(close(playback.started[0].parameters.gain, 1.0F) &&
                         close(playback.started[1].parameters.gain, 1.0F) &&
                         close(playback.started[0].parameters.rolloffFactor, 1.0F) &&
                         close(playback.started[2].parameters.rolloffFactor, 1.0F),
                     "non-player playback restores configured spatial distance rolloff");
    first.stopAll(playback);
    passed &= expect(playback.active.size() == 1 &&
                         playback.active.contains(playback.started[4].handle),
                     "despawning a vehicle stops its voices without stopping another bus");
    second.stopAll(playback);
    return passed;
}

bool checkUnicodeSoundPaths(const std::filesystem::path& root) {
    const auto directory = root / openbus::pathFromUtf8("sound-\xe6\xb8\xac");
    std::filesystem::create_directories(directory);
    const auto configPath = directory / "sound.cfg";
    {
        std::ofstream config(configPath);
        config << "[sound]\nmotor_loop.wav\n1\n[trigger]\nev_unicode\n";
    }
    VehicleSoundBank bank;
    bank.load(configPath);
    Variables variables;
    FakePlayback playback;
    bank.trigger(playback, "ev_unicode", {}, 0.0F, variables, exterior);
    bank.trigger(playback, "ev_unicode", {}, 0.0F, variables, exterior);
    return expect(playback.started.size() == 1 && playback.started.front().looped,
                  "Unicode sound directories must preserve loop ownership");
}

bool checkFailedTriggeredLoopRecovery(const std::filesystem::path& root) {
    const auto configPath = root / "failed-loops.cfg";
    {
        std::ofstream config(configPath);
        config << "[sound]\nmotor_loop.wav\n1\n[trigger]\nev_motor\n"
                  "[trigger]\nev_motor_alias\n"
                  "[sound]\nhorn.wav\n1\n[trigger]\nev_horn\n";
    }
    VehicleSoundBank bank;
    bank.load(configPath);
    Variables variables;
    FakePlayback playback;
    playback.failuresRemaining = 1;
    bank.trigger(playback, "ev_motor", {}, 0.0F, variables, exterior);
    for (int attempt = 0; attempt < 20; ++attempt) {
        bank.updateActiveSounds(playback, variables, exterior);
        bank.trigger(playback, "ev_motor", {}, 0.0F, variables, exterior);
    }
    bool passed = expect(playback.playAttempts == 1,
                         "pending loops must not retry on every frame or repeated trigger");
    const auto repairedPath = root / "MOTOR_LOOP.wav";
    {
        std::ofstream repaired(repairedPath, std::ios::binary);
        repaired << "fixture";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    bank.updateActiveSounds(playback, variables, exterior);
    std::error_code resolveError;
    passed &= expect(playback.started.size() == 1 && playback.started.front().looped &&
                         std::filesystem::equivalent(playback.started.front().path, repairedPath,
                                                     resolveError) &&
                         !resolveError,
                     "failed triggered loops must retry during active sound updates");
    bank.stop(playback, "ev_motor_alias");
    playback.failuresRemaining = 1;
    bank.trigger(playback, "ev_motor", {}, 0.0F, variables, exterior);
    bank.stop(playback, "ev_motor_alias");
    bank.updateActiveSounds(playback, variables, exterior);
    passed &= expect(playback.started.size() == 1,
                     "stopping an alias must cancel a pending loop");
    playback.failuresRemaining = 1;
    bank.trigger(playback, "ev_motor", {}, 0.0F, variables, exterior);
    bank.stopAllLoops(playback);
    bank.updateActiveSounds(playback, variables, exterior);
    passed &= expect(playback.started.size() == 1,
                     "stopAllLoops must cancel pending loops");
    playback.failuresRemaining = 1;
    bank.trigger(playback, "ev_horn", {}, 0.0F, variables, exterior);
    bank.updateActiveSounds(playback, variables, exterior);
    passed &= expect(playback.started.size() == 1,
                     "failed one-shots must not be replayed automatically");

    VehicleSoundBank slowBank;
    slowBank.load(configPath);
    FakePlayback slowPlayback;
    slowPlayback.failuresRemaining = 2;
    slowBank.trigger(slowPlayback, "ev_motor", {}, 0.0F, variables, exterior);
    std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    slowPlayback.failureDelay = std::chrono::milliseconds(1100);
    slowBank.updateActiveSounds(slowPlayback, variables, exterior);
    slowBank.updateActiveSounds(slowPlayback, variables, exterior);
    passed &= expect(slowPlayback.playAttempts == 2,
                     "retry cooldown must start after a slow failed playback attempt");
    slowBank.stopAllLoops(slowPlayback);
    return passed;
}

int main() {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_vehicle_sound_probe");
    const std::filesystem::path statusLogPath = root / "diagnostics.log";
    const std::string statusLogPathText = statusLogPath.string();
#ifdef _WIN32
    if (_putenv_s("OPENBUS_LOG_FILE", statusLogPathText.c_str()) != 0) {
#else
    if (setenv("OPENBUS_LOG_FILE", statusLogPathText.c_str(), 1) != 0) {
#endif
        openbus::probe::removeProbeDirectory(root);
        std::cerr << "Could not configure sound diagnostic log path\n";
        return 1;
    }
    std::filesystem::create_directories(root);
    if (!checkUnicodeSoundPaths(root)) {
        return 1;
    }
    if (!checkFailedTriggeredLoopRecovery(root)) {
        return 1;
    }
    const std::filesystem::path knownAssetEventsConfigPath = root / "known_asset_events.cfg";
    {
        std::ofstream config(knownAssetEventsConfigPath);
        config << "[sound]\nbrake_hiss.wav\n1\n[trigger]\nev_bremszischen\n"
                  "[sound]\ncompressor.wav\n1\n[trigger]\nev_kompressor_ein\n"
                  "[sound]\nwheel_horn.wav\n1\n[trigger]\nev_bremse_hup\n"
                  "[sound]\nkey_insert.wav\n1\n[trigger]\nev_schluessel_steck\n";
    }
    const std::filesystem::path configPath = root / "sound.cfg";
    {
        std::ofstream config(configPath);
        config << "[sound]\nHorn_loop.wav\n0.8\n"
                  "[trigger]\nev_horn\n"
                  "[sound]\nAmbient_loop.wav\n1\n"
                  "[volcurve]\nAmbientLevel\n"
                  "[pnt]\n0\n0\n"
                  "[pnt]\n1\n1\n"
                  "[sound]\nExplicitOneShot.wav\n0.4\n"
                  "[noloop]\n"
                  "[trigger]\nev_one_shot\n";
    }
    const std::filesystem::path statusConfigPath = root / "diagnostics.cfg";
    {
        std::ofstream config(statusConfigPath);
        config << "[sound]\nDiagnostic.wav\n1\n[trigger]\nev_diagnostics\n"
                  "[noloop]\n[viewpoint]\n1\n[3d]\n0\n0\n0\n20\n"
                  "[volcurve]\nengine\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
                  "[conditionSingle]\nengine\n0.5\n1\n[unknown_probe_keyword]\n";
    }
    VehicleSoundBank statusBank;
    statusBank.load(statusConfigPath);

    const std::filesystem::path ownershipConfigPath = root / "ownership.cfg";
    {
        std::ofstream config(ownershipConfigPath);
        config << "[sound]\nShared.wav\n0.25\n[trigger]\nev_shared_a\n"
                  "[sound]\nShared.wav\n0.75\n[trigger]\nev_shared_b\n"
                  "[sound]\nMultiple.wav\n0.2\n[trigger]\nev_multiple\n"
                  "[sound]\nMultiple.wav\n0.7\n[trigger]\nev_multiple\n"
                  "[trigger]\nev_multiple_alias\n[viewpoint]\n1\n[3d]\n1\n2\n3\n25\n"
                  "[sound]\nAlias.wav\n0.6\n[trigger]\nev_alias_a\n[trigger]\nev_alias_b\n"
                  "[sound]\nConfigured.wav\n0.8\n[trigger]\nev_configured\n"
                  "[trigger]\nev_configured_alias\n[viewpoint]\n2\n[3d]\n1\n2\n3\n40\n"
                  "[conditionSingle]\nenabled\n1\n1\n"
                  "[volcurve]\n-1\n[pnt]\n0\n0\n[pnt]\n1\n1\n"
                  "[loopsound]\nExplicitLoop.wav\n1\ncontrol\n1\n1\n"
                  "[trigger]\nev_explicit_loop\n"
                  "[sound]\nShared_loop.wav\n0.3\n[trigger]\nev_loop_a\n"
                  "[trigger]\nev_loop_a_alias\n"
                  "[sound]\nShared_loop.wav\n0.6\n[trigger]\nev_loop_b\n";
    }
    const std::filesystem::path heuristicConfigPath = root / "heuristics.cfg";
    {
        std::ofstream config(heuristicConfigPath);
        config << "[sound]\nmotor_start.wav\n0.5\n[trigger]\nev_motor_start\n"
                  "[sound]\nmotor_loop.wav\n0.5\n"
                  "[sound]\nmotor_end.wav\n0.5\n[trigger]\nev_motor_end\n";
    }
    const std::filesystem::path caseSensitiveSoundConfigPath = root / "case_sound.cfg";
    const std::filesystem::path caseSensitiveSoundPath = root / "Sound" / "Ambience_Fahrer.wav";
    std::filesystem::create_directories(caseSensitiveSoundPath.parent_path());
    {
        std::ofstream sound(caseSensitiveSoundPath, std::ios::binary);
        sound << "fixture";
    }
    {
        std::ofstream config(caseSensitiveSoundConfigPath);
        config << "[sound]\nsound/ambience_fahrer.wav\n1\n[trigger]\nev_case\n"
                  "[loopsound]\nsound/ambience_fahrer.wav\n1\nambientlevel\n1\n";
    }
    VehicleSoundBank caseSensitiveSoundBank;
    caseSensitiveSoundBank.load(caseSensitiveSoundConfigPath);
    Variables caseSensitiveSoundVariables;
    FakePlayback caseSensitivePlayback;
    caseSensitiveSoundBank.trigger(caseSensitivePlayback, "ev_case", {}, 0.0F,
                                   caseSensitiveSoundVariables, exterior);
    std::error_code caseSensitivePathError;
    const bool caseInsensitiveSoundPathResolved =
        caseSensitivePlayback.started.size() == 1 &&
        std::filesystem::equivalent(caseSensitivePlayback.started.front().path,
                                     caseSensitiveSoundPath, caseSensitivePathError) &&
        !caseSensitivePathError;
    caseSensitiveSoundVariables.set("ambientlevel", 1.0F);
    caseSensitiveSoundBank.updateAmbient(caseSensitivePlayback, caseSensitiveSoundVariables,
                                         exterior);
    caseSensitivePathError.clear();
    const bool caseInsensitiveAmbientPathResolved =
        caseSensitivePlayback.started.size() == 2 &&
        std::filesystem::equivalent(caseSensitivePlayback.started.back().path,
                                     caseSensitiveSoundPath, caseSensitivePathError) &&
        !caseSensitivePathError &&
        caseSensitivePlayback.started.back().looped;
    if (!expect(caseInsensitiveAmbientPathResolved,
                "ambient configured path must retain case-insensitive asset resolution")) {
        return 1;
    }

    VehicleSoundBank firstVehicle;
    VehicleSoundBank secondVehicle;
    firstVehicle.load(configPath);
    secondVehicle.load(configPath);
    FakePlayback playback;
    Variables firstVariables;
    Variables secondVariables;
    firstVariables.set("ambientlevel", 1.0F);
    secondVariables.set("ambientlevel", 1.0F);

    firstVehicle.trigger(playback, "ev_horn", {}, 0.0F, firstVariables, exterior);
    secondVehicle.trigger(playback, "ev_horn", {}, 0.0F, secondVariables, exterior);
    firstVehicle.updateAmbient(playback, firstVariables, exterior);
    secondVehicle.updateAmbient(playback, secondVariables, exterior);

    const bool bothVehiclesStartedTheirOwnLoops =
        playback.started.size() == 4 && playback.started[0].looped &&
        playback.started[1].looped && playback.started[2].looped && playback.started[3].looped &&
        playback.started[0].path == playback.started[1].path &&
        playback.started[2].path == playback.started[3].path;

    firstVehicle.stop(playback, "ev_horn");
    const bool triggerStopIsScopedToFirstVehicle = playback.stopped.size() == 1 &&
                                                    playback.stopped[0] == playback.started[0].handle;

    firstVariables.set("ambientlevel", 0.0F);
    firstVehicle.updateAmbient(playback, firstVariables, exterior);
    const bool ambientStopIsScopedToFirstVehicle =
        playback.stopped.size() == 2 && playback.stopped[1] == playback.started[2].handle;

    firstVehicle.stopAllLoops(playback);
    const bool stopAllLeavesSecondVehicleLoopsAlone =
        playback.stopped.size() == 2 &&
        std::find(playback.stopped.begin(), playback.stopped.end(), playback.started[1].handle) ==
            playback.stopped.end() &&
        std::find(playback.stopped.begin(), playback.stopped.end(), playback.started[3].handle) ==
            playback.stopped.end();

    const bool triggerLookupIsLocal = firstVehicle.hasTrigger("ev_horn") &&
                                      !VehicleSoundBank{}.hasTrigger("ev_horn");
    firstVehicle.trigger(playback, "ev_one_shot", {}, 0.0F, firstVariables, exterior);
    const bool oneShotPlaybackWorks = playback.started.size() == 5 &&
                                      !playback.started.back().looped &&
                                      playback.started.back().parameters.gain == 0.4F;
    firstVehicle.trigger(playback, "ev_one_shot", {}, 0.0F, firstVariables, exterior);
    const bool repeatedOneShotIsCoalesced = playback.started.size() == 5;
    secondVehicle.trigger(playback, "ev_one_shot", {}, 0.0F, secondVariables, exterior);
    const bool oneShotStateIsVehicleLocal = playback.started.size() == 6;

    bool extendedChecksPassed = checkKnownAssetEvents(knownAssetEventsConfigPath);
    extendedChecksPassed &= checkCoupledSoundViewpointRouting();
    extendedChecksPassed &= checkOneShotLifecycle(configPath);
    extendedChecksPassed &= checkOpenWindowSound(root);
    extendedChecksPassed &= checkNonPlayerSoundsRespectListenerWindow(root);
    extendedChecksPassed &= checkIndependentSpatialAmbientLoops(root);
    extendedChecksPassed &= checkTriggeredVariableVolumeCurves(root);
    extendedChecksPassed &= checkActiveTriggeredLoopCurves(root);
    extendedChecksPassed &= checkMovingVehicleSources(root);
    extendedChecksPassed &= checkDefinitionOwnership(ownershipConfigPath);
    extendedChecksPassed &= checkFileOverrides(ownershipConfigPath);
    extendedChecksPassed &= checkTriggeredLoops(ownershipConfigPath);
    extendedChecksPassed &= checkFailuresAndUnknownTriggers(ownershipConfigPath);
    extendedChecksPassed &= checkScopedStopAll(configPath);
    extendedChecksPassed &= checkFilenameHeuristics(heuristicConfigPath);
    firstVehicle.stopAll(playback);
    secondVehicle.stopAll(playback);
    caseSensitiveSoundBank.stopAll(caseSensitivePlayback);

    Logger::Flush();
    std::ifstream statusLogInput(statusLogPath);
    const std::string statusLog((std::istreambuf_iterator<char>(statusLogInput)),
                                std::istreambuf_iterator<char>());
    const bool soundStatusesLogged =
        statusLogInput.is_open() &&
        statusLog.find("Configuration tag [sound] recognized and active") !=
            std::string::npos &&
        statusLog.find("Configuration tag [pnt] recognized and active") !=
            std::string::npos &&
        statusLog.find("Configuration tag [conditionSingle] recognized and active") !=
            std::string::npos &&
        statusLog.find("Configuration tag [unknown_probe_keyword] unknown") !=
            std::string::npos;
    openbus::probe::removeProbeDirectory(root);
    if (!bothVehiclesStartedTheirOwnLoops || !triggerStopIsScopedToFirstVehicle ||
        !ambientStopIsScopedToFirstVehicle || !stopAllLeavesSecondVehicleLoopsAlone ||
        !triggerLookupIsLocal || !oneShotPlaybackWorks || !repeatedOneShotIsCoalesced ||
        !oneShotStateIsVehicleLocal || !extendedChecksPassed || !caseInsensitiveSoundPathResolved ||
        !caseInsensitiveAmbientPathResolved || !soundStatusesLogged) {
        std::cerr << "vehicle sound behavior or configuration diagnostics failed\n";
        return 1;
    }
    return 0;
}
