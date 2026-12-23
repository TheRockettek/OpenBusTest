#pragma once

#include "assets/O3DLoader.h"

#include <algorithm>
#include <cfenv>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
void vehicleO3DSnapshotProbePoint();
#endif

#if defined(_WIN32) && defined(_MSC_VER)
#include <float.h>
#endif

#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__SSE__) || defined(_M_X64))
#include <xmmintrin.h>
#define OPENBUS_VEHICLE_SNAPSHOT_HAS_MXCSR 1
#endif

namespace openbus::rendering {

// Probe-only in-flight coordination, not a persistent cache or loader.
// Callers provide a stable byte span during request(); it is copied before
// returning. The worker parses only that owned snapshot, never a path. Each
// caller remains responsible for taking and rechecking its own source snapshot,
// resolving all dependencies, and falling back when this API rejects work.
//
// The limits cover this coordinator's logical retained source bytes plus one
// same-sized parser input copy per entry. They do not bound vector capacity,
// parser allocations, parsed results, external snapshots, directory work, or
// other coordinator instances. It is not safe to integrate this into vehicle
// loading until aggregate admission, build identity and dependency closure are
// established. Results are immutable and kept only by returned futures.
class VehicleO3DSnapshotRequests {
  public:
    static constexpr std::size_t maxInFlight = 4;
    static constexpr std::size_t maxSourceBytes = O3DLoader::vehicleCacheMaxSourceBytes;
    static constexpr std::size_t maxReservedBytes = 32U * 1024 * 1024;

    struct Result {
        std::shared_ptr<const ParsedObj> mesh;
        std::string diagnostic;
    };

  private:
    struct Entry {
        std::vector<std::uint8_t> snapshot;
        std::promise<Result> promise;
        std::shared_future<Result> future;

        explicit Entry(std::span<const std::uint8_t> bytes)
            : snapshot(bytes.begin(), bytes.end()), future(promise.get_future().share()) {}
    };
    struct State {
        std::mutex mutex;
        std::vector<std::shared_ptr<Entry>> entries;
        std::size_t reservedBytes = 0;
    };

    static bool supportedFloatingPointMode() {
#if defined(__FAST_MATH__) || defined(_M_FP_FAST) || !defined(OPENBUS_VEHICLE_SNAPSHOT_HAS_MXCSR)
        return false;
#else
        // Require default rounding/denormal modes and masked exceptions.
        if (std::fegetround() != FE_TONEAREST || (_mm_getcsr() & 0xffc0U) != 0x1f80U) {
            return false;
        }
#if defined(_WIN32) && defined(_MSC_VER)
        unsigned int control = 0;
        return _controlfp_s(&control, 0, 0) == 0 && (control & _MCW_EM) == _MCW_EM;
#elif defined(__GLIBC__) && defined(__USE_GNU)
        return ::fegetexcept() == 0;
#else
        return false;
#endif
#endif
    }

    static void removeEntry(State& state, const std::shared_ptr<Entry>& entry) {
        const auto position = std::find(state.entries.begin(), state.entries.end(), entry);
        if (position != state.entries.end()) {
            const std::size_t reservation = entry->snapshot.size() * 2;
            std::vector<std::uint8_t>().swap(entry->snapshot);
            state.entries.erase(position);
            state.reservedBytes -= reservation;
        }
    }

  public:
    // Move this token into a worker; destroying it without running abandons
    // the work and makes all corresponding futures report broken_promise.
    class Work {
      public:
        Work(Work&& other) noexcept
            : state_(std::move(other.state_)), entry_(std::move(other.entry_)) {}
        Work& operator=(Work&& other) noexcept {
            if (this != &other) {
                abandon();
                state_ = std::move(other.state_);
                entry_ = std::move(other.entry_);
            }
            return *this;
        }
        Work(const Work&) = delete;
        Work& operator=(const Work&) = delete;
        ~Work() {
            abandon();
        }

        void run() {
            if (!entry_) {
                return;
            }
            // Moving these out makes the token single-use and keeps state
            // alive even if the request coordinator has been destroyed.
            auto state = std::move(state_);
            auto entry = std::move(entry_);
            try {
                Result result;
                if (!supportedFloatingPointMode()) {
                    result.diagnostic = "unsupported worker floating-point mode";
                } else {
#ifdef OPENBUS_VEHICLE_O3D_PROBE_HOOKS
                    vehicleO3DSnapshotProbePoint();
#endif
                    std::string diagnostic;
                    auto parsed = O3DLoader::parseBytesForVehicleCache(entry->snapshot, diagnostic);
                    result.mesh = std::move(parsed);
                    result.diagnostic = std::move(diagnostic);
                    if (!result.mesh && result.diagnostic.empty()) {
                        result.diagnostic = "snapshot could not be parsed";
                    }
                }
                std::lock_guard lock(state->mutex);
                entry->promise.set_value(std::move(result));
                removeEntry(*state, entry);
            } catch (...) {
                auto failure = std::current_exception();
                std::lock_guard lock(state->mutex);
                entry->promise.set_exception(failure);
                removeEntry(*state, entry);
            }
        }

      private:
        friend class VehicleO3DSnapshotRequests;
        Work(std::shared_ptr<State> state, std::shared_ptr<Entry> entry) noexcept
            : state_(std::move(state)), entry_(std::move(entry)) {}

        void abandon() noexcept {
            if (entry_) {
                {
                    std::lock_guard lock(state_->mutex);
                    removeEntry(*state_, entry_);
                }
                // Destroying the promise signals broken_promise to waiters.
                entry_.reset();
                state_.reset();
            }
        }

        std::shared_ptr<State> state_;
        std::shared_ptr<Entry> entry_;
    };

    struct Request {
        std::shared_future<Result> future;
        // Present only for the caller responsible for scheduling the parse.
        std::optional<Work> work;
    };

    VehicleO3DSnapshotRequests() : state_(std::make_shared<State>()) {}
    VehicleO3DSnapshotRequests(const VehicleO3DSnapshotRequests&) = delete;
    VehicleO3DSnapshotRequests& operator=(const VehicleO3DSnapshotRequests&) = delete;

    // No path or timestamp participates in identity. Only requests made to
    // the same coordinator while work is pending can share a future. An
    // unsupported mode or exhausted limit is a rejection, not a source parse.
    std::optional<Request> request(std::span<const std::uint8_t> bytes, std::string& diagnostic) {
        diagnostic.clear();
        if (!supportedFloatingPointMode()) {
            diagnostic = "unsupported requester floating-point mode";
            return std::nullopt;
        }
        if (bytes.size() > maxSourceBytes) {
            diagnostic = "source snapshot exceeds limit";
            return std::nullopt;
        }
        std::lock_guard lock(state_->mutex);
        for (const auto& entry : state_->entries) {
            if (entry->snapshot.size() == bytes.size() &&
                std::equal(entry->snapshot.begin(), entry->snapshot.end(), bytes.begin())) {
                return Request{entry->future, std::nullopt};
            }
        }
        const std::size_t reservation = bytes.size() * 2;
        if (state_->entries.size() >= maxInFlight ||
            reservation > maxReservedBytes - state_->reservedBytes) {
            diagnostic = "snapshot admission limit";
            return std::nullopt;
        }
        auto entry = std::make_shared<Entry>(bytes);
        state_->entries.push_back(entry);
        state_->reservedBytes += reservation;
        return Request{entry->future, Work(state_, std::move(entry))};
    }

  private:
    std::shared_ptr<State> state_;
};

} // namespace openbus::rendering

#ifdef OPENBUS_VEHICLE_SNAPSHOT_HAS_MXCSR
#undef OPENBUS_VEHICLE_SNAPSHOT_HAS_MXCSR
#endif
