#pragma once

// Binds the physical windshield water simulation to a vehicle's OMSI rain batches: the batches
// whose alpha follows rain_window_* are redrawn with a planar-projected runtime texture that
// shows simulated drops, rivulets, wiper streaks and interior fog.

#include "app/vehicle/Vehicle.h"
#include "core/WindshieldWater.h"

#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace openbus::app::vehicle {

enum class WindshieldRainChannelKind {
    // Forward and rear glass (rain_window_front/wiped), projected onto the lateral/vertical plane.
    Windscreen,
    // Side glass (rain_window_norm), projected onto the longitudinal/vertical plane.
    Side,
};

struct WindshieldRainWiperBinding {
    std::size_t displayPartIndex = 0;
    std::size_t animationIndex = 0;
    // Fallback blades with no arm mesh read this variable directly.
    std::string variable;
};

struct WindshieldRainBatchReference {
    std::size_t displayPartIndex = 0;
    std::size_t batchIndex = 0;
    std::size_t channelIndex = 0;
};

struct WindshieldRainChannel {
    WindshieldRainChannelKind kind = WindshieldRainChannelKind::Windscreen;
    // Vehicle-space rows: u = row0 . (x, y, z, 1), v = row1 . (x, y, z, 1).
    std::array<std::array<float, 4>, 2> projection = {};
    std::unique_ptr<openbus::WindshieldWater> water;
    std::vector<WindshieldRainWiperBinding> wipers;
    // Published texture; only replaced on the thread that calls update().
    std::vector<std::uint8_t> pixels;
    std::uint64_t pixelRevision = 0;
    bool rendered = false;
    // Worker-owned until the job that rendered them is published.
    std::vector<std::uint8_t> backPixels;
    std::uint64_t renderedWaterRevision = 0;
    bool backRendered = false;
};

struct WindshieldRainAnalysisOptions {
    double texelMetres = 0.0022;
    int maximumDimension = 2048;
    std::size_t maximumPixels = 1u << 20;
    std::uint64_t seed = 1;
    // Steps and renders on a private worker thread; results appear one update later.
    bool asynchronous = false;
};

class VehicleWindshieldRain final {
  public:
    ~VehicleWindshieldRain();
    VehicleWindshieldRain(const VehicleWindshieldRain&) = delete;
    VehicleWindshieldRain& operator=(const VehicleWindshieldRain&) = delete;

    // Returns null when the vehicle has no rain batches.
    [[nodiscard]] static std::unique_ptr<VehicleWindshieldRain>
    analyse(std::span<const Vehicle::DisplayPart> parts,
            const WindshieldRainAnalysisOptions& options = {});

    // Advances the simulation from the vehicle's weather, speed, wiper and climate variables and
    // refreshes channel pixels at most every renderInterval seconds of simulated time.
    void update(const ::Variables& variables, std::span<const Vehicle::DisplayPart> parts,
                double timeStep);

    [[nodiscard]] std::span<const WindshieldRainChannel> channels() const noexcept;
    [[nodiscard]] std::span<const WindshieldRainBatchReference> batches() const noexcept;

    static constexpr double renderInterval = 1.0 / 30.0;

  private:
    VehicleWindshieldRain() = default;
    void runJob();
    void publish();

    std::vector<WindshieldRainChannel> channels_;
    std::vector<WindshieldRainBatchReference> batches_;
    double renderClock_ = 0.0;
    double pendingTime_ = 0.0;

    // Job inputs are written by update() only while no job is in flight.
    std::vector<openbus::WindshieldWaterInputs> jobInputs_;
    bool jobRender_ = false;
    bool asynchronous_ = false;
    std::mutex mutex_;
    std::condition_variable condition_;
    std::thread worker_;
    bool jobQueued_ = false;
    bool jobRunning_ = false;
    bool jobFinished_ = false;
    bool stopping_ = false;
};

} // namespace openbus::app::vehicle
