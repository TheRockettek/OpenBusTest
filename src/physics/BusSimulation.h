#pragma once

#include "physics/BusConfiguration.h"
#include "physics/World.h"
#include "core/WeatherState.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace openbus::scripting {
class Vehicle;
}

struct WheelStaticContactSettings {
    // A lower ERP and higher CFM make wheel contact with static map surfaces more compliant.
    double erp = 0.65;
    double cfm = 1.0e-5;
};

struct BusCollisionEvent {
    std::array<double, 3> position;
    double energy = 0.0;
};

struct BusCollisionBounds {
    std::array<double, 3> minimum;
    std::array<double, 3> maximum;
};

struct BusPassengerMassPoint {
    std::size_t seatIndex = 0;
    double massKg = 0.0;
    // Position in chassis-local coordinates, relative to the chassis body origin.
    std::array<double, 3> localPosition = {};
};

struct BusStepInput {
    // Engine throttle when scriptDriven is false; wheel torque when true.
    double driveCommand = 0.0;
    double steering = 0.0;
    std::vector<double> wheelBrakeForces;
    std::vector<double> wheelSpringFactors;
    bool scriptDriven = false;
};

class ArticulatedBusCoupling;
class ArticulatedBusCouplingState;

class BusSimulation {
  public:
    explicit BusSimulation(World& world, BusConfiguration configuration, VehiclePlacement placement,
                           double physicsHz = 60.0, int maxCatchUpSteps = 8,
                           WheelStaticContactSettings wheelStaticContact = {});
    ~BusSimulation();

    BusSimulation(const BusSimulation&) = delete;
    BusSimulation& operator=(const BusSimulation&) = delete;

    // Accumulates wall-clock time and advances ODE in fixed-size steps.
    void update(double elapsedSeconds, double throttle, double steering = 0.0, double brake = 0.0);
    // Applies script-produced total wheel torque while retaining ODE tire/contact physics.
    void updateWithWheelTorque(double elapsedSeconds, double wheelTorque, double steering = 0.0,
                               double brake = 0.0);
    // Applies script-produced wheel torque and per-wheel brake forces (N).
    void updateWithWheelTorqueAndBrakeForces(double elapsedSeconds, double wheelTorque,
                                             double steering,
                                             const std::vector<double>& wheelBrakeForces,
                                             const std::vector<double>& wheelSpringFactors = {});
    void step(double throttle, double steering = 0.0, double brake = 0.0);
    void stepWithWheelTorque(double wheelTorque, double steering = 0.0, double brake = 0.0);
    void stepWithWheelTorqueAndBrakeForces(double wheelTorque, double steering,
                                           const std::vector<double>& wheelBrakeForces,
                                           const std::vector<double>& wheelSpringFactors = {});
    // Advances two simulations by one fixed step in their shared physics world.
    static void stepTogether(BusSimulation& first, const BusStepInput& firstInput,
                             BusSimulation& second, const BusStepInput& secondInput);
    // Accumulates elapsed time and advances both simulations in synchronized fixed steps.
    static void updateTogether(BusSimulation& first, const BusStepInput& firstInput,
                               BusSimulation& second, const BusStepInput& secondInput,
                               double elapsedSeconds);
    // Called on the simulation thread immediately before each fixed step. Returning false
    // discards accumulated time and prevents either section of a paired step from advancing.
    // The guard must not recursively step or alter the timing or lifetime of either simulation.
    // Single-bus stepping in a shared world is rejected while any bus in that world is guarded.
    void setStepGuard(std::function<bool()> guard);
    // Reports whether the most recent attempted step was denied or its guard threw.
    bool isStepBlocked() const;
    static ArticulatedBusCoupling coupleRearSection(BusSimulation& front, BusSimulation& rear);
    void setFrozen(bool frozen);
    bool isFrozen() const;
    void setRoadWeather(const openbus::RoadWeatherConditions& conditions);
    void setPassengerMassPoints(const std::vector<BusPassengerMassPoint>& points);
    double totalMassKg() const;
    void updateVariables(openbus::scripting::Vehicle& variables, double throttle, double steering,
                         double brake, std::size_t axleIndexOffset = 0) const;
    double positionX() const;
    double positionY() const;
    double positionZ() const;
    void translateVertically(double meters);
    double yaw() const;
    double steeringAngle() const;
    std::array<double, 3> centerOfGravity() const;
    std::array<double, 3> outsideCameraCenter() const;
    BodyPose chassisPose() const;
    std::optional<double> groundHeightAtChassisOrigin() const;
    std::optional<BusCollisionEvent> consumeCollisionEvent();
    std::optional<double> heightAbovePoint(double x, double y, double z,
                                           double modelOffsetZ = 0.0) const;
    ChassisCollisionBox chassisCollisionBox() const;
    // Current ODE chassis and wheel geometry bounds in world coordinates, on the simulation
    // thread. Other articulated sections must be queried separately. These bounds do not cover
    // movement during the next step and cannot establish collision readiness by themselves.
    // Returns empty only when this section has no collision geometry; invalid bounds throw.
    std::optional<BusCollisionBounds> currentCollisionBounds() const;
    BodyPose wheelPose(std::size_t index) const;
    BodyPose wheelMountPose(std::size_t index) const;
    double wheelSteeringAngle(std::size_t index) const;
    double wheelRotation(std::size_t index) const;
    double wheelSuspensionCompression(std::size_t index) const;
    double wheelSuspensionSliderTravel(std::size_t index) const;
    double wheelRadius() const;
    double wheelRadius(std::size_t index) const;
    double wheelHalfWidth() const;
    double speed() const;
    std::array<double, 3> linearVelocity() const;
    double physicsHz() const;
    int lastStepCount() const;
    bool droppedTime() const;
    std::size_t axleCount() const;
    std::size_t wheelCount() const;
    const std::vector<RoadBump>& roadBumps() const;
    BusAxle axle(std::size_t index) const;
    double wheelLocalZ(std::size_t index) const;
    double simulationTime() const;

  private:
    static void validatePair(const BusSimulation& first, const BusSimulation& second);
    static bool tryStepTogether(BusSimulation& first, const BusStepInput& firstInput,
                                BusSimulation& second, const BusStepInput& secondInput);
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

class ArticulatedBusCoupling {
  public:
    ArticulatedBusCoupling(const ArticulatedBusCoupling&) = delete;
    ArticulatedBusCoupling& operator=(const ArticulatedBusCoupling&) = delete;
    ArticulatedBusCoupling(ArticulatedBusCoupling&& other) noexcept;
    ArticulatedBusCoupling& operator=(ArticulatedBusCoupling&& other) noexcept;
    ~ArticulatedBusCoupling();

  private:
    explicit ArticulatedBusCoupling(std::shared_ptr<ArticulatedBusCouplingState> state);
    std::shared_ptr<ArticulatedBusCouplingState> state_;
    friend class BusSimulation;
};
