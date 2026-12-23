#include "physics/BusSimulation.h"

#include "physics/BusConfiguration.h"
#include "physics/RoadFeatures.h"
#include "physics/RoadWeather.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Variables.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <cstdint>
#include <ode/ode.h>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace {
Logger simulationLog("Simulation");

constexpr dReal GRAVITY = -9.81;

constexpr dReal SUSP_REST = 0.35;
constexpr dReal SUSP_MAX_TRAVEL = 0.25;
constexpr dReal MINIMUM_CHASSIS_MASS = 1.0;
constexpr dReal TIRE_GRIP_LONG = 24000.0;
constexpr dReal LEGACY_ROLLING_RESIST_COEFFICIENT = 0.012;
constexpr dReal WHEEL_MASS = 180.0;
constexpr dReal KNUCKLE_MASS = 40.0;
constexpr dReal ROAD_FRICTION_COEFFICIENT = 0.85;
constexpr dReal TIRE_FRICTION_COEFFICIENT = 0.95;
constexpr dReal OMSI_INERTIA_SCALE = 1000.0;
constexpr dReal WHEELSPIN_SLIP_RATIO = 0.15;
constexpr dReal ARB_STIFFNESS_FRONT = 35000.0;
constexpr dReal ARB_STIFFNESS_REAR = 28000.0;
constexpr dReal BODY_ROLL_STIFFNESS = 600000.0;
constexpr dReal BODY_PITCH_STIFFNESS = 250000.0;
constexpr dReal BODY_ATTITUDE_DAMPING = 100000.0;
constexpr dReal MAX_CHASSIS_ANGULAR_SPEED = 2.0;
constexpr dReal STOP_LATERAL_DAMPING = 90000.0;
constexpr dReal STOP_YAW_DAMPING = 300000.0;
constexpr dReal MAX_STEER_ANGLE = 0.45;
constexpr dReal STEER_SPEED = 100;
constexpr dReal STEERING_MAX_TORQUE = 10000.0;
constexpr dReal STEERING_POSITION_GAIN = 20.0;
constexpr dReal STEERING_RATE_DAMPING = 0.8;
constexpr dReal STEERING_MAX_RATE = 20.0;
constexpr dReal MAX_BRAKE_FORCE = 32000.0;
constexpr dReal YAW_DAMPING = 180000.0;
constexpr dReal AERO_CD = 0.65;
constexpr dReal AERO_FRONT_AREA = 7.90;
constexpr dReal AIR_DENSITY = 1.225;
constexpr dReal ENGINE_IDLE_RPM = 650.0;
constexpr dReal ENGINE_RATED_RPM = 1900.0;
constexpr dReal ENGINE_REDLINE = 2300.0;
constexpr dReal PEAK_TORQUE = 1650.0;
constexpr dReal FINAL_DRIVE = 5.13;
constexpr dReal DRIVETRAIN_EFF = 0.85;
constexpr int NUM_GEARS = 6;
constexpr std::array<dReal, NUM_GEARS> GEAR_RATIOS = {4.171, 2.340, 1.521, 1.143, 0.867, 0.686};
constexpr dReal UPSHIFT_RPM = 1900.0;
constexpr dReal DOWNSHIFT_RPM = 950.0;
constexpr dReal SHIFT_LOCKOUT = 0.0;
constexpr dReal PI = 3.14159265358979323846;
constexpr dReal MAX_FRAME_SECONDS = 0.25;
constexpr int WHEEL_CONTACT_CANDIDATES = 32;
constexpr int WHEEL_CONTACT_LIMIT = 8;
constexpr int OTHER_CONTACT_LIMIT = 4;
bool hasValidMomentOfInertia(const BusConfiguration& configuration) {
    return std::all_of(configuration.momentOfInertia.begin(), configuration.momentOfInertia.end(),
                       [](double value) { return std::isfinite(value) && value > 0.0; });
}

std::array<dReal, 3> configuredOdeInertia(const BusConfiguration& configuration) {
    return {static_cast<dReal>(configuration.momentOfInertia[1] * OMSI_INERTIA_SCALE),
            static_cast<dReal>(configuration.momentOfInertia[0] * OMSI_INERTIA_SCALE),
            static_cast<dReal>(configuration.momentOfInertia[2] * OMSI_INERTIA_SCALE)};
}

int checkedOdeCount(std::size_t count, const char* label) {
    if (!std::in_range<int>(count)) {
        throw std::runtime_error(std::string(label) + " exceeds ODE's integer limit");
    }
    return static_cast<int>(count);
}

} // namespace

class ArticulatedBusCouplingState {
  public:
    explicit ArticulatedBusCouplingState(dJointID joint) : joint_(joint) {}

    ~ArticulatedBusCouplingState() {
        destroy();
    }

    void destroy() noexcept {
        if (joint_ != nullptr) {
            dJointDestroy(joint_);
            joint_ = nullptr;
        }
    }

    void setJoint(dJointID joint) {
        joint_ = joint;
    }

  private:
    dJointID joint_ = nullptr;
};

struct BusSimulation::Impl {
    struct PairCollisionContext {
        Impl* first;
        Impl* second;
    };

    struct CollisionPairCounters {
        std::uint64_t calls = 0;
        std::uint64_t hits = 0;
    };

    struct CollisionProfileCounters {
        std::uint64_t callbackPairs = 0;
        std::uint64_t filteredPairs = 0;
        std::uint64_t narrowphaseCalls = 0;
        std::uint64_t contacts = 0;
        std::uint64_t contactJoints = 0;
        CollisionPairCounters wheelStatic;
        CollisionPairCounters chassisStatic;
        CollisionPairCounters wheelPole;
        CollisionPairCounters chassisPole;
        CollisionPairCounters other;
    };

    struct Corner {
        dReal x;
        dReal y;
        dReal wheelRadius;
        dReal springCompression = 0.0;
        dReal verticalVelocity = 0.0;
        dReal animationSuspension = 0.0;
        dReal suspensionSliderZero = 0.0;
        dBodyID suspensionBody = nullptr;
        dBodyID steeringBody = nullptr;
        dBodyID wheelBody = nullptr;
        dGeomID wheelGeom = nullptr;
        dJointID suspensionJoint = nullptr;
        dJointID steeringJoint = nullptr;
        dJointID wheelJoint = nullptr;
        dReal wheelOmega = 0.0;
        dReal wheelRotation = 0.0;
        dReal previousWheelHingeAngle = 0.0;
        dReal wheelSurfaceSpeed = 0.0;
        dReal pointLongitudinalSpeed = 0.0;
        dReal longitudinalSlipRatio = 0.0;
        dReal normalLoad = 0.0;
        dReal longitudinalForce = 0.0;
        dReal lateralForce = 0.0;
        dReal frictionUtilization = 0.0;
        dReal driveTorque = 0.0;
        dReal brakeTorque = 0.0;
        dReal brakeForce = 0.0;
        std::uint64_t collisionCalls = 0;
        std::uint64_t collisionHits = 0;
        std::uint64_t collisionContactPoints = 0;
        dReal maximumCollisionDepth = 0.0;
        dReal totalCollisionDepth = 0.0;
        std::array<dReal, 3> deepestCollisionPosition = {};
        dReal deepestCollisionNormalZ = 0.0;
        bool wheelspin = false;
        bool skid = false;
    };

    struct PassengerMassBody {
        std::size_t seatIndex = 0;
        double massKg = 0.0;
        std::array<double, 3> localPosition = {};
        dBodyID body = nullptr;
        dJointID joint = nullptr;
    };

    World& world;
    dBodyID chassis = nullptr;
    std::unordered_set<dGeomID> wheelGeometries;
    dGeomID chassisGeom = nullptr;
    WheelStaticContactSettings wheelStaticContact;
    openbus::RoadWeatherConditions roadConditions;
    BusConfiguration configuration;
    VehiclePlacement placement;
    std::vector<Corner> corners;
    dTriMeshDataID chassisCollisionMeshData = nullptr;
    std::vector<PassengerMassBody> passengerMassBodies;
    double fixedStep = 0.0;
    int maxCatchUpSteps;
    double accumulator = 0.0;
    double steeringAngle = 0.0;
    dReal maxSteerAngle = MAX_STEER_ANGLE;
    int currentGear = 0;
    double shiftTimer = 0.0;
    int lastSteps = 0;
    bool dropped = false;
    bool dropReported = false;
    bool frozen = false;
    std::shared_ptr<std::function<bool()>> stepGuard;
    bool stepBlocked = false;
    double simulationTime = 0.0;
    CollisionProfileCounters collisionProfileCounters;
    std::chrono::steady_clock::time_point collisionProfileWindowStart;
    bool collisionProfileWindowStarted = false;
    bool chassisCollisionActive = false;
    bool chassisCollisionDetectedThisStep = false;
    double chassisCollisionStepEnergy = 0.0;
    BusCollisionEvent chassisCollisionStepEvent = {};
    std::optional<BusCollisionEvent> pendingCollisionEvent;
    std::weak_ptr<ArticulatedBusCouplingState> articulatedCoupling;

    dReal totalMassKg() const {
        dReal mass = static_cast<dReal>(configuration.mass);
        for (const PassengerMassBody& passenger : passengerMassBodies) {
            mass += static_cast<dReal>(passenger.massKg);
        }
        return mass;
    }

    void rebuildChassisMass() {
        if (chassis == nullptr) {
            return;
        }
        const dReal componentMass = corners.size() * (WHEEL_MASS + 2.0 * KNUCKLE_MASS);
        const dReal baseChassisMass = configuration.mass - componentMass;
        dMass chassisMass;
        dMassSetBoxTotal(&chassisMass, baseChassisMass, configuration.collisionLength,
                         configuration.collisionWidth, configuration.collisionHeight);
        if (hasValidMomentOfInertia(configuration)) {
            const std::array<dReal, 3> configuredInertia = configuredOdeInertia(configuration);
            chassisMass.I[0] = std::max(chassisMass.I[0], configuredInertia[0]);
            chassisMass.I[5] = std::max(chassisMass.I[5], configuredInertia[1]);
            chassisMass.I[10] = std::max(chassisMass.I[10], configuredInertia[2]);
        }
        dBodySetMass(chassis, &chassisMass);
    }

    void setPassengerMassPoints(const std::vector<BusPassengerMassPoint>& points) {
        std::unordered_set<std::size_t> seatIndices;
        double totalPassengerMassKg = 0.0;
        for (const BusPassengerMassPoint& point : points) {
            if (!std::isfinite(point.massKg) || point.massKg <= 0.0 ||
                !std::all_of(point.localPosition.begin(), point.localPosition.end(),
                             [](double value) { return std::isfinite(value); })) {
                throw std::invalid_argument("Passenger mass points must have finite positions and "
                                            "positive finite masses");
            }
            totalPassengerMassKg += point.massKg;
            if (!std::isfinite(totalPassengerMassKg)) {
                throw std::invalid_argument("Total passenger mass must be finite");
            }
            if (!seatIndices.insert(point.seatIndex).second) {
                throw std::invalid_argument("Passenger mass points must have unique seat indices");
            }
        }
        if (points.size() == passengerMassBodies.size() &&
            std::equal(points.begin(), points.end(), passengerMassBodies.begin(),
                       [](const BusPassengerMassPoint& point, const PassengerMassBody& passenger) {
                           return point.seatIndex == passenger.seatIndex &&
                                  point.massKg == passenger.massKg &&
                                  point.localPosition == passenger.localPosition;
                       })) {
            return;
        }

        std::vector<PassengerMassBody> replacement;
        replacement.reserve(points.size());
        try {
            for (const BusPassengerMassPoint& point : points) {
                PassengerMassBody passenger;
                passenger.seatIndex = point.seatIndex;
                passenger.massKg = point.massKg;
                passenger.localPosition = point.localPosition;
                passenger.body = dBodyCreate(world.physicsWorld());
                if (passenger.body == nullptr) {
                    throw std::runtime_error("Unable to create passenger mass body");
                }
                dMass bodyMass;
                dMassSetBoxTotal(&bodyMass, static_cast<dReal>(point.massKg), 0.4, 0.4, 0.7);
                dBodySetMass(passenger.body, &bodyMass);
                dVector3 worldPosition;
                dBodyGetRelPointPos(chassis, static_cast<dReal>(point.localPosition[0]),
                                    static_cast<dReal>(point.localPosition[1]),
                                    static_cast<dReal>(point.localPosition[2]), worldPosition);
                dBodySetPosition(passenger.body, worldPosition[0], worldPosition[1],
                                 worldPosition[2]);
                dBodySetRotation(passenger.body, dBodyGetRotation(chassis));
                passenger.joint = dJointCreateFixed(world.physicsWorld(), nullptr);
                if (passenger.joint == nullptr) {
                    dBodyDestroy(passenger.body);
                    passenger.body = nullptr;
                    throw std::runtime_error("Unable to create passenger mass joint");
                }
                dJointAttach(passenger.joint, chassis, passenger.body);
                dJointSetFixed(passenger.joint);
                replacement.push_back(passenger);
            }
        } catch (...) {
            for (PassengerMassBody& passenger : replacement) {
                if (passenger.joint != nullptr) {
                    dJointDestroy(passenger.joint);
                }
                if (passenger.body != nullptr) {
                    dBodyDestroy(passenger.body);
                }
            }
            throw;
        }

        for (PassengerMassBody& passenger : passengerMassBodies) {
            if (passenger.joint != nullptr) {
                dJointDestroy(passenger.joint);
            }
            if (passenger.body != nullptr) {
                dBodyDestroy(passenger.body);
            }
        }
        passengerMassBodies = std::move(replacement);
    }

    void recordChassisCollision(const dContactGeom& contact) {
        const bool firstContactThisStep = !chassisCollisionDetectedThisStep;
        chassisCollisionDetectedThisStep = true;
        dVector3 pointVelocity = {};
        dBodyGetPointVel(chassis, contact.pos[0], contact.pos[1], contact.pos[2], pointVelocity);
        const double normalSpeed = pointVelocity[0] * contact.normal[0] +
                                   pointVelocity[1] * contact.normal[1] +
                                   pointVelocity[2] * contact.normal[2];
        const double energy = 0.5 * totalMassKg() * normalSpeed * normalSpeed;
        if (!firstContactThisStep && energy <= chassisCollisionStepEnergy) {
            return;
        }
        chassisCollisionStepEnergy = energy;
        const dReal* bodyPosition = dBodyGetPosition(chassis);
        const dReal* rotation = dBodyGetRotation(chassis);
        const double dx = contact.pos[0] - bodyPosition[0];
        const double dy = contact.pos[1] - bodyPosition[1];
        const double dz = contact.pos[2] - bodyPosition[2];
        chassisCollisionStepEvent = {{rotation[0] * dx + rotation[4] * dy + rotation[8] * dz,
                                      rotation[1] * dx + rotation[5] * dy + rotation[9] * dz,
                                      rotation[2] * dx + rotation[6] * dy + rotation[10] * dz +
                                          configuration.centerOfGravityHeight},
                                     energy};
    }

    dReal suspensionAnchorZ(std::size_t index) const {
        return corners[index].wheelRadius + SUSP_REST - configuration.centerOfGravityHeight;
    }

    ~Impl() {
        if (const std::shared_ptr<ArticulatedBusCouplingState> coupling =
                articulatedCoupling.lock()) {
            coupling->destroy();
        }
        for (PassengerMassBody& passenger : passengerMassBodies) {
            if (passenger.joint) {
                dJointDestroy(passenger.joint);
            }
            if (passenger.body) {
                dBodyDestroy(passenger.body);
            }
        }
        if (chassisGeom) {
            dGeomDestroy(chassisGeom);
            chassisGeom = nullptr;
        }
        if (chassisCollisionMeshData) {
            dGeomTriMeshDataDestroy(chassisCollisionMeshData);
            chassisCollisionMeshData = nullptr;
        }
        for (Corner& corner : corners) {
            if (corner.wheelGeom) {
                dGeomDestroy(corner.wheelGeom);
            }
            if (corner.suspensionBody) {
                dBodyDestroy(corner.suspensionBody);
            }
            if (corner.steeringBody) {
                dBodyDestroy(corner.steeringBody);
            }
            if (corner.wheelBody) {
                dBodyDestroy(corner.wheelBody);
            }
        }
        if (chassis) {
            dBodyDestroy(chassis);
        }
    }

    bool ownsGeometry(dGeomID geometry) const {
        return chassisGeom == geometry || wheelGeometries.contains(geometry);
    }

    static void processCollisionPair(Impl* simulation, dGeomID first, dGeomID second) {
        const bool profileRecording = openbus::rendering::IsRecording();
        if (profileRecording) {
            ++simulation->collisionProfileCounters.callbackPairs;
        }
        World& world = simulation->world;
        const bool firstHasBody = dGeomGetBody(first) != nullptr;
        const bool secondHasBody = dGeomGetBody(second) != nullptr;
        const bool firstIsPole = world.isMapPoleGeometry(first);
        const bool secondIsPole = world.isMapPoleGeometry(second);
        const bool isPoleContact = firstIsPole || secondIsPole;
        // Kinematic poles are moved by the impact model, not by contact joints
        // with static scenery or other poles.
        if ((firstIsPole && (!secondHasBody || secondIsPole)) ||
            (secondIsPole && (!firstHasBody || firstIsPole)) || (!firstHasBody && !secondHasBody) ||
            (firstHasBody && secondHasBody && !isPoleContact)) {
            if (profileRecording) {
                ++simulation->collisionProfileCounters.filteredPairs;
            }
            return;
        }
        const bool firstIsWheel = simulation->wheelGeometries.contains(first);
        const bool secondIsWheel = simulation->wheelGeometries.contains(second);
        const bool firstIsChassis = dGeomGetBody(first) == simulation->chassis;
        const bool secondIsChassis = dGeomGetBody(second) == simulation->chassis;
        const bool isWheelStaticContact =
            (firstIsWheel && !secondHasBody) || (secondIsWheel && !firstHasBody);
        dContact contacts[WHEEL_CONTACT_CANDIDATES] = {};
        int count = 0;
        {
            openbus::rendering::TraceScope narrowphase("physics",
                                                       "BusSimulation::nearCallback.dCollide");
            count = dCollide(first, second,
                             isWheelStaticContact ? WHEEL_CONTACT_CANDIDATES : OTHER_CONTACT_LIMIT,
                             &contacts[0].geom, sizeof(dContact));
        }
        if (isWheelStaticContact && count > WHEEL_CONTACT_LIMIT) {
            // Dense meshes can fill a small ODE contact buffer before it reaches
            // the deepest triangles beneath the tire.
            std::partial_sort(
                contacts, contacts + WHEEL_CONTACT_LIMIT, contacts + count,
                [](const dContact& a, const dContact& b) { return a.geom.depth > b.geom.depth; });
            count = WHEEL_CONTACT_LIMIT;
        }
        if (profileRecording) {
            CollisionProfileCounters& counters = simulation->collisionProfileCounters;
            ++counters.narrowphaseCalls;
            counters.contacts += static_cast<std::uint64_t>(count);
            CollisionPairCounters* pair = &counters.other;
            if (isPoleContact && (firstIsWheel || secondIsWheel)) {
                pair = &counters.wheelPole;
            } else if (isPoleContact && (firstIsChassis || secondIsChassis)) {
                pair = &counters.chassisPole;
            } else if (isWheelStaticContact) {
                pair = &counters.wheelStatic;
                const dGeomID wheelGeometry = firstIsWheel ? first : second;
                for (Corner& corner : simulation->corners) {
                    if (corner.wheelGeom != wheelGeometry) {
                        continue;
                    }
                    ++corner.collisionCalls;
                    corner.collisionHits += count > 0 ? 1U : 0U;
                    corner.collisionContactPoints += static_cast<std::uint64_t>(count);
                    for (int index = 0; index < count; ++index) {
                        const dReal depth = contacts[index].geom.depth;
                        if (depth > corner.maximumCollisionDepth) {
                            corner.maximumCollisionDepth = depth;
                            std::copy_n(contacts[index].geom.pos,
                                        corner.deepestCollisionPosition.size(),
                                        corner.deepestCollisionPosition.begin());
                            corner.deepestCollisionNormalZ =
                                std::abs(contacts[index].geom.normal[2]);
                        }
                        corner.totalCollisionDepth += depth;
                    }
                    break;
                }
            } else if ((firstIsChassis && !secondHasBody) || (secondIsChassis && !firstHasBody)) {
                pair = &counters.chassisStatic;
            }
            ++pair->calls;
            pair->hits += count > 0 ? 1 : 0;
        }
        if (count > 0 && firstIsChassis != secondIsChassis) {
            for (int index = 0; index < count; ++index) {
                simulation->recordChassisCollision(contacts[index].geom);
            }
        }
        {
            openbus::rendering::TraceScope contactCreation(
                "physics", "BusSimulation::nearCallback.createContactJoints");
            for (int index = 0; index < count; ++index) {
                if (firstIsPole && secondHasBody && !secondIsPole) {
                    world.recordMapPoleContact(first);
                } else if (secondIsPole && firstHasBody && !firstIsPole) {
                    world.recordMapPoleContact(second);
                }
                if (firstIsPole && dGeomGetBody(second) == simulation->chassis) {
                    world.recordMapPoleImpact(first, simulation->chassis, contacts[index].geom);
                } else if (secondIsPole && dGeomGetBody(first) == simulation->chassis) {
                    world.recordMapPoleImpact(second, simulation->chassis, contacts[index].geom);
                }
                contacts[index].surface.mode = dContactSoftERP | dContactSoftCFM | dContactApprox1;
                contacts[index].surface.mu = ROAD_FRICTION_COEFFICIENT;
                if (isWheelStaticContact) {
                    contacts[index].surface.mu = TIRE_FRICTION_COEFFICIENT;
                    const dContactGeom& geom = contacts[index].geom;
                    const auto surface = simulation->wheelGeometries.contains(geom.g1)
                                             ? world.collisionSurface(geom.g2, geom.side2)
                                             : world.collisionSurface(geom.g1, geom.side1);
                    contacts[index].surface.mu *= openbus::physics::roadWeatherFrictionMultiplier(
                        surface, simulation->roadConditions);
                }
                contacts[index].surface.soft_erp =
                    isWheelStaticContact ? simulation->wheelStaticContact.erp : 0.8;
                contacts[index].surface.soft_cfm =
                    isWheelStaticContact ? simulation->wheelStaticContact.cfm : 1e-6;
                const dJointID contact = dJointCreateContact(
                    world.physicsWorld(), world.contactGroup(), &contacts[index]);
                dJointAttach(contact, dGeomGetBody(first), dGeomGetBody(second));
                if (profileRecording) {
                    ++simulation->collisionProfileCounters.contactJoints;
                }
            }
        }
    }

    static void nearCallback(void* context, dGeomID first, dGeomID second) {
        processCollisionPair(static_cast<Impl*>(context), first, second);
    }

    static void pairNearCallback(void* context, dGeomID first, dGeomID second) {
        auto* pair = static_cast<PairCollisionContext*>(context);
        const bool firstOwnedByFront = pair->first->ownsGeometry(first);
        const bool secondOwnedByFront = pair->first->ownsGeometry(second);
        const bool firstOwnedByRear = pair->second->ownsGeometry(first);
        const bool secondOwnedByRear = pair->second->ownsGeometry(second);
        const bool crossesSections =
            (firstOwnedByFront && secondOwnedByRear) || (firstOwnedByRear && secondOwnedByFront);
        if (crossesSections) {
            return;
        }

        Impl* simulation = firstOwnedByFront || secondOwnedByFront ? pair->first
                           : firstOwnedByRear || secondOwnedByRear ? pair->second
                                                                   : nullptr;
        if (simulation != nullptr) {
            processCollisionPair(simulation, first, second);
        }
    }

    void logCollisionProfileIfDue() {
        const bool profileRecording = openbus::rendering::IsRecording();
        if (!profileRecording) {
            collisionProfileCounters = {};
            collisionProfileWindowStarted = false;
            for (Corner& corner : corners) {
                corner.collisionCalls = 0;
                corner.collisionHits = 0;
                corner.collisionContactPoints = 0;
                corner.maximumCollisionDepth = 0.0;
                corner.totalCollisionDepth = 0.0;
                corner.deepestCollisionPosition = {};
                corner.deepestCollisionNormalZ = 0.0;
            }
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (!collisionProfileWindowStarted) {
            collisionProfileWindowStart = now;
            collisionProfileWindowStarted = true;
            return;
        }
        const double elapsedSeconds =
            std::chrono::duration<double>(now - collisionProfileWindowStart).count();
        if (elapsedSeconds < 2.0) {
            return;
        }
        const auto pairSummary = [](const char* label, const CollisionPairCounters& pair) {
            return std::string(label) + "=" + std::to_string(pair.calls) + " calls/" +
                   std::to_string(pair.hits) + " hits";
        };
        std::string wheelSummary;
        for (std::size_t index = 0; index < corners.size(); ++index) {
            const Corner& corner = corners[index];
            if (!wheelSummary.empty()) {
                wheelSummary += ", ";
            }
            const double averageDepth =
                corner.collisionContactPoints == 0
                    ? 0.0
                    : corner.totalCollisionDepth /
                          static_cast<double>(corner.collisionContactPoints);
            const std::array<double, 3> deepestPosition =
                world.toWorldCoordinates(corner.deepestCollisionPosition);
            const dReal* wheelPosition = dBodyGetPosition(corner.wheelBody);
            const std::array<double, 3> wheelWorldPosition =
                world.toWorldCoordinates({wheelPosition[0], wheelPosition[1], wheelPosition[2]});
            constexpr double radiansPerSecondToRpm = 60.0 / (2.0 * PI);
            wheelSummary +=
                "wheel" + std::to_string(index) + "=" + std::to_string(corner.collisionCalls) +
                " calls/" + std::to_string(corner.collisionHits) + " hits/" +
                std::to_string(corner.collisionContactPoints) + " contacts, max/avg depth=" +
                std::to_string(corner.maximumCollisionDepth * 1000.0) + "/" +
                std::to_string(averageDepth * 1000.0) + " mm at (" +
                std::to_string(deepestPosition[0]) + "," + std::to_string(deepestPosition[1]) +
                "," + std::to_string(deepestPosition[2]) +
                "), |normal.z|=" + std::to_string(corner.deepestCollisionNormalZ) +
                ", rpm=" + std::to_string(corner.wheelOmega * radiansPerSecondToRpm) +
                ", suspension=" + std::to_string(corner.springCompression) +
                " m, verticalSpeed=" + std::to_string(corner.verticalVelocity) +
                " m/s, brake=" + std::to_string(corner.brakeForce) +
                " N, steering=" + std::to_string(dJointGetHingeAngle(corner.steeringJoint)) +
                " rad, wheelPos=(" + std::to_string(wheelWorldPosition[0]) + "," +
                std::to_string(wheelWorldPosition[1]) + "," +
                std::to_string(wheelWorldPosition[2]) + ")";
        }
        simulationLog.Log(
            LogLevel::Info,
            "Physics wheel/collision profile (" + std::to_string(elapsedSeconds) +
                " s): callback pairs=" + std::to_string(collisionProfileCounters.callbackPairs) +
                ", filtered pairs=" + std::to_string(collisionProfileCounters.filteredPairs) +
                ", dCollide calls=" + std::to_string(collisionProfileCounters.narrowphaseCalls) +
                ", contacts=" + std::to_string(collisionProfileCounters.contacts) +
                ", contact joints=" + std::to_string(collisionProfileCounters.contactJoints) +
                "; " + pairSummary("wheel-static", collisionProfileCounters.wheelStatic) + ", " +
                pairSummary("chassis-static", collisionProfileCounters.chassisStatic) + ", " +
                pairSummary("wheel-pole", collisionProfileCounters.wheelPole) + ", " +
                pairSummary("chassis-pole", collisionProfileCounters.chassisPole) + ", " +
                pairSummary("other", collisionProfileCounters.other) +
                (wheelSummary.empty() ? "" : "; " + wheelSummary));
        collisionProfileCounters = {};
        for (Corner& corner : corners) {
            corner.collisionCalls = 0;
            corner.collisionHits = 0;
            corner.collisionContactPoints = 0;
            corner.maximumCollisionDepth = 0.0;
            corner.totalCollisionDepth = 0.0;
            corner.deepestCollisionPosition = {};
            corner.deepestCollisionNormalZ = 0.0;
        }
        collisionProfileWindowStart = now;
    }

    Impl(World& simulationWorld, BusConfiguration vehicle, VehiclePlacement vehiclePlacement,
         double physicsHz, int catchUpSteps, WheelStaticContactSettings wheelContact)
        : world(simulationWorld), wheelStaticContact(wheelContact),
          configuration(std::move(vehicle)), placement(vehiclePlacement),
          maxCatchUpSteps(catchUpSteps) {
        openbus::rendering::TraceScope initializeTrace("physics", "BusSimulation::Impl.initialize");
        if (!std::isfinite(physicsHz) || physicsHz <= 0.0 || catchUpSteps <= 0) {
            simulationLog.Error("Invalid physics timing configuration");
            throw std::invalid_argument(
                "Physics rate must be finite and positive, and catch-up steps must be positive");
        }
        const double candidateFixedStep = 1.0 / physicsHz;
        if (!std::isfinite(candidateFixedStep) || candidateFixedStep <= 0.0) {
            simulationLog.Error("Physics rate produced an invalid fixed step");
            throw std::invalid_argument(
                "Physics rate is outside the representable fixed-step range");
        }
        fixedStep = candidateFixedStep;
        if (!std::isfinite(wheelStaticContact.erp) || wheelStaticContact.erp < 0.0 ||
            wheelStaticContact.erp > 1.0 || !std::isfinite(wheelStaticContact.cfm) ||
            wheelStaticContact.cfm < 0.0) {
            throw std::invalid_argument("Wheel-to-static contact settings are invalid");
        }
        if (configuration.axles.empty()) {
            simulationLog.Error("Bus configuration has no axles");
            throw std::invalid_argument("A bus must define at least one axle");
        }
        if (configuration.rollingResistanceForceNewtons.has_value() &&
            (!std::isfinite(*configuration.rollingResistanceForceNewtons) ||
             *configuration.rollingResistanceForceNewtons < 0.0)) {
            simulationLog.Error("Invalid rolling-resistance force");
            throw std::invalid_argument("Rolling-resistance force must be finite and non-negative");
        }
        if (configuration.longitudinalRotationPoint.has_value() &&
            !std::isfinite(*configuration.longitudinalRotationPoint)) {
            throw std::invalid_argument("Longitudinal rotation point must be finite");
        }
        if (configuration.inverseMinimumTurnRadius > 0.0) {
            const auto steeringAxle =
                std::find_if(configuration.axles.begin(), configuration.axles.end(),
                             [](const BusAxle& axle) { return axle.steerable; });
            if (steeringAxle != configuration.axles.end()) {
                double wheelbase = 0.0;
                for (const BusAxle& axle : configuration.axles) {
                    if (!axle.steerable) {
                        wheelbase =
                            std::max(wheelbase, std::abs(steeringAxle->position - axle.position));
                    }
                }
                if (wheelbase > 0.0) {
                    if (configuration.longitudinalRotationPoint.has_value()) {
                        const double steeringSpan =
                            std::max(1.0, std::abs(steeringAxle->position -
                                                   *configuration.longitudinalRotationPoint));
                        constexpr double minimumSteerAngle = 10.0 * PI / 180.0;
                        constexpr double maximumSteerAngle = 60.0 * PI / 180.0;
                        maxSteerAngle = std::clamp(
                            std::atan(configuration.inverseMinimumTurnRadius * steeringSpan),
                            minimumSteerAngle, maximumSteerAngle);
                    } else {
                        maxSteerAngle =
                            std::atan(configuration.inverseMinimumTurnRadius * wheelbase);
                    }
                }
            }
        }
        for (const BusAxle& axle : configuration.axles) {
            if (axle.trackWidth <= 0.0 || std::abs(axle.position) > configuration.bodyHalfLength) {
                simulationLog.Error("Bus axle geometry is outside the chassis");
                throw std::invalid_argument("Bus axle geometry is outside the chassis");
            }
            const dReal wheelCenterOffset = axle.trackWidth * 0.5 - configuration.wheelHalfWidth;
            if (wheelCenterOffset <= 0.0) {
                simulationLog.Error("Bus axle width is too small for configured wheel width");
                throw std::invalid_argument("Bus axle width must exceed wheel width");
            }
            corners.push_back({axle.position, wheelCenterOffset, axle.wheelDiameter * 0.5});
            corners.push_back({axle.position, -wheelCenterOffset, axle.wheelDiameter * 0.5});
        }
        const dReal componentMass = corners.size() * (WHEEL_MASS + 2.0 * KNUCKLE_MASS);
        const dReal minimumMass = componentMass + MINIMUM_CHASSIS_MASS;
        if (configuration.mass < minimumMass) {
            simulationLog.Warning("Configured bus mass is below the physics minimum; using " +
                                  std::to_string(minimumMass) + " kg");
            configuration.mass = minimumMass;
        }
        openbus::rendering::TraceScope vehiclePhysicsTrace(
            "physics", "BusSimulation::Impl.initialize.vehiclePhysics");
        chassis = dBodyCreate(world.physicsWorld());
        const dReal chassisMass =
            configuration.mass - corners.size() * (WHEEL_MASS + 2.0 * KNUCKLE_MASS);
        if (chassisMass <= 0.0) {
            simulationLog.Error("Bus mass is too low for configured wheel and suspension masses");
            throw std::invalid_argument("Bus mass must exceed wheel and suspension masses");
        }
        rebuildChassisMass();
        const dReal placementYaw = static_cast<dReal>(placement.yawDegrees * PI / 180.0);
        dMatrix3 placementRotation;
        dRFromAxisAndAngle(placementRotation, 0.0, 0.0, 1.0, placementYaw);
        const std::array<double, 3> physicsPlacement =
            world.toPhysicsCoordinates(placement.position);
        dBodySetPosition(chassis, physicsPlacement[0], physicsPlacement[1],
                         placement.position[2] + configuration.centerOfGravityHeight);
        dBodySetRotation(chassis, placementRotation);
        if (configuration.collisionEnabled && configuration.hasCollisionMesh) {
            if (configuration.collisionMeshVertices.empty() ||
                configuration.collisionMeshVertices.size() % 3 != 0 ||
                configuration.collisionMeshIndices.empty() ||
                configuration.collisionMeshIndices.size() % 3 != 0) {
                throw std::invalid_argument("Bus collision mesh has invalid vertex/index buffers");
            }
            chassisCollisionMeshData = dGeomTriMeshDataCreate();
            if (!chassisCollisionMeshData) {
                throw std::runtime_error("Failed to create bus collision mesh data");
            }
            dGeomTriMeshDataBuildDouble(
                chassisCollisionMeshData, configuration.collisionMeshVertices.data(),
                3 * sizeof(double),
                checkedOdeCount(configuration.collisionMeshVertices.size() / 3, "vertex count"),
                configuration.collisionMeshIndices.data(),
                checkedOdeCount(configuration.collisionMeshIndices.size(), "index count"),
                3 * sizeof(int));
            chassisGeom = dCreateTriMesh(world.collisionSpace(), chassisCollisionMeshData, nullptr,
                                         nullptr, nullptr);
            if (!chassisGeom) {
                dGeomTriMeshDataDestroy(chassisCollisionMeshData);
                chassisCollisionMeshData = nullptr;
                throw std::runtime_error("Failed to create bus collision mesh geometry");
            }
            dGeomSetBody(chassisGeom, chassis);
            // Mesh vertices use the visible model's origin; the ODE body origin
            // is at the configured centre of gravity.
            dGeomSetOffsetPosition(chassisGeom, 0.0, 0.0, -configuration.centerOfGravityHeight);
        } else if (configuration.collisionEnabled) {
            chassisGeom = dCreateBox(world.collisionSpace(), configuration.collisionLength,
                                     configuration.collisionWidth, configuration.collisionHeight);
            dGeomSetBody(chassisGeom, chassis);
            dGeomSetOffsetPosition(chassisGeom, configuration.collisionOffsetX,
                                   configuration.collisionOffsetY, configuration.collisionOffsetZ);
        }
        dBodySetAutoDisableFlag(chassis, 0);
        dBodySetMaxAngularSpeed(chassis, MAX_CHASSIS_ANGULAR_SPEED);

        dMass knuckleMass;
        dMassSetSphereTotal(&knuckleMass, KNUCKLE_MASS, 0.1);
        for (std::size_t index = 0; index < corners.size(); ++index) {
            Corner& corner = corners[index];
            const std::size_t axleIndex = index / 2;
            dMass wheelMass;
            dMassSetCylinderTotal(&wheelMass, WHEEL_MASS, 3, corner.wheelRadius,
                                  configuration.wheelHalfWidth * 2.0);
            const dReal wheelLocalZ = suspensionAnchorZ(index) - SUSP_REST;
            corner.suspensionBody = dBodyCreate(world.physicsWorld());
            corner.steeringBody = dBodyCreate(world.physicsWorld());
            corner.wheelBody = dBodyCreate(world.physicsWorld());
            dBodySetMass(corner.suspensionBody, &knuckleMass);
            dBodySetMass(corner.steeringBody, &knuckleMass);
            dBodySetMass(corner.wheelBody, &wheelMass);
            dBodySetAutoDisableFlag(corner.suspensionBody, 0);
            dBodySetAutoDisableFlag(corner.steeringBody, 0);
            dBodySetAutoDisableFlag(corner.wheelBody, 0);
            dBodySetRotation(corner.suspensionBody, placementRotation);
            dBodySetRotation(corner.steeringBody, placementRotation);

            const dReal localX = configuration.axles[axleIndex].position;
            const dReal localY = corner.y;
            const dReal worldX =
                physicsPlacement[0] + placementRotation[0] * localX + placementRotation[1] * localY;
            const dReal worldY =
                physicsPlacement[1] + placementRotation[4] * localX + placementRotation[5] * localY;
            const dReal worldZ = dBodyGetPosition(chassis)[2] + wheelLocalZ;
            dBodySetPosition(corner.suspensionBody, worldX, worldY, worldZ);
            dBodySetPosition(corner.steeringBody, worldX, worldY, worldZ);
            dBodySetPosition(corner.wheelBody, worldX, worldY, worldZ);

            dMatrix3 localWheelRotation;
            dRFromAxisAndAngle(localWheelRotation, 1.0, 0.0, 0.0, -PI * 0.5);
            dMatrix3 wheelRotation = {};
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    for (int inner = 0; inner < 3; ++inner) {
                        wheelRotation[row * 4 + column] += placementRotation[row * 4 + inner] *
                                                           localWheelRotation[inner * 4 + column];
                    }
                }
            }
            dBodySetRotation(corner.wheelBody, wheelRotation);

            corner.wheelGeom = dCreateCylinder(world.collisionSpace(), corner.wheelRadius,
                                               configuration.wheelHalfWidth * 2.0);
            dGeomSetBody(corner.wheelGeom, corner.wheelBody);
            wheelGeometries.insert(corner.wheelGeom);

            corner.suspensionJoint = dJointCreateSlider(world.physicsWorld(), nullptr);
            dJointAttach(corner.suspensionJoint, chassis, corner.suspensionBody);
            dJointSetSliderAxis(corner.suspensionJoint, 0.0, 0.0, 1.0);
            const dReal sliderCenter = dJointGetSliderPosition(corner.suspensionJoint);
            corner.suspensionSliderZero = sliderCenter;
            dJointSetSliderParam(corner.suspensionJoint, dParamLoStop,
                                 sliderCenter - SUSP_MAX_TRAVEL);
            dJointSetSliderParam(corner.suspensionJoint, dParamHiStop,
                                 sliderCenter + SUSP_MAX_TRAVEL);

            corner.steeringJoint = dJointCreateHinge(world.physicsWorld(), nullptr);
            dJointAttach(corner.steeringJoint, corner.suspensionBody, corner.steeringBody);
            dJointSetHingeAnchor(corner.steeringJoint, worldX, worldY, worldZ);
            dJointSetHingeAxis(corner.steeringJoint, 0.0, 0.0, 1.0);
            const bool steerable = configuration.axles[axleIndex].steerable;
            dJointSetHingeParam(corner.steeringJoint, dParamLoStop,
                                steerable ? -maxSteerAngle : 0.0);
            dJointSetHingeParam(corner.steeringJoint, dParamHiStop,
                                steerable ? maxSteerAngle : 0.0);

            corner.wheelJoint = dJointCreateHinge(world.physicsWorld(), nullptr);
            dJointAttach(corner.wheelJoint, corner.steeringBody, corner.wheelBody);
            dJointSetHingeAnchor(corner.wheelJoint, worldX, worldY, worldZ);
            dJointSetHingeAxis(corner.wheelJoint, placementRotation[1], placementRotation[5], 0.0);
        }
        simulationLog.Log("Initialized ODE bus with " + std::to_string(configuration.axles.size()) +
                          " axles and " + std::to_string(corners.size()) + " wheels");
    }

    void refreshWheelTelemetry() {
        openbus::rendering::TraceScope trace("physics", "BusSimulation::refreshWheelTelemetry");
        const dReal* chassisPosition = dBodyGetPosition(chassis);
        const dReal* chassisRotation = dBodyGetRotation(chassis);
        const dReal* chassisVelocity = dBodyGetLinearVel(chassis);
        const dReal* chassisAngularVelocity = dBodyGetAngularVel(chassis);
        for (std::size_t index = 0; index < corners.size(); ++index) {
            Corner& corner = corners[index];
            const dReal localZ = suspensionAnchorZ(index);
            const dReal* wheelPosition = dBodyGetPosition(corner.wheelBody);
            const dReal wheelOffsetX = wheelPosition[0] - chassisPosition[0];
            const dReal wheelOffsetY = wheelPosition[1] - chassisPosition[1];
            const dReal wheelOffsetZ = wheelPosition[2] - chassisPosition[2];
            const dReal wheelLocalZ = chassisRotation[2] * wheelOffsetX +
                                      chassisRotation[6] * wheelOffsetY +
                                      chassisRotation[10] * wheelOffsetZ;
            const dReal anchorLocalZ = localZ;
            const dReal* wheelVelocity = dBodyGetLinearVel(corner.wheelBody);
            const dReal wheelLocalVelocityZ = chassisRotation[2] * wheelVelocity[0] +
                                              chassisRotation[6] * wheelVelocity[1] +
                                              chassisRotation[10] * wheelVelocity[2];
            const dReal localAngularX = chassisRotation[0] * chassisAngularVelocity[0] +
                                        chassisRotation[4] * chassisAngularVelocity[1] +
                                        chassisRotation[8] * chassisAngularVelocity[2];
            const dReal localAngularY = chassisRotation[1] * chassisAngularVelocity[0] +
                                        chassisRotation[5] * chassisAngularVelocity[1] +
                                        chassisRotation[9] * chassisAngularVelocity[2];
            const dReal anchorLocalVelocityZ = chassisRotation[2] * chassisVelocity[0] +
                                               chassisRotation[6] * chassisVelocity[1] +
                                               chassisRotation[10] * chassisVelocity[2] +
                                               localAngularX * corner.y - localAngularY * corner.x;
            const dReal projectedCompression = SUSP_REST - (anchorLocalZ - wheelLocalZ);
            corner.springCompression = std::clamp(projectedCompression, 0.0, SUSP_MAX_TRAVEL);
            corner.verticalVelocity = wheelLocalVelocityZ - anchorLocalVelocityZ;
            // The authored wheel CFG's origin_rot_y -90 frame turns positive
            // anim_trans into downward render-Z, opposite ODE's positive
            // compression/upward wheel displacement.
            corner.animationSuspension =
                std::isfinite(projectedCompression)
                    ? std::clamp(-projectedCompression, -SUSP_MAX_TRAVEL, SUSP_MAX_TRAVEL)
                    : 0.0;
            const dReal wheelHingeAngle = dJointGetHingeAngle(corner.wheelJoint);
            corner.wheelRotation -=
                std::remainder(wheelHingeAngle - corner.previousWheelHingeAngle, 2.0 * PI);
            corner.previousWheelHingeAngle = wheelHingeAngle;
            // Wheel telemetry follows the same forward-positive sign as wheelRotation.
            corner.wheelOmega = -dJointGetHingeAngleRate(corner.wheelJoint);
            corner.wheelSurfaceSpeed = corner.wheelOmega * corner.wheelRadius;

            const dReal* steeringRotation = dBodyGetRotation(corner.steeringBody);
            const dReal forwardX = steeringRotation[0];
            const dReal forwardY = steeringRotation[4];
            const dReal forwardZ = steeringRotation[8];
            const dReal lateralX = steeringRotation[1];
            const dReal lateralY = steeringRotation[5];
            const dReal lateralZ = steeringRotation[9];
            corner.pointLongitudinalSpeed = wheelVelocity[0] * forwardX +
                                            wheelVelocity[1] * forwardY +
                                            wheelVelocity[2] * forwardZ;
            const dReal lateralSpeed = wheelVelocity[0] * lateralX + wheelVelocity[1] * lateralY +
                                       wheelVelocity[2] * lateralZ;
            const dReal slipDenominator = std::max(
                {1.0, std::abs(corner.pointLongitudinalSpeed), std::abs(corner.wheelSurfaceSpeed)});
            corner.longitudinalSlipRatio =
                (corner.wheelSurfaceSpeed - corner.pointLongitudinalSpeed) / slipDenominator;
            const dReal forceLimit = std::min(TIRE_GRIP_LONG, corner.normalLoad);
            corner.frictionUtilization =
                forceLimit > 0.0 ? std::min(std::abs(corner.longitudinalForce) / forceLimit, 1.0)
                                 : 0.0;
            corner.wheelspin = std::abs(corner.longitudinalSlipRatio) > WHEELSPIN_SLIP_RATIO &&
                               std::abs(corner.driveTorque) > 1.0;
            corner.skid = std::abs(corner.longitudinalSlipRatio) > WHEELSPIN_SLIP_RATIO ||
                          std::abs(lateralSpeed) > 0.75;
        }
    }

    void applyCornerForces(double driveCommand, double steering,
                           const std::vector<double>& wheelBrakeForces,
                           const std::vector<double>& wheelSpringFactors, bool scriptDriven) {
        openbus::rendering::TraceScope trace("physics", "BusSimulation::applyCornerForces");
        refreshWheelTelemetry();
        const dReal* velocity = dBodyGetLinearVel(chassis);
        const dReal* rotation = dBodyGetRotation(chassis);
        const dReal longitudinalSpeed = rotation[0] * velocity[0] + rotation[4] * velocity[1];
        const dReal lateralSpeed = rotation[1] * velocity[0] + rotation[5] * velocity[1];
        const dReal* angularVelocity = dBodyGetAngularVel(chassis);
        const dReal yawRate = rotation[2] * angularVelocity[0] + rotation[6] * angularVelocity[1] +
                              rotation[10] * angularVelocity[2];
        const dReal steerTarget =
            std::clamp(static_cast<dReal>(steering), -1.0, 1.0) * maxSteerAngle;
        const dReal maxSteerDelta = STEER_SPEED * static_cast<dReal>(fixedStep);
        steeringAngle += std::clamp(steerTarget - steeringAngle, -maxSteerDelta, maxSteerDelta);

        dReal driveTorque = static_cast<dReal>(driveCommand);
        if (!scriptDriven) {
            const dReal engineWheelRadius = [&] {
                for (std::size_t axleIndex = 0; axleIndex < configuration.axles.size();
                     ++axleIndex) {
                    if (configuration.axles[axleIndex].driven) {
                        return corners[axleIndex * 2].wheelRadius;
                    }
                }
                return corners.front().wheelRadius;
            }();
            const dReal wheelRpm =
                std::abs(longitudinalSpeed) / (2.0 * PI * engineWheelRadius) * 60.0;
            const dReal ratio = GEAR_RATIOS[currentGear] * FINAL_DRIVE;
            const dReal engineRpm = std::clamp(wheelRpm * ratio, ENGINE_IDLE_RPM, ENGINE_REDLINE);
            if (shiftTimer <= 0.0 && engineRpm > UPSHIFT_RPM && currentGear + 1 < NUM_GEARS) {
                ++currentGear;
                shiftTimer = SHIFT_LOCKOUT;
                simulationLog.Debug("Upshifted to gear " + std::to_string(currentGear + 1));
            } else if (shiftTimer <= 0.0 && engineRpm < DOWNSHIFT_RPM && currentGear > 0) {
                --currentGear;
                shiftTimer = SHIFT_LOCKOUT;
                simulationLog.Debug("Downshifted to gear " + std::to_string(currentGear + 1));
            }
            shiftTimer = std::max(0.0, shiftTimer - fixedStep);

            const dReal torqueFactor = std::clamp(1.0 - std::abs(engineRpm - ENGINE_RATED_RPM) /
                                                            (ENGINE_REDLINE - ENGINE_IDLE_RPM),
                                                  0.35, 1.0);
            const dReal engineTorque = PEAK_TORQUE * torqueFactor;
            const dReal throttleValue = std::clamp(static_cast<dReal>(driveCommand), -1.0, 1.0);
            driveTorque = throttleValue * engineTorque * ratio * DRIVETRAIN_EFF;
        }
        bool brakesApplied = false;
        for (const double force : wheelBrakeForces) {
            brakesApplied = brakesApplied || (std::isfinite(force) && force > 1.0);
        }
        if (brakesApplied) {
            driveTorque = 0.0;
        }
        std::size_t drivenAxles = 0;
        for (const BusAxle& axle : configuration.axles) {
            drivenAxles += axle.driven ? 1U : 0U;
        }
        std::vector<dReal> compression(corners.size());
        for (std::size_t index = 0; index < corners.size(); ++index) {
            compression[index] = corners[index].springCompression;
        }

        for (std::size_t index = 0; index < corners.size(); ++index) {
            const std::size_t axleIndex = index / 2;
            const bool front = configuration.axles[axleIndex].steerable;
            const dReal antiRoll = axleIndex == 0 ? ARB_STIFFNESS_FRONT : ARB_STIFFNESS_REAR;
            const BusAxle& axle = configuration.axles[axleIndex];
            const dReal configuredSpringFactor = index < wheelSpringFactors.size()
                                                     ? static_cast<dReal>(wheelSpringFactors[index])
                                                     : 1.0;
            const dReal springFactor = std::isfinite(configuredSpringFactor)
                                           ? std::clamp(configuredSpringFactor, 0.0, 10.0)
                                           : 1.0;
            const dReal springForce = compression[index] * axle.springRate * springFactor +
                                      corners[index].verticalVelocity * axle.damperRate;
            const dReal antiRollForce = antiRoll * (compression[index ^ 1] - compression[index]);
            const dReal supportForce = std::max(0.0, springForce + antiRollForce);
            dBodyAddForce(corners[index].suspensionBody, 0.0, 0.0, -supportForce);
            dBodyAddForceAtRelPos(chassis, 0.0, 0.0, supportForce, corners[index].x,
                                  corners[index].y, suspensionAnchorZ(index));
            corners[index].normalLoad = supportForce;

            const dReal targetSteering = front ? steeringAngle : 0.0;
            const dReal currentSteering = dJointGetHingeAngle(corners[index].steeringJoint);
            const dReal steeringRate = dJointGetHingeAngleRate(corners[index].steeringJoint);
            dJointSetHingeParam(
                corners[index].steeringJoint, dParamVel,
                std::clamp((targetSteering - currentSteering) * STEERING_POSITION_GAIN -
                               steeringRate * STEERING_RATE_DAMPING,
                           -STEERING_MAX_RATE, STEERING_MAX_RATE));
            dJointSetHingeParam(corners[index].steeringJoint, dParamFMax, STEERING_MAX_TORQUE);

            const dReal requestedDriveTorquePerWheel =
                configuration.axles[axleIndex].driven && drivenAxles > 0
                    ? driveTorque / (2.0 * drivenAxles)
                    : 0.0;
            const dReal staticWheelLoad =
                totalMassKg() * std::abs(GRAVITY) / static_cast<dReal>(corners.size());
            const dReal effectiveNormalLoad = std::max(supportForce, staticWheelLoad);
            const dReal tireForceLimit =
                std::min(TIRE_GRIP_LONG, effectiveNormalLoad) * TIRE_FRICTION_COEFFICIENT;
            const dReal driveTorqueLimit = tireForceLimit * corners[index].wheelRadius;
            const dReal driveTorquePerWheel =
                std::copysign(std::min(std::abs(requestedDriveTorquePerWheel), driveTorqueLimit),
                              requestedDriveTorquePerWheel);
            const dReal wheelBrakeForce =
                index < wheelBrakeForces.size() && std::isfinite(wheelBrakeForces[index])
                    ? std::max(0.0, static_cast<dReal>(wheelBrakeForces[index]))
                    : 0.0;
            const dReal brakeCapacity = wheelBrakeForce * corners[index].wheelRadius;
            const dReal stoppingTorque = 0.5 * WHEEL_MASS * corners[index].wheelRadius *
                                         corners[index].wheelRadius *
                                         std::abs(corners[index].wheelOmega) / fixedStep;
            const dReal brakeTorque = std::abs(corners[index].wheelOmega) > 1e-6
                                          ? -std::copysign(std::min(brakeCapacity, stoppingTorque),
                                                           corners[index].wheelOmega)
                                          : 0.0;
            // A bounded zero-speed hinge motor can hold the wheel at rest; a
            // speed-scaled torque would vanish precisely when the bus stops.
            dJointSetHingeParam(corners[index].wheelJoint, dParamVel, 0.0);
            dJointSetHingeParam(corners[index].wheelJoint, dParamFMax, brakeCapacity);
            corners[index].driveTorque = driveTorquePerWheel;
            corners[index].brakeTorque = brakeTorque;
            corners[index].brakeForce = wheelBrakeForce;
            corners[index].longitudinalForce =
                (driveTorquePerWheel + brakeTorque) / corners[index].wheelRadius;
            corners[index].lateralForce = 0.0;
            dBodyAddRelTorque(corners[index].wheelBody, 0.0, 0.0, driveTorquePerWheel);

            if (configuration.axles[axleIndex].driven) {
                const dReal tractionForce = driveTorquePerWheel / corners[index].wheelRadius;
                dBodyAddRelForce(chassis, tractionForce, 0.0, 0.0);
            }
        }

        const dReal drag = -0.5 * AIR_DENSITY * AERO_CD * AERO_FRONT_AREA * longitudinalSpeed *
                           std::abs(longitudinalSpeed);
        const dReal rollingMagnitude =
            configuration.rollingResistanceForceNewtons.has_value()
                ? static_cast<dReal>(*configuration.rollingResistanceForceNewtons)
                : LEGACY_ROLLING_RESIST_COEFFICIENT * totalMassKg() * std::abs(GRAVITY);
        const dReal rolling =
            std::abs(longitudinalSpeed) > 0.01
                ? -std::min(rollingMagnitude,
                            totalMassKg() * std::abs(longitudinalSpeed) / fixedStep) *
                      (longitudinalSpeed > 0.0 ? 1.0 : -1.0)
                : 0.0;
        dBodyAddRelForce(chassis, drag + rolling, 0.0, 0.0);
        dBodyAddRelTorque(chassis, 0.0, 0.0, -yawRate * YAW_DAMPING);
        if (brakesApplied && std::abs(longitudinalSpeed) < 1.0) {
            dBodyAddRelForce(chassis, 0.0, -lateralSpeed * STOP_LATERAL_DAMPING, 0.0);
            dBodyAddRelTorque(chassis, 0.0, 0.0, -yawRate * STOP_YAW_DAMPING);
        }

        const dReal* chassisRotation = dBodyGetRotation(chassis);
        const dReal* chassisAngularVelocity = dBodyGetAngularVel(chassis);
        const dReal rollAngle = std::atan2(chassisRotation[9], chassisRotation[10]);
        const dReal pitchAngle =
            std::atan2(chassisRotation[2], std::sqrt(chassisRotation[0] * chassisRotation[0] +
                                                     chassisRotation[1] * chassisRotation[1]));
        const dReal localAngularX = chassisRotation[0] * chassisAngularVelocity[0] +
                                    chassisRotation[4] * chassisAngularVelocity[1] +
                                    chassisRotation[8] * chassisAngularVelocity[2];
        const dReal localAngularY = chassisRotation[1] * chassisAngularVelocity[0] +
                                    chassisRotation[5] * chassisAngularVelocity[1] +
                                    chassisRotation[9] * chassisAngularVelocity[2];
        dBodyAddRelTorque(chassis,
                          -std::clamp(rollAngle, -0.6, 0.6) * BODY_ROLL_STIFFNESS -
                              localAngularX * BODY_ATTITUDE_DAMPING,
                          -std::clamp(pitchAngle, -0.6, 0.6) * BODY_PITCH_STIFFNESS -
                              localAngularY * BODY_ATTITUDE_DAMPING,
                          0.0);
    }
    void prepareFixedUpdate(double driveCommand, double steering,
                            const std::vector<double>& wheelBrakeForces,
                            const std::vector<double>& wheelSpringFactors, bool scriptDriven) {
        if (!frozen) {
            applyCornerForces(driveCommand, steering, wheelBrakeForces, wheelSpringFactors,
                              scriptDriven);
            chassisCollisionDetectedThisStep = false;
            chassisCollisionStepEnergy = 0.0;
        }
    }

    void finishFixedUpdate() {
        if (!frozen) {
            if (chassisCollisionDetectedThisStep && !chassisCollisionActive &&
                !pendingCollisionEvent.has_value()) {
                pendingCollisionEvent = chassisCollisionStepEvent;
            }
            chassisCollisionActive = chassisCollisionDetectedThisStep;
            refreshWheelTelemetry();
        }
        // logCollisionProfileIfDue();
        simulationTime += fixedStep;
    }

    static bool permitStep(Impl& first, Impl* second = nullptr) {
        if (!first.stepGuard && (second == nullptr || !second->stepGuard)) {
            first.stepBlocked = false;
            if (second != nullptr) {
                second->stepBlocked = false;
            }
            return true;
        }
        const double firstElapsed = std::exchange(first.accumulator, 0.0);
        const double secondElapsed =
            second != nullptr ? std::exchange(second->accumulator, 0.0) : 0.0;
        first.stepBlocked = true;
        if (second != nullptr) {
            second->stepBlocked = true;
        }
        const auto firstGuard = first.stepGuard;
        const auto secondGuard = second != nullptr ? second->stepGuard : nullptr;
        if ((firstGuard && !(*firstGuard)()) || (secondGuard && !(*secondGuard)())) {
            return false;
        }
        first.accumulator = firstElapsed;
        first.stepBlocked = false;
        if (second != nullptr) {
            second->accumulator = secondElapsed;
            second->stepBlocked = false;
        }
        return true;
    }

    void requireCoordinatedStep() const {
        if (world.busSimulationCount_ > 1 && world.guardedBusSimulationCount_ != 0) {
            throw std::invalid_argument("A guarded shared world requires coordinated bus stepping");
        }
    }

    bool fixedUpdate(double driveCommand, double steering,
                     const std::vector<double>& wheelBrakeForces,
                     const std::vector<double>& wheelSpringFactors, bool scriptDriven) {
        openbus::rendering::TraceScope trace("physics", "BusSimulation::fixedUpdate");
        requireCoordinatedStep();
        if (!permitStep(*this)) {
            return false;
        }
        prepareFixedUpdate(driveCommand, steering, wheelBrakeForces, wheelSpringFactors,
                           scriptDriven);
        if (!frozen) {
            world.collideAndStep(fixedStep, this, &nearCallback);
        }
        finishFixedUpdate();
        return true;
    }

    void update(double elapsedSeconds, double driveCommand, double steering,
                const std::vector<double>& wheelBrakeForces,
                const std::vector<double>& wheelSpringFactors, bool scriptDriven) {
        openbus::rendering::TraceScope trace("physics", "BusSimulation::update");
        if (!std::isfinite(elapsedSeconds)) {
            throw std::invalid_argument("Simulation elapsed time must be finite");
        }
        requireCoordinatedStep();
        accumulator += std::clamp(elapsedSeconds, 0.0, MAX_FRAME_SECONDS);
        lastSteps = 0;
        dropped = false;
        while (accumulator >= fixedStep && lastSteps < maxCatchUpSteps) {
            if (!fixedUpdate(driveCommand, steering, wheelBrakeForces, wheelSpringFactors,
                             scriptDriven)) {
                break;
            }
            accumulator -= fixedStep;
            ++lastSteps;
        }
        if (accumulator >= fixedStep) {
            dropped = true;
            const double remainder = std::fmod(accumulator, fixedStep);
            const double droppedSeconds = accumulator - remainder;
            if (!dropReported) {
                simulationLog.Warning(
                    "Dropped accumulated simulation time after exceeding catch-up "
                    "limit. Dropped seconds: " +
                    std::to_string(droppedSeconds));
                dropReported = true;
            }
            accumulator = remainder;
        } else {
            dropReported = false;
        }
    }
};

BusSimulation::BusSimulation(World& world, BusConfiguration configuration,
                             VehiclePlacement placement, double physicsHz, int maxCatchUpSteps,
                             WheelStaticContactSettings wheelStaticContact)
    : impl_(std::make_unique<Impl>(world, std::move(configuration), placement, physicsHz,
                                   maxCatchUpSteps, wheelStaticContact)) {
    impl_->world.registerBusSimulation();
    simulationLog.Log("Bus simulation started at " + std::to_string(physicsHz) + " Hz");
}

BusSimulation::~BusSimulation() {
    if (impl_->stepGuard) {
        --impl_->world.guardedBusSimulationCount_;
    }
    impl_->world.unregisterBusSimulation();
    simulationLog.Log("Bus simulation stopped at " + std::to_string(impl_->simulationTime) +
                      " seconds");
}

void BusSimulation::validatePair(const BusSimulation& first, const BusSimulation& second) {
    if (&first == &second) {
        throw std::invalid_argument("A bus simulation cannot be stepped together with itself");
    }
    if (&first.impl_->world != &second.impl_->world) {
        throw std::invalid_argument("Articulated bus simulations must share one physics world");
    }
    if (first.impl_->fixedStep != second.impl_->fixedStep ||
        first.impl_->maxCatchUpSteps != second.impl_->maxCatchUpSteps) {
        throw std::invalid_argument(
            "Articulated bus simulations must use the same fixed-step settings");
    }
    if (first.impl_->frozen != second.impl_->frozen) {
        throw std::invalid_argument("Articulated bus simulations must share frozen state");
    }
}

ArticulatedBusCoupling BusSimulation::coupleRearSection(BusSimulation& front, BusSimulation& rear) {
    validatePair(front, rear);
    const BusConfiguration& frontConfiguration = front.impl_->configuration;
    const BusConfiguration& rearConfiguration = rear.impl_->configuration;
    if (!frontConfiguration.rearCouplingPoint.has_value() ||
        !rearConfiguration.frontCouplingPoint.has_value() ||
        !rearConfiguration.frontCouplingCharacter.has_value()) {
        throw std::invalid_argument(
            "Articulated coupling requires a front rear-point, rear front-point, and rear "
            "coupling character");
    }
    const BusCouplingCharacter& character = *rearConfiguration.frontCouplingCharacter;
    if (character.type != 1) {
        throw std::invalid_argument(
            "Only type 1 two-degree-of-freedom bus couplings are currently supported");
    }
    if (!std::isfinite(character.alphaDegrees) || character.alphaDegrees < 0.0 ||
        character.alphaDegrees > 180.0 || !std::isfinite(character.minimumBetaDegrees) ||
        !std::isfinite(character.maximumBetaDegrees) ||
        character.minimumBetaDegrees > character.maximumBetaDegrees ||
        character.minimumBetaDegrees < -90.0 || character.maximumBetaDegrees > 90.0 ||
        !std::all_of(frontConfiguration.rearCouplingPoint->begin(),
                     frontConfiguration.rearCouplingPoint->end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::all_of(rearConfiguration.frontCouplingPoint->begin(),
                     rearConfiguration.frontCouplingPoint->end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Articulated coupling contains invalid limits or anchors");
    }

    Impl& frontImpl = *front.impl_;
    Impl& rearImpl = *rear.impl_;
    if (!frontImpl.articulatedCoupling.expired() || !rearImpl.articulatedCoupling.expired()) {
        throw std::invalid_argument("A bus simulation already has an articulated coupling");
    }
    const dReal* frontPosition = dBodyGetPosition(frontImpl.chassis);
    const dReal* frontRotation = dBodyGetRotation(frontImpl.chassis);
    const auto& localAnchor = *frontConfiguration.rearCouplingPoint;
    const dReal anchorX =
        frontPosition[0] + frontRotation[0] * localAnchor[0] + frontRotation[1] * localAnchor[1] +
        frontRotation[2] * (localAnchor[2] - frontConfiguration.centerOfGravityHeight);
    const dReal anchorY =
        frontPosition[1] + frontRotation[4] * localAnchor[0] + frontRotation[5] * localAnchor[1] +
        frontRotation[6] * (localAnchor[2] - frontConfiguration.centerOfGravityHeight);
    const dReal anchorZ =
        frontPosition[2] + frontRotation[8] * localAnchor[0] + frontRotation[9] * localAnchor[1] +
        frontRotation[10] * (localAnchor[2] - frontConfiguration.centerOfGravityHeight);
    if (!std::isfinite(anchorX) || !std::isfinite(anchorY) || !std::isfinite(anchorZ)) {
        throw std::invalid_argument("Articulated coupling anchor is outside the finite range");
    }

    auto state = std::make_shared<ArticulatedBusCouplingState>(nullptr);
    dJointID joint = dJointCreateUniversal(frontImpl.world.physicsWorld(), nullptr);
    if (joint == nullptr) {
        throw std::runtime_error("Failed to create articulated bus coupling joint");
    }
    state->setJoint(joint);
    dJointAttach(joint, frontImpl.chassis, rearImpl.chassis);
    dJointSetUniversalAnchor(joint, anchorX, anchorY, anchorZ);
    // Type 1 uses alpha about world up and beta about the lead section's lateral axis.
    dJointSetUniversalAxis1(joint, 0.0, 0.0, 1.0);
    dJointSetUniversalAxis2(joint, frontRotation[0], frontRotation[4], frontRotation[8]);
    const dReal alphaLimit = character.alphaDegrees * PI / 180.0;
    dJointSetUniversalParam(joint, dParamLoStop, -alphaLimit);
    dJointSetUniversalParam(joint, dParamHiStop, alphaLimit);
    dJointSetUniversalParam(joint, dParamLoStop2, character.minimumBetaDegrees * PI / 180.0);
    dJointSetUniversalParam(joint, dParamHiStop2, character.maximumBetaDegrees * PI / 180.0);
    frontImpl.articulatedCoupling = state;
    rearImpl.articulatedCoupling = state;
    return ArticulatedBusCoupling(std::move(state));
}

ArticulatedBusCoupling::ArticulatedBusCoupling(std::shared_ptr<ArticulatedBusCouplingState> state)
    : state_(std::move(state)) {}

ArticulatedBusCoupling::ArticulatedBusCoupling(ArticulatedBusCoupling&& other) noexcept
    : state_(std::move(other.state_)) {}

ArticulatedBusCoupling& ArticulatedBusCoupling::operator=(ArticulatedBusCoupling&& other) noexcept {
    if (this != &other) {
        if (state_) {
            state_->destroy();
        }
        state_ = std::move(other.state_);
    }
    return *this;
}

ArticulatedBusCoupling::~ArticulatedBusCoupling() {
    if (state_) {
        state_->destroy();
    }
}

void BusSimulation::update(double elapsedSeconds, double throttle, double steering, double brake) {
    const double forcePerWheel = std::clamp(brake, 0.0, 1.0) * MAX_BRAKE_FORCE * 0.5;
    impl_->update(elapsedSeconds, throttle, steering,
                  std::vector<double>(impl_->corners.size(), forcePerWheel), {}, false);
}

void BusSimulation::updateWithWheelTorque(double elapsedSeconds, double wheelTorque,
                                          double steering, double brake) {
    const double forcePerWheel = std::clamp(brake, 0.0, 1.0) * MAX_BRAKE_FORCE * 0.5;
    impl_->update(elapsedSeconds, wheelTorque, steering,
                  std::vector<double>(impl_->corners.size(), forcePerWheel), {}, true);
}

void BusSimulation::updateWithWheelTorqueAndBrakeForces(
    double elapsedSeconds, double wheelTorque, double steering,
    const std::vector<double>& wheelBrakeForces, const std::vector<double>& wheelSpringFactors) {
    impl_->update(elapsedSeconds, wheelTorque, steering, wheelBrakeForces, wheelSpringFactors,
                  true);
}

void BusSimulation::step(double throttle, double steering, double brake) {
    const double forcePerWheel = std::clamp(brake, 0.0, 1.0) * MAX_BRAKE_FORCE * 0.5;
    impl_->fixedUpdate(throttle, steering,
                       std::vector<double>(impl_->corners.size(), forcePerWheel), {}, false);
}

void BusSimulation::stepWithWheelTorque(double wheelTorque, double steering, double brake) {
    const double forcePerWheel = std::clamp(brake, 0.0, 1.0) * MAX_BRAKE_FORCE * 0.5;
    impl_->fixedUpdate(wheelTorque, steering,
                       std::vector<double>(impl_->corners.size(), forcePerWheel), {}, true);
}

void BusSimulation::stepWithWheelTorqueAndBrakeForces(
    double wheelTorque, double steering, const std::vector<double>& wheelBrakeForces,
    const std::vector<double>& wheelSpringFactors) {
    impl_->fixedUpdate(wheelTorque, steering, wheelBrakeForces, wheelSpringFactors, true);
}

void BusSimulation::stepTogether(BusSimulation& first, const BusStepInput& firstInput,
                                 BusSimulation& second, const BusStepInput& secondInput) {
    tryStepTogether(first, firstInput, second, secondInput);
}

bool BusSimulation::tryStepTogether(BusSimulation& first, const BusStepInput& firstInput,
                                    BusSimulation& second, const BusStepInput& secondInput) {
    validatePair(first, second);
    if (first.impl_->world.busSimulationCount_ != 2) {
        throw std::invalid_argument(
            "Paired stepping requires exactly two bus simulations in the shared world");
    }

    Impl& firstImpl = *first.impl_;
    Impl& secondImpl = *second.impl_;
    if (!Impl::permitStep(firstImpl, &secondImpl)) {
        return false;
    }
    firstImpl.prepareFixedUpdate(firstInput.driveCommand, firstInput.steering,
                                 firstInput.wheelBrakeForces, firstInput.wheelSpringFactors,
                                 firstInput.scriptDriven);
    secondImpl.prepareFixedUpdate(secondInput.driveCommand, secondInput.steering,
                                  secondInput.wheelBrakeForces, secondInput.wheelSpringFactors,
                                  secondInput.scriptDriven);
    if (!firstImpl.frozen) {
        Impl::PairCollisionContext context{&firstImpl, &secondImpl};
        firstImpl.world.collideAndStep(firstImpl.fixedStep, &context, &Impl::pairNearCallback);
    }
    firstImpl.finishFixedUpdate();
    secondImpl.finishFixedUpdate();
    return true;
}

void BusSimulation::updateTogether(BusSimulation& first, const BusStepInput& firstInput,
                                   BusSimulation& second, const BusStepInput& secondInput,
                                   double elapsedSeconds) {
    validatePair(first, second);
    if (!std::isfinite(elapsedSeconds)) {
        throw std::invalid_argument("Articulated simulation elapsed time must be finite");
    }
    Impl& firstImpl = *first.impl_;
    Impl& secondImpl = *second.impl_;
    if (firstImpl.world.busSimulationCount_ != 2) {
        throw std::invalid_argument(
            "Paired stepping requires exactly two bus simulations in the shared world");
    }
    if (firstImpl.accumulator != secondImpl.accumulator) {
        throw std::invalid_argument(
            "Articulated bus simulations must have synchronized time accumulators");
    }

    const double elapsed = std::clamp(elapsedSeconds, 0.0, MAX_FRAME_SECONDS);
    firstImpl.accumulator += elapsed;
    secondImpl.accumulator += elapsed;
    firstImpl.lastSteps = 0;
    secondImpl.lastSteps = 0;
    firstImpl.dropped = false;
    secondImpl.dropped = false;
    while (firstImpl.accumulator >= firstImpl.fixedStep &&
           firstImpl.lastSteps < firstImpl.maxCatchUpSteps) {
        if (!tryStepTogether(first, firstInput, second, secondInput)) {
            break;
        }
        firstImpl.accumulator -= firstImpl.fixedStep;
        secondImpl.accumulator -= secondImpl.fixedStep;
        ++firstImpl.lastSteps;
        ++secondImpl.lastSteps;
    }
    if (firstImpl.accumulator >= firstImpl.fixedStep) {
        firstImpl.dropped = true;
        secondImpl.dropped = true;
        const double remainder = std::fmod(firstImpl.accumulator, firstImpl.fixedStep);
        const double droppedSeconds = firstImpl.accumulator - remainder;
        if (!firstImpl.dropReported || !secondImpl.dropReported) {
            simulationLog.Warning(
                "Dropped accumulated articulated simulation time after exceeding catch-up "
                "limit. Dropped seconds: " +
                std::to_string(droppedSeconds));
        }
        firstImpl.dropReported = true;
        secondImpl.dropReported = true;
        firstImpl.accumulator = remainder;
        secondImpl.accumulator = remainder;
    } else {
        firstImpl.dropReported = false;
        secondImpl.dropReported = false;
    }
}

void BusSimulation::setStepGuard(std::function<bool()> guard) {
    const bool hadGuard = static_cast<bool>(impl_->stepGuard);
    const bool hasGuard = static_cast<bool>(guard);
    auto next = hasGuard ? std::make_shared<std::function<bool()>>(std::move(guard)) : nullptr;
    impl_->stepGuard = std::move(next);
    if (!hadGuard && hasGuard) {
        ++impl_->world.guardedBusSimulationCount_;
    } else if (hadGuard && !hasGuard) {
        --impl_->world.guardedBusSimulationCount_;
    }
}

bool BusSimulation::isStepBlocked() const {
    return impl_->stepBlocked;
}

void BusSimulation::setFrozen(bool frozen) {
    if (impl_->frozen == frozen) {
        return;
    }
    impl_->frozen = frozen;
    impl_->accumulator = 0.0;
}

bool BusSimulation::isFrozen() const {
    return impl_->frozen;
}

void BusSimulation::setRoadWeather(const openbus::RoadWeatherConditions& conditions) {
    openbus::validateRoadWeatherConditions(conditions);
    impl_->roadConditions = conditions;
}

void BusSimulation::setPassengerMassPoints(const std::vector<BusPassengerMassPoint>& points) {
    impl_->setPassengerMassPoints(points);
}

double BusSimulation::totalMassKg() const {
    return impl_->totalMassKg();
}

void BusSimulation::updateVariables(openbus::scripting::Vehicle& variables, double throttle,
                                    double steering, double brake,
                                    std::size_t axleIndexOffset) const {
    variables.set("throttle", std::clamp(throttle, -1.0, 1.0));
    variables.set("brake", std::clamp(brake, 0.0, 1.0));
    const double groundSpeedKmh = speed() * 3.6;
    variables.set("steering", std::clamp(steering, -1.0, 1.0));
    variables.set("steeringangle", steeringAngle());
    // OMSI scripts expect wheel rotation speeds in rpm; ODE reports rad/s.
    constexpr double radiansPerSecondToRpm = 60.0 / (2.0 * PI);
    double drivenWheelSpeed = 0.0;
    double drivenWheelLinearSpeed = 0.0;
    std::size_t drivenWheelCount = 0;
    double totalBrakeForce = 0.0;
    for (std::size_t index = 0; index < impl_->corners.size(); ++index) {
        const std::size_t axleIndex = index / 2;
        const std::size_t variableAxleIndex = axleIndex + axleIndexOffset;
        const char* side = index % 2 == 0 ? "l" : "r";
        const std::string prefix = "_" + std::to_string(variableAxleIndex) + "_" + side;
        variables.set("wheel_rotation" + prefix, impl_->corners[index].wheelRotation);
        const double wheelSpeedRpm = impl_->corners[index].wheelOmega * radiansPerSecondToRpm;
        variables.set("wheel_rotationspeed" + prefix, wheelSpeedRpm);
        variables.set("axle_suspension" + prefix, impl_->corners[index].animationSuspension);
        variables.set("axle_steering_" + std::to_string(variableAxleIndex) + "_" + side,
                      dJointGetHingeAngle(impl_->corners[index].steeringJoint));
        variables.set("axle_brakeforce_actual" + prefix, impl_->corners[index].brakeForce);
        totalBrakeForce += impl_->corners[index].brakeForce;
        if (impl_->configuration.axles[axleIndex].driven) {
            drivenWheelSpeed += wheelSpeedRpm;
            drivenWheelLinearSpeed +=
                impl_->corners[index].wheelOmega * impl_->corners[index].wheelRadius;
            ++drivenWheelCount;
        }
    }
    const double wheelSpeedKmh =
        drivenWheelCount == 0
            ? 0.0
            : drivenWheelLinearSpeed / static_cast<double>(drivenWheelCount) * 3.6;
    variables.set("velocity", wheelSpeedKmh);
    variables.set("velocity_ground", groundSpeedKmh);
    variables.set("n_wheel", drivenWheelCount == 0
                                 ? 0.0
                                 : drivenWheelSpeed / static_cast<double>(drivenWheelCount));
    variables.set("brakeforce", totalBrakeForce);
}

double BusSimulation::positionX() const {
    return impl_->world.toWorldCoordinates({dBodyGetPosition(impl_->chassis)[0],
                                            dBodyGetPosition(impl_->chassis)[1],
                                            dBodyGetPosition(impl_->chassis)[2]})[0];
}

void BusSimulation::translateVertically(double meters) {
    if (!std::isfinite(meters)) {
        throw std::invalid_argument("Vertical translation must be finite");
    }
    const auto translateBody = [meters](dBodyID body) {
        const dReal* position = dBodyGetPosition(body);
        const dReal x = position[0];
        const dReal y = position[1];
        const dReal z = position[2] + static_cast<dReal>(meters);
        dBodySetPosition(body, x, y, z);
    };
    translateBody(impl_->chassis);
    for (const Impl::Corner& corner : impl_->corners) {
        translateBody(corner.suspensionBody);
        translateBody(corner.steeringBody);
        translateBody(corner.wheelBody);
    }
}

double BusSimulation::positionY() const {
    return impl_->world.toWorldCoordinates({dBodyGetPosition(impl_->chassis)[0],
                                            dBodyGetPosition(impl_->chassis)[1],
                                            dBodyGetPosition(impl_->chassis)[2]})[1];
}

double BusSimulation::positionZ() const {
    return impl_->world.toWorldCoordinates({dBodyGetPosition(impl_->chassis)[0],
                                            dBodyGetPosition(impl_->chassis)[1],
                                            dBodyGetPosition(impl_->chassis)[2]})[2];
}

double BusSimulation::yaw() const {
    const dReal* bodyRotation = dBodyGetRotation(impl_->chassis);
    return std::atan2(bodyRotation[4], bodyRotation[0]);
}

double BusSimulation::steeringAngle() const {
    return impl_->steeringAngle;
}

std::array<double, 3> BusSimulation::centerOfGravity() const {
    const dReal chassisMass =
        impl_->configuration.mass - impl_->corners.size() * (WHEEL_MASS + 2.0 * KNUCKLE_MASS);
    std::array<dReal, 3> center = {0.0, 0.0, 0.0};
    auto addBody = [&](dBodyID body, dReal bodyMass) {
        const dReal* position = dBodyGetPosition(body);
        center[0] += position[0] * bodyMass;
        center[1] += position[1] * bodyMass;
        center[2] += position[2] * bodyMass;
    };
    addBody(impl_->chassis, chassisMass);
    for (const auto& corner : impl_->corners) {
        addBody(corner.suspensionBody, KNUCKLE_MASS);
        addBody(corner.steeringBody, KNUCKLE_MASS);
        addBody(corner.wheelBody, WHEEL_MASS);
    }
    for (const auto& passenger : impl_->passengerMassBodies) {
        addBody(passenger.body, static_cast<dReal>(passenger.massKg));
    }
    const dReal inverseMass = 1.0 / impl_->totalMassKg();
    return impl_->world.toWorldCoordinates(
        {center[0] * inverseMass, center[1] * inverseMass, center[2] * inverseMass});
}

std::array<double, 3> BusSimulation::outsideCameraCenter() const {
    if (impl_->configuration.hasOutsideCameraCenter) {
        return impl_->configuration.outsideCameraCenter;
    }
    return {impl_->configuration.collisionOffsetX, impl_->configuration.collisionOffsetY,
            impl_->configuration.collisionOffsetZ};
}

BodyPose BusSimulation::chassisPose() const {
    const dReal* position = dBodyGetPosition(impl_->chassis);
    const dReal* rotation = dBodyGetRotation(impl_->chassis);
    return {impl_->world.toWorldCoordinates({position[0], position[1], position[2]}),
            {rotation[0], rotation[1], rotation[2], rotation[4], rotation[5], rotation[6],
             rotation[8], rotation[9], rotation[10]}};
}

std::optional<double> BusSimulation::groundHeightAtChassisOrigin() const {
    const BodyPose pose = chassisPose();
    const std::optional<double> distance =
        impl_->world.raycastStatic(pose.position, {0.0, 0.0, -1.0}, 1000.0);
    return distance ? std::optional<double>(pose.position[2] - *distance) : std::nullopt;
}

std::optional<BusCollisionEvent> BusSimulation::consumeCollisionEvent() {
    std::optional<BusCollisionEvent> event = std::move(impl_->pendingCollisionEvent);
    impl_->pendingCollisionEvent.reset();
    return event;
}

std::optional<double> BusSimulation::heightAbovePoint(double x, double y, double z,
                                                      double modelOffsetZ) const {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        !std::isfinite(modelOffsetZ)) {
        return std::nullopt;
    }
    const BodyPose pose = chassisPose();
    const std::array<double, 3> local = {
        x, y, z + modelOffsetZ - impl_->configuration.centerOfGravityHeight};
    const std::array<double, 3> worldPoint = {
        pose.position[0] + pose.rotation[0] * local[0] + pose.rotation[1] * local[1] +
            pose.rotation[2] * local[2],
        pose.position[1] + pose.rotation[3] * local[0] + pose.rotation[4] * local[1] +
            pose.rotation[5] * local[2],
        pose.position[2] + pose.rotation[6] * local[0] + pose.rotation[7] * local[1] +
            pose.rotation[8] * local[2]};
    return impl_->world.raycastStatic(worldPoint, {0.0, 0.0, -1.0}, 1000.0);
}

ChassisCollisionBox BusSimulation::chassisCollisionBox() const {
    return {impl_->configuration.collisionLength,
            impl_->configuration.collisionWidth,
            impl_->configuration.collisionHeight,
            impl_->configuration.collisionOffsetX,
            impl_->configuration.collisionOffsetY,
            impl_->configuration.collisionOffsetZ,
            impl_->configuration.collisionEnabled,
            impl_->configuration.hasCollisionMesh && impl_->configuration.collisionEnabled};
}

std::optional<BusCollisionBounds> BusSimulation::currentCollisionBounds() const {
    std::optional<BusCollisionBounds> result;
    const auto include = [&](dGeomID geometry) {
        if (geometry == nullptr) {
            return;
        }
        dReal odeBounds[6];
        dGeomGetAABB(geometry, odeBounds);
        const auto minimum =
            impl_->world.toWorldCoordinates({odeBounds[0], odeBounds[2], odeBounds[4]});
        const auto maximum =
            impl_->world.toWorldCoordinates({odeBounds[1], odeBounds[3], odeBounds[5]});
        BusCollisionBounds bounds;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            if (!std::isfinite(minimum[axis]) || !std::isfinite(maximum[axis]) ||
                minimum[axis] > maximum[axis]) {
                throw std::runtime_error("Bus collision geometry has invalid world bounds");
            }
            bounds.minimum[axis] =
                std::nextafter(minimum[axis], -std::numeric_limits<double>::infinity());
            bounds.maximum[axis] =
                std::nextafter(maximum[axis], std::numeric_limits<double>::infinity());
            if (!std::isfinite(bounds.minimum[axis]) || !std::isfinite(bounds.maximum[axis])) {
                throw std::runtime_error("Bus collision geometry world bounds overflow");
            }
        }
        if (!result) {
            result = bounds;
        } else {
            for (std::size_t axis = 0; axis < 3; ++axis) {
                result->minimum[axis] = std::min(result->minimum[axis], bounds.minimum[axis]);
                result->maximum[axis] = std::max(result->maximum[axis], bounds.maximum[axis]);
            }
        }
    };
    include(impl_->chassisGeom);
    for (const auto& corner : impl_->corners) {
        include(corner.wheelGeom);
    }
    return result;
}

BodyPose BusSimulation::wheelPose(std::size_t index) const {
    if (index >= impl_->corners.size()) {
        throw std::out_of_range("Wheel index is outside the bus configuration");
    }
    const dReal* position = dBodyGetPosition(impl_->corners[index].wheelBody);
    const dReal* rotation = dBodyGetRotation(impl_->corners[index].wheelBody);
    return {impl_->world.toWorldCoordinates({position[0], position[1], position[2]}),
            {rotation[0], rotation[1], rotation[2], rotation[4], rotation[5], rotation[6],
             rotation[8], rotation[9], rotation[10]}};
}

BodyPose BusSimulation::wheelMountPose(std::size_t index) const {
    if (index >= impl_->corners.size()) {
        throw std::out_of_range("Wheel index is outside the bus configuration");
    }
    const dReal* position = dBodyGetPosition(impl_->corners[index].wheelBody);
    const dReal* chassisRotation = dBodyGetRotation(impl_->chassis);
    // Wheel animation owns steering and rolling. ODE supplies only the physical
    // corner position, while the mesh keeps the chassis basis and fixed wheel basis.
    constexpr dReal fixedWheelRotation[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 0.0, 1.0},
        {0.0, -1.0, 0.0},
    };
    dReal rotation[3][3] = {};
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            for (int inner = 0; inner < 3; ++inner) {
                rotation[row][column] +=
                    chassisRotation[row * 4 + inner] * fixedWheelRotation[inner][column];
            }
        }
    }
    return {impl_->world.toWorldCoordinates({position[0], position[1], position[2]}),
            {rotation[0][0], rotation[0][1], rotation[0][2], rotation[1][0], rotation[1][1],
             rotation[1][2], rotation[2][0], rotation[2][1], rotation[2][2]}};
}

double BusSimulation::wheelSteeringAngle(std::size_t index) const {
    if (index >= impl_->corners.size()) {
        throw std::out_of_range("Wheel index is outside the bus configuration");
    }
    return dJointGetHingeAngle(impl_->corners[index].steeringJoint);
}

double BusSimulation::wheelRotation(std::size_t index) const {
    if (index >= impl_->corners.size()) {
        throw std::out_of_range("Wheel index is outside the bus configuration");
    }
    return impl_->corners[index].wheelRotation;
}

double BusSimulation::wheelSuspensionCompression(std::size_t index) const {
    if (index >= impl_->corners.size()) {
        throw std::out_of_range("Wheel index is outside the bus configuration");
    }
    return impl_->corners[index].springCompression;
}

double BusSimulation::wheelSuspensionSliderTravel(std::size_t index) const {
    if (index >= impl_->corners.size()) {
        throw std::out_of_range("Wheel index is outside the bus configuration");
    }
    const auto& corner = impl_->corners[index];
    return corner.suspensionSliderZero - dJointGetSliderPosition(corner.suspensionJoint);
}

double BusSimulation::wheelRadius() const {
    return impl_->configuration.wheelRadius;
}

double BusSimulation::wheelRadius(std::size_t index) const {
    if (index >= impl_->corners.size()) {
        throw std::out_of_range("Wheel index is outside the bus configuration");
    }
    return impl_->corners[index].wheelRadius;
}

double BusSimulation::wheelHalfWidth() const {
    return impl_->configuration.wheelHalfWidth;
}

double BusSimulation::speed() const {
    const dReal* velocity = dBodyGetLinearVel(impl_->chassis);
    return std::sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1]);
}

std::array<double, 3> BusSimulation::linearVelocity() const {
    const dReal* velocity = dBodyGetLinearVel(impl_->chassis);
    return {velocity[0], velocity[1], velocity[2]};
}

double BusSimulation::physicsHz() const {
    return 1.0 / impl_->fixedStep;
}

int BusSimulation::lastStepCount() const {
    return impl_->lastSteps;
}

bool BusSimulation::droppedTime() const {
    return impl_->dropped;
}

std::size_t BusSimulation::axleCount() const {
    return impl_->configuration.axles.size();
}

std::size_t BusSimulation::wheelCount() const {
    return impl_->corners.size();
}

const std::vector<RoadBump>& BusSimulation::roadBumps() const {
    return defaultRoadBumps();
}

BusAxle BusSimulation::axle(std::size_t index) const {
    if (index >= impl_->configuration.axles.size()) {
        throw std::out_of_range("Axle index is outside the bus configuration");
    }
    return impl_->configuration.axles[index];
}

double BusSimulation::wheelLocalZ(std::size_t index) const {
    if (index >= impl_->corners.size()) {
        throw std::out_of_range("Wheel index is outside the bus configuration");
    }
    return impl_->corners[index].wheelRadius - impl_->configuration.centerOfGravityHeight -
           SUSP_REST + impl_->corners[index].springCompression;
}

double BusSimulation::simulationTime() const {
    return impl_->simulationTime;
}