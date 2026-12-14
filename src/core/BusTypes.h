#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

struct BusAxle {
    double position;
    double trackWidth;
    double maxWidth;
    double minWidth;
    double wheelDiameter;
    double springRate;
    double maxForce;
    double damperRate;
    bool steerable;
    bool driven;
    // Retained from vehicle configuration; current physics does not consume it.
    double inverseInertia = 0.002;
};

struct BusCouplingCharacter {
    double alphaDegrees = 0.0;
    double minimumBetaDegrees = 0.0;
    double maximumBetaDegrees = 0.0;
    int type = 0;
};

struct BusConfiguration {
    double mass;
    // When absent, physics retains the historical mass-scaled resistance fallback.
    std::optional<double> rollingResistanceForceNewtons;
    double length;
    double width;
    double bodyHalfLength;
    double bodyHalfWidth;
    double bodyHalfHeight;
    double wheelRadius;
    double wheelHalfWidth;
    double collisionLength;
    double collisionWidth;
    double collisionHeight;
    double collisionOffsetX;
    double collisionOffsetY;
    double collisionOffsetZ;
    std::array<double, 3> outsideCameraCenter = {};
    bool hasOutsideCameraCenter = false;
    std::array<double, 3> momentOfInertia = {};
    double centerOfGravityHeight;
    bool articulated;
    std::optional<std::array<double, 3>> frontCouplingPoint;
    std::optional<std::array<double, 3>> rearCouplingPoint;
    std::optional<BusCouplingCharacter> frontCouplingCharacter;
    std::vector<BusAxle> axles;
    double inverseMinimumTurnRadius = 0.0;
    std::optional<double> longitudinalRotationPoint;
    bool collisionEnabled = true;
    bool hasCollisionMesh = false;
    std::vector<double> collisionMeshVertices;
    std::vector<int> collisionMeshIndices;
};

enum class RoadFeatureType {
    Hump,
    Incline,
    Bridge,
    Barrier,
};

struct RoadBump {
    double centerX;
    double centerY;
    double length;
    double width;
    double height;
    RoadFeatureType type = RoadFeatureType::Hump;
    double flatLength = 0.0;
    double railHeight = 0.0;
    double railWidth = 0.0;
};

struct BodyPose {
    std::array<double, 3> position;
    std::array<double, 9> rotation;
};

struct VehiclePlacement {
    std::array<double, 3> position;
    double yawDegrees;
    double pitchDegrees = 0.0;
    double rollDegrees = 0.0;
};

struct TerrainCollisionGrid {
    int tileX = 0;
    int tileY = 0;
    double tileSizeMeters = 300.0;
    std::size_t intervals = 0;
    std::vector<float> heights;
};

struct CollisionSurface {
    std::optional<int> type;
    bool moisture = false;
    bool puddles = false;
    bool terrain = false;
};

struct StaticCollisionMesh {
    // World-space XYZ triples and zero-based triangle indices. The world retains these
    // buffers for the lifetime of the corresponding ODE trimesh.
    std::vector<double> vertices;
    std::vector<int> indices;
    std::vector<int> surfaceHeightMapIndices;
    // Empty when no triangle has surface metadata; otherwise one entry per triangle.
    std::vector<std::optional<CollisionSurface>> triangleSurfaces;
};

struct MapPoleCollision {
    int mapObjectId = 0;
    // Source placement tile, which may differ from the collider's streamed tile.
    int tileX = 0;
    int tileY = 0;
    std::array<double, 3> basePosition = {};
    std::array<double, 3> topPosition = {};
    double radiusMeters = 0.0;
    double resistanceRadiansPerTonneMeterPerSecond = 0.0;
    double breakAngleRadians = 0.0;
};

struct MapPoleState {
    int mapObjectId = 0;
    int tileX = 0;
    int tileY = 0;
    std::array<double, 3> basePosition = {};
    std::array<double, 3> topPosition = {};
    double radiusMeters = 0.0;
    std::array<double, 3> rotationAxis = {};
    double angleRadians = 0.0;
    bool touchingBus = false;
    bool broken = false;
};

struct ChassisCollisionBox {
    double length;
    double width;
    double height;
    double offsetX;
    double offsetY;
    double offsetZ;
    bool enabled = true;
    bool mesh = false;
};
using Axle = BusAxle;
using VehicleConfiguration = BusConfiguration;