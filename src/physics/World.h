#pragma once

#include "core/BusTypes.h"

#include <ode/ode.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

class PreparedMapTileCollision {
  public:
    PreparedMapTileCollision();
    ~PreparedMapTileCollision();

    PreparedMapTileCollision(PreparedMapTileCollision&&) noexcept;
    PreparedMapTileCollision& operator=(PreparedMapTileCollision&&) noexcept;
    PreparedMapTileCollision(const PreparedMapTileCollision&) = delete;
    PreparedMapTileCollision& operator=(const PreparedMapTileCollision&) = delete;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    friend class World;
};

struct OnFootState {
    std::array<double, 3> feetPosition = {};
    double verticalVelocity = 0.0;
    bool grounded = false;
};

class World {
  public:
    explicit World(double groundPlaneZ = 0.0, std::vector<TerrainCollisionGrid> terrain = {},
                   std::vector<StaticCollisionMesh> staticCollision = {},
                   bool createDefaultGround = true);
    ~World();

    World(const World&) = delete;
    World& operator=(const World&) = delete;

    void updateOnFoot(OnFootState& state, double elapsedSeconds, double yawRadians, double forward,
                      double right, bool jump, double movementSpeedMultiplier = 1.0) const;
    std::optional<double> raycastStatic(const std::array<double, 3>& origin,
                                        const std::array<double, 3>& direction,
                                        double maxDistance) const;
    // Collision preparation may run on workers; ODE publication and removal require this
    // World's construction thread.
    void addMapTileCollision(int tileX, int tileY, std::optional<TerrainCollisionGrid> terrain,
                             std::vector<StaticCollisionMesh> staticCollision,
                             std::vector<MapPoleCollision> poles = {});
    void addMapTileTerrainCollision(int tileX, int tileY, TerrainCollisionGrid terrain);
    void addMapTileStaticCollision(int tileX, int tileY,
                                   std::vector<StaticCollisionMesh> staticCollision,
                                   std::vector<MapPoleCollision> poles = {});
    PreparedMapTileCollision
    prepareMapTileStaticCollision(std::vector<StaticCollisionMesh> staticCollision) const;
    void addMapTileCollisionPrepared(int tileX, int tileY,
                                     std::optional<TerrainCollisionGrid> terrain,
                                     PreparedMapTileCollision&& staticCollision,
                                     std::vector<MapPoleCollision> poles = {});
    void addMapTileStaticCollisionPrepared(int tileX, int tileY,
                                           PreparedMapTileCollision&& staticCollision,
                                           std::vector<MapPoleCollision> poles = {});
    void removeMapTileCollision(int tileX, int tileY);
    std::uint64_t collisionDebugRevision() const;
    std::size_t loadedMapCollisionTileCount() const;
    std::vector<StaticCollisionMesh> collisionDebugMeshes() const;
    std::vector<MapPoleState> mapPoleStates() const;
    std::array<double, 3> physicsOrigin() const;
    std::array<double, 3> toPhysicsCoordinates(const std::array<double, 3>& worldPosition) const;
    std::array<double, 3> toWorldCoordinates(const std::array<double, 3>& physicsPosition) const;

  public:
    struct Impl;
    dWorldID physicsWorld() const;
    dSpaceID collisionSpace() const;
    dJointGroupID contactGroup() const;
    std::optional<CollisionSurface> collisionSurface(dGeomID geometry, int triangle) const;
    bool isMapPoleGeometry(dGeomID geometry) const;
    void recordMapPoleContact(dGeomID geometry);
    void recordMapPoleImpact(dGeomID geometry, dBodyID vehicleBody, const dContactGeom& contact);
    void collideAndStep(dReal fixedStep, void* context, dNearCallback callback);

  private:
    std::unique_ptr<Impl> impl_;
    std::size_t busSimulationCount_ = 0;
    std::size_t guardedBusSimulationCount_ = 0;
    void registerBusSimulation();
    void unregisterBusSimulation() noexcept;
    friend class BusSimulation;
};
