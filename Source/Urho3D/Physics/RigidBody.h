// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Urho3D.h"

#include "Urho3D/IO/VectorBuffer.h"
#include "Urho3D/Scene/Component.h"

namespace JPH
{
class Body;
class Shape;
}

namespace Urho3D
{

class CollisionShape;
class Constraint;
class PhysicsWorld;

/// Rigid body collision event signaling mode.
enum CollisionEventMode
{
    COLLISION_NEVER = 0,
    COLLISION_ACTIVE,
    COLLISION_ALWAYS
};

/// What a body does in a fluid (ApplyBuoyancy).
enum BodyBuoyancy
{
    BUOYANCY_SUPER_FLOATER = 0,
    BUOYANCY_FLOATER,
    BUOYANCY_NEUTRAL,
    BUOYANCY_SINKER,
    BUOYANCY_SUPER_SINKER,
    /// Fluids leave it alone.
    BUOYANCY_NONE
};
/// Names of BodyBuoyancy, for an enum attribute.
extern URHO3D_API const char* bodyBuoyancyNames[];

/// Physics rigid body component.
class URHO3D_API RigidBody : public Component
{
    URHO3D_OBJECT(RigidBody, Component);

    friend class PhysicsWorld;

public:
    /// Construct.
    explicit RigidBody(Context* context);
    /// Destruct. Free the rigid body and geometries.
    ~RigidBody() override;
    /// Register object factory.
    /// @nobind
    static void RegisterObject(Context* context);

    /// Apply attribute changes that can not be applied immediately. Called after scene load or a network update.
    void ApplyAttributes() override;
    /// Handle enabled/disabled state change.
    void OnSetEnabled() override;
    /// Visualize the component as debug geometry.
    void DrawDebugGeometry(DebugRenderer* debug, bool depthTest) override;

    /// Set mass. Zero mass makes the body static.
    /// @property
    void SetMass(float mass);
    /// Set rigid body position in world space.
    /// @property
    void SetPosition(const Vector3& position);
    /// Set rigid body rotation in world space.
    /// @property
    void SetRotation(const Quaternion& rotation);
    /// Set rigid body position and rotation in world space as an atomic operation.
    void SetTransform(const Vector3& position, const Quaternion& rotation);
    /// Set linear velocity.
    /// @property
    void SetLinearVelocity(const Vector3& velocity);
    /// Set linear degrees of freedom. Use 1 to enable an axis or 0 to disable. Default is all axes enabled (1, 1, 1).
    /// @property
    void SetLinearFactor(const Vector3& factor);
    /// Set linear velocity deactivation threshold.
    /// @property
    void SetLinearRestThreshold(float threshold);
    /// Set linear velocity damping factor.
    /// @property
    void SetLinearDamping(float damping);
    /// Set angular velocity.
    /// @property
    void SetAngularVelocity(const Vector3& velocity);
    /// Set angular degrees of freedom. Use 1 to enable an axis or 0 to disable. Default is all axes enabled (1, 1, 1).
    /// @property
    void SetAngularFactor(const Vector3& factor);
    /// Set angular velocity deactivation threshold.
    /// @property
    void SetAngularRestThreshold(float threshold);
    /// Set angular velocity damping factor.
    /// @property
    void SetAngularDamping(float damping);
    /// Set friction coefficient.
    /// @property
    void SetFriction(float friction);
    /// Set anisotropic friction.
    /// @property
    void SetAnisotropicFriction(const Vector3& friction);
    /// Set rolling friction coefficient.
    /// @property
    void SetRollingFriction(float friction);
    /// Set restitution coefficient.
    /// @property
    void SetRestitution(float restitution);
    /// Set contact processing threshold.
    /// @property
    void SetContactProcessingThreshold(float threshold);
    /// Set continuous collision detection swept sphere radius.
    /// @property
    void SetCcdRadius(float radius);
    /// Set continuous collision detection motion-per-simulation-step threshold. 0 disables, which is the default.
    /// @property
    void SetCcdMotionThreshold(float threshold);
    /// Set whether gravity is applied to rigid body.
    /// @property
    void SetUseGravity(bool enable);
    /// Set gravity override. If zero, uses physics world's gravity.
    /// @property
    void SetGravityOverride(const Vector3& gravity);
    /// Set rigid body kinematic mode. In kinematic mode forces are not applied to the rigid body.
    /// @property
    void SetKinematic(bool enable);
    /// Set whether a simulated body moves along when only a parent of its node moves. Default is true. If false, only
    /// a change of the node's own (local) transform moves the body.
    void SetFollowParent(bool enable);
    /// Set rigid body trigger mode. In trigger mode collisions are reported but do not apply forces.
    /// @property
    void SetTrigger(bool enable);
    /// Set collision layer.
    /// @property
    void SetCollisionLayer(unsigned layer);
    /// Set collision mask.
    /// @property
    void SetCollisionMask(unsigned mask);
    /// Set collision group and mask.
    void SetCollisionLayerAndMask(unsigned layer, unsigned mask);
    /// Set collision event signaling mode. Default is to signal when rigid bodies are active.
    /// @property
    void SetCollisionEventMode(CollisionEventMode mode);
    /// Apply force to center of mass.
    void ApplyForce(const Vector3& force);
    /// Apply force at local position.
    void ApplyForce(const Vector3& force, const Vector3& position);
    /// Apply torque.
    void ApplyTorque(const Vector3& torque);
    /// Apply impulse to center of mass.
    void ApplyImpulse(const Vector3& impulse);
    /// Apply impulse at local position.
    void ApplyImpulse(const Vector3& impulse, const Vector3& position);
    /// Apply one physics step's lift and drag of a fluid whose surface is the plane through surfacePoint. Call from E_PHYSICSPRESTEP.
    /// Does not wake a sleeping body. Return false if the body is out of the fluid, asleep, not dynamic or BUOYANCY_NONE.
    bool ApplyBuoyancy(const Vector3& surfacePoint, const Vector3& surfaceNormal, const Vector3& fluidVelocity, float linearDrag,
        float angularDrag, float timeStep);
    /// Apply torque impulse.
    void ApplyTorqueImpulse(const Vector3& torque);
    /// Reset accumulated forces.
    void ResetForces();
    /// Activate rigid body if it was resting.
    void Activate();
    /// Readd rigid body to the physics world to clean up internal state like stale contacts.
    void ReAddBodyToWorld();
    /// Disable mass update. Call this to optimize performance when adding or editing multiple collision shapes in the same node.
    void DisableMassUpdate();
    /// Re-enable mass update and recalculate the mass/inertia by calling UpdateMass(). Call when collision shape changes are finished.
    void EnableMassUpdate();

    /// Return physics world.
    PhysicsWorld* GetPhysicsWorld() const { return physicsWorld_; }

    /// Return Jolt body.
    JPH::Body* GetBody() const { return body_; }

    /// Return whether the body is in the physics world.
    bool IsInWorld() const { return inWorld_; }

    /// Return Jolt root collision shape of the body.
    const JPH::Shape* GetCompoundShape() const { return compoundShape_; }

    /// Return mass.
    /// @property
    float GetMass() const { return mass_; }
    /// Set what the body does in a fluid.
    /// @property
    void SetBuoyancy(BodyBuoyancy buoyancy) { buoyancy_ = buoyancy; }
    /// Return what the body does in a fluid.
    /// @property
    BodyBuoyancy GetBuoyancy() const { return buoyancy_; }
    /// Return the fluid's density relative to a body's of that choice: above 1 it floats with 1 / factor of it submerged. 0: none.
    static float GetBuoyancyFactor(BodyBuoyancy buoyancy);

    /// Return rigid body position in world space.
    /// @property
    Vector3 GetPosition() const;
    /// Return rigid body rotation in world space.
    /// @property
    Quaternion GetRotation() const;
    /// Return linear velocity.
    /// @property
    Vector3 GetLinearVelocity() const;
    /// Return linear degrees of freedom.
    /// @property
    Vector3 GetLinearFactor() const;
    /// Return linear velocity at local point.
    Vector3 GetVelocityAtPoint(const Vector3& position) const;
    /// Return linear velocity deactivation threshold.
    /// @property
    float GetLinearRestThreshold() const;
    /// Return linear velocity damping factor.
    /// @property
    float GetLinearDamping() const;
    /// Return angular velocity.
    /// @property
    Vector3 GetAngularVelocity() const;
    /// Return angular degrees of freedom.
    /// @property
    Vector3 GetAngularFactor() const;
    /// Return angular velocity deactivation threshold.
    /// @property
    float GetAngularRestThreshold() const;
    /// Return angular velocity damping factor.
    /// @property
    float GetAngularDamping() const;
    /// Return friction coefficient.
    /// @property
    float GetFriction() const;
    /// Return anisotropic friction.
    /// @property
    Vector3 GetAnisotropicFriction() const;
    /// Return rolling friction coefficient.
    /// @property
    float GetRollingFriction() const;
    /// Return restitution coefficient.
    /// @property
    float GetRestitution() const;
    /// Return contact processing threshold.
    /// @property
    float GetContactProcessingThreshold() const;
    /// Return continuous collision detection swept sphere radius.
    /// @property
    float GetCcdRadius() const;
    /// Return continuous collision detection motion-per-simulation-step threshold.
    /// @property
    float GetCcdMotionThreshold() const;

    /// Return whether rigid body uses gravity.
    /// @property
    bool GetUseGravity() const { return useGravity_; }

    /// Return gravity override. If zero (default), uses the physics world's gravity.
    /// @property
    const Vector3& GetGravityOverride() const { return gravityOverride_; }

    /// Return center of mass offset.
    /// @property
    const Vector3& GetCenterOfMass() const { return centerOfMass_; }

    /// Return kinematic mode flag.
    /// @property
    bool IsKinematic() const { return kinematic_; }

    /// Return whether a simulated body moves along when only a parent of its node moves.
    bool GetFollowParent() const { return followParent_; }

    /// Return the world pose the next step moves a kinematic body to. The way to the node is spread evenly over the
    /// steps left in this update. A jump is not spread.
    void GetNextKinematicPose(Vector3& position, Quaternion& rotation) const;

    /// Return whether this RigidBody is acting as a trigger.
    /// @property
    bool IsTrigger() const { return trigger_; }

    /// Return whether rigid body is active (not sleeping).
    /// @property
    bool IsActive() const;

    /// Return collision layer.
    /// @property
    unsigned GetCollisionLayer() const { return collisionLayer_; }

    /// Return collision mask.
    /// @property
    unsigned GetCollisionMask() const { return collisionMask_; }

    /// Return collision event signaling mode.
    /// @property
    CollisionEventMode GetCollisionEventMode() const { return collisionEventMode_; }

    /// Return colliding rigid bodies from the last simulation step. Only returns collisions that were sent as events (depends on collision event mode) and excludes e.g. static-static collisions.
    void GetCollidingBodies(ea::vector<RigidBody*>& result) const;

    /// Apply new world transform after a simulation step. Called internally.
    void ApplyWorldTransform(const Vector3& newWorldPosition, const Quaternion& newWorldRotation);
    /// Rebuild the root shape from the collision shapes and update mass and inertia to the Jolt body.
    void UpdateMass();
    /// Update gravity parameters to the Jolt body.
    void UpdateGravity();
    /// Add a constraint that refers to this rigid body.
    void AddConstraint(Constraint* constraint);
    /// Remove a constraint that refers to this rigid body.
    void RemoveConstraint(Constraint* constraint);
    /// Remove the rigid body.
    void ReleaseBody();

    /// Called before world origin is updated.
    void PrepareToWorldOriginUpdate() { hasSimulated_ = false; }
    /// Return a counter that changes when the body is re-added, moved by force or gets a new shape.
    /// @nobind
    unsigned GetRevision() const { return revision_; }

protected:
    /// Handle node being assigned.
    void OnNodeSet(Node* previousNode, Node* currentNode) override;
    /// Handle scene being assigned.
    void OnSceneSet(Scene* previousScene, Scene* scene) override;
    /// Handle node transform being dirtied.
    void OnMarkedDirty(Node* node) override;

private:
    /// Create the rigid body, or re-add to the physics world with changed flags. Calls UpdateMass().
    void AddBodyToWorld();
    /// Remove the rigid body from the physics world.
    void RemoveBodyFromWorld();
    /// Mark body dirty.
    void MarkBodyDirty() { readdBody_ = true; }
    /// Apply the stored body settings to the Jolt body.
    void ApplyBodySettings();
    /// Apply mass, inertia and degrees of freedom to the Jolt body.
    void ApplyMassProperties();
    /// Move a kinematic body to the node transform and apply the gravity override. Called by PhysicsWorld before each step.
    void PreStepSimulation(float timeStep);
    /// Store the simulated pose. Called by PhysicsWorld after each step.
    void CaptureSimulationPose();
    /// Apply the simulated pose to the node, blended between the last two steps. Called by PhysicsWorld.
    void ApplySimulationPose(float blend);
    /// Reset the interpolation of the position, the rotation or both to the current body pose.
    void ResetSimulationPose(bool position, bool rotation);
    /// Return the allowed degrees of freedom as a JPH::EAllowedDOFs bit mask.
    unsigned GetAllowedDOFs() const;

    /// Jolt body.
    JPH::Body* body_{};
    /// Jolt root collision shape. It holds a reference.
    JPH::Shape* compoundShape_{};
    /// Physics world.
    WeakPtr<PhysicsWorld> physicsWorld_;
    /// Constraints that refer to this rigid body.
    ea::vector<Constraint*> constraints_;
    /// Gravity override vector.
    Vector3 gravityOverride_;
    /// Center of mass offset.
    Vector3 centerOfMass_;
    /// Mass.
    float mass_;
    /// Collision layer.
    unsigned collisionLayer_;
    /// Collision mask.
    unsigned collisionMask_;
    /// Collision event signaling mode.
    CollisionEventMode collisionEventMode_;
    /// Stored body settings. They are applied when the Jolt body exists.
    Vector3 linearFactor_{Vector3::ONE};
    Vector3 angularFactor_{Vector3::ONE};
    Vector3 anisotropicFriction_{Vector3::ONE};
    /// Stored velocities. They are kept while the body is static or out of the world.
    Vector3 linearVelocity_;
    Vector3 angularVelocity_;
    float linearDamping_{};
    float angularDamping_{};
    float linearRestThreshold_{0.8f};
    float angularRestThreshold_{1.0f};
    float friction_{0.5f};
    float rollingFriction_{};
    float restitution_{};
    float contactProcessingThreshold_{1e18f};
    float ccdRadius_{};
    float ccdMotionThreshold_{};
    /// Simulated pose of the previous and the current step, used for interpolation.
    Vector3 previousPosition_;
    Quaternion previousRotation_;
    Vector3 currentPosition_;
    Quaternion currentRotation_;
    /// Whether the simulated pose must be applied to the node.
    bool poseChanged_{};
    /// Last interpolated position from the simulation.
    mutable Vector3 lastPosition_;
    /// Last interpolated rotation from the simulation.
    mutable Quaternion lastRotation_;
    /// Last local transform of the node. Used when the body does not follow the parent.
    Vector3 lastLocalPosition_;
    Quaternion lastLocalRotation_;
    /// Follow parent flag.
    bool followParent_{true};
    /// Kinematic flag.
    bool kinematic_;
    /// Trigger flag.
    bool trigger_;
    /// Use gravity flag.
    bool useGravity_;
    /// Behaviour in a fluid.
    BodyBuoyancy buoyancy_{BUOYANCY_SINKER};
    /// Readd body to world flag.
    bool readdBody_;
    /// Counter of changes that can end a contact of a sleeping body.
    unsigned revision_{};
    /// Body exists in world flag.
    bool inWorld_;
    /// Mass update enable flag.
    bool enableMassUpdate_;
    /// Internal flag whether has simulated at least once.
    mutable bool hasSimulated_;
};

}
