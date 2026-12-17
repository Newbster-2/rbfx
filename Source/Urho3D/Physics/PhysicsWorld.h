// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Urho3D.h"

#include "Urho3D/IO/VectorBuffer.h"
#include "Urho3D/Math/BoundingBox.h"
#include "Urho3D/Math/Sphere.h"
#include "Urho3D/Math/Vector3.h"
#include "Urho3D/Physics/CollisionGeometryDataCache.h"
#include "Urho3D/Physics/ContactSignal.h"
#include "Urho3D/Replica/NetworkId.h"
#include "Urho3D/Scene/Component.h"

#include <EASTL/map.h>
#include <EASTL/optional.h>
#include <EASTL/unique_ptr.h>
#include <EASTL/unordered_map.h>

namespace JPH
{
class Body;
class ContactManifold;
class ContactSettings;
class GroupFilter;
class PhysicsSystem;
class Shape;
}

namespace Urho3D
{

class CollisionShape;
class Deserializer;
class Constraint;
class Model;
class Node;
class Ray;
class RigidBody;
class Scene;
class Serializer;
class XMLElement;

struct CollisionGeometryData;

/// Physics raycast hit.
struct URHO3D_API PhysicsRaycastResult
{
    /// Test for inequality, added to prevent GCC from complaining.
    bool operator !=(const PhysicsRaycastResult& rhs) const
    {
        return position_ != rhs.position_ || normal_ != rhs.normal_ || distance_ != rhs.distance_ || body_ != rhs.body_;
    }

    /// Hit worldspace position.
    Vector3 position_;
    /// Hit worldspace normal.
    Vector3 normal_;
    /// Hit distance from ray origin.
    float distance_{};
    /// Hit fraction.
    float hitFraction_{};
    /// Rigid body that was hit.
    RigidBody* body_{};
};

/// Delayed world transform assignment for parented rigidbodies.
struct DelayedWorldTransform
{
    /// Rigid body.
    RigidBody* rigidBody_;
    /// Parent rigid body.
    RigidBody* parentRigidBody_;
    /// New world position.
    Vector3 worldPosition_;
    /// New world rotation.
    Quaternion worldRotation_;
};

/// Contact point of a collision pair. The normal points from the second body to the first body.
struct PhysicsContact
{
    /// Worldspace position on the second body.
    Vector3 position_;
    /// Worldspace normal.
    Vector3 normal_;
    /// Distance between the surfaces, negative when they penetrate.
    float distance_{};
    /// Estimated normal impulse. It is 0 for triggers.
    float impulse_{};
};

/// Two bodies that are in contact.
struct PhysicsCollisionPair
{
    /// First body, the one with the lower Jolt body ID.
    WeakPtr<RigidBody> bodyA_;
    /// Second body.
    WeakPtr<RigidBody> bodyB_;
    /// Revision of the first body in the last step in which Jolt reported the pair.
    unsigned revisionA_{};
    /// Revision of the second body in that step.
    unsigned revisionB_{};
    /// Contacts of the last step in which Jolt reported the pair.
    ea::vector<PhysicsContact> contacts_;
};

/// Custom overrides of physics internals. To use overrides, must be set before the physics component is created.
struct PhysicsWorldConfig
{
    /// Maximum number of bodies in the Jolt physics system.
    unsigned maxBodies_{65536};
    /// Maximum number of body pairs in the Jolt broad phase.
    unsigned maxBodyPairs_{65536};
    /// Maximum number of contact constraints in the Jolt solver.
    unsigned maxContactConstraints_{65536};
};

static const int DEFAULT_FPS = 60;
static const float DEFAULT_MAX_NETWORK_ANGULAR_VELOCITY = 100.0f;

/// Physics simulation world component. Should be added only to the root scene node.
class URHO3D_API PhysicsWorld : public Component
{
    URHO3D_OBJECT(PhysicsWorld, Component);

public:
    /// Construct.
    explicit PhysicsWorld(Context* context);
    /// Destruct.
    ~PhysicsWorld() override;
    /// Register object factory.
    /// @nobind
    static void RegisterObject(Context* context);

    /// Set whether the physical world is updated manually by external code.
    void SetManualUpdate(bool enabled) { manualUpdate_ = enabled; }

    /// Visualize the component as debug geometry.
    void DrawDebugGeometry(DebugRenderer* debug, bool depthTest) override;

    /// Step the simulation forward.
    void Update(float timeStep);
    /// Custom simulation with explicit steps and extrapolation/interpolation time.
    void CustomUpdate(unsigned numSteps, float fixedTimeStep, float overtime, ea::optional<NetworkFrameSync> sync);
    /// Refresh collisions only without updating dynamics.
    void UpdateCollisions();
    /// Set simulation substeps per second.
    /// @property
    void SetFps(int fps);
    /// Set gravity.
    /// @property
    void SetGravity(const Vector3& gravity);
    /// Set maximum number of physics substeps per frame. 0 (default) is unlimited. Positive values cap the amount. Use a negative value to enable an adaptive timestep. This may cause inconsistent physics behavior.
    /// @property
    void SetMaxSubSteps(int num);
    /// Set number of constraint solver iterations.
    /// @property
    void SetNumIterations(int num);
    /// Enable or disable automatic physics simulation during scene update. Enabled by default.
    /// @property
    void SetUpdateEnabled(bool enable);
    /// Set whether to interpolate between simulation steps.
    /// @property
    void SetInterpolation(bool enable);
    /// Set whether to use internal edge removal for trimesh collisions. Disabled by default.
    /// @property
    void SetInternalEdge(bool enable);
    /// Set split impulse collision mode. This is more accurate, but slower. Disabled by default.
    /// @property
    void SetSplitImpulse(bool enable);
    /// Set maximum angular velocity for network replication.
    void SetMaxNetworkAngularVelocity(float velocity);
    /// Perform a physics world raycast and return all hits.
    void Raycast
        (ea::vector<PhysicsRaycastResult>& result, const Ray& ray, float maxDistance, unsigned collisionMask = M_MAX_UNSIGNED);
    /// Perform a physics world raycast and return the closest hit.
    void RaycastSingle(PhysicsRaycastResult& result, const Ray& ray, float maxDistance, unsigned collisionMask = M_MAX_UNSIGNED);
    /// Perform a physics world segmented raycast and return the closest hit. Useful for big scenes with many bodies.
    /// overlapDistance is used to make sure there are no gap between segments, and must be smaller than segmentDistance.
    void RaycastSingleSegmented(PhysicsRaycastResult& result, const Ray& ray, float maxDistance, float segmentDistance, unsigned collisionMask = M_MAX_UNSIGNED, float overlapDistance = 0.1f);
    /// Perform a physics world swept sphere test and return the closest hit.
    void SphereCast
        (PhysicsRaycastResult& result, const Ray& ray, float radius, float maxDistance, unsigned collisionMask = M_MAX_UNSIGNED);
    /// Perform a physics world swept convex test using a user-supplied collision shape and return the first hit.
    void ConvexCast(PhysicsRaycastResult& result, CollisionShape* shape, const Vector3& startPos, const Quaternion& startRot,
        const Vector3& endPos, const Quaternion& endRot, unsigned collisionMask = M_MAX_UNSIGNED);
    /// Perform a physics world swept convex test using a user-supplied Jolt collision shape and return the first hit.
    void ConvexCast(PhysicsRaycastResult& result, const JPH::Shape* shape, const Vector3& startPos, const Quaternion& startRot,
        const Vector3& endPos, const Quaternion& endRot, unsigned collisionMask = M_MAX_UNSIGNED);
    /// Invalidate cached collision geometry for a model.
    void RemoveCachedGeometry(Model* model);
    /// Return rigid bodies by a sphere query.
    void GetRigidBodies(ea::vector<RigidBody*>& result, const Sphere& sphere, unsigned collisionMask = M_MAX_UNSIGNED);
    /// Return rigid bodies by a box query.
    void GetRigidBodies(ea::vector<RigidBody*>& result, const BoundingBox& box, unsigned collisionMask = M_MAX_UNSIGNED);
    /// Return rigid bodies by contact test with the specified body. It needs to be active to return all contacts reliably.
    void GetRigidBodies(ea::vector<RigidBody*>& result, const RigidBody* body);
    /// Return rigid bodies that have been in collision with the specified body on the last simulation step. Only returns collisions that were sent as events (depends on collision event mode) and excludes e.g. static-static collisions.
    void GetCollidingBodies(ea::vector<RigidBody*>& result, const RigidBody* body);

    /// Return gravity.
    /// @property
    Vector3 GetGravity() const;

    /// Return maximum number of physics substeps per frame.
    /// @property
    int GetMaxSubSteps() const { return maxSubSteps_; }

    /// Return number of constraint solver iterations.
    /// @property
    int GetNumIterations() const;

    /// Return whether physics world will automatically simulate during scene update.
    /// @property
    bool IsUpdateEnabled() const { return updateEnabled_; }

    /// Return whether interpolation between simulation steps is enabled.
    /// @property
    bool GetInterpolation() const { return interpolation_; }

    /// Return whether internal edge removal for trimesh collisions is enabled.
    /// @property
    bool GetInternalEdge() const { return internalEdge_; }

    /// Return whether split impulse collision mode is enabled.
    /// @property
    bool GetSplitImpulse() const;

    /// Return simulation steps per second.
    /// @property
    int GetFps() const { return fps_; }

    /// Return maximum angular velocity for network replication.
    float GetMaxNetworkAngularVelocity() const { return maxNetworkAngularVelocity_; }

    /// Add a rigid body to keep track of. Called by RigidBody.
    void AddRigidBody(RigidBody* body);
    /// Remove a rigid body. Called by RigidBody.
    void RemoveRigidBody(RigidBody* body);
    /// Add a collision shape to keep track of. Called by CollisionShape.
    void AddCollisionShape(CollisionShape* shape);
    /// Remove a collision shape. Called by CollisionShape.
    void RemoveCollisionShape(CollisionShape* shape);
    /// Add a constraint to keep track of. Called by Constraint.
    void AddConstraint(Constraint* constraint);
    /// Remove a constraint. Called by Constraint.
    void RemoveConstraint(Constraint* constraint);
    /// Disable or restore collision of a body pair, see MakeBodyPairKey(). Calls are counted. Do not call during Update().
    void SetBodyPairDisabled(unsigned long long bodyPair, bool disabled);
    /// Add a delayed world transform assignment. Called by RigidBody.
    void AddDelayedWorldTransform(const DelayedWorldTransform& transform);
    /// Add debug geometry to the debug renderer.
    void DrawDebugGeometry(bool depthTest);
    /// Set debug renderer to use. Called both by PhysicsWorld itself and physics components.
    void SetDebugRenderer(DebugRenderer* debug);
    /// Set debug geometry depth test mode. Called both by PhysicsWorld itself and physics components.
    void SetDebugDepthTest(bool enable);

    /// Return the Jolt physics system.
    JPH::PhysicsSystem* GetWorld() const;
    /// Return the Jolt group filter that applies the collision layer and mask test. Called by RigidBody.
    /// @nobind
    JPH::GroupFilter* GetGroupFilter() const;

    /// Return trimesh collision geometry cache.
    CollisionGeometryDataCache& GetTriMeshCache() { return *triMeshCache_; }

    /// Return convex collision geometry cache.
    CollisionGeometryDataCache& GetConvexCache() { return *convexCache_; }

    /// Return GImpact trimesh collision geometry cache.
    CollisionGeometryDataCache& GetGImpactTrimeshCache() { return *gimpactTrimeshCache_; }

    /// Set node dirtying to be disregarded.
    void SetApplyingTransforms(bool enable) { applyingTransforms_ = enable; }

    /// Return whether node dirtying should be disregarded.
    bool IsApplyingTransforms() const { return applyingTransforms_; }

    /// Return the number of steps left in this update, the current one included. At least 1.
    unsigned GetRemainingSteps() const { return remainingSteps_; }

    /// Return whether is currently inside the simulation substep loop.
    bool IsSimulating() const { return simulating_; }

    /// Overrides of the internal configuration.
    static struct PhysicsWorldConfig config;

private:
    /// True during the Jolt update. It must be before the contact signals.
    bool inJoltUpdate_{};

public:
    /// Contact signals. The handlers run on job threads, at the same time as other handlers. They must be thread-safe.
    /// Handlers can read the bodies but must not change them or the scene.
    /// The user data of a Jolt body is its RigidBody: reinterpret_cast<RigidBody*>(body.GetUserData()).
    /// It is null for a body without RigidBody, for example the inner body of a KinematicCharacterController.
    /// Subscribe and Unsubscribe only on the main thread and outside of the Jolt update.
    ///
    /// Validate a contact of two bodies, in any order. Set accept to false to reject it. Do not set it to true.
    /// Pairs that a constraint disables are rejected before this signal. Jolt can reuse the cached contacts of
    /// a pair without a new validation, while the bodies do not move relative to each other.
    ContactSignal<void(const JPH::Body& body1, const JPH::Body& body2, bool& accept)> OnContactValidate{inJoltUpdate_};
    /// Change the settings of an added or persisted contact. The wrapper records the contact after the handlers,
    /// so the collision event impulses and the rolling friction use the changed settings.
    ContactSignal<void(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
        JPH::ContactSettings& settings)> OnContactSettings{inJoltUpdate_};

protected:
    /// Handle scene being assigned.
    void OnSceneSet(Scene* previousScene, Scene* scene) override;

private:
    /// Handle the scene subsystem update event, step simulation here.
    void HandleSceneSubsystemUpdate(StringHash eventType, VariantMap& eventData);
    /// Handle world origin update.
    void HandleWorldOriginUpdate(StringHash eventType, VariantMap& eventData);
#ifdef URHO3D_PARTICLE_GRAPH
    /// Handle the bounce of a particle.
    void HandleParticleBounce(StringHash eventType, VariantMap& eventData);
#endif
#ifdef URHO3D_NAVIGATION
    void HandleNavigationGeometryCollect(StringHash eventType, VariantMap& eventData);
    void HandleNavigationGeometryBuild(StringHash eventType, VariantMap& eventData);
#endif
    /// Handle the events of the network synchronization.
    void HandlePhysicsSyncSetup(StringHash eventType, VariantMap& eventData);
    void HandlePhysicsSyncFrequency(StringHash eventType, VariantMap& eventData);
    void HandlePhysicsSyncUpdate(StringHash eventType, VariantMap& eventData);
    /// Trigger before physics update, before any of simulation steps.
    void PreUpdate(float timeStep);
    /// Trigger after physics update, after all of simulation steps.
    void PostUpdate(float timeStep, float overtime);
    /// Trigger update before each physics simulation step.
    void PreStep(float timeStep);
    /// Trigger update after each physics simulation step.
    void PostStep(float timeStep);
    /// Send accumulated collision events.
    void SendCollisionEvents();
    void ApplyDelayedWorldTransforms();
    /// Run the simulation steps and apply the new transforms to the nodes.
    void StepSimulation(unsigned numSteps, float fixedTimeStep, float overtime);

    /// Jolt physics system and the objects it uses.
    struct JoltData;
    ea::unique_ptr<JoltData> jolt_;
    /// Extra weak pointer to scene to allow for cleanup in case the world is destroyed before other components.
    WeakPtr<Scene> scene_;
    /// Rigid bodies in the world.
    ea::vector<RigidBody*> rigidBodies_;
    /// Collision shapes in the world.
    ea::vector<CollisionShape*> collisionShapes_;
    /// Constraints in the world.
    ea::vector<Constraint*> constraints_;
    /// Collision pairs on this step. The key holds both Jolt body IDs, so the event order is deterministic.
    ea::map<unsigned long long, PhysicsCollisionPair> currentCollisions_;
    /// Collision pairs on the previous step.
    ea::map<unsigned long long, PhysicsCollisionPair> previousCollisions_;
    /// Delayed (parented) world transform assignments.
    ea::unordered_map<RigidBody*, DelayedWorldTransform> delayedWorldTransforms_;
    /// Cache for trimesh geometry data by model and LOD level.
    SharedPtr<CollisionGeometryDataCache> triMeshCache_;
    /// Cache for convex geometry data by model and LOD level.
    SharedPtr<CollisionGeometryDataCache> convexCache_;
    /// Cache for GImpact trimesh geometry data by model and LOD level.
    SharedPtr<CollisionGeometryDataCache> gimpactTrimeshCache_;
    /// Preallocated event data map for physics collision events.
    VariantMap physicsCollisionData_;
    /// Preallocated event data map for node collision events.
    VariantMap nodeCollisionData_;
    /// Preallocated buffer for physics collision contact data.
    VectorBuffer contacts_;
    /// Steps left in this update, the current one included.
    unsigned remainingSteps_{1};
    /// Simulation substeps per second.
    unsigned fps_{DEFAULT_FPS};
    /// Maximum number of simulation substeps per frame. 0 (default) unlimited, or negative values for adaptive timestep.
    int maxSubSteps_{};
    /// Indicates which physical step is synchronized with network frame.
    ea::optional<NetworkFrameSync> synchronizedStep_;
    /// Time accumulator for non-interpolated mode.
    float timeAcc_{};
    /// Jolt update error flags of the last step, to log only a change.
    unsigned lastUpdateError_{};
    /// Maximum angular velocity for network replication.
    float maxNetworkAngularVelocity_{DEFAULT_MAX_NETWORK_ANGULAR_VELOCITY};
    /// Automatic simulation update enabled flag.
    bool updateEnabled_{true};
    /// Whether update is invoked manually.
    bool manualUpdate_{};
    /// Interpolation flag before network synchronization. Set only while synchronized.
    ea::optional<bool> wasInterpolated_;
    /// Interpolation flag.
    bool interpolation_{true};
    /// Use internal edge utility flag.
    bool internalEdge_{true};
    /// Applying transforms flag.
    bool applyingTransforms_{};
    /// Simulating flag.
    bool simulating_{};
    /// Split impulse flag. shortcut: stored only, Jolt has no split impulse mode.
    bool splitImpulse_{};
    /// Debug draw depth test mode.
    bool debugDepthTest_{};
    /// Debug renderer.
    DebugRenderer* debugRenderer_{};
};

/// Register Physics library objects.
/// @nobind
void URHO3D_API RegisterPhysicsLibrary(Context* context);
/// Set up the global Jolt state: allocator, factory and types. It is safe to call more than once.
/// @nobind
void URHO3D_API InitializeJolt();

}
