// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Core/Context.h"
#include "Urho3D/Core/Profiler.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/IO/MemoryBuffer.h"
#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/Constraint.h"
#include "Urho3D/Physics/PhysicsUtils.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Physics/RigidBody.h"
#include "Urho3D/Resource/ResourceCache.h"
#include "Urho3D/Resource/ResourceEvents.h"
#include "Urho3D/Scene/Scene.h"
#include "Urho3D/Scene/SceneEvents.h"

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace Urho3D
{

static const float DEFAULT_MASS = 0.0f;
static const float DEFAULT_FRICTION = 0.5f;
static const float DEFAULT_RESTITUTION = 0.0f;
static const float DEFAULT_ROLLING_FRICTION = 0.0f;
static const float DEFAULT_CONTACT_THRESHOLD = 1e18f;
static const unsigned DEFAULT_COLLISION_LAYER = 0x1;
static const unsigned DEFAULT_COLLISION_MASK = M_MAX_UNSIGNED;
/// A kinematic body that moves farther than this in one update jumps: no pose on the way.
static const float MAX_SPREAD_DISTANCE = 5.0f;

static const char* collisionEventModeNames[] =
{
    "Never",
    "When Active",
    "Always",
    nullptr
};

const char* bodyBuoyancyNames[] =
{
    "Super Floater",
    "Floater",
    "Neutral",
    "Sinker",
    "Super Sinker",
    "None",
    nullptr
};

/// By BodyBuoyancy (GetBuoyancyFactor).
static const float buoyancyFactors[] = {3.0f, 1.5f, 1.0f, 0.7f, 0.3f, 0.0f};
/// Drag that is linear in the speed (1/s, per linear drag). Jolt's is quadratic: alone, a slow body bobs for minutes and never sleeps.
static const float SLOW_DRAG = 2.0f;

namespace
{

JPH::BodyInterface* GetBodyInterface(JPH::Body* body, PhysicsWorld* world)
{
    return body && world ? &world->GetWorld()->GetBodyInterface() : nullptr;
}

}

RigidBody::RigidBody(Context* context) :
    Component(context),
    gravityOverride_(Vector3::ZERO),
    centerOfMass_(Vector3::ZERO),
    mass_(DEFAULT_MASS),
    collisionLayer_(DEFAULT_COLLISION_LAYER),
    collisionMask_(DEFAULT_COLLISION_MASK),
    collisionEventMode_(COLLISION_ACTIVE),
    lastPosition_(Vector3::ZERO),
    lastRotation_(Quaternion::IDENTITY),
    kinematic_(false),
    trigger_(false),
    useGravity_(true),
    readdBody_(false),
    inWorld_(false),
    enableMassUpdate_(true),
    hasSimulated_(false)
{
}

RigidBody::~RigidBody()
{
    ReleaseBody();

    if (physicsWorld_)
        physicsWorld_->RemoveRigidBody(this);

    if (compoundShape_)
        compoundShape_->Release();
}

void RigidBody::RegisterObject(Context* context)
{
    context->AddFactoryReflection<RigidBody>(Category_Physics);

    URHO3D_ACCESSOR_ATTRIBUTE("Is Enabled", IsEnabled, SetEnabled, bool, true, AM_DEFAULT);
    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Physics Rotation", GetRotation, SetRotation, Quaternion, Quaternion::IDENTITY, AM_FILE | AM_NOEDIT);
    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Physics Position", GetPosition, SetPosition, Vector3, Vector3::ZERO, AM_FILE | AM_NOEDIT);
    URHO3D_ATTRIBUTE_EX("Mass", float, mass_, MarkBodyDirty, DEFAULT_MASS, AM_DEFAULT);
    URHO3D_ENUM_ATTRIBUTE("Buoyancy", buoyancy_, bodyBuoyancyNames, BUOYANCY_SINKER, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Friction", GetFriction, SetFriction, float, DEFAULT_FRICTION, AM_DEFAULT);
    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Anisotropic Friction", GetAnisotropicFriction, SetAnisotropicFriction, Vector3, Vector3::ONE,
        AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Rolling Friction", GetRollingFriction, SetRollingFriction, float, DEFAULT_ROLLING_FRICTION, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Restitution", GetRestitution, SetRestitution, float, DEFAULT_RESTITUTION, AM_DEFAULT);
    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Linear Velocity", GetLinearVelocity, SetLinearVelocity, Vector3, Vector3::ZERO,
        AM_DEFAULT);
    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Angular Velocity", GetAngularVelocity, SetAngularVelocity, Vector3, Vector3::ZERO, AM_DEFAULT);
    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Linear Factor", GetLinearFactor, SetLinearFactor, Vector3, Vector3::ONE, AM_DEFAULT);
    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Angular Factor", GetAngularFactor, SetAngularFactor, Vector3, Vector3::ONE, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Linear Damping", GetLinearDamping, SetLinearDamping, float, 0.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Angular Damping", GetAngularDamping, SetAngularDamping, float, 0.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Linear Rest Threshold", GetLinearRestThreshold, SetLinearRestThreshold, float, 0.8f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Angular Rest Threshold", GetAngularRestThreshold, SetAngularRestThreshold, float, 1.0f, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Collision Layer", int, collisionLayer_, MarkBodyDirty, DEFAULT_COLLISION_LAYER, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Collision Mask", int, collisionMask_, MarkBodyDirty, DEFAULT_COLLISION_MASK, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Contact Threshold", GetContactProcessingThreshold, SetContactProcessingThreshold, float, DEFAULT_CONTACT_THRESHOLD,
        AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("CCD Radius", GetCcdRadius, SetCcdRadius, float, 0.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("CCD Motion Threshold", GetCcdMotionThreshold, SetCcdMotionThreshold, float, 0.0f, AM_DEFAULT);
    URHO3D_ENUM_ATTRIBUTE_EX("Collision Event Mode", collisionEventMode_, MarkBodyDirty, collisionEventModeNames, COLLISION_ACTIVE, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Use Gravity", GetUseGravity, SetUseGravity, bool, true, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Is Kinematic", bool, kinematic_, MarkBodyDirty, false, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Is Trigger", bool, trigger_, MarkBodyDirty, false, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Gravity Override", GetGravityOverride, SetGravityOverride, Vector3, Vector3::ZERO, AM_DEFAULT);
}

void RigidBody::ApplyAttributes()
{
    if (readdBody_)
        AddBodyToWorld();
}

void RigidBody::DrawDebugGeometry(DebugRenderer* debug, bool depthTest)
{
    if (debug && physicsWorld_ && body_ && IsEnabledEffective())
        DrawDebugShape(debug, compoundShape_, GetPosition(), GetRotation(), IsActive() ? Color::WHITE : Color::GREEN, depthTest);
}

void RigidBody::OnSetEnabled()
{
    bool enabled = IsEnabledEffective();

    if (enabled && !inWorld_)
        AddBodyToWorld();
    else if (!enabled && inWorld_)
        RemoveBodyFromWorld();
}

void RigidBody::SetMass(float mass)
{
    mass = Max(mass, 0.0f);

    if (mass != mass_)
    {
        mass_ = mass;
        AddBodyToWorld();
    }
}

void RigidBody::SetUseGravity(bool enable)
{
    if (enable != useGravity_)
    {
        useGravity_ = enable;
        UpdateGravity();
    }
}

void RigidBody::SetGravityOverride(const Vector3& gravity)
{
    if (gravity != gravityOverride_)
    {
        gravityOverride_ = gravity;
        UpdateGravity();
    }
}

void RigidBody::SetKinematic(bool enable)
{
    if (enable != kinematic_)
    {
        kinematic_ = enable;
        AddBodyToWorld();
    }
}

void RigidBody::SetFollowParent(bool enable)
{
    followParent_ = enable;
    if (node_)
    {
        lastLocalPosition_ = node_->GetPosition();
        lastLocalRotation_ = node_->GetRotation();
    }
}

void RigidBody::GetNextKinematicPose(Vector3& position, Quaternion& rotation) const
{
    position = node_ ? node_->GetWorldPosition() : Vector3::ZERO;
    rotation = node_ ? node_->GetWorldRotation().Normalized() : Quaternion::IDENTITY;
    const unsigned steps = physicsWorld_ ? physicsWorld_->GetRemainingSteps() : 1;
    if (steps <= 1 || !body_)
        return;

    const Vector3 from = ToVector3(body_->GetPosition());
    if ((position - from).Length() > MAX_SPREAD_DISTANCE)
        return;
    const float part = 1.0f / steps;
    position = from.Lerp(position, part);
    rotation = ToQuaternion(body_->GetRotation()).Slerp(rotation, part);
}

void RigidBody::SetTrigger(bool enable)
{
    if (enable != trigger_)
    {
        trigger_ = enable;
        AddBodyToWorld();
    }
}

void RigidBody::SetCollisionLayer(unsigned layer)
{
    if (layer != collisionLayer_)
    {
        collisionLayer_ = layer;
        AddBodyToWorld();
    }
}

void RigidBody::SetCollisionMask(unsigned mask)
{
    if (mask != collisionMask_)
    {
        collisionMask_ = mask;
        AddBodyToWorld();
    }
}

void RigidBody::SetCollisionLayerAndMask(unsigned layer, unsigned mask)
{
    if (layer != collisionLayer_ || mask != collisionMask_)
    {
        collisionLayer_ = layer;
        collisionMask_ = mask;
        AddBodyToWorld();
    }
}

void RigidBody::SetCollisionEventMode(CollisionEventMode mode)
{
    collisionEventMode_ = mode;
}

void RigidBody::ReAddBodyToWorld()
{
    if (body_ && inWorld_)
        AddBodyToWorld();
}

void RigidBody::DisableMassUpdate()
{
    enableMassUpdate_ = false;
}

void RigidBody::EnableMassUpdate()
{
    if (!enableMassUpdate_)
    {
        enableMassUpdate_ = true;
        UpdateMass();
    }
}

void RigidBody::GetCollidingBodies(ea::vector<RigidBody*>& result) const
{
    if (physicsWorld_)
        physicsWorld_->GetCollidingBodies(result, this);
    else
        result.clear();
}

void RigidBody::ApplyWorldTransform(const Vector3& newWorldPosition, const Quaternion& newWorldRotation)
{
    // In case of holding an extra reference to the RigidBody, this could be called in a situation
    // where node is already null
    if (!node_ || !physicsWorld_)
        return;

    physicsWorld_->SetApplyingTransforms(true);

    node_->SetWorldPosition(newWorldPosition);
    node_->SetWorldRotation(newWorldRotation);
    lastPosition_ = node_->GetWorldPosition();
    lastRotation_ = node_->GetWorldRotation();
    lastLocalPosition_ = node_->GetPosition();
    lastLocalRotation_ = node_->GetRotation();

    physicsWorld_->SetApplyingTransforms(false);
}

void RigidBody::AddConstraint(Constraint* constraint)
{
    constraints_.push_back(constraint);
}

void RigidBody::RemoveConstraint(Constraint* constraint)
{
    constraints_.erase_first(constraint);
    // A constraint being removed should possibly cause the object to eg. start falling, so activate
    Activate();
}

void RigidBody::OnMarkedDirty(Node* node)
{
    // If node transform changes, apply it back to the physics transform.
    // Also, the world moves kinematic bodies to the node transform before each step, so we do not need to apply ourselves
    // (exception: initial setting of transform)
    if ((!kinematic_ || !hasSimulated_) && (!physicsWorld_ || !physicsWorld_->IsApplyingTransforms()))
    {
        // Physics operations are not safe from worker threads
        Scene* scene = GetScene();
        if (scene && scene->IsThreadedUpdate())
        {
            scene->DelayedMarkedDirty(this);
            return;
        }

        // Check if transform has changed from the last one set in ApplyWorldTransform()
        Vector3 newPosition = node_->GetWorldPosition();
        Quaternion newRotation = node_->GetWorldRotation();

        // After the world transform is read: a node left dirty does not report its next change
        if (!followParent_ && node_->GetPosition() == lastLocalPosition_ && node_->GetRotation() == lastLocalRotation_)
            return;
        lastLocalPosition_ = node_->GetPosition();
        lastLocalRotation_ = node_->GetRotation();

        if (!newRotation.Equals(lastRotation_))
        {
            lastRotation_ = newRotation;
            SetRotation(newRotation);
        }
        if (!newPosition.Equals(lastPosition_))
        {
            lastPosition_ = newPosition;
            SetPosition(newPosition);
        }
    }
}

void RigidBody::OnNodeSet(Node* previousNode, Node* currentNode)
{
    if (node_)
        node_->AddListener(this);
}

void RigidBody::OnSceneSet(Scene* previousScene, Scene* scene)
{
    if (scene)
    {
        if (scene == node_)
            URHO3D_LOGWARNING(GetTypeName() + " should not be created to the root scene node");

        physicsWorld_ = scene->GetOrCreateComponent<PhysicsWorld>();
        physicsWorld_->AddRigidBody(this);

        AddBodyToWorld();
    }
    else
    {
        ReleaseBody();

        if (physicsWorld_)
            physicsWorld_->RemoveRigidBody(this);
    }
}

void RigidBody::SetPosition(const Vector3& position)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_))
    {
        bodyInterface->SetPosition(body_->GetID(), ToJoltVec3(position), JPH::EActivation::DontActivate);
        // A forced position must not blend with the old simulated position
        ++revision_;
        ResetSimulationPose(true, false);
        Activate();
    }
}

void RigidBody::SetRotation(const Quaternion& rotation)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_))
    {
        bodyInterface->SetRotation(body_->GetID(), ToJoltQuat(rotation.Normalized()), JPH::EActivation::DontActivate);
        ++revision_;
        ResetSimulationPose(false, true);
        Activate();
    }
}

void RigidBody::SetTransform(const Vector3& position, const Quaternion& rotation)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_))
    {
        bodyInterface->SetPositionAndRotation(
            body_->GetID(), ToJoltVec3(position), ToJoltQuat(rotation.Normalized()), JPH::EActivation::DontActivate);
        ++revision_;
        ResetSimulationPose(true, true);
        Activate();
    }
}

void RigidBody::SetLinearVelocity(const Vector3& velocity)
{
    linearVelocity_ = velocity;
    // Jolt keeps no velocity on a body that is not dynamic: AddBodyToWorld() applies the stored value later
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && body_->IsDynamic())
    {
        bodyInterface->SetLinearVelocity(body_->GetID(), ToJoltVec3(velocity));
        if (velocity != Vector3::ZERO)
            Activate();
    }
}

void RigidBody::SetLinearFactor(const Vector3& factor)
{
    linearFactor_ = factor;
    ApplyMassProperties();
    ApplyBodySettings();
    // A change from all axes locked to free changes the motion type, which does not wake the body
    Activate();
}

void RigidBody::SetLinearRestThreshold(float threshold)
{
    // shortcut: only 0 (never sleep) has an effect, Jolt uses one global sleep threshold.
    // Upgrade with a per-body sleep test if needed.
    linearRestThreshold_ = threshold;
    ApplyBodySettings();
}

void RigidBody::SetLinearDamping(float damping)
{
    // PreStepSimulation() applies the damping
    linearDamping_ = damping;
}

void RigidBody::SetAngularVelocity(const Vector3& velocity)
{
    angularVelocity_ = velocity;
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && body_->IsDynamic())
    {
        bodyInterface->SetAngularVelocity(body_->GetID(), ToJoltVec3(velocity));
        if (velocity != Vector3::ZERO)
            Activate();
    }
}

void RigidBody::SetAngularFactor(const Vector3& factor)
{
    angularFactor_ = factor;
    ApplyMassProperties();
    ApplyBodySettings();
    // A change from all axes locked to free changes the motion type, which does not wake the body
    Activate();
}

void RigidBody::SetAngularRestThreshold(float threshold)
{
    // shortcut: only 0 (never sleep) has an effect, Jolt uses one global sleep threshold.
    // Upgrade with a per-body sleep test if needed.
    angularRestThreshold_ = threshold;
    ApplyBodySettings();
}

void RigidBody::SetAngularDamping(float damping)
{
    // PreStepSimulation() applies the damping
    angularDamping_ = damping;
}

void RigidBody::SetFriction(float friction)
{
    friction_ = friction;
    if (body_)
        body_->SetFriction(friction_);
}

void RigidBody::SetAnisotropicFriction(const Vector3& friction)
{
    // shortcut: stored only, Jolt has no anisotropic friction. Upgrade with a contact listener if needed.
    anisotropicFriction_ = friction;
}

void RigidBody::SetRollingFriction(float friction)
{
    // Jolt has no rolling friction, PhysicsWorld emulates it
    rollingFriction_ = friction;
}

void RigidBody::SetRestitution(float restitution)
{
    restitution_ = restitution;
    if (body_)
        body_->SetRestitution(restitution_);
}

void RigidBody::SetContactProcessingThreshold(float threshold)
{
    // shortcut: stored only, Jolt has no contact processing threshold.
    contactProcessingThreshold_ = threshold;
}

void RigidBody::SetCcdRadius(float radius)
{
    ccdRadius_ = Max(radius, 0.0f);
    if (body_ && inWorld_)
        ApplyBodySettings();
}

void RigidBody::SetCcdMotionThreshold(float threshold)
{
    // shortcut: stored only, Jolt LinearCast motion quality has its own threshold.
    ccdMotionThreshold_ = Max(threshold, 0.0f);
}

void RigidBody::ApplyForce(const Vector3& force)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && force != Vector3::ZERO)
        bodyInterface->AddForce(body_->GetID(), ToJoltVec3(force));
}

void RigidBody::ApplyForce(const Vector3& force, const Vector3& position)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && force != Vector3::ZERO)
        bodyInterface->AddForce(body_->GetID(), ToJoltVec3(force), ToJoltVec3(GetPosition() + position));
}

void RigidBody::ApplyTorque(const Vector3& torque)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && torque != Vector3::ZERO)
        bodyInterface->AddTorque(body_->GetID(), ToJoltVec3(torque));
}

void RigidBody::ApplyImpulse(const Vector3& impulse)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && impulse != Vector3::ZERO)
        bodyInterface->AddImpulse(body_->GetID(), ToJoltVec3(impulse));
}

void RigidBody::ApplyImpulse(const Vector3& impulse, const Vector3& position)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && impulse != Vector3::ZERO)
        bodyInterface->AddImpulse(body_->GetID(), ToJoltVec3(impulse), ToJoltVec3(GetPosition() + position));
}

float RigidBody::GetBuoyancyFactor(BodyBuoyancy buoyancy)
{
    // The enum may come from a file: any value past the list counts as BUOYANCY_NONE
    return static_cast<unsigned>(buoyancy) < BUOYANCY_NONE ? buoyancyFactors[buoyancy] : 0.0f;
}

bool RigidBody::ApplyBuoyancy(const Vector3& surfacePoint, const Vector3& surfaceNormal, const Vector3& fluidVelocity,
    float linearDrag, float angularDrag, float timeStep)
{
    // Jolt has no submerged volume for meshes and height fields, which only static bodies may have
    const float factor = GetBuoyancyFactor(buoyancy_);
    if (!body_ || !physicsWorld_ || !inWorld_ || factor <= 0.0f || !body_->IsDynamic() || !body_->IsActive()
        || body_->GetShape()->MustBeStatic())
        return false;

    // Lift is against the gravity the body falls by. Jolt scales it by the gravity factor, which is 0 with an override
    const Vector3 gravity = !useGravity_ ? Vector3::ZERO
        : gravityOverride_ != Vector3::ZERO ? gravityOverride_ : physicsWorld_->GetGravity();
    float total = 0.0f;
    float submerged = 0.0f;
    JPH::Vec3 center;
    body_->GetSubmergedVolume(ToJoltVec3(surfacePoint), ToJoltVec3(surfaceNormal), total, submerged, center);

    const JPH::Vec3 velocity = body_->GetLinearVelocity();  // before the lift: damping that too would let it float deeper
    JPH::MotionProperties* motion = body_->GetMotionProperties();
    const float gravityFactor = motion->GetGravityFactor();
    motion->SetGravityFactor(1.0f);
    const bool applied = body_->ApplyBuoyancyImpulse(
        total, submerged, center, factor, linearDrag, angularDrag, ToJoltVec3(fluidVelocity), ToJoltVec3(gravity), timeStep);
    motion->SetGravityFactor(gravityFactor);
    if (!applied)
        return false;

    const float slowed = 1.0f - exp(-SLOW_DRAG * linearDrag * factor * submerged / total * timeStep);
    body_->SetLinearVelocityClamped(body_->GetLinearVelocity() + (ToJoltVec3(fluidVelocity) - velocity) * slowed);
    return true;
}

void RigidBody::ApplyTorqueImpulse(const Vector3& torque)
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && torque != Vector3::ZERO)
        bodyInterface->AddAngularImpulse(body_->GetID(), ToJoltVec3(torque));
}

void RigidBody::ResetForces()
{
    if (body_ && body_->IsDynamic())
    {
        body_->ResetForce();
        body_->ResetTorque();
    }
}

void RigidBody::Activate()
{
    if (JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_); bodyInterface && inWorld_ && (mass_ > 0.0f || kinematic_))
        bodyInterface->ActivateBody(body_->GetID());
}

Vector3 RigidBody::GetPosition() const
{
    return body_ ? ToVector3(body_->GetPosition()) : Vector3::ZERO;
}

Quaternion RigidBody::GetRotation() const
{
    return body_ ? ToQuaternion(body_->GetRotation()) : Quaternion::IDENTITY;
}

Vector3 RigidBody::GetLinearVelocity() const
{
    return body_ && inWorld_ && !body_->IsStatic() ? ToVector3(body_->GetLinearVelocity()) : linearVelocity_;
}

Vector3 RigidBody::GetLinearFactor() const
{
    return linearFactor_;
}

Vector3 RigidBody::GetVelocityAtPoint(const Vector3& position) const
{
    return body_ ? ToVector3(body_->GetPointVelocityCOM(ToJoltVec3(position - centerOfMass_))) : Vector3::ZERO;
}

float RigidBody::GetLinearRestThreshold() const
{
    return linearRestThreshold_;
}

float RigidBody::GetLinearDamping() const
{
    return linearDamping_;
}

Vector3 RigidBody::GetAngularVelocity() const
{
    return body_ && inWorld_ && !body_->IsStatic() ? ToVector3(body_->GetAngularVelocity()) : angularVelocity_;
}

Vector3 RigidBody::GetAngularFactor() const
{
    return angularFactor_;
}

float RigidBody::GetAngularRestThreshold() const
{
    return angularRestThreshold_;
}

float RigidBody::GetAngularDamping() const
{
    return angularDamping_;
}

float RigidBody::GetFriction() const
{
    return friction_;
}

Vector3 RigidBody::GetAnisotropicFriction() const
{
    return anisotropicFriction_;
}

float RigidBody::GetRollingFriction() const
{
    return rollingFriction_;
}

float RigidBody::GetRestitution() const
{
    return restitution_;
}

float RigidBody::GetContactProcessingThreshold() const
{
    return contactProcessingThreshold_;
}

float RigidBody::GetCcdRadius() const
{
    return ccdRadius_;
}

float RigidBody::GetCcdMotionThreshold() const
{
    return ccdMotionThreshold_;
}

bool RigidBody::IsActive() const
{
    return body_ ? body_->IsActive() : false;
}

void RigidBody::UpdateMass()
{
    // Each re-add and each shape change comes through here
    ++revision_;

    if (!body_ || !enableMassUpdate_ || !node_ || !physicsWorld_)
        return;

    // Build the root shape from all enabled collision shapes of the node
    ea::vector<CollisionShape*> shapes;
    node_->GetComponents<CollisionShape>(shapes);

    JPH::MutableCompoundShapeSettings compound;
    const Vector3 worldScale = node_->GetWorldScale();
    for (CollisionShape* shape : shapes)
    {
        if (shape->IsEnabledEffective() && shape->GetCollisionShape())
        {
            compound.AddShape(ToJoltVec3(worldScale * shape->GetPosition()), ToJoltQuat(shape->GetRotation()),
                shape->GetCollisionShape());
        }
    }

    JPH::Ref<JPH::Shape> rootShape;
    if (compound.mSubShapes.empty())
        rootShape = new JPH::EmptyShape();
    else if (compound.mSubShapes.size() == 1 && compound.mSubShapes[0].mPosition.IsNearZero()
        && compound.mSubShapes[0].mRotation.IsClose(JPH::Quat::sIdentity()))
    {
        // If there is only one child with no offset/rotation, use the child shape directly for better performance
        rootShape = const_cast<JPH::Shape*>(compound.mSubShapes[0].mShapePtr.GetPtr());
    }
    else
    {
        JPH::ShapeSettings::ShapeResult result = compound.Create();
        if (result.HasError())
            URHO3D_LOGERROR("Failed to create compound collision shape: {}", result.GetError().c_str());
        rootShape = result.IsValid() ? result.Get() : JPH::Ref<JPH::Shape>(new JPH::EmptyShape());
    }

    // The body keeps the shape origin at the same position when the center of mass changes
    physicsWorld_->GetWorld()->GetBodyInterface().SetShape(body_->GetID(), rootShape, false, JPH::EActivation::DontActivate);
    rootShape->AddRef();
    if (compoundShape_)
        compoundShape_->Release();
    compoundShape_ = rootShape;
    centerOfMass_ = ToVector3(compoundShape_->GetCenterOfMass());

    ApplyMassProperties();

    // Reapply constraint positions for new center of mass shift
    for (auto i = constraints_.begin(); i != constraints_.end(); ++i)
        (*i)->ApplyFrames();
}

void RigidBody::ApplyMassProperties()
{
    if (!body_ || !compoundShape_)
        return;

    // Static bodies also keep valid mass properties, because they can become dynamic later
    JPH::MassProperties properties = compoundShape_->GetMassProperties();
    const float mass = mass_ > 0.0f ? mass_ : 1.0f;
    if (properties.mMass > 0.0f)
        properties.ScaleToMass(mass);
    else
    {
        // Mesh shapes give no mass. Use the inertia of the bounding box. A minimum size handles flat meshes
        const JPH::Vec3 size = JPH::Vec3::sMax(compoundShape_->GetLocalBounds().GetSize(), JPH::Vec3::sReplicate(0.01f));
        properties.SetMassAndInertiaOfSolidBox(size, 1000.0f);
        properties.ScaleToMass(mass);
    }

    // Jolt forbids EAllowedDOFs::None. A body with all axes locked becomes kinematic in ApplyBodySettings()
    const unsigned allowedDOFs = GetAllowedDOFs();
    body_->GetMotionPropertiesUnchecked()->SetMassProperties(
        allowedDOFs ? static_cast<JPH::EAllowedDOFs>(allowedDOFs) : JPH::EAllowedDOFs::All, properties);
}

unsigned RigidBody::GetAllowedDOFs() const
{
    // shortcut: a factor axis is either locked (0) or free, Jolt has no partial factors. Upgrade with a custom constraint if needed.
    unsigned allowedDOFs = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        if (linearFactor_.Data()[i] != 0.0f)
            allowedDOFs |= static_cast<unsigned>(JPH::EAllowedDOFs::TranslationX) << i;
        if (angularFactor_.Data()[i] != 0.0f)
            allowedDOFs |= static_cast<unsigned>(JPH::EAllowedDOFs::RotationX) << i;
    }
    return allowedDOFs;
}

void RigidBody::ApplyBodySettings()
{
    JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_);
    if (!bodyInterface)
        return;

    const JPH::BodyID bodyID = body_->GetID();
    const bool isStatic = !kinematic_ && mass_ <= 0.0f;
    // A dynamic body with all axes locked can not move: a kinematic body with no velocity holds it in place
    const bool isLocked = !isStatic && !kinematic_ && GetAllowedDOFs() == 0;
    const JPH::EMotionType motionType = kinematic_ || isLocked
        ? JPH::EMotionType::Kinematic
        : (isStatic ? JPH::EMotionType::Static : JPH::EMotionType::Dynamic);
    if (isLocked)
    {
        bodyInterface->SetLinearVelocity(bodyID, JPH::Vec3::sZero());
        bodyInterface->SetAngularVelocity(bodyID, JPH::Vec3::sZero());
    }

    const bool wasDynamic = body_->IsDynamic();
    bodyInterface->SetMotionType(bodyID, motionType, JPH::EActivation::DontActivate);
    // Jolt keeps no velocity on a body that was not dynamic: apply the stored velocities
    if (inWorld_ && !wasDynamic && body_->IsDynamic())
    {
        bodyInterface->SetLinearVelocity(bodyID, ToJoltVec3(linearVelocity_));
        bodyInterface->SetAngularVelocity(bodyID, ToJoltVec3(angularVelocity_));
    }
    bodyInterface->SetObjectLayer(bodyID, isStatic ? OBJECT_LAYER_STATIC : OBJECT_LAYER_MOVING);
    if (!isStatic)
        bodyInterface->SetMotionQuality(bodyID, ccdRadius_ > 0.0f ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete);

    body_->SetIsSensor(trigger_);
    // The original physics reports contacts of kinematic and locked bodies with static bodies
    body_->SetCollideKinematicVsNonDynamic(motionType == JPH::EMotionType::Kinematic);
    body_->SetCollisionGroup(JPH::CollisionGroup(physicsWorld_->GetGroupFilter(), collisionLayer_, collisionMask_));
    // A zero rest threshold means "never sleep" in the original physics. A kinematic body never sleeps there
    body_->SetAllowSleeping(!kinematic_ && linearRestThreshold_ != 0.0f && angularRestThreshold_ != 0.0f);
    body_->SetFriction(friction_);
    body_->SetRestitution(restitution_);
    // Jolt damping is v *= 1 - d * dt, which is not the original result: PreStepSimulation() applies it
    body_->GetMotionPropertiesUnchecked()->SetLinearDamping(0.0f);
    body_->GetMotionPropertiesUnchecked()->SetAngularDamping(0.0f);
}

void RigidBody::UpdateGravity()
{
    // A gravity override is applied as a force before each step
    if (body_)
        body_->GetMotionPropertiesUnchecked()->SetGravityFactor(useGravity_ && gravityOverride_ == Vector3::ZERO ? 1.0f : 0.0f);
}

void RigidBody::PreStepSimulation(float timeStep)
{
    JPH::BodyInterface* bodyInterface = GetBodyInterface(body_, physicsWorld_);
    if (!bodyInterface || !inWorld_ || !node_)
        return;

    if (kinematic_)
    {
        Vector3 position;
        Quaternion rotation;
        GetNextKinematicPose(position, rotation);
        bodyInterface->MoveKinematic(body_->GetID(), ToJoltVec3(position), ToJoltQuat(rotation.Normalized()), timeStep);
        hasSimulated_ = true;
    }
    else if (body_->IsDynamic() && body_->IsActive())
    {
        // The original physics damps the velocity before it adds the gravity and the forces
        body_->SetLinearVelocity(body_->GetLinearVelocity() * Pow(1.0f - Clamp(linearDamping_, 0.0f, 1.0f), timeStep));
        body_->SetAngularVelocity(body_->GetAngularVelocity() * Pow(1.0f - Clamp(angularDamping_, 0.0f, 1.0f), timeStep));
        if (useGravity_ && gravityOverride_ != Vector3::ZERO)
            bodyInterface->AddForce(body_->GetID(), ToJoltVec3(gravityOverride_ * mass_), JPH::EActivation::DontActivate);
    }
}

void RigidBody::CaptureSimulationPose()
{
    if (!body_ || !inWorld_ || kinematic_ || mass_ <= 0.0f)
        return;

    if (body_->IsActive())
    {
        previousPosition_ = currentPosition_;
        previousRotation_ = currentRotation_;
        currentPosition_ = ToVector3(body_->GetPosition());
        currentRotation_ = ToQuaternion(body_->GetRotation());
        poseChanged_ = true;
    }
    else if (previousPosition_ != currentPosition_ || previousRotation_ != currentRotation_)
    {
        // The body sleeps now: stop the blend at the final pose
        previousPosition_ = currentPosition_;
        previousRotation_ = currentRotation_;
        poseChanged_ = true;
    }
}

void RigidBody::ApplySimulationPose(float blend)
{
    if (!body_ || !inWorld_ || kinematic_ || mass_ <= 0.0f)
        return;
    if (!poseChanged_ && previousPosition_ == currentPosition_ && previousRotation_ == currentRotation_)
        return;

    poseChanged_ = false;
    const Vector3 newWorldPosition = previousPosition_.Lerp(currentPosition_, blend);
    const Quaternion newWorldRotation = previousRotation_.Slerp(currentRotation_, blend);
    RigidBody* parentRigidBody = nullptr;

    // It is possible that the RigidBody component has been kept alive via a shared pointer,
    // while its scene node has already been destroyed
    if (node_)
    {
        // If the rigid body is parented to another rigid body, can not set the transform immediately.
        // In that case store it to PhysicsWorld for delayed assignment
        Node* parent = node_->GetParent();
        if (parent != GetScene() && parent)
            parentRigidBody = parent->GetComponent<RigidBody>();

        if (!parentRigidBody)
            ApplyWorldTransform(newWorldPosition, newWorldRotation);
        else
        {
            DelayedWorldTransform delayed;
            delayed.rigidBody_ = this;
            delayed.parentRigidBody_ = parentRigidBody;
            delayed.worldPosition_ = newWorldPosition;
            delayed.worldRotation_ = newWorldRotation;
            physicsWorld_->AddDelayedWorldTransform(delayed);
        }
    }

    hasSimulated_ = true;
}

void RigidBody::ResetSimulationPose(bool position, bool rotation)
{
    if (!body_)
        return;

    if (position)
        currentPosition_ = previousPosition_ = ToVector3(body_->GetPosition());
    if (rotation)
        currentRotation_ = previousRotation_ = ToQuaternion(body_->GetRotation());
}

void RigidBody::ReleaseBody()
{
    if (body_)
    {
        // Release all constraints which refer to this body
        // Make a copy for iteration
        ea::vector<Constraint*> constraints = constraints_;
        for (auto i = constraints.begin(); i != constraints.end(); ++i)
            (*i)->ReleaseConstraint();

        RemoveBodyFromWorld();

        if (physicsWorld_)
            physicsWorld_->GetWorld()->GetBodyInterface().DestroyBody(body_->GetID());
        body_ = nullptr;
    }
}

void RigidBody::AddBodyToWorld()
{
    if (!physicsWorld_)
        return;

    URHO3D_PROFILE("AddBodyToWorld");

    if (mass_ < 0.0f)
        mass_ = 0.0f;

    JPH::BodyInterface& bodyInterface = physicsWorld_->GetWorld()->GetBodyInterface();
    if (body_)
        RemoveBodyFromWorld();
    else
    {
        lastPosition_ = node_->GetWorldPosition();
        lastRotation_ = node_->GetWorldRotation();

        // The body starts static with placeholder mass properties. UpdateMass() and ApplyBodySettings() set the real values
        JPH::BodyCreationSettings settings(new JPH::EmptyShape(), ToJoltVec3(lastPosition_), ToJoltQuat(lastRotation_.Normalized()),
            JPH::EMotionType::Static, OBJECT_LAYER_STATIC);
        settings.mAllowDynamicOrKinematic = true;
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
        settings.mMassPropertiesOverride.mMass = 1.0f;
        settings.mMassPropertiesOverride.mInertia = JPH::Mat44::sIdentity();
        settings.mUserData = reinterpret_cast<JPH::uint64>(this);
        // The original physics has no velocity limit
        settings.mMaxLinearVelocity = 1e10f;
        settings.mMaxAngularVelocity = 1e10f;
        body_ = bodyInterface.CreateBody(settings);
        if (!body_)
        {
            URHO3D_LOGERROR("Can not create a rigid body, the maximum number of bodies is reached");
            return;
        }

        // Check if CollisionShapes already exist in the node and add them to the compound shape.
        // Do not update mass yet, but do it once all shapes have been added
        ea::vector<CollisionShape*> shapes;
        node_->GetComponents<CollisionShape>(shapes);
        for (auto i = shapes.begin(); i != shapes.end(); ++i)
            (*i)->NotifyRigidBody(false);

        // Check if this node contains Constraint components that were waiting for the rigid body to be created, and signal them
        // to create themselves now
        ea::vector<Constraint*> constraints;
        node_->GetComponents<Constraint>(constraints);
        for (auto i = constraints.begin(); i != constraints.end(); ++i)
            (*i)->CreateConstraint();
    }

    UpdateMass();
    UpdateGravity();
    ApplyBodySettings();

    if (!IsEnabledEffective())
        return;

    bodyInterface.AddBody(body_->GetID(), JPH::EActivation::DontActivate);
    inWorld_ = true;
    readdBody_ = false;
    hasSimulated_ = false;
    ResetSimulationPose(true, true);
    // Build the Jolt constraints of this body
    for (Constraint* constraint : constraints_)
        constraint->ApplyFrames();

    if (mass_ > 0.0f)
    {
        // Restore the velocities that the removal from the world or the static state did not keep
        SetLinearVelocity(linearVelocity_);
        SetAngularVelocity(angularVelocity_);
    }
    else
    {
        SetLinearVelocity(Vector3::ZERO);
        SetAngularVelocity(Vector3::ZERO);
    }
    Activate();
}

void RigidBody::RemoveBodyFromWorld()
{
    if (physicsWorld_ && body_ && inWorld_)
    {
        // Jolt clears the velocities when it deactivates the body, so keep them
        linearVelocity_ = GetLinearVelocity();
        angularVelocity_ = GetAngularVelocity();
        physicsWorld_->GetWorld()->GetBodyInterface().RemoveBody(body_->GetID());
        inWorld_ = false;

        // A Jolt constraint must not refer to a body outside of the world
        for (Constraint* constraint : constraints_)
            constraint->ApplyFrames();
    }
}

}
