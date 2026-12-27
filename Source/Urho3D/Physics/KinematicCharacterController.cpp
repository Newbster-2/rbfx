// Copyright (c) 2008-2020 the Urho3D project.
// Copyright (c) 2020-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Core/Context.h"
#include "Urho3D/Graphics/DebugRenderer.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/Physics/KinematicCharacterController.h"
#include "Urho3D/Physics/PhysicsEvents.h"
#include "Urho3D/Physics/PhysicsUtils.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Scene/Scene.h"

#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace Urho3D
{

namespace
{

/// Layer and mask test of the original physics. Optionally accepts trigger bodies only.
class CharacterBodyFilter : public JPH::BodyFilter
{
public:
    CharacterBodyFilter(
        const PhysicsWorld* world, unsigned layer, unsigned mask, unsigned ignoredBody, bool triggersOnly = false)
        : group_(world->GetGroupFilter(), layer, mask)
        , ignoredBody_(ignoredBody)
        , triggersOnly_(triggersOnly)
    {
    }

    bool ShouldCollide(const JPH::BodyID& bodyID) const override
    {
        return bodyID.GetIndexAndSequenceNumber() != ignoredBody_;
    }

    bool ShouldCollideLocked(const JPH::Body& body) const override
    {
        if (triggersOnly_ && (!body.IsSensor() || body.GetUserData() == 0))
            return false;
        return group_.CanCollide(body.GetCollisionGroup());
    }

private:
    JPH::CollisionGroup group_;
    unsigned ignoredBody_;
    bool triggersOnly_;
};

/// Stops the push of dynamic bodies on a trigger character. Kinematic lifts must still carry it.
class TriggerContactListener : public JPH::CharacterContactListener
{
public:
    void OnContactAdded(const JPH::CharacterVirtual*, const JPH::CharacterContact& contact,
        JPH::CharacterContactSettings& settings) override
    {
        Apply(contact, settings);
    }

    void OnContactPersisted(const JPH::CharacterVirtual*, const JPH::CharacterContact& contact,
        JPH::CharacterContactSettings& settings) override
    {
        Apply(contact, settings);
    }

private:
    static void Apply(const JPH::CharacterContact& contact, JPH::CharacterContactSettings& settings)
    {
        if (contact.mMotionTypeB == JPH::EMotionType::Dynamic)
        {
            settings.mCanPushCharacter = false;
            settings.mCanReceiveImpulses = false;
        }
    }
};

TriggerContactListener triggerContactListener;

} // namespace

KinematicCharacterController::KinematicCharacterController(Context* context)
    : Component(context)
{
    physicsCollisionData_[PhysicsCollision::P_TRIGGER] = true;
    physicsCollisionData_[PhysicsCollision::P_CONTACTS] = VariantVector{};

    nodeCollisionData_[NodeCollision::P_TRIGGER] = true;
    nodeCollisionData_[NodeCollision::P_CONTACTS] = VariantVector{};
}

KinematicCharacterController::~KinematicCharacterController()
{
    ReleaseKinematic();
}

void KinematicCharacterController::RegisterObject(Context* context)
{
    context->AddFactoryReflection<KinematicCharacterController>(Category_Physics);

    URHO3D_ACCESSOR_ATTRIBUTE("Is Enabled", IsEnabled, SetEnabled, bool, true, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Gravity", GetGravity, SetGravity, Vector3, Vector3(0.0f, -14.0f, 0.0f), AM_DEFAULT);
    URHO3D_ATTRIBUTE("Collision Layer", int, colLayer_, 1, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Collision Mask", int, colMask_, 0xffff, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Linear Damping", GetLinearDamping, SetLinearDamping, float, 0.2f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Angular Damping", GetAngularDamping, SetAngularDamping, float, 0.2f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Height", GetHeight, SetHeight, float, 1.8f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Diameter", GetDiameter, SetDiameter, float, 0.7f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Offset", GetOffset, SetOffset, Vector3, Vector3(0.0f, 0.9f, 0.0f), AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Step Height", GetStepHeight, SetStepHeight, float, 0.4f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Max Jump Height", GetMaxJumpHeight, SetMaxJumpHeight, float, 2.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Fall Speed", GetFallSpeed, SetFallSpeed, float, 55.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Jump Speed", GetJumpSpeed, SetJumpSpeed, float, 9.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Max Slope", GetMaxSlope, SetMaxSlope, float, 45.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Is Trigger", IsTrigger, SetTrigger, bool, true, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Activate Triggers", bool, activateTriggers_, true, AM_DEFAULT);
}

void KinematicCharacterController::OnSetAttribute(const AttributeInfo& attr, const Variant& src)
{
    Serializable::OnSetAttribute(attr, src);

    readdToWorld_ = true;
}

void KinematicCharacterController::ApplyAttributes()
{
    if (readdToWorld_)
    {
        ApplySettings(true);
        if (node_)
            WarpKinematic(node_->GetWorldPosition());
        readdToWorld_ = false;
    }
    ActivateIfEnabled();
}

void KinematicCharacterController::OnSetEnabled()
{
    ActivateIfEnabled();
}

void KinematicCharacterController::ReleaseKinematic()
{
    RemoveKinematicFromWorld();
    if (shape_)
        shape_->Release();
    shape_ = nullptr;
}

void KinematicCharacterController::OnNodeSet(Node* previousNode, Node* currentNode)
{
    if (node_)
        node_->AddListener(this);
}

void KinematicCharacterController::OnSceneSet(Scene* previousScene, Scene* scene)
{
    if (scene)
    {
        if (scene == node_)
            URHO3D_LOGWARNING(GetTypeName() + " should not be created to the root scene node");

        physicsWorld_ = scene->GetOrCreateComponent<PhysicsWorld>();
        ActivateIfEnabled();
        SubscribeToEvent(
            scene, E_PHYSICSPREUPDATE, URHO3D_HANDLER(KinematicCharacterController, HandlePhysicsPreUpdate));
        SubscribeToEvent(physicsWorld_, E_PHYSICSCHARACTERSTEP,
            URHO3D_HANDLER(KinematicCharacterController, HandlePhysicsCharacterStep));
        SubscribeToEvent(
            scene, E_PHYSICSPOSTSTEP, URHO3D_HANDLER(KinematicCharacterController, HandlePhysicsPostStep));
        SubscribeToEvent(
            scene, E_PHYSICSPOSTUPDATE, URHO3D_HANDLER(KinematicCharacterController, HandlePhysicsPostUpdate));
    }
    else
    {
        RemoveKinematicFromWorld();
        UnsubscribeFromAllEvents();
    }
}

void KinematicCharacterController::HandlePhysicsPreUpdate(StringHash eventType, VariantMap& eventData)
{
    if (!IsEnabledEffective() || !character_ || eventData[PhysicsPreUpdate::P_WORLD].GetPtr() != physicsWorld_)
        return;

    const Vector3 position = node_->GetWorldPosition();
    if (!position.Equals(latestPosition_, M_LARGE_EPSILON))
        WarpKinematic(position);
}

void KinematicCharacterController::HandlePhysicsCharacterStep(StringHash eventType, VariantMap& eventData)
{
    if (!IsEnabledEffective() || !character_)
        return;

    const float timeStep = eventData[PhysicsCharacterStep::P_TIMESTEP].GetFloat();
    if (timeStep <= 0.0f)
        return;

    // shortcut: the angular velocity only decays, it does not rotate the shape.
    // The original never rotates the node by it.
    angularVelocity_ *= Pow(1.0f - angularDamping_, timeStep);

    const float damping = Pow(1.0f - linearDamping_, timeStep);
    walkIncrement_ *= damping;
    verticalVelocity_ = verticalVelocity_ * damping - gravity_.Length() * timeStep;
    verticalVelocity_ = Clamp(verticalVelocity_, -Abs(fallSpeed_), Max(currentJumpSpeed_, 0.0f));

    JPH::PhysicsSystem* system = physicsWorld_->GetWorld();
    const JPH::Vec3 up = ToJoltVec3(up_);
    character_->SetLinearVelocity(
        ToJoltVec3(walkIncrement_ / timeStep + (verticalVelocity_ > 0.0f ? jumpAxis_ : up_) * verticalVelocity_));

    JPH::CharacterVirtual::ExtendedUpdateSettings settings;
    settings.mStickToFloorStepDown = -stepHeight_ * up;
    settings.mWalkStairsStepUp = stepHeight_ * up;

    static JPH::TempAllocatorMalloc allocator;
    const JPH::RVec3 oldPosition = character_->GetPosition();
    character_->ExtendedUpdate(timeStep, ToJoltVec3(gravity_), settings,
        system->GetDefaultBroadPhaseLayerFilter(OBJECT_LAYER_MOVING),
        system->GetDefaultLayerFilter(OBJECT_LAYER_MOVING),
        CharacterBodyFilter(physicsWorld_, colLayer_, colMask_, innerBodyId_), JPH::ShapeFilter(), allocator);

    onGround_ = character_->GetGroundState() == JPH::CharacterBase::EGroundState::OnGround && verticalVelocity_ <= 0.0f;
    const float rise = JPH::Vec3(character_->GetPosition() - oldPosition).Dot(up);
    // Stop on the floor, and stop the rise at a ceiling
    if (onGround_
        || (verticalVelocity_ > 0.0f && rise < 0.5f * verticalVelocity_ * jumpAxis_.DotProduct(up_) * timeStep))
        verticalVelocity_ = 0.0f;

    // The physics step moves the inner body to the new position and gives it the matching velocity
    if (innerBodyId_ != M_MAX_UNSIGNED)
        system->GetBodyInterface().MoveKinematic(
            JPH::BodyID(innerBodyId_), character_->GetPosition(), character_->GetRotation(), timeStep);
}

void KinematicCharacterController::HandlePhysicsPostStep(StringHash eventType, VariantMap& eventData)
{
    // The scene sends the event for each physics world.
    if (!IsEnabledEffective() || eventData[PhysicsPostStep::P_WORLD].GetPtr() != physicsWorld_)
        return;

    previousPosition_ = nextPosition_;
    nextPosition_ = GetRawPosition();
}

void KinematicCharacterController::HandlePhysicsPostUpdate(StringHash eventType, VariantMap& eventData)
{
    if (!IsEnabledEffective() || !character_ || eventData[PhysicsPostUpdate::P_WORLD].GetPtr() != physicsWorld_)
        return;

    // An event handler can remove this component
    const SharedPtr<KinematicCharacterController> keepAlive(this);
    ActivateTriggers();
    if (!node_ || !physicsWorld_)
        return;

    if (physicsWorld_->GetInterpolation())
    {
        const float timeStep = eventData[PhysicsPostUpdate::P_TIMESTEP].GetFloat();
        const float overtime = eventData[PhysicsPostUpdate::P_OVERTIME].GetFloat();
        const float updateFrequency = physicsWorld_->GetFps();
        positionOffset_ = Smooth(positionOffset_, Vector3::ZERO, smoothingConstant_ * timeStep);
        latestPosition_ = Lerp(previousPosition_, nextPosition_, overtime * updateFrequency) + positionOffset_;
    }
    else
        latestPosition_ = nextPosition_;

    node_->SetWorldPosition(latestPosition_);
}

void KinematicCharacterController::SendCollisionEvent(
    StringHash physicsEvent, StringHash nodeEvent, RigidBody* otherBody)
{
    if (!otherBody)
        return;

    const SharedPtr<Node> node(GetNode());
    const SharedPtr<Node> otherNode(otherBody->GetNode());
    {
        using namespace PhysicsCollision;
        physicsCollisionData_[P_NODEB] = otherNode;
        physicsCollisionData_[P_BODYB] = otherBody;
        SendEvent(physicsEvent, physicsCollisionData_);
    }

    if (node)
    {
        using namespace NodeCollision;
        nodeCollisionData_[P_BODY].Clear();
        nodeCollisionData_[P_OTHERNODE] = otherNode;
        nodeCollisionData_[P_OTHERBODY] = otherBody;
        node->SendEvent(nodeEvent, nodeCollisionData_);
    }
    if (otherNode)
    {
        using namespace NodeCollision;
        nodeCollisionData_[P_BODY] = otherBody;
        nodeCollisionData_[P_OTHERNODE] = node;
        nodeCollisionData_[P_OTHERBODY].Clear();
        otherNode->SendEvent(nodeEvent, nodeCollisionData_);
    }
}

void KinematicCharacterController::ActivateTriggers()
{
    if (!activateTriggers_ || !physicsWorld_ || !character_)
        return;

    physicsCollisionData_[PhysicsCollision::P_NODEA] = GetNode();
    physicsCollisionData_[PhysicsCollision::P_BODYA] = static_cast<RigidBody*>(nullptr);

    JPH::PhysicsSystem* system = physicsWorld_->GetWorld();
    JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> collector;
    system->GetNarrowPhaseQuery().CollideShape(character_->GetShape(), JPH::Vec3::sReplicate(1.0f),
        JPH::RMat44::sRotationTranslation(character_->GetRotation(), character_->GetPosition()),
        JPH::CollideShapeSettings(), character_->GetPosition(), collector,
        system->GetDefaultBroadPhaseLayerFilter(OBJECT_LAYER_MOVING),
        system->GetDefaultLayerFilter(OBJECT_LAYER_MOVING),
        CharacterBodyFilter(physicsWorld_, colLayer_, colMask_, innerBodyId_, true));

    // Collect the bodies first: an event handler can remove bodies
    ea::vector<SharedPtr<RigidBody>> bodies;
    for (const JPH::CollideShapeResult& hit : collector.mHits)
    {
        const JPH::uint64 userData = system->GetBodyInterface().GetUserData(hit.mBodyID2);
        if (userData)
            bodies.emplace_back(reinterpret_cast<RigidBody*>(userData));
    }

    // Update the contact list before the events, because an event handler can remove this component
    activeTriggerFlag_ = !activeTriggerFlag_;
    ea::vector<ea::pair<SharedPtr<RigidBody>, StringHash>> events;
    for (const SharedPtr<RigidBody>& body : bodies)
    {
        auto itPair = activeTriggerContacts_.emplace(body, activeTriggerFlag_);
        if (itPair.second)
            events.emplace_back(body, E_PHYSICSCOLLISIONSTART);
        else if (itPair.first->second != activeTriggerFlag_)
        {
            itPair.first->second = activeTriggerFlag_;
            events.emplace_back(body, E_PHYSICSCOLLISION);
        }
    }
    for (auto it = activeTriggerContacts_.begin(); it != activeTriggerContacts_.end();)
    {
        if (it->second != activeTriggerFlag_)
        {
            events.emplace_back(it->first, E_PHYSICSCOLLISIONEND);
            it = activeTriggerContacts_.erase(it);
        }
        else
            ++it;
    }

    // An event handler can remove this component or its node
    const SharedPtr<KinematicCharacterController> keepAlive(this);
    for (const auto& [body, event] : events)
    {
        const StringHash nodeEvent = event == E_PHYSICSCOLLISIONSTART ? E_NODECOLLISIONSTART
            : event == E_PHYSICSCOLLISION                           ? E_NODECOLLISION
                                                                    : E_NODECOLLISIONEND;
        SendCollisionEvent(event, nodeEvent, body);
        if (!node_)
            return;
    }
}

JPH::Shape* KinematicCharacterController::GetOrCreateShape()
{
    if (!shape_)
        ResetShape();
    return shape_;
}

void KinematicCharacterController::ResetShape()
{
    const float radius = Max(diameter_, 0.02f) * 0.5f;
    const float halfHeight = GetHalfHeight();
    JPH::Shape* shape = halfHeight > 0.0f ? static_cast<JPH::Shape*>(new JPH::CapsuleShape(halfHeight, radius))
                                          : static_cast<JPH::Shape*>(new JPH::SphereShape(radius));
    shape->AddRef();
    if (shape_)
        shape_->Release();
    shape_ = shape;

    if (character_ && physicsWorld_)
    {
        JPH::PhysicsSystem* system = physicsWorld_->GetWorld();
        static JPH::TempAllocatorMalloc allocator;
        character_->SetShape(shape_, FLT_MAX, system->GetDefaultBroadPhaseLayerFilter(OBJECT_LAYER_MOVING),
            system->GetDefaultLayerFilter(OBJECT_LAYER_MOVING),
            CharacterBodyFilter(physicsWorld_, colLayer_, colMask_, innerBodyId_), JPH::ShapeFilter(), allocator);
        UpdateInnerBody();
    }
}

void KinematicCharacterController::ActivateIfEnabled()
{
    const bool isEnabled = IsEnabledEffective();
    if (isEnabled != IsAddedToWorld())
    {
        if (isEnabled)
            AddKinematicToWorld();
        else
            RemoveKinematicFromWorld();
    }
}

void KinematicCharacterController::AddKinematicToWorld()
{
    if (!physicsWorld_ || !node_ || character_)
        return;

    JPH::CharacterVirtualSettings settings;
    settings.mShape = GetOrCreateShape();
    // Only contacts on the lower cap support the character
    settings.mSupportingVolume = JPH::Plane(JPH::Vec3::sAxisY(), GetHalfHeight());
    character_ = ea::make_unique<JPH::CharacterVirtual>(&settings,
        ToJoltVec3(node_->GetWorldPosition() + colShapeOffset_), JPH::Quat::sIdentity(), physicsWorld_->GetWorld());

    ApplySettings(false);
    WarpKinematic(node_->GetWorldPosition());
    UpdateInnerBody();
}

void KinematicCharacterController::ApplySettings(bool readdToWorld)
{
    if (!character_ || !node_)
        return;

    // A zero gravity keeps the last up direction, as in the original physics
    if (gravity_ != Vector3::ZERO)
        up_ = -gravity_.Normalized();
    character_->SetUp(ToJoltVec3(up_));
    character_->SetRotation(ToJoltQuat(Quaternion(Vector3::UP, up_)));
    character_->SetMaxSlopeAngle(M_DEGTORAD * maxSlope_);
    // A trigger character does not push dynamic bodies. A non-trigger one has the Jolt default strength.
    character_->SetMass(trigger_ ? 0.0f : 70.0f);
    character_->SetMaxStrength(trigger_ ? 0.0f : 100.0f);
    character_->SetListener(trigger_ ? &triggerContactListener : nullptr);

    if (readdToWorld)
        UpdateInnerBody();
}

void KinematicCharacterController::UpdateInnerBody()
{
    DestroyInnerBody();
    if (!character_ || !physicsWorld_)
        return;

    // CharacterVirtual can own an inner body, but its destructor then needs a live PhysicsSystem.
    // The world can be destroyed first, so this component owns the body.
    JPH::BodyCreationSettings settings(shape_, character_->GetPosition(), character_->GetRotation(),
        JPH::EMotionType::Kinematic, OBJECT_LAYER_MOVING);
    settings.mIsSensor = trigger_;
    settings.mAllowSleeping = false;
    settings.mCollisionGroup = JPH::CollisionGroup(physicsWorld_->GetGroupFilter(), colLayer_, colMask_);
    // The user data stays 0: PhysicsWorld queries hit the character with a null body, as the original ray hit does.
    const JPH::BodyID id =
        physicsWorld_->GetWorld()->GetBodyInterface().CreateAndAddBody(settings, JPH::EActivation::Activate);
    if (id.IsInvalid())
        URHO3D_LOGERROR("Can not create the character body, the maximum number of bodies is reached");
    else
        innerBodyId_ = id.GetIndexAndSequenceNumber();
}

void KinematicCharacterController::DestroyInnerBody()
{
    // A destroyed world already destroyed its bodies
    if (physicsWorld_ && innerBodyId_ != M_MAX_UNSIGNED)
    {
        JPH::BodyInterface& bodyInterface = physicsWorld_->GetWorld()->GetBodyInterface();
        bodyInterface.RemoveBody(JPH::BodyID(innerBodyId_));
        bodyInterface.DestroyBody(JPH::BodyID(innerBodyId_));
    }
    innerBodyId_ = M_MAX_UNSIGNED;
}

void KinematicCharacterController::RemoveKinematicFromWorld()
{
    DestroyInnerBody();
    character_.reset();
}

bool KinematicCharacterController::IsAddedToWorld() const
{
    return character_ != nullptr;
}

void KinematicCharacterController::SetCollisionLayer(unsigned layer)
{
    SetCollisionLayerAndMask(layer, colMask_);
}

void KinematicCharacterController::SetCollisionMask(unsigned mask)
{
    SetCollisionLayerAndMask(colLayer_, mask);
}

void KinematicCharacterController::SetCollisionLayerAndMask(unsigned layer, unsigned mask)
{
    if (layer == colLayer_ && mask == colMask_)
        return;
    colLayer_ = layer;
    colMask_ = mask;
    UpdateInnerBody();
}

void KinematicCharacterController::SetTrigger(bool enable)
{
    if (enable == trigger_)
        return;
    trigger_ = enable;
    if (character_)
        ApplySettings(true);
}

bool KinematicCharacterController::IsTrigger() const
{
    return trigger_;
}

Vector3 KinematicCharacterController::GetRawPosition() const
{
    return character_ ? ToVector3(character_->GetPosition()) - colShapeOffset_ : nextPosition_;
}

void KinematicCharacterController::AdjustRawPosition(const Vector3& offset, float smoothConstant)
{
    smoothingConstant_ = smoothConstant;
    positionOffset_ -= offset;
    WarpKinematic(GetRawPosition() + offset);
    if (node_)
        node_->SetWorldPosition(latestPosition_);
}

void KinematicCharacterController::WarpKinematic(const Vector3& position)
{
    latestPosition_ = position + positionOffset_;
    previousPosition_ = position;
    nextPosition_ = position;

    if (character_ && physicsWorld_)
    {
        character_->SetPosition(ToJoltVec3(position + colShapeOffset_));
        if (innerBodyId_ != M_MAX_UNSIGNED)
            physicsWorld_->GetWorld()->GetBodyInterface().SetPositionAndRotation(JPH::BodyID(innerBodyId_),
                character_->GetPosition(), character_->GetRotation(), JPH::EActivation::DontActivate);
    }
}

void KinematicCharacterController::SetLinearDamping(float linearDamping)
{
    linearDamping_ = Clamp(linearDamping, 0.0f, 1.0f);
}

void KinematicCharacterController::SetAngularDamping(float angularDamping)
{
    angularDamping_ = Clamp(angularDamping, 0.0f, 1.0f);
}

void KinematicCharacterController::SetGravity(const Vector3& gravity)
{
    if (gravity == gravity_)
        return;
    gravity_ = gravity;
    if (character_)
        ApplySettings(false);
}

float KinematicCharacterController::GetHalfHeight() const
{
    return Max(height_ - diameter_, 0.0f) * 0.5f;
}

void KinematicCharacterController::ResetSize()
{
    ResetShape();
    if (character_)
        character_->SetSupportingVolume(JPH::Plane(JPH::Vec3::sAxisY(), GetHalfHeight()));
}

void KinematicCharacterController::SetHeight(float height)
{
    if (height == height_)
        return;
    height_ = height;
    ResetSize();
}

void KinematicCharacterController::SetDiameter(float diameter)
{
    if (diameter == diameter_)
        return;
    diameter_ = diameter;
    ResetSize();
}

void KinematicCharacterController::SetActivateTriggers(bool activateTriggers)
{
    activateTriggers_ = activateTriggers;
}

void KinematicCharacterController::SetOffset(const Vector3& offset)
{
    if (offset == colShapeOffset_)
        return;
    const Vector3 position = GetRawPosition();
    colShapeOffset_ = offset;
    if (character_)
        WarpKinematic(position);
}

void KinematicCharacterController::SetStepHeight(float stepHeight)
{
    stepHeight_ = stepHeight;
}

void KinematicCharacterController::SetMaxJumpHeight(float maxJumpHeight)
{
    // The original physics stores this value and does not use it
    maxJumpHeight_ = maxJumpHeight;
}

void KinematicCharacterController::SetFallSpeed(float fallSpeed)
{
    fallSpeed_ = fallSpeed;
}

void KinematicCharacterController::SetJumpSpeed(float jumpSpeed)
{
    jumpSpeed_ = jumpSpeed;
    currentJumpSpeed_ = jumpSpeed;
}

void KinematicCharacterController::SetMaxSlope(float maxSlope)
{
    maxSlope_ = maxSlope;
    if (character_)
        character_->SetMaxSlopeAngle(M_DEGTORAD * maxSlope_);
}

void KinematicCharacterController::SetWalkIncrement(const Vector3& walkDir)
{
    walkIncrement_ = walkDir;
}

bool KinematicCharacterController::OnGround() const
{
    return onGround_ && verticalVelocity_ == 0.0f;
}

void KinematicCharacterController::Jump(const Vector3& jump)
{
    currentJumpSpeed_ = jump == Vector3::ZERO ? jumpSpeed_ : jump.Length();
    verticalVelocity_ = currentJumpSpeed_;
    jumpAxis_ = jump == Vector3::ZERO ? up_ : jump.Normalized();
}

bool KinematicCharacterController::CanJump() const
{
    return OnGround();
}

void KinematicCharacterController::ApplyImpulse(const Vector3& impulse)
{
    Jump(impulse);
}

void KinematicCharacterController::SetAngularVelocity(const Vector3& velocity)
{
    angularVelocity_ = velocity;
}

const Vector3 KinematicCharacterController::GetAngularVelocity() const
{
    return angularVelocity_;
}

void KinematicCharacterController::SetLinearVelocity(const Vector3& velocity)
{
    // As in the original physics, the horizontal part is a walk increment and the vertical part is a speed
    const float vertical = velocity.DotProduct(up_);
    walkIncrement_ = velocity - up_ * vertical;
    if (vertical != 0.0f || velocity == Vector3::ZERO)
        verticalVelocity_ = vertical;
}

const Vector3 KinematicCharacterController::GetLinearVelocity() const
{
    return walkIncrement_ + up_ * verticalVelocity_;
}

void KinematicCharacterController::DrawDebugGeometry()
{
    Scene* scene = GetScene();
    DrawDebugGeometry(scene ? scene->GetComponent<DebugRenderer>() : nullptr, true);
}

void KinematicCharacterController::DrawDebugGeometry(DebugRenderer* debug, bool depthTest)
{
    if (debug && character_)
        DrawDebugShape(debug, shape_, ToVector3(character_->GetPosition()), ToQuaternion(character_->GetRotation()),
            Color::GREEN, depthTest);
}

}
