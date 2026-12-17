// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Core/Context.h"
#include "Urho3D/Core/Profiler.h"
#include "Urho3D/Graphics/DebugRenderer.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/Physics/Constraint.h"
#include "Urho3D/Physics/PhysicsEvents.h"
#include "Urho3D/Physics/PhysicsUtils.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Physics/RigidBody.h"
#include "Urho3D/Scene/Scene.h"

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace Urho3D
{

static const char* typeNames[] =
{
    "Point",
    "Hinge",
    "Slider",
    "ConeTwist",
    "Distance",
    nullptr
};

static const char* motorModeNames[] =
{
    "Off",
    "Velocity",
    "Position",
    nullptr
};

Constraint::Constraint(Context* context) :
    Component(context),
    constraintType_(CONSTRAINT_POINT),
    position_(Vector3::ZERO),
    rotation_(Quaternion::IDENTITY),
    otherPosition_(Vector3::ZERO),
    otherRotation_(Quaternion::IDENTITY),
    highLimit_(Vector2::ZERO),
    lowLimit_(Vector2::ZERO),
    erp_(0.0f),
    cfm_(0.0f),
    otherBodyNodeID_(0),
    disableCollision_(false),
    recreateConstraint_(true),
    framesDirty_(false),
    retryCreation_(false)
{
}

Constraint::~Constraint()
{
    ReleaseConstraint();

    if (physicsWorld_)
        physicsWorld_->RemoveConstraint(this);
}

void Constraint::RegisterObject(Context* context)
{
    context->AddFactoryReflection<Constraint>(Category_Physics);

    URHO3D_ACCESSOR_ATTRIBUTE("Is Enabled", IsEnabled, SetEnabled, bool, true, AM_DEFAULT);
    URHO3D_ENUM_ATTRIBUTE_EX("Constraint Type", constraintType_, MarkConstraintDirty, typeNames, CONSTRAINT_POINT, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Position", Vector3, position_, AdjustOtherBodyPosition, Vector3::ZERO, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Rotation", Quaternion, rotation_, MarkFramesDirty, Quaternion::IDENTITY, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Other Body Position", Vector3, otherPosition_, MarkFramesDirty, Vector3::ZERO, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Other Body Rotation", Quaternion, otherRotation_, MarkFramesDirty, Quaternion::IDENTITY, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Other Body NodeID", unsigned, otherBodyNodeID_, MarkConstraintDirty, 0, AM_DEFAULT | AM_NODEID);
    URHO3D_ACCESSOR_ATTRIBUTE("High Limit", GetHighLimit, SetHighLimit, Vector2, Vector2::ZERO, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Low Limit", GetLowLimit, SetLowLimit, Vector2, Vector2::ZERO, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("ERP Parameter", GetERP, SetERP, float, 0.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("CFM Parameter", GetCFM, SetCFM, float, 0.0f, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Disable Collision", bool, disableCollision_, MarkConstraintDirty, false, AM_DEFAULT);
    URHO3D_ENUM_ACCESSOR_ATTRIBUTE("Motor Mode", GetMotorMode, SetMotorMode, ConstraintMotorMode, motorModeNames,
        CONSTRAINT_MOTOR_OFF, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Motor Target Velocity", GetMotorTargetVelocity, SetMotorTargetVelocity, float, 0.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Motor Target Position", GetMotorTargetPosition, SetMotorTargetPosition, float, 0.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Motor Max Force", GetMotorMaxForce, SetMotorMaxForce, float, M_LARGE_VALUE, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Motor Spring Frequency", GetMotorSpringFrequency, SetMotorSpringFrequency, float, 2.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Motor Spring Damping", GetMotorSpringDamping, SetMotorSpringDamping, float, 1.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Limit Spring Frequency", GetLimitSpringFrequency, SetLimitSpringFrequency, float, 0.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Limit Spring Damping", GetLimitSpringDamping, SetLimitSpringDamping, float, 1.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Break Force", GetBreakForce, SetBreakForce, float, 0.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Break Torque", GetBreakTorque, SetBreakTorque, float, 0.0f, AM_DEFAULT);
}

void Constraint::ApplyAttributes()
{
    if (recreateConstraint_)
    {
        if (otherBody_)
            otherBody_->RemoveConstraint(this);

        otherBody_.Reset();

        Scene* scene = GetScene();
        if (scene && otherBodyNodeID_)
        {
            Node* otherNode = scene->GetNode(otherBodyNodeID_);
            if (otherNode)
                otherBody_ = otherNode->GetComponent<RigidBody>();
        }

        CreateConstraint();
    }
    else if (framesDirty_)
    {
        ApplyFrames();
        framesDirty_ = false;
    }
}

void Constraint::OnSetEnabled()
{
    if (!constraint_)
        return;

    constraint_->SetEnabled(IsEnabledEffective());
    ActivateBodies();
}

void Constraint::GetDependencyNodes(ea::vector<Node*>& dest)
{
    if (otherBody_ && otherBody_->GetNode())
        dest.push_back(otherBody_->GetNode());
}

void Constraint::DrawDebugGeometry(DebugRenderer* debug, bool depthTest)
{
    if (debug && constraint_)
        DrawDebugConstraint(debug, constraint_, depthTest);
}

void Constraint::SetConstraintType(ConstraintType type)
{
    if (type != constraintType_ || !constraint_)
    {
        constraintType_ = type;
        CreateConstraint();
    }
}

void Constraint::SetOtherBody(RigidBody* body)
{
    if (otherBody_ != body)
    {
        if (otherBody_)
            otherBody_->RemoveConstraint(this);

        otherBody_ = body;

        // Update the connected body attribute
        Node* otherNode = otherBody_ ? otherBody_->GetNode() : nullptr;
        otherBodyNodeID_ = otherNode ? otherNode->GetID() : 0;

        CreateConstraint();
    }
}

void Constraint::SetPosition(const Vector3& position)
{
    if (position != position_)
    {
        position_ = position;
        ApplyFrames();
    }
}

void Constraint::SetRotation(const Quaternion& rotation)
{
    if (rotation != rotation_)
    {
        rotation_ = rotation;
        ApplyFrames();
    }
}

void Constraint::SetAxis(const Vector3& axis)
{
    switch (constraintType_)
    {
    case CONSTRAINT_POINT:
    case CONSTRAINT_HINGE:
        rotation_ = Quaternion(Vector3::FORWARD, axis);
        break;

    case CONSTRAINT_SLIDER:
    case CONSTRAINT_CONETWIST:
        rotation_ = Quaternion(Vector3::RIGHT, axis);
        break;

    default:
        break;
    }

    ApplyFrames();
}

void Constraint::SetOtherPosition(const Vector3& position)
{
    if (position != otherPosition_)
    {
        otherPosition_ = position;
        ApplyFrames();
    }
}

void Constraint::SetOtherRotation(const Quaternion& rotation)
{
    if (rotation != otherRotation_)
    {
        otherRotation_ = rotation;
        ApplyFrames();
    }
}

void Constraint::SetOtherAxis(const Vector3& axis)
{
    switch (constraintType_)
    {
    case CONSTRAINT_POINT:
    case CONSTRAINT_HINGE:
        otherRotation_ = Quaternion(Vector3::FORWARD, axis);
        break;

    case CONSTRAINT_SLIDER:
    case CONSTRAINT_CONETWIST:
        otherRotation_ = Quaternion(Vector3::RIGHT, axis);
        break;

    default:
        break;
    }

    ApplyFrames();
}

void Constraint::SetWorldPosition(const Vector3& position)
{
    if (!created_ || !ownBody_ || !node_)
    {
        URHO3D_LOGWARNING("Constraint not created, world position could not be stored");
        return;
    }

    position_ = ownBody_->GetRotation().Inverse() * (position - ownBody_->GetPosition()) / cachedWorldScale_;
    if (otherBody_ && otherBody_->GetNode())
    {
        otherPosition_ = otherBody_->GetRotation().Inverse() * (position - otherBody_->GetPosition())
            / otherBody_->GetNode()->GetWorldScale();
    }
    else
        otherPosition_ = position;
    ApplyFrames();
}

void Constraint::SetHighLimit(const Vector2& limit)
{
    if (limit != highLimit_)
    {
        highLimit_ = limit;
        ApplyFrames();
    }
}

void Constraint::SetLowLimit(const Vector2& limit)
{
    if (limit != lowLimit_)
    {
        lowLimit_ = limit;
        ApplyFrames();
    }
}

void Constraint::SetERP(float erp)
{
    erp = Max(erp, 0.0f);

    if (erp != erp_)
    {
        erp_ = erp;
        ApplyFrames();
    }
}

void Constraint::SetCFM(float cfm)
{
    cfm = Max(cfm, 0.0f);

    if (cfm != cfm_)
    {
        cfm_ = cfm;
        ApplyFrames();
    }
}

void Constraint::SetDisableCollision(bool disable)
{
    if (disable != disableCollision_)
    {
        disableCollision_ = disable;
        CreateConstraint();
    }
}

void Constraint::SetMotorMode(ConstraintMotorMode mode)
{
    if (mode != motorMode_)
    {
        motorMode_ = mode;
        ResetMotorImpulses();
        ApplyMotor();
    }
}

void Constraint::SetMotorTargetVelocity(float velocity)
{
    if (velocity != motorTargetVelocity_)
    {
        motorTargetVelocity_ = velocity;
        ResetMotorImpulses();
        ApplyMotor();
    }
}

void Constraint::SetMotorTargetPosition(float position)
{
    if (position != motorTargetPosition_)
    {
        motorTargetPosition_ = position;
        ApplyMotor();
    }
}

void Constraint::SetMotorMaxForce(float force)
{
    force = Max(force, 0.0f);

    if (force != motorMaxForce_)
    {
        motorMaxForce_ = force;
        ApplyMotor();
    }
}

void Constraint::SetMotorSpringFrequency(float frequency)
{
    frequency = Max(frequency, 0.0f);

    if (frequency != motorSpringFrequency_)
    {
        motorSpringFrequency_ = frequency;
        ApplyMotor();
    }
}

void Constraint::SetMotorSpringDamping(float damping)
{
    damping = Max(damping, 0.0f);

    if (damping != motorSpringDamping_)
    {
        motorSpringDamping_ = damping;
        ApplyMotor();
    }
}

void Constraint::SetLimitSpringFrequency(float frequency)
{
    frequency = Max(frequency, 0.0f);

    if (frequency != limitSpringFrequency_)
    {
        limitSpringFrequency_ = frequency;
        ApplyFrames();
    }
}

void Constraint::SetLimitSpringDamping(float damping)
{
    damping = Max(damping, 0.0f);

    if (damping != limitSpringDamping_)
    {
        limitSpringDamping_ = damping;
        ApplyFrames();
    }
}

void Constraint::SetBreakForce(float force)
{
    breakForce_ = Max(force, 0.0f);
}

void Constraint::SetBreakTorque(float torque)
{
    breakTorque_ = Max(torque, 0.0f);
}

bool Constraint::IsOverBreakLimit(float timeStep) const
{
    if (!constraint_ || !constraint_->GetEnabled() || timeStep <= 0.0f || (breakForce_ <= 0.0f && breakTorque_ <= 0.0f))
        return false;

    // Jolt keeps the impulse each part applied in the last step. Motors are left out: driving is not holding.
    float force = 0.0f;
    float torque = 0.0f;
    switch (constraint_->GetSubType())
    {
    case JPH::EConstraintSubType::Point:
        force = static_cast<const JPH::PointConstraint*>(constraint_)->GetTotalLambdaPosition().Length();
        break;

    case JPH::EConstraintSubType::Hinge:
        {
            const auto* hinge = static_cast<const JPH::HingeConstraint*>(constraint_);
            const JPH::Vector<2> rotation = hinge->GetTotalLambdaRotation();
            force = hinge->GetTotalLambdaPosition().Length();
            torque = JPH::Vec3(rotation[0], rotation[1], hinge->GetTotalLambdaRotationLimits()).Length();
        }
        break;

    case JPH::EConstraintSubType::SixDOF:
        {
            const auto* slider = static_cast<const JPH::SixDOFConstraint*>(constraint_);
            force = slider->GetTotalLambdaPosition().Length();
            torque = slider->GetTotalLambdaRotation().Length();
        }
        break;

    case JPH::EConstraintSubType::SwingTwist:
        {
            const auto* coneTwist = static_cast<const JPH::SwingTwistConstraint*>(constraint_);
            force = coneTwist->GetTotalLambdaPosition().Length();
            torque = JPH::Vec3(coneTwist->GetTotalLambdaTwist(), coneTwist->GetTotalLambdaSwingY(),
                coneTwist->GetTotalLambdaSwingZ()).Length();
        }
        break;

    case JPH::EConstraintSubType::Distance:
        force = Abs(static_cast<const JPH::DistanceConstraint*>(constraint_)->GetTotalLambdaPosition());
        break;

    default:
        break;
    }

    return (breakForce_ > 0.0f && force > breakForce_ * timeStep) || (breakTorque_ > 0.0f && torque > breakTorque_ * timeStep);
}

void Constraint::Break()
{
    // Keep the node alive while handlers run: one may remove it
    WeakPtr<Node> node(node_);
    SetEnabled(false);
    if (!node)
        return;

    using namespace ConstraintBroken;

    VariantMap& eventData = GetEventDataMap();
    eventData[P_CONSTRAINT] = this;
    eventData[P_NODE] = node.Get();
    eventData[P_OTHERNODE] = otherBody_ ? otherBody_->GetNode() : nullptr;
    node->SendEvent(E_CONSTRAINTBROKEN, eventData);
}

void Constraint::ResetMotorImpulses()
{
    // A motor that pushes into a limit collects large opposite impulses. Warm starting then holds the body at the limit.
    if (constraint_)
        constraint_->ResetWarmStart();
}

void Constraint::ApplyMotor()
{
    if (!constraint_)
        return;

    // Use the type of the Jolt constraint: the type attribute can change before the rebuild
    const JPH::EMotorState state = motorMode_ == CONSTRAINT_MOTOR_VELOCITY ? JPH::EMotorState::Velocity
        : motorMode_ == CONSTRAINT_MOTOR_POSITION ? JPH::EMotorState::Position
        : JPH::EMotorState::Off;
    const auto setup = [this](JPH::MotorSettings& motor)
    {
        motor.mSpringSettings.mFrequency = motorSpringFrequency_;
        motor.mSpringSettings.mDamping = motorSpringDamping_;
        motor.SetForceLimit(motorMaxForce_);
        motor.SetTorqueLimit(motorMaxForce_);
    };

    if (constraint_->GetSubType() == JPH::EConstraintSubType::Hinge)
    {
        auto* hinge = static_cast<JPH::HingeConstraint*>(constraint_);
        setup(hinge->GetMotorSettings());
        hinge->SetMotorState(state);
        hinge->SetTargetAngularVelocity(motorTargetVelocity_ * M_DEGTORAD);
        // The Jolt zero angle is in the middle of the limits
        const float center = lowLimit_.x_ <= highLimit_.x_ ? (lowLimit_.x_ + highLimit_.x_) * 0.5f : 0.0f;
        hinge->SetTargetAngle(std::remainder((motorTargetPosition_ - center) * M_DEGTORAD, 2.0f * JPH::JPH_PI));
    }
    else if (constraint_->GetSubType() == JPH::EConstraintSubType::SixDOF)
    {
        constexpr auto axis = JPH::SixDOFConstraintSettings::EAxis::TranslationX;
        auto* slider = static_cast<JPH::SixDOFConstraint*>(constraint_);
        setup(slider->GetMotorSettings(axis));
        slider->SetMotorState(axis, state);
        slider->SetTargetVelocityCS(JPH::Vec3(motorTargetVelocity_, 0.0f, 0.0f));
        slider->SetTargetPositionCS(JPH::Vec3(motorTargetPosition_, 0.0f, 0.0f));
    }

    ActivateBodies();
}

Vector3 Constraint::GetWorldPosition() const
{
    if (!created_ || !ownBody_)
        return Vector3::ZERO;

    return ownBody_->GetPosition() + ownBody_->GetRotation() * (position_ * cachedWorldScale_);
}

void Constraint::ReleaseConstraint()
{
    ReleaseJoint();
    created_ = false;

    if (ownBody_)
        ownBody_->RemoveConstraint(this);
    if (otherBody_)
        otherBody_->RemoveConstraint(this);
}

void Constraint::ReleaseJoint()
{
    if (!constraint_)
        return;

    // An expired world has released all constraints in its destructor
    if (physicsWorld_)
    {
        physicsWorld_->GetWorld()->RemoveConstraint(constraint_);
        if (disabledPair_)
        {
            physicsWorld_->SetBodyPairDisabled(disabledPair_, false);
            InvalidateContacts();
        }
    }

    constraint_ = nullptr;
    disabledPair_ = 0;
    ActivateBodies();
}

void Constraint::ActivateBodies()
{
    if (ownBody_)
        ownBody_->Activate();
    if (otherBody_)
        otherBody_->Activate();
}

void Constraint::InvalidateContacts()
{
    // Jolt reuses cached contacts and does not validate them again
    JPH::BodyInterface& bodyInterface = physicsWorld_->GetWorld()->GetBodyInterface();
    for (RigidBody* body : {ownBody_.Get(), otherBody_.Get()})
    {
        if (body && body->IsInWorld())
            bodyInterface.InvalidateContactCache(body->GetBody()->GetID());
    }
}

void Constraint::ApplyFrames()
{
    // Jolt constraints are cheap and keep no state in local space, so every change builds a new one
    ReleaseJoint();

    if (!created_ || !node_ || !physicsWorld_ || !ownBody_ || !ownBody_->IsInWorld())
        return;
    if (otherBody_ && (otherBody_ == ownBody_ || !otherBody_->IsInWorld() || !otherBody_->GetNode()))
        return;

    cachedWorldScale_ = node_->GetWorldScale();

    // Body 1 is the other body and body 2 is the own body. Jolt then measures the own body relative to the other one.
    JPH::Body& body1 = otherBody_ ? *otherBody_->GetBody() : JPH::Body::sFixedToWorld;
    JPH::Body& body2 = *ownBody_->GetBody();

    const JPH::Vec3 position1 = ToJoltVec3(otherBody_
        ? otherPosition_ * otherBody_->GetNode()->GetWorldScale() - otherBody_->GetCenterOfMass()
        : otherPosition_);
    const JPH::Vec3 position2 = ToJoltVec3(position_ * cachedWorldScale_ - ownBody_->GetCenterOfMass());
    const auto axis1 = [this](const Vector3& axis) { return ToJoltVec3(otherRotation_.Normalized() * axis); };
    const auto axis2 = [this](const Vector3& axis) { return ToJoltVec3(rotation_.Normalized() * axis); };

    // CFM > 0 makes the hinge and slider limits soft, as the original ERP and CFM do. ERP 0 is the original default.
    // A limit spring frequency replaces both.
    // shortcut: ERP without CFM, point, cone twist and the slider rotation limit stay stored only.
    // Use motor or swing twist springs if a game needs them.
    JPH::SpringSettings limitSpring;
    if (limitSpringFrequency_ > 0.0f)
        limitSpring = JPH::SpringSettings(JPH::ESpringMode::FrequencyAndDamping, limitSpringFrequency_, limitSpringDamping_);
    else if (cfm_ > 0.0f)
    {
        const float step = 1.0f / physicsWorld_->GetFps();
        const float erp = erp_ > 0.0f ? Min(erp_, 1.0f) : 0.2f;
        limitSpring = JPH::SpringSettings(JPH::ESpringMode::StiffnessAndDamping, erp / (cfm_ * step), (1.0f - erp) / cfm_);
    }

    switch (constraintType_)
    {
    case CONSTRAINT_POINT:
        {
            JPH::PointConstraintSettings settings;
            settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
            settings.mPoint1 = JPH::RVec3(position1);
            settings.mPoint2 = JPH::RVec3(position2);
            constraint_ = settings.Create(body1, body2);
        }
        break;

    case CONSTRAINT_HINGE:
        {
            // Jolt limits must contain 0. Turn the zero angle to the middle of the range. Low > high means no limit.
            const bool limited = lowLimit_.x_ <= highLimit_.x_;
            const float center = limited ? (lowLimit_.x_ + highLimit_.x_) * 0.5f : 0.0f;
            const float half = limited ? Min((highLimit_.x_ - lowLimit_.x_) * 0.5f * M_DEGTORAD, JPH::JPH_PI) : JPH::JPH_PI;

            JPH::HingeConstraintSettings settings;
            settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
            settings.mPoint1 = JPH::RVec3(position1);
            settings.mPoint2 = JPH::RVec3(position2);
            settings.mHingeAxis1 = axis1(Vector3::FORWARD);
            settings.mNormalAxis1 = axis1(Quaternion(center, Vector3::FORWARD) * Vector3::RIGHT);
            settings.mHingeAxis2 = axis2(Vector3::FORWARD);
            settings.mNormalAxis2 = axis2(Vector3::RIGHT);
            settings.mLimitsMin = -half;
            settings.mLimitsMax = half;
            settings.mLimitsSpringSettings = limitSpring;
            constraint_ = settings.Create(body1, body2);
        }
        break;

    case CONSTRAINT_SLIDER:
        {
            using EAxis = JPH::SixDOFConstraintSettings::EAxis;

            JPH::SixDOFConstraintSettings settings;
            settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
            settings.mPosition1 = JPH::RVec3(position1);
            settings.mPosition2 = JPH::RVec3(position2);
            settings.mAxisX1 = axis1(Vector3::RIGHT);
            settings.mAxisY1 = axis1(Vector3::UP);
            settings.mAxisX2 = axis2(Vector3::RIGHT);
            settings.mAxisY2 = axis2(Vector3::UP);
            for (EAxis axis : {EAxis::TranslationY, EAxis::TranslationZ, EAxis::RotationY, EAxis::RotationZ})
                settings.MakeFixedAxis(axis);

            // Low > high means a free axis. Jolt locks equal limits at 0, so a locked non-zero value gets a small range.
            const auto limit = [&settings](EAxis axis, float low, float high)
            {
                if (low <= high)
                    settings.SetLimitedAxis(axis, low, low == high && low != 0.0f ? high + 1e-4f : high);
            };
            limit(EAxis::TranslationX, lowLimit_.x_, highLimit_.x_);
            settings.mLimitsSpringSettings[EAxis::TranslationX] = limitSpring;
            // The original angle is the other body relative to the own body, so the sign changes
            limit(EAxis::RotationX, -highLimit_.y_ * M_DEGTORAD, -lowLimit_.y_ * M_DEGTORAD);
            constraint_ = settings.Create(body1, body2);
        }
        break;

    case CONSTRAINT_CONETWIST:
        {
            const float swing = Clamp(highLimit_.y_ * M_DEGTORAD, 0.0f, JPH::JPH_PI);
            const float twist = Clamp(highLimit_.x_ * M_DEGTORAD, 0.0f, JPH::JPH_PI);
            // A low limit y > 0 is the swing about the frame's Z axis on its own: an elliptic cone (a trailer turns
            // far about Y but pitches little about Z).
            const float swingZ = lowLimit_.y_ > 0.0f ? Clamp(lowLimit_.y_ * M_DEGTORAD, 0.0f, JPH::JPH_PI) : swing;

            JPH::SwingTwistConstraintSettings settings;
            settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
            settings.mPosition1 = JPH::RVec3(position1);
            settings.mPosition2 = JPH::RVec3(position2);
            settings.mTwistAxis1 = axis1(Vector3::RIGHT);
            settings.mPlaneAxis1 = axis1(Vector3::UP);
            settings.mTwistAxis2 = axis2(Vector3::RIGHT);
            settings.mPlaneAxis2 = axis2(Vector3::UP);
            settings.mNormalHalfConeAngle = swing;  // limits turning about Y (checked: hitch_test)
            settings.mPlaneHalfConeAngle = swingZ;  // limits turning about Z
            settings.mTwistMinAngle = -twist;
            settings.mTwistMaxAngle = twist;
            constraint_ = settings.Create(body1, body2);
        }
        break;

    case CONSTRAINT_DISTANCE:
        {
            // A high limit <= 0 keeps the distance at creation (a rod): Jolt measures it for negative limits.
            const bool rod = highLimit_.x_ <= 0.0f;
            JPH::DistanceConstraintSettings settings;
            settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
            settings.mPoint1 = JPH::RVec3(position1);
            settings.mPoint2 = JPH::RVec3(position2);
            settings.mMinDistance = rod ? -1.0f : Clamp(lowLimit_.x_, 0.0f, highLimit_.x_);
            settings.mMaxDistance = rod ? -1.0f : highLimit_.x_;
            settings.mLimitsSpringSettings = limitSpring;
            constraint_ = settings.Create(body1, body2);
            // Jolt holds the low limit even at 0, which pins two points that start together: no low limit then.
            if (!rod && lowLimit_.x_ <= 0.0f)
                static_cast<JPH::DistanceConstraint*>(constraint_)->SetDistance(-1.0f, highLimit_.x_);
        }
        break;

    default:
        break;
    }

    if (!constraint_)
        return;

    constraint_->SetEnabled(IsEnabledEffective());
    physicsWorld_->GetWorld()->AddConstraint(constraint_);
    if (disableCollision_ && otherBody_)
    {
        disabledPair_ = MakeBodyPairKey(body1.GetID(), body2.GetID());
        physicsWorld_->SetBodyPairDisabled(disabledPair_, true);
        InvalidateContacts();
    }
    ApplyMotor();
}

void Constraint::OnNodeSet(Node* previousNode, Node* currentNode)
{
    if (node_)
    {
        node_->AddListener(this);
        cachedWorldScale_ = node_->GetWorldScale();
    }
}

void Constraint::OnSceneSet(Scene* previousScene, Scene* scene)
{
    if (scene)
    {
        if (scene == node_)
            URHO3D_LOGWARNING(GetTypeName() + " should not be created to the root scene node");

        physicsWorld_ = scene->GetOrCreateComponent<PhysicsWorld>();
        physicsWorld_->AddConstraint(this);

        // Create constraint now if necessary (attributes modified before adding to scene)
        if (retryCreation_)
            CreateConstraint();
    }
    else
    {
        ReleaseConstraint();

        if (physicsWorld_)
            physicsWorld_->RemoveConstraint(this);

        // Recreate when moved to a scene again
        retryCreation_ = true;
    }
}

void Constraint::OnMarkedDirty(Node* node)
{
    /// \todo This does not catch the connected body node's scale changing
    if (HasWorldScaleChanged(cachedWorldScale_, node->GetWorldScale()))
    {
        // Physics operations are not safe from worker threads
        Scene* scene = GetScene();
        if (scene && scene->IsThreadedUpdate())
            scene->DelayedMarkedDirty(this);
        else
            ApplyFrames();
    }
}

void Constraint::CreateConstraint()
{
    URHO3D_PROFILE("CreateConstraint");

    if (node_)
        cachedWorldScale_ = node_->GetWorldScale();

    ReleaseConstraint();

    ownBody_ = GetComponent<RigidBody>();

    // If no physics world available now mark for retry later
    if (!physicsWorld_ || !ownBody_ || !ownBody_->GetBody())
    {
        retryCreation_ = true;
        return;
    }

    ownBody_->AddConstraint(this);
    if (otherBody_)
        otherBody_->AddConstraint(this);
    created_ = true;

    // Keep the flag when the other body is not loaded yet, ApplyAttributes() then resolves it
    recreateConstraint_ = otherBodyNodeID_ && !otherBody_;
    framesDirty_ = false;
    retryCreation_ = false;

    ApplyFrames();
}

void Constraint::AdjustOtherBodyPosition()
{
    // Convenience for editing static constraints: if not connected to another body, adjust world position to match local
    if (ownBody_ && !otherBody_ && node_)
        otherPosition_ = ownBody_->GetPosition() + ownBody_->GetRotation() * (position_ * cachedWorldScale_);

    MarkFramesDirty();
}

}
