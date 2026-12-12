// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Urho3D.h"

#include "Urho3D/Math/Vector3.h"
#include "Urho3D/Scene/Component.h"

namespace JPH
{
class Constraint;
}

namespace Urho3D
{

/// Supported constraint types.
enum ConstraintType
{
    CONSTRAINT_POINT = 0,
    CONSTRAINT_HINGE,
    CONSTRAINT_SLIDER,
    CONSTRAINT_CONETWIST,
    /// Keeps two points between a minimum and a maximum distance (a rope, a rod or, with a limit spring, a spring).
    CONSTRAINT_DISTANCE
};

/// Constraint motor modes. Only hinge and slider constraints have a motor.
enum ConstraintMotorMode
{
    CONSTRAINT_MOTOR_OFF = 0,
    CONSTRAINT_MOTOR_VELOCITY,
    CONSTRAINT_MOTOR_POSITION
};

class PhysicsWorld;
class RigidBody;

/// Physics constraint component. Connects two rigid bodies together, or one rigid body to a static point.
class URHO3D_API Constraint : public Component
{
    URHO3D_OBJECT(Constraint, Component);

    friend class RigidBody;

public:
    /// Construct.
    explicit Constraint(Context* context);
    /// Destruct.
    ~Constraint() override;
    /// Register object factory.
    /// @nobind
    static void RegisterObject(Context* context);

    /// Apply attribute changes that can not be applied immediately. Called after scene load or a network update.
    void ApplyAttributes() override;
    /// Handle enabled/disabled state change.
    void OnSetEnabled() override;
    /// Return the depended on nodes to order network updates.
    void GetDependencyNodes(ea::vector<Node*>& dest) override;
    /// Visualize the component as debug geometry.
    void DrawDebugGeometry(DebugRenderer* debug, bool depthTest) override;

    /// Set constraint type and recreate the constraint.
    /// @property
    void SetConstraintType(ConstraintType type);
    /// Set other body to connect to. Set to null to connect to the static world.
    /// @property
    void SetOtherBody(RigidBody* body);
    /// Set constraint position relative to own body.
    /// @property
    void SetPosition(const Vector3& position);
    /// Set constraint rotation relative to own body.
    /// @property
    void SetRotation(const Quaternion& rotation);
    /// Set constraint rotation relative to own body by specifying the axis.
    /// @property
    void SetAxis(const Vector3& axis);
    /// Set constraint position relative to the other body. If connected to the static world, is a world space position.
    /// @property
    void SetOtherPosition(const Vector3& position);
    /// Set constraint rotation relative to the other body. If connected to the static world, is a world space rotation.
    /// @property
    void SetOtherRotation(const Quaternion& rotation);
    /// Set constraint rotation relative to the other body by specifying the axis.
    /// @property
    void SetOtherAxis(const Vector3& axis);
    /// Set constraint world space position. Resets both own and other body relative position, ie. zeroes the constraint error.
    /// @property
    void SetWorldPosition(const Vector3& position);
    /// Set high limit. Interpretation is constraint type specific. Cone twist: x the twist (degrees, either way about the
    /// frame's X), y the swing (about Y and Z).
    /// @property
    void SetHighLimit(const Vector2& limit);
    /// Set low limit. Interpretation is constraint type specific. Cone twist: y > 0 is the swing about Z alone (else the
    /// high limit's y).
    /// @property
    void SetLowLimit(const Vector2& limit);
    /// Set constraint error reduction parameter. Zero = leave to default.
    /// @property{set_erp}
    void SetERP(float erp);
    /// Set constraint force mixing parameter. Zero = leave to default.
    /// @property{set_cfm}
    void SetCFM(float cfm);
    /// Set whether to disable collisions between connected bodies.
    /// @property
    void SetDisableCollision(bool disable);
    /// Set motor mode.
    /// @property
    void SetMotorMode(ConstraintMotorMode mode);
    /// Set velocity of the velocity motor: degrees per second (hinge) or units per second (slider).
    /// @property
    void SetMotorTargetVelocity(float velocity);
    /// Set target of the position motor: angle in degrees (hinge) or length (slider). The limits still apply.
    /// @property
    void SetMotorTargetPosition(float position);
    /// Set maximum motor torque (hinge) or force (slider).
    /// @property
    void SetMotorMaxForce(float force);
    /// Set frequency in Hz of the position motor spring.
    /// @property
    void SetMotorSpringFrequency(float frequency);
    /// Set damping ratio of the position motor spring.
    /// @property
    void SetMotorSpringDamping(float damping);
    /// Set frequency in Hz of the limit spring of a hinge, slider or distance constraint. 0 makes the limits hard.
    /// @property
    void SetLimitSpringFrequency(float frequency);
    /// Set damping ratio of the limit spring.
    /// @property
    void SetLimitSpringDamping(float damping);
    /// Set the force that breaks the constraint, in newtons. 0 never breaks.
    /// @property
    void SetBreakForce(float force);
    /// Set the torque that breaks the constraint, in newton meters. 0 never breaks.
    /// @property
    void SetBreakTorque(float torque);

    /// Return physics world.
    PhysicsWorld* GetPhysicsWorld() const { return physicsWorld_; }

    /// Return Jolt constraint.
    JPH::Constraint* GetConstraint() const { return constraint_; }

    /// Return constraint type.
    /// @property
    ConstraintType GetConstraintType() const { return constraintType_; }

    /// Return rigid body in own scene node.
    /// @property
    RigidBody* GetOwnBody() const { return ownBody_; }

    /// Return the other rigid body. May be null if connected to the static world.
    /// @property
    RigidBody* GetOtherBody() const { return otherBody_; }

    /// Return constraint position relative to own body.
    /// @property
    const Vector3& GetPosition() const { return position_; }

    /// Return constraint rotation relative to own body.
    /// @property
    const Quaternion& GetRotation() const { return rotation_; }

    /// Return constraint position relative to other body.
    /// @property
    const Vector3& GetOtherPosition() const { return otherPosition_; }

    /// Return constraint rotation relative to other body.
    /// @property
    const Quaternion& GetOtherRotation() const { return otherRotation_; }

    /// Return constraint world position, calculated from own body.
    /// @property
    Vector3 GetWorldPosition() const;

    /// Return high limit.
    /// @property
    const Vector2& GetHighLimit() const { return highLimit_; }

    /// Return low limit.
    /// @property
    const Vector2& GetLowLimit() const { return lowLimit_; }

    /// Return constraint error reduction parameter.
    /// @property{get_erp}
    float GetERP() const { return erp_; }

    /// Return constraint force mixing parameter.
    /// @property{get_cfm}
    float GetCFM() const { return cfm_; }

    /// Return whether collisions between connected bodies are disabled.
    /// @property
    bool GetDisableCollision() const { return disableCollision_; }

    /// Return motor mode.
    /// @property
    ConstraintMotorMode GetMotorMode() const { return motorMode_; }

    /// Return velocity of the velocity motor.
    /// @property
    float GetMotorTargetVelocity() const { return motorTargetVelocity_; }

    /// Return target of the position motor.
    /// @property
    float GetMotorTargetPosition() const { return motorTargetPosition_; }

    /// Return maximum motor torque or force.
    /// @property
    float GetMotorMaxForce() const { return motorMaxForce_; }

    /// Return frequency of the position motor spring.
    /// @property
    float GetMotorSpringFrequency() const { return motorSpringFrequency_; }

    /// Return damping ratio of the position motor spring.
    /// @property
    float GetMotorSpringDamping() const { return motorSpringDamping_; }

    /// Return frequency of the limit spring.
    /// @property
    float GetLimitSpringFrequency() const { return limitSpringFrequency_; }
    /// Return damping ratio of the limit spring.
    /// @property
    float GetLimitSpringDamping() const { return limitSpringDamping_; }
    /// Return the break force.
    /// @property
    float GetBreakForce() const { return breakForce_; }
    /// Return the break torque.
    /// @property
    float GetBreakTorque() const { return breakTorque_; }
    /// Return whether the last step held the bodies with more than the break force or torque. Called after each step.
    bool IsOverBreakLimit(float timeStep) const;
    /// Disable the constraint and send E_CONSTRAINTBROKEN.
    void Break();

    /// Release the constraint.
    void ReleaseConstraint();
    /// Apply constraint frames.
    void ApplyFrames();

protected:
    /// Handle node being assigned.
    void OnNodeSet(Node* previousNode, Node* currentNode) override;
    /// Handle scene being assigned.
    void OnSceneSet(Scene* previousScene, Scene* scene) override;
    /// Handle node transform being dirtied.
    void OnMarkedDirty(Node* node) override;

private:
    /// Create the constraint.
    void CreateConstraint();
    void ReleaseJoint();
    void ActivateBodies();
    void InvalidateContacts();
    /// Forget the solver impulses of the previous motor command.
    void ResetMotorImpulses();
    /// Apply the motor settings to the Jolt constraint and wake the bodies.
    void ApplyMotor();
    /// Adjust other body position.
    void AdjustOtherBodyPosition();
    /// Mark constraint dirty.
    void MarkConstraintDirty() { recreateConstraint_ = true; }
    /// Mark frames dirty.
    void MarkFramesDirty() { framesDirty_ = true; }

    /// Physics world.
    WeakPtr<PhysicsWorld> physicsWorld_;
    /// Own rigid body.
    WeakPtr<RigidBody> ownBody_;
    /// Other rigid body.
    WeakPtr<RigidBody> otherBody_;
    /// Jolt constraint. A later step creates it.
    JPH::Constraint* constraint_{};
    /// Constraint type.
    ConstraintType constraintType_;
    /// Constraint position.
    Vector3 position_;
    /// Constraint rotation.
    Quaternion rotation_;
    /// Constraint other body position.
    Vector3 otherPosition_;
    /// Constraint other body axis.
    Quaternion otherRotation_;
    /// Cached world scale for determining if the constraint position needs update.
    Vector3 cachedWorldScale_;
    /// High limit.
    Vector2 highLimit_;
    /// Low limit.
    Vector2 lowLimit_;
    /// Error reduction parameter.
    float erp_;
    /// Constraint force mixing parameter.
    float cfm_;
    /// Other body node ID for pending constraint recreation.
    unsigned otherBodyNodeID_;
    /// Disable collision between connected bodies flag.
    bool disableCollision_;
    /// Motor mode.
    ConstraintMotorMode motorMode_{CONSTRAINT_MOTOR_OFF};
    /// Motor target velocity.
    float motorTargetVelocity_{};
    /// Motor target angle or length.
    float motorTargetPosition_{};
    /// Motor maximum torque or force. The default is practically unlimited.
    float motorMaxForce_{M_LARGE_VALUE};
    /// Motor spring frequency.
    float motorSpringFrequency_{2.0f};
    /// Motor spring damping ratio.
    float motorSpringDamping_{1.0f};
    /// Limit spring frequency. 0 is hard limits.
    float limitSpringFrequency_{};
    /// Limit spring damping ratio.
    float limitSpringDamping_{1.0f};
    /// Break force. 0 never breaks.
    float breakForce_{};
    /// Break torque. 0 never breaks.
    float breakTorque_{};
    /// Recreate constraint flag.
    bool recreateConstraint_;
    /// Coordinate frames dirty flag.
    bool framesDirty_;
    /// Constraint creation retry flag if attributes initially set without scene.
    bool retryCreation_;
    /// Whether the constraint is registered in its bodies. The Jolt constraint exists only while both are in the world.
    bool created_{};
    /// Body pair with disabled collision, or 0.
    unsigned long long disabledPair_{};
};

}
