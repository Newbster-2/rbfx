// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Urho3D.h"

#include "Urho3D/Scene/Component.h"

namespace Urho3D
{
struct RaycastVehicleData;

class RaycastVehicle;
class RigidBody;

class URHO3D_API RaycastVehicleWheel : public Component
{
    URHO3D_OBJECT(RaycastVehicleWheel, Component);

public:
    static constexpr float DefaultWheelRadius = 1.0f;
    static const Vector3 DefaultWheelDirection;
    static const Vector3 DefaultWheelAxle;
    static constexpr float DefaultSuspensionRestLength = 0.2f;
    static constexpr float DefaultMaxSuspensionTravel = 0.5f;
    static constexpr float DefaultSuspensionStiffness = 5.88f;
    static constexpr float DefaultSuspensionCompression = 0.83f;
    static constexpr float DefaultSuspensionDamping = 0.88f;
    static constexpr float DefaultGrip = 1.2f;
    static constexpr float DefaultSlideGrip = 0.9f;
    static constexpr float DefaultSlideSpeed = 2.0f;
    static constexpr float DefaultMaxSuspensionForce = 6000.f;
    static constexpr float DefaultSkidInfoCumulative = 1.0f;
    static constexpr float DefaultSideSlipSpeed = 0.0f;
    static constexpr float DefaultRollInfluence = 0.1f;
    static constexpr float DefaultSteeringFactor = 0.0f;
    static constexpr float DefaultBrakeFactor = 1.0f;
    static constexpr float DefaultEngineFactor = 1.0f;
    static constexpr float DefaultSlidingFactor = 1.0f;

    /// Construct.
    explicit RaycastVehicleWheel(Urho3D::Context* context);
    /// Destruct.
    ~RaycastVehicleWheel() override;

    /// Register object factory and attributes.
    /// @nobind
    static void RegisterObject(Context* context);

    /// Visualize the component as debug geometry.
    void DrawDebugGeometry(DebugRenderer* debug, bool depthTest) override;

    /// Set wheel index. Executed by vehicle.
    void SetWheelIndex(unsigned index);
    /// Get wheel index in the vehicle. Returns UINT_MAX if not added to a vehicle.
    unsigned GetWheelIndex() const { return wheelIndex_; }

    /// Get wheel connection point in vehicle space.
    Vector3 GetConnectionPoint() const;
    /// Set wheel connection point in vehicle space.
    void SetConnectionPoint(Vector3 point);

    /// Get wheel node position relative to connection point.
    Vector3 GetOffset() const;
    /// Set wheel node position relative to connection point.
    void SetOffset(Vector3 point);

    /// Get wheel node rotation relative to connection point.
    Quaternion GetRotation() const;
    /// Set wheel node rotation relative to connection point.
    void SetRotation(Quaternion point);

    /// Get wheel direction vector.
    Vector3 GetDirection() const;
    /// Set wheel direction vector.
    void SetDirection(Vector3 direction);

    /// Get wheel axle vector.
    Vector3 GetAxle() const;
    /// Set wheel axle vector.
    void SetAxle(Vector3 direction);

    /// Get steering value of particular wheel.
    float GetSteeringValue() const;
    /// Set steering value of particular wheel.
    void SetSteeringValue(float steeringValue);

    /// Get brake force of particular wheel, N.
    float GetBrakeValue() const;
    /// Set brake force of particular wheel, N.
    void SetBrakeValue(float value);

    /// Get engine force, N.
    float GetEngineForce() const;
    /// Set engine force, N.
    void SetEngineForce(float value);

    /// Get whether the wheel is locked now: it doesn't turn.
    bool IsLocked() const;
    /// Set whether the wheel is locked now.
    void SetLocked(bool locked);

    /// Get roll influence.
    float GetRollInfluence() const;
    /// Set roll influence: how far down from the center of mass (0) to the ground (1) a wheel's hold acts on the hull. The
    /// more, the more the vehicle leans in a bend and dives when braking, and the sooner it tips over.
    void SetRollInfluence(float value);

    /// Get wheel radius.
    float GetRadius() const;
    /// Set wheel radius.
    void SetRadius(float radius);

    /// Get suspension rest length.
    float GetSuspensionRestLength() const;
    /// Set suspension rest length.
    void SetSuspensionRestLength(float length);

    /// Get suspension max travel.
    float GetMaxSuspensionTravel() const;
    /// Set suspension max travel.
    void SetMaxSuspensionTravel(float length);

    /// Get suspension stiffness.
    float GetSuspensionStiffness() const;
    /// Set suspension max travel.
    void SetSuspensionStiffness(float stiffness);

    /// Get wheel damping compression.
    float GetDampingCompression() const;
    /// Set wheel damping compression.
    void SetDampingCompression(float compression);

    /// Get wheel damping relaxation.
    float GetDampingRelaxation() const;
    /// Set wheel damping relaxation.
    void SetDampingRelaxation(float relaxation);

    /// Get grip.
    float GetGrip() const;
    /// Set grip: the most the wheel holds, as a multiple of the load on it.
    void SetGrip(float grip);

    /// Get slide grip.
    float GetSlideGrip() const;
    /// Set slide grip: the same while it slides.
    void SetSlideGrip(float grip);

    /// Get slide speed.
    float GetSlideSpeed() const;
    /// Set slide speed: m/s over the ground from which the wheel slides.
    void SetSlideSpeed(float speed);

    /// Get ground grip.
    float GetGroundGrip() const { return groundGrip_; }
    /// Set ground grip: what the ground it is on leaves of its grip and slide grip (1: all). Set from code, never saved.
    void SetGroundGrip(float grip) { groundGrip_ = grip; }

    /// Get whether the vehicle's handbrake locks this wheel.
    bool GetHandbrake() const;
    /// Set whether the vehicle's handbrake locks this wheel.
    void SetHandbrake(bool handbrake);

    /// Get max suspension force.
    float GetMaxSuspensionForce() const;
    /// Set max suspension force.
    void SetMaxSuspensionForce(float force);

    /// Get steering factor.
    float GetSteeringFactor() const;
    /// Set steering factor. Steering value is multiplied by the factor.
    void SetSteeringFactor(float factor);

    /// Get engine factor.
    float GetEngineFactor() const;
    /// Set engine factor. Engine power is multiplied by the factor.
    void SetEngineFactor(float factor);

    /// Get brake factor.
    float GetBrakeFactor() const;
    /// Set brake factor. Brake power is multiplied by the factor.
    void SetBrakeFactor(float factor);

    /// Get skid info cumulative.
    float GetSlidingFactor() const;
    /// Set sliding factor 0 <= x <= 1. The less the value, more sliding.
    void SetSlidingFactor(float factor);

    /// Get skid info cumulative.
    float GetSkidInfoCumulative() const;
    /// Set skid info cumulative.
    void SetSkidInfoCumulative(float skidInfo);

    /// Get side slip speed.
    float GetSideSlipSpeed() const;
    /// Set side slip speed.
    void SetSideSlipSpeed(float sideSlipSpeed);

    /// Get contact position.
    Vector3 GetContactPosition() const;
    /// Set contact position.  Executed by physics simulation.
    void SetContactPosition(Vector3 value);

    /// Get contact normal.
    Vector3 GetContactNormal() const;
    /// Set contact normal.  Executed by physics simulation.
    void SetContactNormal(Vector3 value);

    /// Is in contact.
    bool IsInContact() const;
    /// Set in contact. Executed by physics simulation.
    void SetInContact(bool isInContact);

    /// Get the body it stands on, null in the air.
    RigidBody* GetContactBody() const;
    /// Set the body it stands on. Executed by physics simulation.
    void SetContactBody(RigidBody* body);

    /// Update connection point and rotation.
    void ConnectionPointFromTransform();

protected:
    /// Handle node being assigned.
    void OnNodeSet(Node* previousNode, Node* currentNode) override;
    /// Apply attribute changes that can not be applied immediately. Called after scene load or a network update.
    void ApplyAttributes() override;

    void UpdateWheelAtVehicle();

private:
    /// Wheel connection point.
    Vector3 connectionPoint_{Vector3::ZERO};

    /// Wheel direction.
    Vector3 direction_{DefaultWheelDirection};

    /// Wheel axle.
    Vector3 axle_{DefaultWheelAxle};

    /// Wheel offset from connection point.
    Vector3 offset_{Vector3::ZERO};

    /// Wheel rotation relative to car's body.
    Quaternion rotation_{Quaternion::IDENTITY};

    /// Wheel steering value.
    float steeringValue_{};

    /// Wheel brake value.
    float brake_{};

    /// Wheel engine force.
    float engineForce_{};

    /// Wheel roll influence.
    float rollInfluence_{DefaultRollInfluence};

    /// Wheel radius.
    float radius_{DefaultWheelRadius};

    float suspensionRestLength_{DefaultSuspensionRestLength};
    float maxSuspensionTravel_{DefaultMaxSuspensionTravel};
    float suspensionStiffness_{DefaultSuspensionStiffness};
    float dampingCompression_{DefaultSuspensionCompression};
    float dampingRelaxation_{DefaultSuspensionDamping};
    float grip_{DefaultGrip};
    float slideGrip_{DefaultSlideGrip};
    float slideSpeed_{DefaultSlideSpeed};
    float maxSuspensionForce_{DefaultMaxSuspensionForce};

    float steeringFactor_{DefaultSteeringFactor};
    float engineFactor_{DefaultEngineFactor};
    float brakeFactor_{DefaultBrakeFactor};
    bool handbrake_{};
    bool locked_{};

    Vector3 contactPosition_{};
    Vector3 contactNormal_{};
    float slidingFactor_{DefaultSlidingFactor};
    float skidInfoCumulative_{DefaultSkidInfoCumulative};
    float sideSlipSpeed_{DefaultSideSlipSpeed};
    bool isInContact{};
    WeakPtr<RigidBody> contactBody_;
    float groundGrip_{1.0f};

    unsigned wheelIndex_{UINT_MAX};
    WeakPtr<RaycastVehicle> vehicle_{};
};

} // namespace Urho3D
