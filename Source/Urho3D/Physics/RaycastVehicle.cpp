// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2023-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.
//
// The vehicle algorithm is an altered port of btRaycastVehicle from Bullet Physics.
// Copyright (c) 2005 Erwin Coumans http://continuousphysics.com/Bullet/
//
// Permission to use, copy, modify, distribute and sell this software and its documentation for any purpose is hereby
// granted without fee, provided that the above copyright notice appear in all copies. Erwin Coumans makes no
// representations about the suitability of this software for any purpose. It is provided "as is" without express or
// implied warranty.
//
// This software is provided 'as-is', without any express or implied warranty. In no event will the authors be held
// liable for any damages arising from the use of this software. Permission is granted to anyone to use this software
// for any purpose, including commercial applications, and to alter it and redistribute it freely, subject to the
// following restrictions:
// 1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software.
//    If you use this software in a product, an acknowledgment in the product documentation would be appreciated but
//    is not required.
// 2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original
//    software.
// 3. This notice may not be removed or altered from any source distribution.

#include "Urho3D/Physics/RaycastVehicle.h"

#include "Urho3D/Core/Context.h"
#include "Urho3D/Graphics/DebugRenderer.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/Physics/PhysicsUtils.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Physics/RigidBody.h"
#include "Urho3D/Scene/Scene.h"

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace Urho3D
{

const IntVector3 RaycastVehicle::RIGHT_UP_FORWARD(0, 1, 2);
const IntVector3 RaycastVehicle::RIGHT_FORWARD_UP(0, 2, 1);
const IntVector3 RaycastVehicle::UP_FORWARD_RIGHT(1, 2, 0);
const IntVector3 RaycastVehicle::UP_RIGHT_FORWARD(1, 0, 2);
const IntVector3 RaycastVehicle::FORWARD_RIGHT_UP(2, 0, 1);
const IntVector3 RaycastVehicle::FORWARD_UP_RIGHT(2, 1, 0);

namespace
{

/// What a spinning wheel weighs, as a share of the vehicle: how fast it spins up and catches the ground again.
constexpr float WHEEL_SPIN_MASS = 0.02f;
/// Fastest a wheel's surface outruns the ground, m/s.
constexpr float MAX_WHEEL_SPIN = 10.0f;
/// Passes of the friction for a balanced vehicle.
constexpr int BALANCED_PASSES = 6;

/// Ray filter: ignore the chassis and sensors. Layers and masks match the default ray filter of Bullet.
class WheelRayFilter : public JPH::BodyFilter
{
public:
    WheelRayFilter(JPH::BodyID chassis, unsigned mask) : chassis_(chassis), mask_(mask) {}

    bool ShouldCollide(const JPH::BodyID& bodyID) const override { return bodyID != chassis_; }

    bool ShouldCollideLocked(const JPH::Body& body) const override
    {
        // GroupID is the collision layer, SubGroupID is the collision mask. The ray is on layer 1 with the wheel mask.
        const JPH::CollisionGroup& group = body.GetCollisionGroup();
        return !body.IsSensor() && (group.GetGroupID() & mask_) != 0 && (group.GetSubGroupID() & 1) != 0;
    }

private:
    JPH::BodyID chassis_;
    unsigned mask_;
};

/// Inverse of the effective mass of the body for an impulse along the direction at the point.
float ImpulseDenominator(const JPH::Body& body, const Vector3& point, const Vector3& direction)
{
    const Vector3 r = point - ToVector3(body.GetCenterOfMassPosition());
    const Vector3 angular = ToVector3(body.GetInverseInertia().Multiply3x3(ToJoltVec3(r.CrossProduct(direction))));
    const float result =
        body.GetMotionProperties()->GetInverseMass() + direction.DotProduct(angular.CrossProduct(r));
    // Locked axes can make the body immovable at this point: an infinite value gives a zero impulse
    return result > M_EPSILON ? result : M_INFINITY;
}

Vector3 PointVelocity(const JPH::Body& body, const Vector3& point)
{
    return ToVector3(body.GetPointVelocity(ToJoltVec3(point)));
}

void ApplyImpulseAt(JPH::Body& body, const Vector3& impulse, const Vector3& point)
{
    body.AddImpulse(ToJoltVec3(impulse), ToJoltVec3(point));
}

} // namespace

struct RaycastWheelData
{
    SharedPtr<RaycastVehicleWheel> wheel_;

    // World space data of the last transform update or ray cast
    Vector3 hardPoint_;
    Vector3 direction_;
    Vector3 axle_;
    Vector3 contactPoint_;
    Vector3 contactNormal_;
    bool isInContact_{};
    RigidBody* contactBody_{};  // of the last ray cast, handed to the wheel at once

    float suspensionLength_{};
    float suspensionRelativeVelocity_{};
    float clippedInvContactDotSuspension_{1.0f};
    float suspensionForce_{};
    float rotation_{};
    float deltaRotation_{};
    /// How much faster than the ground the wheel's surface moves, m/s: not zero while the engine spins it.
    float spin_{};

    Vector3 position_;
    Matrix3 basis_;
};

struct RaycastVehicleData
{
    void AddWheel(RaycastVehicleWheel* wheel)
    {
        if (!wheel)
            return;

        RaycastWheelData wheelData;
        wheelData.wheel_ = wheel;
        wheelData.suspensionLength_ = wheel->GetSuspensionRestLength();
        wheel->SetWheelIndex(wheels_.size());
        wheels_.emplace_back(wheelData);
    }

    void RemoveWheel(unsigned index)
    {
        wheels_[index].wheel_->SetWheelIndex(UINT_MAX);
        wheels_.erase_at(index);
        for (; index < wheels_.size(); ++index)
            wheels_[index].wheel_->SetWheelIndex(index);
    }

    /// Transform of the chassis center of mass. The interpolated transform comes from the node.
    static Matrix3x4 GetChassisTransform(const RigidBody& hull, bool interpolated)
    {
        const JPH::Body* body = hull.GetBody();
        if (body && !interpolated)
        {
            return Matrix3x4(ToVector3(body->GetCenterOfMassPosition()), ToQuaternion(body->GetRotation()), 1.0f);
        }

        const Node* node = hull.GetNode();
        const Quaternion rotation = node->GetWorldRotation();
        return Matrix3x4(node->GetWorldPosition() + rotation * hull.GetCenterOfMass(), rotation, 1.0f);
    }

    static void UpdateWheelWorldData(RaycastWheelData& data, const Matrix3x4& chassis)
    {
        const Matrix3 rotation = chassis.ToMatrix3();
        data.hardPoint_ = chassis * data.wheel_->GetConnectionPoint();
        data.direction_ = rotation * data.wheel_->GetDirection();
        data.axle_ = rotation * data.wheel_->GetAxle();
    }

    void UpdateWheelTransform(
        unsigned index, const RigidBody& hull, const IntVector3& coordinateSystem, bool interpolated)
    {
        RaycastWheelData& data = wheels_[index];
        UpdateWheelWorldData(data, GetChassisTransform(hull, interpolated));

        const Vector3 up = -data.direction_;
        const Vector3 right = data.axle_;
        const Vector3 forward = up.CrossProduct(right).Normalized();

        float basis[3][3]{};
        const Vector3 columns[3] = {-right, up, forward};
        const int indices[3] = {coordinateSystem.x_, coordinateSystem.y_, coordinateSystem.z_};
        for (int i = 0; i < 3; ++i)
        {
            basis[0][indices[i]] = columns[i].x_;
            basis[1][indices[i]] = columns[i].y_;
            basis[2][indices[i]] = columns[i].z_;
        }

        const Quaternion steering(data.wheel_->GetSteeringValue() * M_RADTODEG, up);
        const Quaternion rolling(-data.rotation_ * M_RADTODEG, right);
        data.basis_ = steering.RotationMatrix() * rolling.RotationMatrix() * Matrix3(&basis[0][0]);
        data.position_ = data.hardPoint_ + data.direction_ * data.suspensionLength_;
    }

    void RayCast(RaycastWheelData& data, const JPH::PhysicsSystem& system, const JPH::Body& chassis)
    {
        const RaycastVehicleWheel& wheel = *data.wheel_;
        const float restLength = wheel.GetSuspensionRestLength();
        const float rayLength = restLength + wheel.GetRadius();

        data.isInContact_ = false;
        data.contactBody_ = nullptr;

        const JPH::RRayCast ray(ToJoltVec3(data.hardPoint_), ToJoltVec3(data.direction_ * rayLength));
        JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
        system.GetNarrowPhaseQuery().CastRay(
            ray, MakeRayCastSettings(), collector, {}, {}, WheelRayFilter(chassis.GetID(), wheelMask_));

        if (collector.HadHit())
        {
            const JPH::BodyLockRead lock(system.GetBodyLockInterface(), collector.mHit.mBodyID);
            if (lock.Succeeded())
            {
                const JPH::RVec3 point = ray.GetPointOnRay(collector.mHit.mFraction);
                data.isInContact_ = true;
                data.contactBody_ = reinterpret_cast<RigidBody*>(lock.GetBody().GetUserData());
                data.contactPoint_ = ToVector3(point);
                data.contactNormal_ =
                    GetRayHitNormal(lock.GetBody(), collector.mHit.mSubShapeID2, point, data.direction_);
            }
        }

        if (!data.isInContact_)
        {
            data.contactPoint_ = data.hardPoint_ + data.direction_ * rayLength;
            data.contactNormal_ = -data.direction_;
            data.suspensionLength_ = restLength;
            data.suspensionRelativeVelocity_ = 0.0f;
            data.clippedInvContactDotSuspension_ = 1.0f;
            return;
        }

        const float travel = wheel.GetMaxSuspensionTravel();
        data.suspensionLength_ = Clamp(
            collector.mHit.mFraction * rayLength - wheel.GetRadius(), restLength - travel, restLength + travel);

        const float denominator = data.contactNormal_.DotProduct(data.direction_);
        if (denominator >= -0.1f)
        {
            data.suspensionRelativeVelocity_ = 0.0f;
            data.clippedInvContactDotSuspension_ = 1.0f / 0.1f;
        }
        else
        {
            const float inv = -1.0f / denominator;
            data.suspensionRelativeVelocity_ =
                data.contactNormal_.DotProduct(PointVelocity(chassis, data.contactPoint_)) * inv;
            data.clippedInvContactDotSuspension_ = inv;
        }
    }

    /// A balanced vehicle gets no roll from it, at once: the friction would hold against the contact's motion by that roll,
    /// which the balance takes out again, and creep sideways.
    void ApplyWheelImpulse(
        JPH::Body& chassis, const Vector3& impulse, const Vector3& point, const IntVector3& coordinateSystem) const
    {
        ApplyImpulseAt(chassis, impulse, point);
        if (!balanced_)
            return;
        const Vector3 along = ToQuaternion(chassis.GetRotation()).RotationMatrix().Column(coordinateSystem.z_);
        const Vector3 arm = point - ToVector3(chassis.GetCenterOfMassPosition());
        chassis.AddAngularImpulse(ToJoltVec3(along * -arm.CrossProduct(impulse).DotProduct(along)));
    }

    void ApplySuspension(JPH::Body& chassis, float mass, const IntVector3& coordinateSystem, float timeStep)
    {
        for (RaycastWheelData& data : wheels_)
        {
            const RaycastVehicleWheel& wheel = *data.wheel_;
            data.suspensionForce_ = 0.0f;
            if (data.isInContact_)
            {
                const float lengthDiff = wheel.GetSuspensionRestLength() - data.suspensionLength_;
                const float damping = data.suspensionRelativeVelocity_ < 0.0f ? wheel.GetDampingCompression()
                                                                             : wheel.GetDampingRelaxation();
                const float force =
                    wheel.GetSuspensionStiffness() * lengthDiff * data.clippedInvContactDotSuspension_
                    - damping * data.suspensionRelativeVelocity_;
                data.suspensionForce_ = Clamp(force * mass, 0.0f, wheel.GetMaxSuspensionForce());
            }

            ApplyWheelImpulse(chassis, data.contactNormal_ * data.suspensionForce_ * timeStep, data.contactPoint_, coordinateSystem);
        }
    }

    /// Not Bullet's. Each wheel holds against its slip, the motion of its contact over the ground: sideways while it rolls,
    /// all of it once braked or locked. It holds up to its grip times its load; past the slide speed only the slide grip is
    /// left. Engine force over that spins the wheel, which takes its share of the hold from the sideways one.
    /// With a turn rate the ground turns the other way under it, to the wheels: holding on to it they turn the vehicle.
    /// The ground is a fixed body, as in btRaycastVehicle: it receives no impulse.
    void ApplyFriction(JPH::Body& chassis, const RigidBody& hull, const Vector3& gravity,
        const IntVector3& coordinateSystem, float timeStep)
    {
        const auto numWheelsOnGround = ea::count_if(
            wheels_.begin(), wheels_.end(), [](const RaycastWheelData& data) { return data.isInContact_; });

        const Vector3 center = ToVector3(chassis.GetCenterOfMassPosition());
        const Vector3 chassisUp = ToQuaternion(chassis.GetRotation()).RotationMatrix().Column(coordinateSystem.y_);
        const float spinMass = hull.GetMass() * WHEEL_SPIN_MASS;

        struct Hold
        {
            Vector3 impulse_;  // of all passes
            Vector3 change_;   // by this pass
            Vector3 point_;
            float side_{};
            float stop_{};
            float grip_{};
            float spin_{};
        };
        ea::vector<Hold> holds(wheels_.size());
        // One pass leaves part of a slip, as each wheel holds against the turning too. Two wheels in line, whose balance
        // keeps them upright, would creep down across a slope by it, too fast to fall asleep.
        const int numPasses = balanced_ ? BALANCED_PASSES : 1;
        for (int pass = 0; pass < numPasses; ++pass)
        {
            // All from the same state, then applied: the order of the wheels must not matter
            for (unsigned i = 0; i < wheels_.size(); ++i)
            {
                RaycastWheelData& data = wheels_[i];
                const RaycastVehicleWheel& wheel = *data.wheel_;
                if (!data.isInContact_)
                {
                    data.spin_ = 0.0f;
                    continue;
                }

                Hold& hold = holds[i];
                const Vector3& normal = data.contactNormal_;
                const Vector3 wheelAxle = -data.basis_.Column(coordinateSystem.x_);
                const Vector3 axle = (wheelAxle - normal * wheelAxle.DotProduct(normal)).Normalized();
                const Vector3 forward = normal.CrossProduct(axle).Normalized();
                const Vector3& point = data.contactPoint_;
                const Vector3 hullPoint =
                    point - chassisUp * (chassisUp.DotProduct(point - center) * (1.0f - wheel.GetRollInfluence()));

                // With what gravity adds in the next step: a parked vehicle would creep down a slope by it
                const Vector3 velocity = PointVelocity(chassis, point) + gravity * timeStep
                    - chassisUp.CrossProduct(point - center) * turnRate_;
                const float sideSpeed = axle.DotProduct(velocity);
                const float forwardSpeed = forward.DotProduct(velocity);
                const float stop =
                    hold.stop_ - forwardSpeed / ImpulseDenominator(chassis, hullPoint, forward) / numWheelsOnGround;

                const float side =
                    hold.side_ - sideSpeed / ImpulseDenominator(chassis, hullPoint, axle) / numWheelsOnGround;
                if (pass == 0)
                {
                    hold.spin_ = data.spin_;
                    const float forwardSlip = wheel.IsLocked() ? forwardSpeed : data.spin_;
                    const float slip = Sqrt(sideSpeed * sideSpeed + forwardSlip * forwardSlip);
                    hold.grip_ = slip > wheel.GetSlideSpeed() ? wheel.GetSlideGrip() : wheel.GetGrip();
                    hold.grip_ *= wheel.GetGroundGrip();
                }

                // What the ground is asked to take of the engine's push (not of the brake's)
                const float push = wheel.IsLocked() ? 0.0f : wheel.GetEngineForce() * timeStep + hold.spin_ * spinMass;
                const float brake = wheel.IsLocked() ? M_INFINITY : wheel.GetBrakeValue() * timeStep;
                const float braked = Clamp(stop, -brake, brake);
                const float along = push + braked;

                const float limit = data.suspensionForce_ * timeStep * hold.grip_ * GetSlopeGrip(normal, gravity);
                const float wanted = Sqrt(along * along + side * side);
                const float held = wanted > limit ? limit / wanted : 1.0f;
                // What it didn't take turns the wheel
                data.spin_ = wheel.IsLocked()
                    ? 0.0f
                    : Clamp(push * (1.0f - held) / Max(spinMass, M_EPSILON), -MAX_WHEEL_SPIN, MAX_WHEEL_SPIN);

                const Vector3 impulse = (forward * along + axle * side) * held;
                hold.change_ = impulse - hold.impulse_;
                hold.impulse_ = impulse;
                hold.point_ = hullPoint;
                hold.side_ = side * held;
                hold.stop_ = braked * held;
            }

            for (unsigned i = 0; i < wheels_.size(); ++i)
            {
                if (wheels_[i].isInContact_)
                    ApplyWheelImpulse(chassis, holds[i].change_, holds[i].point_, coordinateSystem);
            }
        }
    }

    /// How much of its grip a wheel has on ground with this normal: all of it up to one slope, none from another.
    float GetSlopeGrip(const Vector3& normal, const Vector3& gravity) const
    {
        if (gravity.LengthSquared() < M_EPSILON)
            return 1.0f;
        const float slope = normal.Angle(-gravity);
        return slope <= fullGripSlope_ ? 1.0f
            : slope >= noGripSlope_    ? 0.0f
                                       : (noGripSlope_ - slope) / (noGripSlope_ - fullGripSlope_);
    }

    /// Port of btRaycastVehicle::updateVehicle, but for the friction.
    void UpdateVehicle(
        const JPH::PhysicsSystem& system, const RigidBody& hull, const IntVector3& coordinateSystem, float timeStep)
    {
        JPH::Body& chassis = *hull.GetBody();

        for (unsigned i = 0; i < wheels_.size(); ++i)
            UpdateWheelTransform(i, hull, coordinateSystem, false);

        for (RaycastWheelData& data : wheels_)
        {
            RayCast(data, system, chassis);
        }

        // A sleeping body must not collect velocity
        const bool simulated = chassis.IsDynamic() && chassis.IsActive();
        if (simulated)
        {
            // Not the inverse of the Jolt inverse mass, which is zero when all linear factors are zero
            ApplySuspension(chassis, hull.GetMass(), coordinateSystem, timeStep);
            const Vector3 gravity = !hull.GetUseGravity() ? Vector3::ZERO
                : hull.GetGravityOverride() != Vector3::ZERO ? hull.GetGravityOverride()
                                                             : ToVector3(system.GetGravity());
            ApplyFriction(chassis, hull, gravity, coordinateSystem, timeStep);
        }

        const Vector3 forward =
            ToQuaternion(chassis.GetRotation()).RotationMatrix().Column(coordinateSystem.z_);
        for (RaycastWheelData& data : wheels_)
        {
            if (data.isInContact_ && !chassis.IsStatic())
            {
                const Vector3 velocity = PointVelocity(chassis, data.hardPoint_);
                const Vector3 groundForward =
                    forward - data.contactNormal_ * forward.DotProduct(data.contactNormal_);
                data.deltaRotation_ = data.wheel_->IsLocked() ? 0.0f
                    : (groundForward.DotProduct(velocity) + data.spin_) * timeStep / Max(data.wheel_->GetRadius(), M_EPSILON);
            }
            data.rotation_ += data.deltaRotation_;
            data.deltaRotation_ *= 0.99f;
        }
    }

    ea::vector<RaycastWheelData> wheels_;
    /// Collision layers the wheel rays meet.
    unsigned wheelMask_{M_MAX_UNSIGNED};
    /// The wheels don't roll the vehicle.
    bool balanced_{};
    /// Radians per second to the right the wheels turn the vehicle with.
    float turnRate_{};
    /// Degrees: wheels have all their grip up to the first, none from the second.
    float fullGripSlope_{RaycastVehicle::DefaultFullGripSlope};
    float noGripSlope_{RaycastVehicle::DefaultNoGripSlope};
};

RaycastVehicle::RaycastVehicle(Context* context) :
    LogicComponent(context)
{
    // fixed update() for inputs and post update() to sync wheels for rendering
    SetUpdateEventMask(USE_FIXEDUPDATE | USE_FIXEDPOSTUPDATE | USE_POSTUPDATE);
    vehicleData_ = new RaycastVehicleData();
    coordinateSystem_ = RIGHT_UP_FORWARD;
    activate_ = false;
    inAirRPM_ = 0.0f;
    maxSideSlipSpeed_ = 4.0f;
}

RaycastVehicle::~RaycastVehicle()
{
    delete vehicleData_;
}

void RaycastVehicle::RegisterObject(Context* context)
{
    context->AddFactoryReflection<RaycastVehicle>(Category_Physics);

    URHO3D_ACCESSOR_ATTRIBUTE(
        "Full Grip Slope", GetFullGripSlope, SetFullGripSlope, float, DefaultFullGripSlope, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("No Grip Slope", GetNoGripSlope, SetNoGripSlope, float, DefaultNoGripSlope, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Maximum side slip threshold", float, maxSideSlipSpeed_, 4.0f, AM_DEFAULT);
    URHO3D_ATTRIBUTE("RPM for wheel motors in air (0=calculate)", float, inAirRPM_, 0.0f, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Coordinate system", IntVector3, coordinateSystem_, RIGHT_UP_FORWARD, AM_DEFAULT);
}

void RaycastVehicle::OnNodeSet(Node* previousNode, Node* currentNode)
{
    if (node_)
        node_->AddListener(this);
}

void RaycastVehicle::RemoveWheel(RaycastVehicleWheel* wheel)
{
    if (!wheel)
        return;

    const unsigned index = wheel->GetWheelIndex();
    if (index < vehicleData_->wheels_.size() && vehicleData_->wheels_[index].wheel_ == wheel)
    {
        vehicleData_->RemoveWheel(index);
        wheel->SetWheelIndex(UINT_MAX);
    }
}

RaycastVehicleWheel* RaycastVehicle::GetWheel(unsigned index) const
{
    if (index >= vehicleData_->wheels_.size())
        return nullptr;

    return vehicleData_->wheels_[index].wheel_;
}

void RaycastVehicle::SetMaxSideSlipSpeed(float speed)
{
    maxSideSlipSpeed_ = speed;
}

float RaycastVehicle::GetMaxSideSlipSpeed() const
{
    return maxSideSlipSpeed_;
}

void RaycastVehicle::UpdateInput(float steering, float acceleration, float braking, bool handbrake)
{
    const float mass = hullBody_ ? hullBody_->GetMass() : 0.0f;
    float engineFactors = 0.0f;
    float brakeFactors = 0.0f;
    for (const RaycastWheelData& data : vehicleData_->wheels_)
    {
        engineFactors += data.wheel_->GetEngineFactor();
        brakeFactors += data.wheel_->GetBrakeFactor();
    }
    for (const RaycastWheelData& data : vehicleData_->wheels_)
    {
        RaycastVehicleWheel* wheel = data.wheel_;
        wheel->SetSteeringValue(wheel->GetSteeringFactor() * steering);
        wheel->SetEngineForce(engineFactors > 0.0f ? acceleration * mass * wheel->GetEngineFactor() / engineFactors : 0.0f);
        wheel->SetBrakeValue(brakeFactors > 0.0f ? braking * mass * wheel->GetBrakeFactor() / brakeFactors : 0.0f);
        wheel->SetLocked(handbrake && wheel->GetHandbrake());
    }
}

void RaycastVehicle::SetFullGripSlope(float degrees)
{
    vehicleData_->fullGripSlope_ = degrees;
}

float RaycastVehicle::GetFullGripSlope() const
{
    return vehicleData_->fullGripSlope_;
}

void RaycastVehicle::SetNoGripSlope(float degrees)
{
    vehicleData_->noGripSlope_ = degrees;
}

float RaycastVehicle::GetNoGripSlope() const
{
    return vehicleData_->noGripSlope_;
}

void RaycastVehicle::SetWheelMask(unsigned mask)
{
    vehicleData_->wheelMask_ = mask;
}

void RaycastVehicle::SetBalanced(bool balanced)
{
    vehicleData_->balanced_ = balanced;
}

void RaycastVehicle::SetTurnRate(float turnRate)
{
    vehicleData_->turnRate_ = turnRate;
}

void RaycastVehicle::SetInAirRPM(float rpm)
{
    inAirRPM_ = rpm;
}

float RaycastVehicle::GetInAirRPM() const
{
    return inAirRPM_;
}

void RaycastVehicle::ResetWheels()
{
    ResetSuspension();
    for (int i = 0; i < GetNumWheels(); i++)
    {
        UpdateWheelTransform(i, true);
        if (Node* wheelNode = GetWheel(i)->GetNode())
            wheelNode->SetWorldPosition(GetWheelPosition(i));
    }
}

void RaycastVehicle::DrawWheelDebugGeometry(unsigned wheelIndex, DebugRenderer* debug, bool depthTest) const
{
    const RaycastVehicleWheel* wheel = GetWheel(wheelIndex);
    if (!wheel || !debug)
        return;

    const RaycastWheelData& data = vehicleData_->wheels_[wheelIndex];
    const Color color = wheel->IsInContact() ? Color(0, 0, 1) : Color(1, 0, 1);
    const Vector3 axle = data.basis_.Column(coordinateSystem_.x_).Normalized();

    debug->AddCircle(data.position_, axle, wheel->GetRadius(), color, 64, depthTest);
    debug->AddLine(data.position_, data.position_ + axle, color, depthTest);
    if (wheel->IsInContact())
    {
        debug->AddCircle(wheel->GetContactPosition(), wheel->GetContactNormal(),
            Max(0.01f, wheel->GetRadius() * 0.2f), color, 64, depthTest);
    }
}

void RaycastVehicle::OnMarkedDirty(Node* node)
{
    // If node transform changes in editor update wheels.
    if (hasSimulated_ || !hullBody_ || !GetScene())
        return;

    const auto* physicsWorld = GetScene()->GetComponent<PhysicsWorld>();
    if (physicsWorld && !physicsWorld->IsApplyingTransforms())
    {
        for (int i = 0; i < GetNumWheels(); i++)
            UpdateWheelTransform(i, false);
    }
}

void RaycastVehicle::ApplyAttributes()
{
    Init();
}

void RaycastVehicle::ApplyWheelAttributes(unsigned index)
{
    UpdateWheelTransform(static_cast<int>(index), false);
}

void RaycastVehicle::AddWheel(RaycastVehicleWheel* wheel)
{
    vehicleData_->AddWheel(wheel);
}

void RaycastVehicle::Init()
{
    hullBody_ = node_->GetOrCreateComponent<RigidBody>();
    ResetSuspension();
    for (int i = 0; i < GetNumWheels(); i++)
        UpdateWheelTransform(i, false);
}

void RaycastVehicle::FixedUpdate(float timeStep)
{
    hasSimulated_ = true;
    if (!hullBody_)
        return;

    for (int i = 0; i < GetNumWheels(); i++)
    {
        const RaycastVehicleWheel* wheel = GetWheel(i);
        if ((wheel->GetEngineForce() != 0.0f || wheel->GetSteeringValue() != 0.0f) && !hullBody_->IsActive())
            hullBody_->Activate();
    }
}

void RaycastVehicle::PostUpdate(float timeStep)
{
    if (!hullBody_)
        return;

    const Quaternion worldRotation = node_->GetWorldRotation();
    for (int i = 0; i < GetNumWheels(); i++)
    {
        UpdateWheelTransform(i, true);
        const RaycastVehicleWheel* wheel = GetWheel(i);
        if (Node* wheelNode = wheel->GetNode())
        {
            wheelNode->SetWorldPosition(GetWheelPosition(i) + worldRotation * wheel->GetOffset());
            wheelNode->SetWorldRotation(GetWheelRotation(i) * wheel->GetRotation());
        }
    }
}

void RaycastVehicle::FixedPostUpdate(float timeStep)
{
    auto* physicsWorld = GetScene() ? GetScene()->GetComponent<PhysicsWorld>() : nullptr;
    if (!physicsWorld || !hullBody_ || !hullBody_->GetBody() || !IsEnabledEffective())
        return;

    // Bullet runs the vehicle action after each simulation step and before the post-step event
    vehicleData_->UpdateVehicle(*physicsWorld->GetWorld(), *hullBody_, coordinateSystem_, timeStep);

    const Vector3 velocity = hullBody_->GetLinearVelocity();
    for (int i = 0; i < GetNumWheels(); i++)
    {
        RaycastWheelData& data = vehicleData_->wheels_[i];
        RaycastVehicleWheel* wheel = data.wheel_;
        float skidInfoCumulative = wheel->GetSkidInfoCumulative();
        wheel->SetInContact(data.isInContact_);
        wheel->SetContactBody(data.contactBody_);
        if (!data.isInContact_ && wheel->GetEngineForce() != 0.0f)
        {
            const float delta = inAirRPM_ != 0.0f
                ? inAirRPM_ * timeStep / 60.0f
                : 8.0f * wheel->GetEngineForce() * timeStep / (hullBody_->GetMass() * Max(wheel->GetRadius(), M_EPSILON));
            if (Abs(data.deltaRotation_) < Abs(delta))
            {
                data.rotation_ += delta - data.deltaRotation_;
                data.deltaRotation_ = delta;
            }
            if (skidInfoCumulative > 0.05f)
                skidInfoCumulative -= 0.002f;
        }
        else
        {
            wheel->SetContactPosition(data.contactPoint_);
            wheel->SetContactNormal(data.contactNormal_);
            skidInfoCumulative = wheel->GetSlidingFactor();
        }

        const float sideSlipSpeed = Abs(data.axle_.DotProduct(velocity));
        if (sideSlipSpeed > maxSideSlipSpeed_)
            skidInfoCumulative = Clamp(skidInfoCumulative, 0.0f, 0.89f);
        wheel->SetSideSlipSpeed(sideSlipSpeed);
        wheel->SetSkidInfoCumulative(skidInfoCumulative);
    }
}

void RaycastVehicle::ResetSuspension()
{
    for (RaycastWheelData& data : vehicleData_->wheels_)
    {
        data.suspensionLength_ = data.wheel_->GetSuspensionRestLength();
        data.suspensionRelativeVelocity_ = 0.0f;
        data.contactNormal_ = -data.direction_;
        data.clippedInvContactDotSuspension_ = 1.0f;
    }
}

void RaycastVehicle::UpdateWheelTransform(int wheel, bool interpolated)
{
    if (hullBody_ && GetWheel(wheel))
        vehicleData_->UpdateWheelTransform(wheel, *hullBody_, coordinateSystem_, interpolated);
}

Vector3 RaycastVehicle::GetWheelPosition(int wheel) const
{
    return GetWheel(wheel) ? vehicleData_->wheels_[wheel].position_ : Vector3::ZERO;
}

Quaternion RaycastVehicle::GetWheelRotation(int wheel) const
{
    return GetWheel(wheel) ? Quaternion(vehicleData_->wheels_[wheel].basis_) : Quaternion::IDENTITY;
}

Vector3 RaycastVehicle::GetWheelConnectionPoint(int wheel) const
{
    RaycastVehicleWheel* component = GetWheel(wheel);
    return component ? component->GetConnectionPoint() : Vector3::ZERO;
}

int RaycastVehicle::GetNumWheels() const
{
    return static_cast<int>(vehicleData_->wheels_.size());
}

void RaycastVehicle::SetCoordinateSystem(const IntVector3& coordinateSystem)
{
    coordinateSystem_ = coordinateSystem;
}

} // namespace Urho3D
