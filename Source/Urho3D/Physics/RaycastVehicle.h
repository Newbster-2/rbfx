// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2023-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Urho3D.h"

#include "Urho3D/Scene/LogicComponent.h"
#include "Urho3D/Physics/RigidBody.h"
#include "Urho3D/Physics/RaycastVehicleWheel.h"

namespace Urho3D
{
struct RaycastVehicleData;

class URHO3D_API RaycastVehicle : public LogicComponent
{
    URHO3D_OBJECT(RaycastVehicle, LogicComponent);

public:
    constexpr static float DefaultFullGripSlope = 40.0f;
    constexpr static float DefaultNoGripSlope = 60.0f;

    /// Construct.
    explicit RaycastVehicle(Urho3D::Context* context);
    /// Destruct.
    ~RaycastVehicle() override;

    /// Register object factory and attributes.
    /// @nobind
    static void RegisterObject(Context* context);

    /// Visualize wheel as debug geometry.
    void DrawWheelDebugGeometry(unsigned index, DebugRenderer* debug, bool depthTest) const;

    /// Perform post-load after deserialization. Acquire the components from the scene nodes.
    void ApplyAttributes() override;
    /// Immediately apply wheel attributes to physics.
    void ApplyWheelAttributes(unsigned index);

    /// Add a wheel.
    void AddWheel(RaycastVehicleWheel* wheel);
    /// Remove a wheel.
    void RemoveWheel(RaycastVehicleWheel* wheel);
    /// Get wheel.
    RaycastVehicleWheel* GetWheel(unsigned index) const;

    /// Get the steepest slope in degrees on which wheels have all of their grip.
    float GetFullGripSlope() const;
    /// Set the steepest slope in degrees on which wheels have all of their grip.
    void SetFullGripSlope(float degrees);

    /// Get the slope in degrees from which wheels have no grip at all.
    float GetNoGripSlope() const;
    /// Set the slope in degrees from which wheels have no grip at all.
    void SetNoGripSlope(float degrees);

    /// Update input values for wheels: steering in radians, acceleration (negative: backwards) and braking in m/s^2 for the
    /// vehicle's mass, split over the wheels by their factors. The handbrake locks the wheels that have one.
    void UpdateInput(float steering, float acceleration, float braking, bool handbrake = false);

    /// Reset all suspension.
    void ResetSuspension();
    /// Sets node initial positions.
    void ResetWheels();


    /// Update transform for particular wheel.
    void UpdateWheelTransform(int wheel, bool interpolated);

    /// Set side speed which is considered sliding.
    /// @property
    void SetMaxSideSlipSpeed(float speed);
    /// Set revolution per minute value for when wheel doesn't touch ground. If set to 0 (or not set), calculated from
    /// engine force (probably not what you want).
    /// @property
    void SetInAirRPM(float rpm);
    /// Set the collision layers the wheel rays meet, all by default. Not an attribute: set it from code.
    void SetWheelMask(unsigned mask);
    /// The wheels' pushes don't roll the vehicle: something else balances it (two wheels in line). Off by default. Not
    /// an attribute: set it from code.
    void SetBalanced(bool balanced);
    /// Set the turn the wheels hold the vehicle to, as far as they grip, in radians per second to the right about its up
    /// axis (tracks: the sides run at different speeds, and scrub round). 0 by default: they hold against any but the one
    /// they are steered into. Not an attribute: set it from code.
    void SetTurnRate(float turnRate);
    /// Set the coordinate system. The default is (0, 1, 2).
    /// @property
    void SetCoordinateSystem(const IntVector3& coordinateSystem = RIGHT_FORWARD_UP);
    /// Init the vehicle component after creation.
    void Init();
    /// Perform fixed step pre-update.
    void FixedUpdate(float timeStep) override;
    /// Perform fixed step post-update.
    void FixedPostUpdate(float timeStep) override;
    /// Perform variable step post-update.
    void PostUpdate(float timeStep) override;

    /// Get wheel position relative to RigidBody.
    Vector3 GetWheelPosition(int wheel) const;
    /// Get wheel rotation relative to RigidBody.
    Quaternion GetWheelRotation(int wheel) const;
    /// Get wheel connection point relative to RigidBody.
    Vector3 GetWheelConnectionPoint(int wheel) const;
    /// Get number of attached wheels.
    /// @property
    int GetNumWheels() const;

    /// Get side speed which is considered sliding.
    /// @property
    float GetMaxSideSlipSpeed() const;
    /// Get revolution per minute value for when wheel doesn't touch ground.
    /// @property
    float GetInAirRPM() const;
    /// Get the coordinate system.
    /// @property
    IntVector3 GetCoordinateSystem() const { return coordinateSystem_; }

    /// (0, 1, 2) coordinate system (default).
    static const IntVector3 RIGHT_UP_FORWARD;
    /// (0, 2, 1) coordinate system.
    static const IntVector3 RIGHT_FORWARD_UP;
    /// (1, 2, 0) coordinate system.
    static const IntVector3 UP_FORWARD_RIGHT;
    /// (1, 0, 2) coordinate system.
    static const IntVector3 UP_RIGHT_FORWARD;
    /// (2, 0, 1) coordinate system.
    static const IntVector3 FORWARD_RIGHT_UP;
    /// (2, 1, 0) coordinate system.
    static const IntVector3 FORWARD_UP_RIGHT;

protected:
    /// Handle node being assigned.
    void OnNodeSet(Node* previousNode, Node* currentNode) override;
    /// Handle node transform being dirtied.
    void OnMarkedDirty(Node* node) override;

private:
    /// If the RigidBody should be activated.
    bool activate_;
    /// Hull RigidBody.
    WeakPtr<RigidBody> hullBody_;
    /// Opaque vehicle data hidden from public.
    RaycastVehicleData* vehicleData_;
    /// Coordinate system.
    IntVector3 coordinateSystem_;
    /// Nodes of all wheels.
    ea::vector<RaycastVehicleWheel*> wheelComponents_;
    /// Revolutions per minute value for in-air motor wheels. FIXME: set this one per wheel.
    float inAirRPM_;
    /// Side slip speed threshold.
    float maxSideSlipSpeed_;

    /// Internal flag whether has simulated at least once.
    mutable bool hasSimulated_{};
};

}
