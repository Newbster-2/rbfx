// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

/// @nobindfile

#pragma once

#include "Urho3D/Math/Quaternion.h"
#include "Urho3D/Math/Vector3.h"

#include <EASTL/array.h>

#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Vec3.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/RayCast.h>

namespace JPH
{
class Constraint;
class Shape;
}

namespace Urho3D
{

class Color;
class DebugRenderer;

/// Jolt object layer for static bodies. Static bodies do not collide with each other.
static constexpr JPH::ObjectLayer OBJECT_LAYER_STATIC = 0;
/// Jolt object layer for dynamic and kinematic bodies.
static constexpr JPH::ObjectLayer OBJECT_LAYER_MOVING = 1;
/// Number of Jolt object layers.
static constexpr unsigned NUM_OBJECT_LAYERS = 2;

/// Draw a Jolt constraint and its limits as debug geometry.
void DrawDebugConstraint(DebugRenderer* debug, const JPH::Constraint* constraint, bool depthTest);

/// Return the key of a body pair. The order of the bodies does not matter.
inline unsigned long long MakeBodyPairKey(JPH::BodyID lhs, JPH::BodyID rhs)
{
    const unsigned a = lhs.GetIndexAndSequenceNumber();
    const unsigned b = rhs.GetIndexAndSequenceNumber();
    return static_cast<unsigned long long>(a < b ? a : b) << 32 | (a < b ? b : a);
}

/// Return the two bodies of a key from MakeBodyPairKey().
inline ea::array<JPH::BodyID, 2> SplitBodyPairKey(unsigned long long key)
{
    return {JPH::BodyID(static_cast<JPH::uint32>(key >> 32)), JPH::BodyID(static_cast<JPH::uint32>(key))};
}

/// Draw a Jolt shape as debug geometry. Position and rotation give the shape origin in world space.
void DrawDebugShape(DebugRenderer* debug, const JPH::Shape* shape, const Vector3& position, const Quaternion& rotation,
    const Color& color, bool depthTest);

inline JPH::Vec3 ToJoltVec3(const Vector3& vector)
{
    return JPH::Vec3(vector.x_, vector.y_, vector.z_);
}

inline JPH::Quat ToJoltQuat(const Quaternion& quaternion)
{
    return JPH::Quat(quaternion.x_, quaternion.y_, quaternion.z_, quaternion.w_);
}

inline Vector3 ToVector3(JPH::Vec3 vector)
{
    return Vector3(vector.GetX(), vector.GetY(), vector.GetZ());
}

inline JPH::RayCastSettings MakeRayCastSettings()
{
    // A ray that starts inside a convex shape does not hit it, as in the original physics.
    JPH::RayCastSettings settings;
    settings.mTreatConvexAsSolid = false;
    settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
    return settings;
}

/// Return the surface normal at a ray hit.
inline Vector3 GetRayHitNormal(
    const JPH::Body& body, const JPH::SubShapeID& subShapeID, JPH::RVec3Arg point, const Vector3& direction)
{
    const Vector3 normal = ToVector3(body.GetWorldSpaceSurfaceNormal(subShapeID, point));
    // The original physics turns the normal of a back face towards the ray
    return normal.DotProduct(direction) > 0.0f ? -normal : normal;
}

inline Quaternion ToQuaternion(JPH::Quat quaternion)
{
    return Quaternion(quaternion.GetW(), quaternion.GetX(), quaternion.GetY(), quaternion.GetZ());
}

inline bool HasWorldScaleChanged(const Vector3& oldWorldScale, const Vector3& newWorldScale)
{
    Vector3 delta = newWorldScale - oldWorldScale;
    float dot = delta.DotProduct(delta);
    return dot > 0.01f;
}

}
