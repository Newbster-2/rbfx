// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include <EASTL/sort.h>

#include "Urho3D/Core/Context.h"
#include "Urho3D/Core/Profiler.h"
#include "Urho3D/Graphics/DebugRenderer.h"
#include "Urho3D/Graphics/Model.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/Math/Ray.h"
#include "Urho3D/Physics/KinematicCharacterController.h"
#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/Constraint.h"
#include "Urho3D/Physics/PhysicsEvents.h"
#include "Urho3D/Physics/PhysicsUtils.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#ifdef URHO3D_NETWORK
    #include "Urho3D/Physics/PredictedKinematicController.h"
#endif
#include "Urho3D/Physics/TriggerAnimator.h"
#include "Urho3D/Physics/RaycastVehicle.h"
#include "Urho3D/Physics/RigidBody.h"
#include "Urho3D/Scene/Scene.h"
#include "Urho3D/Scene/SceneEvents.h"
#include "Urho3D/Scene/ScenePhysicsEvents.h"
#ifdef URHO3D_NAVIGATION
    #include "Urho3D/Navigation/NavBuildData.h"
    #include "Urho3D/Navigation/NavigationDefs.h"
#endif

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/EstimateCollisionResponse.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Renderer/DebugRendererSimple.h>

#include <cmath>
#include <mutex>
#include <thread>

namespace Urho3D
{

static const int MAX_SOLVER_ITERATIONS = 256;
static const Vector3 DEFAULT_GRAVITY = Vector3(0.0f, -9.81f, 0.0f);
static const unsigned TEMP_ALLOCATOR_SIZE = 16 * 1024 * 1024;

PhysicsWorldConfig PhysicsWorld::config;

namespace
{

bool CompareRaycastResults(const PhysicsRaycastResult& lhs, const PhysicsRaycastResult& rhs)
{
    return lhs.distance_ < rhs.distance_;
}

/// Collision layer and mask test of the original physics: GroupID is the layer, SubGroupID is the mask.
class LayerMaskGroupFilter : public JPH::GroupFilter
{
public:
    bool CanCollide(const JPH::CollisionGroup& lhs, const JPH::CollisionGroup& rhs) const override
    {
        return (lhs.GetGroupID() & rhs.GetSubGroupID()) != 0 && (rhs.GetGroupID() & lhs.GetSubGroupID()) != 0;
    }
};

/// Body filter for world queries. A query has all layer bits set and uses the collision mask.
class QueryBodyFilter : public JPH::BodyFilter
{
public:
    QueryBodyFilter(unsigned collisionMask, JPH::BodyID ignoredBody = {})
        : collisionMask_(collisionMask)
        , ignoredBody_(ignoredBody)
    {
    }

    bool ShouldCollide(const JPH::BodyID& bodyID) const override { return bodyID != ignoredBody_; }

    bool ShouldCollideLocked(const JPH::Body& body) const override
    {
        const JPH::CollisionGroup& group = body.GetCollisionGroup();
        return (group.GetGroupID() & collisionMask_) != 0 && group.GetSubGroupID() != 0;
    }

private:
    unsigned collisionMask_;
    JPH::BodyID ignoredBody_;
};

/// Return whether a pair does not send collision events.
bool IsCollisionEventSkipped(const RigidBody& bodyA, const RigidBody& bodyB)
{
    if (bodyA.GetMass() == 0.0f && bodyB.GetMass() == 0.0f)
        return true;
    if (bodyA.GetCollisionEventMode() == COLLISION_NEVER || bodyB.GetCollisionEventMode() == COLLISION_NEVER)
        return true;
    return bodyA.GetCollisionEventMode() == COLLISION_ACTIVE && bodyB.GetCollisionEventMode() == COLLISION_ACTIVE
        && !bodyA.IsActive() && !bodyB.IsActive();
}

/// Contacts of one sub-shape pair, as a Jolt job thread reports them.
struct ContactRecord
{
    unsigned long long bodies_;
    unsigned long long subShapes_;
    RigidBody* bodyA_;
    RigidBody* bodyB_;
    ea::vector<PhysicsContact> contacts_;
};

/// Rolling friction of one contact manifold.
struct RollingRecord
{
    unsigned long long bodies_;
    unsigned long long subShapes_;
    /// Angular impulse limit.
    float limit_;
    JPH::Vec3 normal_;
};

/// Contact listener. The callbacks run on job threads, so they only store records.
class ContactRecorder : public JPH::ContactListener
{
public:
    JPH::ValidateResult OnContactValidate(const JPH::Body& body1, const JPH::Body& body2, JPH::RVec3Arg baseOffset,
        const JPH::CollideShapeResult& collisionResult) override
    {
        // Job threads only read here, the main thread changes the map between the updates
        bool accept = !disabledPairs_.contains(MakeBodyPairKey(body1.GetID(), body2.GetID()));
        if (accept)
            world_->OnContactValidate(body1, body2, accept);
        return accept ? JPH::ValidateResult::AcceptAllContactsForThisBodyPair
                      : JPH::ValidateResult::RejectAllContactsForThisBodyPair;
    }

    /// World that owns the contact signals.
    const PhysicsWorld* world_{};

    /// Body pairs with disabled collision and the number of constraints that disable each one.
    ea::unordered_map<unsigned long long, unsigned> disabledPairs_;

    void OnContactAdded(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
        JPH::ContactSettings& settings) override
    {
        world_->OnContactSettings(body1, body2, manifold, settings);
        Record(body1, body2, manifold, settings);
    }

    void OnContactPersisted(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
        JPH::ContactSettings& settings) override
    {
        world_->OnContactSettings(body1, body2, manifold, settings);
        Record(body1, body2, manifold, settings);
    }

    /// Return the rolling friction records in a deterministic order and clear the buffer.
    ea::vector<RollingRecord> TakeRolling()
    {
        ea::vector<RollingRecord> result;
        result.swap(rollingRecords_);
        ea::sort(result.begin(), result.end(), [](const RollingRecord& lhs, const RollingRecord& rhs)
        {
            return lhs.bodies_ != rhs.bodies_ ? lhs.bodies_ < rhs.bodies_ : lhs.subShapes_ < rhs.subShapes_;
        });
        return result;
    }

    /// Return the records in a deterministic order and clear the buffer. Call only outside of the Jolt update.
    ea::vector<ContactRecord> Take()
    {
        ea::vector<ContactRecord> result;
        result.swap(records_);
        ea::sort(result.begin(), result.end(), [](const ContactRecord& lhs, const ContactRecord& rhs)
        {
            return lhs.bodies_ != rhs.bodies_ ? lhs.bodies_ < rhs.bodies_ : lhs.subShapes_ < rhs.subShapes_;
        });
        return result;
    }

private:
    void Record(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
        const JPH::ContactSettings& settings)
    {
        const bool flipped = body2.GetID() < body1.GetID();
        const JPH::Body& bodyA = flipped ? body2 : body1;
        const JPH::Body& bodyB = flipped ? body1 : body2;

        ContactRecord record;
        record.bodies_ = MakeBodyPairKey(bodyA.GetID(), bodyB.GetID());
        record.subShapes_ = static_cast<unsigned long long>(manifold.mSubShapeID1.GetValue()) << 32
            | manifold.mSubShapeID2.GetValue();
        record.bodyA_ = reinterpret_cast<RigidBody*>(bodyA.GetUserData());
        record.bodyB_ = reinterpret_cast<RigidBody*>(bodyB.GetUserData());
        if (!record.bodyA_ || !record.bodyB_)
            return;

        // Combine rolling friction as Bullet does
        const float rolling = Min(record.bodyA_->GetRollingFriction() * bodyB.GetFriction()
            + record.bodyB_->GetRollingFriction() * bodyA.GetFriction(), 10.0f);

        // The listener runs before the solver, so the impulses are an estimate for this pair alone
        // shortcut: each manifold of a pair gets a full estimate, so a pair with several manifolds reports and uses
        // too much impulse. Share the impulse between near-parallel manifolds if a game needs it.
        JPH::CollisionEstimationResult estimate;
        if (!settings.mIsSensor && (bodyA.IsDynamic() || bodyB.IsDynamic())
            && (rolling > 0.0f || !IsCollisionEventSkipped(*record.bodyA_, *record.bodyB_)))
        {
            JPH::EstimateCollisionResponse(body1, body2, manifold, estimate, settings);
        }

        // The Jolt normal points from body 1 to body 2
        const Vector3 normal = ToVector3(manifold.mWorldSpaceNormal) * (flipped ? 1.0f : -1.0f);
        for (JPH::uint i = 0; i < manifold.mRelativeContactPointsOn1.size(); ++i)
        {
            const JPH::RVec3 position =
                flipped ? manifold.GetWorldSpaceContactPointOn1(i) : manifold.GetWorldSpaceContactPointOn2(i);
            const float impulse = i < estimate.mContactImpulse.size() ? estimate.mContactImpulse[i] : 0.0f;
            record.contacts_.push_back({ToVector3(position), normal, -manifold.mPenetrationDepth, impulse});
        }

        float totalImpulse = 0.0f;
        if (rolling > 0.0f)
        {
            for (const float impulse : estimate.mContactImpulse)
                totalImpulse += impulse;
        }

        const std::lock_guard<std::mutex> lock(mutex_);
        if (totalImpulse > 0.0f)
        {
            rollingRecords_.push_back(
                {record.bodies_, record.subShapes_, rolling * totalImpulse, manifold.mWorldSpaceNormal});
        }
        records_.push_back(ea::move(record));
    }

    std::mutex mutex_;
    ea::vector<ContactRecord> records_;
    ea::vector<RollingRecord> rollingRecords_;
};

void WriteContacts(VectorBuffer& dest, const ea::vector<PhysicsContact>& contacts, float normalSign)
{
    dest.Clear();
    for (const PhysicsContact& contact : contacts)
    {
        dest.WriteVector3(contact.position_);
        dest.WriteVector3(contact.normal_ * normalSign);
        dest.WriteFloat(contact.distance_);
        dest.WriteFloat(contact.impulse_);
    }
}

/// Jolt debug renderer that sends lines to the Urho3D debug renderer.
class JoltDebugRenderer : public JPH::DebugRendererSimple
{
public:
    void DrawLine(JPH::RVec3Arg from, JPH::RVec3Arg to, JPH::ColorArg color) override
    {
        if (debug_)
        {
            const Color lineColor(color.r / 255.0f, color.g / 255.0f, color.b / 255.0f);
            debug_->AddLine(ToVector3(from), ToVector3(to), lineColor, depthTest_);
        }
    }

    void DrawText3D(JPH::RVec3Arg position, const std::string_view& text, JPH::ColorArg color, float height) override {}

    Urho3D::DebugRenderer* debug_{};
    bool depthTest_{};
};

JoltDebugRenderer& GetJoltDebugRenderer(DebugRenderer* debug, bool depthTest)
{
    static JoltDebugRenderer renderer;
    renderer.debug_ = debug;
    renderer.depthTest_ = depthTest;
    return renderer;
}

bool IsConvexShape(const JPH::Shape* shape)
{
    // Scaled and offset shapes wrap the convex shape
    while (shape->GetType() == JPH::EShapeType::Decorated)
        shape = static_cast<const JPH::DecoratedShape*>(shape)->GetInnerShape();
    return shape->GetType() == JPH::EShapeType::Convex;
}

/// Slow the roll of a dynamic body by an angular impulse of limited size.
void ApplyRollingFriction(JPH::PhysicsSystem& system, const JPH::BodyID& bodyID, float limit, JPH::Vec3Arg normal)
{
    JPH::BodyLockWrite lock(system.GetBodyLockInterface(), bodyID);
    if (!lock.Succeeded() || !lock.GetBody().IsDynamic())
        return;

    JPH::Body& body = lock.GetBody();
    // The spin about the contact normal stays, as in the original physics
    const JPH::Vec3 spin = normal * normal.Dot(body.GetAngularVelocity());
    const JPH::Vec3 velocity = body.GetAngularVelocity() - spin;
    const float speed = velocity.Length();
    if (speed <= 0.0f)
        return;

    const JPH::Vec3 axis = velocity / speed;
    const float change = Min(speed, limit * axis.Dot(body.GetInverseInertia().Multiply3x3(axis)));
    body.SetAngularVelocity(spin + axis * (speed - change));
}

void ClearResult(PhysicsRaycastResult& result)
{
    result.position_ = Vector3::ZERO;
    result.normal_ = Vector3::ZERO;
    result.distance_ = M_INFINITY;
    result.hitFraction_ = 0.0f;
    result.body_ = nullptr;
}

RigidBody* GetRigidBody(JPH::PhysicsSystem& system, const JPH::BodyID& bodyID)
{
    return reinterpret_cast<RigidBody*>(system.GetBodyInterface().GetUserData(bodyID));
}

PhysicsRaycastResult MakeRaycastResult(
    JPH::PhysicsSystem& system, const Ray& ray, const JPH::RRayCast& rayCast, const JPH::RayCastResult& hit)
{
    PhysicsRaycastResult result;
    result.position_ = ToVector3(rayCast.GetPointOnRay(hit.mFraction));
    result.distance_ = (result.position_ - ray.origin_).Length();
    result.hitFraction_ = hit.mFraction;
    JPH::BodyLockRead lock(system.GetBodyLockInterface(), hit.mBodyID);
    if (lock.Succeeded())
    {
        const JPH::Body& body = lock.GetBody();
        result.normal_ =
            GetRayHitNormal(body, hit.mSubShapeID2, rayCast.GetPointOnRay(hit.mFraction), ray.direction_);
        result.body_ = reinterpret_cast<RigidBody*>(body.GetUserData());
    }
    return result;
}

void CastShape(JPH::PhysicsSystem& system, PhysicsRaycastResult& result, const JPH::Shape* shape,
    const Vector3& startPos, const Quaternion& startRot, const Vector3& endPos, const Quaternion& endRot,
    unsigned collisionMask, JPH::BodyID ignoredBody = {})
{
    JPH::ShapeCastSettings settings;
    settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
    const QueryBodyFilter filter(collisionMask, ignoredBody);

    // Jolt does not sweep a rotation. Cast short parts of the path, each with its middle rotation.
    // shortcut: endRot itself is not tested, so the cast can miss a hit in the last half part. Add a cast if needed.
    const float angle = 2.0f * Acos(Min(Abs(startRot.DotProduct(endRot)), 1.0f));
    const int numParts = Clamp(CeilToInt(angle / 10.0f), 1, 16);
    for (int i = 0; i < numParts; ++i)
    {
        const Vector3 from = startPos.Lerp(endPos, static_cast<float>(i) / numParts);
        const Vector3 to = startPos.Lerp(endPos, static_cast<float>(i + 1) / numParts);
        const Quaternion rotation = startRot.Slerp(endRot, (i + 0.5f) / numParts);
        const JPH::RShapeCast shapeCast = JPH::RShapeCast::sFromWorldTransform(shape, JPH::Vec3::sReplicate(1.0f),
            JPH::RMat44::sRotationTranslation(ToJoltQuat(rotation), ToJoltVec3(from)), ToJoltVec3(to - from));
        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
        system.GetNarrowPhaseQuery().CastShape(shapeCast, settings, JPH::RVec3::sZero(), collector, {}, {}, filter);

        if (collector.HadHit())
        {
            const JPH::ShapeCastResult& hit = collector.mHit;
            result.body_ = GetRigidBody(system, hit.mBodyID2);
            result.position_ = ToVector3(hit.mContactPointOn2);
            result.normal_ = -ToVector3(hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()));
            result.hitFraction_ = (i + hit.mFraction) / numParts;
            result.distance_ = result.hitFraction_ * (endPos - startPos).Length();
            return;
        }
    }
    ClearResult(result);
}

void CollideShape(JPH::PhysicsSystem& system, ea::vector<RigidBody*>& result, const JPH::Shape* shape,
    JPH::RMat44Arg centerOfMassTransform, unsigned collisionMask, JPH::BodyID ignoredBody = {})
{
    // Keeps one hit for each body, so a trimesh does not collect one hit for each triangle
    struct BodyCollector : JPH::CollideShapeCollector
    {
        ea::vector<JPH::BodyID> bodies_;
        void AddHit(const JPH::CollideShapeResult& hit) override
        {
            if (!bodies_.contains(hit.mBodyID2))
                bodies_.push_back(hit.mBodyID2);
        }
    } collector;
    const QueryBodyFilter filter(collisionMask, ignoredBody);
    JPH::CollideShapeSettings settings;
    settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
    system.GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sReplicate(1.0f), centerOfMassTransform, settings,
        JPH::RVec3::sZero(), collector, {}, {}, filter);

    for (const JPH::BodyID id : collector.bodies_)
    {
        RigidBody* body = GetRigidBody(system, id);
        if (body && !result.contains(body))
            result.push_back(body);
    }
}

} // namespace

void DrawDebugShape(DebugRenderer* debug, const JPH::Shape* shape, const Vector3& position, const Quaternion& rotation,
    const Color& color, bool depthTest)
{
    if (!debug || !shape)
        return;

    const JPH::RMat44 centerOfMassTransform = JPH::RMat44::sRotationTranslation(ToJoltQuat(rotation),
        ToJoltVec3(position + rotation * ToVector3(shape->GetCenterOfMass())));
    shape->Draw(&GetJoltDebugRenderer(debug, depthTest), centerOfMassTransform, JPH::Vec3::sReplicate(1.0f),
        JPH::Color(color.ToUInt()), false, true);
}

void DrawDebugConstraint(DebugRenderer* debug, const JPH::Constraint* constraint, bool depthTest)
{
    JPH::DebugRenderer& renderer = GetJoltDebugRenderer(debug, depthTest);
    constraint->DrawConstraint(&renderer);
    constraint->DrawConstraintLimits(&renderer);
}

void InitializeJolt()
{
    if (JPH::Factory::sInstance)
        return;

    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();
}

struct PhysicsWorld::JoltData
{
    explicit JoltData(const PhysicsWorldConfig& config)
        : broadPhaseLayers_(NUM_OBJECT_LAYERS, NUM_OBJECT_LAYERS)
        , objectLayerFilter_(NUM_OBJECT_LAYERS)
        , groupFilter_(new LayerMaskGroupFilter())
        , tempAllocator_(TEMP_ALLOCATOR_SIZE)
    {
        broadPhaseLayers_.MapObjectToBroadPhaseLayer(OBJECT_LAYER_STATIC, JPH::BroadPhaseLayer(OBJECT_LAYER_STATIC));
        broadPhaseLayers_.MapObjectToBroadPhaseLayer(OBJECT_LAYER_MOVING, JPH::BroadPhaseLayer(OBJECT_LAYER_MOVING));
        objectLayerFilter_.EnableCollision(OBJECT_LAYER_MOVING, OBJECT_LAYER_MOVING);
        objectLayerFilter_.EnableCollision(OBJECT_LAYER_MOVING, OBJECT_LAYER_STATIC);
        objectVsBroadPhaseFilter_ = ea::make_unique<JPH::ObjectVsBroadPhaseLayerFilterTable>(
            broadPhaseLayers_, NUM_OBJECT_LAYERS, objectLayerFilter_, NUM_OBJECT_LAYERS);

        const int numThreads = Max(static_cast<int>(std::thread::hardware_concurrency()) - 1, 1);
        jobSystem_.Init(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, numThreads);

        system_.Init(config.maxBodies_, 0, config.maxBodyPairs_, config.maxContactConstraints_, broadPhaseLayers_,
            *objectVsBroadPhaseFilter_, objectLayerFilter_);

        // Combine friction and restitution as a product, as in the original physics
        system_.SetCombineFriction([](const JPH::Body& lhs, const JPH::SubShapeID&, const JPH::Body& rhs,
                                       const JPH::SubShapeID&) { return lhs.GetFriction() * rhs.GetFriction(); });
        system_.SetCombineRestitution(
            [](const JPH::Body& lhs, const JPH::SubShapeID&, const JPH::Body& rhs, const JPH::SubShapeID&)
        { return lhs.GetRestitution() * rhs.GetRestitution(); });

        system_.SetContactListener(&contactRecorder_);

        // Bodies collide with the back faces of meshes, as in the original physics
        // shortcut: Jolt CCD ignores back faces, so a fast body with CCD can pass through a back face.
        system_.SetSimCollideBodyVsBody([](const JPH::Body& body1, const JPH::Body& body2, JPH::Mat44Arg transform1,
            JPH::Mat44Arg transform2, JPH::CollideShapeSettings& settings, JPH::CollideShapeCollector& collector,
            const JPH::ShapeFilter& shapeFilter)
        {
            settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
            JPH::PhysicsSystem::sDefaultSimCollideBodyVsBody(
                body1, body2, transform1, transform2, settings, collector, shapeFilter);
        });
    }

    JPH::BroadPhaseLayerInterfaceTable broadPhaseLayers_;
    JPH::ObjectLayerPairFilterTable objectLayerFilter_;
    ea::unique_ptr<JPH::ObjectVsBroadPhaseLayerFilterTable> objectVsBroadPhaseFilter_;
    JPH::Ref<JPH::GroupFilter> groupFilter_;
    JPH::TempAllocatorImplWithMallocFallback tempAllocator_;
    JPH::JobSystemThreadPool jobSystem_;
    ContactRecorder contactRecorder_;
    JPH::PhysicsSystem system_;
};

PhysicsWorld::PhysicsWorld(Context* context)
    : Component(context)
    , triMeshCache_{MakeShared<CollisionGeometryDataCache>(context_, SHAPE_TRIANGLEMESH)}
    , convexCache_{MakeShared<CollisionGeometryDataCache>(context_, SHAPE_CONVEXHULL)}
    , gimpactTrimeshCache_{MakeShared<CollisionGeometryDataCache>(context_, SHAPE_GIMPACTMESH)}
{
    InitializeJolt();
    jolt_ = ea::make_unique<JoltData>(PhysicsWorld::config);
    jolt_->contactRecorder_.world_ = this;
    jolt_->system_.SetGravity(ToJoltVec3(DEFAULT_GRAVITY));
}

PhysicsWorld::~PhysicsWorld()
{
    // Force all remaining constraints, rigid bodies and collision shapes to release themselves
    for (auto i = constraints_.begin(); i != constraints_.end(); ++i)
        (*i)->ReleaseConstraint();

    for (auto i = rigidBodies_.begin(); i != rigidBodies_.end(); ++i)
        (*i)->ReleaseBody();

    for (auto i = collisionShapes_.begin(); i != collisionShapes_.end(); ++i)
        (*i)->ReleaseShape();
}

void PhysicsWorld::RegisterObject(Context* context)
{
    context->AddFactoryReflection<PhysicsWorld>(Category_Subsystem);

    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Gravity", GetGravity, SetGravity, Vector3, DEFAULT_GRAVITY, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Physics FPS", int, fps_, DEFAULT_FPS, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Max Substeps", int, maxSubSteps_, 0, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Solver Iterations", GetNumIterations, SetNumIterations, int, 10, AM_DEFAULT);
    URHO3D_ATTRIBUTE(
        "Net Max Angular Vel.", float, maxNetworkAngularVelocity_, DEFAULT_MAX_NETWORK_ANGULAR_VELOCITY, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Interpolation", bool, interpolation_, true, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Internal Edge Utility", bool, internalEdge_, true, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Split Impulse", GetSplitImpulse, SetSplitImpulse, bool, false, AM_DEFAULT);
}

void PhysicsWorld::DrawDebugGeometry(DebugRenderer* debug, bool depthTest)
{
    if (debug)
    {
        URHO3D_PROFILE("PhysicsDrawDebug");

        JPH::BodyManager::DrawSettings settings;
        settings.mDrawShapeWireframe = true;
        jolt_->system_.DrawBodies(settings, &GetJoltDebugRenderer(debug, depthTest));
        jolt_->system_.DrawConstraints(&GetJoltDebugRenderer(debug, depthTest));
        GetJoltDebugRenderer(nullptr, false);
    }
}

void PhysicsWorld::Update(float timeStep)
{
    URHO3D_PROFILE("UpdatePhysics");

    float internalTimeStep = 1.0f / fps_;
    int maxSubSteps = (int)(timeStep * fps_) + 1;
    unsigned numSteps = 0;
    if (maxSubSteps_ < 0)
    {
        internalTimeStep = timeStep;
        numSteps = 1;
        timeAcc_ = 0.0f;
    }
    else
    {
        if (maxSubSteps_ > 0)
            maxSubSteps = Min(maxSubSteps, maxSubSteps_);

        timeAcc_ += timeStep;
        while (timeAcc_ >= internalTimeStep && (int)numSteps < maxSubSteps)
        {
            timeAcc_ -= internalTimeStep;
            ++numSteps;
        }

        // In interpolated mode the time that the substep limit cuts off is dropped, as in the original physics
        if (interpolation_ && timeAcc_ >= internalTimeStep)
            timeAcc_ = std::fmod(timeAcc_, internalTimeStep);
    }

    delayedWorldTransforms_.clear();
    simulating_ = true;
    PreUpdate(timeStep);

    // The adaptive step has no remainder: blend 1 shows the current state
    StepSimulation(numSteps, internalTimeStep, maxSubSteps_ < 0 ? internalTimeStep : timeAcc_);

    PostUpdate(timeStep, timeAcc_);
    simulating_ = false;
    ApplyDelayedWorldTransforms();
}

void PhysicsWorld::StepSimulation(unsigned numSteps, float fixedTimeStep, float overtime)
{
    for (unsigned i = 0; i < numSteps; ++i)
    {
        remainingSteps_ = numSteps - i;
        PreStep(fixedTimeStep);

        for (RigidBody* body : rigidBodies_)
            body->PreStepSimulation(fixedTimeStep);

        inJoltUpdate_ = true;
        const JPH::EPhysicsUpdateError error =
            jolt_->system_.Update(fixedTimeStep, 1, &jolt_->tempAllocator_, &jolt_->jobSystem_);
        inJoltUpdate_ = false;
        if (static_cast<unsigned>(error) != lastUpdateError_)
        {
            lastUpdateError_ = static_cast<unsigned>(error);
            if (lastUpdateError_ != 0)
                URHO3D_LOGWARNING("Physics: the Jolt update reports error flags {}", lastUpdateError_);
        }

        // Collect first: a handler of the broken event may remove constraints
        ea::vector<WeakPtr<Constraint>> broken;
        for (Constraint* constraint : constraints_)
        {
            if (constraint->IsOverBreakLimit(fixedTimeStep))
                broken.emplace_back(constraint);
        }
        for (const WeakPtr<Constraint>& constraint : broken)
        {
            if (constraint)
                constraint->Break();
        }

        for (const RollingRecord& record : jolt_->contactRecorder_.TakeRolling())
        {
            for (const JPH::BodyID id : SplitBodyPairKey(record.bodies_))
                ApplyRollingFriction(jolt_->system_, id, record.limit_, record.normal_);
        }

        // Sync the nodes after each substep, as in the original physics
        for (RigidBody* body : rigidBodies_)
            body->CaptureSimulationPose();
        for (RigidBody* body : rigidBodies_)
            body->ApplySimulationPose(1.0f);
        ApplyDelayedWorldTransforms();

        PostStep(fixedTimeStep);
    }
    remainingSteps_ = 1;

    // The original physics clears the forces on each update, also when no substep runs
    if (numSteps == 0 && interpolation_)
    {
        for (RigidBody* body : rigidBodies_)
            body->ResetForces();
    }

    // Blend between the last two steps by the time that remains after them
    const float blend = interpolation_ && fixedTimeStep > 0.0f ? Clamp(overtime / fixedTimeStep, 0.0f, 1.0f) : 1.0f;
    for (RigidBody* body : rigidBodies_)
        body->ApplySimulationPose(blend);
}

void PhysicsWorld::CustomUpdate(
    unsigned numSteps, float fixedTimeStep, float overtime, ea::optional<NetworkFrameSync> sync)
{
    URHO3D_PROFILE("UpdatePhysics");
    const float timeStep = numSteps * fixedTimeStep + overtime;

    delayedWorldTransforms_.clear();
    simulating_ = true;
    PreUpdate(timeStep);

    timeAcc_ = overtime;
    synchronizedStep_ = sync;
    StepSimulation(numSteps, fixedTimeStep, overtime);

    PostUpdate(timeStep, overtime);
    simulating_ = false;
    ApplyDelayedWorldTransforms();
}

void PhysicsWorld::UpdateCollisions()
{
    // Queries see moved bodies with no step, because Jolt updates the broad phase on each move.
    // shortcut: no new contacts or events, Jolt finds contacts only in PhysicsSystem::Update.
}

void PhysicsWorld::SetGravity(const Vector3& gravity)
{
    jolt_->system_.SetGravity(ToJoltVec3(gravity));
}

void PhysicsWorld::SetNumIterations(int num)
{
    JPH::PhysicsSettings settings = jolt_->system_.GetPhysicsSettings();
    settings.mNumVelocitySteps = Clamp(num, 1, MAX_SOLVER_ITERATIONS);
    jolt_->system_.SetPhysicsSettings(settings);
}

void PhysicsWorld::SetSplitImpulse(bool enable)
{
    splitImpulse_ = enable;
}

void PhysicsWorld::Raycast(
    ea::vector<PhysicsRaycastResult>& result, const Ray& ray, float maxDistance, unsigned collisionMask)
{
    URHO3D_PROFILE("PhysicsRaycast");

    if (maxDistance >= M_INFINITY)
        URHO3D_LOGWARNING("Infinite maxDistance in physics raycast is not supported");

    const JPH::RRayCast rayCast(ToJoltVec3(ray.origin_), ToJoltVec3(maxDistance * ray.direction_));
    JPH::AllHitCollisionCollector<JPH::CastRayCollector> collector;
    jolt_->system_.GetNarrowPhaseQuery().CastRay(
        rayCast, MakeRayCastSettings(), collector, {}, {}, QueryBodyFilter(collisionMask));

    for (const JPH::RayCastResult& hit : collector.mHits)
        result.push_back(MakeRaycastResult(jolt_->system_, ray, rayCast, hit));

    ea::quick_sort(result.begin(), result.end(), CompareRaycastResults);
}

void PhysicsWorld::RaycastSingle(
    PhysicsRaycastResult& result, const Ray& ray, float maxDistance, unsigned collisionMask)
{
    URHO3D_PROFILE("PhysicsRaycastSingle");

    if (maxDistance >= M_INFINITY)
        URHO3D_LOGWARNING("Infinite maxDistance in physics raycast is not supported");

    const JPH::RRayCast rayCast(ToJoltVec3(ray.origin_), ToJoltVec3(maxDistance * ray.direction_));
    JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
    jolt_->system_.GetNarrowPhaseQuery().CastRay(
        rayCast, MakeRayCastSettings(), collector, {}, {}, QueryBodyFilter(collisionMask));

    if (collector.HadHit())
        result = MakeRaycastResult(jolt_->system_, ray, rayCast, collector.mHit);
    else
        ClearResult(result);
}

void PhysicsWorld::RaycastSingleSegmented(PhysicsRaycastResult& result, const Ray& ray, float maxDistance,
    float segmentDistance, unsigned collisionMask, float overlapDistance)
{
    URHO3D_PROFILE("PhysicsRaycastSingleSegmented");

    assert(overlapDistance < segmentDistance);

    if (maxDistance >= M_INFINITY)
        URHO3D_LOGWARNING("Infinite maxDistance in physics raycast is not supported");

    const auto count = CeilToInt(maxDistance / segmentDistance);

    Vector3 start = ray.origin_;
    // overlap a bit with the previous segment for better precision, to avoid missing hits
    const Vector3 overlap = ray.direction_ * overlapDistance;
    float remainingDistance = maxDistance;

    for (auto i = 0; i < count; ++i)
    {
        const float distance = Min(remainingDistance, segmentDistance); // The last segment may be shorter
        const Vector3 end = start + distance * ray.direction_;

        const JPH::RRayCast rayCast(ToJoltVec3(start), ToJoltVec3(end - start));
        JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
        jolt_->system_.GetNarrowPhaseQuery().CastRay(
            rayCast, MakeRayCastSettings(), collector, {}, {}, QueryBodyFilter(collisionMask));

        if (collector.HadHit())
        {
            result = MakeRaycastResult(jolt_->system_, ray, rayCast, collector.mHit);
            // No need to cast the rest of the segments
            return;
        }

        // Use the end position as the new start position
        start = end - overlap;
        remainingDistance -= segmentDistance;
    }

    // Didn't hit anything
    ClearResult(result);
}

void PhysicsWorld::SphereCast(
    PhysicsRaycastResult& result, const Ray& ray, float radius, float maxDistance, unsigned collisionMask)
{
    URHO3D_PROFILE("PhysicsSphereCast");

    if (maxDistance >= M_INFINITY)
        URHO3D_LOGWARNING("Infinite maxDistance in physics sphere cast is not supported");

    JPH::SphereShape shape(Max(radius, M_EPSILON));
    shape.SetEmbedded();
    CastShape(jolt_->system_, result, &shape, ray.origin_, Quaternion::IDENTITY,
        ray.origin_ + maxDistance * ray.direction_, Quaternion::IDENTITY, collisionMask);
}

void PhysicsWorld::ConvexCast(PhysicsRaycastResult& result, CollisionShape* shape, const Vector3& startPos,
    const Quaternion& startRot, const Vector3& endPos, const Quaternion& endRot, unsigned collisionMask)
{
    if (!shape || !shape->GetCollisionShape())
    {
        URHO3D_LOGERROR("Null collision shape for convex cast");
        ClearResult(result);
        return;
    }

    if (!IsConvexShape(shape->GetCollisionShape()))
    {
        URHO3D_LOGERROR("Can not use non-convex collision shape for convex cast");
        ClearResult(result);
        return;
    }

    // If shape is attached in a rigidbody, make sure it is not returned in the sweep result
    auto* bodyComp = shape->GetComponent<RigidBody>();
    const JPH::BodyID ignoredBody = bodyComp && bodyComp->GetBody() ? bodyComp->GetBody()->GetID() : JPH::BodyID();

    // Take the shape's offset position & rotation into account
    Node* shapeNode = shape->GetNode();
    Matrix3x4 startTransform(startPos, startRot, shapeNode ? shapeNode->GetWorldScale() : Vector3::ONE);
    Matrix3x4 endTransform(endPos, endRot, shapeNode ? shapeNode->GetWorldScale() : Vector3::ONE);
    Vector3 effectiveStartPos = startTransform * shape->GetPosition();
    Vector3 effectiveEndPos = endTransform * shape->GetPosition();
    Quaternion effectiveStartRot = startRot * shape->GetRotation();
    Quaternion effectiveEndRot = endRot * shape->GetRotation();

    URHO3D_PROFILE("PhysicsConvexCast");
    CastShape(jolt_->system_, result, shape->GetCollisionShape(), effectiveStartPos, effectiveStartRot, effectiveEndPos,
        effectiveEndRot, collisionMask, ignoredBody);
}

void PhysicsWorld::ConvexCast(PhysicsRaycastResult& result, const JPH::Shape* shape, const Vector3& startPos,
    const Quaternion& startRot, const Vector3& endPos, const Quaternion& endRot, unsigned collisionMask)
{
    if (!shape)
    {
        URHO3D_LOGERROR("Null collision shape for convex cast");
        ClearResult(result);
        return;
    }

    if (!IsConvexShape(shape))
    {
        URHO3D_LOGERROR("Can not use non-convex collision shape for convex cast");
        ClearResult(result);
        return;
    }

    URHO3D_PROFILE("PhysicsConvexCast");
    CastShape(jolt_->system_, result, shape, startPos, startRot, endPos, endRot, collisionMask);
}

void PhysicsWorld::GetRigidBodies(ea::vector<RigidBody*>& result, const Sphere& sphere, unsigned collisionMask)
{
    URHO3D_PROFILE("PhysicsSphereQuery");

    result.clear();

    JPH::SphereShape shape(Max(sphere.radius_, M_EPSILON));
    shape.SetEmbedded();
    CollideShape(jolt_->system_, result, &shape, JPH::RMat44::sTranslation(ToJoltVec3(sphere.center_)), collisionMask);
}

void PhysicsWorld::GetRigidBodies(ea::vector<RigidBody*>& result, const BoundingBox& box, unsigned collisionMask)
{
    URHO3D_PROFILE("PhysicsBoxQuery");

    result.clear();

    JPH::BoxShape shape(ToJoltVec3(VectorMax(box.HalfSize(), Vector3::ONE * M_EPSILON)), 0.0f);
    shape.SetEmbedded();
    CollideShape(jolt_->system_, result, &shape, JPH::RMat44::sTranslation(ToJoltVec3(box.Center())), collisionMask);
}

void PhysicsWorld::GetRigidBodies(ea::vector<RigidBody*>& result, const RigidBody* body)
{
    URHO3D_PROFILE("PhysicsBodyQuery");

    result.clear();

    if (!body || !body->GetBody())
        return;

    const JPH::Body* joltBody = body->GetBody();
    CollideShape(jolt_->system_, result, joltBody->GetShape(), joltBody->GetCenterOfMassTransform(),
        body->GetCollisionMask(), joltBody->GetID());
}

Vector3 PhysicsWorld::GetGravity() const
{
    return ToVector3(jolt_->system_.GetGravity());
}

int PhysicsWorld::GetNumIterations() const
{
    return static_cast<int>(jolt_->system_.GetPhysicsSettings().mNumVelocitySteps);
}

bool PhysicsWorld::GetSplitImpulse() const
{
    return splitImpulse_;
}

JPH::PhysicsSystem* PhysicsWorld::GetWorld() const
{
    return &jolt_->system_;
}

JPH::GroupFilter* PhysicsWorld::GetGroupFilter() const
{
    return jolt_->groupFilter_.GetPtr();
}

void PhysicsWorld::SendCollisionEvents()
{
    URHO3D_PROFILE("SendCollisionEvents");

    previousCollisions_ = ea::move(currentCollisions_);
    currentCollisions_.clear();
    physicsCollisionData_.clear();
    nodeCollisionData_.clear();

    for (const ContactRecord& record : jolt_->contactRecorder_.Take())
    {
        if (IsCollisionEventSkipped(*record.bodyA_, *record.bodyB_))
            continue;

        PhysicsCollisionPair& pair = currentCollisions_[record.bodies_];
        pair.bodyA_ = record.bodyA_;
        pair.bodyB_ = record.bodyB_;
        pair.revisionA_ = record.bodyA_->GetRevision();
        pair.revisionB_ = record.bodyB_->GetRevision();
        pair.contacts_.insert(pair.contacts_.end(), record.contacts_.begin(), record.contacts_.end());
    }

    // Jolt reports no contacts for sleeping bodies, so an unchanged sleeping pair keeps its stored contacts
    const JPH::BodyInterface& bodyInterface = jolt_->system_.GetBodyInterface();
    for (auto& [key, pair] : previousCollisions_)
    {
        if (currentCollisions_.find(key) != currentCollisions_.end() || !pair.bodyA_ || !pair.bodyB_)
            continue;
        if (pair.bodyA_->IsActive() || pair.bodyB_->IsActive() || IsCollisionEventSkipped(*pair.bodyA_, *pair.bodyB_))
            continue;
        if (pair.revisionA_ != pair.bodyA_->GetRevision() || pair.revisionB_ != pair.bodyB_->GetRevision())
            continue;
        const auto bodies = SplitBodyPairKey(key);
        if (bodyInterface.IsAdded(bodies[0]) && bodyInterface.IsAdded(bodies[1]))
            currentCollisions_[key] = ea::move(pair);
    }

    // Event handlers can destroy bodies and nodes, so check the weak pointers after each event
    physicsCollisionData_[PhysicsCollision::P_WORLD] = this;
    for (const auto& [key, pair] : currentCollisions_)
    {
        RigidBody* bodyA = pair.bodyA_;
        RigidBody* bodyB = pair.bodyB_;
        if (!bodyA || !bodyB)
            continue;

        Node* nodeA = bodyA->GetNode();
        Node* nodeB = bodyB->GetNode();
        const WeakPtr<Node> nodeWeakA(nodeA);
        const WeakPtr<Node> nodeWeakB(nodeB);
        const auto isRemoved = [&] { return !nodeWeakA || !nodeWeakB || !pair.bodyA_ || !pair.bodyB_; };
        if (isRemoved())
            continue;

        const bool trigger = bodyA->IsTrigger() || bodyB->IsTrigger();
        const bool newCollision = previousCollisions_.find(key) == previousCollisions_.end();

        physicsCollisionData_[PhysicsCollision::P_NODEA] = nodeA;
        physicsCollisionData_[PhysicsCollision::P_NODEB] = nodeB;
        physicsCollisionData_[PhysicsCollision::P_BODYA] = bodyA;
        physicsCollisionData_[PhysicsCollision::P_BODYB] = bodyB;
        physicsCollisionData_[PhysicsCollision::P_TRIGGER] = trigger;
        WriteContacts(contacts_, pair.contacts_, 1.0f);
        physicsCollisionData_[PhysicsCollision::P_CONTACTS] = contacts_.GetBuffer();

        if (newCollision)
        {
            SendEvent(E_PHYSICSCOLLISIONSTART, physicsCollisionData_);
            if (isRemoved())
                continue;
        }

        SendEvent(E_PHYSICSCOLLISION, physicsCollisionData_);
        if (isRemoved())
            continue;

        nodeCollisionData_[NodeCollision::P_BODY] = bodyA;
        nodeCollisionData_[NodeCollision::P_OTHERNODE] = nodeB;
        nodeCollisionData_[NodeCollision::P_OTHERBODY] = bodyB;
        nodeCollisionData_[NodeCollision::P_TRIGGER] = trigger;
        nodeCollisionData_[NodeCollision::P_CONTACTS] = contacts_.GetBuffer();

        if (newCollision)
        {
            nodeA->SendEvent(E_NODECOLLISIONSTART, nodeCollisionData_);
            if (isRemoved())
                continue;
        }

        nodeA->SendEvent(E_NODECOLLISION, nodeCollisionData_);
        if (isRemoved())
            continue;

        // Flip the perspective to body B
        WriteContacts(contacts_, pair.contacts_, -1.0f);
        nodeCollisionData_[NodeCollision::P_BODY] = bodyB;
        nodeCollisionData_[NodeCollision::P_OTHERNODE] = nodeA;
        nodeCollisionData_[NodeCollision::P_OTHERBODY] = bodyA;
        nodeCollisionData_[NodeCollision::P_CONTACTS] = contacts_.GetBuffer();

        if (newCollision)
        {
            nodeB->SendEvent(E_NODECOLLISIONSTART, nodeCollisionData_);
            if (isRemoved())
                continue;
        }

        nodeB->SendEvent(E_NODECOLLISION, nodeCollisionData_);
    }

    physicsCollisionData_.clear();
    nodeCollisionData_.clear();
    physicsCollisionData_[PhysicsCollisionEnd::P_WORLD] = this;
    for (const auto& [key, pair] : previousCollisions_)
    {
        RigidBody* bodyA = pair.bodyA_;
        RigidBody* bodyB = pair.bodyB_;
        if (currentCollisions_.find(key) != currentCollisions_.end() || !bodyA || !bodyB
            || IsCollisionEventSkipped(*bodyA, *bodyB))
            continue;

        Node* nodeA = bodyA->GetNode();
        Node* nodeB = bodyB->GetNode();
        const WeakPtr<Node> nodeWeakA(nodeA);
        const WeakPtr<Node> nodeWeakB(nodeB);
        const auto isRemoved = [&] { return !nodeWeakA || !nodeWeakB || !pair.bodyA_ || !pair.bodyB_; };
        if (isRemoved())
            continue;

        const bool trigger = bodyA->IsTrigger() || bodyB->IsTrigger();

        physicsCollisionData_[PhysicsCollisionEnd::P_BODYA] = bodyA;
        physicsCollisionData_[PhysicsCollisionEnd::P_BODYB] = bodyB;
        physicsCollisionData_[PhysicsCollisionEnd::P_NODEA] = nodeA;
        physicsCollisionData_[PhysicsCollisionEnd::P_NODEB] = nodeB;
        physicsCollisionData_[PhysicsCollisionEnd::P_TRIGGER] = trigger;

        SendEvent(E_PHYSICSCOLLISIONEND, physicsCollisionData_);
        if (isRemoved())
            continue;

        nodeCollisionData_[NodeCollisionEnd::P_BODY] = bodyA;
        nodeCollisionData_[NodeCollisionEnd::P_OTHERNODE] = nodeB;
        nodeCollisionData_[NodeCollisionEnd::P_OTHERBODY] = bodyB;
        nodeCollisionData_[NodeCollisionEnd::P_TRIGGER] = trigger;

        nodeA->SendEvent(E_NODECOLLISIONEND, nodeCollisionData_);
        if (isRemoved())
            continue;

        nodeCollisionData_[NodeCollisionEnd::P_BODY] = bodyB;
        nodeCollisionData_[NodeCollisionEnd::P_OTHERNODE] = nodeA;
        nodeCollisionData_[NodeCollisionEnd::P_OTHERBODY] = bodyA;

        nodeB->SendEvent(E_NODECOLLISIONEND, nodeCollisionData_);
    }
}

void PhysicsWorld::ApplyDelayedWorldTransforms()
{
    // Apply delayed (parented) world transforms now
    while (!delayedWorldTransforms_.empty())
    {
        for (auto i = delayedWorldTransforms_.begin();
             i != delayedWorldTransforms_.end();)
        {
            const DelayedWorldTransform& transform = i->second;

            // If parent's transform has already been assigned, can proceed
            if (!delayedWorldTransforms_.contains(transform.parentRigidBody_))
            {
                transform.rigidBody_->ApplyWorldTransform(transform.worldPosition_, transform.worldRotation_);
                i = delayedWorldTransforms_.erase(i);
            }
            else
                ++i;
        }
    }
}

void PhysicsWorld::SetFps(int fps)
{
    fps_ = (unsigned)Clamp(fps, 1, 1000);
}

void PhysicsWorld::SetMaxSubSteps(int num)
{
    maxSubSteps_ = num;
}

void PhysicsWorld::SetUpdateEnabled(bool enable)
{
    updateEnabled_ = enable;
}

void PhysicsWorld::SetInterpolation(bool enable)
{
    interpolation_ = enable;
}

void PhysicsWorld::SetInternalEdge(bool enable)
{
    internalEdge_ = enable;
}

void PhysicsWorld::SetMaxNetworkAngularVelocity(float velocity)
{
    maxNetworkAngularVelocity_ = Clamp(velocity, 1.0f, 32767.0f);
}

void PhysicsWorld::RemoveCachedGeometry(Model* model)
{
    triMeshCache_->ReleaseCachedGeometry(model);
    convexCache_->ReleaseCachedGeometry(model);
    gimpactTrimeshCache_->ReleaseCachedGeometry(model);
}

void PhysicsWorld::GetCollidingBodies(ea::vector<RigidBody*>& result, const RigidBody* body)
{
    URHO3D_PROFILE("GetCollidingBodies");

    result.clear();

    for (const auto& [key, pair] : currentCollisions_)
    {
        if (pair.bodyA_ == body)
        {
            if (pair.bodyB_)
                result.push_back(pair.bodyB_);
        }
        else if (pair.bodyB_ == body)
        {
            if (pair.bodyA_)
                result.push_back(pair.bodyA_);
        }
    }
}

void PhysicsWorld::AddRigidBody(RigidBody* body)
{
    rigidBodies_.push_back(body);
}

void PhysicsWorld::RemoveRigidBody(RigidBody* body)
{
    rigidBodies_.erase_first(body);
    // Remove possible dangling pointer from the delayedWorldTransforms structure
    delayedWorldTransforms_.erase(body);
}

void PhysicsWorld::AddCollisionShape(CollisionShape* shape)
{
    collisionShapes_.push_back(shape);
}

void PhysicsWorld::RemoveCollisionShape(CollisionShape* shape)
{
    collisionShapes_.erase_first(shape);
}

void PhysicsWorld::AddConstraint(Constraint* constraint)
{
    constraints_.push_back(constraint);
}

void PhysicsWorld::RemoveConstraint(Constraint* constraint)
{
    constraints_.erase_first(constraint);
}

void PhysicsWorld::SetBodyPairDisabled(unsigned long long bodyPair, bool disabled)
{
    auto& pairs = jolt_->contactRecorder_.disabledPairs_;
    if (disabled)
        ++pairs[bodyPair];
    else if (auto i = pairs.find(bodyPair); i != pairs.end() && --i->second == 0)
        pairs.erase(i);
}

void PhysicsWorld::AddDelayedWorldTransform(const DelayedWorldTransform& transform)
{
    delayedWorldTransforms_[transform.rigidBody_] = transform;
}

void PhysicsWorld::DrawDebugGeometry(bool depthTest)
{
    auto* debug = GetComponent<DebugRenderer>();
    DrawDebugGeometry(debug, depthTest);
}

void PhysicsWorld::SetDebugRenderer(DebugRenderer* debug)
{
    debugRenderer_ = debug;
}

void PhysicsWorld::SetDebugDepthTest(bool enable)
{
    debugDepthTest_ = enable;
}

void PhysicsWorld::OnSceneSet(Scene* previousScene, Scene* scene)
{
    // Subscribe to the scene subsystem update, which will trigger the physics simulation step
    if (scene)
    {
        scene_ = GetScene();
        SubscribeToEvent(scene_, E_SCENESUBSYSTEMUPDATE, &PhysicsWorld::HandleSceneSubsystemUpdate);
        SubscribeToEvent(scene_, E_WORLDORIGINUPDATE, &PhysicsWorld::HandleWorldOriginUpdate);
#ifdef URHO3D_PARTICLE_GRAPH
        SubscribeToEvent(scene_, E_PARTICLEBOUNCE, &PhysicsWorld::HandleParticleBounce);
#endif
#ifdef URHO3D_NAVIGATION
        SubscribeToEvent(scene_, E_NAVIGATIONGEOMETRYCOLLECT, &PhysicsWorld::HandleNavigationGeometryCollect);
        SubscribeToEvent(scene_, E_NAVIGATIONGEOMETRYBUILD, &PhysicsWorld::HandleNavigationGeometryBuild);
#endif
        SubscribeToEvent(scene_, E_PHYSICSSYNCSETUP, &PhysicsWorld::HandlePhysicsSyncSetup);
        SubscribeToEvent(scene_, E_PHYSICSSYNCFREQUENCY, &PhysicsWorld::HandlePhysicsSyncFrequency);
        SubscribeToEvent(scene_, E_PHYSICSSYNCUPDATE, &PhysicsWorld::HandlePhysicsSyncUpdate);
    }
    else
    {
        UnsubscribeFromEvent(E_SCENESUBSYSTEMUPDATE);
        UnsubscribeFromEvent(E_WORLDORIGINUPDATE);
#ifdef URHO3D_PARTICLE_GRAPH
        UnsubscribeFromEvent(E_PARTICLEBOUNCE);
#endif
#ifdef URHO3D_NAVIGATION
        UnsubscribeFromEvent(E_NAVIGATIONGEOMETRYCOLLECT);
        UnsubscribeFromEvent(E_NAVIGATIONGEOMETRYBUILD);
#endif
        UnsubscribeFromEvent(E_PHYSICSSYNCSETUP);
        UnsubscribeFromEvent(E_PHYSICSSYNCFREQUENCY);
        UnsubscribeFromEvent(E_PHYSICSSYNCUPDATE);
    }
}

#ifdef URHO3D_PARTICLE_GRAPH
void PhysicsWorld::HandleParticleBounce(StringHash eventType, VariantMap& eventData)
{
    using namespace ParticleBounce;
    if (eventData[P_HANDLED].GetBool())
        return;

    auto* node = static_cast<Node*>(eventData[P_NODE].GetPtr());
    auto* batch = static_cast<ParticleBounceBatch*>(eventData[P_BATCH].GetVoidPtr());
    const float timeStep = eventData[P_TIMESTEP].GetFloat();
    const float bounceFactor = eventData[P_BOUNCEFACTOR].GetFloat();
    const float dampen = eventData[P_DAMPEN].GetFloat();
    const Vector3 gravityStep = GetGravity() * timeStep;

    for (unsigned i = 0; i < batch->numParticles_; ++i)
    {
        Vector3& pos = batch->positions_[i];
        Vector3& velocity = batch->velocities_[i];

        velocity += gravityStep;
        PhysicsRaycastResult res;
        const Vector3 offset = velocity * timeStep;

        const float distance = offset.Length();
        if (distance > 1e-6f)
        {
            Vector3 wp = node->LocalToWorld(pos);
            const float radius = 0.1f;
            SphereCast(res, Ray(wp, offset * (1.0f / distance)), radius, distance);
            if (res.body_)
            {
                wp = wp.Lerp(res.position_, 0.99f);
                pos = node->WorldToLocal(wp);
                const float bounceScale = (1.0f + bounceFactor) * velocity.DotProduct(res.normal_);
                velocity -= res.normal_ * bounceScale;
                if (dampen > 0.0f)
                    velocity *= (1.0f - dampen);
            }
            else
                pos += offset;
        }
    }

    eventData[P_HANDLED] = true;
}
#endif

#ifdef URHO3D_NAVIGATION

void PhysicsWorld::HandleNavigationGeometryCollect(StringHash eventType, VariantMap& eventData)
{
    using namespace NavigationGeometryCollect;
    auto* node = static_cast<Node*>(eventData[P_NODE].GetPtr());
    auto& geometryList = *static_cast<NavigationGeometryInfoVector*>(eventData[P_GEOMETRYLIST].GetVoidPtr());
    const Matrix3x4 inverseRootTransform = eventData[P_INVERSEROOTTRANSFORM].GetMatrix3x4();
    const auto areaId = static_cast<unsigned char>(eventData[P_AREAID].GetUInt());

    ea::vector<CollisionShape*> collisionShapes;
    node->GetComponents<CollisionShape>(collisionShapes);

    for (CollisionShape* shape : collisionShapes)
    {
        if (!shape->IsEnabledEffective())
            continue;

        const ShapeType type = shape->GetShapeType();
        if ((type == SHAPE_BOX || type == SHAPE_TRIANGLEMESH || type == SHAPE_CONVEXHULL) && shape->GetCollisionShape())
        {
            const Matrix3x4 shapeTransform(shape->GetPosition(), shape->GetRotation(), shape->GetSize());

            NavigationGeometryInfo info;
            info.component_ = shape;
            info.transform_ = inverseRootTransform * node->GetWorldTransform() * shapeTransform;
            info.boundingBox_ = shape->GetWorldBoundingBox().Transformed(inverseRootTransform);
            info.areaId_ = areaId;

            geometryList.push_back(info);
            eventData[P_HANDLED] = true;
        }
    }
}

void PhysicsWorld::HandleNavigationGeometryBuild(StringHash eventType, VariantMap& eventData)
{
    using namespace NavigationGeometryBuild;
    auto* shape = dynamic_cast<CollisionShape*>(static_cast<Component*>(eventData[P_COMPONENT].GetPtr()));
    if (!shape)
        return;

    auto& build = *static_cast<NavBuildData*>(eventData[P_BUILDDATA].GetVoidPtr());
    const Matrix3x4 transform = eventData[P_TRANSFORM].GetMatrix3x4();
    const auto areaId = static_cast<unsigned char>(eventData[P_AREAID].GetUInt());
    const unsigned destVertexStart = build.vertices_.size();

    switch (shape->GetShapeType())
    {
    case SHAPE_TRIANGLEMESH:
        eventData[P_MODEL] = shape->GetModel();
        eventData[P_LODLEVEL] = shape->GetLodLevel();
        break;

    case SHAPE_CONVEXHULL:
        if (auto* data = static_cast<ConvexData*>(shape->GetGeometryData()))
        {
            for (unsigned j = 0; j < data->vertexCount_; ++j)
                build.vertices_.push_back(transform * data->vertexData_[j]);

            for (unsigned j = 0; j < data->indexCount_; ++j)
                build.indices_.push_back(data->indexData_[j] + destVertexStart);

            build.areaIds_.insert(build.areaIds_.end(), data->indexCount_ / 3, areaId);
        }
        break;

    case SHAPE_BOX:
    {
        for (const Vector3& corner : {Vector3(-0.5f, 0.5f, -0.5f), Vector3(0.5f, 0.5f, -0.5f),
                 Vector3(0.5f, -0.5f, -0.5f), Vector3(-0.5f, -0.5f, -0.5f), Vector3(-0.5f, 0.5f, 0.5f),
                 Vector3(0.5f, 0.5f, 0.5f), Vector3(0.5f, -0.5f, 0.5f), Vector3(-0.5f, -0.5f, 0.5f)})
            build.vertices_.push_back(transform * corner);

        const unsigned indices[] = {
            0, 1, 2, 0, 2, 3, 1, 5, 6, 1, 6, 2, 4, 5, 1, 4, 1, 0, 5, 4, 7, 5, 7, 6,
            4, 0, 3, 4, 3, 7, 1, 0, 4, 1, 4, 5
        };

        for (unsigned index : indices)
            build.indices_.push_back(index + destVertexStart);

        build.areaIds_.insert(build.areaIds_.end(), ea::size(indices) / 3, areaId);
        break;
    }

    default:
        break;
    }
}

#endif

void PhysicsWorld::HandlePhysicsSyncSetup(StringHash eventType, VariantMap& eventData)
{
    using namespace PhysicsSyncSetup;
    if (eventData[P_ENABLE].GetBool())
    {
        if (!wasInterpolated_)
            wasInterpolated_ = GetInterpolation();
        SetManualUpdate(true);
        if (eventData[P_SERVER].GetBool())
            SetInterpolation(false);
    }
    // A world that replaces a destroyed synchronized world stays untouched.
    else if (wasInterpolated_)
    {
        SetManualUpdate(false);
        SetInterpolation(*wasInterpolated_);
        wasInterpolated_ = ea::nullopt;
    }
}

void PhysicsWorld::HandlePhysicsSyncFrequency(StringHash eventType, VariantMap& eventData)
{
    using namespace PhysicsSyncFrequency;
    if (wasInterpolated_)
        eventData[P_FPS] = static_cast<unsigned>(GetFps());
}

void PhysicsWorld::HandlePhysicsSyncUpdate(StringHash eventType, VariantMap& eventData)
{
    using namespace PhysicsSyncUpdate;
    if (!wasInterpolated_)
        return;

    const float overtime = GetInterpolation() ? eventData[P_ACCUMULATEDTIME].GetFloat() : 0.0f;
    const auto& sync = *static_cast<const ea::optional<NetworkFrameSync>*>(eventData[P_SYNC].GetVoidPtr());
    CustomUpdate(eventData[P_NUMSTEPS].GetUInt(), eventData[P_TIMESTEP].GetFloat(), overtime, sync);
}

void PhysicsWorld::HandleSceneSubsystemUpdate(StringHash eventType, VariantMap& eventData)
{
    if (!updateEnabled_ || manualUpdate_)
        return;

    using namespace SceneSubsystemUpdate;
    Update(eventData[P_TIMESTEP].GetFloat());
}

void PhysicsWorld::HandleWorldOriginUpdate(StringHash eventType, VariantMap& eventData)
{
    for (RigidBody* rigidBody : rigidBodies_)
        rigidBody->PrepareToWorldOriginUpdate();
}

void PhysicsWorld::PreUpdate(float timeStep)
{
    using namespace PhysicsPreUpdate;

    VariantMap& eventData = GetEventDataMap();
    eventData[P_WORLD] = this;
    eventData[P_TIMESTEP] = timeStep;
    SendEvent(E_PHYSICSPREUPDATE, eventData);
}

void PhysicsWorld::PostUpdate(float timeStep, float overtime)
{
    using namespace PhysicsPostUpdate;

    VariantMap& eventData = GetEventDataMap();
    eventData[P_WORLD] = this;
    eventData[P_TIMESTEP] = timeStep;
    eventData[P_OVERTIME] = overtime;
    SendEvent(E_PHYSICSPOSTUPDATE, eventData);
}

void PhysicsWorld::PreStep(float timeStep)
{
    // Send pre-step event
    using namespace PhysicsPreStep;

    VariantMap& eventData = GetEventDataMap();
    eventData[P_WORLD] = this;
    eventData[P_TIMESTEP] = timeStep;
    if (synchronizedStep_ && synchronizedStep_->offset_ <= 0)
    {
        eventData[P_NETWORKFRAME] = static_cast<long long>(synchronizedStep_->networkFrame_);
        synchronizedStep_ = ea::nullopt;
    }
    SendEvent(E_PHYSICSPRESTEP, eventData);

    VariantMap& characterData = GetEventDataMap();
    characterData[PhysicsCharacterStep::P_WORLD] = this;
    characterData[PhysicsCharacterStep::P_TIMESTEP] = timeStep;
    SendEvent(E_PHYSICSCHARACTERSTEP, characterData);

    if (synchronizedStep_)
        --synchronizedStep_->offset_;

    // Start profiling block for the actual simulation step
    // URHO3D_PROFILE("PhysicsStepSimulation");
}

void PhysicsWorld::PostStep(float timeStep)
{
    // URHO3D_PROFILE_END();

    SendCollisionEvents();

    // Send post-step event
    using namespace PhysicsPostStep;

    VariantMap& eventData = GetEventDataMap();
    eventData[P_WORLD] = this;
    eventData[P_TIMESTEP] = timeStep;
    SendEvent(E_PHYSICSPOSTSTEP, eventData);
}

namespace
{

/// Call the function with a null pointer of each physics component type.
template <class Function> void ForEachPhysicsType(const Function& function)
{
    const auto call = [&](auto*... types) { (function(types), ...); };
    call(static_cast<CollisionShape*>(nullptr), static_cast<RigidBody*>(nullptr), static_cast<Constraint*>(nullptr),
        static_cast<PhysicsWorld*>(nullptr), static_cast<RaycastVehicle*>(nullptr),
        static_cast<RaycastVehicleWheel*>(nullptr), static_cast<KinematicCharacterController*>(nullptr),
        static_cast<TriggerAnimator*>(nullptr));
#ifdef URHO3D_NETWORK
    call(static_cast<PredictedKinematicController*>(nullptr));
#endif
}

} // namespace

void RegisterPhysicsLibrary(Context* context)
{
    InitializeJolt();

    ForEachPhysicsType([&](auto* type) { std::remove_pointer_t<decltype(type)>::RegisterObject(context); });
}

}
