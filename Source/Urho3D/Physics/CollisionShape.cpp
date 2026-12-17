// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Core/Context.h"
#include "Urho3D/Core/Profiler.h"
#include "Urho3D/Graphics/CustomGeometry.h"
#include "Urho3D/Graphics/DebugRenderer.h"
#include "Urho3D/Graphics/DrawableEvents.h"
#include "Urho3D/Graphics/Geometry.h"
#include "Urho3D/Graphics/IndexBuffer.h"
#include "Urho3D/Graphics/Model.h"
#include "Urho3D/Graphics/Terrain.h"
#include "Urho3D/Graphics/VertexBuffer.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/PhysicsUtils.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Physics/RigidBody.h"
#include "Urho3D/Resource/ResourceCache.h"
#include "Urho3D/Resource/ResourceEvents.h"
#include "Urho3D/Scene/Scene.h"

#include <Jolt/Geometry/ConvexHullBuilder.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>

namespace Urho3D
{

static const float DEFAULT_COLLISION_MARGIN = 0.04f;

static const char* typeNames[] =
{
    "Box",
    "Sphere",
    "StaticPlane",
    "Cylinder",
    "Capsule",
    "Cone",
    "TriangleMesh",
    "ConvexHull",
    "Terrain",
    "GImpactMesh",
    nullptr
};

namespace
{

/// Create a Jolt shape from settings and scale it. Return null and log an error on failure.
JPH::Ref<JPH::Shape> CreateJoltShape(const JPH::ShapeSettings& settings, const Vector3& scale)
{
    JPH::ShapeSettings::ShapeResult result = settings.Create();
    if (result.IsValid())
        result = result.Get()->ScaleShape(ToJoltVec3(scale));
    if (result.HasError())
    {
        URHO3D_LOGERROR("Can not create collision shape: {}", result.GetError().c_str());
        return nullptr;
    }
    return result.Get();
}

/// Return the largest convex radius that the shape dimensions allow.
float GetConvexRadius(float margin, float minDimension)
{
    return Clamp(margin, 0.0f, Max(minDimension, 0.0f));
}

bool IsRangeValid(unsigned start, unsigned count, unsigned size)
{
    return start <= size && count <= size - start;
}

// shortcut: Jolt does not collide a mesh with a mesh, a terrain or a plane, so a dynamic mesh body
// passes through them. Use a convex hull or a compound of primitives for a dynamic body that must not.
JPH::Shape* CreateMeshShape(const JPH::TriangleList& triangles)
{
    // The settings remove degenerate and duplicate triangles
    const JPH::MeshShapeSettings settings(triangles);
    const JPH::Ref<JPH::Shape> shape = CreateJoltShape(settings, Vector3::ONE);
    if (shape)
        shape->AddRef();
    return shape.GetPtr();
}

JPH::Shape* CreateMeshShape(Model* model, unsigned lodLevel)
{
    JPH::TriangleList triangles;
    for (unsigned i = 0; i < model->GetNumGeometries(); ++i)
    {
        Geometry* geometry = model->GetGeometry(i, lodLevel);
        if (!geometry)
        {
            URHO3D_LOGWARNING("Skipping null geometry for triangle mesh collision");
            continue;
        }

        const unsigned char* vertexData;
        const unsigned char* indexData;
        unsigned vertexSize;
        unsigned indexSize;
        const ea::vector<VertexElement>* elements;

        geometry->GetRawData(vertexData, vertexSize, indexData, indexSize, elements);
        if (!vertexData || !indexData || !elements
            || VertexBuffer::GetElementOffset(*elements, TYPE_VECTOR3, SEM_POSITION) != 0)
        {
            URHO3D_LOGWARNING("Skipping geometry with no or unsuitable CPU-side geometry data for triangle mesh collision");
            continue;
        }

        const unsigned indexStart = geometry->GetIndexStart();
        const unsigned indexCount = geometry->GetIndexCount();
        const IndexBuffer* indexBuffer = geometry->GetIndexBuffer();
        if (indexBuffer && !IsRangeValid(indexStart, indexCount, indexBuffer->GetIndexCount()))
        {
            URHO3D_LOGWARNING("Skipping geometry with a draw range beyond the index buffer for triangle mesh collision");
            continue;
        }

        // Raw vertex data has no size, so only the draw range limits it when there is no vertex buffer
        const VertexBuffer* vertexBuffer = geometry->GetVertexBuffer(0);
        const unsigned numVertices =
            vertexBuffer ? vertexBuffer->GetVertexCount() : geometry->GetVertexStart() + geometry->GetVertexCount();
        const auto getIndex = [&](unsigned i) -> unsigned
        {
            return indexSize == sizeof(unsigned short) ? reinterpret_cast<const unsigned short*>(indexData)[i]
                                                       : reinterpret_cast<const unsigned*>(indexData)[i];
        };
        const auto getVertex = [&](unsigned index)
        { return ToJoltVec3(*reinterpret_cast<const Vector3*>(&vertexData[index * vertexSize])); };

        unsigned numSkipped = 0;
        for (unsigned j = 0; j < indexCount / 3; ++j)
        {
            const unsigned a = getIndex(indexStart + j * 3);
            const unsigned b = getIndex(indexStart + j * 3 + 1);
            const unsigned c = getIndex(indexStart + j * 3 + 2);
            if (a < numVertices && b < numVertices && c < numVertices)
                triangles.emplace_back(getVertex(a), getVertex(b), getVertex(c));
            else
                ++numSkipped;
        }
        if (numSkipped)
            URHO3D_LOGWARNING("Skipping {} triangles with a bad vertex index for triangle mesh collision", numSkipped);
    }

    return CreateMeshShape(triangles);
}

JPH::Shape* CreateMeshShape(CustomGeometry* custom)
{
    // CustomGeometry vertex data is unindexed
    ea::vector<Vector3> vertices;
    for (const auto& geometry : custom->GetVertices())
    {
        for (const CustomGeometryVertex& vertex : geometry)
            vertices.push_back(vertex.position_);
    }

    JPH::TriangleList triangles;
    for (unsigned i = 0; i + 2 < vertices.size(); i += 3)
        triangles.emplace_back(ToJoltVec3(vertices[i]), ToJoltVec3(vertices[i + 1]), ToJoltVec3(vertices[i + 2]));

    return CreateMeshShape(triangles);
}

} // namespace

TriangleMeshData::TriangleMeshData(Model* model, unsigned lodLevel)
    : shape_(CreateMeshShape(model, lodLevel))
{
}

TriangleMeshData::TriangleMeshData(CustomGeometry* custom)
    : shape_(CreateMeshShape(custom))
{
}

TriangleMeshData::~TriangleMeshData()
{
    if (shape_)
        shape_->Release();
}

ConvexData::ConvexData(Model* model, unsigned lodLevel)
{
    ea::vector<Vector3> vertices;
    unsigned numGeometries = model->GetNumGeometries();

    for (unsigned i = 0; i < numGeometries; ++i)
    {
        Geometry* geometry = model->GetGeometry(i, lodLevel);
        if (!geometry)
        {
            URHO3D_LOGWARNING("Skipping null geometry for convex hull collision");
            continue;
        };

        const unsigned char* vertexData;
        const unsigned char* indexData;
        unsigned vertexSize;
        unsigned indexSize;
        const ea::vector<VertexElement>* elements;

        geometry->GetRawData(vertexData, vertexSize, indexData, indexSize, elements);
        if (!vertexData || VertexBuffer::GetElementOffset(*elements, TYPE_VECTOR3, SEM_POSITION) != 0)
        {
            URHO3D_LOGWARNING("Skipping geometry with no or unsuitable CPU-side geometry data for convex hull collision");
            continue;
        }

        unsigned vertexStart = geometry->GetVertexStart();
        unsigned vertexCount = geometry->GetVertexCount();

        const VertexBuffer* vertexBuffer = geometry->GetVertexBuffer(0);
        if (vertexBuffer && !IsRangeValid(vertexStart, vertexCount, vertexBuffer->GetVertexCount()))
        {
            URHO3D_LOGWARNING("Skipping geometry with a draw range beyond the vertex buffer for convex hull collision");
            continue;
        }

        // Copy vertex data
        for (unsigned j = 0; j < vertexCount; ++j)
        {
            const Vector3& v = *((const Vector3*)(&vertexData[(vertexStart + j) * vertexSize]));
            vertices.push_back(v);
        }
    }

    BuildHull(vertices);
}

ConvexData::ConvexData(CustomGeometry* custom)
{
    const ea::vector<ea::vector<CustomGeometryVertex> >& srcVertices = custom->GetVertices();
    ea::vector<Vector3> vertices;

    for (unsigned i = 0; i < srcVertices.size(); ++i)
    {
        for (unsigned j = 0; j < srcVertices[i].size(); ++j)
            vertices.push_back(srcVertices[i][j].position_);
    }

    BuildHull(vertices);
}

ConvexData::~ConvexData()
{
    if (hull_)
        hull_->Release();
}

void ConvexData::BuildHull(const ea::vector<Vector3>& vertices)
{
    vertexCount_ = 0;
    indexCount_ = 0;

    JPH::ConvexHullBuilder::Positions points;
    BoundingBox bounds;
    for (const Vector3& vertex : vertices)
    {
        points.push_back(ToJoltVec3(vertex));
        bounds.Merge(vertex);
    }

    // Jolt can not use a flat hull, so reject a hull with almost no volume for its size
    const char* error = "no vertices";
    JPH::ConvexHullBuilder builder(points);
    bool valid = false;
    if (!points.empty())
    {
        const auto result = builder.Initialize(JPH::ConvexHullShape::cMaxPointsInHull, 1.0e-3f, error);
        if (result == JPH::ConvexHullBuilder::EResult::Success
            || result == JPH::ConvexHullBuilder::EResult::MaxVerticesReached)
        {
            JPH::Vec3 centerOfMass;
            float volume{};
            builder.GetCenterOfMassAndVolume(centerOfMass, volume);
            const Vector3 size = bounds.Size();
            const float maxSize = Max(size.x_, Max(size.y_, size.z_));
            valid = volume > 1.0e-6f * maxSize * maxSize * maxSize;
            error = "the hull is flat";
        }
    }
    if (!valid)
    {
        URHO3D_LOGERROR("Can not create a convex hull: {}", error);
        return;
    }

    // Triangle fan of each hull face, with indices of the input vertices
    ea::vector<unsigned> indices;
    for (const auto* face : builder.GetFaces())
    {
        const auto* first = face->mFirstEdge;
        for (const auto* edge = first->mNextEdge; edge->mNextEdge != first; edge = edge->mNextEdge)
        {
            indices.push_back(first->mStartIdx);
            indices.push_back(edge->mStartIdx);
            indices.push_back(edge->mNextEdge->mStartIdx);
        }
    }

    vertexCount_ = vertices.size();
    vertexData_ = new Vector3[vertexCount_];
    ea::copy(vertices.begin(), vertices.end(), vertexData_.get());
    indexCount_ = indices.size();
    indexData_ = new unsigned[indexCount_];
    ea::copy(indices.begin(), indices.end(), indexData_.get());
}

HeightfieldData::HeightfieldData(Terrain* terrain, unsigned lodLevel) :
    heightData_(terrain->GetHeightData()),
    spacing_(terrain->GetSpacing()),
    size_(terrain->GetNumVertices()),
    minHeight_(0.0f),
    maxHeight_(0.0f)
{
    if (heightData_)
    {
        if (lodLevel > 0)
        {
            IntVector2 lodSize = size_;
            Vector3 lodSpacing = spacing_;
            unsigned skip = 1;

            for (unsigned i = 0; i < lodLevel; ++i)
            {
                skip *= 2;
                lodSpacing.x_ *= 2.0f;
                lodSpacing.z_ *= 2.0f;
                int rX = lodSize.x_ & 1u;
                int rY = lodSize.y_ & 1u;
                lodSize.x_ >>= 1;
                lodSize.y_ >>= 1;
                lodSize.x_ += rX;
                lodSize.y_ += rY;
                if (lodSize.x_ <= 2 || lodSize.y_ <= 2)
                    break;
            }

            ea::shared_array<float> lodHeightData(new float[lodSize.x_ * lodSize.y_]);
            for (int y = 0, dY = 0; y < size_.y_ && dY < lodSize.y_; y += skip, ++dY)
            {
                for (int x = 0, dX = 0; x < size_.x_ && dX < lodSize.x_; x += skip, ++dX)
                    lodHeightData[dY * lodSize.x_ + dX] = heightData_[y * size_.x_ + x];
            }

            size_ = lodSize;
            spacing_ = lodSpacing;
            heightData_ = lodHeightData;
        }

        auto points = (unsigned)(size_.x_ * size_.y_);
        float* data = heightData_.get();

        minHeight_ = maxHeight_ = data[0];
        for (unsigned i = 1; i < points; ++i)
        {
            minHeight_ = Min(minHeight_, data[i]);
            maxHeight_ = Max(maxHeight_, data[i]);
        }
    }
}

SharedPtr<CollisionGeometryData> CollisionGeometryDataCache::CreateCollisionGeometryData(
    ShapeType shapeType, Model* model, unsigned lodLevel)
{
    switch (shapeType)
    {
    case SHAPE_TRIANGLEMESH: return MakeShared<TriangleMeshData>(model, lodLevel);
    case SHAPE_CONVEXHULL: return MakeShared<ConvexData>(model, lodLevel);
    case SHAPE_GIMPACTMESH: return MakeShared<GImpactMeshData>(model, lodLevel);
    default: return nullptr;
    }
}

CollisionGeometryData* CreateCollisionGeometryData(ShapeType shapeType, CustomGeometry* custom)
{
    switch (shapeType)
    {
    case SHAPE_TRIANGLEMESH:
        return new TriangleMeshData(custom);
    case SHAPE_CONVEXHULL:
        return new ConvexData(custom);
    case SHAPE_GIMPACTMESH:
        return new GImpactMeshData(custom);
    default:
        return nullptr;
    }
}

/// Return a new shape with one reference for the caller, or null.
JPH::Ref<JPH::Shape> CreateCollisionGeometryDataShape(ShapeType shapeType, CollisionGeometryData* geometry,
    const Vector3& scale, float margin)
{
    const auto scaleShape = [&](const JPH::Shape* shape) -> JPH::Ref<JPH::Shape>
    {
        // The data constructor already logged the reason for a null shape
        if (!shape)
            return nullptr;
        const JPH::Shape::ShapeResult result = shape->ScaleShape(ToJoltVec3(scale));
        if (result.HasError())
        {
            URHO3D_LOGERROR("Can not create collision shape: {}", result.GetError().c_str());
            return nullptr;
        }
        return result.Get();
    };

    switch (shapeType)
    {
    case SHAPE_TRIANGLEMESH:
    case SHAPE_GIMPACTMESH:
        return scaleShape(static_cast<TriangleMeshData*>(geometry)->shape_);
    case SHAPE_CONVEXHULL:
        {
            auto* convex = static_cast<ConvexData*>(geometry);
            if (!convex->vertexCount_)
                return nullptr;

            // The hull build has no lock: call this from the main thread only.
            // shortcut: one cached margin per geometry, a different margin rebuilds the hull
            if (!convex->hull_ || convex->hullMargin_ != margin)
            {
                JPH::Array<JPH::Vec3> points;
                for (unsigned i = 0; i < convex->vertexCount_; ++i)
                    points.push_back(ToJoltVec3(convex->vertexData_[i]));
                // Jolt makes the convex radius smaller if the hull is too thin for it
                const auto hull = JPH::ConvexHullShapeSettings(points, margin).Create();
                if (hull.HasError())
                {
                    URHO3D_LOGERROR("Can not create collision shape: {}", hull.GetError().c_str());
                    return nullptr;
                }
                hull.Get()->AddRef();
                if (convex->hull_)
                    convex->hull_->Release();
                convex->hull_ = hull.Get();
                convex->hullMargin_ = margin;
            }
            return scaleShape(convex->hull_);
        }
    default:
        return nullptr;
    }
}

/// Create the height field of a terrain. The heights are absolute, as in the Terrain component.
JPH::Ref<JPH::Shape> CreateHeightFieldShape(const HeightfieldData& data, const Vector3& scale)
{
    const IntVector2 size = data.size_;
    if (!data.heightData_ || size.x_ < 2 || size.y_ < 2)
    {
        URHO3D_LOGERROR("Terrain is too small for a collision shape");
        return nullptr;
    }

    // Jolt needs a square of at least 4 samples, so pad with holes
    const int sampleCount = Max(Max(size.x_, size.y_), 4);
    JPH::HeightFieldShapeSettings settings;
    settings.mSampleCount = sampleCount;
    settings.mOffset = JPH::Vec3(
        -0.5f * (size.x_ - 1) * data.spacing_.x_, 0.0f, -0.5f * (size.y_ - 1) * data.spacing_.z_);
    settings.mScale = JPH::Vec3(data.spacing_.x_, 1.0f, data.spacing_.z_);
    settings.mHeightSamples.resize(sampleCount * sampleCount, JPH::HeightFieldShapeConstants::cNoCollisionValue);

    // Mirror the samples here and mirror the shape back, so that the quad diagonals match the rendered terrain
    for (int z = 0; z < size.y_; ++z)
    {
        for (int x = 0; x < size.x_; ++x)
            settings.mHeightSamples[z * sampleCount + size.x_ - 1 - x] = data.heightData_[z * size.x_ + x];
    }

    return CreateJoltShape(settings, scale * Vector3(-1.0f, 1.0f, 1.0f));
}

CollisionShape::CollisionShape(Context* context) :
    Component(context),
    shapeType_(SHAPE_BOX),
    position_(Vector3::ZERO),
    rotation_(Quaternion::IDENTITY),
    size_(Vector3::ONE),
    cachedWorldScale_(Vector3::ONE),
    lodLevel_(0),
    customGeometryID_(0),
    margin_(DEFAULT_COLLISION_MARGIN),
    recreateShape_(true),
    retryCreation_(false)
{
}

CollisionShape::~CollisionShape()
{
    ReleaseShape();

    if (physicsWorld_)
        physicsWorld_->RemoveCollisionShape(this);
}

void CollisionShape::RegisterObject(Context* context)
{
    context->AddFactoryReflection<CollisionShape>(Category_Physics);

    URHO3D_ACCESSOR_ATTRIBUTE("Is Enabled", IsEnabled, SetEnabled, bool, true, AM_DEFAULT);
    URHO3D_ENUM_ATTRIBUTE_EX("Shape Type", shapeType_, MarkShapeDirty, typeNames, SHAPE_BOX, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Size", Vector3, size_, MarkShapeDirty, Vector3::ONE, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Offset Position", GetPosition, SetPosition, Vector3, Vector3::ZERO, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Offset Rotation", GetRotation, SetRotation, Quaternion, Quaternion::IDENTITY, AM_DEFAULT);
    URHO3D_MIXED_ACCESSOR_ATTRIBUTE("Model", GetModelAttr, SetModelAttr, ResourceRef, ResourceRef(Model::GetTypeStatic()), AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("LOD Level", int, lodLevel_, MarkShapeDirty, 0, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("Collision Margin", float, margin_, MarkShapeDirty, DEFAULT_COLLISION_MARGIN, AM_DEFAULT);
    URHO3D_ATTRIBUTE_EX("CustomGeometry ComponentID", unsigned, customGeometryID_, MarkShapeDirty, 0, AM_DEFAULT | AM_COMPONENTID);
}

void CollisionShape::ApplyAttributes()
{
    if (recreateShape_)
    {
        UpdateShape();
        NotifyRigidBody();
    }
}

void CollisionShape::OnSetEnabled()
{
    NotifyRigidBody();
}

void CollisionShape::DrawDebugGeometry(DebugRenderer* debug, bool depthTest)
{
    if (debug && physicsWorld_ && shape_ && node_ && IsEnabledEffective())
    {
        const auto* body = GetComponent<RigidBody>();
        const auto& color = body && body->IsActive() ? Color::WHITE : Color::GREEN;
        DrawDebugGeometry(debug, color, depthTest);
    }
}

void CollisionShape::DrawDebugGeometry(DebugRenderer* debug, const Color& color, bool depthTest)
{
    // Use the rigid body's world transform if possible, as it may be different from the rendering transform
    const auto* body = GetComponent<RigidBody>();
    const Matrix3x4 worldTransform =
        body ? Matrix3x4(body->GetPosition(), body->GetRotation(), node_->GetWorldScale()) : node_->GetWorldTransform();

    // Special case code for convex hull: draw the triangles correctly, not just edges
    if (shapeType_ == SHAPE_CONVEXHULL)
    {
        const auto* convexData = static_cast<ConvexData*>(GetGeometryData());
        const Matrix3x4 shapeTransform{
            worldTransform * position_, worldTransform.Rotation() * rotation_, worldTransform.Scale() * size_ * 2.0f};

        if (convexData)
        {
            for (unsigned i = 0; i < convexData->indexCount_; i += 3)
            {
                Vector3 a = shapeTransform * convexData->vertexData_[convexData->indexData_[i + 0]];
                Vector3 b = shapeTransform * convexData->vertexData_[convexData->indexData_[i + 1]];
                Vector3 c = shapeTransform * convexData->vertexData_[convexData->indexData_[i + 2]];
                debug->AddLine(a, b, color, depthTest);
                debug->AddLine(b, c, color, depthTest);
                debug->AddLine(a, c, color, depthTest);
            }
        }
    }
    else
    {
        const Vector3 worldPosition(worldTransform * position_);
        const Quaternion worldRotation(worldTransform.Rotation() * rotation_);
        DrawDebugShape(debug, shape_, worldPosition, worldRotation, color, depthTest);
    }
}

void CollisionShape::SetBox(const Vector3& size, const Vector3& position, const Quaternion& rotation)
{
    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = SHAPE_BOX;
    size_ = size;
    position_ = position;
    rotation_ = rotation;
    model_.Reset();
    customGeometryID_ = 0;

    UpdateShape();
    NotifyRigidBody();
}

void CollisionShape::SetSphere(float diameter, const Vector3& position, const Quaternion& rotation)
{
    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = SHAPE_SPHERE;
    size_ = Vector3(diameter, diameter, diameter);
    position_ = position;
    rotation_ = rotation;
    model_.Reset();
    customGeometryID_ = 0;

    UpdateShape();
    NotifyRigidBody();
}

void CollisionShape::SetStaticPlane(const Vector3& position, const Quaternion& rotation)
{
    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = SHAPE_STATICPLANE;
    position_ = position;
    rotation_ = rotation;
    model_.Reset();
    customGeometryID_ = 0;

    UpdateShape();
    NotifyRigidBody();
}

void CollisionShape::SetCylinder(float diameter, float height, const Vector3& position, const Quaternion& rotation)
{
    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = SHAPE_CYLINDER;
    size_ = Vector3(diameter, height, diameter);
    position_ = position;
    rotation_ = rotation;
    model_.Reset();
    customGeometryID_ = 0;

    UpdateShape();
    NotifyRigidBody();
}

void CollisionShape::SetCapsule(float diameter, float height, const Vector3& position, const Quaternion& rotation)
{
    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = SHAPE_CAPSULE;
    size_ = Vector3(diameter, height, diameter);
    position_ = position;
    rotation_ = rotation;
    model_.Reset();
    customGeometryID_ = 0;

    UpdateShape();
    NotifyRigidBody();
}

void CollisionShape::SetCone(float diameter, float height, const Vector3& position, const Quaternion& rotation)
{
    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = SHAPE_CONE;
    size_ = Vector3(diameter, height, diameter);
    position_ = position;
    rotation_ = rotation;
    model_.Reset();
    customGeometryID_ = 0;

    UpdateShape();
    NotifyRigidBody();
}

void CollisionShape::SetTriangleMesh(Model* model, unsigned lodLevel, const Vector3& scale, const Vector3& position,
    const Quaternion& rotation)
{
    SetModelShape(SHAPE_TRIANGLEMESH, model, lodLevel, scale, position, rotation);
}

void CollisionShape::SetCustomTriangleMesh(CustomGeometry* custom, const Vector3& scale, const Vector3& position,
    const Quaternion& rotation)
{
    SetCustomShape(SHAPE_TRIANGLEMESH, custom, scale, position, rotation);
}

void CollisionShape::SetConvexHull(Model* model, unsigned lodLevel, const Vector3& scale, const Vector3& position,
    const Quaternion& rotation)
{
    SetModelShape(SHAPE_CONVEXHULL, model, lodLevel, scale, position, rotation);
}

void CollisionShape::SetCustomConvexHull(CustomGeometry* custom, const Vector3& scale, const Vector3& position,
    const Quaternion& rotation)
{
    SetCustomShape(SHAPE_CONVEXHULL, custom, scale, position, rotation);
}

void CollisionShape::SetGImpactMesh(Model* model, unsigned lodLevel, const Vector3& scale, const Vector3& position,
    const Quaternion& rotation)
{
    SetModelShape(SHAPE_GIMPACTMESH, model, lodLevel, scale, position, rotation);
}

void CollisionShape::SetCustomGImpactMesh(CustomGeometry* custom, const Vector3& scale, const Vector3& position,
    const Quaternion& rotation)
{
    SetCustomShape(SHAPE_GIMPACTMESH, custom, scale, position, rotation);
}

void CollisionShape::SetTerrain(unsigned lodLevel)
{
    auto* terrain = GetComponent<Terrain>();
    if (!terrain)
    {
        URHO3D_LOGERROR("No terrain component, can not set terrain shape");
        return;
    }

    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = SHAPE_TERRAIN;
    lodLevel_ = lodLevel;

    UpdateShape();
    NotifyRigidBody();
}

void CollisionShape::SetShapeType(ShapeType type)
{
    if (type != shapeType_)
    {
        shapeType_ = type;
        UpdateShape();
        NotifyRigidBody();
    }
}

void CollisionShape::SetSize(const Vector3& size)
{
    if (size != size_)
    {
        size_ = size;
        UpdateShape();
        NotifyRigidBody();
    }
}

void CollisionShape::SetPosition(const Vector3& position)
{
    if (position != position_)
    {
        position_ = position;
        NotifyRigidBody();
    }
}

void CollisionShape::SetRotation(const Quaternion& rotation)
{
    if (rotation != rotation_)
    {
        rotation_ = rotation;
        NotifyRigidBody();
    }
}

void CollisionShape::SetTransform(const Vector3& position, const Quaternion& rotation)
{
    if (position != position_ || rotation != rotation_)
    {
        position_ = position;
        rotation_ = rotation;
        NotifyRigidBody();
    }
}

void CollisionShape::SetMargin(float margin)
{
    margin = Max(margin, 0.0f);

    if (margin != margin_)
    {
        // The margin is the Jolt convex radius, which is fixed at shape creation
        margin_ = margin;
        if (shape_)
        {
            UpdateShape();
            NotifyRigidBody();
        }
    }
}

void CollisionShape::SetModel(Model* model)
{
    if (model != model_)
    {
        if (model_)
            UnsubscribeFromEvent(model_, E_RELOADFINISHED);

        model_ = model;
        if (shapeType_ >= SHAPE_TRIANGLEMESH)
        {
            UpdateShape();
            NotifyRigidBody();
        }
    }
}

void CollisionShape::SetLodLevel(unsigned lodLevel)
{
    if (lodLevel != lodLevel_)
    {
        lodLevel_ = lodLevel;
        if (shapeType_ >= SHAPE_TRIANGLEMESH)
        {
            UpdateShape();
            NotifyRigidBody();
        }
    }
}

BoundingBox CollisionShape::GetWorldBoundingBox() const
{
    if (shape_ && node_)
    {
        // Use the rigid body's world transform if possible, as it may be different from the rendering transform
        auto* body = GetComponent<RigidBody>();
        Matrix3x4 worldTransform = body ? Matrix3x4(body->GetPosition(), body->GetRotation(), node_->GetWorldScale()) :
            node_->GetWorldTransform();

        Vector3 worldPosition(worldTransform * position_);
        Quaternion worldRotation(worldTransform.Rotation() * rotation_);
        const JPH::AABox bounds = shape_->GetWorldSpaceBounds(JPH::Mat44::sRotationTranslation(ToJoltQuat(worldRotation),
            ToJoltVec3(worldPosition + worldRotation * ToVector3(shape_->GetCenterOfMass()))), JPH::Vec3::sReplicate(1.0f));

        return BoundingBox(ToVector3(bounds.mMin), ToVector3(bounds.mMax));
    }
    else
        return BoundingBox();
}

void CollisionShape::NotifyRigidBody(bool updateMass)
{
    if (!rigidBody_)
        rigidBody_ = GetComponent<RigidBody>();

    // The rigid body rebuilds its root shape from all collision shapes of the node, with their offsets
    if (node_ && rigidBody_ && updateMass)
        rigidBody_->UpdateMass();
}

void CollisionShape::SetModelAttr(const ResourceRef& value)
{
    auto* cache = GetSubsystem<ResourceCache>();
    model_ = cache->GetResource<Model>(value.name_);
    recreateShape_ = true;
}

ResourceRef CollisionShape::GetModelAttr() const
{
    return GetResourceRef(model_, Model::GetTypeStatic());
}

void CollisionShape::ReleaseShape()
{
    const bool notifyBody = shape_ && GetParentCompoundShape();

    SetJoltShape(nullptr);
    geometry_.Reset();

    if (notifyBody)
        rigidBody_->UpdateMass();
}

void CollisionShape::SetJoltShape(JPH::Shape* shape)
{
    if (shape)
        shape->AddRef();
    if (shape_)
        shape_->Release();
    shape_ = shape;
}

void CollisionShape::OnNodeSet(Node* previousNode, Node* currentNode)
{
    if (node_)
    {
        node_->AddListener(this);
        cachedWorldScale_ = node_->GetWorldScale();

        // Terrain collision shape depends on the terrain component's geometry updates. Subscribe to them
        SubscribeToEvent(node_, E_TERRAINCREATED, URHO3D_HANDLER(CollisionShape, HandleTerrainCreated));
    }
}

void CollisionShape::OnSceneSet(Scene* previousScene, Scene* scene)
{
    if (scene)
    {
        if (scene == node_)
            URHO3D_LOGWARNING(GetTypeName() + " should not be created to the root scene node");

        physicsWorld_ = scene->GetOrCreateComponent<PhysicsWorld>();
        physicsWorld_->AddCollisionShape(this);

        // Create shape now if necessary (attributes modified before adding to scene)
        if (retryCreation_)
        {
            UpdateShape();
            NotifyRigidBody();
        }
    }
    else
    {
        ReleaseShape();

        if (physicsWorld_)
            physicsWorld_->RemoveCollisionShape(this);

        // Recreate when moved to a scene again
        retryCreation_ = true;
    }
}

void CollisionShape::OnMarkedDirty(Node* node)
{
    Vector3 newWorldScale = node_->GetWorldScale();
    if (HasWorldScaleChanged(cachedWorldScale_, newWorldScale) && shape_)
    {
        // Physics operations are not safe from worker threads
        Scene* scene = GetScene();
        if (scene && scene->IsThreadedUpdate())
        {
            scene->DelayedMarkedDirty(this);
            return;
        }

        // Jolt shapes are immutable: recreate the shape with the new scale
        UpdateShape();
        NotifyRigidBody();

        cachedWorldScale_ = newWorldScale;
    }
}

const JPH::Shape* CollisionShape::GetParentCompoundShape()
{
    if (!rigidBody_)
        rigidBody_ = GetComponent<RigidBody>();

    return rigidBody_ ? rigidBody_->GetCompoundShape() : nullptr;
}

void CollisionShape::UpdateShape()
{
    URHO3D_PROFILE("UpdateCollisionShape");

    // Callers notify the rigid body afterwards, so do not use ReleaseShape here
    SetJoltShape(nullptr);
    geometry_.Reset();

    // If no physics world available now mark for retry later
    if (!physicsWorld_)
    {
        retryCreation_ = true;
        return;
    }

    if (node_)
    {
        cachedWorldScale_ = node_->GetWorldScale();

        switch (shapeType_)
        {
        case SHAPE_BOX:
            {
                const Vector3 halfSize = size_ * 0.5f;
                const float convexRadius = GetConvexRadius(margin_, Min(Min(halfSize.x_, halfSize.y_), halfSize.z_));
                SetJoltShape(CreateJoltShape(JPH::BoxShapeSettings(ToJoltVec3(halfSize), convexRadius), cachedWorldScale_));
            }
            break;

        case SHAPE_SPHERE:
            SetJoltShape(CreateJoltShape(JPH::SphereShapeSettings(size_.x_ * 0.5f), cachedWorldScale_));
            break;

        case SHAPE_STATICPLANE:
            {
                // The original plane is infinite. The half extent only sets the bounds, the collision uses the plane equation
                constexpr float halfExtent = 1e6f;
                const JPH::PlaneShapeSettings plane(JPH::Plane(JPH::Vec3::sAxisY(), 0.0f), nullptr, halfExtent);
                SetJoltShape(CreateJoltShape(plane, Vector3::ONE));
            }
            break;

        case SHAPE_CYLINDER:
            {
                const float radius = size_.x_ * 0.5f;
                const float halfHeight = size_.y_ * 0.5f;
                SetJoltShape(CreateJoltShape(
                    JPH::CylinderShapeSettings(halfHeight, radius, GetConvexRadius(margin_, Min(radius, halfHeight))), cachedWorldScale_));
            }
            break;

        case SHAPE_CAPSULE:
            {
                const float radius = size_.x_ * 0.5f;
                const float halfHeight = Max(size_.y_ - size_.x_, 0.0f) * 0.5f;
                // A capsule with no cylinder part is a sphere
                if (halfHeight > 0.0f)
                    SetJoltShape(CreateJoltShape(JPH::CapsuleShapeSettings(halfHeight, radius), cachedWorldScale_));
                else
                    SetJoltShape(CreateJoltShape(JPH::SphereShapeSettings(radius), cachedWorldScale_));
            }
            break;

        case SHAPE_CONE:
            // A tapered cylinder with top radius 0 is a cone. Its apex is at +Y, its middle at the origin
            SetJoltShape(CreateJoltShape(
                JPH::TaperedCylinderShapeSettings(size_.y_ * 0.5f, 0.0f, size_.x_ * 0.5f, 0.0f), cachedWorldScale_));
            break;

        case SHAPE_TRIANGLEMESH:
            UpdateCachedGeometryShape(physicsWorld_->GetTriMeshCache());
            break;

        case SHAPE_CONVEXHULL:
            UpdateCachedGeometryShape(physicsWorld_->GetConvexCache());
            break;

        case SHAPE_GIMPACTMESH:
            UpdateCachedGeometryShape(physicsWorld_->GetGImpactTrimeshCache());
            break;

        case SHAPE_TERRAIN:
            size_ = size_.Abs();
            {
                auto* terrain = GetComponent<Terrain>();
                if (terrain && terrain->GetHeightData())
                {
                    geometry_ = new HeightfieldData(terrain, lodLevel_);
                    SetJoltShape(CreateHeightFieldShape(
                        *static_cast<HeightfieldData*>(geometry_.Get()), cachedWorldScale_ * size_));
                }
            }
            break;

        default:
            SetJoltShape(UpdateDerivedShape(shapeType_, cachedWorldScale_));
            break;
        }
    }

    recreateShape_ = false;
    retryCreation_ = false;
}

void CollisionShape::UpdateCachedGeometryShape(CollisionGeometryDataCache& cache)
{
    Scene* scene = GetScene();
    size_ = size_.Abs();
    if (customGeometryID_ && scene)
    {
        auto* custom = dynamic_cast<CustomGeometry*>(scene->GetComponent(customGeometryID_));
        if (custom)
        {
            geometry_ = CreateCollisionGeometryData(shapeType_, custom);
            assert(geometry_);
            SetJoltShape(CreateCollisionGeometryDataShape(shapeType_, geometry_, cachedWorldScale_ * size_, margin_));
        }
        else
            URHO3D_LOGWARNING("Could not find custom geometry component ID " + ea::to_string(customGeometryID_) +
                " for collision shape creation");
    }
    else if (model_ && model_->GetNumGeometries())
    {
        geometry_ = cache.GetOrCreateGeometry(model_, lodLevel_);

        SetJoltShape(CreateCollisionGeometryDataShape(shapeType_, geometry_, cachedWorldScale_ * size_, margin_));
        // Watch for live reloads of the collision model to reload the geometry if necessary
        SubscribeToEvent(model_, E_RELOADFINISHED, URHO3D_HANDLER(CollisionShape, HandleModelReloadFinished));
    }
    else if (model_)
        URHO3D_LOGERROR("Model {} has no geometries, can not create a collision shape", model_->GetName());
}

void CollisionShape::SetModelShape(ShapeType shapeType, Model* model, unsigned lodLevel,
    const Vector3& scale, const Vector3& position, const Quaternion& rotation)
{
    if (!model)
    {
        URHO3D_LOGERROR("Null model, can not set collsion shape");
        return;
    }

    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = shapeType;
    model_ = model;
    lodLevel_ = lodLevel;
    size_ = scale;
    position_ = position;
    rotation_ = rotation;
    customGeometryID_ = 0;

    UpdateShape();
    NotifyRigidBody();
}

void CollisionShape::SetCustomShape(ShapeType shapeType, CustomGeometry* custom,
    const Vector3& scale, const Vector3& position, const Quaternion& rotation)
{
    if (!custom)
    {
        URHO3D_LOGERROR("Null custom geometry, can not set collsion shape");
        return;
    }
    if (custom->GetScene() != GetScene())
    {
        URHO3D_LOGERROR("Custom geometry is not in the same scene as the collision shape, can not set collsion shape");
        return;
    }

    if (model_)
        UnsubscribeFromEvent(model_, E_RELOADFINISHED);

    shapeType_ = shapeType;
    model_.Reset();
    lodLevel_ = 0;
    size_ = scale;
    position_ = position;
    rotation_ = rotation;
    customGeometryID_ = custom->GetID();

    UpdateShape();
    NotifyRigidBody();
}

JPH::Shape* CollisionShape::UpdateDerivedShape(int shapeType, const Vector3& newWorldScale)
{
    // To be overridden in derived classes.
    return nullptr;
}

void CollisionShape::HandleTerrainCreated(StringHash eventType, VariantMap& eventData)
{
    if (shapeType_ == SHAPE_TERRAIN)
    {
        UpdateShape();
        NotifyRigidBody();
    }
}

void CollisionShape::HandleModelReloadFinished(StringHash eventType, VariantMap& eventData)
{
    if (physicsWorld_)
        physicsWorld_->RemoveCachedGeometry(model_);
    if (shapeType_ == SHAPE_TRIANGLEMESH || shapeType_ == SHAPE_CONVEXHULL)
    {
        UpdateShape();
        NotifyRigidBody();
    }
}

}
