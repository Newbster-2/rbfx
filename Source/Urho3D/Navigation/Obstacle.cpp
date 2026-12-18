// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Precompiled.h"

#include "Urho3D/Core/Context.h"
#include "Urho3D/Graphics/DebugRenderer.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/Navigation/DynamicNavigationMesh.h"
#include "Urho3D/Navigation/Obstacle.h"
#include "Urho3D/Navigation/NavigationEvents.h"
#include "Urho3D/Scene/Scene.h"

#include "Urho3D/DebugNew.h"

namespace Urho3D
{

static const char* obstacleShapeNames[] = {
    "Cylinder",
    "Box",
    "Oriented Box",
    nullptr
};

/// Changes smaller than this (in mesh units) don't update the mesh.
static const float OBSTACLE_TOLERANCE = 0.05f;

Obstacle::Obstacle(Context* context) :
    Component(context),
    height_(5.0f),
    radius_(5.0f),
    obstacleId_(0)
{
}

Obstacle::~Obstacle()
{
    if (obstacleId_ > 0 && ownerMesh_)
        ownerMesh_->RemoveObstacle(this);
}

void Obstacle::RegisterObject(Context* context)
{
    context->AddFactoryReflection<Obstacle>(Category_Navigation);

    URHO3D_ENUM_ACCESSOR_ATTRIBUTE("Shape", GetShape, SetShape, ObstacleShape, obstacleShapeNames, OBSTACLE_CYLINDER, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Size", GetSize, SetSize, Vector3, Vector3::ONE, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Radius", GetRadius, SetRadius, float, 5.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Height", GetHeight, SetHeight, float, 5.0f, AM_DEFAULT);
}

void Obstacle::OnSetEnabled()
{
    if (ownerMesh_)
    {
        if (IsEnabledEffective())
            ownerMesh_->AddObstacle(this);
        else
            ownerMesh_->RemoveObstacle(this);
    }
}

void Obstacle::SetShape(ObstacleShape shape)
{
    shape_ = shape;
    UpdateOwnerMesh();
}

void Obstacle::SetSize(const Vector3& size)
{
    size_ = size;
    UpdateOwnerMesh();
}

void Obstacle::SetHeight(float newHeight)
{
    height_ = newHeight;
    UpdateOwnerMesh();
}

void Obstacle::SetRadius(float newRadius)
{
    radius_ = newRadius;
    UpdateOwnerMesh();
}

void Obstacle::UpdateOwnerMesh()
{
    if (IsEnabledEffective() && ownerMesh_)
        ownerMesh_->ObstacleChanged(this);
}

void Obstacle::OnNodeSet(Node* previousNode, Node* currentNode)
{
    if (node_)
        node_->AddListener(this);
}

void Obstacle::OnSceneSet(Scene* previousScene, Scene* scene)
{
    if (scene)
    {
        if (scene == node_)
        {
            URHO3D_LOGWARNING(GetTypeName() + " should not be created to the root scene node");
            return;
        }
        JoinMesh(ownerMesh_ ? ownerMesh_.Get() : node_->FindComponent<DynamicNavigationMesh>(ComponentSearchFlag::ParentRecursive));
    }
    else
    {
        if (obstacleId_ > 0 && ownerMesh_)
            ownerMesh_->RemoveObstacle(this);

        UnsubscribeFromEvent(E_NAVIGATION_TILE_ADDED);
        ownerMesh_.Reset();
    }
}

void Obstacle::OnMarkedDirty(Node* node)
{
    if (!IsEnabledEffective())
        return;
    Scene* scene = GetScene();
    /// \hack If scene already unassigned, or if it's being destroyed, do nothing
    if (!scene || scene->Refs() == 0)
        return;

    // If within threaded update, update later
    if (scene->IsThreadedUpdate())
    {
        scene->DelayedMarkedDirty(this);
        return;
    }

    // Moved under another mesh's node (cargo into a frame with a mesh of its own, or out of it): join that one.
    auto* nearest = node_->FindComponent<DynamicNavigationMesh>(ComponentSearchFlag::ParentRecursive);
    if (nearest != ownerMesh_)
    {
        JoinMesh(nearest);
        return;
    }
    // Moved with its mesh's node (a frame): the same place in the mesh, nothing to update.
    if (!ownerMesh_)
        return;
    const ObstacleFootprint now = GetFootprint();
    const float turned = Abs(Sin(now.yaw_ - footprint_.yaw_)) * Max(now.halfSize_.x_, now.halfSize_.z_);
    if ((now.position_ - footprint_.position_).Length() >= OBSTACLE_TOLERANCE
        || (now.halfSize_ - footprint_.halfSize_).Length() >= OBSTACLE_TOLERANCE || turned >= OBSTACLE_TOLERANCE)
        ownerMesh_->ObstacleChanged(this);
}

void Obstacle::JoinMesh(DynamicNavigationMesh* mesh)
{
    if (ownerMesh_ && ownerMesh_ != mesh)
    {
        ownerMesh_->RemoveObstacle(this);  // an add still queued there too
        UnsubscribeFromEvent(ownerMesh_, E_NAVIGATION_TILE_ADDED);
    }
    ownerMesh_ = mesh;
    if (!mesh)
        return;
    if (IsEnabledEffective())
        mesh->AddObstacle(this);
    SubscribeToEvent(mesh, E_NAVIGATION_TILE_ADDED, URHO3D_HANDLER(Obstacle, HandleNavigationTileAdded));
}

ObstacleFootprint Obstacle::GetFootprint() const
{
    Node* meshNode = ownerMesh_ ? ownerMesh_->GetNode() : nullptr;
    const Matrix3x4 transform =
        meshNode ? meshNode->GetWorldTransform().Inverse() * node_->GetWorldTransform() : node_->GetWorldTransform();
    const Vector3 scale = transform.Scale();
    const float margin = ownerMesh_ ? ownerMesh_->GetAgentRadius() : 0.0f;

    ObstacleFootprint result;
    result.position_ = transform.Translation();
    if (shape_ == OBSTACLE_CYLINDER)
    {
        const float radius = radius_ * Max(scale.x_, scale.z_) + margin;
        result.halfSize_ = {radius, height_ * scale.y_ * 0.5f, radius};
    }
    else
        result.halfSize_ = size_ * scale * 0.5f + Vector3(margin, 0.0f, margin);
    if (shape_ == OBSTACLE_ORIENTED_BOX)
    {
        const Vector3 forward = transform.Rotation() * Vector3::FORWARD;
        result.yaw_ = Atan2(forward.x_, forward.z_);
    }
    return result;
}

void Obstacle::HandleNavigationTileAdded(StringHash eventType, VariantMap& eventData)
{
    // Re-add obstacle if it is intersected with newly added tile
    const IntVector2 tile = eventData[NavigationTileAdded::P_TILE].GetIntVector2();
    if (IsEnabledEffective() && ownerMesh_ && ownerMesh_->IsObstacleInTile(this, tile))
        ownerMesh_->ObstacleChanged(this);
}

void Obstacle::DrawDebugGeometry(DebugRenderer* debug, bool depthTest)
{
    if (!debug || !IsEnabledEffective())
        return;
    const Color color(0.0f, 1.0f, 1.0f);
    const ObstacleFootprint footprint = GetFootprint();
    const Vector3& half = footprint.halfSize_;
    if (shape_ == OBSTACLE_CYLINDER)
    {
        debug->AddCylinder(node_->GetWorldPosition(), half.x_, half.y_ * 2.0f, color, depthTest);
        return;
    }
    const Matrix3x4 local(footprint.position_, Quaternion(footprint.yaw_, Vector3::UP), 1.0f);
    Node* meshNode = ownerMesh_ ? ownerMesh_->GetNode() : nullptr;
    debug->AddBoundingBox(BoundingBox({-half.x_, 0.0f, -half.z_}, {half.x_, half.y_ * 2.0f, half.z_}),
        meshNode ? meshNode->GetWorldTransform() * local : local, color, depthTest);
}

void Obstacle::DrawDebugGeometry(bool depthTest)
{
    Scene* scene = GetScene();
    if (scene)
        DrawDebugGeometry(scene->GetComponent<DebugRenderer>(), depthTest);
}

}
