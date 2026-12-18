// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Container/Ptr.h"
#include "Urho3D/Scene/Component.h"

namespace Urho3D
{

class DynamicNavigationMesh;

/// What an obstacle cuts out of the mesh. Every shape stands on its node and goes up from it.
enum ObstacleShape
{
    /// Radius and Height. Turning never changes it: for what spins or tumbles.
    OBSTACLE_CYLINDER = 0,
    /// Size, along the axes of the mesh's space: for what never turns.
    OBSTACLE_BOX,
    /// Size, turned by the node's yaw in the mesh's space. Updated when it turns, too.
    OBSTACLE_ORIENTED_BOX,
};

/// What an obstacle cuts out, in its mesh's space: scaled by its node, grown by the mesh's agent radius.
struct ObstacleFootprint
{
    /// Bottom center.
    Vector3 position_;
    /// Half extents. A cylinder's radius is x and z.
    Vector3 halfSize_;
    /// Turn around the Y axis in degrees. Always 0 but for an oriented box.
    float yaw_{};
};

/// Obstacle for dynamic navigation mesh. Its dimensions are the object's own: the node's scale applies to them, and the
/// mesh's agent radius is added around them.
class URHO3D_API Obstacle : public Component
{
    URHO3D_OBJECT(Obstacle, Component);

    friend class DynamicNavigationMesh;

public:
    /// Construct.
    explicit Obstacle(Context* context);
    /// Destruct.
    ~Obstacle() override;

    /// Register Obstacle with engine context.
    /// @nobind
    static void RegisterObject(Context* context);

    /// Update the owning mesh when enabled status has changed.
    void OnSetEnabled() override;

    /// Get the shape of this obstacle.
    /// @property
    ObstacleShape GetShape() const { return shape_; }

    /// Set the shape of this obstacle.
    /// @property
    void SetShape(ObstacleShape shape);

    /// Get the size of this obstacle (boxes).
    /// @property
    const Vector3& GetSize() const { return size_; }

    /// Set the size of this obstacle (boxes).
    /// @property
    void SetSize(const Vector3& size);

    /// Get the height of this obstacle (cylinder).
    /// @property
    float GetHeight() const { return height_; }

    /// Set the height of this obstacle (cylinder).
    /// @property
    void SetHeight(float newHeight);

    /// Get the radius of this obstacle (cylinder).
    /// @property
    float GetRadius() const { return radius_; }

    /// Set the radius of this obstacle (cylinder).
    /// @property
    void SetRadius(float newRadius);

    /// Get the internal obstacle ID.
    /// @property{get_obstacleId}
    unsigned GetObstacleID() const { return obstacleId_; }

    /// Render debug information.
    void DrawDebugGeometry(DebugRenderer* debug, bool depthTest) override;
    /// Simplified rendering of debug information for script usage.
    void DrawDebugGeometry(bool depthTest);

protected:
    /// Handle node being assigned.
    void OnNodeSet(Node* previousNode, Node* currentNode) override;
    /// Handle scene being assigned, identify our DynamicNavigationMesh.
    void OnSceneSet(Scene* previousScene, Scene* scene) override;
    /// Handle node transform being dirtied.
    void OnMarkedDirty(Node* node) override;
    /// Handle navigation mesh tile added.
    void HandleNavigationTileAdded(StringHash eventType, VariantMap& eventData);
    /// Join `mesh` (null: none), leaving the one before. A mesh made after its obstacles calls it for them.
    void JoinMesh(DynamicNavigationMesh* mesh);
    /// What it cuts out now, in the owner mesh's space: a mesh on a moving node keeps its tiles in its own space.
    ObstacleFootprint GetFootprint() const;
    /// Tell the owner mesh that a dimension changed.
    void UpdateOwnerMesh();

private:
    /// Shape of this obstacle.
    ObstacleShape shape_{OBSTACLE_CYLINDER};
    /// Size of this obstacle (boxes).
    Vector3 size_{Vector3::ONE};
    /// Radius of this obstacle (cylinder).
    float radius_;
    /// Height of this obstacle (cylinder), up from the owning node's position.
    float height_;

    /// Id received from tile cache.
    unsigned obstacleId_;
    /// Pointer to the navigation mesh we belong to.
    WeakPtr<DynamicNavigationMesh> ownerMesh_;
    /// What the tile cache last got: a move of the mesh's own node (a frame) changes nothing.
    ObstacleFootprint footprint_;
};

}
