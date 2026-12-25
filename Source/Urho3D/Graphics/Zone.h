// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Core/ThreadSafeCache.h"
#include "Urho3D/Graphics/Drawable.h"
#include "Urho3D/Graphics/ReflectionProbeData.h"
#include "Urho3D/Graphics/Texture.h"
#include "Urho3D/Math/Color.h"
#include "Urho3D/Math/SphericalHarmonics.h"

namespace Urho3D
{

/// Glow of the fog and the sky around the sun.
struct SunGlow
{
    /// Color of the sun in gamma space.
    Color color_{Color::WHITE};
    /// Direction to the sun in world space.
    Vector3 direction_{Vector3::UP};
    /// How much of the color is added straight at the sun, 0 to disable.
    float strength_{};
    /// Angle from the sun at which half of the glow is left, in degrees.
    float width_{20.0f};
};

/// Waves of the density of ground fog.
struct GroundFogWaves
{
    /// A wave in each row: radians per unit of world space, phase.
    Matrix4 waves_{Matrix4::ZERO};
    /// Height of each wave, 1 is the density itself.
    Vector4 heights_;
};

/// %Component that describes global rendering properties.
class URHO3D_API Zone : public Drawable
{
    URHO3D_OBJECT(Zone, Drawable);

public:
    /// Construct.
    explicit Zone(Context* context);
    /// Destruct.
    ~Zone() override;
    /// Register object factory. Drawable must be registered first.
    /// @nobind
    static void RegisterObject(Context* context);

    /// Visualize the component as debug geometry.
    void DrawDebugGeometry(DebugRenderer* debug, bool depthTest) override;

    /// Set local-space bounding box. Will be used as an oriented bounding box to test whether objects or the camera are inside.
    /// @property
    void SetBoundingBox(const BoundingBox& box);
    /// Set ambient color.
    /// @property
    void SetAmbientColor(const Color& color);
    /// Set ambient brightness.
    void SetAmbientBrightness(float brightness);
    /// Set background brightness.
    void SetBackgroundBrightness(float brightness);
    /// Set the background is considered static by lightmapper.
    void SetBackgroundStatic(bool isStatic);
    /// Set fog color.
    /// @property
    void SetFogColor(const Color& color);
    /// Set fog start distance.
    /// @property
    void SetFogStart(float start);
    /// Set fog end distance.
    /// @property
    void SetFogEnd(float end);
    /// Set fog height distance relative to the scene node's world position. Effective only in height fog mode and for ground fog.
    /// @property
    void SetFogHeight(float height);
    /// Set ground fog: constant density (per unit, 0 to disable) up to fog height, then falling to 1/e over each falloff.
    void SetGroundFog(const Color& color, float density, float falloff);
    /// Set color of the sky overhead. Alpha is how much of it there is, with 0 the sky is of the color of the fog.
    void SetSkyColor(const Color& color);
    /// Set whether the zone texture is seen as the sky. Fog hides it at the horizon.
    void SetSkyTextureVisible(bool visible) { skyTextureVisible_ = visible; }
    /// Set fog height scale. Effective only in height fog mode.
    /// @property
    void SetFogHeightScale(float scale);
    /// Set zone priority. If an object or camera is inside several zones, the one with highest priority is used.
    /// @property
    void SetPriority(int priority);
    /// Set height fog mode.
    /// @property
    void SetHeightFog(bool enable);
    /// Set override mode. If camera is inside an override zone, that zone will be used for all rendered objects instead of their own zone.
    /// @property
    void SetOverride(bool enable);
    /// Set ambient gradient mode. In gradient mode ambient color is interpolated from neighbor zones.
    /// @property
    void SetAmbientGradient(bool enable);
    /// Set zone texture. This will be bound to the zone texture unit when rendering objects inside the zone. Note that the default shaders do not use it.
    /// @property
    void SetZoneTexture(Texture* texture);

    /// Return inverse world transform.
    /// @property
    const Matrix3x4& GetInverseWorldTransform() const;

    /// Return zone's own ambient color, disregarding gradient mode.
    /// @property
    const Color& GetAmbientColor() const { return ambientColor_; }

    /// Return ambient brightness.
    float GetAmbientBrightness() const { return ambientBrightness_; }

    /// Return background brightness.
    float GetBackgroundBrightness() const { return backgroundBrightness_; }

    /// Return whether the background is static.
    float IsBackgroundStatic() const { return backgroundStatic_; }

    /// Return reflection probe data. Pointer is valid until Zone is destroyed.
    const ReflectionProbeData* GetReflectionProbe() const;

    /// Return zone's ambient light in linear space.
    const Vector3 GetAmbientLighting() const;

    /// Return zone's ambient and background light in linear space.
    const SphericalHarmonicsDot9 GetAmbientAndBackgroundLighting() const;

    /// Return ambient start color. Not safe to call from worker threads due to possible octree query.
    /// @property
    const Color& GetAmbientStartColor();
    /// Return ambient end color. Not safe to call from worker threads due to possible octree query.
    /// @property
    const Color& GetAmbientEndColor();

    /// Return fog color.
    /// @property
    const Color& GetFogColor() const { return fogColor_; }

    /// Return fog start distance.
    /// @property
    float GetFogStart() const { return fogStart_; }

    /// Return fog end distance.
    /// @property
    float GetFogEnd() const { return fogEnd_; }

    /// Set glow of the fog and the sky around the sun. Not an attribute: it follows a light.
    void SetSunGlow(const SunGlow& glow) { sunGlow_ = glow; }
    /// Return glow of the fog and the sky around the sun.
    const SunGlow& GetSunGlow() const { return sunGlow_; }

    /// Set waves of the density of ground fog. Not an attribute: they move.
    void SetGroundFogWaves(const GroundFogWaves& waves) { groundFogWaves_ = waves; }
    /// Return waves of the density of ground fog.
    const GroundFogWaves& GetGroundFogWaves() const { return groundFogWaves_; }

    /// Return ground fog color.
    const Color& GetGroundFogColor() const { return groundFogColor_; }

    /// Return ground fog density.
    float GetGroundFogDensity() const { return groundFogDensity_; }

    /// Return ground fog falloff.
    float GetGroundFogFalloff() const { return groundFogFalloff_; }

    /// Return color of the sky overhead.
    const Color& GetSkyColor() const { return skyColor_; }

    /// Return whether the zone texture is seen as the sky.
    bool IsSkyTextureVisible() const { return skyTextureVisible_; }

    /// Return fog height distance relative to the scene node's world position.
    /// @property
    float GetFogHeight() const { return fogHeight_; }

    /// Return fog height scale.
    /// @property
    float GetFogHeightScale() const { return fogHeightScale_; }

    /// Return zone priority.
    /// @property
    int GetPriority() const { return priority_; }

    /// Return whether height fog mode is enabled.
    /// @property
    bool GetHeightFog() const { return heightFog_; }

    /// Return whether override mode is enabled.
    /// @property
    bool GetOverride() const { return override_; }

    /// Return whether ambient gradient mode is enabled.
    /// @property
    bool GetAmbientGradient() const { return ambientGradient_; }

    /// Return zone texture.
    /// @property
    Texture* GetZoneTexture() const { return zoneTexture_; }

    /// Check whether a point is inside.
    bool IsInside(const Vector3& point) const;
    /// Set zone texture attribute.
    void SetZoneTextureAttr(const ResourceRef& value);
    /// Return zone texture attribute.
    ResourceRef GetZoneTextureAttr() const;

    /// Internal. Update all cached variables.
    void UpdateCachedData();
    /// Internal. Clear zone reference from drawables inside the bounding box.
    void ClearDrawablesZone();

protected:
    /// Handle node transform being dirtied.
    void OnMarkedDirty(Node* node) override;
    /// Recalculate the world-space bounding box.
    void OnWorldBoundingBoxUpdate() override;
    /// Handle removal from octree.
    void OnRemoveFromOctree() override;
    /// Recalculate the ambient gradient colors from neighbor zones. Not safe to call from worker threads due to octree query.
    void UpdateAmbientGradient();
    /// Mark node transform dirty.
    void MarkNodeDirty() { OnMarkedDirty(node_); }

    void UpdateZoneTextureSubscription();
    void MarkCachedAmbientDirty();
    void MarkCachedTextureDirty();

    /// Cached inverse world transform matrix.
    mutable Matrix3x4 inverseWorld_;
    /// Inverse transform dirty flag.
    mutable bool inverseWorldDirty_;
    /// Height fog mode flag.
    bool heightFog_;
    /// Override mode flag.
    bool override_;
    /// Ambient gradient mode flag.
    bool ambientGradient_;
    /// Last world-space bounding box.
    BoundingBox lastWorldBoundingBox_;
    /// Ambient color.
    Color ambientColor_;
    /// Ambient brightness.
    float ambientBrightness_{ 1.0f };
    /// Background brightness.
    float backgroundBrightness_{ 0.0f };
    /// Whether the background is static.
    bool backgroundStatic_{};
    /// Cached ambient start color.
    Color ambientStartColor_;
    /// Cached ambient end color.
    Color ambientEndColor_;
    /// Fog color.
    Color fogColor_;
    /// Fog start distance.
    float fogStart_;
    /// Fog end distance.
    float fogEnd_;
    /// Fog height distance.
    float fogHeight_;
    /// Fog height cale.
    float fogHeightScale_;
    /// Ground fog color.
    Color groundFogColor_{Color::GRAY};
    /// Ground fog density.
    float groundFogDensity_{};
    /// Ground fog falloff.
    float groundFogFalloff_{1.0f};
    /// Color of the sky overhead, alpha is how much of it there is.
    Color skyColor_{Color::TRANSPARENT_BLACK};
    /// Whether the zone texture is seen as the sky.
    bool skyTextureVisible_{};
    /// Glow around the sun.
    SunGlow sunGlow_;
    /// Waves of the density of ground fog.
    GroundFogWaves groundFogWaves_;
    /// Zone priority.
    int priority_;
    /// Zone texture.
    SharedPtr<Texture> zoneTexture_;
    /// Last zone used for ambient gradient start color.
    WeakPtr<Zone> lastAmbientStartZone_;
    /// Last zone used for ambient gradient end color.
    WeakPtr<Zone> lastAmbientEndZone_;

    mutable ThreadSafeCache<ReflectionProbeData> reflectionProbeData_;

    /// Cached ambient lighting in linear space.
    /// @{
    mutable ThreadSafeCache<Vector3> cachedAmbientLighting_;
    mutable ThreadSafeCache<SphericalHarmonicsDot9> cachedTextureLighting_;
    mutable ThreadSafeCache<SphericalHarmonicsDot9> cachedAmbientAndBackgroundLighting_;
    /// @}
};

}
