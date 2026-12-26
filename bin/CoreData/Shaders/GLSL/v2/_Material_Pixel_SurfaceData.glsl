/// _Material_Pixel_SurfaceData.glsl
/// Don't include!
/// Input of pixel shader. Contains both data passed from vertex shader and data fetched by pixel shader.

struct SurfaceData
{
    /// Fog in front of the surface, see GetFog. rgb - light added, a - how much of material color gets through.
    half4 fog;

    /// Perceptual roughness factor (0.5 in case of non-PBR shading)
    half roughness;
    /// 1 minus reflectivity (metalness in case of PBR shading).
    half oneMinusReflectivity;
    /// Occlusion factor. 0 - no ambient is received, 1 - full ambient is received.
    half occlusion;

    /// Albedo color and alpha channel.
    half4 albedo;
    /// Specular color.
    half3 specular;

#ifdef URHO3D_REFLECTION_MAPPING
    /// Reflection tint in gamma space for non-PBR renderer. In PBR renderer it's identical to specular color.
    half3 reflectionTint;
#endif

#ifdef URHO3D_SURFACE_NEED_AMBIENT
    /// Ambient lighting for surface, including global ambient, vertex lights and lightmaps.
    half3 ambientLighting;
#endif

#ifdef URHO3D_HAS_SHADOW_MASK
    /// Baked shadow factor of the directional light. 0 is fully shadowed.
    half shadowMask;
#endif

#ifdef URHO3D_PIXEL_NEED_EYE_VECTOR
    /// Vector from surface to eye in world space.
    half3 eyeVec;
#endif

#ifdef URHO3D_PIXEL_NEED_SCREEN_POSITION
    /// UV of depth or color background buffer corresponding to this fragment.
    vec2 screenPos;
#endif

#ifdef URHO3D_SURFACE_NEED_NORMAL
    /// Normal in world space, with normal mapping applied.
    half3 normal;
    /// Normal in tangent space. If there's no normal map, it's always equal to (0, 0, 1).
    half3 normalInTangentSpace;
#endif

#ifdef URHO3D_SURFACE_NEED_AMBIENT
    /// Emission color.
    half3 emission;
#endif

#ifdef URHO3D_SURFACE_NEED_REFLECTION_COLOR
    /// Reflection color(s) in linear space.
    half4 reflectionColor[URHO3D_NUM_REFLECTIONS];
#endif

#ifdef URHO3D_SURFACE_NEED_BACKGROUND_COLOR
    /// Color of background object.
    half3 backgroundColor;
#endif

#ifdef URHO3D_SURFACE_NEED_BACKGROUND_DEPTH
    /// Depth of background object.
    float backgroundDepth;
#endif
};
