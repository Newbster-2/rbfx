/// M_SkyModel.glsl
/// Unlit model that is part of the sky, for Skybox component: behind everything, whatever its size, and in the fog like the sky itself (see _Sky.glsl).
/// Parallax: share of the camera's way from the origin of the world that the model stays behind, so it looks like a huge one far away. 0 is fixed to
/// the camera. It is done here because position from Skybox is that of the camera updated last, whichever view is drawn.
/// Writes no depth, so triangles of the model should go from far to near.
#ifndef UNLIT
    #define UNLIT
#endif
#define URHO3D_CUSTOM_MATERIAL_UNIFORMS

#include "_Config.glsl"
#include "_Uniforms.glsl"

#ifdef URHO3D_XR
    VERTEX_OUTPUT_QUAL(flat, int vInstID)
#endif

#include "_SamplerUtils.glsl"
#include "_VertexLayout.glsl"
#include "_VertexTransform.glsl"
#include "_GammaCorrection.glsl"
#include "_Fog.glsl"
#include "_Sky.glsl"

UNIFORM_BUFFER_BEGIN(4, Material)
    DEFAULT_MATERIAL_UNIFORMS
    UNIFORM(float cParallax)
UNIFORM_BUFFER_END(4, Material)

SAMPLER(3, sampler2D sAlbedo)

VERTEX_OUTPUT_HIGHP(vec2 vTexCoord)
/// From the camera in world space. w is linear depth.
VERTEX_OUTPUT_HIGHP(vec4 vRay)

#ifdef URHO3D_VERTEX_SHADER
void main()
{
    mat4 modelMatrix = GetModelMatrix();
    vec3 ray = (vec4(iPos.xyz, 0.0) * modelMatrix).xyz - STEREO_VAR(cCameraPos).xyz * cParallax;

    gl_Position = WorldToClipSpace(STEREO_VAR(cCameraPos).xyz + ray);
    vRay = vec4(ray, GetDepth(gl_Position));
    gl_Position.z = gl_Position.w;
    vTexCoord = iTexCoord;

    #ifdef URHO3D_XR
        vInstID = gl_InstanceID;
    #endif
}
#endif

#ifdef URHO3D_PIXEL_SHADER
void main()
{
    half4 textureInput = texture(sAlbedo, vTexCoord);
    half3 textureColor = (URHO3D_TEXTURE_ALBEDO == 1 ? Texture_ToLightAlpha_1(textureInput) : Texture_ToLightAlpha_2(textureInput)).rgb;
    half3 sky = GammaToLightSpace(cMatDiffColor.rgb) * textureColor;
    gl_FragColor = vec4(GetSkyFragmentColor(sky, vRay.xyz / vRay.w), 1.0);
}
#endif
