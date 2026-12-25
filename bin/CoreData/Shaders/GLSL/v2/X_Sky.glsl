/// X_Sky.glsl
/// Fills empty background with what the fog looks like there (see _Fog.glsl). Drawn at far plane with depth test, so it works with MSAA too.
#include "_Config.glsl"
#include "_Uniforms.glsl"
#include "_VertexLayout.glsl"
#include "_VertexTransform.glsl"
#include "_Fog.glsl"

/// From the camera to the far plane in world space.
VERTEX_OUTPUT_HIGHP(vec3 vFarRay)

#ifdef URHO3D_VERTEX_SHADER
UNIFORM_BUFFER_BEGIN(6, Custom)
    /// Converts clip space to world space relative to the camera.
    UNIFORM_HIGHP(mat4 cClipToRay)
UNIFORM_BUFFER_END(6, Custom)

void main()
{
    VertexTransform vertexTransform = GetVertexTransform();
    gl_Position = vec4(WorldToClipSpace(vertexTransform.position.xyz).xy, 1.0, 1.0);
    vec4 farRay = gl_Position * cClipToRay;
    vFarRay = farRay.xyz / farRay.w;
}
#endif

#ifdef URHO3D_PIXEL_SHADER
void main()
{
    gl_FragColor = vec4(GetFog(STEREO_VAR(cCameraPos).xyz + vFarRay, 1.0).rgb, 1.0);
}
#endif
