/// X_Sky.glsl
/// Fills empty background with what the fog looks like there (see _Fog.glsl). Drawn at far plane with depth test, so it works with MSAA too.
/// With URHO3D_TEXTURE_SKY (see _GammaCorrection.glsl for its values) a cubemap takes the place of the plain sky.
#include "_Config.glsl"
#include "_Uniforms.glsl"
#include "_VertexLayout.glsl"
#include "_VertexTransform.glsl"
#include "_GammaCorrection.glsl"
#include "_Fog.glsl"

#ifdef URHO3D_TEXTURE_SKY
    SAMPLER(0, samplerCube sSky)
#endif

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
    half3 color = GetFog(STEREO_VAR(cCameraPos).xyz + vFarRay, 1.0).rgb;
#ifdef URHO3D_TEXTURE_SKY
    // The fog hides the texture at the horizon and below. Same curve as in GetAirColor, so far objects fit in. Sun glow and ground fog stay in front.
    vec3 direction = normalize(vFarRay);
    half low = 1.0 - clamp(direction.y, 0.0, 1.0);
    low *= low;
    half clear = 1.0 - low * low;
    #if URHO3D_TEXTURE_SKY == 1
        half3 sky = Texture_ToLight_1(texture(sSky, direction).rgb);
    #else
        half3 sky = Texture_ToLight_2(texture(sSky, direction).rgb);
    #endif
    half3 plain = GetAirColor(direction) - GetSunGlow(direction);
    color += (mix(cFogColor, sky, clear) - plain) * GetGroundFogFactor(vFarRay * min(1.0, cFogParams.x));
#endif
    gl_FragColor = vec4(color, 1.0);
}
#endif
