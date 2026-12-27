/// _Sky.glsl
/// What is drawn in place of the plain sky: the cubemap (X_Sky.glsl) and models (M_SkyModel.glsl).
#ifndef _SKY_GLSL_
#define _SKY_GLSL_

#ifndef _FOG_GLSL_
    #error Include _Fog.glsl before _Sky.glsl
#endif

#ifdef URHO3D_PIXEL_SHADER
/// Evaluate final color of the sky that has given color in the direction of the ray from the camera to the far plane.
/// The fog hides it at the horizon and below. Same curve as in GetAirColor, so far objects fit in. Sun glow and ground fog stay in front.
half3 GetSkyFragmentColor(half3 sky, vec3 farRay)
{
    vec3 direction = normalize(farRay);
    half low = 1.0 - clamp(direction.y, 0.0, 1.0);
    low *= low;
    half clear = 1.0 - low * low;
    half3 plain = GetAirColor(direction) - GetSunGlow(direction);
    return GetFog(STEREO_VAR(cCameraPos).xyz + farRay, 1.0).rgb
        + (mix(cFogColor, sky, clear) - plain) * GetGroundFogFactor(farRay * min(1.0, cFogParams.x));
}
#endif // URHO3D_PIXEL_SHADER

#endif // _SKY_GLSL_
