#ifndef _FOG_GLSL_
#define _FOG_GLSL_

#ifndef _UNIFORMS_GLSL_
    #error Include _Uniforms.glsl before _Fog.glsl
#endif

/// Evaluate fog factor for given linear depth. 0 is pure fog, 1 is pure color.
fixed GetFogFactor(half depth)
{
    return clamp((cFogParams.x - depth) * cFogParams.y, 0.0, 1.0);
}

/// Light of the sun scattered by the air in given direction (normalized).
/// No branches in the functions here: they are in every material, and branches make all of them slower to compile.
half3 GetSunGlow(half3 direction)
{
    return cSunGlow.rgb * pow(clamp(dot(direction, cSunDirection), 0.0001, 1.0), cSunGlow.a);
}

/// Color of the air far away in given direction (normalized): fog color at the horizon and below, sky color overhead, brighter around the sun.
half3 GetAirColor(half3 direction)
{
    half low = 1.0 - clamp(direction.y, 0.0, 1.0);
    low *= low;
    return mix(cFogColor, cSkyColor.rgb, cSkyColor.a * (1.0 - low * low)) + GetSunGlow(direction);
}

/// Evaluate how much light gets through the ground fog along the ray from camera.
/// Density is constant up to the height of the fog and falls off exponentially above, so the integral is exact.
/// Its waves are averaged over the part of the ray within the fog, exactly too: no steps, so no rings, however far it goes.
float GetGroundFogFactor(vec3 ray)
{
    // Integral of the density by height, from the height of the fog. Falloff is inverted. A level ray is taken as slightly tilted.
    float height = abs(ray.y) < 0.01 ? 0.01 : ray.y;
    vec2 ends = vec2(0.0, height) + (STEREO_VAR(cCameraPos).y - cGroundFog.y);
    vec2 thickness = min(ends, 0.0) + (1.0 - exp(-max(ends, 0.0) * cGroundFog.z)) / cGroundFog.z;

    // As if the fog ended one falloff above its height, or above the lowest end of a ray that is higher: as much fog as there is.
    float top = max(min(ends.x, ends.y), 0.0) + 1.0 / cGroundFog.z;
    vec2 part = clamp((min(ends, top) - ends.x) / height, 0.0, 1.0);
    vec4 middle = vec4(STEREO_VAR(cCameraPos).xyz + ray * (part.x + part.y) * 0.5, 1.0) * cGroundFogWaves;
    vec4 reach = max(abs(vec4(ray * (part.y - part.x) * 0.5, 0.0) * cGroundFogWaves), 0.001);
    float waves = max(1.0 + dot(cGroundFogWaveHeights, sin(middle) * sin(reach) / reach), 0.0);

    return exp(-cGroundFog.x * waves * (thickness.y - thickness.x) / height * length(ray));
}

/// Evaluate all fog between the camera and world position at given linear depth.
/// rgb: light added by the fog. a: how much of the color behind gets through, 0 is pure fog.
half4 GetFog(vec3 worldPos, float depth)
{
    half factor = GetFogFactor(depth);
    vec3 ray = worldPos - STEREO_VAR(cCameraPos).xyz;
    half3 direction = normalize(ray);
    half3 air = GetAirColor(direction) * (1.0 - factor);
    // Ground fog is thicker, so less of the sun gets through it.
    half3 ground = cGroundFogColor + GetSunGlow(direction) * 0.5;
    // Beyond the end of the fog nothing changes anymore, so everything there looks the same as the sky behind.
    half groundFactor = GetGroundFogFactor(ray * min(1.0, cFogParams.x / max(depth, 0.000001)));
    return vec4(air * groundFactor + ground * (1.0 - groundFactor), factor * groundFactor);
}

#ifdef URHO3D_PIXEL_SHADER
    /// Evaluate background or fog color according to premultiplied alpha.
    #ifdef URHO3D_PREMULTIPLY_ALPHA
        #define GetConstantFragmentColor(color, alpha) ((color) * (alpha))
    #else
        #define GetConstantFragmentColor(color, alpha) (color)
    #endif

    /// Evaluate final color of the fragment. See GetFog.
    half3 GetFragmentColor(half3 color, half alpha, half4 fog)
    {
        #ifdef URHO3D_ADDITIVE_BLENDING
            return color * (alpha * fog.a);
        #else
            return color * fog.a + GetConstantFragmentColor(fog.rgb, alpha);
        #endif
    }

    /// Evaluate final color and alpha of the fragment.
    #ifndef URHO3D_ADDITIVE_BLENDING
        #define GetFragmentColorAlpha(color, alpha, fog) vec4(GetFragmentColor(color, alpha, fog), alpha)
    #else
        #define GetFragmentColorAlpha(color, alpha, fog) vec4(GetFragmentColor(color, alpha, fog), 0.0)
    #endif
#endif // URHO3D_PIXEL_SHADER

#endif // _FOG_GLSL_
