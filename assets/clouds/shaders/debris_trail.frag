#version 450

// Scene-depth soft-blended fragment shader for continuous pitch-black volumetric smoke,
// 6-way sunlit hydrodynamic ocean water geysers, ocean foam wakes, terrain dust plumes,
// charred skid furrows, flame cores, and incandescent sparks (VIS-M11 v2).
// Runs in Viewer's overScene pass with full-res reverse-Z sceneDepth bound at binding 2,
// completely eliminating hard geometric intersections against ocean, terrain, and airframes.

layout(std140, set = 0, binding = 1) uniform Frame {
    vec4 sunDirLight; // xyz = sun dir ECEF, w = daylight (0..1)
    vec4 eyeRight;
    vec4 eyeUp;
    vec4 eyeMeta;     // xyz = local zenith ECEF, w = simTime
    vec4 projDepth;   // x = P[2][2], y = P[3][2], z = 1/width, w = 1/height
    vec4 flowLaid;    // x0, y0, x1, y1 full-res Flow scissor rect
    vec4 flowMeta;    // x = half-res scale
} frame;

layout(set = 0, binding = 2) uniform sampler2D sceneDepthTex;
layout(set = 0, binding = 3) uniform sampler2D flowFrontTex;
// 256x256 seamless tileable isotropic Perlin-FBM + gradient texture:
//   R = 3-octave FBM (base period 6), G = 2-octave phase-offset FBM (base period 10),
//   B/A = encoded dR/du & dR/dv billow height-field derivatives.
layout(set = 0, binding = 4) uniform sampler2D noiseTex;

layout(location = 0) in vec2 v_uv;
layout(location = 1) in vec4 v_colorAlpha;
layout(location = 2) in vec4 v_params;   // x = kind, y = ageNorm, z = seed/arc, w = tempK
layout(location = 3) in vec4 v_lighting; // x = sunDot, y = upDot, z = distM, w = softRangeM

layout(location = 0) out vec4 outColor;

float linearDepth(float z) {
    // Handles both finite and infinite reverse-Z perspective projections:
    // z_ndc = P22 + P32 / dist => dist = P32 / max(z_ndc - P22, 1e-7)
    float denom = max(z - frame.projDepth.x, 1e-7);
    return frame.projDepth.y / denom;
}

// Deferred 3-D volumetric interleaving against NVIDIA Flow's per-pixel front-surface depth:
// evaluated ONLY after alpha/density early-out so transparent quad fringes skip the 4-tap gather.
float flowInterleaveFactor(bool isFrontPass, float fragDist) {
    if (!isFrontPass || gl_FragCoord.x < frame.flowLaid.x || gl_FragCoord.x > frame.flowLaid.z ||
        gl_FragCoord.y < frame.flowLaid.y || gl_FragCoord.y > frame.flowLaid.w) {
        return 1.0;
    }
    ivec2 fSz = max(textureSize(flowFrontTex, 0) - 1, ivec2(0));
    vec2 fCoord = gl_FragCoord.xy / max(frame.flowMeta.x, 1.0) - 0.5;
    ivec2 f0 = ivec2(floor(fCoord));
    vec2 ff = clamp(fCoord - vec2(f0), vec2(0.0), vec2(1.0));
    float wSum = 0.0;
    float fDistAcc = 0.0;
    float fAlphaAcc = 0.0;
    for (int dy = 0; dy <= 1; ++dy) {
        float wy = (dy == 0) ? (1.0 - ff.y) : ff.y;
        for (int dx = 0; dx <= 1; ++dx) {
            float wx = (dx == 0) ? (1.0 - ff.x) : ff.x;
            float w = wx * wy;
            vec2 da = texelFetch(flowFrontTex, clamp(f0 + ivec2(dx, dy), ivec2(0), fSz), 0).rg;
            fAlphaAcc += da.g * w;
            if (da.r > 0.0) {
                fDistAcc += da.r * w;
                wSum += w;
            }
        }
    }
    if (wSum > 1e-4 && fAlphaAcc > 1e-3) {
        float fDist = fDistAcc / wSum;
        float flowInterleave = smoothstep(fDist + 4.5, fDist - 1.8, fragDist);
        return mix(1.0, mix(0.18, 1.0, flowInterleave), clamp(fAlphaAcc, 0.0, 1.0));
    }
    return 1.0;
}

float sceneSoftFade(bool isFoamWake, bool isScorch, float softRangeM, out float fragDist) {
    ivec2 sdSize = max(textureSize(sceneDepthTex, 0) - 1, ivec2(0));
    float sceneZ = texelFetch(sceneDepthTex, clamp(ivec2(gl_FragCoord.xy), ivec2(0), sdSize), 0).r;
    fragDist = linearDepth(gl_FragCoord.z);
    float sceneDist = (sceneZ > 1e-7) ? linearDepth(sceneZ) : 1.0e8;
    float depthDiff = sceneDist - fragDist;
    if (isFoamWake) {
        if (depthDiff < -3.0) return 0.0;
        return smoothstep(-3.0, -1.6, depthDiff);
    }
    if (isScorch) {
        if (depthDiff < -2.2) return 0.0;
        return smoothstep(-2.2, 0.5, depthDiff);
    }
    if (depthDiff <= 0.0) return 0.0;
    return smoothstep(0.0, max(softRangeM, 0.15), depthDiff);
}

void main() {
    float kind = v_params.x;
    float ageNorm = clamp(v_params.y, 0.0, 1.0);
    float seed = v_params.z;
    float tempK = v_params.w;
    float daylight = clamp(frame.sunDirLight.w, 0.08, 1.0);

    float r2 = dot(v_uv, v_uv);
    // Grounded vertical water curtains (kind 2) use a tapered full-quad vertical silhouette rather than a unit disc.
    if (!(kind > 1.5 && kind < 2.5) && r2 >= 1.0) discard;

    bool isFrontPass = (v_lighting.w < 0.0);
    float softRangeM = abs(v_lighting.w);
    vec2 seedOff = vec2(fract(seed * 17.31), fract(seed * 43.17));

    // --- Kind 1: Incandescent white-hot metallic spark streaks (additive HDR) ---
    if (kind > 0.5 && kind < 1.5) {
        float core = exp(-v_uv.y * v_uv.y * 22.0) * exp(-v_uv.x * v_uv.x * 2.2);
        float fade = (1.0 - ageNorm * ageNorm) * v_colorAlpha.a;
        float glow0 = core * fade;
        if (glow0 < 1e-3) discard;
        float fragDist;
        float softFade = sceneSoftFade(false, false, softRangeM, fragDist);
        if (softFade < 1e-3) discard;
        softFade *= flowInterleaveFactor(isFrontPass, fragDist);
        float glow = glow0 * softFade;
        if (glow < 1e-3) discard;
        float hot = clamp((tempK - 1000.0) / 1400.0, 0.0, 1.0);
        vec3 col = mix(vec3(1.0, 0.32, 0.02), vec3(1.0, 0.94, 0.72), clamp(core * 0.78 + hot * 0.35, 0.0, 1.0));
        outColor = vec4(col * glow * 3.8, 0.0);
        return;
    }

    // --- Kind 3: Tight blazing flame core right on burning chunks (additive HDR) ---
    if (kind > 2.5 && kind < 3.5) {
        float n = texture(noiseTex, v_uv * 0.48 + seedOff).r;
        float r = sqrt(r2);
        float edge = clamp(1.0 - r * (0.90 + 0.58 * n), 0.0, 1.0) * smoothstep(0.95, 0.35, r);
        float core0 = edge * edge * v_colorAlpha.a;
        if (core0 < 1e-3) discard;
        float fragDist;
        float softFade = sceneSoftFade(false, false, softRangeM, fragDist);
        if (softFade < 1e-3) discard;
        softFade *= flowInterleaveFactor(isFrontPass, fragDist);
        float core = core0 * softFade;
        if (core < 1e-3) discard;
        vec3 col = mix(vec3(0.95, 0.18, 0.01), vec3(1.0, 0.82, 0.32), clamp(edge * 1.25, 0.0, 1.0));
        outColor = vec4(col * core * 1.85, 0.0);
        return;
    }

    // --- Kind 6: Horizontal charred ground skid furrow / blast crater scorch ---
    if (kind > 5.5) {
        float n = texture(noiseTex, vec2(v_uv.x * 0.30, v_uv.y * 0.50) + seedOff).g;
        float crossFade = smoothstep(1.0, 0.15, abs(v_uv.y) + (n - 0.5) * 0.45);
        float endFade = smoothstep(1.0, 0.20, abs(v_uv.x));
        float fadeIn = smoothstep(0.0, 0.025, ageNorm);
        float alpha0 = crossFade * endFade * (0.55 + 0.50 * n) * v_colorAlpha.a * fadeIn;
        if (alpha0 < 1e-3) discard;
        float fragDist;
        float softFade = sceneSoftFade(false, true, softRangeM, fragDist);
        float alpha = clamp(alpha0 * softFade, 0.0, 0.85);
        if (alpha < 1e-3) discard;
        vec3 rgb = v_colorAlpha.rgb * (0.65 + 0.35 * n) * daylight;
        outColor = vec4(rgb * alpha, alpha);
        return;
    }

    // --- Kind 4: Subtle Translucent Ocean Impact Base-Surge & Lacy Seafoam Rings ---
    if (kind > 3.5 && kind < 4.5) {
        if (r2 > 0.8836) discard; // r > 0.94
        float r = sqrt(r2);
        vec2 w = texture(noiseTex, v_uv * 0.22 + seedOff).rg - 0.5;
        vec2 p = v_uv + w * 0.42;
        float macroCell = texture(noiseTex, p * 0.50 + seedOff).r;
        float f1 = texture(noiseTex, p * 0.58 + seedOff * 1.4).g;
        float ridgeWeb = pow(clamp(1.0 - abs(f1 * 2.0 - 1.0), 0.0, 1.0), 1.55);
        float microBubbles = texture(noiseTex, p * 1.20 - w * 0.55 + seedOff * 2.3).g;

        float radialRing = smoothstep(0.94, 0.22, r) * (0.55 + 0.45 * smoothstep(0.05, 0.55, r));
        float strength = clamp(v_colorAlpha.a, 0.15, 0.65);
        float ageThin = mix(1.0, 0.35, smoothstep(0.08, 0.70, ageNorm));
        float aeration = radialRing * strength * ageThin * smoothstep(0.20, 0.85, macroCell);

        float subWash = smoothstep(0.05, 0.44, aeration) * radialRing;
        float laceFilaments = smoothstep(0.38, 0.82, ridgeWeb * 0.52 + microBubbles * 0.54) * smoothstep(0.10, 0.45, aeration);
        float frothCrests = smoothstep(0.58, 0.90, aeration * 0.72 + microBubbles * 0.40 + ridgeWeb * 0.18);

        float fadeIn = smoothstep(0.0, 0.05, ageNorm);
        float fadeOut = 1.0 - smoothstep(0.35, 1.0, ageNorm);
        float alpha0 = (subWash * 0.14 + laceFilaments * 0.28 + frothCrests * 0.38) * fadeIn * fadeOut;
        if (alpha0 < 1e-3) discard;

        float fragDist;
        float softFade = sceneSoftFade(true, false, softRangeM, fragDist);
        float alpha = clamp(alpha0 * softFade, 0.0, 0.40);
        if (alpha < 1e-3) discard;

        float sunLift = clamp(0.76 + 0.24 * v_lighting.x + 0.12 * microBubbles, 0.0, 1.05);
        vec3 deepBubbles = vec3(0.20, 0.35, 0.43) * daylight;
        vec3 laceCol = vec3(0.74, 0.83, 0.89) * daylight;
        vec3 frothCol = vec3(0.94, 0.97, 0.99) * daylight * sunLift;
        vec3 foamLit = mix(deepBubbles, laceCol, clamp(laceFilaments * 1.25, 0.0, 1.0));
        foamLit = mix(foamLit, frothCol, clamp(frothCrests * 1.35, 0.0, 1.0));

        float haze = 1.0 - exp(-v_lighting.z / 24000.0);
        vec3 horizon = mix(vec3(0.10, 0.12, 0.16), vec3(0.52, 0.62, 0.76), daylight);
        foamLit = mix(foamLit, horizon, haze * 0.45);
        outColor = vec4(foamLit * alpha, alpha);
        return;
    }

    // --- Kind 2: Grounded Hydrodynamic Ocean Splash Fountain ---
    if (kind > 1.5 && kind < 2.5) {
        float hNorm = v_uv.y * 0.5 + 0.5;
        float aspect = clamp(v_params.w, 1.0, 4.8);
        float flare = 0.65 + 0.45 * hNorm;
        vec2 sprayUv = vec2(v_uv.x / flare, hNorm * 2.0 * aspect * 0.76);
        float flowY = (ageNorm < 0.26) ? (-ageNorm * 5.2) : (-1.352 + (ageNorm - 0.26) * 4.4);

        vec2 warp = texture(noiseTex, sprayUv * 0.115 + vec2(0.0, flowY * 0.045) + seedOff).rg - 0.5;
        vec4 sprayTap = texture(noiseTex, (sprayUv + warp * 0.36) * 0.31 + vec2(seedOff.x, flowY * 0.14 + seedOff.y));
        float mainSpray = sprayTap.r;
        float fineMist = texture(noiseTex, (sprayUv + warp * 0.24) * 0.70 + vec2(seedOff.x * 1.6, flowY * 0.19 + seedOff.y)).r;

        float halfW = mix(0.96, 0.42, pow(hNorm, 0.82)) * (0.72 + 0.48 * mainSpray);
        float horizMask = smoothstep(halfW, halfW * 0.06, abs(v_uv.x));
        if (horizMask < 1e-3) discard;

        float crestCut = 0.70 + 0.30 * mainSpray;
        float topMask = smoothstep(crestCut, crestCut - 0.38, hNorm);
        float baseMask = smoothstep(0.0, 0.10, hNorm);
        float collapseThin = 1.0 - smoothstep(0.24, 0.92, ageNorm + hNorm * 0.30);

        float coreDensity = smoothstep(0.22, 0.74, mainSpray * 0.64 + fineMist * 0.42);
        float mistVeil = smoothstep(0.36, 0.84, fineMist) * 0.50;
        float lowerFoamBoost = mix(1.32, 0.82, hNorm);
        float fadeIn = smoothstep(0.0, 0.04, ageNorm);
        float density = horizMask * topMask * baseMask * lowerFoamBoost * (coreDensity * 0.86 + mistVeil * 0.46);
        float alpha0 = density * v_colorAlpha.a * 1.28 * fadeIn * collapseThin;
        if (alpha0 < 1e-3) discard;

        float fragDist;
        float softFade = sceneSoftFade(false, false, softRangeM, fragDist);
        if (softFade < 1e-3) discard;
        softFade *= flowInterleaveFactor(isFrontPass, fragDist);
        float alpha = clamp(alpha0 * softFade, 0.0, 0.76);
        if (alpha < 1e-3) discard;

        vec2 sn = (sprayTap.ba - 0.5) * 2.0;
        float billowLit = clamp(0.5 + sn.x * 0.45 + sn.y * 0.62, 0.0, 1.0);
        float sunTerm = clamp(v_lighting.x * 0.44 + billowLit * 0.36 + hNorm * 0.24 + fineMist * 0.16 - coreDensity * 0.12, 0.0, 1.0);
        vec3 baseShade = vec3(0.44, 0.58, 0.68) * daylight;
        vec3 sprayCrest = vec3(0.97, 0.99, 1.00) * (0.94 + 0.20 * daylight);
        vec3 rgb = mix(baseShade, sprayCrest, sunTerm);
        float haze = 1.0 - exp(-v_lighting.z / 24000.0);
        vec3 horizon = mix(vec3(0.10, 0.12, 0.16), vec3(0.52, 0.62, 0.76), daylight);
        rgb = mix(rgb, horizon, haze * 0.45);
        outColor = vec4(rgb * alpha, alpha);
        return;
    }

    // --- Kind 0 (Soft Volumetric Billowing Black Smoke Puffs) & Kind 5 (Ground Dust Plume) ---
    if (r2 > 0.9025) discard; // r > 0.95
    float r = sqrt(r2);
    // 3 L1-cached seamless Perlin-FBM + precomputed-gradient fetches replace 13 per-pixel Simplex ALU loops.
    vec2 wVec = texture(noiseTex, v_uv * 0.18 + seedOff).rg - 0.5;
    vec2 warpedUv = v_uv + wVec * ((kind < 0.5) ? 0.16 : 0.34);
    vec4 mainTap = texture(noiseTex, warpedUv * 0.36 + seedOff);
    float n = mainTap.r;
    float fineN = texture(noiseTex, warpedUv * 0.48 + seedOff * 1.9).g;

    float density;
    float strictCircle = smoothstep(0.95, 0.32, r);
    if (kind < 0.5) {
        float edgeDist = r + (n - 0.5) * 0.34 + (fineN - 0.5) * 0.12;
        float softBillow = pow(smoothstep(0.94, 0.08, edgeDist), 1.30);
        float billowTex = 0.60 + 0.55 * n + 0.18 * fineN;
        float erodeLo = mix(0.06, 0.28, ageNorm);
        density = smoothstep(erodeLo, erodeLo + 0.56, softBillow * billowTex) * strictCircle;
    } else {
        // Turbulent ragged dust billow: strong multi-octave FBM edge breakup so dust wakes never look like round bokeh discs.
        float edgeDist = r + (n - 0.5) * 0.54 + (fineN - 0.5) * 0.24;
        float radial = smoothstep(0.92, 0.08, edgeDist);
        density = smoothstep(0.14, 0.78, radial * radial * (0.38 + 1.15 * n + 0.25 * fineN)) * strictCircle;
    }
    if (density < 1e-3) discard;

    float fadeOut = 1.0 - smoothstep(0.45, 1.0, ageNorm);
    float fadeIn = smoothstep(0.0, 0.06, ageNorm + 0.015);
    float alpha0 = density * v_colorAlpha.a * fadeOut * fadeIn;
    if (alpha0 < 1e-3) discard;

    // Only surviving visible smoke fragments sample sceneDepthTex and 4-tap flowFrontTex.
    float fragDist;
    float softFade = sceneSoftFade(false, false, softRangeM, fragDist);
    if (softFade < 1e-3) discard;
    softFade *= flowInterleaveFactor(isFrontPass, fragDist);
    float maxA = (kind < 0.5) ? 0.68 : 0.72;
    float alpha = clamp(alpha0 * softFade, 0.0, maxA);
    if (alpha < 1e-3) discard;

    // Precomputed analytical billow height-field derivatives from mainTap.ba (zero extra finite-diff noise calls).
    vec2 dn = (mainTap.ba - 0.5) * 2.0;
    float ridgeLit = clamp(0.5 + (dn.x * 0.34 + dn.y * 0.48), 0.0, 1.0);
    float sunFactor = clamp(v_lighting.x * 0.52 + ridgeLit * 0.48 - density * 0.30, 0.0, 1.0);
    float skyFactor = clamp(v_lighting.y * 0.68 + 0.32 * fineN, 0.0, 1.0);
    vec3 rgb;
    if (kind < 0.5) {
        vec3 sootCore = v_colorAlpha.rgb * 0.36;
        vec3 sootRim = v_colorAlpha.rgb * 1.45 + vec3(0.022, 0.024, 0.028);
        rgb = mix(sootCore, sootRim, sunFactor * 0.62 + skyFactor * 0.38) * daylight;
    } else {
        vec3 dustShadow = v_colorAlpha.rgb * 0.48 * daylight;
        vec3 dustLit = v_colorAlpha.rgb * 1.28 * daylight;
        rgb = mix(dustShadow, dustLit, clamp(sunFactor * 0.75 + skyFactor * 0.25, 0.0, 1.0));
    }

    float haze = 1.0 - exp(-v_lighting.z / 24000.0);
    vec3 horizon = mix(vec3(0.10, 0.12, 0.16), vec3(0.52, 0.62, 0.76), daylight);
    rgb = mix(rgb, horizon, haze * 0.50);

    outColor = vec4(rgb * alpha, alpha);
}
