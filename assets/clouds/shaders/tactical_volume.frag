#version 450

// VIS-M14 3-D Depth-Tested Tactical & EMSO Overlay Fragment Shader (v4 - Precision Hierarchy & Dusk/Cloud Clarity).
// Fixes all 5 visual precision issues:
//   1. Screen-space analytic pixel-distance AA for all Style 4 & Style 6 lines (zero sub-pixel dropout / fake dashing).
//   2. Physical meter-based apex clearance (8..40 m instead of 1.3..1.9 km rNorm fades) + Style 8 3-D Radar Scan Blade
//      so near-field lines and scan beams stay unmistakably visible in level behind-aircraft Chase views.
//   3. Full near-zone 3-D volume shading (walls, floor, cones) right up to the nose with 2/5/10 km spatial ribs.
//   4. Perceptual background luminance + chromatic-conflict adaptation (detects both bright white clouds AND warm
//      orange/crimson dusk skies so red/amber/gold overlays never wash out).
//   5. Clear 5-tier line hierarchy (Grid -> Structural -> Boundary -> Critical -> CriticalFlow) + distinct
//      outer-gimbal vs. inner-IFOV seeker shells and hatched jammed blind zones.

layout(std140, set = 0, binding = 1) uniform TacticalFrame {
    vec4 projDepth; // x = p22, y = p32, z = 1/width, w = 1/height
    vec4 timeMeta;  // x = simTime, y = wallTime, z = daylight, w = cloudBaseM
    vec4 upDir;     // xyz = localUp(eyeEcef), w = camAltM
    vec4 keyLight;  // xyz = sculptural 3/4 directional key light (ECEF), w = tacviewMode (0/1)
} frame;

layout(set = 0, binding = 2) uniform sampler2D sceneDepthTex;
layout(set = 0, binding = 3) uniform sampler2D sceneColourTex;
layout(set = 0, binding = 4) uniform sampler2D vehicleDepthTex;

layout(location = 0) in vec4 v_posR;
layout(location = 1) in vec4 v_normU;
layout(location = 2) in vec4 v_color;
layout(location = 3) in vec4 v_params;
layout(location = 4) in float v_halfQuadPx;

layout(location = 0) out vec4 outColor;

float linearDepth(float z) {
    return frame.projDepth.y / max(z - frame.projDepth.x, 1e-7);
}

// Anti-aliased procedural line on a surface with automatic Nyquist moire suppression.
float aaLine(float val, float halfWidthPx) {
    float fw = max(fwidth(val), 1e-5);
    return 1.0 - smoothstep(0.0, fw * halfWidthPx, abs(val));
}

// Must stay matched with tactical_volume.vert::lineProfilePx().
vec2 lineProfilePx(float style, float role) {
    if (style > 3.5 && style < 4.5) {
        return vec2(1.40, 0.90);
    }
    if (role >= 3.5) return vec2(2.10, 1.15); // Tier 4: Critical active beam / lock (flowing)
    if (role >= 2.5) return vec2(1.85, 1.05); // Tier 3: Critical boundary (Burn-Through / NEZ)
    if (role >= 1.5) return vec2(1.30, 0.85); // Tier 2: Primary envelope boundary / Inner IFOV
    if (role >= 0.5) return vec2(0.95, 0.70); // Tier 1: Secondary structural cage / Outer gimbal
    return vec2(0.72, 0.55);                  // Tier 0: Fine internal scale grid
}

// Dark-haloed precision stroke on 3-D surfaces (Style 0/1/2/3/5), scaled by DPI and contrastNeed.
void addFramedStroke(inout vec3 col, inout float alpha, float distField,
                     float corePx, float haloPx, vec3 lineCol, float lineAlpha,
                     float contrastNeed, float dpiScale) {
    float cPx = corePx * dpiScale * mix(1.0, 1.06, contrastNeed);
    // Keep halo tight around core (never a bulky black outline)
    float hPx = (corePx + (haloPx - corePx) * 0.62) * dpiScale * mix(0.92, 1.08, contrastNeed);
    vec3 rimCol = mix(vec3(0.015, 0.028, 0.055), lineCol * 0.18, 0.42);
    float halo = aaLine(distField, hPx);
    if (halo > 0.005) {
        float casingA = halo * lineAlpha * mix(0.48, 0.80, contrastNeed);
        col = mix(col, rimCol, clamp(casingA, 0.0, 0.88));
        alpha = max(alpha, casingA);
    }
    float core = aaLine(distField, cPx);
    if (core > 0.005) {
        col = mix(col, lineCol, clamp(core, 0.0, 1.0));
        alpha = max(alpha, core * clamp(lineAlpha * mix(1.0, 1.12, contrastNeed), 0.0, 0.99));
    }
}

// Smooth anti-aliased dashed pattern along rNorm (avoids harsh discard aliasing and far-field sparkle).
float smoothDash(float rNorm, float freq, float duty) {
    float phase = rNorm * freq;
    float fw = fwidth(phase);
    // When dashes compress below ~2.5 px per cycle, fade gracefully to a continuous quiet line instead of moire.
    float moireBlend = smoothstep(0.28, 0.55, fw);
    float f = fract(phase);
    float aa = clamp(fw * 1.15, 0.015, 0.22);
    float on0 = smoothstep(0.0, aa, f);
    float on1 = 1.0 - smoothstep(duty - aa, duty + aa, f);
    float dash = clamp(on0 * on1, 0.0, 1.0);
    return mix(dash, duty * 0.85, moireBlend);
}

void main() {
    float style = v_params.x;
    float aux1 = v_params.y;
    float aux2 = v_params.z;
    float scaleM = v_params.w;
    float rNorm = clamp(v_posR.w, 0.0, 1.0);
    float uCoord = v_normU.w;

    // -------------------------------------------------------------------------
    // Style 9: Solid 3-D Hardware (Aerial Refueling Boom, V-Ruddervators,
    //   Flexible Hose, MA-2 Basket, Receiver Probe & Flush UARRSI Door).
    //   Rendered in a dedicated opaque hardware reverse-Z pass (depthTest=ON,
    //   depthWrite=ON, GREATER_OR_EQUAL, blend=OFF) directly against the live
    //   scene+aircraft depth buffer: ZERO painter's-order Z inversion, ZERO
    //   15 cm aircraft-occlusion fudge, and zero redundant depth texelFetches!
    // -------------------------------------------------------------------------
    if (style >= 8.5) {
        vec3 baseCol = v_color.rgb;
        vec3 viewDir = normalize(-v_posR.xyz);
        vec3 nrm = normalize(v_normU.xyz + vec3(1e-7));
        float facing = dot(nrm, viewDir);
        vec3 surfN = (facing >= 0.0) ? nrm : -nrm;
        vec3 upAxis = normalize(frame.upDir.xyz + vec3(0.0, 0.0, 1e-6));
        vec3 keyDir = normalize(frame.keyLight.xyz + vec3(0.0, 0.0, 1e-6));

        float daylight = clamp(frame.timeMeta.z, 0.18, 1.0);
        float nDotL = max(dot(surfN, keyDir), 0.0);
        float hemi = 0.5 + 0.5 * dot(surfN, upAxis);
        vec3 skyAmb = mix(vec3(0.18, 0.21, 0.26), vec3(0.42, 0.50, 0.62), hemi);
        vec3 halfVec = normalize(keyDir + viewDir);
        float specPow = mix(14.0, 56.0, clamp(aux2, 0.0, 1.0));
        float spec = pow(max(dot(surfN, halfVec), 0.0), specPow) * mix(0.18, 0.85, clamp(aux2, 0.0, 1.0));
        float rim = pow(clamp(1.0 - abs(dot(surfN, viewDir)), 0.0, 1.0), 2.5);

        if (aux1 > 0.5 && aux1 < 1.5) {
            float pulse = 1.0;
            if (aux2 > 0.1) {
                float wave = 0.5 + 0.5 * sin(frame.timeMeta.y * aux2 * 6.2831853);
                pulse = (aux2 > 3.0) ? mix(0.22, 1.35, step(0.42, wave)) : mix(0.74, 1.18, wave);
            }
            vec3 hotCore = mix(baseCol, vec3(1.0, 0.99, 0.95), 0.36 + 0.28 * abs(dot(surfN, viewDir)));
            vec3 col = clamp(hotCore * pulse + baseCol * rim * 0.45, 0.0, 1.5);
            outColor = vec4(col, 1.0);
            return;
        }

        vec3 lit = baseCol * (skyAmb * (0.48 + 0.32 * daylight) + vec3(0.95, 0.93, 0.88) * nDotL * (0.68 + 0.35 * daylight))
                 + vec3(0.95, 0.97, 1.0) * spec * (0.45 + 0.55 * daylight)
                 + baseCol * rim * 0.14;
        if (aux1 >= 1.5) {
            float flowSpeed = max(aux2, 0.6);
            float flowWave = pow(0.5 + 0.5 * sin((rNorm * 8.0 - frame.timeMeta.y * flowSpeed * 2.2) * 6.2831853), 5.0);
            lit = mix(lit, vec3(0.16, 1.00, 0.54) * 1.15, flowWave * 0.62);
        }
        outColor = vec4(lit, 1.0);
        return;
    }

    float screenH = max(1.0 / max(frame.projDepth.w, 1e-6), 720.0);
    float dpiScale = clamp(screenH / 1440.0, 0.90, 2.00);

    vec2 screenUv = gl_FragCoord.xy * frame.projDepth.zw;
    ivec2 px = ivec2(gl_FragCoord.xy);
    ivec2 sdSize = textureSize(sceneDepthTex, 0);
    ivec2 scSize = textureSize(sceneColourTex, 0);
    ivec2 vdSize = textureSize(vehicleDepthTex, 0);
    float sceneZ = texelFetch(sceneDepthTex, clamp(px, ivec2(0), sdSize - 1), 0).r;
    float vehZ = texelFetch(vehicleDepthTex, clamp(ivec2(screenUv * vec2(vdSize)), ivec2(0), vdSize - 1), 0).r;
    vec3 bgCol = texelFetch(sceneColourTex, clamp(px, ivec2(0), scSize - 1), 0).rgb;
    float bgLuma = dot(bgCol, vec3(0.299, 0.587, 0.114));
    float brightBg = smoothstep(0.18, 0.62, bgLuma);

    // Chromatic-conflict & dusk-sky interference detector:
    // Ensures red/amber/gold tactical strokes and fills stay sharp over warm sunset/dusk clouds too!
    vec3 baseCol = v_color.rgb;
    float isTacview = clamp(frame.keyLight.w, 0.0, 1.0);
    // 3-tier Tacview luminance hierarchy (Realistic stays strictly 1.0x):
    //   Earth environment = -5/10 sRGB (~0.22 linear), 3-D tactical layers = -3/10 sRGB (~0.46 linear),
    //   3-D entities (aircraft/missiles) = 1.00x unchanged so entities separate cleanly without inflating missiles!
    bool isThinLineStyle = (style > 3.5 && style < 4.5) || (style > 5.5 && style < 6.5);
    float tacviewAlphaMul = mix(1.0, isThinLineStyle ? 0.85 : 0.42, isTacview);
    float tacviewLumaMul = mix(1.0, 0.46, isTacview);
    float baseAlpha = v_color.a * tacviewAlphaMul;
    float bgMax = max(max(bgCol.r, bgCol.g), bgCol.b);
    float bgMin = min(min(bgCol.r, bgCol.g), bgCol.b);
    float bgSat = (bgMax > 1e-4) ? ((bgMax - bgMin) / bgMax) : 0.0;
    vec3 bgDir = bgCol / max(length(bgCol), 0.05);
    vec3 fgDir = baseCol / max(length(baseCol), 0.05);
    float chromaConflict = smoothstep(0.62, 0.94, dot(bgDir, fgDir)) * smoothstep(0.08, 0.32, bgSat);
    float contrastNeed = clamp(max(brightBg, chromaConflict * 0.98), 0.0, 1.0);

    float fragDist = linearDepth(gl_FragCoord.z);
    // 1. Exact solid aircraft/missile occlusion (zero clouds in vehicleDepthTex).
    float vehDist = (vehZ > 1e-7) ? linearDepth(vehZ) : 1.0e8;
    if (vehDist < fragDist - 0.15) discard;

    // 2. Terrain occlusion ONLY: volumetric clouds above cloudBaseM never punch holes in tactical overlays.
    vec3 upAxis = normalize(frame.upDir.xyz + vec3(0.0, 0.0, 1e-6));
    float camAltM = frame.upDir.w;
    float cloudBaseM = max(frame.timeMeta.w, 400.0);
    vec3 rayDir = normalize(v_posR.xyz);
    float fragAltM = camAltM + dot(v_posR.xyz, upAxis) + dot(v_posR.xyz, v_posR.xyz) * (0.5 / 6371000.0);
    if (fragAltM < -80.0) discard;

    float sceneDist = (sceneZ > 1e-7) ? linearDepth(sceneZ) : 1.0e8;
    float softClip = 1.0;
    if (sceneDist < fragDist) {
        float hitAltM = camAltM + dot(rayDir, upAxis) * sceneDist + (sceneDist * sceneDist) * (0.5 / 6371000.0);
        bool isCloudDepth = (hitAltM > cloudBaseM - 220.0) && (bgLuma > 0.18 || hitAltM > 3800.0);
        if (!isCloudDepth) {
            discard;
        }
    } else if (sceneDist < 1.0e7) {
        float hitAltM = camAltM + dot(rayDir, upAxis) * sceneDist + (sceneDist * sceneDist) * (0.5 / 6371000.0);
        bool isCloudDepth = (hitAltM > cloudBaseM - 220.0) && (bgLuma > 0.18 || hitAltM > 3800.0);
        if (!isCloudDepth) {
            softClip = smoothstep(0.0, clamp(fragDist * 0.002, 2.0, 18.0), sceneDist - fragDist);
        }
    }

    vec3 viewDir = normalize(-v_posR.xyz);
    vec3 nrm = normalize(v_normU.xyz + vec3(1e-7));
    float facing = dot(nrm, viewDir);
    float ndv = abs(facing);
    float fresnel = pow(clamp(1.0 - ndv, 0.0, 1.0), 1.7);
    float grazingBoost = mix(1.0, 1.45, pow(clamp(1.0 - ndv, 0.0, 1.0), 1.5));

    vec3 keyDir = normalize(frame.keyLight.xyz + vec3(0.0, 0.0, 1e-6));
    float worldUpDot = dot(nrm, upAxis);
    float keyDot = dot(nrm, keyDir);
    float sideLight = smoothstep(-0.72, 0.72, keyDot);
    float sideShadow = 1.0 - sideLight;
    float terminator = exp(-pow((keyDot + 0.18) / 0.26, 2.0));
    float bounceLift = smoothstep(-0.35, -0.98, keyDot) * 0.12;

    // Preserve vivid, deeply saturated tactical chroma against bright clouds & warm dusk skies.
    // Over bright clouds, deepen chroma (avoid pale pastel washout); over chromatic-conflict dusk, push contrast.
    vec3 deepSaturated = clamp(pow(max(baseCol, vec3(0.001)), vec3(1.22)) * 1.12 - vec3(0.03), 0.0, 1.0);
    vec3 vividCol = mix(baseCol, deepSaturated, contrastNeed * 0.78);
    vec3 shadowTint = mix(vec3(0.012, 0.022, 0.050), vividCol * 0.22, 0.34);
    vec3 midTint    = mix(vec3(0.12, 0.16, 0.24), vividCol, mix(0.78, 0.94, contrastNeed));
    vec3 litTint    = mix(vividCol, vec3(0.97, 0.99, 1.0), mix(0.32, 0.10, contrastNeed));
    float bgAlphaBoost = mix(1.0, 1.52, contrastNeed);

    // -------------------------------------------------------------------------
    // Style 0: Radar Tactical Sector Mid-Plane Deck (Focused Aircraft Only)
    //   Seamless radome-tip clearance (4.5..9.5 m; vehicleDepthTex masks fuselage cleanly!),
    //   crisp near-field 0.25/0.75/1/2.5/5/10 km scale arcs with Nyquist moire fade, vivid beam
    //   footprint, and hatched cool-slate jammed blind zone behind gold burn-through arc.
    // -------------------------------------------------------------------------
    if (style < 0.5) {
        float burnFrac = clamp(aux1, 0.04, 1.0);
        bool isJammed = (burnFrac < 0.985);
        bool inBlindZone = isJammed && (rNorm > burnFrac);
        float rMeters = rNorm * max(scaleM, 100.0);
        float apexFade = mix(smoothstep(4.2, 9.5, rMeters), smoothstep(16.0, 46.0, rMeters), isTacview);

        float rangeKm = rMeters * 1e-3;
        // True-distance harmonic range rings (50 km major + 10 km minor + 5 km close) with smooth
        // Nyquist fwidth anti-aliasing: zero scale jumps across curved AESA lobes from 10 km to 650 km!
        float ring50Dist = fract(rangeKm / 50.0 + 0.5) - 0.5;
        float ring50Alias = 1.0 - smoothstep(0.24, 0.48, fwidth(rangeKm / 50.0));
        float ring10Dist = fract(rangeKm / 10.0 + 0.5) - 0.5;
        float ring10Alias = 1.0 - smoothstep(0.22, 0.44, fwidth(rangeKm / 10.0));
        float ring5Dist = fract(rangeKm / 5.0 + 0.5) - 0.5;
        float ring5Alias = (1.0 - smoothstep(0.20, 0.40, fwidth(rangeKm / 5.0))) * (1.0 - smoothstep(28.0, 38.0, rangeKm));
        // Near-field spatial scale ticks (0.25 km, 0.75 km, 1.5 km, 2.5 km) so level Chase reads depth right off the nose
        float nearRingA = min(abs(rangeKm - 0.25), abs(rangeKm - 0.75));
        float nearRingB = min(abs(rangeKm - 1.50), abs(rangeKm - 2.50));
        float nearArc = min(nearRingA, nearRingB);
        float centerAzDist = abs(uCoord);

        // Grounded translucent deck shading (clearly visible right from radome tip in Chase & Orbit)
        float topShade = mix(0.56, 0.96, 0.5 + 0.5 * clamp(facing, -1.0, 1.0));
        float edgeShade = mix(1.0, 0.70, pow(abs(uCoord), 2.2));
        vec3 col = mix(shadowTint, vividCol, topShade * edgeShade);
        float alpha = (0.125 + 0.048 * pow(abs(uCoord), 2.2) + fresnel * 0.055) * bgAlphaBoost * apexFade;

        if (!inBlindZone) {
            // Subtle near-field 0.25/0.75/1.5/2.5 km arcs + harmonic 5/10/50 km true-distance arcs
            float nearMask = smoothstep(0.08, 0.16, rangeKm) * (1.0 - smoothstep(3.2, 4.0, rangeKm));
            addFramedStroke(col, alpha, nearArc, 0.85, 1.7, mix(vividCol, vec3(0.95, 0.99, 1.0), mix(0.22, 0.06, contrastNeed)),
                            0.52 * nearMask * apexFade, contrastNeed, dpiScale);

            vec3 ringTint = mix(vividCol, vec3(0.92, 0.98, 1.0), mix(0.30, 0.12, contrastNeed));
            float ring5Mask = smoothstep(3.5, 4.8, rangeKm) * ring5Alias;
            addFramedStroke(col, alpha, ring5Dist, 0.88, 1.8, ringTint,
                            clamp(0.42 * grazingBoost, 0.0, 0.72) * ring5Mask * apexFade, contrastNeed, dpiScale);
            float ring10Mask = smoothstep(7.5, 9.5, rangeKm) * ring10Alias;
            addFramedStroke(col, alpha, ring10Dist, 1.02, 2.1, ringTint,
                            clamp(0.52 * grazingBoost, 0.0, 0.82) * ring10Mask * apexFade, contrastNeed, dpiScale);
            float ring50Mask = smoothstep(35.0, 46.0, rangeKm) * ring50Alias;
            addFramedStroke(col, alpha, ring50Dist, 1.35, 2.7, mix(vividCol, vec3(0.96, 0.99, 1.0), mix(0.36, 0.16, contrastNeed)),
                            clamp(0.72 * grazingBoost, 0.0, 0.94) * ring50Mask * apexFade, contrastNeed, dpiScale);
            addFramedStroke(col, alpha, centerAzDist, 0.90, 1.9, vividCol, 0.34 * apexFade, contrastNeed, dpiScale);

            // Tier 2 primary sector edges & far edge (when unjammed)
            addFramedStroke(col, alpha, 1.0 - abs(uCoord), 1.90, 3.8, mix(vividCol, vec3(0.96, 0.99, 1.0), mix(0.28, 0.10, contrastNeed)),
                            clamp(0.94 * grazingBoost, 0.0, 0.98) * apexFade, contrastNeed, dpiScale);
            if (!isJammed) {
                addFramedStroke(col, alpha, 1.0 - rNorm, 2.05, 4.1, mix(vividCol, vec3(0.96, 0.99, 1.0), mix(0.32, 0.12, contrastNeed)),
                                clamp(0.96 * grazingBoost, 0.0, 0.99) * apexFade, contrastNeed, dpiScale);
            }

            // Luminous Tier 4 live radar beam sweep footprint on the deck (paired with 3-D Style 8 blade + Style 6 ray!)
            float beamDist = abs(uCoord - aux2);
            float beamGlow = exp(-pow(beamDist / max(0.055, fwidth(uCoord) * 4.0), 2.0));
            vec3 beamHot = mix(vividCol, vec3(1.0, 1.0, 0.96), 0.72);
            col = mix(col, beamHot, beamGlow * 0.45 * apexFade);
            alpha = max(alpha, beamGlow * 0.34 * bgAlphaBoost * apexFade);
            addFramedStroke(col, alpha, beamDist, 1.95, 3.8, beamHot, 0.96 * apexFade, contrastNeed, dpiScale);
        } else {
            // Jammed blind zone: distinct cool-slate diagonal caution hatching + smooth anti-aliased dashed border
            float normOut = clamp((rNorm - burnFrac) / max(1.0 - burnFrac, 0.06), 0.0, 1.0);
            float fadeOut = mix(1.0, 0.38, normOut);
            float hatchCoord = (rangeKm * 0.65) + uCoord * 6.0;
            float hatchAlias = 1.0 - smoothstep(0.25, 0.50, fwidth(hatchCoord));
            float hatch = aaLine(fract(hatchCoord) - 0.5, 1.05 * dpiScale) * hatchAlias;
            col = mix(vec3(0.28, 0.34, 0.46), vec3(0.14, 0.20, 0.30), contrastNeed * 0.55);
            col = mix(col, vec3(0.76, 0.82, 0.92), hatch * 0.35);
            alpha = (0.052 + hatch * 0.055) * bgAlphaBoost * fadeOut * apexFade;
            float dashSide = smoothDash(rNorm, 18.0, 0.55);
            float dashArc = smoothDash(uCoord * 0.5 + 0.5, 14.0, 0.55);
            addFramedStroke(col, alpha, 1.0 - abs(uCoord), 1.30, 2.7, vec3(0.74, 0.80, 0.90), 0.66 * dashSide * fadeOut * apexFade, contrastNeed, dpiScale);
            addFramedStroke(col, alpha, 1.0 - rNorm, 1.30, 2.7, vec3(0.74, 0.80, 0.90), 0.66 * dashArc * fadeOut * apexFade, contrastNeed, dpiScale);
        }

        // Unmistakable Tier 3 Gold Burn-Through arc boundary
        if (isJammed) {
            addFramedStroke(col, alpha, rNorm - burnFrac, 2.45, 4.9, vec3(1.00, 0.82, 0.18), 0.99 * apexFade, contrastNeed, dpiScale);
        }

        alpha = clamp(alpha * baseAlpha * softClip, 0.0, 0.95);
        if (alpha < 0.004) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // -------------------------------------------------------------------------
    // Style 1: Seeker & EA Jamming 3-D Cone
    //   aux1 = 0.0: Outer gimbal cage / EA jammer cone (quiet airy structural shell)
    //   aux1 = 1.0: Inner live-slewed seeker IFOV beam cone (distinct richer luminous core!)
    //   Uses physical meter clearance (1.5..10 m for missiles) so near-nose shading never vanishes!
    // -------------------------------------------------------------------------
    if (style < 1.5) {
        bool isInnerIfov = (aux1 > 0.5 && aux1 < 1.5);
        float faceWeight = mix(0.36, 1.0, smoothstep(-0.18, 0.18, facing));
        float rMeters = rNorm * max(scaleM, 50.0);
        float apexFade = (scaleM < 8500.0) ? smoothstep(1.2, 4.5, rMeters) : smoothstep(4.5, 12.0, rMeters);
        float farFade = mix(1.0, isInnerIfov ? 0.74 : 0.58, pow(rNorm, 1.25));
        float env = apexFade * farFade * softClip * faceWeight;

        vec3 coneLit = mix(vividCol, vec3(1.0, 0.98, 0.92), mix(isInnerIfov ? 0.46 : 0.34, 0.16, contrastNeed));
        vec3 col = (sideLight >= 0.5)
            ? mix(midTint, coneLit, (sideLight - 0.5) * 2.0)
            : mix(shadowTint, midTint, sideLight * 2.0);
        col = mix(col, shadowTint * 0.86, terminator * 0.36);
        col = mix(col, midTint, bounceLift);

        float fillBase = isInnerIfov ? 0.092 : 0.044;
        float shadowGain = isInnerIfov ? 0.125 : 0.095;
        float rimGain = isInnerIfov ? mix(0.30, 0.42, sideShadow) : mix(0.20, 0.30, sideShadow);
        float alpha = (fillBase + sideShadow * shadowGain + terminator * 0.036 + fresnel * rimGain) * bgAlphaBoost * env;

        // Distinct contour rings: outer gimbal has 3 fine rings; inner IFOV has brighter far aperture rim + mid ring
        float ring33 = abs(rNorm - 0.333);
        float ring66 = abs(rNorm - 0.666);
        float ringEnd = 1.0 - rNorm;
        float nearestRing = isInnerIfov ? min(abs(rNorm - 0.5), ringEnd) : min(min(ring33, ring66), ringEnd);
        vec3 ringCol = mix(vividCol, vec3(1.0, 0.97, 0.90), mix(isInnerIfov ? 0.44 : 0.24, 0.14, contrastNeed));
        addFramedStroke(col, alpha, nearestRing, isInnerIfov ? 1.65 : 1.15, isInnerIfov ? 3.4 : 2.4,
                        ringCol, (isInnerIfov ? 0.90 : 0.68) * env, contrastNeed, dpiScale);

        alpha = clamp(alpha * baseAlpha, 0.0, isInnerIfov ? 0.88 : 0.80);
        if (alpha < 0.004) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // -------------------------------------------------------------------------
    // Style 2: ESM / RWR 3-D FIM CRLB Uncertainty Ellipsoid
    // -------------------------------------------------------------------------
    if (style < 2.5) {
        float faceWeight = mix(0.32, 1.0, smoothstep(-0.15, 0.15, facing));
        vec3 ellLit = mix(vividCol, vec3(1.0, 0.99, 0.94), mix(0.42, 0.16, contrastNeed));
        vec3 col = (sideLight >= 0.5)
            ? mix(midTint, ellLit, (sideLight - 0.5) * 2.0)
            : mix(shadowTint, midTint, sideLight * 2.0);
        col = mix(col, shadowTint * 0.85, terminator * 0.40);
        col = mix(col, midTint, bounceLift);
        float alpha = (0.078 + sideShadow * 0.115 + terminator * 0.044 + fresnel * 0.28) * bgAlphaBoost * faceWeight;
        float eqDist = abs(rNorm - 0.5);
        float merDist = abs(fract((uCoord * 0.5 + 0.5) * 2.0 + 0.5) - 0.5);
        addFramedStroke(col, alpha, eqDist, 1.70, 3.4, mix(vividCol, vec3(1.0, 0.96, 0.80), 0.35), 0.86 * faceWeight, contrastNeed, dpiScale);
        addFramedStroke(col, alpha, merDist, 1.10, 2.3, vividCol, 0.52 * faceWeight, contrastNeed, dpiScale);
        alpha = clamp(alpha * softClip * baseAlpha, 0.0, 0.88);
        if (alpha < 0.004) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // -------------------------------------------------------------------------
    // Style 3: 5-D Weapon DLZ / WEZ Horizontal Ruler Fan
    //   aux1: 0 = R_max amber, 1 = NEZ emerald (enriched highlight), 2 = R_min crimson (caution hatch)
    // -------------------------------------------------------------------------
    if (style < 3.5) {
        bool isNez = (aux1 > 0.5 && aux1 < 1.5);
        bool isRmin = (aux1 >= 1.5);
        float fillBase = isNez ? 0.205 : (isRmin ? 0.190 : 0.092);
        float topShade = mix(0.56, 0.96, 0.5 + 0.5 * clamp(facing, -1.0, 1.0));
        float edgeShade = mix(1.0, 0.70, pow(abs(uCoord), 2.4));
        vec3 col = mix(shadowTint, vividCol, topShade * edgeShade);
        float alpha = (fillBase + 0.042 * pow(abs(uCoord), 2.4) + fresnel * 0.04) * bgAlphaBoost;

        if (isRmin) {
            // Subtle diagonal keep-out hatch inside Rmin band
            float hCoord = rNorm * 8.0 + uCoord * 4.0;
            float hAlias = 1.0 - smoothstep(0.25, 0.50, fwidth(hCoord));
            float hLine = aaLine(fract(hCoord) - 0.5, 1.05 * dpiScale) * hAlias;
            col = mix(col, vec3(1.0, 0.55, 0.52), hLine * 0.32);
            alpha += hLine * 0.06 * bgAlphaBoost;
        } else if (isNez) {
            // Crisp central range-gate ruler tick inside NEZ
            float midTick = aaLine(abs(uCoord), 1.0 * dpiScale);
            col = mix(col, vec3(0.82, 1.0, 0.90), midTick * 0.24);
        }

        float rimR = min(1.0 - rNorm, rNorm);
        float rimAz = 1.0 - abs(uCoord);
        vec3 borderCol = mix(vividCol, vec3(0.96, 1.0, 0.96), mix(isNez ? 0.36 : 0.24, 0.12, contrastNeed));
        addFramedStroke(col, alpha, min(rimR, rimAz), isNez ? 2.0 : 1.65, isNez ? 4.0 : 3.4, borderCol, 0.94, contrastNeed, dpiScale);
        alpha = clamp(alpha * softClip * baseAlpha, 0.0, 0.92);
        if (alpha < 0.004) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // -------------------------------------------------------------------------
    // Style 4: Link 16 / C2 / Mode 5 Clean Screen-Space AA Arc
    // -------------------------------------------------------------------------
    if (style < 4.5) {
        float ends = smoothstep(0.0, 0.02, rNorm) * smoothstep(1.0, 0.98, rNorm);
        vec2 prof = lineProfilePx(style, 2.0) * dpiScale;
        float corePx = prof.x * mix(1.0, 1.06, contrastNeed);
        float haloPx = prof.y * mix(0.88, 1.08, contrastNeed);
        float halfQuad = max(v_halfQuadPx, corePx + haloPx + 1.0);
        float distPx = abs(uCoord) * halfQuad;

        float haloMask = 1.0 - smoothstep(corePx + haloPx - 0.65, corePx + haloPx + 0.65, distPx);
        float coreMask = 1.0 - smoothstep(corePx - 0.60, corePx + 0.60, distPx);
        float hotCenter = 1.0 - smoothstep(0.0, max(corePx * 0.45, 0.5), distPx);

        // Subtle restrained directional flow pulse along active datalink/C2 arc
        float flow = 0.88 + 0.12 * sin((rNorm * 10.0 - frame.timeMeta.y * 3.5) * 6.2831853);
        vec3 lineCol = mix(vividCol, vec3(0.98, 1.0, 0.99), mix(0.18, 0.04, contrastNeed) + hotCenter * mix(0.24, 0.08, contrastNeed));
        vec3 rimCol = mix(vec3(0.015, 0.028, 0.055), vividCol * 0.18, 0.44);

        float casingA = haloMask * mix(0.54, 0.84, contrastNeed) * ends;
        float coreA = coreMask * flow * ends;
        vec3 col = mix(rimCol, lineCol, coreMask);
        float alpha = clamp(max(casingA, coreA) * softClip * baseAlpha, 0.0, 0.96);
        if (alpha < 0.004) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // -------------------------------------------------------------------------
    // Style 5: SAR Spotlight / Weather Radar Swath Footprint
    // -------------------------------------------------------------------------
    if (style < 5.5) {
        float frameDist = min(1.0 - abs(uCoord), min(1.0 - rNorm, rNorm));
        if (aux1 > 0.5) {
            float rad = length(vec2(uCoord, (rNorm - 0.5) * 2.0));
            float cell = smoothstep(1.0, 0.20, rad);
            vec3 col = mix(shadowTint, vividCol, mix(0.55, 0.98, cell));
            float alpha = 0.26 * cell * bgAlphaBoost;
            addFramedStroke(col, alpha, frameDist, 1.55, 3.1, vividCol, 0.76, contrastNeed, dpiScale);
            alpha = clamp(alpha * softClip * baseAlpha, 0.0, 0.78);
            if (alpha < 0.004) discard;
            outColor = vec4(col * tacviewLumaMul, alpha);
            return;
        }
        vec3 col = mix(shadowTint, vividCol, mix(0.68, 0.95, 1.0 - 0.5 * abs(uCoord)));
        float alpha = 0.115 * bgAlphaBoost;
        addFramedStroke(col, alpha, frameDist, 1.85, 3.7, mix(vividCol, vec3(0.92, 1.0, 1.0), 0.25), 0.92, contrastNeed, dpiScale);
        alpha = clamp(alpha * softClip * baseAlpha, 0.0, 0.90);
        if (alpha < 0.004) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // -------------------------------------------------------------------------
    // Style 6: Exact Screen-Space Anti-Aliased 3-D Line / Rail / Beam / Ring
    //   aux1 = dash frequency (0 = solid; >0 = smooth anti-aliased dashes)
    //   aux2 = semantic LineRole (0=Grid, 1=Structural, 2=Boundary, 3=Critical, 4=CriticalFlow)
    //   ZERO sub-pixel dropout, ZERO fwidth tearing, razor-sharp 5-tier visual hierarchy!
    // -------------------------------------------------------------------------
    if (style < 6.5) {
        float role = aux2;
        float dashMask = 1.0;
        if (aux1 > 0.5) {
            dashMask = smoothDash(rNorm, aux1, 0.56);
            if (dashMask < 0.02) discard;
        }

        vec2 prof = lineProfilePx(style, role) * dpiScale;
        float corePx = prof.x * mix(1.0, 1.06, contrastNeed);
        float haloPx = prof.y * mix(0.88, 1.08, contrastNeed);
        float halfQuad = max(v_halfQuadPx, corePx + haloPx + 1.0);
        float distPx = abs(uCoord) * halfQuad;

        float haloMask = 1.0 - smoothstep(corePx + haloPx - 0.65, corePx + haloPx + 0.65, distPx);
        float coreMask = 1.0 - smoothstep(corePx - 0.60, corePx + 0.60, distPx);
        float hotCenter = 1.0 - smoothstep(0.0, max(corePx * 0.45, 0.50), distPx);

        // Sleek 5-tier visual hierarchy:
        //   Tier 4 (CriticalFlow): glowing active beam with luminous white-hot center pulse
        //   Tier 3 (Critical): bold deeply saturated gate/arch with subtle bright ridge
        //   Tier 2 (Boundary): crisp richly colored tactical border (never washed-out pastel!)
        //   Tier 1 (Structural) / Tier 0 (Grid): clean refined architectural guide lines
        float flowBoost = 0.0;
        if (role >= 3.5) {
            float wave = pow(0.5 + 0.5 * sin((rNorm * 14.0 - frame.timeMeta.y * 4.2) * 6.2831853), 4.0);
            flowBoost = wave * 0.48;
        }
        float brightCoreScale = mix(1.0, 0.35, contrastNeed);
        float whiteMix = (role >= 3.5) ? (0.16 * brightCoreScale + hotCenter * (0.48 + flowBoost))
                       : (role >= 2.5) ? (0.12 * brightCoreScale + hotCenter * 0.24 * mix(1.0, 0.55, contrastNeed))
                       : (role >= 1.5) ? (0.08 * brightCoreScale + hotCenter * 0.10 * brightCoreScale)
                                       : (0.04 * brightCoreScale);
        vec3 lineCol = mix(vividCol, vec3(1.0, 0.99, 0.96), clamp(whiteMix, 0.0, 0.88));
        vec3 rimCol = mix(vec3(0.015, 0.028, 0.055), vividCol * 0.16, 0.45);

        float casingStrength = mix(0.52, 0.84, contrastNeed);
        if (role < 0.5) casingStrength *= 0.65;
        else if (role < 1.5) casingStrength *= 0.82;
        float casingA = haloMask * casingStrength;
        float coreA = coreMask * mix(0.95, 1.0, contrastNeed);
        vec3 col = mix(rimCol, lineCol, coreMask);
        float alpha = clamp(max(casingA, coreA) * dashMask * softClip * baseAlpha, 0.0, 0.98);
        if (alpha < 0.004) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // -------------------------------------------------------------------------
    // Style 7: Translucent 3-D Volumetric Shade Wall / Cap / Gate Curtain
    //   Seamless radome-tip clearance (4.5..11 m; vehicleDepthTex masks fuselage cleanly!)
    //   so foreground shadows and vertical 3-D walls emerge directly from the nose in Chase view!
    // -------------------------------------------------------------------------
    if (style < 7.5) {
        float wallKind = aux2;
        float backDamp = (facing >= 0.0) ? 1.0 : 0.80;

        if (wallKind < 0.75) {
            float burnFrac = clamp(aux1, 0.04, 1.0);
            bool isJammed = (burnFrac < 0.985);
            bool inBlindZone = isJammed && (rNorm > burnFrac);
            float rMeters = rNorm * max(scaleM, 100.0);
            float apexFade = smoothstep(4.2, 11.0, rMeters);
            float farTaper = mix(1.0, 0.80, rNorm);
            bool isRoof = (wallKind >= 0.25);

            vec3 col;
            float alpha;
            if (!inBlindZone) {
                if (!isRoof) {
                    float vFrac = clamp(uCoord * 0.5 + 0.5, 0.0, 1.0);
                    float lowerDepth = pow(clamp(1.0 - vFrac, 0.0, 1.0), 1.40);
                    float midCrease = exp(-abs(uCoord) * 5.5);
                    float railRim = smoothstep(0.76, 1.0, abs(uCoord));
                    float rangeKm = rMeters * 1e-3;
                    float ring50Dist = fract(rangeKm / 50.0 + 0.5) - 0.5;
                    float ring50Alias = 1.0 - smoothstep(0.24, 0.48, fwidth(rangeKm / 50.0));
                    float ring10Dist = fract(rangeKm / 10.0 + 0.5) - 0.5;
                    float ring10Alias = 1.0 - smoothstep(0.22, 0.44, fwidth(rangeKm / 10.0));
                    float vRib50 = aaLine(ring50Dist, 1.35 * dpiScale) * smoothstep(35.0, 46.0, rangeKm) * ring50Alias;
                    float vRib10 = aaLine(ring10Dist, 1.05 * dpiScale) * smoothstep(7.5, 9.5, rangeKm) * ring10Alias * 0.72;
                    float vRibFar = max(vRib50, vRib10);
                    // Near-field vertical scale ribs at 0.25/0.75/1.5/2.5 km so level Chase foreground has immediate 3-D depth!
                    float nearMask = smoothstep(0.08, 0.16, rangeKm) * (1.0 - smoothstep(3.2, 4.0, rangeKm));
                    float nearRibD = min(min(abs(rangeKm - 0.25), abs(rangeKm - 0.75)), min(abs(rangeKm - 1.50), abs(rangeKm - 2.50)));
                    float vRibNear = aaLine(nearRibD, 1.05 * dpiScale) * nearMask;
                    float vRib = max(vRibFar, vRibNear);

                    vec3 faceTone = (sideLight >= 0.5)
                        ? mix(midTint, litTint, (sideLight - 0.5) * 2.0)
                        : mix(shadowTint, midTint, sideLight * 2.0);
                    col = mix(shadowTint, faceTone, mix(0.60, 1.0, vFrac));
                    col = mix(col, shadowTint, midCrease * mix(0.20, 0.46, sideShadow));
                    col = mix(col, mix(shadowTint, litTint, sideLight * 0.85), vRib * 0.60);

                    float sideBaseA = mix(0.090, 0.215, sideShadow);
                    float lowerA = lowerDepth * mix(0.036, 0.082, sideShadow);
                    alpha = (sideBaseA + lowerA + fresnel * mix(0.058, 0.110, sideShadow)
                             + midCrease * mix(0.028, 0.055, sideShadow) + railRim * 0.036 + vRib * 0.095)
                          * apexFade * farTaper * backDamp;
                } else {
                    float sideCrease = smoothstep(0.68, 1.0, abs(uCoord));
                    bool isBottomFloor = (worldUpDot < 0.0);
                    if (isBottomFloor) {
                        float floorBack = (facing >= 0.0) ? 1.0 : 0.86;
                        col = mix(shadowTint, midTint, 0.22);
                        col = mix(col, shadowTint, sideCrease * 0.40);
                        alpha = (0.140 + fresnel * 0.080 + sideCrease * 0.058) * apexFade * farTaper * floorBack;
                    } else {
                        float roofBack = (facing >= 0.0) ? 1.0 : 0.46;
                        col = litTint;
                        alpha = (0.072 + fresnel * 0.050 + sideCrease * 0.024) * apexFade * farTaper * roofBack;
                    }
                }
            } else {
                float normOut = clamp((rNorm - burnFrac) / max(1.0 - burnFrac, 0.06), 0.0, 1.0);
                float fadeOut = mix(1.0, 0.28, normOut);
                if (!isRoof) {
                    float vFrac = clamp(uCoord * 0.5 + 0.5, 0.0, 1.0);
                    float lowerDepth = pow(clamp(1.0 - vFrac, 0.0, 1.0), 1.45);
                    float rangeKm = rMeters * 1e-3;
                    float hCoord = rangeKm * 0.55 + vFrac * 3.0;
                    float hAlias = 1.0 - smoothstep(0.25, 0.50, fwidth(hCoord));
                    float hatch = aaLine(fract(hCoord) - 0.5, 1.0 * dpiScale) * hAlias;
                    col = mix(vec3(0.08, 0.12, 0.20), vec3(0.72, 0.78, 0.88), sideLight);
                    col = mix(col, vec3(0.82, 0.86, 0.94), hatch * 0.28);
                    alpha = (mix(0.032, 0.088, sideShadow) + lowerDepth * 0.028 + fresnel * 0.032 + hatch * 0.035) * fadeOut * apexFade * backDamp;
                } else {
                    bool isBottomFloor = (worldUpDot < 0.0);
                    col = isBottomFloor ? vec3(0.11, 0.15, 0.23) : vec3(0.74, 0.80, 0.88);
                    alpha = (isBottomFloor ? 0.044 : 0.022) * fadeOut * apexFade * backDamp;
                }
            }

            alpha = clamp(alpha * baseAlpha * bgAlphaBoost * softClip, 0.0, 0.48);
            if (alpha < 0.003) discard;
            outColor = vec4(col * tacviewLumaMul, alpha);
            return;
        }

        if (wallKind < 1.25) {
            float vFrac = clamp(uCoord * 0.5 + 0.5, 0.0, 1.0);
            float baseShadow = pow(1.0 - vFrac, 1.50);
            float topRim = smoothstep(0.84, 1.0, vFrac);
            float hEdge = smoothstep(0.62, 1.0, abs(rNorm * 2.0 - 1.0));
            vec3 faceTone = (sideLight >= 0.5)
                ? mix(midTint, litTint, (sideLight - 0.5) * 2.0)
                : mix(shadowTint, midTint, sideLight * 2.0);
            faceTone = mix(faceTone, shadowTint, terminator * 0.30);
            vec3 col = mix(shadowTint, faceTone, mix(0.48, 1.0, vFrac));
            col = mix(col, shadowTint, baseShadow * 0.30 + hEdge * 0.18);
            float alpha = (mix(0.068, 0.175, sideShadow) + terminator * 0.036 + baseShadow * mix(0.055, 0.118, sideShadow)
                           + hEdge * 0.052 + topRim * 0.028 + fresnel * 0.058) * backDamp;
            alpha = clamp(alpha * baseAlpha * bgAlphaBoost * softClip, 0.0, 0.48);
            if (alpha < 0.003) discard;
            outColor = vec4(col * tacviewLumaMul, alpha);
            return;
        }

        if (wallKind < 1.75) {
            float deckCrease = exp(-abs(uCoord) * 7.0);
            float endShadow = smoothstep(0.74, 1.0, abs(rNorm * 2.0 - 1.0));
            vec3 faceTone = (sideLight >= 0.5)
                ? mix(midTint, litTint, (sideLight - 0.5) * 2.0)
                : mix(shadowTint, midTint, sideLight * 2.0);
            faceTone = mix(faceTone, shadowTint, terminator * 0.28);
            vec3 col;
            float alpha;
            if (uCoord < 0.0) {
                float dropFade = smoothstep(-1.0, -0.06, uCoord);
                col = mix(shadowTint, faceTone * 0.65, 0.30 * sideLight * dropFade);
                alpha = (mix(0.058, 0.148, sideShadow) + dropFade * mix(0.048, 0.118, sideShadow)
                         + deckCrease * 0.048 + fresnel * 0.058) * backDamp;
            } else {
                float lowerWall = pow(clamp(1.0 - uCoord, 0.0, 1.0), 1.45);
                float topLip = smoothstep(0.84, 1.0, uCoord);
                col = mix(shadowTint, faceTone, mix(0.56, 1.0, uCoord));
                col = mix(col, shadowTint, deckCrease * mix(0.18, 0.42, sideShadow));
                alpha = (mix(0.076, 0.192, sideShadow) + terminator * 0.032 + lowerWall * mix(0.034, 0.082, sideShadow)
                         + deckCrease * 0.026 + topLip * 0.032 + endShadow * 0.042 + fresnel * 0.058) * backDamp;
            }
            alpha = clamp(alpha * baseAlpha * bgAlphaBoost * softClip, 0.0, 0.48);
            if (alpha < 0.003) discard;
            outColor = vec4(col * tacviewLumaMul, alpha);
            return;
        }

        // Curved burn-through / active-range portal glass pane
        float vFrac = clamp(uCoord * 0.5 + 0.5, 0.0, 1.0);
        float lowerDepth = pow(clamp(1.0 - vFrac, 0.0, 1.0), 1.55);
        float frameProx = max(smoothstep(0.56, 1.0, abs(uCoord)), smoothstep(0.64, 1.0, abs(rNorm * 2.0 - 1.0)));
        vec3 portalLit = mix(vividCol, vec3(1.0, 0.98, 0.90), mix(0.46, 0.18, contrastNeed));
        vec3 faceTone = (sideLight >= 0.5)
            ? mix(midTint, portalLit, (sideLight - 0.5) * 2.0)
            : mix(shadowTint, midTint, sideLight * 2.0);
        vec3 col = mix(shadowTint, faceTone, mix(0.45, 1.0, vFrac));
        col = mix(col, shadowTint, lowerDepth * 0.30 + terminator * 0.24);
        float alpha = (mix(0.038, 0.112, sideShadow) + terminator * 0.028 + lowerDepth * mix(0.042, 0.098, sideShadow)
                       + frameProx * 0.095 + fresnel * 0.054) * backDamp;
        alpha = clamp(alpha * baseAlpha * bgAlphaBoost * softClip, 0.0, 0.46);
        if (alpha < 0.003) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // -------------------------------------------------------------------------
    // Style 8: True 3-D Volumetric Live Radar Scan Sweep Blade
    //   Vertical fan spanning [elC - elVisual .. elC + elVisual] at live beamAz,
    //   emerging straight out of the nose radome (4.5 m) so level Chase views
    //   unmistakably see the active scanning beam across near, mid, and far field!
    // -------------------------------------------------------------------------
    if (style < 8.5) {
        float rMeters = rNorm * max(scaleM, 100.0);
        float apexFade = mix(smoothstep(4.2, 9.5, rMeters), smoothstep(16.0, 46.0, rMeters), isTacview);
        float vertProfile = 1.0 - pow(abs(uCoord), 2.2);
        float centerCore = exp(-abs(uCoord) * 4.5);
        float edgeHighlight = aaLine(1.0 - abs(uCoord), 1.25 * dpiScale);
        float sweepPulse = 0.86 + 0.14 * sin((rNorm * 12.0 - frame.timeMeta.y * 5.0) * 6.2831853);

        vec3 beamHot = mix(vividCol, vec3(1.0, 0.99, 0.94), mix(0.50, 0.24, contrastNeed));
        vec3 col = mix(vividCol, beamHot, centerCore * 0.68 + edgeHighlight * 0.40);
        float darkRim = smoothstep(0.86, 0.99, abs(uCoord)) * contrastNeed;
        col = mix(col, mix(vec3(0.015, 0.028, 0.050), vividCol * 0.18, 0.45), darkRim * 0.46);

        float farFade = mix(1.0, 0.58, pow(rNorm, 1.3));
        float alpha = (0.16 * vertProfile + 0.24 * centerCore + 0.28 * edgeHighlight) * sweepPulse * farFade * apexFade * bgAlphaBoost;
        alpha = clamp(alpha * baseAlpha * softClip, 0.0, 0.68);
        if (alpha < 0.004) discard;
        outColor = vec4(col * tacviewLumaMul, alpha);
        return;
    }

    // Fallback unreachable (all styles 0..8 and >= 8.5 handled above).
    discard;
}
