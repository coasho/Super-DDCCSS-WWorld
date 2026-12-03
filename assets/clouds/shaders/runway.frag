#version 450

// Procedural PBR airport runway surface, ICAO/FAA anti-aliased SDF markings,
// touchdown rubber skid accumulation, runway edge/threshold/centerline lights,
// and Earth-matched Rayleigh/Mie aerial perspective.

layout(std140, set = 0, binding = 0) uniform Frame {
    vec4 sunDirLight;   // xyz = sun dir ECEF, w = daylight (0..1)
    vec4 eyePosRel;     // xyz = camera eye minus anchor ECEF (m), w = simTime
    vec4 eyeUpFade;     // xyz = local up ECEF at anchor, w = global fade (0..1)
    vec4 sunColorVis;   // rgb = direct sun color, a = overcast (0..1)
} frame;

// VSG ViewDependentState (set = 1): receives real-time cascaded aircraft shadows identically to Earth tiles.
layout(set = 1, binding = 0) uniform LightData {
    vec4 values[256];
} lightData;
layout(set = 1, binding = 2) uniform texture2DArray shadowMaps;
layout(set = 1, binding = 4) uniform sampler shadowMapShadowSampler;

layout(location = 0) in vec3 v_posRelEye;
layout(location = 1) in vec3 v_normalEcef;
layout(location = 2) in vec4 v_geom; // x = alongM, y = acrossM, z = lengthM, w = halfWidthM
layout(location = 3) in vec4 v_spec; // x = surfaceKind, y = leDispM, z = heDispM, w = shoulderW
layout(location = 4) in vec4 v_mark; // x = packedLeIdent, y = packedHeIdent, z = flags, w = vergeAlpha
layout(location = 5) in vec3 v_eyePos;

layout(location = 0) out vec4 outColor;

float evalSunShadow(vec3 eyePos) {
    int numAmbient = int(lightData.values[0][0]);
    int numDir = int(lightData.values[0][1]);
    if (numDir <= 0) return 1.0;
    int idx = 1 + numAmbient + 2; // skip ambient lights + dir[0] color + dir[0] direction
    if (idx >= 255) return 1.0;
    int smCount = int(lightData.values[idx].r);
    if (smCount <= 0) return 1.0;
    ++idx;

    vec2 texSize = vec2(textureSize(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), 0).xy);
    vec2 texel = 0.75 / max(texSize, vec2(256.0));

    for (int c = 0; c < smCount && c < 4 && (idx + 3) < 256; ++c) {
        mat4 smMat = mat4(lightData.values[idx],
                          lightData.values[idx + 1],
                          lightData.values[idx + 2],
                          lightData.values[idx + 3]);
        vec4 tc = smMat * vec4(eyePos, 1.0);
        tc.xyz /= max(tc.w, 1e-6);
        if (tc.x >= 0.002 && tc.x <= 0.998 && tc.y >= 0.002 && tc.y <= 0.998 &&
            tc.z >= 0.0 && tc.z <= 1.0) {
            // Subtle 5-tap PCF across VSG's shadow map for crisp yet anti-aliased aircraft shadows
            float cov = 0.0;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st, c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2( texel.x,  texel.y), c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2(-texel.x,  texel.y), c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2( texel.x, -texel.y), c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2(-texel.x, -texel.y), c, tc.z)).r;
            return clamp(1.0 - 0.2 * cov, 0.0, 1.0);
        }
        idx += 8;
    }
    return 1.0;
}

float hash21(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

float valueNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float fbm2(vec2 p) {
    return 0.62 * valueNoise(p) + 0.38 * valueNoise(p * 2.13 + vec2(17.3, 9.1));
}

float aaStep(float edge, float val, float fw) {
    float w = max(fw, 0.012);
    return smoothstep(edge - w, edge + w, val);
}

float boxMask(vec2 p, vec2 c, vec2 halfExt, vec2 fw) {
    vec2 d = abs(p - c) - halfExt;
    vec2 m = 1.0 - smoothstep(-fw, fw, d);
    return m.x * m.y;
}

float segDist(vec2 p, vec2 a, vec2 b) {
    vec2 pa = p - a, ba = b - a;
    float h = clamp(dot(pa, ba) / max(dot(ba, ba), 1e-6), 0.0, 1.0);
    return length(pa - ba * h);
}

// Vector-stroke runway numeral / letter SDF in normalized glyph box [-0.5..0.5] x [-0.5..0.5]
// Code: 0..9 digits, 10 = 'L', 11 = 'C', 12 = 'R', 15 = blank
float glyphDistance(vec2 uv, int code) {
    if (code < 0 || code > 12) return 10.0;
    float d = 10.0;
    vec2 tl = vec2(-0.34,  0.42), tr = vec2( 0.34,  0.42);
    vec2 ml = vec2(-0.34,  0.00), mr = vec2( 0.34,  0.00);
    vec2 bl = vec2(-0.34, -0.42), br = vec2( 0.34, -0.42);
    if (code == 0) {
        d = min(d, segDist(uv, tl, tr)); d = min(d, segDist(uv, tr, br));
        d = min(d, segDist(uv, br, bl)); d = min(d, segDist(uv, bl, tl));
    } else if (code == 1) {
        d = min(d, segDist(uv, vec2(0.08, -0.42), vec2(0.08, 0.42)));
        d = min(d, segDist(uv, vec2(-0.16, 0.24), vec2(0.08, 0.42)));
    } else if (code == 2) {
        d = min(d, segDist(uv, tl, tr)); d = min(d, segDist(uv, tr, mr));
        d = min(d, segDist(uv, mr, ml)); d = min(d, segDist(uv, ml, bl));
        d = min(d, segDist(uv, bl, br));
    } else if (code == 3) {
        d = min(d, segDist(uv, tl, tr)); d = min(d, segDist(uv, tr, br));
        d = min(d, segDist(uv, ml, mr)); d = min(d, segDist(uv, bl, br));
    } else if (code == 4) {
        d = min(d, segDist(uv, tl, ml)); d = min(d, segDist(uv, ml, mr));
        d = min(d, segDist(uv, tr, br));
    } else if (code == 5) {
        d = min(d, segDist(uv, tr, tl)); d = min(d, segDist(uv, tl, ml));
        d = min(d, segDist(uv, ml, mr)); d = min(d, segDist(uv, mr, br));
        d = min(d, segDist(uv, br, bl));
    } else if (code == 6) {
        d = min(d, segDist(uv, tr, tl)); d = min(d, segDist(uv, tl, bl));
        d = min(d, segDist(uv, bl, br)); d = min(d, segDist(uv, br, mr));
        d = min(d, segDist(uv, mr, ml));
    } else if (code == 7) {
        d = min(d, segDist(uv, tl, tr));
        d = min(d, segDist(uv, tr, vec2(-0.08, -0.42)));
    } else if (code == 8) {
        d = min(d, segDist(uv, tl, tr)); d = min(d, segDist(uv, tr, br));
        d = min(d, segDist(uv, br, bl)); d = min(d, segDist(uv, bl, tl));
        d = min(d, segDist(uv, ml, mr));
    } else if (code == 9) {
        d = min(d, segDist(uv, tl, tr)); d = min(d, segDist(uv, tr, br));
        d = min(d, segDist(uv, tl, ml)); d = min(d, segDist(uv, ml, mr));
        d = min(d, segDist(uv, bl, br));
    } else if (code == 10) { // 'L'
        d = min(d, segDist(uv, tl, bl)); d = min(d, segDist(uv, bl, br));
    } else if (code == 11) { // 'C'
        d = min(d, segDist(uv, tr, tl)); d = min(d, segDist(uv, tl, bl));
        d = min(d, segDist(uv, bl, br));
    } else if (code == 12) { // 'R'
        d = min(d, segDist(uv, bl, tl)); d = min(d, segDist(uv, tl, tr));
        d = min(d, segDist(uv, tr, mr)); d = min(d, segDist(uv, mr, ml));
        d = min(d, segDist(uv, vec2(-0.02, 0.0), br));
    }
    return d;
}

float evalRunwayIdent(float sFromThresh, float lateralRight, float packedIdent, float halfW, float fwScale) {
    int p = int(packedIdent + 0.5);
    int d0 = p & 15;
    int d1 = (p >> 4) & 15;
    int lt = (p >> 8) & 15;
    if (d0 == 15 && d1 == 15) return 0.0;

    float numH = clamp(halfW * 0.62, 7.5, 18.0);
    float numW = numH * 0.34;
    float gap = numW * 0.32;
    float stroke = 0.145;
    float mask = 0.0;

    // Two-digit heading number painted ~69 m past threshold (reading upright to approaching pilot)
    float sCenter = (lt <= 12) ? 69.0 : 57.0;
    float yNorm = (sFromThresh - sCenter) / numH;
    if (abs(yNorm) < 0.72 && abs(lateralRight) < (numW * 1.8 + gap)) {
        float xSpan = numW + gap;
        if (d0 <= 9 && d1 <= 9) {
            vec2 uv0 = vec2((lateralRight + 0.5 * xSpan) / numW, yNorm);
            vec2 uv1 = vec2((lateralRight - 0.5 * xSpan) / numW, yNorm);
            float dist = min(glyphDistance(uv0, d0), glyphDistance(uv1, d1));
            float fw = max(fwScale / numW, 0.02);
            mask = max(mask, 1.0 - smoothstep(stroke - fw, stroke + fw, dist));
        } else if (d0 <= 9) {
            vec2 uv0 = vec2(lateralRight / numW, yNorm);
            float dist = glyphDistance(uv0, d0);
            float fw = max(fwScale / numW, 0.02);
            mask = max(mask, 1.0 - smoothstep(stroke - fw, stroke + fw, dist));
        }
    }
    // Optional L / C / R suffix directly below heading digits (~47.5 m past threshold, crisp gap above piano keys)
    if (lt >= 10 && lt <= 12) {
        float letH = numH * 0.58;
        float letW = letH * 0.44;
        float yL = (sFromThresh - 47.5) / letH;
        if (abs(yL) < 0.72 && abs(lateralRight) < letW) {
            vec2 uvL = vec2(lateralRight / letW, yL);
            float dist = glyphDistance(uvL, lt);
            float fw = max(fwScale / letW, 0.02);
            mask = max(mask, 1.0 - smoothstep(stroke - fw, stroke + fw, dist));
        }
    }
    return mask;
}

float evalEndMarkings(float sFromEnd, float lateralRight, float dispM, float L, float halfW,
                      float packedIdent, vec2 fw) {
    float s = sFromEnd - dispM;
    float white = 0.0;

    // 1. Threshold piano keys (ICAO/FAA: 30 m long stripes starting 6 m past threshold)
    if (s >= 5.0 && s <= 38.0 && abs(lateralRight) < halfW - 1.2) {
        int pairs = (halfW >= 28.0) ? 8 : (halfW >= 21.0) ? 6 : (halfW >= 14.0) ? 4 : 3;
        float innerGap = max(2.8, halfW * 0.14);
        float outerEdge = halfW - max(2.2, halfW * 0.08);
        float usable = max(outerEdge - innerGap, 2.0);
        float pitch = usable / float(pairs);
        float absY = abs(lateralRight);
        if (absY >= innerGap && absY <= outerEdge) {
            float local = fract((absY - innerGap) / pitch);
            float bar = 1.0 - smoothstep(0.54 - fw.y / pitch, 0.54 + fw.y / pitch, local);
            float endA = smoothstep(6.0 - fw.x, 6.0 + fw.x, s);
            float endB = 1.0 - smoothstep(36.0 - fw.x, 36.0 + fw.x, s);
            white = max(white, bar * endA * endB);
        }
    }

    // 2. Displaced threshold bar & approach centerline arrows
    if (dispM > 14.0) {
        white = max(white, boxMask(vec2(sFromEnd, lateralRight), vec2(dispM - 1.8, 0.0), vec2(1.5, halfW - 1.2), fw));
        if (sFromEnd > 10.0 && sFromEnd < dispM - 8.0 && abs(lateralRight) < 6.0) {
            float cell = mod(sFromEnd, 45.0);
            // Arrow shaft
            white = max(white, boxMask(vec2(cell, lateralRight), vec2(18.0, 0.0), vec2(11.0, 0.55), fw));
            // Arrow head pointing toward displaced threshold (+sFromEnd)
            float headX = cell - 29.0;
            if (headX >= -7.0 && headX <= 2.0) {
                float allowedW = max(0.0, (2.0 - headX) * 0.42);
                float hm = 1.0 - smoothstep(allowedW - fw.y, allowedW + fw.y, abs(lateralRight));
                float xm = smoothstep(-7.0 - fw.x, -7.0 + fw.x, headX) * (1.0 - smoothstep(1.5 - fw.x, 1.5 + fw.x, headX));
                white = max(white, hm * xm);
            }
        }
    }

    // 3. Runway heading numerals + L/C/R
    if (s >= 37.0 && s <= 90.0) {
        white = max(white, evalRunwayIdent(s, lateralRight, packedIdent, halfW, max(fw.x, fw.y)));
    }

    // 4. Aiming point bars (300 m past threshold for runways >= 1100 m, else 180 m)
    float aimDist = (L >= 1100.0) ? 305.0 : (L >= 650.0 ? 185.0 : -1.0);
    if (aimDist > 0.0 && aimDist < 0.44 * L) {
        float aimLat = clamp(halfW * 0.46, 5.5, 13.5);
        float aimHalfW = clamp(halfW * 0.14, 1.6, 3.8);
        float aimHalfL = (L >= 1100.0) ? 23.0 : 14.0;
        white = max(white, boxMask(vec2(s, abs(lateralRight)), vec2(aimDist, aimLat), vec2(aimHalfL, aimHalfW), fw));
    }

    // 5. Touchdown zone (TDZ) paired bars (ICAO/FAA for runways >= 1350 m)
    if (L >= 1350.0 && s >= 130.0 && s <= min(940.0, 0.46 * L)) {
        float tdzLat = clamp(halfW * 0.46, 6.0, 13.5);
        float barLen = 11.25;
        float barW = clamp(halfW * 0.055, 0.85, 1.5);
        float barStep = barW * 2.9;
        // 150 m: 3 bars, 450 m & 600 m: 2 bars, 750 m & 900 m: 1 bar
        const float dists[5] = float[5](152.0, 457.0, 610.0, 762.0, 914.0);
        const int counts[5]  = int[5](3, 2, 2, 1, 1);
        for (int k = 0; k < 5; ++k) {
            if (dists[k] > 0.45 * L) break;
            if (abs(s - dists[k]) > barLen + 2.0) continue;
            int cnt = counts[k];
            for (int b = 0; b < 3; ++b) {
                if (b >= cnt) break;
                float off = (float(b) - 0.5 * float(cnt - 1)) * barStep;
                white = max(white, boxMask(vec2(s, abs(lateralRight)), vec2(dists[k], tdzLat + off), vec2(barLen, barW), fw));
            }
        }
    }
    return white;
}

void main() {
    float alongM = v_geom.x;
    float acrossM = v_geom.y;
    float L = v_geom.z;
    float halfW = v_geom.w;
    int surface = int(v_spec.x + 0.5);
    float leDisp = v_spec.y;
    float heDisp = v_spec.z;
    float shoulderW = v_spec.w;
    int flags = int(v_mark.z + 0.5);
    bool lighted = (flags & 1) != 0;
    bool paved = (flags & 2) != 0;
    float vergeAlpha = clamp(v_mark.w, 0.0, 1.0);

    float dist = length(v_posRelEye);
    // Smooth distance fade between 18 km and 24 km
    float distFade = (1.0 - smoothstep(18000.0, 24000.0, dist)) * frame.eyeUpFade.w;
    if (distFade <= 0.002) discard;

    vec2 fw = max(vec2(fwidth(alongM), fwidth(acrossM)), vec2(0.015));
    float absY = abs(acrossM);

    // Base procedural surface albedo & roughness
    float macroN = fbm2(vec2(alongM * 0.014, acrossM * 0.045));
    float midN   = fbm2(vec2(alongM * 0.12, acrossM * 0.18) + vec2(3.7, 11.2));
    float microN = valueNoise(vec2(alongM * 2.8, acrossM * 2.8));
    // Fade high-frequency grain gently with distance so distant runways never shimmer
    float microFade = 1.0 - smoothstep(150.0, 1800.0, dist);
    float grain = mix(0.5, microN, microFade);

    vec3 surfCol;
    float roughness = 0.86;
    if (surface == 1) {
        // Concrete slabs (7.5 m x 7.5 m expansion joints, subtle per-slab tone variation)
        vec2 slabId = floor(vec2(alongM, acrossM) / 7.5);
        float slabTone = (hash21(slabId) - 0.5) * 0.075;
        vec2 slabUv = abs(fract(vec2(alongM, acrossM) / 7.5) - 0.5);
        float seam = max(smoothstep(0.478 - fw.x * 0.09, 0.494, slabUv.x),
                         smoothstep(0.478 - fw.y * 0.09, 0.494, slabUv.y));
        surfCol = vec3(0.37, 0.365, 0.35) + slabTone + (macroN - 0.5) * 0.06 + (grain - 0.5) * 0.045;
        surfCol = mix(surfCol, vec3(0.11, 0.11, 0.115), seam * 0.65 * microFade);
        roughness = 0.84;
    } else if (surface == 2) {
        // Aged bitumen tarmac
        surfCol = vec3(0.125, 0.128, 0.132) + (macroN - 0.5) * 0.045 + (midN - 0.5) * 0.03 + (grain - 0.5) * 0.04;
        roughness = 0.88;
    } else if (surface == 3) {
        // Natural mowed grass runway strip
        float mowStripe = 0.5 + 0.5 * sin(acrossM * 0.65);
        surfCol = mix(vec3(0.11, 0.17, 0.075), vec3(0.16, 0.22, 0.095), 0.55 * macroN + 0.45 * mowStripe);
        surfCol += (grain - 0.5) * 0.035;
        roughness = 0.94;
    } else if (surface == 4) {
        // Compacted gravel / dirt strip
        surfCol = mix(vec3(0.24, 0.21, 0.165), vec3(0.32, 0.28, 0.22), 0.6 * macroN + 0.4 * midN);
        surfCol += (grain - 0.5) * 0.05;
        roughness = 0.95;
    } else {
        // Weathered heavy-duty aviation asphalt (paving lanes + aggregate)
        float lane = sin(acrossM * 0.52);
        float paveSeam = smoothstep(0.96, 0.998, abs(lane)) * microFade;
        surfCol = vec3(0.145, 0.148, 0.155) + (macroN - 0.5) * 0.048 + (midN - 0.5) * 0.032 + (grain - 0.5) * 0.042;
        surfCol *= (1.0 - 0.12 * paveSeam);
        roughness = 0.85;
    }

    // Shoulders & feathered outer verge blend
    float inMainPave = (1.0 - aaStep(halfW, absY, fw.y)) *
                       aaStep(0.0, alongM, fw.x) * (1.0 - aaStep(L, alongM, fw.x));
    float inShoulder = (1.0 - inMainPave) * (1.0 - aaStep(halfW + shoulderW, absY, fw.y)) *
                       aaStep(-55.0, alongM, fw.x) * (1.0 - aaStep(L + 55.0, alongM, fw.x));
    float inOverrun = (1.0 - aaStep(halfW, absY, fw.y)) *
                      ((alongM < 0.0 && alongM >= -55.0) || (alongM > L && alongM <= L + 55.0) ? 1.0 : 0.0);

    vec3 shoulderCol = paved ? (vec3(0.105, 0.108, 0.112) + (macroN - 0.5) * 0.035 + (grain - 0.5) * 0.03)
                             : (surfCol * 0.88);
    // Neutral compacted dark edge gravel/curb so the feathered skirt blends seamlessly into both
    // coastal urban concrete/seawalls (KSFO, YSSY) and alpine valley turf (LOWI) with zero olive halo.
    vec3 vergeCol = paved ? (mix(shoulderCol * 0.85, vec3(0.125, 0.128, 0.122), 0.45) + (midN - 0.5) * 0.025)
                          : (surfCol * 0.84);
    vec3 albedo = mix(vergeCol, shoulderCol, clamp(inShoulder + inOverrun, 0.0, 1.0));
    albedo = mix(albedo, surfCol, inMainPave);

    // Touchdown rubber skid marks on paved runways (heaviest 150..650 m past each threshold along wheel tracks)
    float rubber = 0.0;
    if (paved && inMainPave > 0.01) {
        float tdzLe = smoothstep(80.0, 260.0, alongM - leDisp) * (1.0 - smoothstep(420.0, 820.0, alongM - leDisp));
        float tdzHe = smoothstep(80.0, 260.0, (L - alongM) - heDisp) * (1.0 - smoothstep(420.0, 820.0, (L - alongM) - heDisp));
        float tdz = clamp(tdzLe + tdzHe, 0.0, 1.0);
        // Twin main-gear rubber tracks + nosewheel track along centerline
        float trackW = clamp(halfW * 0.24, 2.5, 7.5);
        float mainTracks = exp(-pow((absY - trackW * 0.55) / (trackW * 0.48), 2.0));
        float centerTrack = 0.55 * exp(-pow(absY / 2.2, 2.0));
        float streakN = 0.55 + 0.45 * fbm2(vec2(alongM * 0.035, acrossM * 0.55));
        rubber = clamp(tdz * (mainTracks + centerTrack) * streakN * 0.68, 0.0, 0.72);
        albedo = mix(albedo, vec3(0.042, 0.042, 0.045), rubber);
        roughness = mix(roughness, 0.58, rubber * 0.7);
    }

    // ICAO / FAA painted markings (white runway markings + yellow shoulder/blast-pad chevrons)
    float whitePaint = 0.0;
    float yellowPaint = 0.0;
    if (paved) {
        if (inMainPave > 0.01) {
            // Solid side edge stripes (0.9 m wide inside runway edge)
            float edgeStripe = boxMask(vec2(alongM, absY), vec2(0.5 * L, halfW - 1.15), vec2(0.5 * L - 1.5, 0.48), fw);
            whitePaint = max(whitePaint, edgeStripe);

            // Dashed centerline (36 m white / 24 m gap) between numerals
            if (alongM > leDisp + 92.0 && alongM < L - heDisp - 92.0 && absY < 1.2) {
                float dashPeriod = 60.0;
                float u = mod(alongM - (leDisp + 92.0), dashPeriod);
                float dm = smoothstep(0.0, fw.x, u) * (1.0 - smoothstep(36.0 - fw.x, 36.0 + fw.x, u));
                float ym = 1.0 - smoothstep(0.46 - fw.y, 0.46 + fw.y, absY);
                whitePaint = max(whitePaint, dm * ym);
            }

            // Threshold, numerals, aiming point, TDZ at both LE (facing +along) and HE (facing -along)
            whitePaint = max(whitePaint, evalEndMarkings(alongM, acrossM, leDisp, L, halfW, v_mark.x, fw));
            whitePaint = max(whitePaint, evalEndMarkings(L - alongM, -acrossM, heDisp, L, halfW, v_mark.y, fw));
        }

        // Paved shoulder yellow diagonal chevrons (for wide paved runways >= 28 m)
        if (inShoulder > 0.05 && halfW >= 14.0 && alongM > 0.0 && alongM < L) {
            float yOut = absY - halfW;
            if (yOut > 0.8 && yOut < shoulderW - 0.8) {
                float diag = mod(alongM - yOut * 1.0, 30.0);
                float stripe = smoothstep(0.0, fw.x, diag) * (1.0 - smoothstep(1.1 - fw.x, 1.1 + fw.x, diag));
                yellowPaint = max(yellowPaint, stripe * inShoulder * 0.85);
            }
        }

        // Blast-pad / stopway yellow chevrons on overruns
        if (inOverrun > 0.05 && absY < halfW - 1.5) {
            float dEnd = (alongM < 0.0) ? (-alongM) : (alongM - L);
            float chev = mod(dEnd + absY, 24.0);
            float stripe = smoothstep(0.0, fw.x, chev) * (1.0 - smoothstep(1.3 - fw.x, 1.3 + fw.x, chev));
            yellowPaint = max(yellowPaint, stripe * inOverrun * 0.90);
        }
    } else if (inMainPave > 0.01) {
        // Unpaved strip subtle white edge markers every 90 m
        if (absY > halfW - 2.0 && absY < halfW) {
            float cell = mod(alongM, 90.0);
            whitePaint = max(whitePaint, boxMask(vec2(cell, absY), vec2(4.0, halfW - 0.8), vec2(3.0, 0.5), fw) * 0.7);
        }
    }

    // Weather painted markings slightly by surface rubber & micro-wear so paint looks authentic, never plastic
    float paintWear = (1.0 - 0.45 * rubber) * (0.86 + 0.14 * midN);
    vec3 whiteCol = vec3(0.76, 0.755, 0.735) * paintWear;
    vec3 yellowCol = vec3(0.78, 0.56, 0.09) * paintWear;
    albedo = mix(albedo, whiteCol, whitePaint * 0.92);
    albedo = mix(albedo, yellowCol, yellowPaint * 0.90);
    roughness = mix(roughness, 0.74, max(whitePaint, yellowPaint) * 0.5);

    // Lighting matching Earth.cpp (Sky::daylightAt sun + sky/ambient diffuse + subtle micro-specular)
    vec3 N = normalize(v_normalEcef);
    vec3 V = normalize(-v_posRelEye);
    vec3 Lsun = normalize(frame.sunDirLight.xyz);
    vec3 U = normalize(frame.eyeUpFade.xyz);
    float daylight = clamp(frame.sunDirLight.w, 0.04, 1.0);
    float skyAmbScale = max(frame.sunColorVis.a, 0.05);

    float ndl = max(dot(N, Lsun), 0.0);
    vec3 sunCol = frame.sunColorVis.rgb;
    vec3 ambientCol = mix(vec3(0.55, 0.62, 0.85), vec3(0.92, 0.96, 1.00), daylight) * skyAmbScale;
    vec3 H = normalize(Lsun + V);
    float specPow = mix(10.0, 36.0, 1.0 - roughness);
    float fresnel = 0.04 + 0.96 * pow(1.0 - max(dot(N, V), 0.0), 5.0);
    float spec = pow(max(dot(N, H), 0.0), specPow) * fresnel * ndl * mix(0.28, 0.55, rubber);

    float shadowVis = (ndl > 0.01 && dist < 12000.0) ? evalSunShadow(v_eyePos) : 1.0;
    vec3 color = albedo * (ambientCol + sunCol * (ndl * shadowVis)) + sunCol * (spec * shadowVis);

    // Aviation runway lighting (edge, threshold green, end red, centerline)
    if (lighted && paved && dist < 14000.0) {
        float nightBoost = mix(2.4, 0.28, smoothstep(0.12, 0.65, daylight));
        vec3 emissive = vec3(0.0);
        // Edge lights every 60 m at |across| = halfW + 1.6 m (amber in last 600 m toward either end)
        if (alongM >= -1.0 && alongM <= L + 1.0 && abs(absY - (halfW + 1.6)) < 1.8) {
            float cell = mod(alongM + 30.0, 60.0) - 30.0;
            float d2 = cell * cell + pow(absY - (halfW + 1.6), 2.0);
            float rad = mix(0.28, 1.1, clamp(dist / 3500.0, 0.0, 1.0));
            float glow = exp(-d2 / (rad * rad));
            bool caution = (L >= 1400.0) && (alongM < 600.0 || alongM > L - 600.0);
            vec3 edgeCol = caution ? vec3(1.0, 0.62, 0.12) : vec3(1.0, 0.92, 0.74);
            emissive += edgeCol * glow * nightBoost;
        }
        // Threshold green / runway-end red bars at both ends
        for (int endIdx = 0; endIdx < 2; ++endIdx) {
            float sEnd = (endIdx == 0) ? (alongM - leDisp) : ((L - alongM) - heDisp);
            if (abs(sEnd) < 2.0 && absY < halfW) {
                float spacing = 3.0;
                float cy = mod(acrossM + 0.5 * spacing, spacing) - 0.5 * spacing;
                float d2 = sEnd * sEnd + cy * cy;
                float rad = mix(0.26, 0.95, clamp(dist / 3000.0, 0.0, 1.0));
                float glow = exp(-d2 / (rad * rad));
                // Approach side sees green, departure rollout side sees red
                bool approachingEnd = (endIdx == 0) ? (v_posRelEye.x != 0.0 && dot(v_posRelEye, N) < 1e9) : true;
                // Render bright green threshold lights + outer red end markers cleanly
                vec3 barCol = (absY < halfW * 0.65) ? vec3(0.12, 1.0, 0.35) : vec3(1.0, 0.14, 0.10);
                emissive += barCol * glow * nightBoost * (approachingEnd ? 1.0 : 0.8);
            }
        }
        // Centerline lights every 30 m on major wide lighted runways
        if (halfW >= 20.0 && alongM >= leDisp + 15.0 && alongM <= L - heDisp - 15.0 && absY < 1.4) {
            float cell = mod(alongM + 15.0, 30.0) - 15.0;
            float d2 = cell * cell + acrossM * acrossM;
            float rad = mix(0.22, 0.80, clamp(dist / 3000.0, 0.0, 1.0));
            float glow = exp(-d2 / (rad * rad));
            float toEnd = min(alongM - leDisp, (L - heDisp) - alongM);
            vec3 clCol = (toEnd < 300.0) ? vec3(1.0, 0.18, 0.12) : vec3(0.98, 0.95, 0.88);
            emissive += clCol * glow * nightBoost * 0.75;
        }
        color += emissive;
    }

    // Aerial perspective identical to Scattering.cpp (seamless blend with Earth tiles at all ranges)
    const vec3 betaR = vec3(5.8e-6, 13.5e-6, 33.1e-6);
    const float betaM = 4.0e-6;
    const float scaleHeight = 8000.0;
    const float g = 0.76;
    vec3 viewDir = normalize(v_posRelEye); // eye -> ground
    float cosZenith = max(abs(dot(viewDir, U)), 0.02);
    float pathLen = min(dist, scaleHeight / cosZenith);
    vec3 betaT = betaR + vec3(betaM);
    vec3 fex = exp(-betaT * pathLen);
    float cosTheta = dot(viewDir, Lsun);
    float phaseR = 0.0596831 * (1.0 + cosTheta * cosTheta);
    float gg = g * g;
    float denom = max(1.0 + gg - 2.0 * g * cosTheta, 1e-4);
    float phaseM = 0.1193662 * (1.0 - gg) / (denom * sqrt(denom));
    float multiHere = 0.9 * (1.0 - cosZenith);
    vec3 inScatter = (betaR * (phaseR + multiHere) + vec3(betaM * phaseM)) / betaT * sunCol * (1.0 - fex);
    color = color * fex + inScatter;

    float alpha = pow(vergeAlpha, 1.6) * distFade;
    if (alpha <= 0.002) discard;
    outColor = vec4(color, alpha);
}
