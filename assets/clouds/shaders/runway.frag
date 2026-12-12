#version 450

// Procedural PBR airport runway surface, ICAO/FAA anti-aliased SDF markings,
// touchdown rubber skid accumulation, runway edge/threshold/centerline lights,
// and Earth-matched Rayleigh/Mie aerial perspective.

layout(std140, set = 0, binding = 0) uniform Frame {
    vec4 sunDirLight;   // xyz = sun dir ECEF, w = daylight (0..1)
    vec4 eyePosRel;     // xyz = camera eye minus anchor ECEF (m), w = simTime
    vec4 eyeUpFade;     // xyz = local up ECEF at anchor, w = global fade (0..1)
    vec4 sunColorVis;   // rgb = direct sun color, a = skyAmbScale
    vec4 weatherAtm;    // x = betaM (m^-1), y = precipitation (0..1), z = eyeAltM, w = groundAltM
    vec4 envScale;      // x = linear brightness scale (1.0 Realistic, dimmed Tacview)
} frame;

// VSG ViewDependentState (set = 1): receives real-time cascaded aircraft shadows identically to Earth tiles.
layout(set = 1, binding = 0) uniform LightData {
    vec4 values[256];
} lightData;
layout(set = 1, binding = 2) uniform texture2DArray shadowMaps;
layout(set = 1, binding = 4) uniform sampler shadowMapShadowSampler;

layout(location = 0) in vec3 v_posRelEye;
layout(location = 1) in vec3 v_normalEcef;
layout(location = 2) in vec4 v_geom; // x = alongM (or PAPI uv.x), y = acrossM (or PAPI uv.y), z = lengthM (or PAPI angleDeg), w = halfWidthM (or approachSign)
layout(location = 3) in vec4 v_spec; // x = surfaceKind, y = leDispM, z = heDispM, w = shoulderW
layout(location = 4) in vec4 v_mark; // x = packedLeIdent, y = packedHeIdent, z = flags (1=lighted, 2=paved, 4=PAPI), w = vergeAlpha
layout(location = 5) in vec3 v_eyePos;
layout(location = 6) in vec3 v_rwyFwdEcef;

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
            // Smooth 9-tap soft PCF across VSG's 4-cascade shadow map for grounded landing-gear & wing shadows
            vec2 tSoft = texel * 1.35;
            float cov = 0.0;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st, c, tc.z)).r * 1.4;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2( tSoft.x,  0.0), c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2(-tSoft.x,  0.0), c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2( 0.0,  tSoft.y), c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2( 0.0, -tSoft.y), c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2( tSoft.x,  tSoft.y) * 0.72, c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2(-tSoft.x,  tSoft.y) * 0.72, c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2( tSoft.x, -tSoft.y) * 0.72, c, tc.z)).r;
            cov += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st + vec2(-tSoft.x, -tSoft.y) * 0.72, c, tc.z)).r;
            return clamp(1.0 - cov / 9.4, 0.0, 1.0);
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
    bool isPapi = (flags & 4) != 0;
    bool isPapiHalo = (flags & 8) != 0;
    float vergeAlpha = clamp(v_mark.w, 0.0, 1.0);

    float dist = length(v_posRelEye);
    // Smooth distance fade between 18 km and 24 km
    float distFade = (1.0 - smoothstep(18000.0, 24000.0, dist)) * frame.eyeUpFade.w;
    if (distFade <= 0.002) discard;

    vec3 U = normalize(frame.eyeUpFade.xyz);
    vec3 Lsun = normalize(frame.sunDirLight.xyz);
    vec3 rwyFwd = normalize(v_rwyFwdEcef);
    vec3 viewDir = v_posRelEye / max(dist, 1e-4); // eye -> runway
    float daylight = clamp(frame.sunDirLight.w, 0.04, 1.0);
    vec3 sunCol = frame.sunColorVis.rgb;
    float betaM = max(frame.weatherAtm.x, 1.5e-6);
    float wet = clamp(frame.weatherAtm.y, 0.0, 1.0);

    // Helper closure for exact two-scale-height exponential aerial perspective matching Scattering/Ocean
    float hEye = max(frame.weatherAtm.z, 0.0);
    float hRwy = max(frame.weatherAtm.w, 0.0);
    float dh = hEye - hRwy;
    float cosZenith = max(abs(dot(viewDir, U)), 0.02);
    float dR = dh / 8000.0;
    float pathR = (abs(dR) > 1e-3) ? (dist * (exp(-hRwy / 8000.0) - exp(-hEye / 8000.0)) / dR)
                                   : (dist * exp(-hRwy / 8000.0) * (1.0 - 0.5 * dR));
    float dM = dh / 1200.0;
    float pathM = (abs(dM) > 1e-3) ? (dist * (exp(-hRwy / 1200.0) - exp(-hEye / 1200.0)) / dM)
                                   : (dist * exp(-hRwy / 1200.0) * (1.0 - 0.5 * dM));
    pathR = min(max(pathR, 0.0), 8000.0 / cosZenith);
    pathM = min(max(pathM, 0.0), 1200.0 / cosZenith);
    const vec3 betaR = vec3(5.802e-6, 13.558e-6, 33.100e-6);
    vec3 tauR = betaR * pathR;
    vec3 tauM = vec3(betaM * pathM);
    vec3 tauT = max(tauR + tauM, vec3(1e-7));
    vec3 fex = exp(-tauT);
    float cosTheta = dot(viewDir, Lsun);
    float phaseR = 0.0596831 * (1.0 + cosTheta * cosTheta);
    float g = mix(0.76, 0.62, clamp((betaM - 4.0e-6) / 6.0e-4, 0.0, 1.0));
    float gg = g * g;
    float denom = max(1.0 + gg - 2.0 * g * cosTheta, 1e-4);
    float phaseM = 0.1193662 * (1.0 - gg) * (1.0 + cosTheta * cosTheta) / ((2.0 + gg) * denom * sqrt(denom));
    float multiHere = 0.85 * (1.0 - cosZenith);
    vec3 inScatter = (tauR * (phaseR + multiHere) + tauM * phaseM) / tauT * sunCol * (vec3(1.0) - fex);

    // ------------------------------------------------------------------------
    // Dedicated Optical 4-Unit PAPI Light Housing & Atmospheric Diffraction Halo (ICAO Annex 14 §5.3.5.24)
    // v_geom.xy = [-1..1] quad UV, v_geom.z = box transition angle (deg), v_geom.w = approachSign (+1 LE, -1 HE)
    // ------------------------------------------------------------------------
    if (isPapi || isPapiHalo) {
        vec3 approachDir = rwyFwd * v_geom.w;
        vec3 toEye = -v_posRelEye;
        float alongDist = dot(toEye, -approachDir); // > 0 when camera is ahead of PAPI on approach
        float upDist = dot(toEye, U);
        float latDist = length(toEye - (-approachDir) * alongDist - U * upDist);
        if (isPapiHalo) {
            if (alongDist <= 5.0) discard;
            float elevDeg = degrees(atan(upDist, alongDist));
            float azimDeg = degrees(atan(latDist, alongDist));
            float beamH = 1.0 - smoothstep(12.0, 18.0, azimDeg);
            float whiteMix = smoothstep(v_geom.z - 0.06, v_geom.z + 0.06, elevDeg);
            vec3 lampCol = mix(vec3(1.00, 0.08, 0.05), vec3(1.00, 0.96, 0.86), whiteMix);
            float r2 = dot(v_geom.xy, v_geom.xy);
            if (r2 >= 1.0) discard;
            float haloCore = exp(-r2 * 7.5);
            float haloWide = exp(-r2 * 2.4) * (0.28 + 0.55 * wet) * (1.0 - smoothstep(0.55, 1.0, sqrt(r2)));
            float intensity = mix(3.8, 1.25, smoothstep(0.08, 0.65, daylight)) * beamH * (1.0 + 0.45 * wet);
            float alpha = clamp((haloCore * 0.72 + haloWide * 0.48) * beamH * distFade, 0.0, 0.88);
            if (alpha < 0.004) discard;
            vec3 col = lampCol * (intensity * (haloCore + haloWide)) * fex + inScatter * alpha;
            float envDim = (frame.envScale.x > 0.001) ? frame.envScale.x : 1.0;
            outColor = vec4(col * envDim, alpha);
            return;
        }
        // Dark aviation optical housing shell with intense central dichromatic projector lens
        vec3 housing = vec3(0.07, 0.075, 0.08) * (0.35 + 0.65 * daylight);
        vec3 color = housing;
        if (alongDist > 5.0) {
            float elevDeg = degrees(atan(upDist, alongDist));
            float azimDeg = degrees(atan(latDist, alongDist));
            float beamH = 1.0 - smoothstep(12.0, 18.0, azimDeg);
            float whiteMix = smoothstep(v_geom.z - 0.06, v_geom.z + 0.06, elevDeg);
            vec3 lampCol = mix(vec3(1.00, 0.08, 0.05), vec3(1.00, 0.96, 0.86), whiteMix);
            float r2 = dot(v_geom.xy, v_geom.xy);
            float lens = exp(-r2 * 2.6) * (1.0 - smoothstep(0.72, 1.0, sqrt(r2)));
            float intensity = mix(7.2, 2.8, smoothstep(0.08, 0.65, daylight)) * beamH * (1.0 + 0.35 * wet);
            color += lampCol * (lens * intensity);
        }
        color = color * fex + inScatter;
        float envDim = (frame.envScale.x > 0.001) ? frame.envScale.x : 1.0;
        outColor = vec4(color * envDim, distFade);
        return;
    }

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
    float slabFade = 1.0 - smoothstep(180.0, 2200.0, dist);
    float grooveFade = 1.0 - smoothstep(12.0, 95.0, dist);
    if (surface == 1) {
        // Airfield PCC concrete slabs: exact 4.5 m x 4.5 m (15 ft x 15 ft) tarred expansion joints
        vec2 slabId = floor(vec2(alongM, acrossM) / 4.5);
        float slabTone = (hash21(slabId) - 0.5) * 0.095;
        float slabWarm = (hash21(slabId + vec2(19.3, 7.1)) - 0.5) * 0.025;
        vec2 slabF = fract(vec2(alongM, acrossM) / 4.5);
        vec2 distEdgeM = min(slabF, 1.0 - slabF) * 4.5;
        float jHalfX = max(0.024, fw.x * 0.72);
        float jHalfY = max(0.024, fw.y * 0.72);
        float seam = max(1.0 - smoothstep(jHalfX * 0.35, jHalfX * 1.45, distEdgeM.x),
                         1.0 - smoothstep(jHalfY * 0.35, jHalfY * 1.45, distEdgeM.y));
        float lip = max(1.0 - smoothstep(0.03, 0.12, abs(distEdgeM.x - 0.055)),
                        1.0 - smoothstep(0.03, 0.12, abs(distEdgeM.y - 0.055)));
        float broom = (valueNoise(vec2(alongM * 9.0, acrossM * 1.4)) - 0.5) * 0.032 * grooveFade;
        surfCol = vec3(0.39 + slabWarm, 0.382, 0.362 - slabWarm * 0.5) + slabTone + (macroN - 0.5) * 0.065 + (grain - 0.5) * 0.05 + broom;
        surfCol *= (1.0 + 0.055 * lip * slabFade);
        surfCol = mix(surfCol, vec3(0.065, 0.065, 0.070), seam * 0.84 * slabFade);
        roughness = clamp(0.84 + slabTone * 0.45 - 0.14 * seam * slabFade, 0.58, 0.95);
    } else if (surface == 2) {
        // Aged bitumen tarmac with 4.5 m longitudinal lanes & sealed transverse thermal joints
        float laneDistM = min(fract(acrossM / 4.5), 1.0 - fract(acrossM / 4.5)) * 4.5;
        float laneSeam = (1.0 - smoothstep(max(0.020, fw.y * 0.65), max(0.065, fw.y * 1.5), laneDistM)) * slabFade;
        float transM = min(fract((alongM + midN * 0.4) / 9.0), 1.0 - fract((alongM + midN * 0.4) / 9.0)) * 9.0;
        float transSeam = (1.0 - smoothstep(max(0.018, fw.x * 0.65), max(0.055, fw.x * 1.4), transM)) * slabFade;
        float laneTone = (hash21(vec2(floor(acrossM / 4.5), 4.0)) - 0.5) * 0.028;
        surfCol = vec3(0.122, 0.125, 0.130) + laneTone + (macroN - 0.5) * 0.048 + (midN - 0.5) * 0.032 + (grain - 0.5) * 0.045;
        surfCol = mix(surfCol, vec3(0.050, 0.050, 0.054), max(laneSeam * 0.58, transSeam * 0.48));
        roughness = mix(0.88, 0.52, max(laneSeam, transSeam) * 0.65);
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
        // Heavy-duty grooved aviation asphalt: 4.5 m paver lanes, 9 m transverse tar joints, & close-up drainage grooves
        float laneId = floor(acrossM / 4.5);
        float laneTone = (hash21(vec2(laneId, 11.7)) - 0.5) * 0.032;
        float laneDistM = min(fract(acrossM / 4.5), 1.0 - fract(acrossM / 4.5)) * 4.5;
        float paveSeam = (1.0 - smoothstep(max(0.020, fw.y * 0.65), max(0.060, fw.y * 1.45), laneDistM)) * slabFade;
        float transDistM = min(fract((alongM + macroN * 0.55) / 9.0), 1.0 - fract((alongM + macroN * 0.55) / 9.0)) * 9.0;
        float tarCrack = (1.0 - smoothstep(max(0.016, fw.x * 0.60), max(0.048, fw.x * 1.35), transDistM)) * slabFade;
        float groove = (0.5 + 0.5 * sin(alongM * 38.0)) * 0.042 * grooveFade;
        // Weathered grey aviation asphalt concrete (linear reflectance ~0.185, matching real aged runways like KSFO 28R)
        surfCol = vec3(0.182, 0.186, 0.194) + laneTone + (macroN - 0.5) * 0.056 + (midN - 0.5) * 0.036 + (grain - 0.5) * 0.048 - groove;
        surfCol = mix(surfCol, vec3(0.062, 0.064, 0.070), max(paveSeam * 0.55, tarCrack * 0.46));
        roughness = clamp(0.85 - 0.25 * max(paveSeam, tarCrack) + laneTone * 0.5, 0.52, 0.94);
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

    // Heavy multi-bogie vulcanized black rubber touchdown zone streaks (unmistakable real-airport scale cue!)
    float rubber = 0.0;
    if (paved && inMainPave > 0.01) {
        float tdzLe = smoothstep(70.0, 220.0, alongM - leDisp) * (1.0 - smoothstep(440.0, 920.0, alongM - leDisp));
        float tdzHe = smoothstep(70.0, 220.0, (L - alongM) - heDisp) * (1.0 - smoothstep(440.0, 920.0, (L - alongM) - heDisp));
        float tdz = clamp(tdzLe + tdzHe, 0.0, 1.0);
        // Fighter main gear (~3.0 m), heavy wide-body main bogies (~5.4 m) + centerline nosewheel rubber
        float trackNarrow = clamp(halfW * 0.16, 2.0, 3.6);
        float trackWide   = clamp(halfW * 0.29, 3.8, 6.8);
        float innerGear = exp(-pow((absY - trackNarrow) / 1.45, 2.0));
        float outerBogie = 0.85 * exp(-pow((absY - trackWide) / 1.95, 2.0));
        float centerTrack = 0.62 * exp(-pow(absY / 1.85, 2.0));
        // Elongated longitudinal skid streaks from individual tire spin-up touchdowns
        float fineSkids = 0.52 + 0.48 * fbm2(vec2(alongM * 0.024, acrossM * 1.55));
        float microSkids = 0.68 + 0.32 * valueNoise(vec2(alongM * 0.09, acrossM * 5.2));
        float rollTracks = 0.16 * (innerGear + 0.5 * centerTrack) * fineSkids;
        rubber = clamp((tdz * (innerGear + outerBogie + centerTrack) * fineSkids * microSkids * 0.86) + rollTracks, 0.0, 0.86);
        albedo = mix(albedo, vec3(0.030, 0.031, 0.034), rubber);
        roughness = mix(roughness, 0.42, rubber * 0.78);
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

    // Weather crisp ICAO/FAA markings realistically under heavy TDZ rubber & aggregate texture
    float paintWear = (1.0 - 0.48 * rubber) * (0.88 + 0.12 * midN);
    vec3 whiteCol = vec3(0.84, 0.835, 0.815) * paintWear;
    vec3 yellowCol = vec3(0.86, 0.62, 0.10) * paintWear;
    albedo = mix(albedo, whiteCol, whitePaint * 0.95);
    albedo = mix(albedo, yellowCol, yellowPaint * 0.93);
    roughness = mix(roughness, 0.74, max(whitePaint, yellowPaint) * 0.5);

    // Wet runway optics (Lekner & Dorf 1988 porous darkening + standing water puddle sheen from live precipitation)
    float puddleNoise = fbm2(vec2(alongM * 0.022, acrossM * 0.055) + vec2(7.3, 2.9));
    float wheelRut = exp(-pow((absY - clamp(halfW * 0.17, 2.2, 4.2)) / 2.6, 2.0));
    float puddle = smoothstep(0.32, 0.72, puddleNoise * 0.72 + midN * 0.18 + wheelRut * 0.24);
    float wetFilm = wet * (paved ? (0.48 + 0.52 * puddle) : 0.35);
    albedo *= mix(1.0, paved ? mix(0.56, 0.36, puddle) : 0.74, wetFilm);
    roughness = mix(roughness, paved ? mix(0.16, 0.032, puddle) : 0.42, wetFilm);

    // Lighting matching Earth.cpp (Sky::daylightAt sun + sky/ambient diffuse + micro-specular & wet Fresnel sky mirror)
    vec3 N = normalize(v_normalEcef);
    vec3 V = normalize(-v_posRelEye);
    float skyAmbScale = max(frame.sunColorVis.a, 0.05);

    float ndl = max(dot(N, Lsun), 0.0);
    float ndv = max(dot(N, V), 0.001);
    vec3 ambientCol = mix(vec3(0.55, 0.62, 0.85), vec3(0.92, 0.96, 1.00), daylight) * skyAmbScale;
    vec3 H = normalize(Lsun + V);
    float specPow = mix(10.0, 140.0, 1.0 - roughness);
    float f0 = mix(0.04, 0.02, wetFilm);
    float fresnel = f0 + (1.0 - f0) * pow(1.0 - ndv, 5.0);
    float spec = pow(max(dot(N, H), 0.0), specPow) * fresnel * ndl * mix(mix(0.28, 0.55, rubber), 2.1, wetFilm);
    // Wet pavement grazing Fresnel sky reflection: real standing water mirrors the bright sky dome above!
    float skyMirrorGain = max(skyAmbScale, 0.14 + 0.26 * daylight) * (0.85 + 0.75 * puddle);
    vec3 wetSkyCol = mix(vec3(0.34, 0.40, 0.49), vec3(0.58, 0.68, 0.82), daylight);
    vec3 wetSkyRefl = wetSkyCol * (skyMirrorGain * fresnel * wetFilm * 1.95);

    float shadowVis = (ndl > 0.01 && dist < 12000.0) ? evalSunShadow(v_eyePos) : 1.0;
    vec3 color = albedo * (ambientCol + sunCol * (ndl * shadowVis)) + sunCol * (spec * shadowVis) + wetSkyRefl;

    // True ICAO Annex 14 / FAA AC 150/5340-30J Bidirectional Runway Lighting + Wet-Pavement Specular Light Pillars
    // fwdDot > 0 => viewer looks LE -> HE (approaching LE, rolling out toward HE)
    // fwdDot < 0 => viewer looks HE -> LE (approaching HE, rolling out toward LE)
    if (lighted && paved && dist < 14000.0) {
        float nightBoost = mix(4.6, 0.42, smoothstep(0.08, 0.65, daylight)) * (1.0 + 0.50 * wet);
        float fwdDot = dot(viewDir, rwyFwd);
        float distToFarEnd = (fwdDot >= 0.0) ? (L - alongM) : alongM;
        float wetHalo = 1.0 + 1.45 * wetFilm;
        // Anisotropic wet-pavement reflection smear ("light pillars") stretching along the runway toward the approaching eye
        float pillarEnable = wetFilm * fresnel * (0.45 + 0.55 * puddle) * smoothstep(0.35, 0.92, abs(fwdDot));
        float pillarRipple = 0.68 + 0.32 * valueNoise(vec2(alongM * 0.45, acrossM * 3.8));
        float eyeSign = (fwdDot >= 0.0) ? -1.0 : 1.0; // direction from lamp BACK toward camera along runway axis
        vec3 emissive = vec3(0.0);

        // 1. Runway Edge Lights every 60 m at |across| = halfW + 1.6 m (ICAO: last 600 m toward FAR end = amber caution)
        if (alongM >= -24.0 && alongM <= L + 24.0 && abs(absY - (halfW + 1.6)) < 3.4 * wetHalo) {
            float cell = mod(alongM + 30.0, 60.0) - 30.0;
            float dyEdge = absY - (halfW + 1.6);
            float d2 = cell * cell + dyEdge * dyEdge;
            float rad = mix(0.34, 1.35, clamp(dist / 3500.0, 0.0, 1.0)) * (1.0 + 0.45 * wetFilm);
            float glow = exp(-d2 / (rad * rad));
            // Elongated wet reflection pillar stretching toward pilot from each edge lamp
            float alongToEye = cell * eyeSign;
            float pillar = (alongToEye > 0.0 && alongToEye < 28.0)
                ? (exp(-dyEdge * dyEdge / (0.85 * 0.85)) * exp(-alongToEye / (12.0 + 14.0 * puddle)) * pillarEnable * pillarRipple * 0.62)
                : 0.0;
            float cautionLen = min(600.0, 0.5 * L);
            bool caution = (L >= 1200.0) && (distToFarEnd < cautionLen);
            vec3 edgeCol = caution ? vec3(1.0, 0.62, 0.10) : vec3(1.0, 0.94, 0.78);
            emissive += edgeCol * (glow + pillar) * nightBoost;
        }

        // 2. True Split-Lens Bidirectional Threshold (GREEN on approach) / Runway-End (RED on rollout) Bars
        for (int endIdx = 0; endIdx < 2; ++endIdx) {
            float sEnd = (endIdx == 0) ? (alongM - leDisp) : ((L - alongM) - heDisp);
            float toEyeFromBar = (endIdx == 0) ? (sEnd * eyeSign) : (-sEnd * eyeSign);
            if ((abs(sEnd) < 2.6 * wetHalo || (toEyeFromBar > 0.0 && toEyeFromBar < 34.0 * wetFilm)) && absY < halfW) {
                float spacing = 3.0;
                float cy = mod(acrossM + 0.5 * spacing, spacing) - 0.5 * spacing;
                float d2 = sEnd * sEnd + cy * cy;
                float rad = mix(0.32, 1.15, clamp(dist / 3000.0, 0.0, 1.0)) * (1.0 + 0.45 * wetFilm);
                float glow = exp(-d2 / (rad * rad));
                float pillar = (toEyeFromBar > 0.0 && toEyeFromBar < 34.0)
                    ? (exp(-cy * cy / (0.95 * 0.95)) * exp(-toEyeFromBar / (14.0 + 18.0 * puddle)) * pillarEnable * pillarRipple * 0.75)
                    : 0.0;
                float approachAlign = (endIdx == 0) ? fwdDot : (-fwdDot);
                float dirGain = 0.18 + 0.82 * smoothstep(0.03, 0.22, abs(approachAlign));
                vec3 barCol = (approachAlign >= 0.0) ? vec3(0.08, 1.00, 0.34) : vec3(1.00, 0.10, 0.06);
                emissive += barCol * (glow + pillar) * nightBoost * dirGain;
            }
        }

        // 3. True Direction-Aware Runway Centerline Lights (ICAO Annex 14 §5.3.12):
        //    White -> alternating Red/White (900..300 m remaining) -> Solid Red (< 300 m remaining)
        if (halfW >= 18.0 && alongM >= leDisp + 10.0 && alongM <= L - heDisp - 10.0 && absY < 2.2 * wetHalo) {
            float stepM = 15.0;
            float lampIdx = floor((alongM - leDisp) / stepM + 0.5);
            float lampAlong = leDisp + lampIdx * stepM;
            float dAlong = alongM - lampAlong;
            float d2 = dAlong * dAlong + acrossM * acrossM;
            float rad = mix(0.24, 0.90, clamp(dist / 3000.0, 0.0, 1.0)) * (1.0 + 0.45 * wetFilm);
            float glow = exp(-d2 / (rad * rad));
            float clToEye = dAlong * eyeSign;
            float pillar = (clToEye > 0.0 && clToEye < 14.0)
                ? (exp(-acrossM * acrossM / (0.55 * 0.55)) * exp(-clToEye / (6.5 + 8.0 * puddle)) * pillarEnable * pillarRipple * 0.55)
                : 0.0;
            vec3 clCol = vec3(0.98, 0.96, 0.88);
            if (distToFarEnd < 300.0) {
                clCol = vec3(1.00, 0.12, 0.08);
            } else if (distToFarEnd < 900.0 && ((int(lampIdx) & 1) != 0)) {
                clCol = vec3(1.00, 0.12, 0.08);
            }
            emissive += clCol * (glow + pillar) * nightBoost * 0.85;
        }
        color += emissive;
    }

    color = color * fex + inScatter;
    float envDim = (frame.envScale.x > 0.001) ? frame.envScale.x : 1.0;

    float alpha = pow(vergeAlpha, 1.6) * distFade;
    if (alpha <= 0.002) discard;
    outColor = vec4(color * envDim, alpha);
}
