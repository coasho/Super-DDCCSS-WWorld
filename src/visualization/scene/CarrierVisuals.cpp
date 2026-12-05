#include "visualization/scene/CarrierVisuals.h"

#include "foundation/core/Log.h"
#include "visualization/scene/FlatGeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace fsim::world {

namespace {

constexpr float kPi = 3.14159265358979323846f;

// Material IDs packed into vertex attribute location 2 (inMat.x)
constexpr float kMatDeck      = 0.0f; // Flight deck nonskid asphalt + tire scuffs + panel grid
constexpr float kMatHull      = 1.0f; // US Navy Haze Gray steel hull/island/sponsons + plate seams + wet waterline
constexpr float kMatMarking   = 2.0f; // Painted flight deck stripes, foul lines, hull number 78, hazard chevrons
constexpr float kMatSteel     = 3.0f; // Weathered/brushed bare steel: catapults, JBDs, elevators, masts, weapon mounts
constexpr float kMatGlass     = 4.0f; // Glossy dark-tinted armored PriFly & navigation bridge glazing
constexpr float kMatSpyRadar  = 5.0f; // AN/SPY-6 octagonal phased-array composite radar faces
constexpr float kMatBootRed   = 6.0f; // Anti-fouling oxide red boot-topping & underwater hull
constexpr float kMatHangar    = 7.0f; // Recessed hangar bay interiors with subtle warm interior work lights

// ============================================================================
// Embedded GLSL GGX PBR + Procedural Micro-Detail Carrier Shader
// ============================================================================
const char* kCarrierPbrVertGlsl = R"GLSL(#version 450

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(std140, set = 0, binding = 0) uniform CarrierUbo {
    vec4 sunDirLocal;   // xyz = unit sun direction in ship frame, w = daylight (0..1)
    vec4 skyUpLocal;    // xyz = unit up in ship frame (~0,0,-1), w = simTimeS
    vec4 shipMotion;    // x = speedMs, y = seaState, z = deckHeightMslM, w = hazeStrength
    vec4 angledParams;  // x = rampStartXM, y = rampStartYM, z = cos(angledRad), w = sin(angledRad)
} ubo;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inMat;   // x = matId, y = metallic, z = roughness, w = bakedAO
layout(location = 3) in vec4 inColor; // rgb = linear base albedo, a = alpha

layout(location = 0) out vec3 v_posLocal;
layout(location = 1) out vec3 v_normalLocal;
layout(location = 2) out vec3 v_viewDirLocal;
layout(location = 3) out vec4 v_mat;
layout(location = 4) out vec4 v_color;
layout(location = 5) out float v_viewDist;

void main() {
    vec4 viewPos = pc.modelView * vec4(inPos, 1.0);
    mat3 mv3 = mat3(pc.modelView);
    v_viewDist = length(viewPos.xyz);
    v_viewDirLocal = normalize(transpose(mv3) * (-viewPos.xyz));
    v_posLocal = inPos;
    v_normalLocal = normalize(inNormal);
    v_mat = inMat;
    v_color = inColor;
    gl_Position = pc.projection * viewPos;
}
)GLSL";

const char* kCarrierPbrFragGlsl = R"GLSL(#version 450

layout(std140, set = 0, binding = 0) uniform CarrierUbo {
    vec4 sunDirLocal;   // xyz = unit sun direction in ship frame, w = daylight (0..1)
    vec4 skyUpLocal;    // xyz = unit up in ship frame (~0,0,-1), w = simTimeS
    vec4 shipMotion;    // x = speedMs, y = seaState, z = deckHeightMslM, w = hazeStrength
    vec4 angledParams;  // x = rampStartXM, y = rampStartYM, z = cos(angledRad), w = sin(angledRad)
} ubo;

layout(location = 0) in vec3 v_posLocal;
layout(location = 1) in vec3 v_normalLocal;
layout(location = 2) in vec3 v_viewDirLocal;
layout(location = 3) in vec4 v_mat;
layout(location = 4) in vec4 v_color;
layout(location = 5) in float v_viewDist;

layout(location = 0) out vec4 outColor;

float hash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

float vnoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash12(i);
    float b = hash12(i + vec2(1.0, 0.0));
    float c = hash12(i + vec2(0.0, 1.0));
    float d = hash12(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float fbm3(vec2 p) {
    float v = 0.0;
    float a = 0.5;
    for (int i = 0; i < 3; ++i) {
        v += a * vnoise(p);
        p = p * 2.07 + vec2(13.7, 7.3);
        a *= 0.5;
    }
    return v;
}

vec3 shoulderTone(vec3 x) {
    const float knee = 0.78;
    return mix(x, knee + (1.0 - knee) * (1.0 - exp(-(x - knee) / (1.0 - knee))), step(knee, x));
}

void main() {
    vec3 V = normalize(v_viewDirLocal);
    vec3 N = normalize(v_normalLocal);
    // Ship-frame normals are constructed outward; double-sided safe flip handles thin plates/markings cleanly.
    if (dot(N, V) < 0.0) N = -N;

    vec3 L = normalize(ubo.sunDirLocal.xyz);
    vec3 U = normalize(ubo.skyUpLocal.xyz);
    float daylight = clamp(ubo.sunDirLocal.w, 0.06, 1.0);
    int matId = int(v_mat.x + 0.5);
    float metallic = clamp(v_mat.y, 0.0, 1.0);
    float roughness = clamp(v_mat.z, 0.04, 0.98);
    float ao = clamp(v_mat.w, 0.15, 1.0);
    vec3 baseCol = v_color.rgb;
    vec3 emissive = vec3(0.0);

    // Distance fade for high-frequency micro-detail (prevents aliasing at > 3 km)
    float nearDetail = 1.0 - smoothstep(450.0, 2600.0, v_viewDist);

    // ------------------------------------------------------------------------
    // Procedural Material Micro-Detail Synthesis
    // ------------------------------------------------------------------------
    if (matId == 0) {
        // Flight deck nonskid asphalt grain + welded sub-plate seams + touchdown rubber tire skid streaks!
        vec2 xy = v_posLocal.xy;
        float macroWear = fbm3(xy * 0.032 + vec2(4.1, 9.2));
        float fineGrit = vnoise(xy * 3.8) * 0.65 + vnoise(xy * 11.5) * 0.35;

        // 6m x 4m deck plate expansion grid
        vec2 cell = fract(xy / vec2(6.0, 4.0));
        float seamX = 1.0 - smoothstep(0.0, 0.025, min(cell.x, 1.0 - cell.x));
        float seamY = 1.0 - smoothstep(0.0, 0.032, min(cell.y, 1.0 - cell.y));
        float seam = max(seamX, seamY) * 0.22 * nearDetail;
        float panelTone = (hash12(floor(xy / vec2(6.0, 4.0))) - 0.5) * 0.09;

        // Angled landing strip coordinates for realistic rubber tire touchdown scuffs
        vec2 dAng = xy - ubo.angledParams.xy;
        float ca = ubo.angledParams.z;
        float sa = ubo.angledParams.w;
        float along = dAng.x * ca + dAng.y * sa;
        float crossM = -dAng.x * sa + dAng.y * ca;

        float zoneAlong = smoothstep(14.0, 42.0, along) * (1.0 - smoothstep(92.0, 145.0, along));
        float zoneCross = exp(-0.5 * (crossM / 4.8) * (crossM / 4.8));
        float tireTracks = exp(-0.5 * pow((abs(crossM) - 1.65) / 1.35, 2.0)) * 0.72 +
                           exp(-0.5 * pow(crossM / 2.2, 2.0)) * 0.45;
        float streakNoise = fbm3(vec2(along * 0.055, crossM * 0.65 + 3.0));
        float rubberScuff = clamp(zoneAlong * (0.45 * zoneCross + 0.75 * tireTracks) *
                                  smoothstep(0.30, 0.78, streakNoise), 0.0, 0.85);

        // Subtle oil/jet-blast darkening near bow catapult launch areas
        float bowBlast = smoothstep(38.0, 66.0, xy.x) * (1.0 - smoothstep(95.0, 140.0, xy.x)) *
                         (exp(-0.5 * pow((xy.y - 9.5) / 3.2, 2.0)) + exp(-0.5 * pow((xy.y + 6.5) / 3.2, 2.0))) * 0.28;

        baseCol *= (0.86 + 0.26 * macroWear + panelTone);
        baseCol *= mix(1.0, 0.88 + 0.24 * fineGrit, nearDetail);
        baseCol *= (1.0 - seam);
        // Dark vulcanized rubber streaks & smoother sheen where rubber builds up
        baseCol = mix(baseCol, vec3(0.032, 0.035, 0.040), rubberScuff * 0.68);
        baseCol *= (1.0 - bowBlast);
        roughness = clamp(roughness + (fineGrit - 0.5) * 0.14 * nearDetail - rubberScuff * 0.16, 0.44, 0.94);

        // Subtle analytical micro-normal grit perturbation for sun grazing sparkle
        float gx = (vnoise(xy * 5.2 + vec2(0.15, 0.0)) - vnoise(xy * 5.2 - vec2(0.15, 0.0))) * 0.14 * nearDetail;
        float gy = (vnoise(xy * 5.2 + vec2(0.0, 0.15)) - vnoise(xy * 5.2 - vec2(0.0, 0.15))) * 0.14 * nearDetail;
        N = normalize(N + vec3(gx, gy, 0.0));
    } else if (matId == 1) {
        // US Navy Haze Gray steel hull, island, and sponsons: welded plate strakes + salt weathering + wet waterline
        vec2 uvSide = vec2(v_posLocal.x + v_posLocal.y * 0.45, v_posLocal.z);
        float strakeY = fract(uvSide.y / 2.4);
        float buttX = fract(uvSide.x / 9.0);
        float weldH = 1.0 - smoothstep(0.0, 0.03, min(strakeY, 1.0 - strakeY));
        float weldV = 1.0 - smoothstep(0.0, 0.015, min(buttX, 1.0 - buttX));
        float plateVar = (hash12(floor(vec2(uvSide.x / 9.0, uvSide.y / 2.4))) - 0.5) * 0.075;
        float weather = fbm3(uvSide * 0.08 + vec2(1.7, 5.1));
        // Subtle vertical salt/water-runoff streaks below scuppers
        float runoff = smoothstep(0.55, 0.85, fbm3(vec2(uvSide.x * 0.45, uvSide.y * 0.05))) * 0.10;

        baseCol *= (0.93 + 0.14 * weather + plateVar - runoff);
        baseCol *= (1.0 - max(weldH * 0.12, weldV * 0.08) * nearDetail);

        // Waterline splash wetness band (z near 0.0, where ship +z is down)
        float wetBand = smoothstep(-3.2, 0.4, v_posLocal.z);
        baseCol *= mix(1.0, 0.72, wetBand);
        roughness = mix(roughness, 0.16, wetBand);
    } else if (matId == 2) {
        // Painted markings / hull number 78: crisp high-contrast paint with light nonskid wear
        float grain = vnoise(v_posLocal.xy * 4.5 + v_posLocal.z * 2.0);
        baseCol *= mix(1.0, 0.90 + 0.16 * grain, nearDetail);
        roughness = clamp(roughness + (grain - 0.5) * 0.10 * nearDetail, 0.35, 0.85);
    } else if (matId == 3) {
        // Weathered bare/brushed steel: catapult tracks, shuttles, JBDs, elevators, mast
        float brush = fbm3(vec2(v_posLocal.x * 1.4, v_posLocal.y * 0.45 + v_posLocal.z * 0.8));
        baseCol *= (0.86 + 0.28 * brush);
        roughness = clamp(roughness + (brush - 0.5) * 0.18, 0.18, 0.62);
    } else if (matId == 4) {
        // Glossy tinted armored PriFly & Navigation Bridge windows
        roughness = 0.05;
        metallic = 0.16;
    } else if (matId == 5) {
        // AN/SPY-6 octagonal phased-array radar panels (fine T/R module grid)
        vec2 grid = fract((v_posLocal.xz + v_posLocal.yz) * 2.2);
        float micro = (smoothstep(0.06, 0.14, grid.x) * smoothstep(0.06, 0.14, grid.y));
        baseCol *= mix(0.90, 1.03, micro * nearDetail + (1.0 - nearDetail));
    } else if (matId == 6) {
        // Anti-fouling oxide red boot-topping + glossy wet splash line at waterline
        float splash = smoothstep(0.50, 0.86, fbm3(vec2(v_posLocal.x * 0.35 - ubo.skyUpLocal.w * 0.4, v_posLocal.z * 1.6)));
        float waterlineLine = exp(-pow((v_posLocal.z - 0.2) / 0.85, 2.0));
        baseCol = mix(baseCol, vec3(0.75, 0.82, 0.86), waterlineLine * splash * 0.38);
        roughness = mix(0.38, 0.12, smoothstep(-1.5, 1.0, v_posLocal.z));
    } else if (matId == 7) {
        // Recessed hangar bay interior with warm overhead deck lights
        float bayGlow = smoothstep(-5.5, -13.5, v_posLocal.z);
        emissive = vec3(0.42, 0.31, 0.16) * bayGlow * (0.35 + 0.65 * (1.0 - daylight));
    }

    // ------------------------------------------------------------------------
    // Cook-Torrance GGX Direct Sunlight + Maritime Sky/Ocean Hemisphere IBL
    // ------------------------------------------------------------------------
    vec3 F0 = mix(vec3(0.04), baseCol, metallic);
    if (matId == 4) F0 = vec3(0.09, 0.11, 0.12); // Armored reflective glazing
    vec3 diffCol = baseCol * (1.0 - metallic);

    float ndl = max(dot(N, L), 0.0);
    float ndv = max(dot(N, V), 0.001);
    vec3 H = normalize(L + V);
    float ndh = max(dot(N, H), 0.0);
    float vdh = max(dot(V, H), 0.0);

    float a = max(roughness * roughness, 0.018);
    float a2 = a * a;
    float denom = ndh * ndh * (a2 - 1.0) + 1.0;
    float D = a2 / (3.14159265 * denom * denom + 1e-6);
    float kG = (roughness + 1.0);
    kG = (kG * kG) / 8.0;
    float G = (ndv / (ndv * (1.0 - kG) + kG)) * (ndl / (ndl * (1.0 - kG) + kG + 1e-5));
    vec3 F = F0 + (vec3(1.0) - F0) * pow(1.0 - vdh, 5.0);
    vec3 specBrdf = (D * G * F) / max(4.0 * ndv * ndl, 0.001);

    float sunElev = clamp(dot(L, U), 0.0, 1.0);
    vec3 sunTint = mix(vec3(1.00, 0.82, 0.64), vec3(1.00, 0.98, 0.94), smoothstep(0.06, 0.42, sunElev));
    vec3 sunCol = sunTint * (2.65 * daylight);
    vec3 direct = (diffCol / 3.14159265 + specBrdf) * sunCol * ndl;

    // 3-zone maritime sky / horizon / cobalt-ocean bounce IBL (keeps sponson undersides richly lit!)
    vec3 Rvec = reflect(-V, N);
    float rUp = dot(Rvec, U);
    float nUp = dot(N, U);
    vec3 skyZenith = vec3(0.28, 0.52, 0.88) * daylight;
    vec3 skyHorizon = vec3(0.68, 0.78, 0.90) * daylight;
    vec3 oceanBounce = vec3(0.09, 0.24, 0.38) * daylight;

    float hWidth = mix(0.06, 0.45, roughness);
    float skyMask = smoothstep(-hWidth, hWidth, rUp);
    vec3 upperEnv = mix(skyHorizon, skyZenith, pow(clamp(rUp, 0.0, 1.0), 0.65));
    vec3 lowerEnv = mix(skyHorizon * 0.52, oceanBounce * 1.45, smoothstep(0.0, -0.45, rUp));
    vec3 envRefl = mix(lowerEnv, upperEnv, skyMask);

    // Subtle solar aureole on glossy bridge windows & wet waterline
    float rdotS = max(dot(Rvec, L), 0.0);
    float glintExp = mix(140.0, 8.0, roughness * roughness);
    envRefl += sunTint * pow(rdotS, glintExp) * mix(1.4, 0.12, roughness) * daylight;

    vec3 Fenv = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(1.0 - ndv, 5.0);
    float specWeight = mix(1.0, 0.32, roughness * roughness);
    vec3 hemiDiff = mix(oceanBounce * 0.92, mix(skyHorizon * 0.62, skyZenith * 0.72, 0.5), 0.5 + 0.5 * nUp);
    // Warm fill bounce so shadow faces on Haze Gray steel stay readable and realistic
    vec3 ambient = diffCol * (hemiDiff * 0.78 + vec3(0.075, 0.085, 0.098) * daylight) * ao
                 + Fenv * envRefl * (specWeight * (0.45 + 0.55 * ao));

    vec3 color = direct * (0.35 + 0.65 * ao) + ambient + emissive;

    // Subtle Hoffman-Preetham marine aerial perspective matching ocean.frag / Scattering.cpp
    float hazeAmt = clamp(ubo.shipMotion.w, 0.0, 1.0);
    if (hazeAmt > 0.01 && v_viewDist > 50.0) {
        const vec3 betaR = vec3(5.8e-6, 13.5e-6, 33.1e-6);
        const float betaM = 4.0e-6;
        vec3 betaT = betaR + vec3(betaM);
        float path = min(v_viewDist, 8000.0 / max(abs(dot(-V, U)), 0.04));
        vec3 fex = exp(-betaT * path);
        vec3 hazeCol = mix(vec3(0.46, 0.62, 0.80), vec3(0.76, 0.82, 0.88), 0.45) * (0.68 * daylight);
        color = mix(color, color * fex + hazeCol * (vec3(1.0) - fex), hazeAmt);
    }

    outColor = vec4(shoulderTone(max(color, vec3(0.0))), v_color.a);
}
)GLSL";

// ============================================================================
// Embedded GLSL Dynamic Ocean-Surface Kelvin V-Wake, Bow Spray & Prop Wash Shader
// ============================================================================
const char* kCarrierWakeVertGlsl = R"GLSL(#version 450

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(std140, set = 0, binding = 0) uniform CarrierUbo {
    vec4 sunDirLocal;   // xyz = unit sun direction in ship frame, w = daylight (0..1)
    vec4 skyUpLocal;    // xyz = unit up in ship frame (~0,0,-1), w = simTimeS
    vec4 shipMotion;    // x = speedMs, y = seaState, z = deckHeightMslM, w = hazeStrength
    vec4 angledParams;  // x = rampStartXM, y = rampStartYM, z = cos(angledRad), w = sin(angledRad)
} ubo;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec2 inWakeCoord; // ship-local (x fwd, y stbd) in metres

layout(location = 0) out vec2 v_xy;
layout(location = 1) out float v_viewDist;

void main() {
    vec4 viewPos = pc.modelView * vec4(inPos, 1.0);
    v_xy = inWakeCoord;
    v_viewDist = length(viewPos.xyz);
    gl_Position = pc.projection * viewPos;
}
)GLSL";

const char* kCarrierWakeFragGlsl = R"GLSL(#version 450

layout(std140, set = 0, binding = 0) uniform CarrierUbo {
    vec4 sunDirLocal;   // xyz = unit sun direction in ship frame, w = daylight (0..1)
    vec4 skyUpLocal;    // xyz = unit up in ship frame (~0,0,-1), w = simTimeS
    vec4 shipMotion;    // x = speedMs, y = seaState, z = deckHeightMslM, w = hazeStrength
    vec4 angledParams;  // x = rampStartXM, y = rampStartYM, z = cos(angledRad), w = sin(angledRad)
} ubo;

layout(location = 0) in vec2 v_xy;
layout(location = 1) in float v_viewDist;

layout(location = 0) out vec4 outColor;

float hash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

float vnoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash12(i), hash12(i + vec2(1.0, 0.0)), u.x),
               mix(hash12(i + vec2(0.0, 1.0)), hash12(i + vec2(1.0, 1.0)), u.x), u.y);
}

float fbm4(vec2 p) {
    const mat2 rot = mat2(0.8, -0.6, 0.6, 0.8);
    float v = 0.0;
    float a = 0.5;
    for (int i = 0; i < 4; ++i) {
        v += a * vnoise(p);
        p = rot * p * 2.09 + vec2(19.3, 11.7);
        a *= 0.5;
    }
    return v;
}

float hullHalfBeam(float x) {
    const float halfW = 20.4;
    if (x > 95.0) {
        float t = clamp((x - 95.0) / (166.4 - 95.0), 0.0, 1.0);
        return halfW * (1.0 - 0.90 * t * t);
    }
    if (x < -115.0) {
        float t = clamp((-115.0 - x) / (166.4 - 115.0), 0.0, 1.0);
        return halfW * (1.0 - 0.30 * t);
    }
    return halfW;
}

void main() {
    float x = v_xy.x;
    float y = v_xy.y;
    float ay = abs(y);
    float speed = max(ubo.shipMotion.x, 2.5);
    float speed01 = smoothstep(0.5, 8.0, speed);
    float t = ubo.skyUpLocal.w;
    float daylight = clamp(ubo.sunDirLocal.w, 0.08, 1.0);

    // Smooth boundary mask well inside wake skirt bounds [-650..205] x [-210..210]
    float edgeMask = smoothstep(-645.0, -520.0, x) * (1.0 - smoothstep(182.0, 202.0, x))
                   * (1.0 - smoothstep(155.0, 205.0, ay));
    if (edgeMask <= 0.001) discard;

    // Advect foam texture astern (-x) at ship speed so wake flows physically past the hull!
    vec2 flowUv = vec2((x + t * speed * 0.85) * 0.048, y * 0.055);
    float froth = fbm4(flowUv);
    float fineLace = fbm4(flowUv * 2.85 + vec2(t * 0.35, -t * 0.15));
    float laceMask = smoothstep(0.26, 0.72, froth * 0.62 + fineLace * 0.52);

    // 1. Waterline hull foam collar (always subtly active from sea wave slap, stronger at steaming speed)
    float hb = hullHalfBeam(clamp(x, -166.4, 166.4));
    float alongHull = smoothstep(-170.0, -158.0, x) * (1.0 - smoothstep(160.0, 170.0, x));
    float distToHull = abs(ay - hb);
    float collarW = mix(2.2, 6.2, speed01) + 2.2 * froth;
    float hullCollar = alongHull * exp(-pow(distToHull / collarW, 2.0)) * (0.45 + 0.55 * fineLace);
    // Clip interior inside waterline hull so wake never bleeds inside dry interior
    float insideHull = smoothstep(-164.0, -155.0, x) * (1.0 - smoothstep(155.0, 165.0, x))
                     * (1.0 - smoothstep(hb - 2.0, hb + 0.8, ay));

    // 2. Curling frothy bow wave & shoulder spray at stem (+166 m)
    float bowAhead = 167.5 - x;
    float bowZone = smoothstep(-5.0, 6.0, bowAhead) * (1.0 - smoothstep(32.0, 95.0, bowAhead));
    float bowCurveY = sqrt(max(bowAhead + 2.5, 0.0)) * 3.1 + 1.8;
    float bowSpray = bowZone * exp(-pow((ay - bowCurveY) / (3.8 + 0.055 * max(bowAhead, 0.0)), 2.0))
                   * (0.55 + 0.65 * froth) * (0.45 + 0.55 * speed01);

    // 3. Expanding 19.5-deg Lord Kelvin V-Wake arms (tan(19.47 deg) = 0.35355)
    float dBow = max(162.0 - x, 0.0);
    float kelvinY = 8.0 + dBow * 0.35355;
    float armWidth = 6.5 + dBow * 0.048;
    float armDist = abs(ay - kelvinY);
    float wavePhase = cos(dBow * 0.145 - ay * 0.19 - t * speed * 0.14 + froth * 2.4);
    float crestLine = smoothstep(0.10, 0.92, 0.5 + 0.5 * wavePhase);
    float secondaryArm = exp(-pow((ay - kelvinY * 0.72) / (armWidth * 0.9), 2.0)) * 0.45;
    float kelvinFade = smoothstep(12.0, 55.0, dBow) * (1.0 - smoothstep(360.0, 620.0, dBow));
    float kelvinWake = kelvinFade * (exp(-pow(armDist / armWidth, 2.0)) * (0.45 + 0.55 * crestLine) + secondaryArm)
                     * (0.42 + 0.68 * laceMask) * (0.35 + 0.65 * speed01);

    // 4. Turbulent churning twin-screw propeller wash trail directly behind stern transom (-166 m .. -620 m)
    float dStern = max(-162.0 - x, 0.0);
    float sternMask = smoothstep(-4.0, 14.0, dStern) * (1.0 - smoothstep(260.0, 610.0, dStern));
    float washHalfW = 14.5 + dStern * 0.042;
    float washProfile = exp(-pow(ay / washHalfW, 2.2));
    // Distinct twin-shaft turbulent whitecore jets near stern
    float shaftJets = (exp(-pow((ay - 6.8) / (3.8 + dStern * 0.015), 2.0)) +
                       exp(-pow((ay + 0.0) / (5.5 + dStern * 0.02), 2.0)) * 0.55) *
                      (1.0 - smoothstep(120.0, 320.0, dStern));
    float propChurn = sternMask * (washProfile * (0.52 + 0.65 * laceMask) + shaftJets * (0.50 + 0.50 * fineLace))
                    * (0.40 + 0.60 * speed01);
    // Submerged aerated emerald-turquoise bubble plume extending wider & farther than white surface froth
    float bubblePlume = sternMask * exp(-pow(ay / (washHalfW * 1.48), 2.0))
                      * (0.55 + 0.45 * froth) * (0.45 + 0.55 * speed01);

    // Combine surface white froth & turquoise bubble plume
    float whiteFoam = clamp((hullCollar * 0.85 + bowSpray * 1.15 + kelvinWake * 0.62 + propChurn * 0.92) * (1.0 - insideHull), 0.0, 1.0);
    float turquoise = clamp((bubblePlume * 0.65 + kelvinWake * 0.25) * (1.0 - insideHull), 0.0, 0.82);

    float totalAlpha = clamp(max(whiteFoam * 0.92, turquoise * 0.58) * edgeMask, 0.0, 0.94);
    if (totalAlpha < 0.015) discard;

    // Physically lit frothy white + aerated turquoise color harmonized with ocean & daylight
    vec3 L = normalize(ubo.sunDirLocal.xyz);
    vec3 U = normalize(ubo.skyUpLocal.xyz);
    float sunFactor = clamp(dot(L, U), 0.0, 1.0);
    vec3 sunTint = mix(vec3(0.95, 0.86, 0.76), vec3(1.00, 0.99, 0.97), smoothstep(0.08, 0.40, sunFactor));
    vec3 foamWhite = sunTint * (0.86 * daylight) + vec3(0.08, 0.14, 0.22) * daylight;
    vec3 bubbleTurq = vec3(0.09, 0.48, 0.54) * (0.78 * daylight) + vec3(0.04, 0.16, 0.22) * daylight;

    float whiteRatio = clamp(whiteFoam / max(whiteFoam + turquoise * 0.55, 1e-4), 0.0, 1.0);
    vec3 col = mix(bubbleTurq, foamWhite, smoothstep(0.18, 0.72, whiteRatio));

    // Distance fade/haze
    float distFade = 1.0 - smoothstep(4500.0, 12000.0, v_viewDist);
    outColor = vec4(col, totalAlpha * distFade);
}
)GLSL";

// ============================================================================
// Procedural Mesh Builders
// ============================================================================
struct CarrierMeshBuilder {
    std::vector<vsg::vec3>& verts;
    std::vector<vsg::vec3>& norms;
    std::vector<vsg::vec4>& mats;
    std::vector<vsg::vec4>& cols;

    void emitTri(const vsg::vec3& a, const vsg::vec3& b, const vsg::vec3& c,
                 const vsg::vec4& color, const vsg::vec4& mat) {
        const vsg::vec3 ab = b - a;
        const vsg::vec3 ac = c - a;
        vsg::vec3 n = vsg::cross(ab, ac);
        const float len = vsg::length(n);
        n = len > 1e-6f ? (n / len) : vsg::vec3(0.0f, 0.0f, -1.0f);
        verts.push_back(a); verts.push_back(b); verts.push_back(c);
        norms.push_back(n); norms.push_back(n); norms.push_back(n);
        mats.push_back(mat); mats.push_back(mat); mats.push_back(mat);
        cols.push_back(color); cols.push_back(color); cols.push_back(color);
    }

    void emitQuad(const vsg::vec3& a, const vsg::vec3& b, const vsg::vec3& c, const vsg::vec3& d,
                  const vsg::vec4& color, const vsg::vec4& mat) {
        emitTri(a, b, c, color, mat);
        emitTri(a, c, d, color, mat);
    }

    void emitQuadExplicitNormal(const vsg::vec3& a, const vsg::vec3& b, const vsg::vec3& c, const vsg::vec3& d,
                                const vsg::vec3& n, const vsg::vec4& color, const vsg::vec4& mat) {
        const vsg::vec3 pts[6] = {a, b, c, a, c, d};
        for (const auto& p : pts) {
            verts.push_back(p);
            norms.push_back(n);
            mats.push_back(mat);
            cols.push_back(color);
        }
    }

    static vsg::vec4 withAo(const vsg::vec4& mat, float aoScale) noexcept {
        return vsg::vec4(mat.x, mat.y, mat.z, std::clamp(mat.w * aoScale, 0.15f, 1.0f));
    }

    void emitBox(float x0, float x1, float y0, float y1, float zTop, float zBot,
                 const vsg::vec4& color, const vsg::vec4& mat) {
        // Ship body frame: +x fwd, +y starboard, +z down (so zTop < zBot)
        const vsg::vec3 t00(x0, y0, zTop), t10(x1, y0, zTop), t11(x1, y1, zTop), t01(x0, y1, zTop);
        const vsg::vec3 b00(x0, y0, zBot), b10(x1, y0, zBot), b11(x1, y1, zBot), b01(x0, y1, zBot);
        emitQuad(t00, t01, t11, t10, color, withAo(mat, 1.00f)); // Top (-z = up)
        emitQuad(b00, b10, b11, b01, color, withAo(mat, 0.62f)); // Bottom (+z = down)
        emitQuad(t10, t11, b11, b10, color, withAo(mat, 0.94f)); // Bow (+x)
        emitQuad(t01, t00, b00, b01, color, withAo(mat, 0.84f)); // Stern (-x)
        emitQuad(t11, t01, b01, b11, color, withAo(mat, 0.90f)); // Starboard (+y)
        emitQuad(t00, t10, b10, b00, color, withAo(mat, 0.88f)); // Port (-y)
    }

    // Tapered frustum / stealth-tumbled prism (for Ford-class island, radar mast, bulbous bow)
    void emitFrustum(float tx0, float tx1, float ty0, float ty1, float zTop,
                     float bx0, float bx1, float by0, float by1, float zBot,
                     const vsg::vec4& color, const vsg::vec4& mat) {
        const vsg::vec3 t00(tx0, ty0, zTop), t10(tx1, ty0, zTop), t11(tx1, ty1, zTop), t01(tx0, ty1, zTop);
        const vsg::vec3 b00(bx0, by0, zBot), b10(bx1, by0, zBot), b11(bx1, by1, zBot), b01(bx0, by1, zBot);
        emitQuad(t00, t01, t11, t10, color, withAo(mat, 1.00f));
        emitQuad(b00, b10, b11, b01, color, withAo(mat, 0.65f));
        emitQuad(t10, t11, b11, b10, color, withAo(mat, 0.94f));
        emitQuad(t01, t00, b00, b01, color, withAo(mat, 0.85f));
        emitQuad(t11, t01, b01, b11, color, withAo(mat, 0.90f));
        emitQuad(t00, t10, b10, b00, color, withAo(mat, 0.88f));
    }

    // Vertical cylinder/octagonal radome (TACAN, CIWS Phalanx, SATCOM domes)
    void emitOctCylinder(float cx, float cy, float rTop, float rBot, float zTop, float zBot,
                         int segs, const vsg::vec4& color, const vsg::vec4& mat) {
        const vsg::vec3 topC(cx, cy, zTop);
        for (int s = 0; s < segs; ++s) {
            const float a0 = 2.0f * kPi * static_cast<float>(s) / static_cast<float>(segs);
            const float a1 = 2.0f * kPi * static_cast<float>(s + 1) / static_cast<float>(segs);
            const float c0 = std::cos(a0), s0 = std::sin(a0);
            const float c1 = std::cos(a1), s1 = std::sin(a1);
            const vsg::vec3 t0(cx + rTop * c0, cy + rTop * s0, zTop);
            const vsg::vec3 t1(cx + rTop * c1, cy + rTop * s1, zTop);
            const vsg::vec3 b0(cx + rBot * c0, cy + rBot * s0, zBot);
            const vsg::vec3 b1(cx + rBot * c1, cy + rBot * s1, zBot);
            // Side face (outward normal radial)
            emitQuad(t0, t1, b1, b0, color, withAo(mat, 0.92f));
            // Top cap (-z = up)
            if (rTop > 0.01f) emitTri(topC, t0, t1, color, mat);
        }
    }

    void emitDeckStrip(const effects::CarrierGeometry& g, double along0, double along1,
                       double crossCenter, double halfWidth, float zLiftM,
                       const vsg::vec4& color, const vsg::vec4& mat) {
        double x00 = 0, y00 = 0, x01 = 0, y01 = 0, x11 = 0, y11 = 0, x10 = 0, y10 = 0;
        g.angledToShipXY(along0, crossCenter - halfWidth, x00, y00);
        g.angledToShipXY(along0, crossCenter + halfWidth, x01, y01);
        g.angledToShipXY(along1, crossCenter + halfWidth, x11, y11);
        g.angledToShipXY(along1, crossCenter - halfWidth, x10, y10);
        const float z = static_cast<float>(-g.deckHeightMslM - static_cast<double>(zLiftM));
        emitQuadExplicitNormal(
            vsg::vec3(static_cast<float>(x00), static_cast<float>(y00), z),
            vsg::vec3(static_cast<float>(x01), static_cast<float>(y01), z),
            vsg::vec3(static_cast<float>(x11), static_cast<float>(y11), z),
            vsg::vec3(static_cast<float>(x10), static_cast<float>(y10), z),
            vsg::vec3(0.0f, 0.0f, -1.0f), color, mat);
    }

    // Crisp vector-quad US Navy stencil digit ('7' or '8') in any 3-D plane (origin = bottom-left of glyph)
    void emitStencilDigit(char digit, const vsg::vec3& origin, const vsg::vec3& rightAxis,
                          const vsg::vec3& upAxis, const vsg::vec3& normal,
                          float w, float h, float t,
                          const vsg::vec4& color, const vsg::vec4& mat) {
        auto bar = [&](float u0, float v0, float u1, float v1) {
            const vsg::vec3 a = origin + rightAxis * (u0 * w) + upAxis * (v0 * h);
            const vsg::vec3 b = origin + rightAxis * (u1 * w) + upAxis * (v0 * h);
            const vsg::vec3 c = origin + rightAxis * (u1 * w) + upAxis * (v1 * h);
            const vsg::vec3 d = origin + rightAxis * (u0 * w) + upAxis * (v1 * h);
            emitQuadExplicitNormal(a, b, c, d, normal, color, mat);
        };
        const float tw = t / std::max(w, 0.01f);
        const float th = t / std::max(h, 0.01f);
        if (digit == '7') {
            // Top bar + diagonal naval stencil stem from top-right to bottom-left-mid
            bar(0.0f, 1.0f - th, 1.0f, 1.0f);
            bar(0.0f, 1.0f - th * 1.9f, tw * 0.9f, 1.0f - th); // Navy serif tick
            const vsg::vec3 p0 = origin + rightAxis * (1.0f * w) + upAxis * ((1.0f - th) * h);
            const vsg::vec3 p1 = origin + rightAxis * ((1.0f - tw * 1.15f) * w) + upAxis * ((1.0f - th) * h);
            const vsg::vec3 p2 = origin + rightAxis * (0.22f * w);
            const vsg::vec3 p3 = origin + rightAxis * ((0.22f + tw * 1.15f) * w);
            emitQuadExplicitNormal(p2, p3, p0, p1, normal, color, mat);
        } else if (digit == '8') {
            bar(0.06f, 1.0f - th, 0.94f, 1.0f);               // Top
            bar(0.08f, 0.5f - th * 0.5f, 0.92f, 0.5f + th * 0.5f); // Middle
            bar(0.06f, 0.0f, 0.94f, th);                      // Bottom
            bar(0.0f, th * 0.6f, tw, 1.0f - th * 0.6f);       // Left
            bar(1.0f - tw, th * 0.6f, 1.0f, 1.0f - th * 0.6f);// Right
        }
    }

    void emitHullNumber78(const vsg::vec3& center, const vsg::vec3& rightAxis,
                          const vsg::vec3& upAxis, const vsg::vec3& normal,
                          float height, const vsg::vec4& color, const vsg::vec4& mat) {
        const float dw = height * 0.56f;
        const float gap = height * 0.16f;
        const float totalW = dw * 2.0f + gap;
        const float stroke = height * 0.16f;
        const vsg::vec3 o7 = center - rightAxis * (totalW * 0.5f) - upAxis * (height * 0.5f);
        const vsg::vec3 o8 = o7 + rightAxis * (dw + gap);
        emitStencilDigit('7', o7, rightAxis, upAxis, normal, dw, height, stroke, color, mat);
        emitStencilDigit('8', o8, rightAxis, upAxis, normal, dw, height, stroke, color, mat);
    }
};

void writeQuadRaw(vsg::vec3* outV, vsg::vec4* outC, std::size_t& idx, std::size_t maxV,
                  const vsg::vec3& a, const vsg::vec3& b, const vsg::vec3& c, const vsg::vec3& d,
                  const vsg::vec4& color) noexcept {
    if (idx + 6u > maxV) return;
    outV[idx + 0] = a; outV[idx + 1] = b; outV[idx + 2] = c;
    outV[idx + 3] = a; outV[idx + 4] = c; outV[idx + 5] = d;
    for (std::size_t k = 0; k < 6u; ++k) outC[idx + k] = color;
    idx += 6u;
}

void writeRibbonSegment(vsg::vec3* outV, vsg::vec4* outC, std::size_t& idx, std::size_t maxV,
                        const vsg::vec3& p0, const vsg::vec3& p1, float halfWidth,
                        const vsg::vec4& color) noexcept {
    const vsg::vec3 d = p1 - p0;
    const float horiz = std::hypot(d.x, d.y);
    vsg::vec3 side(0.0f, halfWidth, 0.0f);
    if (horiz > 1e-4f) {
        side = vsg::vec3(-d.y / horiz * halfWidth, d.x / horiz * halfWidth, 0.0f);
    }
    // Winding gives -z (UP in ship frame) normal
    writeQuadRaw(outV, outC, idx, maxV, p0 - side, p0 + side, p1 + side, p1 - side, color);
}

struct CarrierPipelines {
    vsg::ref_ptr<vsg::DescriptorSetLayout> uboLayout;
    vsg::ref_ptr<vsg::PipelineLayout> pipelineLayout;
    vsg::ref_ptr<vsg::BindGraphicsPipeline> bindPbr;
    vsg::ref_ptr<vsg::BindGraphicsPipeline> bindWake;
    bool valid = false;

    CarrierPipelines() {
        auto compiler = vsg::ShaderCompiler::create();
        if (!compiler || !compiler->supported()) return;

        auto pbrVert = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main", kCarrierPbrVertGlsl);
        auto pbrFrag = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", kCarrierPbrFragGlsl);
        vsg::ShaderStages pbrStages{pbrVert, pbrFrag};
        if (!compiler->compile(pbrStages)) {
            LOG_WARN("world") << "CarrierVisuals PBR shader failed to compile; falling back to flat geometry";
            return;
        }

        auto wakeVert = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main", kCarrierWakeVertGlsl);
        auto wakeFrag = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", kCarrierWakeFragGlsl);
        vsg::ShaderStages wakeStages{wakeVert, wakeFrag};
        if (!compiler->compile(wakeStages)) {
            LOG_WARN("world") << "CarrierVisuals wake shader failed to compile; falling back to flat geometry";
            return;
        }

        const VkShaderStageFlags both = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        uboLayout = vsg::DescriptorSetLayout::create(
            vsg::DescriptorSetLayoutBindings{{0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, both, nullptr}});
        pipelineLayout = vsg::PipelineLayout::create(
            vsg::DescriptorSetLayouts{uboLayout},
            vsg::PushConstantRanges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}});

        // 1. Opaque PBR Carrier Pipeline
        {
            vsg::VertexInputState::Bindings bindings{
                VkVertexInputBindingDescription{0, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
                VkVertexInputBindingDescription{1, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
                VkVertexInputBindingDescription{2, sizeof(vsg::vec4), VK_VERTEX_INPUT_RATE_VERTEX},
                VkVertexInputBindingDescription{3, sizeof(vsg::vec4), VK_VERTEX_INPUT_RATE_VERTEX}};
            vsg::VertexInputState::Attributes attribs{
                VkVertexInputAttributeDescription{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                VkVertexInputAttributeDescription{1, 1, VK_FORMAT_R32G32B32_SFLOAT, 0},
                VkVertexInputAttributeDescription{2, 2, VK_FORMAT_R32G32B32A32_SFLOAT, 0},
                VkVertexInputAttributeDescription{3, 3, VK_FORMAT_R32G32B32A32_SFLOAT, 0}};
            auto raster = vsg::RasterizationState::create();
            raster->cullMode = VK_CULL_MODE_NONE;
            auto depth = vsg::DepthStencilState::create();
            depth->depthTestEnable = VK_TRUE;
            depth->depthWriteEnable = VK_TRUE;
            depth->depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
            auto blend = vsg::ColorBlendState::create();
            blend->configureAttachments(false);
            vsg::GraphicsPipelineStates states{
                vsg::VertexInputState::create(bindings, attribs),
                vsg::InputAssemblyState::create(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST),
                raster, vsg::MultisampleState::create(), blend, depth};
            bindPbr = vsg::BindGraphicsPipeline::create(
                vsg::GraphicsPipeline::create(pipelineLayout, pbrStages, states));
        }

        // 2. Alpha-Blended Ocean-Surface Wake Pipeline
        {
            vsg::VertexInputState::Bindings bindings{
                VkVertexInputBindingDescription{0, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
                VkVertexInputBindingDescription{1, sizeof(vsg::vec2), VK_VERTEX_INPUT_RATE_VERTEX}};
            vsg::VertexInputState::Attributes attribs{
                VkVertexInputAttributeDescription{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                VkVertexInputAttributeDescription{1, 1, VK_FORMAT_R32G32_SFLOAT, 0}};
            auto raster = vsg::RasterizationState::create();
            raster->cullMode = VK_CULL_MODE_NONE;
            auto depth = vsg::DepthStencilState::create();
            depth->depthTestEnable = VK_TRUE;
            depth->depthWriteEnable = VK_FALSE;
            depth->depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
            auto blend = vsg::ColorBlendState::create();
            blend->configureAttachments(true);
            vsg::GraphicsPipelineStates states{
                vsg::VertexInputState::create(bindings, attribs),
                vsg::InputAssemblyState::create(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST),
                raster, vsg::MultisampleState::create(), blend, depth};
            bindWake = vsg::BindGraphicsPipeline::create(
                vsg::GraphicsPipeline::create(pipelineLayout, wakeStages, states));
        }

        valid = true;
    }
};

} // namespace

vsg::dmat4 CarrierVisuals::shipToEcefMatrix(const effects::CarrierState& state) noexcept {
    const double* R = state.rotationShipToEcef;
    vsg::dmat4 m;
    for (std::size_t r = 0; r < 3; ++r)
        for (std::size_t c = 0; c < 3; ++c) m(c, r) = R[r * 3 + c];
    m(3, 0) = state.positionEcef[0];
    m(3, 1) = state.positionEcef[1];
    m(3, 2) = state.positionEcef[2];
    m(0, 3) = m(1, 3) = m(2, 3) = 0.0;
    m(3, 3) = 1.0;
    return m;
}

std::uint32_t CarrierVisuals::buildWakeSkirtMesh(const effects::CarrierGeometry& /*geom*/,
                                                 std::vector<vsg::vec3>& vertices,
                                                 std::vector<vsg::vec2>& wakeCoords) {
    vertices.clear();
    wakeCoords.clear();
    // Subdivided sea-surface skirt: x in [-650 m .. +205 m], y in [-210 m .. +210 m]
    // Placed slightly proud (-0.28 m) of calm waterline so it blends cleanly over FFT waves
    // without Z-fighting while remaining properly occluded by the carrier hull & low jets.
    constexpr int kNx = 36;
    constexpr int kNy = 22;
    constexpr float kXMin = -650.0f;
    constexpr float kXMax = +205.0f;
    constexpr float kYMin = -210.0f;
    constexpr float kYMax = +210.0f;

    auto zSkirtAt = [](float x, float y) noexcept -> float {
        // Gentle bow-wave crest rise near stem, smoothly tapering to -0.26 m across wake
        const float bowDist = std::hypot(x - 165.0f, y * 1.4f);
        const float bowLift = 0.55f * std::exp(-(bowDist * bowDist) / (26.0f * 26.0f));
        return -0.26f - bowLift;
    };

    vertices.reserve(static_cast<std::size_t>(kNx * kNy * 6));
    wakeCoords.reserve(static_cast<std::size_t>(kNx * kNy * 6));

    for (int ix = 0; ix < kNx; ++ix) {
        const float u0 = static_cast<float>(ix) / static_cast<float>(kNx);
        const float u1 = static_cast<float>(ix + 1) / static_cast<float>(kNx);
        const float x0 = kXMin + u0 * (kXMax - kXMin);
        const float x1 = kXMin + u1 * (kXMax - kXMin);
        for (int iy = 0; iy < kNy; ++iy) {
            const float v0 = static_cast<float>(iy) / static_cast<float>(kNy);
            const float v1 = static_cast<float>(iy + 1) / static_cast<float>(kNy);
            const float y0 = kYMin + v0 * (kYMax - kYMin);
            const float y1 = kYMin + v1 * (kYMax - kYMin);

            const vsg::vec3 p00(x0, y0, zSkirtAt(x0, y0));
            const vsg::vec3 p01(x0, y1, zSkirtAt(x0, y1));
            const vsg::vec3 p11(x1, y1, zSkirtAt(x1, y1));
            const vsg::vec3 p10(x1, y0, zSkirtAt(x1, y0));
            const vsg::vec2 c00(x0, y0), c01(x0, y1), c11(x1, y1), c10(x1, y0);

            vertices.push_back(p00); vertices.push_back(p01); vertices.push_back(p11);
            vertices.push_back(p00); vertices.push_back(p11); vertices.push_back(p10);
            wakeCoords.push_back(c00); wakeCoords.push_back(c01); wakeCoords.push_back(c11);
            wakeCoords.push_back(c00); wakeCoords.push_back(c11); wakeCoords.push_back(c10);
        }
    }
    return static_cast<std::uint32_t>(vertices.size());
}

CarrierVisuals::MeshStats CarrierVisuals::buildDetailedCarrierMesh(
    const effects::CarrierGeometry& geom,
    std::vector<vsg::vec3>& vertices,
    std::vector<vsg::vec3>& normals,
    std::vector<vsg::vec4>& matParams,
    std::vector<vsg::vec4>& colors) {

    vertices.clear();
    normals.clear();
    matParams.clear();
    colors.clear();
    MeshStats stats{};

    CarrierMeshBuilder b{vertices, normals, matParams, colors};

    // Authentic US Navy CVN-78 linear-space PBR palette (brightened for realistic open-ocean daylight!)
    const vsg::vec4 kHullHaze(0.35f, 0.39f, 0.43f, 1.0f);       // US Navy Haze Gray topsides
    const vsg::vec4 kHullSponson(0.25f, 0.28f, 0.32f, 1.0f);    // Overhanging sponson underside
    const vsg::vec4 kIslandHaze(0.40f, 0.44f, 0.48f, 1.0f);     // Sunlit Ford-class superstructure
    const vsg::vec4 kMastGrey(0.31f, 0.34f, 0.38f, 1.0f);       // Mainmast & yardarms
    const vsg::vec4 kBootRed(0.42f, 0.085f, 0.075f, 1.0f);      // Anti-fouling oxide red boot-topping
    const vsg::vec4 kDeckNonskid(0.135f, 0.145f, 0.158f, 1.0f); // Weathered flight deck nonskid slate
    const vsg::vec4 kCatwalkSteel(0.20f, 0.22f, 0.25f, 1.0f);   // Recessed catwalk & elevator steel
    const vsg::vec4 kSteelBright(0.42f, 0.45f, 0.49f, 1.0f);    // Brushed steel catapult tracks / JBDs / rams
    const vsg::vec4 kJbdPanel(0.26f, 0.28f, 0.30f, 1.0f);       // Heat-weathered ribbed JBD panel
    const vsg::vec4 kBridgeGlass(0.025f, 0.055f, 0.075f, 1.0f); // Armored tinted PriFly bridge windows
    const vsg::vec4 kSpyRadar(0.45f, 0.46f, 0.43f, 1.0f);       // AN/SPY-6 phased-array composite panel
    const vsg::vec4 kRadomeWhite(0.84f, 0.86f, 0.88f, 1.0f);    // SATCOM / Phalanx / TACAN domes
    const vsg::vec4 kHangarVoid(0.045f, 0.050f, 0.060f, 1.0f);  // Recessed hangar bay interior
    const vsg::vec4 kWhiteMark(0.92f, 0.92f, 0.90f, 1.0f);      // Crisp deck runway white & hull 78
    const vsg::vec4 kYellowMark(0.94f, 0.72f, 0.10f, 1.0f);     // Catapult & elevator hazard amber-yellow
    const vsg::vec4 kRedMark(0.84f, 0.13f, 0.11f, 1.0f);        // Foul line & hazard safety red
    const vsg::vec4 kDarkStripe(0.06f, 0.065f, 0.07f, 1.0f);    // Elevator hazard black stripe

    // Material tuples: (matId, metallic, roughness, bakedAO)
    const vsg::vec4 mDeck(kMatDeck, 0.04f, 0.72f, 1.00f);
    const vsg::vec4 mHull(kMatHull, 0.14f, 0.54f, 0.96f);
    const vsg::vec4 mSponson(kMatHull, 0.14f, 0.58f, 0.74f);
    const vsg::vec4 mIsland(kMatHull, 0.12f, 0.48f, 1.00f);
    const vsg::vec4 mMark(kMatMarking, 0.02f, 0.62f, 1.00f);
    const vsg::vec4 mSteel(kMatSteel, 0.78f, 0.32f, 0.96f);
    const vsg::vec4 mDarkSteel(kMatSteel, 0.72f, 0.42f, 0.80f);
    const vsg::vec4 mGlass(kMatGlass, 0.16f, 0.05f, 1.00f);
    const vsg::vec4 mSpy(kMatSpyRadar, 0.08f, 0.44f, 0.98f);
    const vsg::vec4 mRadome(kMatHull, 0.05f, 0.34f, 1.00f);
    const vsg::vec4 mBoot(kMatBootRed, 0.06f, 0.38f, 0.90f);
    const vsg::vec4 mHangar(kMatHangar, 0.25f, 0.78f, 0.45f);

    const float zDeck = static_cast<float>(-geom.deckHeightMslM);
    const float zCatwalk = zDeck + 1.35f;
    const float zGallery = zDeck + 4.9f;
    const float zHangarTop = zDeck + 6.2f;
    const float zHangarFloor = -5.2f;
    const float zWater = 0.0f;
    const float zKeel = 11.4f;

    // Exact flight-deck planform helper matching CarrierGeometry::isPointOnDeck
    auto deckEdgesAt = [&](float x, float& yPort, float& yStbd) {
        const float halfLen = static_cast<float>(0.5 * geom.lengthM);
        yStbd = 34.3f;
        if (x > 85.0f) {
            const float t = std::clamp((x - 85.0f) / (halfLen - 85.0f), 0.0f, 1.0f);
            yStbd = 34.3f + t * (19.5f - 34.3f);
        } else if (x < -125.0f) {
            const float t = std::clamp((-125.0f - x) / (halfLen - 125.0f), 0.0f, 1.0f);
            yStbd = 34.3f + t * (28.0f - 34.3f);
        }
        yPort = -42.5f;
        if (x > 72.0f) {
            const float t = std::clamp((x - 72.0f) / (halfLen - 72.0f), 0.0f, 1.0f);
            yPort = -42.5f + t * (-19.5f - (-42.5f));
        } else if (x < -75.0f) {
            const float t = std::clamp((-75.0f - x) / (halfLen - 75.0f), 0.0f, 1.0f);
            yPort = -42.5f + t * (-26.5f - (-42.5f));
        }
    };
    auto hullHalfBeamAt = [&](float x) {
        const float halfW = static_cast<float>(0.5 * geom.hullWaterlineWidthM);
        if (x > 95.0f) {
            const float t = std::clamp((x - 95.0f) / (166.4f - 95.0f), 0.0f, 1.0f);
            return halfW * (1.0f - 0.90f * t * t);
        }
        if (x < -115.0f) {
            const float t = std::clamp((-115.0f - x) / (166.4f - 115.0f), 0.0f, 1.0f);
            return halfW * (1.0f - 0.30f * t);
        }
        return halfW;
    };

    // ------------------------------------------------------------------------
    // 1. Multi-Station Sculpted Flared Naval Hull, Bulbous Bow & Flight Deck
    // ------------------------------------------------------------------------
    const std::array<float, 13> xStations = {
        -166.4f, -145.0f, -125.0f, -95.0f, -75.0f, -35.0f, 0.0f, 40.0f, 72.0f, 85.0f, 115.0f, 145.0f, 166.4f};

    for (std::size_t i = 0; i + 1 < xStations.size(); ++i) {
        const float x0 = xStations[i], x1 = xStations[i + 1];
        float yp0 = 0, ys0 = 0, yp1 = 0, ys1 = 0;
        deckEdgesAt(x0, yp0, ys0);
        deckEdgesAt(x1, yp1, ys1);
        const float hb0 = hullHalfBeamAt(x0), hb1 = hullHalfBeamAt(x1);
        const float kb0 = hb0 * 0.72f, kb1 = hb1 * 0.72f;
        const float zMidFlare = zGallery + 4.8f;

        // Flight deck top surface (exact physics zDeck!)
        b.emitQuadExplicitNormal(
            vsg::vec3(x0, yp0, zDeck), vsg::vec3(x0, ys0, zDeck),
            vsg::vec3(x1, ys1, zDeck), vsg::vec3(x1, yp1, zDeck),
            vsg::vec3(0.0f, 0.0f, -1.0f), kDeckNonskid, mDeck);

        // Coaming lip + recessed catwalk step along starboard & port edges
        const float cwOut = 1.65f;
        b.emitQuad(vsg::vec3(x1, ys1, zDeck), vsg::vec3(x0, ys0, zDeck),
                   vsg::vec3(x0, ys0, zCatwalk), vsg::vec3(x1, ys1, zCatwalk), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(x0, yp0, zDeck), vsg::vec3(x1, yp1, zDeck),
                   vsg::vec3(x1, yp1, zCatwalk), vsg::vec3(x0, yp0, zCatwalk), kHullHaze, mHull);
        // Horizontal catwalk deck shelf protruding outward
        b.emitQuadExplicitNormal(
            vsg::vec3(x0, ys0, zCatwalk), vsg::vec3(x0, ys0 + cwOut, zCatwalk),
            vsg::vec3(x1, ys1 + cwOut, zCatwalk), vsg::vec3(x1, ys1, zCatwalk),
            vsg::vec3(0.0f, 0.0f, -1.0f), kCatwalkSteel, mDarkSteel);
        b.emitQuadExplicitNormal(
            vsg::vec3(x0, yp0 - cwOut, zCatwalk), vsg::vec3(x0, yp0, zCatwalk),
            vsg::vec3(x1, yp1, zCatwalk), vsg::vec3(x1, yp1 - cwOut, zCatwalk),
            vsg::vec3(0.0f, 0.0f, -1.0f), kCatwalkSteel, mDarkSteel);
        // Outer catwalk fascia band down to gallery deck
        b.emitQuad(vsg::vec3(x1, ys1 + cwOut, zCatwalk), vsg::vec3(x0, ys0 + cwOut, zCatwalk),
                   vsg::vec3(x0, ys0 + 0.4f, zGallery), vsg::vec3(x1, ys1 + 0.4f, zGallery), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(x0, yp0 - cwOut, zCatwalk), vsg::vec3(x1, yp1 - cwOut, zCatwalk),
                   vsg::vec3(x1, yp1 - 0.4f, zGallery), vsg::vec3(x0, yp0 - 0.4f, zGallery), kHullHaze, mHull);

        // Two-stage curved flared sponson underside connecting gallery deck to upper freeboard hull
        const float midYStbd0 = hb0 + (ys0 - hb0) * 0.42f;
        const float midYStbd1 = hb1 + (ys1 - hb1) * 0.42f;
        const float midYPort0 = -hb0 + (yp0 + hb0) * 0.42f;
        const float midYPort1 = -hb1 + (yp1 + hb1) * 0.42f;
        b.emitQuad(vsg::vec3(x1, ys1 + 0.4f, zGallery), vsg::vec3(x0, ys0 + 0.4f, zGallery),
                   vsg::vec3(x0, midYStbd0, zMidFlare), vsg::vec3(x1, midYStbd1, zMidFlare), kHullSponson, mSponson);
        b.emitQuad(vsg::vec3(x0, yp0 - 0.4f, zGallery), vsg::vec3(x1, yp1 - 0.4f, zGallery),
                   vsg::vec3(x1, midYPort1, zMidFlare), vsg::vec3(x0, midYPort0, zMidFlare), kHullSponson, mSponson);

        b.emitQuad(vsg::vec3(x1, midYStbd1, zMidFlare), vsg::vec3(x0, midYStbd0, zMidFlare),
                   vsg::vec3(x0, hb0, zWater - 2.6f), vsg::vec3(x1, hb1, zWater - 2.6f), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(x0, midYPort0, zMidFlare), vsg::vec3(x1, midYPort1, zMidFlare),
                   vsg::vec3(x1, -hb1, zWater - 2.6f), vsg::vec3(x0, -hb0, zWater - 2.6f), kHullHaze, mHull);

        // Vertical Haze-Gray waterline freeboard belt
        b.emitQuad(vsg::vec3(x1, hb1, zWater - 2.6f), vsg::vec3(x0, hb0, zWater - 2.6f),
                   vsg::vec3(x0, hb0, zWater + 0.6f), vsg::vec3(x1, hb1, zWater + 0.6f), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(x0, -hb0, zWater - 2.6f), vsg::vec3(x1, -hb1, zWater - 2.6f),
                   vsg::vec3(x1, -hb1, zWater + 0.6f), vsg::vec3(x0, -hb0, zWater + 0.6f), kHullHaze, mHull);

        // Crisp dark waterline boot stripe + red anti-fouling lower hull to keel
        b.emitQuad(vsg::vec3(x1, hb1, zWater + 0.6f), vsg::vec3(x0, hb0, zWater + 0.6f),
                   vsg::vec3(x0, kb0, zKeel), vsg::vec3(x1, kb1, zKeel), kBootRed, mBoot);
        b.emitQuad(vsg::vec3(x0, -hb0, zWater + 0.6f), vsg::vec3(x1, -hb1, zWater + 0.6f),
                   vsg::vec3(x1, -kb1, zKeel), vsg::vec3(x0, -kb0, zKeel), kBootRed, mBoot);

        // Perimeter safety-net handrail bar along catwalk edge (excluding elevator bays)
        const float xm = 0.5f * (x0 + x1);
        const bool stbdElev = (xm > 12.0f && xm < 42.0f) || (xm > -46.0f && xm < -16.0f);
        const bool portElev = (xm > -114.0f && xm < -86.0f);
        if (!stbdElev) {
            const float rOut = cwOut + 0.15f;
            b.emitQuad(vsg::vec3(x1, ys1 + rOut, zCatwalk - 0.95f), vsg::vec3(x0, ys0 + rOut, zCatwalk - 0.95f),
                       vsg::vec3(x0, ys0 + rOut, zCatwalk - 0.72f), vsg::vec3(x1, ys1 + rOut, zCatwalk - 0.72f),
                       kSteelBright, mSteel);
        }
        if (!portElev) {
            const float rOut = cwOut + 0.15f;
            b.emitQuad(vsg::vec3(x0, yp0 - rOut, zCatwalk - 0.95f), vsg::vec3(x1, yp1 - rOut, zCatwalk - 0.95f),
                       vsg::vec3(x1, yp1 - rOut, zCatwalk - 0.72f), vsg::vec3(x0, yp0 - rOut, zCatwalk - 0.72f),
                       kSteelBright, mSteel);
        }
    }

    // Structural angled sponson support buttress ribs beneath port & starboard overhangs
    for (float xr = -130.0f; xr <= 82.0f; xr += 19.0f) {
        float yp = 0, ys = 0;
        deckEdgesAt(xr, yp, ys);
        const float hb = hullHalfBeamAt(xr);
        // Port angled-deck overhang rib
        b.emitFrustum(xr - 0.55f, xr + 0.55f, yp + 1.0f, -hb, zGallery,
                      xr - 0.45f, xr + 0.45f, -hb - 2.0f, -hb, zWater - 2.2f,
                      kHullSponson, mSponson);
        // Starboard overhang rib
        b.emitFrustum(xr - 0.55f, xr + 0.55f, hb, ys - 1.0f, zGallery,
                      xr - 0.45f, xr + 0.45f, hb, hb + 2.0f, zWater - 2.2f,
                      kHullSponson, mSponson);
    }

    // Stern transom with recessed boat-docking gallery & crisp bow stem with bulbous bow flare
    {
        float yp = 0, ys = 0;
        deckEdgesAt(-166.4f, yp, ys);
        const float hb = hullHalfBeamAt(-166.4f);
        b.emitQuad(vsg::vec3(-166.4f, ys, zDeck), vsg::vec3(-166.4f, yp, zDeck),
                   vsg::vec3(-166.4f, yp, zGallery), vsg::vec3(-166.4f, ys, zGallery), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(-166.4f, ys, zGallery), vsg::vec3(-166.4f, yp, zGallery),
                   vsg::vec3(-166.4f, -hb, zWater + 0.6f), vsg::vec3(-166.4f, hb, zWater + 0.6f), kHullSponson, mSponson);
        b.emitQuad(vsg::vec3(-166.4f, hb, zWater + 0.6f), vsg::vec3(-166.4f, -hb, zWater + 0.6f),
                   vsg::vec3(-166.4f, -hb * 0.72f, zKeel), vsg::vec3(-166.4f, hb * 0.72f, zKeel), kBootRed, mBoot);
        // Recessed stern boat-dock / transom opening
        b.emitBox(-167.0f, -162.5f, -10.5f, 10.5f, zGallery + 1.5f, zWater - 2.2f, kHangarVoid, mHangar);

        // Bow stem & bulbous bow
        deckEdgesAt(166.4f, yp, ys);
        const float hbf = hullHalfBeamAt(166.4f);
        b.emitQuad(vsg::vec3(166.4f, yp, zDeck), vsg::vec3(166.4f, ys, zDeck),
                   vsg::vec3(166.4f, ys, zGallery), vsg::vec3(166.4f, yp, zGallery), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(166.4f, yp, zGallery), vsg::vec3(166.4f, ys, zGallery),
                   vsg::vec3(166.4f, hbf, zWater + 0.6f), vsg::vec3(166.4f, -hbf, zWater + 0.6f), kHullHaze, mHull);
        // Protruding clipper bow bullnose + submerged bulbous bow
        b.emitFrustum(166.2f, 169.8f, -1.8f, 1.8f, zDeck + 0.4f,
                      166.2f, 167.8f, -hbf, hbf, zWater + 0.6f, kHullHaze, mHull);
        b.emitFrustum(165.0f, 172.0f, -2.6f, 2.6f, zWater + 1.2f,
                      163.0f, 170.5f, -3.4f, 3.4f, zKeel - 1.5f, kBootRed, mBoot);
    }

    // ------------------------------------------------------------------------
    // 2. Three Deck-Edge Aircraft Elevators + Recessed Hangar-Bay Openings
    // ------------------------------------------------------------------------
    auto emitElevator = [&](float x0, float x1, bool starboard) {
        const float xm = 0.5f * (x0 + x1);
        float yp = 0, ys = 0;
        deckEdgesAt(xm, yp, ys);
        const float edgeY = starboard ? ys : yp;
        const float outSign = starboard ? 1.0f : -1.0f;
        const float yIn = edgeY - outSign * 14.5f;
        const float yOut = edgeY + outSign * 2.4f;
        const float yLo = std::min(yIn, yOut);
        const float yHi = std::max(yIn, yOut);

        // Heavy steel deck-edge elevator platform (flush just 2 cm proud on outer cantilever)
        b.emitBox(x0, x1, std::min(edgeY, yOut), std::max(edgeY, yOut), zDeck - 0.01f, zDeck + 2.2f, kCatwalkSteel, mSteel);
        // Underside structural steel support truss girders descending toward hangar guide rails
        b.emitBox(x0 + 1.2f, x0 + 2.6f, std::min(edgeY - outSign * 4.0f, yOut - outSign * 0.6f),
                  std::max(edgeY - outSign * 4.0f, yOut - outSign * 0.6f), zDeck + 2.2f, zHangarFloor, kHullSponson, mDarkSteel);
        b.emitBox(x1 - 2.6f, x1 - 1.2f, std::min(edgeY - outSign * 4.0f, yOut - outSign * 0.6f),
                  std::max(edgeY - outSign * 4.0f, yOut - outSign * 0.6f), zDeck + 2.2f, zHangarFloor, kHullSponson, mDarkSteel);

        // Recessed dark hangar-bay roll-up door opening directly beneath elevator on hull side
        const float hY = starboard ? 20.6f : -20.6f;
        b.emitBox(x0 + 1.8f, x1 - 1.8f, std::min(hY, hY + outSign * 4.2f), std::max(hY, hY + outSign * 4.2f),
                  zHangarTop, zHangarFloor, kHangarVoid, mHangar);

        // Alternating yellow & dark-charcoal hazard border chevrons outlining elevator cutout on flight deck
        const float zM = zDeck - 0.055f;
        const int segs = 10;
        const float dx = (x1 - x0) / static_cast<float>(segs);
        for (int s = 0; s < segs; ++s) {
            const vsg::vec4 hc = (s & 1) ? kDarkStripe : kYellowMark;
            const float sx0 = x0 + static_cast<float>(s) * dx;
            const float sx1 = sx0 + dx;
            b.emitQuadExplicitNormal(
                vsg::vec3(sx0, yIn - 0.35f, zM), vsg::vec3(sx0, yIn + 0.35f, zM),
                vsg::vec3(sx1, yIn + 0.35f, zM), vsg::vec3(sx1, yIn - 0.35f, zM),
                vsg::vec3(0.0f, 0.0f, -1.0f), hc, mMark);
        }
        // Fore & aft elevator edge red/yellow warning bars
        b.emitQuadExplicitNormal(
            vsg::vec3(x0 - 0.3f, yLo, zM), vsg::vec3(x0 - 0.3f, yHi, zM),
            vsg::vec3(x0 + 0.3f, yHi, zM), vsg::vec3(x0 + 0.3f, yLo, zM),
            vsg::vec3(0.0f, 0.0f, -1.0f), kRedMark, mMark);
        b.emitQuadExplicitNormal(
            vsg::vec3(x1 - 0.3f, yLo, zM), vsg::vec3(x1 - 0.3f, yHi, zM),
            vsg::vec3(x1 + 0.3f, yHi, zM), vsg::vec3(x1 + 0.3f, yLo, zM),
            vsg::vec3(0.0f, 0.0f, -1.0f), kRedMark, mMark);
    };
    emitElevator(14.0f, 40.0f, true);    // Starboard #1 (Forward)
    emitElevator(-44.0f, -18.0f, true);  // Starboard #2 (Mid-Aft, forward of island)
    emitElevator(-112.0f, -88.0f, false);// Port #3 (Aft angled sponson)

    // ------------------------------------------------------------------------
    // 3. Detailed Aft-Starboard CVN-78 Ford-Class Island Superstructure
    //    Safely clear of angled landing strip: x in [-100, -56], y in [22.0, 34.0]
    // ------------------------------------------------------------------------
    // Tier 1: Stealth-tumbled main deckhouse
    b.emitFrustum(-97.5f, -57.5f, 23.6f, 33.4f, zDeck - 14.2f,
                  -99.0f, -56.0f, 22.8f, 34.0f, zDeck, kIslandHaze, mIsland);
    // Lower flight-deck control bay & catwalk gallery wrapping Tier 1
    b.emitBox(-94.0f, -61.0f, 21.8f, 23.2f, zDeck - 5.2f, zDeck - 4.4f, kCatwalkSteel, mDarkSteel);
    b.emitBox(-91.0f, -64.0f, 22.5f, 23.8f, zDeck - 9.2f, zDeck - 6.8f, kBridgeGlass, mGlass);

    // Tier 2: Protruding Navigation Bridge & cantilevered PriFly Control Tower
    b.emitFrustum(-89.5f, -59.5f, 20.6f, 33.4f, zDeck - 19.6f,
                  -90.5f, -59.0f, 21.4f, 33.4f, zDeck - 14.2f, kIslandHaze, mIsland);
    // Cantilevered PriFly aft-port blister overlooking angled landing deck
    b.emitFrustum(-92.5f, -74.0f, 19.6f, 23.5f, zDeck - 18.8f,
                  -91.5f, -75.0f, 20.6f, 23.5f, zDeck - 14.6f, kIslandHaze, mIsland);
    // Glossy dark-tinted armored PriFly & Navigation Bridge windows (port, forward, starboard)
    b.emitBox(-91.8f, -60.2f, 19.45f, 21.2f, zDeck - 18.4f, zDeck - 15.6f, kBridgeGlass, mGlass);
    b.emitBox(-60.4f, -59.2f, 21.0f, 32.2f, zDeck - 18.4f, zDeck - 15.8f, kBridgeGlass, mGlass);
    // Vertical steel bridge window mullions for crisp close-up architectural realism
    for (float mx = -89.0f; mx <= -62.0f; mx += 4.5f) {
        b.emitBox(mx - 0.18f, mx + 0.18f, 19.35f, 20.6f, zDeck - 18.5f, zDeck - 15.5f, kIslandHaze, mIsland);
    }

    // Tier 3: AN/SPY-6 Dual-Band Phased-Array Radar Tower (tumbled stealth pyramid + 4 canted radar panels!)
    b.emitFrustum(-84.5f, -64.5f, 24.0f, 32.0f, zDeck - 28.8f,
                  -86.5f, -62.5f, 23.0f, 32.8f, zDeck - 19.6f, kIslandHaze, mIsland);
    // 4 Canted 45-deg AN/SPY-6 phased-array octagonal radar panels on the 4 upper corners
    auto emitSpyPanel = [&](float cx, float cy, float cz, float nx, float ny) {
        const float len = std::hypot(nx, ny);
        const vsg::vec3 n(nx / len, ny / len, -0.18f);
        const vsg::vec3 nUnit = vsg::normalize(n);
        const vsg::vec3 r(-nUnit.y, nUnit.x, 0.0f);
        const vsg::vec3 u = vsg::normalize(vsg::cross(nUnit, r));
        const float hw = 2.15f, hh = 2.15f;
        const vsg::vec3 c(cx, cy, cz);
        // Dark steel bezel frame
        b.emitQuadExplicitNormal(c - r * (hw + 0.25f) - u * (hh + 0.25f),
                                 c + r * (hw + 0.25f) - u * (hh + 0.25f),
                                 c + r * (hw + 0.25f) + u * (hh + 0.25f),
                                 c - r * (hw + 0.25f) + u * (hh + 0.25f),
                                 nUnit, kCatwalkSteel, mDarkSteel);
        // Phased-array composite radome face slightly proud
        const vsg::vec3 cf = c + nUnit * 0.16f;
        b.emitQuadExplicitNormal(cf - r * hw - u * hh, cf + r * hw - u * hh,
                                 cf + r * hw + u * hh, cf - r * hw + u * hh,
                                 nUnit, kSpyRadar, mSpy);
    };
    emitSpyPanel(-64.2f, 24.0f, zDeck - 24.4f, +1.0f, -1.0f); // Forward-Port SPY-6
    emitSpyPanel(-64.2f, 31.8f, zDeck - 24.4f, +1.0f, +1.0f); // Forward-Stbd SPY-6
    emitSpyPanel(-84.8f, 24.0f, zDeck - 24.4f, -1.0f, -1.0f); // Aft-Port SPY-6
    emitSpyPanel(-84.8f, 31.8f, zDeck - 24.4f, -1.0f, +1.0f); // Aft-Stbd SPY-6

    // Tier 4: Stealth Tapered Mainmast, Yardarms, SATCOM Radomes, Navigation Radar & TACAN Dome
    b.emitFrustum(-76.2f, -72.2f, 26.8f, 29.6f, zDeck - 43.2f,
                  -78.5f, -70.0f, 25.5f, 30.8f, zDeck - 28.8f, kMastGrey, mSteel);
    // Primary & secondary mast yardarms + diagonal support struts
    b.emitBox(-74.8f, -73.6f, 19.5f, 36.8f, zDeck - 37.8f, zDeck - 36.9f, kMastGrey, mSteel);
    b.emitBox(-74.6f, -73.8f, 23.2f, 33.0f, zDeck - 41.2f, zDeck - 40.6f, kMastGrey, mSteel);
    // Tilted secondary communications mast aft of radar tower
    b.emitFrustum(-89.5f, -88.1f, 27.6f, 29.0f, zDeck - 35.5f,
                  -91.2f, -88.8f, 27.2f, 29.4f, zDeck - 19.6f, kMastGrey, mSteel);
    // White cylindrical TACAN antenna dome crowning the mainmast
    b.emitOctCylinder(-74.2f, 28.2f, 0.95f, 1.05f, zDeck - 46.8f, zDeck - 43.2f, 10, kRadomeWhite, mRadome);
    // Twin white SATCOM radomes on fore & aft island sponsons
    b.emitOctCylinder(-60.8f, 28.0f, 1.45f, 1.85f, zDeck - 22.8f, zDeck - 19.6f, 10, kRadomeWhite, mRadome);
    b.emitOctCylinder(-91.8f, 28.0f, 1.45f, 1.85f, zDeck - 22.2f, zDeck - 19.6f, 10, kRadomeWhite, mRadome);
    // Horizontal navigation radar crossbar above bridge
    b.emitBox(-66.5f, -65.5f, 24.5f, 31.5f, zDeck - 31.2f, zDeck - 30.5f, kSteelBright, mSteel);

    // Bold White Island Hull Numbers "78" on BOTH port (flight-deck facing) & starboard (sea facing) island walls!
    // Right-hand basis (rightAxis x upAxis == outward normal) ensures "78" reads cleanly left-to-right from outside.
    b.emitHullNumber78(vsg::vec3(-76.5f, 22.85f, zDeck - 10.6f),
                       vsg::vec3(-1.0f, 0.0f, 0.0f), vsg::vec3(0.0f, 0.0f, -1.0f),
                       vsg::vec3(0.0f, -1.0f, 0.0f), 5.8f, kWhiteMark, mMark);
    b.emitHullNumber78(vsg::vec3(-76.5f, 33.85f, zDeck - 10.6f),
                       vsg::vec3(1.0f, 0.0f, 0.0f), vsg::vec3(0.0f, 0.0f, -1.0f),
                       vsg::vec3(0.0f, 1.0f, 0.0f), 5.8f, kWhiteMark, mMark);

    // ------------------------------------------------------------------------
    // 4. CIWS Phalanx / SeaRAM Self-Defense Sponsons, LSO Platform & IFLOLS Housing
    // ------------------------------------------------------------------------
    auto emitCiwsSponson = [&](float sx, float sy, bool starboard) {
        const float out = starboard ? 1.0f : -1.0f;
        const float y0 = std::min(sy, sy + out * 5.2f);
        const float y1 = std::max(sy, sy + out * 5.2f);
        b.emitBox(sx - 3.6f, sx + 3.6f, y0, y1, zDeck + 1.8f, zDeck + 4.4f, kHullHaze, mHull);
        // White Phalanx Mk 15 dome + pedestal + gun housing
        const float cy = sy + out * 3.0f;
        b.emitOctCylinder(sx, cy, 0.72f, 0.85f, zDeck - 1.2f, zDeck + 1.8f, 8, kRadomeWhite, mRadome);
        b.emitOctCylinder(sx, cy, 0.15f, 0.72f, zDeck - 2.0f, zDeck - 1.2f, 8, kRadomeWhite, mRadome);
        b.emitBox(sx - 0.35f, sx + 0.35f, cy - 1.2f, cy + 1.2f, zDeck + 0.2f, zDeck + 1.4f, kCatwalkSteel, mDarkSteel);
    };
    emitCiwsSponson(112.0f, 27.5f, true);   // Starboard Bow Phalanx/SeaRAM sponson
    emitCiwsSponson(-138.0f, -31.0f, false);// Port Aft Phalanx sponson
    emitCiwsSponson(-148.0f, 29.8f, true);  // Starboard Stern SeaRAM sponson

    // Port-Aft LSO (Landing Signal Officer) Platform with windbreak screen
    b.emitBox(-159.0f, -145.5f, -32.2f, -27.2f, zDeck + 0.45f, zDeck + 3.0f, kCatwalkSteel, mDarkSteel);
    b.emitBox(-158.8f, -145.7f, -32.1f, -31.7f, zDeck - 1.05f, zDeck + 0.45f, kHullHaze, mHull);

    // Port IFLOLS optical lens housing box on port sponson abeam Wire #3
    double lx = 0, ly = 0, lz = 0;
    geom.iflolsLensLocal(lx, ly, lz);
    b.emitBox(static_cast<float>(lx - 1.6), static_cast<float>(lx + 1.6),
              static_cast<float>(ly - 2.6), static_cast<float>(ly + 2.6),
              static_cast<float>(lz - 1.9), zDeck + 0.5f, kCatwalkSteel, mDarkSteel);

    // ICCS (Integrated Catapult Control Station) pop-up glass bubble between Cat #1 & Cat #2
    b.emitFrustum(67.5f, 70.5f, 0.4f, 2.6f, zDeck - 1.35f,
                  66.8f, 71.2f, 0.0f, 3.0f, zDeck, kBridgeGlass, mGlass);

    stats.hullVertices = static_cast<std::uint32_t>(vertices.size());

    // ------------------------------------------------------------------------
    // 5. Flight Deck Markings, Bow "78", Catapult Tracks, Shuttles & Raised JBDs
    // ------------------------------------------------------------------------
    const std::size_t markStart = vertices.size();
    const float kLift = 0.055f; // 5.5 cm proud of nonskid to guarantee zero Z-fighting up to 10 km
    const double halfStripW = 0.5 * geom.angledDeckWidthM;

    // Angled landing strip solid white borders + authentic alternating RED/WHITE foul lines
    b.emitDeckStrip(geom, 2.0, geom.angledDeckLengthM - 4.0, -halfStripW, 0.36, kLift, kWhiteMark, mMark);
    b.emitDeckStrip(geom, 2.0, geom.angledDeckLengthM - 4.0, +halfStripW, 0.36, kLift, kWhiteMark, mMark);
    for (double s = 6.0; s < geom.angledDeckLengthM - 10.0; s += 8.0) {
        const double sEnd = std::min(s + 4.0, geom.angledDeckLengthM - 8.0);
        const double sEnd2 = std::min(s + 8.0, geom.angledDeckLengthM - 8.0);
        b.emitDeckStrip(geom, s, sEnd, +halfStripW + 2.35, 0.28, kLift, kRedMark, mMark);
        if (sEnd2 > sEnd + 0.2) b.emitDeckStrip(geom, sEnd, sEnd2, +halfStripW + 2.35, 0.28, kLift, kWhiteMark, mMark);
        b.emitDeckStrip(geom, s, sEnd, -halfStripW - 2.35, 0.28, kLift, kYellowMark, mMark);
        if (sEnd2 > sEnd + 0.2) b.emitDeckStrip(geom, sEnd, sEnd2, -halfStripW - 2.35, 0.28, kLift, kWhiteMark, mMark);
    }

    // Stern ramp threshold white bar + angled centerline dashes + amber centerline accent
    b.emitDeckStrip(geom, 1.5, 4.8, 0.0, halfStripW, kLift, kWhiteMark, mMark);
    for (double s = 12.0; s < geom.angledDeckLengthM - 12.0; s += 13.5) {
        const double e = std::min(s + 7.2, geom.angledDeckLengthM - 8.0);
        b.emitDeckStrip(geom, s, e, 0.0, 0.36, kLift, kWhiteMark, mMark);
        b.emitDeckStrip(geom, s + 0.6, std::max(s + 0.8, e - 0.6), 0.0, 0.12, kLift + 0.006f, kYellowMark, mMark);
    }

    // Wire station touchdown zone chevrons & target Wire #3 bright amber marker ticks
    for (std::size_t w = 0; w < effects::CarrierGeometry::kWireCount; ++w) {
        const double ws = geom.wireStationAlongM(w);
        const vsg::vec4 wc = (w == 2u) ? kYellowMark : kWhiteMark;
        b.emitDeckStrip(geom, ws - 0.55, ws + 0.55, -halfStripW + 1.8, 1.5, kLift + 0.006f, wc, mMark);
        b.emitDeckStrip(geom, ws - 0.55, ws + 0.55, +halfStripW - 1.8, 1.5, kLift + 0.006f, wc, mMark);
        // Deck-edge arresting gear sheave fairlead housings (port & starboard)
        const auto ep = geom.wireEndpoints(w);
        b.emitBox(static_cast<float>(ep.portX - 0.65), static_cast<float>(ep.portX + 0.65),
                  static_cast<float>(ep.portY - 0.65), static_cast<float>(ep.portY + 0.65),
                  zDeck - 0.34f, zDeck, kSteelBright, mSteel);
        b.emitBox(static_cast<float>(ep.stbdX - 0.65), static_cast<float>(ep.stbdX + 0.65),
                  static_cast<float>(ep.stbdY - 0.65), static_cast<float>(ep.stbdY + 0.65),
                  zDeck - 0.34f, zDeck, kSteelBright, mSteel);
    }

    // Huge crisp White Bow Flight-Deck Hull Number "78" (+x = up of digits, +y = right of digits)
    b.emitHullNumber78(vsg::vec3(145.5f, 1.2f, zDeck - kLift - 0.01f),
                       vsg::vec3(0.0f, 1.0f, 0.0f), vsg::vec3(1.0f, 0.0f, 0.0f),
                       vsg::vec3(0.0f, 0.0f, -1.0f), 13.5f, kWhiteMark, mMark);

    // Island parking apron yellow foul boundary line
    b.emitQuadExplicitNormal(
        vsg::vec3(-103.0f, 19.6f, zDeck - kLift), vsg::vec3(-103.0f, 20.1f, zDeck - kLift),
        vsg::vec3(-52.0f, 20.1f, zDeck - kLift), vsg::vec3(-52.0f, 19.6f, zDeck - kLift),
        vsg::vec3(0.0f, 0.0f, -1.0f), kYellowMark, mMark);

    // 4 EMALS Catapult Tracks (94.5 m), Launch Shuttles, Yellow Safety Lines & Hydraulically Angled JBDs
    for (std::size_t c = 0; c < effects::CarrierGeometry::kCatapultCount; ++c) {
        const auto cat = geom.catapultTrack(c);
        const float ch = static_cast<float>(std::cos(cat.headingOffsetRad));
        const float sh = static_cast<float>(std::sin(cat.headingOffsetRad));
        const vsg::vec3 fwd(ch, sh, 0.0f);
        const vsg::vec3 rgt(-sh, ch, 0.0f);
        const vsg::vec3 up(0.0f, 0.0f, -1.0f);
        const vsg::vec3 p0(static_cast<float>(cat.startX), static_cast<float>(cat.startY), zDeck - kLift);
        const vsg::vec3 p1(static_cast<float>(cat.endX), static_cast<float>(cat.endY), zDeck - kLift);

        // Twin brushed-steel track cover rails flanking dark center EMALS slot groove
        b.emitQuadExplicitNormal(p0 - rgt * 0.56f, p0 + rgt * 0.56f, p1 + rgt * 0.56f, p1 - rgt * 0.56f, up, kSteelBright, mSteel);
        b.emitQuadExplicitNormal(p0 - rgt * 0.14f + up * 0.01f, p0 + rgt * 0.14f + up * 0.01f,
                                 p1 + rgt * 0.14f + up * 0.01f, p1 - rgt * 0.14f + up * 0.01f, up, kDarkStripe, mDarkSteel);
        // Yellow foul / alignment safety lines alongside catapult track
        b.emitQuadExplicitNormal(p0 + rgt * 1.45f, p0 + rgt * 1.82f, p1 + rgt * 1.82f, p1 + rgt * 1.45f, up, kYellowMark, mMark);
        b.emitQuadExplicitNormal(p0 - rgt * 1.82f, p0 - rgt * 1.45f, p1 - rgt * 1.45f, p1 - rgt * 1.82f, up, kYellowMark, mMark);

        // Recessed EMALS shuttle launch block at start of track
        const vsg::vec3 sh0 = p0 + fwd * 1.8f;
        const vsg::vec3 sh1 = p0 + fwd * 3.1f;
        const vsg::vec3 shTop = up * 0.24f;
        b.emitQuad(sh0 - rgt * 0.42f + shTop, sh0 + rgt * 0.42f + shTop,
                   sh1 + rgt * 0.42f + shTop, sh1 - rgt * 0.42f + shTop, kYellowMark, mSteel);

        // Jet Blast Deflectors (JBDs):
        //  - Cat #1 & Cat #2 (bow): raised hydraulically angled 36-deg ribbed blast shield panels + hydraulic rams!
        //  - Cat #3 & Cat #4 (waist): flush recessed steel blast panels so landing aircraft clear safely.
        const vsg::vec3 jBase = p0 - fwd * 10.5f;
        const float jHalfW = 4.2f;
        const float jLen = 5.4f;
        if (c < 2u) {
            // Recessed deck pit beneath raised JBD
            b.emitQuadExplicitNormal(jBase - fwd * jLen - rgt * jHalfW, jBase - fwd * jLen + rgt * jHalfW,
                                     jBase + rgt * jHalfW, jBase - rgt * jHalfW, up, kDarkStripe, mDarkSteel);
            // Raised hydraulically angled JBD panel (hinged at forward edge jBase, rising aft at 36 deg)
            const float raiseAngle = 0.62f; // ~35.5 deg
            const vsg::vec3 jEdge = jBase - fwd * (jLen * std::cos(raiseAngle)) + up * (jLen * std::sin(raiseAngle));
            const vsg::vec3 jThick = vsg::normalize(fwd * std::sin(raiseAngle) + up * std::cos(raiseAngle)) * 0.28f;
            // Front blast-deflecting steel face (facing forward into jet exhaust)
            b.emitQuad(jEdge - rgt * jHalfW, jEdge + rgt * jHalfW,
                       jBase + rgt * jHalfW, jBase - rgt * jHalfW, kJbdPanel, mSteel);
            // Back structural face
            b.emitQuad(jBase - rgt * jHalfW - jThick, jBase + rgt * jHalfW - jThick,
                       jEdge + rgt * jHalfW - jThick, jEdge - rgt * jHalfW - jThick, kCatwalkSteel, mDarkSteel);
            // Top rim yellow/black hazard edge on raised JBD
            b.emitQuad(jEdge - rgt * jHalfW - jThick, jEdge + rgt * jHalfW - jThick,
                       jEdge + rgt * jHalfW, jEdge - rgt * jHalfW, kYellowMark, mMark);
            // 4 Angled hydraulic actuator struts behind JBD
            for (float sy : {-3.0f, -1.0f, 1.0f, 3.0f}) {
                const vsg::vec3 ramBot = jBase - fwd * 4.4f + rgt * sy;
                const vsg::vec3 ramTop = jBase - fwd * (jLen * 0.72f * std::cos(raiseAngle))
                                       + up * (jLen * 0.72f * std::sin(raiseAngle)) + rgt * sy - jThick;
                const vsg::vec3 rw = rgt * 0.14f;
                b.emitQuad(ramBot - rw, ramBot + rw, ramTop + rw, ramTop - rw, kSteelBright, mSteel);
            }
        } else {
            // Flush closed JBD steel panel with hazard outline on waist catapults
            b.emitQuadExplicitNormal(jBase - fwd * jLen - rgt * jHalfW, jBase - fwd * jLen + rgt * jHalfW,
                                     jBase + rgt * jHalfW, jBase - rgt * jHalfW, up, kJbdPanel, mSteel);
        }
    }

    stats.markingVertices = static_cast<std::uint32_t>(vertices.size() - markStart);
    stats.dynamicWireVertices = static_cast<std::uint32_t>(kWireVertexCount);
    stats.steamVertices = static_cast<std::uint32_t>(kSteamVertexCount);
    stats.iflolsVertices = static_cast<std::uint32_t>(kIflolsVertexCount);
    stats.wakeVertices = 36u * 22u * 6u;
    return stats;
}

CarrierVisuals::MeshStats CarrierVisuals::buildStaticCarrierMesh(
    const effects::CarrierGeometry& geom,
    std::vector<vsg::vec3>& vertices,
    std::vector<vsg::vec3>& normals,
    std::vector<vsg::vec4>& colors) {
    std::vector<vsg::vec4> matParams;
    return buildDetailedCarrierMesh(geom, vertices, normals, matParams, colors);
}

void CarrierVisuals::fillDynamicWireVertices(const effects::CarrierGeometry& geom,
                                             const effects::CarrierVisualOverlayState& overlay,
                                             vsg::vec3* outVerts,
                                             vsg::vec4* outColors,
                                             std::size_t maxVerts) noexcept {
    std::size_t idx = 0;
    // Bright gleaming braided-steel cable colors (visible against dark nonskid even at idle!)
    const vsg::vec4 kCableIdle(0.70f, 0.74f, 0.78f, 1.0f);
    const vsg::vec4 kCableTaut(1.00f, 0.80f, 0.24f, 1.0f); // High-visibility gleaming steel-gold under arrest load

    for (std::size_t w = 0; w < effects::CarrierGeometry::kWireCount; ++w) {
        const auto ep = geom.wireEndpoints(w);
        const float zWire = static_cast<float>(ep.portZ - 0.04); // 4 cm clear lift above deck markings
        const vsg::vec3 port(static_cast<float>(ep.portX), static_cast<float>(ep.portY), zWire);
        const vsg::vec3 stbd(static_cast<float>(ep.stbdX), static_cast<float>(ep.stbdY), zWire);
        vsg::vec3 mid = (port + stbd) * 0.5f;
        vsg::vec4 col = kCableIdle;
        float hw = 0.16f;

        if (overlay.wireEngaged[w]) {
            mid = vsg::vec3(static_cast<float>(overlay.wireHookShipLocal[w][0]),
                            static_cast<float>(overlay.wireHookShipLocal[w][1]),
                            static_cast<float>(std::min(overlay.wireHookShipLocal[w][2], static_cast<double>(zWire))));
            const float load01 = static_cast<float>(std::clamp(overlay.wireTensionN[w] / 420000.0, 0.25, 1.0));
            col = kCableIdle * (1.0f - load01) + kCableTaut * load01;
            hw = 0.21f;
        }
        // Two V-leg steel cable ribbons: port sheave -> mid/hook, and mid/hook -> starboard sheave
        writeRibbonSegment(outVerts, outColors, idx, maxVerts, port, mid, hw, col);
        writeRibbonSegment(outVerts, outColors, idx, maxVerts, mid, stbd, hw, col);
    }

    while (idx < maxVerts) {
        outVerts[idx] = vsg::vec3(0.0f, 0.0f, 0.0f);
        outColors[idx] = vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f);
        ++idx;
    }
}

void CarrierVisuals::fillCatapultSteamVertices(const effects::CarrierGeometry& geom,
                                               const effects::CarrierVisualOverlayState& overlay,
                                               double simTimeS,
                                               vsg::vec3* outVerts,
                                               vsg::vec4* outColors,
                                               std::size_t maxVerts) noexcept {
    std::size_t idx = 0;
    const float zDeck = static_cast<float>(-geom.deckHeightMslM);

    for (std::size_t c = 0; c < effects::CarrierGeometry::kCatapultCount; ++c) {
        const auto cat = geom.catapultTrack(c);
        const float prog = static_cast<float>(std::clamp(overlay.catapultShuttleProgress[c], 0.0, 1.0));
        const bool active = overlay.catapultFiring[c] && prog > 0.01f;
        const float ch = static_cast<float>(std::cos(cat.headingOffsetRad));
        const float sh = static_cast<float>(std::sin(cat.headingOffsetRad));
        const vsg::vec3 fwd(ch, sh, 0.0f);
        const vsg::vec3 start(static_cast<float>(cat.startX), static_cast<float>(cat.startY), zDeck - 0.35f);

        constexpr int kSegs = 6;
        for (int s = 0; s < kSegs; ++s) {
            if (!active) {
                writeQuadRaw(outVerts, outColors, idx, maxVerts,
                             vsg::vec3(0.0f, 0.0f, 0.0f), vsg::vec3(0.0f, 0.0f, 0.0f),
                             vsg::vec3(0.0f, 0.0f, 0.0f), vsg::vec3(0.0f, 0.0f, 0.0f),
                             vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
                continue;
            }
            const float f0 = (static_cast<float>(s) / static_cast<float>(kSegs)) * prog;
            const float f1 = (static_cast<float>(s + 1) / static_cast<float>(kSegs)) * prog;
            const float d0 = f0 * static_cast<float>(cat.strokeM);
            const float d1 = f1 * static_cast<float>(cat.strokeM);
            const float flutter = 0.25f * std::sin(static_cast<float>(simTimeS * 7.0) + static_cast<float>(s) * 1.3f);
            const float width = 1.35f + 2.0f * (1.0f - f0) + 0.22f * flutter;
            const float alpha = std::clamp(0.48f * (0.35f + 0.65f * f1), 0.0f, 0.58f);
            const vsg::vec3 p0 = start + fwd * d0 + vsg::vec3(0.0f, 0.0f, -0.35f - 0.9f * (1.0f - f0));
            const vsg::vec3 p1 = start + fwd * d1 + vsg::vec3(0.0f, 0.0f, -0.35f - 0.9f * (1.0f - f1));
            writeRibbonSegment(outVerts, outColors, idx, maxVerts, p0, p1, width,
                               vsg::vec4(0.94f, 0.96f, 0.99f, alpha));
        }
    }

    while (idx < maxVerts) {
        outVerts[idx] = vsg::vec3(0.0f, 0.0f, 0.0f);
        outColors[idx] = vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f);
        ++idx;
    }
}

void CarrierVisuals::fillIflolsVertices(const effects::CarrierGeometry& geom,
                                        const effects::CarrierVisualOverlayState& overlay,
                                        double simTimeS,
                                        float daylight,
                                        vsg::vec3* outVerts,
                                        vsg::vec4* outColors,
                                        std::size_t maxVerts) noexcept {
    std::size_t idx = 0;
    double lx = 0, ly = 0, lz = 0;
    geom.iflolsLensLocal(lx, ly, lz);

    const float a = static_cast<float>(geom.angledDeckRad());
    const vsg::vec3 rightVec(-std::sin(a), std::cos(a), 0.0f);
    const vsg::vec3 upVec(0.0f, 0.0f, -1.0f); // ship -z = up
    const vsg::vec3 aftShift(-std::cos(a) * 1.65f, -std::sin(a) * 1.65f, 0.0f);
    const vsg::vec3 origin(static_cast<float>(lx) + aftShift.x,
                           static_cast<float>(ly) + aftShift.y,
                           static_cast<float>(lz) - 0.95f);

    // Vivid emissive boost so green datum bar & amber meatball gleam crisply even in midday sun!
    const float boost = 1.25f + 0.45f * (1.0f - std::clamp(daylight, 0.0f, 1.0f));
    auto emitLamp = [&](float rOff, float uOff, float halfW, float halfH, const vsg::vec4& col) {
        const vsg::vec3 c = origin + rightVec * rOff + upVec * uOff;
        writeQuadRaw(outVerts, outColors, idx, maxVerts,
                     c - rightVec * halfW - upVec * halfH,
                     c + rightVec * halfW - upVec * halfH,
                     c + rightVec * halfW + upVec * halfH,
                     c - rightVec * halfW + upVec * halfH, col);
    };

    // Horizontal vivid emerald-green datum bar (4 lamps left + 4 lamps right = 8 lamps)
    const vsg::vec4 kDatumGreen(0.08f * boost, 1.00f * boost, 0.30f * boost, 1.0f);
    for (int k = 1; k <= 4; ++k) {
        const float r = 0.58f + 0.44f * static_cast<float>(k);
        emitLamp(-r, 0.0f, 0.19f, 0.14f, kDatumGreen);
        emitLamp(+r, 0.0f, 0.19f, 0.14f, kDatumGreen);
    }

    // Center glowing amber meatball (shifts vertically +/- 0.85 m; solid red when dangerously low)
    const float ball = static_cast<float>(std::clamp(overlay.meatballNorm, -1.0, 1.0));
    const vsg::vec4 kBallCol = ball < -0.75f
                                   ? vsg::vec4(1.00f * boost, 0.12f, 0.06f, 1.0f)
                                   : vsg::vec4(1.00f * boost, 0.78f * boost, 0.10f, 1.0f);
    emitLamp(0.0f, ball * 0.85f, 0.28f, 0.28f, kBallCol);

    // Flashing red Wave-Off vertical light columns (2 left + 2 right)
    const bool flashOn = std::fmod(simTimeS, 0.4) < 0.22;
    const vsg::vec4 kWaveCol = (overlay.waveOffLights && flashOn)
                                   ? vsg::vec4(1.00f * boost, 0.08f, 0.05f, 1.0f)
                                   : vsg::vec4(0.15f, 0.02f, 0.02f, 0.0f);
    emitLamp(-0.58f, +0.48f, 0.18f, 0.34f, kWaveCol);
    emitLamp(-0.58f, -0.48f, 0.18f, 0.34f, kWaveCol);
    emitLamp(+0.58f, +0.48f, 0.18f, 0.34f, kWaveCol);
    emitLamp(+0.58f, -0.48f, 0.18f, 0.34f, kWaveCol);

    // Green Cut lights bar across top of IFLOLS
    const vsg::vec4 kCutCol = overlay.cutLights
                                  ? vsg::vec4(0.10f * boost, 1.00f * boost, 0.32f * boost, 1.0f)
                                  : vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f);
    emitLamp(0.0f, +1.08f, 0.72f, 0.16f, kCutCol);

    while (idx < maxVerts) {
        outVerts[idx] = vsg::vec3(0.0f, 0.0f, 0.0f);
        outColors[idx] = vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f);
        ++idx;
    }
}

CarrierVisuals::CarrierVisuals(vsg::ref_ptr<const vsg::Options> options)
    : root_(vsg::Group::create()) {

    const effects::CarrierGeometry defaultGeom{};

    // Build shared static Hangar-grade CVN-78 PBR hull + island + JBDs + elevators + markings geometry once
    std::vector<vsg::vec3> hullV, hullN;
    std::vector<vsg::vec4> hullM, hullC;
    buildDetailedCarrierMesh(defaultGeom, hullV, hullN, hullM, hullC);

    const auto hullVertCount = static_cast<std::uint32_t>(hullV.size());
    auto staticVerts = vsg::vec3Array::create(hullVertCount);
    auto staticNorms = vsg::vec3Array::create(hullVertCount);
    auto staticMats  = vsg::vec4Array::create(hullVertCount);
    auto staticCols  = vsg::vec4Array::create(hullVertCount);
    std::copy(hullV.begin(), hullV.end(), staticVerts->data());
    std::copy(hullN.begin(), hullN.end(), staticNorms->data());
    std::copy(hullM.begin(), hullM.end(), staticMats->data());
    std::copy(hullC.begin(), hullC.end(), staticCols->data());

    auto staticPbrDraw = vsg::VertexDraw::create();
    staticPbrDraw->assignArrays(vsg::DataList{staticVerts, staticNorms, staticMats, staticCols});
    staticPbrDraw->vertexCount = hullVertCount;
    staticPbrDraw->instanceCount = 1;

    // Build shared ocean-surface Kelvin V-wake / bow wave / propeller wash skirt once
    std::vector<vsg::vec3> wakeV;
    std::vector<vsg::vec2> wakeC;
    const auto wakeVertCount = buildWakeSkirtMesh(defaultGeom, wakeV, wakeC);
    auto wakeVertsArr = vsg::vec3Array::create(wakeVertCount);
    auto wakeCoordsArr = vsg::vec2Array::create(wakeVertCount);
    std::copy(wakeV.begin(), wakeV.end(), wakeVertsArr->data());
    std::copy(wakeC.begin(), wakeC.end(), wakeCoordsArr->data());

    auto wakeDraw = vsg::VertexDraw::create();
    wakeDraw->assignArrays(vsg::DataList{wakeVertsArr, wakeCoordsArr});
    wakeDraw->vertexCount = wakeVertCount;
    wakeDraw->instanceCount = 1;

    // Compile dedicated embedded GLSL PBR + Wake pipelines once (falls back cleanly if compiler absent)
    CarrierPipelines pipes;
    vsg::ref_ptr<vsg::StateGroup> fallbackHullState;
    if (!pipes.valid) {
        FlatGeometrySettings hullSettings{};
        hullSettings.lit = true;
        hullSettings.aerialPerspective = true;
        hullSettings.cullBackFaces = false;
        hullSettings.depthWrite = true;
        hullSettings.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;
        hullSettings.ambient = vsg::vec4(0.55f, 0.55f, 0.55f, 1.0f);
        fallbackHullState = createFlatStateGroup(hullSettings, options);
        if (fallbackHullState) fallbackHullState->addChild(createFlatDraw(staticVerts, staticCols, false, staticNorms));
    }

    // Arresting cables: explicit upward ship-frame normal (-z = UP!) + bright metallic steel lighting
    FlatGeometrySettings wireSettings{};
    wireSettings.lit = true;
    wireSettings.aerialPerspective = true;
    wireSettings.cullBackFaces = false;
    wireSettings.depthWrite = true;
    wireSettings.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;
    wireSettings.diffuse = vsg::vec4(1.0f, 1.0f, 1.0f, 1.0f);
    wireSettings.ambient = vsg::vec4(0.65f, 0.65f, 0.65f, 1.0f);

    FlatGeometrySettings fxSettings{};
    fxSettings.lit = false;
    fxSettings.blending = true;
    fxSettings.cullBackFaces = false;
    fxSettings.depthWrite = false;
    fxSettings.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;

    const effects::CarrierVisualOverlayState emptyOverlay{};
    constexpr auto kWireCountU32 = static_cast<std::uint32_t>(kWireVertexCount);
    constexpr auto kSteamCountU32 = static_cast<std::uint32_t>(kSteamVertexCount);
    constexpr auto kIflolsCountU32 = static_cast<std::uint32_t>(kIflolsVertexCount);
    const float aRad = static_cast<float>(defaultGeom.angledDeckRad());

    for (std::size_t i = 0; i < kMaxCarriers; ++i) {
        CarrierSlot& slot = slots_[i];
        slot.toggle = vsg::Switch::create();
        slot.transform = vsg::MatrixTransform::create();

        // Per-slot 64-byte dynamic PBR + wake UBO
        slot.pbrUbo = vsg::vec4Array::create(4);
        slot.pbrUbo->set(0, vsg::vec4(0.45f, -0.45f, -0.77f, 1.0f)); // Crisp default daytime sun in ship frame
        slot.pbrUbo->set(1, vsg::vec4(0.0f, 0.0f, -1.0f, 0.0f));     // Ship -z = UP, simTimeS = 0
        slot.pbrUbo->set(2, vsg::vec4(12.0f, 3.0f, static_cast<float>(defaultGeom.deckHeightMslM), 0.75f));
        slot.pbrUbo->set(3, vsg::vec4(static_cast<float>(defaultGeom.rampStartXM),
                                      static_cast<float>(defaultGeom.rampStartYM),
                                      std::cos(aRad), std::sin(aRad)));
        slot.pbrUbo->properties.dataVariance = vsg::DYNAMIC_DATA;

        if (pipes.valid) {
            auto descSet = vsg::DescriptorSet::create(
                pipes.uboLayout,
                vsg::Descriptors{vsg::DescriptorBuffer::create(slot.pbrUbo, 0, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER)});
            auto bindSet = vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, pipes.pipelineLayout, 0, descSet);

            // 1. Opaque PBR CVN-78 hull + deck + island + JBDs + elevators + markings
            auto pbrGroup = vsg::StateGroup::create();
            pbrGroup->add(pipes.bindPbr);
            pbrGroup->add(bindSet);
            pbrGroup->addChild(staticPbrDraw);
            slot.transform->addChild(pbrGroup);

            // 2. Dynamic ocean-surface Kelvin V-wake, bow spray & twin-screw propeller wash
            auto wakeGroup = vsg::StateGroup::create();
            wakeGroup->add(pipes.bindWake);
            wakeGroup->add(bindSet);
            wakeGroup->addChild(wakeDraw);
            slot.transform->addChild(wakeGroup);
        } else if (fallbackHullState) {
            slot.transform->addChild(fallbackHullState);
        }

        // 3. Dynamic 4 arresting wires with explicit UPWARD (-z) ship-frame normals!
        slot.wireVerts = vsg::vec3Array::create(kWireCountU32);
        slot.wireColors = vsg::vec4Array::create(kWireCountU32);
        auto wireNorms = vsg::vec3Array::create(kWireCountU32, vsg::vec3(0.0f, 0.0f, -1.0f));
        fillDynamicWireVertices(defaultGeom, emptyOverlay, slot.wireVerts->data(), slot.wireColors->data(), kWireVertexCount);
        if (auto wireGroup = createFlatStateGroup(wireSettings, options)) {
            wireGroup->addChild(createFlatDraw(slot.wireVerts, slot.wireColors, true, wireNorms));
            slot.transform->addChild(wireGroup);
        }

        // 4. Dynamic catapult steam trail ribbons
        slot.steamVerts = vsg::vec3Array::create(kSteamCountU32);
        slot.steamColors = vsg::vec4Array::create(kSteamCountU32);
        fillCatapultSteamVertices(defaultGeom, emptyOverlay, 0.0, slot.steamVerts->data(), slot.steamColors->data(), kSteamVertexCount);
        if (auto steamGroup = createFlatStateGroup(fxSettings, options)) {
            steamGroup->addChild(createFlatDraw(slot.steamVerts, slot.steamColors, true));
            slot.transform->addChild(steamGroup);
        }

        // 5. Dynamic glowing IFLOLS meatball / green datum bar / wave-off / cut lights
        slot.iflolsVerts = vsg::vec3Array::create(kIflolsCountU32);
        slot.iflolsColors = vsg::vec4Array::create(kIflolsCountU32);
        fillIflolsVertices(defaultGeom, emptyOverlay, 0.0, 1.0f, slot.iflolsVerts->data(), slot.iflolsColors->data(), kIflolsVertexCount);
        if (auto iflolsGroup = createFlatStateGroup(fxSettings, options)) {
            iflolsGroup->addChild(createFlatDraw(slot.iflolsVerts, slot.iflolsColors, true));
            slot.transform->addChild(iflolsGroup);
        }

        slot.toggle->addChild(false, slot.transform);
        root_->addChild(slot.toggle);
    }
}

void CarrierVisuals::update(const std::vector<effects::CarrierState>& carriers,
                            const std::vector<effects::CarrierVisualOverlayState>& overlays,
                            double simTimeS,
                            float daylight) {
    activeCount_ = std::min(carriers.size(), kMaxCarriers);
    const effects::CarrierVisualOverlayState defaultOverlay{};
    const float clampedDaylight = std::clamp(daylight, 0.08f, 1.0f);

    for (std::size_t i = 0; i < kMaxCarriers; ++i) {
        CarrierSlot& slot = slots_[i];
        const bool active = i < activeCount_;
        slot.toggle->children[0].mask = active ? vsg::MASK_ALL : vsg::MASK_OFF;
        if (!active) {
            slot.lastId = effects::kNoCarrier;
            continue;
        }

        const effects::CarrierState& c = carriers[i];
        slot.lastId = c.id;
        slot.transform->matrix = shipToEcefMatrix(c);

        // Compute ship-local unit sun direction & sky-up direction for PBR + Wake UBO
        if (slot.pbrUbo) {
            const double* R = c.rotationShipToEcef;
            auto ecefToShipDir = [&](const vsg::dvec3& e) noexcept {
                const vsg::vec3 s(
                    static_cast<float>(R[0] * e.x + R[3] * e.y + R[6] * e.z),
                    static_cast<float>(R[1] * e.x + R[4] * e.y + R[7] * e.z),
                    static_cast<float>(R[2] * e.x + R[5] * e.y + R[8] * e.z));
                const float l = vsg::length(s);
                return l > 1e-5f ? (s / l) : vsg::vec3(0.0f, 0.0f, -1.0f);
            };
            const vsg::dvec3 posEcef(c.positionEcef[0], c.positionEcef[1], c.positionEcef[2]);
            const vsg::vec3 upLocal = vsg::length2(posEcef) > 1.0
                                          ? ecefToShipDir(vsg::normalize(posEcef))
                                          : vsg::vec3(0.0f, 0.0f, -1.0f);
            vsg::vec3 sunLocal = vsg::normalize(vsg::vec3(0.45f, -0.45f, -0.77f));
            if (hasSunDir_ && vsg::length2(sunDirEcef_) > 1e-6) {
                sunLocal = ecefToShipDir(vsg::normalize(sunDirEcef_));
            }
            const float speedMs = static_cast<float>(std::max(
                std::hypot(c.velocityNedMs[0], c.velocityNedMs[1]),
                std::abs(c.steadySpeedMs)));
            const float aRad = static_cast<float>(c.geometry.angledDeckRad());
            slot.pbrUbo->set(0, vsg::vec4(sunLocal.x, sunLocal.y, sunLocal.z, clampedDaylight));
            slot.pbrUbo->set(1, vsg::vec4(upLocal.x, upLocal.y, upLocal.z, static_cast<float>(simTimeS)));
            slot.pbrUbo->set(2, vsg::vec4(speedMs, static_cast<float>(c.seaState),
                                          static_cast<float>(c.geometry.deckHeightMslM), 0.72f));
            slot.pbrUbo->set(3, vsg::vec4(static_cast<float>(c.geometry.rampStartXM),
                                          static_cast<float>(c.geometry.rampStartYM),
                                          std::cos(aRad), std::sin(aRad)));
            slot.pbrUbo->dirty();
        }

        const effects::CarrierVisualOverlayState* ov = &defaultOverlay;
        for (const auto& candidate : overlays) {
            if (candidate.carrierId == c.id) {
                ov = &candidate;
                break;
            }
        }

        fillDynamicWireVertices(c.geometry, *ov, slot.wireVerts->data(), slot.wireColors->data(), kWireVertexCount);
        slot.wireVerts->dirty();
        slot.wireColors->dirty();

        fillCatapultSteamVertices(c.geometry, *ov, simTimeS, slot.steamVerts->data(), slot.steamColors->data(), kSteamVertexCount);
        slot.steamVerts->dirty();
        slot.steamColors->dirty();

        fillIflolsVertices(c.geometry, *ov, simTimeS, clampedDaylight, slot.iflolsVerts->data(), slot.iflolsColors->data(), kIflolsVertexCount);
        slot.iflolsVerts->dirty();
        slot.iflolsColors->dirty();
    }
}

} // namespace fsim::world
