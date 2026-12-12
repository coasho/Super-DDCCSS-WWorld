#include "visualization/scene/CarrierVisuals.h"

#include "foundation/core/Log.h"
#include "visualization/scene/FlatGeometry.h"
#include "visualization/scene/Sky.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace fsim::world {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr double kPiD = 3.14159265358979323846;
constexpr double kDegToRadD = kPiD / 180.0;

// UBO layout size (43 x vec4 = 688 bytes):
//   [0]      sunDirLocal (xyz = unit sun dir in ship frame, w = daylight 0..1)
//   [1]      skyUpLocal  (xyz = unit up in ship frame, w = simTimeS)
//   [2]      shipMotion  (x = speedMs, y = seaState, z = deckHeightMslM, w = betaM m^-1)
//   [3]      angledParams(x = rampStartXM, y = rampStartYM, z = cos(angledRad), w = sin(angledRad))
//   [4]      hullParams  (x = halfLenM, y = halfWaterlineBeamM, z = skiJumpStartXM, w = acCasterCount)
//   [5..10]  shadowMin[6](xyz = box min in ship frame, w = active 0/1)
//   [11..16] shadowMax[6](xyz = box max in ship frame, w = penumbraScale)
//   [17..24] acPosSpan[8](xyz = aircraft center in ship frame, w = halfWingspanM)
//   [25..32] acFwdLen[8] (xyz = aircraft forward unit dir, w = halfLengthM)
//   [33..40] acRightRad[8](xyz = aircraft right unit dir, w = fuselageRadiusM)
//   [41]     weatherEnv  (x = overcast 0..1, y = precipitation 0..1, z = skyFillScale, w = 0)
//   [42]     sunColorEnv (rgb = direct sun color * intensity from Sky::daylightAt, a = skyLum)
constexpr std::size_t kCarrierUboVec4Count = 43u;
constexpr std::size_t kStructureShadowBoxes = 6u;

// Material IDs packed into vertex attribute location 2 (inMat.x)
constexpr float kMatDeck      = 0.0f; // Flight deck nonskid asphalt + 3 m padeye stars + rubber scuffs + seams
constexpr float kMatHull      = 1.0f; // Naval Haze Gray / PLAN Blue-Grey steel hull/island/sponsons + plate seams
constexpr float kMatMarking   = 2.0f; // Painted flight deck stripes, tramlines, foul lines, hull numbers, chevrons
constexpr float kMatSteel     = 3.0f; // Weathered/brushed bare steel: catapults, JBDs, chocks, elevators, masts
constexpr float kMatGlass     = 4.0f; // Glossy dark-tinted armored PriFly & Navigation Bridge / LSO glazing
constexpr float kMatSpyRadar  = 5.0f; // Phased-array AESA panels (AN/SPY-6 / DBR / Type 346 / 346A / Type 003)
constexpr float kMatBootRed   = 6.0f; // Anti-fouling oxide red boot-topping & underwater hull
constexpr float kMatHangar    = 7.0f; // Recessed hangar bay interiors with subtle warm interior work lights

struct StructureShadowBox {
    vsg::vec3 bmin{0.0f, 0.0f, 0.0f};
    vsg::vec3 bmax{0.0f, 0.0f, 0.0f};
    float penumbraScale = 1.0f;
    bool active = false;
};

struct IslandLayout {
    float x0 = -104.0f, x1 = -62.0f;
    float y0 = 22.6f, y1 = 34.6f;
    float deckNumX = 148.0f, deckNumY = 1.0f, deckNumH = 13.5f;
    float islandNumX = -82.0f, islandNumZOff = -10.4f, islandNumH = 5.6f;
    float hullBowNumX = 138.0f, hullBowNumZOff = 6.2f, hullBowNumH = 5.2f;
    std::array<StructureShadowBox, kStructureShadowBoxes> shadowBoxes{};
};

struct ClassCatapultDef {
    float startX = 0.0f;
    float startY = 0.0f;
    float strokeM = 94.5f;
    float headingDeg = 0.0f;
    bool raisedJbd = false;
};

// ============================================================================
// Embedded GLSL GGX PBR + Analytical Deck Shadows + Padeye Micro-Detail Shader
// ============================================================================
const char* kCarrierPbrVertGlsl = R"GLSL(#version 450

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(std140, set = 0, binding = 0) uniform CarrierUbo {
    vec4 sunDirLocal;
    vec4 skyUpLocal;
    vec4 shipMotion;
    vec4 angledParams;
    vec4 hullParams;
    vec4 shadowMin[6];
    vec4 shadowMax[6];
    vec4 acPosSpan[8];
    vec4 acFwdLen[8];
    vec4 acRightRad[8];
    vec4 weatherEnv;
    vec4 sunColorEnv;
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
    vec4 sunDirLocal;
    vec4 skyUpLocal;
    vec4 shipMotion;
    vec4 angledParams;
    vec4 hullParams;
    vec4 shadowMin[6];
    vec4 shadowMax[6];
    vec4 acPosSpan[8];
    vec4 acFwdLen[8];
    vec4 acRightRad[8];
    vec4 weatherEnv;
    vec4 sunColorEnv;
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
    const mat2 rot = mat2(0.8, -0.6, 0.6, 0.8);
    float v = 0.0;
    float a = 0.5;
    for (int i = 0; i < 3; ++i) {
        v += a * vnoise(p);
        p = rot * p * 2.07 + vec2(13.7, 7.3);
        a *= 0.5;
    }
    return v;
}

vec3 shoulderTone(vec3 x) {
    const float knee = 0.80;
    return mix(x, knee + (1.0 - knee) * (1.0 - exp(-(x - knee) / (1.0 - knee))), step(knee, x));
}

// Analytical sunlit ray-AABB shadow caster for class-specific island tiers, mast & raised JBDs
float evalStructureShadows(vec3 P, vec3 L, vec3 N) {
    if (dot(N, L) <= 0.015) return 1.0;
    vec3 ro = P + N * 0.16;
    vec3 safeL = vec3(abs(L.x) < 1e-5 ? 1e-5 : L.x,
                      abs(L.y) < 1e-5 ? 1e-5 : L.y,
                      abs(L.z) < 1e-5 ? 1e-5 : L.z);
    vec3 invL = 1.0 / safeL;
    float vis = 1.0;
    for (int i = 0; i < 6; ++i) {
        if (ubo.shadowMin[i].w < 0.5) continue;
        vec3 bmin = ubo.shadowMin[i].xyz;
        vec3 bmax = ubo.shadowMax[i].xyz;
        vec3 t0s = (bmin - ro) * invL;
        vec3 t1s = (bmax - ro) * invL;
        vec3 tmin = min(t0s, t1s);
        vec3 tmax = max(t0s, t1s);
        float tEnter = max(max(tmin.x, tmin.y), tmin.z);
        float tExit  = min(min(tmax.x, tmax.y), tmax.z);
        if (tExit > max(tEnter, 0.25) && tEnter > -0.05) {
            float hitT = max(tEnter, 0.25);
            vec3 hitP = ro + L * hitT;
            vec3 dEdge = min(hitP - bmin, bmax - hitP);
            // Median of the 3 face clearances is the exact tangential silhouette distance on the entry face
            float edgeClear = min(max(dEdge.x, dEdge.y), max(min(dEdge.x, dEdge.y), dEdge.z));
            float pen = 0.14 + hitT * 0.015 * max(ubo.shadowMax[i].w, 0.35);
            float occ = smoothstep(-pen * 0.35, pen, edgeClear);
            vis = min(vis, 1.0 - 0.84 * occ);
        }
    }
    return vis;
}

// Analytical sunlit aircraft silhouette shadow + grounded under-belly contact AO on the flight deck
void evalAircraftShadows(vec3 P, vec3 L, vec3 U, inout float sunVis, inout float contactAo) {
    int nAc = int(ubo.hullParams.w + 0.5);
    if (nAc <= 0) return;
    float lDotU = dot(L, U);
    for (int i = 0; i < 8; ++i) {
        if (i >= nAc) break;
        vec3 acPos = ubo.acPosSpan[i].xyz;
        float halfSpan = max(ubo.acPosSpan[i].w, 2.0);
        vec3 acFwd = ubo.acFwdLen[i].xyz;
        float halfLen = max(ubo.acFwdLen[i].w, 3.0);
        vec3 acRight = ubo.acRightRad[i].xyz;
        float fuseR = max(ubo.acRightRad[i].w, 0.85);

        vec3 dP = P - acPos;
        float heightAboveDeck = dot(acPos - P, U);
        if (heightAboveDeck > -1.0 && heightAboveDeck < 6.0) {
            float hFade = 1.0 - smoothstep(1.2, 5.5, max(heightAboveDeck, 0.0));
            float uLoc = dot(dP, acFwd);
            float vLoc = dot(dP, acRight);
            float fuseD = length(vec2(uLoc / (halfLen * 0.88), vLoc / (fuseR * 2.1)));
            float wingD = length(vec2((uLoc + halfLen * 0.10) / (halfLen * 0.36), vLoc / (halfSpan * 0.92)));
            float aoMask = max(1.0 - smoothstep(0.50, 1.25, fuseD),
                               (1.0 - smoothstep(0.48, 1.18, wingD)) * 0.72);
            contactAo *= (1.0 - 0.56 * aoMask * hFade);
        }

        if (lDotU > 0.06 && heightAboveDeck > 0.05 && heightAboveDeck < 160.0) {
            float tRay = heightAboveDeck / lDotU;
            vec3 q = P + L * tRay - acPos;
            float u = dot(q, acFwd);
            float v = abs(dot(q, acRight));
            float blur = 0.20 + 0.026 * tRay;

            float fuseHalfW = fuseR * mix(1.0, 0.34, clamp(u / halfLen, 0.0, 1.0));
            float dFuse = max(abs(u) - halfLen * 0.96, v - fuseHalfW);

            float spanFrac = clamp(v / halfSpan, 0.0, 1.0);
            float wingLe = halfLen * (0.22 - 0.44 * spanFrac);
            float wingTe = halfLen * (-0.34 - 0.14 * spanFrac);
            float dWing = max(max(u - wingLe, wingTe - u), v - halfSpan);

            float tailHalfSpan = halfSpan * 0.40;
            float tailFrac = clamp(v / max(tailHalfSpan, 0.5), 0.0, 1.0);
            float tailLe = halfLen * (-0.56 - 0.18 * tailFrac);
            float tailTe = halfLen * (-0.94 - 0.04 * tailFrac);
            float dTail = max(max(u - tailLe, tailTe - u), v - tailHalfSpan);

            float sdf = min(dFuse, min(dWing, dTail));
            float distFade = 1.0 - smoothstep(75.0, 160.0, heightAboveDeck);
            float occ = (1.0 - smoothstep(-blur, blur, sdf)) * distFade;
            sunVis = min(sunVis, 1.0 - 0.84 * occ);
        }
    }
}

void main() {
    vec3 V = normalize(v_viewDirLocal);
    vec3 N = normalize(v_normalLocal);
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

    float nearDetail = 1.0 - smoothstep(450.0, 2600.0, v_viewDist);

    // ------------------------------------------------------------------------
    // Procedural Human-Scale Material Micro-Detail Synthesis
    // ------------------------------------------------------------------------
    if (matId == 0) {
        // Authentic MIL-PRF-24667 continuous rolled non-skid epoxy grit + flush tie-down padeyes + rubber scuffs
        // (zero fabricated 6m x 4m checkerboard tile grids on continuous non-skid coating).
        vec2 xy = v_posLocal.xy;
        float foot = max(length(fwidth(xy)), 0.004);
        float macroWear = fbm3(xy * 0.028 + vec2(4.1, 9.2));
        float fineGrit = (nearDetail > 0.01) ? (vnoise(xy * 4.2) * 0.62 + vnoise(xy * 13.5) * 0.38) : 0.5;

        // Angled landing strip coordinates for realistic heavy rubber tire touchdown streaks
        vec2 dAng = xy - ubo.angledParams.xy;
        float ca = ubo.angledParams.z;
        float sa = ubo.angledParams.w;
        float along = dAng.x * ca + dAng.y * sa;
        float crossM = -dAng.x * sa + dAng.y * ca;

        float zoneAlong = smoothstep(10.0, 36.0, along) * (1.0 - smoothstep(92.0, 152.0, along));
        float rubberScuff = 0.0;
        if (zoneAlong > 0.005 && abs(crossM) < 14.0) {
            float zoneCross = exp(-0.5 * (crossM / 5.0) * (crossM / 5.0));
            float tireTracks = exp(-0.5 * pow((abs(crossM) - 1.65) / 1.15, 2.0)) * 0.85 +
                               exp(-0.5 * pow((abs(crossM) - 2.35) / 1.05, 2.0)) * 0.45 +
                               exp(-0.5 * pow(crossM / 1.85, 2.0)) * 0.52;
            float streakFine = fbm3(vec2(along * 0.045, crossM * 1.15 + 3.0));
            rubberScuff = clamp(zoneAlong * (0.40 * zoneCross + 0.82 * tireTracks) *
                                smoothstep(0.26, 0.74, streakFine), 0.0, 0.90);
        }

        // Jet-blast soot darkening aft of bow launch spots/catapults
        float bowBlast = smoothstep(26.0, 58.0, xy.x) * (1.0 - smoothstep(95.0, 145.0, xy.x)) *
                         (exp(-0.5 * pow((xy.y - 9.0) / 3.0, 2.0)) + exp(-0.5 * pow((xy.y + 6.0) / 3.0, 2.0))) * 0.28;

        baseCol *= (0.88 + 0.22 * macroWear);
        baseCol *= mix(1.0, 0.88 + 0.24 * fineGrit, nearDetail);
        baseCol = mix(baseCol, vec3(0.025, 0.028, 0.032), rubberScuff * 0.74);
        baseCol *= (1.0 - bowBlast);
        roughness = clamp(roughness + (fineGrit - 0.5) * 0.14 * nearDetail - rubberScuff * 0.18, 0.44, 0.95);

        // 3.0 m x 3.0 m flush recessed 5-point-star tie-down padeye array (subtle close-up scale cue)
        float padFade = 1.0 - smoothstep(0.040, 0.18, foot);
        if (padFade > 0.01) {
            vec2 padLocal = mod(xy + vec2(1.5), vec2(3.0)) - vec2(1.5);
            float padR = length(padLocal);
            if (padR < 0.20) {
                float ang = atan(padLocal.y, padLocal.x);
                float starR = 0.088 + 0.034 * cos(5.0 * ang);
                float rimMask = smoothstep(0.145, 0.122, padR) * smoothstep(starR - 0.010, starR + 0.012, padR);
                float holeMask = 1.0 - smoothstep(starR - 0.010, starR + 0.010, padR);
                baseCol = mix(baseCol, vec3(0.028, 0.031, 0.036), holeMask * 0.68 * padFade);
                baseCol = mix(baseCol, vec3(0.22, 0.24, 0.26), rimMask * 0.34 * padFade);
                roughness = mix(roughness, 0.44, rimMask * 0.55 * padFade);
                ao *= (1.0 - 0.30 * holeMask * padFade);
            }
        }

        // Subtle analytical micro-normal non-skid grit perturbation (only inside nearDetail range)
        if (nearDetail > 0.01) {
            float gx = (vnoise(xy * 5.6 + vec2(0.15, 0.0)) - vnoise(xy * 5.6 - vec2(0.15, 0.0))) * 0.14 * nearDetail;
            float gy = (vnoise(xy * 5.6 + vec2(0.0, 0.15)) - vnoise(xy * 5.6 - vec2(0.0, 0.15))) * 0.14 * nearDetail;
            N = normalize(N + vec3(gx, gy, 0.0));
        }

        // Wet flight deck PBR (rain precipitation + heavy sea-state bow spray):
        // Lekner & Dorf (1988) porous non-skid darkening + pooled Fresnel sheen
        float sprayWet = smoothstep(3.5, 5.5, ubo.shipMotion.y) * smoothstep(20.0, 145.0, xy.x) * 0.45;
        float deckWet = clamp(max(ubo.weatherEnv.y, sprayWet), 0.0, 1.0);
        if (deckWet > 0.01) {
            float pool = smoothstep(0.26, 0.78, macroWear * 0.72 + fineGrit * 0.28);
            float wFilm = deckWet * (0.42 + 0.58 * pool);
            baseCol *= mix(1.0, 0.58, wFilm);
            roughness = mix(roughness, 0.11 + 0.16 * (1.0 - pool), wFilm);
        }
    } else if (matId == 1) {
        // Painted butt-welded naval steel hull & island: smooth painted bulkheads with subtle marine salt weathering
        // and waterline splash wetness (zero fabricated 9m x 2.4m brick-wall plate grid seams).
        vec2 uvSide = vec2(v_posLocal.x + v_posLocal.y * 0.45, v_posLocal.z);
        float weather = fbm3(uvSide * 0.07 + vec2(1.7, 5.1));
        float runoff = smoothstep(0.58, 0.88, fbm3(vec2(uvSide.x * 0.40, uvSide.y * 0.045))) * 0.075;

        baseCol *= (0.95 + 0.10 * weather - runoff);

        // Waterline splash wetness band (z near 0.0, where ship +z is down)
        float wetBand = smoothstep(-3.2, 0.4, v_posLocal.z);
        baseCol *= mix(1.0, 0.72, wetBand);
        roughness = mix(roughness, 0.16, wetBand);
    } else if (matId == 2) {
        // Painted markings & dynamic hull numbers: crisp high-contrast paint with light nonskid wear
        float grain = vnoise(v_posLocal.xy * 4.5 + v_posLocal.z * 2.0);
        baseCol *= mix(1.0, 0.90 + 0.16 * grain, nearDetail);
        roughness = clamp(roughness + (grain - 0.5) * 0.10 * nearDetail, 0.35, 0.85);
    } else if (matId == 3) {
        // Weathered bare/brushed steel: catapult tracks, wheel chocks, JBDs, elevators, masts, Tilly crane
        float brush = fbm3(vec2(v_posLocal.x * 1.4, v_posLocal.y * 0.45 + v_posLocal.z * 0.8));
        baseCol *= (0.86 + 0.28 * brush);
        roughness = clamp(roughness + (brush - 0.5) * 0.18, 0.18, 0.62);
    } else if (matId == 4) {
        // Glossy armored PriFly, Navigation Bridge & LSO windbreak glazing
        roughness = 0.05;
        metallic = 0.18;
    } else if (matId == 5) {
        // Phased-array AESA radar panels (SPY-6 / Type 346 / Type 346A / Type 003 T/R module grid)
        vec2 grid = fract((v_posLocal.xz + v_posLocal.yz) * 2.4);
        float micro = (smoothstep(0.06, 0.14, grid.x) * smoothstep(0.06, 0.14, grid.y));
        baseCol *= mix(0.89, 1.04, micro * nearDetail + (1.0 - nearDetail));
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
    // Analytical Sunlit Shadows (Island + Mast + Raised JBDs + Live Aircraft)
    // ------------------------------------------------------------------------
    float shadowVis = evalStructureShadows(v_posLocal, L, N);
    float deckContactAo = 1.0;
    if (dot(N, U) > 0.65 && (matId == 0 || matId == 2 || matId == 3)) {
        evalAircraftShadows(v_posLocal, L, U, shadowVis, deckContactAo);
    }
    ao *= deckContactAo;

    // ------------------------------------------------------------------------
    // Cook-Torrance GGX Direct Sunlight + Maritime Sky/Ocean Hemisphere IBL
    // ------------------------------------------------------------------------
    vec3 F0 = mix(vec3(0.04), baseCol, metallic);
    if (matId == 4) F0 = vec3(0.09, 0.11, 0.13);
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

    float overcast = clamp(ubo.weatherEnv.x, 0.0, 1.0);
    // Physically calibrated Cook-Torrance maritime sun-to-sky contrast (~5:1 on clear days):
    // bright sunlit Haze Gray steel & crisp white markings vs rich cool marine-blue shadows under overhangs/island.
    vec3 sunCol = ubo.sunColorEnv.rgb * 6.2;
    float sunLum = max(dot(ubo.sunColorEnv.rgb, vec3(0.2126, 0.7152, 0.0722)), 1e-4);
    vec3 sunTint = ubo.sunColorEnv.rgb / max(max(ubo.sunColorEnv.r, max(ubo.sunColorEnv.g, ubo.sunColorEnv.b)), 1e-4);
    float shadowVisEff = mix(shadowVis, 1.0, overcast * 0.85);
    vec3 direct = (diffCol / 3.14159265 + specBrdf) * sunCol * (ndl * shadowVisEff);

    // 3-zone maritime sky / horizon / cobalt-ocean bounce IBL (synchronized with overcast & daylight)
    vec3 Rvec = reflect(-V, N);
    float rUp = dot(Rvec, U);
    float nUp = dot(N, U);
    float skyScale = max(ubo.weatherEnv.z, 0.05);
    vec3 skyZenith = mix(vec3(0.16, 0.36, 0.76), vec3(0.46, 0.51, 0.58), overcast) * (daylight * (0.55 + 0.75 * skyScale));
    vec3 skyHorizon = mix(vec3(0.44, 0.58, 0.78), vec3(0.56, 0.61, 0.68), overcast) * (daylight * (0.55 + 0.75 * skyScale));
    vec3 oceanBounce = vec3(0.05, 0.16, 0.30) * (daylight * (1.0 - 0.35 * overcast));

    float hWidth = mix(0.06, 0.45, roughness);
    float skyMask = smoothstep(-hWidth, hWidth, rUp);
    vec3 upperEnv = mix(skyHorizon, skyZenith, pow(clamp(rUp, 0.0, 1.0), 0.65));
    vec3 lowerEnv = mix(skyHorizon * 0.42, oceanBounce * 1.40, smoothstep(0.0, -0.45, rUp));
    vec3 envRefl = mix(lowerEnv, upperEnv, skyMask);

    float rdotS = max(dot(Rvec, L), 0.0);
    float glintExp = mix(140.0, 8.0, roughness * roughness);
    envRefl += sunTint * pow(rdotS, glintExp) * mix(1.8, 0.16, roughness) * (sunLum * 2.2) * (0.20 + 0.80 * shadowVisEff);

    vec3 Fenv = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(1.0 - ndv, 5.0);
    float specWeight = mix(1.0, 0.32, roughness * roughness);
    vec3 hemiDiff = mix(oceanBounce * 0.95, mix(skyHorizon * 0.52, skyZenith * 0.72, 0.5), 0.5 + 0.5 * nUp);
    vec3 ambient = diffCol * (hemiDiff * 0.54 + vec3(0.032, 0.042, 0.058) * daylight) * ao
                 + Fenv * envRefl * (specWeight * (0.45 + 0.55 * ao));

    vec3 color = direct * (0.35 + 0.65 * ao) + ambient + emissive;

    // Exact two-scale-height exponential marine aerial perspective with live Koschmieder visibility (betaM)
    float betaM = max(ubo.shipMotion.w, 1.5e-6);
    if (v_viewDist > 35.0) {
        const vec3 betaR = vec3(5.802e-6, 13.558e-6, 33.100e-6);
        vec3 viewDir = -V;
        float cosZenith = max(abs(dot(viewDir, U)), 0.02);
        float eyeDh = max(dot(V * v_viewDist, U), 0.0);
        float dR = eyeDh / 8000.0;
        float pathR = (dR > 1e-3) ? (v_viewDist * (1.0 - exp(-dR)) / dR) : (v_viewDist * (1.0 - 0.5 * dR));
        float dM = eyeDh / 1200.0;
        float pathM = (dM > 1e-3) ? (v_viewDist * (1.0 - exp(-dM)) / dM) : (v_viewDist * (1.0 - 0.5 * dM));
        pathR = min(pathR, 8000.0 / cosZenith);
        pathM = min(pathM, 1200.0 / cosZenith);
        vec3 tauR = betaR * pathR;
        vec3 tauM = vec3(betaM * pathM);
        vec3 tauT = max(tauR + tauM, vec3(1e-7));
        vec3 fex = exp(-tauT);
        float cosTheta = dot(viewDir, L);
        float phaseR = 0.0596831 * (1.0 + cosTheta * cosTheta);
        float g = mix(0.76, 0.62, clamp((betaM - 4.0e-6) / 6.0e-4, 0.0, 1.0));
        float gg = g * g;
        float hDenom = max(1.0 + gg - 2.0 * g * cosTheta, 1e-4);
        float phaseM = 0.1193662 * (1.0 - gg) * (1.0 + cosTheta * cosTheta) / ((2.0 + gg) * hDenom * sqrt(hDenom));
        float multiHere = 0.85 * (1.0 - cosZenith);
        vec3 hazeLight = ubo.sunColorEnv.rgb + vec3(0.45, 0.52, 0.62) * (skyScale * overcast);
        vec3 inScatter = (tauR * (phaseR + multiHere) + tauM * phaseM) / tauT * hazeLight * (vec3(1.0) - fex);
        color = color * fex + inScatter;
    }

    outColor = vec4(shoulderTone(max(color, vec3(0.0))), v_color.a);
}
)GLSL";

// ============================================================================
// Embedded GLSL Dynamic Class-Scaled Ocean Kelvin V-Wake, Bow Spray & Prop Wash
// ============================================================================
const char* kCarrierWakeVertGlsl = R"GLSL(#version 450

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(std140, set = 0, binding = 0) uniform CarrierUbo {
    vec4 sunDirLocal;
    vec4 skyUpLocal;
    vec4 shipMotion;
    vec4 angledParams;
    vec4 hullParams;
    vec4 shadowMin[6];
    vec4 shadowMax[6];
    vec4 acPosSpan[8];
    vec4 acFwdLen[8];
    vec4 acRightRad[8];
    vec4 weatherEnv;
    vec4 sunColorEnv;
} ubo;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec2 inWakeCoord;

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
    vec4 sunDirLocal;
    vec4 skyUpLocal;
    vec4 shipMotion;
    vec4 angledParams;
    vec4 hullParams;
    vec4 shadowMin[6];
    vec4 shadowMax[6];
    vec4 acPosSpan[8];
    vec4 acFwdLen[8];
    vec4 acRightRad[8];
    vec4 weatherEnv;
    vec4 sunColorEnv;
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

float hullHalfBeam(float x, float halfLen, float halfW) {
    float fwdKnee = halfLen * 0.57;
    float aftKnee = -halfLen * 0.69;
    if (x > fwdKnee) {
        float t = clamp((x - fwdKnee) / max(halfLen - fwdKnee, 1.0), 0.0, 1.0);
        return halfW * (1.0 - 0.90 * t * t);
    }
    if (x < aftKnee) {
        float t = clamp((aftKnee - x) / max(halfLen + aftKnee, 1.0), 0.0, 1.0);
        return halfW * (1.0 - 0.30 * t);
    }
    return halfW;
}

void main() {
    float x = v_xy.x;
    float y = v_xy.y;
    float ay = abs(y);
    float halfLen = max(ubo.hullParams.x, 120.0);
    float halfBeam = max(ubo.hullParams.y, 16.0);
    float speed = max(ubo.shipMotion.x, 2.5);
    float speed01 = smoothstep(0.5, 8.0, speed);
    float t = ubo.skyUpLocal.w;
    float daylight = clamp(ubo.sunDirLocal.w, 0.08, 1.0);

    float edgeMask = smoothstep(-645.0, -520.0, x) * (1.0 - smoothstep(182.0, 202.0, x))
                   * (1.0 - smoothstep(155.0, 205.0, ay));
    if (edgeMask <= 0.001) discard;

    vec2 flowUv = vec2((x + t * speed * 0.85) * 0.048, y * 0.055);
    float froth = fbm4(flowUv);
    float fineLace = fbm4(flowUv * 2.85 + vec2(t * 0.35, -t * 0.15));
    float laceMask = smoothstep(0.26, 0.72, froth * 0.62 + fineLace * 0.52);

    // 1. Waterline hull foam collar scaled to exact class length & waterline beam
    float hb = hullHalfBeam(clamp(x, -halfLen, halfLen), halfLen, halfBeam);
    float alongHull = smoothstep(-halfLen - 4.0, -halfLen + 8.0, x) * (1.0 - smoothstep(halfLen - 6.0, halfLen + 4.0, x));
    float distToHull = abs(ay - hb);
    float collarW = mix(2.2, 6.2, speed01) + 2.2 * froth;
    float hullCollar = alongHull * exp(-pow(distToHull / collarW, 2.0)) * (0.45 + 0.55 * fineLace);
    float insideHull = smoothstep(-halfLen + 2.0, -halfLen + 11.0, x) * (1.0 - smoothstep(halfLen - 11.0, halfLen - 1.0, x))
                     * (1.0 - smoothstep(hb - 2.0, hb + 0.8, ay));

    // 2. Curling frothy bow wave & shoulder spray at exact class stem (+halfLen)
    float bowAhead = (halfLen + 1.2) - x;
    float bowZone = smoothstep(-5.0, 6.0, bowAhead) * (1.0 - smoothstep(32.0, 95.0, bowAhead));
    float bowCurveY = sqrt(max(bowAhead + 2.5, 0.0)) * 3.1 + 1.8;
    float bowSpray = bowZone * exp(-pow((ay - bowCurveY) / (3.8 + 0.055 * max(bowAhead, 0.0)), 2.0))
                   * (0.55 + 0.65 * froth) * (0.45 + 0.55 * speed01);

    // 3. Expanding 19.5-deg Lord Kelvin V-Wake arms
    float dBow = max((halfLen - 4.0) - x, 0.0);
    float kelvinY = 8.0 + dBow * 0.35355;
    float armWidth = 6.5 + dBow * 0.048;
    float armDist = abs(ay - kelvinY);
    float wavePhase = cos(dBow * 0.145 - ay * 0.19 - t * speed * 0.14 + froth * 2.4);
    float crestLine = smoothstep(0.10, 0.92, 0.5 + 0.5 * wavePhase);
    float secondaryArm = exp(-pow((ay - kelvinY * 0.72) / (armWidth * 0.9), 2.0)) * 0.45;
    float kelvinFade = smoothstep(12.0, 55.0, dBow) * (1.0 - smoothstep(360.0, 620.0, dBow));
    float kelvinWake = kelvinFade * (exp(-pow(armDist / armWidth, 2.0)) * (0.45 + 0.55 * crestLine) + secondaryArm)
                     * (0.42 + 0.68 * laceMask) * (0.35 + 0.65 * speed01);

    // 4. Turbulent churning propeller wash behind exact stern transom (-halfLen)
    float dStern = max((-halfLen + 4.0) - x, 0.0);
    float sternMask = smoothstep(-4.0, 14.0, dStern) * (1.0 - smoothstep(260.0, 610.0, dStern));
    float washHalfW = 13.5 + dStern * 0.042;
    float washProfile = exp(-pow(ay / washHalfW, 2.2));
    float shaftJets = (exp(-pow((ay - 6.6) / (3.8 + dStern * 0.015), 2.0)) +
                       exp(-pow(ay / (5.5 + dStern * 0.02), 2.0)) * 0.55) *
                      (1.0 - smoothstep(120.0, 320.0, dStern));
    float propChurn = sternMask * (washProfile * (0.52 + 0.65 * laceMask) + shaftJets * (0.50 + 0.50 * fineLace))
                    * (0.40 + 0.60 * speed01);
    float bubblePlume = sternMask * exp(-pow(ay / (washHalfW * 1.48), 2.0))
                      * (0.55 + 0.45 * froth) * (0.45 + 0.55 * speed01);

    float whiteFoam = clamp((hullCollar * 0.85 + bowSpray * 1.15 + kelvinWake * 0.62 + propChurn * 0.92) * (1.0 - insideHull), 0.0, 1.0);
    float turquoise = clamp((bubblePlume * 0.65 + kelvinWake * 0.25) * (1.0 - insideHull), 0.0, 0.82);

    float totalAlpha = clamp(max(whiteFoam * 0.92, turquoise * 0.58) * edgeMask, 0.0, 0.94);
    if (totalAlpha < 0.015) discard;

    vec3 L = normalize(ubo.sunDirLocal.xyz);
    vec3 U = normalize(ubo.skyUpLocal.xyz);
    float sunFactor = clamp(dot(L, U), 0.0, 1.0);
    vec3 sunTint = mix(vec3(0.95, 0.86, 0.76), vec3(1.00, 0.99, 0.97), smoothstep(0.08, 0.40, sunFactor));
    vec3 foamWhite = sunTint * (0.86 * daylight) + vec3(0.08, 0.14, 0.22) * daylight;
    vec3 bubbleTurq = vec3(0.09, 0.48, 0.54) * (0.78 * daylight) + vec3(0.04, 0.16, 0.22) * daylight;

    float whiteRatio = clamp(whiteFoam / max(whiteFoam + turquoise * 0.55, 1e-4), 0.0, 1.0);
    vec3 col = mix(bubbleTurq, foamWhite, smoothstep(0.18, 0.72, whiteRatio));

    float distFade = 1.0 - smoothstep(4500.0, 12000.0, v_viewDist);
    outColor = vec4(col, totalAlpha * distFade);
}
)GLSL";

// ============================================================================
// Class-Specific Planform, Ski-Jump Curve, Catapults & Shadow Layout Helpers
// ============================================================================
effects::CarrierClass toSimCarrierClass(CarrierVisualClass vc) noexcept {
    switch (vc) {
    case CarrierVisualClass::NimitzCvn68: return effects::CarrierClass::NimitzCvn68;
    case CarrierVisualClass::NimitzReaganCvn76: return effects::CarrierClass::NimitzReaganCvn76;
    case CarrierVisualClass::FordCvn78: return effects::CarrierClass::FordCvn78;
    case CarrierVisualClass::Type001LiaoningCv16: return effects::CarrierClass::Type001LiaoningCv16;
    case CarrierVisualClass::Type002ShandongCv17: return effects::CarrierClass::Type002ShandongCv17;
    case CarrierVisualClass::Type003FujianCv18: return effects::CarrierClass::Type003FujianCv18;
    }
    return effects::CarrierClass::FordCvn78;
}

double skiJumpRiseAtX(const CarrierVisuals::ResolvedCarrierIdentity& id, double x) noexcept {
    if (!id.isStobar || id.skiJumpLengthM <= 1.0 || id.skiJumpExitDeg <= 0.1) return 0.0;
    const double u = std::clamp((x - id.skiJumpStartXM) / id.skiJumpLengthM, 0.0, 1.0);
    if (u <= 0.0) return 0.0;
    // Exact match to effects::CarrierGeometry::deckSurfaceHeightLocalM (0.000 mm wheel alignment):
    // C1/C2 convex polynomial ramp: h(0)=0, h'(0)=0, h'(1)=tan(exitDeg).
    const double tanExit = std::tan(id.skiJumpExitDeg * kDegToRadD);
    return id.skiJumpLengthM * tanExit * (0.25 * u * u + (1.0 / 6.0) * u * u * u);
}

double skiJumpSlopeRadAtX(const CarrierVisuals::ResolvedCarrierIdentity& id, double x) noexcept {
    if (!id.isStobar || id.skiJumpLengthM <= 1.0 || id.skiJumpExitDeg <= 0.1) return 0.0;
    const double u = std::clamp((x - id.skiJumpStartXM) / id.skiJumpLengthM, 0.0, 1.0);
    if (u <= 0.0) return 0.0;
    // Exact match to effects::CarrierGeometry::deckSurfaceSlopePitchRad.
    const double tanExit = std::tan(id.skiJumpExitDeg * kDegToRadD);
    const double dhdx = tanExit * (0.5 * u + 0.5 * u * u);
    return std::atan(dhdx);
}

void deckEdgesForClass(const CarrierVisuals::ResolvedCarrierIdentity& id, float x,
                       float& yPort, float& yStbd) noexcept {
    const float halfLen = static_cast<float>(0.5 * id.lengthM);
    if (id.isStobar) {
        // PLAN Type 001 Liaoning / Type 002 Shandong: aligned 1:1 with CarrierGeometry::isPointOnDeck
        yStbd = (id.visualClass == CarrierVisualClass::Type002ShandongCv17 && x < -40.0f) ? 34.5f : 33.5f;
        if (x > 62.0f) {
            const float t = std::clamp((x - 62.0f) / std::max(halfLen - 62.0f, 1.0f), 0.0f, 1.0f);
            yStbd = 33.5f + t * (16.5f - 33.5f);
        } else if (x < -112.0f) {
            const float t = std::clamp((-112.0f - x) / std::max(halfLen - 112.0f, 1.0f), 0.0f, 1.0f);
            yStbd = yStbd + t * (25.0f - yStbd);
        }
        yPort = -41.5f;
        if (x > 48.0f) {
            const float t = std::clamp((x - 48.0f) / std::max(halfLen - 48.0f, 1.0f), 0.0f, 1.0f);
            yPort = -41.5f + t * (-16.5f - (-41.5f));
        } else if (x < -72.0f) {
            const float t = std::clamp((-72.0f - x) / std::max(halfLen - 72.0f, 1.0f), 0.0f, 1.0f);
            yPort = -41.5f + t * (-24.5f - (-41.5f));
        }
        return;
    }

    if (id.visualClass == CarrierVisualClass::Type003FujianCv18) {
        // PLAN Type 003 Fujian (316 m x 76.5 m): aligned 1:1 with CarrierGeometry::isPointOnDeck
        yStbd = 34.5f;
        if (x > 78.0f) {
            const float t = std::clamp((x - 78.0f) / std::max(halfLen - 78.0f, 1.0f), 0.0f, 1.0f);
            yStbd = 34.5f + t * (20.0f - 34.5f);
        } else if (x < -115.0f) {
            const float t = std::clamp((-115.0f - x) / std::max(halfLen - 115.0f, 1.0f), 0.0f, 1.0f);
            yStbd = 34.5f + t * (27.0f - 34.5f);
        }
        yPort = -42.0f;
        if (x > 68.0f) {
            const float t = std::clamp((x - 68.0f) / std::max(halfLen - 68.0f, 1.0f), 0.0f, 1.0f);
            yPort = -42.0f + t * (-20.0f - (-42.0f));
        } else if (x < -72.0f) {
            const float t = std::clamp((-72.0f - x) / std::max(halfLen - 72.0f, 1.0f), 0.0f, 1.0f);
            yPort = -42.0f + t * (-26.0f - (-42.0f));
        }
        return;
    }

    if (id.visualClass == CarrierVisualClass::FordCvn78) {
        // USN Gerald R. Ford-class (337.0 m x 78.0 m): aligned 1:1 with CarrierGeometry::isPointOnDeck
        yStbd = 35.0f;
        if (x > 92.0f) {
            const float t = std::clamp((x - 92.0f) / std::max(halfLen - 92.0f, 1.0f), 0.0f, 1.0f);
            yStbd = 35.0f + t * (20.5f - 35.0f);
        } else if (x < -126.0f) {
            const float t = std::clamp((-126.0f - x) / std::max(halfLen - 126.0f, 1.0f), 0.0f, 1.0f);
            yStbd = 35.0f + t * (28.5f - 35.0f);
        }
        yPort = -43.0f;
        if (x > 80.0f) {
            const float t = std::clamp((x - 80.0f) / std::max(halfLen - 80.0f, 1.0f), 0.0f, 1.0f);
            yPort = -43.0f + t * (-20.5f - (-43.0f));
        } else if (x < -76.0f) {
            const float t = std::clamp((-76.0f - x) / std::max(halfLen - 76.0f, 1.0f), 0.0f, 1.0f);
            yPort = -43.0f + t * (-27.5f - (-43.0f));
        }
        return;
    }

    // USN Nimitz-class (332.8 m x 76.8 m): aligned 1:1 with CarrierGeometry::isPointOnDeck
    yStbd = 34.3f;
    if (x > 85.0f) {
        const float t = std::clamp((x - 85.0f) / std::max(halfLen - 85.0f, 1.0f), 0.0f, 1.0f);
        yStbd = 34.3f + t * (19.5f - 34.3f);
    } else if (x < -125.0f) {
        const float t = std::clamp((-125.0f - x) / std::max(halfLen - 125.0f, 1.0f), 0.0f, 1.0f);
        yStbd = 34.3f + t * (28.0f - 34.3f);
    }
    yPort = -42.5f;
    if (x > 72.0f) {
        const float t = std::clamp((x - 72.0f) / std::max(halfLen - 72.0f, 1.0f), 0.0f, 1.0f);
        yPort = -42.5f + t * (-19.5f - (-42.5f));
    } else if (x < -75.0f) {
        const float t = std::clamp((-75.0f - x) / std::max(halfLen - 75.0f, 1.0f), 0.0f, 1.0f);
        yPort = -42.5f + t * (-26.5f - (-42.5f));
    }
}

float hullHalfBeamForClass(const CarrierVisuals::ResolvedCarrierIdentity& id, float x) noexcept {
    const float halfLen = static_cast<float>(0.5 * id.lengthM);
    const float halfW = static_cast<float>(0.5 * id.hullWaterlineWidthM);
    const float fwdKnee = halfLen * 0.57f;
    const float aftKnee = -halfLen * 0.69f;
    if (x > fwdKnee) {
        const float t = std::clamp((x - fwdKnee) / std::max(halfLen - fwdKnee, 1.0f), 0.0f, 1.0f);
        return halfW * (1.0f - 0.90f * t * t);
    }
    if (x < aftKnee) {
        const float t = std::clamp((aftKnee - x) / std::max(halfLen + aftKnee, 1.0f), 0.0f, 1.0f);
        return halfW * (1.0f - 0.30f * t);
    }
    return halfW;
}

std::vector<ClassCatapultDef> catapultDefsForClass(const CarrierVisuals::ResolvedCarrierIdentity& id) {
    if (id.isStobar) return {};
    const auto g = effects::makeCarrierGeometry(toSimCarrierClass(id.visualClass));
    const std::size_t n = g.activeCatapultCount();
    std::vector<ClassCatapultDef> out;
    out.reserve(n);
    for (std::size_t c = 0; c < n; ++c) {
        const auto tr = g.catapultTrack(c);
        ClassCatapultDef def{};
        def.startX = static_cast<float>(tr.startX);
        def.startY = static_cast<float>(tr.startY);
        def.strokeM = static_cast<float>(tr.strokeM);
        def.headingDeg = static_cast<float>(tr.headingOffsetRad * (180.0 / kPiD));
        def.raisedJbd = (c < 2u); // Bow cats have raised JBDs, waist cats flush
        out.push_back(def);
    }
    return out;
}

IslandLayout islandLayoutForClass(const CarrierVisuals::ResolvedCarrierIdentity& id) noexcept {
    IslandLayout lay{};
    const float zDeck = static_cast<float>(-id.deckHeightMslM);
    const float halfLen = static_cast<float>(0.5 * id.lengthM);

    switch (id.visualClass) {
    case CarrierVisualClass::NimitzCvn68:
        // Classic mid-aft Nimitz island (further forward than Ford, taller twin-mast silhouette)
        lay.x0 = -64.0f; lay.x1 = -20.0f; lay.y0 = 22.2f; lay.y1 = 34.0f;
        lay.deckNumX = halfLen - 20.5f; lay.deckNumY = 1.0f; lay.deckNumH = 13.2f;
        lay.islandNumX = -42.0f; lay.islandNumZOff = -10.8f; lay.islandNumH = 5.6f;
        lay.hullBowNumX = halfLen - 26.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.0f;
        lay.shadowBoxes[0] = {{-64.0f, 22.2f, zDeck - 15.0f}, {-20.0f, 34.0f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-56.0f, 20.0f, zDeck - 22.5f}, {-24.0f, 33.6f, zDeck - 14.5f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-46.0f, 24.5f, zDeck - 43.0f}, {-32.0f, 31.2f, zDeck - 22.0f}, 1.15f, true};
        lay.shadowBoxes[3] = {{-63.0f, 26.2f, zDeck - 40.0f}, {-55.5f, 30.8f, zDeck - 15.0f}, 1.10f, true};
        lay.shadowBoxes[4] = {{47.0f, 5.2f, zDeck - 3.3f}, {52.0f, 13.8f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{43.0f, -10.8f, zDeck - 3.3f}, {48.0f, -2.2f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::NimitzReaganCvn76:
        // Modernized late-Nimitz (CVN-76/77) stepped island, slightly further aft & cleaner mast
        lay.x0 = -72.0f; lay.x1 = -30.0f; lay.y0 = 22.4f; lay.y1 = 34.0f;
        lay.deckNumX = halfLen - 20.5f; lay.deckNumY = 1.0f; lay.deckNumH = 13.2f;
        lay.islandNumX = -51.0f; lay.islandNumZOff = -10.8f; lay.islandNumH = 5.6f;
        lay.hullBowNumX = halfLen - 26.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.0f;
        lay.shadowBoxes[0] = {{-72.0f, 22.4f, zDeck - 14.8f}, {-30.0f, 34.0f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-64.0f, 20.2f, zDeck - 22.0f}, {-34.0f, 33.4f, zDeck - 14.5f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-56.0f, 24.4f, zDeck - 43.5f}, {-42.0f, 31.4f, zDeck - 21.5f}, 1.15f, true};
        lay.shadowBoxes[3] = {{-68.5f, 26.8f, zDeck - 37.0f}, {-64.0f, 30.0f, zDeck - 15.0f}, 1.05f, true};
        lay.shadowBoxes[4] = {{47.0f, 5.2f, zDeck - 3.3f}, {52.0f, 13.8f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{43.0f, -10.8f, zDeck - 3.3f}, {48.0f, -2.2f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::Type001LiaoningCv16:
        // PLAN Type 001 Liaoning (CV-16): Kuznetsov-heritage long mid-starboard island + tall funnel
        lay.x0 = -44.0f; lay.x1 = +14.0f; lay.y0 = 21.5f; lay.y1 = 32.5f;
        lay.deckNumX = halfLen - 17.5f; lay.deckNumY = 0.5f; lay.deckNumH = 12.2f;
        lay.islandNumX = -10.0f; lay.islandNumZOff = -9.6f; lay.islandNumH = 5.0f;
        lay.hullBowNumX = halfLen - 25.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.2f;
        lay.shadowBoxes[0] = {{-44.0f, 21.5f, zDeck - 14.5f}, {+14.0f, 32.5f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-36.0f, 20.5f, zDeck - 23.0f}, {+10.0f, 32.0f, zDeck - 14.0f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-28.0f, 23.5f, zDeck - 36.0f}, {-10.0f, 31.2f, zDeck - 22.0f}, 1.0f, true};
        lay.shadowBoxes[3] = {{-6.0f, 24.5f, zDeck - 44.0f}, {+6.0f, 30.2f, zDeck - 22.0f}, 1.15f, true};
        lay.shadowBoxes[4] = {{34.0f, 1.3f, zDeck - 3.1f}, {39.0f, 9.7f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{34.0f, -13.9f, zDeck - 3.1f}, {39.0f, -5.5f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::Type002ShandongCv17:
        // PLAN Type 002 Shandong (CV-17): shortened indigenous island + twin stacked bridges
        lay.x0 = -40.0f; lay.x1 = +8.0f; lay.y0 = 21.8f; lay.y1 = 32.6f;
        lay.deckNumX = halfLen - 17.5f; lay.deckNumY = 0.5f; lay.deckNumH = 12.2f;
        lay.islandNumX = -14.0f; lay.islandNumZOff = -9.6f; lay.islandNumH = 5.0f;
        lay.hullBowNumX = halfLen - 25.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.2f;
        lay.shadowBoxes[0] = {{-40.0f, 21.8f, zDeck - 15.0f}, {+8.0f, 32.6f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-33.0f, 20.6f, zDeck - 25.0f}, {+5.0f, 32.0f, zDeck - 14.5f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-26.0f, 24.0f, zDeck - 36.5f}, {-10.0f, 31.2f, zDeck - 24.0f}, 1.0f, true};
        lay.shadowBoxes[3] = {{-6.0f, 25.0f, zDeck - 43.5f}, {+3.5f, 30.2f, zDeck - 24.0f}, 1.15f, true};
        lay.shadowBoxes[4] = {{35.5f, 1.3f, zDeck - 3.1f}, {40.5f, 9.7f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{35.5f, -13.9f, zDeck - 3.1f}, {40.5f, -5.5f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::Type003FujianCv18:
        // PLAN Type 003 Fujian (CV-18): compact faceted stealth island + Type 055-style integrated mast
        lay.x0 = -64.0f; lay.x1 = -28.0f; lay.y0 = 22.2f; lay.y1 = 33.4f;
        lay.deckNumX = halfLen - 19.0f; lay.deckNumY = 1.2f; lay.deckNumH = 12.8f;
        lay.islandNumX = -46.0f; lay.islandNumZOff = -9.8f; lay.islandNumH = 5.2f;
        lay.hullBowNumX = halfLen - 25.0f; lay.hullBowNumZOff = 6.4f; lay.hullBowNumH = 5.2f;
        lay.shadowBoxes[0] = {{-64.0f, 22.2f, zDeck - 14.2f}, {-28.0f, 33.4f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-58.0f, 20.6f, zDeck - 20.5f}, {-31.0f, 32.8f, zDeck - 14.0f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-53.0f, 23.6f, zDeck - 31.5f}, {-35.0f, 31.6f, zDeck - 20.0f}, 0.95f, true};
        lay.shadowBoxes[3] = {{-47.0f, 25.4f, zDeck - 45.0f}, {-38.0f, 30.2f, zDeck - 31.0f}, 1.15f, true};
        lay.shadowBoxes[4] = {{37.0f, 4.8f, zDeck - 3.3f}, {42.0f, 13.2f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{33.0f, -11.2f, zDeck - 3.3f}, {38.0f, -2.8f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::FordCvn78:
    default:
        // USN Gerald R. Ford-class (CVN-78/79): far-aft compact stealth island + DBR/SPY-6
        lay.x0 = -103.0f; lay.x1 = -60.0f; lay.y0 = 22.6f; lay.y1 = 34.4f;
        lay.deckNumX = halfLen - 20.5f; lay.deckNumY = 1.2f; lay.deckNumH = 13.5f;
        lay.islandNumX = -81.0f; lay.islandNumZOff = -10.6f; lay.islandNumH = 5.8f;
        lay.hullBowNumX = halfLen - 26.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.2f;
        lay.shadowBoxes[0] = {{-103.0f, 22.6f, zDeck - 14.2f}, {-60.0f, 34.4f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-96.0f, 20.0f, zDeck - 19.6f}, {-63.0f, 33.8f, zDeck - 14.0f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-90.0f, 23.4f, zDeck - 29.0f}, {-67.0f, 32.8f, zDeck - 19.5f}, 0.95f, true};
        lay.shadowBoxes[3] = {{-81.5f, 25.8f, zDeck - 46.8f}, {-73.5f, 31.0f, zDeck - 28.5f}, 1.15f, true};
        lay.shadowBoxes[4] = {{51.0f, 5.8f, zDeck - 3.3f}, {56.0f, 14.2f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{47.0f, -10.8f, zDeck - 3.3f}, {52.0f, -2.2f, zDeck}, 0.45f, true};
        break;
    }
    return lay;
}

// ============================================================================
// Procedural Mesh Builder (All 10 Stencil Digits, Curved Ramps, Weapons, Tilly)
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
        const vsg::vec3 t00(x0, y0, zTop), t10(x1, y0, zTop), t11(x1, y1, zTop), t01(x0, y1, zTop);
        const vsg::vec3 b00(x0, y0, zBot), b10(x1, y0, zBot), b11(x1, y1, zBot), b01(x0, y1, zBot);
        emitQuad(t00, t01, t11, t10, color, withAo(mat, 1.00f));
        emitQuad(b00, b10, b11, b01, color, withAo(mat, 0.62f));
        emitQuad(t10, t11, b11, b10, color, withAo(mat, 0.94f));
        emitQuad(t01, t00, b00, b01, color, withAo(mat, 0.84f));
        emitQuad(t11, t01, b01, b11, color, withAo(mat, 0.90f));
        emitQuad(t00, t10, b10, b00, color, withAo(mat, 0.88f));
    }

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
            emitQuad(t0, t1, b1, b0, color, withAo(mat, 0.92f));
            if (rTop > 0.01f) emitTri(topC, t0, t1, color, mat);
        }
    }

    // Horizontal cylinder along arbitrary axis (for life-raft canisters, crane wheels, barrels)
    void emitRod(const vsg::vec3& p0, const vsg::vec3& p1, float radius,
                 const vsg::vec4& color, const vsg::vec4& mat) {
        const vsg::vec3 d = p1 - p0;
        const float len = vsg::length(d);
        if (len < 1e-4f) return;
        const vsg::vec3 ax = d / len;
        const vsg::vec3 ref = std::abs(ax.z) < 0.9f ? vsg::vec3(0.0f, 0.0f, -1.0f) : vsg::vec3(1.0f, 0.0f, 0.0f);
        const vsg::vec3 u = vsg::normalize(vsg::cross(ref, ax));
        const vsg::vec3 v = vsg::normalize(vsg::cross(ax, u));
        constexpr int kSides = 6;
        for (int s = 0; s < kSides; ++s) {
            const float a0 = 2.0f * kPi * static_cast<float>(s) / static_cast<float>(kSides);
            const float a1 = 2.0f * kPi * static_cast<float>(s + 1) / static_cast<float>(kSides);
            const vsg::vec3 o0 = (u * std::cos(a0) + v * std::sin(a0)) * radius;
            const vsg::vec3 o1 = (u * std::cos(a1) + v * std::sin(a1)) * radius;
            emitQuad(p0 + o0, p0 + o1, p1 + o1, p1 + o0, color, mat);
        }
    }

    void emitDeckStrip(const CarrierVisuals::ResolvedCarrierIdentity& id,
                       const effects::CarrierGeometry& g, double along0, double along1,
                       double crossCenter, double halfWidth, float zLiftM,
                       const vsg::vec4& color, const vsg::vec4& mat) {
        double x00 = 0, y00 = 0, x01 = 0, y01 = 0, x11 = 0, y11 = 0, x10 = 0, y10 = 0;
        g.angledToShipXY(along0, crossCenter - halfWidth, x00, y00);
        g.angledToShipXY(along0, crossCenter + halfWidth, x01, y01);
        g.angledToShipXY(along1, crossCenter + halfWidth, x11, y11);
        g.angledToShipXY(along1, crossCenter - halfWidth, x10, y10);
        const float z00 = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, x00, y00)) - zLiftM;
        const float z01 = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, x01, y01)) - zLiftM;
        const float z11 = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, x11, y11)) - zLiftM;
        const float z10 = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, x10, y10)) - zLiftM;
        emitQuadExplicitNormal(
            vsg::vec3(static_cast<float>(x00), static_cast<float>(y00), z00),
            vsg::vec3(static_cast<float>(x01), static_cast<float>(y01), z01),
            vsg::vec3(static_cast<float>(x11), static_cast<float>(y11), z11),
            vsg::vec3(static_cast<float>(x10), static_cast<float>(y10), z10),
            vsg::vec3(0.0f, 0.0f, -1.0f), color, mat);
    }

    // Ski-jump-conforming line/dash segment on the deck surface
    void emitConformingDeckSeg(const CarrierVisuals::ResolvedCarrierIdentity& id,
                               float x0, float y0, float x1, float y1, float halfWidth, float zLiftM,
                               const vsg::vec4& color, const vsg::vec4& mat) {
        const float dx = x1 - x0, dy = y1 - y0;
        const float len = std::hypot(dx, dy);
        if (len < 0.05f) return;
        const float rx = -dy / len * halfWidth;
        const float ry =  dx / len * halfWidth;
        const int sub = (id.isStobar && std::max(x0, x1) > static_cast<float>(id.skiJumpStartXM) - 2.0f)
                            ? std::max(1, static_cast<int>(std::ceil(len / 3.5f)))
                            : 1;
        for (int k = 0; k < sub; ++k) {
            const float f0 = static_cast<float>(k) / static_cast<float>(sub);
            const float f1 = static_cast<float>(k + 1) / static_cast<float>(sub);
            const float sx0 = x0 + dx * f0, sy0 = y0 + dy * f0;
            const float sx1 = x0 + dx * f1, sy1 = y0 + dy * f1;
            const float slp = static_cast<float>(skiJumpSlopeRadAtX(id, 0.5 * (sx0 + sx1)));
            const vsg::vec3 nrm(-std::sin(slp), 0.0f, -std::cos(slp));
            const float zA = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, sx0, sy0)) - zLiftM / std::max(std::cos(slp), 0.5f);
            const float zB = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, sx1, sy1)) - zLiftM / std::max(std::cos(slp), 0.5f);
            emitQuadExplicitNormal(
                vsg::vec3(sx0 - rx, sy0 - ry, zA),
                vsg::vec3(sx0 + rx, sy0 + ry, zA),
                vsg::vec3(sx1 + rx, sy1 + ry, zB),
                vsg::vec3(sx1 - rx, sy1 - ry, zB),
                nrm, color, mat);
        }
    }

    // Crisp vector-quad naval stencil digits ('0'..'9') in any 3-D plane (origin = bottom-left)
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
        const float m0 = 0.5f - th * 0.5f;
        const float m1 = 0.5f + th * 0.5f;
        switch (digit) {
        case '0':
            bar(0.06f, 1.0f - th, 0.94f, 1.0f);
            bar(0.06f, 0.0f, 0.94f, th);
            bar(0.0f, th * 0.6f, tw, 1.0f - th * 0.6f);
            bar(1.0f - tw, th * 0.6f, 1.0f, 1.0f - th * 0.6f);
            break;
        case '1':
            bar(0.50f - tw * 0.55f, 0.0f, 0.50f + tw * 0.55f, 1.0f);
            bar(0.16f, 1.0f - th * 1.45f, 0.50f, 1.0f - th * 0.45f);
            bar(0.18f, 0.0f, 0.84f, th);
            break;
        case '2':
            bar(0.04f, 1.0f - th, 0.96f, 1.0f);
            bar(1.0f - tw, m0, 1.0f, 1.0f - th * 0.5f);
            bar(0.04f, m0, 0.96f, m1);
            bar(0.0f, th * 0.5f, tw, m1);
            bar(0.0f, 0.0f, 1.0f, th);
            break;
        case '3':
            bar(0.04f, 1.0f - th, 0.96f, 1.0f);
            bar(0.14f, m0, 0.96f, m1);
            bar(0.04f, 0.0f, 0.96f, th);
            bar(1.0f - tw, th * 0.5f, 1.0f, 1.0f - th * 0.5f);
            break;
        case '4':
            bar(0.0f, m0, tw, 1.0f);
            bar(0.0f, m0, 1.0f, m1);
            bar(1.0f - tw, 0.0f, 1.0f, 1.0f);
            break;
        case '5':
            bar(0.04f, 1.0f - th, 0.98f, 1.0f);
            bar(0.0f, m0, tw, 1.0f - th * 0.5f);
            bar(0.04f, m0, 0.96f, m1);
            bar(1.0f - tw, th * 0.5f, 1.0f, m1);
            bar(0.02f, 0.0f, 0.96f, th);
            break;
        case '6':
            bar(0.06f, 1.0f - th, 0.94f, 1.0f);
            bar(0.0f, th * 0.5f, tw, 1.0f - th * 0.5f);
            bar(0.04f, m0, 0.96f, m1);
            bar(1.0f - tw, th * 0.5f, 1.0f, m1);
            bar(0.06f, 0.0f, 0.94f, th);
            break;
        case '7': {
            bar(0.0f, 1.0f - th, 1.0f, 1.0f);
            bar(0.0f, 1.0f - th * 1.9f, tw * 0.9f, 1.0f - th);
            const vsg::vec3 p0 = origin + rightAxis * (1.0f * w) + upAxis * ((1.0f - th) * h);
            const vsg::vec3 p1 = origin + rightAxis * ((1.0f - tw * 1.15f) * w) + upAxis * ((1.0f - th) * h);
            const vsg::vec3 p2 = origin + rightAxis * (0.22f * w);
            const vsg::vec3 p3 = origin + rightAxis * ((0.22f + tw * 1.15f) * w);
            emitQuadExplicitNormal(p2, p3, p0, p1, normal, color, mat);
            break;
        }
        case '8':
            bar(0.06f, 1.0f - th, 0.94f, 1.0f);
            bar(0.08f, m0, 0.92f, m1);
            bar(0.06f, 0.0f, 0.94f, th);
            bar(0.0f, th * 0.6f, tw, 1.0f - th * 0.6f);
            bar(1.0f - tw, th * 0.6f, 1.0f, 1.0f - th * 0.6f);
            break;
        case '9':
            bar(0.06f, 1.0f - th, 0.94f, 1.0f);
            bar(0.0f, m0, tw, 1.0f - th * 0.5f);
            bar(0.04f, m0, 0.96f, m1);
            bar(1.0f - tw, th * 0.5f, 1.0f, 1.0f - th * 0.5f);
            bar(0.06f, 0.0f, 0.94f, th);
            break;
        default:
            break;
        }
    }

    void emitHullNumber(const std::string& hullDigits, const vsg::vec3& center,
                        const vsg::vec3& rightAxis, const vsg::vec3& upAxis, const vsg::vec3& normal,
                        float height, const vsg::vec4& color, const vsg::vec4& mat) {
        if (hullDigits.empty()) return;
        const std::size_t n = std::min<std::size_t>(hullDigits.size(), 3u);
        const float dw = height * 0.56f;
        const float gap = height * 0.16f;
        const float totalW = dw * static_cast<float>(n) + gap * static_cast<float>(n - 1u);
        const float stroke = height * 0.165f;
        const vsg::vec3 o0 = center - rightAxis * (totalW * 0.5f) - upAxis * (height * 0.5f);
        for (std::size_t i = 0; i < n; ++i) {
            const vsg::vec3 oi = o0 + rightAxis * (static_cast<float>(i) * (dw + gap));
            emitStencilDigit(hullDigits[i], oi, rightAxis, upAxis, normal, dw, height, stroke, color, mat);
        }
    }
};

void emitAllHullNumberPlacements(CarrierMeshBuilder& b,
                                 const CarrierVisuals::ResolvedCarrierIdentity& id,
                                 const IslandLayout& lay,
                                 const vsg::vec4& whiteMark,
                                 const vsg::vec4& markMat) {
    const float zDeck = static_cast<float>(-id.deckHeightMslM);
    const float kLift = 0.068f;
    // 1. Huge Bow Flight-Deck Hull Number (conforms smoothly to curved ski-jump slope on CV-16/17!)
    {
        const float slp = static_cast<float>(skiJumpSlopeRadAtX(id, lay.deckNumX));
        const float cs = std::cos(slp), sn = std::sin(slp);
        const vsg::vec3 upAxis(cs, 0.0f, -sn);
        const vsg::vec3 rightAxis(0.0f, 1.0f, 0.0f);
        const vsg::vec3 normal(-sn, 0.0f, -cs);
        const float zBow = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, lay.deckNumX, lay.deckNumY));
        const vsg::vec3 ctr = vsg::vec3(lay.deckNumX, lay.deckNumY, zBow) + normal * (kLift + 0.025f);
        b.emitHullNumber(id.hullNumber, ctr, rightAxis, upAxis, normal, lay.deckNumH, whiteMark, markMat);
    }

    // 2. Bold White Island Hull Numbers on BOTH port (flight-deck) & starboard (sea) faces!
    // Right-hand basis (rightAxis x upAxis == outward normal) keeps digits readable left-to-right from outside.
    b.emitHullNumber(id.hullNumber, vsg::vec3(lay.islandNumX, lay.y0 - 0.14f, zDeck + lay.islandNumZOff),
                     vsg::vec3(-1.0f, 0.0f, 0.0f), vsg::vec3(0.0f, 0.0f, -1.0f),
                     vsg::vec3(0.0f, -1.0f, 0.0f), lay.islandNumH, whiteMark, markMat);
    b.emitHullNumber(id.hullNumber, vsg::vec3(lay.islandNumX, lay.y1 + 0.14f, zDeck + lay.islandNumZOff),
                     vsg::vec3(1.0f, 0.0f, 0.0f), vsg::vec3(0.0f, 0.0f, -1.0f),
                     vsg::vec3(0.0f, 1.0f, 0.0f), lay.islandNumH, whiteMark, markMat);

    // 3. Large Painted Bow Hull-Side Numerals (port & starboard flared bow cheeks)
    // Conforms exactly to the actual tapered/flared lower hull cheek facet between zmid and zWater-2.6
    // (accounting for CV-16/17 curved ski-jump height rise and bow horizontal taper -> ZERO hull clipping!).
    {
        auto hullCheekY = [&](float x, float z, bool stbd) noexcept -> float {
            const float zd = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, x, 0.0));
            const float zgal = zd + 4.9f;
            const float zmid = zgal + 4.8f;
            const float zBel = -2.6f; // zWater - 2.6f
            float yp = 0.0f, ys = 0.0f;
            deckEdgesForClass(id, x, yp, ys);
            const float hb = hullHalfBeamForClass(id, x);
            const float yGal = stbd ? (ys + 0.4f) : (yp - 0.4f);
            const float yMid = stbd ? (hb + (ys - hb) * 0.42f) : (-hb + (yp + hb) * 0.42f);
            const float yBel = stbd ? hb : -hb;
            if (z <= zmid) {
                const float u = std::clamp((z - zgal) / std::max(zmid - zgal, 0.5f), 0.0f, 1.0f);
                return yGal + (yMid - yGal) * u;
            }
            const float u = std::clamp((z - zmid) / std::max(zBel - zmid, 0.5f), 0.0f, 1.0f);
            return yMid + (yBel - yMid) * u;
        };

        // Shift bow numeral slightly aft of the sharpest stem taper so both digits sit cleanly on the broad flared bow cheek
        const float halfLen = static_cast<float>(0.5 * id.lengthM);
        const float xB = std::min(lay.hullBowNumX, halfLen - 34.0f);
        const float zd = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, xB, 0.0));
        const float zmid = zd + 9.7f;
        const float zBel = -2.6f;
        // Center on the smooth lower flared cheek band (zmid .. zBel) where real USN/PLAN bow numbers are painted
        const float zB = 0.52f * zmid + 0.48f * zBel;
        const float hNum = std::min(lay.hullBowNumH, std::max(2.6f, (zBel - zmid) * 0.68f));
        const float dxSample = 3.5f;
        const float dzSample = 1.6f;

        for (const bool stbd : {true, false}) {
            const float yC = hullCheekY(xB, zB, stbd);
            const float yXp = hullCheekY(xB + dxSample, zB, stbd);
            const float yXm = hullCheekY(xB - dxSample, zB, stbd);
            const float yZp = hullCheekY(xB, zB + dzSample, stbd); // deeper (towards water)
            const float yZm = hullCheekY(xB, zB - dzSample, stbd); // higher (towards deck)

            // Tangent along readable right axis (+x on starboard, -x on port) and along upward hull flare
            const vsg::vec3 rawRight = stbd
                ? vsg::vec3(2.0f * dxSample, yXp - yXm, 0.0f)
                : vsg::vec3(-2.0f * dxSample, yXm - yXp, 0.0f);
            const vsg::vec3 rightAxis = vsg::normalize(rawRight);
            const vsg::vec3 rawUp = vsg::vec3(0.0f, yZm - yZp, -2.0f * dzSample);
            vsg::vec3 normal = vsg::normalize(vsg::cross(rightAxis, rawUp));
            // Guarantee normal strictly points outward into open air (+y on stbd, -y on port)
            if ((stbd && normal.y < 0.0f) || (!stbd && normal.y > 0.0f)) normal = -normal;
            const vsg::vec3 upAxis = vsg::normalize(vsg::cross(normal, rightAxis));

            // Stand cleanly +0.28 m outside the local cheek facet so zero corner clips under curvature
            const vsg::vec3 ctr = vsg::vec3(xB, yC, zB) + normal * 0.28f;
            b.emitHullNumber(id.hullNumber, ctr, rightAxis, upAxis, normal, hNum, whiteMark, markMat);
        }
    }
}

struct JbdSpotInfo {
    vsg::vec3 base{0.0f, 0.0f, 0.0f};
    vsg::vec3 fwd{1.0f, 0.0f, 0.0f};
    vsg::vec3 rgt{0.0f, 1.0f, 0.0f};
    float spotStartX = 0.0f;
    float spotStartY = 0.0f;
    bool overlapsAngledDeck = false;
};

std::vector<JbdSpotInfo> jbdSpotsForClass(const CarrierVisuals::ResolvedCarrierIdentity& id,
                                          const effects::CarrierGeometry& geom) {
    std::vector<JbdSpotInfo> out;
    const float kLift = 0.068f;
    auto checkAngledOverlap = [&](float x, float y) noexcept -> bool {
        double along = 0.0, cross = 0.0;
        geom.shipToAngled(static_cast<double>(x), static_cast<double>(y), along, cross);
        return (along > -10.0 && along < geom.angledDeckLengthM + 15.0 &&
                std::abs(cross) < geom.angledDeckWidthM * 0.5 + 14.0);
    };
    if (id.isStobar) {
        for (std::size_t spIdx = 0; spIdx < 3u; ++spIdx) {
            const auto gsp = geom.stobarSpot(spIdx);
            const float ch = static_cast<float>(std::cos(gsp.headingOffsetRad));
            const float sh = static_cast<float>(std::sin(gsp.headingOffsetRad));
            const vsg::vec3 fwd(ch, sh, 0.0f);
            const vsg::vec3 rgt(-sh, ch, 0.0f);
            const float sx = static_cast<float>(gsp.startX);
            const float sy = static_cast<float>(gsp.startY);
            const float jx = sx - ch * 13.5f;
            const float jy = sy - sh * 13.5f;
            const float zSpot = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, jx, jy));
            out.push_back({vsg::vec3(jx, jy, zSpot - kLift), fwd, rgt, sx, sy, checkAngledOverlap(jx, jy)});
        }
    } else {
        const auto cats = catapultDefsForClass(id);
        const float zDeck = static_cast<float>(-id.deckHeightMslM);
        for (const auto& cat : cats) {
            const float hRad = static_cast<float>(cat.headingDeg * kDegToRadD);
            const float ch = std::cos(hRad), sh = std::sin(hRad);
            const vsg::vec3 fwd(ch, sh, 0.0f);
            const vsg::vec3 rgt(-sh, ch, 0.0f);
            const float jx = cat.startX - ch * 12.5f;
            const float jy = cat.startY - sh * 12.5f;
            out.push_back({vsg::vec3(jx, jy, zDeck - kLift), fwd, rgt, cat.startX, cat.startY, checkAngledOverlap(jx, jy)});
        }
    }
    return out;
}

// Emit 100% closed 6-face solid water-cooled Jet Blast Deflectors (3 segmented heavy panels with solid
// port/starboard side end-caps, bottom hinge sill, top hazard cap, and true 3-D hexagonal hydraulic rams)
// animated cleanly from flush (0 deg, recessed in flight deck) to raised (45 deg) ONLY when an aircraft
// is actively launching on that spot and the angled recovery deck is clear!
void fillDynamicJbdMesh(const CarrierVisuals::ResolvedCarrierIdentity& id,
                        const effects::CarrierGeometry& geom,
                        const std::array<float, 4>& raise01,
                        vsg::vec3Array& outV, vsg::vec3Array& outN,
                        vsg::vec4Array& outM, vsg::vec4Array& outC) {
    std::vector<vsg::vec3> tmpV, tmpN;
    std::vector<vsg::vec4> tmpM, tmpC;
    tmpV.reserve(CarrierVisuals::kJbdMaxVerts);
    tmpN.reserve(CarrierVisuals::kJbdMaxVerts);
    tmpM.reserve(CarrierVisuals::kJbdMaxVerts);
    tmpC.reserve(CarrierVisuals::kJbdMaxVerts);
    CarrierMeshBuilder b{tmpV, tmpN, tmpM, tmpC};

    const vsg::vec4 kJbdPanel(0.27f, 0.29f, 0.32f, 1.0f);
    const vsg::vec4 kJbdBack(0.15f, 0.16f, 0.18f, 1.0f);
    const vsg::vec4 kJbdSide(0.18f, 0.20f, 0.22f, 1.0f);
    const vsg::vec4 kPitDark(0.06f, 0.07f, 0.08f, 1.0f);
    const vsg::vec4 kYellowMark(0.84f, 0.68f, 0.14f, 1.0f);
    const vsg::vec4 kSteelBright(0.42f, 0.45f, 0.49f, 1.0f);
    const vsg::vec4 kHydraulicDark(0.10f, 0.11f, 0.13f, 1.0f);
    const vsg::vec4 mSteel(kMatSteel, 0.58f, 0.42f, 0.96f);
    const vsg::vec4 mDarkSteel(kMatSteel, 0.35f, 0.56f, 0.85f);
    const vsg::vec4 mChrome(kMatSteel, 0.88f, 0.22f, 1.00f);
    const vsg::vec4 mMark(kMatMarking, 0.02f, 0.62f, 1.00f);

    auto emitSolidOrientedBox = [&](const vsg::vec3& origin,
                                    const vsg::vec3& axU, float lenU,
                                    const vsg::vec3& axV, float lenV,
                                    const vsg::vec3& axW, float lenW,
                                    const vsg::vec4& colFront, const vsg::vec4& colBack,
                                    const vsg::vec4& colTop, const vsg::vec4& colSide,
                                    const vsg::vec4& matFront, const vsg::vec4& matTop) {
        const vsg::vec3 u = axU * lenU;
        const vsg::vec3 v = axV * lenV;
        const vsg::vec3 w = axW * lenW;
        const vsg::vec3 p000 = origin;
        const vsg::vec3 p100 = origin + u;
        const vsg::vec3 p110 = origin + u + v;
        const vsg::vec3 p010 = origin + v;
        const vsg::vec3 p001 = origin + w;
        const vsg::vec3 p101 = origin + u + w;
        const vsg::vec3 p111 = origin + u + v + w;
        const vsg::vec3 p011 = origin + v + w;
        // +W face (front blast face), -W face (rear armor face)
        b.emitQuadExplicitNormal(p001, p101, p111, p011,  axW, colFront, matFront);
        b.emitQuadExplicitNormal(p010, p110, p100, p000, -axW, colBack, mDarkSteel);
        // +U face (top lip / hazard edge), -U face (bottom hinge edge)
        b.emitQuadExplicitNormal(p100, p110, p111, p101,  axU, colTop, matTop);
        b.emitQuadExplicitNormal(p001, p011, p010, p000, -axU, colBack, mDarkSteel);
        // +V face (starboard solid end-cap), -V face (port solid end-cap)
        b.emitQuadExplicitNormal(p010, p011, p111, p110,  axV, colSide, mDarkSteel);
        b.emitQuadExplicitNormal(p100, p101, p001, p000, -axV, colSide, mDarkSteel);
    };

    auto emitHexCylinder = [&](const vsg::vec3& a, const vsg::vec3& c, float r, const vsg::vec4& col, const vsg::vec4& mat) {
        const vsg::vec3 d = c - a;
        const float len = vsg::length(d);
        if (len < 1e-4f) return;
        const vsg::vec3 ax = d / len;
        vsg::vec3 ref = (std::abs(ax.z) < 0.9f) ? vsg::vec3(0.0f, 0.0f, -1.0f) : vsg::vec3(1.0f, 0.0f, 0.0f);
        const vsg::vec3 b0 = vsg::normalize(vsg::cross(ax, ref));
        const vsg::vec3 b1 = vsg::normalize(vsg::cross(ax, b0));
        constexpr int kSeg = 6;
        for (int s = 0; s < kSeg; ++s) {
            const float th0 = static_cast<float>(s) * (2.0f * static_cast<float>(kPiD) / kSeg);
            const float th1 = static_cast<float>(s + 1) * (2.0f * static_cast<float>(kPiD) / kSeg);
            const vsg::vec3 n0 = b0 * std::cos(th0) + b1 * std::sin(th0);
            const vsg::vec3 n1 = b0 * std::cos(th1) + b1 * std::sin(th1);
            const vsg::vec3 nm = vsg::normalize(n0 + n1);
            b.emitQuadExplicitNormal(a + n0 * r, a + n1 * r, c + n1 * r, c + n0 * r, nm, col, mat);
        }
    };

    const auto spots = jbdSpotsForClass(id, geom);
    const vsg::vec3 up(0.0f, 0.0f, -1.0f);
    const float jHalfW = 4.2f;
    const float jLen = 4.8f;
    const float jThick = 0.34f;

    for (std::size_t idx = 0; idx < spots.size() && idx < 4u; ++idx) {
        const auto& sp = spots[idx];
        const float r01 = std::clamp(raise01[idx], 0.0f, 1.0f);
        const vsg::vec3 jBase = sp.base;
        const vsg::vec3& fwd = sp.fwd;
        const vsg::vec3& rgt = sp.rgt;

        if (r01 < 0.015f) {
            // Flush-recessed JBD deck panels (3 flush water-cooled armor grates sitting level with nonskid!)
            const float segW = (2.0f * jHalfW) / 3.0f;
            for (int seg = 0; seg < 3; ++seg) {
                const float y0 = -jHalfW + static_cast<float>(seg) * segW + 0.06f;
                const float y1 = y0 + segW - 0.12f;
                const vsg::vec3 p0 = jBase - fwd * jLen + rgt * y0 + up * 0.008f;
                const vsg::vec3 p1 = jBase - fwd * jLen + rgt * y1 + up * 0.008f;
                const vsg::vec3 p2 = jBase + rgt * y1 + up * 0.008f;
                const vsg::vec3 p3 = jBase + rgt * y0 + up * 0.008f;
                b.emitQuadExplicitNormal(p0, p1, p2, p3, up, kJbdPanel, mSteel);
            }
            continue;
        }

        // Raised JBD: dark recessed pit floor + solid hinge sill + 3 closed 6-face armor panels + 4 true 3-D hydraulic rams
        b.emitQuadExplicitNormal(jBase - fwd * (jLen + 0.15f) - rgt * (jHalfW + 0.15f) + up * 0.004f,
                                 jBase - fwd * (jLen + 0.15f) + rgt * (jHalfW + 0.15f) + up * 0.004f,
                                 jBase + fwd * 0.15f + rgt * (jHalfW + 0.15f) + up * 0.004f,
                                 jBase + fwd * 0.15f - rgt * (jHalfW + 0.15f) + up * 0.004f,
                                 up, kPitDark, mDarkSteel);

        const float raiseAngle = r01 * 0.76f; // 0 .. 43.5 deg
        const vsg::vec3 axAlong = vsg::normalize(-fwd * std::cos(raiseAngle) + up * std::sin(raiseAngle));
        const vsg::vec3 axFaceN = vsg::normalize(fwd * std::sin(raiseAngle) + up * std::cos(raiseAngle));

        // Solid hinge sill spanning the forward edge so zero open gap ever exists at the base!
        emitSolidOrientedBox(jBase - fwd * 0.22f - rgt * jHalfW,
                             fwd, 0.42f, rgt, 2.0f * jHalfW, up, 0.24f,
                             kJbdBack, kJbdBack, kJbdSide, kJbdSide, mDarkSteel, mDarkSteel);

        // 3 distinct segmented closed 6-face heavy water-cooled blast panels (each 2.7 m wide x 4.8 m tall x 0.34 m thick)
        const float segW = (2.0f * jHalfW) / 3.0f;
        for (int seg = 0; seg < 3; ++seg) {
            const float y0 = -jHalfW + static_cast<float>(seg) * segW + 0.05f;
            const float wSeg = segW - 0.10f;
            const vsg::vec3 panelOrig = jBase + rgt * y0 - axFaceN * jThick + up * 0.08f;
            emitSolidOrientedBox(panelOrig, axAlong, jLen, rgt, wSeg, axFaceN, jThick,
                                 kJbdPanel, kJbdBack, kYellowMark, kJbdSide, mSteel, mMark);
        }

        // 4 true 3-D hexagonal telescoping hydraulic cylinder rams (outer dark barrel + chrome piston rod)
        for (float sy : {-2.85f, -0.95f, 0.95f, 2.85f}) {
            const vsg::vec3 ramBot = jBase - fwd * 4.15f + rgt * sy + up * 0.04f;
            const vsg::vec3 ramTop = jBase + axAlong * (jLen * 0.70f) - axFaceN * (jThick + 0.02f) + rgt * sy + up * 0.08f;
            const vsg::vec3 ramMid = ramBot + (ramTop - ramBot) * 0.56f;
            emitHexCylinder(ramBot, ramMid, 0.145f, kHydraulicDark, mDarkSteel);
            emitHexCylinder(ramMid, ramTop, 0.095f, kSteelBright, mChrome);
        }
    }

    const std::size_t n = std::min<std::size_t>(tmpV.size(), outV.size());
    for (std::size_t i = 0; i < n; ++i) {
        outV[i] = tmpV[i];
        outN[i] = tmpN[i];
        outM[i] = tmpM[i];
        outC[i] = tmpC[i];
    }
    const vsg::vec3 zero(0.0f, 0.0f, 0.0f);
    const vsg::vec3 upN(0.0f, 0.0f, -1.0f);
    const vsg::vec4 zeroM(kMatSteel, 0.0f, 1.0f, 1.0f);
    const vsg::vec4 zeroC(0.0f, 0.0f, 0.0f, 0.0f);
    for (std::size_t i = n; i < outV.size(); ++i) {
        outV[i] = zero;
        outN[i] = upN;
        outM[i] = zeroM;
        outC[i] = zeroC;
    }
    outV.dirty();
    outN.dirty();
    outM.dirty();
    outC.dirty();
}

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

void fillDynamicHullNumbers(const CarrierVisuals::ResolvedCarrierIdentity& id,
                            vsg::vec3Array& verts, vsg::vec3Array& norms,
                            vsg::vec4Array& mats, vsg::vec4Array& cols) {
    std::vector<vsg::vec3> v, n;
    std::vector<vsg::vec4> m, c;
    v.reserve(CarrierVisuals::kHullNumberMaxVerts);
    n.reserve(CarrierVisuals::kHullNumberMaxVerts);
    m.reserve(CarrierVisuals::kHullNumberMaxVerts);
    c.reserve(CarrierVisuals::kHullNumberMaxVerts);

    CarrierMeshBuilder b{v, n, m, c};
    const IslandLayout lay = islandLayoutForClass(id);
    const vsg::vec4 kWhiteMark(0.92f, 0.92f, 0.90f, 1.0f);
    const vsg::vec4 mMark(kMatMarking, 0.02f, 0.62f, 1.00f);
    emitAllHullNumberPlacements(b, id, lay, kWhiteMark, mMark);

    const std::size_t maxV = verts.size();
    const std::size_t copyN = std::min(v.size(), maxV);
    for (std::size_t i = 0; i < copyN; ++i) {
        verts.set(i, v[i]);
        norms.set(i, n[i]);
        mats.set(i, m[i]);
        cols.set(i, c[i]);
    }
    for (std::size_t i = copyN; i < maxV; ++i) {
        verts.set(i, vsg::vec3(0.0f, 0.0f, 0.0f));
        norms.set(i, vsg::vec3(0.0f, 0.0f, -1.0f));
        mats.set(i, mMark);
        cols.set(i, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    }
    verts.dirty();
    norms.dirty();
    mats.dirty();
    cols.dirty();
}

} // namespace

// ============================================================================
// Carrier Class & Hull-Number Resolution
// ============================================================================
CarrierVisuals::ResolvedCarrierIdentity CarrierVisuals::resolveCarrierIdentity(const std::string& name) noexcept {
    std::string lo;
    lo.reserve(name.size());
    for (char ch : name) lo.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));

    // Extract any 2-digit hull number token (avoiding "001"/"002"/"003" type-class designators)
    int parsedHull = -1;
    for (std::size_t i = 0; i < lo.size(); ++i) {
        if (!std::isdigit(static_cast<unsigned char>(lo[i]))) continue;
        std::size_t j = i;
        while (j < lo.size() && std::isdigit(static_cast<unsigned char>(lo[j]))) ++j;
        const std::size_t len = j - i;
        if (len == 2u) {
            const int val = (lo[i] - '0') * 10 + (lo[i + 1] - '0');
            if (val >= 10 && val <= 99) {
                parsedHull = val;
                break;
            }
        }
        i = j;
    }

    ResolvedCarrierIdentity id{};
    auto applyFromSimClass = [&](CarrierVisualClass vc, int hull, const char* defaultHull) {
        const effects::CarrierClass simCls = toSimCarrierClass(vc);
        const effects::CarrierGeometry g = effects::makeCarrierGeometry(simCls);
        id.visualClass = vc;
        id.hullNumber = (hull > 0) ? std::to_string(hull) : std::string(defaultHull);
        id.lengthM = g.lengthM;
        id.flightDeckWidthM = g.flightDeckWidthM;
        id.hullWaterlineWidthM = g.hullWaterlineWidthM;
        id.deckHeightMslM = g.deckHeightMslM;
        id.angledDeckDeg = g.angledDeckDeg;
        id.angledDeckLengthM = g.angledDeckLengthM;
        id.angledDeckWidthM = g.angledDeckWidthM;
        id.skiJumpExitDeg = g.skiJumpExitAngleDeg;
        id.skiJumpStartXM = g.skiJumpStartXM;
        id.skiJumpLengthM = g.skiJumpLengthM;
        id.skiJumpRiseM = g.hasSkiJump()
            ? (g.deckSurfaceHeightLocalM(0.5 * g.lengthM, 0.0) - g.deckHeightMslM)
            : 0.0;
        id.catapultCount = g.catapultCount;
        id.stobarSpotCount = g.stobarSpotCount;
        id.wireCount = g.wireCount;
        id.elevatorCount = g.elevatorCount;
        id.isPlan = (vc == CarrierVisualClass::Type001LiaoningCv16 ||
                     vc == CarrierVisualClass::Type002ShandongCv17 ||
                     vc == CarrierVisualClass::Type003FujianCv18);
        id.isStobar = g.hasSkiJump();
        id.isEmals = (g.launchSystem == effects::LaunchSystemKind::EmalsCatapult);
    };
    auto setPlanLiaoning = [&](int hull) { applyFromSimClass(CarrierVisualClass::Type001LiaoningCv16, hull, "16"); };
    auto setPlanShandong = [&](int hull) { applyFromSimClass(CarrierVisualClass::Type002ShandongCv17, hull, "17"); };
    auto setPlanFujian   = [&](int hull) { applyFromSimClass(CarrierVisualClass::Type003FujianCv18,   hull, "18"); };
    auto setUsnNimitz68  = [&](int hull) { applyFromSimClass(CarrierVisualClass::NimitzCvn68,          hull, "68"); };
    auto setUsnNimitz76  = [&](int hull) { applyFromSimClass(CarrierVisualClass::NimitzReaganCvn76,    hull, "76"); };
    auto setUsnFord      = [&](int hull) { applyFromSimClass(CarrierVisualClass::FordCvn78,            hull, "78"); };

    // PLAN carriers first
    if (lo.find("liaoning") != std::string::npos || lo.find("001") != std::string::npos || parsedHull == 16) {
        setPlanLiaoning(parsedHull > 0 ? parsedHull : 16);
        return id;
    }
    if (lo.find("shandong") != std::string::npos || lo.find("002") != std::string::npos || parsedHull == 17) {
        setPlanShandong(parsedHull > 0 ? parsedHull : 17);
        return id;
    }
    if (lo.find("fujian") != std::string::npos || lo.find("003") != std::string::npos || parsedHull == 18) {
        setPlanFujian(parsedHull > 0 ? parsedHull : 18);
        return id;
    }

    // USN Nimitz late flight (CVN-76 Ronald Reagan / CVN-77 George H.W. Bush)
    if (lo.find("reagan") != std::string::npos || parsedHull == 76) {
        setUsnNimitz76(76);
        return id;
    }
    if (lo.find("bush") != std::string::npos || parsedHull == 77) {
        setUsnNimitz76(77);
        return id;
    }

    // USN Nimitz classic flight (CVN-68..CVN-75)
    if ((parsedHull >= 68 && parsedHull <= 75) ||
        lo.find("nimitz") != std::string::npos || lo.find("eisenhower") != std::string::npos ||
        lo.find("vinson") != std::string::npos || lo.find("roosevelt") != std::string::npos ||
        lo.find("lincoln") != std::string::npos || lo.find("washington") != std::string::npos ||
        lo.find("stennis") != std::string::npos || lo.find("truman") != std::string::npos) {
        setUsnNimitz68(parsedHull >= 68 && parsedHull <= 75 ? parsedHull : 68);
        return id;
    }

    // USN Gerald R. Ford-class (CVN-78 / CVN-79 / CVN-80+)
    if (lo.find("kennedy") != std::string::npos || parsedHull == 79) {
        setUsnFord(79);
        return id;
    }
    if (lo.find("enterprise") != std::string::npos || parsedHull == 80) {
        setUsnFord(80);
        return id;
    }
    setUsnFord(parsedHull > 0 ? parsedHull : 78);
    return id;
}

double CarrierVisuals::deckSurfaceZLocal(const ResolvedCarrierIdentity& id, double x, double /*y*/) noexcept {
    // Ship +z is down; flat deck sits at -deckHeightMslM and ski-jump ramp curves upward (-z).
    return -id.deckHeightMslM - skiJumpRiseAtX(id, x);
}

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
    constexpr int kNx = 36;
    constexpr int kNy = 22;
    constexpr float kXMin = -650.0f;
    constexpr float kXMax = +205.0f;
    constexpr float kYMin = -210.0f;
    constexpr float kYMax = +210.0f;

    auto zSkirtAt = [](float x, float y) noexcept -> float {
        const float bowDist = std::hypot(x - 160.0f, y * 1.4f);
        const float bowLift = 0.50f * std::exp(-(bowDist * bowDist) / (28.0f * 28.0f));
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

// ============================================================================
// Factually Modeled Multi-Class Carrier Mesh Builder (All 6 US & PLAN Classes)
// ============================================================================
CarrierVisuals::MeshStats CarrierVisuals::buildDetailedCarrierMeshForClass(
    const ResolvedCarrierIdentity& id,
    const effects::CarrierGeometry& geomIn,
    std::vector<vsg::vec3>& vertices,
    std::vector<vsg::vec3>& normals,
    std::vector<vsg::vec4>& matParams,
    std::vector<vsg::vec4>& colors,
    bool includeHullNumbers) {

    vertices.clear();
    normals.clear();
    matParams.clear();
    colors.clear();
    MeshStats stats{};

    // Use exact per-class physics CarrierGeometry so deck elevation, wires, IFLOLS, catapults
    // and STOBAR launch spots match JSBSim FGLGear contact to 0.000 mm!
    const effects::CarrierClass simCls = toSimCarrierClass(id.visualClass);
    effects::CarrierGeometry geom = (geomIn.carrierClass == simCls)
        ? geomIn
        : effects::makeCarrierGeometry(simCls);

    CarrierMeshBuilder b{vertices, normals, matParams, colors};

    // Authentic USN Haze Gray (FS 26270) vs lighter PLAN Naval Light Gray (~FS 36495) linear PBR palettes
    const vsg::vec4 kHullHaze = id.isPlan ? vsg::vec4(0.47f, 0.50f, 0.53f, 1.0f)
                                          : vsg::vec4(0.34f, 0.38f, 0.42f, 1.0f);
    const vsg::vec4 kHullSponson = id.isPlan ? vsg::vec4(0.35f, 0.38f, 0.41f, 1.0f)
                                             : vsg::vec4(0.24f, 0.27f, 0.31f, 1.0f);
    const vsg::vec4 kIslandHaze = id.isPlan ? vsg::vec4(0.52f, 0.55f, 0.58f, 1.0f)
                                            : vsg::vec4(0.39f, 0.43f, 0.47f, 1.0f);
    const vsg::vec4 kMastGrey = id.isPlan ? vsg::vec4(0.42f, 0.45f, 0.48f, 1.0f)
                                          : vsg::vec4(0.31f, 0.34f, 0.38f, 1.0f);
    const vsg::vec4 kBootRed(0.42f, 0.085f, 0.075f, 1.0f);
    const vsg::vec4 kDeckNonskid = id.isPlan ? vsg::vec4(0.125f, 0.135f, 0.148f, 1.0f)
                                             : vsg::vec4(0.135f, 0.145f, 0.158f, 1.0f);
    const vsg::vec4 kCatwalkSteel(0.20f, 0.22f, 0.25f, 1.0f);
    const vsg::vec4 kSteelBright(0.42f, 0.45f, 0.49f, 1.0f);
    const vsg::vec4 kJbdPanel(0.26f, 0.28f, 0.30f, 1.0f);
    const vsg::vec4 kBridgeGlass(0.020f, 0.048f, 0.068f, 1.0f);
    const vsg::vec4 kSpyRadar = id.isPlan ? vsg::vec4(0.62f, 0.61f, 0.56f, 1.0f)
                                          : vsg::vec4(0.56f, 0.55f, 0.49f, 1.0f);
    const vsg::vec4 kRadomeWhite(0.84f, 0.86f, 0.88f, 1.0f);
    const vsg::vec4 kHangarVoid(0.045f, 0.050f, 0.060f, 1.0f);
    const vsg::vec4 kWhiteMark(0.92f, 0.92f, 0.90f, 1.0f);
    const vsg::vec4 kYellowMark(0.94f, 0.72f, 0.10f, 1.0f);
    const vsg::vec4 kRedMark(0.84f, 0.13f, 0.11f, 1.0f);
    const vsg::vec4 kDarkStripe(0.06f, 0.065f, 0.07f, 1.0f);
    const vsg::vec4 kNetSteel(0.28f, 0.31f, 0.34f, 1.0f);
    const vsg::vec4 kFunnelTop(0.07f, 0.075f, 0.08f, 1.0f);

    // Material tuples: (matId, metallic, roughness, bakedAO)
    const vsg::vec4 mDeck(kMatDeck, 0.04f, 0.72f, 1.00f);
    const vsg::vec4 mHull(kMatHull, 0.14f, 0.54f, 0.96f);
    const vsg::vec4 mSponson(kMatHull, 0.14f, 0.58f, 0.74f);
    const vsg::vec4 mIsland(kMatHull, 0.12f, 0.48f, 1.00f);
    const vsg::vec4 mMark(kMatMarking, 0.02f, 0.62f, 1.00f);
    const vsg::vec4 mSteel(kMatSteel, 0.78f, 0.32f, 0.96f);
    const vsg::vec4 mDarkSteel(kMatSteel, 0.72f, 0.42f, 0.80f);
    const vsg::vec4 mGlass(kMatGlass, 0.18f, 0.05f, 1.00f);
    const vsg::vec4 mSpy(kMatSpyRadar, 0.08f, 0.44f, 0.98f);
    const vsg::vec4 mRadome(kMatHull, 0.05f, 0.34f, 1.00f);
    const vsg::vec4 mBoot(kMatBootRed, 0.06f, 0.38f, 0.90f);
    const vsg::vec4 mHangar(kMatHangar, 0.25f, 0.78f, 0.45f);

    const float halfLen = static_cast<float>(0.5 * id.lengthM);
    const float zDeck = static_cast<float>(-id.deckHeightMslM);
    const float zHangarTop = zDeck + 6.2f;
    const float zHangarFloor = -5.2f;
    const float zWater = 0.0f;
    const float zKeel = 11.2f;
    const IslandLayout lay = islandLayoutForClass(id);

    // Class-accurate elevator longitudinal spans (for hull catwalk cutouts + elevator geometry)
    struct ElevDef { float x0, x1; bool starboard; };
    std::vector<ElevDef> elevators;
    elevators.reserve(4u);
    switch (id.visualClass) {
    case CarrierVisualClass::NimitzCvn68:
    case CarrierVisualClass::NimitzReaganCvn76:
        // Nimitz-class: 4 elevators (2 stbd fwd of island, 1 stbd aft of island, 1 port aft!)
        elevators.push_back({+34.0f,  +58.0f, true});  // Stbd #1 Forward
        elevators.push_back({ +2.0f,  +26.0f, true});  // Stbd #2 Forward of island
        elevators.push_back({-112.0f, -88.0f, true});  // Stbd #3 Aft of island
        elevators.push_back({-118.0f, -94.0f, false}); // Port #4 Aft
        break;
    case CarrierVisualClass::Type001LiaoningCv16:
    case CarrierVisualClass::Type002ShandongCv17:
        // PLAN Type 001/002: 2 large starboard deck-edge elevators (fwd & aft of island; ZERO port!)
        elevators.push_back({+20.0f, +44.0f, true});  // Stbd #1 Forward of island
        elevators.push_back({-76.0f, -52.0f, true});  // Stbd #2 Aft of island
        break;
    case CarrierVisualClass::Type003FujianCv18:
        // PLAN Type 003 Fujian: 2 large starboard deck-edge elevators (fwd & aft of island; ZERO port!)
        elevators.push_back({ +4.0f,  +32.0f, true}); // Stbd #1 Forward of island
        elevators.push_back({-106.0f, -78.0f, true}); // Stbd #2 Aft of island
        break;
    case CarrierVisualClass::FordCvn78:
    default:
        // USN Ford-class: 3 elevators (2 stbd fwd of island, 1 port aft; ZERO stbd aft!)
        elevators.push_back({+16.0f,  +42.0f, true});  // Stbd #1 Forward
        elevators.push_back({-44.0f,  -18.0f, true});  // Stbd #2 Mid-Fwd of far-aft island
        elevators.push_back({-116.0f, -90.0f, false}); // Port #3 Aft
        break;
    }

    auto inElevatorBay = [&](float xm, bool starboard) noexcept -> bool {
        for (const auto& e : elevators) {
            if (e.starboard == starboard && xm >= e.x0 - 2.0f && xm <= e.x1 + 2.0f) return true;
        }
        return false;
    };

    // ------------------------------------------------------------------------
    // 1. Multi-Station Sculpted Naval Hull, Curved STOBAR Ski-Jump & Catwalks
    // ------------------------------------------------------------------------
    std::vector<float> xStations;
    if (id.isStobar) {
        // Dense smooth 16-segment curved bow ramp stations + flat aft/mid stations
        const float xRamp = static_cast<float>(id.skiJumpStartXM);
        const std::array<float, 9> flatPts = {
            -halfLen, -halfLen + 22.0f, -halfLen + 45.0f, -halfLen + 78.0f,
            -45.0f, 0.0f, 40.0f, xRamp - 20.0f, xRamp};
        for (float xp : flatPts) xStations.push_back(xp);
        constexpr int kRampSegs = 16;
        for (int s = 1; s <= kRampSegs; ++s) {
            const float f = static_cast<float>(s) / static_cast<float>(kRampSegs);
            xStations.push_back(xRamp + f * (halfLen - xRamp));
        }
    } else {
        const std::array<float, 13> flatPts = {
            -halfLen, -halfLen + 21.0f, -halfLen + 41.0f, -halfLen + 71.0f,
            -halfLen + 91.0f, -35.0f, 0.0f, 40.0f, halfLen - 94.0f, halfLen - 81.0f,
            halfLen - 51.0f, halfLen - 21.0f, halfLen};
        for (float xp : flatPts) xStations.push_back(xp);
    }

    for (std::size_t i = 0; i + 1 < xStations.size(); ++i) {
        const float x0 = xStations[i], x1 = xStations[i + 1];
        float yp0 = 0, ys0 = 0, yp1 = 0, ys1 = 0;
        deckEdgesForClass(id, x0, yp0, ys0);
        deckEdgesForClass(id, x1, yp1, ys1);
        const float hb0 = hullHalfBeamForClass(id, x0), hb1 = hullHalfBeamForClass(id, x1);
        const float kb0 = hb0 * 0.72f, kb1 = hb1 * 0.72f;

        const float zd0 = static_cast<float>(deckSurfaceZLocal(id, x0, 0.0));
        const float zd1 = static_cast<float>(deckSurfaceZLocal(id, x1, 0.0));
        const float zcw0 = zd0 + 1.35f, zcw1 = zd1 + 1.35f;
        const float zgal0 = zd0 + 4.9f, zgal1 = zd1 + 4.9f;
        const float zmid0 = zgal0 + 4.8f, zmid1 = zgal1 + 4.8f;

        // Smooth analytical ramp normal for curved STOBAR ski-jump (pure -z on flat deck, tilted aft -x on ramp)
        const float slp = static_cast<float>(skiJumpSlopeRadAtX(id, 0.5 * (x0 + x1)));
        const vsg::vec3 deckNrm(-std::sin(slp), 0.0f, -std::cos(slp));

        // Flight deck top surface (exact physics elevation + curved ski-jump ramp!)
        b.emitQuadExplicitNormal(
            vsg::vec3(x0, yp0, zd0), vsg::vec3(x0, ys0, zd0),
            vsg::vec3(x1, ys1, zd1), vsg::vec3(x1, yp1, zd1),
            deckNrm, kDeckNonskid, mDeck);

        // Coaming lip + recessed catwalk step along starboard & port edges
        const float cwOut = 1.65f;
        b.emitQuad(vsg::vec3(x1, ys1, zd1), vsg::vec3(x0, ys0, zd0),
                   vsg::vec3(x0, ys0, zcw0), vsg::vec3(x1, ys1, zcw1), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(x0, yp0, zd0), vsg::vec3(x1, yp1, zd1),
                   vsg::vec3(x1, yp1, zcw1), vsg::vec3(x0, yp0, zcw0), kHullHaze, mHull);

        b.emitQuadExplicitNormal(
            vsg::vec3(x0, ys0, zcw0), vsg::vec3(x0, ys0 + cwOut, zcw0),
            vsg::vec3(x1, ys1 + cwOut, zcw1), vsg::vec3(x1, ys1, zcw1),
            deckNrm, kCatwalkSteel, mDarkSteel);
        b.emitQuadExplicitNormal(
            vsg::vec3(x0, yp0 - cwOut, zcw0), vsg::vec3(x0, yp0, zcw0),
            vsg::vec3(x1, yp1, zcw1), vsg::vec3(x1, yp1 - cwOut, zcw1),
            deckNrm, kCatwalkSteel, mDarkSteel);

        b.emitQuad(vsg::vec3(x1, ys1 + cwOut, zcw1), vsg::vec3(x0, ys0 + cwOut, zcw0),
                   vsg::vec3(x0, ys0 + 0.4f, zgal0), vsg::vec3(x1, ys1 + 0.4f, zgal1), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(x0, yp0 - cwOut, zcw0), vsg::vec3(x1, yp1 - cwOut, zcw1),
                   vsg::vec3(x1, yp1 - 0.4f, zgal1), vsg::vec3(x0, yp0 - 0.4f, zgal0), kHullHaze, mHull);

        // Two-stage curved flared sponson underside connecting gallery deck to waterline hull
        const float midYStbd0 = hb0 + (ys0 - hb0) * 0.42f;
        const float midYStbd1 = hb1 + (ys1 - hb1) * 0.42f;
        const float midYPort0 = -hb0 + (yp0 + hb0) * 0.42f;
        const float midYPort1 = -hb1 + (yp1 + hb1) * 0.42f;
        b.emitQuad(vsg::vec3(x1, ys1 + 0.4f, zgal1), vsg::vec3(x0, ys0 + 0.4f, zgal0),
                   vsg::vec3(x0, midYStbd0, zmid0), vsg::vec3(x1, midYStbd1, zmid1), kHullSponson, mSponson);
        b.emitQuad(vsg::vec3(x0, yp0 - 0.4f, zgal0), vsg::vec3(x1, yp1 - 0.4f, zgal1),
                   vsg::vec3(x1, midYPort1, zmid1), vsg::vec3(x0, midYPort0, zmid0), kHullSponson, mSponson);

        b.emitQuad(vsg::vec3(x1, midYStbd1, zmid1), vsg::vec3(x0, midYStbd0, zmid0),
                   vsg::vec3(x0, hb0, zWater - 2.6f), vsg::vec3(x1, hb1, zWater - 2.6f), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(x0, midYPort0, zmid0), vsg::vec3(x1, midYPort1, zmid1),
                   vsg::vec3(x1, -hb1, zWater - 2.6f), vsg::vec3(x0, -hb0, zWater - 2.6f), kHullHaze, mHull);

        // Vertical waterline freeboard belt
        b.emitQuad(vsg::vec3(x1, hb1, zWater - 2.6f), vsg::vec3(x0, hb0, zWater - 2.6f),
                   vsg::vec3(x0, hb0, zWater + 0.6f), vsg::vec3(x1, hb1, zWater + 0.6f), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(x0, -hb0, zWater - 2.6f), vsg::vec3(x1, -hb1, zWater - 2.6f),
                   vsg::vec3(x1, -hb1, zWater + 0.6f), vsg::vec3(x0, -hb0, zWater + 0.6f), kHullHaze, mHull);

        // Anti-fouling oxide-red lower hull down to keel
        b.emitQuad(vsg::vec3(x1, hb1, zWater + 0.6f), vsg::vec3(x0, hb0, zWater + 0.6f),
                   vsg::vec3(x0, kb0, zKeel), vsg::vec3(x1, kb1, zKeel), kBootRed, mBoot);
        b.emitQuad(vsg::vec3(x0, -hb0, zWater + 0.6f), vsg::vec3(x1, -hb1, zWater + 0.6f),
                   vsg::vec3(x1, -kb1, zKeel), vsg::vec3(x0, -kb0, zKeel), kBootRed, mBoot);

        // Outward-angled safety-net catwalk frames & wire-mesh skirt panels (excluding elevator bays)
        const float xm = 0.5f * (x0 + x1);
        const float netOut = cwOut + 1.55f;
        const float netDrop = 0.52f;
        if (!inElevatorBay(xm, true)) {
            b.emitQuad(vsg::vec3(x0, ys0 + cwOut, zcw0 - 0.12f), vsg::vec3(x0, ys0 + netOut, zcw0 + netDrop),
                       vsg::vec3(x1, ys1 + netOut, zcw1 + netDrop), vsg::vec3(x1, ys1 + cwOut, zcw1 - 0.12f),
                       kNetSteel, mDarkSteel);
            b.emitQuad(vsg::vec3(x1, ys1 + netOut, zcw1 + netDrop - 0.18f), vsg::vec3(x0, ys0 + netOut, zcw0 + netDrop - 0.18f),
                       vsg::vec3(x0, ys0 + netOut, zcw0 + netDrop + 0.04f), vsg::vec3(x1, ys1 + netOut, zcw1 + netDrop + 0.04f),
                       kSteelBright, mSteel);
        }
        if (!inElevatorBay(xm, false)) {
            b.emitQuad(vsg::vec3(x0, yp0 - netOut, zcw0 + netDrop), vsg::vec3(x0, yp0 - cwOut, zcw0 - 0.12f),
                       vsg::vec3(x1, yp1 - cwOut, zcw1 - 0.12f), vsg::vec3(x1, yp1 - netOut, zcw1 + netDrop),
                       kNetSteel, mDarkSteel);
            b.emitQuad(vsg::vec3(x0, yp0 - netOut, zcw0 + netDrop - 0.18f), vsg::vec3(x1, yp1 - netOut, zcw1 + netDrop - 0.18f),
                       vsg::vec3(x1, yp1 - netOut, zcw1 + netDrop + 0.04f), vsg::vec3(x0, yp0 - netOut, zcw0 + netDrop + 0.04f),
                       kSteelBright, mSteel);
        }
    }

    // Structural angled sponson support buttress ribs beneath port & starboard overhangs
    for (float xr = -halfLen + 36.0f; xr <= halfLen - 78.0f; xr += 19.0f) {
        float yp = 0, ys = 0;
        deckEdgesForClass(id, xr, yp, ys);
        const float hb = hullHalfBeamForClass(id, xr);
        const float zgal = static_cast<float>(deckSurfaceZLocal(id, xr, 0.0)) + 4.9f;
        b.emitFrustum(xr - 0.55f, xr + 0.55f, yp + 1.0f, -hb, zgal,
                      xr - 0.45f, xr + 0.45f, -hb - 2.0f, -hb, zWater - 2.2f, kHullSponson, mSponson);
        b.emitFrustum(xr - 0.55f, xr + 0.55f, hb, ys - 1.0f, zgal,
                      xr - 0.45f, xr + 0.45f, hb, hb + 2.0f, zWater - 2.2f, kHullSponson, mSponson);
    }

    // Stern transom with recessed boat-dock gallery + Bow stem & bulbous bow flare
    {
        float yp = 0, ys = 0;
        deckEdgesForClass(id, -halfLen, yp, ys);
        const float hb = hullHalfBeamForClass(id, -halfLen);
        const float zgalAft = zDeck + 4.9f;
        b.emitQuad(vsg::vec3(-halfLen, ys, zDeck), vsg::vec3(-halfLen, yp, zDeck),
                   vsg::vec3(-halfLen, yp, zgalAft), vsg::vec3(-halfLen, ys, zgalAft), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(-halfLen, ys, zgalAft), vsg::vec3(-halfLen, yp, zgalAft),
                   vsg::vec3(-halfLen, -hb, zWater + 0.6f), vsg::vec3(-halfLen, hb, zWater + 0.6f), kHullSponson, mSponson);
        b.emitQuad(vsg::vec3(-halfLen, hb, zWater + 0.6f), vsg::vec3(-halfLen, -hb, zWater + 0.6f),
                   vsg::vec3(-halfLen, -hb * 0.72f, zKeel), vsg::vec3(-halfLen, hb * 0.72f, zKeel), kBootRed, mBoot);
        b.emitBox(-halfLen - 0.5f, -halfLen + 4.0f, -10.5f, 10.5f, zgalAft + 1.5f, zWater - 2.2f, kHangarVoid, mHangar);

        // Bow transom/stem (including upturned ski-jump bow lip on CV-16/17!)
        deckEdgesForClass(id, halfLen, yp, ys);
        const float hbf = hullHalfBeamForClass(id, halfLen);
        const float zBowTop = static_cast<float>(deckSurfaceZLocal(id, halfLen, 0.0));
        const float zBowGal = zBowTop + 5.2f;
        b.emitQuad(vsg::vec3(halfLen, yp, zBowTop), vsg::vec3(halfLen, ys, zBowTop),
                   vsg::vec3(halfLen, ys, zBowGal), vsg::vec3(halfLen, yp, zBowGal), kHullHaze, mHull);
        b.emitQuad(vsg::vec3(halfLen, yp, zBowGal), vsg::vec3(halfLen, ys, zBowGal),
                   vsg::vec3(halfLen, hbf, zWater + 0.6f), vsg::vec3(halfLen, -hbf, zWater + 0.6f), kHullHaze, mHull);
        // Clipper flared bow bullnose + submerged bulbous bow (pronounced on CVN-76/77/78 & PLAN; traditional forefoot on CVN-68..75)
        const float stemOut = id.isStobar ? 5.2f : 3.6f;
        b.emitFrustum(halfLen - 0.2f, halfLen + stemOut, -2.0f, 2.0f, zBowTop + 0.35f,
                      halfLen - 0.2f, halfLen + 1.8f, -hbf, hbf, zWater + 0.6f, kHullHaze, mHull);
        if (id.visualClass != CarrierVisualClass::NimitzCvn68) {
            const float bulbLen = (id.visualClass == CarrierVisualClass::NimitzReaganCvn76 ||
                                   id.visualClass == CarrierVisualClass::FordCvn78) ? 6.4f : 5.4f;
            b.emitFrustum(halfLen - 1.0f, halfLen + bulbLen, -2.7f, 2.7f, zWater + 1.2f,
                          halfLen - 3.0f, halfLen + bulbLen - 1.2f, -3.5f, 3.5f, zKeel - 1.5f, kBootRed, mBoot);
        }
    }

    // ------------------------------------------------------------------------
    // 2. Class-Accurate Deck-Edge Aircraft Elevators + Recessed Hangar Bays
    // ------------------------------------------------------------------------
    for (const auto& e : elevators) {
        const float xm = 0.5f * (e.x0 + e.x1);
        float yp = 0, ys = 0;
        deckEdgesForClass(id, xm, yp, ys);
        const float edgeY = e.starboard ? ys : yp;
        const float outSign = e.starboard ? 1.0f : -1.0f;
        const float yIn = edgeY - outSign * 14.5f;
        const float yOut = edgeY + outSign * 2.4f;
        const float yLo = std::min(yIn, yOut);
        const float yHi = std::max(yIn, yOut);

        b.emitBox(e.x0, e.x1, std::min(edgeY, yOut), std::max(edgeY, yOut), zDeck - 0.01f, zDeck + 2.2f, kCatwalkSteel, mSteel);

        const float hY = e.starboard ? static_cast<float>(0.5 * id.hullWaterlineWidthM + 0.2)
                                     : static_cast<float>(-0.5 * id.hullWaterlineWidthM - 0.2);
        // Inboard angled cantilever truss & sponson braces sloping back to hull wall (zero piers hanging into sea!)
        for (float sx : {e.x0 + 1.8f, e.x1 - 1.8f}) {
            b.emitRod(vsg::vec3(sx, edgeY - outSign * 0.6f, zDeck + 2.15f),
                      vsg::vec3(sx, hY + outSign * 0.4f, zHangarFloor - 0.8f),
                      0.55f, kHullSponson, mDarkSteel);
            b.emitRod(vsg::vec3(sx, edgeY - outSign * 5.8f, zDeck + 2.15f),
                      vsg::vec3(sx, hY + outSign * 0.4f, zHangarTop + 3.6f),
                      0.38f, kHullSponson, mDarkSteel);
            // Flush vertical elevator guide rail anchored against the hull side wall
            b.emitBox(sx - 0.55f, sx + 0.55f, std::min(hY, hY + outSign * 1.15f), std::max(hY, hY + outSign * 1.15f),
                      zDeck + 2.2f, zHangarFloor, kCatwalkSteel, mDarkSteel);
        }
        b.emitBox(e.x0 + 1.8f, e.x1 - 1.8f, std::min(hY, hY + outSign * 4.2f), std::max(hY, hY + outSign * 4.2f),
                  zHangarTop, zHangarFloor, kHangarVoid, mHangar);

        const float zM = zDeck - 0.055f;
        const int segs = 10;
        const float dx = (e.x1 - e.x0) / static_cast<float>(segs);
        for (int s = 0; s < segs; ++s) {
            const vsg::vec4 hc = (s & 1) ? kDarkStripe : kYellowMark;
            const float sx0 = e.x0 + static_cast<float>(s) * dx;
            const float sx1 = sx0 + dx;
            b.emitQuadExplicitNormal(
                vsg::vec3(sx0, yIn - 0.35f, zM), vsg::vec3(sx0, yIn + 0.35f, zM),
                vsg::vec3(sx1, yIn + 0.35f, zM), vsg::vec3(sx1, yIn - 0.35f, zM),
                vsg::vec3(0.0f, 0.0f, -1.0f), hc, mMark);
        }
        b.emitQuadExplicitNormal(
            vsg::vec3(e.x0 - 0.3f, yLo, zM), vsg::vec3(e.x0 - 0.3f, yHi, zM),
            vsg::vec3(e.x0 + 0.3f, yHi, zM), vsg::vec3(e.x0 + 0.3f, yLo, zM),
            vsg::vec3(0.0f, 0.0f, -1.0f), kRedMark, mMark);
        b.emitQuadExplicitNormal(
            vsg::vec3(e.x1 - 0.3f, yLo, zM), vsg::vec3(e.x1 - 0.3f, yHi, zM),
            vsg::vec3(e.x1 + 0.3f, yHi, zM), vsg::vec3(e.x1 + 0.3f, yLo, zM),
            vsg::vec3(0.0f, 0.0f, -1.0f), kRedMark, mMark);
    }

    // Helper for canted phased-array AESA radar panels (AN/SPY-6, Type 346, Type 346A, Type 003 dual-band)
    auto emitAesaPanel = [&](float cx, float cy, float cz, float nx, float ny, float hw, float hh, bool bezel) {
        const float len = std::hypot(nx, ny);
        const vsg::vec3 nUnit = vsg::normalize(vsg::vec3(nx / len, ny / len, -0.18f));
        const vsg::vec3 r(-nUnit.y, nUnit.x, 0.0f);
        const vsg::vec3 u = vsg::normalize(vsg::cross(nUnit, r));
        const vsg::vec3 c(cx, cy, cz);
        // Solid 3-D mounting plinth + dark bezel so canted phased-array faces sit cleanly proud of frustum walls
        const float bhW = hw + (bezel ? 0.30f : 0.18f);
        const float bhH = hh + (bezel ? 0.30f : 0.18f);
        const vsg::vec3 cb = c - nUnit * 0.55f;
        const vsg::vec3 cf = c + nUnit * 0.20f;
        const vsg::vec3 b0 = cb - r * bhW - u * bhH, b1 = cb + r * bhW - u * bhH;
        const vsg::vec3 b2 = cb + r * bhW + u * bhH, b3 = cb - r * bhW + u * bhH;
        const vsg::vec3 f0 = c - r * bhW - u * bhH,  f1 = c + r * bhW - u * bhH;
        const vsg::vec3 f2 = c + r * bhW + u * bhH,  f3 = c - r * bhW + u * bhH;
        b.emitQuad(b0, b1, f1, f0, kIslandHaze, mIsland);
        b.emitQuad(b1, b2, f2, f1, kIslandHaze, mIsland);
        b.emitQuad(b2, b3, f3, f2, kIslandHaze, mIsland);
        b.emitQuad(b3, b0, f0, f3, kIslandHaze, mIsland);
        b.emitQuadExplicitNormal(f0, f1, f2, f3, nUnit, kCatwalkSteel, mDarkSteel);
        b.emitQuadExplicitNormal(cf - r * hw - u * hh, cf + r * hw - u * hh,
                                 cf + r * hw + u * hh, cf - r * hw + u * hh,
                                 nUnit, kSpyRadar, mSpy);
    };

    // ------------------------------------------------------------------------
    // 3. Class-Specific Factually Accurate Island Superstructure
    // ------------------------------------------------------------------------
    switch (id.visualClass) {
    case CarrierVisualClass::Type001LiaoningCv16: {
        // PLAN Type 001 Liaoning (CV-16): Long Kuznetsov-heritage island + uptake funnel + 4 Type 346 AESA
        b.emitFrustum(lay.x0 + 1.0f, lay.x1 - 1.0f, lay.y0 + 0.4f, lay.y1 - 0.3f, zDeck - 14.5f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        // Forward bridge & aviation control tower (distinct stepped Kuznetsov profile)
        b.emitFrustum(-10.0f, +11.5f, 20.6f, 31.8f, zDeck - 22.8f,
                      -11.0f, +12.5f, 21.2f, 32.2f, zDeck - 14.5f, kIslandHaze, mIsland);
        // Main Navigation Bridge wraparound glazing (port, forward, starboard) + cantilevered aft PriFly window
        b.emitBox(-8.5f, +12.1f, 20.35f, 21.8f, zDeck - 21.5f, zDeck - 18.7f, kBridgeGlass, mGlass);
        b.emitBox(+10.8f, +12.65f, 20.55f, 32.35f, zDeck - 21.5f, zDeck - 18.7f, kBridgeGlass, mGlass);
        b.emitBox(-8.5f, +12.1f, 31.1f, 32.55f, zDeck - 21.5f, zDeck - 18.7f, kBridgeGlass, mGlass);
        b.emitBox(-41.0f, -26.0f, 20.4f, 22.4f, zDeck - 17.8f, zDeck - 15.0f, kBridgeGlass, mGlass);
        // Prominent Kuznetsov curved uptake smokestack funnel mid-aft
        b.emitFrustum(-32.0f, -14.0f, 23.6f, 31.0f, zDeck - 34.5f,
                      -35.0f, -11.5f, 22.8f, 31.8f, zDeck - 14.5f, kIslandHaze, mIsland);
        b.emitBox(-31.5f, -14.5f, 24.0f, 30.6f, zDeck - 35.6f, zDeck - 34.2f, kFunnelTop, mDarkSteel);
        // Upper radar tower + 4 proudly mounted Type 346 (Dragon Eye) S-band AESA panels
        b.emitFrustum(-8.0f, +8.5f, 23.0f, 30.6f, zDeck - 29.5f,
                      -9.5f, +10.0f, 22.2f, 31.2f, zDeck - 22.8f, kIslandHaze, mIsland);
        emitAesaPanel(+9.65f, 22.25f, zDeck - 25.8f, +1.0f, -1.0f, 2.0f, 2.0f, true);
        emitAesaPanel(+9.65f, 31.25f, zDeck - 25.8f, +1.0f, +1.0f, 2.0f, 2.0f, true);
        emitAesaPanel(-9.15f, 22.25f, zDeck - 25.8f, -1.0f, -1.0f, 2.0f, 2.0f, true);
        emitAesaPanel(-9.15f, 31.25f, zDeck - 25.8f, -1.0f, +1.0f, 2.0f, 2.0f, true);
        b.emitFrustum(-2.8f, +2.8f, 25.2f, 28.8f, zDeck - 43.0f,
                      -4.6f, +4.6f, 24.2f, 29.8f, zDeck - 29.5f, kMastGrey, mSteel);
        b.emitBox(-0.6f, +0.6f, 22.0f, 32.0f, zDeck - 44.6f, zDeck - 43.0f, kSteelBright, mSteel); // Top Plate bar
        b.emitBox(-1.0f, +1.0f, 19.5f, 34.5f, zDeck - 37.5f, zDeck - 36.7f, kMastGrey, mSteel);
        b.emitOctCylinder(+8.8f, 26.8f, 1.35f, 1.65f, zDeck - 32.2f, zDeck - 29.5f, 10, kRadomeWhite, mRadome);
        b.emitOctCylinder(-37.5f, 27.0f, 1.40f, 1.70f, zDeck - 21.8f, zDeck - 18.5f, 10, kRadomeWhite, mRadome);
        break;
    }

    case CarrierVisualClass::Type002ShandongCv17: {
        // PLAN Type 002 Shandong (CV-17): Shortened compact indigenous island + TWIN GLAZING BRIDGES + flush Type 346A!
        b.emitFrustum(lay.x0 + 1.0f, lay.x1 - 0.8f, lay.y0 + 0.4f, lay.y1 - 0.3f, zDeck - 14.8f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        // Signature Shandong Twin Stacked Glass Bridges:
        //   Lower Bridge (Navigation) + Upper Bridge (Aviation / Fleet Command gallery!)
        b.emitFrustum(-12.0f, +7.2f, 20.6f, 32.0f, zDeck - 25.2f,
                      -13.5f, +7.8f, 21.2f, 32.3f, zDeck - 14.8f, kIslandHaze, mIsland);
        // Lower Navigation Bridge wraparound windows (port, forward, starboard)
        b.emitBox(-11.5f, +7.6f, 20.35f, 21.8f, zDeck - 19.4f, zDeck - 16.8f, kBridgeGlass, mGlass);
        b.emitBox(+6.4f,  +8.05f, 20.55f, 32.45f, zDeck - 19.4f, zDeck - 16.8f, kBridgeGlass, mGlass);
        b.emitBox(-11.5f, +7.6f, 31.2f, 32.60f, zDeck - 19.4f, zDeck - 16.8f, kBridgeGlass, mGlass);
        // Upper Fleet Command / PriFly Bridge wraparound windows (iconic CV-17 visual identifier!)
        b.emitBox(-11.5f, +7.2f, 20.35f, 21.8f, zDeck - 24.0f, zDeck - 21.4f, kBridgeGlass, mGlass);
        b.emitBox(+6.0f,  +7.75f, 20.55f, 32.35f, zDeck - 24.0f, zDeck - 21.4f, kBridgeGlass, mGlass);
        b.emitBox(-11.5f, +7.2f, 31.2f, 32.55f, zDeck - 24.0f, zDeck - 21.4f, kBridgeGlass, mGlass);
        // Aft PriFly blister overlooking angled deck
        b.emitBox(-37.5f, -24.0f, 20.5f, 22.4f, zDeck - 19.2f, zDeck - 16.4f, kBridgeGlass, mGlass);
        // Cleaner, slimmer integrated aft funnel
        b.emitFrustum(-30.0f, -15.5f, 24.0f, 31.2f, zDeck - 35.8f,
                      -33.0f, -13.5f, 23.0f, 32.0f, zDeck - 14.8f, kIslandHaze, mIsland);
        b.emitBox(-29.6f, -15.9f, 24.4f, 30.8f, zDeck - 36.8f, zDeck - 35.5f, kFunnelTop, mDarkSteel);
        // 4 Flat Flush Type 346A AESA panels cleanly proud of chamfered radar block
        b.emitFrustum(-10.0f, +5.5f, 23.0f, 31.0f, zDeck - 31.8f,
                      -11.2f, +6.6f, 22.2f, 31.6f, zDeck - 25.2f, kIslandHaze, mIsland);
        emitAesaPanel(+6.45f,  22.20f, zDeck - 28.4f, +1.0f, -1.0f, 2.15f, 2.15f, true);
        emitAesaPanel(+6.45f,  31.65f, zDeck - 28.4f, +1.0f, +1.0f, 2.15f, 2.15f, true);
        emitAesaPanel(-11.00f, 22.20f, zDeck - 28.4f, -1.0f, -1.0f, 2.15f, 2.15f, true);
        emitAesaPanel(-11.00f, 31.65f, zDeck - 28.4f, -1.0f, +1.0f, 2.15f, 2.15f, true);
        // Sleek tapered mainmast + yardarms + SATCOM radomes
        b.emitFrustum(-4.0f, +1.2f, 25.6f, 28.8f, zDeck - 44.2f,
                      -5.8f, +2.6f, 24.6f, 29.8f, zDeck - 31.8f, kMastGrey, mSteel);
        b.emitBox(-1.8f, -0.8f, 20.5f, 34.0f, zDeck - 39.2f, zDeck - 38.4f, kMastGrey, mSteel);
        b.emitOctCylinder(-1.4f, 27.2f, 0.9f, 1.0f, zDeck - 47.0f, zDeck - 44.2f, 10, kRadomeWhite, mRadome);
        b.emitOctCylinder(-35.5f, 27.2f, 1.35f, 1.65f, zDeck - 21.5f, zDeck - 18.2f, 10, kRadomeWhite, mRadome);
        break;
    }

    case CarrierVisualClass::Type003FujianCv18: {
        // PLAN Type 003 Fujian (CV-18): Compact stealth faceted island + Type 055 integrated composite mast!
        b.emitFrustum(lay.x0 + 1.5f, lay.x1 - 1.5f, lay.y0 + 0.7f, lay.y1 - 0.5f, zDeck - 14.2f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        // Single sleek wraparound Navigation + PriFly Bridge tier with 360-deg armored glazing & mullions
        b.emitFrustum(-59.5f, -30.5f, 20.8f, 32.6f, zDeck - 20.4f,
                      -61.0f, -29.5f, 21.5f, 32.9f, zDeck - 14.2f, kIslandHaze, mIsland);
        // Bold outward-protruding dark bridge + PriFly glazing on port, forward, starboard, and aft faces!
        b.emitBox(-59.8f, -30.2f, 20.35f, 21.8f, zDeck - 19.1f, zDeck - 16.0f, kBridgeGlass, mGlass);
        b.emitBox(-31.5f, -29.35f, 20.55f, 33.10f, zDeck - 19.1f, zDeck - 16.0f, kBridgeGlass, mGlass);
        b.emitBox(-59.2f, -29.5f, 32.15f, 33.30f, zDeck - 19.1f, zDeck - 16.0f, kBridgeGlass, mGlass);
        b.emitBox(-61.2f, -59.2f, 20.55f, 30.20f, zDeck - 18.8f, zDeck - 15.8f, kBridgeGlass, mGlass);
        // Crisp armored bridge window brow + vertical steel mullions
        b.emitBox(-60.2f, -29.2f, 20.25f, 33.40f, zDeck - 19.5f, zDeck - 19.1f, kCatwalkSteel, mDarkSteel);
        for (float mx = -56.0f; mx <= -33.0f; mx += 5.75f) {
            b.emitBox(mx - 0.22f, mx + 0.22f, 20.25f, 21.3f, zDeck - 19.2f, zDeck - 15.9f, kIslandHaze, mIsland);
            b.emitBox(mx - 0.22f, mx + 0.22f, 32.4f, 33.40f, zDeck - 19.2f, zDeck - 15.9f, kIslandHaze, mIsland);
        }
        // Slanted low-RCS enclosed exhaust funnel directly aft of radar tower
        b.emitFrustum(-62.0f, -53.5f, 24.4f, 31.2f, zDeck - 29.8f,
                      -63.5f, -51.5f, 23.2f, 32.2f, zDeck - 14.2f, kIslandHaze, mIsland);
        b.emitBox(-61.6f, -53.9f, 24.8f, 30.8f, zDeck - 30.6f, zDeck - 29.6f, kFunnelTop, mDarkSteel);
        // Faceted Stealth Radar Deckhouse (4 large proudly mounted flush S-band AESA arrays!)
        b.emitFrustum(-50.5f, -34.5f, 23.8f, 31.4f, zDeck - 31.2f,
                      -52.5f, -32.5f, 22.8f, 32.2f, zDeck - 20.4f, kIslandHaze, mIsland);
        emitAesaPanel(-33.15f, 22.95f, zDeck - 26.0f, +1.0f, -1.0f, 2.35f, 2.35f, true);
        emitAesaPanel(-33.15f, 32.15f, zDeck - 26.0f, +1.0f, +1.0f, 2.35f, 2.35f, true);
        emitAesaPanel(-51.85f, 22.95f, zDeck - 26.0f, -1.0f, -1.0f, 2.35f, 2.35f, true);
        emitAesaPanel(-51.85f, 32.15f, zDeck - 26.0f, -1.0f, +1.0f, 2.35f, 2.35f, true);
        // Iconic Type 055-style Clean Pyramidal Composite Integrated Mast + 4 upper X-band flush arrays!
        b.emitFrustum(-44.4f, -40.4f, 26.2f, 29.2f, zDeck - 44.5f,
                      -47.5f, -37.2f, 24.8f, 30.6f, zDeck - 31.2f, kIslandHaze, mIsland);
        emitAesaPanel(-38.05f, 24.95f, zDeck - 36.8f, +1.0f, -1.0f, 1.15f, 1.45f, true);
        emitAesaPanel(-38.05f, 30.45f, zDeck - 36.8f, +1.0f, +1.0f, 1.15f, 1.45f, true);
        emitAesaPanel(-46.65f, 24.95f, zDeck - 36.8f, -1.0f, -1.0f, 1.15f, 1.45f, true);
        emitAesaPanel(-46.65f, 30.45f, zDeck - 36.8f, -1.0f, +1.0f, 1.15f, 1.45f, true);
        // Clean composite spire mast tip (zero legacy lattice clutter!)
        b.emitOctCylinder(-42.4f, 27.7f, 0.35f, 0.95f, zDeck - 49.5f, zDeck - 44.5f, 8, kMastGrey, mSteel);
        break;
    }

    case CarrierVisualClass::NimitzCvn68: {
        // USN Nimitz-class (CVN-68..CVN-75): Classic boxy multi-tier mid-aft island + twin lattice masts
        b.emitBox(lay.x0, lay.x1, lay.y0, lay.y1, zDeck - 15.0f, zDeck, kIslandHaze, mIsland);
        // Flag Bridge + Navigation Bridge + cantilevered PriFly overlooking deck
        b.emitBox(-56.0f, -22.0f, 20.6f, 33.4f, zDeck - 22.2f, zDeck - 15.0f, kIslandHaze, mIsland);
        b.emitFrustum(-58.0f, -40.0f, 19.2f, 23.0f, zDeck - 21.2f,
                      -57.0f, -41.0f, 20.4f, 23.0f, zDeck - 15.8f, kIslandHaze, mIsland);
        // Two tiers of armored bridge windows (Flag Bridge + Navigation/PriFly)
        b.emitBox(-57.0f, -22.8f, 19.1f, 21.0f, zDeck - 21.0f, zDeck - 18.6f, kBridgeGlass, mGlass);
        b.emitBox(-23.2f, -21.8f, 21.0f, 32.5f, zDeck - 21.0f, zDeck - 18.6f, kBridgeGlass, mGlass);
        b.emitBox(-50.0f, -23.5f, 20.5f, 22.0f, zDeck - 14.0f, zDeck - 11.6f, kBridgeGlass, mGlass);
        // Classic Tall Steel Lattice Mainmast + SPS-48E 3D Planar Air-Search Radar Dish
        b.emitFrustum(-40.5f, -35.5f, 26.0f, 29.8f, zDeck - 42.5f,
                      -43.8f, -32.2f, 24.4f, 31.4f, zDeck - 22.2f, kMastGrey, mSteel);
        b.emitBox(-39.2f, -36.8f, 18.5f, 37.5f, zDeck - 37.0f, zDeck - 36.1f, kMastGrey, mSteel); // Primary yardarm
        b.emitBox(-38.6f, -37.4f, 22.5f, 33.5f, zDeck - 40.5f, zDeck - 39.8f, kMastGrey, mSteel);
        // SPS-48E planar radar rectangle atop forward mast platform
        b.emitBox(-35.0f, -33.2f, 25.0f, 30.8f, zDeck - 33.2f, zDeck - 29.0f, kSpyRadar, mSpy);
        // Distinct Aft SPS-49 Lattice Radar Mast behind the island!
        b.emitFrustum(-60.5f, -57.5f, 27.0f, 29.8f, zDeck - 39.0f,
                      -62.5f, -55.5f, 25.8f, 31.0f, zDeck - 15.0f, kMastGrey, mSteel);
        b.emitBox(-60.8f, -57.2f, 24.5f, 32.3f, zDeck - 41.2f, zDeck - 38.6f, kSteelBright, mSteel); // SPS-49 dish
        b.emitOctCylinder(-38.0f, 27.9f, 0.95f, 1.05f, zDeck - 46.2f, zDeck - 42.5f, 10, kRadomeWhite, mRadome);
        b.emitOctCylinder(-24.5f, 28.0f, 1.50f, 1.85f, zDeck - 25.6f, zDeck - 22.2f, 10, kRadomeWhite, mRadome);
        b.emitOctCylinder(-54.0f, 28.0f, 1.45f, 1.80f, zDeck - 25.2f, zDeck - 22.2f, 10, kRadomeWhite, mRadome);
        break;
    }

    case CarrierVisualClass::NimitzReaganCvn76: {
        // USN CVN-76 Ronald Reagan / CVN-77 George H.W. Bush: Modernized stepped late-Nimitz island
        b.emitFrustum(lay.x0 + 1.0f, lay.x1 - 1.0f, lay.y0 + 0.4f, lay.y1 - 0.3f, zDeck - 14.8f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        b.emitFrustum(-64.0f, -32.5f, 20.4f, 33.2f, zDeck - 21.8f,
                      -65.5f, -31.5f, 21.2f, 33.4f, zDeck - 14.8f, kIslandHaze, mIsland);
        // Angled modern bridge & cantilevered PriFly
        b.emitBox(-63.5f, -33.2f, 20.25f, 21.6f, zDeck - 20.6f, zDeck - 18.0f, kBridgeGlass, mGlass);
        b.emitBox(-33.8f, -32.3f, 21.0f,  32.4f, zDeck - 20.6f, zDeck - 18.0f, kBridgeGlass, mGlass);
        // Enclosed stepped upper radar house + streamlined mainmast (no bulky twin SPS-49 lattice!)
        b.emitFrustum(-56.5f, -39.5f, 23.6f, 32.0f, zDeck - 29.0f,
                      -58.5f, -37.5f, 22.6f, 32.6f, zDeck - 21.8f, kIslandHaze, mIsland);
        b.emitFrustum(-50.0f, -46.0f, 26.4f, 29.6f, zDeck - 43.2f,
                      -52.5f, -43.5f, 25.0f, 31.0f, zDeck - 29.0f, kMastGrey, mSteel);
        b.emitBox(-48.6f, -47.4f, 19.5f, 36.5f, zDeck - 37.8f, zDeck - 36.9f, kMastGrey, mSteel);
        b.emitBox(-43.2f, -41.6f, 25.2f, 30.8f, zDeck - 32.6f, zDeck - 29.0f, kSpyRadar, mSpy);
        b.emitFrustum(-67.2f, -65.2f, 27.4f, 29.2f, zDeck - 36.5f,
                      -68.8f, -64.2f, 26.8f, 29.8f, zDeck - 14.8f, kMastGrey, mSteel);
        b.emitOctCylinder(-48.0f, 28.0f, 0.95f, 1.05f, zDeck - 46.8f, zDeck - 43.2f, 10, kRadomeWhite, mRadome);
        b.emitOctCylinder(-34.5f, 28.0f, 1.45f, 1.85f, zDeck - 25.2f, zDeck - 21.8f, 10, kRadomeWhite, mRadome);
        b.emitOctCylinder(-62.0f, 28.0f, 1.45f, 1.80f, zDeck - 25.0f, zDeck - 21.8f, 10, kRadomeWhite, mRadome);
        break;
    }

    case CarrierVisualClass::FordCvn78:
    default: {
        // USN Gerald R. Ford-class (CVN-78/79): Far-aft compact stealth island + DBR/AN-SPY-6
        b.emitFrustum(lay.x0 + 1.5f, lay.x1 - 1.5f, lay.y0 + 0.8f, lay.y1 - 0.6f, zDeck - 14.2f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        b.emitBox(-98.0f, -65.0f, 22.0f, 23.4f, zDeck - 5.2f, zDeck - 4.4f, kCatwalkSteel, mDarkSteel);
        b.emitBox(-95.0f, -68.0f, 22.6f, 24.0f, zDeck - 9.2f, zDeck - 6.8f, kBridgeGlass, mGlass);

        b.emitFrustum(-93.5f, -63.5f, 20.8f, 33.8f, zDeck - 19.6f,
                      -94.5f, -63.0f, 21.6f, 33.8f, zDeck - 14.2f, kIslandHaze, mIsland);
        b.emitFrustum(-96.5f, -78.0f, 19.8f, 23.6f, zDeck - 18.8f,
                      -95.5f, -79.0f, 20.8f, 23.6f, zDeck - 14.6f, kIslandHaze, mIsland);
        b.emitBox(-95.8f, -64.2f, 19.65f, 21.4f, zDeck - 18.4f, zDeck - 15.6f, kBridgeGlass, mGlass);
        b.emitBox(-64.4f, -62.75f, 20.6f, 33.95f, zDeck - 18.4f, zDeck - 15.8f, kBridgeGlass, mGlass);
        b.emitBox(-93.2f, -63.0f, 32.8f, 34.10f, zDeck - 18.4f, zDeck - 15.8f, kBridgeGlass, mGlass);
        for (float mx = -93.0f; mx <= -66.0f; mx += 4.5f) {
            b.emitBox(mx - 0.18f, mx + 0.18f, 19.55f, 20.8f, zDeck - 18.5f, zDeck - 15.5f, kIslandHaze, mIsland);
        }

        // Dual Band Radar (DBR) Tower: authentic CVN-78 3-face / 6-panel 120-deg layout
        // (Starboard-Forward, Port-Forward, and Aft facets; each with lower large AN/SPY-4 S-band + upper smaller AN/SPY-3 X-band)
        b.emitFrustum(-88.5f, -68.5f, 24.2f, 32.4f, zDeck - 28.8f,
                      -90.5f, -66.5f, 23.2f, 33.2f, zDeck - 19.6f, kIslandHaze, mIsland);
        // Starboard-Forward facet (+60 deg from bow): SPY-4 lower + SPY-3 upper
        emitAesaPanel(-71.2f, 32.90f, zDeck - 22.8f, +0.50f, +0.866f, 2.15f, 2.15f, true);
        emitAesaPanel(-71.8f, 32.45f, zDeck - 26.8f, +0.50f, +0.866f, 1.15f, 1.05f, true);
        // Port-Forward facet (-60 deg from bow): SPY-4 lower + SPY-3 upper
        emitAesaPanel(-71.2f, 23.50f, zDeck - 22.8f, +0.50f, -0.866f, 2.15f, 2.15f, true);
        emitAesaPanel(-71.8f, 23.95f, zDeck - 26.8f, +0.50f, -0.866f, 1.15f, 1.05f, true);
        // Aft facet (180 deg stern): SPY-4 lower + SPY-3 upper
        emitAesaPanel(-89.8f, 28.25f, zDeck - 22.8f, -1.00f,  0.000f, 2.15f, 2.15f, true);
        emitAesaPanel(-89.2f, 28.25f, zDeck - 26.8f, -1.00f,  0.000f, 1.15f, 1.05f, true);

        // Tapered composite stealth mainmast + yardarms + SATCOM + TACAN
        b.emitFrustum(-80.2f, -76.2f, 27.0f, 29.8f, zDeck - 43.2f,
                      -82.5f, -74.0f, 25.8f, 31.0f, zDeck - 28.8f, kMastGrey, mSteel);
        b.emitBox(-78.8f, -77.6f, 19.8f, 37.0f, zDeck - 37.8f, zDeck - 36.9f, kMastGrey, mSteel);
        b.emitBox(-78.6f, -77.8f, 23.5f, 33.2f, zDeck - 41.2f, zDeck - 40.6f, kMastGrey, mSteel);
        b.emitFrustum(-93.5f, -92.1f, 27.8f, 29.2f, zDeck - 35.5f,
                      -95.2f, -92.8f, 27.4f, 29.6f, zDeck - 19.6f, kMastGrey, mSteel);
        b.emitOctCylinder(-78.2f, 28.4f, 0.95f, 1.05f, zDeck - 46.8f, zDeck - 43.2f, 10, kRadomeWhite, mRadome);
        b.emitOctCylinder(-64.8f, 28.2f, 1.45f, 1.85f, zDeck - 22.8f, zDeck - 19.6f, 10, kRadomeWhite, mRadome);
        b.emitOctCylinder(-95.8f, 28.2f, 1.45f, 1.85f, zDeck - 22.2f, zDeck - 19.6f, 10, kRadomeWhite, mRadome);
        b.emitBox(-70.5f, -69.5f, 24.8f, 31.8f, zDeck - 31.2f, zDeck - 30.5f, kSteelBright, mSteel);
        break;
    }
    }

    if (includeHullNumbers) {
        emitAllHullNumberPlacements(b, id, lay, kWhiteMark, mMark);
    }

    // ------------------------------------------------------------------------
    // 4. Weapons Sponsons (USN Phalanx + RIM-116 RAM + Mk 29 ESSM vs PLAN Type 1130 CIWS + HQ-10),
    //    LSO Glass Booth, Optical Landing Box, Life-Raft Canisters & Shipboard Crash Crane
    // ------------------------------------------------------------------------
    if (id.isPlan) {
        // PLAN Type 1130 30mm 11-barrel CIWS turrets + HQ-10 18/24-cell box missile launchers
        auto emitType1130 = [&](float sx, float sy, bool starboard) {
            const float out = starboard ? 1.0f : -1.0f;
            const float zBase = static_cast<float>(deckSurfaceZLocal(id, sx, sy)) + 1.8f;
            b.emitBox(sx - 3.4f, sx + 3.4f, std::min(sy, sy + out * 5.0f), std::max(sy, sy + out * 5.0f),
                      zBase, zBase + 2.6f, kHullHaze, mHull);
            const float cy = sy + out * 2.8f;
            // Faceted stealth turret gunhouse + twin fire-control radar drums + rotary gun barrel
            b.emitFrustum(sx - 1.0f, sx + 1.0f, cy - 0.9f, cy + 0.9f, zBase - 1.9f,
                          sx - 1.3f, sx + 1.3f, cy - 1.2f, cy + 1.2f, zBase, kIslandHaze, mIsland);
            b.emitOctCylinder(sx - 0.45f, cy, 0.42f, 0.42f, zBase - 2.6f, zBase - 1.9f, 8, kCatwalkSteel, mDarkSteel);
            b.emitRod(vsg::vec3(sx, cy, zBase - 1.0f), vsg::vec3(sx + 0.4f, cy + out * 2.5f, zBase - 1.5f),
                      0.14f, kCatwalkSteel, mSteel);
        };
        auto emitHq10 = [&](float sx, float sy, bool starboard) {
            const float out = starboard ? 1.0f : -1.0f;
            const float zBase = static_cast<float>(deckSurfaceZLocal(id, sx, sy)) + 1.8f;
            b.emitBox(sx - 3.6f, sx + 3.6f, std::min(sy, sy + out * 5.0f), std::max(sy, sy + out * 5.0f),
                      zBase, zBase + 2.6f, kHullHaze, mHull);
            const float cy = sy + out * 2.8f;
            // Pedestal + tilted 18/24-cell rectangular HQ-10 missile launcher box
            b.emitOctCylinder(sx, cy, 0.75f, 0.90f, zBase - 1.1f, zBase, 8, kCatwalkSteel, mDarkSteel);
            b.emitFrustum(sx - 1.4f, sx + 1.4f, cy - 0.95f, cy + 0.95f, zBase - 2.6f,
                          sx - 1.1f, sx + 1.1f, cy - 0.85f, cy + 0.85f, zBase - 1.1f, kIslandHaze, mIsland);
        };
        if (id.visualClass == CarrierVisualClass::Type003FujianCv18) {
            // Type 003 Fujian (CV-18): 4x Type 1130 CIWS + 4x HQ-10 on four staggered stealth hull sponsons
            emitType1130(halfLen - 54.0f,  +27.0f, true);   // Fwd-Stbd
            emitHq10(halfLen - 64.0f,      +29.5f, true);   // Fwd-Stbd paired
            emitType1130(halfLen - 62.0f,  -28.5f, false);  // Fwd-Port
            emitHq10(halfLen - 72.0f,      -31.0f, false);  // Fwd-Port paired
            emitType1130(-halfLen + 20.0f, -29.0f, false);  // Aft-Port
            emitHq10(-halfLen + 30.0f,     -31.0f, false);  // Aft-Port paired
            emitType1130(-halfLen + 18.0f, +28.5f, true);   // Aft-Stbd
            emitHq10(-halfLen + 28.0f,     +30.5f, true);   // Aft-Stbd paired
        } else {
            // Type 001 Liaoning (CV-16) & Type 002 Shandong (CV-17):
            // 3x Type 1130 CIWS + 3x HQ-10 paired on Stern, Port, and Starboard sponsons (ZERO bow mounts!)
            emitType1130(+10.0f,           +33.0f, true);   // Starboard mid sponson
            emitHq10(-2.0f,                +33.0f, true);   // Starboard paired HQ-10
            emitType1130(-18.0f,           -41.0f, false);  // Port mid sponson
            emitHq10(-30.0f,               -41.0f, false);  // Port paired HQ-10
            emitType1130(-halfLen + 12.0f, -26.5f, false);  // Stern port-quarter sponson
            emitHq10(-halfLen + 12.0f,     +26.5f, true);   // Stern stbd-quarter sponson
        }
    } else {
        // USN Nimitz/Ford layered defense: Mk 15 Phalanx CIWS + 2x Mk 49 RIM-116 RAM + 2x Mk 29 ESSM
        auto emitCiwsSponson = [&](float sx, float sy, bool starboard) {
            const float out = starboard ? 1.0f : -1.0f;
            b.emitBox(sx - 3.6f, sx + 3.6f, std::min(sy, sy + out * 5.2f), std::max(sy, sy + out * 5.2f),
                      zDeck + 1.8f, zDeck + 4.4f, kHullHaze, mHull);
            const float cy = sy + out * 3.0f;
            b.emitOctCylinder(sx, cy, 0.72f, 0.85f, zDeck - 1.2f, zDeck + 1.8f, 8, kRadomeWhite, mRadome);
            b.emitOctCylinder(sx, cy, 0.15f, 0.72f, zDeck - 2.0f, zDeck - 1.2f, 8, kRadomeWhite, mRadome);
            b.emitBox(sx - 0.35f, sx + 0.35f, cy - 1.2f, cy + 1.2f, zDeck + 0.2f, zDeck + 1.4f, kCatwalkSteel, mDarkSteel);
        };
        auto emitRamLauncher = [&](float sx, float sy, bool starboard) {
            // Mk 49 21-cell RIM-116 Rolling Airframe Missile box launcher
            const float out = starboard ? 1.0f : -1.0f;
            b.emitBox(sx - 3.8f, sx + 3.8f, std::min(sy, sy + out * 5.4f), std::max(sy, sy + out * 5.4f),
                      zDeck + 1.8f, zDeck + 4.4f, kHullHaze, mHull);
            const float cy = sy + out * 3.0f;
            b.emitOctCylinder(sx, cy, 0.75f, 0.90f, zDeck + 0.4f, zDeck + 1.8f, 8, kCatwalkSteel, mDarkSteel);
            b.emitFrustum(sx - 1.55f, sx + 1.55f, cy - 0.95f, cy + 0.95f, zDeck - 1.35f,
                          sx - 1.35f, sx + 1.35f, cy - 0.85f, cy + 0.85f, zDeck + 0.4f, kIslandHaze, mIsland);
        };
        auto emitEssmLauncher = [&](float sx, float sy, bool starboard) {
            // Mk 29 8-cell Evolved Sea Sparrow Missile (ESSM) armored box launcher
            const float out = starboard ? 1.0f : -1.0f;
            b.emitBox(sx - 4.4f, sx + 4.4f, std::min(sy, sy + out * 5.8f), std::max(sy, sy + out * 5.8f),
                      zDeck + 2.0f, zDeck + 4.8f, kHullHaze, mHull);
            const float cy = sy + out * 3.3f;
            b.emitOctCylinder(sx, cy, 0.95f, 1.15f, zDeck + 0.4f, zDeck + 2.0f, 8, kCatwalkSteel, mDarkSteel);
            b.emitFrustum(sx - 2.10f, sx + 2.10f, cy - 1.25f, cy + 1.25f, zDeck - 1.75f,
                          sx - 1.80f, sx + 1.80f, cy - 1.10f, cy + 1.10f, zDeck + 0.4f, kHullHaze, mHull);
        };
        // Opposing diagonal Phalanx CIWS
        emitCiwsSponson(halfLen - 54.0f, +27.5f, true);    // Fwd-Stbd
        emitCiwsSponson(-halfLen + 28.0f, -31.0f, false);  // Aft-Port
        if (id.visualClass == CarrierVisualClass::NimitzCvn68) {
            emitCiwsSponson(-halfLen + 18.0f, +29.8f, true); // Additional Aft-Stbd CIWS on early Nimitz
        }
        // 2x Mk 49 RIM-116 RAM (Fwd-Port & Aft-Stbd)
        emitRamLauncher(halfLen - 64.0f, -28.0f, false);
        emitRamLauncher(-halfLen + 30.0f, +30.0f, true);
        // 2x Mk 29 ESSM (Fwd-Stbd & Aft-Port)
        emitEssmLauncher(halfLen - 42.0f, +25.0f, true);
        emitEssmLauncher(-halfLen + 14.0f, -29.0f, false);
    }

    // Port-Aft LSO Platform with armored glass windbreak booth + deck status housing
    {
        const float lsoX0 = -halfLen + 7.0f;
        const float lsoX1 = -halfLen + 21.0f;
        b.emitBox(lsoX0, lsoX1, -32.2f, -27.2f, zDeck + 0.45f, zDeck + 3.0f, kCatwalkSteel, mDarkSteel);
        // LSO windbreak glass booth facing incoming glideslope (-x) and angled strip (+y)
        b.emitBox(lsoX0 + 1.2f, lsoX0 + 6.5f, -31.8f, -28.8f, zDeck - 1.45f, zDeck + 0.45f, kHullHaze, mHull);
        b.emitBox(lsoX0 + 1.4f, lsoX0 + 6.3f, -31.9f, -28.7f, zDeck - 1.35f, zDeck - 0.35f, kBridgeGlass, mGlass);
        b.emitBox(lsoX0 + 6.5f, lsoX1 - 0.5f, -32.1f, -31.7f, zDeck - 1.05f, zDeck + 0.45f, kHullHaze, mHull);
    }

    // Optical Landing System Housing Box (USN IFLOLS / PLAN Luna mirror hood) on port sponson
    {
        double lx = 0, ly = 0, lz = 0;
        geom.iflolsLensLocal(lx, ly, lz);
        b.emitBox(static_cast<float>(lx - 1.8), static_cast<float>(lx + 1.8),
                  static_cast<float>(ly - 2.8), static_cast<float>(ly + 2.8),
                  static_cast<float>(lz - 2.0), zDeck + 0.5f, kCatwalkSteel, mDarkSteel);
        // Stabilized optical hood rim
        b.emitBox(static_cast<float>(lx - 2.1), static_cast<float>(lx - 1.7),
                  static_cast<float>(ly - 2.9), static_cast<float>(ly + 2.9),
                  static_cast<float>(lz - 2.15), static_cast<float>(lz - 1.8), kHullHaze, mHull);
    }

    // White Cylindrical Inflatable Life-Raft Canister Racks along Port & Starboard Catwalks (1.5 m scale rulers!)
    for (float xr = -halfLen + 30.0f; xr <= halfLen - 55.0f; xr += 24.0f) {
        float yp = 0, ys = 0;
        deckEdgesForClass(id, xr, yp, ys);
        const float zc = static_cast<float>(deckSurfaceZLocal(id, xr, 0.0)) + 0.92f;
        if (!inElevatorBay(xr, true)) {
            for (int r = 0; r < 3; ++r) {
                const float cx = xr + static_cast<float>(r - 1) * 1.15f;
                b.emitRod(vsg::vec3(cx - 0.45f, ys + 0.72f, zc), vsg::vec3(cx + 0.45f, ys + 0.72f, zc),
                          0.34f, kRadomeWhite, mRadome);
            }
        }
        if (!inElevatorBay(xr, false)) {
            for (int r = 0; r < 3; ++r) {
                const float cx = xr + static_cast<float>(r - 1) * 1.15f;
                b.emitRod(vsg::vec3(cx - 0.45f, yp - 0.72f, zc), vsg::vec3(cx + 0.45f, yp - 0.72f, zc),
                          0.34f, kRadomeWhite, mRadome);
            }
        }
    }

    // Deck Crash & Salvage Crane beside the Island (USN yellow A/S 32A-35 "Tilly" vs PLAN off-white/light-gray crane)
    {
        const float tx = (id.visualClass == CarrierVisualClass::FordCvn78) ? (lay.x1 + 9.0f) : (lay.x0 - 11.0f);
        const float ty = 26.8f;
        const vsg::vec4 craneBody = id.isPlan ? vsg::vec4(0.80f, 0.82f, 0.84f, 1.0f) : kYellowMark;
        const vsg::vec4 craneAccent = id.isPlan ? vsg::vec4(0.24f, 0.27f, 0.30f, 1.0f) : kRedMark;
        b.emitBox(tx - 4.2f, tx + 3.6f, ty - 1.75f, ty + 1.75f, zDeck - 1.85f, zDeck - 0.55f, craneBody, mSteel);
        b.emitBox(tx - 4.8f, tx - 2.6f, ty - 1.85f, ty + 1.85f, zDeck - 2.65f, zDeck - 0.65f, craneAccent, mMark);
        // Glazed operator cab (forward starboard)
        b.emitBox(tx + 0.8f, tx + 3.2f, ty - 1.45f, ty + 0.35f, zDeck - 3.35f, zDeck - 1.85f, craneBody, mSteel);
        b.emitBox(tx + 1.0f, tx + 3.3f, ty - 1.50f, ty + 0.40f, zDeck - 3.20f, zDeck - 2.15f, kBridgeGlass, mGlass);
        // 4 Oversized black rubber crane wheels contacting deck cleanly
        for (float wx : {tx - 2.6f, tx + 2.2f}) {
            b.emitRod(vsg::vec3(wx, ty - 2.05f, zDeck - 0.78f), vsg::vec3(wx, ty - 1.35f, zDeck - 0.78f),
                      0.78f, kDarkStripe, mDarkSteel);
            b.emitRod(vsg::vec3(wx, ty + 1.35f, zDeck - 0.78f), vsg::vec3(wx, ty + 2.05f, zDeck - 0.78f),
                      0.78f, kDarkStripe, mDarkSteel);
        }
        // Raised articulated telescoping salvage crane boom + hook block
        const vsg::vec3 boomBase(tx - 2.0f, ty, zDeck - 2.4f);
        const vsg::vec3 boomTip(tx + 6.8f, ty - 1.2f, zDeck - 7.8f);
        b.emitRod(boomBase, boomTip, 0.42f, craneBody, mSteel);
        b.emitRod(boomBase + vsg::vec3(1.2f, 0.0f, 0.6f), (boomBase + boomTip) * 0.5f, 0.16f, kSteelBright, mSteel);
        b.emitBox(boomTip.x - 0.4f, boomTip.x + 0.4f, boomTip.y - 0.35f, boomTip.y + 0.35f,
                  boomTip.z + 0.2f, boomTip.z + 1.4f, craneAccent, mMark);
    }

    // Bow ICCS Catapult Control Station (hydraulically retracted flush into flight deck during active bow launch
    // operations so passing Cat 1/Cat 2 wingspans and stores never clip a raised centerline bubble).
    if (!id.isStobar) {
        const float bx = id.isPlan ? 76.0f : 92.0f;
        const float by = 1.0f;
        b.emitFrustum(bx - 1.45f, bx + 1.45f, by - 0.95f, by + 0.95f, zDeck - 0.042f,
                      bx - 1.65f, bx + 1.65f, by - 1.15f, by + 1.15f, zDeck, kCatwalkSteel, mDarkSteel);
        b.emitQuadExplicitNormal(vsg::vec3(bx - 1.10f, by - 0.65f, zDeck - 0.046f),
                                 vsg::vec3(bx + 1.10f, by - 0.65f, zDeck - 0.046f),
                                 vsg::vec3(bx + 1.10f, by + 0.65f, zDeck - 0.046f),
                                 vsg::vec3(bx - 1.10f, by + 0.65f, zDeck - 0.046f),
                                 vsg::vec3(0.0f, 0.0f, -1.0f), kBridgeGlass, mGlass);
        b.emitQuadExplicitNormal(vsg::vec3(bx - 1.72f, by - 1.22f, zDeck - 0.012f),
                                 vsg::vec3(bx + 1.72f, by - 1.22f, zDeck - 0.012f),
                                 vsg::vec3(bx + 1.72f, by + 1.22f, zDeck - 0.012f),
                                 vsg::vec3(bx - 1.72f, by + 1.22f, zDeck - 0.012f),
                                 vsg::vec3(0.0f, 0.0f, -1.0f), kYellowMark, mMark);
    }

    stats.hullVertices = static_cast<std::uint32_t>(vertices.size());

    // ------------------------------------------------------------------------
    // 5. Flight Deck Markings, Catapults OR STOBAR Launch Spots/Chocks & JBDs
    // ------------------------------------------------------------------------
    const std::size_t markStart = vertices.size();
    const float kLift = 0.055f;
    const double halfStripW = 0.5 * geom.angledDeckWidthM;

    // Angled landing strip solid white borders + alternating RED/WHITE & YELLOW/WHITE foul lines
    b.emitDeckStrip(id, geom, 2.0, geom.angledDeckLengthM - 4.0, -halfStripW, 0.36, kLift, kWhiteMark, mMark);
    b.emitDeckStrip(id, geom, 2.0, geom.angledDeckLengthM - 4.0, +halfStripW, 0.36, kLift, kWhiteMark, mMark);
    for (double s = 6.0; s < geom.angledDeckLengthM - 10.0; s += 8.0) {
        const double sEnd = std::min(s + 4.0, geom.angledDeckLengthM - 8.0);
        const double sEnd2 = std::min(s + 8.0, geom.angledDeckLengthM - 8.0);
        b.emitDeckStrip(id, geom, s, sEnd, +halfStripW + 2.35, 0.28, kLift, kRedMark, mMark);
        if (sEnd2 > sEnd + 0.2) b.emitDeckStrip(id, geom, sEnd, sEnd2, +halfStripW + 2.35, 0.28, kLift, kWhiteMark, mMark);
        b.emitDeckStrip(id, geom, s, sEnd, -halfStripW - 2.35, 0.28, kLift, kYellowMark, mMark);
        if (sEnd2 > sEnd + 0.2) b.emitDeckStrip(id, geom, sEnd, sEnd2, -halfStripW - 2.35, 0.28, kLift, kWhiteMark, mMark);
    }

    // Stern ramp threshold white bar + angled centerline dashes + amber centerline accent
    b.emitDeckStrip(id, geom, 1.5, 4.8, 0.0, halfStripW, kLift, kWhiteMark, mMark);
    for (double s = 12.0; s < geom.angledDeckLengthM - 12.0; s += 13.5) {
        const double e = std::min(s + 7.2, geom.angledDeckLengthM - 8.0);
        b.emitDeckStrip(id, geom, s, e, 0.0, 0.36, kLift, kWhiteMark, mMark);
        b.emitDeckStrip(id, geom, s + 0.6, std::max(s + 0.8, e - 0.6), 0.0, 0.12, kLift + 0.006f, kYellowMark, mMark);
    }

    // Class-accurate active arresting wire stations (3 on Ford/Reagan/Bush, 4 on Nimitz/Liaoning/Shandong/Fujian)
    for (std::size_t w = 0; w < id.wireCount && w < effects::CarrierGeometry::kWireCount; ++w) {
        const double ws = geom.wireStationAlongM(w);
        const std::size_t targetIdx = (id.wireCount == 3u) ? 1u : 2u;
        const vsg::vec4 wc = (w == targetIdx) ? kYellowMark : kWhiteMark;
        b.emitDeckStrip(id, geom, ws - 0.55, ws + 0.55, -halfStripW + 1.8, 1.5, kLift + 0.006f, wc, mMark);
        b.emitDeckStrip(id, geom, ws - 0.55, ws + 0.55, +halfStripW - 1.8, 1.5, kLift + 0.006f, wc, mMark);
        const auto ep = geom.wireEndpoints(w);
        b.emitBox(static_cast<float>(ep.portX - 0.65), static_cast<float>(ep.portX + 0.65),
                  static_cast<float>(ep.portY - 0.65), static_cast<float>(ep.portY + 0.65),
                  zDeck - 0.34f, zDeck, kSteelBright, mSteel);
        b.emitBox(static_cast<float>(ep.stbdX - 0.65), static_cast<float>(ep.stbdX + 0.65),
                  static_cast<float>(ep.stbdY - 0.65), static_cast<float>(ep.stbdY + 0.65),
                  zDeck - 0.34f, zDeck, kSteelBright, mSteel);
    }

    // Island apron yellow safety boundary line
    b.emitQuadExplicitNormal(
        vsg::vec3(lay.x0 - 4.0f, lay.y0 - 2.4f, zDeck - kLift), vsg::vec3(lay.x0 - 4.0f, lay.y0 - 1.9f, zDeck - kLift),
        vsg::vec3(lay.x1 + 4.0f, lay.y0 - 1.9f, zDeck - kLift), vsg::vec3(lay.x1 + 4.0f, lay.y0 - 2.4f, zDeck - kLift),
        vsg::vec3(0.0f, 0.0f, -1.0f), kYellowMark, mMark);

    // Static JBD deck pit safety outline only (actual articulated 6-face JBDs are rendered dynamically per-frame!)
    auto emitJbdPitOutline = [&](const vsg::vec3& jBase, const vsg::vec3& fwd, const vsg::vec3& rgt) {
        const vsg::vec3 up(0.0f, 0.0f, -1.0f);
        const float jHalfW = 4.35f;
        const float jLen = 5.05f;
        b.emitQuadExplicitNormal(jBase - fwd * jLen - rgt * jHalfW, jBase - fwd * jLen + rgt * jHalfW,
                                 jBase + rgt * jHalfW, jBase - rgt * jHalfW, up, kDarkStripe, mDarkSteel);
    };

    if (id.isStobar) {
        // PLAN Type 001 Liaoning (CV-16) & Type 002 Shandong (CV-17):
        // 3 authentic STOBAR launch spots (105 m C1/C2 + 195 m C3) aligned 1:1 with CarrierGeometry::stobarSpot!
        struct StobarSpot { float x0, y0, x1, y1; bool raisedJbd; };
        std::array<StobarSpot, 3> spots{};
        for (std::size_t spIdx = 0; spIdx < 3u; ++spIdx) {
            const auto gsp = geom.stobarSpot(spIdx);
            const float ex = static_cast<float>(gsp.endX - 1.5 * std::cos(gsp.headingOffsetRad));
            const float ey = static_cast<float>(gsp.endY - 1.5 * std::sin(gsp.headingOffsetRad));
            spots[spIdx] = {
                static_cast<float>(gsp.startX),
                static_cast<float>(gsp.startY),
                ex, ey,
                spIdx < 2u
            };
        }
        for (const auto& sp : spots) {
            const float dx = sp.x1 - sp.x0, dy = sp.y1 - sp.y0;
            const float len = std::hypot(dx, dy);
            const vsg::vec3 fwd(dx / len, dy / len, 0.0f);
            const vsg::vec3 rgt(-dy / len, dx / len, 0.0f);

            // Authentic PLAN narrow longitudinal centerline guide tramlines (0.24 m wide x 2.4 m dashes,
            // white-yellow-red cadence) curving smoothly up the ski-jump ramp along C1, C2, and C3!
            const float dashStep = 4.6f;
            const float dashLen = 2.4f;
            int idxDash = 0;
            for (float s = 0.0f; s < len - 0.8f; s += dashStep, ++idxDash) {
                const float s0 = s;
                const float s1 = std::min(s + dashLen, len);
                const float xa = sp.x0 + fwd.x * s0, ya = sp.y0 + fwd.y * s0;
                const float xb = sp.x0 + fwd.x * s1, yb = sp.y0 + fwd.y * s1;
                const vsg::vec4 clCol = (idxDash % 3 == 0) ? kWhiteMark
                                      : (idxDash % 3 == 1) ? kYellowMark
                                                           : kRedMark;
                b.emitConformingDeckSeg(id, xa, ya, xb, yb, 0.12f, kLift + 0.008f, clCol, mMark);
            }

            // Flush-recessed hydraulic hold-back wheel-chock deck plates (retracted flush for launch so
            // STOBAR aircraft tires roll smoothly over the deck with zero block-through-tire clipping).
            const float zSpot = static_cast<float>(deckSurfaceZLocal(id, sp.x0, sp.y0));
            const vsg::vec4 chockSteel(0.16f, 0.17f, 0.19f, 1.0f);
            for (float latOff : {-2.15f, +2.15f}) {
                const float cx = sp.x0 + rgt.x * latOff;
                const float cy = sp.y0 + rgt.y * latOff;
                b.emitFrustum(cx - 0.52f, cx + 0.58f, cy - 0.44f, cy + 0.44f, zSpot - 0.016f,
                              cx - 0.56f, cx + 0.62f, cy - 0.48f, cy + 0.48f, zSpot, chockSteel, mSteel);
                b.emitConformingDeckSeg(id, cx - 0.56f, cy - 0.46f, cx + 0.62f, cy - 0.46f, 0.06f, kLift + 0.010f, kYellowMark, mMark);
                b.emitConformingDeckSeg(id, cx - 0.56f, cy + 0.46f, cx + 0.62f, cy + 0.46f, 0.06f, kLift + 0.010f, kYellowMark, mMark);
            }
            const float nx = sp.x0 + fwd.x * 5.8f, ny = sp.y0 + fwd.y * 5.8f;
            b.emitFrustum(nx - 0.40f, nx + 0.44f, ny - 0.36f, ny + 0.36f, zSpot - 0.014f,
                          nx - 0.44f, nx + 0.48f, ny - 0.40f, ny + 0.40f, zSpot, chockSteel, mSteel);

            // Recessed JBD deck pit behind each STOBAR launch spot (dynamic panels updated per frame!)
            const vsg::vec3 jBase(sp.x0 - fwd.x * 13.5f, sp.y0 - fwd.y * 13.5f, zSpot - kLift);
            emitJbdPitOutline(jBase, fwd, rgt);
        }
    } else {
        // CATOBAR classes (USN 4 catapults; PLAN Fujian CV-18 EXACTLY 3 catapults!)
        const auto cats = catapultDefsForClass(id);
        const vsg::vec3 up(0.0f, 0.0f, -1.0f);
        for (const auto& cat : cats) {
            const float hRad = static_cast<float>(cat.headingDeg * kDegToRadD);
            const float ch = std::cos(hRad), sh = std::sin(hRad);
            const vsg::vec3 fwd(ch, sh, 0.0f);
            const vsg::vec3 rgt(-sh, ch, 0.0f);
            const vsg::vec3 p0(cat.startX, cat.startY, zDeck - kLift);
            // Satellite imagery (CSIS/TWZ) measures Type 003 Fujian EMALS deck troughs at ~108 m
            // (including water-brake/retraction runout beyond the 96 m active power stroke).
            const float troughLen = (id.visualClass == CarrierVisualClass::Type003FujianCv18)
                ? std::min(108.0f, std::max(cat.strokeM, (halfLen - 2.0f - cat.startX) / std::max(ch, 0.5f)))
                : cat.strokeM;
            const vsg::vec3 p1 = p0 + fwd * troughLen;

            b.emitQuadExplicitNormal(p0 - rgt * 0.56f, p0 + rgt * 0.56f, p1 + rgt * 0.56f, p1 - rgt * 0.56f, up, kSteelBright, mSteel);
            b.emitQuadExplicitNormal(p0 - rgt * 0.14f + up * 0.01f, p0 + rgt * 0.14f + up * 0.01f,
                                     p1 + rgt * 0.14f + up * 0.01f, p1 - rgt * 0.14f + up * 0.01f, up, kDarkStripe, mDarkSteel);
            b.emitQuadExplicitNormal(p0 + rgt * 1.45f, p0 + rgt * 1.82f, p1 + rgt * 1.82f, p1 + rgt * 1.45f, up, kYellowMark, mMark);
            b.emitQuadExplicitNormal(p0 - rgt * 1.82f, p0 - rgt * 1.45f, p1 - rgt * 1.45f, p1 - rgt * 1.82f, up, kYellowMark, mMark);

            // PLAN Fujian also paints crisp red/white safety tramlines outside its 3 EMALS tracks
            if (id.isPlan) {
                for (float s = 4.0f; s < troughLen - 4.0f; s += 8.0f) {
                    const vsg::vec3 da = p0 + fwd * s;
                    const vsg::vec3 db = p0 + fwd * std::min(s + 4.0f, troughLen);
                    b.emitQuadExplicitNormal(da + rgt * 2.55f, da + rgt * 2.82f, db + rgt * 2.82f, db + rgt * 2.55f, up, kRedMark, mMark);
                    b.emitQuadExplicitNormal(da - rgt * 2.82f, da - rgt * 2.55f, db - rgt * 2.55f, db - rgt * 2.82f, up, kRedMark, mMark);
                }
            }

            // Low-profile recessed catapult shuttle shoe (4.5 cm proud of track slot; never impales nose tire)
            const vsg::vec3 sh0 = p0 + fwd * 3.85f;
            const vsg::vec3 sh1 = p0 + fwd * 4.55f;
            const vsg::vec3 shTop = up * 0.045f;
            b.emitQuadExplicitNormal(sh0 - rgt * 0.20f + shTop, sh0 + rgt * 0.20f + shTop,
                                     sh1 + rgt * 0.20f + shTop, sh1 - rgt * 0.20f + shTop, up, kSteelBright, mSteel);
            b.emitQuadExplicitNormal(sh0 - rgt * 0.14f + shTop + up * 0.004f, sh0 + rgt * 0.14f + shTop + up * 0.004f,
                                     sh0 + fwd * 0.18f + rgt * 0.14f + shTop + up * 0.004f, sh0 + fwd * 0.18f - rgt * 0.14f + shTop + up * 0.004f,
                                     up, kYellowMark, mMark);

            const vsg::vec3 jBase = p0 - fwd * 12.5f;
            emitJbdPitOutline(jBase, fwd, rgt);
        }
    }

    stats.markingVertices = static_cast<std::uint32_t>(vertices.size() - markStart);
    stats.dynamicWireVertices = static_cast<std::uint32_t>(kWireVertexCount);
    stats.steamVertices = static_cast<std::uint32_t>(kSteamVertexCount);
    stats.iflolsVertices = static_cast<std::uint32_t>(kIflolsVertexCount);
    stats.wakeVertices = 36u * 22u * 6u;
    return stats;
}

CarrierVisuals::MeshStats CarrierVisuals::buildDetailedCarrierMesh(
    const effects::CarrierGeometry& geom,
    std::vector<vsg::vec3>& vertices,
    std::vector<vsg::vec3>& normals,
    std::vector<vsg::vec4>& matParams,
    std::vector<vsg::vec4>& colors) {
    const auto id = resolveCarrierIdentity("CVN-78");
    return buildDetailedCarrierMeshForClass(id, geom, vertices, normals, matParams, colors, true);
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
                                             std::size_t maxVerts,
                                             std::size_t activeWireCount) noexcept {
    std::size_t idx = 0;
    // Authentic braided oiled-steel cross-deck pendant (dark gunmetal steel idle, slightly lighter tensioned steel
    // sheen under arresting load — never glowing neon yellow tape!) raised ~12 cm above deck on wire leaf-springs.
    const vsg::vec4 kCableIdle(0.18f, 0.20f, 0.23f, 1.0f);
    const vsg::vec4 kCableTaut(0.32f, 0.34f, 0.37f, 1.0f);
    const std::size_t wireLim = std::min<std::size_t>(activeWireCount, effects::CarrierGeometry::kWireCount);

    for (std::size_t w = 0; w < wireLim; ++w) {
        const auto ep = geom.wireEndpoints(w);
        const float zWire = static_cast<float>(ep.portZ - 0.12);
        const vsg::vec3 port(static_cast<float>(ep.portX), static_cast<float>(ep.portY), zWire);
        const vsg::vec3 stbd(static_cast<float>(ep.stbdX), static_cast<float>(ep.stbdY), zWire);
        vsg::vec3 mid = (port + stbd) * 0.5f;
        vsg::vec4 col = kCableIdle;
        float hw = 0.045f;

        if (overlay.wireEngaged[w]) {
            mid = vsg::vec3(static_cast<float>(overlay.wireHookShipLocal[w][0]),
                            static_cast<float>(overlay.wireHookShipLocal[w][1]),
                            static_cast<float>(std::min(overlay.wireHookShipLocal[w][2], static_cast<double>(zWire))));
            const float load01 = static_cast<float>(std::clamp(overlay.wireTensionN[w] / 420000.0, 0.20, 1.0));
            col = kCableIdle * (1.0f - load01) + kCableTaut * load01;
            hw = 0.055f;
        }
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
                                               std::size_t maxVerts,
                                               const ResolvedCarrierIdentity* identity,
                                               double ambientTempK,
                                               double relativeHumidity) noexcept {
    std::size_t idx = 0;
    const float zDeck = static_cast<float>(-geom.deckHeightMslM);
    const bool isStobar = identity && identity->isStobar;
    // Real-world alignment: EMALS (Ford CVN-78/79, Fujian CV-18) uses linear induction motors with ZERO steam
    // cylinders or steam seals — emit zero catapult steam on EMALS & STOBAR carriers!
    const bool isEmals = identity && identity->isEmals;
    const std::size_t catLim = identity ? std::min(identity->catapultCount, effects::CarrierGeometry::kCatapultCount)
                                        : effects::CarrierGeometry::kCatapultCount;

    if (!isStobar && !isEmals) {
        // Superheated steam condensation visibility scales with ambient cooling & relative humidity:
        // cooler, humid marine air produces thick visible plumes; warm dry air evaporates faster.
        const double tK = std::isfinite(ambientTempK) ? std::clamp(ambientTempK, 230.0, 325.0) : 288.15;
        const double rh = (std::isfinite(relativeHumidity) && relativeHumidity > 0.0)
                              ? std::clamp(relativeHumidity, 0.05, 1.0)
                              : 0.65;
        const float coolBoost = static_cast<float>(std::clamp(1.25 - 0.014 * (tK - 273.15), 0.45, 1.35));
        const float rhBoost = static_cast<float>(0.45 + 0.65 * rh);
        const float steamCondScale = std::clamp(coolBoost * rhBoost, 0.30f, 1.25f);
        for (std::size_t c = 0; c < catLim; ++c) {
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
                const float alpha = std::clamp(0.46f * (0.35f + 0.65f * f1) * steamCondScale, 0.0f, 0.62f);
                const vsg::vec3 p0 = start + fwd * d0 + vsg::vec3(0.0f, 0.0f, -0.35f - 0.9f * (1.0f - f0));
                const vsg::vec3 p1 = start + fwd * d1 + vsg::vec3(0.0f, 0.0f, -0.35f - 0.9f * (1.0f - f1));
                writeRibbonSegment(outVerts, outColors, idx, maxVerts, p0, p1, width,
                                   vsg::vec4(0.94f, 0.96f, 0.99f, alpha));
            }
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
    const vsg::vec3 upVec(0.0f, 0.0f, -1.0f);
    const vsg::vec3 aftShift(-std::cos(a) * 1.65f, -std::sin(a) * 1.65f, 0.0f);
    const vsg::vec3 origin(static_cast<float>(lx) + aftShift.x,
                           static_cast<float>(ly) + aftShift.y,
                           static_cast<float>(lz) - 0.95f);

    const float boost = 1.25f + 0.45f * (1.0f - std::clamp(daylight, 0.0f, 1.0f));
    auto emitLamp = [&](float rOff, float uOff, float halfW, float halfH, const vsg::vec4& col) {
        const vsg::vec3 c = origin + rightVec * rOff + upVec * uOff;
        writeQuadRaw(outVerts, outColors, idx, maxVerts,
                     c - rightVec * halfW - upVec * halfH,
                     c + rightVec * halfW - upVec * halfH,
                     c + rightVec * halfW + upVec * halfH,
                     c - rightVec * halfW + upVec * halfH, col);
    };

    const vsg::vec4 kDatumGreen(0.08f * boost, 1.00f * boost, 0.30f * boost, 1.0f);
    for (int k = 1; k <= 4; ++k) {
        const float r = 0.58f + 0.44f * static_cast<float>(k);
        emitLamp(-r, 0.0f, 0.19f, 0.14f, kDatumGreen);
        emitLamp(+r, 0.0f, 0.19f, 0.14f, kDatumGreen);
    }

    const float ball = static_cast<float>(std::clamp(overlay.meatballNorm, -1.0, 1.0));
    const vsg::vec4 kBallCol = ball < -0.75f
                                   ? vsg::vec4(1.00f * boost, 0.12f, 0.06f, 1.0f)
                                   : vsg::vec4(1.00f * boost, 0.78f * boost, 0.10f, 1.0f);
    emitLamp(0.0f, ball * 0.85f, 0.28f, 0.28f, kBallCol);

    const bool flashOn = std::fmod(simTimeS, 0.4) < 0.22;
    const vsg::vec4 kWaveCol = (overlay.waveOffLights && flashOn)
                                   ? vsg::vec4(1.00f * boost, 0.08f, 0.05f, 1.0f)
                                   : vsg::vec4(0.15f, 0.02f, 0.02f, 0.0f);
    emitLamp(-0.58f, +0.48f, 0.18f, 0.34f, kWaveCol);
    emitLamp(-0.58f, -0.48f, 0.18f, 0.34f, kWaveCol);
    emitLamp(+0.58f, +0.48f, 0.18f, 0.34f, kWaveCol);
    emitLamp(+0.58f, -0.48f, 0.18f, 0.34f, kWaveCol);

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

void CarrierVisuals::setWeather(double overcast, double visibilityM, double precipitation,
                                double temperatureK, double humidity) noexcept {
    weatherOvercast_ = std::isfinite(overcast) ? std::clamp(overcast, 0.0, 1.0) : 0.0;
    weatherVisibilityM_ = (std::isfinite(visibilityM) && visibilityM > 50.0)
                              ? std::clamp(visibilityM, 150.0, 200000.0)
                              : 50000.0;
    weatherPrecipitation_ = std::isfinite(precipitation) ? std::clamp(precipitation, 0.0, 1.0) : 0.0;
    weatherTempK_ = (std::isfinite(temperatureK) && temperatureK > 150.0) ? temperatureK : 288.15;
    weatherHumidity_ = (std::isfinite(humidity) && humidity > 0.0) ? std::clamp(humidity, 0.0, 1.0) : 0.65;
}

void CarrierVisuals::setAircraftShadowCasters(const std::vector<AircraftShadowCaster>& casters) {
    aircraftCasters_ = casters;
}

CarrierVisualClass CarrierVisuals::activeSlotClass(std::size_t slotIndex) const noexcept {
    return slotIndex < kMaxCarriers ? slots_[slotIndex].activeClass : CarrierVisualClass::FordCvn78;
}

std::string CarrierVisuals::activeSlotHullNumber(std::size_t slotIndex) const noexcept {
    return slotIndex < kMaxCarriers ? slots_[slotIndex].activeHullNumber : std::string();
}

// ============================================================================
// Runtime Pre-Compiled Multi-Class Carrier Fleet Scene Graph
// ============================================================================
CarrierVisuals::CarrierVisuals(vsg::ref_ptr<const vsg::Options> options)
    : root_(vsg::Group::create()) {

    const effects::CarrierGeometry defaultGeom{};
    const std::array<const char*, kCarrierClassCount> kArchetypeNames = {
        "CVN-68", "CVN-76", "CVN-78", "CV-16", "CV-17", "CV-18"};

    // Pre-build ALL 6 US & Chinese carrier class static PBR meshes once (zero runtime compilation stalls!)
    std::array<vsg::ref_ptr<vsg::VertexDraw>, kCarrierClassCount> classPbrDraws{};
    std::array<vsg::ref_ptr<vsg::StateGroup>, kCarrierClassCount> fallbackStates{};
    CarrierPipelines pipes;

    for (std::size_t c = 0; c < kCarrierClassCount; ++c) {
        const auto id = resolveCarrierIdentity(kArchetypeNames[c]);
        std::vector<vsg::vec3> hullV, hullN;
        std::vector<vsg::vec4> hullM, hullC;
        buildDetailedCarrierMeshForClass(id, defaultGeom, hullV, hullN, hullM, hullC, /*includeHullNumbers=*/false);

        const auto vCount = static_cast<std::uint32_t>(hullV.size());
        auto staticVerts = vsg::vec3Array::create(vCount);
        auto staticNorms = vsg::vec3Array::create(vCount);
        auto staticMats  = vsg::vec4Array::create(vCount);
        auto staticCols  = vsg::vec4Array::create(vCount);
        std::copy(hullV.begin(), hullV.end(), staticVerts->data());
        std::copy(hullN.begin(), hullN.end(), staticNorms->data());
        std::copy(hullM.begin(), hullM.end(), staticMats->data());
        std::copy(hullC.begin(), hullC.end(), staticCols->data());

        auto draw = vsg::VertexDraw::create();
        draw->assignArrays(vsg::DataList{staticVerts, staticNorms, staticMats, staticCols});
        draw->vertexCount = vCount;
        draw->instanceCount = 1;
        classPbrDraws[c] = draw;

        if (!pipes.valid) {
            FlatGeometrySettings hullSettings{};
            hullSettings.lit = true;
            hullSettings.aerialPerspective = true;
            hullSettings.cullBackFaces = false;
            hullSettings.depthWrite = true;
            hullSettings.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;
            hullSettings.ambient = vsg::vec4(0.55f, 0.55f, 0.55f, 1.0f);
            fallbackStates[c] = createFlatStateGroup(hullSettings, options);
            if (fallbackStates[c]) fallbackStates[c]->addChild(createFlatDraw(staticVerts, staticCols, false, staticNorms));
        }
    }

    // Shared ocean-surface Kelvin V-wake / bow spray / propeller wash skirt mesh (class-scaled in shader UBO)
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
    const auto defaultId = resolveCarrierIdentity("CVN-78");
    const auto defaultLay = islandLayoutForClass(defaultId);
    constexpr auto kWireCountU32 = static_cast<std::uint32_t>(kWireVertexCount);
    constexpr auto kSteamCountU32 = static_cast<std::uint32_t>(kSteamVertexCount);
    constexpr auto kIflolsCountU32 = static_cast<std::uint32_t>(kIflolsVertexCount);
    constexpr auto kNumMaxU32 = static_cast<std::uint32_t>(kHullNumberMaxVerts);
    constexpr auto kJbdMaxU32 = static_cast<std::uint32_t>(kJbdMaxVerts);
    const float aRad = static_cast<float>(defaultGeom.angledDeckRad());

    for (std::size_t i = 0; i < kMaxCarriers; ++i) {
        CarrierSlot& slot = slots_[i];
        slot.toggle = vsg::Switch::create();
        slot.transform = vsg::MatrixTransform::create();
        slot.classSwitch = vsg::Switch::create();
        slot.activeClass = CarrierVisualClass::FordCvn78;
        slot.activeHullNumber = "78";

        // Per-slot 656-byte dynamic PBR + Analytical Shadow + Wake UBO
        slot.pbrUbo = vsg::vec4Array::create(kCarrierUboVec4Count, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
        slot.pbrUbo->set(0, vsg::vec4(0.45f, -0.45f, -0.77f, 1.0f));
        slot.pbrUbo->set(1, vsg::vec4(0.0f, 0.0f, -1.0f, 0.0f));
        slot.pbrUbo->set(2, vsg::vec4(12.0f, 3.0f, static_cast<float>(defaultId.deckHeightMslM), 0.72f));
        slot.pbrUbo->set(3, vsg::vec4(static_cast<float>(-0.5 * defaultId.lengthM), 1.5f, std::cos(aRad), std::sin(aRad)));
        slot.pbrUbo->set(4, vsg::vec4(static_cast<float>(0.5 * defaultId.lengthM),
                                      static_cast<float>(0.5 * defaultId.hullWaterlineWidthM), 0.0f, 0.0f));
        for (std::size_t bIdx = 0; bIdx < kStructureShadowBoxes; ++bIdx) {
            const auto& sb = defaultLay.shadowBoxes[bIdx];
            slot.pbrUbo->set(5u + bIdx, vsg::vec4(sb.bmin.x, sb.bmin.y, sb.bmin.z, sb.active ? 1.0f : 0.0f));
            slot.pbrUbo->set(11u + bIdx, vsg::vec4(sb.bmax.x, sb.bmax.y, sb.bmax.z, sb.penumbraScale));
        }
        slot.pbrUbo->properties.dataVariance = vsg::DYNAMIC_DATA;

        // Per-slot dynamic stencil hull numbers (supports ANY 2-digit USN/PLAN hull number with zero recompile!)
        slot.numVerts = vsg::vec3Array::create(kNumMaxU32, vsg::vec3(0.0f, 0.0f, 0.0f));
        slot.numNorms = vsg::vec3Array::create(kNumMaxU32, vsg::vec3(0.0f, 0.0f, -1.0f));
        slot.numMats  = vsg::vec4Array::create(kNumMaxU32, vsg::vec4(kMatMarking, 0.02f, 0.62f, 1.0f));
        slot.numCols  = vsg::vec4Array::create(kNumMaxU32, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
        slot.numVerts->properties.dataVariance = vsg::DYNAMIC_DATA;
        slot.numNorms->properties.dataVariance = vsg::DYNAMIC_DATA;
        slot.numMats->properties.dataVariance = vsg::DYNAMIC_DATA;
        slot.numCols->properties.dataVariance = vsg::DYNAMIC_DATA;
        fillDynamicHullNumbers(defaultId, *slot.numVerts, *slot.numNorms, *slot.numMats, *slot.numCols);

        auto numDraw = vsg::VertexDraw::create();
        numDraw->assignArrays(vsg::DataList{slot.numVerts, slot.numNorms, slot.numMats, slot.numCols});
        numDraw->vertexCount = kNumMaxU32;
        numDraw->instanceCount = 1;

        // Per-slot dynamic articulated 6-face solid Jet Blast Deflectors (default FLUSH 0 deg!)
        slot.jbdVerts = vsg::vec3Array::create(kJbdMaxU32, vsg::vec3(0.0f, 0.0f, 0.0f));
        slot.jbdNorms = vsg::vec3Array::create(kJbdMaxU32, vsg::vec3(0.0f, 0.0f, -1.0f));
        slot.jbdMats  = vsg::vec4Array::create(kJbdMaxU32, vsg::vec4(kMatSteel, 0.50f, 0.42f, 1.0f));
        slot.jbdCols  = vsg::vec4Array::create(kJbdMaxU32, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
        slot.jbdVerts->properties.dataVariance = vsg::DYNAMIC_DATA;
        slot.jbdNorms->properties.dataVariance = vsg::DYNAMIC_DATA;
        slot.jbdMats->properties.dataVariance = vsg::DYNAMIC_DATA;
        slot.jbdCols->properties.dataVariance = vsg::DYNAMIC_DATA;
        fillDynamicJbdMesh(defaultId, defaultGeom, slot.jbdRaise01, *slot.jbdVerts, *slot.jbdNorms, *slot.jbdMats, *slot.jbdCols);

        auto jbdDraw = vsg::VertexDraw::create();
        jbdDraw->assignArrays(vsg::DataList{slot.jbdVerts, slot.jbdNorms, slot.jbdMats, slot.jbdCols});
        jbdDraw->vertexCount = kJbdMaxU32;
        jbdDraw->instanceCount = 1;

        if (pipes.valid) {
            auto descSet = vsg::DescriptorSet::create(
                pipes.uboLayout,
                vsg::Descriptors{vsg::DescriptorBuffer::create(slot.pbrUbo, 0, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER)});
            auto bindSet = vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, pipes.pipelineLayout, 0, descSet);

            // 1. Opaque PBR Carrier Class Switch (all 6 classes pre-compiled) + Dynamic Hull Numerals + Dynamic Solid JBDs
            auto pbrGroup = vsg::StateGroup::create();
            pbrGroup->add(pipes.bindPbr);
            pbrGroup->add(bindSet);
            for (std::size_t c = 0; c < kCarrierClassCount; ++c) {
                const bool isDef = (c == static_cast<std::size_t>(CarrierVisualClass::FordCvn78));
                slot.classSwitch->addChild(isDef, classPbrDraws[c]);
            }
            pbrGroup->addChild(slot.classSwitch);
            pbrGroup->addChild(numDraw);
            pbrGroup->addChild(jbdDraw);
            slot.transform->addChild(pbrGroup);

            // Note: Legacy flat z=0 wake quad removed from scene graph because ocean.frag now renders
            // photorealistic 3-D FFT wave-conforming bow spray, Kelvin 19.5 deg V-wake, aerated turquoise
            // propwash and carrier shadows directly on the displaced ocean surface (zero wave-poke holes!).
            (void)wakeDraw;
        } else {
            for (std::size_t c = 0; c < kCarrierClassCount; ++c) {
                const bool isDef = (c == static_cast<std::size_t>(CarrierVisualClass::FordCvn78));
                if (fallbackStates[c]) slot.classSwitch->addChild(isDef, fallbackStates[c]);
            }
            slot.transform->addChild(slot.classSwitch);
        }

        // 3. Dynamic arresting wires (3 or 4 per class) with upward (-z) ship-frame normals
        slot.wireVerts = vsg::vec3Array::create(kWireCountU32);
        slot.wireColors = vsg::vec4Array::create(kWireCountU32);
        auto wireNorms = vsg::vec3Array::create(kWireCountU32, vsg::vec3(0.0f, 0.0f, -1.0f));
        fillDynamicWireVertices(defaultGeom, emptyOverlay, slot.wireVerts->data(), slot.wireColors->data(),
                                kWireVertexCount, defaultId.wireCount);
        if (auto wireGroup = createFlatStateGroup(wireSettings, options)) {
            wireGroup->addChild(createFlatDraw(slot.wireVerts, slot.wireColors, true, wireNorms));
            slot.transform->addChild(wireGroup);
        }

        // 4. Dynamic catapult steam/launch mist ribbons (0 on STOBAR classes!)
        slot.steamVerts = vsg::vec3Array::create(kSteamCountU32);
        slot.steamColors = vsg::vec4Array::create(kSteamCountU32);
        fillCatapultSteamVertices(defaultGeom, emptyOverlay, 0.0, slot.steamVerts->data(), slot.steamColors->data(),
                                  kSteamVertexCount, &defaultId);
        if (auto steamGroup = createFlatStateGroup(fxSettings, options)) {
            steamGroup->addChild(createFlatDraw(slot.steamVerts, slot.steamColors, true));
            slot.transform->addChild(steamGroup);
        }

        // 5. Dynamic glowing IFLOLS / optical landing lens meatball & datum bar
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

        // Automatic class & dynamic hull-number dispatch from CarrierState::name
        const ResolvedCarrierIdentity id = resolveCarrierIdentity(c.name);
        const IslandLayout lay = islandLayoutForClass(id);
        if (slot.activeClass != id.visualClass || slot.activeHullNumber != id.hullNumber) {
            slot.activeClass = id.visualClass;
            slot.activeHullNumber = id.hullNumber;
            const std::size_t clsIdx = static_cast<std::size_t>(id.visualClass);
            for (std::size_t k = 0; k < slot.classSwitch->children.size(); ++k) {
                slot.classSwitch->children[k].mask = (k == clsIdx) ? vsg::MASK_ALL : vsg::MASK_OFF;
            }
            if (slot.numVerts && slot.numNorms && slot.numMats && slot.numCols) {
                fillDynamicHullNumbers(id, *slot.numVerts, *slot.numNorms, *slot.numMats, *slot.numCols);
            }
        }

        // Harmonize local deck geometry for dynamic wires/catapults/IFLOLS with resolved class geometry
        const effects::CarrierClass simCls = toSimCarrierClass(id.visualClass);
        effects::CarrierGeometry classGeom = (c.geometry.carrierClass == simCls)
            ? c.geometry
            : effects::makeCarrierGeometry(simCls);

        // Populate ship-local PBR, Wake, Structure Shadow Boxes & up to 8 Live Aircraft Silhouette Casters
        if (slot.pbrUbo) {
            const double* R = c.rotationShipToEcef;
            auto ecefVecToShip = [&](const vsg::dvec3& e) noexcept {
                return vsg::vec3(
                    static_cast<float>(R[0] * e.x + R[3] * e.y + R[6] * e.z),
                    static_cast<float>(R[1] * e.x + R[4] * e.y + R[7] * e.z),
                    static_cast<float>(R[2] * e.x + R[5] * e.y + R[8] * e.z));
            };
            auto ecefToShipDir = [&](const vsg::dvec3& e) noexcept {
                const vsg::vec3 s = ecefVecToShip(e);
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
            const float aRad = static_cast<float>(classGeom.angledDeckRad());

            // Select up to 8 closest aircraft within 350 m of this carrier for analytical deck shadow casting
            struct NearAc { double dist2; std::size_t idx; vsg::vec3 posShip; };
            std::vector<NearAc> nearList;
            nearList.reserve(aircraftCasters_.size());
            for (std::size_t ai = 0; ai < aircraftCasters_.size(); ++ai) {
                const vsg::dvec3 dEcef = aircraftCasters_[ai].positionEcef - posEcef;
                const double d2 = vsg::length2(dEcef);
                if (std::isfinite(d2) && d2 < 350.0 * 350.0) {
                    nearList.push_back({d2, ai, ecefVecToShip(dEcef)});
                }
            }
            std::sort(nearList.begin(), nearList.end(),
                      [](const NearAc& a, const NearAc& b) { return a.dist2 < b.dist2; });
            const std::size_t acCount = std::min(nearList.size(), kMaxAircraftShadowCasters);

            const float betaM = static_cast<float>(koschmiederBetaM(weatherVisibilityM_));
            const vsg::dvec3 worldUp = vsg::length2(posEcef) > 1.0 ? vsg::normalize(posEcef) : vsg::dvec3(0.0, 0.0, 1.0);
            const vsg::dvec3 worldSun = (hasSunDir_ && vsg::length2(sunDirEcef_) > 1e-6)
                                            ? vsg::normalize(sunDirEcef_)
                                            : worldUp;
            const Daylight dl = daylightAt(worldSun, posEcef, weatherOvercast_, 0.0, weatherVisibilityM_);
            const vsg::vec3 sunCol = dl.sunColour * dl.sun;
            const float skyFillScale = dl.sky + dl.ambient * 0.45f;

            slot.pbrUbo->set(0, vsg::vec4(sunLocal.x, sunLocal.y, sunLocal.z, clampedDaylight));
            slot.pbrUbo->set(1, vsg::vec4(upLocal.x, upLocal.y, upLocal.z, static_cast<float>(simTimeS)));
            slot.pbrUbo->set(2, vsg::vec4(speedMs, static_cast<float>(c.seaState),
                                          static_cast<float>(id.deckHeightMslM), betaM));
            slot.pbrUbo->set(3, vsg::vec4(static_cast<float>(classGeom.rampStartXM),
                                          static_cast<float>(classGeom.rampStartYM),
                                          std::cos(aRad), std::sin(aRad)));
            slot.pbrUbo->set(4, vsg::vec4(static_cast<float>(0.5 * id.lengthM),
                                          static_cast<float>(0.5 * id.hullWaterlineWidthM),
                                          static_cast<float>(id.skiJumpStartXM),
                                          static_cast<float>(acCount)));

            for (std::size_t bIdx = 0; bIdx < kStructureShadowBoxes; ++bIdx) {
                const auto& sb = lay.shadowBoxes[bIdx];
                slot.pbrUbo->set(5u + bIdx, vsg::vec4(sb.bmin.x, sb.bmin.y, sb.bmin.z, sb.active ? 1.0f : 0.0f));
                slot.pbrUbo->set(11u + bIdx, vsg::vec4(sb.bmax.x, sb.bmax.y, sb.bmax.z, sb.penumbraScale));
            }

            for (std::size_t k = 0; k < kMaxAircraftShadowCasters; ++k) {
                if (k < acCount) {
                    const auto& src = aircraftCasters_[nearList[k].idx];
                    const double* Ra = src.rotationBodyToEcef;
                    const vsg::dvec3 fwdEcef(Ra[0], Ra[3], Ra[6]);
                    const vsg::dvec3 rightEcef(Ra[1], Ra[4], Ra[7]);
                    const vsg::vec3 fwdShip = ecefToShipDir(fwdEcef);
                    const vsg::vec3 rightShip = ecefToShipDir(rightEcef);
                    const float halfSpan = std::clamp(src.wingspanM * 0.5f, 2.0f, 35.0f);
                    const float halfLen = std::clamp(src.lengthM * 0.5f, 3.0f, 35.0f);
                    const float fuseR = std::clamp(src.lengthM * 0.065f, 0.85f, 2.8f);
                    slot.pbrUbo->set(17u + k, vsg::vec4(nearList[k].posShip.x, nearList[k].posShip.y, nearList[k].posShip.z, halfSpan));
                    slot.pbrUbo->set(25u + k, vsg::vec4(fwdShip.x, fwdShip.y, fwdShip.z, halfLen));
                    slot.pbrUbo->set(33u + k, vsg::vec4(rightShip.x, rightShip.y, rightShip.z, fuseR));
                } else {
                    slot.pbrUbo->set(17u + k, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
                    slot.pbrUbo->set(25u + k, vsg::vec4(1.0f, 0.0f, 0.0f, 0.0f));
                    slot.pbrUbo->set(33u + k, vsg::vec4(0.0f, 1.0f, 0.0f, 0.0f));
                }
            }
            slot.pbrUbo->set(41u, vsg::vec4(static_cast<float>(weatherOvercast_),
                                            static_cast<float>(weatherPrecipitation_),
                                            skyFillScale, 0.0f));
            slot.pbrUbo->set(42u, vsg::vec4(sunCol.x, sunCol.y, sunCol.z,
                                            0.2126f * sunCol.x + 0.7152f * sunCol.y + 0.0722f * sunCol.z));
        }

        const effects::CarrierVisualOverlayState* ov = &defaultOverlay;
        for (const auto& candidate : overlays) {
            if (candidate.carrierId == c.id) {
                ov = &candidate;
                break;
            }
        }

        // Dynamic JBD safety & actuation: default FLUSH (0 deg); smoothly raise ONLY when an aircraft
        // is actively staged/launching on that spot AND no aircraft occupies/approaches the angled deck!
        const double dtJbd = (slot.lastSimTimeS >= 0.0 && simTimeS >= slot.lastSimTimeS)
                                 ? std::clamp(simTimeS - slot.lastSimTimeS, 0.0, 0.25)
                                 : 0.016;
        slot.lastSimTimeS = simTimeS;
        const auto jbdSpots = jbdSpotsForClass(id, classGeom);
        bool angledDeckBusy = false;
        const double* Rship = c.rotationShipToEcef;
        const vsg::dvec3 cPosEcef(c.positionEcef[0], c.positionEcef[1], c.positionEcef[2]);
        std::vector<vsg::vec3> deckAcShip;
        deckAcShip.reserve(aircraftCasters_.size());
        for (const auto& ac : aircraftCasters_) {
            const vsg::dvec3 d = ac.positionEcef - cPosEcef;
            if (vsg::length2(d) > 400.0 * 400.0) continue;
            const vsg::vec3 ps(
                static_cast<float>(Rship[0] * d.x + Rship[3] * d.y + Rship[6] * d.z),
                static_cast<float>(Rship[1] * d.x + Rship[4] * d.y + Rship[7] * d.z),
                static_cast<float>(Rship[2] * d.x + Rship[5] * d.y + Rship[8] * d.z));
            deckAcShip.push_back(ps);
            const float zLocalDeck = static_cast<float>(deckSurfaceZLocal(id, ps.x, ps.y));
            const float altAboveDeck = zLocalDeck - ps.z; // +z is down
            double along = 0.0, cross = 0.0;
            classGeom.shipToAngled(static_cast<double>(ps.x), static_cast<double>(ps.y), along, cross);
            if (along > -65.0 && along < classGeom.angledDeckLengthM + 25.0 &&
                std::abs(cross) < classGeom.angledDeckWidthM * 0.5 + 16.0 &&
                altAboveDeck > -3.0f && altAboveDeck < 22.0f) {
                angledDeckBusy = true;
            }
        }

        for (std::size_t ji = 0; ji < 4u; ++ji) {
            float target = 0.0f;
            if (ji < jbdSpots.size()) {
                const auto& sp = jbdSpots[ji];
                bool stagedOnSpot = (ji < effects::CarrierGeometry::kCatapultCount && ov->catapultFiring[ji]);
                if (!stagedOnSpot) {
                    for (const auto& ps : deckAcShip) {
                        const float zLocalDeck = static_cast<float>(deckSurfaceZLocal(id, ps.x, ps.y));
                        const float altAboveDeck = zLocalDeck - ps.z;
                        if (altAboveDeck < -2.0f || altAboveDeck > 5.0f) continue;
                        const float rx = ps.x - sp.spotStartX;
                        const float ry = ps.y - sp.spotStartY;
                        const float alongSpot = rx * sp.fwd.x + ry * sp.fwd.y;
                        const float crossSpot = rx * sp.rgt.x + ry * sp.rgt.y;
                        if (alongSpot >= -6.0f && alongSpot <= 22.0f && std::abs(crossSpot) <= 4.8f) {
                            stagedOnSpot = true;
                            break;
                        }
                    }
                }
                if (stagedOnSpot && !(sp.overlapsAngledDeck && angledDeckBusy)) {
                    target = 1.0f;
                }
            }
            const float maxStep = static_cast<float>(0.65 * dtJbd);
            const float diff = target - slot.jbdRaise01[ji];
            slot.jbdRaise01[ji] = (std::abs(diff) <= maxStep) ? target : (slot.jbdRaise01[ji] + std::copysign(maxStep, diff));
        }

        if (slot.pbrUbo) {
            // Keep analytical deck shadow boxes 4 & 5 strictly synchronized with live JBD raise state (single dirty() per frame).
            for (std::size_t jIdx = 0; jIdx < 2u; ++jIdx) {
                const std::size_t bIdx = 4u + jIdx;
                const auto& sb = lay.shadowBoxes[bIdx];
                const bool jUp = slot.jbdRaise01[jIdx] > 0.12f;
                const float zTop = sb.bmax.z - (sb.bmax.z - sb.bmin.z) * slot.jbdRaise01[jIdx];
                slot.pbrUbo->set(5u + bIdx, vsg::vec4(sb.bmin.x, sb.bmin.y, zTop, (sb.active && jUp) ? 1.0f : 0.0f));
                slot.pbrUbo->set(11u + bIdx, vsg::vec4(sb.bmax.x, sb.bmax.y, sb.bmax.z, sb.penumbraScale));
            }
            slot.pbrUbo->dirty();
        }
        bool jbdChanged = false;
        for (std::size_t ji = 0; ji < 4u; ++ji) {
            if (std::abs(slot.jbdRaise01[ji] - slot.lastJbdUploaded[ji]) > 1e-4f) {
                jbdChanged = true;
                break;
            }
        }
        if (jbdChanged && slot.jbdVerts && slot.jbdNorms && slot.jbdMats && slot.jbdCols) {
            fillDynamicJbdMesh(id, classGeom, slot.jbdRaise01, *slot.jbdVerts, *slot.jbdNorms, *slot.jbdMats, *slot.jbdCols);
            slot.lastJbdUploaded = slot.jbdRaise01;
        }

        bool anyWireActive = false;
        for (std::size_t w = 0; w < effects::CarrierGeometry::kWireCount; ++w) {
            if (ov->wireEngaged[w]) { anyWireActive = true; break; }
        }
        if (anyWireActive || slot.wiresWereActive) {
            fillDynamicWireVertices(classGeom, *ov, slot.wireVerts->data(), slot.wireColors->data(),
                                    kWireVertexCount, id.wireCount);
            slot.wireVerts->dirty();
            slot.wireColors->dirty();
            slot.wiresWereActive = anyWireActive;
        }

        bool anySteamActive = false;
        if (!id.isStobar && !id.isEmals) {
            for (std::size_t ci = 0; ci < effects::CarrierGeometry::kCatapultCount; ++ci) {
                if (ov->catapultFiring[ci] && ov->catapultShuttleProgress[ci] > 0.01) {
                    anySteamActive = true;
                    break;
                }
            }
        }
        if (anySteamActive || slot.steamWasActive) {
            fillCatapultSteamVertices(classGeom, *ov, simTimeS, slot.steamVerts->data(), slot.steamColors->data(),
                                      kSteamVertexCount, &id, weatherTempK_, weatherHumidity_);
            slot.steamVerts->dirty();
            slot.steamColors->dirty();
            slot.steamWasActive = anySteamActive;
        }

        const float ballNow = static_cast<float>(std::clamp(ov->meatballNorm, -1.0, 1.0));
        const bool flashNow = ov->waveOffLights && (std::fmod(simTimeS, 0.4) < 0.22);
        const bool iflolsDirty = std::abs(ballNow - slot.lastIflolsBall) > 1e-3f ||
                                 std::abs(clampedDaylight - slot.lastIflolsDaylight) > 0.01f ||
                                 ov->waveOffLights != slot.lastIflolsWaveOff ||
                                 ov->cutLights != slot.lastIflolsCut ||
                                 flashNow != slot.lastIflolsFlash;
        if (iflolsDirty) {
            fillIflolsVertices(classGeom, *ov, simTimeS, clampedDaylight, slot.iflolsVerts->data(), slot.iflolsColors->data(), kIflolsVertexCount);
            slot.iflolsVerts->dirty();
            slot.iflolsColors->dirty();
            slot.lastIflolsBall = ballNow;
            slot.lastIflolsDaylight = clampedDaylight;
            slot.lastIflolsWaveOff = ov->waveOffLights;
            slot.lastIflolsCut = ov->cutLights;
            slot.lastIflolsFlash = flashNow;
        }
    }
}

} // namespace fsim::world
