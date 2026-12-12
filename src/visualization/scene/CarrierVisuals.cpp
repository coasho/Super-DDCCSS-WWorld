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
    const float knee = 0.72;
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

        baseCol *= (0.85 + 0.24 * macroWear);
        baseCol *= mix(1.0, 0.86 + 0.26 * fineGrit, nearDetail);
        baseCol = mix(baseCol, vec3(0.018, 0.020, 0.024), rubberScuff * 0.84);
        baseCol *= (1.0 - bowBlast);
        roughness = clamp(roughness + (fineGrit - 0.5) * 0.14 * nearDetail - rubberScuff * 0.20, 0.40, 0.95);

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

        // Waterline splash wetness band + subtle hydrodynamic contact darkening (ship +z is down, z=0 is MSL)
        float wetBand = smoothstep(-3.6, 0.35, v_posLocal.z);
        float waterlineAo = 1.0 - 0.24 * smoothstep(-2.8, 0.45, v_posLocal.z);
        baseCol *= mix(1.0, 0.64, wetBand);
        roughness = mix(roughness, 0.14, wetBand);
        ao *= waterlineAo;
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
        float splash = smoothstep(0.46, 0.84, fbm3(vec2(v_posLocal.x * 0.35 - ubo.skyUpLocal.w * 0.4, v_posLocal.z * 1.6)));
        float waterlineLine = exp(-pow((v_posLocal.z - 0.15) / 0.85, 2.0));
        baseCol = mix(baseCol, vec3(0.72, 0.80, 0.85), waterlineLine * splash * 0.32);
        baseCol *= mix(0.72, 1.0, smoothstep(0.8, -1.6, v_posLocal.z));
        roughness = mix(0.36, 0.11, smoothstep(-1.5, 0.8, v_posLocal.z));
    } else if (matId == 7) {
        // Recessed hangar bay / boat-pocket interior: deep shadowed marine steel in daylight,
        // subtle cool-warm overhead interior strip lighting only at dusk/night (zero bright orange daytime box).
        baseCol *= 0.62;
        ao *= 0.55;
        float nightFactor = smoothstep(0.42, 0.08, daylight);
        float bayGlow = smoothstep(-5.5, -13.5, v_posLocal.z);
        emissive = vec3(0.24, 0.21, 0.16) * bayGlow * nightFactor * 0.40;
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
    // Physically calibrated Cook-Torrance maritime sun-to-sky contrast aligned with Bruneton ocean & sky:
    // crisp sunlit Haze Gray steel & markings vs rich cobalt-marine sky fill & shadows.
    vec3 sunCol = ubo.sunColorEnv.rgb * 5.6;
    float sunLum = max(dot(ubo.sunColorEnv.rgb, vec3(0.2126, 0.7152, 0.0722)), 1e-4);
    vec3 sunTint = ubo.sunColorEnv.rgb / max(max(ubo.sunColorEnv.r, max(ubo.sunColorEnv.g, ubo.sunColorEnv.b)), 1e-4);
    float shadowVisEff = mix(shadowVis, 1.0, overcast * 0.85);
    vec3 direct = (diffCol / 3.14159265 + specBrdf) * sunCol * (ndl * shadowVisEff);

    // 3-zone maritime sky / horizon / deep-cobalt ocean bounce IBL (synchronized with overcast & daylight)
    vec3 Rvec = reflect(-V, N);
    float rUp = dot(Rvec, U);
    float nUp = dot(N, U);
    float skyScale = max(ubo.weatherEnv.z, 0.05);
    vec3 skyZenith = mix(vec3(0.14, 0.34, 0.74), vec3(0.44, 0.49, 0.56), overcast) * (daylight * (0.55 + 0.72 * skyScale));
    vec3 skyHorizon = mix(vec3(0.42, 0.56, 0.75), vec3(0.54, 0.59, 0.66), overcast) * (daylight * (0.55 + 0.72 * skyScale));
    vec3 oceanBounce = vec3(0.032, 0.125, 0.255) * (daylight * (1.0 - 0.35 * overcast));

    float hWidth = mix(0.06, 0.45, roughness);
    float skyMask = smoothstep(-hWidth, hWidth, rUp);
    vec3 upperEnv = mix(skyHorizon, skyZenith, pow(clamp(rUp, 0.0, 1.0), 0.65));
    vec3 lowerEnv = mix(skyHorizon * 0.36, oceanBounce * 1.35, smoothstep(0.0, -0.45, rUp));
    vec3 envRefl = mix(lowerEnv, upperEnv, skyMask);

    float rdotS = max(dot(Rvec, L), 0.0);
    float glintExp = mix(140.0, 8.0, roughness * roughness);
    envRefl += sunTint * pow(rdotS, glintExp) * mix(1.6, 0.14, roughness) * (sunLum * 2.0) * (0.20 + 0.80 * shadowVisEff);

    vec3 Fenv = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(1.0 - ndv, 5.0);
    float specWeight = mix(1.0, 0.34, roughness * roughness);
    vec3 hemiDiff = mix(oceanBounce * 0.90, mix(skyHorizon * 0.50, skyZenith * 0.70, 0.5), 0.5 + 0.5 * nUp);
    vec3 ambient = diffCol * (hemiDiff * 0.52 + vec3(0.024, 0.036, 0.054) * daylight) * ao
                 + Fenv * envRefl * (specWeight * (0.45 + 0.55 * ao));

    vec3 color = direct * (0.35 + 0.65 * ao) + ambient + emissive;

    // Exact two-scale-height exponential marine aerial perspective harmonized with ocean.frag horizon scatter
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
        vec3 hazeLight = mix(skyHorizon * 0.95, ubo.sunColorEnv.rgb, 0.42) + vec3(0.32, 0.38, 0.46) * (skyScale * overcast);
        vec3 inScatter = (tauR * (phaseR + multiHere) + tauM * phaseM) / tauT * hazeLight * (vec3(1.0) - fex);
        color = color * fex + inScatter;
    }

    float envDim = (ubo.weatherEnv.w > 0.001) ? ubo.weatherEnv.w : 1.0;
    outColor = vec4(shoulderTone(max(color, vec3(0.0))) * envDim, v_color.a);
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
    float envDim = (ubo.weatherEnv.w > 0.001) ? ubo.weatherEnv.w : 1.0;
    outColor = vec4(col * envDim, totalAlpha * distFade);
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
    auto lerpSeg = [](float xv, float x0, float y0, float x1, float y1) noexcept -> float {
        const float t = std::clamp((xv - x0) / std::max(x1 - x0, 1e-4f), 0.0f, 1.0f);
        return y0 + t * (y1 - y0);
    };
    if (id.isStobar) {
        // PLAN Type 001 Liaoning / Type 002 Shandong: photo-traced narrow ski-jump bow (+/-13.5 m lip) +
        // dramatic 45-deg port angled-deck waist shoulder (synchronized 1:1 with CarrierGeometry::deckEdgesAtX).
        const float stbdAft = (id.visualClass == CarrierVisualClass::Type002ShandongCv17 && x < -40.0f) ? 34.5f : 33.5f;
        if (x >= 70.0f)       yStbd = lerpSeg(x, 70.0f, 19.5f, halfLen, 13.5f);
        else if (x >= 46.0f)  yStbd = lerpSeg(x, 46.0f, 33.5f, 70.0f, 19.5f);
        else if (x >= -108.0f) yStbd = stbdAft;
        else                  yStbd = lerpSeg(x, -halfLen, 24.5f, -108.0f, stbdAft);

        if (x >= 62.0f)       yPort = lerpSeg(x, 62.0f, -17.5f, halfLen, -13.5f);
        else if (x >= 36.0f)  yPort = lerpSeg(x, 36.0f, -41.5f, 62.0f, -17.5f);
        else if (x >= -72.0f) yPort = -41.5f;
        else if (x >= -112.0f) yPort = lerpSeg(x, -112.0f, -28.0f, -72.0f, -41.5f);
        else                  yPort = lerpSeg(x, -halfLen, -24.0f, -112.0f, -28.0f);
        return;
    }

    if (id.visualClass == CarrierVisualClass::Type003FujianCv18) {
        // PLAN Type 003 Fujian (CV-18): sleek rectangular flat bow finger (+/-16.5 m) + sharp angled waist shoulder.
        if (x >= 82.0f)       yStbd = lerpSeg(x, 82.0f, 21.5f, halfLen, 16.5f);
        else if (x >= 62.0f)  yStbd = lerpSeg(x, 62.0f, 34.5f, 82.0f, 21.5f);
        else if (x >= -116.0f) yStbd = 34.5f;
        else                  yStbd = lerpSeg(x, -halfLen, 26.5f, -116.0f, 34.5f);

        if (x >= 74.0f)       yPort = lerpSeg(x, 74.0f, -20.5f, halfLen, -16.5f);
        else if (x >= 48.0f)  yPort = lerpSeg(x, 48.0f, -42.0f, 74.0f, -20.5f);
        else if (x >= -72.0f) yPort = -42.0f;
        else if (x >= -115.0f) yPort = lerpSeg(x, -115.0f, -29.0f, -72.0f, -42.0f);
        else                  yPort = lerpSeg(x, -halfLen, -25.5f, -115.0f, -29.0f);
        return;
    }

    if (id.visualClass == CarrierVisualClass::FordCvn78) {
        // USN Gerald R. Ford-class (CVN-78/79): sleek tapered bow finger (+/-15.8 m) + sharp port waist flare + wide aft deck.
        if (x >= 102.0f)      yStbd = lerpSeg(x, 102.0f, 21.5f, halfLen, 15.8f);
        else if (x >= 80.0f)  yStbd = lerpSeg(x, 80.0f, 35.0f, 102.0f, 21.5f);
        else if (x >= -130.0f) yStbd = 35.0f;
        else                  yStbd = lerpSeg(x, -halfLen, 27.5f, -130.0f, 35.0f);

        if (x >= 88.0f)       yPort = lerpSeg(x, 88.0f, -20.0f, halfLen, -15.8f);
        else if (x >= 58.0f)  yPort = lerpSeg(x, 58.0f, -43.0f, 88.0f, -20.0f);
        else if (x >= -74.0f) yPort = -43.0f;
        else if (x >= -112.0f) yPort = lerpSeg(x, -112.0f, -30.5f, -74.0f, -43.0f);
        else                  yPort = lerpSeg(x, -halfLen, -25.0f, -112.0f, -30.5f);
        return;
    }

    // USN Nimitz-class (CVN-68..CVN-77): sleek tapered bow finger (+/-15.5 m) + sharp waist flare + classic aft deck.
    if (x >= 96.0f)       yStbd = lerpSeg(x, 96.0f, 20.5f, halfLen, 15.5f);
    else if (x >= 76.0f)  yStbd = lerpSeg(x, 76.0f, 34.3f, 96.0f, 20.5f);
    else if (x >= -125.0f) yStbd = 34.3f;
    else                  yStbd = lerpSeg(x, -halfLen, 25.5f, -125.0f, 34.3f);

    if (x >= 82.0f)       yPort = lerpSeg(x, 82.0f, -19.5f, halfLen, -15.5f);
    else if (x >= 52.0f)  yPort = lerpSeg(x, 52.0f, -42.5f, 82.0f, -19.5f);
    else if (x >= -74.0f) yPort = -42.5f;
    else if (x >= -112.0f) yPort = lerpSeg(x, -112.0f, -29.5f, -74.0f, -42.5f);
    else                  yPort = lerpSeg(x, -halfLen, -24.5f, -112.0f, -29.5f);
}

float hullHalfBeamForClass(const CarrierVisuals::ResolvedCarrierIdentity& id, float x) noexcept {
    const float halfLen = static_cast<float>(0.5 * id.lengthM);
    const float halfW = static_cast<float>(0.5 * id.hullWaterlineWidthM);
    const float fwdKnee = halfLen * 0.45f;
    const float aftKnee = -halfLen * 0.62f;
    if (x > fwdKnee) {
        const float t = std::clamp((x - fwdKnee) / std::max(halfLen - fwdKnee, 1.0f), 0.0f, 1.0f);
        // Razor-sharp naval waterline entry curve tapering to a ~1.15 m cutwater stem (matches real dead-ahead bow photos!)
        const float entry = t * t * (1.75f - 0.75f * t);
        return std::max(1.15f, halfW * (1.0f - 0.945f * entry));
    }
    if (x < aftKnee) {
        const float t = std::clamp((aftKnee - x) / std::max(halfLen + aftKnee, 1.0f), 0.0f, 1.0f);
        const float run = t * t * (1.55f - 0.55f * t);
        return halfW * (1.0f - 0.38f * run);
    }
    return halfW;
}

// Watertight 9-tier naval cross-section ring shared by hull lofting, bow/stern transom caps, and bow hull stencils.
// Sculpted cubic wine-glass concave flare from narrow armored waterline hull up to massive overhanging flight deck.
struct HullCrossSection {
    static constexpr std::size_t kTiers = 9u;
    std::array<vsg::vec3, kTiers> stbd{};
    std::array<vsg::vec3, kTiers> port{};
};

HullCrossSection computeHullSection(const CarrierVisuals::ResolvedCarrierIdentity& id, float x) noexcept {
    HullCrossSection sec{};
    const float halfLen = static_cast<float>(0.5 * id.lengthM);
    float yp = 0.0f, ys = 0.0f;
    deckEdgesForClass(id, x, yp, ys);
    const float hb = hullHalfBeamForClass(id, x);
    const float kb = std::max(0.85f, hb * 0.76f);

    const float zd = static_cast<float>(CarrierVisuals::deckSurfaceZLocal(id, x, 0.0));
    const float zcw = zd + 1.30f;
    const float zgal = zd + 4.35f;
    const float zSponUp = zd + 8.10f;
    const float zSponLo = std::max(zSponUp + 1.4f, -4.60f);
    const float zBootTop = -1.45f;
    const float zBootBot = +1.25f;
    const float zKeel = 11.20f;

    const float endDist = std::min(halfLen - x, x + halfLen);
    const float endBlend = std::clamp(endDist / 12.0f, 0.0f, 1.0f);
    const float cwOut = 0.45f + 1.15f * endBlend;
    const float galOut = 0.15f + 0.15f * endBlend;

    // Dramatic sweeping hurricane clipper bow rake (-16.5 m at waterline!) & authentic overhanging stern ramp (+13.5 m).
    // Ramp over >= 42 m guarantees strictly monotonic d(x + dx)/dx > +0.58 everywhere (zero folded quads!).
    const float sternFrac = std::clamp(((-halfLen + 40.0f) - x) / 40.0f, 0.0f, 1.0f);
    const float bowFrac = std::clamp((x - (halfLen - 44.0f)) / 44.0f, 0.0f, 1.0f);
    constexpr std::array<float, HullCrossSection::kTiers> kSternRake = {
        0.0f, 0.30f, 0.65f, 2.20f, 6.20f, 7.80f, 10.20f, 11.40f, 14.50f
    };
    const float bowScale = id.isStobar ? 1.12f : 1.00f;
    constexpr std::array<float, HullCrossSection::kTiers> kBowRakeBase = {
        0.0f, -0.35f, -0.75f, -2.40f, -6.60f, -10.40f, -13.80f, -15.20f, -17.40f
    };

    // Authentic cubic wine-glass concave sponson flare: stays slender near the armored waterline hull and
    // flares dramatically outward just under the gallery & flight-deck overhang (matches real dead-ahead photos!).
    const float bowSharp = bowFrac * bowFrac;
    const float upBlend = 0.40f * (1.0f - 0.58f * bowSharp);
    const float loBlend = 0.06f * (1.0f - 0.85f * bowSharp);
    const float ySponUpStbd = hb + (ys - hb) * upBlend;
    const float ySponLoStbd = hb + (ys - hb) * loBlend;
    const float ySponUpPort = -hb + (yp + hb) * upBlend;
    const float ySponLoPort = -hb + (yp + hb) * loBlend;

    const std::array<float, HullCrossSection::kTiers> yS = {
        ys, ys, ys + cwOut, ys + galOut, ySponUpStbd, ySponLoStbd, hb, hb, kb
    };
    const std::array<float, HullCrossSection::kTiers> yP = {
        yp, yp, yp - cwOut, yp - galOut, ySponUpPort, ySponLoPort, -hb, -hb, -kb
    };
    const std::array<float, HullCrossSection::kTiers> zT = {
        zd, zcw, zcw, zgal, zSponUp, zSponLo, zBootTop, zBootBot, zKeel
    };

    for (std::size_t k = 0; k < HullCrossSection::kTiers; ++k) {
        const float xk = x + sternFrac * kSternRake[k] + bowFrac * (kBowRakeBase[k] * bowScale);
        sec.stbd[k] = vsg::vec3(xk, yS[k], zT[k]);
        sec.port[k] = vsg::vec3(xk, yP[k], zT[k]);
    }
    return sec;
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
        // Classic mid-aft Nimitz island (~36 m long, photo-calibrated from ref_cvn68: Port Stern & Dead-Ahead Bow)
        lay.x0 = -64.0f; lay.x1 = -28.0f; lay.y0 = 22.2f; lay.y1 = 34.2f;
        lay.deckNumX = halfLen - 20.5f; lay.deckNumY = 0.0f; lay.deckNumH = 14.2f;
        lay.islandNumX = -46.0f; lay.islandNumZOff = -5.2f; lay.islandNumH = 5.2f;
        lay.hullBowNumX = halfLen - 28.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.0f;
        lay.shadowBoxes[0] = {{-64.0f, 22.2f, zDeck - 10.0f}, {-28.0f, 34.2f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-58.0f, 18.2f, zDeck - 20.5f}, {-23.5f, 34.2f, zDeck - 9.5f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-46.5f, 24.5f, zDeck - 45.0f}, {-36.0f, 31.5f, zDeck - 20.0f}, 1.15f, true};
        lay.shadowBoxes[3] = {{-63.5f, 25.5f, zDeck - 39.5f}, {-57.0f, 31.0f, zDeck - 10.0f}, 1.10f, true};
        lay.shadowBoxes[4] = {{47.0f, 5.2f, zDeck - 3.3f}, {52.0f, 13.8f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{43.0f, -10.8f, zDeck - 3.3f}, {48.0f, -2.2f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::NimitzReaganCvn76:
        // Modernized late-Nimitz (CVN-76/77) stepped island (~40 m long, lower profile, single forward lattice mast)
        lay.x0 = -72.0f; lay.x1 = -32.0f; lay.y0 = 22.4f; lay.y1 = 34.2f;
        lay.deckNumX = halfLen - 20.5f; lay.deckNumY = 0.0f; lay.deckNumH = 14.2f;
        lay.islandNumX = -52.0f; lay.islandNumZOff = -4.9f; lay.islandNumH = 5.2f;
        lay.hullBowNumX = halfLen - 28.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.0f;
        lay.shadowBoxes[0] = {{-72.0f, 22.4f, zDeck - 9.2f}, {-32.0f, 34.2f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-66.0f, 19.0f, zDeck - 17.6f}, {-32.5f, 34.0f, zDeck - 9.0f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-56.0f, 24.4f, zDeck - 43.0f}, {-44.5f, 31.6f, zDeck - 17.2f}, 1.15f, true};
        lay.shadowBoxes[3] = {{-71.0f, 24.6f, zDeck - 18.8f}, {-59.5f, 31.8f, zDeck - 9.0f}, 1.00f, true};
        lay.shadowBoxes[4] = {{47.0f, 5.2f, zDeck - 3.3f}, {52.0f, 13.8f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{43.0f, -10.8f, zDeck - 3.3f}, {48.0f, -2.2f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::Type001LiaoningCv16:
        // PLAN Type 001 Liaoning (CV-16): Long unified stepped pyramidal Kuznetsov superstructure (~60 m, low 7 m base)
        lay.x0 = -44.0f; lay.x1 = +16.0f; lay.y0 = 21.6f; lay.y1 = 32.8f;
        lay.deckNumX = halfLen - 18.0f; lay.deckNumY = 0.0f; lay.deckNumH = 11.8f;
        lay.islandNumX = -10.0f; lay.islandNumZOff = -4.5f; lay.islandNumH = 4.6f;
        lay.hullBowNumX = halfLen - 30.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.4f;
        lay.shadowBoxes[0] = {{-44.0f, 21.6f, zDeck - 7.2f}, {+16.0f, 32.8f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-43.0f, 19.2f, zDeck - 13.4f}, {+15.5f, 33.4f, zDeck - 7.0f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-33.0f, 22.8f, zDeck - 31.4f}, {+9.0f, 31.8f, zDeck - 13.2f}, 1.0f, true};
        lay.shadowBoxes[3] = {{-3.5f, 24.8f, zDeck - 42.0f}, {+5.5f, 29.8f, zDeck - 23.0f}, 1.15f, true};
        lay.shadowBoxes[4] = {{34.0f, 1.3f, zDeck - 3.1f}, {39.0f, 9.7f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{34.0f, -13.9f, zDeck - 3.1f}, {39.0f, -5.5f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::Type002ShandongCv17:
        // PLAN Type 002 Shandong (CV-17): Compact angular indigenous island (~48 m, 7.2 m base + cantilevered twin bridges)
        lay.x0 = -38.0f; lay.x1 = +10.0f; lay.y0 = 21.8f; lay.y1 = 33.0f;
        lay.deckNumX = halfLen - 18.0f; lay.deckNumY = 0.0f; lay.deckNumH = 11.8f;
        lay.islandNumX = -14.0f; lay.islandNumZOff = -4.5f; lay.islandNumH = 4.6f;
        lay.hullBowNumX = halfLen - 30.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.4f;
        lay.shadowBoxes[0] = {{-38.0f, 21.8f, zDeck - 7.4f}, {+10.0f, 33.0f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-37.0f, 18.5f, zDeck - 17.4f}, {+11.5f, 33.6f, zDeck - 7.2f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-34.0f, 23.0f, zDeck - 32.8f}, {+5.5f, 31.8f, zDeck - 17.0f}, 1.0f, true};
        lay.shadowBoxes[3] = {{-5.5f, 24.8f, zDeck - 43.0f}, {+2.5f, 29.8f, zDeck - 26.5f}, 1.15f, true};
        lay.shadowBoxes[4] = {{35.5f, 1.3f, zDeck - 3.1f}, {40.5f, 9.7f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{35.5f, -13.9f, zDeck - 3.1f}, {40.5f, -5.5f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::Type003FujianCv18:
        // PLAN Type 003 Fujian (CV-18): Compact monolithic inward-sloped stealth block (~34 m, low 7.2 m base)
        lay.x0 = -58.0f; lay.x1 = -24.0f; lay.y0 = 22.4f; lay.y1 = 33.6f;
        lay.deckNumX = halfLen - 16.5f; lay.deckNumY = 0.0f; lay.deckNumH = 13.6f;
        lay.islandNumX = -41.0f; lay.islandNumZOff = -4.5f; lay.islandNumH = 4.6f;
        lay.hullBowNumX = halfLen - 28.0f; lay.hullBowNumZOff = 6.0f; lay.hullBowNumH = 5.4f;
        lay.shadowBoxes[0] = {{-58.0f, 22.4f, zDeck - 7.4f}, {-24.0f, 33.6f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-57.5f, 20.0f, zDeck - 12.8f}, {-24.5f, 33.8f, zDeck - 7.2f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-56.8f, 23.0f, zDeck - 25.6f}, {-26.0f, 32.6f, zDeck - 12.6f}, 0.95f, true};
        lay.shadowBoxes[3] = {{-44.5f, 25.0f, zDeck - 43.0f}, {-32.5f, 30.8f, zDeck - 24.6f}, 1.15f, true};
        lay.shadowBoxes[4] = {{37.0f, 4.8f, zDeck - 3.3f}, {42.0f, 13.2f, zDeck}, 0.45f, true};
        lay.shadowBoxes[5] = {{33.0f, -11.2f, zDeck - 3.3f}, {38.0f, -2.8f, zDeck}, 0.45f, true};
        break;

    case CarrierVisualClass::FordCvn78:
    default:
        // USN Gerald R. Ford-class (CVN-78/79): Photo-measured ultra-compact far-aft island (~26 m long, 9 m base, tall cruciform mast!)
        lay.x0 = -104.0f; lay.x1 = -78.0f; lay.y0 = 23.0f; lay.y1 = 34.6f;
        lay.deckNumX = halfLen - 20.5f; lay.deckNumY = 0.0f; lay.deckNumH = 14.2f;
        lay.islandNumX = -91.0f; lay.islandNumZOff = -5.0f; lay.islandNumH = 5.0f;
        lay.hullBowNumX = halfLen - 28.0f; lay.hullBowNumZOff = 6.2f; lay.hullBowNumH = 5.2f;
        lay.shadowBoxes[0] = {{-104.0f, 23.0f, zDeck - 9.2f}, {-78.0f, 34.6f, zDeck}, 0.7f, true};
        lay.shadowBoxes[1] = {{-101.5f, 19.6f, zDeck - 17.2f}, {-78.5f, 34.6f, zDeck - 9.0f}, 0.85f, true};
        lay.shadowBoxes[2] = {{-98.0f, 23.6f, zDeck - 25.6f}, {-81.5f, 33.4f, zDeck - 17.0f}, 0.95f, true};
        lay.shadowBoxes[3] = {{-92.5f, 25.8f, zDeck - 47.5f}, {-86.5f, 31.4f, zDeck - 25.4f}, 1.15f, true};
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
        if (!(along1 > along0 + 0.05)) return;
        const float halfLen = static_cast<float>(0.5 * id.lengthM);
        auto inDeckFootprint = [&](double s) noexcept -> bool {
            double xl = 0.0, yl = 0.0, xr = 0.0, yr = 0.0;
            g.angledToShipXY(s, crossCenter - halfWidth, xl, yl);
            g.angledToShipXY(s, crossCenter + halfWidth, xr, yr);
            if (xl < -halfLen + 0.6 || xl > halfLen - 1.2 || xr < -halfLen + 0.6 || xr > halfLen - 1.2) return false;
            float ypL = 0.0f, ysL = 0.0f, ypR = 0.0f, ysR = 0.0f;
            deckEdgesForClass(id, static_cast<float>(xl), ypL, ysL);
            deckEdgesForClass(id, static_cast<float>(xr), ypR, ysR);
            return (yl >= ypL + 0.55 && yl <= ysL - 0.55 && yr >= ypR + 0.55 && yr <= ysR - 0.55);
        };
        // Clip the angled strip cleanly against the actual flight-deck perimeter so ZERO markings overhang into open air!
        double sStart = along0;
        double sEnd = along1;
        if (!inDeckFootprint(sEnd)) {
            if (!inDeckFootprint(sStart)) return;
            double lo = sStart, hi = sEnd;
            for (int it = 0; it < 14; ++it) {
                const double mid = 0.5 * (lo + hi);
                if (inDeckFootprint(mid)) lo = mid; else hi = mid;
            }
            sEnd = lo;
        }
        if (!inDeckFootprint(sStart)) {
            double lo = sStart, hi = sEnd;
            for (int it = 0; it < 14; ++it) {
                const double mid = 0.5 * (lo + hi);
                if (inDeckFootprint(mid)) hi = mid; else lo = mid;
            }
            sStart = hi;
        }
        if (!(sEnd > sStart + 0.15)) return;

        double x00 = 0, y00 = 0, x01 = 0, y01 = 0, x11 = 0, y11 = 0, x10 = 0, y10 = 0;
        g.angledToShipXY(sStart, crossCenter - halfWidth, x00, y00);
        g.angledToShipXY(sStart, crossCenter + halfWidth, x01, y01);
        g.angledToShipXY(sEnd, crossCenter + halfWidth, x11, y11);
        g.angledToShipXY(sEnd, crossCenter - halfWidth, x10, y10);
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

    // True 3-D spherical naval SATCOM radome ball (WSC-6 / PLAN domes) + cylindrical pedestal collar
    void emitRadomeSphere(float cx, float cy, float czCenter, float radius,
                          const vsg::vec4& color, const vsg::vec4& mat, float pedBotZ = 1e6f) {
        constexpr int kRings = 5;
        constexpr int kSegs = 10;
        for (int r = 0; r < kRings; ++r) {
            const float phi0 = -0.5f * kPi + kPi * static_cast<float>(r) / static_cast<float>(kRings);
            const float phi1 = -0.5f * kPi + kPi * static_cast<float>(r + 1) / static_cast<float>(kRings);
            const float z0 = czCenter - radius * std::sin(phi0);
            const float z1 = czCenter - radius * std::sin(phi1);
            const float rr0 = radius * std::cos(phi0);
            const float rr1 = radius * std::cos(phi1);
            for (int s = 0; s < kSegs; ++s) {
                const float a0 = 2.0f * kPi * static_cast<float>(s) / static_cast<float>(kSegs);
                const float a1 = 2.0f * kPi * static_cast<float>(s + 1) / static_cast<float>(kSegs);
                const vsg::vec3 p00(cx + rr0 * std::cos(a0), cy + rr0 * std::sin(a0), z0);
                const vsg::vec3 p01(cx + rr0 * std::cos(a1), cy + rr0 * std::sin(a1), z0);
                const vsg::vec3 p11(cx + rr1 * std::cos(a1), cy + rr1 * std::sin(a1), z1);
                const vsg::vec3 p10(cx + rr1 * std::cos(a0), cy + rr1 * std::sin(a0), z1);
                if (r == 0) {
                    emitTri(vsg::vec3(cx, cy, czCenter + radius), p11, p10, color, withAo(mat, 0.82f));
                } else if (r == kRings - 1) {
                    emitTri(vsg::vec3(cx, cy, czCenter - radius), p00, p01, color, withAo(mat, 1.00f));
                } else {
                    emitQuad(p00, p01, p11, p10, color, withAo(mat, 0.94f));
                }
            }
        }
        if (pedBotZ < 1e5f && pedBotZ > czCenter + radius * 0.55f) {
            emitOctCylinder(cx, cy, radius * 0.58f, radius * 0.72f, czCenter + radius * 0.55f, pedBotZ, 8,
                            vsg::vec4(0.32f, 0.35f, 0.38f, 1.0f), vsg::vec4(kMatSteel, 0.45f, 0.48f, 0.88f));
        }
    }

    // Authentic ski-jump-conforming HOLLOW WHITE OUTLINE bow flight-deck hull numbers (0..9)
    // Matches real Wikimedia Commons overhead & bow photographs of CVN-68, CVN-76, CVN-78, CV-16, CV-17, CV-18!
    void emitConformingDeckHullNumber(const CarrierVisuals::ResolvedCarrierIdentity& id,
                                      const std::string& hullDigits, float centerX, float centerY,
                                      float height, float zLiftM, const vsg::vec4& color, const vsg::vec4& mat) {
        if (hullDigits.empty()) return;
        const std::size_t n = std::min<std::size_t>(hullDigits.size(), 3u);
        const float dw = height * 0.60f;
        const float gap = height * 0.16f;
        const float totalW = dw * static_cast<float>(n) + gap * static_cast<float>(n - 1u);
        const float halfLine = std::clamp(height * 0.022f, 0.18f, 0.34f);
        const float xBase = centerX - height * 0.5f;
        const float yBase = centerY - totalW * 0.5f;

        auto strokePoly = [&](float oy, const std::vector<std::pair<float, float>>& pts) {
            const std::size_t m = pts.size();
            if (m < 3u) return;
            for (std::size_t i = 0; i < m; ++i) {
                const auto& pA = pts[i];
                const auto& pB = pts[(i + 1u) % m];
                const float xa = xBase + pA.second * height;
                const float ya = oy + pA.first * dw;
                const float xb = xBase + pB.second * height;
                const float yb = oy + pB.first * dw;
                const float dx = xb - xa, dy = yb - ya;
                const float len = std::hypot(dx, dy);
                if (len < 0.05f) continue;
                // Slight halfLine endpoint extension closes outer miters cleanly with zero corner notches!
                const float ex = (dx / len) * (halfLine * 0.85f);
                const float ey = (dy / len) * (halfLine * 0.85f);
                emitConformingDeckSeg(id, xa - ex, ya - ey, xb + ex, yb + ey, halfLine, zLiftM, color, mat);
            }
        };

        for (std::size_t i = 0; i < n; ++i) {
            const float oy = yBase + static_cast<float>(i) * (dw + gap);
            switch (hullDigits[i]) {
            case '0':
                strokePoly(oy, {{0.20f, 0.00f}, {0.80f, 0.00f}, {1.00f, 0.16f}, {1.00f, 0.84f},
                                {0.80f, 1.00f}, {0.20f, 1.00f}, {0.00f, 0.84f}, {0.00f, 0.16f}});
                strokePoly(oy, {{0.30f, 0.18f}, {0.70f, 0.18f}, {0.76f, 0.25f}, {0.76f, 0.75f},
                                {0.70f, 0.82f}, {0.30f, 0.82f}, {0.24f, 0.75f}, {0.24f, 0.25f}});
                break;
            case '1':
                strokePoly(oy, {{0.34f, 0.00f}, {0.66f, 0.00f}, {0.66f, 1.00f}, {0.42f, 1.00f},
                                {0.14f, 0.80f}, {0.14f, 0.64f}, {0.34f, 0.76f}});
                break;
            case '2':
                strokePoly(oy, {{0.00f, 0.00f}, {1.00f, 0.00f}, {1.00f, 0.19f}, {0.32f, 0.19f},
                                {1.00f, 0.60f}, {1.00f, 0.86f}, {0.82f, 1.00f}, {0.18f, 1.00f},
                                {0.00f, 0.86f}, {0.00f, 0.68f}, {0.24f, 0.68f}, {0.24f, 0.82f},
                                {0.76f, 0.82f}, {0.76f, 0.64f}, {0.00f, 0.20f}});
                break;
            case '3':
                strokePoly(oy, {{0.16f, 0.00f}, {0.84f, 0.00f}, {1.00f, 0.14f}, {1.00f, 0.42f},
                                {0.86f, 0.50f}, {1.00f, 0.58f}, {1.00f, 0.86f}, {0.84f, 1.00f},
                                {0.16f, 1.00f}, {0.00f, 0.86f}, {0.00f, 0.72f}, {0.24f, 0.72f},
                                {0.24f, 0.82f}, {0.74f, 0.82f}, {0.74f, 0.58f}, {0.38f, 0.58f},
                                {0.38f, 0.42f}, {0.74f, 0.42f}, {0.74f, 0.18f}, {0.24f, 0.18f},
                                {0.24f, 0.28f}, {0.00f, 0.28f}, {0.00f, 0.14f}});
                break;
            case '4':
                strokePoly(oy, {{0.62f, 0.00f}, {0.88f, 0.00f}, {0.88f, 0.24f}, {1.00f, 0.24f},
                                {1.00f, 0.44f}, {0.88f, 0.44f}, {0.88f, 1.00f}, {0.58f, 1.00f},
                                {0.00f, 0.42f}, {0.00f, 0.24f}, {0.62f, 0.24f}});
                strokePoly(oy, {{0.28f, 0.44f}, {0.62f, 0.44f}, {0.62f, 0.76f}});
                break;
            case '5':
                strokePoly(oy, {{0.16f, 0.00f}, {0.84f, 0.00f}, {1.00f, 0.14f}, {1.00f, 0.50f},
                                {0.84f, 0.62f}, {0.26f, 0.62f}, {0.26f, 0.82f}, {0.96f, 0.82f},
                                {0.96f, 1.00f}, {0.02f, 1.00f}, {0.02f, 0.44f}, {0.74f, 0.44f},
                                {0.74f, 0.18f}, {0.24f, 0.18f}, {0.24f, 0.28f}, {0.00f, 0.28f},
                                {0.00f, 0.14f}});
                break;
            case '6':
                strokePoly(oy, {{0.18f, 0.00f}, {0.82f, 0.00f}, {1.00f, 0.14f}, {1.00f, 0.48f},
                                {0.82f, 0.60f}, {0.26f, 0.60f}, {0.26f, 0.82f}, {0.74f, 0.82f},
                                {0.74f, 0.74f}, {1.00f, 0.74f}, {1.00f, 0.86f}, {0.82f, 1.00f},
                                {0.18f, 1.00f}, {0.00f, 0.86f}, {0.00f, 0.14f}});
                strokePoly(oy, {{0.28f, 0.18f}, {0.72f, 0.18f}, {0.76f, 0.23f}, {0.76f, 0.38f},
                                {0.72f, 0.43f}, {0.28f, 0.43f}, {0.24f, 0.38f}, {0.24f, 0.23f}});
                break;
            case '7':
                strokePoly(oy, {{0.16f, 0.00f}, {0.48f, 0.00f}, {1.00f, 0.78f}, {1.00f, 1.00f},
                                {0.00f, 1.00f}, {0.00f, 0.72f}, {0.22f, 0.72f}, {0.22f, 0.80f},
                                {0.68f, 0.80f}});
                break;
            case '8':
                strokePoly(oy, {{0.18f, 0.00f}, {0.82f, 0.00f}, {1.00f, 0.14f}, {1.00f, 0.42f},
                                {0.88f, 0.50f}, {1.00f, 0.58f}, {1.00f, 0.86f}, {0.82f, 1.00f},
                                {0.18f, 1.00f}, {0.00f, 0.86f}, {0.00f, 0.58f}, {0.12f, 0.50f},
                                {0.00f, 0.42f}, {0.00f, 0.14f}});
                strokePoly(oy, {{0.28f, 0.17f}, {0.72f, 0.17f}, {0.76f, 0.22f}, {0.76f, 0.38f},
                                {0.72f, 0.42f}, {0.28f, 0.42f}, {0.24f, 0.38f}, {0.24f, 0.22f}});
                strokePoly(oy, {{0.28f, 0.58f}, {0.72f, 0.58f}, {0.76f, 0.62f}, {0.76f, 0.78f},
                                {0.72f, 0.83f}, {0.28f, 0.83f}, {0.24f, 0.78f}, {0.24f, 0.62f}});
                break;
            case '9':
                strokePoly(oy, {{0.18f, 0.00f}, {0.82f, 0.00f}, {1.00f, 0.14f}, {1.00f, 0.86f},
                                {0.82f, 1.00f}, {0.18f, 1.00f}, {0.00f, 0.86f}, {0.00f, 0.52f},
                                {0.18f, 0.40f}, {0.74f, 0.40f}, {0.74f, 0.18f}, {0.26f, 0.18f},
                                {0.26f, 0.26f}, {0.00f, 0.26f}, {0.00f, 0.14f}});
                strokePoly(oy, {{0.28f, 0.57f}, {0.72f, 0.57f}, {0.76f, 0.62f}, {0.76f, 0.77f},
                                {0.72f, 0.82f}, {0.28f, 0.82f}, {0.24f, 0.77f}, {0.24f, 0.62f}});
                break;
            default:
                break;
            }
        }
    }
};

void emitAllHullNumberPlacements(CarrierMeshBuilder& b,
                                 const CarrierVisuals::ResolvedCarrierIdentity& id,
                                 const IslandLayout& lay,
                                 const vsg::vec4& whiteMark,
                                 const vsg::vec4& markMat) {
    const float zDeck = static_cast<float>(-id.deckHeightMslM);
    const float kLift = 0.0080f;
    // 1. Authentic Hollow-Outline Bow Flight-Deck Hull Number on ALL 6 classes (conforming smoothly over ski-jumps!)
    b.emitConformingDeckHullNumber(id, id.hullNumber, lay.deckNumX, lay.deckNumY, lay.deckNumH, kLift, whiteMark, markMat);

    // 2. Bold White Island Hull Numbers — strictly USN carriers ONLY (CVN-68, CVN-76, CVN-78)!
    //    Verified across ALL real Wikimedia Commons photographs: PLAN carriers (CV-16, CV-17, CV-18) do NOT paint
    //    hull numbers on their island sides — only bow deck hollow outlines + shadowed bow hull-side numerals!
    if (!id.isPlan) {
        float baseH = 9.0f, inY0 = 0.6f, inY1 = 0.5f, inX1 = 1.0f;
        switch (id.visualClass) {
        case CarrierVisualClass::NimitzCvn68:         baseH = 9.6f; inY0 = 0.0f; inY1 = 0.0f; inX1 = 0.0f; break;
        case CarrierVisualClass::NimitzReaganCvn76:   baseH = 9.0f; inY0 = 0.35f; inY1 = 0.25f; inX1 = 0.75f; break;
        case CarrierVisualClass::FordCvn78:
        default:                                      baseH = 9.0f; inY0 = 0.6f; inY1 = 0.5f; inX1 = 1.0f; break;
        }
        const float hFrac = std::clamp(-lay.islandNumZOff / std::max(baseH, 1.0f), 0.0f, 1.0f);
        const float yPortWall = lay.y0 + inY0 * hFrac;
        const float yStbdWall = lay.y1 - inY1 * hFrac;
        const float xFwdWall = lay.x1 - inX1 * hFrac;
        const vsg::vec3 nPort = vsg::normalize(vsg::vec3(0.0f, -baseH, -inY0));
        const vsg::vec3 uPort = vsg::normalize(vsg::vec3(0.0f, inY0, -baseH));
        const vsg::vec3 nStbd = vsg::normalize(vsg::vec3(0.0f, +baseH, -inY1));
        const vsg::vec3 uStbd = vsg::normalize(vsg::vec3(0.0f, -inY1, -baseH));
        b.emitHullNumber(id.hullNumber, vsg::vec3(lay.islandNumX, yPortWall, zDeck + lay.islandNumZOff) + nPort * 0.11f,
                         vsg::vec3(-1.0f, 0.0f, 0.0f), uPort, nPort, lay.islandNumH, whiteMark, markMat);
        b.emitHullNumber(id.hullNumber, vsg::vec3(lay.islandNumX, yStbdWall, zDeck + lay.islandNumZOff) + nStbd * 0.11f,
                         vsg::vec3(1.0f, 0.0f, 0.0f), uStbd, nStbd, lay.islandNumH, whiteMark, markMat);
        const float yMid = 0.5f * (yPortWall + yStbdWall);
        const vsg::vec3 nFwd = vsg::normalize(vsg::vec3(baseH, 0.0f, -inX1));
        const vsg::vec3 uFwd = vsg::normalize(vsg::vec3(-inX1, 0.0f, -baseH));
        b.emitHullNumber(id.hullNumber, vsg::vec3(xFwdWall, yMid, zDeck + lay.islandNumZOff) + nFwd * 0.11f,
                         vsg::vec3(0.0f, -1.0f, 0.0f), uFwd, nFwd, lay.islandNumH * 0.88f, whiteMark, markMat);
    }

    // 3. Large White Drop-Shadowed Bow Hull-Side Numerals — strictly PLAN carriers ONLY (CV-16, CV-17, CV-18)!
    if (id.isPlan) {
        auto cheekPoint = [&](float xSample, float vFrac, bool stbd) noexcept -> vsg::vec3 {
            const HullCrossSection s = computeHullSection(id, xSample);
            const vsg::vec3& pTop = stbd ? s.stbd[4] : s.port[4];
            const vsg::vec3& pBot = stbd ? s.stbd[5] : s.port[5];
            return pTop + (pBot - pTop) * std::clamp(vFrac, 0.0f, 1.0f);
        };

        const float halfLen = static_cast<float>(0.5 * id.lengthM);
        const float xB = std::min(lay.hullBowNumX, halfLen - 34.0f);
        const float dxSample = 3.5f;
        const HullCrossSection sMid = computeHullSection(id, xB);
        const float bandH = std::max(2.6f, sMid.stbd[5].z - sMid.stbd[4].z);
        const float hNum = std::min(lay.hullBowNumH, bandH * 0.78f);
        const vsg::vec4 kShadowCol(0.09f, 0.10f, 0.12f, 1.0f);

        for (const bool stbd : {true, false}) {
            const vsg::vec3 pC = cheekPoint(xB, 0.44f, stbd);
            const vsg::vec3 pXp = cheekPoint(xB + dxSample, 0.44f, stbd);
            const vsg::vec3 pXm = cheekPoint(xB - dxSample, 0.44f, stbd);
            const vsg::vec3 pUp = cheekPoint(xB, 0.12f, stbd);
            const vsg::vec3 pDn = cheekPoint(xB, 0.80f, stbd);

            const vsg::vec3 rawRight = stbd ? (pXp - pXm) : (pXm - pXp);
            const vsg::vec3 rightAxis = vsg::normalize(rawRight);
            const vsg::vec3 rawUp = pUp - pDn;
            vsg::vec3 normal = vsg::normalize(vsg::cross(rightAxis, rawUp));
            if ((stbd && normal.y < 0.0f) || (!stbd && normal.y > 0.0f)) normal = -normal;
            const vsg::vec3 upAxis = vsg::normalize(vsg::cross(normal, rightAxis));

            // Authentic PLAN charcoal drop-shadow offset slightly aft & down behind crisp white numerals
            const vsg::vec3 shadowOff = rightAxis * (stbd ? -0.18f : +0.18f) - upAxis * 0.18f;
            b.emitHullNumber(id.hullNumber, pC + normal * 0.22f + shadowOff, rightAxis, upAxis, normal, hNum, kShadowCol, markMat);
            b.emitHullNumber(id.hullNumber, pC + normal * 0.28f, rightAxis, upAxis, normal, hNum, whiteMark, markMat);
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
    const float kLift = 0.005f;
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
                const vsg::vec3 p0 = jBase - fwd * jLen + rgt * y0 + up * 0.0025f;
                const vsg::vec3 p1 = jBase - fwd * jLen + rgt * y1 + up * 0.0025f;
                const vsg::vec3 p2 = jBase + rgt * y1 + up * 0.0025f;
                const vsg::vec3 p3 = jBase + rgt * y0 + up * 0.0025f;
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
    const float zWater = 0.0f;
    const float zKeel = 11.2f;
    const IslandLayout lay = islandLayoutForClass(id);

    // Class-accurate elevator longitudinal spans (for hull catwalk cutouts + deep open hangar bay caverns)
    struct ElevDef { float x0, x1; bool starboard; };
    std::vector<ElevDef> elevators;
    elevators.reserve(4u);
    switch (id.visualClass) {
    case CarrierVisualClass::NimitzCvn68:
        // Nimitz-class: 4 elevators (2 stbd fwd of island, 1 stbd aft of island, 1 port aft!)
        elevators.push_back({+34.0f,  +58.0f, true});  // Stbd #1 Forward
        elevators.push_back({ +2.0f,  +26.0f, true});  // Stbd #2 Forward of island
        elevators.push_back({-114.0f, -90.0f, true});  // Stbd #3 Aft of island
        elevators.push_back({-118.0f, -94.0f, false}); // Port #4 Aft
        break;
    case CarrierVisualClass::NimitzReaganCvn76:
        // Late-Nimitz (CVN-76/77): 4 elevators matching longer further-aft island
        elevators.push_back({+34.0f,  +58.0f, true});  // Stbd #1 Forward
        elevators.push_back({ +2.0f,  +26.0f, true});  // Stbd #2 Forward of island
        elevators.push_back({-118.0f, -94.0f, true});  // Stbd #3 Aft of island
        elevators.push_back({-118.0f, -94.0f, false}); // Port #4 Aft
        break;
    case CarrierVisualClass::Type001LiaoningCv16:
        // PLAN Type 001 Liaoning: 2 large starboard deck-edge elevators (fwd & aft of long unified island; ZERO port!)
        elevators.push_back({+24.0f,  +48.0f, true});  // Stbd #1 Forward of island
        elevators.push_back({-84.0f,  -60.0f, true});  // Stbd #2 Aft of island
        break;
    case CarrierVisualClass::Type002ShandongCv17:
        // PLAN Type 002 Shandong: 2 large starboard deck-edge elevators (fwd & aft of compact island; ZERO port!)
        elevators.push_back({+18.0f,  +44.0f, true});  // Stbd #1 Forward of island
        elevators.push_back({-80.0f,  -56.0f, true});  // Stbd #2 Aft of island
        break;
    case CarrierVisualClass::Type003FujianCv18:
        // PLAN Type 003 Fujian: 2 huge starboard deck-edge elevators (fwd & aft of stealth island; ZERO port!)
        elevators.push_back({ +4.0f,  +32.0f, true});  // Stbd #1 Forward of island
        elevators.push_back({-106.0f, -78.0f, true});  // Stbd #2 Aft of island
        break;
    case CarrierVisualClass::FordCvn78:
    default:
        // USN Ford-class: 3 elevators (2 stbd fwd of far-aft island, 1 port aft; ZERO stbd aft!)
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
    // 1. 1:1 Watertight Multi-Station Sculpted Naval Hull, Curved Ski-Jump & Catwalks
    //    (Manifold 9-tier cross-section loft + exact stepped angled-deck knees + clipper bow stem)
    // ------------------------------------------------------------------------
    const vsg::vec4 kBootBlack(0.048f, 0.052f, 0.058f, 1.0f);
    const vsg::vec4 mBootBlack(kMatHull, 0.08f, 0.34f, 0.92f);

    std::vector<float> xStations;
    auto pushUniqueX = [&](float xv) {
        if (xv >= -halfLen - 1e-3f && xv <= halfLen + 1e-3f) xStations.push_back(std::clamp(xv, -halfLen, halfLen));
    };
    if (id.isStobar) {
        const float xRamp = static_cast<float>(id.skiJumpStartXM);
        for (float xp : {-halfLen, -halfLen + 10.0f, -112.0f, -108.0f, -90.0f, -72.0f, -45.0f, -15.0f,
                         +15.0f, +36.0f, +46.0f, +54.0f, +62.0f, +70.0f, +80.0f, xRamp - 8.0f, xRamp}) {
            pushUniqueX(xp);
        }
        constexpr int kRampSegs = 16;
        for (int s = 1; s <= kRampSegs; ++s) {
            const float f = static_cast<float>(s) / static_cast<float>(kRampSegs);
            pushUniqueX(xRamp + f * (halfLen - xRamp));
        }
    } else {
        for (float xp : {-halfLen, -halfLen + 10.0f, -130.0f, -125.0f, -116.0f, -115.0f, -112.0f, -92.0f,
                         -74.0f, -72.0f, -45.0f, -15.0f, +15.0f, +42.0f, +48.0f, +52.0f, +58.0f, +62.0f,
                         +68.0f, +74.0f, +76.0f, +80.0f, +82.0f, +88.0f, +96.0f, +102.0f,
                         halfLen - 44.0f, halfLen - 32.0f, halfLen - 20.0f, halfLen - 10.0f, halfLen - 4.0f, halfLen}) {
            pushUniqueX(xp);
        }
    }
    for (const auto& e : elevators) {
        pushUniqueX(e.x0);
        pushUniqueX(e.x1);
    }
    std::sort(xStations.begin(), xStations.end());
    {
        std::vector<float> cleanX;
        cleanX.reserve(xStations.size());
        for (float xv : xStations) {
            if (cleanX.empty() || (xv - cleanX.back()) > 0.35f) {
                cleanX.push_back(xv);
            }
        }
        if (!cleanX.empty() && std::abs(cleanX.back() - halfLen) > 0.05f) cleanX.push_back(halfLen);
        xStations.swap(cleanX);
    }

    auto inElevatorSpanStrict = [&](float xm, bool starboard) noexcept -> bool {
        for (const auto& e : elevators) {
            if (e.starboard == starboard && xm > e.x0 + 0.15f && xm < e.x1 - 0.15f) return true;
        }
        return false;
    };

    std::vector<HullCrossSection> hullSecs;
    hullSecs.reserve(xStations.size());
    for (float xs : xStations) {
        hullSecs.push_back(computeHullSection(id, xs));
    }

    // Per-tier color & PBR material (0->1 coaming, 1->2 catwalk deck, 2->3 gallery lip,
    // 3->4 upper concave sponson, 4->5 lower armored hull flare, 5->6 waterline freeboard,
    // 6->7 authentic black anti-fouling boot-topping stripe, 7->8 oxide-red lower hull)
    const std::array<vsg::vec4, 8> tierCols = {
        kHullHaze, kCatwalkSteel, kHullHaze, kHullSponson, kHullHaze, kHullHaze, kBootBlack, kBootRed
    };
    const std::array<vsg::vec4, 8> tierMats = {
        mHull, mDarkSteel, mHull, mSponson, mHull, mHull, mBootBlack, mBoot
    };

    for (std::size_t i = 0; i + 1 < xStations.size(); ++i) {
        const float x0 = xStations[i], x1 = xStations[i + 1];
        const float xm = 0.5f * (x0 + x1);
        const HullCrossSection& s0 = hullSecs[i];
        const HullCrossSection& s1 = hullSecs[i + 1];

        // Smooth analytical ramp normal for curved STOBAR ski-jump (pure -z on flat deck, tilted aft -x on ramp)
        const float slp = static_cast<float>(skiJumpSlopeRadAtX(id, 0.5 * (x0 + x1)));
        const vsg::vec3 deckNrm(-std::sin(slp), 0.0f, -std::cos(slp));

        // Flight deck top surface (exact physics elevation + curved ski-jump ramp)
        b.emitQuadExplicitNormal(s0.port[0], s0.stbd[0], s1.stbd[0], s1.port[0], deckNrm, kDeckNonskid, mDeck);

        // Watertight loft connecting all 8 hull side tiers on starboard & port
        // Carve true 3-D open hangar bay cutouts through sponson tiers 2..4 inside each aircraft elevator span!
        const bool cutStbd = inElevatorSpanStrict(xm, true);
        const bool cutPort = inElevatorSpanStrict(xm, false);
        for (std::size_t t = 0; t + 1 < HullCrossSection::kTiers; ++t) {
            if (t == 1u) {
                b.emitQuadExplicitNormal(s0.stbd[1], s0.stbd[2], s1.stbd[2], s1.stbd[1], deckNrm, tierCols[t], tierMats[t]);
                b.emitQuadExplicitNormal(s0.port[2], s0.port[1], s1.port[1], s1.port[2], deckNrm, tierCols[t], tierMats[t]);
            } else {
                const bool isHangarBand = (t == 2u || t == 3u || t == 4u);
                if (!(cutStbd && isHangarBand)) {
                    b.emitQuad(s1.stbd[t], s0.stbd[t], s0.stbd[t + 1], s1.stbd[t + 1], tierCols[t], tierMats[t]);
                }
                if (!(cutPort && isHangarBand)) {
                    b.emitQuad(s0.port[t], s1.port[t], s1.port[t + 1], s0.port[t + 1], tierCols[t], tierMats[t]);
                }
            }
        }

        // Flat bottom keel plate closing the underwater hull 100% watertight
        b.emitQuadExplicitNormal(s0.port[8], s1.port[8], s1.stbd[8], s0.stbd[8],
                                 vsg::vec3(0.0f, 0.0f, 1.0f), kBootRed, mBoot);

        // Outward-angled flight-deck safety-net walkways along non-elevator perimeter
        if (xm > -halfLen + 8.0f && xm < halfLen - 10.0f) {
            const float netOut = 1.48f;
            const float netDrop = 0.46f;
            if (!inElevatorBay(xm, true)) {
                const vsg::vec3 a0 = s0.stbd[2] + vsg::vec3(0.0f, 0.0f, -0.10f);
                const vsg::vec3 b0 = s0.stbd[2] + vsg::vec3(0.0f, netOut, netDrop);
                const vsg::vec3 b1 = s1.stbd[2] + vsg::vec3(0.0f, netOut, netDrop);
                const vsg::vec3 a1 = s1.stbd[2] + vsg::vec3(0.0f, 0.0f, -0.10f);
                b.emitQuad(a0, b0, b1, a1, kNetSteel, mDarkSteel);
                b.emitQuad(b1 + vsg::vec3(0.0f, 0.0f, -0.16f), b0 + vsg::vec3(0.0f, 0.0f, -0.16f),
                           b0 + vsg::vec3(0.0f, 0.0f, 0.04f), b1 + vsg::vec3(0.0f, 0.0f, 0.04f),
                           kSteelBright, mSteel);
            }
            if (!inElevatorBay(xm, false)) {
                const vsg::vec3 b0 = s0.port[2] + vsg::vec3(0.0f, -netOut, netDrop);
                const vsg::vec3 a0 = s0.port[2] + vsg::vec3(0.0f, 0.0f, -0.10f);
                const vsg::vec3 a1 = s1.port[2] + vsg::vec3(0.0f, 0.0f, -0.10f);
                const vsg::vec3 b1 = s1.port[2] + vsg::vec3(0.0f, -netOut, netDrop);
                b.emitQuad(b0, a0, a1, b1, kNetSteel, mDarkSteel);
                b.emitQuad(b0 + vsg::vec3(0.0f, 0.0f, -0.16f), b1 + vsg::vec3(0.0f, 0.0f, -0.16f),
                           b1 + vsg::vec3(0.0f, 0.0f, 0.04f), b0 + vsg::vec3(0.0f, 0.0f, 0.04f),
                           kSteelBright, mSteel);
            }
        }
    }

    // Watertight 9-tier Stern Transom Cap + Authentic Overhanging Ramp Girders, Recessed Open Fantail & Boat Bays
    {
        const HullCrossSection& aft = hullSecs.front();
        const std::array<vsg::vec4, 8> aftCols = {
            kHullHaze, kHullHaze, kHullHaze, kHullSponson, kHullHaze, kHullHaze, kBootBlack, kBootRed
        };
        const std::array<vsg::vec4, 8> aftMats = {
            mHull, mHull, mHull, mSponson, mHull, mHull, mBootBlack, mBoot
        };
        // Exact shared-vertex closure across every single tier (zero corner holes from any angle!)
        for (std::size_t t = 0; t + 1 < HullCrossSection::kTiers; ++t) {
            b.emitQuad(aft.stbd[t], aft.port[t], aft.port[t + 1], aft.stbd[t + 1], aftCols[t], aftMats[t]);
        }

        // Authentic overhanging flight-deck stern ramp framing: longitudinal Haze-Gray structural steel I-beam
        // ribs under the stern round-down supporting the landing threshold back into the raked transom bulkhead
        const float zRampUnder = aft.stbd[2].z;
        const float zRampRibBot = aft.stbd[3].z + 0.6f;
        const float xRampFront = aft.stbd[4].x + 0.6f;
        const float xRampLip = aft.stbd[2].x + 0.25f;
        for (float ry = -20.0f; ry <= 20.0f; ry += 5.0f) {
            b.emitFrustum(xRampLip, xRampFront, ry - 0.24f, ry + 0.24f, zRampUnder,
                          xRampFront - 1.6f, xRampFront, ry - 0.24f, ry + 0.24f, zRampRibBot,
                          kHullSponson, mSponson);
        }
        // Transverse stiffening girder spanning beneath the stern overhang
        b.emitBox(xRampLip + 1.2f, xRampLip + 2.0f, aft.port[3].y + 1.2f, aft.stbd[3].y - 1.2f,
                  zRampUnder, zRampUnder + 1.45f, kHullSponson, mSponson);

        // 01-Level Stern Recessed Gallery Walkway under the ramp overhang (authentic USN/PLAN multi-deck transom!)
        const float zGalDeck = aft.stbd[3].z + 1.4f;
        const float xGalBack = aft.stbd[4].x + 0.2f;
        const float galHalfW = std::min(15.5f, aft.stbd[4].y - 1.5f);
        b.emitBox(xGalBack - 2.2f, xGalBack + 0.8f, -galHalfW, galHalfW, zGalDeck, zGalDeck + 0.42f, kCatwalkSteel, mDarkSteel);
        b.emitBox(xGalBack - 2.25f, xGalBack - 2.02f, -galHalfW, galHalfW, zGalDeck - 1.05f, zGalDeck - 0.92f, kSteelBright, mSteel);
        b.emitBox(xGalBack - 2.25f, xGalBack - 2.02f, -galHalfW, galHalfW, zGalDeck - 0.52f, zGalDeck - 0.42f, kSteelBright, mSteel);
        for (float sy = -galHalfW; sy <= galHalfW + 0.1f; sy += 3.1f) {
            b.emitBox(xGalBack - 2.24f, xGalBack - 2.04f, sy - 0.08f, sy + 0.08f, zGalDeck - 1.05f, zGalDeck, kSteelBright, mSteel);
        }
        // Row of 5 dark recessed stern transom hull ports/hawseholes (USN) OR authentic PLAN stern openings + vertical alignment stripe!
        if (id.isPlan) {
            // PLAN Type 001/002/003 stern (verified on ref_cv16: Stern/Island): wide recessed twin dark stern utility ports
            // flanking the iconic VERTICAL YELLOW-AND-BLACK CENTERLINE ALIGNMENT STRIPE down the stern transom!
            for (float py : {-10.5f, -5.2f, +5.2f, +10.5f}) {
                if (std::abs(py) < galHalfW - 0.8f) {
                    b.emitBox(xGalBack - 0.55f, xGalBack + 0.35f, py - 1.55f, py + 1.55f,
                              zGalDeck - 2.25f, zGalDeck - 0.35f, kHangarVoid, mHangar);
                }
            }
            // Iconic vertical yellow/black centerline stern alignment band (from stern ramp down to waterline!)
            const int stripeSegs = id.isStobar ? 8 : 5;
            const float zTopS = aft.stbd[2].z + 0.2f;
            const float zBotS = aft.stbd[6].z - 0.3f;
            for (int ss = 0; ss < stripeSegs; ++ss) {
                const float f0 = static_cast<float>(ss) / static_cast<float>(stripeSegs);
                const float f1 = static_cast<float>(ss + 1) / static_cast<float>(stripeSegs);
                const float za = zTopS + f0 * (zBotS - zTopS);
                const float zb = zTopS + f1 * (zBotS - zTopS);
                const float xA = aft.stbd[2].x + f0 * (aft.stbd[6].x - aft.stbd[2].x) - 0.18f;
                const float xB = aft.stbd[2].x + f1 * (aft.stbd[6].x - aft.stbd[2].x) - 0.18f;
                const vsg::vec4 sc = (ss & 1) ? kDarkStripe : kYellowMark;
                b.emitQuad(vsg::vec3(xA, -0.78f, za), vsg::vec3(xA, +0.78f, za),
                           vsg::vec3(xB, +0.78f, zb), vsg::vec3(xB, -0.78f, zb), sc, mMark);
            }
        } else {
            for (float py : {-11.0f, -5.5f, 0.0f, 5.5f, 11.0f}) {
                if (std::abs(py) < galHalfW - 0.8f) {
                    b.emitBox(xGalBack - 0.45f, xGalBack + 0.35f, py - 1.25f, py + 1.25f,
                              zGalDeck - 2.45f, zGalDeck - 0.55f, kHangarVoid, mHangar);
                }
            }
        }

        // Recessed Open Fantail Mooring Deck with dark nonskid plating, stanchion railing & mooring bollards
        const float zFantail = aft.stbd[5].z + 0.4f;
        const float xTransomAtFantail = aft.stbd[5].x;
        const float fantailHalfW = std::min(12.8f, aft.stbd[5].y - 1.8f);
        b.emitBox(xTransomAtFantail - 2.8f, xTransomAtFantail + 1.0f, -fantailHalfW, fantailHalfW,
                  zFantail, zFantail + 0.72f, kCatwalkSteel, mDarkSteel);
        b.emitBox(xTransomAtFantail - 2.85f, xTransomAtFantail - 2.52f, -fantailHalfW, fantailHalfW,
                  zFantail - 0.52f, zFantail, kHullHaze, mHull);
        b.emitBox(xTransomAtFantail - 2.82f, xTransomAtFantail - 2.62f, -fantailHalfW, fantailHalfW,
                  zFantail - 1.10f, zFantail - 0.98f, kSteelBright, mSteel);
        for (float sy = -fantailHalfW; sy <= fantailHalfW + 0.1f; sy += 3.05f) {
            b.emitBox(xTransomAtFantail - 2.80f, xTransomAtFantail - 2.64f, sy - 0.07f, sy + 0.07f, zFantail - 1.10f, zFantail - 0.50f, kSteelBright, mSteel);
        }
        b.emitBox(xTransomAtFantail - 0.52f, xTransomAtFantail + 0.55f, -6.4f, 6.4f,
                  zFantail - 3.45f, zFantail, kHangarVoid, mHangar);
        b.emitBox(xTransomAtFantail - 0.72f, xTransomAtFantail - 0.42f, -6.7f, 6.7f,
                  zFantail - 3.82f, zFantail - 3.40f, kHullHaze, mHull);
        for (float by : {-9.5f, -4.8f, 4.8f, 9.5f}) {
            b.emitOctCylinder(xTransomAtFantail - 1.85f, by, 0.24f, 0.28f, zFantail - 0.72f, zFantail, 6, kCatwalkSteel, mDarkSteel);
        }
        // Twin oxide-red semi-balanced underwater rudders + 4 propeller shaft bossings tucked beneath stern run
        for (float ry : {-4.4f, +4.4f}) {
            b.emitFrustum(aft.stbd[8].x + 2.0f, aft.stbd[8].x + 7.5f, ry - 0.35f, ry + 0.35f, zWater + 2.8f,
                          aft.stbd[8].x + 2.8f, aft.stbd[8].x + 7.0f, ry - 0.22f, ry + 0.22f, zKeel - 1.2f,
                          kBootRed, mBoot);
        }
        for (float py : {-7.6f, -3.2f, +3.2f, +7.6f}) {
            b.emitRod(vsg::vec3(aft.stbd[8].x + 14.0f, py * 0.9f, zKeel - 2.4f),
                      vsg::vec3(aft.stbd[8].x + 3.5f, py, zKeel - 1.4f), 0.32f, kBootRed, mBoot);
        }

        // Authentic recessed side boat-pocket / accommodation alcoves on aft freeboard with white RHIB launches tucked inside!
        const float xBoat = -halfLen + 48.0f;
        const HullCrossSection sBoat = computeHullSection(id, xBoat);
        for (const bool stbd : {true, false}) {
            const float sign = stbd ? 1.0f : -1.0f;
            const float yWall = stbd ? sBoat.stbd[5].y : sBoat.port[5].y;
            const float zTopB = sBoat.stbd[4].z + 0.8f;
            const float zBotB = sBoat.stbd[5].z + 0.6f;
            b.emitBox(xBoat - 7.5f, xBoat + 7.5f,
                      std::min(yWall - sign * 0.65f, yWall + sign * 0.16f),
                      std::max(yWall - sign * 0.65f, yWall + sign * 0.16f),
                      zTopB, zBotB, kHangarVoid, mHangar);
            b.emitBox(xBoat - 7.8f, xBoat + 7.8f,
                      std::min(yWall - sign * 0.25f, yWall + sign * 0.45f),
                      std::max(yWall - sign * 0.25f, yWall + sign * 0.45f),
                      zTopB - 0.45f, zTopB + 0.10f, kHullHaze, mHull);
            // White naval ship's RHIB / motor whaleboat visible inside the recessed alcove!
            b.emitFrustum(xBoat - 4.2f, xBoat + 4.2f,
                          std::min(yWall - sign * 0.25f, yWall + sign * 0.22f),
                          std::max(yWall - sign * 0.25f, yWall + sign * 0.22f), zBotB - 1.45f,
                          xBoat - 3.6f, xBoat + 3.6f,
                          std::min(yWall - sign * 0.25f, yWall + sign * 0.18f),
                          std::max(yWall - sign * 0.25f, yWall + sign * 0.18f), zBotB - 0.25f,
                          kRadomeWhite, mRadome);
        }

        // Authentic Outward-Tilted Deck-Edge HF Whip Antennas (visible in EVERY real photo of all 6 carriers!)
        for (float xa = -halfLen + 14.0f; xa <= halfLen - 18.0f; xa += 26.0f) {
            const HullCrossSection sAnt = computeHullSection(id, xa);
            for (const bool stbd : {true, false}) {
                if (inElevatorBay(xa, stbd)) continue;
                if (stbd && xa >= lay.x0 - 4.0f && xa <= lay.x1 + 4.0f) continue;
                const float sgn = stbd ? 1.0f : -1.0f;
                const vsg::vec3 baseP = stbd ? sAnt.stbd[2] : sAnt.port[2];
                const vsg::vec3 tipP = baseP + vsg::vec3(0.0f, sgn * 9.2f, +1.85f);
                b.emitRod(baseP, tipP, 0.065f, kSteelBright, mSteel);
            }
        }

        // Watertight 9-tier Clipper Bow Cap with sleek center cutwater stem ridge + class-authentic bulbous bow
        const HullCrossSection& fwd = hullSecs.back();
        const std::array<vsg::vec4, 8> bowCols = {
            kHullHaze, kHullHaze, kHullHaze, kHullHaze, kHullHaze, kHullHaze, kBootBlack, kBootRed
        };
        const std::array<vsg::vec4, 8> bowMats = {
            mHull, mHull, mHull, mHull, mHull, mHull, mBootBlack, mBoot
        };
        constexpr std::array<float, HullCrossSection::kTiers> kStemProw = {
            0.0f, 0.20f, 0.35f, 0.90f, 1.50f, 1.85f, 2.05f, 1.95f, 1.40f
        };
        for (std::size_t t = 0; t + 1 < HullCrossSection::kTiers; ++t) {
            const vsg::vec3 cTop(fwd.stbd[t].x + kStemProw[t], 0.0f, fwd.stbd[t].z);
            const vsg::vec3 cBot(fwd.stbd[t + 1].x + kStemProw[t + 1], 0.0f, fwd.stbd[t + 1].z);
            b.emitQuad(fwd.port[t], cTop, cBot, fwd.port[t + 1], bowCols[t], bowMats[t]);
            b.emitQuad(cTop, fwd.stbd[t], fwd.stbd[t + 1], cBot, bowCols[t], bowMats[t]);
        }

        // Authentic flush-inset bow anchor hawsepipe pockets & stowed stockless anchors on flared bow cheeks
        const float xAnch = halfLen - 20.5f;
        const HullCrossSection sAnch = computeHullSection(id, xAnch);
        for (const bool stbd : {true, false}) {
            const float sign = stbd ? 1.0f : -1.0f;
            const vsg::vec3& pA = stbd ? sAnch.stbd[5] : sAnch.port[5];
            b.emitBox(pA.x - 0.95f, pA.x + 0.95f,
                      std::min(pA.y - sign * 0.25f, pA.y + sign * 0.08f),
                      std::max(pA.y - sign * 0.25f, pA.y + sign * 0.08f),
                      pA.z - 1.20f, pA.z + 1.15f, kDarkStripe, mDarkSteel);
            b.emitFrustum(pA.x - 0.45f, pA.x + 0.45f,
                          std::min(pA.y + sign * 0.02f, pA.y + sign * 0.20f),
                          std::max(pA.y + sign * 0.02f, pA.y + sign * 0.20f), pA.z - 0.80f,
                          pA.x - 0.78f, pA.x + 0.78f,
                          std::min(pA.y + sign * 0.02f, pA.y + sign * 0.22f),
                          std::max(pA.y + sign * 0.02f, pA.y + sign * 0.22f), pA.z + 0.92f,
                          kCatwalkSteel, mSteel);
        }
        // USS Ronald Reagan (CVN-76) & George H.W. Bush (CVN-77) iconic triple central upper bow hawseholes
        if (id.visualClass == CarrierVisualClass::NimitzReaganCvn76) {
            const float xStemH = fwd.stbd[3].x + 0.65f;
            const float zStemH = fwd.stbd[3].z - 0.35f;
            for (float hy : {-2.6f, 0.0f, +2.6f}) {
                b.emitBox(xStemH - 0.35f, xStemH + 0.22f, hy - 0.42f, hy + 0.42f,
                          zStemH - 0.50f, zStemH + 0.50f, kDarkStripe, mDarkSteel);
            }
        }

        // Submerged hydrodynamic bulbous bow on modern classes (CVN-76/77/78 & PLAN CV-16/17/18);
        // CVN-68 retains its authentic traditional un-bulbed clipper forefoot.
        if (id.visualClass != CarrierVisualClass::NimitzCvn68) {
            const float bulbTipX = (id.visualClass == CarrierVisualClass::NimitzReaganCvn76 ||
                                    id.visualClass == CarrierVisualClass::FordCvn78)
                                       ? (halfLen + 5.8f)
                                       : (halfLen + 4.8f);
            const float xStemSub = fwd.stbd[7].x;
            b.emitFrustum(xStemSub - 1.0f, bulbTipX, -2.5f, 2.5f, zWater + 1.6f,
                          xStemSub - 2.5f, bulbTipX - 1.4f, -3.1f, 3.1f, zKeel - 1.6f, kBootRed, mBoot);
        }
    }

    // ------------------------------------------------------------------------
    // 2. Class-Accurate Deck-Edge Aircraft Elevators + Ribbed Steel Hangar Doors
    // ------------------------------------------------------------------------
    for (const auto& e : elevators) {
        const float xm = 0.5f * (e.x0 + e.x1);
        const HullCrossSection sEl = computeHullSection(id, xm);
        const float edgeY = e.starboard ? sEl.stbd[0].y : sEl.port[0].y;
        const float outSign = e.starboard ? 1.0f : -1.0f;
        const float yIn = edgeY - outSign * 14.5f;
        const float yOut = edgeY + outSign * 2.2f;
        const float yLo = std::min(yIn, yOut);
        const float yHi = std::max(yIn, yOut);

        // Heavy steel deck-edge elevator platform sitting flush with flight deck
        b.emitBox(e.x0, e.x1, std::min(edgeY, yOut), std::max(edgeY, yOut), zDeck - 0.002f, zDeck + 2.1f, kCatwalkSteel, mSteel);
        // Outboard folding safety stanchion lip along elevator edge
        b.emitBox(e.x0 + 0.5f, e.x1 - 0.5f,
                  std::min(yOut - outSign * 0.25f, yOut + outSign * 0.15f),
                  std::max(yOut - outSign * 0.25f, yOut + outSign * 0.15f),
                  zDeck - 0.45f, zDeck, kSteelBright, mSteel);

        const HullCrossSection sE0 = computeHullSection(id, e.x0);
        const HullCrossSection sE1 = computeHullSection(id, e.x1);
        const auto& c0 = e.starboard ? sE0.stbd : sE0.port;
        const auto& c1 = e.starboard ? sE1.stbd : sE1.port;
        const float hY = e.starboard ? sEl.stbd[5].y : sEl.port[5].y;
        const float yBack = hY - outSign * 6.0f;
        const float zCavTop = c0[2].z;
        const float zCavBot = c0[5].z;

        // TRUE 3-D WATERTIGHT 6-METER-DEEP RECESSED OPEN HANGAR BAY CAVERN carved cleanly into the hull sponson!
        // Directly matches ref_cvn68 (Port Stern), ref_cvn76 (Stbd Profile), and ref_cvn78 (Stbd 3/4)!
        // 1) Deep recessed pitch-black rear hangar bulkhead wall at yBack
        b.emitQuad(vsg::vec3(e.x0, yBack, zCavTop), vsg::vec3(e.x1, yBack, zCavTop),
                   vsg::vec3(e.x1, yBack, zCavBot), vsg::vec3(e.x0, yBack, zCavBot), kHangarVoid, mHangar);
        // 2) Hangar ceiling under the flight-deck / elevator overhang (tier 2 -> yBack)
        b.emitQuad(vsg::vec3(e.x0, yBack, zCavTop), c0[2], c1[2], vsg::vec3(e.x1, yBack, zCavTop), kHangarVoid, mHangar);
        // 3) Dark steel hangar deck floor sill (tier 5 -> yBack)
        b.emitQuad(vsg::vec3(e.x0, yBack, zCavBot), vsg::vec3(e.x1, yBack, zCavBot), c1[5], c0[5], kCatwalkSteel, mDarkSteel);
        // 4) Watertight forward (e.x1) and aft (e.x0) recessed cavern side bulkheads closing tiers 2..5 seamlessly!
        for (std::size_t t = 2u; t < 5u; ++t) {
            const vsg::vec3 in0A(e.x0, yBack, c0[t].z),     in0B(e.x0, yBack, c0[t + 1].z);
            const vsg::vec3 in1A(e.x1, yBack, c1[t].z),     in1B(e.x1, yBack, c1[t + 1].z);
            b.emitQuad(c0[t], in0A, in0B, c0[t + 1], kHullSponson, mSponson);
            b.emitQuad(in1A, c1[t], c1[t + 1], in1B, kHullSponson, mSponson);
        }
        // 5) Cantilevered heavy steel elevator underside trusses & guide piers anchored from outer lip to hull floor
        for (float sx : {e.x0 + 1.0f, e.x1 - 1.0f}) {
            b.emitRod(vsg::vec3(sx, edgeY - outSign * 0.4f, zDeck + 2.05f),
                      vsg::vec3(sx, hY + outSign * 0.1f, zCavBot - 0.3f),
                      0.52f, kHullSponson, mDarkSteel);
            b.emitRod(vsg::vec3(sx, edgeY - outSign * 4.8f, zDeck + 2.05f),
                      vsg::vec3(sx, hY + outSign * 0.1f, zCavTop + 3.2f),
                      0.36f, kHullSponson, mDarkSteel);
            b.emitBox(sx - 0.85f, sx + 0.85f,
                      std::min(hY - outSign * 0.6f, hY + outSign * 0.95f),
                      std::max(hY - outSign * 0.6f, hY + outSign * 0.95f),
                      zCavTop, zCavBot, kHullSponson, mSponson);
        }
        // 6) Overhead steel lintel beam + partially retracted sliding blast doors leaving ~75% wide-open dark cavern!
        b.emitBox(e.x0 + 0.4f, e.x1 - 0.4f,
                  std::min(hY - outSign * 0.6f, hY + outSign * 1.15f),
                  std::max(hY - outSign * 0.6f, hY + outSign * 1.15f),
                  zCavTop + 0.1f, zCavTop + 1.85f, kHullHaze, mHull);
        const float jambW = (e.x1 - e.x0) * 0.11f;
        b.emitBox(e.x0 + 1.8f, e.x0 + 1.8f + jambW,
                  std::min(hY - outSign * 0.9f, hY - outSign * 0.3f),
                  std::max(hY - outSign * 0.9f, hY - outSign * 0.3f),
                  zCavTop + 1.8f, zCavBot - 0.1f, kHullSponson, mHull);
        b.emitBox(e.x1 - 1.8f - jambW, e.x1 - 1.8f,
                  std::min(hY - outSign * 0.9f, hY - outSign * 0.3f),
                  std::max(hY - outSign * 0.9f, hY - outSign * 0.3f),
                  zCavTop + 1.8f, zCavBot - 0.1f, kHullSponson, mHull);

        // Flush painted elevator hazard stripes (5 mm lift so aircraft tires never clip)
        const float zM = zDeck - 0.005f;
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

    // Helper for canted phased-array AESA/DBR radar panels (AN/SPY-4, AN/SPY-3, Type 346, Type 346A, Type 003 dual-band)
    auto emitAesaPanel = [&](float cx, float cy, float cz, float nx, float ny, float hw, float hh, bool bezel) {
        const float len = std::hypot(nx, ny);
        const vsg::vec3 nUnit = vsg::normalize(vsg::vec3(nx / len, ny / len, -0.14f));
        const vsg::vec3 r(-nUnit.y, nUnit.x, 0.0f);
        const vsg::vec3 u = vsg::normalize(vsg::cross(nUnit, r));
        const vsg::vec3 c(cx, cy, cz);
        // Solid 3-D mounting plinth + dark bezel so canted phased-array faces stand cleanly proud of sloped bulkheads
        const float bhW = hw + (bezel ? 0.34f : 0.20f);
        const float bhH = hh + (bezel ? 0.34f : 0.20f);
        const vsg::vec3 cb = c - nUnit * 0.90f;
        const vsg::vec3 cf = c + nUnit * 0.24f;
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

    // Helper: authentic 4-leg open steel naval lattice mast with diagonal X-bracing & intermediate radar platforms
    auto emitLatticeMast = [&](float xC, float yC, float rxBot, float ryBot, float rxTop, float ryTop,
                               float zBot, float zTop, int tiers) {
        auto corner = [&](float t, int idx) -> vsg::vec3 {
            const float rx = rxBot + (rxTop - rxBot) * t;
            const float ry = ryBot + (ryTop - ryBot) * t;
            const float sx = (idx == 0 || idx == 3) ? -1.0f : 1.0f;
            const float sy = (idx < 2) ? -1.0f : 1.0f;
            return vsg::vec3(xC + sx * rx, yC + sy * ry, zBot + (zTop - zBot) * t);
        };
        for (int c = 0; c < 4; ++c) {
            b.emitRod(corner(0.0f, c), corner(1.0f, c), 0.22f, kMastGrey, mSteel);
        }
        for (int k = 0; k < tiers; ++k) {
            const float t0 = static_cast<float>(k) / static_cast<float>(tiers);
            const float t1 = static_cast<float>(k + 1) / static_cast<float>(tiers);
            for (int c = 0; c < 4; ++c) {
                const int cn = (c + 1) & 3;
                const vsg::vec3 a0 = corner(t0, c), b0 = corner(t0, cn);
                const vsg::vec3 a1 = corner(t1, c), b1 = corner(t1, cn);
                b.emitRod(a1, b1, 0.13f, kMastGrey, mSteel);
                b.emitRod(a0, b1, 0.10f, kMastGrey, mSteel);
                b.emitRod(b0, a1, 0.10f, kMastGrey, mSteel);
            }
            if (k == tiers / 2 || k == tiers - 1) {
                const float rx = rxBot + (rxTop - rxBot) * t1 + 0.55f;
                const float ry = ryBot + (ryTop - ryBot) * t1 + 0.55f;
                const float zp = zBot + (zTop - zBot) * t1;
                b.emitBox(xC - rx, xC + rx, yC - ry, yC + ry, zp, zp + 0.35f, kCatwalkSteel, mDarkSteel);
            }
        }
        // Central vertical waveguide/conduit trunk inside lattice
        b.emitOctCylinder(xC, yC, 0.32f, 0.48f, zTop, zBot, 6, kCatwalkSteel, mDarkSteel);
    };

    // Helper: authentic aft island exterior service detail (fire-party/utility bay, louvers, balcony + vertical ladder)
    auto emitAftIslandDetail = [&](float xBack, float y0, float y1, float zBaseTop, float zBaseBot) {
        const float ym = 0.5f * (y0 + y1);
        const float spanY = std::max(2.5f, (y1 - y0) * 0.34f);
        // Flight-deck level recessed dark fire-party / deck-tractor bay door
        b.emitBox(xBack - 0.24f, xBack + 0.40f, ym - spanY * 0.65f, ym + spanY * 0.65f,
                  zBaseBot - 4.1f, zBaseBot - 0.10f, kHangarVoid, mHangar);
        b.emitBox(xBack - 0.38f, xBack - 0.10f, ym - spanY * 0.72f, ym + spanY * 0.72f,
                  zBaseBot - 4.45f, zBaseBot - 4.05f, kHullHaze, mHull);
        // Exterior steel mid-level catwalk balcony + stanchion handrail across aft wall
        const float zWalk = 0.5f * (zBaseTop + zBaseBot) - 0.4f;
        b.emitBox(xBack - 1.55f, xBack + 0.25f, y0 + 0.8f, y1 - 0.8f, zWalk, zWalk + 0.32f, kCatwalkSteel, mDarkSteel);
        b.emitBox(xBack - 1.55f, xBack - 1.38f, y0 + 0.8f, y1 - 0.8f, zWalk - 1.05f, zWalk - 0.92f, kSteelBright, mSteel);
        for (float sy = y0 + 1.0f; sy <= y1 - 0.9f; sy += 2.4f) {
            b.emitBox(xBack - 1.54f, xBack - 1.40f, sy - 0.06f, sy + 0.06f, zWalk - 1.05f, zWalk, kSteelBright, mSteel);
        }
        // Dark recessed ventilation intake louver rows on upper aft bulkhead
        for (int row = 0; row < 3; ++row) {
            const float zr = zWalk - 2.2f - static_cast<float>(row) * 1.15f;
            if (zr > zBaseTop + 0.6f) {
                b.emitBox(xBack - 0.22f, xBack + 0.25f, ym - spanY, ym + spanY, zr - 0.62f, zr, kDarkStripe, mDarkSteel);
            }
        }
        // Vertical steel access ladder linking deck to balcony
        const float yLad = y0 + 1.9f;
        b.emitRod(vsg::vec3(xBack - 0.42f, yLad - 0.26f, zBaseBot - 0.2f), vsg::vec3(xBack - 0.42f, yLad - 0.26f, zWalk - 0.9f), 0.06f, kSteelBright, mSteel);
        b.emitRod(vsg::vec3(xBack - 0.42f, yLad + 0.26f, zBaseBot - 0.2f), vsg::vec3(xBack - 0.42f, yLad + 0.26f, zWalk - 0.9f), 0.06f, kSteelBright, mSteel);
    };

    // Helper: cantilevered balcony deck with stanchion handrail AND sculpted triangular structural knee-brackets underneath!
    auto emitOverhangBalcony = [&](float x0, float x1, float yEdge, float overhangW, float zFloor,
                                   bool starboard, float bracketDrop, float bracketSpacing) {
        const float sgn = starboard ? 1.0f : -1.0f;
        const float yOut = yEdge + sgn * overhangW;
        const float yLo = std::min(yEdge, yOut), yHi = std::max(yEdge, yOut);
        b.emitBox(x0, x1, yLo, yHi, zFloor, zFloor + 0.38f, kIslandHaze, mIsland);
        b.emitBox(x0, x1, std::min(yOut - sgn * 0.16f, yOut), std::max(yOut - sgn * 0.16f, yOut),
                  zFloor - 1.08f, zFloor - 0.94f, kSteelBright, mSteel);
        b.emitBox(x0, x1, std::min(yOut - sgn * 0.14f, yOut), std::max(yOut - sgn * 0.14f, yOut),
                  zFloor - 0.56f, zFloor - 0.46f, kSteelBright, mSteel);
        for (float sx = x0 + 0.35f; sx <= x1 - 0.25f; sx += 2.6f) {
            b.emitBox(sx - 0.055f, sx + 0.055f, std::min(yOut - sgn * 0.14f, yOut), std::max(yOut - sgn * 0.14f, yOut),
                      zFloor - 1.08f, zFloor, kSteelBright, mSteel);
        }
        if (bracketDrop > 0.3f && bracketSpacing > 0.5f) {
            for (float bx = x0 + 1.0f; bx <= x1 - 0.8f; bx += bracketSpacing) {
                const float yTip = yEdge + sgn * (overhangW * 0.88f);
                const float yRoot = yEdge - sgn * 0.25f;
                b.emitFrustum(bx - 0.18f, bx + 0.18f, std::min(yRoot, yTip), std::max(yRoot, yTip), zFloor + 0.36f,
                              bx - 0.16f, bx + 0.16f, std::min(yRoot, yEdge + sgn * 0.22f), std::max(yRoot, yEdge + sgn * 0.22f),
                              zFloor + 0.36f + bracketDrop, kHullSponson, mSponson);
            }
        }
    };

    // Helper: crisp wide naval cross-yardarm with diagonal truss V-struts & tip ECM sensor pods
    auto emitWideYardarm = [&](float xC, float yC, float zY, float halfSpan, bool heavyTruss) {
        const float rBeam = heavyTruss ? 0.22f : 0.15f;
        b.emitRod(vsg::vec3(xC, yC - halfSpan, zY), vsg::vec3(xC, yC + halfSpan, zY), rBeam, kMastGrey, mSteel);
        const float strutDrop = std::clamp(halfSpan * 0.34f, 1.4f, 3.2f);
        b.emitRod(vsg::vec3(xC, yC - halfSpan * 0.62f, zY), vsg::vec3(xC, yC - 0.6f, zY + strutDrop), 0.11f, kMastGrey, mSteel);
        b.emitRod(vsg::vec3(xC, yC + halfSpan * 0.62f, zY), vsg::vec3(xC, yC + 0.6f, zY + strutDrop), 0.11f, kMastGrey, mSteel);
        for (float sgn : {-1.0f, +1.0f}) {
            const float yt = yC + sgn * halfSpan;
            b.emitOctCylinder(xC, yt, 0.24f, 0.24f, zY - 0.75f, zY + 0.35f, 6, kSteelBright, mSteel);
            b.emitRod(vsg::vec3(xC, yt, zY - 0.75f), vsg::vec3(xC, yt, zY - 2.35f), 0.045f, kSteelBright, mSteel);
        }
    };

    // Helper: PLAN Type 382 (Top Plate) back-to-back canted dual-face 3-D air-search radar (CV-16 & CV-17!)
    auto emitTopPlateRadar = [&](float cx, float cy, float zBase, float halfSpan) {
        b.emitOctCylinder(cx, cy, 0.65f, 0.85f, zBase - 1.65f, zBase, 8, kCatwalkSteel, mDarkSteel);
        const float zMid = zBase - 2.25f;
        b.emitFrustum(cx - 0.15f, cx + 0.55f, cy - halfSpan, cy + halfSpan, zMid - 1.25f,
                      cx - 0.45f, cx + 0.20f, cy - halfSpan, cy + halfSpan, zMid + 0.85f, kSteelBright, mSteel);
        b.emitFrustum(cx - 0.55f, cx + 0.15f, cy - halfSpan, cy + halfSpan, zMid - 1.25f,
                      cx - 0.20f, cx + 0.45f, cy - halfSpan, cy + halfSpan, zMid + 0.85f, kIslandHaze, mIsland);
    };

    // Helper: segmented curved parabolic naval search radar dish (AN/SPS-49 & SPN-43 on CVN-68 / CVN-76!)
    auto emitCurvedDish = [&](float cx, float cy, float cz, float halfW, float halfH, float faceDirX) {
        constexpr int kSegs = 6;
        for (int s = 0; s < kSegs; ++s) {
            const float u0 = -1.0f + 2.0f * static_cast<float>(s) / static_cast<float>(kSegs);
            const float u1 = -1.0f + 2.0f * static_cast<float>(s + 1) / static_cast<float>(kSegs);
            const float y0 = cy + u0 * halfW, y1 = cy + u1 * halfW;
            const float x0 = cx - faceDirX * (0.65f * (1.0f - u0 * u0));
            const float x1 = cx - faceDirX * (0.65f * (1.0f - u1 * u1));
            const float h0 = halfH * std::sqrt(std::max(0.20f, 1.0f - 0.62f * u0 * u0));
            const float h1 = halfH * std::sqrt(std::max(0.20f, 1.0f - 0.62f * u1 * u1));
            b.emitQuad(vsg::vec3(x0, y0, cz - h0), vsg::vec3(x1, y1, cz - h1),
                       vsg::vec3(x1, y1, cz + h1), vsg::vec3(x0, y0, cz + h0), kSteelBright, mSteel);
            b.emitRod(vsg::vec3(x0 - faceDirX * 0.45f, y0, cz), vsg::vec3(x1 - faceDirX * 0.45f, y1, cz), 0.10f, kMastGrey, mDarkSteel);
        }
        b.emitRod(vsg::vec3(cx - faceDirX * 0.45f, cy, cz), vsg::vec3(cx + faceDirX * 2.55f, cy, cz), 0.13f, kCatwalkSteel, mDarkSteel);
        b.emitOctCylinder(cx + faceDirX * 2.55f, cy, 0.28f, 0.22f, cz - 0.35f, cz + 0.35f, 6, kCatwalkSteel, mDarkSteel);
    };

    // Helper: realistic horizontal slatted marine funnel intake louver ribs (zero giant solid black TV rectangles!)
    auto emitSlattedLouvers = [&](float x0, float x1, float yWall, float zTop, float zBot, float outSign) {
        const float yIn = yWall - outSign * 0.14f;
        const float yOut = yWall + outSign * 0.18f;
        const float yLo = std::min(yIn, yOut), yHi = std::max(yIn, yOut);
        b.emitBox(x0, x1, yLo, yHi, zTop, zBot, kHullSponson, mDarkSteel);
        const float ySlatA = std::min(yWall, yWall + outSign * 0.28f);
        const float ySlatB = std::max(yWall, yWall + outSign * 0.28f);
        for (float zs = zTop + 0.35f; zs <= zBot - 0.25f; zs += 0.85f) {
            b.emitBox(x0 + 0.15f, x1 - 0.15f, ySlatA, ySlatB, zs, zs + 0.26f, kCatwalkSteel, mDarkSteel);
        }
    };

    // ------------------------------------------------------------------------
    // 3. Class-Specific Factually Accurate Island Superstructure (All 6 Real Classes)
    // ------------------------------------------------------------------------
    switch (id.visualClass) {
    case CarrierVisualClass::Type001LiaoningCv16: {
        // PLAN Type 001 Liaoning (CV-16) — Photo-measured from ref_cv16 (Port Broadside, Port Stern, Stern/Island, Overhead/Bow):
        // ONE MASSIVE UNIFIED STEPPED PYRAMIDAL KUZNETSOV ISLAND (60 m, low 7.0 m base, ZERO island number!)
        b.emitFrustum(lay.x0 + 0.7f, lay.x1 - 0.7f, lay.y0 + 0.3f, lay.y1 - 0.3f, zDeck - 7.0f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        emitAftIslandDetail(lay.x0 + 0.35f, lay.y0 + 0.4f, lay.y1 - 0.4f, zDeck - 7.0f, zDeck);
        // Subtle properly-scaled recessed hull-level scuttles (never giant dark dots)
        for (float wx = -34.0f; wx <= +10.0f; wx += 5.5f) {
            b.emitBox(wx - 0.28f, wx + 0.28f, lay.y0 - 0.04f, lay.y0 + 0.34f, zDeck - 4.7f, zDeck - 4.1f, kCatwalkSteel, mDarkSteel);
            b.emitBox(wx - 0.28f, wx + 0.28f, lay.y1 - 0.34f, lay.y1 + 0.04f, zDeck - 4.7f, zDeck - 4.1f, kCatwalkSteel, mDarkSteel);
        }
        emitOverhangBalcony(-44.8f, +16.8f, lay.y0 + 0.3f, 2.25f, zDeck - 7.0f, false, 2.2f, 4.4f);
        emitOverhangBalcony(-44.8f, +16.8f, lay.y1 - 0.3f, 1.45f, zDeck - 7.0f, true,  1.9f, 4.8f);
        b.emitBox(+15.0f, +17.8f, 19.6f, 33.4f, zDeck - 7.0f, zDeck - 6.6f, kIslandHaze, mIsland);

        // Wraparound overhanging Navigation Bridge & aft PriFly tier (-7.0..-13.2 m)
        b.emitFrustum(-43.2f, +16.0f, 20.6f, 32.8f, zDeck - 13.2f,
                      -44.0f, +16.6f, 21.1f, 32.4f, zDeck - 7.0f, kIslandHaze, mIsland);
        b.emitFrustum(-44.2f, -24.5f, 19.2f, 22.8f, zDeck - 12.8f,
                      -43.5f, -25.2f, 20.4f, 22.8f, zDeck - 7.0f, kIslandHaze, mIsland);
        b.emitBox(-6.0f, +16.1f, 20.42f, 21.6f, zDeck - 12.0f, zDeck - 9.4f, kBridgeGlass, mGlass);
        b.emitBox(+14.8f, +16.35f, 20.5f, 32.9f, zDeck - 12.0f, zDeck - 9.4f, kBridgeGlass, mGlass);
        b.emitBox(-6.0f, +16.1f, 31.8f, 32.98f, zDeck - 12.0f, zDeck - 9.4f, kBridgeGlass, mGlass);
        b.emitBox(-43.8f, -24.8f, 19.05f, 20.6f, zDeck - 11.9f, zDeck - 9.3f, kBridgeGlass, mGlass);
        b.emitBox(-44.35f, -42.8f, 19.2f, 31.4f, zDeck - 11.9f, zDeck - 9.3f, kBridgeGlass, mGlass);
        b.emitBox(-44.4f, +16.5f, 19.0f, 33.05f, zDeck - 12.6f, zDeck - 12.0f, kCatwalkSteel, mDarkSteel);
        for (float mx = -41.0f; mx <= +13.0f; mx += 4.5f) {
            const float yMull = (mx < -24.0f) ? 18.98f : 20.36f;
            b.emitBox(mx - 0.18f, mx + 0.18f, yMull, yMull + 0.95f, zDeck - 12.1f, zDeck - 9.3f, kIslandHaze, mIsland);
        }
        emitOverhangBalcony(-42.5f, +15.0f, 20.6f, 1.30f, zDeck - 13.2f, false, 1.1f, 5.2f);
        emitOverhangBalcony(-42.5f, +15.0f, 32.8f, 1.20f, zDeck - 13.2f, true,  1.1f, 5.2f);

        // Forward bridge dome plinth + unified Type 346 radar tower (-13.2..-23.5 m)
        b.emitFrustum(+7.5f, +13.8f, 22.8f, 30.8f, zDeck - 17.6f,
                      +7.0f, +14.6f, 21.8f, 31.8f, zDeck - 13.2f, kIslandHaze, mIsland);
        b.emitFrustum(-8.5f, +8.0f, 23.0f, 30.6f, zDeck - 23.5f,
                      -10.0f, +9.4f, 21.8f, 31.8f, zDeck - 13.2f, kIslandHaze, mIsland);
        emitAesaPanel(+8.70f, 22.35f, zDeck - 18.8f, +1.0f, -1.0f, 1.95f, 1.95f, true);
        emitAesaPanel(+8.70f, 31.25f, zDeck - 18.8f, +1.0f, +1.0f, 1.95f, 1.95f, true);
        emitAesaPanel(-9.15f, 22.35f, zDeck - 18.8f, -1.0f, -1.0f, 1.95f, 1.95f, true);
        emitAesaPanel(-9.15f, 31.25f, zDeck - 18.8f, -1.0f, +1.0f, 1.95f, 1.95f, true);

        // Unified slanted funnel (-13.2..-29.5 m) + dark exhaust crown + horizontal slatted louver ribs
        b.emitFrustum(-31.2f, -8.8f, 23.8f, 30.0f, zDeck - 29.5f,
                      -34.8f, -7.6f, 22.4f, 31.4f, zDeck - 13.2f, kIslandHaze, mIsland);
        b.emitFrustum(-31.4f, -8.6f, 23.6f, 30.2f, zDeck - 31.4f,
                      -31.2f, -8.8f, 23.8f, 30.0f, zDeck - 29.5f, kFunnelTop, mDarkSteel);
        b.emitOctCylinder(-15.5f, 26.9f, 2.2f, 2.4f, zDeck - 31.7f, zDeck - 30.3f, 10, kHangarVoid, mHangar);
        b.emitOctCylinder(-24.8f, 26.9f, 2.2f, 2.4f, zDeck - 31.7f, zDeck - 30.3f, 10, kHangarVoid, mHangar);
        emitSlattedLouvers(-27.8f, -13.2f, 22.95f, zDeck - 23.2f, zDeck - 17.4f, -1.0f);
        emitSlattedLouvers(-27.8f, -13.2f, 30.85f, zDeck - 23.2f, zDeck - 17.4f, +1.0f);
        b.emitFrustum(-39.5f, -32.2f, 23.6f, 30.4f, zDeck - 19.4f,
                      -40.8f, -31.8f, 22.8f, 31.2f, zDeck - 13.2f, kIslandHaze, mIsland);

        // Pyramidal main mast + Top Plate radar + yardarms + spire (realistic ~43 m masthead above deck)
        b.emitFrustum(-2.0f, +2.6f, 25.3f, 28.5f, zDeck - 37.5f,
                      -4.2f, +4.8f, 24.2f, 29.6f, zDeck - 23.5f, kIslandHaze, mIsland);
        emitTopPlateRadar(+0.3f, 26.9f, zDeck - 37.5f, 4.3f);
        emitWideYardarm(+0.3f, 26.9f, zDeck - 32.5f, 6.6f, true);
        emitWideYardarm(+0.3f, 26.9f, zDeck - 35.8f, 4.0f, false);
        b.emitRod(vsg::vec3(+0.3f, 26.9f, zDeck - 38.5f), vsg::vec3(+0.3f, 26.9f, zDeck - 43.4f), 0.13f, kSteelBright, mSteel);
        b.emitRod(vsg::vec3(-1.8f, 26.9f, zDeck - 33.0f), vsg::vec3(-6.0f, 26.9f, zDeck - 36.6f), 0.08f, kSteelBright, mSteel);

        b.emitRadomeSphere(+10.6f, 26.8f, zDeck - 19.4f, 1.48f, kRadomeWhite, mRadome, zDeck - 17.6f);
        b.emitRadomeSphere(-35.8f, 24.8f, zDeck - 21.1f, 1.40f, kRadomeWhite, mRadome, zDeck - 19.4f);
        b.emitRadomeSphere(-35.8f, 29.0f, zDeck - 21.1f, 1.40f, kRadomeWhite, mRadome, zDeck - 19.4f);
        b.emitRadomeSphere(-14.2f, 21.8f, zDeck - 15.2f, 1.12f, kRadomeWhite, mRadome, zDeck - 13.2f);
        b.emitRadomeSphere(-14.2f, 32.0f, zDeck - 15.2f, 1.12f, kRadomeWhite, mRadome, zDeck - 13.2f);
        b.emitRadomeSphere(-6.4f,  23.2f, zDeck - 25.4f, 1.15f, kRadomeWhite, mRadome, zDeck - 23.5f);
        break;
    }

    case CarrierVisualClass::Type002ShandongCv17: {
        // PLAN Type 002 Shandong (CV-17) — Photo-measured from ref_cv17 (Island Closeup, Port Bow 3/4, Aerial 2-Ship):
        // Compact 48 m angular indigenous island, low 7.2 m base, ZERO island number, MASSIVE overhanging TWIN STACKED
        // BRIDGES on iconic sculpted knee-brackets, high-mounted huge flat Type 346A AESA, & 3 tiered port radome balconies!
        b.emitFrustum(lay.x0 + 0.7f, lay.x1 - 0.6f, lay.y0 + 0.3f, lay.y1 - 0.3f, zDeck - 7.2f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        emitAftIslandDetail(lay.x0 + 0.35f, lay.y0 + 0.4f, lay.y1 - 0.4f, zDeck - 7.2f, zDeck);
        for (float wx = -30.0f; wx <= +5.0f; wx += 5.0f) {
            b.emitBox(wx - 0.26f, wx + 0.26f, lay.y0 - 0.04f, lay.y0 + 0.34f, zDeck - 4.8f, zDeck - 4.2f, kCatwalkSteel, mDarkSteel);
            b.emitBox(wx - 0.26f, wx + 0.26f, lay.y1 - 0.34f, lay.y1 + 0.04f, zDeck - 4.8f, zDeck - 4.2f, kCatwalkSteel, mDarkSteel);
        }
        emitOverhangBalcony(-38.0f, +11.2f, lay.y0 + 0.3f, 3.20f, zDeck - 7.2f, false, 3.2f, 4.0f);
        emitOverhangBalcony(-38.0f, +11.2f, lay.y1 - 0.3f, 1.65f, zDeck - 7.2f, true,  2.2f, 4.6f);
        b.emitBox(+8.6f, +12.0f, 18.8f, 34.0f, zDeck - 7.2f, zDeck - 6.75f, kIslandHaze, mIsland);
        for (float by = 20.5f; by <= 32.5f; by += 3.0f) {
            b.emitFrustum(+8.6f, +11.6f, by - 0.20f, by + 0.20f, zDeck - 6.75f,
                          +8.4f, +9.2f,  by - 0.18f, by + 0.18f, zDeck - 3.6f, kHullSponson, mSponson);
        }

        // Signature Twin Stacked Glazed Bridges (-7.2..-17.0 m) + aft port PriFly
        b.emitFrustum(-13.2f, +10.8f, 19.6f, 33.4f, zDeck - 17.0f,
                      -14.0f, +11.2f, 20.2f, 33.0f, zDeck - 7.2f, kIslandHaze, mIsland);
        b.emitBox(-12.8f, +10.9f, 19.75f, 21.1f, zDeck - 11.4f, zDeck - 9.0f, kBridgeGlass, mGlass);
        b.emitBox(+9.6f, +11.25f, 19.8f, 33.35f, zDeck - 11.4f, zDeck - 9.0f, kBridgeGlass, mGlass);
        b.emitBox(-12.8f, +10.9f, 32.1f, 33.35f, zDeck - 11.4f, zDeck - 9.0f, kBridgeGlass, mGlass);
        b.emitBox(-13.4f, +11.5f, 19.35f, 33.65f, zDeck - 12.8f, zDeck - 11.6f, kIslandHaze, mIsland);
        b.emitBox(-12.8f, +10.8f, 19.45f, 20.9f, zDeck - 16.1f, zDeck - 13.6f, kBridgeGlass, mGlass);
        b.emitBox(+9.5f, +11.15f, 19.55f, 33.45f, zDeck - 16.1f, zDeck - 13.6f, kBridgeGlass, mGlass);
        b.emitBox(-12.8f, +10.8f, 32.2f, 33.45f, zDeck - 16.1f, zDeck - 13.6f, kBridgeGlass, mGlass);
        b.emitBox(-13.4f, +11.4f, 19.35f, 33.60f, zDeck - 16.8f, zDeck - 16.1f, kCatwalkSteel, mDarkSteel);
        for (float mx = -11.0f; mx <= +9.0f; mx += 3.4f) {
            b.emitBox(mx - 0.17f, mx + 0.17f, 19.35f, 20.5f, zDeck - 16.3f, zDeck - 8.9f, kIslandHaze, mIsland);
            b.emitBox(mx - 0.17f, mx + 0.17f, 32.5f, 33.60f, zDeck - 16.3f, zDeck - 8.9f, kIslandHaze, mIsland);
        }
        b.emitFrustum(-37.8f, -21.5f, 19.0f, 23.2f, zDeck - 13.4f,
                      -37.0f, -22.2f, 20.4f, 23.2f, zDeck - 7.2f, kIslandHaze, mIsland);
        b.emitBox(-37.5f, -21.8f, 18.85f, 20.6f, zDeck - 12.4f, zDeck - 9.8f, kBridgeGlass, mGlass);
        b.emitBox(-38.0f, -36.5f, 19.0f, 32.0f, zDeck - 12.4f, zDeck - 9.8f, kBridgeGlass, mGlass);

        // Faceted angular Type 346A radar tower (-17.0..-26.8 m)
        b.emitFrustum(-12.8f, +4.4f, 23.4f, 31.0f, zDeck - 26.8f,
                      -14.5f, +7.2f, 21.8f, 32.4f, zDeck - 17.0f, kIslandHaze, mIsland);
        emitAesaPanel(+5.85f,  22.65f, zDeck - 22.0f, +1.0f, -1.0f, 2.25f, 2.25f, true);
        emitAesaPanel(+5.85f,  31.65f, zDeck - 22.0f, +1.0f, +1.0f, 2.25f, 2.25f, true);
        emitAesaPanel(-13.65f, 22.65f, zDeck - 22.0f, -1.0f, -1.0f, 2.25f, 2.25f, true);
        emitAesaPanel(-13.65f, 31.65f, zDeck - 22.0f, -1.0f, +1.0f, 2.25f, 2.25f, true);

        // Unified slanted funnel (-7.2..-31.4 m) + dark crown + slatted louver ribs
        b.emitFrustum(-33.4f, -14.0f, 24.0f, 30.6f, zDeck - 31.4f,
                      -35.8f, -12.4f, 22.4f, 32.0f, zDeck - 7.2f, kIslandHaze, mIsland);
        b.emitFrustum(-33.6f, -13.8f, 23.8f, 30.8f, zDeck - 32.8f,
                      -33.4f, -14.0f, 24.0f, 30.6f, zDeck - 31.4f, kFunnelTop, mDarkSteel);
        b.emitOctCylinder(-19.8f, 27.3f, 2.0f, 2.2f, zDeck - 33.1f, zDeck - 31.8f, 10, kHangarVoid, mHangar);
        b.emitOctCylinder(-28.0f, 27.3f, 2.0f, 2.2f, zDeck - 33.1f, zDeck - 31.8f, 10, kHangarVoid, mHangar);
        emitSlattedLouvers(-27.8f, -15.4f, 22.95f, zDeck - 23.4f, zDeck - 15.8f, -1.0f);
        emitSlattedLouvers(-27.8f, -15.4f, 31.45f, zDeck - 23.4f, zDeck - 15.8f, +1.0f);

        // 3 signature tiered semicircular port radome balconies
        for (int tier = 0; tier < 3; ++tier) {
            const float zBal = zDeck - 13.8f - static_cast<float>(tier) * 3.2f;
            const float xBal = -19.8f + static_cast<float>(tier) * 1.3f;
            b.emitOctCylinder(xBal, 21.6f, 1.80f, 1.50f, zBal, zBal + 0.50f, 8, kIslandHaze, mIsland);
            b.emitRadomeSphere(xBal, 21.3f, zBal - 1.00f, 1.00f, kRadomeWhite, mRadome, zBal);
        }
        b.emitRadomeSphere(+7.2f,  23.5f, zDeck - 18.6f, 1.30f, kRadomeWhite, mRadome, zDeck - 17.0f);
        b.emitRadomeSphere(+7.2f,  30.8f, zDeck - 18.6f, 1.30f, kRadomeWhite, mRadome, zDeck - 17.0f);
        b.emitRadomeSphere(-35.2f, 27.3f, zDeck - 16.2f, 1.40f, kRadomeWhite, mRadome, zDeck - 14.0f);

        // Pyramidal main mast + Top Plate radar + yardarms + spire (~44.5 m masthead)
        b.emitFrustum(-5.4f, -1.0f, 25.8f, 28.6f, zDeck - 39.5f,
                      -7.6f, +1.0f, 24.4f, 30.0f, zDeck - 26.8f, kIslandHaze, mIsland);
        emitTopPlateRadar(-3.2f, 27.2f, zDeck - 39.5f, 4.2f);
        emitWideYardarm(-3.2f, 27.2f, zDeck - 34.2f, 6.2f, true);
        emitWideYardarm(-3.2f, 27.2f, zDeck - 37.2f, 3.6f, false);
        b.emitRod(vsg::vec3(-3.2f, 27.2f, zDeck - 40.5f), vsg::vec3(-3.2f, 27.2f, zDeck - 44.8f), 0.13f, kSteelBright, mSteel);
        break;
    }

    case CarrierVisualClass::Type003FujianCv18: {
        // PLAN Type 003 Fujian (CV-18) — Photo-measured from ref_cv18 (Stbd Broadside, Sea Trial Deck, Stbd Bow Aerial):
        // COMPACT, RAZOR-CLEAN MONOLITHIC INWARD-SLOPED STEALTH BLOCK (34 m, low 7.2 m base, ZERO island number!)
        b.emitFrustum(lay.x0 + 1.0f, lay.x1 - 1.0f, lay.y0 + 0.5f, lay.y1 - 0.5f, zDeck - 7.2f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        emitAftIslandDetail(lay.x0 + 0.50f, lay.y0 + 0.5f, lay.y1 - 0.5f, zDeck - 7.2f, zDeck);
        emitOverhangBalcony(-57.6f, -24.4f, lay.y0 + 0.5f, 1.30f, zDeck - 7.2f, false, 1.3f, 5.2f);
        emitOverhangBalcony(-57.6f, -24.4f, lay.y1 - 0.5f, 1.10f, zDeck - 7.2f, true,  1.3f, 5.2f);

        // Continuous cantilevered bridge & aft-port PriFly tier (-7.2..-12.6 m)
        b.emitFrustum(-57.4f, -24.6f, 21.0f, 33.4f, zDeck - 12.6f,
                      -58.0f, -25.0f, 22.0f, 33.0f, zDeck - 7.2f, kIslandHaze, mIsland);
        b.emitFrustum(-58.4f, -45.5f, 19.8f, 23.0f, zDeck - 12.2f,
                      -57.8f, -46.2f, 21.0f, 23.0f, zDeck - 7.4f, kIslandHaze, mIsland);
        b.emitBox(-58.0f, -25.0f, 19.65f, 21.5f, zDeck - 11.6f, zDeck - 8.9f, kBridgeGlass, mGlass);
        b.emitBox(-26.0f, -24.45f, 21.0f, 33.5f, zDeck - 11.6f, zDeck - 8.9f, kBridgeGlass, mGlass);
        b.emitBox(-57.2f, -24.8f, 32.3f, 33.55f, zDeck - 11.6f, zDeck - 8.9f, kBridgeGlass, mGlass);
        b.emitBox(-58.55f, -56.8f, 19.8f, 31.8f, zDeck - 11.5f, zDeck - 8.9f, kBridgeGlass, mGlass);
        b.emitBox(-58.4f, -24.3f, 19.55f, 33.65f, zDeck - 12.2f, zDeck - 11.6f, kCatwalkSteel, mDarkSteel);
        for (float mx = -55.0f; mx <= -27.0f; mx += 4.6f) {
            const float yMull = (mx < -45.5f) ? 19.58f : 20.92f;
            b.emitBox(mx - 0.18f, mx + 0.18f, yMull, yMull + 0.85f, zDeck - 11.7f, zDeck - 8.8f, kIslandHaze, mIsland);
            b.emitBox(mx - 0.18f, mx + 0.18f, 32.6f, 33.65f, zDeck - 11.7f, zDeck - 8.8f, kIslandHaze, mIsland);
        }

        // Unified monolithic inward-sloped upper stealth block (-12.6..-24.6 m) + flush aft funnel cap
        b.emitFrustum(-54.6f, -29.0f, 24.0f, 31.8f, zDeck - 24.6f,
                      -56.8f, -26.2f, 22.4f, 33.2f, zDeck - 12.6f, kIslandHaze, mIsland);
        b.emitFrustum(-54.8f, -46.2f, 24.2f, 31.6f, zDeck - 25.8f,
                      -54.6f, -45.6f, 24.0f, 31.8f, zDeck - 24.4f, kFunnelTop, mDarkSteel);
        b.emitBox(-54.0f, -47.0f, 25.0f, 30.8f, zDeck - 26.05f, zDeck - 25.3f, kHangarVoid, mHangar);
        b.emitBox(-52.5f, -33.0f, 22.85f, 23.6f, zDeck - 15.6f, zDeck - 14.5f, kCatwalkSteel, mDarkSteel);
        b.emitBox(-52.5f, -33.0f, 32.0f, 32.75f, zDeck - 15.6f, zDeck - 14.5f, kCatwalkSteel, mDarkSteel);

        // 4 huge flush S-band AESA panels
        emitAesaPanel(-28.1f, 23.75f, zDeck - 19.2f, +0.80f, -0.60f, 2.35f, 2.35f, true);
        emitAesaPanel(-28.1f, 32.05f, zDeck - 19.2f, +0.80f, +0.60f, 2.35f, 2.35f, true);
        emitAesaPanel(-47.8f, 23.75f, zDeck - 19.2f, -0.75f, -0.66f, 2.25f, 2.25f, true);
        emitAesaPanel(-47.8f, 32.05f, zDeck - 19.2f, -0.75f, +0.66f, 2.25f, 2.25f, true);

        // Iconic Type 055-derived pyramidal integrated composite mast (-24.6..-36.5 m) + spire (-43.2 m)
        b.emitFrustum(-40.8f, -36.2f, 26.4f, 29.4f, zDeck - 36.5f,
                      -44.6f, -32.6f, 24.8f, 31.0f, zDeck - 24.6f, kIslandHaze, mIsland);
        emitAesaPanel(-34.4f, 25.75f, zDeck - 29.0f, +1.0f, -1.0f, 1.15f, 1.40f, true);
        emitAesaPanel(-34.4f, 30.05f, zDeck - 29.0f, +1.0f, +1.0f, 1.15f, 1.40f, true);
        emitAesaPanel(-42.6f, 25.75f, zDeck - 29.0f, -1.0f, -1.0f, 1.15f, 1.40f, true);
        emitAesaPanel(-42.6f, 30.05f, zDeck - 29.0f, -1.0f, +1.0f, 1.15f, 1.40f, true);
        b.emitFrustum(-40.4f, -36.6f, 26.6f, 29.2f, zDeck - 33.4f,
                      -41.0f, -36.0f, 26.3f, 29.5f, zDeck - 32.3f, kDarkStripe, mDarkSteel);
        b.emitFrustum(-39.9f, -37.1f, 26.8f, 29.0f, zDeck - 35.6f,
                      -40.3f, -36.7f, 26.6f, 29.2f, zDeck - 34.7f, kDarkStripe, mDarkSteel);
        emitWideYardarm(-38.5f, 27.9f, zDeck - 31.6f, 5.0f, false);
        b.emitOctCylinder(-38.5f, 27.9f, 0.28f, 0.98f, zDeck - 41.2f, zDeck - 36.5f, 8, kIslandHaze, mIsland);
        b.emitRod(vsg::vec3(-38.5f, 27.9f, zDeck - 41.0f), vsg::vec3(-38.5f, 27.9f, zDeck - 43.4f), 0.08f, kSteelBright, mSteel);
        b.emitRadomeSphere(-56.6f, 27.9f, zDeck - 14.1f, 1.05f, kRadomeWhite, mRadome, zDeck - 12.6f);
        break;
    }

    case CarrierVisualClass::NimitzCvn68: {
        // USN Nimitz-class (CVN-68..CVN-75) — Photo-measured from ref_cvn68 (Port Stern, Dead-Ahead Bow, Stbd Bow 3/4):
        // Compact 36 m base (9.6 m high) + 3-tier cantilevered layer-cake bridges with fwd nose overhang +
        // TOWERING TWIN 4-LEG OPEN STEEL LATTICE MASTS (3 wide yardarms + SPS-48E + separate aft SPS-49 parabolic dish)!
        b.emitBox(lay.x0, lay.x1, lay.y0, lay.y1, zDeck - 9.6f, zDeck, kIslandHaze, mIsland);
        emitAftIslandDetail(lay.x0, lay.y0 + 0.5f, lay.y1 - 0.5f, zDeck - 9.6f, zDeck);

        // Tier 1 Flag Bridge (-9.6..-13.2 m)
        emitOverhangBalcony(-59.5f, -26.2f, lay.y0, 2.25f, zDeck - 9.6f, false, 2.2f, 4.2f);
        emitOverhangBalcony(-59.5f, -26.2f, lay.y1, 1.55f, zDeck - 9.6f, true,  1.9f, 4.6f);
        b.emitFrustum(-57.5f, -26.0f, 20.6f, 34.4f, zDeck - 13.2f,
                      -58.2f, -27.0f, 21.2f, 34.0f, zDeck - 9.6f, kIslandHaze, mIsland);
        b.emitBox(-57.0f, -25.9f, 20.45f, 21.6f, zDeck - 12.6f, zDeck - 10.6f, kBridgeGlass, mGlass);
        b.emitBox(-27.4f, -25.85f, 20.6f, 34.5f, zDeck - 12.6f, zDeck - 10.6f, kBridgeGlass, mGlass);
        b.emitBox(-57.0f, -25.9f, 33.4f, 34.55f, zDeck - 12.6f, zDeck - 10.6f, kBridgeGlass, mGlass);

        // Tier 2 Navigation Bridge with cantilevered forward nose overhang (-13.2..-16.8 m)
        emitOverhangBalcony(-59.0f, -23.4f, 20.6f, 1.90f, zDeck - 13.2f, false, 1.7f, 4.4f);
        emitOverhangBalcony(-57.0f, -23.4f, 34.4f, 1.50f, zDeck - 13.2f, true,  1.5f, 4.8f);
        b.emitBox(-27.0f, -23.2f, 20.0f, 34.8f, zDeck - 13.2f, zDeck - 12.8f, kIslandHaze, mIsland);
        for (float by = 22.0f; by <= 33.0f; by += 3.5f) {
            b.emitFrustum(-26.8f, -23.6f, by - 0.18f, by + 0.18f, zDeck - 12.8f,
                          -27.2f, -26.4f, by - 0.16f, by + 0.16f, zDeck - 10.0f, kHullSponson, mSponson);
        }
        b.emitFrustum(-58.0f, -23.8f, 19.6f, 34.6f, zDeck - 16.8f,
                      -57.4f, -24.8f, 20.4f, 34.2f, zDeck - 13.2f, kIslandHaze, mIsland);
        b.emitBox(-57.5f, -23.7f, 19.45f, 20.8f, zDeck - 16.1f, zDeck - 14.0f, kBridgeGlass, mGlass);
        b.emitBox(-25.2f, -23.65f, 19.6f, 34.7f, zDeck - 16.1f, zDeck - 14.0f, kBridgeGlass, mGlass);
        b.emitBox(-57.0f, -23.7f, 33.6f, 34.75f, zDeck - 16.1f, zDeck - 14.0f, kBridgeGlass, mGlass);

        // Tier 3 Aft-Port PriFly overhang + upper deckhouse (-16.8..-20.4 m)
        b.emitFrustum(-59.5f, -40.5f, 17.8f, 24.0f, zDeck - 20.4f,
                      -58.6f, -41.6f, 19.2f, 24.0f, zDeck - 15.6f, kIslandHaze, mIsland);
        b.emitBox(-59.1f, -40.8f, 17.65f, 19.5f, zDeck - 19.6f, zDeck - 17.0f, kBridgeGlass, mGlass);
        b.emitBox(-59.65f, -58.0f, 17.8f, 24.2f, zDeck - 19.6f, zDeck - 17.0f, kBridgeGlass, mGlass);
        b.emitBox(-59.5f, -23.4f, 17.6f, 34.85f, zDeck - 17.2f, zDeck - 16.6f, kCatwalkSteel, mDarkSteel);
        for (float mx = -56.5f; mx <= -26.0f; mx += 4.5f) {
            const float yMull = (mx < -41.0f) ? 17.60f : 19.40f;
            b.emitBox(mx - 0.16f, mx + 0.16f, yMull, yMull + 0.9f, zDeck - 19.6f, zDeck - 13.8f, kIslandHaze, mIsland);
        }
        b.emitBox(-54.5f, -30.5f, 22.8f, 33.4f, zDeck - 20.4f, zDeck - 16.8f, kIslandHaze, mIsland);
        emitOverhangBalcony(-54.5f, -30.5f, 22.8f, 1.20f, zDeck - 20.4f, false, 0.9f, 5.0f);

        // Towering Fwd 4-Leg Lattice Mast (-20.4..-43.2 m) + 3 wide yardarms + SPS-48E + SPN-43 + TACAN
        emitLatticeMast(-41.0f, 28.2f, 3.6f, 3.0f, 1.6f, 1.4f, zDeck - 20.4f, zDeck - 43.2f, 6);
        emitWideYardarm(-41.0f, 28.2f, zDeck - 31.0f, 9.6f, true);
        emitWideYardarm(-41.0f, 28.2f, zDeck - 36.8f, 7.4f, true);
        emitWideYardarm(-41.0f, 28.2f, zDeck - 41.2f, 4.8f, false);
        b.emitBox(-38.6f, -34.4f, 24.6f, 31.8f, zDeck - 26.8f, zDeck - 26.3f, kCatwalkSteel, mDarkSteel);
        b.emitFrustum(-36.8f, -35.0f, 25.0f, 31.4f, zDeck - 31.8f,
                      -38.0f, -36.2f, 25.0f, 31.4f, zDeck - 26.8f, kSpyRadar, mSpy);
        emitCurvedDish(-46.8f, 28.2f, zDeck - 28.5f, 2.3f, 1.10f, -1.0f);
        b.emitOctCylinder(-41.0f, 28.2f, 0.92f, 1.02f, zDeck - 46.4f, zDeck - 43.2f, 10, kRadomeWhite, mRadome);
        b.emitRod(vsg::vec3(-41.0f, 28.2f, zDeck - 46.2f), vsg::vec3(-41.0f, 28.2f, zDeck - 49.6f), 0.09f, kSteelBright, mSteel);

        // Separate Aft 4-Leg Lattice Mast (-9.6..-36.5 m) + curved SPS-49 parabolic dish
        emitLatticeMast(-60.5f, 28.2f, 2.5f, 2.3f, 1.25f, 1.15f, zDeck - 9.6f, zDeck - 36.5f, 6);
        emitWideYardarm(-60.5f, 28.2f, zDeck - 28.2f, 5.2f, false);
        emitCurvedDish(-60.5f, 28.2f, zDeck - 38.4f, 4.5f, 2.10f, +1.0f);

        b.emitRadomeSphere(-27.8f, 26.2f, zDeck - 19.2f, 1.50f, kRadomeWhite, mRadome, zDeck - 16.8f);
        b.emitRadomeSphere(-27.8f, 30.8f, zDeck - 19.2f, 1.40f, kRadomeWhite, mRadome, zDeck - 16.8f);
        b.emitRadomeSphere(-51.5f, 25.4f, zDeck - 22.8f, 1.40f, kRadomeWhite, mRadome, zDeck - 20.4f);
        b.emitRadomeSphere(-51.5f, 30.8f, zDeck - 22.8f, 1.40f, kRadomeWhite, mRadome, zDeck - 20.4f);
        b.emitRadomeSphere(-63.2f, 25.0f, zDeck - 13.2f, 1.32f, kRadomeWhite, mRadome, zDeck - 9.6f);
        b.emitRadomeSphere(-63.2f, 31.4f, zDeck - 13.2f, 1.32f, kRadomeWhite, mRadome, zDeck - 9.6f);
        break;
    }

    case CarrierVisualClass::NimitzReaganCvn76: {
        // USN CVN-76 Ronald Reagan / CVN-77 George H.W. Bush — Photo-measured from ref_cvn76 (Stbd Profile, Port Bow 3/4, Dead-Ahead Bow):
        // Sleek 40 m base (9.0 m high), 2-tier lower streamlined bridges, SINGLE tall forward lattice mast,
        // and low stepped aft SATCOM pedestal with twin white spheres (ZERO duplicate tall aft SPS-49 lattice mast!).
        b.emitFrustum(lay.x0 + 0.8f, lay.x1 - 0.8f, lay.y0 + 0.4f, lay.y1 - 0.3f, zDeck - 9.0f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        emitAftIslandDetail(lay.x0 + 0.40f, lay.y0 + 0.5f, lay.y1 - 0.4f, zDeck - 9.0f, zDeck);

        emitOverhangBalcony(-69.5f, -31.8f, lay.y0 + 0.4f, 2.20f, zDeck - 9.0f, false, 2.1f, 4.4f);
        emitOverhangBalcony(-69.5f, -31.8f, lay.y1 - 0.3f, 1.50f, zDeck - 9.0f, true,  1.8f, 4.8f);
        b.emitFrustum(-66.0f, -32.4f, 20.2f, 34.2f, zDeck - 13.2f,
                      -67.0f, -33.2f, 21.0f, 33.8f, zDeck - 9.0f, kIslandHaze, mIsland);
        b.emitBox(-65.5f, -32.2f, 20.05f, 21.3f, zDeck - 12.6f, zDeck - 10.4f, kBridgeGlass, mGlass);
        b.emitBox(-33.6f, -32.25f, 20.2f, 34.3f, zDeck - 12.6f, zDeck - 10.4f, kBridgeGlass, mGlass);
        b.emitBox(-65.5f, -32.2f, 33.1f, 34.35f, zDeck - 12.6f, zDeck - 10.4f, kBridgeGlass, mGlass);

        emitOverhangBalcony(-67.0f, -32.8f, 20.2f, 1.70f, zDeck - 13.2f, false, 1.5f, 4.6f);
        b.emitFrustum(-67.2f, -33.6f, 19.0f, 34.0f, zDeck - 17.4f,
                      -66.4f, -34.2f, 20.0f, 33.6f, zDeck - 13.2f, kIslandHaze, mIsland);
        b.emitBox(-66.8f, -33.5f, 18.85f, 20.3f, zDeck - 16.6f, zDeck - 14.2f, kBridgeGlass, mGlass);
        b.emitBox(-35.0f, -33.45f, 19.0f, 34.1f, zDeck - 16.6f, zDeck - 14.2f, kBridgeGlass, mGlass);
        b.emitBox(-66.2f, -33.5f, 32.9f, 34.15f, zDeck - 16.6f, zDeck - 14.2f, kBridgeGlass, mGlass);
        b.emitBox(-67.4f, -33.3f, 18.75f, 34.25f, zDeck - 17.2f, zDeck - 16.6f, kCatwalkSteel, mDarkSteel);
        for (float mx = -64.0f; mx <= -36.0f; mx += 4.6f) {
            b.emitBox(mx - 0.16f, mx + 0.16f, 18.75f, 20.0f, zDeck - 16.7f, zDeck - 14.0f, kIslandHaze, mIsland);
        }

        // Single tall forward lattice mast (-17.4..-42.2 m) + 3 wide yardarms + SPS-48E + SPN-43 + TACAN
        b.emitFrustum(-56.5f, -42.5f, 23.6f, 32.2f, zDeck - 23.2f,
                      -58.4f, -40.8f, 22.6f, 32.8f, zDeck - 17.4f, kIslandHaze, mIsland);
        emitLatticeMast(-49.5f, 28.3f, 3.1f, 2.5f, 1.45f, 1.25f, zDeck - 23.2f, zDeck - 42.2f, 5);
        emitWideYardarm(-49.5f, 28.3f, zDeck - 31.2f, 9.2f, true);
        emitWideYardarm(-49.5f, 28.3f, zDeck - 36.2f, 6.8f, true);
        emitWideYardarm(-49.5f, 28.3f, zDeck - 40.2f, 4.5f, false);
        b.emitFrustum(-44.8f, -43.0f, 25.0f, 31.4f, zDeck - 29.8f,
                      -46.0f, -44.2f, 25.0f, 31.4f, zDeck - 24.8f, kSpyRadar, mSpy);
        emitCurvedDish(-55.0f, 28.3f, zDeck - 27.6f, 2.3f, 1.10f, -1.0f);
        b.emitOctCylinder(-49.5f, 28.3f, 0.92f, 1.02f, zDeck - 45.6f, zDeck - 42.2f, 10, kRadomeWhite, mRadome);
        b.emitRod(vsg::vec3(-49.5f, 28.3f, zDeck - 45.4f), vsg::vec3(-49.5f, 28.3f, zDeck - 48.8f), 0.09f, kSteelBright, mSteel);

        // Low stepped aft enclosed SATCOM pedestal with twin white spheres (ZERO tall aft mast)
        b.emitFrustum(-70.8f, -59.5f, 24.6f, 31.6f, zDeck - 18.6f,
                      -72.0f, -58.5f, 23.4f, 32.6f, zDeck - 9.0f, kIslandHaze, mIsland);
        b.emitRadomeSphere(-38.0f, 26.2f, zDeck - 19.6f, 1.45f, kRadomeWhite, mRadome, zDeck - 17.4f);
        b.emitRadomeSphere(-38.0f, 30.4f, zDeck - 19.6f, 1.38f, kRadomeWhite, mRadome, zDeck - 17.4f);
        b.emitRadomeSphere(-62.5f, 28.2f, zDeck - 21.4f, 1.55f, kRadomeWhite, mRadome, zDeck - 18.6f);
        b.emitRadomeSphere(-68.6f, 28.2f, zDeck - 21.0f, 1.40f, kRadomeWhite, mRadome, zDeck - 18.6f);
        break;
    }

    case CarrierVisualClass::FordCvn78:
    default: {
        // USN Gerald R. Ford-class (CVN-78/79) — Photo-measured from ref_cvn78 (Stbd 3/4, Bow 3/4, Island/Stern, Overhead):
        // Ultra-compact far-aft 26 m faceted tower (9.0 m base) + TWO stacked cantilevered dark-glass bridge/PriFly tiers +
        // 3-face/6-panel DBR penthouse (strictly < zDeck - 18.0 m!) + TALL CRUCIFORM MAINMAST & TWO WIDE CROSS-YARDARMS!
        b.emitFrustum(lay.x0 + 1.0f, lay.x1 - 1.0f, lay.y0 + 0.6f, lay.y1 - 0.5f, zDeck - 9.0f,
                      lay.x0, lay.x1, lay.y0, lay.y1, zDeck, kIslandHaze, mIsland);
        emitOverhangBalcony(-103.0f, -79.0f, lay.y0 + 0.20f, 1.25f, zDeck - 3.6f, false, 1.1f, 4.8f);
        emitAftIslandDetail(lay.x0 + 0.55f, lay.y0 + 0.5f, lay.y1 - 0.4f, zDeck - 9.0f, zDeck);

        // Tier 1 Navigation Bridge (-9.0..-13.0 m)
        emitOverhangBalcony(-103.0f, -78.2f, lay.y0 + 0.6f, 2.40f, zDeck - 9.0f, false, 2.1f, 4.2f);
        emitOverhangBalcony(-102.5f, -78.2f, lay.y1 - 0.5f, 1.60f, zDeck - 9.0f, true,  1.8f, 4.6f);
        b.emitFrustum(-102.2f, -78.6f, 21.2f, 34.4f, zDeck - 13.0f,
                      -102.8f, -79.2f, 22.0f, 33.8f, zDeck - 9.0f, kIslandHaze, mIsland);
        b.emitBox(-101.8f, -78.5f, 21.05f, 22.3f, zDeck - 12.2f, zDeck - 10.1f, kBridgeGlass, mGlass);
        b.emitBox(-79.9f, -78.45f, 21.2f, 34.5f, zDeck - 12.2f, zDeck - 10.1f, kBridgeGlass, mGlass);
        b.emitBox(-101.8f, -78.5f, 33.4f, 34.55f, zDeck - 12.2f, zDeck - 10.1f, kBridgeGlass, mGlass);

        // Tier 2 Primary Flight Control (PriFly) (-13.0..-17.0 m)
        emitOverhangBalcony(-103.2f, -79.2f, 21.2f, 1.85f, zDeck - 13.0f, false, 1.5f, 4.4f);
        emitOverhangBalcony(-101.8f, -79.2f, 34.4f, 1.35f, zDeck - 13.0f, true,  1.4f, 4.8f);
        b.emitFrustum(-102.8f, -79.8f, 19.6f, 34.2f, zDeck - 17.0f,
                      -102.0f, -80.4f, 20.8f, 33.6f, zDeck - 13.0f, kIslandHaze, mIsland);
        b.emitBox(-102.4f, -79.7f, 19.45f, 21.0f, zDeck - 16.2f, zDeck - 13.8f, kBridgeGlass, mGlass);
        b.emitBox(-81.2f, -79.65f, 19.6f, 34.3f, zDeck - 16.2f, zDeck - 13.8f, kBridgeGlass, mGlass);
        b.emitBox(-101.6f, -79.7f, 33.1f, 34.35f, zDeck - 16.2f, zDeck - 13.8f, kBridgeGlass, mGlass);
        b.emitBox(-103.0f, -79.5f, 19.35f, 34.45f, zDeck - 16.8f, zDeck - 16.2f, kCatwalkSteel, mDarkSteel);
        for (float mx = -100.5f; mx <= -81.5f; mx += 3.8f) {
            b.emitBox(mx - 0.16f, mx + 0.16f, 19.35f, 20.6f, zDeck - 16.3f, zDeck - 13.7f, kIslandHaze, mIsland);
        }

        // Compact 3-face / 6-panel Dual-Band Radar (DBR) penthouse (-17.0..-25.6 m)
        // All 6 SPY-4/SPY-3 panels strictly < zDeck - 18.0 m (zDeck - 20.4 & zDeck - 23.8)!
        b.emitFrustum(-98.2f, -82.2f, 24.8f, 32.6f, zDeck - 25.6f,
                      -99.4f, -81.2f, 23.8f, 33.4f, zDeck - 17.0f, kIslandHaze, mIsland);
        emitAesaPanel(-83.0f, 33.05f, zDeck - 20.4f, +0.50f, +0.866f, 1.95f, 1.95f, true);
        emitAesaPanel(-83.6f, 32.65f, zDeck - 23.8f, +0.50f, +0.866f, 1.05f, 0.95f, true);
        emitAesaPanel(-83.0f, 24.35f, zDeck - 20.4f, +0.50f, -0.866f, 1.95f, 1.95f, true);
        emitAesaPanel(-83.6f, 24.75f, zDeck - 23.8f, +0.50f, -0.866f, 1.05f, 0.95f, true);
        emitAesaPanel(-99.10f, 28.70f, zDeck - 20.4f, -1.00f,  0.000f, 1.95f, 1.95f, true);
        emitAesaPanel(-98.55f, 28.70f, zDeck - 23.8f, -1.00f,  0.000f, 1.05f, 0.95f, true);

        // Tall tapered cruciform mainmast (-25.6..-41.8 m) + TWO wide cross-yardarms + SEWIP + TACAN + 5 WSC-6 spheres
        b.emitFrustum(-91.4f, -88.2f, 27.4f, 30.0f, zDeck - 41.8f,
                      -93.4f, -86.4f, 26.2f, 31.2f, zDeck - 25.6f, kIslandHaze, mIsland);
        emitWideYardarm(-89.8f, 28.7f, zDeck - 34.8f, 9.4f, true);
        emitWideYardarm(-89.8f, 28.7f, zDeck - 39.4f, 6.4f, true);
        b.emitBox(-92.0f, -87.6f, 24.4f, 26.4f, zDeck - 29.6f, zDeck - 27.0f, kIslandHaze, mIsland);
        b.emitBox(-92.0f, -87.6f, 31.0f, 33.0f, zDeck - 29.6f, zDeck - 27.0f, kIslandHaze, mIsland);
        b.emitBox(-86.2f, -82.4f, 25.4f, 32.0f, zDeck - 27.2f, zDeck - 26.6f, kCatwalkSteel, mDarkSteel);
        emitCurvedDish(-84.0f, 28.7f, zDeck - 28.8f, 1.75f, 0.90f, +1.0f);
        b.emitOctCylinder(-89.8f, 28.7f, 0.88f, 1.00f, zDeck - 45.2f, zDeck - 41.8f, 10, kRadomeWhite, mRadome);
        b.emitRod(vsg::vec3(-89.8f, 28.7f, zDeck - 45.0f), vsg::vec3(-89.8f, 28.7f, zDeck - 48.6f), 0.09f, kSteelBright, mSteel);
        b.emitRadomeSphere(-80.2f, 26.2f, zDeck - 19.2f, 1.45f, kRadomeWhite, mRadome, zDeck - 17.0f);
        b.emitRadomeSphere(-80.2f, 31.2f, zDeck - 19.2f, 1.45f, kRadomeWhite, mRadome, zDeck - 17.0f);
        b.emitRadomeSphere(-89.8f, 24.2f, zDeck - 31.4f, 1.20f, kRadomeWhite, mRadome, zDeck - 29.6f);
        b.emitRadomeSphere(-89.8f, 33.2f, zDeck - 31.4f, 1.20f, kRadomeWhite, mRadome, zDeck - 29.6f);
        b.emitRadomeSphere(-103.4f, 28.7f, zDeck - 11.4f, 1.40f, kRadomeWhite, mRadome, zDeck - 9.0f);
        break;
    }
    }

    if (includeHullNumbers) {
        emitAllHullNumberPlacements(b, id, lay, kWhiteMark, mMark);
    }

    // ------------------------------------------------------------------------
    // 4. Weapons Sponsons (Strictly Anchored to Real Hull/Deck Edges + Inward Fairings),
    //    LSO Glass Booth, Sleek Low-Profile IFLOLS Stand, Life-Rafts, Tilly Crane & Flush AWE Hatches
    // ------------------------------------------------------------------------
    auto deckAnchorY = [&](float sx, bool starboard) noexcept -> float {
        float yp = 0.0f, ys = 0.0f;
        deckEdgesForClass(id, sx, yp, ys);
        return starboard ? ys : yp;
    };
    auto emitSponsonSupport = [&](float x0, float x1, float yIn, float yOut, float zTop, bool starboard) {
        const float xm = 0.5f * (x0 + x1);
        const HullCrossSection sSup = computeHullSection(id, xm);
        const float yHull = starboard ? sSup.stbd[4].y : sSup.port[4].y;
        const float zBot = sSup.stbd[4].z + 0.95f;
        const float out = starboard ? 1.0f : -1.0f;
        // Tuck bottom fairing strictly INWARD from the platform lip into the armored hull wall (ZERO outward wedges!)
        const float yInSafe = starboard ? std::min(yIn - 1.2f, yOut - 1.8f) : std::max(yIn + 1.2f, yOut + 1.8f);
        const float yBotOut = starboard ? std::min(yHull + 0.6f, yOut - 1.4f) : std::max(yHull - 0.6f, yOut + 1.4f);
        const float yBotIn = starboard ? std::min(yHull - 1.2f, yBotOut - 0.8f) : std::max(yHull + 1.2f, yBotOut + 0.8f);
        const float tLo = std::min(yInSafe, yOut - out * 0.15f), tHi = std::max(yInSafe, yOut - out * 0.15f);
        const float bLo = std::min(yBotIn, yBotOut), bHi = std::max(yBotIn, yBotOut);
        b.emitFrustum(x0 + 0.30f, x1 - 0.30f, tLo, tHi, zTop,
                      x0 + 1.15f, x1 - 1.15f, bLo, bHi, zBot, kHullSponson, mSponson);
    };
    auto emitSponsonRailing = [&](float x0, float x1, float yOut, float zDeckTop, bool starboard) {
        const float sgn = starboard ? 1.0f : -1.0f;
        const float yA = std::min(yOut - sgn * 0.14f, yOut), yB = std::max(yOut - sgn * 0.14f, yOut);
        b.emitBox(x0 + 0.2f, x1 - 0.2f, yA, yB, zDeckTop - 0.95f, zDeckTop - 0.84f, kSteelBright, mSteel);
        for (float sx = x0 + 0.4f; sx <= x1 - 0.3f; sx += 2.2f) {
            b.emitBox(sx - 0.05f, sx + 0.05f, yA, yB, zDeckTop - 0.95f, zDeckTop, kSteelBright, mSteel);
        }
    };

    if (id.isPlan) {
        // PLAN Type 1130 30mm 11-barrel CIWS turrets + HQ-10 18/24-cell box missile launchers
        auto emitType1130 = [&](float sx, bool starboard) {
            const float out = starboard ? 1.0f : -1.0f;
            const float sy = deckAnchorY(sx, starboard) - out * 0.6f;
            const float yOut = sy + out * 4.6f;
            const float zBase = static_cast<float>(deckSurfaceZLocal(id, sx, sy)) + 1.85f;
            b.emitBox(sx - 3.3f, sx + 3.3f, std::min(sy, yOut), std::max(sy, yOut),
                      zBase, zBase + 2.3f, kHullHaze, mHull);
            emitSponsonSupport(sx - 3.3f, sx + 3.3f, sy, yOut, zBase + 2.3f, starboard);
            emitSponsonRailing(sx - 3.3f, sx + 3.3f, yOut, zBase, starboard);
            const float cy = sy + out * 2.7f;
            b.emitFrustum(sx - 0.95f, sx + 0.95f, cy - 0.85f, cy + 0.85f, zBase - 1.85f,
                          sx - 1.25f, sx + 1.25f, cy - 1.15f, cy + 1.15f, zBase, kIslandHaze, mIsland);
            b.emitOctCylinder(sx - 0.45f, cy, 0.40f, 0.40f, zBase - 2.55f, zBase - 1.85f, 8, kCatwalkSteel, mDarkSteel);
            b.emitRod(vsg::vec3(sx, cy, zBase - 0.95f), vsg::vec3(sx + 0.4f, cy + out * 2.4f, zBase - 1.45f),
                      0.14f, kCatwalkSteel, mSteel);
        };
        auto emitHq10 = [&](float sx, bool starboard) {
            const float out = starboard ? 1.0f : -1.0f;
            const float sy = deckAnchorY(sx, starboard) - out * 0.6f;
            const float yOut = sy + out * 4.6f;
            const float zBase = static_cast<float>(deckSurfaceZLocal(id, sx, sy)) + 1.85f;
            b.emitBox(sx - 3.5f, sx + 3.5f, std::min(sy, yOut), std::max(sy, yOut),
                      zBase, zBase + 2.3f, kHullHaze, mHull);
            emitSponsonSupport(sx - 3.5f, sx + 3.5f, sy, yOut, zBase + 2.3f, starboard);
            emitSponsonRailing(sx - 3.5f, sx + 3.5f, yOut, zBase, starboard);
            const float cy = sy + out * 2.7f;
            b.emitOctCylinder(sx, cy, 0.72f, 0.88f, zBase - 1.05f, zBase, 8, kCatwalkSteel, mDarkSteel);
            b.emitFrustum(sx - 1.35f, sx + 1.35f, cy - 0.92f, cy + 0.92f, zBase - 2.55f,
                          sx - 1.05f, sx + 1.05f, cy - 0.82f, cy + 0.82f, zBase - 1.05f, kIslandHaze, mIsland);
        };
        if (id.visualClass == CarrierVisualClass::Type003FujianCv18) {
            // Type 003 Fujian (CV-18): 4x Type 1130 CIWS + 4x HQ-10 on four staggered stealth hull sponsons
            emitType1130(halfLen - 54.0f,  true);   // Fwd-Stbd
            emitHq10(halfLen - 64.0f,      true);   // Fwd-Stbd paired
            emitType1130(halfLen - 62.0f,  false);  // Fwd-Port
            emitHq10(halfLen - 72.0f,      false);  // Fwd-Port paired
            emitType1130(-halfLen + 24.0f, false);  // Aft-Port
            emitHq10(-halfLen + 34.0f,     false);  // Aft-Port paired
            emitType1130(-halfLen + 22.0f, true);   // Aft-Stbd
            emitHq10(-halfLen + 32.0f,     true);   // Aft-Stbd paired
        } else {
            // Type 001 Liaoning (CV-16) & Type 002 Shandong (CV-17):
            // 3x Type 1130 CIWS + 3x HQ-10 paired on Stern, Port, and Starboard sponsons (ZERO bow mounts!)
            emitType1130(+10.0f,           true);   // Starboard mid sponson
            emitHq10(-2.0f,                true);   // Starboard paired HQ-10
            emitType1130(-18.0f,           false);  // Port mid sponson
            emitHq10(-30.0f,               false);  // Port paired HQ-10
            emitType1130(-halfLen + 16.0f, false);  // Stern port-quarter sponson
            emitHq10(-halfLen + 16.0f,     true);   // Stern stbd-quarter sponson
        }
    } else {
        // USN Nimitz/Ford layered defense: Mk 15 Phalanx CIWS + 2x Mk 49 RIM-116 RAM + 2x Mk 29 ESSM
        auto emitCiwsSponson = [&](float sx, bool starboard) {
            const float out = starboard ? 1.0f : -1.0f;
            const float sy = deckAnchorY(sx, starboard) - out * 0.6f;
            const float yOut = sy + out * 4.8f;
            b.emitBox(sx - 3.4f, sx + 3.4f, std::min(sy, yOut), std::max(sy, yOut),
                      zDeck + 1.85f, zDeck + 4.15f, kHullHaze, mHull);
            emitSponsonSupport(sx - 3.4f, sx + 3.4f, sy, yOut, zDeck + 4.15f, starboard);
            emitSponsonRailing(sx - 3.4f, sx + 3.4f, yOut, zDeck + 1.85f, starboard);
            const float cy = sy + out * 2.8f;
            b.emitOctCylinder(sx, cy, 0.72f, 0.85f, zDeck - 1.15f, zDeck + 1.85f, 8, kRadomeWhite, mRadome);
            b.emitOctCylinder(sx, cy, 0.15f, 0.72f, zDeck - 1.95f, zDeck - 1.15f, 8, kRadomeWhite, mRadome);
            b.emitBox(sx - 0.35f, sx + 0.35f, cy - 1.15f, cy + 1.15f, zDeck + 0.25f, zDeck + 1.45f, kCatwalkSteel, mDarkSteel);
        };
        auto emitRamLauncher = [&](float sx, bool starboard) {
            const float out = starboard ? 1.0f : -1.0f;
            const float sy = deckAnchorY(sx, starboard) - out * 0.6f;
            const float yOut = sy + out * 5.0f;
            b.emitBox(sx - 3.6f, sx + 3.6f, std::min(sy, yOut), std::max(sy, yOut),
                      zDeck + 1.85f, zDeck + 4.15f, kHullHaze, mHull);
            emitSponsonSupport(sx - 3.6f, sx + 3.6f, sy, yOut, zDeck + 4.15f, starboard);
            emitSponsonRailing(sx - 3.6f, sx + 3.6f, yOut, zDeck + 1.85f, starboard);
            const float cy = sy + out * 2.9f;
            b.emitOctCylinder(sx, cy, 0.74f, 0.88f, zDeck + 0.45f, zDeck + 1.85f, 8, kCatwalkSteel, mDarkSteel);
            b.emitFrustum(sx - 1.50f, sx + 1.50f, cy - 0.92f, cy + 0.92f, zDeck - 1.30f,
                          sx - 1.30f, sx + 1.30f, cy - 0.82f, cy + 0.82f, zDeck + 0.45f, kIslandHaze, mIsland);
        };
        auto emitEssmLauncher = [&](float sx, bool starboard) {
            const float out = starboard ? 1.0f : -1.0f;
            const float sy = deckAnchorY(sx, starboard) - out * 0.6f;
            const float yOut = sy + out * 5.3f;
            b.emitBox(sx - 4.2f, sx + 4.2f, std::min(sy, yOut), std::max(sy, yOut),
                      zDeck + 2.0f, zDeck + 4.5f, kHullHaze, mHull);
            emitSponsonSupport(sx - 4.2f, sx + 4.2f, sy, yOut, zDeck + 4.5f, starboard);
            emitSponsonRailing(sx - 4.2f, sx + 4.2f, yOut, zDeck + 2.0f, starboard);
            const float cy = sy + out * 3.1f;
            b.emitOctCylinder(sx, cy, 0.92f, 1.12f, zDeck + 0.45f, zDeck + 2.0f, 8, kCatwalkSteel, mDarkSteel);
            b.emitFrustum(sx - 2.05f, sx + 2.05f, cy - 1.22f, cy + 1.22f, zDeck - 1.70f,
                          sx - 1.75f, sx + 1.75f, cy - 1.08f, cy + 1.08f, zDeck + 0.45f, kHullHaze, mHull);
        };
        // Opposing diagonal Phalanx CIWS
        emitCiwsSponson(halfLen - 56.0f, true);    // Fwd-Stbd
        emitCiwsSponson(-halfLen + 32.0f, false);  // Aft-Port
        if (id.visualClass == CarrierVisualClass::NimitzCvn68) {
            emitCiwsSponson(-halfLen + 20.0f, true); // Additional Aft-Stbd CIWS on early Nimitz
        }
        // 2x Mk 49 RIM-116 RAM (Fwd-Port & Aft-Stbd)
        emitRamLauncher(halfLen - 66.0f, false);
        emitRamLauncher(-halfLen + 34.0f, true);
        // 2x Mk 29 ESSM (Fwd-Stbd & Aft-Port)
        emitEssmLauncher(halfLen - 44.0f, true);
        emitEssmLauncher(-halfLen + 18.0f, false);
    }

    // Port-Aft LSO Platform anchored directly to real port deck edge + armored glass windbreak + railing
    {
        const float lsoX0 = -halfLen + 8.0f;
        const float lsoX1 = -halfLen + 21.0f;
        const float yEdge = deckAnchorY(0.5f * (lsoX0 + lsoX1), false);
        const float yOut = yEdge - 4.4f;
        b.emitBox(lsoX0, lsoX1, yOut, yEdge + 0.5f, zDeck + 0.55f, zDeck + 2.65f, kCatwalkSteel, mDarkSteel);
        emitSponsonSupport(lsoX0, lsoX1, yEdge + 0.5f, yOut, zDeck + 2.65f, false);
        emitSponsonRailing(lsoX0, lsoX1, yOut, zDeck + 0.55f, false);
        b.emitBox(lsoX0 + 1.2f, lsoX0 + 6.2f, yOut + 0.45f, yOut + 3.2f, zDeck - 1.35f, zDeck + 0.55f, kHullHaze, mHull);
        b.emitBox(lsoX0 + 1.4f, lsoX0 + 6.0f, yOut + 0.35f, yOut + 3.3f, zDeck - 1.25f, zDeck - 0.30f, kBridgeGlass, mGlass);
        b.emitBox(lsoX0 + 6.2f, lsoX1 - 0.6f, yOut + 0.15f, yOut + 0.50f, zDeck - 0.95f, zDeck + 0.55f, kHullHaze, mHull);
    }

    // Sleek Low-Profile Stabilized Optical Landing System Stand (USN IFLOLS / PLAN Luna mirror hood)
    // Mounted neatly on slim steel legs on an outboard port sponson bracket — ZERO bulky dumpster box on deck!
    {
        double lx = 0, ly = 0, lz = 0;
        geom.iflolsLensLocal(lx, ly, lz);
        const float fx = static_cast<float>(lx);
        const float fy = static_cast<float>(ly);
        const float fz = static_cast<float>(lz);
        const float yEdge = deckAnchorY(fx, false);
        const float yPlatOut = std::min(fy - 1.6f, yEdge - 3.0f);
        // Slim outboard catwalk mounting shelf flush with catwalk level
        b.emitBox(fx - 1.8f, fx + 1.8f, yPlatOut, yEdge + 0.6f, zDeck + 1.15f, zDeck + 2.25f, kCatwalkSteel, mDarkSteel);
        emitSponsonSupport(fx - 1.8f, fx + 1.8f, yEdge + 0.6f, yPlatOut, zDeck + 2.25f, false);
        // Twin slim steel pedestal legs supporting the stabilized Fresnel lens hood
        b.emitRod(vsg::vec3(fx, fy - 0.72f, zDeck + 1.15f), vsg::vec3(fx, fy - 0.72f, fz + 0.55f), 0.12f, kCatwalkSteel, mDarkSteel);
        b.emitRod(vsg::vec3(fx, fy + 0.72f, zDeck + 1.15f), vsg::vec3(fx, fy + 0.72f, fz + 0.55f), 0.12f, kCatwalkSteel, mDarkSteel);
        // Compact optical Fresnel lens housing (0.9 m deep x 2.1 m wide x 1.25 m tall) + light-shielding hood rim
        b.emitBox(fx - 0.45f, fx + 0.52f, fy - 1.05f, fy + 1.05f, fz - 0.62f, fz + 0.62f, kCatwalkSteel, mDarkSteel);
        b.emitBox(fx - 0.68f, fx - 0.42f, fy - 1.12f, fy + 1.12f, fz - 0.68f, fz - 0.54f, kHullHaze, mHull);
        b.emitBox(fx - 0.68f, fx - 0.42f, fy - 1.12f, fy - 1.00f, fz - 0.68f, fz + 0.66f, kHullHaze, mHull);
        b.emitBox(fx - 0.68f, fx - 0.42f, fy + 1.00f, fy + 1.12f, fz - 0.68f, fz + 0.66f, kHullHaze, mHull);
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

    // Deck Crash & Salvage Crane beside the Island (USN Caterpillar-Yellow A/S 32A-35 "Tilly" vs PLAN off-white crane)
    {
        const float tx = (id.visualClass == CarrierVisualClass::FordCvn78)
                             ? (lay.x1 + 9.0f)
                             : (id.visualClass == CarrierVisualClass::Type001LiaoningCv16 ? (lay.x0 - 6.5f)
                                : (id.visualClass == CarrierVisualClass::Type002ShandongCv17 ? (lay.x0 - 8.5f)
                                   : (id.visualClass == CarrierVisualClass::NimitzReaganCvn76 ? (lay.x0 - 9.0f)
                                      : (lay.x0 - 11.0f))));
        const float ty = 26.8f;
        const vsg::vec4 craneBody = id.isPlan ? vsg::vec4(0.80f, 0.82f, 0.84f, 1.0f) : vsg::vec4(0.92f, 0.72f, 0.08f, 1.0f);
        const vsg::vec4 craneAccent = id.isPlan ? vsg::vec4(0.24f, 0.27f, 0.30f, 1.0f) : kRedMark;
        b.emitBox(tx - 4.0f, tx + 3.4f, ty - 1.65f, ty + 1.65f, zDeck - 1.80f, zDeck - 0.55f, craneBody, mSteel);
        b.emitBox(tx - 4.6f, tx - 2.5f, ty - 1.75f, ty + 1.75f, zDeck - 2.55f, zDeck - 0.65f, craneAccent, mMark);
        b.emitBox(tx + 0.8f, tx + 3.1f, ty - 1.38f, ty + 0.35f, zDeck - 3.25f, zDeck - 1.80f, craneBody, mSteel);
        b.emitBox(tx + 1.0f, tx + 3.2f, ty - 1.44f, ty + 0.40f, zDeck - 3.10f, zDeck - 2.10f, kBridgeGlass, mGlass);
        for (float wx : {tx - 2.5f, tx + 2.1f}) {
            b.emitRod(vsg::vec3(wx, ty - 1.95f, zDeck - 0.76f), vsg::vec3(wx, ty - 1.28f, zDeck - 0.76f),
                      0.76f, kDarkStripe, mDarkSteel);
            b.emitRod(vsg::vec3(wx, ty + 1.28f, zDeck - 0.76f), vsg::vec3(wx, ty + 1.95f, zDeck - 0.76f),
                      0.76f, kDarkStripe, mDarkSteel);
        }
        const vsg::vec3 boomBase(tx - 1.8f, ty, zDeck - 2.35f);
        const vsg::vec3 boomTip(tx + 6.4f, ty - 1.1f, zDeck - 7.4f);
        b.emitRod(boomBase, boomTip, 0.38f, craneBody, mSteel);
        b.emitRod(boomBase + vsg::vec3(1.1f, 0.0f, 0.55f), (boomBase + boomTip) * 0.5f, 0.15f, kSteelBright, mSteel);
        b.emitBox(boomTip.x - 0.35f, boomTip.x + 0.35f, boomTip.y - 0.32f, boomTip.y + 0.32f,
                  boomTip.z + 0.18f, boomTip.z + 1.25f, craneAccent, mMark);
    }

    // Flush Flight-Deck Weapons Elevator (AWE) Hatches with yellow/black perimeter borders on USN carriers
    if (!id.isPlan) {
        const float zH = zDeck - 0.0055f;
        const std::array<std::pair<float, float>, 3> aweSpots =
            (id.visualClass == CarrierVisualClass::FordCvn78)
                ? std::array<std::pair<float, float>, 3>{{{-50.0f, 16.5f}, {-12.0f, 16.5f}, {+54.0f, 16.5f}}}
                : std::array<std::pair<float, float>, 3>{{{-10.0f, 16.5f}, {+18.0f, 15.5f}, {-78.0f, 17.5f}}};
        for (const auto& sp : aweSpots) {
            const float ax = sp.first, ay = sp.second;
            b.emitQuadExplicitNormal(vsg::vec3(ax - 3.6f, ay - 2.2f, zH), vsg::vec3(ax - 3.6f, ay + 2.2f, zH),
                                     vsg::vec3(ax + 3.6f, ay + 2.2f, zH), vsg::vec3(ax + 3.6f, ay - 2.2f, zH),
                                     vsg::vec3(0.0f, 0.0f, -1.0f), kYellowMark, mMark);
            b.emitQuadExplicitNormal(vsg::vec3(ax - 3.25f, ay - 1.85f, zH - 0.0012f), vsg::vec3(ax - 3.25f, ay + 1.85f, zH - 0.0012f),
                                     vsg::vec3(ax + 3.25f, ay + 1.85f, zH - 0.0012f), vsg::vec3(ax + 3.25f, ay - 1.85f, zH - 0.0012f),
                                     vsg::vec3(0.0f, 0.0f, -1.0f), kCatwalkSteel, mDarkSteel);
        }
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
    // 5. Authentic Flight Deck Markings, Continuous White Perimeter Border,
    //    Class-Faithful Catapults OR STOBAR Launch Spots & PLAN Helo Circles
    //    (Flush 5 mm lift under Reverse-Z depth precision so nose/main tires never get sliced!)
    // ------------------------------------------------------------------------
    const std::size_t markStart = vertices.size();
    const float kLift = 0.005f;
    const double halfStripW = 0.5 * geom.angledDeckWidthM;

    // Continuous crisp white deck-edge safety perimeter line tracing ALL 6 classes' exact flight-deck planform!
    {
        constexpr float kEdgeInset = 0.95f;
        for (std::size_t i = 0; i + 1 < xStations.size(); ++i) {
            const float xa = xStations[i], xb = xStations[i + 1];
            float ypA = 0, ysA = 0, ypB = 0, ysB = 0;
            deckEdgesForClass(id, xa, ypA, ysA);
            deckEdgesForClass(id, xb, ypB, ysB);
            b.emitConformingDeckSeg(id, xa, ypA + kEdgeInset, xb, ypB + kEdgeInset, 0.20f, kLift + 0.001f, kWhiteMark, mMark);
            b.emitConformingDeckSeg(id, xa, ysA - kEdgeInset, xb, ysB - kEdgeInset, 0.20f, kLift + 0.001f, kWhiteMark, mMark);
        }
        float ypBow = 0, ysBow = 0;
        deckEdgesForClass(id, halfLen - 0.8f, ypBow, ysBow);
        b.emitConformingDeckSeg(id, halfLen - 0.9f, ypBow + kEdgeInset, halfLen - 0.9f, ysBow - kEdgeInset, 0.24f, kLift + 0.001f, kWhiteMark, mMark);
    }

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
        b.emitDeckStrip(id, geom, s + 0.6, std::max(s + 0.8, e - 0.6), 0.0, 0.12, kLift + 0.0018f, kYellowMark, mMark);
    }

    // Class-accurate active arresting wire stations (3 on Ford/Reagan/Bush, 4 on Nimitz/Liaoning/Shandong/Fujian)
    for (std::size_t w = 0; w < id.wireCount && w < effects::CarrierGeometry::kWireCount; ++w) {
        const double ws = geom.wireStationAlongM(w);
        const std::size_t targetIdx = (id.wireCount == 3u) ? 1u : 2u;
        const vsg::vec4 wc = (w == targetIdx) ? kYellowMark : kWhiteMark;
        b.emitDeckStrip(id, geom, ws - 0.55, ws + 0.55, -halfStripW + 1.8, 1.5, kLift + 0.0018f, wc, mMark);
        b.emitDeckStrip(id, geom, ws - 0.55, ws + 0.55, +halfStripW - 1.8, 1.5, kLift + 0.0018f, wc, mMark);
        const auto ep = geom.wireEndpoints(w);
        // Low-profile flush deck-edge arresting wire retraction sheaves (no oversized grey cubes on deck)
        b.emitBox(static_cast<float>(ep.portX - 0.22), static_cast<float>(ep.portX + 0.22),
                  static_cast<float>(ep.portY - 0.22), static_cast<float>(ep.portY + 0.22),
                  zDeck - 0.10f, zDeck, kSteelBright, mSteel);
        b.emitBox(static_cast<float>(ep.stbdX - 0.22), static_cast<float>(ep.stbdX + 0.22),
                  static_cast<float>(ep.stbdY - 0.22), static_cast<float>(ep.stbdY + 0.22),
                  zDeck - 0.10f, zDeck, kSteelBright, mSteel);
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
                b.emitConformingDeckSeg(id, xa, ya, xb, yb, 0.12f, kLift + 0.002f, clCol, mMark);
            }

            // Flush-recessed hydraulic hold-back wheel-chock deck plates (retracted flush for launch so
            // STOBAR aircraft tires roll smoothly over the deck with zero block-through-tire clipping).
            const float zSpot = static_cast<float>(deckSurfaceZLocal(id, sp.x0, sp.y0));
            const vsg::vec4 chockSteel(0.16f, 0.17f, 0.19f, 1.0f);
            for (float latOff : {-2.15f, +2.15f}) {
                const float cx = sp.x0 + rgt.x * latOff;
                const float cy = sp.y0 + rgt.y * latOff;
                b.emitFrustum(cx - 0.52f, cx + 0.58f, cy - 0.44f, cy + 0.44f, zSpot - 0.008f,
                              cx - 0.56f, cx + 0.62f, cy - 0.48f, cy + 0.48f, zSpot, chockSteel, mSteel);
                b.emitConformingDeckSeg(id, cx - 0.56f, cy - 0.46f, cx + 0.62f, cy - 0.46f, 0.06f, kLift + 0.0025f, kYellowMark, mMark);
                b.emitConformingDeckSeg(id, cx - 0.56f, cy + 0.46f, cx + 0.62f, cy + 0.46f, 0.06f, kLift + 0.0025f, kYellowMark, mMark);
            }
            const float nx = sp.x0 + fwd.x * 5.8f, ny = sp.y0 + fwd.y * 5.8f;
            b.emitFrustum(nx - 0.40f, nx + 0.44f, ny - 0.36f, ny + 0.36f, zSpot - 0.008f,
                          nx - 0.44f, nx + 0.48f, ny - 0.40f, ny + 0.40f, zSpot, chockSteel, mSteel);

            // Authentic PLAN white helicopter landing spots along angled-deck port flank (ref_cv16: Overhead/Bow!)
            if (&sp == &spots[0]) {
                for (float hx : {-64.0f, -28.0f, +8.0f}) {
                    const float hy = -28.0f;
                    constexpr int kRingSegs = 16;
                    constexpr float kR = 4.2f;
                    for (int s = 0; s < kRingSegs; ++s) {
                        const float a0 = 2.0f * kPi * static_cast<float>(s) / static_cast<float>(kRingSegs);
                        const float a1 = 2.0f * kPi * static_cast<float>(s + 1) / static_cast<float>(kRingSegs);
                        b.emitConformingDeckSeg(id, hx + kR * std::cos(a0), hy + kR * std::sin(a0),
                                                hx + kR * std::cos(a1), hy + kR * std::sin(a1),
                                                0.16f, kLift + 0.0015f, kWhiteMark, mMark);
                    }
                }
            }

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
            const float troughLenRaw = (id.visualClass == CarrierVisualClass::Type003FujianCv18)
                ? std::min(108.0f, std::max(cat.strokeM, (halfLen - 2.0f - cat.startX) / std::max(ch, 0.5f)))
                : cat.strokeM;
            float troughLen = troughLenRaw;
            for (int iter = 0; iter < 8; ++iter) {
                const float ex = cat.startX + ch * troughLen;
                const float ey = cat.startY + sh * troughLen;
                float ypE = 0.0f, ysE = 0.0f;
                deckEdgesForClass(id, std::clamp(ex, -halfLen + 1.0f, halfLen - 1.0f), ypE, ysE);
                if (ex <= halfLen - 1.6f && ey >= ypE + 2.2f && ey <= ysE - 2.2f) break;
                troughLen *= 0.94f;
            }
            const vsg::vec3 p1 = p0 + fwd * troughLen;

            b.emitQuadExplicitNormal(p0 - rgt * 0.54f, p0 + rgt * 0.54f, p1 + rgt * 0.54f, p1 - rgt * 0.54f, up, kCatwalkSteel, mSteel);
            b.emitQuadExplicitNormal(p0 - rgt * 0.14f + up * 0.0015f, p0 + rgt * 0.14f + up * 0.0015f,
                                     p1 + rgt * 0.14f + up * 0.0015f, p1 - rgt * 0.14f + up * 0.0015f, up, kDarkStripe, mDarkSteel);

            if (id.isPlan) {
                // PLAN Type 003 Fujian (ref_cv18: Stbd Bow Aerial & Sea Trial Deck): WHITE-YELLOW-WHITE EMALS tracks
                b.emitQuadExplicitNormal(p0 + rgt * 0.88f, p0 + rgt * 1.18f, p1 + rgt * 1.18f, p1 + rgt * 0.88f, up, kYellowMark, mMark);
                b.emitQuadExplicitNormal(p0 - rgt * 1.18f, p0 - rgt * 0.88f, p1 - rgt * 0.88f, p1 - rgt * 1.18f, up, kYellowMark, mMark);
                b.emitQuadExplicitNormal(p0 + rgt * 1.48f, p0 + rgt * 1.74f, p1 + rgt * 1.74f, p1 + rgt * 1.48f, up, kWhiteMark, mMark);
                b.emitQuadExplicitNormal(p0 - rgt * 1.74f, p0 - rgt * 1.48f, p1 - rgt * 1.48f, p1 - rgt * 1.74f, up, kWhiteMark, mMark);
                for (float s = 4.0f; s < troughLen - 4.0f; s += 8.0f) {
                    const vsg::vec3 da = p0 + fwd * s;
                    const vsg::vec3 db = p0 + fwd * std::min(s + 4.0f, troughLen);
                    b.emitQuadExplicitNormal(da + rgt * 2.45f, da + rgt * 2.70f, db + rgt * 2.70f, db + rgt * 2.45f, up, kRedMark, mMark);
                    b.emitQuadExplicitNormal(da - rgt * 2.70f, da - rgt * 2.45f, db - rgt * 2.45f, db - rgt * 2.70f, up, kRedMark, mMark);
                }
            } else {
                // USN Nimitz/Ford (ref_cvn78: Bow 3/4 & ref_cvn76: Port Bow 3/4): CRISP DOUBLE PARALLEL WHITE CATAPULT TRACKS!
                b.emitQuadExplicitNormal(p0 + rgt * 0.85f, p0 + rgt * 1.32f, p1 + rgt * 1.32f, p1 + rgt * 0.85f, up, kWhiteMark, mMark);
                b.emitQuadExplicitNormal(p0 - rgt * 1.32f, p0 - rgt * 0.85f, p1 - rgt * 0.85f, p1 - rgt * 1.32f, up, kWhiteMark, mMark);
                b.emitQuadExplicitNormal(p0 + rgt * 1.78f, p0 + rgt * 2.02f, p1 + rgt * 2.02f, p1 + rgt * 1.78f, up, kWhiteMark, mMark);
                b.emitQuadExplicitNormal(p0 - rgt * 2.02f, p0 - rgt * 1.78f, p1 - rgt * 1.78f, p1 - rgt * 2.02f, up, kWhiteMark, mMark);
            }

            // Low-profile recessed catapult shuttle shoe (1.8 cm flush shoe sitting cleanly in slot; zero tire slicing)
            const vsg::vec3 sh0 = p0 + fwd * 3.85f;
            const vsg::vec3 sh1 = p0 + fwd * 4.55f;
            const vsg::vec3 shTop = up * 0.018f;
            b.emitQuadExplicitNormal(sh0 - rgt * 0.18f + shTop, sh0 + rgt * 0.18f + shTop,
                                     sh1 + rgt * 0.18f + shTop, sh1 - rgt * 0.18f + shTop, up, kSteelBright, mSteel);
            b.emitQuadExplicitNormal(sh0 - rgt * 0.13f + shTop + up * 0.002f, sh0 + rgt * 0.13f + shTop + up * 0.002f,
                                     sh0 + fwd * 0.18f + rgt * 0.13f + shTop + up * 0.002f, sh0 + fwd * 0.18f - rgt * 0.13f + shTop + up * 0.002f,
                                     up, kYellowMark, mMark);

            const vsg::vec3 jBase = p0 - fwd * 12.5f;
            emitJbdPitOutline(jBase, fwd, rgt);
        }

        // PLAN Type 003 Fujian (CV-18) iconic YELLOW BOW HELICOPTER LANDING CIRCLE ('H' + ring + crossbars)
        if (id.visualClass == CarrierVisualClass::Type003FujianCv18) {
            const float hx = halfLen - 40.0f;
            const float hy = 0.0f;
            constexpr int kRingSegs = 20;
            constexpr float kR = 5.4f;
            for (int s = 0; s < kRingSegs; ++s) {
                const float a0 = 2.0f * kPi * static_cast<float>(s) / static_cast<float>(kRingSegs);
                const float a1 = 2.0f * kPi * static_cast<float>(s + 1) / static_cast<float>(kRingSegs);
                b.emitConformingDeckSeg(id, hx + kR * std::cos(a0), hy + kR * std::sin(a0),
                                        hx + kR * std::cos(a1), hy + kR * std::sin(a1),
                                        0.20f, kLift + 0.002f, kYellowMark, mMark);
            }
            b.emitConformingDeckSeg(id, hx - 2.6f, hy - 1.8f, hx + 2.6f, hy - 1.8f, 0.24f, kLift + 0.002f, kYellowMark, mMark);
            b.emitConformingDeckSeg(id, hx - 2.6f, hy + 1.8f, hx + 2.6f, hy + 1.8f, 0.24f, kLift + 0.002f, kYellowMark, mMark);
            b.emitConformingDeckSeg(id, hx, hy - 1.8f, hx, hy + 1.8f, 0.24f, kLift + 0.002f, kYellowMark, mMark);
            b.emitConformingDeckSeg(id, hx - 12.5f, hy, hx - 5.6f, hy, 0.22f, kLift + 0.002f, kYellowMark, mMark);
            b.emitConformingDeckSeg(id, hx - 9.2f, hy - 3.2f, hx - 9.2f, hy + 3.2f, 0.20f, kLift + 0.002f, kYellowMark, mMark);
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
                                            skyFillScale, brightnessScale_));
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
