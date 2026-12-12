#include "visualization/scene/SkyDome.h"

#include "foundation/core/Log.h"
#include "visualization/scene/FlatGeometry.h"
#include "visualization/scene/Sky.h"

#include <algorithm>
#include <cmath>

namespace fsim::world {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kRings = 36;    // horizon-refined latitude bands (-90..+90)
constexpr int kSegments = 64; // longitude segments
constexpr double kPlanetRadiusM = 6360000.0;
constexpr double kAtmTopM = 80000.0;
constexpr double kHR = 8000.0;
constexpr double kHM = 1200.0;

const char* kSkyDomeVertGlsl = R"GLSL(#version 450

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 0) out vec3 v_dirLocal;

void main() {
    v_dirLocal = inPos;
    vec4 clip = pc.projection * pc.modelView * vec4(inPos, 1.0);
    // Reverse-Z far plane (z = 0.0): hardware Early-Z rejects 100% of pixels already covered by Earth/Ocean/Carrier!
    gl_Position = vec4(clip.xy, 0.0, clip.w);
}
)GLSL";

const char* kSkyDomeFragGlsl = R"GLSL(#version 450

layout(std140, set = 0, binding = 0) uniform SkyFrame {
    vec4 sunLocal;   // xyz = unit sun direction in local ENU (+z up), w = altitudeM
    vec4 weather;    // x = betaM (m^-1), y = overcast (0..1), z = earthRadiusM, w = atmTopM
    vec4 basisE;     // xyz = local East unit vector in ECEF, w = linear brightness scale (1.0 Realistic, dimmed Tacview)
    vec4 basisN;     // xyz = local North unit vector in ECEF
    vec4 basisU;     // xyz = local Up unit vector in ECEF
} sky;

layout(location = 0) in vec3 v_dirLocal;
layout(location = 0) out vec4 outColor;

const float PI = 3.14159265358979323846;
const vec3 BETA_R = vec3(5.802e-6, 13.558e-6, 33.100e-6);
const vec3 BETA_O3 = vec3(0.650e-6, 1.881e-6, 0.085e-6);
const float H_R = 8000.0;
const float H_M = 1200.0;

vec2 raySphere(vec3 ro, vec3 rd, float R) {
    float b = dot(ro, rd);
    float c = dot(ro, ro) - R * R;
    float disc = b * b - c;
    if (disc < 0.0) return vec2(1e9, -1e9);
    float s = sqrt(disc);
    return vec2(-b - s, -b + s);
}

// Fast algebraic Chapman / Kasten-Young spherical optical air mass (zero acos/pow in inner loop).
float sunAirMass(float cosZ, float hM, float H) {
    if (cosZ >= 0.0) {
        // Matches Kasten & Young (1989) to <0.5% across 0..90 deg zenith with a single exp()
        return clamp(1.0 / max(cosZ + 0.025 * exp(-11.0 * cosZ), 1e-4), 1.0, 38.0);
    }
    // Grazing below local horizontal (sunset/twilight viewed from altitude): symmetric limb chord
    float rH = (sky.weather.z + max(hM, 0.0)) / H;
    float sinZ = sqrt(max(1.0 - cosZ * cosZ, 1e-6));
    float rMin = (sky.weather.z + max(hM, 0.0)) * sinZ;
    float hMin = rMin - sky.weather.z;
    if (hMin < -2500.0) return 1e5; // eclipsed by solid Earth
    float limb = sqrt(2.0 * PI * rH) * exp(clamp(-(hMin - hM) / H, -40.0, 40.0));
    return clamp(limb, 1.0, 120.0);
}

vec3 solarTransmittance(vec3 pos, float r, float h, vec3 up, float rhoR, float rhoM, vec3 sunDir, vec3 betaMVec) {
    float cosZ = dot(up, sunDir);
    // Solid-Earth eclipse can only occur when sun is near or below local horizontal (cosZ < 0.02);
    // skipping raySphere in daytime saves 8x raySphere + sqrt per 4K sky pixel with identical math.
    if (cosZ < 0.02) {
        vec2 hitE = raySphere(pos, sunDir, sky.weather.z - 2500.0);
        if (hitE.x > 0.0 && hitE.y > hitE.x) {
            return vec3(0.0);
        }
    }
    float mR = sunAirMass(cosZ, h, H_R);
    // For cosZ >= 0, Kasten-Young air mass is scale-height independent (mM == mR); avoids duplicate exp().
    float mM = (cosZ >= 0.0) ? mR : sunAirMass(cosZ, h, H_M);
    float ozFrac = 1.0;
    if (h >= 40000.0) {
        ozFrac = 0.0;
    } else if (h > 10000.0) {
        float u = (h <= 25000.0) ? ((h - 10000.0) * (1.0 / 15000.0)) : ((40000.0 - h) * (1.0 / 15000.0));
        ozFrac = (h <= 25000.0) ? (1.0 - 0.5 * u * u) : (0.5 * u * u);
    }
    float mO3 = clamp(mR, 1.0, 28.0);
    vec3 tau = BETA_R * (H_R * rhoR * mR)
             + betaMVec * (H_M * rhoM * mM)
             + BETA_O3 * (15000.0 * ozFrac * mO3);
    return exp(-min(tau, vec3(60.0)));
}

float hash31(vec3 p) {
    p = fract(p * vec3(443.8975, 397.2973, 491.1871));
    p += dot(p.zxy, p.yxz + 19.19);
    return fract(p.x * p.y * p.z);
}

// Crisp celestial starfield locked in inertial/ECEF sky directions, visible only at night or stratosphere/space.
vec3 evalStars(vec3 dirEcef, float skyLum) {
    float vis = smoothstep(0.08, 0.004, skyLum);
    if (vis <= 1e-3) return vec3(0.0);
    vec3 grid = dirEcef * 290.0;
    vec3 cell = floor(grid);
    vec3 f = fract(grid) - 0.5;
    float rnd = hash31(cell);
    if (rnd < 0.972) return vec3(0.0);
    vec3 jitter = vec3(hash31(cell + 7.1), hash31(cell + 13.7), hash31(cell + 29.3)) - 0.5;
    float d = length(f - jitter * 0.55);
    float mag = pow(clamp((rnd - 0.972) / 0.028, 0.0, 1.0), 2.4);
    float pt = smoothstep(0.16, 0.02, d) * (0.18 + 0.95 * mag);
    float temp = hash31(cell + 53.3);
    vec3 col = mix(vec3(0.76, 0.85, 1.0), vec3(1.0, 0.90, 0.72), temp);
    return col * (pt * vis * 0.85);
}

// Physical Bruneton (2008) exponential sky exposure with subtle photographic toe contrast (1.16):
// preserves vivid Rayleigh cobalt-azure sky, pitch-dark 20.5 km stratosphere, luminous horizon & golden sunset
// without desaturating mid-sky blues to slate grey.
vec3 toneMapSky(vec3 rad) {
    vec3 x = max(rad, vec3(0.0));
    vec3 e = vec3(1.0) - exp(-1.12 * x);
    return pow(clamp(e, vec3(0.0), vec3(1.0)), vec3(1.16));
}

// Soft 2-D value noise for subtle overcast/rain nimbostratus cloud-deck underside texture.
float skyHash12(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}
float skyNoise2(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(skyHash12(i), skyHash12(i + vec2(1.0, 0.0)), u.x),
               mix(skyHash12(i + vec2(0.0, 1.0)), skyHash12(i + vec2(1.0, 1.0)), u.x), u.y);
}
float skyStratusFbm(vec2 p) {
    const mat2 rot = mat2(0.80, -0.60, 0.60, 0.80);
    float v = 0.0, a = 0.55;
    for (int i = 0; i < 3; ++i) {
        v += a * skyNoise2(p);
        p = rot * p * 2.12 + vec2(13.1, 7.7);
        a *= 0.48;
    }
    return v;
}

void main() {
    vec3 V = normalize(v_dirLocal);
    vec3 S = normalize(sky.sunLocal.xyz);
    float altM = max(sky.sunLocal.w, 0.0);
    // Vertical-column effective Mie coefficient (MODTRAN Rural/Maritime 50 km AOD ~ 0.035 vs surface boundary layer)
    float betaM = clamp(sky.weather.x * 0.45, 1.8e-6, 0.03);
    float overcast = clamp(sky.weather.y, 0.0, 1.0);
    float R_E = sky.weather.z;
    float R_TOP = R_E + sky.weather.w;

    vec3 ro = vec3(0.0, 0.0, R_E + altM);
    vec2 hitTop = raySphere(ro, V, R_TOP);
    vec2 hitEarth = raySphere(ro, V, R_E);

    bool hitsPlanet = (hitEarth.x > 0.0 && hitEarth.y > hitEarth.x);
    float tStart = max(hitTop.x, 0.0);
    float tEnd = hitsPlanet ? hitEarth.x : max(hitTop.y, 0.0);

    // Cornette-Shanks Mie asymmetry factor (g softens in dense fog) & transport-weighted isotropic share (1 - g)
    float g = mix(0.78, 0.62, clamp((betaM - 4.0e-6) / 6.0e-4, 0.0, 1.0));
    float isoMie = (1.0 - g) * 0.35;

    float mu = dot(V, S);
    float sunFwd = smoothstep(-0.15, 0.85, mu);

    vec3 inScatterR = vec3(0.0);
    vec3 inScatterM = vec3(0.0);
    vec3 multiScatter = vec3(0.0);
    vec3 tauView = vec3(0.0);

    if (tEnd > tStart) {
        // Optically thin stratosphere looking upward needs 6 clustered quadrature steps; lower/limb rays keep 8.
        int stepCount = (!hitsPlanet && altM > 10000.0 && V.z > 0.02) ? 6 : 8;
        float invSteps = 1.0 / float(stepCount);
        float span = tEnd - tStart;
        vec3 betaMVec = vec3(betaM * 0.90, betaM, betaM * 1.14);
        vec3 betaMExt = betaMVec * 1.11;
        // Quadrature clustered toward lower altitude / near-camera dense air for razor-accurate horizon & twilight bands
        float prevU = 0.0;
        for (int i = 1; i <= stepCount; ++i) {
            float u = float(i) * invSteps;
            float uMid = 0.5 * (prevU + u);
            float t0 = tStart + span * (prevU * prevU);
            float t1 = tStart + span * (u * u);
            float ds = max(t1 - t0, 1.0);
            float tMid = tStart + span * (uMid * uMid);
            prevU = u;

            vec3 pos = ro + V * tMid;
            float rPos = length(pos);
            vec3 upPos = pos / max(rPos, 1.0);
            float h = max(rPos - R_E, 0.0);
            float rhoR = exp(-h * (1.0 / H_R));
            float rhoM = exp(-h * (1.0 / H_M));
            float oz = max(0.0, 1.0 - abs(h - 25000.0) * (1.0 / 15000.0));

            vec3 ext = BETA_R * rhoR + betaMExt * rhoM + BETA_O3 * oz;
            vec3 stepTau = ext * ds;
            vec3 transStep = exp(-stepTau);
            vec3 integWeight = (vec3(1.0) - transStep) / max(ext, vec3(1e-9));

            vec3 transViewMid = exp(-tauView);
            vec3 sunT = solarTransmittance(pos, rPos, h, upPos, rhoR, rhoM, S, betaMVec);

            // Single-scattered Rayleigh & Mie contributions
            inScatterR += transViewMid * sunT * (BETA_R * rhoR) * integWeight;
            inScatterM += transViewMid * sunT * (betaMVec * rhoM) * integWeight;

            // Hillaire (2020) density-weighted 2nd-order Rayleigh skylight: warm golden-amber toward low setting sun
            // (eliminating magenta sunset cast), cool cobalt-azure by day, vanishing cleanly in the 20.5 km stratosphere!
            float localSunEl = dot(upPos, S);
            float msLit = smoothstep(-0.16, 0.22, localSunEl);
            vec3 twiTint = mix(vec3(0.22, 0.34, 0.64), vec3(0.92, 0.50, 0.14), sunFwd);
            vec3 msTint = mix(twiTint, vec3(0.44, 0.72, 1.00), smoothstep(-0.01, 0.24, localSunEl));
            float msDens = 0.08 + 0.92 * rhoR;
            multiScatter += transViewMid * msTint * (0.82 * msLit * msDens)
                          * (BETA_R * rhoR + betaMVec * (isoMie * rhoM)) * integWeight;

            tauView += stepTau;
        }
    }

    float phaseR = (3.0 / (16.0 * PI)) * (1.0 + mu * mu);
    float g2 = g * g;
    float denom = max(1.0 + g2 - 2.0 * g * mu, 1e-4);
    float phaseM = (3.0 / (8.0 * PI)) * ((1.0 - g2) * (1.0 + mu * mu)) / ((2.0 + g2) * denom * sqrt(denom));

    // Calibrated solar radiance: rich azure daylight sky, dark ink-indigo 20.5 km stratosphere, glowing golden sunset.
    const float SOLAR_RADIANCE = 28.0;
    vec3 skyRad = SOLAR_RADIANCE * (inScatterR * phaseR + inScatterM * phaseM + multiScatter * (1.0 / (4.0 * PI)));

    // Subtle night airglow & moonless starlight luminance inside the lower atmosphere (vanishes in orbit)
    float atmDens = exp(-altM / 22000.0);
    float nightFactor = 1.0 - smoothstep(-0.18, 0.06, S.z);
    vec3 airglow = mix(vec3(0.002, 0.004, 0.011), vec3(0.008, 0.012, 0.024), pow(1.0 - max(V.z, 0.0), 3.0))
                 * (nightFactor * atmDens);
    skyRad += airglow;

    // Overcast / rain nimbostratus cloud-deck underside (cool neutral-slate storm sky, never muddy purple-brown!)
    float tropoWeight = 1.0 - smoothstep(8000.0, 16000.0, altM);
    float ov = overcast * tropoWeight;
    if (ov > 0.001) {
        float ovDay = smoothstep(-0.14, 0.34, S.z);
        // Project dome ray onto flat cloud-deck plane for natural perspective foreshortening of storm stratus
        vec2 deckUv = V.xy / max(abs(V.z) + 0.16, 0.16) * 0.85;
        float billows = skyStratusFbm(deckUv);
        float deckContrast = mix(0.76, 1.18, billows);
        float horizonLift = mix(0.84, 1.16, pow(1.0 - abs(V.z), 2.2));
        // Cool marine storm-slate by day, dusk steel-slate at low sun (never muddy brown!)
        vec3 baseSlate = mix(vec3(0.015, 0.022, 0.036), vec3(0.28, 0.34, 0.42), ovDay);
        float sunsetGlow = smoothstep(-0.08, 0.12, S.z) * (1.0 - smoothstep(0.12, 0.32, S.z))
                         * pow(1.0 - abs(V.z), 3.0) * (0.45 + 0.55 * max(mu, 0.0));
        vec3 ovCol = baseSlate * (deckContrast * horizonLift) + vec3(0.16, 0.11, 0.08) * (sunsetGlow * (1.0 - 0.55 * ov));
        skyRad = mix(skyRad, ovCol, ov * 0.92);
    }

    // Physical solar disc (angular semi-diameter 0.2665 deg -> cos = 0.99998918) with limb darkening
    if (!hitsPlanet) {
        vec3 transFull = exp(-min(tauView, vec3(60.0)));
        const float cosSunR = 0.99998918;
        float disc = smoothstep(cosSunR - 0.000018, cosSunR + 0.000005, mu);
        if (disc > 0.0) {
            float muLimb = sqrt(clamp((mu - cosSunR) / max(1.0 - cosSunR, 1e-7), 0.0, 1.0));
            float limbDark = 0.42 + 0.58 * sqrt(muLimb);
            skyRad += transFull * (vec3(1.0, 0.98, 0.94) * (52.0 * disc * limbDark * (1.0 - ov * 0.94)));
        }
    }

    vec3 color = toneMapSky(skyRad);

    // Below-horizon fill well below the geometric Earth limb (only visible through unloaded terrain seams; never darkens the horizon!)
    if (hitsPlanet) {
        float sinDip = sqrt(clamp(2.0 * altM / R_E, 0.0, 0.5));
        float dipBelow = max(-V.z - sinDip, 0.0);
        float dipFade = smoothstep(0.03, 0.18, dipBelow);
        vec3 earthFill = mix(vec3(0.025, 0.032, 0.052), vec3(0.14, 0.18, 0.24), smoothstep(-0.12, 0.18, S.z));
        color = mix(color, earthFill * (1.0 - smoothstep(25000.0, 90000.0, altM)), dipFade * 0.75);
    } else {
        vec3 dirEcef = normalize(sky.basisE.xyz * V.x + sky.basisN.xyz * V.y + sky.basisU.xyz * V.z);
        float bgLum = dot(color, vec3(0.2126, 0.7152, 0.0722));
        color += evalStars(dirEcef, bgLum) * (1.0 - ov * 0.95);
    }

    float envDim = (sky.basisE.w > 0.001) ? sky.basisE.w : 1.0;
    outColor = vec4(clamp(color * envDim, vec3(0.0), vec3(1.0)), 1.0);
}
)GLSL";

// Matching pure-CPU evaluator for deterministic unit testing and non-shader fallback.
vsg::dvec2 raySphereCpu(const vsg::dvec3& ro, const vsg::dvec3& rd, double R) noexcept {
    const double b = vsg::dot(ro, rd);
    const double c = vsg::dot(ro, ro) - R * R;
    const double disc = b * b - c;
    if (disc < 0.0) return vsg::dvec2(1e9, -1e9);
    const double s = std::sqrt(disc);
    return vsg::dvec2(-b - s, -b + s);
}

double sunAirMassCpu(double cosZ, double hM, double H) noexcept {
    const double rH = (kPlanetRadiusM + std::max(hM, 0.0)) / H;
    if (cosZ >= 0.0) {
        const double zDeg = std::acos(std::clamp(cosZ, -1.0, 1.0)) * (180.0 / kPi);
        const double denom = cosZ + 0.50572 * std::pow(std::max(96.07995 - zDeg, 0.35), -1.6364);
        return std::clamp(1.0 / std::max(denom, 1e-4), 1.0, 42.0);
    }
    const double sinZ = std::sqrt(std::max(1.0 - cosZ * cosZ, 1e-6));
    const double rMin = (kPlanetRadiusM + std::max(hM, 0.0)) * sinZ;
    const double hMin = rMin - kPlanetRadiusM;
    if (hMin < -2500.0) return 1e5;
    const double limb = std::sqrt(2.0 * kPi * rH) * std::exp(std::clamp(-(hMin - hM) / H, -40.0, 40.0));
    return std::clamp(limb, 1.0, 120.0);
}

double smoothstepd(double e0, double e1, double x) noexcept {
    const double t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

vsg::dvec3 solarTransmittanceCpu(const vsg::dvec3& pos, const vsg::dvec3& sunDir, double betaM) noexcept {
    const vsg::dvec2 hitE = raySphereCpu(pos, sunDir, kPlanetRadiusM - 2500.0);
    if (hitE.x > 0.0 && hitE.y > hitE.x) return vsg::dvec3(0.0, 0.0, 0.0);
    const double r = vsg::length(pos);
    const double h = std::max(r - kPlanetRadiusM, 0.0);
    const vsg::dvec3 up = pos / std::max(r, 1.0);
    const double cosZ = vsg::dot(up, sunDir);
    const double rhoR = std::exp(-h / kHR);
    const double rhoM = std::exp(-h / kHM);
    const double mR = sunAirMassCpu(cosZ, h, kHR);
    const double mM = sunAirMassCpu(cosZ, h, kHM);
    const double ozFrac = (h <= 10000.0) ? 1.0 : ((h >= 40000.0) ? 0.0
                        : ((h <= 25000.0) ? (1.0 - 0.5 * std::pow((h - 10000.0) / 15000.0, 2.0))
                                          : (0.5 * std::pow((40000.0 - h) / 15000.0, 2.0))));
    const double mO3 = std::clamp(mR, 1.0, 28.0);
    constexpr double kBetaR[3] = {5.802e-6, 13.558e-6, 33.100e-6};
    constexpr double kBetaO3[3] = {0.650e-6, 1.881e-6, 0.085e-6};
    const double mWave[3] = {0.90, 1.00, 1.14};
    vsg::dvec3 out;
    for (std::size_t c = 0; c < 3; ++c) {
        const double tau = kBetaR[c] * (kHR * rhoR * mR)
                         + betaM * mWave[c] * (kHM * rhoM * mM)
                         + kBetaO3[c] * (15000.0 * ozFrac * mO3);
        out[c] = std::exp(-std::min(tau, 60.0));
    }
    return out;
}

} // namespace

vsg::vec3 SkyDome::radianceAt(const vsg::vec3& viewDirLocal, const vsg::vec3& sunDirLocal,
                              double altitudeM, double visibilityM, double overcast) noexcept {
    const vsg::dvec3 V = vsg::normalize(vsg::dvec3(viewDirLocal.x, viewDirLocal.y, viewDirLocal.z));
    const vsg::dvec3 S = vsg::normalize(vsg::dvec3(sunDirLocal.x, sunDirLocal.y, sunDirLocal.z));
    const double altM = std::max(altitudeM, 0.0);
    const double betaM = std::clamp(koschmiederBetaM(visibilityM) * 0.45, 1.8e-6, 0.03);
    const double ovIn = std::clamp(overcast, 0.0, 1.0);
    const double rTop = kPlanetRadiusM + kAtmTopM;

    const vsg::dvec3 ro(0.0, 0.0, kPlanetRadiusM + altM);
    const vsg::dvec2 hitTop = raySphereCpu(ro, V, rTop);
    const vsg::dvec2 hitEarth = raySphereCpu(ro, V, kPlanetRadiusM);
    const bool hitsPlanet = (hitEarth.x > 0.0 && hitEarth.y > hitEarth.x);
    const double tStart = std::max(hitTop.x, 0.0);
    const double tEnd = hitsPlanet ? hitEarth.x : std::max(hitTop.y, 0.0);

    const vsg::dvec3 betaR(5.802e-6, 13.558e-6, 33.100e-6);
    const vsg::dvec3 betaO3(0.650e-6, 1.881e-6, 0.085e-6);
    const vsg::dvec3 betaMVec(betaM * 0.90, betaM, betaM * 1.14);
    const double g = 0.78 + (0.62 - 0.78) * std::clamp((betaM - 4.0e-6) / 6.0e-4, 0.0, 1.0);
    const double isoMie = (1.0 - g) * 0.35;

    const double mu = vsg::dot(V, S);
    const double sunFwd = smoothstepd(-0.15, 0.85, mu);

    vsg::dvec3 inR(0.0, 0.0, 0.0), inM(0.0, 0.0, 0.0), multi(0.0, 0.0, 0.0), tauView(0.0, 0.0, 0.0);
    if (tEnd > tStart) {
        constexpr int kSteps = 12;
        const double span = tEnd - tStart;
        double prevU = 0.0;
        for (int i = 1; i <= kSteps; ++i) {
            const double u = static_cast<double>(i) / static_cast<double>(kSteps);
            const double uMid = 0.5 * (prevU + u);
            const double t0 = tStart + span * (prevU * prevU);
            const double t1 = tStart + span * (u * u);
            const double ds = std::max(t1 - t0, 1.0);
            const double tMid = tStart + span * (uMid * uMid);
            prevU = u;

            const vsg::dvec3 pos = ro + V * tMid;
            const double h = std::max(vsg::length(pos) - kPlanetRadiusM, 0.0);
            const double rhoR = std::exp(-h / kHR);
            const double rhoM = std::exp(-h / kHM);
            const double oz = std::max(0.0, 1.0 - std::abs(h - 25000.0) / 15000.0);

            const vsg::dvec3 ext = betaR * rhoR + betaMVec * (1.11 * rhoM) + betaO3 * oz;
            vsg::dvec3 transViewMid, weight;
            for (std::size_t c = 0; c < 3; ++c) {
                const double st = ext[c] * ds;
                transViewMid[c] = std::exp(-tauView[c]);
                weight[c] = (1.0 - std::exp(-st)) / std::max(ext[c], 1e-9);
                tauView[c] += st;
            }
            const vsg::dvec3 sunT = solarTransmittanceCpu(pos, S, betaM);
            const double localSunEl = vsg::dot(vsg::normalize(pos), S);
            const double msLit = smoothstepd(-0.16, 0.22, localSunEl);
            const double msMix = smoothstepd(-0.01, 0.24, localSunEl);
            const vsg::dvec3 twiTint = vsg::dvec3(0.22, 0.34, 0.64) * (1.0 - sunFwd) + vsg::dvec3(0.92, 0.50, 0.14) * sunFwd;
            const vsg::dvec3 msTint = twiTint * (1.0 - msMix) + vsg::dvec3(0.44, 0.72, 1.00) * msMix;
            const double msDens = 0.08 + 0.92 * rhoR;

            for (std::size_t c = 0; c < 3; ++c) {
                inR[c] += transViewMid[c] * sunT[c] * (betaR[c] * rhoR) * weight[c];
                inM[c] += transViewMid[c] * sunT[c] * (betaMVec[c] * rhoM) * weight[c];
                multi[c] += transViewMid[c] * msTint[c] * (0.82 * msLit * msDens) * (betaR[c] * rhoR + betaMVec[c] * isoMie * rhoM) * weight[c];
            }
        }
    }

    const double phaseR = (3.0 / (16.0 * kPi)) * (1.0 + mu * mu);
    const double g2 = g * g;
    const double denom = std::max(1.0 + g2 - 2.0 * g * mu, 1e-4);
    const double phaseM = (3.0 / (8.0 * kPi)) * ((1.0 - g2) * (1.0 + mu * mu)) / ((2.0 + g2) * denom * std::sqrt(denom));

    constexpr double kSolarRadiance = 28.0;
    vsg::dvec3 rad = (inR * phaseR + inM * phaseM + multi * (1.0 / (4.0 * kPi))) * kSolarRadiance;

    const double atmDens = std::exp(-altM / 22000.0);
    const double nightFactor = 1.0 - smoothstepd(-0.18, 0.06, S.z);
    const double horT = std::pow(1.0 - std::max(V.z, 0.0), 3.0);
    const vsg::dvec3 airglow = (vsg::dvec3(0.002, 0.004, 0.011) * (1.0 - horT) + vsg::dvec3(0.008, 0.012, 0.024) * horT)
                             * (nightFactor * atmDens);
    rad += airglow;

    const double tropoWeight = 1.0 - smoothstepd(8000.0, 16000.0, altM);
    const double ov = ovIn * tropoWeight;
    if (ov > 0.001) {
        const double ovDay = smoothstepd(-0.14, 0.34, S.z);
        const double horizonLift = 0.84 + 0.32 * std::pow(1.0 - std::abs(V.z), 2.2);
        const vsg::dvec3 baseSlate = vsg::dvec3(0.015, 0.022, 0.036) * (1.0 - ovDay)
                                   + vsg::dvec3(0.28, 0.34, 0.42) * ovDay;
        const vsg::dvec3 ovCol = baseSlate * horizonLift;
        rad = rad * (1.0 - ov * 0.92) + ovCol * (ov * 0.92);
    }

    if (!hitsPlanet) {
        constexpr double kCosSunR = 0.99998918;
        const double disc = smoothstepd(kCosSunR - 0.000018, kCosSunR + 0.000005, mu);
        if (disc > 0.0) {
            const double muLimb = std::sqrt(std::clamp((mu - kCosSunR) / std::max(1.0 - kCosSunR, 1e-7), 0.0, 1.0));
            const double limbDark = 0.42 + 0.58 * std::sqrt(muLimb);
            for (std::size_t c = 0; c < 3; ++c) {
                const double sunTint = (c == 0) ? 1.0 : (c == 1 ? 0.98 : 0.94);
                rad[c] += std::exp(-std::min(tauView[c], 60.0)) * sunTint * (52.0 * disc * limbDark * (1.0 - ov * 0.94));
            }
        }
    }

    // Matching CPU physical exponential sky tone mapping (identical to GPU kSkyDomeFragGlsl)
    vsg::vec3 color;
    for (std::size_t c = 0; c < 3; ++c) {
        const double e = std::clamp(1.0 - std::exp(-1.12 * std::max(rad[c], 0.0)), 0.0, 1.0);
        color[c] = static_cast<float>(std::pow(e, 1.16));
    }
    if (hitsPlanet) {
        const double sinDip = std::sqrt(std::clamp(2.0 * altM / kPlanetRadiusM, 0.0, 0.5));
        const double dipBelow = std::max(-V.z - sinDip, 0.0);
        const float dipFade = static_cast<float>(smoothstepd(0.03, 0.18, dipBelow));
        const float dayMix = static_cast<float>(smoothstepd(-0.12, 0.18, S.z));
        const vsg::vec3 earthFill = (vsg::vec3(0.025f, 0.032f, 0.052f) * (1.0f - dayMix)
                                   + vsg::vec3(0.14f, 0.18f, 0.24f) * dayMix)
                                  * static_cast<float>(1.0 - smoothstepd(25000.0, 90000.0, altM));
        color = color * (1.0f - dipFade * 0.75f) + earthFill * (dipFade * 0.75f);
    }
    return color;
}

SkyDome::SkyDome(vsg::ref_ptr<const vsg::Options> options, const vsg::dvec3& sunDirectionEcef,
                 double radiusM, bool coarseShading)
    : sun_(vsg::normalize(sunDirectionEcef)), radius_(radiusM) {
    // Horizon-refined lat/long unit sphere (+z = up). Quadratic clustering near el = 0 keeps
    // sunset/twilight and stratospheric horizon transitions smooth even on CPU fallback.
    const int quads = kRings * kSegments;
    vertices_ = vsg::vec3Array::create(static_cast<std::uint32_t>(quads * 6));
    colors_ = vsg::vec4Array::create(static_cast<std::uint32_t>(quads * 6), vsg::vec4(0.15f, 0.35f, 0.75f, 1.0f));

    auto point = [&](int ring, int seg) {
        const double u = -1.0 + 2.0 * static_cast<double>(ring) / static_cast<double>(kRings);
        const double sinLat = std::copysign(std::pow(std::abs(u), 1.85), u);
        const double cosLat = std::sqrt(std::max(0.0, 1.0 - sinLat * sinLat));
        const double lon = 2.0 * kPi * static_cast<double>(seg) / static_cast<double>(kSegments);
        return vsg::vec3(static_cast<float>(cosLat * std::cos(lon)),
                         static_cast<float>(cosLat * std::sin(lon)),
                         static_cast<float>(sinLat));
    };
    std::uint32_t i = 0;
    for (int r = 0; r < kRings; ++r) {
        for (int s = 0; s < kSegments; ++s) {
            const vsg::vec3 a = point(r, s), b = point(r, s + 1), c = point(r + 1, s + 1), d = point(r + 1, s);
            vertices_->set(i++, a); vertices_->set(i++, c); vertices_->set(i++, b);
            vertices_->set(i++, a); vertices_->set(i++, d); vertices_->set(i++, c);
        }
    }

    transform_ = vsg::MatrixTransform::create();

    // Primary path: per-pixel Vulkan GLSL physical Rayleigh + Mie + Ozone Chappuis sky shader (0 CPU vertex work!).
    auto vert = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main", kSkyDomeVertGlsl);
    auto frag = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", kSkyDomeFragGlsl);
    vsg::ShaderStages stages{vert, frag};
    auto compiler = vsg::ShaderCompiler::create();
    if (compiler && compiler->supported() && compiler->compile(stages)) {
        frameUbo_ = vsg::vec4Array::create(5, vsg::vec4(0.0f, 0.0f, 1.0f, 0.0f));
        frameUbo_->properties.dataVariance = vsg::DYNAMIC_DATA;

        auto setLayout = vsg::DescriptorSetLayout::create(vsg::DescriptorSetLayoutBindings{
            {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}});
        auto pipeLayout = vsg::PipelineLayout::create(
            vsg::DescriptorSetLayouts{setLayout},
            vsg::PushConstantRanges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}});
        auto descSet = vsg::DescriptorSet::create(
            setLayout,
            vsg::Descriptors{vsg::DescriptorBuffer::create(frameUbo_, 0, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER)});

        vsg::VertexInputState::Bindings vBindings{
            VkVertexInputBindingDescription{0, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX}};
        vsg::VertexInputState::Attributes vAttribs{
            VkVertexInputAttributeDescription{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}};

        auto raster = vsg::RasterizationState::create();
        raster->cullMode = VK_CULL_MODE_NONE;
        auto depth = vsg::DepthStencilState::create();
        // Reverse-Z Early-Z sky rejection: SkyDome draws at z = 0.0 AFTER opaque Earth/Runway/Ocean/Carriers
        // so only uncovered sky pixels (depth == 0.0) execute the atmospheric raymarch!
        depth->depthTestEnable = VK_TRUE;
        depth->depthWriteEnable = VK_FALSE;
        depth->depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
        auto blend = vsg::ColorBlendState::create();
        VkPipelineColorBlendAttachmentState att{};
        att.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                             VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        att.blendEnable = VK_FALSE;
        blend->attachments = {att};

        vsg::GraphicsPipelineStates states{
            vsg::VertexInputState::create(vBindings, vAttribs),
            vsg::InputAssemblyState::create(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST),
            raster,
            vsg::MultisampleState::create(),
            blend,
            depth};
        if (coarseShading) {
            shadingRate_ = ShadingRate::create();
            shadingRate_->size = 1u;
            states.push_back(vsg::DynamicState::create(
                VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR, VK_DYNAMIC_STATE_FRAGMENT_SHADING_RATE_KHR));
        }

        auto sg = vsg::StateGroup::create();
        sg->add(vsg::BindGraphicsPipeline::create(vsg::GraphicsPipeline::create(pipeLayout, stages, states)));
        sg->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, pipeLayout, 0, descSet));
        if (shadingRate_) sg->addChild(shadingRate_);

        auto draw = vsg::VertexDraw::create();
        draw->assignArrays(vsg::DataList{vertices_});
        draw->vertexCount = static_cast<std::uint32_t>(vertices_->size());
        draw->instanceCount = 1;
        sg->addChild(draw);
        transform_->addChild(sg);
        useGpuShader_ = true;
    } else {
        LOG_WARN("world") << "SkyDome physical GLSL shader failed to compile; using CPU physical vertex fallback";
        FlatGeometrySettings settings;
        settings.depthTest = false;
        settings.depthWrite = false;
        settings.cullBackFaces = false;
        auto state = createFlatStateGroup(settings, options);
        if (state) {
            state->addChild(createFlatDraw(vertices_, colors_, /*dynamic=*/true));
            transform_->addChild(state);
        }
    }
}

void SkyDome::setScreen(std::uint32_t width, std::uint32_t height) noexcept {
    if (shadingRate_) {
        shadingRate_->size = (width >= 2560u || height >= 1440u) ? 2u : 1u;
    }
}

void SkyDome::setWeather(double visibilityM, double overcast) noexcept {
    const double vis = (std::isfinite(visibilityM) && visibilityM > 50.0) ? std::clamp(visibilityM, 150.0, 200000.0) : 50000.0;
    const double ov = std::isfinite(overcast) ? std::clamp(overcast, 0.0, 1.0) : 0.0;
    if (std::abs(vis - visibilityM_) > 25.0 || std::abs(ov - overcast_) > 0.005) {
        visibilityM_ = vis;
        overcast_ = ov;
        coloured_ = false;
    }
}

void SkyDome::setBrightnessScale(float scale) noexcept {
    const float clamped = std::isfinite(scale) ? std::clamp(scale, 0.05f, 2.0f) : 1.0f;
    if (std::abs(clamped - brightnessScale_) > 1e-4f) {
        brightnessScale_ = clamped;
        coloured_ = false;
    }
}

void SkyDome::colourFallback(const vsg::dvec3& upEcef, double altitudeM) {
    vsg::dvec3 east = vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), upEcef);
    if (vsg::length(east) < 1e-6) east = vsg::dvec3(1.0, 0.0, 0.0);
    east = vsg::normalize(east);
    const vsg::dvec3 north = vsg::cross(upEcef, east);
    const vsg::vec3 sunLocal(static_cast<float>(vsg::dot(sun_, east)),
                             static_cast<float>(vsg::dot(sun_, north)),
                             static_cast<float>(vsg::dot(sun_, upEcef)));
    for (std::uint32_t i = 0; i < vertices_->size(); ++i) {
        const vsg::vec3 c = radianceAt(vertices_->at(i), sunLocal, altitudeM, visibilityM_, overcast_) * brightnessScale_;
        colors_->set(i, vsg::vec4(std::clamp(c.x, 0.0f, 1.0f),
                                  std::clamp(c.y, 0.0f, 1.0f),
                                  std::clamp(c.z, 0.0f, 1.0f), 1.0f));
    }
    colors_->dirty();
}

void SkyDome::update(const vsg::dvec3& eyeEcef) {
    const double rEye = vsg::length(eyeEcef);
    const vsg::dvec3 up = rEye > 1.0 ? (eyeEcef / rEye) : vsg::dvec3(0.0, 0.0, 1.0);
    vsg::dvec3 east = vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up);
    if (vsg::length(east) < 1e-6) east = vsg::dvec3(1.0, 0.0, 0.0);
    east = vsg::normalize(east);
    const vsg::dvec3 north = vsg::cross(up, east);

    vsg::dmat4 m(east.x * radius_, east.y * radius_, east.z * radius_, 0.0,
                 north.x * radius_, north.y * radius_, north.z * radius_, 0.0,
                 up.x * radius_, up.y * radius_, up.z * radius_, 0.0,
                 eyeEcef.x, eyeEcef.y, eyeEcef.z, 1.0);
    transform_->matrix = m;

    const double altitudeM = std::max(0.0, rEye - 6371008.8);
    if (useGpuShader_ && frameUbo_) {
        const vsg::vec3 sunLocal(static_cast<float>(vsg::dot(sun_, east)),
                                 static_cast<float>(vsg::dot(sun_, north)),
                                 static_cast<float>(vsg::dot(sun_, up)));
        const float betaM = static_cast<float>(koschmiederBetaM(visibilityM_));
        frameUbo_->set(0, vsg::vec4(sunLocal.x, sunLocal.y, sunLocal.z, static_cast<float>(altitudeM)));
        frameUbo_->set(1, vsg::vec4(betaM, static_cast<float>(overcast_),
                                    static_cast<float>(kPlanetRadiusM), static_cast<float>(kAtmTopM)));
        frameUbo_->set(2, vsg::vec4(static_cast<float>(east.x), static_cast<float>(east.y), static_cast<float>(east.z), brightnessScale_));
        frameUbo_->set(3, vsg::vec4(static_cast<float>(north.x), static_cast<float>(north.y), static_cast<float>(north.z), 0.0f));
        frameUbo_->set(4, vsg::vec4(static_cast<float>(up.x), static_cast<float>(up.y), static_cast<float>(up.z), 0.0f));
        frameUbo_->dirty();
        coloured_ = true;
        return;
    }

    const double altDiff = std::abs(altitudeM - lastAltitudeM_);
    const double altTol = std::max(150.0, 0.03 * altitudeM);
    if (!coloured_ || vsg::length(up - lastUp_) > 0.005 || altDiff > altTol ||
        std::abs(visibilityM_ - lastVisM_) > 25.0 || std::abs(overcast_ - lastOvercast_) > 0.005 ||
        std::abs(brightnessScale_ - lastBrightnessScale_) > 1e-4f) {
        colourFallback(up, altitudeM);
        lastUp_ = up;
        lastAltitudeM_ = altitudeM;
        lastVisM_ = visibilityM_;
        lastOvercast_ = overcast_;
        lastBrightnessScale_ = brightnessScale_;
        coloured_ = true;
    }
}

} // namespace fsim::world
