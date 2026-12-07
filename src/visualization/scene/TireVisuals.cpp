#include "visualization/scene/TireVisuals.h"

#include "foundation/core/Log.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <limits>

namespace fsim::world {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Embedded GLSL shaders so both flightsim-viewer and offscreen Vision cameras
// compile the exact tire deformation PBR shader with zero external asset dependency.
const char* kTireVertGlsl = R"GLSL(#version 450

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(std140, set = 0, binding = 0) uniform TireUbo {
    vec4 groundPlaneLocal; // xyz = unit ground-up normal in NON-SPINNING wheel-rest frame, w = axle height above ground (m)
    vec4 tireDeform;       // x = tireRadius (m), y = rimRadius (m), z = deflectionM (m), w = bulgeFactor
    vec4 sunDirLocal;      // xyz = sun direction in NON-SPINNING wheel-rest frame, w = daylight (0..1)
    vec4 skyUpLocal;       // xyz = sky-up direction in NON-SPINNING wheel-rest frame, w = sunIntensity
    vec4 spinParams;       // x = spinAngleRad around exact geometric local +X axle, y = maxDeflM, zw = reserved
} ubo;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUv;    // x = tireCenterX, y >= 0 => rubber roughness; y < 0 => rigid metal -(floor(met*10) + rough)
layout(location = 3) in vec4 inColor; // rgb = linear base albedo, a = baked AO

layout(location = 0) out vec3 v_normalLocal;
layout(location = 1) out vec3 v_viewDirLocal;
layout(location = 2) out vec4 v_colorAo;
layout(location = 3) out vec4 v_matParams; // x = metallic, y = roughness, z = isRubber, w = contactAO
layout(location = 4) out vec3 v_posLocal;

void main() {
    // 1) Spin strictly around exact geometric tire center (y = 0, z = 0) along local +X axle in the
    //    NON-SPINNING rest frame so ground deformation & lighting are 100% immune to multi-frame UBO races.
    float spin = ubo.spinParams.x;
    float cs = cos(spin);
    float sn = sin(spin);
    vec3 p = vec3(inPos.x, cs * inPos.y - sn * inPos.z, sn * inPos.y + cs * inPos.z);
    vec3 n = normalize(vec3(inNormal.x, cs * inNormal.y - sn * inNormal.z, sn * inNormal.y + cs * inNormal.z));
    float isRubber = (inUv.y >= 0.0) ? 1.0 : 0.0;
    float metallic = 0.02;
    float roughness = 0.85;
    if (isRubber > 0.5) {
        roughness = clamp(inUv.y, 0.35, 0.98);
    } else {
        float packed = -inUv.y;
        metallic = clamp(floor(packed) * 0.1, 0.0, 1.0);
        roughness = clamp(fract(packed), 0.08, 0.95);
    }

    float contactAO = 1.0;
    float defl = ubo.tireDeform.z;
    if (isRubber > 0.5 && defl > 1e-4) {
        vec3 gN = ubo.groundPlaneLocal.xyz;
        float gD = ubo.groundPlaneLocal.w;
        float R = max(ubo.tireDeform.x, 0.02);
        float rimR = clamp(ubo.tireDeform.y, 0.01, R * 0.85);
        float bulgeK = ubo.tireDeform.w;
        float sideH = max(R - rimR, 0.015);
        float maxDefl = max(ubo.spinParams.y, defl);

        float h = dot(gN, p) + gD;
        float rad = length(p.yz);
        float rimFrac = clamp((rad - rimR) / sideH, 0.0, 1.0);
        vec3 radDir = (rad > 1e-4) ? vec3(0.0, p.y / rad, p.z / rad) : -gN;
        float downness = clamp(-dot(radDir, gN), 0.0, 1.0);

        // 2) Smooth C1 transition into flat ground contact patch + bounded anti-penetration floor clamp
        float softBand = max(1.85 * defl, 0.014);
        if (h < softBand) {
            float t = clamp(1.0 - h / softBand, 0.0, 1.0);
            float smoothLift = 0.24 * defl * t * t * rimFrac;
            float hAfter = h + smoothLift;
            float floorLift = clamp(0.0015 - hAfter, 0.0, maxDefl * 1.15);
            p += gN * (smoothLift + floorLift);
            float patchMask = clamp((0.012 - h) / 0.018, 0.0, 1.0);
            n = normalize(mix(n, -gN, patchMask * 0.88));
        }

        // 3) Volume-conserving lateral sidewall bulge around THIS tire's axial center (inUv.x)
        float dx = p.x - inUv.x;
        float wallBell = sin(3.14159265 * pow(rimFrac, 0.85));
        float bulgeAmp = bulgeK * defl * wallBell * pow(downness, 2.2);
        p.x += sign(dx) * bulgeAmp * smoothstep(0.004, 0.030, abs(dx));

        contactAO = mix(0.42, 1.0, smoothstep(0.0, 0.20 * R, max(h, 0.0)));
    }

    vec4 viewPos = pc.modelView * vec4(p, 1.0);
    // Transform camera eye direction into wheel-rest space via transpose of orthonormal upper 3x3 of modelView
    mat3 mv3 = mat3(pc.modelView);
    v_viewDirLocal = normalize(transpose(mv3) * (-viewPos.xyz));
    v_normalLocal = n;
    v_colorAo = inColor;
    v_matParams = vec4(metallic, roughness, isRubber, contactAO);
    v_posLocal = inPos; // material-locked coordinates so rubber grain spins naturally with the tire
    gl_Position = pc.projection * viewPos;
}
)GLSL";

const char* kTireFragGlsl = R"GLSL(#version 450

layout(std140, set = 0, binding = 0) uniform TireUbo {
    vec4 groundPlaneLocal;
    vec4 tireDeform;
    vec4 sunDirLocal;      // xyz = sun direction in NON-SPINNING wheel-rest frame, w = daylight (0..1)
    vec4 skyUpLocal;       // xyz = sky-up direction in NON-SPINNING wheel-rest frame, w = sunIntensity
    vec4 spinParams;       // x = spinAngleRad, y = maxDeflM
} ubo;

layout(location = 0) in vec3 v_normalLocal;
layout(location = 1) in vec3 v_viewDirLocal;
layout(location = 2) in vec4 v_colorAo;
layout(location = 3) in vec4 v_matParams; // x = metallic, y = roughness, z = isRubber, w = contactAO
layout(location = 4) in vec3 v_posLocal;

layout(location = 0) out vec4 outColor;

float hash31(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}

void main() {
    vec3 N = normalize(v_normalLocal);
    if (!gl_FrontFacing) N = -N;
    vec3 V = normalize(v_viewDirLocal);
    vec3 L = normalize(ubo.sunDirLocal.xyz);
    vec3 U = normalize(ubo.skyUpLocal.xyz);
    float daylight = clamp(ubo.sunDirLocal.w, 0.05, 1.0);
    float sunScale = max(ubo.skyUpLocal.w, 0.15);

    vec3 baseCol = v_colorAo.rgb;
    float ao = v_colorAo.a * v_matParams.w;
    float metallic = v_matParams.x;
    float roughness = v_matParams.y;
    bool isRubber = v_matParams.z > 0.5;

    // Subtle molded vulcanized rubber micro-grain & radial sidewall rings (spins naturally with wheel!)
    if (isRubber) {
        float rad = length(v_posLocal.yz);
        float ang = atan(v_posLocal.z, v_posLocal.y);
        float fineGrain = hash31(floor(v_posLocal * 180.0)) - 0.5;
        float sidewallRib = 0.5 + 0.5 * sin(rad * 220.0);
        float radialVent = 0.5 + 0.5 * sin(ang * 48.0);
        baseCol *= (1.0 + 0.07 * fineGrain + 0.03 * sidewallRib * radialVent);
    }

    vec3 F0 = mix(vec3(0.04), baseCol, metallic);
    vec3 diffCol = baseCol * (1.0 - metallic);

    float ndl = max(dot(N, L), 0.0);
    float ndv = max(dot(N, V), 0.001);
    vec3 H = normalize(L + V);
    float ndh = max(dot(N, H), 0.0);
    float vdh = max(dot(V, H), 0.0);

    // GGX microfacet specular matching AviationPbr
    float a = max(roughness * roughness, 0.02);
    float a2 = a * a;
    float denom = ndh * ndh * (a2 - 1.0) + 1.0;
    float D = a2 / (3.14159265 * denom * denom + 1e-6);
    float k = (roughness + 1.0);
    k = (k * k) / 8.0;
    float G = (ndv / (ndv * (1.0 - k) + k)) * (ndl / (ndl * (1.0 - k) + k + 1e-5));
    vec3 F = F0 + (vec3(1.0) - F0) * pow(1.0 - vdh, 5.0);
    vec3 specBrdf = (D * G * F) / max(4.0 * ndv * ndl, 0.001);

    vec3 sunCol = vec3(1.18, 1.13, 1.06) * sunScale * daylight;
    vec3 direct = (diffCol / 3.14159265 + specBrdf) * sunCol * ndl;

    // Aviation sky/ground hemisphere IBL matching AviationPbr.cpp
    vec3 Rvec = reflect(-V, N);
    float rUp = dot(Rvec, U);
    float nUp = dot(N, U);
    vec3 skyCol = vec3(0.42, 0.54, 0.72) * daylight;
    vec3 groundCol = vec3(0.16, 0.16, 0.15) * daylight;
    vec3 hemiDiff = mix(groundCol, skyCol, 0.5 + 0.5 * nUp);
    vec3 envRefl = mix(groundCol * 1.3, mix(vec3(0.55, 0.62, 0.72) * daylight, skyCol * 1.45, clamp(rUp, 0.0, 1.0)),
                       smoothstep(-0.2, 0.25, rUp));
    vec3 Fenv = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(1.0 - ndv, 5.0);
    float specWeight = mix(1.0, 0.28, roughness * roughness);

    vec3 ambient = diffCol * hemiDiff * 0.62 * ao + Fenv * envRefl * specWeight * ao;
    vec3 color = direct * (0.45 + 0.55 * ao) + ambient;
    outColor = vec4(color, 1.0);
}
)GLSL";

float packMetalMaterial(float metallic, float roughness) noexcept {
    const int mBucket = std::clamp(static_cast<int>(std::round(metallic * 10.0f)), 0, 10);
    const float rClamped = std::clamp(roughness, 0.08f, 0.92f);
    return -(static_cast<float>(mBucket) + rClamped);
}

struct CrossPt {
    float x;       // offset from tire centerline (m)
    float r;       // radius from axle (m)
    float nx;      // outward profile normal x
    float nr;      // outward profile normal r
    vsg::vec3 col; // linear albedo
    float ao;      // baked AO
    float matUvY;  // >= 0 rubber roughness, < 0 packed rigid metal
};

void emitLatheStrip(const std::vector<CrossPt>& profile,
                    int segs,
                    float tireCenterX,
                    std::vector<vsg::vec3>& pos,
                    std::vector<vsg::vec3>& norm,
                    std::vector<vsg::vec2>& uv,
                    std::vector<vsg::vec4>& col,
                    std::vector<std::uint32_t>& idx) {
    if (profile.size() < 2 || segs < 8) return;
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size());
    const std::size_t m = profile.size();
    for (int s = 0; s < segs; ++s) {
        const double ang = 2.0 * kPi * static_cast<double>(s) / static_cast<double>(segs);
        const float ca = static_cast<float>(std::cos(ang));
        const float sa = static_cast<float>(std::sin(ang));
        for (std::size_t k = 0; k < m; ++k) {
            const auto& p = profile[k];
            pos.emplace_back(tireCenterX + p.x, p.r * ca, p.r * sa);
            const float nl = std::hypot(p.nx, p.nr);
            const float nxx = nl > 1e-5f ? p.nx / nl : 0.0f;
            const float nrr = nl > 1e-5f ? p.nr / nl : 1.0f;
            norm.emplace_back(nxx, nrr * ca, nrr * sa);
            uv.emplace_back(tireCenterX, p.matUvY);
            col.emplace_back(p.col.x, p.col.y, p.col.z, p.ao);
        }
    }
    for (int s = 0; s < segs; ++s) {
        const int sNext = (s + 1) % segs;
        const std::uint32_t r0 = base + static_cast<std::uint32_t>(s * static_cast<int>(m));
        const std::uint32_t r1 = base + static_cast<std::uint32_t>(sNext * static_cast<int>(m));
        for (std::size_t k = 0; k + 1 < m; ++k) {
            const std::uint32_t a = r0 + static_cast<std::uint32_t>(k);
            const std::uint32_t b = a + 1u;
            const std::uint32_t c = r1 + static_cast<std::uint32_t>(k);
            const std::uint32_t d = c + 1u;
            idx.push_back(a);
            idx.push_back(b);
            idx.push_back(c);
            idx.push_back(b);
            idx.push_back(d);
            idx.push_back(c);
        }
    }
}

void emitCylinder(float x0, float x1, float r, int segs,
                  float tireCenterX, const vsg::vec3& albedo, float ao, float matUvY,
                  std::vector<vsg::vec3>& pos, std::vector<vsg::vec3>& norm,
                  std::vector<vsg::vec2>& uv, std::vector<vsg::vec4>& col,
                  std::vector<std::uint32_t>& idx) {
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size());
    for (int s = 0; s < segs; ++s) {
        const double ang = 2.0 * kPi * static_cast<double>(s) / static_cast<double>(segs);
        const float ca = static_cast<float>(std::cos(ang));
        const float sa = static_cast<float>(std::sin(ang));
        pos.emplace_back(x0, r * ca, r * sa);
        norm.emplace_back(0.0f, ca, sa);
        uv.emplace_back(tireCenterX, matUvY);
        col.emplace_back(albedo.x, albedo.y, albedo.z, ao);

        pos.emplace_back(x1, r * ca, r * sa);
        norm.emplace_back(0.0f, ca, sa);
        uv.emplace_back(tireCenterX, matUvY);
        col.emplace_back(albedo.x, albedo.y, albedo.z, ao);
    }
    for (int s = 0; s < segs; ++s) {
        const int sn = (s + 1) % segs;
        const std::uint32_t a = base + static_cast<std::uint32_t>(s * 2);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = base + static_cast<std::uint32_t>(sn * 2);
        const std::uint32_t d = c + 1u;
        idx.push_back(a); idx.push_back(c); idx.push_back(b);
        idx.push_back(b); idx.push_back(c); idx.push_back(d);
    }
}

void emitLugBolt(float xFace, float yPos, float zPos, float boltR, float boltH, float dirSign,
                 float tireCenterX, const vsg::vec3& albedo, float matUvY,
                 std::vector<vsg::vec3>& pos, std::vector<vsg::vec3>& norm,
                 std::vector<vsg::vec2>& uv, std::vector<vsg::vec4>& col,
                 std::vector<std::uint32_t>& idx) {
    constexpr int kSides = 6; // hexagonal aerospace lug/tie bolt head
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size());
    const float xTip = xFace + dirSign * boltH;
    // Cap center
    pos.emplace_back(xTip, yPos, zPos);
    norm.emplace_back(dirSign, 0.0f, 0.0f);
    uv.emplace_back(tireCenterX, matUvY);
    col.emplace_back(albedo.x, albedo.y, albedo.z, 0.92f);

    for (int k = 0; k < kSides; ++k) {
        const double a = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(kSides);
        const float ca = static_cast<float>(std::cos(a));
        const float sa = static_cast<float>(std::sin(a));
        // Base ring
        pos.emplace_back(xFace, yPos + boltR * ca, zPos + boltR * sa);
        norm.emplace_back(0.0f, ca, sa);
        uv.emplace_back(tireCenterX, matUvY);
        col.emplace_back(albedo.x, albedo.y, albedo.z, 0.65f);
        // Tip ring
        pos.emplace_back(xTip, yPos + boltR * 0.9f * ca, zPos + boltR * 0.9f * sa);
        norm.emplace_back(dirSign * 0.35f, ca * 0.93f, sa * 0.93f);
        uv.emplace_back(tireCenterX, matUvY);
        col.emplace_back(albedo.x, albedo.y, albedo.z, 0.92f);
    }
    for (int k = 0; k < kSides; ++k) {
        const int kn = (k + 1) % kSides;
        const std::uint32_t b0 = base + 1u + static_cast<std::uint32_t>(k * 2);
        const std::uint32_t t0 = b0 + 1u;
        const std::uint32_t b1 = base + 1u + static_cast<std::uint32_t>(kn * 2);
        const std::uint32_t t1 = b1 + 1u;
        if (dirSign > 0.0f) {
            idx.push_back(base); idx.push_back(t0); idx.push_back(t1);
            idx.push_back(b0); idx.push_back(b1); idx.push_back(t0);
            idx.push_back(b1); idx.push_back(t1); idx.push_back(t0);
        } else {
            idx.push_back(base); idx.push_back(t1); idx.push_back(t0);
            idx.push_back(b0); idx.push_back(t0); idx.push_back(b1);
            idx.push_back(b1); idx.push_back(t0); idx.push_back(t1);
        }
    }
}

void computeSmoothNormals(const std::vector<CrossPt>& raw, std::vector<CrossPt>& out) {
    out = raw;
    const std::size_t n = out.size();
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t i0 = (i > 0) ? i - 1 : i;
        const std::size_t i1 = (i + 1 < n) ? i + 1 : i;
        const float dx = out[i1].x - out[i0].x;
        const float dr = out[i1].r - out[i0].r;
        // As x increases from -w/2 -> +w/2 across top of tire, outward normal is (-dr, +dx)
        const float len = std::hypot(dx, dr);
        if (len > 1e-6f) {
            out[i].nx = -dr / len;
            out[i].nr = dx / len;
        }
    }
}

} // namespace

std::string extractAircraftStem(const std::string& modelKey) {
    if (modelKey.empty()) return {};
    std::string key = modelKey;
    if (const auto pipe = key.find('|'); pipe != std::string::npos) key.resize(pipe);
    std::string stem = std::filesystem::path(key).stem().string();
    for (char& c : stem) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return stem;
}

TireProfile resolveTireProfile(const std::string& aircraftStem, int wheelIdx, double wheelRadiusM) noexcept {
    TireProfile p;
    const std::string& s = aircraftStem;

    // 1) Carrier high-pressure fighters (F/A-18C, EA-18G)
    if (s == "fa18c" || s == "ea18g") {
        p.rimRatio = 0.56f;
        p.sidewallRoundness = 0.36f;
        p.crownFlatness = 0.62f;
        p.grooveCount = 6;
        p.grooveDepthFrac = 0.026f;
        p.chinedNose = (wheelIdx == 0);
        p.lugCount = 10;
        p.rimColor = vsg::vec3(0.84f, 0.85f, 0.86f); // USN gloss white alloy
        p.rimMetallic = 0.25f;
        p.rimRoughness = 0.28f;
        p.staticDeflShare = 0.20f;
        p.maxDeflSidewallFrac = 0.28f;
        p.bulgeFactor = 0.36f;
        return p;
    }

    // 2) USAF high-pressure fighters (F-16C, F-15C, F-22A, F-35A)
    if (s == "f16c" || s == "f15c" || s == "f22a" || s == "f35a" || s == "f16" || s == "f15" || s == "f22") {
        p.rimRatio = 0.55f;
        p.sidewallRoundness = 0.38f;
        p.crownFlatness = 0.58f;
        p.grooveCount = 6;
        p.grooveDepthFrac = 0.028f;
        p.chinedNose = (wheelIdx == 0);
        p.lugCount = 10;
        p.rimColor = vsg::vec3(0.82f, 0.83f, 0.84f); // USAF white inspection rim
        p.rimMetallic = 0.28f;
        p.rimRoughness = 0.30f;
        p.staticDeflShare = 0.22f;
        p.maxDeflSidewallFrac = 0.30f;
        p.bulgeFactor = 0.38f;
        return p;
    }

    // 3) Russian / Soviet tactical fighters & strike (Su-27S, Su-57, MiG-29A, Su-25)
    if (s == "su27s" || s == "su57" || s == "mig29a" || s == "su25") {
        const bool roughField = (s == "su25");
        p.rimRatio = roughField ? 0.46f : 0.52f;
        p.sidewallRoundness = roughField ? 0.68f : 0.45f;
        p.crownFlatness = roughField ? 0.42f : 0.54f;
        p.grooveCount = roughField ? 5 : 6;
        p.grooveDepthFrac = roughField ? 0.036f : 0.030f;
        p.chinedNose = (wheelIdx == 0 && !roughField);
        p.lugCount = 8;
        p.rimColor = vsg::vec3(0.14f, 0.27f, 0.16f); // classic Russian aviation wheel green
        p.rimMetallic = 0.22f;
        p.rimRoughness = 0.40f;
        p.staticDeflShare = roughField ? 0.28f : 0.23f;
        p.maxDeflSidewallFrac = roughField ? 0.38f : 0.32f;
        p.bulgeFactor = roughField ? 0.56f : 0.42f;
        return p;
    }

    // 4) European / Chinese high-pressure fighters (Rafale, Typhoon, Gripen, Mirage 2000, J-10A, J-20A)
    if (s == "rafale" || s == "typhoon" || s == "gripen" || s == "mirage2000" || s == "j10a" || s == "j20a") {
        p.rimRatio = 0.54f;
        p.sidewallRoundness = 0.40f;
        p.crownFlatness = 0.56f;
        p.grooveCount = 5;
        p.grooveDepthFrac = 0.028f;
        p.chinedNose = (wheelIdx == 0 && (s == "rafale" || s == "typhoon" || s == "j20a"));
        p.lugCount = 8;
        p.rimColor = (s == "j10a" || s == "j20a") ? vsg::vec3(0.74f, 0.76f, 0.78f) : vsg::vec3(0.68f, 0.70f, 0.72f);
        p.rimMetallic = 0.58f;
        p.rimRoughness = 0.32f;
        p.staticDeflShare = 0.22f;
        p.maxDeflSidewallFrac = 0.30f;
        p.bulgeFactor = 0.40f;
        return p;
    }

    // 5) Rough-field close air support (A-10C)
    if (s == "a10c") {
        p.rimRatio = 0.46f;
        p.sidewallRoundness = 0.64f;
        p.crownFlatness = 0.44f;
        p.grooveCount = 5;
        p.grooveDepthFrac = 0.036f;
        p.lugCount = 8;
        p.rimColor = vsg::vec3(0.74f, 0.75f, 0.76f);
        p.rimMetallic = 0.35f;
        p.rimRoughness = 0.38f;
        p.staticDeflShare = 0.27f;
        p.maxDeflSidewallFrac = 0.36f;
        p.bulgeFactor = 0.54f;
        return p;
    }

    // 6) Tactical STOL unpaved-strip balloon transports (C-130J, EC-130H, C-17A)
    if (s == "c130j" || s == "ec130h" || s == "c17a" || s == "c130") {
        p.rimRatio = 0.45f;
        p.sidewallRoundness = 0.76f;
        p.crownFlatness = 0.42f;
        p.grooveCount = 6;
        p.grooveDepthFrac = 0.038f;
        p.lugCount = 12;
        p.rimColor = vsg::vec3(0.56f, 0.58f, 0.60f);
        p.rimMetallic = 0.62f;
        p.rimRoughness = 0.38f;
        p.staticDeflShare = 0.30f;
        p.maxDeflSidewallFrac = 0.40f;
        p.bulgeFactor = 0.62f;
        return p;
    }

    // 7) Heavy strategic bombers / tankers / AWACS multi-wheel bogies (B-52H, KC-46A, E-3G, KC-135R, RC-135W, E-7A, H-6K)
    if (s == "b52h" || s == "kc46a" || s == "e3g" || s == "kc135r" || s == "rc135w" || s == "e7a" || s == "h6k") {
        p.rimRatio = 0.49f;
        p.sidewallRoundness = 0.56f;
        p.crownFlatness = 0.52f;
        p.grooveCount = 7;
        p.grooveDepthFrac = 0.034f;
        p.lugCount = 12;
        p.rimColor = (s == "h6k") ? vsg::vec3(0.18f, 0.30f, 0.20f) : vsg::vec3(0.68f, 0.70f, 0.73f);
        p.rimMetallic = (s == "h6k") ? 0.25f : 0.66f;
        p.rimRoughness = 0.34f;
        p.staticDeflShare = 0.25f;
        p.maxDeflSidewallFrac = 0.36f;
        p.bulgeFactor = 0.52f;
        return p;
    }

    // 8) Utility helicopter low-pressure wide balloon tires (UH-60)
    if (s == "uh60") {
        p.rimRatio = 0.42f;
        p.sidewallRoundness = 0.82f;
        p.crownFlatness = 0.38f;
        p.grooveCount = 4;
        p.grooveDepthFrac = 0.038f;
        p.lugCount = 8;
        p.rimColor = vsg::vec3(0.20f, 0.23f, 0.17f); // Army olive/gunmetal hub
        p.rimMetallic = 0.35f;
        p.rimRoughness = 0.45f;
        p.staticDeflShare = 0.32f;
        p.maxDeflSidewallFrac = 0.42f;
        p.bulgeFactor = 0.66f;
        return p;
    }

    // 9) High-altitude slender bicycle gear (U-2S) & UAVs (RQ-4B, Skua)
    if (s == "u2s") {
        p.rimRatio = 0.55f;
        p.sidewallRoundness = 0.36f;
        p.crownFlatness = 0.55f;
        p.grooveCount = 4;
        p.grooveDepthFrac = 0.025f;
        p.lugCount = 8;
        p.rimColor = vsg::vec3(0.24f, 0.25f, 0.27f);
        p.rimMetallic = 0.50f;
        p.rimRoughness = 0.42f;
        p.staticDeflShare = 0.20f;
        p.maxDeflSidewallFrac = 0.28f;
        p.bulgeFactor = 0.35f;
        return p;
    }

    // 10) General aviation & light aircraft (C172, Skua, RQ-4B, default)
    p.rimRatio = (s == "rq4b") ? 0.50f : 0.43f;
    p.sidewallRoundness = (s == "rq4b") ? 0.50f : 0.78f;
    p.crownFlatness = 0.38f;
    p.grooveCount = (wheelRadiusM < 0.12) ? 3 : 4;
    p.grooveDepthFrac = 0.036f;
    p.lugCount = 6;
    p.rimColor = (s == "rq4b") ? vsg::vec3(0.45f, 0.47f, 0.50f) : vsg::vec3(0.76f, 0.78f, 0.80f);
    p.rimMetallic = 0.65f;
    p.rimRoughness = 0.32f;
    p.staticDeflShare = 0.30f;
    p.maxDeflSidewallFrac = 0.38f;
    p.bulgeFactor = 0.58f;
    return p;
}

MeasuredWheelAxle measureWheelAxle(const vsg::Node& wheelNode, double nominalRadiusM) {
    struct GatherMesh : public vsg::ConstVisitor {
        std::vector<std::pair<float, float>> tireIntervals; // [minX, maxX] per outer-radius triangle
        float maxMeasuredR = 0.0f;
        float minAxleX = std::numeric_limits<float>::max();
        float maxAxleX = std::numeric_limits<float>::lowest();
        float maxAxleR = 0.0f;
        float nomR = 0.35f;
        vsg::dmat4 mat;

        void apply(const vsg::Object& o) override { o.traverse(*this); }
        void apply(const vsg::Transform& t) override {
            const vsg::dmat4 prev = mat;
            mat = t.transform(mat);
            t.traverse(*this);
            mat = prev;
        }
        vsg::vec3 xform(const vsg::vec3& p) const {
            const vsg::dvec3 wp = mat * vsg::dvec3(p.x, p.y, p.z);
            return vsg::vec3(static_cast<float>(wp.x), static_cast<float>(wp.y), static_cast<float>(wp.z));
        }
        void addTri(const vsg::vec3& a, const vsg::vec3& b, const vsg::vec3& c) {
            const float ra = std::hypot(a.y, a.z);
            const float rb = std::hypot(b.y, b.z);
            const float rc = std::hypot(c.y, c.z);
            const float rMax = std::max({ra, rb, rc});
            const float rMin = std::min({ra, rb, rc});
            const float xLo = std::min({a.x, b.x, c.x});
            const float xHi = std::max({a.x, b.x, c.x});
            if (rMax > 0.72f * nomR) {
                tireIntervals.emplace_back(xLo, xHi);
                maxMeasuredR = std::max(maxMeasuredR, rMax);
            } else if (rMax < 0.32f * nomR && rMin < 0.32f * nomR) {
                minAxleX = std::min(minAxleX, xLo);
                maxAxleX = std::max(maxAxleX, xHi);
                maxAxleR = std::max(maxAxleR, rMax);
            }
        }
        void apply(const vsg::VertexIndexDraw& d) override {
            if (d.arrays.empty() || !d.arrays[0] || !d.arrays[0]->data || !d.indices || !d.indices->data) return;
            auto v = d.arrays[0]->data.cast<vsg::vec3Array>();
            if (!v || v->empty()) return;
            auto scan = [&](const auto& idxArr) {
                const std::size_t first = static_cast<std::size_t>(d.firstIndex);
                const std::size_t count = static_cast<std::size_t>(d.indexCount);
                if (first + count > idxArr->size()) return;
                for (std::size_t k = 0; k + 2 < count; k += 3) {
                    const auto ia = static_cast<std::int64_t>(idxArr->at(first + k + 0)) + d.vertexOffset;
                    const auto ib = static_cast<std::int64_t>(idxArr->at(first + k + 1)) + d.vertexOffset;
                    const auto ic = static_cast<std::int64_t>(idxArr->at(first + k + 2)) + d.vertexOffset;
                    if (ia < 0 || ib < 0 || ic < 0 || static_cast<std::size_t>(ia) >= v->size() ||
                        static_cast<std::size_t>(ib) >= v->size() || static_cast<std::size_t>(ic) >= v->size())
                        continue;
                    addTri(xform(v->at(static_cast<std::size_t>(ia))),
                           xform(v->at(static_cast<std::size_t>(ib))),
                           xform(v->at(static_cast<std::size_t>(ic))));
                }
            };
            if (auto u16 = d.indices->data.cast<vsg::ushortArray>()) scan(u16);
            else if (auto u32 = d.indices->data.cast<vsg::uintArray>()) scan(u32);
        }
        void apply(const vsg::VertexDraw& d) override {
            if (d.arrays.empty() || !d.arrays[0] || !d.arrays[0]->data) return;
            auto v = d.arrays[0]->data.cast<vsg::vec3Array>();
            if (!v) return;
            const std::size_t first = static_cast<std::size_t>(d.firstVertex);
            const std::size_t count = static_cast<std::size_t>(d.vertexCount);
            if (first + count > v->size()) return;
            for (std::size_t k = 0; k + 2 < count; k += 3) {
                addTri(xform(v->at(first + k)), xform(v->at(first + k + 1)), xform(v->at(first + k + 2)));
            }
        }
        void apply(const vsg::Geometry& g) override {
            if (g.arrays.empty() || !g.arrays[0] || !g.arrays[0]->data || !g.indices || !g.indices->data) return;
            auto v = g.arrays[0]->data.cast<vsg::vec3Array>();
            if (!v || v->empty()) return;
            auto scan = [&](const auto& idxArr) {
                for (std::size_t k = 0; k + 2 < idxArr->size(); k += 3) {
                    const std::size_t ia = idxArr->at(k), ib = idxArr->at(k + 1), ic = idxArr->at(k + 2);
                    if (ia >= v->size() || ib >= v->size() || ic >= v->size()) continue;
                    addTri(xform(v->at(ia)), xform(v->at(ib)), xform(v->at(ic)));
                }
            };
            if (auto u16 = g.indices->data.cast<vsg::ushortArray>()) scan(u16);
            else if (auto u32 = g.indices->data.cast<vsg::uintArray>()) scan(u32);
        }
    } gather;

    const float nomR = static_cast<float>(std::max(nominalRadiusM, 0.03));
    gather.nomR = nomR;

    // Visit children of the wheel transform (in wheel-node local space, NOT applying the wheel's own transform!)
    if (const auto* grp = wheelNode.cast<vsg::Group>()) {
        for (const auto& ch : grp->children)
            if (ch) ch->accept(gather);
    }

    MeasuredWheelAxle out;
    if (gather.maxAxleX > gather.minAxleX + 0.01f) {
        out.hasAxle = true;
        out.axleMinX = gather.minAxleX;
        out.axleMaxX = gather.maxAxleX;
        out.axleRadiusM = std::clamp(gather.maxAxleR, 0.008f, 0.22f * nomR);
    }

    if (gather.tireIntervals.empty()) {
        out.tires.push_back({0.0f, std::max(0.03f, nomR * 0.65f), nomR});
        return out;
    }

    // Merge overlapping triangle X-intervals (triangles spanning across a tire's tread unify
    // both shoulders into exactly 1 solid tire, while separate twin/triple tires stay distinct!).
    std::sort(gather.tireIntervals.begin(), gather.tireIntervals.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    const float mergeTol = std::max(0.015f, 0.04f * nomR);
    const float useR = (gather.maxMeasuredR > 0.85f * nomR && gather.maxMeasuredR < 1.12f * nomR)
                           ? gather.maxMeasuredR
                           : nomR;
    float curLo = gather.tireIntervals.front().first;
    float curHi = gather.tireIntervals.front().second;
    for (std::size_t i = 1; i < gather.tireIntervals.size(); ++i) {
        const auto [lo, hi] = gather.tireIntervals[i];
        if (lo <= curHi + mergeTol) {
            curHi = std::max(curHi, hi);
        } else {
            out.tires.push_back({0.5f * (curLo + curHi), std::max(curHi - curLo, std::max(0.025f, 0.30f * useR)), useR});
            curLo = lo;
            curHi = hi;
        }
    }
    out.tires.push_back({0.5f * (curLo + curHi), std::max(curHi - curLo, std::max(0.025f, 0.30f * useR)), useR});

    // Ensure symmetric twin/triple axle shaft connects all tires cleanly
    if (out.tires.size() > 1 && !out.hasAxle) {
        out.hasAxle = true;
        out.axleMinX = out.tires.front().centerX;
        out.axleMaxX = out.tires.back().centerX;
        out.axleRadiusM = std::clamp(0.14f * useR, 0.012f, 0.06f);
    }
    return out;
}

vsg::ref_ptr<vsg::VertexIndexDraw> buildDetailedWheelMesh(const MeasuredWheelAxle& axle,
                                                          const TireProfile& profile,
                                                          bool isNoseWheel) {
    std::vector<vsg::vec3> pos, norm;
    std::vector<vsg::vec2> uv;
    std::vector<vsg::vec4> col;
    std::vector<std::uint32_t> idx;

    const float matRim = packMetalMaterial(profile.rimMetallic, profile.rimRoughness);
    const float matBrake = packMetalMaterial(0.60f, 0.52f);
    const float matSteel = packMetalMaterial(0.85f, 0.28f);
    const float matBolt = packMetalMaterial(0.80f, 0.30f);

    const vsg::vec3 rubberSidewall(0.026f, 0.027f, 0.029f);
    const vsg::vec3 rubberCrown(0.044f, 0.044f, 0.046f); // scrubbed slightly lighter dusty tread crown
    const vsg::vec3 rubberGroove(0.014f, 0.014f, 0.016f);
    const vsg::vec3 brakeCol(0.14f, 0.135f, 0.13f);
    const vsg::vec3 steelCol(0.56f, 0.58f, 0.62f);

    for (const auto& t : axle.tires) {
        const float R = std::max(t.radiusM, 0.025f);
        const float W = std::max(t.widthM, 0.025f);
        const float halfW = 0.5f * W;
        const float rimR = std::clamp(profile.rimRatio * R, 0.34f * R, 0.64f * R);
        const float sideH = std::max(R - rimR, 0.01f);
        const int segs = (R >= 0.45f) ? 56 : (R >= 0.22f) ? 48 : 36;

        // 1) Contoured Aircraft Tire Carcass + Sculpted Circumferential Tread Grooves
        std::vector<CrossPt> rawCarcass;
        const float beadX = halfW * 0.72f;
        const float bulgeX = halfW * (0.98f + 0.04f * profile.sidewallRoundness);
        const float shoulderX = halfW * (0.80f - 0.08f * (1.0f - profile.crownFlatness));
        const float shoulderR = rimR + sideH * (0.88f + 0.06f * profile.crownFlatness);

        // Left bead -> left sidewall arc (6 samples)
        constexpr int kSidePts = 6;
        for (int k = 0; k <= kSidePts; ++k) {
            const float u = static_cast<float>(k) / static_cast<float>(kSidePts);
            const float r = rimR + (shoulderR - rimR) * u;
            const float swell = std::sin(static_cast<float>(kPi) * std::pow(u, 0.85f));
            float x = -(beadX + (shoulderX - beadX) * u + (bulgeX - std::max(beadX, shoulderX)) * swell);
            // Fighter nose-tire water-deflector chine lip on outer lower shoulder!
            if (isNoseWheel && profile.chinedNose && k == 3) {
                x -= 0.065f * W;
            }
            const float ao = 0.62f + 0.36f * std::pow(u, 0.6f);
            rawCarcass.push_back({x, r, -1.0f, 0.0f, rubberSidewall, ao, 0.88f});
        }

        // Tread crown across [-shoulderX .. +shoulderX] with real 3D recessed circumferential grooves!
        const int nGrooves = std::clamp(profile.grooveCount, 3, 8);
        const float grooveDepth = profile.grooveDepthFrac * R;
        const float crownSpan = 2.0f * shoulderX;
        const float pitch = crownSpan / static_cast<float>(nGrooves + 1);
        const float gHalfW = std::min(pitch * 0.19f, 0.018f * std::max(R / 0.35f, 0.5f));
        const auto crownRadiusAt = [&](float x) -> float {
            const float nx = std::clamp(x / std::max(shoulderX, 1e-4f), -1.0f, 1.0f);
            const float arch = 1.0f - std::pow(std::abs(nx), 2.2f + 1.4f * profile.crownFlatness);
            return shoulderR + (R - shoulderR) * arch;
        };

        for (int g = 0; g < nGrooves; ++g) {
            const float gx = -shoulderX + pitch * static_cast<float>(g + 1);
            // Rib leading into groove
            const float xRibL = gx - gHalfW * 1.45f;
            const float xWallL = gx - gHalfW;
            const float xWallR = gx + gHalfW;
            const float xRibR = gx + gHalfW * 1.45f;
            rawCarcass.push_back({xRibL, crownRadiusAt(xRibL), 0.0f, 1.0f, rubberCrown, 0.98f, 0.78f});
            rawCarcass.push_back({xWallL, crownRadiusAt(xWallL) - grooveDepth, 0.0f, 1.0f, rubberGroove, 0.42f, 0.92f});
            rawCarcass.push_back({xWallR, crownRadiusAt(xWallR) - grooveDepth, 0.0f, 1.0f, rubberGroove, 0.42f, 0.92f});
            rawCarcass.push_back({xRibR, crownRadiusAt(xRibR), 0.0f, 1.0f, rubberCrown, 0.98f, 0.78f});
        }

        // Right shoulder -> right sidewall -> right bead (mirror of left!)
        for (int k = kSidePts; k >= 0; --k) {
            const float u = static_cast<float>(k) / static_cast<float>(kSidePts);
            const float r = rimR + (shoulderR - rimR) * u;
            const float swell = std::sin(static_cast<float>(kPi) * std::pow(u, 0.85f));
            float x = (beadX + (shoulderX - beadX) * u + (bulgeX - std::max(beadX, shoulderX)) * swell);
            if (isNoseWheel && profile.chinedNose && k == 3) {
                x += 0.065f * W;
            }
            const float ao = 0.62f + 0.36f * std::pow(u, 0.6f);
            rawCarcass.push_back({x, r, 1.0f, 0.0f, rubberSidewall, ao, 0.88f});
        }

        std::vector<CrossPt> smoothCarcass;
        computeSmoothNormals(rawCarcass, smoothCarcass);
        emitLatheStrip(smoothCarcass, segs, t.centerX, pos, norm, uv, col, idx);

        // 2) Machined Recessed Wheel Rim Flange, Deep Barrel, Brake Heat-Pack & Hubcap (100% rigid metal!)
        const float rimLipX = beadX + 0.04f * W;
        const float recessX = beadX * 0.42f;
        const float hubX = beadX * 0.66f;
        const float hubR = rimR * 0.30f;
        const float brakeR = rimR * 0.74f;
        const float flangeR = rimR * 1.04f;

        for (float side : {-1.0f, 1.0f}) {
            std::vector<CrossPt> rimProf = {
                {side * beadX,   rimR * 1.02f,  side,  0.2f, profile.rimColor, 0.88f, matRim},
                {side * rimLipX, flangeR,       side,  0.5f, profile.rimColor, 0.98f, matRim},
                {side * rimLipX, rimR * 0.89f,  side, -0.3f, profile.rimColor, 0.92f, matRim},
                {side * recessX, rimR * 0.84f,  0.0f, -1.0f, profile.rimColor * 0.85f, 0.58f, matRim},
                {side * recessX, brakeR,        side,  0.0f, brakeCol,         0.52f, matBrake},
                {side * (recessX * 1.16f), hubR * 1.32f, side, 0.0f, profile.rimColor, 0.78f, matRim},
                {side * hubX,    hubR,          side,  0.4f, steelCol,         0.92f, matSteel},
                {side * (hubX + 0.012f * W), hubR * 0.52f, side, 0.2f, steelCol * 0.82f, 0.95f, matSteel},
                {side * (hubX + 0.012f * W), 0.002f,       side, 0.0f, steelCol * 0.75f, 0.88f, matSteel},
            };
            if (side < 0.0f) std::reverse(rimProf.begin(), rimProf.end());
            emitLatheStrip(rimProf, std::max(24, segs / 2), t.centerX, pos, norm, uv, col, idx);

            // Tie-bolt / lug bosses around the wheel rim dish
            const int nLugs = std::clamp(profile.lugCount, 5, 12);
            const float boltRingR = rimR * 0.56f;
            const float boltR = std::clamp(rimR * 0.068f, 0.004f, 0.024f);
            const float boltH = std::clamp(W * 0.065f, 0.004f, 0.022f);
            for (int b = 0; b < nLugs; ++b) {
                const double ang = 2.0 * kPi * static_cast<double>(b) / static_cast<double>(nLugs);
                emitLugBolt(t.centerX + side * (recessX * 1.05f),
                            boltRingR * static_cast<float>(std::cos(ang)),
                            boltRingR * static_cast<float>(std::sin(ang)),
                            boltR, boltH, side, t.centerX, steelCol * 0.92f, matBolt,
                            pos, norm, uv, col, idx);
            }
        }
    }

    // 3) Connecting steel axle shaft (for twin/triple wheels or forked nose gear)
    if (axle.hasAxle && axle.axleMaxX > axle.axleMinX + 0.008f) {
        emitCylinder(axle.axleMinX, axle.axleMaxX, axle.axleRadiusM, 16,
                     0.5f * (axle.axleMinX + axle.axleMaxX), steelCol * 0.78f, 0.75f, matSteel,
                     pos, norm, uv, col, idx);
    }

    auto posArr = vsg::vec3Array::create(pos.size());
    auto normArr = vsg::vec3Array::create(norm.size());
    auto uvArr = vsg::vec2Array::create(uv.size());
    auto colArr = vsg::vec4Array::create(col.size());
    auto idxArr = vsg::uintArray::create(idx.size());
    std::copy(pos.begin(), pos.end(), posArr->data());
    std::copy(norm.begin(), norm.end(), normArr->data());
    std::copy(uv.begin(), uv.end(), uvArr->data());
    std::copy(col.begin(), col.end(), colArr->data());
    std::copy(idx.begin(), idx.end(), idxArr->data());

    auto draw = vsg::VertexIndexDraw::create();
    draw->assignArrays(vsg::DataList{posArr, normArr, uvArr, colArr});
    draw->assignIndices(idxArr);
    draw->indexCount = static_cast<std::uint32_t>(idx.size());
    draw->instanceCount = 1;
    return draw;
}

TireShaderLibrary::TireShaderLibrary() {
    auto vert = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main", kTireVertGlsl);
    auto frag = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", kTireFragGlsl);
    vsg::ShaderStages stages{vert, frag};
    auto compiler = vsg::ShaderCompiler::create();
    if (!compiler || !compiler->supported() || !compiler->compile(stages)) {
        LOG_WARN("world") << "tire deformation shader failed to compile; falling back to static wheel geometry";
        return;
    }

    const VkShaderStageFlags both = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    setLayout_ = vsg::DescriptorSetLayout::create(
        vsg::DescriptorSetLayoutBindings{{0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, both, nullptr}});
    pipelineLayout_ = vsg::PipelineLayout::create(
        vsg::DescriptorSetLayouts{setLayout_},
        vsg::PushConstantRanges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}});

    vsg::VertexInputState::Bindings vBindings{
        VkVertexInputBindingDescription{0, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{1, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{2, sizeof(vsg::vec2), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{3, sizeof(vsg::vec4), VK_VERTEX_INPUT_RATE_VERTEX}};
    vsg::VertexInputState::Attributes vAttribs{
        VkVertexInputAttributeDescription{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
        VkVertexInputAttributeDescription{1, 1, VK_FORMAT_R32G32B32_SFLOAT, 0},
        VkVertexInputAttributeDescription{2, 2, VK_FORMAT_R32G32_SFLOAT, 0},
        VkVertexInputAttributeDescription{3, 3, VK_FORMAT_R32G32B32A32_SFLOAT, 0}};

    auto raster = vsg::RasterizationState::create();
    raster->cullMode = VK_CULL_MODE_NONE;

    auto depth = vsg::DepthStencilState::create();
    depth->depthTestEnable = VK_TRUE;
    depth->depthWriteEnable = VK_TRUE;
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

    auto pipeline = vsg::GraphicsPipeline::create(pipelineLayout_, stages, states);
    bindPipeline_ = vsg::BindGraphicsPipeline::create(pipeline);
    valid_ = true;
}

vsg::ref_ptr<vsg::StateGroup> TireShaderLibrary::createWheelInstance(
    vsg::ref_ptr<vsg::VertexIndexDraw> mesh,
    vsg::ref_ptr<vsg::vec4Array>& outUbo) const {
    if (!valid_ || !mesh) return {};
    outUbo = vsg::vec4Array::create(5, vsg::vec4(0.0f, 0.0f, 1.0f, 100.0f));
    outUbo->set(0, vsg::vec4(0.0f, 0.0f, 1.0f, 100.0f)); // groundPlaneLocal (far above ground by default)
    outUbo->set(1, vsg::vec4(0.35f, 0.18f, 0.0f, 0.48f));
    outUbo->set(2, vsg::vec4(0.0f, 0.0f, 1.0f, 1.0f));
    outUbo->set(3, vsg::vec4(0.0f, 0.0f, 1.0f, 1.0f));
    outUbo->set(4, vsg::vec4(0.0f, 0.08f, 0.0f, 0.0f));  // spinParams: x = spinAngleRad, y = maxDeflM
    outUbo->properties.dataVariance = vsg::DYNAMIC_DATA;

    auto descSet = vsg::DescriptorSet::create(
        setLayout_,
        vsg::Descriptors{vsg::DescriptorBuffer::create(outUbo, 0, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER)});
    auto sg = vsg::StateGroup::create();
    sg->add(bindPipeline_);
    sg->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout_, 0, descSet));
    sg->addChild(mesh);
    return sg;
}

WheelContactSolution solveWheelContact(double jsbsimCompM,
                                       double wheelRadiusM,
                                       const TireProfile& profile,
                                       double maxOleoTravelM,
                                       bool hasMeasuredAgl,
                                       double uncompressedAxleAglM,
                                       bool onGround) noexcept {
    WheelContactSolution sol;
    const double R = std::max(wheelRadiusM, 0.02);
    const double rimR = std::clamp(static_cast<double>(profile.rimRatio) * R, 0.32 * R, 0.66 * R);
    const double sideH = std::max(R - rimR, 0.01);
    const double maxTireDefl = std::clamp(static_cast<double>(profile.maxDeflSidewallFrac) * sideH, 0.004, 0.45 * sideH);
    const double maxOleo = std::max(maxOleoTravelM, 0.05);

    const double comp = std::isfinite(jsbsimCompM) ? std::max(0.0, jsbsimCompM) : 0.0;

    // 1) Nominal physics oleo/tire split from JSBSim strut compression
    double tireDefl = std::min(comp * static_cast<double>(profile.staticDeflShare), maxTireDefl);
    // When weight is on wheels with tiny reported comp (very stiff gear), still show subtle 2.5% static flat spot
    if (comp > 0.002) {
        tireDefl = std::max(tireDefl, std::min(comp * 0.5, 0.045 * sideH));
    }
    double oleoLift = std::clamp(comp - tireDefl, 0.0, maxOleo);

    // 2) World-space ground-plane verification & strict anti-penetration enforcement!
    if (hasMeasuredAgl && std::isfinite(uncompressedAxleAglM)) {
        // Height of axle after nominal oleo lift above the exact rendered ground/runway surface
        const double axleAglAfterOleo = uncompressedAxleAglM + oleoLift;
        if (axleAglAfterOleo < R) {
            // Tire bottom is touching or would penetrate below ground by `pen`!
            const double pen = R - axleAglAfterOleo;
            if (pen <= maxTireDefl) {
                // Elastic tire deflection absorbs penetration cleanly onto the exact ground plane
                tireDefl = pen;
            } else {
                // Beyond max tire sidewall deflection (e.g. hard touchdown, CG shift, pitched bogie):
                // push extra upward stroke into the oleo strut so the steel rim NEVER touches the ground!
                tireDefl = maxTireDefl;
                const double extraOleo = pen - maxTireDefl;
                oleoLift = std::min(oleoLift + extraOleo, maxOleo);
            }
            sol.groundOffsetAlongNormalM = std::max(uncompressedAxleAglM + oleoLift, rimR + 0.52 * sideH);
        } else {
            // Wheel is strictly above ground after nominal oleo lift.
            // If aircraft is sitting on ground with nonzero JSBSim compression, relax excessive oleo lift
            // caused by slight CG-vs-empty-CG vertical shift so the tire stays planted rather than hovering!
            if (onGround && comp > 0.002 && uncompressedAxleAglM < R + 0.14) {
                const double targetAxleAgl = R - std::min(tireDefl, maxTireDefl);
                const double neededOleo = targetAxleAgl - uncompressedAxleAglM;
                oleoLift = std::clamp(neededOleo, 0.0, maxOleo);
                const double finalAxleAgl = uncompressedAxleAglM + oleoLift;
                if (finalAxleAgl < R) {
                    tireDefl = std::min(R - finalAxleAgl, maxTireDefl);
                } else {
                    tireDefl = 0.0;
                }
                sol.groundOffsetAlongNormalM = finalAxleAgl;
            } else {
                // Airborne or uncompressed wheel clearly above runway -> round inflated tire!
                tireDefl = 0.0;
                sol.groundOffsetAlongNormalM = axleAglAfterOleo;
            }
        }
    } else {
        // Fallback when no terrain query is bound (e.g. standalone VehicleVisuals without Earth):
        // Place virtual ground plane at exact `R - tireDefl` below the axle when comp > 0!
        sol.groundOffsetAlongNormalM = (tireDefl > 1e-4) ? (R - tireDefl) : 100.0;
    }

    sol.oleoVerticalLiftM = oleoLift;
    sol.tireDeflectionM = tireDefl;
    return sol;
}

WheelContactSolution solveDamagedWheelContact(double jsbsimCompM,
                                              double wheelRadiusM,
                                              const TireProfile& profile,
                                              double maxOleoTravelM,
                                              bool hasMeasuredAgl,
                                              double uncompressedAxleAglM,
                                              bool onGround,
                                              bool tireBurst,
                                              bool strutCollapsed) noexcept {
    if (!tireBurst && !strutCollapsed) {
        return solveWheelContact(jsbsimCompM, wheelRadiusM, profile, maxOleoTravelM,
                                 hasMeasuredAgl, uncompressedAxleAglM, onGround);
    }
    TireProfile damaged = profile;
    if (tireBurst) {
        damaged.maxDeflSidewallFrac = std::max(damaged.maxDeflSidewallFrac, 0.82f);
        damaged.staticDeflShare = std::max(damaged.staticDeflShare, 0.65f);
        damaged.bulgeFactor = std::min(damaged.bulgeFactor * 1.45f, 0.95f);
    }
    const double effMaxOleo = strutCollapsed ? std::max(maxOleoTravelM * 1.6, 0.25) : maxOleoTravelM;
    WheelContactSolution sol = solveWheelContact(jsbsimCompM, wheelRadiusM, damaged, effMaxOleo,
                                                 hasMeasuredAgl, uncompressedAxleAglM, onGround);
    const double R = std::max(wheelRadiusM, 0.02);
    const double rimR = std::clamp(static_cast<double>(damaged.rimRatio) * R, 0.32 * R, 0.66 * R);
    const double sideH = std::max(R - rimR, 0.01);
    if (tireBurst && onGround) {
        sol.tireDeflectionM = std::max(sol.tireDeflectionM, 0.72 * sideH);
        sol.groundOffsetAlongNormalM = std::min(sol.groundOffsetAlongNormalM, rimR + 0.28 * sideH);
    }
    return sol;
}

} // namespace fsim::world
