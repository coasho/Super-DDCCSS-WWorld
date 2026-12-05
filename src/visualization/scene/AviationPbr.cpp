#include "visualization/scene/AviationPbr.h"

#include "foundation/core/Log.h"

#include <algorithm>
#include <string>

namespace fsim::world {

namespace {

// Embedded GLSL for True 3-D Tacview force-colored Fresnel rim-lit aircraft & missile rendering.
// Works seamlessly under uniform screen-space magnification up to 120x because view-space normals
// are re-normalized after mat3(modelView) transform and lighting uses view-space 3-point studio
// key/fill/back rigs plus crisp Fresnel edge glow.
const char* kTacviewEntityVertGlsl = R"GLSL(#version 450

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(std140, set = 0, binding = 0) uniform TacviewUbo {
    vec4 forceColor; // rgb = linear force base color, a = metallic sheen (0..1)
    vec4 rimColor;   // rgb = linear Fresnel rim color, a = rim boost
    vec4 flags;      // x = selected (0/1), y = scaleFactor, z = creaseWeight, w = ambientLift
    vec4 accent;     // rgb = subtle specular tint, a = roughness
} ubo;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;

layout(location = 0) out vec3 v_viewPos;
layout(location = 1) out vec3 v_normalView;
layout(location = 2) out vec3 v_localPos;

void main() {
    vec4 viewPos = pc.modelView * vec4(inPos, 1.0);
    // Uniform scaling s in [1, 120] commutes with orthonormal rotation so normalizing
    // mat3(modelView) * inNormal yields an exact unit view-space surface normal.
    vec3 nView = mat3(pc.modelView) * inNormal;
    float nLen = length(nView);
    v_normalView = (nLen > 1e-6) ? (nView / nLen) : vec3(0.0, 0.0, 1.0);
    v_viewPos = viewPos.xyz;
    v_localPos = inPos;
    gl_Position = pc.projection * viewPos;
}
)GLSL";

const char* kTacviewEntityFragGlsl = R"GLSL(#version 450

layout(std140, set = 0, binding = 0) uniform TacviewUbo {
    vec4 forceColor; // rgb = linear force base color, a = metallic sheen (0..1)
    vec4 rimColor;   // rgb = linear Fresnel rim color, a = rim boost
    vec4 flags;      // x = selected (0/1), y = scaleFactor, z = creaseWeight, w = ambientLift
    vec4 accent;     // rgb = subtle specular tint, a = roughness
} ubo;

layout(location = 0) in vec3 v_viewPos;
layout(location = 1) in vec3 v_normalView;
layout(location = 2) in vec3 v_localPos;

layout(location = 0) out vec4 outColor;

float ggxD(float ndh, float a2) {
    float d = ndh * ndh * (a2 - 1.0) + 1.0;
    return a2 / max(3.14159265 * d * d, 1e-5);
}

void main() {
    vec3 Ns = normalize(v_normalView);
    if (!gl_FrontFacing) Ns = -Ns;

    // Subtle geometric face-normal blend accentuates stealth chines, twin vertical tails,
    // intakes, delta wings, and dorsal MESA radars so 3-D forms stay razor-sharp at 50 px!
    vec3 dpdx = dFdx(v_viewPos);
    vec3 dpdy = dFdy(v_viewPos);
    vec3 fCross = cross(dpdx, dpdy);
    float fLen = length(fCross);
    vec3 Nf = (fLen > 1e-8) ? (fCross / fLen) : Ns;
    if (dot(Nf, Ns) < 0.0) Nf = -Nf;
    float creaseW = clamp(ubo.flags.z, 0.0, 0.40);
    vec3 N = normalize(mix(Ns, Nf, creaseW));

    vec3 V = normalize(-v_viewPos);
    float ndv = clamp(dot(N, V), 0.0, 1.0);

    vec3 baseCol = ubo.forceColor.rgb;
    float metallic = clamp(ubo.forceColor.a, 0.0, 1.0);
    vec3 rimCol = ubo.rimColor.rgb;
    float rimBoost = max(ubo.rimColor.a, 0.25);
    float selected = clamp(ubo.flags.x, 0.0, 1.0);
    float rough = clamp(ubo.accent.a, 0.14, 0.65);
    float a = rough * rough;
    float a2 = max(a * a, 0.002);

    // Camera-anchored 3-point tactical studio rig: every aircraft in a 360-deg BVR arena
    // shows clear 3-D banking, pitch, wing sweep and fuselage relief regardless of sun azimuth.
    vec3 Lkey  = normalize(vec3(0.42, 0.72, 0.55));
    vec3 Lfill = normalize(vec3(-0.70, -0.22, 0.68));
    vec3 Lkick = normalize(vec3(-0.24, 0.58, -0.78));

    float ndlKey  = max(dot(N, Lkey), 0.0);
    float ndlFill = max(dot(N, Lfill), 0.0);
    float ndlKick = max(dot(N, Lkick), 0.0);

    // Smooth wrap diffuse preserves form modeling even on shaded belly/wing undersides
    float wrapKey  = clamp((dot(N, Lkey) + 0.30) / 1.30, 0.0, 1.0);
    float wrapFill = clamp((dot(N, Lfill) + 0.40) / 1.40, 0.0, 1.0);
    float hemiUp   = 0.5 + 0.5 * N.y;

    // Metallic GGX specular on key & kicker lights
    vec3 F0 = mix(vec3(0.06), mix(baseCol, ubo.accent.rgb, 0.35), metallic);
    vec3 Hkey = normalize(Lkey + V);
    float ndhKey = max(dot(N, Hkey), 0.0);
    float vdhKey = max(dot(V, Hkey), 0.0);
    vec3 Fkey = F0 + (vec3(1.0) - F0) * pow(1.0 - vdhKey, 5.0);
    vec3 specKey = ggxD(ndhKey, a2) * Fkey * (0.28 * ndlKey);

    vec3 Hfill = normalize(Lfill + V);
    float ndhFill = max(dot(N, Hfill), 0.0);
    vec3 specFill = ggxD(ndhFill, max(a2 * 2.2, 0.02)) * F0 * (0.14 * ndlFill);

    // Subtle fuselage/wing directional modulation (brighter top, deeper underside for crisp roll read)
    vec3 bodyShade = baseCol * (ubo.flags.w + 0.78 * wrapKey + 0.30 * wrapFill + 0.16 * hemiUp);
    bodyShade += baseCol * (0.22 * ndlKick);

    // Crisp view-space Fresnel rim glow (classic high-contrast Tacview 3-D hologram-metallic edge)
    float fresnelBroad = pow(1.0 - ndv, 2.05);
    float fresnelRazor = pow(1.0 - ndv, 4.40);
    vec3 rimGlow = rimCol * ((0.58 * fresnelBroad + 0.62 * fresnelRazor) * rimBoost);

    // Selection accent adds crisp inner gold sheen without erasing the entity's team color
    vec3 color = bodyShade * (1.0 - 0.35 * metallic) + specKey + specFill + rimGlow;
    if (selected > 0.5) {
        color += rimCol * (0.12 * ndlKey + 0.16 * fresnelBroad);
    }

    // Clamp extreme specular spikes while keeping vibrant HDR rim pop under ACES tonemapping
    color = min(color, vec3(3.2));
    outColor = vec4(color, 1.0);
}
)GLSL";

} // namespace

void addAviationPbrEnvironment(vsg::ShaderSet& shaderSet) {
    // Ensure linear data maps are never promoted to sRGB when packed or shared
    // (glTF packs AO/Roughness/Metallic into R/G/B of one linear ORM texture).
    for (const char* name : {"normalMap", "aoMap", "mrMap"}) {
        auto& binding = shaderSet.getDescriptorBinding(name);
        if (!binding.name.empty()) {
            binding.coordinateSpace = vsg::CoordinateSpace::LINEAR;
        }
    }

    vsg::ref_ptr<vsg::ShaderStage>* vertex = nullptr;
    vsg::ref_ptr<vsg::ShaderStage>* fragment = nullptr;
    for (auto& stage : shaderSet.stages) {
        if (!stage || !stage->module) continue;
        if (stage->stage == VK_SHADER_STAGE_VERTEX_BIT) vertex = &stage;
        else if (stage->stage == VK_SHADER_STAGE_FRAGMENT_BIT) fragment = &stage;
    }
    if (!fragment) {
        LOG_WARN("world") << "PBR shader set has no fragment stage; keeping default PBR shading";
        return;
    }

    // ------------------------------------------------------------------------
    // 1. Patch Vertex Stage to export exact 1:1 meter-space position & normal
    //    on unused high locations 8 & 9 (texCoord[0..3] occupy locations 4..7).
    // ------------------------------------------------------------------------
    bool patchedVertex = false;
    std::string vertSrc;
    if (vertex && (*vertex)->module) {
        vertSrc = (*vertex)->module->source;
        const std::string vOutAnchor = "layout(location = 4) out vec2 texCoord[VSG_TEXCOORD_COUNT];";
        const std::string vOutRepl = R"(layout(location = 4) out vec2 texCoord[VSG_TEXCOORD_COUNT];
layout(location = 8) out vec3 v_fsimModelPos;
layout(location = 9) out vec3 v_fsimModelNrm;)";

        const std::string vAssignAnchor = R"(    eyePos = (mv * vertex).xyz;
    viewDir = - (mv * vertex).xyz;
    normalDir = (mv * normal).xyz;)";
        const std::string vAssignRepl = R"(    eyePos = (mv * vertex).xyz;
    viewDir = - (mv * vertex).xyz;
    normalDir = (mv * normal).xyz;
    v_fsimModelPos = vertex.xyz;
    v_fsimModelNrm = normal.xyz;)";

        const auto pVOut = vertSrc.find(vOutAnchor);
        const auto pVAssign = vertSrc.find(vAssignAnchor);
        if (pVOut != std::string::npos && pVAssign != std::string::npos) {
            vertSrc.replace(pVAssign, vAssignAnchor.size(), vAssignRepl);
            vertSrc.replace(pVOut, vOutAnchor.size(), vOutRepl);
            patchedVertex = true;
        } else {
            LOG_WARN("world") << "VSG PBR vertex shader anchors not found; skipping meter-space procedural skin";
        }
    }

    // ------------------------------------------------------------------------
    // 2. Patch Fragment Stage:
    //    - Enable VSG_SHADOWS_SOFT alongside VSG_SHADOWS_HARD
    //    - NaN-safe TBN for normal maps and directional soft-shadow Poisson disk
    //    - True 1:1 meter-scale procedural aerospace skin panels, hatches,
    //      rivets, stressed-skin oil-canning, gold-ITO canopies, and heat-tinted
    //      titanium exhaust nozzles
    //    - Balanced outdoor aviation sky/horizon/sun/ground IBL & crevice AO
    // ------------------------------------------------------------------------
    std::string src = (*fragment)->module->source;

    const std::string shadowDefineAnchor = R"(// define by default for backwards compatibility
#define VSG_SHADOWS_HARD)";
    const std::string shadowDefineReplacement = R"(// define by default for backwards compatibility
#ifndef VSG_SHADOWS_HARD
#define VSG_SHADOWS_HARD
#endif
#ifndef VSG_SHADOWS_SOFT
#define VSG_SHADOWS_SOFT
#endif)";

    const std::string fragInAnchor = "layout(location = 4) in vec2 texCoord[VSG_TEXCOORD_COUNT];";
    const std::string fragInReplacement = R"(layout(location = 4) in vec2 texCoord[VSG_TEXCOORD_COUNT];
layout(location = 8) in vec3 v_fsimModelPos;
layout(location = 9) in vec3 v_fsimModelNrm;)";

    const std::string pow5Anchor = R"(float pow5(const in float value)
{
    return value * value * value * value * value;
})";

    const std::string pow5Replacement = R"(float pow5(const in float value)
{
    return value * value * value * value * value;
}

// ----------------------------------------------------------------------------
// Aerospace 1:1 Real-Meter Procedural Surface Synthesis Helpers (alias-free)
// ----------------------------------------------------------------------------
float fsimHash12(vec2 p)
{
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

float fsimNoise2(vec2 p)
{
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(fsimHash12(i), fsimHash12(i + vec2(1.0, 0.0)), u.x),
               mix(fsimHash12(i + vec2(0.0, 1.0)), fsimHash12(i + vec2(1.0, 1.0)), u.x), u.y);
}

// Evaluates real-meter aerospace skin panels (0.85 m x 1.25 m frames/stringers),
// staggered running-bond butt joints, occasional inspection hatches, close-up
// flush fastener rows, per-panel hash, and panel-edge bevel gradient.
void fsimEvalAerospacePanels(vec2 uvM, vec2 panelSizeM, float footM,
                             out float seamMask, out float panelHash,
                             out float rivetMask, out vec2 bevelGrad)
{
    float detailFade = 1.0 - smoothstep(0.035, 0.24, footM);
    float microFade  = 1.0 - smoothstep(0.006, 0.048, footM);

    vec2 p = uvM / panelSizeM;
    float rowIdx = floor(p.y);
    float stagger = mod(rowIdx, 2.0) * 0.37;
    vec2 pStag = vec2(p.x + stagger, p.y);
    vec2 cellId = floor(pStag);
    vec2 f = fract(pStag);

    // Distance to nearest panel seam in physical metres
    float dxM = min(f.x, 1.0 - f.x) * panelSizeM.x;
    float dyM = min(f.y, 1.0 - f.y) * panelSizeM.y;
    float dMinM = min(dxM, dyM);

    // Razor-thin ~3.5 mm recessed structural panel seam, derivative-antialiased
    float seamHalfW = max(0.0038, footM * 0.72);
    float seamRaw = 1.0 - smoothstep(seamHalfW * 0.35, seamHalfW * 1.45, dMinM);
    seamMask = seamRaw * detailFade;

    // Subtle per-panel hash in [-1, 1] for metallic / roughness / tone variation
    float h0 = fsimHash12(cellId + vec2(11.3, 27.9));
    panelHash = (h0 - 0.5) * 2.0;

    // Occasional rectangular maintenance access hatch (~0.36 m x 0.26 m) on ~18% of bays
    float hatchSeed = fsimHash12(cellId + vec2(53.1, 7.4));
    if (hatchSeed > 0.82 && detailFade > 0.01)
    {
        vec2 localM = (f - vec2(0.5)) * panelSizeM;
        vec2 hHalf = vec2(0.18, 0.13);
        vec2 hd = abs(localM) - hHalf;
        float hEdge = abs(max(hd.x, hd.y));
        float hSeam = (1.0 - smoothstep(seamHalfW * 0.35, seamHalfW * 1.4, hEdge)) *
                      step(hd.x, 0.04) * step(hd.y, 0.04);
        seamMask = max(seamMask, hSeam * 0.92 * detailFade);
        if (hd.x < 0.0 && hd.y < 0.0)
        {
            panelHash = (fsimHash12(cellId + vec2(91.7, 4.2)) - 0.5) * 2.2;
        }
    }

    // Panel-edge micro-bevel normal slope (catches grazing sunlight crisply along panel edges)
    float bevW = max(0.016, footM * 1.6);
    float bx = (smoothstep(0.0, bevW, f.x * panelSizeM.x) - 1.0) +
               (1.0 - smoothstep(0.0, bevW, (1.0 - f.x) * panelSizeM.x));
    float by = (smoothstep(0.0, bevW, f.y * panelSizeM.y) - 1.0) +
               (1.0 - smoothstep(0.0, bevW, (1.0 - f.y) * panelSizeM.y));
    bevelGrad = vec2(bx, by) * (0.042 * detailFade);

    // Subtle stressed-skin oil-canning pillowing between 0.55 m structural stringers/frames
    vec2 bayPhase = uvM * (6.2831853 / vec2(0.58, 0.52));
    float bayAmp = (0.65 + 0.35 * fsimHash12(floor(uvM / vec2(0.58, 0.52)) + vec2(3.1, 8.7)));
    vec2 oilCan = vec2(cos(bayPhase.x) * sin(bayPhase.y), sin(bayPhase.x) * cos(bayPhase.y)) *
                  (0.0085 * bayAmp * detailFade);
    bevelGrad += oilCan;

    // Close-up flush aerospace rivet / fastener rows inset ~3.2 cm from panel edges (0.085 m pitch)
    rivetMask = 0.0;
    if (microFade > 0.01)
    {
        float nearEdge = (1.0 - smoothstep(0.020, 0.042, abs(dxM - 0.028))) +
                         (1.0 - smoothstep(0.020, 0.042, abs(dyM - 0.028)));
        if (nearEdge > 0.05)
        {
            vec2 rCell = fract(uvM / 0.085) - vec2(0.5);
            float rDist = length(rCell) * 0.085;
            float rDot = 1.0 - smoothstep(0.0035, 0.0085, rDist);
            rivetMask = clamp(nearEdge, 0.0, 1.0) * rDot * microFade;
        }
    }
})";

    const std::string normalAnchor = R"(    vec3 N = normalize(normalDir);
    vec3 T = normalize(q1 * st2.t - q2 * st1.t);
    vec3 B = -normalize(cross(N, T));
    mat3 TBN = mat3(T, B, N);

    result = normalize(TBN * tangentNormal);)";

    const std::string normalReplacement = R"(    vec3 N = normalize(normalDir);
    vec3 fsimDp2Perp = cross(q2, N);
    vec3 fsimDp1Perp = cross(N, q1);
    vec3 fsimT = fsimDp2Perp * st1.x + fsimDp1Perp * st2.x;
    vec3 fsimB = fsimDp2Perp * st1.y + fsimDp1Perp * st2.y;
    float fsimMaxLen = max(dot(fsimT, fsimT), dot(fsimB, fsimB));
    if (fsimMaxLen > 1e-12)
    {
        float fsimInvMax = inversesqrt(fsimMaxLen);
        mat3 TBN = mat3(fsimT * fsimInvMax, fsimB * fsimInvMax, N);
        result = normalize(TBN * tangentNormal);
    }
    else
    {
        result = N;
    })";

    const std::string postNormalAnchor = R"(    vec3 n = getNormal();
    vec3 v = normalize(viewDir);    // Vector from surface point to camera)";

    const std::string postNormalReplacement = R"(    vec3 n = getNormal();
    vec3 v = normalize(viewDir);    // Vector from surface point to camera

    // ------------------------------------------------------------------------
    // Meter-Scale Procedural Aerospace Skin, Canopy ITO & Titanium Exhaust PBR
    // ------------------------------------------------------------------------
    bool fsimIsCanopy = (baseColor.a < 0.96) || (perceptualRoughness <= 0.14 && metallic >= 0.68);
    bool fsimIsBareMetal = (!fsimIsCanopy) && (metallic >= 0.62) && (perceptualRoughness >= 0.14) && (perceptualRoughness <= 0.54);
    float fsimMaxC = max(baseColor.r, max(baseColor.g, baseColor.b));
    bool fsimIsDarkCavity = (!fsimIsCanopy) && (!fsimIsBareMetal) && (fsimMaxC < 0.10) && (metallic < 0.16);
    bool fsimIsWarmNozzle = fsimIsBareMetal && (baseColor.r > baseColor.b + 0.015) && (baseColor.r < 0.52);

    vec3 fsimMNorm = v_fsimModelNrm;
    float fsimMNormLen = length(fsimMNorm);
    fsimMNorm = (fsimMNormLen > 1e-5) ? (fsimMNorm / fsimMNormLen) : vec3(0.0, 1.0, 0.0);
    vec3 fsimAbsN = abs(fsimMNorm);
    float fsimFoot3D = max(length(fwidth(v_fsimModelPos)), 1e-4);

    if (fsimIsCanopy)
    {
        // Optical armored canopy glazing: razor-smooth finish (thin-film gold-ITO / cyan sheen in IBL below)
        perceptualRoughness = clamp(perceptualRoughness, 0.04, 0.075);
    }
    else if (fsimIsBareMetal)
    {
        // Brushed titanium / Inconel exhaust nozzles & metallic struts/fittings
        float fsimMetalFade = 1.0 - smoothstep(0.03, 0.28, fsimFoot3D);
        vec2 mUv = (fsimAbsN.y >= fsimAbsN.x && fsimAbsN.y >= fsimAbsN.z)
                       ? v_fsimModelPos.zx
                       : ((fsimAbsN.x >= fsimAbsN.z) ? v_fsimModelPos.zy : v_fsimModelPos.xy);
        float brush = fsimNoise2(vec2(mUv.x * 24.0, mUv.y * 86.0)) * 0.65 +
                      fsimNoise2(vec2(mUv.x * 6.5,  mUv.y * 19.0)) * 0.35;
        baseColor.rgb *= mix(1.0, 0.88 + 0.24 * brush, fsimMetalFade);
        perceptualRoughness = clamp(perceptualRoughness + (brush - 0.5) * 0.14 * fsimMetalFade, 0.14, 0.56);
        if (fsimIsWarmNozzle)
        {
            // Subtle axial feather seams on convergent-divergent afterburner nozzles
            float feather = abs(fract((mUv.y + mUv.x * 0.12) * 8.5) - 0.5);
            float fSeam = (1.0 - smoothstep(0.0, max(0.06, fsimFoot3D * 4.5), feather)) * fsimMetalFade;
            ambientOcclusion *= (1.0 - 0.30 * fSeam);
            baseColor.rgb *= (1.0 - 0.18 * fSeam);
        }
    }
    else if (!fsimIsDarkCavity)
    {
        // Aerospace painted / composite structural skin: exact 1:1 real-meter panel grid!
        // Choose dominant triplanar plane aligned with fuselage station (z), span (x), height (y).
        vec2 fsimPanelUv;
        vec2 fsimPanelSz;
        if (fsimAbsN.y >= fsimAbsN.x && fsimAbsN.y >= fsimAbsN.z)
        {
            // Upper/lower wings & dorsal/ventral fuselage: chord/station (z) x span (x)
            fsimPanelUv = vec2(v_fsimModelPos.z, v_fsimModelPos.x);
            fsimPanelSz = vec2(1.18, 0.92);
        }
        else if (fsimAbsN.x >= fsimAbsN.z)
        {
            // Fuselage flanks & vertical tail fins: station (z) x height (y)
            fsimPanelUv = vec2(v_fsimModelPos.z, v_fsimModelPos.y);
            fsimPanelSz = vec2(1.25, 0.85);
        }
        else
        {
            // Nose bulkheads / intake lips
            fsimPanelUv = vec2(v_fsimModelPos.x, v_fsimModelPos.y);
            fsimPanelSz = vec2(0.85, 0.85);
        }

        float fsimSeam = 0.0;
        float fsimPHash = 0.0;
        float fsimRivet = 0.0;
        vec2 fsimBevGrad = vec2(0.0);
        fsimEvalAerospacePanels(fsimPanelUv, fsimPanelSz, fsimFoot3D,
                                fsimSeam, fsimPHash, fsimRivet, fsimBevGrad);

        // Preserve baked livery markings while shattering the flat plastic look on both textured & untextured parts
#ifdef VSG_DIFFUSE_MAP
        const float fsimStrength = 0.82;
#else
        const float fsimStrength = 1.00;
#endif
        float fsimWeather = fsimNoise2(fsimPanelUv * 0.55 + vec2(2.7, 6.1)) * 0.6 +
                            fsimNoise2(fsimPanelUv * 2.3 + vec2(13.1, 4.9)) * 0.4;
        float fsimFarFade = 1.0 - smoothstep(0.08, 0.55, fsimFoot3D);

        // Per-panel tone, roughness & slight metallic sheen variation
        float toneShift = (fsimPHash * 0.038 + (fsimWeather - 0.5) * 0.055) * fsimStrength * fsimFarFade;
        baseColor.rgb *= (1.0 + toneShift);
        baseColor.rgb *= (1.0 - 0.16 * fsimSeam * fsimStrength - 0.08 * fsimRivet * fsimStrength);

        perceptualRoughness = clamp(
            perceptualRoughness + (fsimPHash * 0.058 + (fsimWeather - 0.5) * 0.06 + 0.09 * fsimSeam) * fsimStrength * fsimFarFade,
            0.12, 0.94);
        metallic = clamp(metallic + fsimPHash * 0.025 * fsimStrength * fsimFarFade, 0.0, 0.98);
        ambientOcclusion *= (1.0 - 0.25 * fsimSeam * fsimStrength - 0.14 * fsimRivet * fsimStrength);

        // Geometric crease / wing-root / pylon cavity self-occlusion proxy
        float fsimCurv = clamp(length(fwidth(fsimMNorm)) / max(fsimFoot3D * 3.0, 0.025), 0.0, 1.0);
        ambientOcclusion *= (1.0 - 0.14 * fsimCurv * fsimFarFade);

        // Transform panel-edge bevel + stressed-skin oil-canning normal perturbation cleanly to view space
        vec3 fsimPq1 = dFdx(eyePos);
        vec3 fsimPq2 = dFdy(eyePos);
        vec2 fsimPdu1 = dFdx(fsimPanelUv);
        vec2 fsimPdu2 = dFdy(fsimPanelUv);
        if (length(fsimPdu1) < 0.75 && length(fsimPdu2) < 0.75)
        {
            vec3 fsimPdp2 = cross(fsimPq2, n);
            vec3 fsimPdp1 = cross(n, fsimPq1);
            vec3 fsimPt = fsimPdp2 * fsimPdu1.x + fsimPdp1 * fsimPdu2.x;
            vec3 fsimPb = fsimPdp2 * fsimPdu1.y + fsimPdp1 * fsimPdu2.y;
            float fsimPmax = max(dot(fsimPt, fsimPt), dot(fsimPb, fsimPb));
            if (fsimPmax > 1e-10)
            {
                float fsimPinv = inversesqrt(fsimPmax);
                n = normalize(n + (fsimPt * fsimBevGrad.x + fsimPb * fsimBevGrad.y) * (fsimPinv * fsimStrength));
            }
        }
    }

    // Recompute derived PBR lobe terms after procedural aerospace material modulation
    diffuseColor = baseColor.rgb * (vec3(1.0) - f0) * (1.0 - metallic);
    alphaRoughness = perceptualRoughness * perceptualRoughness;
    specularColor = mix(f0, baseColor.rgb, metallic);
    reflectance = max(max(specularColor.r, specularColor.g), specularColor.b);
    reflectance90 = clamp(reflectance * 25.0, 0.0, 1.0);
    specularEnvironmentR0 = specularColor.rgb;
    specularEnvironmentR90 = vec3(1.0, 1.0, 1.0) * reflectance90;)";

    const std::string ambientAnchor = R"(    if (numAmbientLights>0)
    {
        // ambient lights
        for(int i = 0; i<numAmbientLights; ++i)
        {
            vec4 ambient_color = lightData.values[lightDataIndex++];
            color += (baseColor.rgb * ambient_color.rgb) * (ambient_color.a * ambientOcclusion);
        }
    })";

    const std::string ambientReplacement = R"(    vec3 fsimAmbientCol = vec3(0.0);
    if (numAmbientLights>0)
    {
        // ambient lights (energy-conserving split: metals & canopies get crisp atmospheric IBL below)
        for(int i = 0; i<numAmbientLights; ++i)
        {
            vec4 ambient_color = lightData.values[lightDataIndex++];
            fsimAmbientCol += ambient_color.rgb * ambient_color.a;
        }
        vec3 fsimAmbAlbedo = diffuseColor * 0.92 + baseColor.rgb * (0.10 * metallic);
        color += fsimAmbAlbedo * fsimAmbientCol * ambientOcclusion;
    })";

    const std::string dirShadowTbnAnchor = R"(        vec3 q1 = dFdx(eyePos);
        vec3 q2 = dFdy(eyePos);
        vec2 st1 = dFdx(texCoord[0]);
        vec2 st2 = dFdy(texCoord[0]);

        vec3 N = normalize(normalDir);
        vec3 T = normalize(q1 * st2.t - q2 * st1.t);
        vec3 B = -normalize(cross(N, T));

        // directional lights
        for(int i = 0; i<numDirectionalLights; ++i)
        {
            vec4 lightColor = lightData.values[lightDataIndex++];
            vec3 direction = -lightData.values[lightDataIndex++].xyz;)";

    const std::string dirShadowTbnReplacement = R"(        // Strictly finite, NaN-safe orthonormal tangent plane for 16-tap SoftShadows Poisson disk
        // (VSG's default dFdx(texCoord[0]) basis produces NaN on untextured canopy/nozzle/pylon parts!)
        vec3 N = normalize(normalDir);
        vec3 fsimShRef = (abs(N.z) < 0.9) ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
        vec3 T = normalize(cross(fsimShRef, N));
        vec3 B = normalize(cross(N, T));

        vec3 fsimSunDir = vec3(0.0, 0.0, 1.0);
        vec3 fsimSunCol = vec3(0.0);
        float fsimSunVis = 1.0;
        vec3 fsimUpDir = vec3(0.0, 1.0, 0.0);
        vec3 fsimSkyCol = vec3(0.0);
        vec3 fsimGroundCol = vec3(0.0);
        bool fsimHasSky = false;

        // directional lights
        for(int i = 0; i<numDirectionalLights; ++i)
        {
            vec4 lightColor = lightData.values[lightDataIndex++];
            vec3 direction = -lightData.values[lightDataIndex++].xyz;)";

    const std::string dirLoopBodyAnchor = R"(            // if light is too shadowed to effect the rendering skip it
            if (intensity < intensityMinimum ) continue;

            vec3 l = direction;         // Vector from surface point to light
            vec3 h = normalize(l+v);    // Half vector between both l and v
            float scale = intensity;

            color.rgb += BRDF(lightColor.rgb * scale, v, n, l, h, perceptualRoughness, metallic, specularEnvironmentR0, specularEnvironmentR90, alphaRoughness, diffuseColor, specularColor, ambientOcclusion);
        }
    })";

    const std::string dirLoopBodyReplacement = R"(            if (i == 0)
            {
                fsimSunDir = normalize(direction);
                fsimSunCol = lightColor.rgb * lightColor.a;
                fsimSunVis = (lightColor.a > 1e-4) ? clamp(intensity / lightColor.a, 0.0, 1.0) : 0.0;
            }
            else if (i == 1)
            {
                fsimUpDir = normalize(direction);
                fsimSkyCol = lightColor.rgb * lightColor.a;
                fsimHasSky = true;
            }
            else if (i == 2)
            {
                fsimGroundCol = lightColor.rgb * lightColor.a;
            }

            // if light is too shadowed to effect the rendering skip it
            if (intensity < intensityMinimum ) continue;

            vec3 l = direction;         // Vector from surface point to light
            vec3 h = normalize(l+v);    // Half vector between both l and v
            float scale = intensity;

            color.rgb += BRDF(lightColor.rgb * scale, v, n, l, h, perceptualRoughness, metallic, specularEnvironmentR0, specularEnvironmentR90, alphaRoughness, diffuseColor, specularColor, ambientOcclusion);
        }

        // Analytical aviation sky/horizon/sun/ground IBL + Gold-ITO Canopy & Titanium Exhaust Sheen
        if (fsimHasSky)
        {
            float fsimNdotV = clamp(abs(dot(n, v)), 0.001, 1.0);
            vec3 fsimRefl = reflect(-v, n);
            float fsimRUp = dot(fsimRefl, fsimUpDir);
            float fsimNUp = dot(n, fsimUpDir);

            vec3 fsimZenith = fsimSkyCol * vec3(0.88, 1.15, 1.68) * 2.45;
            vec3 fsimHorizon = mix(fsimSkyCol * 2.15, vec3(dot(fsimSkyCol, vec3(0.30, 0.59, 0.11)) * 2.95), 0.45);
            vec3 fsimGroundEnv = max(fsimGroundCol * 2.20, fsimAmbientCol * vec3(0.32, 0.36, 0.34));

            float fsimHWidth = mix(0.045, 0.55, perceptualRoughness);
            float fsimSkyMask = smoothstep(-fsimHWidth, fsimHWidth, fsimRUp);
            float fsimZenithBlend = pow(clamp(fsimRUp, 0.0, 1.0), mix(0.42, 0.85, perceptualRoughness));
            vec3 fsimUpperEnv = mix(fsimHorizon, fsimZenith, fsimZenithBlend);
            vec3 fsimLowerEnv = mix(fsimHorizon * 0.55, fsimGroundEnv, smoothstep(0.0, -0.55, fsimRUp));
            vec3 fsimEnvRad = mix(fsimLowerEnv, fsimUpperEnv, fsimSkyMask);

            // Crisp solar aureole / sky glint reflected in canopies, bare titanium, and stressed-skin oil-canning
            float fsimRdotS = max(dot(fsimRefl, fsimSunDir), 0.0);
            float fsimSunExp = mix(150.0, 7.0, perceptualRoughness * perceptualRoughness);
            float fsimSunGlint = pow(fsimRdotS, fsimSunExp) * mix(1.65, 0.16, perceptualRoughness);
            fsimEnvRad += fsimSunCol * (fsimSunGlint * (0.20 + 0.80 * fsimSunVis));

            vec3 fsimF0 = specularEnvironmentR0;
            if (fsimIsCanopy)
            {
                // Gold-ITO / radar-absorbing iridescent thin-film Fresnel shift on cockpit canopies
                float fsimGraz = pow(1.0 - fsimNdotV, 2.2);
                bool fsimGoldIto = (baseColor.r > baseColor.b + 0.06);
                vec3 fsimThinFilm = fsimGoldIto
                                        ? mix(vec3(0.88, 0.66, 0.24), vec3(0.45, 0.86, 0.92), fsimGraz * 0.58)
                                        : mix(vec3(0.34, 0.48, 0.62), vec3(0.68, 0.84, 0.96), fsimGraz * 0.65);
                fsimF0 = mix(fsimF0, fsimThinFilm, 0.55);
            }
            else if (fsimIsWarmNozzle)
            {
                // Heat-tinted brushed titanium / Inconel thermal iridescence on jet exhaust petals
                float fsimHeatGraz = pow(1.0 - fsimNdotV, 2.0);
                vec3 fsimHeatTint = mix(vec3(0.62, 0.50, 0.36), vec3(0.46, 0.44, 0.68), fsimHeatGraz * 0.65);
                fsimF0 = mix(fsimF0, fsimHeatTint, 0.42);
            }

            vec3 fsimF90 = max(vec3(1.0 - perceptualRoughness), fsimF0);
            vec3 fsimFresnel = fsimF0 + (fsimF90 - fsimF0) * pow5(1.0 - fsimNdotV);
            float fsimSpecWeight = mix(1.0, 0.34, perceptualRoughness * perceptualRoughness);
            float fsimSpecAO = clamp(pow(fsimNdotV + ambientOcclusion, exp2(-16.0 * perceptualRoughness - 1.0)) - 1.0 + ambientOcclusion, 0.0, 1.0);

            // Grounded belly/underside shadow contrast so airframes read with heavy real-world volume
            float fsimBellyOccl = mix(0.76, 1.0, smoothstep(-0.65, 0.20, fsimNUp));
            vec3 fsimHemiDiff = mix(fsimGroundCol * 0.48, fsimSkyCol * 0.46, 0.5 + 0.5 * fsimNUp);
            color.rgb += (diffuseColor * fsimHemiDiff * (0.24 * ambientOcclusion * fsimBellyOccl))
                       + (fsimFresnel * fsimEnvRad * (fsimSpecWeight * fsimSpecAO));
        }
    })";

    const auto pShadowDef = src.find(shadowDefineAnchor);
    const auto pFragIn = src.find(fragInAnchor);
    const auto pPow5 = src.find(pow5Anchor);
    const auto pNormal = src.find(normalAnchor);
    const auto pPostNormal = src.find(postNormalAnchor);
    const auto pAmbient = src.find(ambientAnchor);
    const auto pDirTbn = src.find(dirShadowTbnAnchor);
    const auto pDirBody = src.find(dirLoopBodyAnchor);

    if (pShadowDef == std::string::npos || pFragIn == std::string::npos || pPow5 == std::string::npos ||
        pNormal == std::string::npos || pPostNormal == std::string::npos || pAmbient == std::string::npos ||
        pDirTbn == std::string::npos || pDirBody == std::string::npos) {
        LOG_WARN("world") << "VSG PBR fragment shader anchors not found; keeping default PBR shading";
        return;
    }

    const std::string postNormalFallback = R"(    vec3 n = getNormal();
    vec3 v = normalize(viewDir);    // Vector from surface point to camera
    bool fsimIsCanopy = (baseColor.a < 0.96) || (perceptualRoughness <= 0.14 && metallic >= 0.68);
    bool fsimIsBareMetal = (!fsimIsCanopy) && (metallic >= 0.62) && (perceptualRoughness >= 0.14) && (perceptualRoughness <= 0.54);
    bool fsimIsWarmNozzle = fsimIsBareMetal && (baseColor.r > baseColor.b + 0.015) && (baseColor.r < 0.52);)";

    // Apply replacements strictly from back to front so earlier offsets remain exact.
    src.replace(pDirBody, dirLoopBodyAnchor.size(), dirLoopBodyReplacement);
    src.replace(pDirTbn, dirShadowTbnAnchor.size(), dirShadowTbnReplacement);
    src.replace(pAmbient, ambientAnchor.size(), ambientReplacement);
    if (patchedVertex) {
        src.replace(pPostNormal, postNormalAnchor.size(), postNormalReplacement);
    } else {
        src.replace(pPostNormal, postNormalAnchor.size(), postNormalFallback);
    }
    src.replace(pNormal, normalAnchor.size(), normalReplacement);
    if (patchedVertex) {
        src.replace(pPow5, pow5Anchor.size(), pow5Replacement);
        src.replace(pFragIn, fragInAnchor.size(), fragInReplacement);
    }
    src.replace(pShadowDef, shadowDefineAnchor.size(), shadowDefineReplacement);

    shaderSet.variants.clear();
    if (patchedVertex && vertex) {
        auto patchedV = vsg::ShaderStage::create((*vertex)->stage, (*vertex)->entryPointName, vertSrc, (*vertex)->module->hints);
        patchedV->specializationConstants = (*vertex)->specializationConstants;
        *vertex = patchedV;
    }
    auto patchedF = vsg::ShaderStage::create((*fragment)->stage, (*fragment)->entryPointName, src, (*fragment)->module->hints);
    patchedF->specializationConstants = (*fragment)->specializationConstants;
    *fragment = patchedF;
}

void tacviewColorsForForce(TacviewForce force,
                           bool selected,
                           vsg::vec4& outBaseColor,
                           vsg::vec4& outRimColor) noexcept {
    switch (force) {
    case TacviewForce::Blue:
        // Deep Sapphire/Cobalt Blue body + vibrant electric cyan Fresnel rim
        outBaseColor = vsg::vec4(0.055f, 0.30f, 0.94f, 0.48f);
        outRimColor  = vsg::vec4(0.32f, 0.86f, 1.58f, 1.05f);
        break;
    case TacviewForce::Red:
        // Bold Tacview Crimson/Scarlet Red body + luminous coral-red Fresnel rim
        outBaseColor = vsg::vec4(0.90f, 0.085f, 0.095f, 0.48f);
        outRimColor  = vsg::vec4(1.62f, 0.42f, 0.26f, 1.05f);
        break;
    case TacviewForce::Weapon:
        // High-visibility Solar Amber-Gold body + hot white-gold Fresnel rim
        outBaseColor = vsg::vec4(0.96f, 0.56f, 0.05f, 0.52f);
        outRimColor  = vsg::vec4(1.75f, 1.32f, 0.36f, 1.15f);
        break;
    case TacviewForce::Neutral:
    default:
        // Crisp tactical steel-teal body + cool ice-silver rim
        outBaseColor = vsg::vec4(0.34f, 0.52f, 0.62f, 0.46f);
        outRimColor  = vsg::vec4(0.84f, 0.98f, 1.14f, 1.00f);
        break;
    }

    if (selected) {
        // Keep team base color recognizable while lighting the silhouette in Imperial Gold
        outBaseColor.x = std::min(outBaseColor.x * 1.15f, 1.15f);
        outBaseColor.y = std::min(outBaseColor.y * 1.15f, 1.15f);
        outBaseColor.z = std::min(outBaseColor.z * 1.15f, 1.15f);
        outRimColor    = vsg::vec4(1.98f, 1.56f, 0.24f, 1.42f);
    }
}

TacviewEntityShaderLibrary::TacviewEntityShaderLibrary() {
    auto vert = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main", kTacviewEntityVertGlsl);
    auto frag = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", kTacviewEntityFragGlsl);
    vsg::ShaderStages stages{vert, frag};
    auto compiler = vsg::ShaderCompiler::create();
    if (!compiler || !compiler->supported() || !compiler->compile(stages)) {
        LOG_WARN("world") << "Tacview 3-D entity shader failed to compile; falling back to default aircraft shading";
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
        VkVertexInputBindingDescription{1, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX}};
    vsg::VertexInputState::Attributes vAttribs{
        VkVertexInputAttributeDescription{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
        VkVertexInputAttributeDescription{1, 1, VK_FORMAT_R32G32B32_SFLOAT, 0}};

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

void TacviewEntityShaderLibrary::writeEntityUbo(vsg::vec4Array& ubo,
                                                TacviewForce force,
                                                bool selected,
                                                float scaleFactor) noexcept {
    if (ubo.size() < 4) return;
    vsg::vec4 baseCol, rimCol;
    tacviewColorsForForce(force, selected, baseCol, rimCol);
    const float clampedScale = std::clamp(scaleFactor, 1.0f, 120.0f);
    // Slightly crisper crease accent when magnified at BVR ranges so silhouettes pop unmistakably
    const float creaseW = std::clamp(0.16f + 0.14f * std::min((clampedScale - 1.0f) / 12.0f, 1.0f), 0.16f, 0.30f);
    ubo.set(0, baseCol);
    ubo.set(1, rimCol);
    ubo.set(2, vsg::vec4(selected ? 1.0f : 0.0f, clampedScale, creaseW, 0.24f));
    ubo.set(3, vsg::vec4(0.92f, 0.96f, 1.00f, 0.28f));
    ubo.dirty();
}

vsg::ref_ptr<vsg::StateGroup> TacviewEntityShaderLibrary::createEntityInstance(
    vsg::ref_ptr<vsg::Node> strippedGeometry,
    vsg::ref_ptr<vsg::vec4Array>& outUbo,
    TacviewForce force,
    bool selected) const {
    if (!valid_ || !strippedGeometry) return {};
    outUbo = vsg::vec4Array::create(4);
    outUbo->properties.dataVariance = vsg::DYNAMIC_DATA;
    writeEntityUbo(*outUbo, force, selected, 1.0f);

    auto descSet = vsg::DescriptorSet::create(
        setLayout_,
        vsg::Descriptors{vsg::DescriptorBuffer::create(outUbo, 0, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER)});
    auto sg = vsg::StateGroup::create();
    sg->add(bindPipeline_);
    sg->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout_, 0, descSet));
    sg->addChild(strippedGeometry);
    return sg;
}

} // namespace fsim::world
