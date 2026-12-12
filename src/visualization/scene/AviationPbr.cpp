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

    // Subtle fuselage/wing directional modulation (brighter top, deeper underside for crisp 3-D roll & wing relief)
    vec3 bodyShade = baseCol * (ubo.flags.w + 0.62 * wrapKey + 0.22 * wrapFill + 0.12 * hemiUp);
    bodyShade += baseCol * (0.14 * ndlKick);

    // Crisp view-space Fresnel rim glow (classic high-contrast Tacview 3-D hologram-metallic edge without blowing out body)
    float fresnelBroad = pow(1.0 - ndv, 2.35);
    float fresnelRazor = pow(1.0 - ndv, 4.60);
    vec3 rimGlow = rimCol * ((0.42 * fresnelBroad + 0.56 * fresnelRazor) * rimBoost);

    // Keep rich saturated team color across the full airframe; selection highlights rim in Imperial Gold
    vec3 color = bodyShade * (1.0 - 0.28 * metallic) + specKey * 0.72 + specFill * 0.65 + rimGlow;
    if (selected > 0.5) {
        color += rimCol * (0.10 * fresnelBroad);
    }

    // Clamp extreme specular spikes while keeping vibrant HDR rim pop under ACES tonemapping
    color = min(color, vec3(2.8));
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
    //    - Respect each aircraft's authored GLB baseColor/ORM/normal maps directly
    //      (zero invented shader panel grids, hatches, or procedural noise),
    //      with optical canopy glazing and brushed metallic exhaust shading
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

// Real 3-D geometric crease self-occlusion (derived strictly from actual mesh
// normals — zero invented surface grid lines, hatches, or procedural noise).
float fsimEvalAerospaceSkin(vec3 modelNrm, float footM)
{
    float farFade = 1.0 - smoothstep(0.08, 0.55, footM);
    float curv = clamp(length(fwidth(modelNrm)) / max(footM * 3.0, 0.025), 0.0, 1.0);
    return curv * farFade;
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
    // Meter-Scale Procedural Aerospace Skin, Polycarbonate/Gold-ITO Canopy & Titanium Exhaust PBR
    // ------------------------------------------------------------------------
    // Strict canopy/cockpit-glass detection: matches GLB canopy (rough=0.05, met=0.88..0.92, base<=0.55)
    // and glass (rough=0.06, met=0.88) without ever misclassifying brushed metal (rough=0.24) or struts.
    float fsimMaxC = max(baseColor.r, max(baseColor.g, baseColor.b));
    bool fsimIsCanopy = (baseColor.a < 0.96) || (perceptualRoughness <= 0.085 && metallic >= 0.80 && fsimMaxC < 0.56);
    bool fsimIsGoldCanopy = fsimIsCanopy && (baseColor.r > baseColor.b + 0.06);
    bool fsimIsBareMetal = (!fsimIsCanopy) && (metallic >= 0.62) && (perceptualRoughness >= 0.12) && (perceptualRoughness <= 0.54);
    bool fsimIsDarkCavity = (!fsimIsCanopy) && (!fsimIsBareMetal) && (fsimMaxC < 0.10) && (metallic < 0.16);
    bool fsimIsWarmNozzle = fsimIsBareMetal && (baseColor.r > baseColor.b + 0.015) && (baseColor.r < 0.52);

    vec3 fsimMNorm = v_fsimModelNrm;
    float fsimMNormLen = length(fsimMNorm);
    fsimMNorm = (fsimMNormLen > 1e-5) ? (fsimMNorm / fsimMNormLen) : vec3(0.0, 1.0, 0.0);
    vec3 fsimAbsN = abs(fsimMNorm);
    float fsimFoot3D = max(length(fwidth(v_fsimModelPos)), 1e-4);

    if (fsimIsCanopy)
    {
        // Optical stretched polycarbonate (n ~= 1.584 -> F0 ~= 0.051) or vacuum-deposited Gold-ITO
        // stealth canopy coating: razor-smooth glazing with deep shaded cockpit interior straight-on
        // and crisp grazing Schlick Fresnel reflection of the sky dome & horizon.
        perceptualRoughness = fsimIsGoldCanopy ? 0.038 : 0.030;
    }
    else if (fsimIsBareMetal)
    {
        // Brushed titanium / Inconel exhaust nozzles & metallic struts/fittings
        float fsimMetalFade = 1.0 - smoothstep(0.03, 0.28, fsimFoot3D);
        if (fsimMetalFade > 0.01)
        {
            vec2 mUv = (fsimAbsN.y >= fsimAbsN.x && fsimAbsN.y >= fsimAbsN.z)
                           ? v_fsimModelPos.zx
                           : ((fsimAbsN.x >= fsimAbsN.z) ? v_fsimModelPos.zy : v_fsimModelPos.xy);
            float brush = fsimNoise2(vec2(mUv.x * 24.0, mUv.y * 86.0)) * 0.65 +
                          fsimNoise2(vec2(mUv.x * 6.5,  mUv.y * 19.0)) * 0.35;
            baseColor.rgb *= mix(1.0, 0.90 + 0.20 * brush, fsimMetalFade);
            perceptualRoughness = clamp(perceptualRoughness + (brush - 0.5) * 0.12 * fsimMetalFade,
                                        fsimIsWarmNozzle ? 0.24 : 0.18, 0.58);
        }
    }
    else if (!fsimIsDarkCavity && fsimFoot3D < 0.55)
    {
        // Preserve each aircraft's authored GLB baseColor/ORM/normal maps untouched;
        // apply only real 3-D geometric crease self-occlusion (wing roots, canopy sills, control gaps).
        ambientOcclusion *= (1.0 - 0.10 * fsimEvalAerospaceSkin(fsimMNorm, fsimFoot3D));
    }

    // Recompute derived PBR lobe terms after procedural aerospace material modulation
    if (fsimIsCanopy)
    {
        // Deep smoked cockpit interior absorption (eliminates solid opaque pastel-blue / beige plastic look)
        // paired with physically accurate optical Fresnel F0 for both direct sun GGX and sky/horizon IBL.
        diffuseColor = fsimIsGoldCanopy ? vec3(0.022, 0.015, 0.006) : vec3(0.012, 0.016, 0.022);
        alphaRoughness = perceptualRoughness * perceptualRoughness;
        specularColor = fsimIsGoldCanopy ? vec3(0.24, 0.17, 0.055) : vec3(0.052, 0.058, 0.066);
        reflectance = max(max(specularColor.r, specularColor.g), specularColor.b);
        reflectance90 = 0.96;
        specularEnvironmentR0 = specularColor;
        specularEnvironmentR90 = fsimIsGoldCanopy ? vec3(0.96, 0.86, 0.62) : vec3(0.95, 0.97, 1.00);
    }
    else
    {
        diffuseColor = baseColor.rgb * (vec3(1.0) - f0) * (1.0 - metallic);
        alphaRoughness = perceptualRoughness * perceptualRoughness;
        specularColor = mix(f0, baseColor.rgb, metallic);
        reflectance = max(max(specularColor.r, specularColor.g), specularColor.b);
        reflectance90 = clamp(reflectance * 25.0, 0.0, 1.0);
        specularEnvironmentR0 = specularColor.rgb;
        specularEnvironmentR90 = vec3(1.0, 1.0, 1.0) * reflectance90;
    })";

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
    float fsimAtmoBetaM = 4.0e-6;
    float fsimAtmoOvercast = 0.0;
    float fsimAtmoEyeAltM = -1.0;
    if (numAmbientLights>0)
    {
        // ambient lights (ambient[0] = sky fill; ambient[1] with intensity < 1e-4 carries live weather/altitude)
        for(int i = 0; i<numAmbientLights; ++i)
        {
            vec4 ambient_color = lightData.values[lightDataIndex++];
            if (ambient_color.a < 1.0e-4 && ambient_color.r > 1.0e-8)
            {
                fsimAtmoBetaM = clamp(ambient_color.r, 1.0e-6, 0.03);
                fsimAtmoOvercast = clamp(ambient_color.g, 0.0, 1.0);
                fsimAtmoEyeAltM = max(ambient_color.b * 1000.0, 0.0);
                continue;
            }
            fsimAmbientCol += ambient_color.rgb * ambient_color.a;
        }
        // Canopies absorb straight-through light into the shaded cockpit; airframes receive balanced sky fill.
        vec3 fsimAmbAlbedo = fsimIsCanopy ? diffuseColor : (diffuseColor * 1.12 + baseColor.rgb * (0.10 * metallic));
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

    const std::string dirShadowCallAnchor = R"(            int shadowMapCount = int(lightData.values[lightDataIndex].r);
            if (shadowMapCount > 0)
            {
                if (intensity >= intensityMinimum)
                    intensity *= (1.0-calculateShadowCoverageForDirectionalLight(lightDataIndex, shadowMapIndex, T, B, color));

                lightDataIndex += 1 + 8 * shadowMapCount;
                shadowMapIndex += shadowMapCount;
            })";

    const std::string dirShadowCallReplacement = R"(            int shadowMapCount = int(lightData.values[lightDataIndex].r);
            float fsimNdotL = dot(n, direction);
            if (shadowMapCount > 0)
            {
                // Back-facing pixels receive zero direct solar irradiance and cannot reflect direct sun through solid airframe.
                if (intensity >= intensityMinimum && fsimNdotL > 0.0)
                    intensity *= (1.0-calculateShadowCoverageForDirectionalLight(lightDataIndex, shadowMapIndex, T, B, color));
                else if (fsimNdotL <= 0.0)
                    intensity = 0.0;

                lightDataIndex += 1 + 8 * shadowMapCount;
                shadowMapIndex += shadowMapCount;
            })";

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
                fsimSunVis = (lightColor.a > 1e-4 && fsimNdotL > 0.0) ? clamp(intensity / lightColor.a, 0.0, 1.0) : 0.0;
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

            // if light is too shadowed or back-facing to affect the rendering skip it
            if (intensity < intensityMinimum || fsimNdotL <= 0.0) continue;

            if (i == 0)
            {
                vec3 l = direction;         // Vector from surface point to sun
                vec3 h = normalize(l+v);    // Half vector between both l and v
                float scale = intensity;

                color.rgb += BRDF(lightColor.rgb * scale, v, n, l, h, perceptualRoughness, metallic, specularEnvironmentR0, specularEnvironmentR90, alphaRoughness, diffuseColor, specularColor, ambientOcclusion);
            }
            else
            {
                // Hemisphere diffuse sky/ground fill (specular reflections are handled by the analytical IBL below).
                color.rgb += diffuseColor * (lightColor.rgb * (intensity * fsimNdotL * (1.0 / PI)));
            }
        }

        // Analytical aviation sky/horizon/sun/ground IBL + Polycarbonate/Gold-ITO Canopy & Unified Aerial Perspective
        if (fsimHasSky)
        {
            float fsimNdotV = clamp(abs(dot(n, v)), 0.001, 1.0);
            vec3 fsimRefl = reflect(-v, n);
            float fsimRUp = dot(fsimRefl, fsimUpDir);
            float fsimNUp = dot(n, fsimUpDir);

            // High-contrast outdoor sky dome reflection: deep cobalt zenith, luminous Mie horizon band,
            // and realistic darker ocean/terrain below so curved canopies & polished titanium read as real optics.
            float fsimSkyLum = dot(fsimSkyCol, vec3(0.2126, 0.7152, 0.0722));
            vec3 fsimZenith = mix(fsimSkyCol * vec3(0.46, 0.84, 1.62) * 2.15, fsimSkyCol * 1.85, fsimAtmoOvercast);
            vec3 fsimHorizon = mix(fsimSkyCol * vec3(1.12, 1.18, 1.25) * 2.45,
                                   vec3(fsimSkyLum * 3.10), 0.55 + 0.30 * fsimAtmoOvercast);
            vec3 fsimGroundEnv = max(fsimGroundCol * 1.95, fsimAmbientCol * vec3(0.24, 0.30, 0.36));

            float fsimHWidth = mix(0.026, 0.48, perceptualRoughness);
            float fsimSkyMask = smoothstep(-fsimHWidth, fsimHWidth, fsimRUp);
            float fsimZenithBlend = pow(clamp(fsimRUp, 0.0, 1.0), mix(0.36, 0.80, perceptualRoughness));
            vec3 fsimUpperEnv = mix(fsimHorizon, fsimZenith, fsimZenithBlend);
            // Crisp Mie horizon glow ribbon right above the horizon line (unmistakable real curved canopy reflection cue!)
            float fsimHorizBand = exp(-pow(max(fsimRUp, 0.0) / mix(0.09, 0.32, perceptualRoughness), 2.0)) * fsimSkyMask;
            fsimUpperEnv += fsimHorizon * (fsimHorizBand * mix(0.42, 0.08, perceptualRoughness));
            vec3 fsimLowerEnv = mix(fsimHorizon * 0.42, fsimGroundEnv, smoothstep(0.0, -0.38, fsimRUp));
            vec3 fsimEnvRad = mix(fsimLowerEnv, fsimUpperEnv, fsimSkyMask);

            // Subtle solar sky-aureole reflection strictly gated by direct solar visibility (zero fake glow in shadow!).
            float fsimRdotS = dot(fsimRefl, fsimSunDir);
            if (fsimRdotS > 0.001 && fsimSunVis > 0.001)
            {
                float fsimSunExp = mix(220.0, 10.0, perceptualRoughness * perceptualRoughness);
                float fsimSunGlint = pow(fsimRdotS, fsimSunExp) * mix(1.15, 0.10, perceptualRoughness);
                fsimEnvRad += fsimSunCol * (fsimSunGlint * fsimSunVis);
            }

            vec3 fsimF0 = specularEnvironmentR0;
            vec3 fsimF90 = max(vec3(1.0 - perceptualRoughness), fsimF0);
            if (fsimIsCanopy)
            {
                // Exact Schlick Fresnel for stretched polycarbonate (F0 ~= 0.051) or thin-film Gold-ITO coating:
                // dark translucent cockpit depth straight-on, crisp mirror sky/horizon reflection at grazing angles.
                if (fsimIsGoldCanopy)
                {
                    float fsimGrazShift = pow(1.0 - fsimNdotV, 2.6);
                    fsimF0 = mix(vec3(0.24, 0.17, 0.055), vec3(0.68, 0.56, 0.24), fsimGrazShift * 0.55);
                    fsimF90 = mix(vec3(0.95, 0.82, 0.46), vec3(0.76, 0.90, 0.88), fsimGrazShift * 0.35);
                }
                else
                {
                    fsimF0 = vec3(0.052, 0.058, 0.066);
                    fsimF90 = vec3(0.94, 0.96, 1.00);
                }
            }
            else if (fsimIsWarmNozzle)
            {
                // Heat-tinted brushed titanium / Inconel thermal iridescence on jet exhaust petals
                float fsimHeatGraz = pow(1.0 - fsimNdotV, 2.0);
                vec3 fsimHeatTint = mix(vec3(0.62, 0.50, 0.36), vec3(0.46, 0.44, 0.68), fsimHeatGraz * 0.65);
                fsimF0 = mix(fsimF0, fsimHeatTint, 0.42);
            }

            vec3 fsimFresnel = fsimF0 + (fsimF90 - fsimF0) * pow5(1.0 - fsimNdotV);
            float fsimSpecWeight = mix(1.0, 0.36, perceptualRoughness * perceptualRoughness);
            float fsimSpecAO = (ambientOcclusion < 0.995)
                                   ? clamp(pow(fsimNdotV + ambientOcclusion, exp2(-16.0 * perceptualRoughness - 1.0)) - 1.0 + ambientOcclusion, 0.0, 1.0)
                                   : 1.0;

            // Balanced outdoor 2*pi sky-dome + ocean/terrain bounce diffuse irradiance so shaded sides of
            // Light Compass Ghost Grey / tactical paint schemes read with realistic daylight volume rather than charcoal.
            float fsimBellyOccl = mix(0.84, 1.0, smoothstep(-0.70, 0.25, fsimNUp));
            vec3 fsimSkyDomeDiff = fsimSkyCol * (0.68 + 0.22 * fsimAtmoOvercast);
            vec3 fsimGroundDomeDiff = max(fsimGroundCol * 1.15, fsimSkyCol * 0.28);
            vec3 fsimHemiDiff = mix(fsimGroundDomeDiff, fsimSkyDomeDiff, 0.5 + 0.5 * fsimNUp);
            float fsimHemiGain = fsimIsCanopy ? 0.12 : 0.68;
            color.rgb += (diffuseColor * fsimHemiDiff * (fsimHemiGain * ambientOcclusion * fsimBellyOccl))
                       + (fsimFresnel * fsimEnvRad * (fsimSpecWeight * fsimSpecAO));

            // Gentle luminance-preserving highlight shoulder above 0.82 keeps 3-D cylindrical shading crisp
            // on bright sunlit white missile airframes (Meteor / AIM-120 / PL-15) instead of clipping flat white.
            float fsimLum = dot(color.rgb, vec3(0.2126, 0.7152, 0.0722));
            if (fsimLum > 0.82)
            {
                float fsimComp = 0.82 + 0.24 * (1.0 - exp(-(fsimLum - 0.82) / 0.36));
                color.rgb *= (fsimComp / max(fsimLum, 1e-4));
            }

            // Unified physically-based Rayleigh + live Koschmieder Mie aerial perspective for aircraft & missiles:
            // negligible at close range (< 100 m), blending distant airframes seamlessly into Earth/Ocean/SkyDome haze.
            float fsimDist = length(eyePos);
            if (fsimDist > 35.0)
            {
                const vec3 fsimBetaR = vec3(5.802e-6, 13.558e-6, 33.100e-6);
                const float fsimScaleR = 8000.0;
                const float fsimScaleM = 1200.0;
                const float fsimG = 0.76;
                vec3 fsimViewRay = eyePos / fsimDist;
                float fsimCosZen = max(abs(dot(fsimViewRay, fsimUpDir)), 0.02);
                float fsimH0 = (fsimAtmoEyeAltM >= 0.0) ? fsimAtmoEyeAltM : 0.0;
                float fsimH1 = max(fsimH0 + dot(eyePos, fsimUpDir), 0.0);
                float fsimDhR = (fsimH1 - fsimH0) / fsimScaleR;
                float fsimPathR = (abs(fsimDhR) > 1e-3)
                    ? (fsimDist * (exp(-fsimH0 / fsimScaleR) - exp(-fsimH1 / fsimScaleR)) / fsimDhR)
                    : (fsimDist * exp(-0.5 * (fsimH0 + fsimH1) / fsimScaleR));
                float fsimDhM = (fsimH1 - fsimH0) / fsimScaleM;
                float fsimPathM = (abs(fsimDhM) > 1e-3)
                    ? (fsimDist * (exp(-fsimH0 / fsimScaleM) - exp(-fsimH1 / fsimScaleM)) / fsimDhM)
                    : (fsimDist * exp(-0.5 * (fsimH0 + fsimH1) / fsimScaleM));
                fsimPathR = min(max(fsimPathR, 0.0), fsimScaleR / fsimCosZen);
                fsimPathM = min(max(fsimPathM, 0.0), fsimScaleM / fsimCosZen);

                vec3 fsimTauR = fsimBetaR * fsimPathR;
                vec3 fsimTauM = vec3(fsimAtmoBetaM * fsimPathM);
                vec3 fsimTauT = max(fsimTauR + fsimTauM, vec3(1e-7));
                vec3 fsimFex = exp(-fsimTauT);

                float fsimCosTh = dot(fsimViewRay, fsimSunDir);
                float fsimPhR = 0.0596831 * (1.0 + fsimCosTh * fsimCosTh);
                float fsimGG = fsimG * fsimG;
                float fsimDen = max(1.0 + fsimGG - 2.0 * fsimG * fsimCosTh, 1e-4);
                float fsimPhM = 0.1193662 * (1.0 - fsimGG) * (1.0 + fsimCosTh * fsimCosTh) / ((2.0 + fsimGG) * fsimDen * sqrt(fsimDen));
                float fsimMultiH = 0.85 * (1.0 - fsimCosZen);
                vec3 fsimSkyT = mix(vec3(0.84, 1.06, 1.42), vec3(0.96, 0.99, 1.04), fsimAtmoOvercast);
                vec3 fsimInScat = ((fsimTauR * (fsimPhR + fsimMultiH) + fsimTauM * fsimPhM) / fsimTauT * (fsimSunCol * 1.16)
                                  + fsimAmbientCol * fsimSkyT * mix(1.08, 1.38, fsimAtmoOvercast)) * (vec3(1.0) - fsimFex);
                color.rgb = color.rgb * fsimFex + fsimInScat;
            }
        }
    })";

    const std::string softShadowAnchor = R"(float calculateShadowCoverageForDirectionalLightSoft(int lightDataIndex, int shadowMapIndex, vec3 T, vec3 B, inout vec3 color)
{
    vec4 shadowMapSettings = lightData.values[lightDataIndex++];
    int shadowMapCount = int(shadowMapSettings.r);

    const float viableSampleRatio = 1;

    // Godot's implementation
    float diskRotation = quick_hash(gl_FragCoord.xy) * 2 * PI;
    mat2 diskRotationMatrix = mat2(cos(diskRotation), sin(diskRotation), -sin(diskRotation), cos(diskRotation));

    float overallCoverage = 0;
    float overallSampleCount = 0;
    while (shadowMapCount > 0)
    {
        mat4 sm_matrix = mat4(lightData.values[lightDataIndex],
                              lightData.values[lightDataIndex+1],
                              lightData.values[lightDataIndex+2],
                              lightData.values[lightDataIndex+3]);

        float coverage = 0;
        int viableSamples = 0;
        for (int i = 0; i < POISSON_DISK_SAMPLE_COUNT; i += POISSON_DISK_SAMPLE_COUNT / min(shadowSamples, POISSON_DISK_SAMPLE_COUNT))
        {
            float penumbraRadius = shadowMapSettings.g;
            vec2 rotatedDisk = penumbraRadius * diskRotationMatrix * POISSON_DISK[i];
            vec4 sm_tc = sm_matrix * vec4(eyePos + rotatedDisk.x * T + rotatedDisk.y * B, 1.0);
            sm_tc = vec4(sm_tc.xyz / sm_tc.w, 1.0);
            if (sm_tc.x >= 0.0 && sm_tc.x <= 1.0 && sm_tc.y >= 0.0 && sm_tc.y <= 1.0 && sm_tc.z >= 0.0 && sm_tc.z <= 1.0)
            {
                coverage += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(sm_tc.st, shadowMapIndex, sm_tc.z)).r;
                ++viableSamples;
            }
        }

        coverage /= max(viableSamples, 1);
        overallSampleCount += viableSamples;
        overallCoverage = mix(overallCoverage, coverage, viableSamples / max(overallSampleCount, 1));

        if (overallSampleCount >= viableSampleRatio * min(shadowSamples, POISSON_DISK_SAMPLE_COUNT))
        {
        #ifdef SHADOWMAP_DEBUG
            if (shadowMapIndex==0) color = vec3(1.0, 0.0, 0.0);
            else if (shadowMapIndex==1) color = vec3(0.0, 1.0, 0.0);
            else if (shadowMapIndex==2) color = vec3(0.0, 0.0, 1.0);
            else if (shadowMapIndex==3) color = vec3(1.0, 1.0, 0.0);
            else if (shadowMapIndex==4) color = vec3(0.0, 1.0, 1.0);
            else color = vec3(1.0, 1.0, 1.0);
        #endif
            return overallCoverage;
        }

        lightDataIndex += 8;
        ++shadowMapIndex;
        --shadowMapCount;
    }

    return 0.0;
})";

    const std::string softShadowReplacement = R"(float calculateShadowCoverageForDirectionalLightSoft(int lightDataIndex, int shadowMapIndex, vec3 T, vec3 B, inout vec3 color)
{
    vec4 shadowMapSettings = lightData.values[lightDataIndex++];
    int shadowMapCount = int(shadowMapSettings.r);
    float penumbraRadius = shadowMapSettings.g;

    while (shadowMapCount > 0)
    {
        mat4 sm_matrix = mat4(lightData.values[lightDataIndex],
                              lightData.values[lightDataIndex+1],
                              lightData.values[lightDataIndex+2],
                              lightData.values[lightDataIndex+3]);

        // Single-transform cascade containment reject + orthographic linearized tangent basis:
        // skips 16x mat4*vec4 on outer cascades and cuts in-cascade matrix multiplies & PCF bandwidth 4x.
        vec4 sm_c = sm_matrix * vec4(eyePos, 1.0);
        float invW = 1.0 / sm_c.w;
        vec3 sm_p = sm_c.xyz * invW;
        if (sm_p.x >= -0.02 && sm_p.x <= 1.02 && sm_p.y >= -0.02 && sm_p.y <= 1.02 && sm_p.z >= 0.0 && sm_p.z <= 1.0)
        {
            vec3 dp_t = (sm_matrix * vec4(T * penumbraRadius, 0.0)).xyz * invW;
            vec3 dp_b = (sm_matrix * vec4(B * penumbraRadius, 0.0)).xyz * invW;
            float diskRotation = quick_hash(gl_FragCoord.xy) * 2.0 * PI;
            float cr = cos(diskRotation), sr = sin(diskRotation);
            mat2 diskRotationMatrix = mat2(cr, sr, -sr, cr);

            float coverage = 0.0;
            int viableSamples = 0;
            for (int i = 0; i < POISSON_DISK_SAMPLE_COUNT; i += 16)
            {
                vec2 r = diskRotationMatrix * POISSON_DISK[i];
                vec3 tc = sm_p + r.x * dp_t + r.y * dp_b;
                if (tc.x >= 0.0 && tc.x <= 1.0 && tc.y >= 0.0 && tc.y <= 1.0 && tc.z >= 0.0 && tc.z <= 1.0)
                {
                    coverage += texture(sampler2DArrayShadow(shadowMaps, shadowMapShadowSampler), vec4(tc.st, shadowMapIndex, tc.z)).r;
                    ++viableSamples;
                }
            }
            if (viableSamples > 0)
            {
                return coverage / float(viableSamples);
            }
        }

        lightDataIndex += 8;
        ++shadowMapIndex;
        --shadowMapCount;
    }

    return 0.0;
})";

    const auto pShadowDef = src.find(shadowDefineAnchor);
    const auto pSoftShadow = src.find(softShadowAnchor);
    const auto pFragIn = src.find(fragInAnchor);
    const auto pPow5 = src.find(pow5Anchor);
    const auto pNormal = src.find(normalAnchor);
    const auto pPostNormal = src.find(postNormalAnchor);
    const auto pAmbient = src.find(ambientAnchor);
    const auto pDirTbn = src.find(dirShadowTbnAnchor);
    const auto pDirShadowCall = src.find(dirShadowCallAnchor);
    const auto pDirBody = src.find(dirLoopBodyAnchor);

    if (pShadowDef == std::string::npos || pFragIn == std::string::npos || pPow5 == std::string::npos ||
        pNormal == std::string::npos || pPostNormal == std::string::npos || pAmbient == std::string::npos ||
        pDirTbn == std::string::npos || pDirShadowCall == std::string::npos || pDirBody == std::string::npos) {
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
    src.replace(pDirShadowCall, dirShadowCallAnchor.size(), dirShadowCallReplacement);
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
    if (pSoftShadow != std::string::npos) {
        if (const auto pSoftNow = src.find(softShadowAnchor); pSoftNow != std::string::npos) {
            src.replace(pSoftNow, softShadowAnchor.size(), softShadowReplacement);
        }
    }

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
        // Rich Saturated Electric Royal-Blue body (linear RGB) + crisp cyan Fresnel rim (pops off both dark sea & bright sky)
        outBaseColor = vsg::vec4(0.018f, 0.24f, 0.94f, 0.38f);
        outRimColor  = vsg::vec4(0.20f, 0.88f, 1.58f, 1.10f);
        break;
    case TacviewForce::Red:
        // Rich Vivid Scarlet-Crimson body (linear RGB) + luminous coral-red Fresnel rim
        outBaseColor = vsg::vec4(0.84f, 0.038f, 0.038f, 0.38f);
        outRimColor  = vsg::vec4(1.68f, 0.34f, 0.18f, 1.12f);
        break;
    case TacviewForce::Weapon:
        // Ultra-high-visibility Incandescent Solar-Gold body + blazing white-gold rim so missiles dominate immediately
        outBaseColor = vsg::vec4(1.00f, 0.72f, 0.08f, 0.34f);
        outRimColor  = vsg::vec4(2.25f, 1.85f, 0.65f, 1.35f);
        break;
    case TacviewForce::Neutral:
    default:
        // Crisp tactical steel-teal body + cool ice-silver rim
        outBaseColor = vsg::vec4(0.24f, 0.46f, 0.58f, 0.36f);
        outRimColor  = vsg::vec4(0.76f, 0.96f, 1.14f, 1.05f);
        break;
    }

    if (selected) {
        // Keep deep team body color recognizable while lighting silhouette edges in Imperial Gold
        outBaseColor.x = std::min(outBaseColor.x * 1.06f, 1.05f);
        outBaseColor.y = std::min(outBaseColor.y * 1.06f, 1.05f);
        outBaseColor.z = std::min(outBaseColor.z * 1.06f, 1.05f);
        outRimColor    = vsg::vec4(1.78f, 1.34f, 0.18f, 1.22f);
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
    const float clampedScale = std::clamp(scaleFactor, 1.0f, 600.0f);
    // Slightly crisper crease accent when magnified at BVR ranges so silhouettes pop unmistakably
    const float creaseW = std::clamp(0.18f + 0.14f * std::min((clampedScale - 1.0f) / 12.0f, 1.0f), 0.18f, 0.32f);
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
