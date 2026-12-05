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

    vsg::ref_ptr<vsg::ShaderStage>* fragment = nullptr;
    for (auto& stage : shaderSet.stages) {
        if (!stage || !stage->module) continue;
        if (stage->stage == VK_SHADER_STAGE_FRAGMENT_BIT) {
            fragment = &stage;
            break;
        }
    }
    if (!fragment) {
        LOG_WARN("world") << "PBR shader set has no fragment stage; keeping default PBR shading";
        return;
    }

    std::string src = (*fragment)->module->source;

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
        // ambient lights (energy-conserving split: metals get environment IBL below)
        for(int i = 0; i<numAmbientLights; ++i)
        {
            vec4 ambient_color = lightData.values[lightDataIndex++];
            fsimAmbientCol += ambient_color.rgb * ambient_color.a;
        }
        vec3 fsimAmbAlbedo = diffuseColor * 1.06 + baseColor.rgb * (0.14 * metallic);
        color += fsimAmbAlbedo * fsimAmbientCol * ambientOcclusion;
    })";

    const std::string dirLoopHeaderAnchor = R"(        // directional lights
        for(int i = 0; i<numDirectionalLights; ++i)
        {
            vec4 lightColor = lightData.values[lightDataIndex++];
            vec3 direction = -lightData.values[lightDataIndex++].xyz;)";

    const std::string dirLoopHeaderReplacement = R"(        vec3 fsimSunDir = vec3(0.0, 0.0, 1.0);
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

        // Analytical aviation sky/horizon/sun/ground IBL (zero extra uniforms or textures)
        if (fsimHasSky)
        {
            float fsimNdotV = clamp(abs(dot(n, v)), 0.001, 1.0);
            vec3 fsimRefl = reflect(-v, n);
            float fsimRUp = dot(fsimRefl, fsimUpDir);
            float fsimNUp = dot(n, fsimUpDir);

            vec3 fsimZenith = fsimSkyCol * vec3(0.92, 1.15, 1.62) * 2.35;
            vec3 fsimHorizon = mix(fsimSkyCol * 2.15, vec3(dot(fsimSkyCol, vec3(0.30, 0.59, 0.11)) * 2.95), 0.45);
            vec3 fsimGroundEnv = max(fsimGroundCol * 2.35, fsimAmbientCol * vec3(0.38, 0.41, 0.37));

            float fsimHWidth = mix(0.05, 0.55, perceptualRoughness);
            float fsimSkyMask = smoothstep(-fsimHWidth, fsimHWidth, fsimRUp);
            float fsimZenithBlend = pow(clamp(fsimRUp, 0.0, 1.0), mix(0.45, 0.85, perceptualRoughness));
            vec3 fsimUpperEnv = mix(fsimHorizon, fsimZenith, fsimZenithBlend);
            vec3 fsimLowerEnv = mix(fsimHorizon * 0.62, fsimGroundEnv, smoothstep(0.0, -0.55, fsimRUp));
            vec3 fsimEnvRad = mix(fsimLowerEnv, fsimUpperEnv, fsimSkyMask);

            // Soft solar aureole / glint reflected in smooth canopies and polished metal
            float fsimRdotS = max(dot(fsimRefl, fsimSunDir), 0.0);
            float fsimSunExp = mix(110.0, 6.0, perceptualRoughness * perceptualRoughness);
            float fsimSunGlint = pow(fsimRdotS, fsimSunExp) * mix(1.35, 0.18, perceptualRoughness);
            fsimEnvRad += fsimSunCol * (fsimSunGlint * (0.25 + 0.75 * fsimSunVis));

            vec3 fsimF90 = max(vec3(1.0 - perceptualRoughness), specularEnvironmentR0);
            vec3 fsimFresnel = specularEnvironmentR0 + (fsimF90 - specularEnvironmentR0) * pow5(1.0 - fsimNdotV);
            float fsimSpecWeight = mix(1.0, 0.36, perceptualRoughness * perceptualRoughness);
            float fsimSpecAO = clamp(pow(fsimNdotV + ambientOcclusion, exp2(-16.0 * perceptualRoughness - 1.0)) - 1.0 + ambientOcclusion, 0.0, 1.0);

            vec3 fsimHemiDiff = mix(fsimGroundCol * 0.55, fsimSkyCol * 0.48, 0.5 + 0.5 * fsimNUp);
            color.rgb += (diffuseColor * fsimHemiDiff * (0.28 * ambientOcclusion))
                       + (fsimFresnel * fsimEnvRad * (fsimSpecWeight * fsimSpecAO));
        }
    })";

    const auto pNormal = src.find(normalAnchor);
    const auto pAmbient = src.find(ambientAnchor);
    const auto pDirHead = src.find(dirLoopHeaderAnchor);
    const auto pDirBody = src.find(dirLoopBodyAnchor);
    if (pNormal == std::string::npos || pAmbient == std::string::npos ||
        pDirHead == std::string::npos || pDirBody == std::string::npos) {
        LOG_WARN("world") << "VSG PBR fragment shader anchors not found; keeping default PBR shading";
        return;
    }

    // Apply replacements from back to front so earlier offsets stay valid.
    src.replace(pDirBody, dirLoopBodyAnchor.size(), dirLoopBodyReplacement);
    src.replace(pDirHead, dirLoopHeaderAnchor.size(), dirLoopHeaderReplacement);
    src.replace(pAmbient, ambientAnchor.size(), ambientReplacement);
    src.replace(pNormal, normalAnchor.size(), normalReplacement);

    shaderSet.variants.clear();
    auto patched = vsg::ShaderStage::create((*fragment)->stage, (*fragment)->entryPointName, src, (*fragment)->module->hints);
    patched->specializationConstants = (*fragment)->specializationConstants;
    *fragment = patched;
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
