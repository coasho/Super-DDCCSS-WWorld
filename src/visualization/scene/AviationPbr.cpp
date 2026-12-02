#include "visualization/scene/AviationPbr.h"

#include "foundation/core/Log.h"

#include <string>

namespace fsim::world {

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

} // namespace fsim::world
