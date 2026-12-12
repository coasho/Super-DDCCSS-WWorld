#include "visualization/scene/Scattering.h"

#include "foundation/core/Log.h"

#include <string>

namespace fsim::world {

void addAerialPerspective(vsg::ShaderSet& shaderSet) {
    // The vertex stage hands on the ellipsoid's up alongside the normal it
    // bends with the relief: how much air a ray crosses depends on how steeply
    // it crosses the air, not on which way the slope it lands on faces.
    const std::string mainAnchor = "\nvoid main()";
    const std::string vertexDeclare = "\nlayout(location = 8) out vec3 fsimUp; // fsim: the ellipsoid's up, in view space\n";
    const std::string vertexAnchor = "normalDir = (mv * normal).xyz;";
    const std::string vertexUp = "normalDir = (mv * normal).xyz;\n    fsimUp = (mv * vec4(vsg_Normal, 0.0)).xyz; // before the relief bends it";
    const std::string fragmentDeclare = "\nlayout(location = 8) in vec3 fsimUp; // fsim: the ellipsoid's up, in view space\n";

    const std::string anchor = "outColor.rgb = (color * ambientOcclusion) + emissiveColor.rgb;";
    const std::string scattering = R"(// Aerial perspective (fsim); see addAerialPerspective().
    // Exact two-scale-height exponential atmosphere integral (Rayleigh H_R = 8000 m, Mie aerosol H_M = 1200 m)
    // along the slant path between eye and terrain surface, with Cornette-Shanks Mie phase function.
    const vec3 fsimBetaR = vec3(5.802e-6, 13.558e-6, 33.100e-6); // Bruneton (2017) Rayleigh sea-level scattering (m^-1)
    const float fsimBetaM = 4.0e-6;                              // Clear-air sea-level Mie aerosol extinction (m^-1)
    const float fsimScaleR = 8000.0;                             // Rayleigh molecular density scale height (m)
    const float fsimScaleM = 1200.0;                             // Tropospheric Mie aerosol scale height (m)
    const float fsimG = 0.76;                                    // Mie asymmetry factor
    const float fsimMulti = 0.85;

    // The sun + sky ambient straight out of the light data VSG binds for this view:
    // ambient lights come first, followed by the first directional sun light.
    vec3 fsimAmb = vec3(0.0);
    if (int(lightData.values[0][0]) > 0)
    {
        vec4 fsimAmbLight = lightData.values[1];
        fsimAmb = fsimAmbLight.rgb * fsimAmbLight.a;
    }
    vec3 fsimSun = vec3(0.0);
    vec3 fsimEsun = vec3(0.0);
    if (int(lightData.values[0][1]) > 0)
    {
        int fsimAt = 1 + int(lightData.values[0][0]);
        vec4 fsimLightColor = lightData.values[fsimAt];
        fsimEsun = fsimLightColor.rgb * fsimLightColor.a;
        fsimSun = -lightData.values[fsimAt + 1].xyz;
    }

    // How steeply the ray crosses the air: measured against the ellipsoid's up (fsimUp), never relief slope.
    float fsimDist = length(eyePos);
    vec3 fsimView = eyePos / max(fsimDist, 1e-4);                         // eye -> ground
    vec3 fsimUpN = normalize(fsimUp);
    float fsimCosZenith = max(abs(dot(fsimView, normalize(fsimUp))), 0.02);
    // Signed eye altitude above surface point along local vertical: integral_0^d exp(-h(s)/H) ds
    // eliminates the 10x high-altitude aerosol over-haze of a flat constant-density slab!
    float fsimDh = max(-dot(eyePos, fsimUpN), 0.0);
    float fsimDeltaR = fsimDh / fsimScaleR;
    float fsimPathR = (fsimDeltaR > 1e-3)
        ? (fsimDist * (1.0 - exp(-fsimDeltaR)) / fsimDeltaR)
        : (fsimDist * (1.0 - 0.5 * fsimDeltaR));
    float fsimDeltaM = fsimDh / fsimScaleM;
    float fsimPathM = (fsimDeltaM > 1e-3)
        ? (fsimDist * (1.0 - exp(-fsimDeltaM)) / fsimDeltaM)
        : (fsimDist * (1.0 - 0.5 * fsimDeltaM));
    fsimPathR = min(fsimPathR, fsimScaleR / fsimCosZenith);
    fsimPathM = min(fsimPathM, fsimScaleM / fsimCosZenith);

    vec3 fsimTauR = fsimBetaR * fsimPathR;
    vec3 fsimTauM = vec3(fsimBetaM * fsimPathM);
    vec3 fsimTauT = max(fsimTauR + fsimTauM, vec3(1e-7));
    vec3 fsimFex = exp(-fsimTauT);

    float fsimCosTheta = dot(fsimView, fsimSun);
    float fsimPhaseR = 0.0596831 * (1.0 + fsimCosTheta * fsimCosTheta);
    float fsimGG = fsimG * fsimG;
    float fsimDenom = max(1.0 + fsimGG - 2.0 * fsimG * fsimCosTheta, 1e-4);
    float fsimPhaseM = 0.1193662 * (1.0 - fsimGG) * (1.0 + fsimCosTheta * fsimCosTheta) / ((2.0 + fsimGG) * fsimDenom * sqrt(fsimDenom));

    float fsimMultiHere = fsimMulti * (1.0 - fsimCosZenith);
    // Combine directional solar in-scatter + diffuse sky ambient fill so ridges fade seamlessly into SkyDome
    // across clear noon, golden hour, and rainy overcast skies without dark horizon bands!
    vec3 fsimSkyFill = fsimAmb * vec3(0.84, 1.06, 1.42) * 1.08;
    vec3 fsimIn = ((fsimTauR * (fsimPhaseR + fsimMultiHere) + fsimTauM * fsimPhaseM) / fsimTauT * (fsimEsun * 1.16) + fsimSkyFill) * (vec3(1.0) - fsimFex);
    outColor.rgb = (color * ambientOcclusion) * fsimFex + fsimIn;)";

    // Both stages or neither: a fragment input no vertex output feeds is
    // undefined, so if either anchor has moved the shaders stay VSG's own.
    vsg::ref_ptr<vsg::ShaderStage>* vertex = nullptr;
    vsg::ref_ptr<vsg::ShaderStage>* fragment = nullptr;
    for (auto& stage : shaderSet.stages) {
        if (!stage || !stage->module) continue;
        if (stage->stage == VK_SHADER_STAGE_VERTEX_BIT) vertex = &stage;
        if (stage->stage == VK_SHADER_STAGE_FRAGMENT_BIT) fragment = &stage;
    }
    std::string vertexSource = vertex ? (*vertex)->module->source : std::string();
    std::string fragmentSource = fragment ? (*fragment)->module->source : std::string();
    const auto vMain = vertexSource.find(mainAnchor), vAt = vertexSource.find(vertexAnchor);
    const auto fMain = fragmentSource.find(mainAnchor), fAt = fragmentSource.find(anchor);
    if (vMain == std::string::npos || vAt == std::string::npos || fMain == std::string::npos || fAt == std::string::npos) {
        LOG_WARN("world") << "tile shader has moved on; drawing without aerial perspective";
        return;
    }
    vertexSource.replace(vAt, vertexAnchor.size(), vertexUp);
    vertexSource.insert(vMain, vertexDeclare);
    fragmentSource.replace(fAt, anchor.size(), scattering);
    fragmentSource.insert(fMain, fragmentDeclare);

    // Anything already compiled was compiled from the shaders we are about to
    // replace, and getShaderStages() would hand those back instead of ours.
    shaderSet.variants.clear();
    // Fresh stages carrying only source: VSG then compiles them for whatever
    // defines a tile needs. Editing the existing modules in place instead
    // leaves their prebuilt SPIR-V in the way, and VSG quietly falls back to
    // it - the shader runs unchanged and without the imagery sampler.
    auto fresh = [](const vsg::ShaderStage& stage, const std::string& source) {
        auto s = vsg::ShaderStage::create(stage.stage, stage.entryPointName, source, stage.module->hints);
        s->specializationConstants = stage.specializationConstants;
        return s;
    };
    *vertex = fresh(**vertex, vertexSource);
    *fragment = fresh(**fragment, fragmentSource);
}

} // namespace fsim::world
