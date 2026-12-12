#version 450

// Real-time refined airport runway mesh vertex shader.
// Vertices are expressed in local metres relative to the active airport cluster anchor
// (carried by VSG's double-precision MatrixTransform) for sub-millimetre precision
// with zero ECEF float jitter right down to 5 cm tire contact.

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(std140, set = 0, binding = 0) uniform Frame {
    vec4 sunDirLight;   // xyz = sun dir ECEF, w = daylight (0..1)
    vec4 eyePosRel;     // xyz = camera eye minus anchor ECEF (m), w = simTime
    vec4 eyeUpFade;     // xyz = local up ECEF at anchor, w = global fade (0..1)
    vec4 sunColorVis;   // rgb = direct sun color, a = skyAmbScale
    vec4 weatherAtm;    // x = betaM (m^-1), y = precipitation (0..1), z = eyeAltM, w = groundAltM
    vec4 envScale;      // x = linear brightness scale (1.0 Realistic, dimmed Tacview)
} frame;

layout(location = 0) in vec3 inPos;     // local ECEF offset from anchor (m)
layout(location = 1) in vec3 inNormal;  // unit outward surface normal (ECEF)
layout(location = 2) in vec4 inGeom;    // x = alongM (0..L), y = acrossM (-W/2..+W/2), z = lengthM, w = halfWidthM
layout(location = 3) in vec4 inSpec;    // x = surfaceKind (0..4), y = leDispM, z = heDispM, w = shoulderW
layout(location = 4) in vec4 inMark;    // x = packedLeIdent, y = packedHeIdent, z = flags (lighted|paved|papi), w = vergeAlpha
layout(location = 5) in vec3 inFwd;     // unit runway forward vector LE -> HE (ECEF)

layout(location = 0) out vec3 v_posRelEye;
layout(location = 1) out vec3 v_normalEcef;
layout(location = 2) out vec4 v_geom;
layout(location = 3) out vec4 v_spec;
layout(location = 4) out vec4 v_mark;
layout(location = 5) out vec3 v_eyePos;
layout(location = 6) out vec3 v_rwyFwdEcef;

void main() {
    v_posRelEye = inPos - frame.eyePosRel.xyz;
    v_normalEcef = inNormal;
    v_geom = inGeom;
    v_spec = inSpec;
    v_mark = inMark;
    v_rwyFwdEcef = inFwd;
    vec4 eye = pc.modelView * vec4(inPos, 1.0);
    v_eyePos = eye.xyz;
    gl_Position = pc.projection * eye;
}
