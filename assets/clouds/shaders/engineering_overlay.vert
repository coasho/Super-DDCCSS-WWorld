#version 450

// VIS-M15 3-D Engineering Showcase Overlay Vertex Shader:
//   Style 0: 3-D RCS Polar Lobe Shell (Clean vs. Loaded Stores B-37)
//   Style 1: Airframe Internal X-Ray Cutaway (tanks, engines, crew, actuators, CG B-33)
//   Style 2: Screen-Space Plucker AA Engineering Ribbons (RCS wireframe, fin vectors, FragmentFieldV1 rays)
//   Style 3: Terminal Kill-Cam Blast Shells (Kingery-Bulmash 50/20 kPa) & THOR Hit Markers

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

struct EngVertex {
    vec4 posU;   // xyz = eye-relative ECEF (m), w = uCoord (azimuth / longitudinal)
    vec4 normV;  // xyz = surface normal OR FP64 Plucker moment (Style 2), w = vCoord (elevation / edge side -1..+1)
    vec4 color;  // rgb = linear color, a = base opacity
    vec4 params; // x = style (0..3), y = aux1 (pixel half-width / dBsm norm), z = aux2 (dash / pulse), w = scaleM
};

layout(std430, set = 0, binding = 0) readonly buffer Vertices {
    EngVertex verts[];
};

layout(std140, set = 0, binding = 1) uniform EngFrame {
    vec4 projDepth; // x = p22, y = p32, z = 1/width, w = 1/height
    vec4 timeMeta;  // x = simTime, y = wallTime, z = daylight, w = unused
    vec4 upDir;     // xyz = localUp(eyeEcef), w = camAltM
    vec4 keyLight;  // xyz = key light dir (ECEF), w = unused
} frame;

layout(location = 0) out vec4 v_posU;
layout(location = 1) out vec4 v_normV;
layout(location = 2) out vec4 v_color;
layout(location = 3) out vec4 v_params;
layout(location = 4) out float v_halfQuadPx;

void main() {
    EngVertex v = verts[gl_VertexIndex];
    v_posU = v.posU;
    v_normV = v.normV;
    v_color = v.color;
    v_params = v.params;
    v_halfQuadPx = 0.0;

    float style = v.params.x;
    if (style > 1.5 && style < 2.5) {
        // Style 2: Screen-space analytic AA engineering ribbon using FP64 Plucker moment
        float screenH = max(1.0 / max(frame.projDepth.w, 1e-6), 720.0);
        float dpiScale = clamp(screenH / 1440.0, 0.90, 2.00);
        float corePx = max(v.params.y, 1.1);
        float halfQuadPx = (corePx + 2.4) * dpiScale;
        v_halfQuadPx = halfQuadPx;

        vec4 clip = pc.projection * pc.modelView * vec4(v.posU.xyz, 1.0);
        vec3 cView = mat3(pc.modelView) * v.normV.xyz;
        float s0 = (pc.projection[0][0] >= 0.0) ? 1.0 : -1.0;
        float s1 = (pc.projection[1][1] >= 0.0) ? 1.0 : -1.0;
        vec2 nPx = vec2(s1 * cView.x, s0 * cView.y);
        float nLen = length(nPx);
        nPx = (nLen > 1e-4) ? (nPx / nLen) : vec2(1.0, 0.0);
        clip.xy += nPx * (v.normV.w * halfQuadPx * 2.0 * frame.projDepth.zw) * max(abs(clip.w), 0.5);
        gl_Position = clip;
    } else {
        gl_Position = pc.projection * pc.modelView * vec4(v.posU.xyz, 1.0);
    }
}
