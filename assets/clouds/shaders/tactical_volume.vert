#version 450

// VIS-M14 3-D Depth-Tested Volumetric Tactical & EMSO Overlay Vertex Shader (v4).
// - Pulls packed eye-relative ECEF vertices from a dynamic SSBO for jitter-free WGS-84 precision.
// - Expands 3-D lines, corridor rails, rings, beams, and datalink arcs (Style 4 & Style 6)
//   analytically in view space to exact DPI-scaled screen-pixel width, eliminating sub-pixel
//   dropout ("dashed-line breaking"), midpoint perspective twist, and near-field bloat.

layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

struct TacticalVertex {
    vec4 posR;   // xyz = eye-relative ECEF (m), w = radial / longitudinal coord rNorm in [0, 1]
    vec4 normU;  // xyz = surface normal (shells) OR unit Plucker moment (Style 4/6 lines), w = uCoord in [-1, 1]
    vec4 color;  // rgb = linear tactical color, a = base opacity / intensity
    vec4 params; // x = style (0..8), y = aux1, z = aux2 (line role for Style 6), w = scaleM / segLenM
};

layout(std430, set = 0, binding = 0) readonly buffer Vertices {
    TacticalVertex verts[];
};

layout(std140, set = 0, binding = 1) uniform TacticalFrame {
    vec4 projDepth; // x = p22, y = p32, z = 1/width, w = 1/height
    vec4 timeMeta;  // x = simTime, y = wallTime, z = daylight, w = cloudBaseM
    vec4 upDir;     // xyz = localUp(eyeEcef), w = camAltM
    vec4 keyLight;  // xyz = sculptural 3/4 directional key light (ECEF), w = unused
} frame;

layout(location = 0) out vec4 v_posR;
layout(location = 1) out vec4 v_normU;
layout(location = 2) out vec4 v_color;
layout(location = 3) out vec4 v_params;
layout(location = 4) out float v_halfQuadPx;

// Shared line-role geometry widths (in 1440p reference pixels; scaled by screen DPI).
// Returns vec2(coreHalfPx, haloExtraPx). Kept sleek so core dominates over its subtle dark micro-rim.
vec2 lineProfilePx(float style, float role) {
    if (style > 3.5 && style < 4.5) {
        // Style 4: Link 16 / C2 / Mode 5 arc (sleek Tier 2 primary link)
        return vec2(1.40, 0.90);
    }
    if (role >= 3.5) return vec2(2.10, 1.15); // Tier 4: Critical active beam / STT lock / Seeker lock (flowing)
    if (role >= 2.5) return vec2(1.85, 1.05); // Tier 3: Critical boundary (Burn-Through Gold Gate / NEZ Arch)
    if (role >= 1.5) return vec2(1.30, 0.85); // Tier 2: Primary envelope boundary / Active top rails / Inner IFOV
    if (role >= 0.5) return vec2(0.95, 0.70); // Tier 1: Secondary structural cage / Lower rails / Outer gimbal / ESM
    return vec2(0.72, 0.55);                  // Tier 0: Fine internal scale grid / Blind-zone outer cage
}

void main() {
    TacticalVertex v = verts[gl_VertexIndex];
    v_posR = v.posR;
    v_normU = v.normU;
    v_color = v.color;
    v_params = v.params;
    v_halfQuadPx = 0.0;

    float style = v.params.x;
    bool isScreenLine = (style > 3.5 && style < 4.5) || (style > 5.5 && style < 6.5);

    if (isScreenLine) {
        float screenH = max(1.0 / max(frame.projDepth.w, 1e-6), 720.0);
        float dpiScale = clamp(screenH / 1440.0, 0.90, 2.00);
        vec2 prof = lineProfilePx(style, v.params.z);
        // Reserve generous padding (+1.6 px) beyond the outer casing so AA falloff is never clipped by the quad edge.
        float halfQuadPx = (prof.x + prof.y + 1.6) * dpiScale;
        v_halfQuadPx = halfQuadPx;

        vec4 clip = pc.projection * pc.modelView * vec4(v.posR.xyz, 1.0);
        // v.normU.xyz carries the FP64-precomputed unit Plucker moment normalize(cross(pA - eye, dir)),
        // identical at both segment endpoints (zero FP32 cancellation, zero twist, zero Z-skew!).
        // Rotating into view space gives cView = normalize(cross(pView, tView)), whose xy components
        // are algebraically perpendicular to the projected 2-D screen line tangent.
        vec3 cView = mat3(pc.modelView) * v.normU.xyz;
        float s0 = (pc.projection[0][0] >= 0.0) ? 1.0 : -1.0;
        float s1 = (pc.projection[1][1] >= 0.0) ? 1.0 : -1.0;
        vec2 nPx = vec2(s1 * cView.x, s0 * cView.y);
        float nLen = length(nPx);
        nPx = (nLen > 1e-4) ? (nPx / nLen) : vec2(1.0, 0.0);

        // Exact constant screen-pixel offset in clip space: w cancels algebraically across the entire segment!
        clip.xy += nPx * (v.normU.w * halfQuadPx * 2.0 * frame.projDepth.zw) * max(abs(clip.w), 0.5);
        gl_Position = clip;
    } else {
        gl_Position = pc.projection * pc.modelView * vec4(v.posR.xyz, 1.0);
    }
}
