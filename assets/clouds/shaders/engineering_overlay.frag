#version 450

// VIS-M15 3-D Engineering Showcase Overlay Fragment Shader:
//   Style 0: 3-D RCS Polar Lobe Shell with crisp dBsm azimuth/elevation contour lines
//   Style 1: Airframe Internal X-Ray Cutaway (penetrates own fuselage skin, soft-occluded by terrain)
//   Style 2: Screen-Space Analytic AA Ribbons (RCS Clean wireframe, CG/Fin vectors, FragmentFieldV1 rays)
//   Style 3: Kingery-Bulmash Blast Overpressure Shells & Project THOR Impact Markers

layout(std140, set = 0, binding = 1) uniform EngFrame {
    vec4 projDepth; // x = p22, y = p32, z = 1/width, w = 1/height
    vec4 timeMeta;  // x = simTime, y = wallTime, z = daylight, w = unused
    vec4 upDir;     // xyz = localUp(eyeEcef), w = camAltM
    vec4 keyLight;  // xyz = key light dir (ECEF), w = unused
} frame;

layout(set = 0, binding = 2) uniform sampler2D sceneDepthTex;

layout(location = 0) in vec4 v_posU;
layout(location = 1) in vec4 v_normV;
layout(location = 2) in vec4 v_color;
layout(location = 3) in vec4 v_params;
layout(location = 4) in float v_halfQuadPx;

layout(location = 0) out vec4 outColor;

float linearDepth(float z) {
    return frame.projDepth.y / max(z - frame.projDepth.x, 1e-7);
}

float aaGrid(float coord, float halfPx) {
    float fw = max(fwidth(coord), 1e-5);
    float dist = abs(fract(coord + 0.5) - 0.5);
    return 1.0 - smoothstep(0.0, fw * halfPx, dist);
}

void main() {
    float style = v_params.x;
    float screenH = max(1.0 / max(frame.projDepth.w, 1e-6), 720.0);
    float dpiScale = clamp(screenH / 1440.0, 0.90, 2.00);

    ivec2 sdSize = max(textureSize(sceneDepthTex, 0) - 1, ivec2(0));
    float sceneZ = texelFetch(sceneDepthTex, clamp(ivec2(gl_FragCoord.xy), ivec2(0), sdSize), 0).r;
    float fragDepth = linearDepth(gl_FragCoord.z);
    float sceneDepth = (sceneZ > 1e-7) ? linearDepth(sceneZ) : 1e9;
    float depthDelta = sceneDepth - fragDepth;

    // Style 0 (RCS polar shell) and Style 1 (X-Ray internal components) smoothly wrap around
    // the aircraft without aggressive back-face fuselage clipping, while still occluded by terrain.
    float depthOcc = 1.0;
    if (style < 0.5) {
        depthOcc = smoothstep(-32.0, 2.0, depthDelta);
    } else if (style < 1.5) {
        depthOcc = smoothstep(-55.0, -8.0, depthDelta);
    } else if (style < 2.5) {
        depthOcc = smoothstep(-18.0, 1.5, depthDelta);
    } else {
        depthOcc = smoothstep(-12.0, 2.0, depthDelta);
    }
    if (depthOcc <= 0.005) discard;

    vec3 viewDir = normalize(-v_posU.xyz);
    vec3 N = normalize(v_normV.xyz);
    if (!gl_FrontFacing) N = -N;
    float ndv = abs(dot(N, viewDir));
    float fresnel = pow(1.0 - clamp(ndv, 0.0, 1.0), 2.1);
    vec3 L = normalize(frame.keyLight.xyz);
    float diff = 0.52 + 0.48 * max(dot(N, L), 0.0);

    vec3 col = v_color.rgb;
    float alpha = v_color.a;

    if (style < 0.5) {
        // Style 0: 3-D RCS Polar Lobe Shell (vivid sculptural shading + dark-cased az/el contour grid)
        float azGrid = aaGrid(v_posU.w * 12.0, 1.15 * dpiScale);
        float elGrid = aaGrid(v_normV.w * 8.0, 1.15 * dpiScale);
        float grid = max(azGrid, elGrid);
        float gridHalo = max(aaGrid(v_posU.w * 12.0, 2.15 * dpiScale), aaGrid(v_normV.w * 8.0, 2.15 * dpiScale));
        vec3 baseCol = col * (0.62 + 0.42 * diff) + col * fresnel * 0.55;
        vec3 cased = mix(baseCol, vec3(0.03, 0.05, 0.09), gridHalo * 0.52);
        vec3 gridCol = mix(baseCol * 1.55 + vec3(0.22), vec3(0.98, 1.00, 1.00), 0.48);
        col = mix(cased, gridCol, grid * 0.85);
        alpha = clamp(alpha * (0.46 + 0.68 * fresnel) + gridHalo * 0.24 + grid * 0.40, 0.0, 0.94);
    } else if (style < 1.5) {
        // Style 1: Airframe Internal X-Ray Cutaway Solid (tanks, engines, crew, actuators, CG)
        float rim = pow(1.0 - clamp(ndv, 0.0, 1.0), 1.65);
        float pulse = (v_params.z > 0.5) ? (0.78 + 0.22 * sin(frame.timeMeta.y * 8.5)) : 1.0;
        // Crisp box-edge wireframe highlight from (u,v) in [0,1]
        float edgeU = 1.0 - smoothstep(0.0, 0.08, min(v_posU.w, 1.0 - v_posU.w));
        float edgeV = 1.0 - smoothstep(0.0, 0.08, min(v_normV.w, 1.0 - v_normV.w));
        float edge = max(edgeU, edgeV);
        col = col * (0.68 + 0.32 * diff) * pulse + mix(col, vec3(1.0), 0.55) * (rim * 0.50 + edge * 0.55);
        alpha = clamp(alpha * (0.62 + 0.45 * rim) + edge * 0.28, 0.0, 0.95);
    } else if (style < 2.5) {
        // Style 2: Screen-space analytic AA engineering ribbon
        float distPx = abs(v_normV.w) * max(v_halfQuadPx, 1.0);
        float coreHalf = max(v_params.y, 1.1) * dpiScale;
        float haloHalf = (max(v_params.y, 1.1) + 1.05) * dpiScale;
        float core = 1.0 - smoothstep(max(0.0, coreHalf - 0.7), coreHalf + 0.65, distPx);
        float halo = 1.0 - smoothstep(max(0.0, haloHalf - 0.7), haloHalf + 0.85, distPx);
        if (halo <= 0.005) discard;
        float dash = 1.0;
        if (v_params.z > 0.5) {
            float f = fract(v_posU.w * v_params.z);
            dash = smoothstep(0.0, 0.08, f) * (1.0 - smoothstep(0.55, 0.65, f));
            if (dash <= 0.01) discard;
        }
        vec3 darkRim = mix(vec3(0.015, 0.024, 0.042), col * 0.16, 0.35);
        col = mix(darkRim, col, core);
        alpha = clamp(max(halo * 0.62, core) * alpha * dash, 0.0, 0.98);
    } else {
        // Style 3: Kingery-Bulmash Blast Overpressure Shell & THOR Impact Marker
        float pulse = 0.82 + 0.18 * sin(frame.timeMeta.y * 5.0 - v_posU.w * 6.28318);
        float latGrid = aaGrid(v_normV.w * 6.0, 0.9 * dpiScale);
        float lonGrid = aaGrid(v_posU.w * 12.0, 0.9 * dpiScale);
        float cage = max(latGrid, lonGrid);
        col = col * (0.75 + 0.45 * fresnel) * pulse + vec3(1.0, 0.92, 0.72) * (cage * 0.28 + fresnel * 0.25);
        alpha = clamp((alpha * (0.28 + 0.85 * fresnel) + cage * 0.24) * pulse, 0.0, 0.88);
    }

    alpha *= depthOcc;
    if (alpha <= 0.004) discard;
    outColor = vec4(col, alpha);
}
