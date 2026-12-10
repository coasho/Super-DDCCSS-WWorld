#include "visualization/vfx/effects/EngineeringOverlay.h"

#include "foundation/core/Log.h"
#include "visualization/scene/Clouds.h"
#include "visualization/scene/Frames.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace fsim::world {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

vsg::dvec3 bodyToEcefVec(const sim::VehicleState& s, const vsg::dvec3& b) noexcept {
    const double* R = s.rotationBodyToEcef;
    return vsg::dvec3(
        R[0] * b.x + R[1] * b.y + R[2] * b.z,
        R[3] * b.x + R[4] * b.y + R[5] * b.z,
        R[6] * b.x + R[7] * b.y + R[8] * b.z);
}

vsg::dvec3 bodyPointEcef(const sim::VehicleState& s, const vsg::dvec3& b) noexcept {
    const vsg::dvec3 off = bodyToEcefVec(s, b);
    return vsg::dvec3(s.positionEcef[0] + off.x, s.positionEcef[1] + off.y, s.positionEcef[2] + off.z);
}

void orthoBasis(const vsg::dvec3& dir, vsg::dvec3& u, vsg::dvec3& v) noexcept {
    const vsg::dvec3 ref = std::abs(dir.z) < 0.9 ? vsg::dvec3(0.0, 0.0, 1.0) : vsg::dvec3(1.0, 0.0, 0.0);
    u = vsg::normalize(vsg::cross(ref, dir));
    v = vsg::normalize(vsg::cross(dir, u));
}

vsg::dvec3 pluckerNormal(const vsg::dvec3& a, const vsg::dvec3& eye, const vsg::dvec3& dir) noexcept {
    const vsg::dvec3 m = vsg::cross(a - eye, dir);
    const double len = vsg::length(m);
    if (len > 1e-6) return m / len;
    vsg::dvec3 u, v;
    orthoBasis(dir, u, v);
    return u;
}

/// High-contrast engineering spectral colormap for RCS dBsm in [-32, +18]:
///   -32 dBsm deep cobalt-indigo -> -16 cyan -> -2 emerald -> +8 gold -> +18 crimson
vsg::vec4 rcsSpectralColor(float dbsm, float alpha) noexcept {
    const float t = std::clamp((dbsm + 32.0f) / 50.0f, 0.0f, 1.0f);
    vsg::vec3 c;
    if (t < 0.25f) {
        const float u = t / 0.25f;
        c = vsg::mix(vsg::vec3(0.10f, 0.18f, 0.72f), vsg::vec3(0.08f, 0.72f, 0.94f), u);
    } else if (t < 0.55f) {
        const float u = (t - 0.25f) / 0.30f;
        c = vsg::mix(vsg::vec3(0.08f, 0.72f, 0.94f), vsg::vec3(0.20f, 0.92f, 0.44f), u);
    } else if (t < 0.80f) {
        const float u = (t - 0.55f) / 0.25f;
        c = vsg::mix(vsg::vec3(0.20f, 0.92f, 0.44f), vsg::vec3(1.00f, 0.78f, 0.16f), u);
    } else {
        const float u = (t - 0.80f) / 0.20f;
        c = vsg::mix(vsg::vec3(1.00f, 0.78f, 0.16f), vsg::vec3(1.00f, 0.20f, 0.18f), u);
    }
    return vsg::vec4(c.x, c.y, c.z, alpha);
}

vsg::vec4 thermalCoreColor(float tempK, float health01) noexcept {
    if (health01 <= 0.1f) return vsg::vec4(0.88f, 0.14f, 0.12f, 0.85f);
    const float t = std::clamp((tempK - 400.0f) / 1300.0f, 0.0f, 1.0f);
    const vsg::vec3 c = t < 0.5f
        ? vsg::mix(vsg::vec3(0.24f, 0.76f, 0.88f), vsg::vec3(1.00f, 0.62f, 0.14f), t * 2.0f)
        : vsg::mix(vsg::vec3(1.00f, 0.62f, 0.14f), vsg::vec3(1.00f, 0.94f, 0.78f), (t - 0.5f) * 2.0f);
    return vsg::vec4(c.x, c.y, c.z, 0.82f);
}

} // namespace

EngineeringOverlay::EngineeringOverlay(vsg::ref_ptr<const vsg::Options> options, const std::filesystem::path& shaders)
    : shaders_(shaders) {
    (void)options;
    root_ = vsg::Group::create();
    switch_ = vsg::Switch::create();
    root_->addChild(switch_);
    if (shaders_.empty()) {
        LOG_WARN("world") << "no engineering overlay renderer: shader directory missing";
        return;
    }
    valid_ = true;
}

bool EngineeringOverlay::build(vsg::ref_ptr<vsg::ImageInfo> sceneDepth) {
    if (!valid_ || built_ || !sceneDepth || shaders_.empty()) return built_;

    auto vert = loadCloudShader(shaders_, "engineering_overlay.vert", VK_SHADER_STAGE_VERTEX_BIT);
    auto frag = loadCloudShader(shaders_, "engineering_overlay.frag", VK_SHADER_STAGE_FRAGMENT_BIT);
    vsg::ShaderStages stages{vert, frag};
    auto compiler = vsg::ShaderCompiler::create();
    if (!vert || !frag || !compiler->supported() || !compiler->compile(stages)) {
        LOG_WARN("world") << "VIS-M15 engineering overlay shaders failed to compile; 3-D engineering overlays disabled";
        valid_ = false;
        return false;
    }

    vertexStaging_ = vsg::vec4Array::create(kMaxVertices * 4u, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    vertexStaging_->properties.dataVariance = vsg::DYNAMIC_DATA;
    frameUbo_ = vsg::vec4Array::create(4u, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    frameUbo_->properties.dataVariance = vsg::DYNAMIC_DATA;

    const VkShaderStageFlags vs = VK_SHADER_STAGE_VERTEX_BIT;
    const VkShaderStageFlags fs = VK_SHADER_STAGE_FRAGMENT_BIT;
    auto setLayout = vsg::DescriptorSetLayout::create(vsg::DescriptorSetLayoutBindings{
        {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, vs, nullptr},
        {1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, vs | fs, nullptr},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, fs, nullptr}});
    auto pipeLayout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{setLayout},
                                                  vsg::PushConstantRanges{{vs, 0, 128}});
    auto descSet = vsg::DescriptorSet::create(
        setLayout,
        vsg::Descriptors{
            vsg::DescriptorBuffer::create(vertexStaging_, 0, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER),
            vsg::DescriptorBuffer::create(frameUbo_, 1, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER),
            vsg::DescriptorImage::create(sceneDepth, 2, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER)});

    auto raster = vsg::RasterizationState::create();
    raster->cullMode = VK_CULL_MODE_NONE;
    auto depth = vsg::DepthStencilState::create();
    depth->depthTestEnable = VK_FALSE;
    depth->depthWriteEnable = VK_FALSE;

    VkPipelineColorBlendAttachmentState blendAtt{};
    blendAtt.blendEnable = VK_TRUE;
    blendAtt.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    blendAtt.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    blendAtt.colorBlendOp = VK_BLEND_OP_ADD;
    blendAtt.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    blendAtt.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    blendAtt.alphaBlendOp = VK_BLEND_OP_ADD;
    blendAtt.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                              VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    auto blend = vsg::ColorBlendState::create(vsg::ColorBlendState::ColorBlendAttachments{blendAtt});

    auto pipeline = vsg::GraphicsPipeline::create(
        pipeLayout, stages,
        vsg::GraphicsPipelineStates{
            vsg::VertexInputState::create(),
            vsg::InputAssemblyState::create(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST),
            raster,
            vsg::MultisampleState::create(),
            depth,
            blend,
            vsg::DynamicState::create(vsg::DynamicState::DynamicStates{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR})});

    auto stateGroup = vsg::StateGroup::create();
    stateGroup->add(vsg::BindGraphicsPipeline::create(pipeline));
    stateGroup->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, pipeLayout, 0, descSet));

    transform_ = vsg::MatrixTransform::create();
    draw_ = vsg::Draw::create(0u, 1u, 0u, 0u);
    transform_->addChild(draw_);
    stateGroup->addChild(transform_);
    switch_->addChild(true, stateGroup);

    built_ = true;
    return true;
}

void EngineeringOverlay::compiled() {
    if (switch_) switch_->setAllChildren(false);
}

void EngineeringOverlay::pushVert(const vsg::dvec3& worldEcef, float u,
                                  const vsg::dvec3& normalEcef, float v,
                                  const vsg::vec4& color, const vsg::vec4& params) noexcept {
    if (cursor_ >= kMaxVertices) return;
    const vsg::dvec3 rel = worldEcef - eyeEcef_;
    const std::size_t base = static_cast<std::size_t>(cursor_) * 4u;
    (*vertexStaging_)[base + 0u] = vsg::vec4(static_cast<float>(rel.x), static_cast<float>(rel.y), static_cast<float>(rel.z), u);
    (*vertexStaging_)[base + 1u] = vsg::vec4(static_cast<float>(normalEcef.x), static_cast<float>(normalEcef.y), static_cast<float>(normalEcef.z), v);
    (*vertexStaging_)[base + 2u] = color;
    (*vertexStaging_)[base + 3u] = params;
    ++cursor_;
}

void EngineeringOverlay::pushTri(const vsg::dvec3& p0, float u0, const vsg::dvec3& n0, float v0,
                                 const vsg::dvec3& p1, float u1, const vsg::dvec3& n1, float v1,
                                 const vsg::dvec3& p2, float u2, const vsg::dvec3& n2, float v2,
                                 const vsg::vec4& color, const vsg::vec4& params) noexcept {
    if (cursor_ + 3u > kMaxVertices) return;
    pushVert(p0, u0, n0, v0, color, params);
    pushVert(p1, u1, n1, v1, color, params);
    pushVert(p2, u2, n2, v2, color, params);
}

void EngineeringOverlay::pushTriColored(const vsg::dvec3& p0, float u0, const vsg::dvec3& n0, float v0, const vsg::vec4& c0,
                                        const vsg::dvec3& p1, float u1, const vsg::dvec3& n1, float v1, const vsg::vec4& c1,
                                        const vsg::dvec3& p2, float u2, const vsg::dvec3& n2, float v2, const vsg::vec4& c2,
                                        const vsg::vec4& params) noexcept {
    if (cursor_ + 3u > kMaxVertices) return;
    pushVert(p0, u0, n0, v0, c0, params);
    pushVert(p1, u1, n1, v1, c1, params);
    pushVert(p2, u2, n2, v2, c2, params);
}

void EngineeringOverlay::pushRibbon(const vsg::dvec3& a, const vsg::dvec3& b, float halfPx,
                                    const vsg::vec4& color, float dashFreq) noexcept {
    if (cursor_ + 6u > kMaxVertices) return;
    const vsg::dvec3 d = b - a;
    const double len = vsg::length(d);
    if (len < 1e-4) return;
    const vsg::dvec3 dir = d / len;
    const vsg::dvec3 pn = pluckerNormal(a, eyeEcef_, dir);
    const vsg::vec4 params(2.0f, halfPx, dashFreq, static_cast<float>(len));
    pushVert(a, 0.0f, pn, -1.0f, color, params);
    pushVert(a, 0.0f, pn, +1.0f, color, params);
    pushVert(b, 1.0f, pn, +1.0f, color, params);
    pushVert(a, 0.0f, pn, -1.0f, color, params);
    pushVert(b, 1.0f, pn, +1.0f, color, params);
    pushVert(b, 1.0f, pn, -1.0f, color, params);
}

void EngineeringOverlay::pushRing(const vsg::dvec3& center, const vsg::dvec3& axisU, const vsg::dvec3& axisV,
                                  double radius, int segments, float halfPx, const vsg::vec4& color, float dashFreq) noexcept {
    if (radius < 0.05 || segments < 6) return;
    vsg::dvec3 prev = center + axisU * radius;
    for (int i = 1; i <= segments; ++i) {
        const double ang = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(segments);
        const vsg::dvec3 cur = center + (axisU * std::cos(ang) + axisV * std::sin(ang)) * radius;
        pushRibbon(prev, cur, halfPx, color, dashFreq);
        prev = cur;
    }
}

void EngineeringOverlay::pushBox(const vsg::dvec3& c, const vsg::dvec3& ax, const vsg::dvec3& ay, const vsg::dvec3& az,
                                 const vsg::dvec3& h, const vsg::vec4& color, float pulseFlag) noexcept {
    if (cursor_ + 36u > kMaxVertices) return;
    const vsg::dvec3 dx = ax * h.x;
    const vsg::dvec3 dy = ay * h.y;
    const vsg::dvec3 dz = az * h.z;
    const vsg::vec4 params(1.0f, 0.0f, pulseFlag, static_cast<float>(vsg::length(h)));

    auto face = [&](const vsg::dvec3& p0, const vsg::dvec3& p1, const vsg::dvec3& p2, const vsg::dvec3& p3, const vsg::dvec3& n) {
        pushTri(p0, 0.0f, n, 0.0f, p1, 1.0f, n, 0.0f, p2, 1.0f, n, 1.0f, color, params);
        pushTri(p0, 0.0f, n, 0.0f, p2, 1.0f, n, 1.0f, p3, 0.0f, n, 1.0f, color, params);
    };
    const vsg::dvec3 v000 = c - dx - dy - dz;
    const vsg::dvec3 v100 = c + dx - dy - dz;
    const vsg::dvec3 v110 = c + dx + dy - dz;
    const vsg::dvec3 v010 = c - dx + dy - dz;
    const vsg::dvec3 v001 = c - dx - dy + dz;
    const vsg::dvec3 v101 = c + dx - dy + dz;
    const vsg::dvec3 v111 = c + dx + dy + dz;
    const vsg::dvec3 v011 = c - dx + dy + dz;

    face(v100, v110, v111, v101, ax);
    face(v010, v000, v001, v011, -ax);
    face(v010, v110, v111, v011, ay);
    face(v000, v001, v101, v100, -ay);
    face(v001, v011, v111, v101, az);
    face(v000, v100, v110, v010, -az);
}

void EngineeringOverlay::pushSphere(const vsg::dvec3& center, double radius, int stacks, int slices,
                                    const vsg::vec4& color, float style) noexcept {
    if (radius < 0.05) return;
    vsg::dvec3 u, v;
    const vsg::dvec3 up = localUp(center);
    orthoBasis(up, u, v);
    const vsg::vec4 params(style, 0.0f, 0.0f, static_cast<float>(radius));

    for (int i = 0; i < stacks; ++i) {
        const double phi0 = -0.5 * kPi + kPi * static_cast<double>(i) / static_cast<double>(stacks);
        const double phi1 = -0.5 * kPi + kPi * static_cast<double>(i + 1) / static_cast<double>(stacks);
        const float vv0 = static_cast<float>(i) / static_cast<float>(stacks);
        const float vv1 = static_cast<float>(i + 1) / static_cast<float>(stacks);
        const double c0 = std::cos(phi0), s0 = std::sin(phi0);
        const double c1 = std::cos(phi1), s1 = std::sin(phi1);
        for (int j = 0; j < slices; ++j) {
            const double th0 = 2.0 * kPi * static_cast<double>(j) / static_cast<double>(slices);
            const double th1 = 2.0 * kPi * static_cast<double>(j + 1) / static_cast<double>(slices);
            const float uu0 = static_cast<float>(j) / static_cast<float>(slices);
            const float uu1 = static_cast<float>(j + 1) / static_cast<float>(slices);
            const vsg::dvec3 n00 = (u * std::cos(th0) + v * std::sin(th0)) * c0 + up * s0;
            const vsg::dvec3 n10 = (u * std::cos(th1) + v * std::sin(th1)) * c0 + up * s0;
            const vsg::dvec3 n11 = (u * std::cos(th1) + v * std::sin(th1)) * c1 + up * s1;
            const vsg::dvec3 n01 = (u * std::cos(th0) + v * std::sin(th0)) * c1 + up * s1;
            const vsg::dvec3 p00 = center + n00 * radius;
            const vsg::dvec3 p10 = center + n10 * radius;
            const vsg::dvec3 p11 = center + n11 * radius;
            const vsg::dvec3 p01 = center + n01 * radius;
            pushTri(p00, uu0, n00, vv0, p10, uu1, n10, vv0, p11, uu1, n11, vv1, color, params);
            pushTri(p00, uu0, n00, vv0, p11, uu1, n11, vv1, p01, uu0, n01, vv1, color, params);
        }
    }
}

void EngineeringOverlay::emitRcsPolar(const ipc::AvionicsRcsPolarWireV1& rcs,
                                      const sim::VehicleState& st,
                                      double baseReachM,
                                      bool showLoaded,
                                      bool showClean) {
    const int nAz = static_cast<int>(ipc::kAvionicsRcsAzBinsV1);
    const int nEl = static_cast<int>(ipc::kAvionicsRcsElBinsV1);
    const double scaleR = std::clamp(baseReachM * 1.45, 9.0, 28.0);
    const vsg::dvec3 origin(st.positionEcef[0], st.positionEcef[1], st.positionEcef[2]);
    const float dbLo = std::min(-15.0f, rcs.minDbsm);
    const float dbSpan = std::max(18.0f, rcs.maxDbsm - dbLo);

    auto samplePoint = [&](const std::int16_t* grid, int elIdx, int azIdx, float& outDbsm, vsg::dvec3& outDir) -> vsg::dvec3 {
        const int wrappedAz = ((azIdx % nAz) + nAz) % nAz;
        const int clampedEl = std::clamp(elIdx, 0, nEl - 1);
        outDbsm = static_cast<float>(grid[static_cast<std::size_t>(clampedEl) * ipc::kAvionicsRcsAzBinsV1 + static_cast<std::size_t>(wrappedAz)]) * 0.01f;
        const double azRad = static_cast<double>(wrappedAz * 10) * kDeg;
        const double elRad = static_cast<double>(-80 + clampedEl * 20) * kDeg;
        const double ce = std::cos(elRad), se = std::sin(elRad);
        const vsg::dvec3 bodyDir(ce * std::cos(azRad), ce * std::sin(azRad), -se);
        outDir = bodyToEcefVec(st, bodyDir);
        const float norm = std::clamp((outDbsm - dbLo) / dbSpan, 0.12f, 1.0f);
        const double rM = scaleR * (0.48 + 1.08 * static_cast<double>(norm));
        return origin + outDir * rM;
    };

    const bool solidLoaded = showLoaded;
    const std::int16_t* solidGrid = solidLoaded ? rcs.loadedDbsmQ100 : rcs.cleanDbsmQ100;
    const vsg::vec4 shellParams(0.0f, 0.0f, 0.0f, static_cast<float>(scaleR));

    // 1. Primary spectral translucent 3-D RCS lobe shell
    for (int e = 0; e < nEl - 1; ++e) {
        const float v0 = static_cast<float>(e) / static_cast<float>(nEl - 1);
        const float v1 = static_cast<float>(e + 1) / static_cast<float>(nEl - 1);
        for (int a = 0; a < nAz; ++a) {
            const float u0 = static_cast<float>(a) / static_cast<float>(nAz);
            const float u1 = static_cast<float>(a + 1) / static_cast<float>(nAz);
            float d00 = 0.0f, d10 = 0.0f, d11 = 0.0f, d01 = 0.0f;
            vsg::dvec3 n00, n10, n11, n01;
            const vsg::dvec3 p00 = samplePoint(solidGrid, e, a, d00, n00);
            const vsg::dvec3 p10 = samplePoint(solidGrid, e, a + 1, d10, n10);
            const vsg::dvec3 p11 = samplePoint(solidGrid, e + 1, a + 1, d11, n11);
            const vsg::dvec3 p01 = samplePoint(solidGrid, e + 1, a, d01, n01);
            const vsg::vec4 c00 = rcsSpectralColor(d00, 0.62f);
            const vsg::vec4 c10 = rcsSpectralColor(d10, 0.62f);
            const vsg::vec4 c11 = rcsSpectralColor(d11, 0.62f);
            const vsg::vec4 c01 = rcsSpectralColor(d01, 0.62f);
            pushTriColored(p00, u0, n00, v0, c00, p10, u1, n10, v0, c10, p11, u1, n11, v1, c11, shellParams);
            pushTriColored(p00, u0, n00, v0, c00, p11, u1, n11, v1, c11, p01, u0, n01, v1, c01, shellParams);
        }
    }

    // 2. When comparing Loaded + Clean simultaneously (B-37 delta!), overlay Clean Airframe as cyan wireframe reference loops
    if (showLoaded && showClean) {
        const vsg::vec4 cleanWire(0.32f, 0.96f, 1.00f, 0.92f);
        // Horizontal waterline ring (el = 0 deg -> elIdx = 4) + +/-40 deg rings
        for (int e : {2, 4, 6}) {
            float dPrev = 0.0f;
            vsg::dvec3 nPrev;
            vsg::dvec3 prev = samplePoint(rcs.cleanDbsmQ100, e, 0, dPrev, nPrev);
            for (int a = 1; a <= nAz; ++a) {
                float dCur = 0.0f;
                vsg::dvec3 nCur;
                const vsg::dvec3 cur = samplePoint(rcs.cleanDbsmQ100, e, a, dCur, nCur);
                pushRibbon(prev, cur, (e == 4) ? 1.85f : 1.15f, cleanWire, (e == 4) ? 0.0f : 6.0f);
                prev = cur;
            }
        }
        // Nose/beam/tail vertical meridians
        for (int a : {0, 9, 18, 27}) {
            float dPrev = 0.0f;
            vsg::dvec3 nPrev;
            vsg::dvec3 prev = samplePoint(rcs.cleanDbsmQ100, 0, a, dPrev, nPrev);
            for (int e = 1; e < nEl; ++e) {
                float dCur = 0.0f;
                vsg::dvec3 nCur;
                const vsg::dvec3 cur = samplePoint(rcs.cleanDbsmQ100, e, a, dCur, nCur);
                pushRibbon(prev, cur, 1.35f, cleanWire, 5.0f);
                prev = cur;
            }
        }
    }

    // 3. Body-plane reference azimuth scale rings (0 dBsm / -20 dBsm reference circles)
    const vsg::dvec3 bFwd = bodyToEcefVec(st, vsg::dvec3(1.0, 0.0, 0.0));
    const vsg::dvec3 bRgt = bodyToEcefVec(st, vsg::dvec3(0.0, 1.0, 0.0));
    pushRing(origin, bFwd, bRgt, scaleR * 1.10, 48, 1.15f, vsg::vec4(0.85f, 0.92f, 1.00f, 0.50f), 16.0f);
    pushRibbon(origin - bFwd * (scaleR * 1.25), origin + bFwd * (scaleR * 1.45), 1.35f, vsg::vec4(0.95f, 0.98f, 1.0f, 0.72f));
    pushRibbon(origin - bRgt * (scaleR * 1.25), origin + bRgt * (scaleR * 1.25), 1.10f, vsg::vec4(0.75f, 0.88f, 0.96f, 0.55f));
}

void EngineeringOverlay::emitXRayCutaway(const ipc::AvionicsShowcaseFrameV1& avionics,
                                         const sim::VehicleState& st,
                                         const VehicleVisuals* visuals,
                                         int slot) {
    const vsg::dvec3 ax = bodyToEcefVec(st, vsg::dvec3(1.0, 0.0, 0.0));
    const vsg::dvec3 ay = bodyToEcefVec(st, vsg::dvec3(0.0, 1.0, 0.0));
    const vsg::dvec3 az = bodyToEcefVec(st, vsg::dvec3(0.0, 0.0, 1.0));

    // Match native AvionicsComponentStateWireV1 health/fuel/temp records for this slot
    std::vector<const ipc::AvionicsComponentStateWireV1*> statesByIdx;
    for (const auto& c : avionics.components) {
        if (static_cast<int>(c.slot) == slot) statesByIdx.push_back(&c);
    }

    auto findCompState = [&](const std::string& name, std::size_t idx) -> const ipc::AvionicsComponentStateWireV1* {
        for (const auto* s : statesByIdx) {
            if (name == s->name) return s;
        }
        for (const auto* s : statesByIdx) {
            if (s->componentIndex == static_cast<std::uint32_t>(idx)) return s;
        }
        return nullptr;
    };

    // 1. Manifest vulnerable internal components (fuel tanks, engines, crew, control actuators)
    if (visuals && slot >= 0) {
        const auto& shape = visuals->shape(static_cast<std::size_t>(slot));
        for (std::size_t i = 0; i < shape.components.size(); ++i) {
            const auto& comp = shape.components[i];
            const auto* cs = findCompState(comp.name, i);
            const float health = cs ? cs->health01 : 1.0f;
            const bool burning = cs && (cs->flags & ipc::kAvCompBurning) != 0u;
            const bool leaking = cs && (cs->flags & ipc::kAvCompLeaking) != 0u;
            const bool dead = cs && ((cs->flags & ipc::kAvCompDestroyed) != 0u || health <= 0.05f);

            vsg::dvec3 half(std::max(0.18, comp.half.x), std::max(0.18, comp.half.y), std::max(0.18, comp.half.z));
            vsg::dvec3 centerBody = comp.at;
            vsg::vec4 col(0.24f, 0.84f, 0.96f, 0.72f);
            float pulse = (burning || leaking) ? 1.0f : 0.0f;

            if (comp.kind == "tank") {
                const float fill = cs ? std::clamp(cs->fuelFraction01, 0.08f, 1.0f) : 0.85f;
                // Draw outer tank ghost frame + scaled inner liquid fill!
                pushBox(bodyPointEcef(st, comp.at), ax, ay, az, half, vsg::vec4(0.22f, 0.68f, 0.92f, 0.24f), 0.0f);
                const double fullH = half.z * 2.0;
                const double liqH = fullH * static_cast<double>(fill);
                centerBody.z = comp.at.z + (half.z - liqH * 0.5);
                half.z = std::max(0.08, liqH * 0.5);
                half.x *= 0.92;
                half.y *= 0.92;
                col = burning ? vsg::vec4(1.00f, 0.34f, 0.10f, 0.90f)
                    : leaking ? vsg::vec4(1.00f, 0.74f, 0.14f, 0.85f)
                    : dead    ? vsg::vec4(0.82f, 0.14f, 0.14f, 0.78f)
                              : vsg::vec4(0.14f, 0.76f, 1.00f, 0.82f);
            } else if (comp.kind == "engine") {
                col = burning ? vsg::vec4(1.00f, 0.28f, 0.08f, 0.92f)
                              : thermalCoreColor(cs ? cs->tempK : 750.0f, health);
            } else if (comp.kind == "crew") {
                col = dead ? vsg::vec4(0.95f, 0.16f, 0.16f, 0.92f)
                           : (health < 0.7f ? vsg::vec4(1.00f, 0.76f, 0.18f, 0.86f)
                                            : vsg::vec4(0.22f, 0.96f, 0.48f, 0.86f));
            } else {
                // Control actuators / avionics
                col = dead ? vsg::vec4(0.95f, 0.18f, 0.18f, 0.88f)
                           : (health < 0.75f ? vsg::vec4(1.00f, 0.72f, 0.16f, 0.84f)
                                             : vsg::vec4(0.32f, 0.88f, 0.98f, 0.78f));
            }
            pushBox(bodyPointEcef(st, centerBody), ax, ay, az, half, col, pulse);
        }

        // 2. Control-surface deflection vectors directly from native VehicleState surface angles (rad)
        const double reach = std::max(3.0, shape.reach());
        const double aileron = std::clamp(st.aileronRad / 0.35, -1.0, 1.0);
        const double elevator = std::clamp(st.elevatorRad / 0.35, -1.0, 1.0);
        const double rudder = std::clamp(st.rudderRad / 0.35, -1.0, 1.0);
        // Right/left wingtip aileron deflection vectors
        if (std::abs(aileron) > 0.01) {
            const vsg::dvec3 rTip = bodyPointEcef(st, vsg::dvec3(-reach * 0.12, +reach * 0.48, 0.0));
            const vsg::dvec3 lTip = bodyPointEcef(st, vsg::dvec3(-reach * 0.12, -reach * 0.48, 0.0));
            const double len = std::max(0.65, std::abs(aileron) * reach * 0.35);
            const vsg::vec4 vc(0.28f, 0.95f, 0.62f, 0.94f);
            pushRibbon(rTip, rTip + az * (aileron > 0.0 ? +len : -len), 2.1f, vc);
            pushRibbon(lTip, lTip + az * (aileron > 0.0 ? -len : +len), 2.1f, vc);
        }
        // Tail elevator deflection vector
        if (std::abs(elevator) > 0.01) {
            const vsg::dvec3 tail = bodyPointEcef(st, vsg::dvec3(-reach * 0.52, 0.0, 0.0));
            const double len = std::max(0.65, std::abs(elevator) * reach * 0.38);
            pushRibbon(tail, tail + az * (elevator > 0.0 ? +len : -len), 2.2f, vsg::vec4(1.00f, 0.80f, 0.22f, 0.95f));
        }
        // Vertical fin rudder deflection vector
        if (std::abs(rudder) > 0.01) {
            const vsg::dvec3 fin = bodyPointEcef(st, vsg::dvec3(-reach * 0.52, 0.0, -reach * 0.18));
            const double len = std::max(0.65, std::abs(rudder) * reach * 0.38);
            pushRibbon(fin, fin + ay * (rudder > 0.0 ? +len : -len), 2.2f, vsg::vec4(0.38f, 0.82f, 1.00f, 0.95f));
        }
    }

    // 3. Live 3-D Center-of-Gravity Marker (B-33) vs. Empty/Dry CG reference
    for (const auto& s : avionics.smsCg) {
        if (static_cast<int>(s.slot) != slot || (s.flags & ipc::kAvSmsHasCg) == 0u) continue;
        const vsg::dvec3 cgNow = bodyPointEcef(st, vsg::dvec3(s.cgBodyM[0], s.cgBodyM[1], s.cgBodyM[2]));
        const vsg::dvec3 cgDry = bodyPointEcef(st, vsg::dvec3(s.emptyCgBodyM[0], s.emptyCgBodyM[1], s.emptyCgBodyM[2]));
        pushSphere(cgNow, 0.42, 8, 12, vsg::vec4(1.00f, 0.92f, 0.28f, 0.96f), 1.0f);
        pushRibbon(cgNow - ax * 1.4, cgNow + ax * 1.4, 2.0f, vsg::vec4(1.00f, 0.92f, 0.28f, 0.96f));
        pushRibbon(cgNow - ay * 1.4, cgNow + ay * 1.4, 2.0f, vsg::vec4(1.00f, 0.92f, 0.28f, 0.96f));
        pushRibbon(cgNow - az * 1.4, cgNow + az * 1.4, 2.0f, vsg::vec4(1.00f, 0.92f, 0.28f, 0.96f));
        if (vsg::length(cgNow - cgDry) > 0.03) {
            pushSphere(cgDry, 0.24, 6, 10, vsg::vec4(0.45f, 0.90f, 1.00f, 0.65f), 1.0f);
            pushRibbon(cgDry, cgNow, 2.2f, vsg::vec4(0.45f, 0.96f, 1.00f, 0.95f));
        }
        break;
    }
}

void EngineeringOverlay::emitTerminalKillCam(const ipc::AvionicsShowcaseFrameV1& avionics,
                                             Span<const sim::VehicleState> states,
                                             const std::vector<unsigned char>& alive) {
    for (const auto& k : avionics.terminalKills) {
        const vsg::dvec3 burst(k.burstEcef[0], k.burstEcef[1], k.burstEcef[2]);
        if (vsg::length2(burst) < 1e10) continue;

        // 1. Proximity-fuze initiation ring & glowing burst origin sphere
        const vsg::dvec3 up = localUp(burst);
        vsg::dvec3 u, v;
        orthoBasis(up, u, v);
        pushSphere(burst, 0.85, 8, 12, vsg::vec4(1.00f, 0.95f, 0.72f, 0.96f), 3.0f);
        if (k.fuzeRadiusM > 0.5f) {
            pushRing(burst, u, v, static_cast<double>(k.fuzeRadiusM), 40, 2.0f, vsg::vec4(1.00f, 0.90f, 0.34f, 0.95f), 12.0f);
            pushRing(burst, u, up, static_cast<double>(k.fuzeRadiusM), 32, 1.4f, vsg::vec4(1.00f, 0.90f, 0.34f, 0.68f), 12.0f);
        }

        // 2. Kingery-Bulmash concentric blast overpressure spheres (50 kPa inner structural + 20 kPa outer)
        if (k.blastR50kPaM > 0.5f) {
            pushSphere(burst, static_cast<double>(k.blastR50kPaM), 14, 24, vsg::vec4(1.00f, 0.30f, 0.10f, 0.42f), 3.0f);
        }
        if (k.blastR20kPaM > k.blastR50kPaM + 0.5f) {
            pushSphere(burst, static_cast<double>(k.blastR20kPaM), 14, 24, vsg::vec4(1.00f, 0.72f, 0.16f, 0.26f), 3.0f);
        }

        // 3. Genuine FragmentFieldV1 fragment trajectory rays
        const std::uint32_t nRays = std::min(k.rayCount, ipc::kAvionicsMaxFragRaysV1);
        for (std::uint32_t i = 0; i < nRays; ++i) {
            const auto& r = k.rays[i];
            const vsg::dvec3 dir(r.dirEcef[0], r.dirEcef[1], r.dirEcef[2]);
            const double dLen = vsg::length(dir);
            if (dLen < 1e-6 || r.lengthM <= 0.1f) continue;
            const vsg::dvec3 end = burst + (dir / dLen) * static_cast<double>(r.lengthM);
            const bool hitComp = (r.hitFlag & ipc::kAvFragHitComponent) != 0u;
            const bool hitSkin = (r.hitFlag & ipc::kAvFragHitSkin) != 0u;
            if (hitComp) {
                pushRibbon(burst, end, 2.35f, vsg::vec4(1.00f, 0.24f, 0.18f, 0.98f), 0.0f);
            } else if (hitSkin) {
                pushRibbon(burst, end, 1.85f, vsg::vec4(1.00f, 0.74f, 0.20f, 0.92f), 0.0f);
            } else {
                pushRibbon(burst, end, 1.05f, vsg::vec4(0.92f, 0.94f, 1.00f, 0.52f), 8.0f);
            }
        }

        // 4. Project THOR skin entry & struck component markers on victim airframe
        const bool victimLive = k.victimSlot < states.size() && k.victimSlot < alive.size() && alive[k.victimSlot];
        const vsg::dvec3 victimOrigin(k.victimOriginEcef[0], k.victimOriginEcef[1], k.victimOriginEcef[2]);
        const std::uint32_t nHits = std::min(k.hitCount, ipc::kAvionicsMaxThorHitsV1);
        for (std::uint32_t i = 0; i < nHits; ++i) {
            const auto& h = k.hits[i];
            const vsg::dvec3 pt = victimLive
                ? bodyPointEcef(states[k.victimSlot], vsg::dvec3(h.pointBodyM[0], h.pointBodyM[1], h.pointBodyM[2]))
                : (victimOrigin + vsg::dvec3(h.pointBodyM[0], h.pointBodyM[1], h.pointBodyM[2]));
            const vsg::vec4 hitCol = (h.healthAfter <= 0.05f)
                ? vsg::vec4(1.00f, 0.16f, 0.16f, 0.96f)
                : vsg::vec4(1.00f, 0.72f, 0.18f, 0.94f);
            pushSphere(pt, 0.55, 8, 12, hitCol, 1.0f);
            pushRibbon(burst, pt, 1.65f, hitCol, 4.0f);
        }
    }
}

void EngineeringOverlay::update(std::uint32_t overlayMask,
                                const ipc::AvionicsShowcaseFrameV1* avionics,
                                Span<const sim::VehicleState> states,
                                const std::vector<unsigned char>& alive,
                                const VehicleVisuals* visuals,
                                int selectedSlot,
                                const vsg::dmat4& projection,
                                const vsg::dvec3& eyeEcef,
                                std::uint32_t screenWidth,
                                std::uint32_t screenHeight,
                                float daylight,
                                double simTime,
                                double wallTime,
                                const vsg::dvec3& sunDirEcef) {
    lastVertexCount_ = 0u;
    if (!built_ || !switch_ || !draw_) return;
    if (overlayMask == 0u || !avionics || screenWidth == 0u || screenHeight == 0u) {
        switch_->setAllChildren(false);
        return;
    }

    eyeEcef_ = eyeEcef;
    cursor_ = 0u;

    const bool selValid = selectedSlot >= 0 &&
                          static_cast<std::size_t>(selectedSlot) < states.size() &&
                          static_cast<std::size_t>(selectedSlot) < alive.size() &&
                          alive[static_cast<std::size_t>(selectedSlot)];

    // 1. 3-D RCS Polar Lobe Shell (Clean vs. Loaded Stores B-37)
    const bool showLoaded = (overlayMask & kMaskRcsLoaded) != 0u;
    const bool showClean = (overlayMask & kMaskRcsClean) != 0u;
    if ((showLoaded || showClean) && selValid) {
        for (const auto& rcs : avionics->rcsPolars) {
            if (static_cast<int>(rcs.slot) == selectedSlot) {
                const double reach = visuals ? visuals->shape(static_cast<std::size_t>(selectedSlot)).reach() : 10.0;
                emitRcsPolar(rcs, states[static_cast<std::size_t>(selectedSlot)], reach, showLoaded, showClean);
                break;
            }
        }
    }

    // 2. Airframe Internal X-Ray Cutaway + Live CG (B-33) + Deflection Vectors
    if ((overlayMask & kMaskXRay) != 0u && selValid) {
        emitXRayCutaway(*avionics, states[static_cast<std::size_t>(selectedSlot)], visuals, selectedSlot);
    }

    // 3. Terminal Kill-Cam 3-D Forensic Layer (FragmentFieldV1 + Kingery-Bulmash + THOR)
    if ((overlayMask & kMaskKillCam) != 0u && !avionics->terminalKills.empty()) {
        emitTerminalKillCam(*avionics, states, alive);
    }

    lastVertexCount_ = cursor_;
    if (cursor_ == 0u) {
        switch_->setAllChildren(false);
        return;
    }

    const vsg::dvec3 up = localUp(eyeEcef);
    vsg::dvec3 keyL = vsg::length2(sunDirEcef) > 0.25 ? vsg::normalize(sunDirEcef) : vsg::normalize(up + vsg::dvec3(0.4, 0.3, 0.5));
    (*frameUbo_)[0] = vsg::vec4(static_cast<float>(projection[2][2]),
                                static_cast<float>(projection[3][2]),
                                1.0f / static_cast<float>(screenWidth),
                                1.0f / static_cast<float>(screenHeight));
    (*frameUbo_)[1] = vsg::vec4(static_cast<float>(simTime),
                                static_cast<float>(std::fmod(wallTime, 86400.0)),
                                daylight,
                                0.0f);
    (*frameUbo_)[2] = vsg::vec4(static_cast<float>(up.x), static_cast<float>(up.y), static_cast<float>(up.z), 0.0f);
    (*frameUbo_)[3] = vsg::vec4(static_cast<float>(keyL.x), static_cast<float>(keyL.y), static_cast<float>(keyL.z), 0.0f);

    transform_->matrix = vsg::translate(eyeEcef);
    draw_->vertexCount = cursor_;
    std::uint64_t vHash = 14695981039346656037ull;
    const auto* raw = reinterpret_cast<const std::uint64_t*>(vertexStaging_->data());
    const std::size_t qwords = static_cast<std::size_t>(cursor_) * 4u;
    for (std::size_t q = 0; q < qwords; ++q) {
        vHash ^= raw[q];
        vHash *= 1099511628211ull;
    }
    if (cursor_ != lastUploadedVertexCount_ || vHash != lastUploadedVertexHash_) {
        vertexStaging_->dirty();
        lastUploadedVertexCount_ = cursor_;
        lastUploadedVertexHash_ = vHash;
    }
    frameUbo_->dirty();
    switch_->setAllChildren(true);
}

} // namespace fsim::world
