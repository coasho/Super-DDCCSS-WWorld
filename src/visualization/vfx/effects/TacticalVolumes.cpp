#include "visualization/vfx/effects/TacticalVolumes.h"

#include "foundation/core/Log.h"
#include "visualization/scene/Clouds.h"
#include "visualization/scene/Frames.h"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace fsim::world {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Semantic 5-tier line visual hierarchy (matched with tactical_volume.vert/frag::lineProfilePx)
constexpr float kRoleGrid         = 0.0f; ///< Fine internal scale arcs / blind-zone outer cage
constexpr float kRoleStruct       = 1.0f; ///< Secondary structural cage / lower rails / outer gimbal / ESM / midcourse
constexpr float kRoleBoundary     = 2.0f; ///< Primary envelope contour / active top rails & portal / inner IFOV rim
constexpr float kRoleCritical     = 3.0f; ///< Critical boundary: Gold Burn-Through Gate / Emerald NEZ Arch / Reticles
constexpr float kRoleCriticalFlow = 4.0f; ///< Critical active beam: Live Radar Scan Ray / STT Lock / Seeker Lock Ray

vsg::dvec3 bodyToEcef(const sim::VehicleState& s, const vsg::dvec3& b) noexcept {
    const double* R = s.rotationBodyToEcef;
    return vsg::dvec3(
        R[0] * b.x + R[1] * b.y + R[2] * b.z,
        R[3] * b.x + R[4] * b.y + R[5] * b.z,
        R[6] * b.x + R[7] * b.y + R[8] * b.z);
}

void localEnu(const vsg::dvec3& pos, vsg::dvec3& east, vsg::dvec3& north, vsg::dvec3& up) noexcept {
    up = localUp(pos);
    east = vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up);
    if (vsg::length(east) < 1e-6) east = vsg::dvec3(1.0, 0.0, 0.0);
    east = vsg::normalize(east);
    north = vsg::cross(up, east);
}

void orthoBasis(const vsg::dvec3& dir, vsg::dvec3& u, vsg::dvec3& v) noexcept {
    const vsg::dvec3 ref = std::abs(dir.z) < 0.9 ? vsg::dvec3(0.0, 0.0, 1.0) : vsg::dvec3(1.0, 0.0, 0.0);
    u = vsg::normalize(vsg::cross(ref, dir));
    v = vsg::normalize(vsg::cross(dir, u));
}

// Exact FP64 unit Plucker moment normalize(cross(a - eye, dir)) for twist-free,
// cancellation-free clip-space pixel-width ribbon expansion in tactical_volume.vert.
vsg::dvec3 linePluckerNormal(const vsg::dvec3& a, const vsg::dvec3& eye, const vsg::dvec3& dir) noexcept {
    const vsg::dvec3 m = vsg::cross(a - eye, dir);
    const double len = vsg::length(m);
    if (len > 1e-6) return m / len;
    vsg::dvec3 u, v;
    orthoBasis(dir, u, v);
    return u;
}

// Exact .glb-verified Probe-and-Drogue extended probe tip coordinates (body axes: +x fwd, +y stbd, +z down),
// matching AerialRefuel.cpp kFleetHardware so the 3-D extended nose probe seats flush into the drogue coupler.
bool lookupProbeTipBodyM(const std::string& rawType, vsg::dvec3& tipOut) noexcept {
    if (rawType.empty()) return false;
    std::size_t start = rawType.rfind(':');
    start = (start == std::string::npos) ? 0u : (start + 1u);
    std::string key;
    key.reserve(rawType.size() - start);
    for (std::size_t i = start; i < rawType.size(); ++i) {
        const unsigned char ch = static_cast<unsigned char>(rawType[i]);
        if (std::isalnum(ch)) key.push_back(static_cast<char>(std::tolower(ch)));
    }
    struct ProbeSpec { const char* id; double x, y, z; };
    static constexpr ProbeSpec kProbes[] = {
        {"ea18g",      7.60,  0.95, -0.70},
        {"fa18c",      6.90,  1.13, -0.68},
        {"gripen",     4.85, -1.15, -0.72},
        {"j10a",       6.80,  1.13, -0.82},
        {"j20a",       8.20,  1.17, -0.92},
        {"mirage2000", 6.10,  1.09, -0.66},
        {"rafale",     6.00,  1.09, -0.72},
        {"su57",       8.00, -1.31, -0.88},
        {"typhoon",    6.50,  1.11, -0.78},
    };
    for (const auto& s : kProbes) {
        if (key == s.id) {
            tipOut = vsg::dvec3(s.x, s.y, s.z);
            return true;
        }
    }
    return false;
}

std::string normalizeRefuelTypeKey(const std::string& rawType) {
    if (rawType.empty()) return {};
    std::size_t start = rawType.rfind(':');
    start = (start == std::string::npos) ? 0u : (start + 1u);
    std::string key;
    key.reserve(rawType.size() - start);
    for (std::size_t i = start; i < rawType.size(); ++i) {
        const unsigned char ch = static_cast<unsigned char>(rawType[i]);
        if (std::isalnum(ch)) key.push_back(static_cast<char>(std::tolower(ch)));
    }
    return key;
}

// Exact .glb-raycasted Flying-Boom dorsal/wing-root UARRSI receptacle coordinates AND outward
// body-frame surface normals (model-origin body frame: +x fwd, +y right, +z down).
bool lookupBoomReceptacleBodyM(const std::string& rawType, vsg::dvec3& portOut, vsg::dvec3& normalOut) noexcept {
    const std::string key = normalizeRefuelTypeKey(rawType);
    struct BoomPortSpec { const char* id; double x, y, z, nx, ny, nz; };
    static constexpr BoomPortSpec kPorts[] = {
        {"a10c",   6.35,  0.00, -0.843,  0.659, -0.064, -0.750},
        {"b52h",  11.50,  0.00, -1.634,  0.004,  0.018, -1.000},
        {"c17a",  13.50,  0.00, -2.599,  0.028,  0.008, -1.000},
        {"e3g",   13.50,  0.00, -1.703,  0.018, -0.069, -0.997},
        {"e7a",    9.00,  0.00, -1.761,  0.052, -0.003, -0.999},
        {"ec130h", 7.00,  0.00, -1.220,  0.000,  0.001, -1.000},
        {"f15c",   1.85, -1.12, -0.601,  0.035, -0.245, -0.969},
        {"f16c",  -0.85,  0.00, -0.658,  0.038, -0.040, -0.998},
        {"f22a",  -1.10,  0.00, -0.982, -0.008, -0.025, -1.000},
        {"f35a",  -0.95,  0.00, -1.093, -0.029, -0.018, -0.999},
        {"kc46a", 16.50,  0.00, -3.208,  0.041,  0.036, -0.998},
        {"rc135w",12.50,  0.00, -2.427,  0.002,  0.046, -0.999},
    };
    for (const auto& s : kPorts) {
        if (key == s.id) {
            portOut = vsg::dvec3(s.x, s.y, s.z);
            normalOut = vsg::normalize(vsg::dvec3(s.nx, s.ny, s.nz));
            return true;
        }
    }
    return false;
}

bool lookupTankerPivotBodyM(const std::string& rawType, bool isDrogue, vsg::dvec3& pivOut) noexcept {
    const std::string key = normalizeRefuelTypeKey(rawType);
    if (key == "kc135r") {
        // Flush into kc135r.glb ventral tailcone (measured z_belly = -0.01 m at x = -15.0 m)
        pivOut = vsg::dvec3(-14.8, 0.0, -0.06);
        return true;
    }
    if (key == "kc46a") {
        // Real Boeing KC-46A: CDS HDU exits ventral belly (-16.8 m, z_belly = +0.85 m -> +0.78 m),
        // Flying Boom exits aft ventral tailcone (-19.5 m, z_belly = +0.24 m -> +0.18 m).
        pivOut = isDrogue ? vsg::dvec3(-16.8, 0.0, 0.78) : vsg::dvec3(-19.5, 0.0, 0.18);
        return true;
    }
    return false;
}

vsg::vec3 radarSideColor(TacticalVolumes::Side side, bool stt, bool illum) noexcept {
    if (side == TacticalVolumes::Side::Red) {
        if (illum) return vsg::vec3(1.00f, 0.22f, 0.16f);
        if (stt)   return vsg::vec3(0.98f, 0.30f, 0.20f);
        return vsg::vec3(0.94f, 0.22f, 0.26f); // Clean tactical crimson
    }
    if (side == TacticalVolumes::Side::Blue) {
        if (illum) return vsg::vec3(0.20f, 0.84f, 1.00f);
        if (stt)   return vsg::vec3(0.16f, 0.74f, 1.00f);
        return vsg::vec3(0.12f, 0.62f, 0.98f); // Clean tactical sapphire-blue
    }
    return stt ? vsg::vec3(0.56f, 0.84f, 0.96f) : vsg::vec3(0.32f, 0.68f, 0.86f);
}

vsg::vec3 weatherDbzLinear(float dbz) noexcept {
    if (dbz >= 52.0f) return vsg::vec3(0.85f, 0.14f, 0.85f);
    if (dbz >= 42.0f) return vsg::vec3(0.94f, 0.22f, 0.16f);
    if (dbz >= 32.0f) return vsg::vec3(0.95f, 0.74f, 0.16f);
    if (dbz >= 20.0f) return vsg::vec3(0.22f, 0.80f, 0.34f);
    return vsg::vec3(0.24f, 0.68f, 0.82f);
}

} // namespace

TacticalVolumes::TacticalVolumes(vsg::ref_ptr<const vsg::Options> options, const std::filesystem::path& shaders)
    : shaders_(shaders) {
    (void)options;
    root_ = vsg::Group::create();
    switch_ = vsg::Switch::create();
    root_->addChild(switch_);
    if (shaders_.empty()) {
        LOG_WARN("world") << "no tactical volume renderer: shader directory missing";
        return;
    }
    valid_ = true;
}

TacticalVolumes::Side TacticalVolumes::inferSide(const std::string& callsign) noexcept {
    if (callsign.empty()) return Side::Neutral;
    std::string lo;
    lo.reserve(callsign.size());
    for (char ch : callsign) lo.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    if (lo.find("red") != std::string::npos || lo.find("bandit") != std::string::npos ||
        lo.find("hostile") != std::string::npos || lo.find("opfor") != std::string::npos ||
        lo.find("enemy") != std::string::npos || lo.find("flanker") != std::string::npos ||
        lo.find("fulcrum") != std::string::npos || lo.find("aggressor") != std::string::npos ||
        lo.find("su27") != std::string::npos || lo.find("su30") != std::string::npos ||
        lo.find("su35") != std::string::npos || lo.find("su57") != std::string::npos ||
        lo.find("su25") != std::string::npos || lo.find("mig29") != std::string::npos ||
        lo.find("j10") != std::string::npos || lo.find("j11") != std::string::npos ||
        lo.find("j16") != std::string::npos || lo.find("j20") != std::string::npos ||
        lo.find("h6k") != std::string::npos) {
        return Side::Red;
    }
    if (lo.find("blue") != std::string::npos || lo.find("viper") != std::string::npos ||
        lo.find("eagle") != std::string::npos || lo.find("raptor") != std::string::npos ||
        lo.find("hornet") != std::string::npos || lo.find("lightning") != std::string::npos ||
        lo.find("friendly") != std::string::npos || lo.find("allied") != std::string::npos ||
        lo.find("awacs") != std::string::npos || lo.find("hawk") != std::string::npos ||
        lo.find("sentry") != std::string::npos || lo.find("wedgetail") != std::string::npos ||
        lo.find("f15") != std::string::npos || lo.find("f16") != std::string::npos ||
        lo.find("f18") != std::string::npos || lo.find("f22") != std::string::npos ||
        lo.find("f35") != std::string::npos || lo.find("a10") != std::string::npos ||
        lo.find("b52") != std::string::npos || lo.find("e3g") != std::string::npos ||
        lo.find("e7a") != std::string::npos) {
        return Side::Blue;
    }
    return Side::Neutral;
}

bool TacticalVolumes::build(vsg::ref_ptr<vsg::ImageInfo> sceneDepth,
                            vsg::ref_ptr<vsg::ImageInfo> sceneColour,
                            vsg::ref_ptr<vsg::ImageInfo> vehicleDepth) {
    if (!valid_ || built_ || !sceneDepth || shaders_.empty()) return built_;

    auto vert = loadCloudShader(shaders_, "tactical_volume.vert", VK_SHADER_STAGE_VERTEX_BIT);
    auto frag = loadCloudShader(shaders_, "tactical_volume.frag", VK_SHADER_STAGE_FRAGMENT_BIT);
    vsg::ShaderStages stages{vert, frag};
    auto compiler = vsg::ShaderCompiler::create();
    if (!vert || !frag || !compiler->supported() || !compiler->compile(stages)) {
        LOG_WARN("world") << "VIS-M14 tactical volume shaders failed to compile; 3-D volumes disabled";
        valid_ = false;
        return false;
    }

    if (!sceneColour) {
        auto black = vsg::ubvec4Array2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R8G8B8A8_UNORM});
        black->set(0, 0, vsg::ubvec4(0, 0, 0, 255));
        sceneColour = vsg::ImageInfo::create(vsg::Sampler::create(), black, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    }
    if (!vehicleDepth) {
        auto zero = vsg::floatArray2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R32_SFLOAT});
        zero->set(0, 0, 0.0f);
        vehicleDepth = vsg::ImageInfo::create(vsg::Sampler::create(), zero, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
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
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, fs, nullptr},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, fs, nullptr},
        {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, fs, nullptr}});
    auto pipeLayout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{setLayout},
                                                  vsg::PushConstantRanges{{vs, 0, 128}});
    auto descSet = vsg::DescriptorSet::create(
        setLayout,
        vsg::Descriptors{
            vsg::DescriptorBuffer::create(vertexStaging_, 0, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER),
            vsg::DescriptorBuffer::create(frameUbo_, 1, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER),
            vsg::DescriptorImage::create(sceneDepth, 2, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
            vsg::DescriptorImage::create(sceneColour, 3, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
            vsg::DescriptorImage::create(vehicleDepth, 4, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER)});

    auto assembly = vsg::InputAssemblyState::create();
    assembly->topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    auto raster = vsg::RasterizationState::create();
    raster->cullMode = VK_CULL_MODE_NONE;

    // 1. Opaque hardware reverse-Z pass strictly for solid 3-D refueling hardware (Style 9):
    //    real depth test & write (GREATER_OR_EQUAL) against live scene+aircraft depth buffer!
    //    Eliminates backwards painter's-order Z inversion between basket/probe & nozzle/UARRSI.
    auto refuelDepth = vsg::DepthStencilState::create();
    refuelDepth->depthTestEnable = VK_TRUE;
    refuelDepth->depthWriteEnable = VK_TRUE;
    refuelDepth->depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
    auto refuelBlend = vsg::ColorBlendState::create();
    refuelBlend->configureAttachments(false);
    vsg::GraphicsPipelineStates refuelStates{vsg::VertexInputState::create(), assembly, raster,
                                             vsg::MultisampleState::create(), refuelBlend, refuelDepth};
    auto refuelSg = vsg::StateGroup::create();
    refuelSg->add(vsg::BindGraphicsPipeline::create(vsg::GraphicsPipeline::create(pipeLayout, stages, refuelStates)));
    refuelSg->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, pipeLayout, 0, descSet));
    refuelDraw_ = vsg::Draw::create(0, 1, 0, 0);
    refuelSg->addChild(refuelDraw_);

    // 2. Translucent tactical overlay pass (Styles 0..8): soft fragment depth testing against sceneDepthTex.
    auto depth = vsg::DepthStencilState::create();
    depth->depthTestEnable = VK_FALSE; // Soft reverse-Z depth tested against sceneDepthTex in fragment shader
    depth->depthWriteEnable = VK_FALSE;
    auto blend = vsg::ColorBlendState::create();
    blend->attachments = {VkPipelineColorBlendAttachmentState{
        VK_TRUE, VK_BLEND_FACTOR_SRC_ALPHA, VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD,
        VK_BLEND_FACTOR_ONE, VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD,
        VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT}};
    vsg::GraphicsPipelineStates states{vsg::VertexInputState::create(), assembly, raster,
                                       vsg::MultisampleState::create(), blend, depth};

    auto sg = vsg::StateGroup::create();
    sg->add(vsg::BindGraphicsPipeline::create(vsg::GraphicsPipeline::create(pipeLayout, stages, states)));
    sg->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, pipeLayout, 0, descSet));
    draw_ = vsg::Draw::create(0, 1, 0, 0);
    sg->addChild(draw_);

    transform_ = vsg::MatrixTransform::create();
    transform_->addChild(refuelSg);
    transform_->addChild(sg);

    switch_->children.clear();
    switch_->addChild(true, transform_);
    built_ = true;
    return true;
}

void TacticalVolumes::compiled() {
    if (switch_) switch_->setAllChildren(false);
}

bool TacticalVolumes::initCpuOnlyForTest() {
    if (!vertexStaging_) {
        vertexStaging_ = vsg::vec4Array::create(kMaxVertices * 4u, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    }
    if (!frameUbo_) {
        frameUbo_ = vsg::vec4Array::create(4u, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    }
    built_ = true;
    return true;
}

void TacticalVolumes::pushVert(const vsg::dvec3& worldEcef, float rNorm,
                               const vsg::dvec3& normalEcef, float uCoord,
                               const vsg::vec4& color, const vsg::vec4& params) noexcept {
    if (cursor_ >= kMaxVertices) return;
    const vsg::dvec3 rel = worldEcef - eyeEcef_;
    const std::uint32_t base = cursor_ * 4u;
    vertexStaging_->set(base + 0u, vsg::vec4(static_cast<float>(rel.x), static_cast<float>(rel.y), static_cast<float>(rel.z), rNorm));
    vertexStaging_->set(base + 1u, vsg::vec4(static_cast<float>(normalEcef.x), static_cast<float>(normalEcef.y), static_cast<float>(normalEcef.z), uCoord));
    vertexStaging_->set(base + 2u, color);
    vertexStaging_->set(base + 3u, params);
    ++cursor_;
}

void TacticalVolumes::pushTri(const vsg::dvec3& p0, float r0, const vsg::dvec3& n0, float u0,
                              const vsg::dvec3& p1, float r1, const vsg::dvec3& n1, float u1,
                              const vsg::dvec3& p2, float r2, const vsg::dvec3& n2, float u2,
                              const vsg::vec4& color, const vsg::vec4& params) noexcept {
    if (cursor_ + 3u > kMaxVertices) return;
    pushVert(p0, r0, n0, u0, color, params);
    pushVert(p1, r1, n1, u1, color, params);
    pushVert(p2, r2, n2, u2, color, params);
}

void TacticalVolumes::pushQuad(const vsg::dvec3& p00, float r00, const vsg::dvec3& n00, float u00,
                               const vsg::dvec3& p10, float r10, const vsg::dvec3& n10, float u10,
                               const vsg::dvec3& p11, float r11, const vsg::dvec3& n11, float u11,
                               const vsg::dvec3& p01, float r01, const vsg::dvec3& n01, float u01,
                               const vsg::vec4& color, const vsg::vec4& params) noexcept {
    if (cursor_ + 6u > kMaxVertices) return;
    pushTri(p00, r00, n00, u00, p10, r10, n10, u10, p11, r11, n11, u11, color, params);
    pushTri(p00, r00, n00, u00, p11, r11, n11, u11, p01, r01, n01, u01, color, params);
}

bool TacticalVolumes::clipSegmentNearPlane(vsg::dvec3& a, vsg::dvec3& b, float& r0, float& r1) const noexcept {
    if (!hasCamFwd_) return true;
    constexpr double kNearM = 1.25;
    const double za = vsg::dot(a - eyeEcef_, camFwdEcef_);
    const double zb = vsg::dot(b - eyeEcef_, camFwdEcef_);
    if (za < kNearM && zb < kNearM) return false;
    if (za < kNearM) {
        const double t = (kNearM - za) / std::max(zb - za, 1e-6);
        a = a + (b - a) * t;
        r0 = static_cast<float>(static_cast<double>(r0) + static_cast<double>(r1 - r0) * t);
    } else if (zb < kNearM) {
        const double t = (kNearM - zb) / std::max(za - zb, 1e-6);
        b = b + (a - b) * t;
        r1 = static_cast<float>(static_cast<double>(r1) + static_cast<double>(r0 - r1) * t);
    }
    return true;
}

void TacticalVolumes::pushBeamRibbon(const vsg::dvec3& aIn, const vsg::dvec3& bIn, double halfWidthM,
                                     const vsg::vec4& color, float style, float aux1, float aux2) noexcept {
    (void)halfWidthM;
    vsg::dvec3 a = aIn;
    vsg::dvec3 b = bIn;
    const double origLen = vsg::length(b - a);
    if (origLen < 0.5) return;
    float r0 = 0.0f;
    float r1 = 1.0f;
    if (!clipSegmentNearPlane(a, b, r0, r1)) return;
    const vsg::dvec3 delta = b - a;
    const double len = vsg::length(delta);
    if (len < 1e-3) return;
    const vsg::dvec3 dir = delta / len;

    // For Style 4 & Style 6, pass centerline positions + FP64 unit Plucker moment in normU.xyz;
    // tactical_volume.vert expands analytically in clip space to exact constant screen-pixel width!
    const vsg::dvec3 plucker = linePluckerNormal(a, eyeEcef_, dir);
    const vsg::vec4 params(style, aux1, aux2, static_cast<float>(origLen));
    pushQuad(a, r0, plucker, -1.0f,
             a, r0, plucker,  1.0f,
             b, r1, plucker,  1.0f,
             b, r1, plucker, -1.0f,
             color, params);
}

void TacticalVolumes::pushRingRibbon(const vsg::dvec3& center, const vsg::dvec3& axisU, const vsg::dvec3& axisV,
                                     double radiusU, double radiusV, double halfWidthM, int segments,
                                     const vsg::vec4& color, float dashFreq, float lineRole) noexcept {
    (void)halfWidthM;
    const int n = std::clamp(segments, 12, 64);
    const vsg::vec4 params(6.0f, dashFreq, lineRole, static_cast<float>(radiusU));
    for (int i = 0; i < n; ++i) {
        float r0 = static_cast<float>(i) / static_cast<float>(n);
        float r1 = static_cast<float>(i + 1) / static_cast<float>(n);
        const double a0 = 2.0 * kPi * r0;
        const double a1 = 2.0 * kPi * r1;
        vsg::dvec3 p0 = center + axisU * (radiusU * std::cos(a0)) + axisV * (radiusV * std::sin(a0));
        vsg::dvec3 p1 = center + axisU * (radiusU * std::cos(a1)) + axisV * (radiusV * std::sin(a1));
        if (!clipSegmentNearPlane(p0, p1, r0, r1)) continue;
        const vsg::dvec3 seg = p1 - p0;
        const double segLen = vsg::length(seg);
        if (segLen < 1e-4) continue;
        const vsg::dvec3 plucker = linePluckerNormal(p0, eyeEcef_, seg / segLen);
        pushQuad(p0, r0, plucker, -1.0f,
                 p0, r0, plucker,  1.0f,
                 p1, r1, plucker,  1.0f,
                 p1, r1, plucker, -1.0f,
                 color, params);
    }
}

void TacticalVolumes::pushCylinder(const vsg::dvec3& p0, const vsg::dvec3& p1, double r0, double r1, int sides,
                                   const vsg::vec4& color, const vsg::vec4& params,
                                   float rNorm0, float rNorm1) noexcept {
    const vsg::dvec3 delta = p1 - p0;
    const double len = vsg::length(delta);
    if (len < 1e-4) return;
    const vsg::dvec3 axis = delta / len;
    vsg::dvec3 u, v;
    orthoBasis(axis, u, v);
    const int n = std::clamp(sides, 4, 16);
    const double slope = (r0 - r1) / len;
    for (int i = 0; i < n; ++i) {
        const double a0 = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        const double a1 = 2.0 * kPi * static_cast<double>(i + 1) / static_cast<double>(n);
        const vsg::dvec3 d0 = u * std::cos(a0) + v * std::sin(a0);
        const vsg::dvec3 d1 = u * std::cos(a1) + v * std::sin(a1);
        const vsg::dvec3 n0 = vsg::normalize(d0 + axis * slope);
        const vsg::dvec3 n1 = vsg::normalize(d1 + axis * slope);
        const float u0 = -1.0f + 2.0f * static_cast<float>(i) / static_cast<float>(n);
        const float u1 = -1.0f + 2.0f * static_cast<float>(i + 1) / static_cast<float>(n);
        pushQuad(p0 + d0 * r0, rNorm0, n0, u0,
                 p0 + d1 * r0, rNorm0, n1, u1,
                 p1 + d1 * r1, rNorm1, n1, u1,
                 p1 + d0 * r1, rNorm1, n0, u0,
                 color, params);
    }
}

void TacticalVolumes::pushAirfoilFin(const vsg::dvec3& rootLead, const vsg::dvec3& rootTrail,
                                     const vsg::dvec3& tipLead, const vsg::dvec3& tipTrail,
                                     const vsg::dvec3& normalDir, double halfThickM,
                                     const vsg::vec4& color, const vsg::vec4& params) noexcept {
    const double nLen = vsg::length(normalDir);
    if (nLen < 1e-6) return;
    const vsg::dvec3 n = normalDir / nLen;
    const vsg::dvec3 off = n * halfThickM;
    const vsg::dvec3 rlT = rootLead + off, rtT = rootTrail + off, tlT = tipLead + off, ttT = tipTrail + off;
    const vsg::dvec3 rlB = rootLead - off, rtB = rootTrail - off, tlB = tipLead - off, ttB = tipTrail - off;
    // Upper & lower airfoil skin surfaces
    pushQuad(rlT, 0.0f,  n, -1.0f, rtT, 1.0f,  n, -1.0f, ttT, 1.0f,  n, 1.0f, tlT, 0.0f,  n, 1.0f, color, params);
    pushQuad(rlB, 0.0f, -n, -1.0f, tlB, 0.0f, -n,  1.0f, ttB, 1.0f, -n, 1.0f, rtB, 1.0f, -n, -1.0f, color, params);
    // Leading edge, trailing edge, and wingtip closeout faces
    auto edgeFace = [&](const vsg::dvec3& aT, const vsg::dvec3& bT, const vsg::dvec3& bB, const vsg::dvec3& aB) {
        const vsg::dvec3 e1 = bT - aT;
        const vsg::dvec3 e2 = aB - aT;
        vsg::dvec3 fn = vsg::cross(e1, e2);
        const double fl = vsg::length(fn);
        fn = (fl > 1e-6) ? (fn / fl) : n;
        pushQuad(aT, 0.0f, fn, -1.0f, bT, 1.0f, fn, -1.0f, bB, 1.0f, fn, 1.0f, aB, 0.0f, fn, 1.0f, color, params);
    };
    edgeFace(rlT, tlT, tlB, rlB); // Leading edge
    edgeFace(ttT, rtT, rtB, ttB); // Trailing edge
    edgeFace(tlT, ttT, ttB, tlB); // Tip cap
}

void TacticalVolumes::pushGlowSphere(const vsg::dvec3& center, double radiusM,
                                     const vsg::vec4& color, float pulseHz) noexcept {
    if (!(radiusM > 1e-3)) return;
    vsg::dvec3 e, n, u;
    localEnu(center, e, n, u);
    const vsg::vec4 params(9.0f, 1.0f, pulseHz, static_cast<float>(radiusM));
    constexpr int kLat = 6;
    constexpr int kLon = 10;
    for (int li = 0; li < kLat; ++li) {
        const double p0 = -0.5 * kPi + kPi * static_cast<double>(li) / static_cast<double>(kLat);
        const double p1 = -0.5 * kPi + kPi * static_cast<double>(li + 1) / static_cast<double>(kLat);
        const float r0 = static_cast<float>(li) / static_cast<float>(kLat);
        const float r1 = static_cast<float>(li + 1) / static_cast<float>(kLat);
        for (int ci = 0; ci < kLon; ++ci) {
            const double t0 = 2.0 * kPi * static_cast<double>(ci) / static_cast<double>(kLon);
            const double t1 = 2.0 * kPi * static_cast<double>(ci + 1) / static_cast<double>(kLon);
            const float u0 = -1.0f + 2.0f * static_cast<float>(ci) / static_cast<float>(kLon);
            const float u1 = -1.0f + 2.0f * static_cast<float>(ci + 1) / static_cast<float>(kLon);
            auto sDir = [&](double p, double th) {
                return (e * std::cos(th) + n * std::sin(th)) * std::cos(p) + u * std::sin(p);
            };
            const vsg::dvec3 d00 = sDir(p0, t0), d10 = sDir(p0, t1), d11 = sDir(p1, t1), d01 = sDir(p1, t0);
            pushQuad(center + d00 * radiusM, r0, d00, u0,
                     center + d10 * radiusM, r0, d10, u1,
                     center + d11 * radiusM, r1, d11, u1,
                     center + d01 * radiusM, r1, d01, u0,
                     color, params);
        }
    }
}

void TacticalVolumes::emitRadars(const ipc::TacticalOverlayFrameV1& frame, Span<const sim::VehicleState> states,
                                 const std::vector<unsigned char>& alive, const std::vector<Side>& sides, int selectedSlot) {
    if (selectedSlot < 0) return;
    for (const auto& r : frame.radars) {
        // Strictly focused-vehicle only: zero god-view clutter from unrelated aircraft.
        if (static_cast<int>(r.slot) != selectedSlot) continue;
        if (r.slot >= states.size() || r.slot >= alive.size() || !alive[r.slot]) continue;

        const sim::VehicleState& st = states[r.slot];
        const vsg::dvec3 origin(st.positionEcef[0], st.positionEcef[1], st.positionEcef[2]);
        const vsg::dvec3 bFwd = bodyToEcef(st, vsg::dvec3(1.0, 0.0, 0.0));
        const vsg::dvec3 bRight = bodyToEcef(st, vsg::dvec3(0.0, 1.0, 0.0));
        const vsg::dvec3 bUp = bodyToEcef(st, vsg::dvec3(0.0, 0.0, -1.0));

        const Side side = (r.slot < sides.size()) ? sides[r.slot] : Side::Neutral;
        const bool isSeeker = (r.flags & ipc::kTactRadarSeeker) != 0u;
        const bool stt = (r.flags & ipc::kTactRadarSttLock) != 0u;
        const bool illum = (r.flags & ipc::kTactRadarIlluminating) != 0u;
        const bool roto = (r.flags & ipc::kTactRadarRotodome) != 0u;
        const bool jammed = (r.flags & ipc::kTactRadarJammed) != 0u;

        // Guided Missile Seeker 3-D Gimbal Envelope + Live Slewed IFOV Cone + Tracking / Midcourse Cue
        if (isSeeker) {
            const bool isIr = (r.mode == 3u || r.mode == 4u);
            const bool isSarh = (r.mode == 2u);
            const bool hasTarget = (r.flags & ipc::kTactRadarHasTarget) != 0u;
            const bool hasRange = hasTarget && (r.targetRangeM > 50.0f);
            const double rawRange = std::max(1000.0, static_cast<double>(r.detectionRangeM > 100.0f ? r.detectionRangeM : r.rangeScaleM));
            // 1:1 true-physics missile seeker gimbal envelope (cfg.acquireM, cfg.gimbalRad, cfg.ifovRad).
            const double coneRange = rawRange;
            const double gimbalAng = std::clamp(static_cast<double>(r.azimuthHalfWidthRad), 0.05, 1.54);
            const double ifovAng = std::clamp(static_cast<double>(r.elevationHalfWidthRad), 0.008, std::min(gimbalAng, 1.45));

            const vsg::vec3 outerRgb = isIr
                ? (stt ? vsg::vec3(1.00f, 0.56f, 0.08f) : vsg::vec3(0.98f, 0.44f, 0.08f))
                : isSarh
                    ? (side == Side::Red ? vsg::vec3(1.00f, 0.34f, 0.14f) : vsg::vec3(0.16f, 0.82f, 1.00f))
                    : radarSideColor(side, stt, illum);
            const vsg::vec3 innerRgb = isIr
                ? vsg::vec3(1.00f, 0.74f, 0.14f)
                : (side == Side::Red ? vsg::vec3(1.00f, 0.32f, 0.20f) : vsg::vec3(0.24f, 0.90f, 1.00f));

            auto emitConeShell = [&](const vsg::dvec3& axis, double halfAng, double lengthM, const vsg::vec4& shellCol,
                                     int slices, int rings, float coneRole) {
                vsg::dvec3 u, v;
                orthoBasis(axis, u, v);
                const double sinH = std::sin(halfAng);
                const double cosH = std::cos(halfAng);
                const double tanH = std::tan(halfAng);
                const vsg::vec4 coneParams(1.0f, coneRole, 0.0f, static_cast<float>(lengthM));
                // Non-degenerate inner radius (2 m ahead of nose) prevents collapsed-apex quad UV smearing!
                const float rStart = static_cast<float>(std::min(2.0 / std::max(lengthM, 10.0), 0.02));
                for (int ri = 0; ri < rings; ++ri) {
                    const float rf0 = rStart + (1.0f - rStart) * (static_cast<float>(ri) / static_cast<float>(rings));
                    const float rf1 = rStart + (1.0f - rStart) * (static_cast<float>(ri + 1) / static_cast<float>(rings));
                    const double d0 = lengthM * rf0;
                    const double d1 = lengthM * rf1;
                    const double rad0 = d0 * tanH;
                    const double rad1 = d1 * tanH;
                    for (int si = 0; si < slices; ++si) {
                        const double a0 = 2.0 * kPi * si / slices;
                        const double a1 = 2.0 * kPi * (si + 1) / slices;
                        const float uc0 = -1.0f + 2.0f * static_cast<float>(si) / static_cast<float>(slices);
                        const float uc1 = -1.0f + 2.0f * static_cast<float>(si + 1) / static_cast<float>(slices);
                        const vsg::dvec3 r0 = u * std::cos(a0) + v * std::sin(a0);
                        const vsg::dvec3 r1 = u * std::cos(a1) + v * std::sin(a1);
                        const vsg::dvec3 n0 = vsg::normalize(r0 * cosH - axis * sinH);
                        const vsg::dvec3 n1 = vsg::normalize(r1 * cosH - axis * sinH);
                        pushQuad(origin + axis * d0 + r0 * rad0, rf0, n0, uc0,
                                 origin + axis * d0 + r1 * rad0, rf0, n1, uc1,
                                 origin + axis * d1 + r1 * rad1, rf1, n1, uc1,
                                 origin + axis * d1 + r0 * rad1, rf1, n0, uc0,
                                 shellCol, coneParams);
                    }
                }
            };

            // 1. Outer 3-D circular seeker gimbal envelope (quiet Tier-1 structural cage)
            const vsg::dvec3 noseDir = vsg::normalize(bFwd);
            emitConeShell(noseDir, gimbalAng, coneRange, vsg::vec4(outerRgb.x, outerRgb.y, outerRgb.z, stt ? 0.80f : 0.72f), 32, 6, 0.0f);
            {
                vsg::dvec3 u, v;
                orthoBasis(noseDir, u, v);
                const double tanG = std::tan(gimbalAng);
                const double farRad = coneRange * tanG;
                const vsg::vec4 ribCol(outerRgb.x, outerRgb.y, outerRgb.z, 0.62f);
                const vsg::vec4 subRibCol(outerRgb.x, outerRgb.y, outerRgb.z, 0.44f);
                for (int i = 0; i < 8; ++i) {
                    const double ang = i * (0.25 * kPi);
                    const vsg::dvec3 rimPt = origin + noseDir * coneRange + (u * std::cos(ang) + v * std::sin(ang)) * farRad;
                    const bool cardinal = (i & 1) == 0;
                    pushBeamRibbon(origin + noseDir * 2.0, rimPt, 1.0, cardinal ? ribCol : subRibCol,
                                   6.0f, 0.0f, cardinal ? kRoleStruct : kRoleGrid);
                }
                const double dNear = std::clamp(26.0 / std::max(tanG, 0.35), 18.0, std::min(coneRange * 0.14, 110.0));
                const double ringDists[4] = {dNear, coneRange * 0.24, coneRange * 0.58, coneRange};
                for (int ri = 0; ri < 4; ++ri) {
                    const double rd = ringDists[ri];
                    if (rd < 12.0 || (ri > 0 && rd <= ringDists[ri - 1] * 1.25)) continue;
                    const double rRad = rd * tanG;
                    const float ringA = (ri == 3) ? 0.82f : (ri == 0 ? 0.66f : 0.50f);
                    const float ringRole = (ri == 3) ? kRoleStruct : kRoleGrid;
                    pushRingRibbon(origin + noseDir * rd, u, v, rRad, rRad, 1.0, 40,
                                   vsg::vec4(outerRgb.x, outerRgb.y, outerRgb.z, ringA), 0.0f, ringRole);
                }
            }

            // 2. Inner live-slewed seeker IFOV beam cone (distinct Tier-2 luminous active envelope!)
            const double bAz = static_cast<double>(r.beamAzimuthRad);
            const double bEl = static_cast<double>(r.beamElevationRad);
            const vsg::dvec3 seekerDir = vsg::normalize(
                bFwd * (std::cos(bEl) * std::cos(bAz)) + bRight * (std::cos(bEl) * std::sin(bAz)) + bUp * std::sin(bEl));
            const double beamLen = (hasRange && stt)
                                       ? std::max(50.0, static_cast<double>(r.targetRangeM))
                                       : (hasRange ? std::max(50.0, std::min(static_cast<double>(r.targetRangeM), rawRange))
                                                   : rawRange);
            if (beamLen > 25.0) {
                emitConeShell(seekerDir, ifovAng, beamLen, vsg::vec4(innerRgb.x, innerRgb.y, innerRgb.z, stt ? 0.96f : 0.82f), 24, 5, 1.0f);
                vsg::dvec3 iu, iv;
                orthoBasis(seekerDir, iu, iv);
                const double ifovRim = beamLen * std::tan(ifovAng);
                for (int i = 0; i < 4; ++i) {
                    const double ang = i * (0.5 * kPi);
                    pushBeamRibbon(origin + seekerDir * 2.0, origin + seekerDir * beamLen + (iu * std::cos(ang) + iv * std::sin(ang)) * ifovRim,
                                   1.0, vsg::vec4(innerRgb.x, innerRgb.y, innerRgb.z, stt ? 0.92f : 0.74f), 6.0f, 0.0f, kRoleBoundary);
                }
                pushRingRibbon(origin + seekerDir * beamLen, iu, iv, ifovRim, ifovRim, 1.0, 32,
                               vsg::vec4(innerRgb.x, innerRgb.y, innerRgb.z, stt ? 0.98f : 0.84f), 0.0f, kRoleBoundary);
            }

            // 3. Tier-4 active seeker lock ray (flowing luminous core) or Tier-1 dashed midcourse guidance cue
            if (hasTarget) {
                const vsg::dvec3 tgtRaw(r.targetEcef[0], r.targetEcef[1], r.targetEcef[2]);
                const vsg::dvec3 delta = tgtRaw - origin;
                const double dLen = vsg::length(delta);
                if (dLen > 5.0) {
                    // For passive IR (angle-only), terminate the bearing ray cleanly at the IFOV rim.
                    const vsg::dvec3 tgt = hasRange ? tgtRaw : (origin + (delta / dLen) * beamLen);
                    if (stt) {
                        pushBeamRibbon(origin + seekerDir * 2.0, tgt, 2.2,
                                       vsg::vec4(innerRgb.x, innerRgb.y, innerRgb.z, 0.98f), 6.0f, 0.0f, kRoleCriticalFlow);
                    } else {
                        pushBeamRibbon(origin + seekerDir * 2.0, tgt, 2.0,
                                       vsg::vec4(outerRgb.x, outerRgb.y, outerRgb.z, 0.82f), 6.0f, 18.0f, kRoleStruct);
                    }
                }
            }
            continue;
        }

        const bool elec = (r.flags & ipc::kTactRadarElectronic) != 0u;
        const double scaleCap = (r.rangeScaleM > 100.0f) ? static_cast<double>(r.rangeScaleM) : 1.0e9;
        const double detBoresight = (r.detectionRangeM > 100.0f) ? static_cast<double>(r.detectionRangeM) : scaleCap;
        const double burnBoresight = (r.burnThroughRangeM > 100.0f) ? static_cast<double>(r.burnThroughRangeM) : detBoresight;
        // 1:1 true-physics radar detection envelope:
        //   - Single-face planar AESA suffers Antenna::scanLoss (G ~ cos(theta)^1.5 => two-way range ~ cos(theta)^0.75)
        //   - Mechanically steered dishes and 360-deg rotodomes have uniform gain across gimbal scan angles
        //   - Hard radar processing cutoff at search_.rangeScaleM (Radar.cpp:637)
        auto aesaFactor = [&](double az, double el) noexcept -> double {
            if (!elec || roto) return 1.0;
            const double c = std::max(0.0, std::cos(el) * std::cos(az));
            return std::pow(c, 0.75);
        };
        auto nomRangeAt = [&](double az, double el) noexcept -> double {
            return std::max(500.0, std::min(detBoresight * aesaFactor(az, el), scaleCap));
        };
        auto activeRangeAt = [&](double az, double el) noexcept -> double {
            const double nom = nomRangeAt(az, el);
            if (!jammed) return nom;
            return std::max(500.0, std::min(burnBoresight * aesaFactor(az, el), nom));
        };
        auto burnFracAt = [&](double az, double el) noexcept -> float {
            const double nom = nomRangeAt(az, el);
            const double act = activeRangeAt(az, el);
            return (jammed && act < nom * 0.985) ? std::clamp(static_cast<float>(act / nom), 0.04f, 0.98f) : 1.0f;
        };
        auto pushQuadSplit = [&](const vsg::dvec3& p00, float r00, const vsg::dvec3& n00, float u00, const vsg::vec4& par00,
                                 const vsg::dvec3& p10, float r10, const vsg::dvec3& n10, float u10, const vsg::vec4& par10,
                                 const vsg::dvec3& p11, float r11, const vsg::dvec3& n11, float u11, const vsg::vec4& par11,
                                 const vsg::dvec3& p01, float r01, const vsg::dvec3& n01, float u01, const vsg::vec4& par01,
                                 const vsg::vec4& color) noexcept {
            if (cursor_ + 6u > kMaxVertices) return;
            pushVert(p00, r00, n00, u00, color, par00);
            pushVert(p10, r10, n10, u10, color, par10);
            pushVert(p11, r11, n11, u11, color, par11);
            pushVert(p00, r00, n00, u00, color, par00);
            pushVert(p11, r11, n11, u11, color, par11);
            pushVert(p01, r01, n01, u01, color, par01);
        };

        const vsg::vec3 rgb = radarSideColor(side, stt, illum);
        const vsg::vec4 col(rgb.x, rgb.y, rgb.z, 1.0f);

        if (roto) {
            const double nomRange = nomRangeAt(0.0, 0.0);
            const double activeEnd = activeRangeAt(0.0, 0.0);
            const bool hasBurn = jammed && activeEnd < nomRange * 0.985;
            const float burnFrac = burnFracAt(0.0, 0.0);
            vsg::dvec3 e, n, u;
            localEnu(origin, e, n, u);
            const double beamAz = std::atan2(std::sin(static_cast<double>(r.beamAzimuthRad)), std::cos(static_cast<double>(r.beamAzimuthRad)));
            const float beamNorm = static_cast<float>(beamAz / kPi);
            const vsg::vec4 params(0.0f, burnFrac, beamNorm, static_cast<float>(nomRange));
            constexpr int kSegs = 64;
            constexpr int kRings = 6;

            // Subtle translucent cylindrical rim skirt giving AWACS coverage genuine 3-D volume depth
            const double skirtHalfH = std::clamp(nomRange * 0.012, 160.0, 1800.0);
            const vsg::vec4 skirtParams(7.0f, 1.0f, 1.0f, static_cast<float>(nomRange));
            const vsg::vec4 skirtCol(rgb.x, rgb.y, rgb.z, 0.85f);
            for (int i = 0; i < kSegs; ++i) {
                const float t0 = static_cast<float>(i) / static_cast<float>(kSegs);
                const float t1 = static_cast<float>(i + 1) / static_cast<float>(kSegs);
                const double a0 = -kPi + 2.0 * kPi * t0;
                const double a1 = -kPi + 2.0 * kPi * t1;
                const vsg::dvec3 d0 = e * std::sin(a0) + n * std::cos(a0);
                const vsg::dvec3 d1 = e * std::sin(a1) + n * std::cos(a1);
                pushQuad(origin + d0 * nomRange - u * skirtHalfH, 0.5f, d0, -1.0f,
                         origin + d1 * nomRange - u * skirtHalfH, 0.5f, d1, -1.0f,
                         origin + d1 * nomRange + u * skirtHalfH, 0.5f, d1,  1.0f,
                         origin + d0 * nomRange + u * skirtHalfH, 0.5f, d0,  1.0f,
                         skirtCol, skirtParams);
            }

            const float rStartRoto = static_cast<float>(std::min(25.0 / std::max(nomRange, 100.0), 0.005));
            const float rotoRad[7] = {rStartRoto, 0.04f, 0.12f, 0.28f, 0.50f, 0.75f, 1.0f};
            for (int ri = 0; ri < kRings; ++ri) {
                const float r0 = rotoRad[ri];
                const float r1 = rotoRad[ri + 1];
                for (int i = 0; i < kSegs; ++i) {
                    const double a0 = -kPi + (2.0 * kPi * i) / kSegs;
                    const double a1 = -kPi + (2.0 * kPi * (i + 1)) / kSegs;
                    const float u0 = static_cast<float>(a0 / kPi);
                    const float u1 = static_cast<float>(a1 / kPi);
                    const vsg::dvec3 d0 = e * std::sin(a0) + n * std::cos(a0);
                    const vsg::dvec3 d1 = e * std::sin(a1) + n * std::cos(a1);
                    pushQuad(origin + d0 * (nomRange * r0), r0, u, u0,
                             origin + d1 * (nomRange * r0), r0, u, u1,
                             origin + d1 * (nomRange * r1), r1, u, u1,
                             origin + d0 * (nomRange * r1), r1, u, u0,
                             col, params);
                }
            }

            // Crisp Tier-2 outer AWACS perimeter ring + optional dashed rangeScaleM boundary + 3-D rotating scan blade
            pushRingRibbon(origin + u * (skirtHalfH * 0.65), e, n, activeEnd, activeEnd, 1.0, 64,
                           hasBurn ? vsg::vec4(1.00f, 0.82f, 0.20f, 0.96f) : vsg::vec4(rgb.x, rgb.y, rgb.z, 0.90f),
                           0.0f, hasBurn ? kRoleCritical : kRoleBoundary);
            if (scaleCap > nomRange * 1.04 && scaleCap < 5.0e6) {
                pushRingRibbon(origin, e, n, scaleCap, scaleCap, 1.0, 64,
                               vsg::vec4(rgb.x, rgb.y, rgb.z, 0.45f), 40.0f, kRoleGrid);
            }
            const vsg::dvec3 beamDir = e * std::sin(beamAz) + n * std::cos(beamAz);
            const vsg::dvec3 beamRight = e * std::cos(beamAz) - n * std::sin(beamAz);
            const vsg::vec4 bladeParams(8.0f, 0.0f, 0.0f, static_cast<float>(activeEnd));
            const vsg::vec4 bladeCol(rgb.x, rgb.y, rgb.z, 0.95f);
            constexpr int kBeamSegs = 6;
            const float rStartBlade = static_cast<float>(std::min(25.0 / std::max(activeEnd, 100.0), 0.01));
            for (int bi = 0; bi < kBeamSegs; ++bi) {
                const float rf0 = rStartBlade + (1.0f - rStartBlade) * (static_cast<float>(bi) / static_cast<float>(kBeamSegs));
                const float rf1 = rStartBlade + (1.0f - rStartBlade) * (static_cast<float>(bi + 1) / static_cast<float>(kBeamSegs));
                const double h0 = std::max(18.0, skirtHalfH * static_cast<double>(rf0));
                const double h1 = std::max(18.0, skirtHalfH * static_cast<double>(rf1));
                pushQuad(origin + beamDir * (activeEnd * rf0) - u * h0, rf0, beamRight, -1.0f,
                         origin + beamDir * (activeEnd * rf1) - u * h1, rf1, beamRight, -1.0f,
                         origin + beamDir * (activeEnd * rf1) + u * h1, rf1, beamRight,  1.0f,
                         origin + beamDir * (activeEnd * rf0) + u * h0, rf0, beamRight,  1.0f,
                         bladeCol, bladeParams);
            }
            pushBeamRibbon(origin + beamDir * 25.0, origin + beamDir * activeEnd, 1.0,
                           vsg::vec4(rgb.x, rgb.y, rgb.z, 0.98f), 6.0f, 0.0f, kRoleCriticalFlow);
        } else {
            const double azC = static_cast<double>(r.azimuthCentreRad);
            const double azH = std::clamp(static_cast<double>(r.azimuthHalfWidthRad), 0.015, kPi);
            const double elC = static_cast<double>(r.elevationCentreRad);
            const double elH = std::clamp(static_cast<double>(r.elevationHalfWidthRad), 0.015, 1.45);
            const double elTop = std::clamp(elC + elH, -1.48, 1.48);
            const double elBot = std::clamp(elC - elH, -1.48, 1.48);
            const double azPeak = std::clamp(0.0, azC - azH, azC + azH);
            const double nomPeak = nomRangeAt(azPeak, elC);
            const bool hasBurn = jammed && (activeRangeAt(azPeak, elC) < nomPeak * 0.985 ||
                                            activeRangeAt(azC, elC) < nomRangeAt(azC, elC) * 0.985);
            const float beamAzNorm = std::clamp(static_cast<float>((static_cast<double>(r.beamAzimuthRad) - azC) / std::max(azH, 0.015)), -1.0f, 1.0f);

            auto dirAt = [&](double az, double el) {
                return bFwd * (std::cos(el) * std::cos(az)) + bRight * (std::cos(el) * std::sin(az)) + bUp * std::sin(el);
            };
            auto azRightAt = [&](double az) {
                return -bFwd * std::sin(az) + bRight * std::cos(az);
            };
            auto elUpAt = [&](double az, double el) {
                return (-bFwd * std::cos(az) - bRight * std::sin(az)) * std::sin(el) + bUp * std::cos(el);
            };

            // 1. Subtle Translucent 3-D Volumetric Walls, Sloped Ceiling/Floor & Curved Portal Pane
            //    Every surface uses exact per-angle nomRangeAt(az, el) and activeRangeAt(az, el).
            const float rStartSec = static_cast<float>(std::min(4.5 / std::max(nomPeak, 100.0), 0.002));
            const float secRad8[9] = {rStartSec, std::max(rStartSec * 3.0f, 0.006f), 0.020f, 0.060f, 0.15f, 0.32f, 0.55f, 0.78f, 1.0f};
            const float roofRad6[7] = {rStartSec, std::max(rStartSec * 4.0f, 0.012f), 0.055f, 0.18f, 0.42f, 0.72f, 1.0f};
            const vsg::vec4 sideWallCol(rgb.x, rgb.y, rgb.z, 0.92f);
            const vsg::vec4 roofWallCol(rgb.x, rgb.y, rgb.z, 0.78f);

            // 1a. Left and right elevation side walls (bottom rail -> top rail)
            constexpr int kWallRadSteps = 8;
            for (const double sAz : {-1.0, 1.0}) {
                const double az = azC + azH * sAz;
                const vsg::dvec3 dTop = dirAt(az, elTop);
                const vsg::dvec3 dBot = dirAt(az, elBot);
                const double rTop = nomRangeAt(az, elTop);
                const double rBot = nomRangeAt(az, elBot);
                const vsg::vec4 parTop(7.0f, burnFracAt(az, elTop), 0.0f, static_cast<float>(rTop));
                const vsg::vec4 parBot(7.0f, burnFracAt(az, elBot), 0.0f, static_cast<float>(rBot));
                const vsg::dvec3 nOut = azRightAt(az) * sAz;
                for (int ri = 0; ri < kWallRadSteps; ++ri) {
                    const float rf0 = secRad8[ri];
                    const float rf1 = secRad8[ri + 1];
                    pushQuadSplit(origin + dBot * (rBot * rf0), rf0, nOut, -1.0f, parBot,
                                  origin + dBot * (rBot * rf1), rf1, nOut, -1.0f, parBot,
                                  origin + dTop * (rTop * rf1), rf1, nOut,  1.0f, parTop,
                                  origin + dTop * (rTop * rf0), rf0, nOut,  1.0f, parTop,
                                  sideWallCol);
                }
            }

            // 1b. Light top sloped ceiling & shaded bottom sloped floor shells
            constexpr int kRoofAzSteps = 24;
            constexpr int kRoofRadSteps = 6;
            for (const double sEl : {-1.0, 1.0}) {
                const double el = (sEl > 0.0) ? elTop : elBot;
                for (int ri = 0; ri < kRoofRadSteps; ++ri) {
                    const float rf0 = roofRad6[ri];
                    const float rf1 = roofRad6[ri + 1];
                    for (int ai = 0; ai < kRoofAzSteps; ++ai) {
                        const float u0 = -1.0f + 2.0f * static_cast<float>(ai) / static_cast<float>(kRoofAzSteps);
                        const float u1 = -1.0f + 2.0f * static_cast<float>(ai + 1) / static_cast<float>(kRoofAzSteps);
                        const double a0 = azC + azH * u0;
                        const double a1 = azC + azH * u1;
                        const vsg::dvec3 d0 = dirAt(a0, el);
                        const vsg::dvec3 d1 = dirAt(a1, el);
                        const double rng0 = nomRangeAt(a0, el);
                        const double rng1 = nomRangeAt(a1, el);
                        const vsg::vec4 par0(7.0f, burnFracAt(a0, el), 0.5f, static_cast<float>(rng0));
                        const vsg::vec4 par1(7.0f, burnFracAt(a1, el), 0.5f, static_cast<float>(rng1));
                        const vsg::dvec3 n0 = elUpAt(a0, el) * sEl;
                        const vsg::dvec3 n1 = elUpAt(a1, el) * sEl;
                        pushQuadSplit(origin + d0 * (rng0 * rf0), rf0, n0, u0, par0,
                                      origin + d1 * (rng1 * rf0), rf0, n1, u1, par1,
                                      origin + d1 * (rng1 * rf1), rf1, n1, u1, par1,
                                      origin + d0 * (rng0 * rf1), rf1, n0, u0, par0,
                                      roofWallCol);
                    }
                }
            }

            // 1c. Delicate curved optical-glass portal curtain along the true active envelope boundary
            constexpr int kPortalSegs = 24;
            const vsg::vec4 portalPaneCol = hasBurn ? vsg::vec4(1.00f, 0.80f, 0.20f, 0.90f)
                                                    : vsg::vec4(rgb.x, rgb.y, rgb.z, 0.78f);
            for (int i = 0; i < kPortalSegs; ++i) {
                const float t0 = static_cast<float>(i) / static_cast<float>(kPortalSegs);
                const float t1 = static_cast<float>(i + 1) / static_cast<float>(kPortalSegs);
                const double a0 = azC + azH * (-1.0 + 2.0 * static_cast<double>(t0));
                const double a1 = azC + azH * (-1.0 + 2.0 * static_cast<double>(t1));
                const double actBot0 = activeRangeAt(a0, elBot);
                const double actBot1 = activeRangeAt(a1, elBot);
                const double actTop0 = activeRangeAt(a0, elTop);
                const double actTop1 = activeRangeAt(a1, elTop);
                const vsg::dvec3 pBot0 = origin + dirAt(a0, elBot) * actBot0;
                const vsg::dvec3 pBot1 = origin + dirAt(a1, elBot) * actBot1;
                const vsg::dvec3 pTop1 = origin + dirAt(a1, elTop) * actTop1;
                const vsg::dvec3 pTop0 = origin + dirAt(a0, elTop) * actTop0;
                const vsg::dvec3 n0 = dirAt(a0, elC);
                const vsg::dvec3 n1 = dirAt(a1, elC);
                const vsg::vec4 par0(7.0f, 1.0f, 2.0f, static_cast<float>(0.5 * (actBot0 + actTop0)));
                const vsg::vec4 par1(7.0f, 1.0f, 2.0f, static_cast<float>(0.5 * (actBot1 + actTop1)));
                pushQuadSplit(pBot0, t0, n0, -1.0f, par0,
                              pBot1, t1, n1, -1.0f, par1,
                              pTop1, t1, n1,  1.0f, par1,
                              pTop0, t0, n0,  1.0f, par0,
                              portalPaneCol);
            }

            // 2. Clean mid-plane tactical sector deck (primary top-down / orbit readability;
            //    per-azimuth nomRangeAt(a, elC) yields exact circular true-km rings inside the curved AESA lobe)
            constexpr int kAzSteps = 36;
            constexpr int kRadSteps = 8;
            for (int ri = 0; ri < kRadSteps; ++ri) {
                const float rf0 = secRad8[ri];
                const float rf1 = secRad8[ri + 1];
                for (int ai = 0; ai < kAzSteps; ++ai) {
                    const float u0 = -1.0f + 2.0f * static_cast<float>(ai) / static_cast<float>(kAzSteps);
                    const float u1 = -1.0f + 2.0f * static_cast<float>(ai + 1) / static_cast<float>(kAzSteps);
                    const double a0 = azC + azH * u0;
                    const double a1 = azC + azH * u1;
                    const vsg::dvec3 d0 = dirAt(a0, elC);
                    const vsg::dvec3 d1 = dirAt(a1, elC);
                    const double rng0 = nomRangeAt(a0, elC);
                    const double rng1 = nomRangeAt(a1, elC);
                    const vsg::vec4 par0(0.0f, burnFracAt(a0, elC), beamAzNorm, static_cast<float>(rng0));
                    const vsg::vec4 par1(0.0f, burnFracAt(a1, elC), beamAzNorm, static_cast<float>(rng1));
                    pushQuadSplit(origin + d0 * (rng0 * rf0), rf0, bUp, u0, par0,
                                  origin + d1 * (rng1 * rf0), rf0, bUp, u1, par1,
                                  origin + d1 * (rng1 * rf1), rf1, bUp, u1, par1,
                                  origin + d0 * (rng0 * rf1), rf1, bUp, u0, par0,
                                  col);
                }
            }

            // 3. True 3-D Stereoscopic Elevation Corridor Rails, Near-Field Scale Frames, Portal & Live 3-D Scan Beam
            const vsg::vec4 railActive(rgb.x, rgb.y, rgb.z, 0.94f);
            const vsg::vec4 railLower(rgb.x, rgb.y, rgb.z, 0.62f);
            const vsg::vec4 railScale(rgb.x, rgb.y, rgb.z, 0.46f);
            const vsg::vec4 railBlind(0.72f, 0.78f, 0.90f, 0.60f);
            const vsg::vec4 portalCol = hasBurn ? vsg::vec4(1.00f, 0.82f, 0.18f, 0.99f) : vsg::vec4(rgb.x, rgb.y, rgb.z, 0.94f);
            const float portalTopRole = hasBurn ? kRoleCritical : kRoleBoundary;
            const float portalBotRole = hasBurn ? kRoleBoundary : kRoleStruct;

            // 4 corner elevation rails emerging right out of the radome (4.5 m; vehicleDepthTex masks fuselage)
            for (const double sAz : {-1.0, 1.0}) {
                const double az = azC + azH * sAz;
                const vsg::dvec3 dTop = dirAt(az, elTop);
                const vsg::dvec3 dBot = dirAt(az, elBot);
                const double actTop = activeRangeAt(az, elTop);
                const double actBot = activeRangeAt(az, elBot);
                const double nomTop = nomRangeAt(az, elTop);
                const double nomBot = nomRangeAt(az, elBot);
                pushBeamRibbon(origin + dTop * 4.5, origin + dTop * actTop, 1.0, railActive, 6.0f, 0.0f, kRoleBoundary);
                pushBeamRibbon(origin + dBot * 4.5, origin + dBot * actBot, 1.0, railLower,  6.0f, 0.0f, kRoleStruct);
                if (hasBurn && nomTop > actTop + 600.0) {
                    pushBeamRibbon(origin + dTop * actTop, origin + dTop * nomTop, 1.0, railBlind, 6.0f, 14.0f, kRoleGrid);
                }
                if (hasBurn && nomBot > actBot + 600.0) {
                    pushBeamRibbon(origin + dBot * actBot, origin + dBot * nomBot, 1.0, railBlind, 6.0f, 14.0f, kRoleGrid);
                }
            }

            // Near-field 3-D corridor scale arches (2 km & 5 km) so level Chase views show crisp near-field depth framing
            const double minActiveEdge = std::min(activeRangeAt(azC - azH, elC), activeRangeAt(azC + azH, elC));
            for (const double ringM : {2000.0, 5000.0}) {
                if (ringM >= minActiveEdge * 0.82) continue;
                constexpr int kNearSegs = 12;
                for (int i = 0; i < kNearSegs; ++i) {
                    const double u0 = -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(kNearSegs);
                    const double u1 = -1.0 + 2.0 * static_cast<double>(i + 1) / static_cast<double>(kNearSegs);
                    const double a0 = azC + azH * u0;
                    const double a1 = azC + azH * u1;
                    pushBeamRibbon(origin + dirAt(a0, elTop) * ringM,
                                   origin + dirAt(a1, elTop) * ringM, 1.0, railScale, 6.0f, 0.0f, kRoleGrid);
                    pushBeamRibbon(origin + dirAt(a0, elBot) * ringM,
                                   origin + dirAt(a1, elBot) * ringM, 1.0, railScale, 6.0f, 0.0f, kRoleGrid);
                }
            }

            // Crisp 3-D curved elevation portal frame along the active envelope (Tier-3 Gold when jammed = Burn-Through Gate!)
            for (int i = 0; i < kPortalSegs; ++i) {
                const double u0 = -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(kPortalSegs);
                const double u1 = -1.0 + 2.0 * static_cast<double>(i + 1) / static_cast<double>(kPortalSegs);
                const double a0 = azC + azH * u0;
                const double a1 = azC + azH * u1;
                pushBeamRibbon(origin + dirAt(a0, elTop) * activeRangeAt(a0, elTop),
                               origin + dirAt(a1, elTop) * activeRangeAt(a1, elTop), 1.0, portalCol, 6.0f, 0.0f, portalTopRole);
                pushBeamRibbon(origin + dirAt(a0, elBot) * activeRangeAt(a0, elBot),
                               origin + dirAt(a1, elBot) * activeRangeAt(a1, elBot), 1.0,
                               vsg::vec4(portalCol.x, portalCol.y, portalCol.z, portalCol.w * 0.78f), 6.0f, 0.0f, portalBotRole);
            }
            for (const double sAz : {-1.0, 1.0}) {
                const double az = azC + azH * sAz;
                pushBeamRibbon(origin + dirAt(az, elBot) * activeRangeAt(az, elBot),
                               origin + dirAt(az, elTop) * activeRangeAt(az, elTop), 1.0, portalCol, 6.0f, 0.0f, portalTopRole);
                if (hasBurn && nomRangeAt(az, elC) > activeRangeAt(az, elC) + 600.0) {
                    pushBeamRibbon(origin + dirAt(az, elBot) * nomRangeAt(az, elBot),
                                   origin + dirAt(az, elTop) * nomRangeAt(az, elTop), 1.0, railBlind, 6.0f, 6.0f, kRoleGrid);
                }
            }
            if (hasBurn) {
                for (int i = 0; i < kPortalSegs; ++i) {
                    const double u0 = -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(kPortalSegs);
                    const double u1 = -1.0 + 2.0 * static_cast<double>(i + 1) / static_cast<double>(kPortalSegs);
                    const double a0 = azC + azH * u0;
                    const double a1 = azC + azH * u1;
                    if (nomRangeAt(a0, elTop) <= activeRangeAt(a0, elTop) + 600.0 &&
                        nomRangeAt(a1, elTop) <= activeRangeAt(a1, elTop) + 600.0) continue;
                    pushBeamRibbon(origin + dirAt(a0, elTop) * nomRangeAt(a0, elTop),
                                   origin + dirAt(a1, elTop) * nomRangeAt(a1, elTop), 1.0, railBlind, 6.0f, 4.0f, kRoleGrid);
                }
            }

            // Subtle dashed outer rangeScaleM arc when configured radar range scale exceeds 5 m^2 detection range
            if (scaleCap > nomPeak * 1.04 && scaleCap < 5.0e6) {
                const vsg::vec4 scaleArcCol(rgb.x, rgb.y, rgb.z, 0.44f);
                for (int i = 0; i < kPortalSegs; ++i) {
                    const double u0 = -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(kPortalSegs);
                    const double u1 = -1.0 + 2.0 * static_cast<double>(i + 1) / static_cast<double>(kPortalSegs);
                    const double a0 = azC + azH * u0;
                    const double a1 = azC + azH * u1;
                    pushBeamRibbon(origin + dirAt(a0, elC) * scaleCap,
                                   origin + dirAt(a1, elC) * scaleCap, 1.0, scaleArcCol, 6.0f, 4.0f, kRoleGrid);
                }
                for (const double sAz : {-1.0, 1.0}) {
                    const double az = azC + azH * sAz;
                    const double rNom = nomRangeAt(az, elC);
                    if (scaleCap > rNom + 500.0) {
                        const vsg::dvec3 dMid = dirAt(az, elC);
                        pushBeamRibbon(origin + dMid * rNom, origin + dMid * scaleCap, 1.0, scaleArcCol, 6.0f, 16.0f, kRoleGrid);
                    }
                }
            }

            // 4. True 3-D Volumetric Live Radar Scan Sweep Blade (Style 8) + Tier-4 Live Beam Ray along (beamAz, beamEl)
            if ((r.flags & ipc::kTactRadarSearching) != 0u) {
                const double beamAz = std::clamp(static_cast<double>(r.beamAzimuthRad), -kPi, kPi);
                const double beamEl = std::clamp(static_cast<double>(r.beamElevationRad), -1.48, 1.48);
                const double fanTop = std::max(elTop, beamEl);
                const double fanBot = std::min(elBot, beamEl);
                const vsg::dvec3 bTop = dirAt(beamAz, fanTop);
                const vsg::dvec3 bMid = dirAt(beamAz, beamEl);
                const vsg::dvec3 bBot = dirAt(beamAz, fanBot);
                const double rTop = activeRangeAt(beamAz, fanTop);
                const double rMid = activeRangeAt(beamAz, beamEl);
                const double rBot = activeRangeAt(beamAz, fanBot);
                const vsg::dvec3 bNormal = azRightAt(beamAz);
                const vsg::vec4 scanBladeCol = (stt || illum)
                    ? vsg::vec4(1.00f, 0.86f, 0.24f, 0.98f)
                    : vsg::vec4(rgb.x, rgb.y, rgb.z, 0.96f);
                const vsg::vec4 scanBladeParams(8.0f, 0.0f, 0.0f, static_cast<float>(rMid));
                constexpr int kScanSegs = 6;
                const float rStartBlade = static_cast<float>(std::min(4.5 / std::max(rMid, 100.0), 0.004));
                const float bladeRad[7] = {rStartBlade, std::max(rStartBlade * 3.0f, 0.01f), 0.035f, 0.11f, 0.28f, 0.60f, 1.0f};
                for (int bi = 0; bi < kScanSegs; ++bi) {
                    const float rf0 = bladeRad[bi];
                    const float rf1 = bladeRad[bi + 1];
                    pushQuad(origin + bBot * (rBot * rf0), rf0, bNormal, -1.0f,
                             origin + bBot * (rBot * rf1), rf1, bNormal, -1.0f,
                             origin + bTop * (rTop * rf1), rf1, bNormal,  1.0f,
                             origin + bTop * (rTop * rf0), rf0, bNormal,  1.0f,
                             scanBladeCol, scanBladeParams);
                }
                // Unmistakable Tier-4 live scan centerline ray (true beam elevation!) + scan-fan framing rays
                pushBeamRibbon(origin + bMid * 4.5, origin + bMid * rMid, 1.0,
                               scanBladeCol, 6.0f, 0.0f, kRoleCriticalFlow);
                const vsg::vec4 scanEdgeCol(scanBladeCol.x, scanBladeCol.y, scanBladeCol.z, 0.72f);
                pushBeamRibbon(origin + bTop * 4.5, origin + bTop * rTop, 1.0, scanEdgeCol, 6.0f, 0.0f, kRoleStruct);
                pushBeamRibbon(origin + bBot * 4.5, origin + bBot * rBot, 1.0, scanEdgeCol, 6.0f, 0.0f, kRoleStruct);
                // Crisp vertical scan cursor bar riding flush along the active portal frame
                pushBeamRibbon(origin + bBot * rBot, origin + bTop * rTop, 1.0,
                               scanBladeCol, 6.0f, 0.0f, kRoleBoundary);
            }
        }

        // Clean target track / STT lock line for the focused aircraft's radar
        if ((r.flags & ipc::kTactRadarHasTarget) != 0u) {
            const vsg::dvec3 tgt(r.targetEcef[0], r.targetEcef[1], r.targetEcef[2]);
            const vsg::vec3 lockRgb = (stt || illum)
                ? (side == Side::Red ? vsg::vec3(1.00f, 0.42f, 0.20f) : vsg::vec3(0.32f, 0.94f, 1.00f))
                : radarSideColor(side, true, illum);
            const vsg::dvec3 toTgt = tgt - origin;
            const double tLen = vsg::length(toTgt);
            const vsg::dvec3 startPt = (tLen > 12.0) ? (origin + (toTgt / tLen) * 4.5) : origin;
            if (stt || illum) {
                pushBeamRibbon(startPt, tgt, 1.0, vsg::vec4(lockRgb.x, lockRgb.y, lockRgb.z, 0.99f), 6.0f, 0.0f, kRoleCriticalFlow);
            } else {
                pushBeamRibbon(startPt, tgt, 1.0, vsg::vec4(lockRgb.x, lockRgb.y, lockRgb.z, 0.78f), 6.0f, 22.0f, kRoleStruct);
            }
        }
    }
}

void TacticalVolumes::emitJammers(const ipc::TacticalOverlayFrameV1& frame, Span<const sim::VehicleState> states,
                                  const std::vector<unsigned char>& alive, const std::vector<Side>& sides, int selectedSlot) {
    if (selectedSlot < 0 || static_cast<std::size_t>(selectedSlot) >= states.size() ||
        static_cast<std::size_t>(selectedSlot) >= alive.size() || !alive[static_cast<std::size_t>(selectedSlot)]) {
        return;
    }

    // 1. Focused-vehicle own optical MWIR/LWIR DIRCM laser beams ONLY (strictly b.slot == selectedSlot;
    //    never renders another platform's laser emitter geometry into a different focused platform's view).
    for (const auto& b : frame.dircmBeams) {
        if (static_cast<int>(b.slot) != selectedSlot) continue;

        const vsg::dvec3 origin(b.originEcef[0], b.originEcef[1], b.originEcef[2]);
        vsg::dvec3 dir(b.aimDirEcef[0], b.aimDirEcef[1], b.aimDirEcef[2]);
        const double dn = vsg::length(dir);
        if (dn < 1e-6) continue;
        dir /= dn;

        const double beamRng = std::max(25.0, static_cast<double>(b.rangeM));
        vsg::dvec3 u, v;
        orthoBasis(dir, u, v);
        const double r0 = 0.14;
        const double r1 = std::clamp(beamRng * std::max<double>(b.halfDivergenceRad, 0.0012), 0.45, 3.2);
        const vsg::vec4 beamCol(0.18f, 1.00f, 0.72f, 1.0f);
        const vsg::vec4 beamParams(2.0f, 1.0f, 1.0f, static_cast<float>(beamRng));
        constexpr int kBeamSides = 6;
        for (int si = 0; si < kBeamSides; ++si) {
            const double a0 = 2.0 * kPi * si / kBeamSides;
            const double a1 = 2.0 * kPi * (si + 1) / kBeamSides;
            const vsg::dvec3 rd0 = u * std::cos(a0) + v * std::sin(a0);
            const vsg::dvec3 rd1 = u * std::cos(a1) + v * std::sin(a1);
            pushQuad(origin + rd0 * r0, 0.0f, rd0, -1.0f,
                     origin + rd1 * r0, 0.0f, rd1,  1.0f,
                     origin + dir * beamRng + rd1 * r1, 1.0f, rd1,  1.0f,
                     origin + dir * beamRng + rd0 * r1, 1.0f, rd0, -1.0f,
                     beamCol, beamParams);
        }
        // Bright seeker-aperture glint starburst at laser endpoint.
        const vsg::dvec3 tip = origin + dir * beamRng;
        const double gR = std::clamp(beamRng * 0.0035, 1.8, 12.0);
        const vsg::vec4 glintCol(0.76f, 1.00f, 0.92f, 1.0f);
        const vsg::vec4 glintParams(2.0f, 2.0f, 1.0f, static_cast<float>(gR));
        const vsg::dvec3 axes[3][2] = {{u, v}, {dir, u}, {dir, v}};
        for (const auto& pair : axes) {
            const vsg::dvec3 a = pair[0] * gR;
            const vsg::dvec3 c = pair[1] * gR;
            const vsg::dvec3 n = vsg::normalize(vsg::cross(pair[0], pair[1]));
            pushQuad(tip - a - c, 0.0f, n, -1.0f,
                     tip + a - c, 0.0f, n,  1.0f,
                     tip + a + c, 1.0f, n,  1.0f,
                     tip - a + c, 0.0f, n, -1.0f,
                     glintCol, glintParams);
        }
    }

    // 2. Focused-vehicle own RF EA jamming lobes ONLY (strictly j.slot == selectedSlot).
    for (const auto& j : frame.jammers) {
        if (static_cast<int>(j.slot) != selectedSlot) continue;

        const bool drfm = (j.flags & ipc::kTactJamDrfmDeceptive) != 0u;
        const vsg::dvec3 origin(j.originEcef[0], j.originEcef[1], j.originEcef[2]);
        vsg::dvec3 dir(j.boresightEcef[0], j.boresightEcef[1], j.boresightEcef[2]);
        const double dn = vsg::length(dir);
        if (dn < 1e-6) continue;
        dir /= dn;

        const bool allRound = (j.flags & ipc::kTactJamAllRound) != 0u;
        const bool comms = (j.flags & ipc::kTactJamComms) != 0u;
        const Side side = (j.slot < sides.size()) ? sides[j.slot] : Side::Red;
        const float emph = 1.0f;

        const vsg::vec3 rgb = drfm  ? vsg::vec3(0.94f, 0.24f, 0.88f)
                            : comms ? vsg::vec3(0.95f, 0.56f, 0.14f)
                            : (side == Side::Blue ? vsg::vec3(0.46f, 0.30f, 0.96f)
                                                  : vsg::vec3(0.68f, 0.24f, 0.96f));
        const vsg::vec4 col(rgb.x, rgb.y, rgb.z, emph);
        const double rng = std::max(1000.0, static_cast<double>(j.rangeM));
        const vsg::vec4 params(1.0f, j.frequencyGhz, drfm ? 2.0f : (comms ? 1.0f : 0.0f), static_cast<float>(rng));

        if (allRound) {
            vsg::dvec3 e, n, u;
            localEnu(origin, e, n, u);
            const double rad = rng;
            constexpr int kLat = 10;
            constexpr int kLon = 24;
            for (int li = 0; li < kLat; ++li) {
                const double p0 = -0.5 * kPi + kPi * li / kLat;
                const double p1 = -0.5 * kPi + kPi * (li + 1) / kLat;
                const float r0 = static_cast<float>(li) / static_cast<float>(kLat);
                const float r1 = static_cast<float>(li + 1) / static_cast<float>(kLat);
                for (int ci = 0; ci < kLon; ++ci) {
                    const double t0 = 2.0 * kPi * ci / kLon;
                    const double t1 = 2.0 * kPi * (ci + 1) / kLon;
                    const float u0 = -1.0f + 2.0f * static_cast<float>(ci) / static_cast<float>(kLon);
                    const float u1 = -1.0f + 2.0f * static_cast<float>(ci + 1) / static_cast<float>(kLon);
                    auto sDir = [&](double p, double th) {
                        return (e * std::cos(th) + n * std::sin(th)) * std::cos(p) + u * std::sin(p);
                    };
                    const vsg::dvec3 d00 = sDir(p0, t0), d10 = sDir(p0, t1), d11 = sDir(p1, t1), d01 = sDir(p1, t0);
                    pushQuad(origin + d00 * rad, r0, d00, u0,
                             origin + d10 * rad, r0, d10, u1,
                             origin + d11 * rad, r1, d11, u1,
                             origin + d01 * rad, r1, d01, u0,
                             col, params);
                }
            }
        } else {
            vsg::dvec3 u, v;
            orthoBasis(dir, u, v);
            const double halfAng = std::clamp(static_cast<double>(j.halfAngleRad), 0.04, 1.50);
            const double sinH = std::sin(halfAng);
            const double cosH = std::cos(halfAng);
            constexpr int kSlices = 28;
            constexpr int kRings = 6;
            const float rStartJam = static_cast<float>(std::min(12.0 / std::max(rng, 100.0), 0.01));
            for (int ri = 0; ri < kRings; ++ri) {
                const float rf0 = rStartJam + (1.0f - rStartJam) * (static_cast<float>(ri) / static_cast<float>(kRings));
                const float rf1 = rStartJam + (1.0f - rStartJam) * (static_cast<float>(ri + 1) / static_cast<float>(kRings));
                const double d0 = rng * rf0;
                const double d1 = rng * rf1;
                const double rad0 = d0 * std::tan(halfAng);
                const double rad1 = d1 * std::tan(halfAng);
                for (int si = 0; si < kSlices; ++si) {
                    const double a0 = 2.0 * kPi * si / kSlices;
                    const double a1 = 2.0 * kPi * (si + 1) / kSlices;
                    const float uc0 = -1.0f + 2.0f * static_cast<float>(si) / static_cast<float>(kSlices);
                    const float uc1 = -1.0f + 2.0f * static_cast<float>(si + 1) / static_cast<float>(kSlices);
                    const vsg::dvec3 rDir0 = u * std::cos(a0) + v * std::sin(a0);
                    const vsg::dvec3 rDir1 = u * std::cos(a1) + v * std::sin(a1);
                    const vsg::dvec3 n0 = vsg::normalize(rDir0 * cosH - dir * sinH);
                    const vsg::dvec3 n1 = vsg::normalize(rDir1 * cosH - dir * sinH);
                    pushQuad(origin + dir * d0 + rDir0 * rad0, rf0, n0, uc0,
                             origin + dir * d0 + rDir1 * rad0, rf0, n1, uc1,
                             origin + dir * d1 + rDir1 * rad1, rf1, n1, uc1,
                             origin + dir * d1 + rDir0 * rad1, rf1, n0, uc0,
                             col, params);
                }
            }
            if (drfm) {
                // Coherent DRFM range-gate pull-off / false-target train rings along boresight.
                const vsg::vec4 ringCol(0.38f, 0.96f, 1.00f, 0.95f);
                const vsg::vec4 ringParams(2.0f, j.frequencyGhz, 2.0f, static_cast<float>(rng));
                for (float frac : {0.32f, 0.56f, 0.80f}) {
                    const double dc = rng * static_cast<double>(frac);
                    const double rOuter = dc * std::tan(halfAng) * 0.96;
                    const double rInner = rOuter * 0.88;
                    for (int si = 0; si < kSlices; ++si) {
                        const double a0 = 2.0 * kPi * si / kSlices;
                        const double a1 = 2.0 * kPi * (si + 1) / kSlices;
                        const vsg::dvec3 rd0 = u * std::cos(a0) + v * std::sin(a0);
                        const vsg::dvec3 rd1 = u * std::cos(a1) + v * std::sin(a1);
                        pushQuad(origin + dir * dc + rd0 * rInner, frac, dir, -1.0f,
                                 origin + dir * dc + rd1 * rInner, frac, dir,  1.0f,
                                 origin + dir * dc + rd1 * rOuter, frac, dir,  1.0f,
                                 origin + dir * dc + rd0 * rOuter, frac, dir, -1.0f,
                                 ringCol, ringParams);
                    }
                }
            }
        }
    }
}

void TacticalVolumes::emitEsm(const ipc::TacticalOverlayFrameV1& frame, const std::vector<Side>& sides, int selectedSlot) {
    (void)sides;
    if (selectedSlot < 0) return;
    for (const auto& e : frame.esmRays) {
        // Strictly focused-vehicle ESM/RWR only.
        if (static_cast<int>(e.observerSlot) != selectedSlot) continue;

        const vsg::dvec3 origin(e.originEcef[0], e.originEcef[1], e.originEcef[2]);
        vsg::dvec3 dir(e.rayDirEcef[0], e.rayDirEcef[1], e.rayDirEcef[2]);
        const double dn = vsg::length(dir);
        if (dn < 1e-6) continue;
        dir /= dn;

        const bool warn = (e.flags & ipc::kTactEsmWarning) != 0u;
        const bool hasGeo = (e.flags & ipc::kTactEsmHasGeo) != 0u;
        const bool comint = (e.flags & ipc::kTactEsmComint) != 0u;

        const vsg::vec3 rgb = warn   ? vsg::vec3(1.00f, 0.30f, 0.22f)
                            : comint ? vsg::vec3(0.20f, 0.90f, 0.64f)
                                     : vsg::vec3(0.98f, 0.80f, 0.22f);
        const double len = hasGeo
                               ? std::max(50.0, vsg::length(vsg::dvec3(e.geoPosEcef[0], e.geoPosEcef[1], e.geoPosEcef[2]) - origin))
                               : std::max(500.0, static_cast<double>(e.rayLengthM));

        // Clean Tier-1 dashed bearing line (or Tier-2 when warning/threat) emerging cleanly from fuselage
        const vsg::dvec3 esmStart = (len > 12.0) ? (origin + dir * 4.5) : origin;
        pushBeamRibbon(esmStart, origin + dir * len, 1.0, vsg::vec4(rgb.x, rgb.y, rgb.z, 0.90f),
                       6.0f, 20.0f, warn ? kRoleBoundary : kRoleStruct);

        // Clean geometric 3-D CRLB uncertainty ellipsoid at converged geolocation fix
        if (hasGeo && e.crlbCep50M > 1.0f) {
            const vsg::dvec3 geo(e.geoPosEcef[0], e.geoPosEcef[1], e.geoPosEcef[2]);
            vsg::dvec3 east, north, up;
            localEnu(geo, east, north, up);
            const double rx = std::clamp(static_cast<double>(e.crlbCep50M), 60.0, 25000.0);
            const double rz = std::clamp(static_cast<double>(e.crlbVertM > 1.0f ? e.crlbVertM : e.crlbCep50M * 0.65f), 45.0, 18000.0);
            const vsg::vec4 ellParams(2.0f, 1.0f, 0.0f, static_cast<float>(rx));
            constexpr int kLat = 10;
            constexpr int kLon = 20;
            for (int li = 0; li < kLat; ++li) {
                const double p0 = -0.5 * kPi + kPi * li / kLat;
                const double p1 = -0.5 * kPi + kPi * (li + 1) / kLat;
                const float r0 = static_cast<float>(li) / static_cast<float>(kLat);
                const float r1 = static_cast<float>(li + 1) / static_cast<float>(kLat);
                for (int ci = 0; ci < kLon; ++ci) {
                    const double t0 = 2.0 * kPi * ci / kLon;
                    const double t1 = 2.0 * kPi * (ci + 1) / kLon;
                    const float uc0 = -1.0f + 2.0f * static_cast<float>(ci) / static_cast<float>(kLon);
                    const float uc1 = -1.0f + 2.0f * static_cast<float>(ci + 1) / static_cast<float>(kLon);
                    auto pt = [&](double p, double th, vsg::dvec3& nOut) {
                        const vsg::dvec3 h = east * std::cos(th) + north * std::sin(th);
                        nOut = vsg::normalize(h * (std::cos(p) / rx) + up * (std::sin(p) / rz));
                        return geo + h * (rx * std::cos(p)) + up * (rz * std::sin(p));
                    };
                    vsg::dvec3 n00, n10, n11, n01;
                    const vsg::dvec3 q00 = pt(p0, t0, n00), q10 = pt(p0, t1, n10), q11 = pt(p1, t1, n11), q01 = pt(p1, t0, n01);
                    pushQuad(q00, r0, n00, uc0,
                             q10, r0, n10, uc1,
                             q11, r1, n11, uc1,
                             q01, r1, n01, uc0,
                             vsg::vec4(rgb.x, rgb.y, rgb.z, 1.0f), ellParams);
                }
            }
        }
    }
}

void TacticalVolumes::emitWeapons(const ipc::TacticalOverlayFrameV1& frame, Span<const sim::VehicleState> states,
                                  const std::vector<unsigned char>& alive, int selectedSlot) {
    if (selectedSlot < 0) return;
    for (const auto& w : frame.weapons) {
        if (static_cast<int>(w.slot) != selectedSlot) continue;
        if (w.slot >= states.size() || w.slot >= alive.size() || !alive[w.slot]) continue;

        const sim::VehicleState& st = states[w.slot];
        const vsg::dvec3 origin(st.positionEcef[0], st.positionEcef[1], st.positionEcef[2]);
        const vsg::dvec3 bFwd = bodyToEcef(st, vsg::dvec3(1.0, 0.0, 0.0));
        vsg::dvec3 east, north, up;
        localEnu(origin, east, north, up);

        if ((w.flags & ipc::kTactWeaponHasDlz) != 0u && w.rMaxM > 100.0f) {
            vsg::dvec3 aimDir = bFwd;
            const vsg::dvec3 tgt(w.targetEcef[0], w.targetEcef[1], w.targetEcef[2]);
            if (vsg::length2(tgt - origin) > 100.0) aimDir = vsg::normalize(tgt - origin);
            vsg::dvec3 horiz = aimDir - up * vsg::dot(aimDir, up);
            if (vsg::length(horiz) < 1e-4) horiz = north;
            horiz = vsg::normalize(horiz);
            const vsg::dvec3 right = vsg::normalize(vsg::cross(horiz, up));

            const double halfAng = 0.22; // ~13 deg clean ruler fan
            const vsg::dvec3 deckOrigin = origin - up * 35.0; // Subtle vertical stagger cleanly separates DLZ from radar deck
            auto emitFanBand = [&](double rInner, double rOuter, const vsg::vec4& col, float zoneKind) {
                if (!(rOuter > rInner + 20.0)) return;
                // Two-tier architectural 3-D side walls along left/right fan edges:
                //   uCoord in [-1, 0]: cool vertical drop-shadow skirt hanging beneath deckOrigin
                //   uCoord in [ 0, 1]: upper vertical side wall rising cleanly toward the gate arches
                const double riseIn  = std::clamp(rInner * 0.022, 65.0, 1200.0) * 0.78;
                const double riseOut = std::clamp(rOuter * 0.022, 75.0, 1200.0) * 0.78;
                const double dropIn  = std::clamp(rInner * 0.016, 55.0, 850.0);
                const double dropOut = std::clamp(rOuter * 0.016, 65.0, 850.0);
                const vsg::vec4 skirtParams(7.0f, 1.0f, 1.5f, static_cast<float>(rOuter));
                const vsg::vec4 skirtCol(col.x, col.y, col.z, col.w * 0.92f);
                for (const double s : {-1.0, 1.0}) {
                    const double a = s * halfAng;
                    const vsg::dvec3 dEdge = horiz * std::cos(a) + right * std::sin(a);
                    const vsg::dvec3 nOut = (-horiz * std::sin(a) + right * std::cos(a)) * s;
                    const vsg::dvec3 pIn  = deckOrigin + dEdge * rInner;
                    const vsg::dvec3 pOut = deckOrigin + dEdge * rOuter;
                    // Lower under-deck drop-shadow skirt (uCoord = -1 .. 0)
                    pushQuad(pIn  - up * dropIn,  0.0f, nOut, -1.0f,
                             pOut - up * dropOut, 1.0f, nOut, -1.0f,
                             pOut,                1.0f, nOut,  0.0f,
                             pIn,                 0.0f, nOut,  0.0f,
                             skirtCol, skirtParams);
                    // Upper vertical side wall (uCoord = 0 .. +1)
                    pushQuad(pIn,                 0.0f, nOut,  0.0f,
                             pOut,                1.0f, nOut,  0.0f,
                             pOut + up * riseOut, 1.0f, nOut,  1.0f,
                             pIn  + up * riseIn,  0.0f, nOut,  1.0f,
                             skirtCol, skirtParams);
                }

                const vsg::vec4 params(3.0f, zoneKind, 0.0f, static_cast<float>(rOuter));
                constexpr int kSegs = 24;
                for (int i = 0; i < kSegs; ++i) {
                    const float u0 = -1.0f + 2.0f * static_cast<float>(i) / static_cast<float>(kSegs);
                    const float u1 = -1.0f + 2.0f * static_cast<float>(i + 1) / static_cast<float>(kSegs);
                    const double a0 = halfAng * u0;
                    const double a1 = halfAng * u1;
                    const vsg::dvec3 d0 = horiz * std::cos(a0) + right * std::sin(a0);
                    const vsg::dvec3 d1 = horiz * std::cos(a1) + right * std::sin(a1);
                    pushQuad(deckOrigin + d0 * rInner, 0.0f, up, u0,
                             deckOrigin + d1 * rInner, 0.0f, up, u1,
                             deckOrigin + d1 * rOuter, 1.0f, up, u1,
                             deckOrigin + d0 * rOuter, 1.0f, up, u0,
                             col, params);
                }
            };

            // Upright 3-D range-gate brackets (shaded curtain pane + under-deck shadow drop + posts + arch bar)
            // so Rmin / NEZ / Rmax show unmistakable vertical thickness and clear hierarchy in Orbit, 3/4, and Chase!
            auto emitUprightRangeGate = [&](double distM, double gateHalfWScale, const vsg::vec4& gateCol, float archRole) {
                if (!(distM > 150.0)) return;
                const double gAng = halfAng * gateHalfWScale;
                const double gateH = std::clamp(distM * 0.022, 65.0, 1200.0);
                const double dropH = std::clamp(distM * 0.016, 55.0, 850.0);
                constexpr int kArcSegs = 16;
                const vsg::vec4 curtainParams(7.0f, 1.0f, 1.5f, static_cast<float>(distM));
                const vsg::vec4 curtainCol(gateCol.x, gateCol.y, gateCol.z, gateCol.w * 0.92f);
                for (int i = 0; i < kArcSegs; ++i) {
                    const float t0 = static_cast<float>(i) / static_cast<float>(kArcSegs);
                    const float t1 = static_cast<float>(i + 1) / static_cast<float>(kArcSegs);
                    const double a0 = -gAng + 2.0 * gAng * static_cast<double>(t0);
                    const double a1 = -gAng + 2.0 * gAng * static_cast<double>(t1);
                    const vsg::dvec3 d0 = horiz * std::cos(a0) + right * std::sin(a0);
                    const vsg::dvec3 d1 = horiz * std::cos(a1) + right * std::sin(a1);
                    // Under-deck vertical shadow drop beneath the range gate
                    pushQuad(deckOrigin + d0 * distM - up * dropH, t0, d0, -1.0f,
                             deckOrigin + d1 * distM - up * dropH, t1, d1, -1.0f,
                             deckOrigin + d1 * distM,              t1, d1,  0.0f,
                             deckOrigin + d0 * distM,              t0, d0,  0.0f,
                             curtainCol, curtainParams);
                    // Upper arched range-gate curtain above the deck
                    pushQuad(deckOrigin + d0 * distM,              t0, d0,  0.0f,
                             deckOrigin + d1 * distM,              t1, d1,  0.0f,
                             deckOrigin + d1 * distM + up * gateH, t1, d1,  1.0f,
                             deckOrigin + d0 * distM + up * gateH, t0, d0,  1.0f,
                             curtainCol, curtainParams);
                }
                for (int i = 0; i < kArcSegs; ++i) {
                    const double a0 = -gAng + 2.0 * gAng * static_cast<double>(i) / static_cast<double>(kArcSegs);
                    const double a1 = -gAng + 2.0 * gAng * static_cast<double>(i + 1) / static_cast<double>(kArcSegs);
                    const vsg::dvec3 d0 = horiz * std::cos(a0) + right * std::sin(a0);
                    const vsg::dvec3 d1 = horiz * std::cos(a1) + right * std::sin(a1);
                    pushBeamRibbon(deckOrigin + d0 * distM + up * gateH,
                                   deckOrigin + d1 * distM + up * gateH, 1.0, gateCol, 6.0f, 0.0f, archRole);
                }
                const float postRole = (archRole >= kRoleCritical) ? kRoleBoundary : kRoleStruct;
                for (const double s : {-1.0, 1.0}) {
                    const vsg::dvec3 dEdge = horiz * std::cos(s * gAng) + right * std::sin(s * gAng);
                    pushBeamRibbon(deckOrigin + dEdge * distM - up * (dropH * 0.45),
                                   deckOrigin + dEdge * distM + up * gateH, 1.0, gateCol, 6.0f, 0.0f, postRole);
                }
            };

            const double rMin = std::max(200.0, static_cast<double>(w.rMinM));
            const double rNe  = std::max(rMin + 200.0, static_cast<double>(w.rNeM));
            const double rMax = std::max(rNe + 200.0, static_cast<double>(w.rMaxM));
            const bool inNez = (w.flags & ipc::kTactWeaponInNez) != 0u;

            emitFanBand(rMin * 0.65, rMin, vsg::vec4(0.95f, 0.24f, 0.26f, 0.90f), 2.0f);
            emitFanBand(rMin, rNe, inNez ? vsg::vec4(0.14f, 0.92f, 0.50f, 1.0f) : vsg::vec4(0.18f, 0.84f, 0.50f, 0.88f), 1.0f);
            emitFanBand(rNe, rMax, vsg::vec4(0.94f, 0.74f, 0.24f, 0.80f), 0.0f);

            emitUprightRangeGate(rMin, 0.78, vsg::vec4(0.96f, 0.28f, 0.30f, 0.90f), kRoleBoundary);
            emitUprightRangeGate(rNe,  0.94, vsg::vec4(0.16f, 0.96f, 0.54f, 0.98f), kRoleCritical);
            emitUprightRangeGate(rMax, 1.00, vsg::vec4(0.96f, 0.76f, 0.22f, 0.88f), kRoleBoundary);
        }

        if ((w.flags & ipc::kTactWeaponHasLcos) != 0u) {
            const vsg::dvec3 pip(w.lcosPipperEcef[0], w.lcosPipperEcef[1], w.lcosPipperEcef[2]);
            const vsg::vec4 lcosCol(0.32f, 0.96f, 0.56f, 0.90f);
            pushBeamRibbon(origin, pip, 1.0, lcosCol, 6.0f, 16.0f, kRoleStruct);
            vsg::dvec3 u, v;
            const vsg::dvec3 d = vsg::normalize(pip - origin);
            orthoBasis(d, u, v);
            // Compact gun aiming pipper ring (14 m radius — never obscures the enemy target in Chase cam!)
            pushRingRibbon(pip, u, v, 14.0, 14.0, 1.0, 24, lcosCol, 0.0f, kRoleCritical);
        }

        if ((w.flags & ipc::kTactWeaponHasCcip) != 0u) {
            const vsg::dvec3 imp(w.ccipImpactEcef[0], w.ccipImpactEcef[1], w.ccipImpactEcef[2]);
            const vsg::vec4 ccipCol(1.00f, 0.78f, 0.20f, 0.94f);
            vsg::dvec3 ie, in, iu;
            localEnu(imp, ie, in, iu);
            pushBeamRibbon(origin, imp, 1.0, ccipCol, 6.0f, 18.0f, kRoleStruct);
            pushRingRibbon(imp + iu * 4.0, ie, in, 65.0, 65.0, 1.0, 28, ccipCol, 0.0f, kRoleCritical);
        }
    }
}

void TacticalVolumes::emitLinks(const ipc::TacticalOverlayFrameV1& frame, const std::vector<Side>& sides, int selectedSlot) {
    if (selectedSlot < 0) return;
    const Side selSide = (static_cast<std::size_t>(selectedSlot) < sides.size()) ? sides[static_cast<std::size_t>(selectedSlot)] : Side::Neutral;
    for (const auto& l : frame.links) {
        const auto kind = static_cast<ipc::TacticalLinkKindV1>(l.kind);
        const Side fromSide = (l.fromSlot < sides.size()) ? sides[l.fromSlot] : Side::Neutral;
        const bool sameSideIncoming =
            ((kind == ipc::TacticalLinkKindV1::Link16Dms || kind == ipc::TacticalLinkKindV1::C2Consent ||
              kind == ipc::TacticalLinkKindV1::Mode5IffReply) &&
             static_cast<int>(l.toSlot) == selectedSlot &&
             (selSide == Side::Neutral || fromSide == selSide));
        const bool involvesSelected = (static_cast<int>(l.fromSlot) == selectedSlot) || sameSideIncoming;
        if (!involvesSelected) continue;

        const vsg::dvec3 from(l.fromEcef[0], l.fromEcef[1], l.fromEcef[2]);
        const vsg::dvec3 to(l.toEcef[0], l.toEcef[1], l.toEcef[2]);
        const float phase = std::clamp(l.ageS / std::max(0.1f, l.durationS), 0.0f, 1.0f);

        if (kind == ipc::TacticalLinkKindV1::Link16Dms || kind == ipc::TacticalLinkKindV1::C2Consent ||
            kind == ipc::TacticalLinkKindV1::Mode5IffReply) {
            const vsg::vec4 col = (kind == ipc::TacticalLinkKindV1::C2Consent)     ? vsg::vec4(1.00f, 0.80f, 0.22f, 0.92f)
                                : (kind == ipc::TacticalLinkKindV1::Mode5IffReply) ? vsg::vec4(0.36f, 0.88f, 0.98f, 0.86f)
                                                                                   : vsg::vec4(0.20f, 0.90f, 0.64f, 0.90f);
            const double span = vsg::length(to - from);
            if (span < 10.0) continue;
            const vsg::dvec3 upMid = localUp((from + to) * 0.5);
            const double arch = std::min(span * 0.07, 1600.0);
            constexpr int kArcSegs = 16;
            const vsg::vec4 params(4.0f, phase, kRoleBoundary, static_cast<float>(span));
            for (int i = 0; i < kArcSegs; ++i) {
                float t0 = static_cast<float>(i) / static_cast<float>(kArcSegs);
                float t1 = static_cast<float>(i + 1) / static_cast<float>(kArcSegs);
                vsg::dvec3 p0 = from + (to - from) * t0 + upMid * (4.0 * t0 * (1.0 - t0) * arch);
                vsg::dvec3 p1 = from + (to - from) * t1 + upMid * (4.0 * t1 * (1.0 - t1) * arch);
                if (!clipSegmentNearPlane(p0, p1, t0, t1)) continue;
                const vsg::dvec3 seg = p1 - p0;
                const double segLen = vsg::length(seg);
                if (segLen < 1e-3) continue;
                const vsg::dvec3 plucker = linePluckerNormal(p0, eyeEcef_, seg / segLen);
                pushQuad(p0, t0, plucker, -1.0f,
                         p0, t0, plucker,  1.0f,
                         p1, t1, plucker,  1.0f,
                         p1, t1, plucker, -1.0f,
                         col, params);
            }
        } else if (kind == ipc::TacticalLinkKindV1::Mode5IffInterrogate) {
            vsg::dvec3 e, n, u;
            localEnu(from, e, n, u);
            const double rad = std::max(500.0, static_cast<double>(l.param) * phase);
            const float a = std::clamp(1.0f - phase, 0.18f, 0.85f);
            const vsg::vec4 col = (l.flags & ipc::kTactLinkJammed) ? vsg::vec4(1.00f, 0.42f, 0.20f, a)
                                                                   : vsg::vec4(0.32f, 0.86f, 0.98f, a);
            pushRingRibbon(from, e, n, rad, rad, 1.0, 40, col, 0.0f, kRoleBoundary);
        } else if (kind == ipc::TacticalLinkKindV1::PntGnssDrift) {
            vsg::dvec3 e, n, u;
            localEnu(from, e, n, u);
            const bool jammed = (l.flags & ipc::kTactLinkJammed) != 0u;
            const bool locked = (l.flags & ipc::kTactLinkGnssLocked) != 0u;
            const double rad = std::max(static_cast<double>(l.param), 45.0);
            const vsg::vec4 col = jammed ? vsg::vec4(0.98f, 0.26f, 0.22f, 0.94f)
                                : locked ? vsg::vec4(0.22f, 0.88f, 0.48f, 0.82f)
                                         : vsg::vec4(0.42f, 0.78f, 0.98f, 0.82f);
            pushRingRibbon(from, e, n, rad, rad, 1.0, 32, col, jammed ? 0.0f : 16.0f, jammed ? kRoleCritical : kRoleStruct);
        }
    }
}

void TacticalVolumes::emitSwaths(const ipc::TacticalOverlayFrameV1& frame, int selectedSlot) {
    if (selectedSlot < 0) return;
    for (const auto& s : frame.swaths) {
        if (static_cast<int>(s.slot) != selectedSlot) continue;
        const vsg::dvec3 center(s.centerEcef[0], s.centerEcef[1], s.centerEcef[2]);
        const vsg::dvec3 axE(s.axisEastEcef[0], s.axisEastEcef[1], s.axisEastEcef[2]);
        const vsg::dvec3 axN(s.axisNorthEcef[0], s.axisNorthEcef[1], s.axisNorthEcef[2]);
        const vsg::dvec3 up = localUp(center);
        const double hw = static_cast<double>(s.halfWidthM);
        const double hl = static_cast<double>(s.halfLengthM);
        const bool isWx = (s.kind == static_cast<std::uint8_t>(ipc::TacticalSwathKindV1::WeatherCell));
        const vsg::vec3 rgb = isWx ? weatherDbzLinear(s.metricDb) : vsg::vec3(0.20f, 0.84f, 0.94f);
        const vsg::vec4 col(rgb.x, rgb.y, rgb.z, 0.90f);
        const vsg::vec4 params(5.0f, isWx ? 1.0f : 0.0f, 0.0f, static_cast<float>(std::max(hw, hl)));
        const vsg::dvec3 cLift = center + up * 15.0;
        const vsg::dvec3 c00 = cLift - axE * hw - axN * hl;
        const vsg::dvec3 c10 = cLift + axE * hw - axN * hl;
        const vsg::dvec3 c11 = cLift + axE * hw + axN * hl;
        const vsg::dvec3 c01 = cLift - axE * hw + axN * hl;
        // Subtle 3-D shadow skirt around SAR / weather footprint
        const double skirtH = isWx ? 360.0 : 55.0;
        const vsg::vec4 skirtParams(7.0f, 1.0f, 1.0f, static_cast<float>(std::max(hw, hl)));
        const vsg::vec4 skirtCol(rgb.x, rgb.y, rgb.z, 0.72f);
        const vsg::dvec3 corners[4] = {c00, c10, c11, c01};
        const vsg::dvec3 normals[4] = {-axN, axE, axN, -axE};
        for (int e = 0; e < 4; ++e) {
            const vsg::dvec3& p0 = corners[e];
            const vsg::dvec3& p1 = corners[(e + 1) & 3];
            pushQuad(p0, 0.0f, normals[e], -1.0f,
                     p1, 1.0f, normals[e], -1.0f,
                     p1 + up * skirtH, 1.0f, normals[e], 1.0f,
                     p0 + up * skirtH, 0.0f, normals[e], 1.0f,
                     skirtCol, skirtParams);
        }
        pushQuad(c00, 0.0f, up, -1.0f,
                 c10, 0.0f, up,  1.0f,
                 c11, 1.0f, up,  1.0f,
                 c01, 1.0f, up, -1.0f,
                 col, params);
    }
}

void TacticalVolumes::emitRefuels(const ipc::TacticalOverlayFrameV1& frame, Span<const sim::VehicleState> states,
                                  const std::vector<unsigned char>& alive, double simTime, double wallTime) {
    (void)wallTime; // Pure visualization: ZERO wall-clock fake oscillation!
    const double dtLag = std::isfinite(simTime) && std::isfinite(frame.simTime)
                             ? std::clamp(simTime - frame.simTime, -0.25, 0.25)
                             : 0.0;
    for (const auto& rf : frame.refuels) {
        if (rf.state == ipc::kTactRefuelStateStowed) continue;
        const bool isDrogue = (rf.method == ipc::kTactRefuelMethodDrogue);
        const bool isContact = (rf.state == ipc::kTactRefuelStateContact);
        vsg::dvec3 pivot(rf.pivotEcef[0], rf.pivotEcef[1], rf.pivotEcef[2]);
        vsg::dvec3 tip(rf.tipEcef[0], rf.tipEcef[1], rf.tipEcef[2]);

        // Anchor pivot directly to the 160 Hz interpolated rendered tanker model origin (`states[tankerSlot]`)
        // so the boom gimbal / HDU fairing stays millimeter-welded to the tanker belly even during turns!
        vsg::dvec3 refUp = localUp(pivot);
        vsg::dvec3 refRight;
        vsg::dvec3 refFwd;
        bool haveTankerBasis = false;
        std::string tankerKey;
        if (rf.tankerSlot < states.size() && rf.tankerSlot < alive.size() && alive[rf.tankerSlot]) {
            const sim::VehicleState& ts = states[rf.tankerSlot];
            const vsg::dvec3 tankerOrig(ts.positionEcef[0], ts.positionEcef[1], ts.positionEcef[2]);
            const vsg::dvec3 tFwd = bodyToEcef(ts, vsg::dvec3(1.0, 0.0, 0.0));
            const vsg::dvec3 tUp = bodyToEcef(ts, vsg::dvec3(0.0, 0.0, -1.0));
            const vsg::dvec3 tRight = bodyToEcef(ts, vsg::dvec3(0.0, 1.0, 0.0));
            if (vsg::length(tUp) > 0.5 && vsg::length(tRight) > 0.5 && vsg::length(tFwd) > 0.5) {
                refFwd = vsg::normalize(tFwd);
                refUp = vsg::normalize(tUp);
                refRight = vsg::normalize(tRight);
                haveTankerBasis = true;
            }
            if (rf.tankerSlot < vehicleTypes_.size()) {
                tankerKey = normalizeRefuelTypeKey(vehicleTypes_[rf.tankerSlot]);
            }
            vsg::dvec3 pivBody;
            if (haveTankerBasis && rf.tankerSlot < vehicleTypes_.size() &&
                lookupTankerPivotBodyM(vehicleTypes_[rf.tankerSlot], isDrogue, pivBody)) {
                pivot = tankerOrig + bodyToEcef(ts, pivBody);
                const double rLen = std::max(0.5, static_cast<double>(rf.boomLengthM));
                const double az = static_cast<double>(rf.boomAzRad);
                const double el = static_cast<double>(rf.boomElRad);
                const double cEl = std::cos(el);
                const vsg::dvec3 relBody(-rLen * cEl * std::cos(az), rLen * cEl * std::sin(az), -rLen * std::sin(el));
                tip = pivot + bodyToEcef(ts, relBody);
            } else if (std::abs(dtLag) > 1e-4) {
                const vsg::dvec3 tVel = bodyToEcef(
                    ts, vsg::dvec3(ts.velocityBodyMs[0], ts.velocityBodyMs[1], ts.velocityBodyMs[2]));
                if (std::isfinite(tVel.x) && std::isfinite(tVel.y) && std::isfinite(tVel.z) &&
                    vsg::length(tVel) < 1200.0) {
                    pivot += tVel * dtLag;
                    tip += tVel * dtLag;
                }
            }
            // Render the boom nozzle and drogue basket at their exact simulated physical tip coordinates
            // (zero visual snapping or warping onto the receiver port).
        }
        const vsg::dvec3 spanVec = tip - pivot;
        const double len = vsg::length(spanVec);
        if (!std::isfinite(len) || len < 0.5 || len > 120.0) continue;
        const vsg::dvec3 dir = spanVec / len;
        vsg::dvec3 bRight;
        if (haveTankerBasis) {
            bRight = refRight - dir * vsg::dot(refRight, dir);
            if (vsg::length(bRight) < 1e-4) {
                vsg::dvec3 uTmp, vTmp;
                orthoBasis(dir, uTmp, vTmp);
                bRight = uTmp;
            } else {
                bRight = vsg::normalize(bRight);
            }
        } else {
            vsg::dvec3 uTmp, vTmp;
            orthoBasis(dir, uTmp, vTmp);
            bRight = uTmp;
        }
        vsg::dvec3 bUp = vsg::cross(bRight, dir);
        if (vsg::length(bUp) < 1e-5) {
            vsg::dvec3 uTmp, vTmp;
            orthoBasis(dir, uTmp, vTmp);
            bUp = vTmp;
        } else {
            bUp = vsg::normalize(bUp);
            if (vsg::dot(bUp, refUp) < 0.0) bUp = -bUp;
        }

        const bool hasExt = (rf.flags & ipc::kTactRefuelFlagHasExt) != 0u;

        // Photorealistic linear-space PBR military aerospace hardware palette
        // (Style 9, aux1 = 0.0f everywhere: strictly directional-sun + sky-hemisphere lit matte/metallic,
        //  ZERO emissive neon glow, ZERO laser ribbons, ZERO disco spheres, ZERO floating rings).
        const vsg::vec4 boomGray(0.095f, 0.110f, 0.128f, 1.0f);       // Matte USAF AMC gunship gray (~#505860 sRGB)
        const vsg::vec4 finGray(0.088f, 0.102f, 0.118f, 1.0f);        // Matte V-ruddervator main airfoil skin
        const vsg::vec4 flapGray(0.062f, 0.072f, 0.084f, 1.0f);       // Articulated trailing-edge control surface
        const vsg::vec4 darkGunmetal(0.030f, 0.036f, 0.044f, 1.0f);   // Anodized dark steel yoke / clamps / collar
        const vsg::vec4 conduitGray(0.052f, 0.060f, 0.070f, 1.0f);    // External hydraulic/actuator conduit
        const vsg::vec4 neopreneBoot(0.015f, 0.017f, 0.021f, 1.0f);   // Vulcanized black neoprene flex boot
        const vsg::vec4 brushedSteel(0.255f, 0.285f, 0.320f, 1.0f);   // Brushed stainless/titanium (~#8A929A sRGB)
        const vsg::vec4 machinedAlum(0.315f, 0.350f, 0.390f, 1.0f);   // Machined aluminum coupler / UARRSI tip

        if (rf.method == ipc::kTactRefuelMethodDrogue) {
            // --- Hose & Drogue (KC-46A / buddy pod): 100% simulation-driven 28-seg hose + 16-gore MA-2 basket ---
            // Reconstruct the exact 10-segment Ro & Kamman lumped-mass flexible hose curve directly from
            // native IPC Mode 1 (sin(pi*t) sag/bow) & Mode 2 (sin(2*pi*t) S-wave whip) projections.
            // ZERO visual-side sag constants and ZERO wallTime fake oscillation!
            constexpr int kHoseSegs = 24;
            const double m1VertM = hasExt ? static_cast<double>(rf.mode1Vert25mm) * 0.025 : 0.0;
            const double m1LatM  = hasExt ? static_cast<double>(rf.mode1Lat20mm) * 0.020 : 0.0;
            const double m2VertM = hasExt ? static_cast<double>(rf.mode2VertOrElev) * 0.020 : 0.0;
            const double m2LatM  = hasExt ? static_cast<double>(rf.mode2LatOrRud) * 0.020 : 0.0;
            const vsg::dvec3 hoseDown = haveTankerBasis ? (-refUp) : (-bUp);
            const vsg::dvec3 hoseRight = haveTankerBasis ? refRight : bRight;
            vsg::dvec3 pts[kHoseSegs + 1];
            for (int i = 0; i <= kHoseSegs; ++i) {
                const double t = static_cast<double>(i) / static_cast<double>(kHoseSegs);
                const double s1 = std::sin(kPi * t);
                const double s2 = std::sin(2.0 * kPi * t);
                const double dzM = m1VertM * s1 + m2VertM * s2;
                const double dyM = m1LatM * s1 + m2LatM * s2;
                pts[i] = pivot + dir * (len * t) + hoseDown * dzM + hoseRight * dyM;
            }

            // Tanker ventral Hose Drum Unit (HDU) pod exit fairing anchored flush inside aft fuselage belly
            const vsg::dvec3 pPodFront = haveTankerBasis
                                             ? (pivot + refFwd * 0.55 + refUp * 0.22)
                                             : (pivot - dir * 0.36);
            const vsg::dvec3 pPodMid = pivot + dir * 0.36;
            const vsg::dvec3 pPodLip = pivot + dir * 0.58;
            pushCylinder(pPodFront, pPodMid, 0.30, 0.20, 12, boomGray,
                         vsg::vec4(9.0f, 0.0f, 0.22f, 0.85f), 0.0f, 0.03f);
            pushCylinder(pPodMid, pPodLip, 0.20, 0.125, 12, darkGunmetal,
                         vsg::vec4(9.0f, 0.0f, 0.44f, 0.25f), 0.03f, 0.045f);
            pushCylinder(pPodLip - dir * 0.05, pPodLip + dir * 0.05, 0.132, 0.112, 12, brushedSteel,
                         vsg::vec4(9.0f, 0.0f, 0.72f, 0.10f), 0.045f, 0.05f);
            // Note: kc46a.glb already carries its native fsim:stowed_boom node, which VehicleVisuals keeps
            // visible whenever the centerline drogue is active — do NOT draw a duplicate procedural stowed boom.

            // 28-segment matte dark charcoal braided rubber hose (~#1E2227 sRGB) along smooth physical catenary
            const vsg::vec4 hoseRubberA(0.018f, 0.021f, 0.026f, 1.0f);
            const vsg::vec4 hoseRubberB(0.025f, 0.029f, 0.035f, 1.0f);
            const vsg::vec4 hoseStencil(0.320f, 0.305f, 0.270f, 1.0f); // Weathered muted off-white tension index mark
            const vsg::vec4 hoseParams(9.0f, 0.0f, 0.12f, static_cast<float>(len));
            for (int i = 0; i < kHoseSegs; ++i) {
                const float r0 = static_cast<float>(i) / static_cast<float>(kHoseSegs);
                const float r1 = static_cast<float>(i + 1) / static_cast<float>(kHoseSegs);
                const vsg::vec4 segCol = ((i & 1) == 0) ? hoseRubberA : hoseRubberB;
                pushCylinder(pts[i], pts[i + 1], 0.072, 0.072, 8, segCol, hoseParams, r0, r1);
                // Two narrow weathered stencil depth-gauge bands on aft hose section (authentic, matte, non-emissive)
                if (i == 15 || i == 20) {
                    const vsg::dvec3 sVec = pts[i + 1] - pts[i];
                    pushCylinder(pts[i] + sVec * 0.34, pts[i] + sVec * 0.56, 0.077, 0.077, 8, hoseStencil,
                                 vsg::vec4(9.0f, 0.0f, 0.14f, 0.16f), r0, r1);
                }
            }

            // Aerodynamic attitude of MA-2 shuttlecock basket driven strictly by native simulation
            // (`basketPitchOrPdl` & `basketYaw` from aft hose tangent + shuttlecock flow):
            //   - Narrow machined reception coupler forward attached to hose end (`tip`)
            //   - Wide 16-gore weathered orange & off-white canopy opening aft (`+basketAxis`)
            vsg::dvec3 basketAxis = haveTankerBasis ? (-refFwd) : dir;
            if (hasExt && haveTankerBasis) {
                const double bPitchRad = static_cast<double>(rf.basketPitchOrPdl) * (0.5 * kPi / 180.0);
                const double bYawRad   = static_cast<double>(rf.basketYaw) * (0.5 * kPi / 180.0);
                const double cP = std::cos(bPitchRad);
                const vsg::dvec3 rawAxis = -refFwd * (cP * std::cos(bYawRad)) +
                                            refRight * (cP * std::sin(bYawRad)) -
                                            refUp * std::sin(bPitchRad);
                if (vsg::length(rawAxis) > 0.2) basketAxis = vsg::normalize(rawAxis);
            } else if (isContact && rf.receiverSlot < states.size() && rf.receiverSlot < alive.size() && alive[rf.receiverSlot]) {
                const vsg::dvec3 recFwd = bodyToEcef(states[rf.receiverSlot], vsg::dvec3(1.0, 0.0, 0.0));
                if (vsg::length(recFwd) > 0.5) basketAxis = -vsg::normalize(recFwd);
            }
            vsg::dvec3 du, dv;
            orthoBasis(basketAxis, du, dv);

            // Vulcanized strain-relief boot + machined aluminum MA-2 coupler + shaded dark interior throat cup
            const vsg::vec4 throatDark(0.012f, 0.014f, 0.017f, 1.0f);
            pushCylinder(tip - basketAxis * 0.30, tip - basketAxis * 0.12, 0.080, 0.110, 10, neopreneBoot,
                         vsg::vec4(9.0f, 0.0f, 0.10f, 0.18f), 0.94f, 0.96f);
            pushCylinder(tip - basketAxis * 0.12, tip + basketAxis * 0.14, 0.115, 0.148, 12, machinedAlum,
                         vsg::vec4(9.0f, 0.0f, 0.76f, 0.26f), 0.96f, 0.99f);
            pushCylinder(tip - basketAxis * 0.02, tip + basketAxis * 0.06, 0.156, 0.156, 12, darkGunmetal,
                         vsg::vec4(9.0f, 0.0f, 0.45f, 0.08f), 0.98f, 0.99f);
            pushCylinder(tip - basketAxis * 0.04, tip + basketAxis * 0.24, 0.086, 0.126, 10, throatDark,
                         vsg::vec4(9.0f, 0.0f, 0.14f, 0.28f), 0.97f, 1.0f);

            // 12-gore weathered matte international-orange & off-white factual 32-inch NATO MA-2 basket
            // (0.82 m diameter = 0.41 m rim radius, 0.82 m canopy length — guaranteed >= +0.13 m fuselage clearance
            //  on F/A-18C/EA-18G/J-10A/J-20A/Rafale/Typhoon/Su-57 & sleek flush webbing ribs!)
            constexpr int kBasketSegs = 12;
            const double basketLen = 0.82;
            const double rFront = 0.140;
            const double rRim = 0.41;
            const double wallInset = 0.006; // 6 mm physical wall thickness prevents reverse-Z coplanar fighting!
            const vsg::dvec3 cFront = tip + basketAxis * 0.07;
            const vsg::dvec3 cBack = cFront + basketAxis * basketLen;
            const vsg::vec4 orangeGore(0.420f, 0.078f, 0.022f, 1.0f);    // Weathered matte international orange
            const vsg::vec4 whiteGore(0.480f, 0.460f, 0.415f, 1.0f);     // Weathered matte off-white canvas
            const vsg::vec4 innerOrange(0.115f, 0.024f, 0.009f, 1.0f);   // Shaded dark interior cup (orange gore)
            const vsg::vec4 innerCanvas(0.082f, 0.080f, 0.074f, 1.0f);   // Shaded dark interior cup (canvas gore)
            const vsg::vec4 hoopCol(0.115f, 0.122f, 0.132f, 1.0f);       // Sleek anodized weathered rim hoop
            const vsg::vec4 ribCol(0.045f, 0.050f, 0.058f, 1.0f);        // Flush dark-anodized canopy webbing struts
            const vsg::vec4 canopyParams(9.0f, 0.0f, 0.10f, static_cast<float>(basketLen));
            const double slope = (rFront - rRim) / basketLen;
            for (int si = 0; si < kBasketSegs; ++si) {
                const double a0 = 2.0 * kPi * static_cast<double>(si) / static_cast<double>(kBasketSegs);
                const double a1 = 2.0 * kPi * static_cast<double>(si + 1) / static_cast<double>(kBasketSegs);
                const vsg::dvec3 d0 = du * std::cos(a0) + dv * std::sin(a0);
                const vsg::dvec3 d1 = du * std::cos(a1) + dv * std::sin(a1);
                const vsg::dvec3 n0 = vsg::normalize(d0 + basketAxis * slope);
                const vsg::dvec3 n1 = vsg::normalize(d1 + basketAxis * slope);
                const vsg::vec4 panelCol = ((si & 1) == 0) ? orangeGore : whiteGore;
                const vsg::vec4 innerCol = ((si & 1) == 0) ? innerOrange : innerCanvas;
                const vsg::dvec3 pF0 = cFront + d0 * rFront;
                const vsg::dvec3 pF1 = cFront + d1 * rFront;
                const vsg::dvec3 pB0 = cBack + d0 * rRim;
                const vsg::dvec3 pB1 = cBack + d1 * rRim;
                const vsg::dvec3 iF0 = cFront + d0 * (rFront - wallInset);
                const vsg::dvec3 iF1 = cFront + d1 * (rFront - wallInset);
                const vsg::dvec3 iB0 = cBack + d0 * (rRim - wallInset);
                const vsg::dvec3 iB1 = cBack + d1 * (rRim - wallInset);
                // Outer 12-gore weathered canopy
                pushQuad(pF0, 0.0f, n0, -1.0f,
                         pF1, 0.0f, n1,  1.0f,
                         pB1, 1.0f, n1,  1.0f,
                         pB0, 1.0f, n0, -1.0f,
                         panelCol, canopyParams);
                // Shaded dark interior funnel wall (6 mm radial thickness inset for crisp hardware reverse-Z!)
                pushQuad(iF1, 0.0f, -n1,  1.0f,
                         iF0, 0.0f, -n0, -1.0f,
                         iB0, 1.0f, -n0, -1.0f,
                         iB1, 1.0f, -n1,  1.0f,
                         innerCol, canopyParams);
                // Sleek aft stabilization rim hoop
                pushCylinder(pB0, pB1, 0.014, 0.014, 6, hoopCol,
                             vsg::vec4(9.0f, 0.0f, 0.24f, 0.25f), 0.95f, 1.0f);
                // Subtle flush dark-anodized webbing strut seated cleanly inside canopy seam
                pushCylinder(iF0, iB0, 0.0055, 0.0055, 4, ribCol,
                             vsg::vec4(9.0f, 0.0f, 0.25f, static_cast<float>(basketLen)), 0.0f, 1.0f);
            }
            continue;
        }

        // --- Rigid Telescoping Flying Boom (KC-135R / KC-46A) ---
        const double outerLen = std::clamp(len * 0.58, std::min(4.2, len * 0.55), std::min(7.2, len * 0.78));
        const double collarLen = std::min(0.48, std::max(0.24, len * 0.045));
        const double nozzleLen = std::min(0.60, std::max(0.28, len * 0.052));
        const vsg::dvec3 pMount = haveTankerBasis
                                      ? (pivot + refUp * 0.24 + refFwd * 0.22)
                                      : (pivot - dir * 0.18);
        const vsg::dvec3 pFairing = pivot + dir * std::min(0.76, outerLen * 0.16);
        const vsg::dvec3 pOuterEnd = pivot + dir * outerLen;
        const vsg::dvec3 pCollarEnd = pivot + dir * std::min(outerLen + collarLen, len - nozzleLen);
        const vsg::dvec3 pNozzleStart = pivot + dir * std::max(outerLen + collarLen, len - nozzleLen);

        // 1. Dark gunmetal ventral tailcone gimbal yoke + twin hydraulic hoist struts anchored flush into belly
        pushCylinder(pMount, pFairing, 0.34, 0.27, 12, darkGunmetal,
                     vsg::vec4(9.0f, 0.0f, 0.44f, static_cast<float>(len)), 0.0f, 0.08f);
        for (const double side : {-1.0, 1.0}) {
            const vsg::dvec3 hoistTop = haveTankerBasis
                                            ? (pivot - refFwd * 1.05 + refUp * 0.42 + refRight * (side * 0.30))
                                            : (pivot + bUp * 0.42 + bRight * (side * 0.30));
            const vsg::dvec3 hoistAttach = pivot + dir * std::min(1.85, outerLen * 0.36) + bUp * 0.19 + bRight * (side * 0.17);
            const vsg::dvec3 hoistMid = hoistTop + (hoistAttach - hoistTop) * 0.52;
            pushCylinder(hoistTop, hoistMid, 0.042, 0.038, 6, darkGunmetal,
                         vsg::vec4(9.0f, 0.0f, 0.42f, 1.0f), 0.04f, 0.12f);
            pushCylinder(hoistMid, hoistAttach, 0.026, 0.024, 6, brushedSteel,
                         vsg::vec4(9.0f, 0.0f, 0.76f, 0.9f), 0.12f, 0.20f);
        }

        // 2. Matte USAF gunship-gray main outer boom fairing cylinder + lateral conduits + bulkhead clamp rings
        pushCylinder(pFairing, pOuterEnd, 0.27, 0.205, 12, boomGray,
                     vsg::vec4(9.0f, 0.0f, 0.20f, static_cast<float>(len)), 0.08f, 0.58f);
        for (const double side : {-1.0, 1.0}) {
            const vsg::dvec3 r0 = pFairing + bRight * (side * 0.255) + bUp * 0.035;
            const vsg::dvec3 r1 = pOuterEnd - dir * 0.24 + bRight * (side * 0.195) + bUp * 0.025;
            pushCylinder(r0, r1, 0.028, 0.022, 6, conduitGray,
                         vsg::vec4(9.0f, 0.0f, 0.36f, static_cast<float>(outerLen)), 0.10f, 0.56f);
        }
        for (const double frac : {0.32, 0.64}) {
            const vsg::dvec3 rc = pFairing + (pOuterEnd - pFairing) * frac;
            const double rad = 0.27 + (0.205 - 0.27) * frac + 0.015;
            pushCylinder(rc - dir * 0.055, rc + dir * 0.055, rad, rad, 12, darkGunmetal,
                         vsg::vec4(9.0f, 0.0f, 0.46f, 0.11f), 0.25f, 0.45f);
        }

        // 3. Dark gunmetal telescoping seal collar & dust wiper housing
        const vsg::dvec3 pSealMid = pOuterEnd + (pCollarEnd - pOuterEnd) * 0.35;
        pushCylinder(pOuterEnd, pSealMid, 0.228, 0.220, 12, darkGunmetal,
                     vsg::vec4(9.0f, 0.0f, 0.45f, static_cast<float>(len)), 0.58f, 0.61f);
        pushCylinder(pSealMid, pCollarEnd, 0.215, 0.175, 12, conduitGray,
                     vsg::vec4(9.0f, 0.0f, 0.38f, static_cast<float>(len)), 0.61f, 0.64f);

        // 4. Twin V-ruddervators (authentic Boeing KC-135R/KC-46A laterally splayed airfoil fins)
        //    Trailing-edge control flaps articulate live from native 2nd-order aerodynamic servo deflections!
        {
            const double finSpan = std::clamp(len * 0.145, 1.18, 1.62);
            const double rootChord = 1.04;
            const double tipChord = 0.50;
            const double sweepAft = 0.46;
            const double dihedralRad = 22.0 * (kPi / 180.0);
            const double cD = std::cos(dihedralRad);
            const double sD = std::sin(dihedralRad);
            const double boomElevFlapRad = hasExt ? static_cast<double>(rf.mode2VertOrElev) * (0.25 * kPi / 180.0) : 0.0;
            const double boomRudFlapRad  = hasExt ? static_cast<double>(rf.mode2LatOrRud) * (0.25 * kPi / 180.0) : 0.0;
            const vsg::dvec3 finAnchor = pivot + dir * std::max(0.85, outerLen - rootChord - 0.16);
            const vsg::vec4 finParams(9.0f, 0.0f, 0.20f, static_cast<float>(finSpan));
            const vsg::vec4 flapParams(9.0f, 0.0f, 0.18f, static_cast<float>(finSpan));
            for (const double side : {-1.0, 1.0}) {
                const vsg::dvec3 wingAxis = vsg::normalize(bRight * (side * cD) + bUp * sD);
                const vsg::dvec3 finNorm = vsg::normalize(vsg::cross(dir, wingAxis));
                const vsg::dvec3 rLead = finAnchor + wingAxis * 0.17;
                const vsg::dvec3 rHinge = rLead + dir * (rootChord * 0.68);
                const vsg::dvec3 tLead = rLead + wingAxis * finSpan + dir * sweepAft;
                const vsg::dvec3 tHinge = tLead + dir * (tipChord * 0.68);

                // Symmetric elevator + differential rudder mixing on V-tail ruddervators
                const double flapDefl = std::clamp(boomElevFlapRad + side * boomRudFlapRad,
                                                   -28.0 * kPi / 180.0, 28.0 * kPi / 180.0);
                const double cF = std::cos(flapDefl);
                const double sF = std::sin(flapDefl);
                const vsg::dvec3 flapDir = dir * cF + finNorm * sF;
                const vsg::dvec3 flapNorm = vsg::normalize(finNorm * cF - dir * sF);
                const vsg::dvec3 rTrail = rHinge + flapDir * (rootChord * 0.32);
                const vsg::dvec3 tTrail = tHinge + flapDir * (tipChord * 0.32);

                // Subtle dark gunmetal ruddervator actuator root fairing anchored to boom tail collar
                pushCylinder(rLead - dir * 0.08, rHinge + dir * (rootChord * 0.37), 0.046, 0.030, 8, darkGunmetal,
                             vsg::vec4(9.0f, 0.0f, 0.45f, static_cast<float>(rootChord)), 0.48f, 0.58f);
                // Fixed forward matte gunship-gray airfoil section
                pushAirfoilFin(rLead, rHinge, tLead, tHinge, finNorm, 0.046, finGray, finParams);
                // Articulated trailing-edge ruddervator control flap driven strictly by simulation
                pushAirfoilFin(rHinge, rTrail, tHinge, tTrail, flapNorm, 0.030, flapGray, flapParams);
            }
        }

        // 5. Brushed stainless/titanium telescoping inner tube with subtle weathered low-contrast calibration ticks
        const vsg::vec4 tickCharcoal(0.022f, 0.024f, 0.028f, 1.0f);
        const vsg::vec4 tickWeatheredDark(0.058f, 0.062f, 0.068f, 1.0f);
        const vsg::vec4 tickWeatheredOlive(0.072f, 0.082f, 0.068f, 1.0f);
        const vsg::vec4 steelParams(9.0f, 0.0f, 0.74f, static_cast<float>(len));
        const vsg::vec4 tickParams(9.0f, 0.0f, 0.14f, static_cast<float>(len));
        struct BoomBand {
            double t0, t1;
            vsg::vec4 color;
            bool bareSteel;
        };
        const BoomBand bands[] = {
            {0.00, 0.22, brushedSteel,       true},
            {0.22, 0.24, tickCharcoal,       false},
            {0.24, 0.46, brushedSteel,       true},
            {0.46, 0.52, tickWeatheredOlive, false},
            {0.52, 0.54, tickCharcoal,       false},
            {0.54, 0.76, brushedSteel,       true},
            {0.76, 0.78, tickWeatheredDark,  false},
            {0.78, 1.00, brushedSteel,       true},
        };
        const vsg::dvec3 teleSpan = pNozzleStart - pCollarEnd;
        for (const auto& b : bands) {
            const vsg::dvec3 a = pCollarEnd + teleSpan * b.t0;
            const vsg::dvec3 c = pCollarEnd + teleSpan * b.t1;
            const double radA = 0.138 + (0.128 - 0.138) * b.t0;
            const double radC = 0.138 + (0.128 - 0.138) * b.t1;
            const float rn0 = static_cast<float>(0.64 + 0.31 * b.t0);
            const float rn1 = static_cast<float>(0.64 + 0.31 * b.t1);
            pushCylinder(a, c, radA, radC, 12, b.color, b.bareSteel ? steelParams : tickParams, rn0, rn1);
        }

        // 6. Dark vulcanized neoprene flex boot + dark gunmetal ball-joint housing + machined steel UARRSI nozzle tip
        const vsg::dvec3 pBootEnd = pNozzleStart + (tip - pNozzleStart) * 0.38;
        const vsg::dvec3 pFlangeEnd = pNozzleStart + (tip - pNozzleStart) * 0.74;
        pushCylinder(pNozzleStart, pBootEnd, 0.146, 0.162, 12, neopreneBoot,
                     vsg::vec4(9.0f, 0.0f, 0.10f, static_cast<float>(len)), 0.95f, 0.97f);
        pushCylinder(pBootEnd, pFlangeEnd, 0.156, 0.118, 12, darkGunmetal,
                     vsg::vec4(9.0f, 0.0f, 0.48f, static_cast<float>(len)), 0.97f, 0.99f);
        pushCylinder(pFlangeEnd, tip, 0.102, 0.070, 12, machinedAlum,
                     vsg::vec4(9.0f, 0.0f, 0.78f, static_cast<float>(len)), 0.99f, 1.00f);
    }

    // --- Pure Simulation-Driven Receiver AAR Hardware (Hydraulic Probe Mast & Dorsal UARRSI Slipway Door) ---
    // Rendered strictly from native `TacticalPropulsionExtWireV1::refuelProbePos255` & `kTactPropRefuelProbeDamaged`!
    // ZERO distance heuristics, ZERO fake proximity pop-out: if the aircraft did not command its probe/door open
    // in the simulation, it remains stowed and invisible even 1 m behind the tanker!
    const vsg::vec4 bayDark(0.020f, 0.023f, 0.028f, 1.0f);
    const vsg::vec4 probeDarkMetal(0.075f, 0.084f, 0.096f, 1.0f);
    const vsg::vec4 probeIndex(0.200f, 0.042f, 0.032f, 1.0f);
    const vsg::vec4 darkGunmetalRec(0.030f, 0.036f, 0.044f, 1.0f);
    const vsg::vec4 brushedSteelRec(0.255f, 0.285f, 0.320f, 1.0f);
    const vsg::vec4 slipwayFrame(0.025f, 0.028f, 0.034f, 1.0f);
    const vsg::vec4 slipwayMark(0.46f, 0.45f, 0.40f, 1.0f);
    const vsg::vec4 probeParams(9.0f, 0.0f, 0.36f, 1.5f);

    for (const auto& pr : frame.propulsion) {
        if (pr.refuelProbePos255 <= 2u) continue;
        const std::size_t rs = static_cast<std::size_t>(pr.slot);
        if (rs >= states.size() || rs >= alive.size() || !alive[rs] || rs >= vehicleTypes_.size()) continue;

        const double ext01 = std::clamp(static_cast<double>(pr.refuelProbePos255) / 255.0, 0.0, 1.0);
        const bool damaged = (pr.flags & ipc::kTactPropRefuelProbeDamaged) != 0u;
        const sim::VehicleState& rSt = states[rs];
        const vsg::dvec3 recOrig(rSt.positionEcef[0], rSt.positionEcef[1], rSt.positionEcef[2]);

        vsg::dvec3 tipBody;
        if (lookupProbeTipBodyM(vehicleTypes_[rs], tipBody)) {
            const double sideSign = (tipBody.y >= 0.0) ? 1.0 : -1.0;
            // Bay anchor buried deeply INSIDE the fuselage hull (verified inside all 9 probe .glb hulls;
            // hardware reverse-Z clips the root seam cleanly right at the fuselage skin with zero bleed-through!).
            // Elbow sits 1.18 m aft of probe tip (+29 cm cleanly behind the 0.89 m MA-2 basket aft rim!),
            // with a straight coaxial 1.18 m forward lance extending down the basket centerline.
            const vsg::dvec3 bayBody(tipBody.x - 1.95, tipBody.y - sideSign * 0.68, tipBody.z + 0.36);
            const vsg::dvec3 elbowFull(tipBody.x - 1.18, tipBody.y, tipBody.z);
            const vsg::dvec3 neckFull(tipBody.x - 0.20, tipBody.y, tipBody.z);
            const vsg::dvec3 ringFull(tipBody.x - 0.14, tipBody.y, tipBody.z);
            const vsg::dvec3 strutRootBody(tipBody.x - 1.62, tipBody.y - sideSign * 0.66, tipBody.z + 0.34);
            const vsg::dvec3 strutTopFull(tipBody.x - 1.18, tipBody.y - sideSign * 0.04, tipBody.z + 0.03);

            const auto lerpBody = [&](const vsg::dvec3& dst) noexcept {
                return bayBody + (dst - bayBody) * ext01;
            };
            const vsg::dvec3 pBay = recOrig + bodyToEcef(rSt, bayBody);
            const vsg::dvec3 pElbow = recOrig + bodyToEcef(rSt, lerpBody(elbowFull));
            const vsg::dvec3 pStrutRoot = recOrig + bodyToEcef(rSt, strutRootBody);
            const vsg::dvec3 pStrutTop = recOrig + bodyToEcef(rSt, strutRootBody + (strutTopFull - strutRootBody) * ext01);

            pushCylinder(pBay, pElbow, 0.044, 0.040, 8, probeDarkMetal, probeParams, 0.0f, 0.45f);
            pushCylinder(pStrutRoot, pStrutTop, 0.018, 0.015, 6, darkGunmetalRec,
                         vsg::vec4(9.0f, 0.0f, 0.48f, 0.6f), 0.1f, 0.4f);

            if (damaged) {
                // Sheared/bent probe mast after a high-speed basket rim strike: nozzle broken off!
                const vsg::dvec3 bentTipBody = lerpBody(elbowFull) + vsg::dvec3(0.36, sideSign * 0.14, 0.08);
                const vsg::dvec3 pBent = recOrig + bodyToEcef(rSt, bentTipBody);
                pushCylinder(pElbow, pBent, 0.038, 0.032, 8, darkGunmetalRec, probeParams, 0.45f, 0.78f);
            } else {
                const vsg::dvec3 pNeck = recOrig + bodyToEcef(rSt, lerpBody(neckFull));
                const vsg::dvec3 pRing = recOrig + bodyToEcef(rSt, lerpBody(ringFull));
                const vsg::dvec3 pTip = recOrig + bodyToEcef(rSt, lerpBody(tipBody));
                pushCylinder(pElbow, pNeck, 0.040, 0.036, 8, probeDarkMetal, probeParams, 0.45f, 0.85f);
                pushCylinder(pNeck, pRing, 0.038, 0.038, 8, probeIndex,
                             vsg::vec4(9.0f, 0.0f, 0.14f, 0.08f), 0.85f, 0.92f);
                pushCylinder(pRing, pTip, 0.036, 0.024, 8, brushedSteelRec,
                             vsg::vec4(9.0f, 0.0f, 0.74f, 0.18f), 0.92f, 1.0f);
            }
            continue;
        }

        vsg::dvec3 portBody, normalBody;
        if (lookupBoomReceptacleBodyM(vehicleTypes_[rs], portBody, normalBody)) {
            // Compact, sleek UARRSI slipway bezel aligned strictly tangent to the exact .glb-raycasted
            // curved skin height & outward surface normal, with a flush skirt tucked -3.0 cm into the
            // wing/fuselage hull (ZERO floating mushroom table, ZERO protruding stem!).
            const vsg::dvec3 pPort = recOrig + bodyToEcef(rSt, portBody);
            const vsg::dvec3 rFwd = vsg::normalize(bodyToEcef(rSt, vsg::dvec3(1.0, 0.0, 0.0)));
            const vsg::dvec3 surfN = vsg::normalize(bodyToEcef(rSt, normalBody));
            vsg::dvec3 surfFwd = rFwd - surfN * vsg::dot(rFwd, surfN);
            surfFwd = (vsg::length(surfFwd) > 1e-4) ? vsg::normalize(surfFwd) : rFwd;
            const vsg::dvec3 surfRight = vsg::normalize(vsg::cross(surfFwd, surfN));

            const double halfL = 0.27;
            const double halfW = 0.065 + 0.060 * ext01; // 0.25 m max width when door open
            const vsg::dvec3 pTop = pPort + surfN * 0.009;
            const vsg::dvec3 pBot = pPort - surfN * 0.030;
            const vsg::vec4 bezelParams(9.0f, 0.0f, 0.28f, 0.6f);

            const vsg::dvec3 t0 = pTop - surfFwd * halfL - surfRight * halfW;
            const vsg::dvec3 t1 = pTop - surfFwd * halfL + surfRight * halfW;
            const vsg::dvec3 t2 = pTop + surfFwd * halfL + surfRight * (halfW * 0.88);
            const vsg::dvec3 t3 = pTop + surfFwd * halfL - surfRight * (halfW * 0.88);
            const vsg::dvec3 b0 = pBot - surfFwd * (halfL + 0.015) - surfRight * (halfW + 0.015);
            const vsg::dvec3 b1 = pBot - surfFwd * (halfL + 0.015) + surfRight * (halfW + 0.015);
            const vsg::dvec3 b2 = pBot + surfFwd * (halfL + 0.015) + surfRight * (halfW * 0.88 + 0.015);
            const vsg::dvec3 b3 = pBot + surfFwd * (halfL + 0.015) - surfRight * (halfW * 0.88 + 0.015);

            // Flush top slipway plate
            pushQuad(t0, 0.0f, surfN, -1.0f, t1, 0.0f, surfN, 1.0f,
                     t2, 1.0f, surfN,  1.0f, t3, 1.0f, surfN, -1.0f,
                     slipwayFrame, bezelParams);
            // Flush chamfered perimeter skirt tucked down into the wing/fuselage skin (zero air gap!)
            const vsg::dvec3 tRing[4] = {t0, t1, t2, t3};
            const vsg::dvec3 bRing[4] = {b0, b1, b2, b3};
            const vsg::dvec3 sNorm[4] = {-surfFwd, surfRight, surfFwd, -surfRight};
            for (int e = 0; e < 4; ++e) {
                const int ne = (e + 1) & 3;
                pushQuad(bRing[e], 0.0f, sNorm[e], -1.0f, bRing[ne], 1.0f, sNorm[e], 1.0f,
                         tRing[ne], 1.0f, sNorm[e], 1.0f, tRing[e], 0.0f, sNorm[e], -1.0f,
                         darkGunmetalRec, bezelParams);
            }
            // Thin flush white guide stripes painted directly onto the slipway face (flat quads, not chunky pipes)
            for (const double side : {-1.0, 1.0}) {
                const double wA = side * (halfW * 0.80);
                const double wB = side * (halfW * 0.68);
                const double sw = 0.010;
                const vsg::dvec3 mBase = pTop + surfN * 0.0025;
                pushQuad(mBase - surfFwd * 0.23 + surfRight * (wA - sw), 0.0f, surfN, -1.0f,
                         mBase - surfFwd * 0.23 + surfRight * (wA + sw), 0.0f, surfN,  1.0f,
                         mBase + surfFwd * 0.23 + surfRight * (wB + sw), 1.0f, surfN,  1.0f,
                         mBase + surfFwd * 0.23 + surfRight * (wB - sw), 1.0f, surfN, -1.0f,
                         slipwayMark, vsg::vec4(9.0f, 0.0f, 0.14f, 0.5f));
            }
            // Flush dark-recessed UARRSI latch bore collar (only 12 mm tall rim flush on plate, zero stem below!)
            if (ext01 > 0.35) {
                const double boreR = 0.082 * ext01;
                pushCylinder(pTop, pTop + surfN * 0.012, boreR, boreR * 0.92, 12, darkGunmetalRec,
                             vsg::vec4(9.0f, 0.0f, 0.55f, 0.10f), 0.0f, 1.0f);
                const vsg::dvec3 boreCtr = pTop + surfN * 0.004;
                for (int si = 0; si < 10; ++si) {
                    const double a0 = 2.0 * kPi * static_cast<double>(si) / 10.0;
                    const double a1 = 2.0 * kPi * static_cast<double>(si + 1) / 10.0;
                    const vsg::dvec3 p0 = boreCtr + (surfFwd * std::cos(a0) + surfRight * std::sin(a0)) * (boreR * 0.84);
                    const vsg::dvec3 p1 = boreCtr + (surfFwd * std::cos(a1) + surfRight * std::sin(a1)) * (boreR * 0.84);
                    pushTri(boreCtr, 0.0f, surfN, 0.0f, p0, 1.0f, surfN, -1.0f, p1, 1.0f, surfN, 1.0f,
                            bayDark, vsg::vec4(9.0f, 0.0f, 0.10f, 0.10f));
                }
            }
        }
    }
}

void TacticalVolumes::update(std::uint32_t overlayMask,
                             const ipc::TacticalOverlayFrameV1* frame,
                             Span<const sim::VehicleState> states,
                             const std::vector<unsigned char>& alive,
                             const std::vector<Side>& sides,
                             int selectedSlot,
                             const vsg::dmat4& projection,
                             const vsg::dvec3& eyeEcef,
                             std::uint32_t screenWidth,
                             std::uint32_t screenHeight,
                             float daylight,
                             double simTime,
                             double wallTime,
                             const vsg::dvec3& sunDirEcef,
                             double cloudBaseM,
                             const vsg::dvec3& camFwdEcef,
                             bool tacviewMode) {
    lastVertexCount_ = 0u;
    bool hasRefuelHardware = frame && !frame->refuels.empty();
    if (!hasRefuelHardware && frame) {
        for (const auto& pr : frame->propulsion) {
            if (pr.refuelProbePos255 > 2u) { hasRefuelHardware = true; break; }
        }
    }
    if (!built_ || !frame || (overlayMask == 0u && !hasRefuelHardware)) {
        if (switch_) switch_->setAllChildren(false);
        if (refuelDraw_) { refuelDraw_->firstVertex = 0u; refuelDraw_->vertexCount = 0u; }
        if (draw_) { draw_->firstVertex = 0u; draw_->vertexCount = 0u; }
        return;
    }

    eyeEcef_ = eyeEcef;
    const double fwdLen = vsg::length(camFwdEcef);
    hasCamFwd_ = fwdLen > 1e-6;
    camFwdEcef_ = hasCamFwd_ ? (camFwdEcef / fwdLen) : vsg::dvec3(0.0, 0.0, 0.0);
    cursor_ = 0u;

    // 1. Opaque hardware reverse-Z pass: physical 3-D aerial refueling booms, drogues & extended
    //    receiver probes/UARRSI doors always draw directly from simulation state (even when overlays are OFF).
    if (hasRefuelHardware) emitRefuels(*frame, states, alive, simTime, wallTime);
    const std::uint32_t refuelVertexCount = cursor_;

    // 2. Translucent tactical overlay pass (Styles 0..8).
    if (overlayMask != 0u && selectedSlot >= 0) {
        if (overlayMask & kMaskSwaths)  emitSwaths(*frame, selectedSlot);
        if (overlayMask & kMaskRadar)   emitRadars(*frame, states, alive, sides, selectedSlot);
        if (overlayMask & kMaskJammer)  emitJammers(*frame, states, alive, sides, selectedSlot);
        if (overlayMask & kMaskEsm)     emitEsm(*frame, sides, selectedSlot);
        if (overlayMask & kMaskWeapons) emitWeapons(*frame, states, alive, selectedSlot);
        if (overlayMask & kMaskLinks)   emitLinks(*frame, sides, selectedSlot);
    }

    lastVertexCount_ = cursor_;
    if (cursor_ == 0u) {
        if (switch_) switch_->setAllChildren(false);
        if (refuelDraw_) { refuelDraw_->firstVertex = 0u; refuelDraw_->vertexCount = 0u; }
        if (draw_) { draw_->firstVertex = 0u; draw_->vertexCount = 0u; }
        return;
    }

    if (transform_) transform_->matrix = vsg::translate(eyeEcef);
    const float p22 = static_cast<float>(projection[2][2]);
    const float p32 = static_cast<float>(projection[3][2]);
    const float invW = 1.0f / static_cast<float>(std::max<std::uint32_t>(screenWidth, 1u));
    const float invH = 1.0f / static_cast<float>(std::max<std::uint32_t>(screenHeight, 1u));
    vsg::dvec3 eyeEast(1.0, 0.0, 0.0), eyeNorth(0.0, 1.0, 0.0), eyeUp(0.0, 0.0, 1.0);
    double camAltM = 0.0;
    if (vsg::length2(eyeEcef) > 1.0) {
        localEnu(eyeEcef, eyeEast, eyeNorth, eyeUp);
        // Fast accurate WGS-84 geodetic altitude above ellipsoid (< 1 m error globally)
        constexpr double kA = 6378137.0;
        constexpr double kB = 6356752.314245;
        const double pxy = std::hypot(eyeEcef.x, eyeEcef.y);
        const double r = std::hypot(pxy, eyeEcef.z);
        const double sinLat = (r > 1.0) ? (eyeEcef.z / r) : 0.0;
        const double cosLat = (r > 1.0) ? (pxy / r) : 1.0;
        const double rSurf = (kA * kB) / std::hypot(kB * cosLat, kA * sinLat);
        camAltM = r - rSurf;
    }

    // Sculptural 3/4 directional key light aligned with scene sun azimuth (clamped to ~33 deg elevation
    // so opposite vertical side walls always get unmistakable bright-side vs. dark-side contrast).
    vsg::dvec3 keyLight = vsg::normalize((-eyeEast * 0.60 - eyeNorth * 0.58) + eyeUp * 0.55);
    const double sunLen = vsg::length(sunDirEcef);
    if (sunLen > 0.1) {
        const vsg::dvec3 sUnit = sunDirEcef / sunLen;
        const double sunElev = vsg::dot(sUnit, eyeUp);
        const vsg::dvec3 sHoriz = sUnit - eyeUp * sunElev;
        const double hLen = vsg::length(sHoriz);
        if (sunElev > -0.05 && hLen > 0.12) {
            keyLight = vsg::normalize((sHoriz / hLen) * 0.84 + eyeUp * 0.54);
        }
    }

    frameUbo_->set(0, vsg::vec4(p22, p32, invW, invH));
    frameUbo_->set(1, vsg::vec4(static_cast<float>(std::fmod(std::max(simTime, 0.0), 600.0)),
                                static_cast<float>(std::fmod(std::max(wallTime, 0.0), 600.0)),
                                std::clamp(daylight, 0.1f, 1.0f),
                                static_cast<float>(std::clamp(cloudBaseM, 400.0, 8000.0))));
    frameUbo_->set(2, vsg::vec4(static_cast<float>(eyeUp.x), static_cast<float>(eyeUp.y), static_cast<float>(eyeUp.z),
                                static_cast<float>(camAltM)));
    frameUbo_->set(3, vsg::vec4(static_cast<float>(keyLight.x), static_cast<float>(keyLight.y), static_cast<float>(keyLight.z),
                                tacviewMode ? 1.0f : 0.0f));
    frameUbo_->dirty();
    // Hash active vertex slice (2 vec4 per vertex = 32 B) to skip full 4 MB staging PCIe upload when unchanged.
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

    if (refuelDraw_) {
        refuelDraw_->firstVertex = 0u;
        refuelDraw_->vertexCount = refuelVertexCount;
    }
    if (draw_) {
        draw_->firstVertex = refuelVertexCount;
        draw_->vertexCount = cursor_ - refuelVertexCount;
    }
    if (switch_) switch_->setAllChildren(true);
}

} // namespace fsim::world
