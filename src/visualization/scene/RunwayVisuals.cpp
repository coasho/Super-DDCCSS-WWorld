#include "visualization/scene/RunwayVisuals.h"

#include "foundation/core/Log.h"
#include "visualization/scene/Clouds.h"
#include "visualization/scene/Sky.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

namespace fsim::world {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

vsg::ref_ptr<vsg::StateGroup> makePipelineState(vsg::ShaderStages stages,
                                                vsg::ref_ptr<vsg::PipelineLayout> layout,
                                                vsg::ref_ptr<vsg::DescriptorSet> descSet,
                                                bool blendVerge,
                                                float depthBiasConst,
                                                float depthBiasSlope) {
    vsg::VertexInputState::Bindings vBindings{
        VkVertexInputBindingDescription{0, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{1, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{2, sizeof(vsg::vec4), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{3, sizeof(vsg::vec4), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{4, sizeof(vsg::vec4), VK_VERTEX_INPUT_RATE_VERTEX},
        VkVertexInputBindingDescription{5, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX}};
    vsg::VertexInputState::Attributes vAttribs{
        VkVertexInputAttributeDescription{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
        VkVertexInputAttributeDescription{1, 1, VK_FORMAT_R32G32B32_SFLOAT, 0},
        VkVertexInputAttributeDescription{2, 2, VK_FORMAT_R32G32B32A32_SFLOAT, 0},
        VkVertexInputAttributeDescription{3, 3, VK_FORMAT_R32G32B32A32_SFLOAT, 0},
        VkVertexInputAttributeDescription{4, 4, VK_FORMAT_R32G32B32A32_SFLOAT, 0},
        VkVertexInputAttributeDescription{5, 5, VK_FORMAT_R32G32B32_SFLOAT, 0}};

    auto raster = vsg::RasterizationState::create();
    raster->cullMode = VK_CULL_MODE_NONE;
    raster->depthBiasEnable = VK_TRUE;
    raster->depthBiasConstantFactor = depthBiasConst;
    raster->depthBiasSlopeFactor = depthBiasSlope;

    auto depth = vsg::DepthStencilState::create();
    depth->depthTestEnable = VK_TRUE;
    depth->depthWriteEnable = blendVerge ? VK_FALSE : VK_TRUE;
    depth->depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL; // VSG reverse-Z depth buffer

    auto blend = vsg::ColorBlendState::create();
    VkPipelineColorBlendAttachmentState att{};
    att.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                         VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    if (blendVerge) {
        att.blendEnable = VK_TRUE;
        att.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
        att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        att.colorBlendOp = VK_BLEND_OP_ADD;
        att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
        att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        att.alphaBlendOp = VK_BLEND_OP_ADD;
    } else {
        att.blendEnable = VK_FALSE;
    }
    blend->attachments = {att};

    vsg::GraphicsPipelineStates states{
        vsg::VertexInputState::create(vBindings, vAttribs),
        vsg::InputAssemblyState::create(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST),
        raster,
        vsg::MultisampleState::create(),
        blend,
        depth};

    auto pipeline = vsg::GraphicsPipeline::create(layout, stages, states);
    auto sg = vsg::StateGroup::create();
    sg->add(vsg::BindGraphicsPipeline::create(pipeline));
    sg->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, descSet));
    sg->add(vsg::BindViewDescriptorSets::create(VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 1));
    return sg;
}

} // namespace

std::array<bool, 4> RunwayVisuals::evalPapiLights(double approachElevationDeg) noexcept {
    // ICAO Annex 14 §5.3.5.24 / FAA AC 150/5340-30J standard 3.0 deg PAPI transition angles (inner -> outer):
    // Box 0 = 3 deg 30' (3.50 deg), Box 1 = 3 deg 10' (3.167 deg),
    // Box 2 = 2 deg 50' (2.833 deg), Box 3 = 2 deg 30' (2.50 deg).
    static constexpr double kAnglesDeg[4] = {3.50, 3.0 + 1.0 / 6.0, 3.0 - 1.0 / 6.0, 2.50};
    return {
        approachElevationDeg > kAnglesDeg[0],
        approachElevationDeg > kAnglesDeg[1],
        approachElevationDeg > kAnglesDeg[2],
        approachElevationDeg > kAnglesDeg[3],
    };
}

std::uint32_t RunwayVisuals::packRunwayIdent(const std::string& ident) noexcept {
    std::uint32_t d0 = 15u, d1 = 15u, lt = 15u;
    std::vector<std::uint32_t> digits;
    for (char ch : ident) {
        const unsigned char uc = static_cast<unsigned char>(ch);
        if (std::isdigit(uc)) {
            digits.push_back(static_cast<std::uint32_t>(uc - '0'));
        } else {
            const char up = static_cast<char>(std::toupper(uc));
            if (up == 'L') lt = 10u;
            else if (up == 'C') lt = 11u;
            else if (up == 'R') lt = 12u;
        }
    }
    if (digits.size() >= 2) {
        d0 = digits[0];
        d1 = digits[1];
    } else if (digits.size() == 1) {
        d0 = 0u;
        d1 = digits[0];
    }
    return (d0 & 15u) | ((d1 & 15u) << 4) | ((lt & 15u) << 8);
}

RunwayVisuals::MeshBuildStats RunwayVisuals::appendRunwayMesh(
    const core::RunwaySpec& r,
    const vsg::EllipsoidModel& ellipsoid,
    const vsg::dvec3& anchorEcef,
    std::vector<vsg::vec3>& positions,
    std::vector<vsg::vec3>& normals,
    std::vector<vsg::vec4>& geoms,
    std::vector<vsg::vec4>& specs,
    std::vector<vsg::vec4>& marks,
    std::vector<std::uint32_t>& opaqueIdx,
    std::vector<std::uint32_t>& vergeIdx,
    std::vector<vsg::vec3>* outFwds) {

    MeshBuildStats stats{};
    const double L = std::max(r.lengthM, 100.0);
    const double halfW = 0.5 * static_cast<double>(r.widthM);
    const double shoulderW = r.paved ? std::clamp(0.18 * static_cast<double>(r.widthM), 4.5, 9.5) : 3.5;
    const double overrunM = r.paved ? 55.0 : 20.0;
    const double vergeOutLat = 8.0;
    const double vergeOutLon = 10.0;

    // Deterministic sub-centimetre vertical stacking for crossing runways at the same airport:
    // layerOrder 0 = primary runway at exact physics elevation (0.000 m), secondary runways -0.003 m per step
    // (still ~0.27 m above the gently recessed coarse Earth tile, zero crossing Z-fight, exact tire contact).
    const double layerLiftM = -0.003 * static_cast<double>(std::min<std::uint32_t>(r.layerOrder, 6u));
    const float packedLe = static_cast<float>(packRunwayIdent(r.leIdent));
    const float packedHe = static_cast<float>(packRunwayIdent(r.heIdent));
    const float flags = static_cast<float>((r.lighted ? 1 : 0) | (r.paved ? 2 : 0));
    const vsg::vec4 specVec(static_cast<float>(static_cast<int>(r.surface)), r.leDisplacedM, r.heDisplacedM,
                            static_cast<float>(shoulderW));

    const double rightNorth = -r.dirEast;
    const double rightEast = r.dirNorth;

    // Exact unit ECEF runway forward vector (LE -> HE) for directional threshold/end/centerline/PAPI optics.
    const vsg::dvec3 leEcef = ellipsoid.convertLatLongAltitudeToECEF(
        vsg::dvec3(r.leLatRad * kRadToDeg, r.leLonRad * kRadToDeg, static_cast<double>(r.leElevM)));
    const double heLatRad = r.leLatRad + (L * r.dirNorth) / r.mPerRadLat;
    const double heLonRad = r.leLonRad + (L * r.dirEast) / r.mPerRadLon;
    const vsg::dvec3 heEcef = ellipsoid.convertLatLongAltitudeToECEF(
        vsg::dvec3(heLatRad * kRadToDeg, heLonRad * kRadToDeg, static_cast<double>(r.heElevM)));
    const vsg::dvec3 fwdEcefD = vsg::length2(heEcef - leEcef) > 1.0 ? vsg::normalize(heEcef - leEcef) : vsg::dvec3(1.0, 0.0, 0.0);
    const vsg::vec3 fwdEcef(static_cast<float>(fwdEcefD.x), static_cast<float>(fwdEcefD.y), static_cast<float>(fwdEcefD.z));

    const auto& catalog = core::RunwayCatalog::global();
    auto emitPoint = [&](double alongM, double acrossM, double dropM, float alpha) -> std::uint32_t {
        const double dNorth = alongM * r.dirNorth + acrossM * rightNorth;
        const double dEast = alongM * r.dirEast + acrossM * rightEast;
        const double latRad = r.leLatRad + dNorth / r.mPerRadLat;
        const double lonRad = r.leLonRad + dEast / r.mPerRadLon;
        const double s = std::clamp(alongM / L, 0.0, 1.0);
        const double hLin = static_cast<double>(r.leElevM) + static_cast<double>(r.heElevM - r.leElevM) * s;
        // Sample the exact shared RunwayCatalog surface so intersecting / close-parallel runways
        // match physics TerrainTiles height to sub-millimetre accuracy everywhere!
        const double hPhys = catalog.flattenHeightM(latRad, lonRad, hLin, false);
        const double hM = hPhys + layerLiftM - dropM;
        const vsg::dvec3 ecef = ellipsoid.convertLatLongAltitudeToECEF(
            vsg::dvec3(latRad * kRadToDeg, lonRad * kRadToDeg, hM));
        const vsg::dvec3 rel = ecef - anchorEcef;
        const vsg::dvec3 up = vsg::normalize(ecef);

        const std::uint32_t vi = static_cast<std::uint32_t>(positions.size());
        positions.emplace_back(static_cast<float>(rel.x), static_cast<float>(rel.y), static_cast<float>(rel.z));
        normals.emplace_back(static_cast<float>(up.x), static_cast<float>(up.y), static_cast<float>(up.z));
        geoms.emplace_back(static_cast<float>(alongM), static_cast<float>(acrossM), static_cast<float>(L),
                           static_cast<float>(halfW));
        specs.push_back(specVec);
        marks.emplace_back(packedLe, packedHe, flags, alpha);
        if (outFwds) outFwds->push_back(fwdEcef);
        return vi;
    };

    // 1. Opaque high-resolution runway pavement + blast pad + paved shoulder grid
    // Longitudinal slices <= 25 m -> WGS-84 chord sag < 0.05 mm!
    const double startX = -overrunM;
    const double endX = L + overrunM;
    const int nSegX = std::clamp(static_cast<int>(std::ceil((endX - startX) / 25.0)), 16, 220);
    stats.maxChordSagM = ((endX - startX) / nSegX) * ((endX - startX) / nSegX) / (8.0 * 6371008.8);

    const double outerPave = halfW + shoulderW;
    const double yCols[5] = {-outerPave, -halfW, 0.0, halfW, outerPave};
    constexpr int kCols = 5;

    const std::uint32_t baseOpaque = static_cast<std::uint32_t>(positions.size());
    for (int ix = 0; ix <= nSegX; ++ix) {
        const double x = startX + (endX - startX) * (static_cast<double>(ix) / static_cast<double>(nSegX));
        for (int iy = 0; iy < kCols; ++iy) {
            emitPoint(x, yCols[iy], 0.0, 1.0f);
        }
    }
    const std::size_t opaqueBefore = opaqueIdx.size();
    for (int ix = 0; ix < nSegX; ++ix) {
        for (int iy = 0; iy < kCols - 1; ++iy) {
            const std::uint32_t a = baseOpaque + static_cast<std::uint32_t>(ix * kCols + iy);
            const std::uint32_t b = a + 1u;
            const std::uint32_t c = a + static_cast<std::uint32_t>(kCols);
            const std::uint32_t d = c + 1u;
            opaqueIdx.push_back(a);
            opaqueIdx.push_back(c);
            opaqueIdx.push_back(b);
            opaqueIdx.push_back(b);
            opaqueIdx.push_back(c);
            opaqueIdx.push_back(d);
        }
    }
    // 1b. Optical 4-unit PAPI (Precision Approach Path Indicator, ICAO Annex 14 §5.3.5.24)
    //     on the pilot's LEFT side beside each aiming point for lighted paved runways >= 900 m.
    if (r.lighted && r.paved && L >= 900.0) {
        static constexpr float kPapiAnglesDeg[4] = {3.50f, 3.1666667f, 2.8333333f, 2.50f};
        const double aimDist = (L >= 1100.0) ? 305.0 : 185.0;
        const float papiFlags = static_cast<float>((r.lighted ? 1 : 0) | (r.paved ? 2 : 0) | 4);
        for (int end = 0; end < 2; ++end) {
            const float approachSign = (end == 0) ? +1.0f : -1.0f;
            const double alongPapi = (end == 0) ? (r.leDisplacedM + aimDist) : (L - r.heDisplacedM - aimDist);
            if (alongPapi < 80.0 || alongPapi > L - 80.0) continue;
            // Pilot's left side: -acrossM when approaching LE (+1), +acrossM when approaching HE (-1)
            const double leftSign = (end == 0) ? -1.0 : +1.0;
            for (int u = 0; u < 4; ++u) {
                const double acrossCenter = leftSign * (halfW + 15.0 + static_cast<double>(u) * 9.0);
                const double dNorth = alongPapi * r.dirNorth + acrossCenter * rightNorth;
                const double dEast = alongPapi * r.dirEast + acrossCenter * rightEast;
                const double latRad = r.leLatRad + dNorth / r.mPerRadLat;
                const double lonRad = r.leLonRad + dEast / r.mPerRadLon;
                const double sFrac = std::clamp(alongPapi / L, 0.0, 1.0);
                const double hLin = static_cast<double>(r.leElevM) + static_cast<double>(r.heElevM - r.leElevM) * sFrac;
                const double hBase = catalog.flattenHeightM(latRad, lonRad, hLin, false) + layerLiftM + 0.65;
                const vsg::dvec3 centerEcef = ellipsoid.convertLatLongAltitudeToECEF(
                    vsg::dvec3(latRad * kRadToDeg, lonRad * kRadToDeg, hBase));
                const vsg::dvec3 upE = vsg::normalize(centerEcef);
                const vsg::dvec3 rightE = vsg::normalize(vsg::cross(fwdEcefD * static_cast<double>(approachSign), upE));
                const vsg::dvec3 relC = centerEcef - anchorEcef;
                constexpr double kHalfW = 1.05, kHalfH = 0.62;
                const vsg::dvec3 corners[4] = {
                    relC - rightE * kHalfW - upE * kHalfH,
                    relC + rightE * kHalfW - upE * kHalfH,
                    relC + rightE * kHalfW + upE * kHalfH,
                    relC - rightE * kHalfW + upE * kHalfH,
                };
                static constexpr float kUv[4][2] = {{-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}};
                const std::uint32_t base = static_cast<std::uint32_t>(positions.size());
                for (int c = 0; c < 4; ++c) {
                    positions.emplace_back(static_cast<float>(corners[c].x), static_cast<float>(corners[c].y), static_cast<float>(corners[c].z));
                    normals.emplace_back(static_cast<float>(upE.x), static_cast<float>(upE.y), static_cast<float>(upE.z));
                    geoms.emplace_back(kUv[c][0], kUv[c][1], kPapiAnglesDeg[u], approachSign);
                    specs.push_back(specVec);
                    marks.emplace_back(packedLe, packedHe, papiFlags, 1.0f);
                    if (outFwds) outFwds->push_back(fwdEcef);
                }
                opaqueIdx.push_back(base + 0u); opaqueIdx.push_back(base + 1u); opaqueIdx.push_back(base + 2u);
                opaqueIdx.push_back(base + 0u); opaqueIdx.push_back(base + 2u); opaqueIdx.push_back(base + 3u);

                // Alpha-blended optical PSF diffraction & rain-glare halo centered on the exact same PAPI lamp
                constexpr double kHaloW = 3.2, kHaloH = 2.2;
                const float papiHaloFlags = static_cast<float>((r.lighted ? 1 : 0) | (r.paved ? 2 : 0) | 8);
                const vsg::dvec3 haloC = relC - fwdEcefD * (static_cast<double>(approachSign) * 0.15);
                const vsg::dvec3 hCorners[4] = {
                    haloC - rightE * kHaloW - upE * kHaloH,
                    haloC + rightE * kHaloW - upE * kHaloH,
                    haloC + rightE * kHaloW + upE * kHaloH,
                    haloC - rightE * kHaloW + upE * kHaloH,
                };
                const std::uint32_t hBaseIdx = static_cast<std::uint32_t>(positions.size());
                for (int c = 0; c < 4; ++c) {
                    positions.emplace_back(static_cast<float>(hCorners[c].x), static_cast<float>(hCorners[c].y), static_cast<float>(hCorners[c].z));
                    normals.emplace_back(static_cast<float>(upE.x), static_cast<float>(upE.y), static_cast<float>(upE.z));
                    geoms.emplace_back(kUv[c][0], kUv[c][1], kPapiAnglesDeg[u], approachSign);
                    specs.push_back(specVec);
                    marks.emplace_back(packedLe, packedHe, papiHaloFlags, 1.0f);
                    if (outFwds) outFwds->push_back(fwdEcef);
                }
                vergeIdx.push_back(hBaseIdx + 0u); vergeIdx.push_back(hBaseIdx + 1u); vergeIdx.push_back(hBaseIdx + 2u);
                vergeIdx.push_back(hBaseIdx + 0u); vergeIdx.push_back(hBaseIdx + 2u); vergeIdx.push_back(hBaseIdx + 3u);
            }
        }
    }
    stats.opaqueVertices = static_cast<std::uint32_t>(positions.size()) - baseOpaque;
    stats.opaqueIndices = static_cast<std::uint32_t>(opaqueIdx.size() - opaqueBefore);

    // 2. Alpha-feathered outer graded verge skirt (seals the gentle 0.28 m coarse Earth-tile recess seamlessly
    // while sitting 2.5 cm below the pavement edge so crossing runways cleanly depth-reject overlapping verges!)
    const std::size_t vergeBefore = vergeIdx.size();
    const double outerVergeY = outerPave + vergeOutLat;
    const double outerVergeX0 = startX - vergeOutLon;
    const double outerVergeX1 = endX + vergeOutLon;
    constexpr double kSkirtInnerDropM = 0.025;
    constexpr double kSkirtDropM = 0.24;

    // Left and right longitudinal skirts
    for (double side : {-1.0, 1.0}) {
        const std::uint32_t base = static_cast<std::uint32_t>(positions.size());
        const int nSide = std::max(8, nSegX / 2);
        for (int ix = 0; ix <= nSide; ++ix) {
            const double t = static_cast<double>(ix) / static_cast<double>(nSide);
            const double xIn = startX + (endX - startX) * t;
            const double xOut = outerVergeX0 + (outerVergeX1 - outerVergeX0) * t;
            emitPoint(xIn, side * outerPave, kSkirtInnerDropM, 1.0f);
            emitPoint(xOut, side * outerVergeY, kSkirtDropM, 0.0f);
        }
        for (int ix = 0; ix < nSide; ++ix) {
            const std::uint32_t a = base + static_cast<std::uint32_t>(ix * 2);
            const std::uint32_t b = a + 1u;
            const std::uint32_t c = a + 2u;
            const std::uint32_t d = a + 3u;
            vergeIdx.push_back(a);
            vergeIdx.push_back(c);
            vergeIdx.push_back(b);
            vergeIdx.push_back(b);
            vergeIdx.push_back(c);
            vergeIdx.push_back(d);
        }
    }
    // Fore and aft end-cap skirts
    for (int end = 0; end < 2; ++end) {
        const double xIn = (end == 0) ? startX : endX;
        const double xOut = (end == 0) ? outerVergeX0 : outerVergeX1;
        const std::uint32_t base = static_cast<std::uint32_t>(positions.size());
        constexpr int nEnd = 4;
        for (int iy = 0; iy <= nEnd; ++iy) {
            const double t = -1.0 + 2.0 * (static_cast<double>(iy) / static_cast<double>(nEnd));
            emitPoint(xIn, t * outerPave, kSkirtInnerDropM, 1.0f);
            emitPoint(xOut, t * outerVergeY, kSkirtDropM, 0.0f);
        }
        for (int iy = 0; iy < nEnd; ++iy) {
            const std::uint32_t a = base + static_cast<std::uint32_t>(iy * 2);
            const std::uint32_t b = a + 1u;
            const std::uint32_t c = a + 2u;
            const std::uint32_t d = a + 3u;
            vergeIdx.push_back(a);
            vergeIdx.push_back(c);
            vergeIdx.push_back(b);
            vergeIdx.push_back(b);
            vergeIdx.push_back(c);
            vergeIdx.push_back(d);
        }
    }
    stats.vergeIndices = static_cast<std::uint32_t>(vergeIdx.size() - vergeBefore);
    return stats;
}

RunwayVisuals::RunwayVisuals(vsg::ref_ptr<const vsg::Options>, const std::filesystem::path& shaderDir,
                             vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid)
    : ellipsoid_(std::move(ellipsoid)) {
    root_ = vsg::Group::create();
    switch_ = vsg::Switch::create();
    anchorXf_ = vsg::MatrixTransform::create();
    root_->addChild(switch_);

    if (shaderDir.empty() || !ellipsoid_) return;

    auto vert = loadCloudShader(shaderDir, "runway.vert", VK_SHADER_STAGE_VERTEX_BIT);
    auto frag = loadCloudShader(shaderDir, "runway.frag", VK_SHADER_STAGE_FRAGMENT_BIT);
    vsg::ShaderStages stages{vert, frag};
    auto compiler = vsg::ShaderCompiler::create();
    if (!vert || !frag || !compiler->supported() || !compiler->compile(stages)) {
        LOG_WARN("world") << "runway shaders failed to compile; refined runway rendering disabled";
        return;
    }

    const VkShaderStageFlags both = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    vsg::DescriptorSetLayoutBindings bindings{{0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, both, nullptr}};
    auto setLayout = vsg::DescriptorSetLayout::create(bindings);
    auto viewSetLayout = vsg::ViewDescriptorSetLayout::create();
    auto layout = vsg::PipelineLayout::create(
        vsg::DescriptorSetLayouts{setLayout, viewSetLayout},
        vsg::PushConstantRanges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}});

    frameUbo_ = vsg::vec4Array::create(6, vsg::vec4(0.0f, 0.0f, 1.0f, 1.0f));
    frameUbo_->set(4, vsg::vec4(4.0e-6f, 0.0f, 0.0f, 0.0f));
    frameUbo_->set(5, vsg::vec4(1.0f, 0.0f, 0.0f, 0.0f));
    frameUbo_->properties.dataVariance = vsg::DYNAMIC_DATA;
    auto descSet = vsg::DescriptorSet::create(
        setLayout,
        vsg::Descriptors{vsg::DescriptorBuffer::create(frameUbo_, 0, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER)});

    // Pre-allocate dynamic vertex/index buffers once so approaching ANY airport requires zero Vulkan pipeline/node compile!
    positions_ = vsg::vec3Array::create(kMaxVertices, vsg::vec3(0.0f, 0.0f, 0.0f));
    normals_ = vsg::vec3Array::create(kMaxVertices, vsg::vec3(0.0f, 0.0f, 1.0f));
    geoms_ = vsg::vec4Array::create(kMaxVertices, vsg::vec4(0.0f, 0.0f, 1000.0f, 22.5f));
    specs_ = vsg::vec4Array::create(kMaxVertices, vsg::vec4(0.0f, 0.0f, 0.0f, 6.0f));
    marks_ = vsg::vec4Array::create(kMaxVertices, vsg::vec4(0.0f, 0.0f, 0.0f, 1.0f));
    fwds_ = vsg::vec3Array::create(kMaxVertices, vsg::vec3(1.0f, 0.0f, 0.0f));
    opaqueIndices_ = vsg::uintArray::create(kMaxIndices, 0u);
    vergeIndices_ = vsg::uintArray::create(kMaxIndices / 2u, 0u);

    positions_->properties.dataVariance = vsg::DYNAMIC_DATA;
    normals_->properties.dataVariance = vsg::DYNAMIC_DATA;
    geoms_->properties.dataVariance = vsg::DYNAMIC_DATA;
    specs_->properties.dataVariance = vsg::DYNAMIC_DATA;
    marks_->properties.dataVariance = vsg::DYNAMIC_DATA;
    fwds_->properties.dataVariance = vsg::DYNAMIC_DATA;
    opaqueIndices_->properties.dataVariance = vsg::DYNAMIC_DATA;
    vergeIndices_->properties.dataVariance = vsg::DYNAMIC_DATA;

    vsg::DataList sharedVerts{positions_, normals_, geoms_, specs_, marks_, fwds_};

    opaqueDraw_ = vsg::VertexIndexDraw::create();
    opaqueDraw_->assignArrays(sharedVerts);
    opaqueDraw_->assignIndices(opaqueIndices_);
    opaqueDraw_->indexCount = 0;
    opaqueDraw_->instanceCount = 1;

    vergeDraw_ = vsg::VertexIndexDraw::create();
    vergeDraw_->assignArrays(sharedVerts);
    vergeDraw_->assignIndices(vergeIndices_);
    vergeDraw_->indexCount = 0;
    vergeDraw_->instanceCount = 1;

    // Positive bias in VSG reverse-Z (GREATER_OR_EQUAL) pushes runway slightly closer to camera to eliminate Z-fighting!
    auto opaqueSg = makePipelineState(stages, layout, descSet, false, 2.0f, 1.5f);
    opaqueSg->addChild(opaqueDraw_);
    auto vergeSg = makePipelineState(stages, layout, descSet, true, 1.5f, 1.0f);
    vergeSg->addChild(vergeDraw_);

    anchorXf_->addChild(opaqueSg);
    anchorXf_->addChild(vergeSg);
    switch_->addChild(false, anchorXf_);
    valid_ = true;
}

void RunwayVisuals::rebuildBuffer(const vsg::dvec3& anchorEcef, const std::vector<core::RunwaySpec>& runways) {
    anchorEcef_ = anchorEcef;
    anchorXf_->matrix = vsg::translate(anchorEcef_);

    std::vector<vsg::vec3> pos, norm, fwd;
    std::vector<vsg::vec4> geom, spec, mark;
    std::vector<std::uint32_t> oIdx, vIdx;
    pos.reserve(std::min<std::size_t>(kMaxVertices, runways.size() * 840u));
    norm.reserve(pos.capacity());
    fwd.reserve(pos.capacity());
    geom.reserve(pos.capacity());
    spec.reserve(pos.capacity());
    mark.reserve(pos.capacity());
    oIdx.reserve(runways.size() * 2500u);
    vIdx.reserve(runways.size() * 1200u);

    for (const auto& r : runways) {
        if (pos.size() + 1850u > kMaxVertices || oIdx.size() + 6100u > kMaxIndices ||
            vIdx.size() + 3000u > (kMaxIndices / 2u)) {
            break;
        }
        appendRunwayMesh(r, *ellipsoid_, anchorEcef_, pos, norm, geom, spec, mark, oIdx, vIdx, &fwd);
    }

    const std::size_t nv = std::min<std::size_t>(pos.size(), kMaxVertices);
    const std::size_t noi = std::min<std::size_t>(oIdx.size(), kMaxIndices);
    const std::size_t nvi = std::min<std::size_t>(vIdx.size(), kMaxIndices / 2u);

    if (nv > 0) {
        std::copy_n(pos.data(), nv, positions_->data());
        std::copy_n(norm.data(), nv, normals_->data());
        std::copy_n(geom.data(), nv, geoms_->data());
        std::copy_n(spec.data(), nv, specs_->data());
        std::copy_n(mark.data(), nv, marks_->data());
        std::copy_n(fwd.data(), nv, fwds_->data());
        positions_->dirty();
        normals_->dirty();
        geoms_->dirty();
        specs_->dirty();
        marks_->dirty();
        fwds_->dirty();
    }
    if (noi > 0) {
        std::copy_n(oIdx.data(), noi, opaqueIndices_->data());
        opaqueIndices_->dirty();
    }
    if (nvi > 0) {
        std::copy_n(vIdx.data(), nvi, vergeIndices_->data());
        vergeIndices_->dirty();
    }
    opaqueDraw_->indexCount = static_cast<std::uint32_t>(noi);
    vergeDraw_->indexCount = static_cast<std::uint32_t>(nvi);
    activeTriangles_ = static_cast<std::uint32_t>((noi + nvi) / 3u);
    switch_->children[0].mask = (noi > 0) ? vsg::MASK_ALL : vsg::MASK_OFF;
}

void RunwayVisuals::update(const vsg::dvec3& focusEcef, const vsg::dvec3& eyeEcef,
                           const vsg::dvec3& sunDirEcef, float daylight, float overcast, double simTimeS,
                           double visibilityM, double precipitation, float brightnessScale) {
    if (!valid_ || !ellipsoid_) return;

    const auto& catalog = core::RunwayCatalog::global();
    if (catalog.empty()) {
        if (!activeRunways_.empty()) {
            activeRunways_.clear();
            activeTriangles_ = 0;
            switch_->children[0].mask = vsg::MASK_OFF;
        }
        return;
    }

    // Re-query spatial hash only when focus moved meaningfully (> 2.5 km) or first frame -> near-zero CPU!
    const double moved2 = hasAnchor_ ? vsg::length2(focusEcef - lastQueryEcef_) : 1e30;
    if (moved2 >= kRebuildMoveThresholdM * kRebuildMoveThresholdM) {
        lastQueryEcef_ = focusEcef;
        hasAnchor_ = true;
        const vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(focusEcef);
        if (lla.z > 28000.0) {
            // High orbit / space view: immediately hide runways with zero work.
            activeRunways_.clear();
            activeTriangles_ = 0;
            switch_->children[0].mask = vsg::MASK_OFF;
            return;
        }

        std::vector<core::RunwaySpec> nearby;
        catalog.queryRadius(vsg::radians(lla.x), vsg::radians(lla.y), kActivationRadiusM, nearby);
        // Sort closest/primary runways first so priority runways always fit budget and layer cleanly.
        std::sort(nearby.begin(), nearby.end(), [&](const core::RunwaySpec& a, const core::RunwaySpec& b) {
            if (a.icao == b.icao) return a.layerOrder < b.layerOrder;
            return a.lengthM > b.lengthM;
        });

        activeRunways_ = std::move(nearby);
        if (activeRunways_.empty()) {
            activeTriangles_ = 0;
            switch_->children[0].mask = vsg::MASK_OFF;
            return;
        }
        rebuildBuffer(focusEcef, activeRunways_);
    }

    if (activeRunways_.empty() || opaqueDraw_->indexCount == 0) return;

    const vsg::dvec3 eyeRel = eyeEcef - anchorEcef_;
    const vsg::dvec3 up = vsg::normalize(anchorEcef_);
    const Daylight dl = daylightAt(sunDirEcef, anchorEcef_, overcast, -1.0, visibilityM);
    const vsg::vec3 sunCol = dl.sunColour * dl.sun;
    const float sunVis = std::clamp(daylight, 0.0f, 1.0f);
    const float betaM = static_cast<float>(koschmiederBetaM(visibilityM));
    const float precip = std::isfinite(precipitation) ? static_cast<float>(std::clamp(precipitation, 0.0, 1.0)) : 0.0f;
    const double eyeAltM = std::max(0.0, vsg::length(eyeEcef) - 6371008.8);
    const double rwyAltM = std::max(0.0, vsg::length(anchorEcef_) - 6371008.8);

    frameUbo_->set(0, vsg::vec4(static_cast<float>(sunDirEcef.x), static_cast<float>(sunDirEcef.y),
                                static_cast<float>(sunDirEcef.z), sunVis));
    frameUbo_->set(1, vsg::vec4(static_cast<float>(eyeRel.x), static_cast<float>(eyeRel.y),
                                static_cast<float>(eyeRel.z), static_cast<float>(simTimeS)));
    frameUbo_->set(2, vsg::vec4(static_cast<float>(up.x), static_cast<float>(up.y),
                                static_cast<float>(up.z), 1.0f));
    frameUbo_->set(3, vsg::vec4(sunCol.x, sunCol.y, sunCol.z,
                                dl.sky * 1.15f + dl.ambient * 0.72f));
    const float envDim = std::isfinite(brightnessScale) ? std::clamp(brightnessScale, 0.05f, 2.0f) : 1.0f;
    frameUbo_->set(4, vsg::vec4(betaM, precip, static_cast<float>(eyeAltM), static_cast<float>(rwyAltM)));
    frameUbo_->set(5, vsg::vec4(envDim, 0.0f, 0.0f, 0.0f));
    frameUbo_->dirty();
}

} // namespace fsim::world
