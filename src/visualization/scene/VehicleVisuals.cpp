#include "visualization/scene/VehicleVisuals.h"

#include "foundation/core/Log.h"
#include "visualization/render/Viewer.h"
#include "visualization/vfx/effects/Exhaust.h"
#include "visualization/scene/FlatGeometry.h"
#include "visualization/scene/Frames.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>
#include <unordered_map>

namespace fsim::world {

namespace {

vsg::ref_ptr<vsg::Node> box(vsg::Builder& builder, const vsg::vec3& centre, const vsg::vec3& size, const vsg::vec4& color) {
    vsg::GeometryInfo geom;
    geom.position = centre;
    geom.dx = vsg::vec3(size.x, 0.0f, 0.0f);
    geom.dy = vsg::vec3(0.0f, size.y, 0.0f);
    geom.dz = vsg::vec3(0.0f, 0.0f, size.z);
    geom.color = color;
    vsg::StateInfo state;
    state.lighting = true;
    return builder.createBox(geom, state);
}

vsg::ref_ptr<vsg::Node> cylinder(vsg::Builder& builder, const vsg::vec3& centre, float radius, float height, const vsg::vec4& color) {
    vsg::GeometryInfo geom;
    geom.position = centre;
    geom.dx = vsg::vec3(radius * 2.0f, 0.0f, 0.0f);
    geom.dy = vsg::vec3(0.0f, radius * 2.0f, 0.0f);
    geom.dz = vsg::vec3(0.0f, 0.0f, height);
    geom.color = color;
    vsg::StateInfo state;
    state.lighting = true;
    return builder.createCylinder(geom, state);
}

/// Build factually proportioned procedural 3-D lit meshes for native ground SAM batteries (S-400 / Patriot).
/// Coordinate frame: body axes (+x forward, +y right, +z down from CG).
vsg::ref_ptr<vsg::Node> buildProceduralSurfaceUnit(const std::string& unitName) {
    vsg::Builder builder;
    auto root = vsg::MatrixTransform::create();

    const bool isPatriot = (unitName == "sam_patriot" || unitName == "patriot" || unitName == "mim104");

    // Ground SAM Battery (S-400 Triumf / MIM-104 Patriot):
    // Heavy 8x8 TELAR chassis + 4 elevated canister launch tubes + separate engagement radar vehicle & raised array mast.
    const vsg::vec4 olive = isPatriot ? vsg::vec4(0.42f, 0.44f, 0.34f, 1.0f) : vsg::vec4(0.28f, 0.34f, 0.24f, 1.0f);
    const vsg::vec4 darkChassis(0.15f, 0.17f, 0.15f, 1.0f);
    const vsg::vec4 tubeColor = isPatriot ? vsg::vec4(0.48f, 0.50f, 0.40f, 1.0f) : vsg::vec4(0.34f, 0.40f, 0.30f, 1.0f);
    const vsg::vec4 radarFace(0.62f, 0.58f, 0.48f, 1.0f);
    const vsg::vec4 tireBlack(0.07f, 0.07f, 0.08f, 1.0f);

    // 1. TELAR / Launcher vehicle on port side (y = -3.8 m)
    root->addChild(box(builder, vsg::vec3(0.0f, -3.8f, 1.4f), vsg::vec3(12.5f, 3.1f, 1.5f), olive));
    root->addChild(box(builder, vsg::vec3(4.6f, -3.8f, -0.2f), vsg::vec3(3.0f, 2.9f, 2.0f), olive));
    for (int wx = 0; wx < 4; ++wx) {
        const float xw = -4.2f + static_cast<float>(wx) * 2.8f;
        root->addChild(box(builder, vsg::vec3(xw, -5.4f, 2.4f), vsg::vec3(1.3f, 0.55f, 1.3f), tireBlack));
        root->addChild(box(builder, vsg::vec3(xw, -2.2f, 2.4f), vsg::vec3(1.3f, 0.55f, 1.3f), tireBlack));
    }
    // 4 elevated SAM missile canisters (vertical for S-400 cold-launch, inclined 38 deg for Patriot M901)
    auto tubesMt = vsg::MatrixTransform::create(
        vsg::translate(vsg::dvec3(-2.6, -3.8, -3.0)) *
        vsg::rotate(isPatriot ? 0.85 : 0.04, vsg::dvec3(0.0, 1.0, 0.0)));
    for (int ti = 0; ti < 4; ++ti) {
        const float oy = (static_cast<float>(ti % 2) - 0.5f) * 1.15f;
        const float ox = (static_cast<float>(ti / 2) - 0.5f) * 1.05f;
        if (isPatriot) {
            tubesMt->addChild(box(builder, vsg::vec3(ox, oy, 0.0f), vsg::vec3(0.85f, 0.85f, 6.2f), tubeColor));
        } else {
            tubesMt->addChild(cylinder(builder, vsg::vec3(ox, oy, 0.0f), 0.42f, 7.2f, tubeColor));
        }
    }
    root->addChild(tubesMt);

    // 2. Engagement Radar Vehicle on starboard side (y = +3.8 m): 92N6E Gravestone / AN/MPQ-65
    root->addChild(box(builder, vsg::vec3(0.5f, 3.8f, 1.4f), vsg::vec3(10.8f, 3.0f, 1.6f), olive));
    root->addChild(box(builder, vsg::vec3(-1.2f, 3.8f, -0.6f), vsg::vec3(6.2f, 2.7f, 2.4f), darkChassis));
    for (int wx = 0; wx < 4; ++wx) {
        const float xw = -3.6f + static_cast<float>(wx) * 2.5f;
        root->addChild(box(builder, vsg::vec3(xw, 2.2f, 2.4f), vsg::vec3(1.2f, 0.55f, 1.2f), tireBlack));
        root->addChild(box(builder, vsg::vec3(xw, 5.4f, 2.4f), vsg::vec3(1.2f, 0.55f, 1.2f), tireBlack));
    }
    // Raised radar mast & phased-array antenna dish/face
    root->addChild(box(builder, vsg::vec3(-1.0f, 3.8f, -4.2f), vsg::vec3(1.0f, 1.0f, 5.2f), darkChassis));
    auto dishMt = vsg::MatrixTransform::create(
        vsg::translate(vsg::dvec3(-0.6, 3.8, -7.2)) *
        vsg::rotate(-0.32, vsg::dvec3(0.0, 1.0, 0.0)));
    dishMt->addChild(box(builder, vsg::vec3(0.0f, 0.0f, 0.0f), vsg::vec3(0.55f, 3.2f, 2.8f), olive));
    dishMt->addChild(box(builder, vsg::vec3(0.32f, 0.0f, 0.0f), vsg::vec3(0.14f, 2.9f, 2.5f), radarFace));
    root->addChild(dishMt);
    return root;
}

struct TailhookGeomSpec {
    vsg::dvec3 pivotBodyM{0.0, 0.0, 0.0};
    double lengthM = 0.0;
    double maxDeployDeg = 54.0;
    bool carrierCapable = false;
};

TailhookGeomSpec resolveTailhookGeomSpec(const std::string& stem) {
    // Strictly aligned 1:1 with authoritative <property>fsim/applicability/carrier</property> XML metadata
    // (value=2 CatapultArrested ONLY) and exact .glb aft-belly triangle raycasts (0.00 mm floating gap!).
    // Land-based fighters (su27s, f35a, rafale-C, j20a, f15c, f16c, f22a) NEVER mount an exposed carrier hook.
    TailhookGeomSpec s{};
    if (stem == "fa18c") {
        // Measured fa18c.glb tail belly at x=-4.65, y=0 is z=+0.541 m -> trunnion seated +2.1 cm flush into keel;
        // 2.15 m shank seats stowed hook point flush at aft nozzle exit (x=-6.80 m), 1:1 with CarrierDeckEffectConfig.
        s = {vsg::dvec3(-4.65, 0.0, 0.520), 2.15, 56.0, true};
    } else if (stem == "ea18g") {
        // Measured ea18g.glb tail belly at x=-4.65, y=0 is z=+0.884 m -> trunnion seated +1.9 cm flush into keel;
        // 2.10 m shank seats stowed hook point flush at aft nozzle exit (x=-6.75 m), 1:1 with CarrierDeckEffectConfig.
        s = {vsg::dvec3(-4.65, 0.0, 0.865), 2.10, 56.0, true};
    } else if (stem == "su33" || stem == "j15") {
        // Future navalized Flanker variants (distinct from land-based su27s).
        s = {vsg::dvec3(-5.50, 0.0, 0.070), 2.80, 55.0, true};
    } else if (stem == "f14d") {
        s = {vsg::dvec3(-5.30, 0.0, 0.650), 2.60, 55.0, true};
    } else if (stem == "rafalem") {
        s = {vsg::dvec3(-4.40, 0.0, 0.455), 2.20, 52.0, true};
    } else if (stem == "f35c") {
        s = {vsg::dvec3(-4.50, 0.0, 0.365), 2.35, 52.0, true};
    }
    return s;
}

/// Build an articulated 3-D forged-steel arresting tailhook matching CarrierDeckEffectConfig::forAircraft
/// (keel-embedded trunnion mounting boss + A-frame hinge yoke + hydraulic damper collar + zebra-striped steel
/// shank + forged J-hook shoe).
/// Local joint frame: +X = body +Y (hinge axis), +Y = body -X (aft along shank), +Z = body +Z (down).
/// Rotating by +angle about local +X swings the shoe along (-L*cos(a), 0, +L*sin(a)) — bit-exact with
/// carrier_math::tailhookTipBodyM!
/// Parented strictly under fsim:section:tail (via parentInModel) so tail separation removes the hook cleanly.
vsg::ref_ptr<vsg::MatrixTransform> buildArticulatedTailhookNode(
    const TailhookGeomSpec& spec, const vsg::dmat4& parentInModel) {
    vsg::Builder builder;
    auto hookMt = vsg::MatrixTransform::create();
    std::ostringstream nm;
    nm << "fsim:tailhook:" << spec.maxDeployDeg;
    hookMt->setValue("name", nm.str());

    // Local-to-body matrix: col0 = (0,1,0), col1 = (-1,0,0), col2 = (0,0,1), col3 = pivotBodyM
    const vsg::dmat4 localToBody(
        0.0,  1.0, 0.0, 0.0,
       -1.0,  0.0, 0.0, 0.0,
        0.0,  0.0, 1.0, 0.0,
        spec.pivotBodyM.x, spec.pivotBodyM.y, spec.pivotBodyM.z, 1.0);
    hookMt->matrix = vsg::inverse(parentInModel) * localToBody;

    const float L = static_cast<float>(spec.lengthM);
    const vsg::vec4 gunmetal(0.14f, 0.15f, 0.17f, 1.0f);
    const vsg::vec4 darkSteel(0.08f, 0.09f, 0.10f, 1.0f);
    const vsg::vec4 stripeWhite(0.76f, 0.78f, 0.80f, 1.0f);
    const vsg::vec4 stripeBlack(0.04f, 0.045f, 0.05f, 1.0f);

    // 1. Keel-embedded trunnion mounting boss (extends -14 cm upward into aft fuselage keel: zero air gap!)
    //    + A-frame pivot yoke & hinge trunnion crossbar at origin
    hookMt->addChild(box(builder, vsg::vec3(0.0f, 0.04f, -0.07f), vsg::vec3(0.32f, 0.22f, 0.14f), darkSteel));
    hookMt->addChild(box(builder, vsg::vec3(0.0f, 0.04f, 0.0f), vsg::vec3(0.38f, 0.10f, 0.08f), gunmetal));
    hookMt->addChild(box(builder, vsg::vec3(-0.14f, 0.24f, 0.0f), vsg::vec3(0.055f, 0.44f, 0.06f), gunmetal));
    hookMt->addChild(box(builder, vsg::vec3( 0.14f, 0.24f, 0.0f), vsg::vec3(0.055f, 0.44f, 0.06f), gunmetal));
    // Hold-down hydraulic damper collar just aft of the yoke
    hookMt->addChild(box(builder, vsg::vec3(0.0f, 0.48f, -0.02f), vsg::vec3(0.14f, 0.16f, 0.11f), darkSteel));

    // 2. Tapered forged steel shank with alternating black/white USN/PLAN hazard stripes
    const float shankStart = 0.44f;
    const float shankEnd = std::max(L - 0.22f, shankStart + 0.50f);
    constexpr int kBands = 8;
    const float bandLen = (shankEnd - shankStart) / static_cast<float>(kBands);
    for (int b = 0; b < kBands; ++b) {
        const float yMid = shankStart + (static_cast<float>(b) + 0.5f) * bandLen;
        const float frac = static_cast<float>(b) / static_cast<float>(kBands);
        const float w = 0.072f - 0.020f * frac;
        const float h = 0.078f - 0.022f * frac;
        const vsg::vec4& col = (b % 2 == 0) ? stripeWhite : stripeBlack;
        hookMt->addChild(box(builder, vsg::vec3(0.0f, yMid, 0.0f), vsg::vec3(w, bandLen * 1.02f, h), col));
    }

    // 3. Forged gunmetal arresting hook head & compact J-throat shoe centered right at y = L
    hookMt->addChild(box(builder, vsg::vec3(0.0f, L - 0.13f, 0.02f), vsg::vec3(0.064f, 0.22f, 0.080f), darkSteel));
    // Downward curved throat & aft barb catching the cross-deck pendant
    hookMt->addChild(box(builder, vsg::vec3(0.0f, L - 0.02f, 0.055f), vsg::vec3(0.070f, 0.085f, 0.115f), gunmetal));
    hookMt->addChild(box(builder, vsg::vec3(0.0f, L - 0.085f, 0.095f), vsg::vec3(0.070f, 0.16f, 0.052f), gunmetal));
    return hookMt;
}

bool isJointName(const std::string& name) { return name.rfind("fsim:", 0) == 0; }

bool isExhaustNode(const vsg::Node& node) {
    std::string name;
    VehicleVisuals::Joint joint;
    return node.getValue("name", name) && VehicleVisuals::Joint::parse(name, joint) && joint.kind == VehicleVisuals::Joint::Afterburner;
}

/// Detect internal breakup-cap primitives ("break" material from hangar/model3d.py: baseColor ~ (0.04, 0.04, 0.05),
/// metallic 0, roughness 0.9, and NO per-vertex TEXCOORD_0 vec2Array — unlike exterior "dark" recesses which carry UVs).
bool isBreakCapStateGroup(const vsg::StateGroup& sg) {
    bool darkUnlitCapMat = false;
    std::string name;
    if (sg.getValue("name", name) && name == "break") darkUnlitCapMat = true;
    for (const auto& cmd : sg.stateCommands) {
        auto bds = cmd.cast<vsg::BindDescriptorSet>();
        if (!bds || !bds->descriptorSet) continue;
        if (bds->descriptorSet->getValue("name", name) && name == "break") darkUnlitCapMat = true;
        for (const auto& desc : bds->descriptorSet->descriptors) {
            auto db = desc.cast<vsg::DescriptorBuffer>();
            if (!db) continue;
            for (const auto& bi : db->bufferInfoList) {
                if (!bi || !bi->data) continue;
                if (auto pbr = bi->data.cast<vsg::PbrMaterialValue>()) {
                    const auto& v = pbr->value();
                    if (v.baseColorFactor.r <= 0.06f && v.baseColorFactor.g <= 0.06f && v.baseColorFactor.b <= 0.07f &&
                        v.metallicFactor <= 0.05f && v.roughnessFactor >= 0.85f) {
                        darkUnlitCapMat = true;
                    }
                }
            }
        }
    }
    if (!darkUnlitCapMat) return false;
    struct CheckNoUv : public vsg::ConstVisitor {
        bool hasDraw = false;
        bool hasVertexUv = false;
        void apply(const vsg::Object& o) override { o.traverse(*this); }
        void apply(const vsg::MatrixTransform&) override {} // never descend into mounted child joints
        void checkArrays(const vsg::BufferInfoList& arrays) {
            hasDraw = true;
            if (arrays.size() >= 3 && arrays[2] && arrays[2]->data && arrays[2]->data.cast<vsg::vec2Array>())
                hasVertexUv = true;
        }
        void apply(const vsg::VertexIndexDraw& d) override { checkArrays(d.arrays); }
        void apply(const vsg::VertexDraw& d) override { checkArrays(d.arrays); }
        void apply(const vsg::Geometry& g) override { checkArrays(g.arrays); }
    } uvCheck;
    sg.accept(uvCheck);
    return uvCheck.hasDraw && !uvCheck.hasVertexUv;
}

/// Wrap internal break-cap StateGroups inside each fsim:section:* node ONCE at model load time with a
/// MatrixTransform named "fsim:breakcap" so Rig::find / Rig::copy duplicates ONLY that joint per slot
/// (keeping all geometry shared across instances while hiding caps on intact airframes and showing them
/// on broken airframes and detached GLB debris sections).
vsg::ref_ptr<vsg::Node> tagBreakCapsInNode(const vsg::ref_ptr<vsg::Node>& node, const std::string& secName) {
    if (!node) return node;
    if (node.cast<vsg::MatrixTransform>()) return node; // never cross into mounted child joints
    if (auto sg = node.cast<vsg::StateGroup>()) {
        if (isBreakCapStateGroup(*sg)) {
            auto mt = vsg::MatrixTransform::create();
            mt->setValue("name", secName.empty() ? std::string("fsim:breakcap") : ("fsim:breakcap:" + secName));
            mt->addChild(node);
            return mt;
        }
        return node;
    }
    if (auto cn = node.cast<vsg::CullNode>()) {
        cn->child = tagBreakCapsInNode(cn->child, secName);
        return node;
    }
    if (auto cg = node.cast<vsg::CullGroup>()) {
        for (auto& ch : cg->children) ch = tagBreakCapsInNode(ch, secName);
        return node;
    }
    if (auto grp = node.cast<vsg::Group>()) {
        for (auto& ch : grp->children) ch = tagBreakCapsInNode(ch, secName);
        return node;
    }
    return node;
}

class TagSectionBreakCaps : public vsg::Visitor {
public:
    void apply(vsg::Object& o) override { o.traverse(*this); }
    void apply(vsg::MatrixTransform& t) override {
        std::string name;
        if (t.getValue("name", name) && name.rfind("fsim:section:", 0) == 0) {
            const std::string secName = name.substr(13);
            for (auto& ch : t.children) ch = tagBreakCapsInNode(ch, secName);
        }
        t.traverse(*this);
    }
};

/// Repair all topologically disconnected section islands and mis-parented child parts across
/// `fsim:section:*` nodes once at model load time, without modifying on-disk GLBs:
///   Pass 1 — Welded-vertex connected-component island reassignment across all sections (moves
///            underwing engine nacelles/struts, wingtip launch rails, and EW pods off `centre`/`nose`
///            onto the wing section they physically connect to, and drops orphaned internal break caps).
///   Pass 2 — Connected-component splitting of multi-wing static child meshes (`drag device recesses`)
///            so left/right spoiler recesses follow their own wing instead of floating on `centre`.
///   Pass 3 — 3-D nearest-section reparenting for mis-parented mounted children (e.g., B-52H engine
///            petals/afterburners on `centre`, C-130J/EC-130H wing propellers on `nose`).
void repairDisconnectedSectionIslands(vsg::Node& root) {
    struct SectionRef {
        std::string name;
        vsg::MatrixTransform* node = nullptr;
        vsg::dmat4 inModel;
        bool centerlineSection = false;
        std::vector<vsg::dvec3> skinSamples;
        vsg::dbox skinBox;
    };
    struct CollectSections : public vsg::Visitor {
        std::vector<SectionRef> sections;
        vsg::dmat4 matrix;
        void apply(vsg::Object& o) override { o.traverse(*this); }
        void apply(vsg::MatrixTransform& t) override {
            const vsg::dmat4 outer = matrix;
            matrix = matrix * t.matrix;
            std::string name;
            if (t.getValue("name", name) && name.rfind("fsim:section:", 0) == 0) {
                const std::string secName = name.substr(13);
                const bool center = (secName == "centre" || secName == "nose" || secName == "tail");
                sections.push_back({secName, &t, matrix, center, {}, {}});
            }
            t.traverse(*this);
            matrix = outer;
        }
    };
    CollectSections collect;
    root.accept(collect);
    auto& sections = collect.sections;
    const std::size_t numSec = sections.size();
    if (numSec < 2 || numSec > 16) return;

    struct QuantKey {
        std::int64_t x = 0, y = 0, z = 0;
        bool operator==(const QuantKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
    };
    struct QuantHash {
        std::size_t operator()(const QuantKey& k) const noexcept {
            std::uint64_t h = static_cast<std::uint64_t>(k.x) * 73856093ull ^
                              static_cast<std::uint64_t>(k.y) * 19349663ull ^
                              static_cast<std::uint64_t>(k.z) * 83492791ull;
            h ^= h >> 33;
            h *= 0xff51afd7ed558ccdull;
            h ^= h >> 33;
            return static_cast<std::size_t>(h);
        }
    };
    auto quantize = [](const vsg::dvec3& p) noexcept -> QuantKey {
        // 2 mm weld grid matches hangar's vertex precision across split section seams.
        return {static_cast<std::int64_t>(std::llround(p.x * 500.0)),
                static_cast<std::int64_t>(std::llround(p.y * 500.0)),
                static_cast<std::int64_t>(std::llround(p.z * 500.0))};
    };

    auto attachMovedDraw = [](const SectionRef& dst, const vsg::dmat4& curMat,
                              const std::vector<const vsg::StateGroup*>& sgStack,
                              const vsg::ref_ptr<vsg::VertexIndexDraw>& movedDraw) {
        vsg::ref_ptr<vsg::Node> payload = movedDraw;
        if (!sgStack.empty()) {
            auto movedSg = vsg::StateGroup::create();
            for (const auto* s : sgStack)
                for (const auto& cmd : s->stateCommands) movedSg->add(cmd);
            movedSg->addChild(movedDraw);
            payload = movedSg;
        }
        auto relXf = vsg::MatrixTransform::create(vsg::inverse(dst.inModel) * curMat);
        relXf->addChild(payload);
        dst.node->addChild(relXf);
    };

    // Snapshot original direct child transforms of each section BEFORE Pass 1/2 append moved draws.
    std::vector<std::vector<vsg::ref_ptr<vsg::MatrixTransform>>> origChildren(numSec);
    for (std::size_t si = 0; si < numSec; ++si) {
        for (const auto& ch : sections[si].node->children) {
            if (auto mt = ch.cast<vsg::MatrixTransform>()) origChildren[si].push_back(mt);
        }
    }

    // --- Pass 1: Collect section-owned skin and break-cap VertexIndexDraw primitives ---
    struct DrawEntry {
        std::size_t secIdx = 0;
        vsg::VertexIndexDraw* draw = nullptr;
        vsg::dmat4 curMat;
        std::vector<const vsg::StateGroup*> sgStack;
        bool isCap = false;
        std::size_t triBegin = 0;
        std::size_t triCount = 0;
    };
    struct TriRec {
        std::uint32_t wv[3] = {};
        vsg::dvec3 center;
        std::size_t drawIdx = 0;
        std::size_t localTri = 0;
        std::uint8_t sec = 0;
    };

    std::vector<DrawEntry> draws;
    std::unordered_map<QuantKey, std::uint32_t, QuantHash> weldMap;
    std::vector<TriRec> skinTris;
    std::vector<TriRec> capTris;

    auto getWeldId = [&](const vsg::dvec3& p) -> std::uint32_t {
        const QuantKey k = quantize(p);
        const auto [it, ins] = weldMap.emplace(k, static_cast<std::uint32_t>(weldMap.size()));
        return it->second;
    };

    auto registerDraw = [&](std::size_t si, vsg::VertexIndexDraw& d, const vsg::dmat4& curMat,
                            const std::vector<const vsg::StateGroup*>& sgStack) {
        if (d.arrays.empty() || !d.arrays[0] || !d.arrays[0]->data) return;
        if (!d.indices || !d.indices->data || d.indexCount < 3) return;
        auto verts = d.arrays[0]->data.cast<vsg::vec3Array>();
        if (!verts || verts->empty()) return;
        bool isCap = false;
        for (const auto* s : sgStack)
            if (isBreakCapStateGroup(*s)) isCap = true;

        const std::size_t dIdx = draws.size();
        DrawEntry de;
        de.secIdx = si;
        de.draw = &d;
        de.curMat = curMat;
        de.sgStack = sgStack;
        de.isCap = isCap;
        auto& targetVec = isCap ? capTris : skinTris;
        de.triBegin = targetVec.size();

        auto scan = [&](const auto& idxArr) {
            const std::size_t first = static_cast<std::size_t>(d.firstIndex);
            const std::size_t count = static_cast<std::size_t>(d.indexCount);
            if (first + count > idxArr->size()) return;
            for (std::size_t i = 0, lt = 0; i + 2 < count; i += 3, ++lt) {
                const std::int64_t va = static_cast<std::int64_t>(idxArr->at(first + i)) + d.vertexOffset;
                const std::int64_t vb = static_cast<std::int64_t>(idxArr->at(first + i + 1)) + d.vertexOffset;
                const std::int64_t vc = static_cast<std::int64_t>(idxArr->at(first + i + 2)) + d.vertexOffset;
                if (va < 0 || vb < 0 || vc < 0 || static_cast<std::size_t>(va) >= verts->size() ||
                    static_cast<std::size_t>(vb) >= verts->size() || static_cast<std::size_t>(vc) >= verts->size())
                    continue;
                const auto& pa = verts->at(static_cast<std::size_t>(va));
                const auto& pb = verts->at(static_cast<std::size_t>(vb));
                const auto& pc = verts->at(static_cast<std::size_t>(vc));
                const vsg::dvec3 wa = curMat * vsg::dvec3(pa.x, pa.y, pa.z);
                const vsg::dvec3 wb = curMat * vsg::dvec3(pb.x, pb.y, pb.z);
                const vsg::dvec3 wc = curMat * vsg::dvec3(pc.x, pc.y, pc.z);
                TriRec tr;
                tr.wv[0] = getWeldId(wa);
                tr.wv[1] = getWeldId(wb);
                tr.wv[2] = getWeldId(wc);
                tr.center = (wa + wb + wc) * (1.0 / 3.0);
                tr.drawIdx = dIdx;
                tr.localTri = lt;
                tr.sec = static_cast<std::uint8_t>(si);
                targetVec.push_back(tr);
            }
        };
        if (auto u16 = d.indices->data.cast<vsg::ushortArray>()) scan(u16);
        else if (auto u32 = d.indices->data.cast<vsg::uintArray>()) scan(u32);
        de.triCount = targetVec.size() - de.triBegin;
        if (de.triCount > 0) draws.push_back(std::move(de));
    };

    std::function<void(std::size_t, const vsg::ref_ptr<vsg::Node>&, const vsg::dmat4&, std::vector<const vsg::StateGroup*>&)> collectDraws;
    collectDraws = [&](std::size_t si, const vsg::ref_ptr<vsg::Node>& node, const vsg::dmat4& curMat,
                       std::vector<const vsg::StateGroup*>& sgStack) {
        if (!node) return;
        if (auto mt = node.cast<vsg::MatrixTransform>()) {
            // Stop at ANY named child MatrixTransform (joints, engine petals, drag device recesses, etc.)
            // so Pass 1 operates strictly on the section's own airframe skin and break caps.
            std::string name;
            if (mt->getValue("name", name) && !name.empty()) return;
            const vsg::dmat4 nextMat = curMat * mt->matrix;
            for (const auto& ch : mt->children) collectDraws(si, ch, nextMat, sgStack);
            return;
        }
        if (auto sg = node.cast<vsg::StateGroup>()) {
            sgStack.push_back(sg.get());
            for (const auto& ch : sg->children) collectDraws(si, ch, curMat, sgStack);
            sgStack.pop_back();
            return;
        }
        if (auto cn = node.cast<vsg::CullNode>()) { collectDraws(si, cn->child, curMat, sgStack); return; }
        if (auto cg = node.cast<vsg::CullGroup>()) {
            for (const auto& ch : cg->children) collectDraws(si, ch, curMat, sgStack);
            return;
        }
        if (auto grp = node.cast<vsg::Group>()) {
            for (const auto& ch : grp->children) collectDraws(si, ch, curMat, sgStack);
            return;
        }
        if (auto vid = node.cast<vsg::VertexIndexDraw>()) registerDraw(si, *vid, curMat, sgStack);
    };

    std::vector<const vsg::StateGroup*> sgStack;
    for (std::size_t si = 0; si < numSec; ++si) {
        sgStack.clear();
        for (const auto& ch : sections[si].node->children) collectDraws(si, ch, sections[si].inModel, sgStack);
    }

    const std::size_t numWeld = weldMap.size();
    bool anySkinMoved = false;
    if (!skinTris.empty() && numWeld > 0) {
        std::vector<std::uint32_t> parent(numWeld);
        std::vector<std::uint32_t> vertMask(numWeld, 0u);
        auto ufFind = [&](std::uint32_t x) {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        };

        for (int iter = 0; iter < 5; ++iter) {
            bool changed = false;
            std::fill(vertMask.begin(), vertMask.end(), 0u);
            for (const auto& tr : skinTris) {
                const std::uint32_t bit = 1u << tr.sec;
                vertMask[tr.wv[0]] |= bit;
                vertMask[tr.wv[1]] |= bit;
                vertMask[tr.wv[2]] |= bit;
            }

            // Compute main-body bounding boxes per section for fallback proximity on un-welded islands.
            std::vector<vsg::dbox> secBoxes(numSec);
            for (const auto& tr : skinTris) secBoxes[tr.sec].add(tr.center);

            for (std::size_t si = 0; si < numSec; ++si) {
                std::vector<std::size_t> idx;
                for (std::size_t ti = 0; ti < skinTris.size(); ++ti)
                    if (skinTris[ti].sec == si) idx.push_back(ti);
                if (idx.empty()) continue;

                for (const std::size_t ti : idx) {
                    const auto& tr = skinTris[ti];
                    parent[tr.wv[0]] = tr.wv[0];
                    parent[tr.wv[1]] = tr.wv[1];
                    parent[tr.wv[2]] = tr.wv[2];
                }
                for (const std::size_t ti : idx) {
                    const auto& tr = skinTris[ti];
                    const std::uint32_t ra = ufFind(tr.wv[0]);
                    const std::uint32_t rb = ufFind(tr.wv[1]);
                    const std::uint32_t rc = ufFind(tr.wv[2]);
                    if (ra != rb) parent[rb] = ra;
                    if (ra != rc) parent[rc] = ra;
                }

                struct Comp {
                    std::vector<std::size_t> tris;
                    double sumY = 0.0;
                    vsg::dvec3 sumPos{0.0, 0.0, 0.0};
                };
                std::unordered_map<std::uint32_t, Comp> comps;
                for (const std::size_t ti : idx) {
                    auto& c = comps[ufFind(skinTris[ti].wv[0])];
                    c.tris.push_back(ti);
                    c.sumY += skinTris[ti].center.y;
                    c.sumPos += skinTris[ti].center;
                }
                if (comps.size() <= 1) continue;

                // Identify the primary connected body of section si.
                std::uint32_t mainRoot = 0;
                bool haveMain = false;
                bool mainNearCenter = false;
                std::size_t mainSize = 0;
                for (const auto& [r, c] : comps) {
                    const double meanAbsY = std::abs(c.sumY / static_cast<double>(c.tris.size()));
                    const bool nearCenter = sections[si].centerlineSection ? (meanAbsY < 1.5) : true;
                    const bool better = !haveMain ||
                                        (nearCenter && !mainNearCenter) ||
                                        (nearCenter == mainNearCenter && c.tris.size() > mainSize);
                    if (better) {
                        haveMain = true;
                        mainRoot = r;
                        mainNearCenter = nearCenter;
                        mainSize = c.tris.size();
                    }
                }

                for (const auto& [r, c] : comps) {
                    if (r == mainRoot) continue;
                    std::array<std::size_t, 16> shared{};
                    for (const std::size_t ti : c.tris) {
                        const auto& tr = skinTris[ti];
                        for (int k = 0; k < 3; ++k) {
                            std::uint32_t m = vertMask[tr.wv[k]] & ~(1u << si);
                            while (m != 0u) {
                                const std::size_t bit = static_cast<std::size_t>(__builtin_ctz(m));
                                if (bit < numSec) ++shared[bit];
                                m &= (m - 1u);
                            }
                        }
                    }
                    std::size_t bestSec = si;
                    std::size_t bestCount = 0;
                    for (std::size_t os = 0; os < numSec; ++os) {
                        if (os != si && shared[os] > bestCount) {
                            bestCount = shared[os];
                            bestSec = os;
                        }
                    }
                    // Fallback for un-welded outboard islands (e.g. non-booleaned wingtip rails / pods).
                    if (bestSec == si && sections[si].centerlineSection) {
                        const vsg::dvec3 ctr = c.sumPos / static_cast<double>(c.tris.size());
                        if (std::abs(ctr.y) > 1.8) {
                            const char* wingName = ctr.y < 0.0 ? "left-wing" : "right-wing";
                            for (std::size_t os = 0; os < numSec; ++os) {
                                if (sections[os].name != wingName || !secBoxes[os].valid()) continue;
                                const auto& b = secBoxes[os];
                                const double dx = std::max({0.0, b.min.x - ctr.x, ctr.x - b.max.x});
                                const double dy = std::max({0.0, b.min.y - ctr.y, ctr.y - b.max.y});
                                const double dz = std::max({0.0, b.min.z - ctr.z, ctr.z - b.max.z});
                                if (std::sqrt(dx * dx + dy * dy + dz * dz) < 1.5) {
                                    bestSec = os;
                                    break;
                                }
                            }
                        }
                    }
                    if (bestSec != si) {
                        for (const std::size_t ti : c.tris) skinTris[ti].sec = static_cast<std::uint8_t>(bestSec);
                        changed = true;
                        anySkinMoved = true;
                    }
                }
            }
            if (!changed) break;
        }

        // Recompute final vertex-section occupancy bitmask after skin reassignment.
        std::fill(vertMask.begin(), vertMask.end(), 0u);
        for (const auto& tr : skinTris) {
            const std::uint32_t bit = 1u << tr.sec;
            vertMask[tr.wv[0]] |= bit;
            vertMask[tr.wv[1]] |= bit;
            vertMask[tr.wv[2]] |= bit;
        }

        // Apply moved skin triangles and drop orphaned/internal break-cap disks.
        std::set<const vsg::VertexIndexDraw*> emptyDraws;
        for (std::size_t di = 0; di < draws.size(); ++di) {
            const auto& de = draws[di];
            if (!de.draw || de.triCount == 0) continue;

            if (!de.isCap) {
                bool drawChanged = false;
                for (std::size_t k = 0; k < de.triCount; ++k) {
                    if (skinTris[de.triBegin + k].sec != de.secIdx) { drawChanged = true; break; }
                }
                if (!drawChanged) continue;

                auto rewriteSkin = [&](const auto& arr) {
                    using ArrayT = typename std::decay_t<decltype(arr)>::element_type;
                    using IndexT = typename ArrayT::value_type;
                    const std::size_t first = static_cast<std::size_t>(de.draw->firstIndex);
                    const std::size_t count = static_cast<std::size_t>(de.draw->indexCount);
                    if (first + count > arr->size()) return;
                    std::vector<std::uint8_t> triDest(count / 3, static_cast<std::uint8_t>(de.secIdx));
                    for (std::size_t k = 0; k < de.triCount; ++k) {
                        const auto& tr = skinTris[de.triBegin + k];
                        if (tr.localTri < triDest.size()) triDest[tr.localTri] = tr.sec;
                    }
                    std::vector<IndexT> keepIdx;
                    std::vector<std::vector<IndexT>> movedIdx(numSec);
                    keepIdx.reserve(count);
                    for (std::size_t lt = 0; lt < triDest.size(); ++lt) {
                        const IndexT ia = arr->at(first + lt * 3 + 0);
                        const IndexT ib = arr->at(first + lt * 3 + 1);
                        const IndexT ic = arr->at(first + lt * 3 + 2);
                        const std::size_t dst = triDest[lt];
                        if (dst == de.secIdx) {
                            keepIdx.push_back(ia); keepIdx.push_back(ib); keepIdx.push_back(ic);
                        } else if (dst < numSec) {
                            movedIdx[dst].push_back(ia); movedIdx[dst].push_back(ib); movedIdx[dst].push_back(ic);
                        }
                    }
                    for (std::size_t dst = 0; dst < numSec; ++dst) {
                        if (movedIdx[dst].empty()) continue;
                        auto movedArr = ArrayT::create(movedIdx[dst].size());
                        std::copy(movedIdx[dst].begin(), movedIdx[dst].end(), movedArr->begin());
                        auto movedDraw = vsg::VertexIndexDraw::create();
                        movedDraw->arrays = de.draw->arrays;
                        movedDraw->assignIndices(movedArr);
                        movedDraw->indexCount = static_cast<std::uint32_t>(movedIdx[dst].size());
                        movedDraw->instanceCount = de.draw->instanceCount;
                        movedDraw->firstIndex = 0;
                        movedDraw->vertexOffset = de.draw->vertexOffset;
                        movedDraw->firstInstance = de.draw->firstInstance;
                        attachMovedDraw(sections[dst], de.curMat, de.sgStack, movedDraw);
                    }
                    if (keepIdx.empty()) {
                        emptyDraws.insert(de.draw);
                    } else {
                        auto keepArr = ArrayT::create(keepIdx.size());
                        std::copy(keepIdx.begin(), keepIdx.end(), keepArr->begin());
                        de.draw->assignIndices(keepArr);
                        de.draw->indexCount = static_cast<std::uint32_t>(keepIdx.size());
                        de.draw->firstIndex = 0;
                    }
                };
                if (auto u16 = de.draw->indices->data.cast<vsg::ushortArray>()) rewriteSkin(u16);
                else if (auto u32 = de.draw->indices->data.cast<vsg::uintArray>()) rewriteSkin(u32);
            } else if (anySkinMoved) {
                // Group break-cap triangles into connected disks; drop any cap disk that is now
                // strictly interior to a single section or no longer touches de.secIdx.
                for (std::size_t k = 0; k < de.triCount; ++k) {
                    const auto& tr = capTris[de.triBegin + k];
                    parent[tr.wv[0]] = tr.wv[0];
                    parent[tr.wv[1]] = tr.wv[1];
                    parent[tr.wv[2]] = tr.wv[2];
                }
                for (std::size_t k = 0; k < de.triCount; ++k) {
                    const auto& tr = capTris[de.triBegin + k];
                    const std::uint32_t ra = ufFind(tr.wv[0]);
                    const std::uint32_t rb = ufFind(tr.wv[1]);
                    const std::uint32_t rc = ufFind(tr.wv[2]);
                    if (ra != rb) parent[rb] = ra;
                    if (ra != rc) parent[rc] = ra;
                }
                std::unordered_map<std::uint32_t, std::uint32_t> compTouch;
                for (std::size_t k = 0; k < de.triCount; ++k) {
                    const auto& tr = capTris[de.triBegin + k];
                    const std::uint32_t r = ufFind(tr.wv[0]);
                    compTouch[r] |= vertMask[tr.wv[0]] | vertMask[tr.wv[1]] | vertMask[tr.wv[2]];
                }
                bool capChanged = false;
                auto rewriteCap = [&](const auto& arr) {
                    using ArrayT = typename std::decay_t<decltype(arr)>::element_type;
                    using IndexT = typename ArrayT::value_type;
                    const std::size_t first = static_cast<std::size_t>(de.draw->firstIndex);
                    const std::size_t count = static_cast<std::size_t>(de.draw->indexCount);
                    if (first + count > arr->size()) return;
                    std::vector<unsigned char> keepTri(count / 3, 1u);
                    for (std::size_t k = 0; k < de.triCount; ++k) {
                        const auto& tr = capTris[de.triBegin + k];
                        const std::uint32_t m = compTouch[ufFind(tr.wv[0])];
                        const int touchedSecs = __builtin_popcount(m);
                        const bool touchesOwn = (m & (1u << de.secIdx)) != 0u;
                        if (touchedSecs <= 1 || !touchesOwn) {
                            if (tr.localTri < keepTri.size()) keepTri[tr.localTri] = 0u;
                            capChanged = true;
                        }
                    }
                    if (!capChanged) return;
                    std::vector<IndexT> keepIdx;
                    keepIdx.reserve(count);
                    for (std::size_t lt = 0; lt < keepTri.size(); ++lt) {
                        if (!keepTri[lt]) continue;
                        keepIdx.push_back(arr->at(first + lt * 3 + 0));
                        keepIdx.push_back(arr->at(first + lt * 3 + 1));
                        keepIdx.push_back(arr->at(first + lt * 3 + 2));
                    }
                    if (keepIdx.empty()) {
                        emptyDraws.insert(de.draw);
                    } else {
                        auto keepArr = ArrayT::create(keepIdx.size());
                        std::copy(keepIdx.begin(), keepIdx.end(), keepArr->begin());
                        de.draw->assignIndices(keepArr);
                        de.draw->indexCount = static_cast<std::uint32_t>(keepIdx.size());
                        de.draw->firstIndex = 0;
                    }
                };
                if (auto u16 = de.draw->indices->data.cast<vsg::ushortArray>()) rewriteCap(u16);
                else if (auto u32 = de.draw->indices->data.cast<vsg::uintArray>()) rewriteCap(u32);
            }
        }

        if (!emptyDraws.empty()) {
            std::function<bool(const vsg::ref_ptr<vsg::Node>&)> pruneEmpty;
            pruneEmpty = [&](const vsg::ref_ptr<vsg::Node>& node) -> bool {
                if (!node) return false;
                if (auto vid = node.cast<vsg::VertexIndexDraw>()) return emptyDraws.count(vid.get()) > 0;
                if (auto cn = node.cast<vsg::CullNode>()) {
                    if (pruneEmpty(cn->child)) cn->child.reset();
                    return !cn->child;
                }
                if (auto grp = node.cast<vsg::Group>()) {
                    for (auto it = grp->children.begin(); it != grp->children.end();) {
                        if (pruneEmpty(*it)) it = grp->children.erase(it);
                        else ++it;
                    }
                    return false;
                }
                return false;
            };
            for (auto& sec : sections) {
                for (auto it = sec.node->children.begin(); it != sec.node->children.end();) {
                    if (pruneEmpty(*it)) it = sec.node->children.erase(it);
                    else ++it;
                }
            }
        }

        // Build per-section repaired skin sample point clouds (strided <= 2000 pts/section) for fast Pass 2 & Pass 3 distance queries.
        std::vector<std::size_t> secTriCounts(numSec, 0);
        for (const auto& tr : skinTris) ++secTriCounts[tr.sec];
        std::vector<std::size_t> secStride(numSec, 1);
        for (std::size_t si = 0; si < numSec; ++si) {
            secStride[si] = std::max<std::size_t>(1, secTriCounts[si] / 2000);
            sections[si].skinSamples.reserve(std::min<std::size_t>(secTriCounts[si], 2048));
        }
        std::vector<std::size_t> secSeen(numSec, 0);
        for (const auto& tr : skinTris) {
            sections[tr.sec].skinBox.add(tr.center);
            if ((secSeen[tr.sec]++ % secStride[tr.sec]) == 0) sections[tr.sec].skinSamples.push_back(tr.center);
        }
    }

    auto minDistToSection = [&](const std::vector<vsg::dvec3>& pts, std::size_t si) -> double {
        const auto& samples = sections[si].skinSamples;
        if (pts.empty() || samples.empty()) return std::numeric_limits<double>::infinity();
        double bestSq = std::numeric_limits<double>::infinity();
        for (const auto& p : pts) {
            for (const auto& q : samples) {
                const vsg::dvec3 d = p - q;
                const double d2 = d.x * d.x + d.y * d.y + d.z * d.z;
                if (d2 < bestSq) bestSq = d2;
            }
        }
        return std::sqrt(bestSq);
    };

    // --- Pass 2: Split multi-island static recess meshes ("drag device recesses") per connected island ---
    for (std::size_t si = 0; si < numSec; ++si) {
        for (const auto& mt : origChildren[si]) {
            std::string cname;
            if (!mt->getValue("name", cname) || cname.find("recess") == std::string::npos) continue;
            const vsg::dmat4 childWorld = sections[si].inModel * mt->matrix;
            std::function<bool(const vsg::ref_ptr<vsg::Node>&, const vsg::dmat4&, std::vector<const vsg::StateGroup*>&)> splitRecess;
            splitRecess = [&](const vsg::ref_ptr<vsg::Node>& node, const vsg::dmat4& curMat,
                              std::vector<const vsg::StateGroup*>& stack) -> bool {
                if (!node) return false;
                if (auto sg = node.cast<vsg::StateGroup>()) {
                    stack.push_back(sg.get());
                    for (auto it = sg->children.begin(); it != sg->children.end();) {
                        if (splitRecess(*it, curMat, stack)) it = sg->children.erase(it);
                        else ++it;
                    }
                    stack.pop_back();
                    return sg->children.empty();
                }
                if (auto cn = node.cast<vsg::CullNode>()) {
                    if (splitRecess(cn->child, curMat, stack)) cn->child.reset();
                    return !cn->child;
                }
                if (auto grp = node.cast<vsg::Group>()) {
                    for (auto it = grp->children.begin(); it != grp->children.end();) {
                        if (splitRecess(*it, curMat, stack)) it = grp->children.erase(it);
                        else ++it;
                    }
                    return grp->children.empty();
                }
                auto vid = node.cast<vsg::VertexIndexDraw>();
                if (!vid || vid->arrays.empty() || !vid->arrays[0] || !vid->arrays[0]->data ||
                    !vid->indices || !vid->indices->data || vid->indexCount < 3)
                    return false;
                auto verts = vid->arrays[0]->data.cast<vsg::vec3Array>();
                if (!verts || verts->empty()) return false;

                auto runSplit = [&](const auto& arr) -> bool {
                    using ArrayT = typename std::decay_t<decltype(arr)>::element_type;
                    using IndexT = typename ArrayT::value_type;
                    const std::size_t first = static_cast<std::size_t>(vid->firstIndex);
                    const std::size_t count = static_cast<std::size_t>(vid->indexCount);
                    if (first + count > arr->size()) return false;
                    const std::size_t nTri = count / 3;
                    std::unordered_map<QuantKey, std::uint32_t, QuantHash> localWeld;
                    std::vector<std::array<std::uint32_t, 3>> wtris(nTri);
                    std::vector<vsg::dvec3> tCenters(nTri);
                    for (std::size_t lt = 0; lt < nTri; ++lt) {
                        vsg::dvec3 csum(0.0, 0.0, 0.0);
                        for (std::size_t k = 0; k < 3; ++k) {
                            const std::int64_t vi = static_cast<std::int64_t>(arr->at(first + lt * 3 + k)) + vid->vertexOffset;
                            const auto& vp = (vi >= 0 && static_cast<std::size_t>(vi) < verts->size())
                                                 ? verts->at(static_cast<std::size_t>(vi))
                                                 : vsg::vec3(0.0f, 0.0f, 0.0f);
                            const vsg::dvec3 wp = curMat * vsg::dvec3(vp.x, vp.y, vp.z);
                            csum += wp;
                            const auto [it, ins] = localWeld.emplace(quantize(wp), static_cast<std::uint32_t>(localWeld.size()));
                            wtris[lt][k] = it->second;
                        }
                        tCenters[lt] = csum * (1.0 / 3.0);
                    }
                    std::vector<std::uint32_t> lpar(localWeld.size());
                    std::iota(lpar.begin(), lpar.end(), 0u);
                    auto lfind = [&](std::uint32_t x) {
                        while (lpar[x] != x) { lpar[x] = lpar[lpar[x]]; x = lpar[x]; }
                        return x;
                    };
                    for (const auto& wt : wtris) {
                        const std::uint32_t ra = lfind(wt[0]), rb = lfind(wt[1]), rc = lfind(wt[2]);
                        if (ra != rb) lpar[rb] = ra;
                        if (ra != rc) lpar[rc] = ra;
                    }
                    std::unordered_map<std::uint32_t, std::vector<std::size_t>> comps;
                    for (std::size_t lt = 0; lt < nTri; ++lt) comps[lfind(wtris[lt][0])].push_back(lt);

                    std::vector<std::uint8_t> triDest(nTri, static_cast<std::uint8_t>(si));
                    bool anyMoved = false;
                    for (const auto& [r, tris] : comps) {
                        (void)r;
                        std::vector<vsg::dvec3> pts;
                        const std::size_t step = std::max<std::size_t>(1, tris.size() / 24);
                        for (std::size_t j = 0; j < tris.size(); j += step) pts.push_back(tCenters[tris[j]]);
                        std::size_t bestS = si;
                        double bestD = std::numeric_limits<double>::infinity();
                        for (std::size_t s = 0; s < numSec; ++s) {
                            const double d = minDistToSection(pts, s);
                            if (d < bestD) { bestD = d; bestS = s; }
                        }
                        if (bestS != si && bestD < 0.75) {
                            for (const std::size_t lt : tris) triDest[lt] = static_cast<std::uint8_t>(bestS);
                            anyMoved = true;
                        }
                    }
                    if (!anyMoved) return false;
                    std::vector<IndexT> keepIdx;
                    std::vector<std::vector<IndexT>> movedIdx(numSec);
                    for (std::size_t lt = 0; lt < nTri; ++lt) {
                        const IndexT ia = arr->at(first + lt * 3 + 0);
                        const IndexT ib = arr->at(first + lt * 3 + 1);
                        const IndexT ic = arr->at(first + lt * 3 + 2);
                        const std::size_t dst = triDest[lt];
                        if (dst == si) {
                            keepIdx.push_back(ia); keepIdx.push_back(ib); keepIdx.push_back(ic);
                        } else {
                            movedIdx[dst].push_back(ia); movedIdx[dst].push_back(ib); movedIdx[dst].push_back(ic);
                        }
                    }
                    for (std::size_t dst = 0; dst < numSec; ++dst) {
                        if (movedIdx[dst].empty()) continue;
                        auto movedArr = ArrayT::create(movedIdx[dst].size());
                        std::copy(movedIdx[dst].begin(), movedIdx[dst].end(), movedArr->begin());
                        auto movedDraw = vsg::VertexIndexDraw::create();
                        movedDraw->arrays = vid->arrays;
                        movedDraw->assignIndices(movedArr);
                        movedDraw->indexCount = static_cast<std::uint32_t>(movedIdx[dst].size());
                        movedDraw->instanceCount = vid->instanceCount;
                        movedDraw->firstIndex = 0;
                        movedDraw->vertexOffset = vid->vertexOffset;
                        movedDraw->firstInstance = vid->firstInstance;
                        attachMovedDraw(sections[dst], curMat, stack, movedDraw);
                    }
                    if (keepIdx.empty()) return true;
                    auto keepArr = ArrayT::create(keepIdx.size());
                    std::copy(keepIdx.begin(), keepIdx.end(), keepArr->begin());
                    vid->assignIndices(keepArr);
                    vid->indexCount = static_cast<std::uint32_t>(keepIdx.size());
                    vid->firstIndex = 0;
                    return false;
                };
                if (auto u16 = vid->indices->data.cast<vsg::ushortArray>()) return runSplit(u16);
                if (auto u32 = vid->indices->data.cast<vsg::uintArray>()) return runSplit(u32);
                return false;
            };
            std::vector<const vsg::StateGroup*> rstack;
            for (auto it = mt->children.begin(); it != mt->children.end();) {
                if (splitRecess(*it, childWorld, rstack)) it = mt->children.erase(it);
                else ++it;
            }
            if (mt->children.empty()) {
                auto& sc = sections[si].node->children;
                sc.erase(std::remove(sc.begin(), sc.end(), vsg::ref_ptr<vsg::Node>(mt)), sc.end());
            }
        }
    }

    // --- Pass 3: Reparent mis-parented mounted child transforms (engine petals, propellers, afterburners, etc.) ---
    struct SampleChildVerts : public vsg::ConstVisitor {
        vsg::dmat4 matrix;
        std::vector<vsg::dvec3> pts;
        explicit SampleChildVerts(const vsg::dmat4& m) : matrix(m) {}
        void apply(const vsg::Object& o) override { o.traverse(*this); }
        void apply(const vsg::Transform& t) override {
            const vsg::dmat4 outer = matrix;
            matrix = t.transform(matrix);
            t.traverse(*this);
            matrix = outer;
        }
        void addArrays(const vsg::BufferInfoList& arrays) {
            if (arrays.empty() || !arrays[0] || !arrays[0]->data) return;
            auto verts = arrays[0]->data.cast<vsg::vec3Array>();
            if (!verts || verts->empty()) return;
            const std::size_t step = std::max<std::size_t>(1, verts->size() / 24);
            for (std::size_t i = 0; i < verts->size() && pts.size() < 64; i += step) {
                const auto& v = verts->at(i);
                pts.push_back(matrix * vsg::dvec3(v.x, v.y, v.z));
            }
        }
        void apply(const vsg::VertexIndexDraw& d) override { addArrays(d.arrays); }
        void apply(const vsg::VertexDraw& d) override { addArrays(d.arrays); }
        void apply(const vsg::Geometry& g) override { addArrays(g.arrays); }
    };

    for (std::size_t si = 0; si < numSec; ++si) {
        for (const auto& mt : origChildren[si]) {
            // Skip nodes already removed in Pass 2.
            auto& srcChildren = sections[si].node->children;
            if (std::find(srcChildren.begin(), srcChildren.end(), vsg::ref_ptr<vsg::Node>(mt)) == srcChildren.end()) continue;
            std::string cname;
            if (!mt->getValue("name", cname) || cname.empty()) continue;
            if (cname.rfind("fsim:cover:", 0) == 0 || cname.rfind("fsim:bay:", 0) == 0 ||
                cname.rfind("fsim:breakcap", 0) == 0 || cname.find("recess") != std::string::npos)
                continue;

            const vsg::dmat4 childWorld = sections[si].inModel * mt->matrix;
            SampleChildVerts sampler(childWorld);
            for (const auto& ch : mt->children)
                if (ch) ch->accept(sampler);
            if (sampler.pts.empty()) {
                sampler.pts.push_back(childWorld * vsg::dvec3(0.0, 0.0, 0.0));
            }

            const double ownDist = minDistToSection(sampler.pts, si);
            std::size_t bestS = si;
            double bestD = ownDist;
            for (std::size_t s = 0; s < numSec; ++s) {
                if (s == si) continue;
                const double d = minDistToSection(sampler.pts, s);
                if (d < bestD) { bestD = d; bestS = s; }
            }
            if (bestS != si && bestD < 0.65 && ownDist > std::max(0.55, 2.0 * bestD)) {
                mt->matrix = vsg::inverse(sections[bestS].inModel) * childWorld;
                srcChildren.erase(std::remove(srcChildren.begin(), srcChildren.end(), vsg::ref_ptr<vsg::Node>(mt)), srcChildren.end());
                sections[bestS].node->addChild(mt);
            }
        }
    }
}

void prepareLoadedModel(vsg::Node& model) {
    repairDisconnectedSectionIslands(model);
    TagSectionBreakCaps tagCaps;
    model.accept(tagCaps);
}

/// The widest point of a node's children across its own x axis (their
/// geometry in its frame): how big a jet an afterburner node's flame mesh is
/// drawn for.
vsg::dvec2 radiusAcrossX(const vsg::Group& node) {
    vsg::ComputeBounds bounds;
    for (const auto& child : node.children) child->accept(bounds);
    if (!bounds.bounds.valid()) return vsg::dvec2(0.0, 0.0);
    const auto& b = bounds.bounds;
    return vsg::dvec2(std::max(std::abs(b.min.y), std::abs(b.max.y)), std::max(std::abs(b.min.z), std::abs(b.max.z)));
}

/// Every node named fsim:<channel>[:<gain>], and the nodes on the paths down
/// to them (the "spine" a vehicle needs its own copy of).
class FindJoints : public vsg::Visitor {
public:
    std::vector<VehicleVisuals::Joint> joints;
    std::set<const vsg::Object*> spine;
    std::vector<std::string> malformed;
    std::vector<vsg::MatrixTransform*> covers; ///< fsim:cover:<bay>: a bay shut, for the radar cross section - not drawn

    void apply(vsg::Object& o) override { descend(o); }

    void apply(vsg::MatrixTransform& t) override {
        const vsg::dmat4 outer = matrix_;
        matrix_ = matrix_ * t.matrix;
        std::string name;
        if (t.getValue("name", name) && name.rfind("fsim:cover:", 0) == 0) {
            covers.push_back(&t);
            matrix_ = outer;
            return;
        }
        if (t.getValue("name", name) && isJointName(name)) {
            VehicleVisuals::Joint joint;
            if (VehicleVisuals::Joint::parse(name, joint)) {
                joint.node = &t;
                joint.rest = t.matrix;
                joint.inModel = matrix_;
                joint.parentJoint = jointStack_.empty() ? -1 : jointStack_.back();
                joint.preJoint = jointStack_.empty()
                                     ? outer
                                     : (vsg::inverse(joints[static_cast<std::size_t>(joint.parentJoint)].inModel) * outer);
                if (joint.kind == VehicleVisuals::Joint::Afterburner) {
                    const vsg::dvec2 across = radiusAcrossX(t);
                    joint.radius = std::max(across.x, across.y);
                    joint.radiusY = across.x;
                    joint.radiusZ = across.y;
                }
                const int thisIdx = static_cast<int>(joints.size());
                joints.push_back(joint);
                spine.insert(path_.begin(), path_.end());
                spine.insert(&t);
                jointStack_.push_back(thisIdx);
                descend(t);
                jointStack_.pop_back();
                matrix_ = outer;
                return;
            } else {
                malformed.push_back(name);
            }
        }
        descend(t);
        matrix_ = outer;
    }

private:
    void descend(vsg::Object& o) {
        path_.push_back(&o);
        o.traverse(*this);
        path_.pop_back();
    }
    std::vector<const vsg::Object*> path_;
    std::vector<int> jointStack_;
    vsg::dmat4 matrix_;
};

/// A model's extent in its own frame, and its widest point to the right: the
/// wing tip, for a model that does not say where its wing is. The exhaust
/// flames' meshes are left out - they are not the airframe.
class Extent : public vsg::ConstVisitor {
public:
    vsg::dbox box;

    /// The tip: of the points furthest out to the right (within 3 cm), the
    /// one furthest aft - where a trailing edge ends.
    vsg::dvec3 widest() const {
        vsg::dvec3 best(0.0, 0.0, 0.0);
        bool found = false;
        for (const auto& p : right_)
            if (p.y > box.max.y - 0.03 && (!found || p.x < best.x)) {
                best = p;
                found = true;
            }
        return best;
    }

    /// Detect symmetric X-configured (+/-45 deg) missile fins from outer-span vertices so condensation trails attach
    /// to all four actual fin tips rather than a synthetic single horizontal wing.
    VehicleVisuals::Shape::CruciformFins cruciformFins() const {
        VehicleVisuals::Shape::CruciformFins out;
        if (!box.valid() || right_.empty()) return out;
        const double maxY = box.max.y;
        if (!(maxY > 0.04 && maxY < 2.0)) return out;
        const double tolY = std::min(0.015, 0.08 * maxY);
        std::vector<vsg::dvec3> upper, lower;
        for (const auto& p : right_) {
            if (p.y < maxY - tolY) continue;
            if (p.z < -0.02) upper.push_back(p);
            else if (p.z > 0.02) lower.push_back(p);
        }
        if (upper.size() < 2 || lower.size() < 2) return out;
        auto forwardCluster = [](std::vector<vsg::dvec3>& pts, double& leX, double& teX, double& tipY, double& tipZ) -> bool {
            std::sort(pts.begin(), pts.end(), [](const vsg::dvec3& a, const vsg::dvec3& b) { return a.x > b.x; });
            std::size_t end = 1;
            while (end < pts.size() && (pts[end - 1].x - pts[end].x) <= 0.75) ++end;
            if (end < 2) return false;
            leX = pts[0].x;
            teX = pts[end - 1].x;
            double maxLocalY = 0.0;
            for (std::size_t i = 0; i < end; ++i) maxLocalY = std::max(maxLocalY, pts[i].y);
            double sumY = 0.0, sumZ = 0.0;
            int cnt = 0;
            for (std::size_t i = 0; i < end; ++i) {
                if (pts[i].y >= maxLocalY - 0.006) {
                    sumY += pts[i].y;
                    sumZ += pts[i].z;
                    ++cnt;
                }
            }
            if (cnt == 0) return false;
            tipY = sumY / cnt;
            tipZ = sumZ / cnt;
            return true;
        };
        double uLe = 0.0, uTe = 0.0, uY = 0.0, uZ = 0.0;
        double lLe = 0.0, lTe = 0.0, lY = 0.0, lZ = 0.0;
        if (!forwardCluster(upper, uLe, uTe, uY, uZ) || !forwardCluster(lower, lLe, lTe, lY, lZ)) return out;
        if (std::abs(uZ + lZ) > 0.06 || std::abs(uLe - lLe) > 0.15) return out;
        if (std::abs(uZ) < 0.35 * maxY || std::abs(uZ) > 1.65 * maxY) return out;
        // Measure cylindrical fuselage radius on the horizontal midplane (away from the +/-45 deg fins).
        const double xSpan = box.max.x - box.min.x;
        const double midXLo = box.min.x + 0.2 * xSpan, midXHi = box.max.x - 0.2 * xSpan;
        const double zBand = std::max(0.012, 0.06 * maxY);
        double bodyR = 0.0;
        for (const auto& p : right_) {
            if (p.x >= midXLo && p.x <= midXHi && std::abs(p.z) <= zBand) bodyR = std::max(bodyR, p.y);
        }
        if (!(bodyR > 0.015 && bodyR < 0.85 * maxY)) bodyR = std::clamp(0.03 * std::max(xSpan, 1.0), 0.04, 0.45 * maxY);
        out.valid = true;
        out.tipLeX = 0.5 * (uLe + lLe);
        out.tipChord = std::max(0.5 * ((uLe - uTe) + (lLe - lTe)), 0.04);
        out.tipY = 0.5 * (uY + lY);
        out.upperTipZ = uZ;
        out.lowerTipZ = lZ;
        out.bodyRadius = bodyR;
        return out;
    }

    void apply(const vsg::Object& o) override { o.traverse(*this); }
    void apply(const vsg::Transform& t) override {
        const vsg::dmat4 outer = matrix_;
        matrix_ = t.transform(matrix_);
        t.traverse(*this);
        matrix_ = outer;
    }
    void apply(const vsg::MatrixTransform& t) override {
        if (isExhaustNode(t)) return;
        apply(static_cast<const vsg::Transform&>(t));
    }
    void apply(const vsg::VertexIndexDraw& d) override { points(d.arrays); }
    void apply(const vsg::VertexDraw& d) override { points(d.arrays); }
    void apply(const vsg::Geometry& g) override { points(g.arrays); }

private:
    void points(const vsg::BufferInfoList& arrays) {
        if (arrays.empty() || !arrays[0]) return;
        auto vertices = arrays[0]->data.cast<vsg::vec3Array>();
        if (!vertices) return;
        for (const auto& v : *vertices) {
            const vsg::dvec3 p = matrix_ * vsg::dvec3(v.x, v.y, v.z);
            box.add(p);
            if (p.y > 0.0) right_.push_back(p);
        }
    }
    vsg::dmat4 matrix_;
    std::vector<vsg::dvec3> right_;
};

/// Flattens a loaded model to transform + draw pairs with white vertex
/// colours. The segmentation pass paints a whole vehicle one colour, so the
/// model's own state (pipelines, textures, materials) has to go, and so do
/// its vertex colours - the flat shader writes `vsg_Color * material`, and
/// anything but white would corrupt the id.
class StripState : public vsg::ConstVisitor {
public:
    vsg::ref_ptr<vsg::Group> result = vsg::Group::create();
    std::size_t skipped = 0; ///< draws whose arrays the flat pipeline cannot bind

    void apply(const vsg::Object& o) override { o.traverse(*this); }

    void apply(const vsg::Transform& t) override {
        const vsg::dmat4 outer = matrix_;
        matrix_ = t.transform(matrix_);
        t.traverse(*this);
        matrix_ = outer;
    }

    /// A moving part stays a transform of its own, named as in the model and
    /// holding everything above it, so each vehicle's copy can still turn it.
    /// An exhaust's flame is left out: it is gas, not the vehicle, and a
    /// vehicle's id covers what a camera would see of the vehicle itself.
    void apply(const vsg::MatrixTransform& t) override {
        if (isExhaustNode(t)) return;
        std::string name;
        if (!t.getValue("name", name) || !isJointName(name)) {
            apply(static_cast<const vsg::Transform&>(t));
            return;
        }
        auto joint = vsg::MatrixTransform::create(t.transform(matrix_));
        joint->setValue("name", name);
        result->addChild(joint);
        const vsg::dmat4 outer = matrix_;
        const auto outerResult = result;
        matrix_ = vsg::dmat4();
        result = joint;
        t.traverse(*this);
        result = outerResult;
        matrix_ = outer;
    }

    void apply(const vsg::VertexIndexDraw& d) override {
        vsg::DataList arrays;
        if (!whiteArrays(d.arrays, arrays)) {
            ++skipped;
            return;
        }
        auto draw = vsg::VertexIndexDraw::create();
        draw->assignArrays(arrays);
        if (d.indices && d.indices->data) draw->assignIndices(d.indices->data);
        draw->indexCount = d.indexCount;
        draw->instanceCount = d.instanceCount;
        draw->firstIndex = d.firstIndex;
        draw->vertexOffset = d.vertexOffset;
        draw->firstInstance = d.firstInstance;
        add(draw);
    }

    void apply(const vsg::VertexDraw& d) override {
        vsg::DataList arrays;
        if (!whiteArrays(d.arrays, arrays)) {
            ++skipped;
            return;
        }
        auto draw = vsg::VertexDraw::create();
        draw->assignArrays(arrays);
        draw->vertexCount = d.vertexCount;
        draw->instanceCount = d.instanceCount;
        draw->firstVertex = d.firstVertex;
        draw->firstInstance = d.firstInstance;
        add(draw);
    }

private:
    /// The flat pipeline binds vsg_Vertex (vec3), vsg_Normal (vec3),
    /// vsg_TexCoord0 (vec2) and vsg_Color (vec4), in that order. A draw that
    /// supplies anything else is left out rather than drawn with a wrong id.
    ///
    /// The colours are replaced by one white entry per *vertex*: a glTF model
    /// with no COLOR_0 carries a single-element colour array bound per
    /// instance, and reading that per vertex would feed the shader whatever
    /// lies past its end. Normals and texture coordinates a model leaves out
    /// come the same way (one vec3Value / vec2Value per instance, from
    /// vsgXchange's glTF reader) and get one default entry per vertex too.
    static bool whiteArrays(const vsg::BufferInfoList& in, vsg::DataList& out) {
        if (in.size() != 4) return false;
        for (const auto& a : in) {
            if (!a || !a->data) return false;
            out.push_back(a->data);
        }
        auto vertices = out[0].cast<vsg::vec3Array>();
        if (!vertices) {
            out.clear();
            return false;
        }
        const std::size_t n = vertices->size();
        auto normals = out[1].cast<vsg::vec3Array>();
        auto texcoords = out[2].cast<vsg::vec2Array>();
        const bool known = (normals || out[1].cast<vsg::vec3Value>()) && (texcoords || out[2].cast<vsg::vec2Value>()) &&
                           (out[3].cast<vsg::vec4Array>() || out[3].cast<vsg::vec4Value>());
        if (!known) {
            out.clear();
            return false;
        }
        if (!normals || normals->size() != n) out[1] = vsg::vec3Array::create(n, vsg::vec3(0.0f, 0.0f, 1.0f));
        if (!texcoords || texcoords->size() != n) out[2] = vsg::vec2Array::create(n, vsg::vec2(0.0f, 0.0f));
        out[3] = vsg::vec4Array::create(n, vsg::vec4(1.0f, 1.0f, 1.0f, 1.0f));
        return true;
    }

    void add(const vsg::ref_ptr<vsg::Node>& draw) {
        auto xf = vsg::MatrixTransform::create(matrix_);
        xf->addChild(draw);
        result->addChild(xf);
    }

    vsg::dmat4 matrix_;
};

/// Flattens a loaded aircraft/missile model to transform + draw pairs carrying only
/// vec3 positions and vec3 normals (zero vertex-buffer copies when normals exist),
/// dropping glTF materials/textures and excluding exhaust flame cones and pitot covers
/// so the Tacview 3-D force-colored Fresnel shader renders crisp silhouettes.
class StripTacview : public vsg::ConstVisitor {
public:
    vsg::ref_ptr<vsg::Group> result = vsg::Group::create();
    std::size_t skipped = 0;

    void apply(const vsg::Object& o) override { o.traverse(*this); }

    void apply(const vsg::Transform& t) override {
        const vsg::dmat4 outer = matrix_;
        matrix_ = t.transform(matrix_);
        t.traverse(*this);
        matrix_ = outer;
    }

    void apply(const vsg::MatrixTransform& t) override {
        if (isExhaustNode(t)) return;
        std::string name;
        if (t.getValue("name", name)) {
            if (name.rfind("fsim:cover:", 0) == 0) return;
            if (isJointName(name)) {
                auto joint = vsg::MatrixTransform::create(t.transform(matrix_));
                joint->setValue("name", name);
                result->addChild(joint);
                const vsg::dmat4 outer = matrix_;
                const auto outerResult = result;
                matrix_ = vsg::dmat4();
                result = joint;
                t.traverse(*this);
                result = outerResult;
                matrix_ = outer;
                return;
            }
        }
        apply(static_cast<const vsg::Transform&>(t));
    }

    void apply(const vsg::VertexIndexDraw& d) override {
        vsg::DataList arrays;
        if (!posNormalArrays(d.arrays, arrays)) {
            ++skipped;
            return;
        }
        auto draw = vsg::VertexIndexDraw::create();
        draw->assignArrays(arrays);
        if (d.indices && d.indices->data) draw->assignIndices(d.indices->data);
        draw->indexCount = d.indexCount;
        draw->instanceCount = d.instanceCount;
        draw->firstIndex = d.firstIndex;
        draw->vertexOffset = d.vertexOffset;
        draw->firstInstance = d.firstInstance;
        add(draw);
    }

    void apply(const vsg::VertexDraw& d) override {
        vsg::DataList arrays;
        if (!posNormalArrays(d.arrays, arrays)) {
            ++skipped;
            return;
        }
        auto draw = vsg::VertexDraw::create();
        draw->assignArrays(arrays);
        draw->vertexCount = d.vertexCount;
        draw->instanceCount = d.instanceCount;
        draw->firstVertex = d.firstVertex;
        draw->firstInstance = d.firstInstance;
        add(draw);
    }

private:
    static bool posNormalArrays(const vsg::BufferInfoList& in, vsg::DataList& out) {
        if (in.empty() || !in[0] || !in[0]->data) return false;
        auto vertices = in[0]->data.cast<vsg::vec3Array>();
        if (!vertices || vertices->empty()) return false;
        const std::size_t n = vertices->size();

        vsg::ref_ptr<vsg::Data> normals;
        if (in.size() >= 2 && in[1] && in[1]->data) {
            if (auto nArr = in[1]->data.cast<vsg::vec3Array>(); nArr && nArr->size() == n) {
                normals = nArr; // zero-copy reuse of existing vertex normals
            } else if (auto nVal = in[1]->data.cast<vsg::vec3Value>()) {
                normals = vsg::vec3Array::create(n, nVal->value());
            }
        }
        if (!normals) {
            normals = vsg::vec3Array::create(n, vsg::vec3(0.0f, 0.0f, 1.0f));
        }
        out.push_back(vertices);
        out.push_back(normals);
        return true;
    }

    void add(const vsg::ref_ptr<vsg::Node>& draw) {
        auto xf = vsg::MatrixTransform::create(matrix_);
        xf->addChild(draw);
        result->addChild(xf);
    }

    vsg::dmat4 matrix_;
};

} // namespace

VehicleVisuals::VehicleVisuals(std::size_t count, const Settings& settings, vsg::ref_ptr<vsg::Options> options)
    : settings_(settings), options_(options), ellipsoid_(vsg::EllipsoidModel::create()) {
    root_ = vsg::Group::create();
    for (const auto& dir : settings.modelDirs) readStandIns(dir / "models.txt", standIns_); // the first directory wins
    if (settings.exhaust) {
        exhaust_ = std::make_unique<Exhaust>(count, options);
        exhaustOn_ = exhaust_->valid();
        flameCompiled_.assign(count * Exhaust::kPerSlot, 0);
    }
    tireShaders_ = std::make_unique<TireShaderLibrary>();
    tacviewShaders_ = std::make_unique<TacviewEntityShaderLibrary>();

    bool loaded = false;
    if (!settings.modelPath.empty()) default_.normal = loadModel(settings, options);
    if (default_.normal) {
        prepareLoadedModel(*default_.normal);
        default_.highlighted = default_.normal; // a loaded model keeps its look; the label marks the selection
        loaded = true;
    } else {
        default_.normal = buildPlaceholder(settings, vsg::vec4(0.85f, 0.85f, 0.9f, 1.0f));
        default_.highlighted = buildPlaceholder(settings, vsg::vec4(1.0f, 0.55f, 0.1f, 1.0f));
    }

    default_.rig = Rig::find(default_.normal);
    default_.aircraftStem = extractAircraftStem(settings.modelPath);
    default_.maxOleoTravelM.fill(0.45);
    default_.wheelMeshes.resize(default_.rig.joints.size());
    default_.wheelProfiles.resize(default_.rig.joints.size());
    for (std::size_t j = 0; j < default_.rig.joints.size(); ++j) {
        const auto& jt = default_.rig.joints[j];
        if (jt.kind != Joint::Wheel || !jt.node) continue;
        const bool isNose = (jt.wheel == 0 && default_.aircraftStem != "u2s" &&
                             default_.aircraftStem != "b52h" && default_.aircraftStem != "uh60");
        const TireProfile prof = resolveTireProfile(default_.aircraftStem, jt.wheel, jt.wheelRadius);
        const MeasuredWheelAxle measured = measureWheelAxle(*jt.node, jt.wheelRadius);
        default_.wheelMeshes[j] = buildDetailedWheelMesh(measured, prof, isNose);
        default_.wheelProfiles[j] = prof;
        if (jt.wheel >= 0 && jt.wheel < sim::VehicleState::kMaxWheels) {
            default_.maxOleoTravelM[static_cast<std::size_t>(jt.wheel)] =
                std::clamp(0.85 * jt.wheelRadius, 0.025, 0.45);
        }
    }
    for (const auto& jt : default_.rig.joints) {
        if (jt.kind != Joint::Oleo || jt.wheel < 0 || jt.wheel >= sim::VehicleState::kMaxWheels) continue;
        const vsg::dvec3 t(jt.rest[3][0], jt.rest[3][1], jt.rest[3][2]);
        const double strutVert = vsg::length(t) / std::max(std::abs(jt.gain), 0.25);
        const double physLimit = std::clamp(0.36 * strutVert, 0.005, 0.45);
        auto& slot = default_.maxOleoTravelM[static_cast<std::size_t>(jt.wheel)];
        slot = std::min(slot, physLimit);
    }
    default_.shape = measure(default_.normal, default_.rig, settings);
    default_.shape.valid = loaded;
    default_.tacviewGeometry = stripTacviewGeometry(default_.normal);
    default_.tacviewRig = Rig::find(default_.tacviewGeometry);
    if (settings.segmentation) {
        default_.geometry = stripState(default_.normal);
        default_.geometryRig = Rig::find(default_.geometry);
        segRoot_ = vsg::Group::create();
        segTransforms_.reserve(count);
        segSwitch_.reserve(count);
        segState_.reserve(count);
    }

    transforms_.reserve(count);
    highlight_.reserve(count);
    poses_.resize(count);
    visible_.assign(count, 1);
    hullRetired_.assign(count, 0);
    deform_.assign(count, {});
    cgGroundOffsetM_.assign(count, 0.0);
    cgGroundHasOffset_.assign(count, 0u);
    cgGroundLastSimTimeS_.assign(count, std::numeric_limits<double>::quiet_NaN());
    onMask_.assign(count, vsg::MASK_ALL);
    slotModel_.assign(count, std::string());
    sectionsGone_.assign(count, {});
    sectionOnly_.assign(count, std::string());
    pieceShapes_.assign(count, Shape{});
    slotModels_.assign(count, &default_);
    carried_.assign(count, {});
    stationsShown_.assign(count, {});
    bayOpen_.assign(count, {});
    tailhookPos_.assign(count, 0.0);
    refuelBoomActive_.assign(count, 0u);
    slotForce_.assign(count, TacviewForce::Neutral);
    slotVisualScale_.assign(count, 1.0);
    slotTacviewState_.resize(count);
    slotTacviewUbo_.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        auto transform = vsg::MatrixTransform::create();
        // Shared subgraph under N transforms: one copy of the geometry on the GPU.
        // Child 0 = normal PBR, child 1 = highlighted PBR, child 2 = 3-D Tacview force-colored mesh.
        auto sw = vsg::Switch::create();
        sw->addChild(true, default_.normal);
        sw->addChild(false, default_.highlighted);
        sw->addChild(false, default_.normal);
        transform->addChild(sw);
        auto stores = vsg::Switch::create(); // the stores on its stations, in its body frame
        stores->addChild(true, vsg::Group::create());
        transform->addChild(stores);
        root_->addChild(transform);
        transforms_.push_back(transform);
        highlight_.push_back(sw);
        storeSwitch_.push_back(stores);

        if (!segRoot_) continue;
        // The id colour is per slot, so the StateGroup is too; the stripped
        // geometry under it is shared with every other vehicle on that model.
        FlatGeometrySettings flat;
        flat.diffuse = segmentationColour(i);
        flat.depthWrite = false;                            // the main pass already wrote it
        flat.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL; // ... including these very fragments
        auto state = createFlatStateGroup(flat, options_);
        if (!state) { // no flat pipeline: no segmentation rather than a broken scene
            segRoot_.reset();
            segTransforms_.clear();
            segSwitch_.clear();
            segState_.clear();
            continue;
        }
        if (default_.geometry) state->addChild(default_.geometry);
        auto segSw = vsg::Switch::create();
        segSw->addChild(true, state);
        auto segTransform = vsg::MatrixTransform::create();
        segTransform->addChild(segSw);
        segRoot_->addChild(segTransform);
        segTransforms_.push_back(segTransform);
        segSwitch_.push_back(segSw);
        segState_.push_back(state);
    }
    if (!default_.rig.joints.empty()) {
        for (std::size_t i = 0; i < count; ++i) assign(i, default_);
    } else {
        for (std::size_t i = 0; i < count; ++i) buildSlotTacviewNode(i, default_);
    }
}

VehicleVisuals::~VehicleVisuals() = default;

vsg::vec4 VehicleVisuals::segmentationColour(std::size_t index) {
    // id = slot + 1, little end in red, high end in green: an 8-bit UNORM
    // attachment stores k/255 exactly, so the readback is lossless.
    const unsigned id = static_cast<unsigned>(index) + 1;
    return vsg::vec4(static_cast<float>(id & 0xFFu) / 255.0f, static_cast<float>((id >> 8) & 0xFFu) / 255.0f, 0.0f, 1.0f);
}

namespace {
/// One `<channel>[:<gain>]` term of a joint's name.
bool parseTerm(std::string term, VehicleVisuals::Joint::Channel& channel, double& gain) {
    using J = VehicleVisuals::Joint;
    std::string value;
    if (const auto colon = term.find(':'); colon != std::string::npos) {
        value = term.substr(colon + 1);
        term.resize(colon);
    }
    if (term == "aileron") channel = J::Aileron;
    else if (term == "elevator") channel = J::Elevator;
    else if (term == "rudder") channel = J::Rudder;
    else if (term == "flaps" || term == "flap") channel = J::Flaps;
    else if (term == "speedbrake") channel = J::Speedbrake;
    else return false;
    gain = 1.0;
    if (!value.empty()) {
        char* end = nullptr;
        const double g = std::strtod(value.c_str(), &end);
        if (end == value.c_str() || *end != '\0' || !std::isfinite(g)) return false;
        gain = g;
    }
    return true;
}
} // namespace

namespace {
/// The numbers of `<a>[:<b>...]`, all finite, or false.
bool parseNumbers(const std::string& text, std::vector<double>& out) {
    out.clear();
    if (text.empty()) return true;
    std::size_t begin = 0;
    for (;;) {
        const auto colon = text.find(':', begin);
        const std::string item = text.substr(begin, colon == std::string::npos ? std::string::npos : colon - begin);
        char* end = nullptr;
        const double v = std::strtod(item.c_str(), &end);
        if (item.empty() || end == item.c_str() || *end != '\0' || !std::isfinite(v)) return false;
        out.push_back(v);
        if (colon == std::string::npos) return true;
        begin = colon + 1;
    }
}
} // namespace

bool VehicleVisuals::Joint::parse(const std::string& name, Joint& joint) {
    if (!isJointName(name)) return false;
    std::string terms = name.substr(5);
    joint.mix.clear();
    joint.finHasFallback=false;
    joint.kind = Surface;
    joint.phase = 0.0;
    joint.phaseTime = std::numeric_limits<double>::quiet_NaN();
    if(terms.rfind("fin:",0)==0) {
        const auto pipe=terms.find('|');
        std::vector<double> values;
        if(!parseNumbers(terms.substr(4,pipe==std::string::npos?std::string::npos:pipe-4),values) || values.empty() || values.size()>2 ||
           values[0]<1 || values[0]>std::numeric_limits<std::uint32_t>::max() || values[0]!=std::floor(values[0])) return false;
        joint.kind=Fin; joint.finId=static_cast<std::uint32_t>(values[0]);
        joint.gain=values.size()==2?values[1]:1;
        joint.finAngleRad=std::numeric_limits<double>::quiet_NaN();
        if(pipe!=std::string::npos) {
            const auto fallback=terms.substr(pipe+1);
            if(fallback.empty() || fallback.find('|')!=std::string::npos || fallback.rfind("fin:",0)==0) return false;
            Joint legacy;
            if(!parse("fsim:"+fallback,legacy) || legacy.kind!=Surface) return false;
            joint.finHasFallback=true; joint.finFallbackGain=legacy.gain;
            joint.channel=legacy.channel; joint.mix=std::move(legacy.mix); joint.lo=legacy.lo; joint.hi=legacy.hi;
        }
        return true;
    }
    // a missile's rolleron, spun by the airstream (fsim:rolleron:<radius>), and the disc it blurs into
    // (fsim:rolleron-disc:<radius>); a free-rolling tail (fsim:freeroll:<turns per metre>)
    for (const auto& [prefix, kind] : {std::pair<const char*, Kind>{"rolleron-disc:", RolleronDisc}, {"rolleron:", Rolleron},
                                       {"freeroll:", FreeRoll}}) {
        const std::string p(prefix);
        if (terms.rfind(p, 0) != 0) continue;
        std::vector<double> v;
        if (!parseNumbers(terms.substr(p.size()), v) || v.size() != 1 || !(v[0] > 0.0)) return false;
        joint.kind = kind;
        if (kind == FreeRoll) joint.gain = v[0];
        else joint.wheelRadius = v[0];
        joint.blurred = false;
        return true;
    }
    // internal breakup section cross-section cap (tagged at load time; hidden on intact aircraft & intact sections)
    if (terms == "breakcap" || terms.rfind("breakcap:", 0) == 0) {
        joint.kind = BreakCap;
        joint.section = terms.size() > 9 ? terms.substr(9) : std::string();
        return true;
    }
    // a breakup section of the airframe: fsim:section:<name>
    if (terms.rfind("section:", 0) == 0) {
        if (terms.size() <= 8) return false;
        joint.kind = Section;
        joint.section = terms.substr(8);
        return true;
    }
    // a tanker's static stowed flying boom: fsim:stowed_boom (visible while stowed; hidden when live boom deploys)
    if (terms == "stowed_boom") {
        joint.kind = StowedBoom;
        joint.shown = true;
        return true;
    }
    // an arrester tailhook: fsim:tailhook:<deg> or fsim:hook:<deg>, rotated about its hinge x axis as hook deploys 0..1
    if (terms.rfind("tailhook:", 0) == 0 || terms.rfind("hook:", 0) == 0) {
        const std::size_t skip = terms.rfind("tailhook:", 0) == 0 ? 9u : 5u;
        std::vector<double> v;
        if (!parseNumbers(terms.substr(skip), v) || v.size() != 1) return false;
        joint.kind = Tailhook;
        joint.gearRad = v[0] * 3.14159265358979323846 / 180.0;
        joint.opening = 0.0;
        return true;
    }
    // a weapon bay's door: fsim:bay:<bay>:<deg>, turned deg (about its hinge, its x axis) as the bay's doors open
    if (terms.rfind("bay:", 0) == 0) {
        std::vector<double> v;
        if (!parseNumbers(terms.substr(4), v) || v.size() != 2 || v[0] < 1.0 || v[0] != std::floor(v[0])) return false;
        joint.kind = BayDoor;
        joint.bay = static_cast<int>(v[0]);
        joint.gearRad = v[1] * 3.14159265358979323846 / 180.0;
        joint.opening = 0.0;
        return true;
    }
    // a store station's carriage: fsim:station:<n>, shown once a store has been there
    if (terms.rfind("station:", 0) == 0) {
        std::vector<double> v;
        if (!parseNumbers(terms.substr(8), v) || v.size() != 1 || v[0] < 0.0 || v[0] != std::floor(v[0])) return false;
        joint.kind = Station;
        joint.station = static_cast<int>(v[0]);
        joint.shown = false;
        return true;
    }
    // a landing gear's leg or door: fsim:gear:<deg>[:<g0>:<g1>]
    if (terms.rfind("gear:", 0) == 0) {
        std::vector<double> v;
        if (!parseNumbers(terms.substr(5), v) || (v.size() != 1 && v.size() != 3)) return false;
        joint.kind = Gear;
        joint.gearRad = v[0] * 3.14159265358979323846 / 180.0;
        joint.g0 = v.size() == 3 ? v[1] : 1.0;
        joint.g1 = v.size() == 3 ? v[2] : 0.0;
        return joint.g0 != joint.g1;
    }
    // a leading-edge flap: fsim:lef[:<gain>][@<lo>,<hi>], as the aircraft's
    // flight controls move it (VehicleState::leadingEdgeFlapRad)
    if (terms == "lef" || terms.rfind("lef:", 0) == 0 || terms.rfind("lef@", 0) == 0) {
        joint.lo = -std::numeric_limits<double>::infinity();
        joint.hi = std::numeric_limits<double>::infinity();
        if (const auto at = terms.find('@'); at != std::string::npos) {
            std::vector<double> stops;
            std::string s = terms.substr(at + 1);
            std::replace(s.begin(), s.end(), ',', ':');
            if (!parseNumbers(s, stops) || stops.size() != 2 || !(stops[0] < stops[1])) return false;
            joint.lo = stops[0] * 3.14159265358979323846 / 180.0;
            joint.hi = stops[1] * 3.14159265358979323846 / 180.0;
            terms.resize(at);
        }
        std::vector<double> v;
        if (!parseNumbers(terms.size() > 3 ? terms.substr(4) : std::string(), v) || v.size() > 1) return false;
        joint.kind = LeadingEdge;
        joint.gain = v.empty() ? 1.0 : v[0];
        return true;
    }
    // a wheeled gear unit's parts, by its index among the aircraft's wheels
    // (VehicleState::wheel*): fsim:oleo:<wheel>[:<gain>] slides along its x
    // axis by the strut's compression (times the gain), fsim:steer:<wheel>
    // turns about it by the steering angle, fsim:wheel:<wheel>:<radius> rolls
    // about it at the wheel's speed
    if (terms.rfind("oleo:", 0) == 0 || terms.rfind("steer:", 0) == 0 || terms.rfind("wheel:", 0) == 0) {
        const auto colon = terms.find(':');
        const std::string what = terms.substr(0, colon);
        std::vector<double> v;
        if (!parseNumbers(terms.substr(colon + 1), v) || v.empty()) return false;
        if (v[0] < 0.0 || v[0] >= sim::VehicleState::kMaxWheels || v[0] != std::floor(v[0])) return false;
        joint.wheel = static_cast<int>(v[0]);
        if (what == "oleo") {
            if (v.size() > 2) return false;
            joint.kind = Oleo;
            joint.gain = v.size() == 2 ? v[1] : 1.0;
        } else if (what == "steer") {
            if (v.size() != 1) return false;
            joint.kind = Steer;
        } else {
            if (v.size() != 2 || !(v[1] > 0.0)) return false;
            joint.kind = Wheel;
            joint.wheelRadius = v[1];
        }
        return true;
    }
    // a nozzle petal: fsim:nozzle:<engine>:<deg wide open>
    if (terms.rfind("nozzle:", 0) == 0) {
        std::vector<double> v;
        if (!parseNumbers(terms.substr(7), v) || v.size() != 2) return false;
        if (v[0] < 0.0 || v[0] >= sim::VehicleState::kMaxEngines || v[0] != std::floor(v[0])) return false;
        joint.kind = Nozzle;
        joint.engine = static_cast<int>(v[0]);
        joint.nozzleRad = v[1] * 3.14159265358979323846 / 180.0;
        return true;
    }
    // a rotor's blur: fsim:disc:<engine>:<rpm> shows while that engine turns at
    // the rpm or more, fsim:blades:<engine>:<rpm> (the blades it stands for) below it
    if (terms.rfind("disc:", 0) == 0 || terms.rfind("blades:", 0) == 0) {
        const bool disc = terms[0] == 'd';
        std::vector<double> v;
        if (!parseNumbers(terms.substr(disc ? 5 : 7), v) || v.size() != 2 || !(v[1] > 0.0)) return false;
        if (v[0] < 0.0 || v[0] >= sim::VehicleState::kMaxEngines || v[0] != std::floor(v[0])) return false;
        joint.kind = disc ? Disc : Blades;
        joint.engine = static_cast<int>(v[0]);
        joint.blurRpm = v[1];
        joint.blurred = false;
        return true;
    }
    // a propeller: fsim:propeller:<engine>, at that engine's rpm
    if (terms.rfind("propeller:", 0) == 0) {
        std::vector<double> v;
        if (!parseNumbers(terms.substr(10), v) || v.size() != 1) return false;
        if (v[0] < 0.0 || v[0] >= sim::VehicleState::kMaxEngines || v[0] != std::floor(v[0])) return false;
        joint.kind = Propeller;
        joint.engine = static_cast<int>(v[0]);
        return true;
    }
    // an exhaust plume: fsim:afterburner[:<engine>]
    if (terms == "afterburner" || terms.rfind("afterburner:", 0) == 0) {
        std::vector<double> v;
        if (!parseNumbers(terms.size() > 11 ? terms.substr(12) : std::string(), v) || v.size() > 1) return false;
        const double e = v.empty() ? 0.0 : v[0];
        if (e < 0.0 || e >= static_cast<double>(ipc::kTacticalMaxEnginesV1) || e != std::floor(e)) return false;
        joint.kind = Afterburner;
        joint.engine = static_cast<int>(e);
        return true;
    }
    joint.lo = -std::numeric_limits<double>::infinity();
    joint.hi = std::numeric_limits<double>::infinity();
    if (const auto at = terms.find('@'); at != std::string::npos) {
        // @<lo>,<hi>: the part's stops, degrees
        const std::string stops = terms.substr(at + 1);
        terms.resize(at);
        const char* p = stops.c_str();
        char* end = nullptr;
        const double lo = std::strtod(p, &end);
        if (end == p || *end != ',') return false;
        p = end + 1;
        const double hi = std::strtod(p, &end);
        if (end == p || *end != '\0' || !std::isfinite(lo) || !std::isfinite(hi) || !(lo < hi)) return false;
        constexpr double kRad = 3.14159265358979323846 / 180.0;
        joint.lo = lo * kRad;
        joint.hi = hi * kRad;
    }
    std::size_t begin = 0;
    for (bool first = true;; first = false) {
        const auto plus = terms.find('+', begin);
        Channel channel = Aileron;
        double gain = 1.0;
        if (!parseTerm(terms.substr(begin, plus == std::string::npos ? std::string::npos : plus - begin), channel, gain))
            return false;
        if (first) {
            joint.channel = channel;
            joint.gain = gain;
        } else {
            joint.mix.emplace_back(channel, gain);
        }
        if (plus == std::string::npos) return true;
        begin = plus + 1;
    }
}

double VehicleVisuals::Joint::turn(double perSecond, double simTime) {
    // over the sim's time since the last frame; held still when the clock
    // stops or jumps (pause, a reset, a replay's seek)
    if (std::isfinite(simTime)) {
        const double dt = std::isfinite(phaseTime) ? simTime - phaseTime : 0.0;
        if (dt > 0.0 && dt < 1.0 && std::isfinite(perSecond)) phase += perSecond * dt;
        phase -= std::floor(phase);
        phaseTime = simTime;
    }
    return phase;
}

vsg::dmat4 VehicleVisuals::Joint::matrix(const sim::VehicleState& s) {
    if(kind==Fin) {
        if(std::isfinite(finAngleRad)) return rest*vsg::rotate(gain*finAngleRad,vsg::dvec3(1,0,0));
        if(!finHasFallback) return rest;
        // Approximate authored legacy mixer only when actual data is unavailable.
    }
    // (what is not shown shrinks to its origin, the matrix still invertible)
    if (kind == Station || kind == StowedBoom) return shown ? rest : rest * vsg::scale(1e-4, 1e-4, 1e-4);
    if (kind == Section || kind == BreakCap) return rest; // (whole)
    if (kind == BayDoor || kind == Tailhook) return rest * vsg::rotate(gearRad * std::clamp(opening, 0.0, 1.0), vsg::dvec3(1.0, 0.0, 0.0));
    if (kind == Rolleron || kind == RolleronDisc || kind == FreeRoll) {
        const double v = std::isfinite(s.airspeedTrueMs) ? std::max(s.airspeedTrueMs, 0.0) : 0.0;
        if (kind == FreeRoll)
            return rest * vsg::rotate(2.0 * 3.14159265358979323846 * turn(gain * v, s.simTime), vsg::dvec3(1.0, 0.0, 0.0));
        const double perSecond = kRolleronRim * v / (2.0 * 3.14159265358979323846 * wheelRadius);
        blurred = perSecond >= (blurred ? 0.95 : 1.0) * kBlurTurns;
        if (kind == RolleronDisc) return blurred ? rest : rest * vsg::scale(1e-4, 1e-4, 1e-4);
        if (blurred) return rest * vsg::scale(1e-4, 1e-4, 1e-4);
        return rest * vsg::rotate(2.0 * 3.14159265358979323846 * turn(perSecond, s.simTime), vsg::dvec3(1.0, 0.0, 0.0));
    }
    if (kind == Gear) {
        const double g = std::isfinite(s.gearPosition) ? s.gearPosition : 1.0;
        const double t = std::clamp((g - g0) / (g1 - g0), 0.0, 1.0);
        return rest * vsg::rotate(gearRad * t, vsg::dvec3(1.0, 0.0, 0.0));
    }
    if (kind == LeadingEdge) {
        const double d = std::isfinite(s.leadingEdgeFlapRad) ? s.leadingEdgeFlapRad : 0.0;
        return rest * vsg::rotate(std::clamp(gain * d, lo, hi), vsg::dvec3(1.0, 0.0, 0.0));
    }
    const bool engineOk = engine < s.engineCount;
    if (kind == Propeller) {
        const double rpm = engineOk && std::isfinite(s.engineRpm[engine]) ? std::abs(s.engineRpm[engine]) : 0.0;
        return rest * vsg::rotate(2.0 * 3.14159265358979323846 * turn(rpm / 60.0, s.simTime), vsg::dvec3(1.0, 0.0, 0.0));
    }
    if (kind == Disc || kind == Blades) {
        const double rpm = engineOk && std::isfinite(s.engineRpm[engine]) ? std::abs(s.engineRpm[engine]) : 0.0;
        blurred = rpm >= (blurred ? 0.95 : 1.0) * blurRpm;
        // what is not shown shrinks to its origin (to nothing drawn), the matrix still invertible
        return (kind == Disc) == blurred ? rest : rest * vsg::scale(1e-4, 1e-4, 1e-4);
    }
    const bool wheelOk = wheel < s.wheelCount;
    if (kind == Oleo) {
        const double c = wheelOk && std::isfinite(s.wheelCompressionM[wheel]) ? std::max(s.wheelCompressionM[wheel], 0.0) : 0.0;
        return rest * vsg::translate(gain * c, 0.0, 0.0);
    }
    if (kind == Steer) {
        const double a = wheelOk && std::isfinite(s.wheelSteerRad[wheel]) ? s.wheelSteerRad[wheel] : 0.0;
        return rest * vsg::rotate(a, vsg::dvec3(1.0, 0.0, 0.0));
    }
    if (kind == Wheel) {
        const double v = wheelOk && std::isfinite(s.wheelSpeedMs[wheel]) ? s.wheelSpeedMs[wheel] : 0.0;
        const double perSecond = v / (2.0 * 3.14159265358979323846 * wheelRadius);
        return rest * vsg::rotate(2.0 * 3.14159265358979323846 * turn(perSecond, s.simTime), vsg::dvec3(1.0, 0.0, 0.0));
    }
    if (kind == Nozzle) {
        // the nozzle as the engine model has it: shut at military power, open
        // at idle and with the afterburner lit
        const double n = engineOk && std::isfinite(s.nozzlePosition[engine]) ? std::clamp(s.nozzlePosition[engine], 0.0, 1.0) : 0.0;
        return rest * vsg::rotate(nozzleRad * n, vsg::dvec3(1.0, 0.0, 0.0));
    }
    if (kind == Afterburner) {
        const double a = engineOk && std::isfinite(s.afterburner[engine]) ? std::clamp(s.afterburner[engine], 0.0, 1.0) : 0.0;
        if (a <= 0.0) return rest * vsg::scale(0.0, 0.0, 0.0);
        return rest * vsg::scale(0.35 + 0.65 * a, 0.6 + 0.4 * a, 0.6 + 0.4 * a);
    }
    const auto of = [&s](Channel c) {
        double d = 0.0;
        switch (c) {
        case Aileron: d = s.aileronRad; break;
        case Elevator: d = s.elevatorRad; break;
        case Rudder: d = s.rudderRad; break;
        case Flaps: d = s.flapsRad; break;
        case Speedbrake: d = s.speedbrakePosition; break;
        }
        return std::isfinite(d) ? d : 0.0;
    };
    double angle = (kind==Fin?finFallbackGain:gain) * of(channel);
    for (const auto& [c, g] : mix) angle += g * of(c);
    angle = std::clamp(angle, lo, hi);
    return rest * vsg::rotate(angle, vsg::dvec3(1.0, 0.0, 0.0));
}

VehicleVisuals::Rig VehicleVisuals::Rig::find(const vsg::ref_ptr<vsg::Node>& graph) {
    Rig rig;
    if (!graph) return rig;
    auto finder = vsg::visit<FindJoints>(graph);
    for (auto* cover : finder.covers) cover->children.clear(); // (the radar's, not the eye's)
    for (const auto& name : finder.malformed)
        LOG_WARN("world") << "model node '" << name
                          << "' is not a moving part (fsim:aileron|elevator|rudder|flaps[:gain][+...][@lo,hi], "
                             "fsim:fin:<id>[:<gain>], fsim:gear:<deg>[:<g0>:<g1>], fsim:afterburner[:<engine>], fsim:lef[:<gain>][@lo,hi], "
                             "fsim:propeller:<engine>, fsim:nozzle:<engine>:<deg>, fsim:oleo:<wheel>[:<gain>], "
                             "fsim:steer:<wheel>, fsim:wheel:<wheel>:<radius>, fsim:disc|blades:<engine>:<rpm>); left fixed";
    rig.joints = std::move(finder.joints);
    rig.spine.assign(finder.spine.begin(), finder.spine.end());
    return rig;
}

vsg::ref_ptr<vsg::Node> VehicleVisuals::Rig::copy(const vsg::ref_ptr<vsg::Node>& graph,
                                                  std::vector<vsg::ref_ptr<vsg::MatrixTransform>>& transforms) const {
    vsg::CopyOp copyop;
    copyop.duplicate = new vsg::Duplicate; // Duplicate has no create() of its own
    for (const auto* node : spine) copyop.duplicate->insert(node);
    auto out = copyop(graph);
    std::vector<vsg::ref_ptr<vsg::MatrixTransform>> copies;
    for (const auto& joint : joints) {
        const auto it = copyop.duplicate->find(joint.node);
        auto t = it != copyop.duplicate->end() ? it->second.cast<vsg::MatrixTransform>() : vsg::ref_ptr<vsg::MatrixTransform>();
        if (!t || t.get() == joint.node) return {}; // a node on the way down does not copy: no moving parts
        copies.push_back(t);
    }
    transforms.insert(transforms.end(), copies.begin(), copies.end());
    return out;
}

vsg::ref_ptr<vsg::Node> VehicleVisuals::stripState(const vsg::ref_ptr<vsg::Node>& model) {
    if (!model) return {};
    auto strip = vsg::visit<StripState>(model);
    if (strip.skipped > 0)
        LOG_WARN("world") << strip.skipped << " model draw(s) left out of the segmentation copy (unexpected vertex arrays)";
    if (strip.result->children.empty()) {
        LOG_WARN("world") << "no geometry could be stripped for segmentation";
        return {};
    }
    return strip.result;
}

vsg::ref_ptr<vsg::Node> VehicleVisuals::stripTacviewGeometry(const vsg::ref_ptr<vsg::Node>& model) {
    if (!model) return {};
    auto strip = vsg::visit<StripTacview>(model);
    if (strip.result->children.empty()) return {};
    return strip.result;
}

bool VehicleVisuals::applyManifest(Settings& settings) {
    if (settings.modelPath.empty()) return false;
    std::ifstream in(settings.modelPath + ".manifest");
    if (!in) return false;
    auto axis = [](const std::string& a, vsg::dvec3& out) {
        if (a.size() != 2) return;
        const double sgn = a[0] == '-' ? -1.0 : 1.0;
        if (a[1] == 'x') out = vsg::dvec3(sgn, 0.0, 0.0);
        else if (a[1] == 'y') out = vsg::dvec3(0.0, sgn, 0.0);
        else if (a[1] == 'z') out = vsg::dvec3(0.0, 0.0, sgn);
    };
    std::string line;
    settings.surfaces.clear();
    settings.engines.clear();
    settings.engineRatings.clear();
    settings.engineExhaustK.clear();
    settings.exhausts.clear();
    settings.rotors.clear();
    settings.rockets.clear();
    settings.stations.clear();
    settings.components.clear();
    settings.dispensers.clear();
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string key, value;
        if (!(ls >> key >> value) || key.empty() || key[0] == '#') continue;
        if (key == "forward") axis(value, settings.modelForward);
        else if (key == "up") axis(value, settings.modelUp);
        else if (key == "scale") settings.modelScale = std::stod(value);
        else if (key == "wing" || key == "strake" || key == "canard") {
            // <kind> then per section x y z (the leading edge, body axes) and the chord
            std::istringstream values(line.substr(line.find(key) + key.size()));
            std::vector<double> v;
            for (double d; values >> d;) v.push_back(d);
            Surface s;
            s.kind = key;
            for (std::size_t i = 0; i + 3 < v.size(); i += 4) s.sections.emplace_back(v[i], v[i + 1], v[i + 2], v[i + 3]);
            if (s.sections.size() >= 2 && v.size() % 4 == 0) settings.surfaces.push_back(std::move(s));
            else LOG_WARN("world") << "manifest: '" << key << "' needs sections of x y z chord, two or more, in " << settings.modelPath << ".manifest";
        } else if (key == "engine") {
            // engine <index> <bypass ratio> <afterburner 0|1> [<dry thrust kN> <thrust with reheat kN> <fuel g/(kN s) dry> <with reheat> [<exhaust_k>]]
            std::istringstream values(line.substr(line.find(key) + key.size()));
            int index = -1, augmented = 1;
            double bypass = 0.0;
            if (values >> index >> bypass >> augmented && index >= 0 && index < static_cast<int>(ipc::kTacticalMaxEnginesV1)) {
                settings.engines[index] = {bypass, augmented != 0};
                double dryKn = 0.0, wetKn = 0.0, fuelDry = 0.0, fuelWet = 0.0, exhaustK = 0.0;
                if (values >> dryKn >> wetKn) {
                    if (values >> fuelDry >> fuelWet) {
                        if (values >> exhaustK && std::isfinite(exhaustK) && exhaustK > 300.0 && exhaustK < 3000.0)
                            settings.engineExhaustK[index] = exhaustK;
                    }
                    settings.engineRatings[index] = {1000.0 * dryKn, 1000.0 * wetKn, 1e-6 * fuelDry, 1e-6 * fuelWet};
                }
            } else LOG_WARN("world") << "manifest: 'engine' needs <index> <bypass ratio> <afterburner 0|1> in " << settings.modelPath << ".manifest";
        } else if (key == "exhaust") {
            // exhaust <engine index> <x> <y> <z> <radius> [<exhaust_k>]: an engine without a nozzle on the model
            std::istringstream values(line.substr(line.find(key) + key.size()));
            Settings::ExhaustAt e;
            if (values >> e.engine >> e.at.x >> e.at.y >> e.at.z >> e.radius && e.engine >= 0 &&
                e.engine < static_cast<int>(ipc::kTacticalMaxEnginesV1) && e.radius > 0.0) {
                double exhaustK = 0.0;
                if (values >> exhaustK && std::isfinite(exhaustK) && exhaustK > 300.0 && exhaustK < 3000.0)
                    e.turbineExitK = exhaustK;
                settings.exhausts.push_back(e);
            } else LOG_WARN("world") << "manifest: 'exhaust' needs <engine index> <x> <y> <z> <radius> in " << settings.modelPath << ".manifest";
        } else if (key == "rotor") {
            // rotor <engine index> <x> <y> <z> <radius> <nx> <ny> <nz> (body axes from the model's origin, m)
            std::istringstream values(line.substr(line.find(key) + key.size()));
            Settings::RotorAt r;
            if (values >> r.engine >> r.hub.x >> r.hub.y >> r.hub.z >> r.radiusM >> r.axis.x >> r.axis.y >> r.axis.z &&
                r.engine >= 0 && r.engine < static_cast<int>(ipc::kTacticalMaxEnginesV1) && r.radiusM > 0.0 &&
                vsg::length(r.axis) > 1e-4) {
                r.axis = vsg::normalize(r.axis);
                settings.rotors.push_back(r);
            } else LOG_WARN("world") << "manifest: 'rotor' needs <engine> <x y z> <radius> <nx ny nz> in " << settings.modelPath << ".manifest";
        } else if (key == "rocket") {
            // rocket <index> <smoke: minimum | reduced | aluminised> <exit diameter m> [<peak thrust kN>]
            std::istringstream values(line.substr(line.find(key) + key.size()));
            int index = -1;
            std::string smoke;
            double exit = 0.0, peak = 0.0;
            Rocket r;
            if (values >> index >> smoke >> exit && index >= 0 && index < sim::VehicleState::kMaxEngines && exit > 0.0 &&
                (smoke == "minimum" || smoke == "reduced" || smoke == "aluminised")) {
                if (!(values >> peak)) peak = 0.0;
                r.smoke = smoke == "minimum" ? 0 : smoke == "aluminised" ? 2 : 1;
                r.exitDiameterM = exit;
                r.peakThrustN = 1000.0 * std::max(peak, 0.0);
                settings.rockets[index] = r;
            } else LOG_WARN("world") << "manifest: 'rocket' needs <index> <minimum|reduced|aluminised> <exit diameter m> [<peak thrust kN>] in "
                                     << settings.modelPath << ".manifest";
        } else if (key == "station") {
            // station <number> <x> <y> <z> <bay 0|1>: a store's CG, body axes from the model's origin
            std::istringstream values(line.substr(line.find(key) + key.size()));
            int number = -1, bay = 0;
            Station st;
            if (values >> number >> st.at.x >> st.at.y >> st.at.z >> bay && number >= 0 && bay >= 0) {
                st.bay = bay;
                settings.stations[number] = st;
            } else LOG_WARN("world") << "manifest: 'station' needs <number> <x> <y> <z> <bay> in " << settings.modelPath << ".manifest";
        } else if (key == "component") {
            // component <kind> <box|cylinder> <section> <x> <y> <z> <half x> <half y> <half z> <name ...>
            std::istringstream values(line.substr(line.find(key) + key.size()));
            Component c;
            if (values >> c.kind >> c.shape >> c.section >> c.at.x >> c.at.y >> c.at.z >> c.half.x >> c.half.y >> c.half.z &&
                (c.shape == "box" || c.shape == "cylinder") && c.half.x > 0.0 && c.half.y > 0.0 && c.half.z > 0.0) {
                std::getline(values >> std::ws, c.name);
                settings.components.push_back(std::move(c));
            } else LOG_WARN("world") << "manifest: 'component' needs <kind> <box|cylinder> <section> <x y z> <half x y z> <name> in "
                                     << settings.modelPath << ".manifest";
        } else if (key == "dispenser") {
            // dispenser <section> <x> <y> <z> <direction x> <y> <z> <name ...>
            std::istringstream values(line.substr(line.find(key) + key.size()));
            Dispenser d;
            if (values >> d.section >> d.at.x >> d.at.y >> d.at.z >> d.direction.x >> d.direction.y >> d.direction.z &&
                vsg::length(d.direction) > 0.5) {
                d.direction = vsg::normalize(d.direction);
                std::getline(values >> std::ws, d.name);
                settings.dispensers.push_back(std::move(d));
            } else LOG_WARN("world") << "manifest: 'dispenser' needs <section> <x y z> <direction x y z> <name> in "
                                     << settings.modelPath << ".manifest";
        } else LOG_WARN("world") << "manifest: unknown key '" << key << "' in " << settings.modelPath << ".manifest";
    }
    LOG_INFO("world") << "model manifest: " << settings.modelPath << ".manifest";
    return true;
}

vsg::ref_ptr<vsg::Node> VehicleVisuals::loadModel(const Settings& s, vsg::ref_ptr<vsg::Options> options) const {
    vsg::ref_ptr<vsg::Node>& read = files_[s.modelPath];
    if (!read) read = vsg::read_cast<vsg::Node>(s.modelPath, options);
    vsg::ref_ptr<vsg::Node> node = read;
    if (!node) {
        LOG_WARN("world") << "could not load vehicle model '" << s.modelPath << "', using placeholder";
        return {};
    }
    // Model axes -> body axes (x fwd, y right, z down). Body x maps to the model's
    // forward vector, body z to minus its up vector, body y = down x forward
    // completes a right-handed frame. Columns of bodyToModel are those vectors.
    const vsg::dvec3 f = vsg::normalize(s.modelForward);
    const vsg::dvec3 d = -vsg::normalize(s.modelUp);
    const vsg::dvec3 r = vsg::normalize(vsg::cross(d, f));
    vsg::dmat4 bodyToModel(f.x, f.y, f.z, 0.0,   // column 0: body x in model space
                           r.x, r.y, r.z, 0.0,   // column 1: body y
                           d.x, d.y, d.z, 0.0,   // column 2: body z
                           0.0, 0.0, 0.0, 1.0);
    const vsg::dmat4 modelToBody = vsg::inverse(bodyToModel);
    auto xf = vsg::MatrixTransform::create(vsg::translate(s.modelOffset) * modelToBody *
                                           vsg::scale(s.modelScale, s.modelScale, s.modelScale));
    xf->addChild(node);

    // Animated parts (propellers, ...): collected so the viewer can play them.
    auto finder = vsg::visit<vsg::FindAnimations>(node);
    for (auto& anim : finder.animations) anim->mode = vsg::Animation::REPEAT;
    const_cast<VehicleVisuals*>(this)->animations_ = finder.animations;
    LOG_INFO("world") << "vehicle model: " << s.modelPath << " (" << finder.animations.size() << " animation(s))";
    return xf;
}

VehicleVisuals::Shape VehicleVisuals::measure(const vsg::ref_ptr<vsg::Node>& model, const Rig& rig, const Settings& s) {
    Shape shape;
    if (!model) return shape;
    Extent extent;
    model->accept(extent);
    if (extent.box.valid()) {
        shape.lo = extent.box.min;
        shape.hi = extent.box.max;
        shape.tip = extent.widest();
    }
    // the jets where the afterburner nodes stand at rest (the rig's matrices
    // are in the model's own frame, which is the body's: loadModel turns it)
    for (const auto& j : rig.joints) {
        if (j.kind != Joint::Afterburner) continue;
        Shape::Jet jet;
        jet.exit = j.inModel * vsg::dvec3(0.0, 0.0, 0.0);
        const vsg::dvec3 along = j.inModel * vsg::dvec3(1.0, 0.0, 0.0) - jet.exit;
        const vsg::dvec3 across = j.inModel * vsg::dvec3(0.0, 1.0, 0.0) - jet.exit;
        jet.direction = vsg::length(along) > 0.0 ? vsg::normalize(along) : vsg::dvec3(-1.0, 0.0, 0.0);
        jet.radius = j.radius * vsg::length(across);
        jet.engine = j.engine;
        shape.jets.push_back(jet);
    }
    // and the exhausts the manifest places (engines that turn a propeller or rotor: no nozzle node): a jet for trails & heat haze, aft
    for (const auto& e : s.exhausts) {
        Shape::Jet jet;
        jet.exit = s.modelOffset + e.at * s.modelScale;
        jet.direction = vsg::dvec3(-1.0, 0.0, 0.0);
        jet.radius = e.radius * s.modelScale;
        jet.engine = e.engine;
        jet.exhaustStack = true;
        jet.turbineExitK = e.turbineExitK;
        shape.jets.push_back(jet);
    }
    shape.engines = s.engines;
    shape.engineRatings = s.engineRatings;
    shape.engineExhaustK = s.engineExhaustK;
    shape.rotors.clear();
    for (auto r : s.rotors) {
        r.hub = s.modelOffset + r.hub * s.modelScale;
        r.radiusM *= s.modelScale;
        shape.rotors.push_back(r);
    }
    shape.rockets = s.rockets;
    for (auto [number, st] : s.stations) { // moved and scaled as the model is
        st.at = s.modelOffset + st.at * s.modelScale;
        shape.stations[number] = st;
    }
    shape.components.clear();
    for (auto c : s.components) {
        c.at = s.modelOffset + c.at * s.modelScale;
        c.half = c.half * s.modelScale;
        shape.components.push_back(std::move(c));
    }
    shape.dispensers.clear();
    for (auto d : s.dispensers) {
        d.at = s.modelOffset + d.at * s.modelScale;
        shape.dispensers.push_back(std::move(d));
    }
    // the manifest's surfaces, moved and scaled as the model is
    for (auto surface : s.surfaces) {
        for (auto& sec : surface.sections) {
            const vsg::dvec3 p = s.modelOffset + vsg::dvec3(sec.x, sec.y, sec.z) * s.modelScale;
            sec = vsg::dvec4(p.x, p.y, p.z, sec.w * s.modelScale);
        }
        shape.surfaces.push_back(std::move(surface));
    }
    bool hasWing = false;
    for (const auto& surface : shape.surfaces)
        if (surface.kind == "wing") { // its tip's trailing edge
            const auto& t = surface.sections.back();
            shape.tip = vsg::dvec3(t.x - t.w, t.y, t.z);
            hasWing = true;
            break;
        }
    if (!hasWing) shape.cruciformFins = extent.cruciformFins();
    return shape;
}

double VehicleVisuals::Shape::reach() const noexcept {
    if (!valid) return 0.0;
    const double x = std::max(std::abs(lo.x), std::abs(hi.x)), y = std::max(std::abs(lo.y), std::abs(hi.y)),
                 z = std::max(std::abs(lo.z), std::abs(hi.z));
    return std::sqrt(x * x + y * y + z * z);
}

const VehicleVisuals::Shape& VehicleVisuals::shape(std::size_t index) const {
    // (a piece's: what the effects hang on is not its aircraft's - no engines, no wings' vapour or wake, no stations)
    if (index < sectionOnly_.size() && !sectionOnly_[index].empty()) return pieceShapes_[index];
    return index < slotModels_.size() && slotModels_[index] ? slotModels_[index]->shape : default_.shape;
}

vsg::ref_ptr<vsg::Node> VehicleVisuals::buildPlaceholder(const Settings& s, const vsg::vec4& color) const {
    // Simple aircraft silhouette in the body frame: x forward, y right, z down.
    vsg::Builder builder;
    const float L = static_cast<float>(s.placeholderLengthM * s.modelScale);
    const float span = static_cast<float>(s.placeholderSpanM * s.modelScale);
    const vsg::vec4 dark(color.r * 0.6f, color.g * 0.6f, color.b * 0.6f, 1.0f);

    auto group = vsg::Group::create();
    group->addChild(box(builder, vsg::vec3(0.0f, 0.0f, 0.0f), vsg::vec3(L, L * 0.14f, L * 0.16f), color));          // fuselage
    group->addChild(box(builder, vsg::vec3(L * 0.05f, 0.0f, -L * 0.02f), vsg::vec3(L * 0.18f, span, L * 0.02f), color)); // wing
    group->addChild(box(builder, vsg::vec3(-L * 0.42f, 0.0f, 0.0f), vsg::vec3(L * 0.12f, span * 0.32f, L * 0.015f), dark)); // tailplane
    group->addChild(box(builder, vsg::vec3(-L * 0.42f, 0.0f, -L * 0.12f), vsg::vec3(L * 0.12f, L * 0.015f, L * 0.18f), dark)); // fin (up = -z)
    group->addChild(box(builder, vsg::vec3(L * 0.5f, 0.0f, 0.0f), vsg::vec3(L * 0.06f, L * 0.06f, L * 0.06f), dark));  // nose
    return group;
}

bool VehicleVisuals::readStandIns(const std::filesystem::path& file, std::map<std::string, StandIn>& out) {
    std::ifstream in(file);
    if (!in) return false;
    std::string line;
    int n = 0;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string type;
        StandIn s;
        if (!(ls >> type) || type[0] == '#') continue;
        if (!(ls >> s.design >> s.offset.x >> s.offset.y >> s.offset.z)) {
            LOG_WARN("world") << file.string() << ": '" << line << "' is not <type> <design> <forward> <right> <down>";
            continue;
        }
        if (out.emplace(type, s).second) ++n;
    }
    if (n) LOG_INFO("world") << "model stand-ins: " << n << " from " << file.string();
    return true;
}

std::string VehicleVisuals::resolveModel(const std::string& modelPath, const std::string& type) const {
    namespace fs = std::filesystem;
    if (!modelPath.empty()) {
        if (fs::exists(modelPath)) return modelPath;
        for (const auto& dir : settings_.modelDirs)
            if (fs::exists(dir / modelPath)) return (dir / modelPath).string();
        return modelPath; // let the loader report it once
    }
    // "jsbsim:f16" -> f16; "surface:sam_s400" -> procedural ground SAM battery.
    const auto colon = type.find(':');
    const std::string family = colon == std::string::npos ? std::string() : type.substr(0, colon);
    std::string name = type.substr(colon == std::string::npos ? 0 : colon + 1);
    for (char& c : name)
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || c == '.')) c = '_';
    if (name.empty()) return {};
    if (family == "surface") return "procedural:" + name;
    // a stock aircraft with a stand-in: that design's model, moved (the key
    // carries the offset: "<path>|<forward>,<right>,<down>")
    if (const auto it = standIns_.find(name); it != standIns_.end()) {
        const auto& s = it->second;
        for (const auto& dir : settings_.modelDirs)
            for (const char* ext : {".glb", ".gltf"}) {
                const auto path = dir / s.design / (s.design + ext);
                if (!fs::exists(path)) continue;
                std::ostringstream key;
                key << path.string() << '|' << s.offset.x << ',' << s.offset.y << ',' << s.offset.z;
                return key.str();
            }
    }
    for (const auto& dir : settings_.modelDirs)
        for (const char* ext : {".glb", ".gltf"}) {
            if (fs::exists(dir / (name + ext))) return (dir / (name + ext)).string();
            if (fs::exists(dir / name / (name + ext))) return (dir / name / (name + ext)).string(); // an aircraft folder
        }
    // Frozen WorldLayout v9 MissionStore::store[16] truncates >=16-char store IDs at 15 chars before hyphen stripping
    // (e.g. "uh60-tank-230gal" -> "uh60tank230ga", "gripen-tank-1100l" -> "gripentank110", "typhoon-tank-1000l" -> "typhoontank10").
    // Resolve a unique prefix-matched store/aircraft folder without breaking ABI.
    if (name.size() >= 12) {
        std::string uniqueMatch;
        int matchCount = 0;
        std::error_code ec;
        for (const auto& dir : settings_.modelDirs) {
            if (!fs::is_directory(dir, ec)) continue;
            for (const auto& entry : fs::directory_iterator(dir, ec)) {
                if (!entry.is_directory(ec)) continue;
                const std::string stem = entry.path().filename().string();
                if (stem.size() <= name.size() || stem.compare(0, name.size(), name) != 0) continue;
                for (const char* ext : {".glb", ".gltf"}) {
                    const auto candidate = entry.path() / (stem + ext);
                    if (fs::exists(candidate, ec)) {
                        uniqueMatch = candidate.string();
                        ++matchCount;
                        break;
                    }
                }
            }
            if (matchCount > 0) break;
        }
        if (matchCount == 1) return uniqueMatch;
    }
    return {};
}

const VehicleVisuals::Model& VehicleVisuals::modelFor(const std::string& key) {
    if (key.empty() || key == settings_.modelPath) return default_;
    auto it = library_.find(key);
    if (it == library_.end()) {
        Settings s; // glTF conventions, then the file's manifest
        Model m;
        if (key.rfind("procedural:", 0) == 0) {
            const std::string unitName = key.substr(11);
            m.normal = buildProceduralSurfaceUnit(unitName);
            m.aircraftStem = unitName;
        } else {
            s.modelPath = key;
            if (const auto bar = key.rfind('|'); bar != std::string::npos) { // a stand-in, moved
                s.modelPath = key.substr(0, bar);
                std::string offset = key.substr(bar + 1);
                std::replace(offset.begin(), offset.end(), ',', ' ');
                std::istringstream(offset) >> s.modelOffset.x >> s.modelOffset.y >> s.modelOffset.z;
            }
            applyManifest(s);
            m.normal = loadModel(s, options_);
        }
        if (m.normal) {
            if (m.aircraftStem.empty()) m.aircraftStem = extractAircraftStem(key);
            // Attach a real articulated 3-D forged-steel arresting tailhook on carrier-capable aircraft
            // when the GLB lacks a native fsim:tailhook joint so Rig::find / Rig::copy drives it live.
            // ALWAYS parent under fsim:section:tail (fallback fsim:section:centre, fallback rootMt only
            // for unsectioned models) so tail separation never leaves an orphaned floating hook!
            if (auto rootMt = m.normal.cast<vsg::MatrixTransform>()) {
                const TailhookGeomSpec hookSpec = resolveTailhookGeomSpec(m.aircraftStem);
                if (hookSpec.carrierCapable) {
                    const Rig preRig = Rig::find(m.normal);
                    const bool hasHook = std::any_of(preRig.joints.begin(), preRig.joints.end(),
                                                     [](const Joint& j) { return j.kind == Joint::Tailhook; });
                    if (!hasHook) {
                        vsg::MatrixTransform* attachParent = rootMt;
                        vsg::dmat4 parentInModel = rootMt->matrix;
                        const Joint* tailSec = nullptr;
                        const Joint* centreSec = nullptr;
                        for (const auto& j : preRig.joints) {
                            if (j.kind != Joint::Section || !j.node) continue;
                            if (j.section == "tail") tailSec = &j;
                            else if (j.section == "centre") centreSec = &j;
                        }
                        if (tailSec && tailSec->node) {
                            attachParent = const_cast<vsg::MatrixTransform*>(tailSec->node);
                            parentInModel = tailSec->inModel;
                        } else if (centreSec && centreSec->node) {
                            attachParent = const_cast<vsg::MatrixTransform*>(centreSec->node);
                            parentInModel = centreSec->inModel;
                        }
                        attachParent->addChild(buildArticulatedTailhookNode(hookSpec, parentInModel));
                    }
                }
            }
            prepareLoadedModel(*m.normal);
            m.highlighted = m.normal;
            m.rig = Rig::find(m.normal);
            m.maxOleoTravelM.fill(0.45);
            m.wheelMeshes.resize(m.rig.joints.size());
            m.wheelProfiles.resize(m.rig.joints.size());
            for (std::size_t j = 0; j < m.rig.joints.size(); ++j) {
                const auto& jt = m.rig.joints[j];
                if (jt.kind != Joint::Wheel || !jt.node) continue;
                const bool isNose = (jt.wheel == 0 && m.aircraftStem != "u2s" &&
                                     m.aircraftStem != "b52h" && m.aircraftStem != "uh60");
                const TireProfile prof = resolveTireProfile(m.aircraftStem, jt.wheel, jt.wheelRadius);
                const MeasuredWheelAxle measured = measureWheelAxle(*jt.node, jt.wheelRadius);
                m.wheelMeshes[j] = buildDetailedWheelMesh(measured, prof, isNose);
                m.wheelProfiles[j] = prof;
                if (jt.wheel >= 0 && jt.wheel < sim::VehicleState::kMaxWheels) {
                    // Preserve full physical oleo shock-strut travel (MIL-A-8863B naval fighters up to 0.48-0.55 m;
                    // never truncate against lateral axle pivot stubs on main landing gear).
                    m.maxOleoTravelM[static_cast<std::size_t>(jt.wheel)] =
                        std::clamp(1.25 * jt.wheelRadius, 0.15, 0.55);
                }
            }
            m.shape = measure(m.normal, m.rig, s);
            m.shape.valid = true;
            if (!m.rig.joints.empty()) LOG_INFO("world") << "vehicle model: " << key << ": " << m.rig.joints.size() << " moving part(s)";
            if (compiler_ && !compiler_(m.normal)) {
                LOG_WARN("world") << "could not compile vehicle model " << key << "; falling back to default";
                m.normal.reset();
                m.highlighted.reset();
            }
            if (m.normal) {
                m.tacviewGeometry = stripTacviewGeometry(m.normal);
                m.tacviewRig = Rig::find(m.tacviewGeometry);
                if (m.tacviewGeometry && compiler_ && !compiler_(m.tacviewGeometry)) {
                    LOG_WARN("world") << "could not compile Tacview geometry of " << key;
                    m.tacviewGeometry.reset();
                    m.tacviewRig = Rig{};
                }
                if (segRoot_) {
                    m.geometry = stripState(m.normal);
                    m.geometryRig = Rig::find(m.geometry);
                    if (m.geometry && compiler_ && !compiler_(m.geometry)) {
                        LOG_WARN("world") << "could not compile the segmentation copy of " << key;
                        m.geometry.reset();
                        m.geometryRig = Rig{};
                    }
                }
            }
        }
        it = library_.emplace(key, std::move(m)).first;
    }
    return it->second.normal ? it->second : default_;
}

namespace {
std::string sectionNode(std::string s) { // (the damage data's "left wing" as the model's node names it, "left-wing")
    for (char& c : s)
        if (c == ' ') c = '-';
    return s;
}
} // namespace

void VehicleVisuals::hideSection(std::size_t index, const std::string& section) {
    if (index >= sectionsGone_.size()) return;
    auto& gone = sectionsGone_[index];
    const std::string node = sectionNode(section);
    if (std::find(gone.begin(), gone.end(), node) == gone.end()) gone.push_back(node);
}

void VehicleVisuals::clearSections() {
    for (auto& g : sectionsGone_) g.clear();
}

void VehicleVisuals::restoreSections(std::size_t index) {
    if (index < sectionsGone_.size()) sectionsGone_[index].clear();
    if (index < deform_.size()) {
        const bool wasDeformed = deform_[index].meshDeformed;
        deform_[index] = DeformState{};
        if (wasDeformed && index < slotModels_.size() && slotModels_[index]) assign(index, *slotModels_[index]);
    }
    if (index < hullRetired_.size() && hullRetired_[index] != 0) {
        hullRetired_[index] = 0;
        applySwitch(index);
    }
}

void VehicleVisuals::setHullRetired(std::size_t index, bool retired) {
    const unsigned char v = retired ? 1 : 0;
    if (index >= hullRetired_.size() || hullRetired_[index] == v) return;
    hullRetired_[index] = v;
    applySwitch(index);
}

void VehicleVisuals::applyPlasticMeshDeformation(std::size_t index) {
    if (index >= deform_.size() || index >= highlight_.size() || index >= slotModels_.size() || !slotModels_[index]) return;
    if (!sectionOnly_[index].empty()) return;
    const DeformState& df = deform_[index];
    if (df.overallDamage < 0.08f) return;

    // Always start from a fresh per-slot copy of the pristine shared model so deformation never compounds.
    const DeformState saved = df;
    assign(index, *slotModels_[index]);
    deform_[index] = saved;

    vsg::ref_ptr<vsg::Node> srcRoot = highlight_[index]->children[0].node;
    if (!srcRoot) return;

    // Compute model-space bounding box of this aircraft.
    vsg::dbox box;
    if (slotModels_[index]->shape.valid) {
        box.add(slotModels_[index]->shape.lo);
        box.add(slotModels_[index]->shape.hi);
    }
    if (!box.valid()) {
        Extent ext;
        srcRoot->accept(ext);
        box = ext.box;
    }
    if (!box.valid()) return;

    const vsg::dvec3 mid = 0.5 * (box.min + box.max);
    const double halfL = std::max(0.5 * (box.max.x - box.min.x), 0.12);
    const double halfSpan = std::max(0.5 * (box.max.y - box.min.y), 0.12);
    const double halfH = std::max(0.5 * (box.max.z - box.min.z), 0.06);
    const double dAll = std::clamp(static_cast<double>(saved.overallDamage), 0.0, 1.0);
    const double dNose = std::clamp(static_cast<double>(std::max(saved.sectionDamage[0], saved.overallDamage)), 0.0, 1.0);
    const double dLeft = std::clamp(static_cast<double>(std::max(saved.sectionDamage[2], saved.overallDamage)), 0.0, 1.0);
    const double dRight = std::clamp(static_cast<double>(std::max(saved.sectionDamage[3], saved.overallDamage)), 0.0, 1.0);
    const double s1 = (saved.seed & 1u) ? 1.0 : -1.0;
    const double s2 = (saved.seed & 2u) ? 1.0 : -1.0;
    const double phase = static_cast<double>(saved.seed % 97u) * 0.37;

    auto deformPoint = [&](const vsg::dvec3& pIn) noexcept -> vsg::dvec3 {
        vsg::dvec3 p = pIn;
        const double rx = (p.x - mid.x) / halfL;
        const double ry = (p.y - mid.y) / halfSpan;
        const double rz = (p.z - mid.z) / halfH;

        // 1) Ventral belly plastic crush & sheet-metal buckling wrinkles (+Z is down in body frame)
        const double vFrac = std::clamp(rz, 0.0, 1.0);
        if (vFrac > 0.0) {
            p.z -= 0.30 * dAll * halfH * vFrac * vFrac;
            const double sideSign = p.y >= mid.y ? 1.0 : -1.0;
            p.y += sideSign * 0.065 * dAll * halfH * vFrac;
        }
        const double wAmp = 0.036 * dAll * std::min(halfH, 0.95);
        const double wrinkle =
            std::sin(rx * 5.8 + phase) * std::cos(ry * 7.2 - phase * 0.7) +
            0.42 * std::sin(rx * 12.4 - rz * 8.5 + phase * 1.3);
        p.z += wAmp * wrinkle * (0.25 + 0.75 * vFrac);
        p.y += 0.50 * wAmp * wrinkle * (0.20 + 0.80 * vFrac);

        // 2) Forward nose accordion crush & upward/sideways plastic buckle (+X is forward nose, continuous across seams!)
        if (rx > 0.25) {
            const double nf = std::clamp((rx - 0.25) / 0.75, 0.0, 1.0);
            const double nf2 = nf * nf;
            p.x -= 0.22 * dNose * halfL * nf2;
            p.z -= 0.11 * dNose * halfL * nf2;
            p.y += s1 * 0.065 * dNose * halfL * nf2 + 0.028 * dNose * std::min(halfH, 0.75) * nf * std::sin(nf * 14.0 + phase);
        }

        // 3) Nonlinear cantilever wing / rotor-blade / quadcopter-arm plastic bend (|ry| > 0.24, zero seam cracks!)
        const double absRy = std::abs(ry);
        if (absRy > 0.24) {
            const double wf = std::clamp((absRy - 0.24) / 0.76, 0.0, 1.0);
            const double wf2 = wf * wf;
            const double dW = (ry < 0.0) ? dLeft : dRight;
            const double droopSign = (ry < 0.0) ? s1 : -s2;
            p.z += droopSign * 0.18 * dW * halfSpan * wf2;
            p.x -= 0.075 * dW * halfSpan * wf2;
        }
        // 4) Aft tailboom/fin slight plastic twist & upward bend (rx < -0.45)
        if (rx < -0.45) {
            const double tf = std::clamp((-0.45 - rx) / 0.55, 0.0, 1.0);
            const double tf2 = tf * tf;
            p.z -= 0.065 * dAll * halfL * tf2;
            p.y += s2 * 0.055 * dAll * halfL * tf2;
        }
        return p;
    };

    Pose& pose = poses_[index];
    std::unordered_map<const vsg::MatrixTransform*, std::vector<std::size_t>> xfSlots;
    for (std::size_t j = 0; j < pose.transforms.size(); ++j)
        if (pose.transforms[j]) xfSlots[pose.transforms[j].get()].push_back(j);
    std::unordered_map<const vsg::Switch*, std::vector<std::size_t>> swSlots;
    for (std::size_t j = 0; j < pose.flameSwitches.size(); ++j)
        if (pose.flameSwitches[j]) swSlots[pose.flameSwitches[j].get()].push_back(j);

    // Defer pose transform/switch mutations until Vulkan compilation succeeds, and collect ONLY
    // the newly created VertexIndexDraw nodes into `newDraws` so VSG's CompileManager does not
    // re-reserve already-compiled PBR textures/descriptor sets/pipelines against the VRAM budget.
    std::vector<std::pair<std::size_t, vsg::ref_ptr<vsg::MatrixTransform>>> pendingXf;
    std::vector<std::pair<std::size_t, vsg::ref_ptr<vsg::Switch>>> pendingSw;
    auto newDraws = vsg::Group::create();

    auto cloneDeformedDraw = [&](const vsg::VertexIndexDraw& orig, const vsg::dmat4& curMat) -> vsg::ref_ptr<vsg::Node> {
        if (orig.arrays.empty() || !orig.arrays[0] || !orig.arrays[0]->data || !orig.indices || !orig.indices->data)
            return vsg::ref_ptr<vsg::Node>(const_cast<vsg::VertexIndexDraw*>(&orig));
        auto srcPos = orig.arrays[0]->data.cast<vsg::vec3Array>();
        if (!srcPos || srcPos->empty())
            return vsg::ref_ptr<vsg::Node>(const_cast<vsg::VertexIndexDraw*>(&orig));

        const vsg::dmat4 invMat = vsg::inverse(curMat);
        auto newPos = vsg::vec3Array::create(srcPos->size());
        for (std::size_t vi = 0; vi < srcPos->size(); ++vi) {
            const auto& v = srcPos->at(vi);
            const vsg::dvec3 wp = deformPoint(curMat * vsg::dvec3(v.x, v.y, v.z));
            const vsg::dvec3 lp = invMat * wp;
            if (std::isfinite(lp.x) && std::isfinite(lp.y) && std::isfinite(lp.z)) {
                newPos->set(vi, vsg::vec3(static_cast<float>(lp.x), static_cast<float>(lp.y), static_cast<float>(lp.z)));
            } else {
                newPos->set(vi, v);
            }
        }

        vsg::DataList dataList;
        dataList.reserve(orig.arrays.size());
        dataList.push_back(newPos);
        for (std::size_t ai = 1; ai < orig.arrays.size(); ++ai) {
            dataList.push_back(orig.arrays[ai] ? orig.arrays[ai]->data : vsg::ref_ptr<vsg::Data>{});
        }
        // Recompute smooth area-weighted vertex normals from deformed geometry when per-vertex normals exist.
        if (dataList.size() >= 2 && dataList[1]) {
            if (auto srcNorm = dataList[1].cast<vsg::vec3Array>(); srcNorm && srcNorm->size() == newPos->size()) {
                auto newNorm = vsg::vec3Array::create(newPos->size(), vsg::vec3(0.0f, 0.0f, 0.0f));
                auto accumNormals = [&](const auto& idxArr) {
                    const std::size_t first = static_cast<std::size_t>(orig.firstIndex);
                    const std::size_t count = static_cast<std::size_t>(orig.indexCount);
                    if (first + count > idxArr->size()) return;
                    for (std::size_t k = 0; k + 2 < count; k += 3) {
                        const std::int64_t ia = static_cast<std::int64_t>(idxArr->at(first + k + 0)) + orig.vertexOffset;
                        const std::int64_t ib = static_cast<std::int64_t>(idxArr->at(first + k + 1)) + orig.vertexOffset;
                        const std::int64_t ic = static_cast<std::int64_t>(idxArr->at(first + k + 2)) + orig.vertexOffset;
                        if (ia < 0 || ib < 0 || ic < 0 || static_cast<std::size_t>(ia) >= newPos->size() ||
                            static_cast<std::size_t>(ib) >= newPos->size() || static_cast<std::size_t>(ic) >= newPos->size())
                            continue;
                        const auto& a = newPos->at(static_cast<std::size_t>(ia));
                        const auto& b = newPos->at(static_cast<std::size_t>(ib));
                        const auto& c = newPos->at(static_cast<std::size_t>(ic));
                        const vsg::vec3 fn = vsg::cross(b - a, c - a);
                        newNorm->at(static_cast<std::size_t>(ia)) += fn;
                        newNorm->at(static_cast<std::size_t>(ib)) += fn;
                        newNorm->at(static_cast<std::size_t>(ic)) += fn;
                    }
                };
                if (auto u16 = orig.indices->data.cast<vsg::ushortArray>()) accumNormals(u16);
                else if (auto u32 = orig.indices->data.cast<vsg::uintArray>()) accumNormals(u32);
                for (std::size_t vi = 0; vi < newNorm->size(); ++vi) {
                    const float len = vsg::length(newNorm->at(vi));
                    newNorm->at(vi) = (len > 1e-6f) ? (newNorm->at(vi) / len) : srcNorm->at(vi);
                }
                dataList[1] = newNorm;
            }
        }

        auto draw = vsg::VertexIndexDraw::create();
        draw->assignArrays(dataList);
        draw->assignIndices(orig.indices->data);
        draw->indexCount = orig.indexCount;
        draw->instanceCount = orig.instanceCount;
        draw->firstIndex = orig.firstIndex;
        draw->vertexOffset = orig.vertexOffset;
        draw->firstInstance = orig.firstInstance;
        newDraws->addChild(draw);
        return draw;
    };

    auto copyMeta = [](const vsg::Object& src, vsg::Object& dst) {
        std::string nm;
        if (src.getValue("name", nm)) dst.setValue("name", nm);
    };

    std::function<vsg::ref_ptr<vsg::Node>(const vsg::ref_ptr<vsg::Node>&, const vsg::dmat4&, bool)> cloneTree;
    cloneTree = [&](const vsg::ref_ptr<vsg::Node>& node, const vsg::dmat4& curMat, bool skipDeform) -> vsg::ref_ptr<vsg::Node> {
        if (!node) return {};
        if (auto vid = node.cast<vsg::VertexIndexDraw>()) {
            return skipDeform ? node : cloneDeformedDraw(*vid, curMat);
        }
        if (auto mt = node.cast<vsg::MatrixTransform>()) {
            std::string name;
            const bool isRigidOrSpinning =
                mt->getValue("name", name) &&
                (name.rfind("fsim:cover:", 0) == 0 || name.rfind("fsim:afterburner", 0) == 0 ||
                 name.rfind("fsim:wheel:", 0) == 0 || name.rfind("fsim:propeller:", 0) == 0 ||
                 name.rfind("fsim:blades:", 0) == 0 || name.rfind("fsim:disc:", 0) == 0 ||
                 name.rfind("fsim:rolleron:", 0) == 0 || name.rfind("fsim:freeroll:", 0) == 0);
            auto copy = vsg::MatrixTransform::create(mt->matrix);
            copyMeta(*mt, *copy);
            const vsg::dmat4 nextMat = curMat * mt->matrix;
            for (const auto& ch : mt->children) copy->addChild(cloneTree(ch, nextMat, skipDeform || isRigidOrSpinning));
            if (const auto it = xfSlots.find(mt.get()); it != xfSlots.end()) {
                for (const std::size_t j : it->second) pendingXf.emplace_back(j, copy);
            }
            return copy;
        }
        if (auto sg = node.cast<vsg::StateGroup>()) {
            if (skipDeform) return node;
            auto copy = vsg::StateGroup::create();
            copyMeta(*sg, *copy);
            copy->stateCommands = sg->stateCommands;
            for (const auto& ch : sg->children) copy->addChild(cloneTree(ch, curMat, skipDeform));
            return copy;
        }
        if (auto sw = node.cast<vsg::Switch>()) {
            auto copy = vsg::Switch::create();
            copyMeta(*sw, *copy);
            const auto swIt = swSlots.find(sw.get());
            const bool isFlameSw = (swIt != swSlots.end());
            for (std::size_t ci = 0; ci < sw->children.size(); ++ci) {
                const auto& ch = sw->children[ci];
                // Keep compiled live exhaust flame child intact; clone solid meshes only.
                vsg::ref_ptr<vsg::Node> childNode = (isFlameSw && ci == 1) ? ch.node : cloneTree(ch.node, curMat, skipDeform);
                copy->addChild(ch.mask, childNode);
            }
            if (isFlameSw) {
                for (const std::size_t j : swIt->second) pendingSw.emplace_back(j, copy);
            }
            return copy;
        }
        if (auto cn = node.cast<vsg::CullNode>()) {
            auto copy = vsg::CullNode::create(cn->bound, cloneTree(cn->child, curMat, skipDeform));
            copyMeta(*cn, *copy);
            return copy;
        }
        if (auto cg = node.cast<vsg::CullGroup>()) {
            auto copy = vsg::CullGroup::create(cg->bound);
            copyMeta(*cg, *copy);
            for (const auto& ch : cg->children) copy->addChild(cloneTree(ch, curMat, skipDeform));
            return copy;
        }
        if (auto grp = node.cast<vsg::Group>()) {
            auto copy = vsg::Group::create();
            copyMeta(*grp, *copy);
            for (const auto& ch : grp->children) copy->addChild(cloneTree(ch, curMat, skipDeform));
            return copy;
        }
        return node;
    };

    auto deformed = cloneTree(srcRoot, vsg::dmat4(), false);
    if (!deformed) return;
    if (compiler_ && !newDraws->children.empty() && !compiler_(newDraws)) {
        // NEVER attach uncompiled VertexIndexDraw nodes to the live Vulkan scene graph
        // (VertexIndexDraw::record dereferences indices->buffer unconditionally). Keep the
        // pre-compiled pristine airframe intact and record appliedDeform to avoid retry storms.
        LOG_WARN("world") << "could not compile deformed airframe for slot " << index
                          << " (" << newDraws->children.size() << " mesh(es)); keeping intact airframe";
        deform_[index].meshDeformed = false;
        deform_[index].appliedDeform = saved.overallDamage;
        return;
    }
    for (auto& [j, tf] : pendingXf) pose.transforms[j] = std::move(tf);
    for (auto& [j, sw] : pendingSw) pose.flameSwitches[j] = std::move(sw);
    retireObject(pose.normal);
    pose.normal = deformed;
    auto& hChildren = highlight_[index]->children;
    const bool sharedHighlight = (hChildren.size() >= 2 && hChildren[1].node == hChildren[0].node);
    retireObject(hChildren[0].node);
    hChildren[0].node = deformed;
    if (sharedHighlight) {
        retireObject(hChildren[1].node);
        hChildren[1].node = deformed;
    }
    deform_[index].meshDeformed = true;
    deform_[index].appliedDeform = saved.overallDamage;
}

void VehicleVisuals::setDestructionState(std::size_t index, const ipc::VehicleDestructionWireV1& state) {
    if (index >= deform_.size()) return;
    setHullRetired(index, state.hullRetired != 0u);
    if (state.hullRetired != 0u) return;
    const float dmg = std::clamp(state.overallDamage, 0.0f, 1.0f);
    if (dmg < 0.05f) {
        if (deform_[index].meshDeformed || deform_[index].overallDamage >= 0.05f) {
            const bool needRestore = deform_[index].meshDeformed;
            deform_[index] = DeformState{};
            if (needRestore && index < slotModels_.size() && slotModels_[index]) assign(index, *slotModels_[index]);
        }
        return;
    }
    deform_[index].overallDamage = dmg;
    deform_[index].scorchIntensity = std::clamp(state.scorchIntensity, 0.0f, 1.0f);
    deform_[index].seed = state.vehicleId != 0u ? state.vehicleId : static_cast<std::uint32_t>(index + 1u);
    for (std::size_t k = 0; k < 5; ++k) {
        deform_[index].sectionDamage[k] = (k < state.sectionCount && k < ipc::kMaxSectionScorchV1)
                                              ? std::clamp(state.sectionDamage[k], 0.0f, 1.0f)
                                              : dmg;
    }
    if (!deform_[index].meshDeformed || std::abs(dmg - deform_[index].appliedDeform) > 0.30f) {
        applyPlasticMeshDeformation(index);
    }
}

void VehicleVisuals::clearDestruction() {
    for (std::size_t i = 0; i < hullRetired_.size(); ++i) {
        if (i < deform_.size()) {
            const bool wasDeformed = deform_[i].meshDeformed;
            deform_[i] = DeformState{};
            if (wasDeformed && i < slotModels_.size() && slotModels_[i]) assign(i, *slotModels_[i]);
        }
        if (hullRetired_[i] != 0) {
            hullRetired_[i] = 0;
            applySwitch(i);
        }
    }
}

void VehicleVisuals::setModel(std::size_t index, const std::string& modelPath, const std::string& typeIn) {
    if (index >= transforms_.size()) return;
    // a piece that left an aircraft ("debris:<aircraft>:<section>:<x>,<y>,<z>"): its aircraft's model, its section
    // alone, the model's origin so far from the piece's centre (body axes: as a stand-in's offset)
    std::string type = typeIn, offset;
    sectionOnly_[index].clear();
    if (type.rfind("debris:", 0) == 0) {
        const auto c1 = type.find(':', 7), c2 = c1 == std::string::npos ? c1 : type.find(':', c1 + 1);
        if (c1 != std::string::npos) {
            sectionOnly_[index] = sectionNode(type.substr(c1 + 1, c2 == std::string::npos ? std::string::npos : c2 - c1 - 1));
            if (c2 != std::string::npos) offset = type.substr(c2 + 1);
            type = "jsbsim:" + type.substr(7, c1 - 7);
        }
    }
    std::string key = resolveModel(modelPath, type);
    if (!offset.empty() && !key.empty() && key.find('|') == std::string::npos) key += "|" + offset;
    if (slotModel_[index] == key) return;
    if(index<finAngles_.size()) finAngles_[index].clear();
    if(index<finHistory_.size()) finHistory_[index].clear();
    slotModel_[index] = key;
    assign(index, modelFor(key));
    if (!sectionOnly_[index].empty()) {
        Shape piece = slotModels_[index] ? slotModels_[index]->shape : Shape{};
        piece.jets.clear(), piece.surfaces.clear(), piece.engines.clear(), piece.engineRatings.clear(), piece.engineExhaustK.clear();
        piece.rotors.clear(), piece.rockets.clear();
        piece.stations.clear(), piece.components.clear(), piece.dispensers.clear();
        piece.cruciformFins = Shape::CruciformFins{};
        piece.valid = false; // (no effect hangs on it: not its aircraft's wing tips' vortices either)
        pieceShapes_[index] = piece;
    }
}

std::string VehicleVisuals::storeType(const std::string& card) {
    std::string name;
    for (char c : card)
        if (c != '-') name += c;
    return name.empty() ? std::string() : "jsbsim:" + name;
}

void VehicleVisuals::retireObject(vsg::ref_ptr<vsg::Object> obj) {
    if (obj) retireRing_[retireSlot_].push_back(std::move(obj));
}

void VehicleVisuals::advanceRetireRing() {
    retireSlot_ = (retireSlot_ + 1u) % kRetireFrames;
    retireRing_[retireSlot_].clear();
}

void VehicleVisuals::resetCarriage(std::size_t index) {
    if (index >= carried_.size()) return;
    carried_[index].clear();
    stationsShown_[index].clear();
    bayOpen_[index].clear();
    if (!storeSwitch_[index]->children.empty()) {
        retireObject(storeSwitch_[index]->children[0].node);
        storeSwitch_[index]->children[0].node = vsg::Group::create();
    }
}

void VehicleVisuals::setStores(std::size_t index, const std::vector<Carried>& stores) {
    if (index >= carried_.size()) return;
    auto same = [](const Carried& a, const Carried& b) { return a.station == b.station && a.type == b.type; };
    if (stores.size() == carried_[index].size() && std::equal(stores.begin(), stores.end(), carried_[index].begin(), same)) return;
    carried_[index] = stores;
    const Shape& shape = slotModels_[index]->shape;
    auto group = vsg::Group::create();
    for (const auto& c : stores) {
        auto& shown = stationsShown_[index];
        if (std::find(shown.begin(), shown.end(), c.station) == shown.end()) shown.push_back(c.station);
        const auto at = shape.stations.find(c.station);
        if (at == shape.stations.end()) continue; // (no such station; one in a bay is drawn in it, its doors over it)
        const std::string key = resolveModel({}, c.type);
        if (key.empty()) continue;
        const Model& m = modelFor(key);
        if (&m == &default_) continue; // (no model of its own: nothing hung there)
        auto xf = vsg::MatrixTransform::create(vsg::translate(at->second.at));
        xf->addChild(m.normal);
        group->addChild(xf);
    }
    if (!storeSwitch_[index]->children.empty()) {
        retireObject(storeSwitch_[index]->children[0].node);
        storeSwitch_[index]->children[0].node = group;
    }
}

void VehicleVisuals::setTailhookPosition(std::size_t index, double deployed01) {
    if (index >= tailhookPos_.size()) return;
    tailhookPos_[index] = std::isfinite(deployed01) ? std::clamp(deployed01, 0.0, 1.0) : 0.0;
}

bool VehicleVisuals::tailhookTipEcef(std::size_t index, vsg::dvec3& outEcef) const noexcept {
    if (index >= poses_.size() || !poses_[index].tailhookTipValid) return false;
    outEcef = poses_[index].tailhookTipEcef;
    return true;
}

void VehicleVisuals::setRefuelBoomActive(std::size_t index, bool active) {
    if (index >= refuelBoomActive_.size()) return;
    refuelBoomActive_[index] = active ? 1u : 0u;
}

void VehicleVisuals::setBayDoors(std::size_t index, const std::vector<std::pair<int, double>>& stationDoors) {
    if (index >= bayOpen_.size()) return;
    const Shape& shape = slotModels_[index]->shape;
    auto& open = bayOpen_[index];
    open.clear();
    for (const auto& [station, opening] : stationDoors) {
        const auto at = shape.stations.find(station);
        if (at == shape.stations.end() || at->second.bay == 0) continue;
        double& o = open[at->second.bay];
        o = std::max(o, std::isfinite(opening) ? opening : 0.0);
    }
}

void VehicleVisuals::assign(std::size_t index, const Model& m) {
    Pose& pose = poses_[index];
    // Defer destruction of any GPU subgraphs/UBOs still referenced by in-flight command buffers.
    retireObject(pose.normal);
    retireObject(pose.geometry);
    retireObject(pose.tacviewNode);
    retireObject(pose.tacviewState);
    for (auto& ubo : pose.wheelUbos) retireObject(ubo);
    if (index < highlight_.size() && highlight_[index]) {
        for (auto& ch : highlight_[index]->children) retireObject(ch.node);
    }
    if (index < segState_.size() && segState_[index]) {
        for (auto& ch : segState_[index]->children) retireObject(ch);
    }
    pose = Pose{};
    if (index < deform_.size()) deform_[index] = DeformState{};
    if (index < cgGroundOffsetM_.size()) cgGroundOffsetM_[index] = 0.0;
    if (index < cgGroundHasOffset_.size()) cgGroundHasOffset_[index] = 0u;
    if (index < cgGroundLastSimTimeS_.size()) cgGroundLastSimTimeS_[index] = std::numeric_limits<double>::quiet_NaN();
    slotModels_[index] = &m;
    resetCarriage(index); // another model: its stations bare, nothing on them
    vsg::ref_ptr<vsg::Node> normal = m.normal;
    if (!m.rig.joints.empty()) {
        if (auto copy = m.rig.copy(m.normal, pose.transforms)) {
            pose.normal = normal = copy;
            pose.joints = m.rig.joints;
        } else {
            LOG_WARN("world") << "vehicle model: its control surfaces could not be copied per vehicle; drawn fixed";
        }
    }
    // The exhaust hangs under this vehicle's own copy of each afterburner
    // node, beside the model's flame mesh, a switch choosing between them.
    pose.flames.assign(pose.transforms.size(), -1);
    pose.flameEngines.assign(pose.transforms.size(), -1);
    pose.flameSwitches.assign(pose.transforms.size(), {});
    pose.placedFlames.clear();
    pose.wheelUbos.assign(pose.transforms.size(), {});
    pose.wheelProfiles.resize(pose.transforms.size());
    pose.lastTireDeflectionM.fill(0.0);

    // Replace each wheeled axle's plain GLB cylinder with its per-model detailed 3D tire+rim+brake
    // mesh bound to a per-slot 64-byte dynamic deformation UBO (shared GPU geometry & pipeline).
    if (tireShaders_ && tireShaders_->valid()) {
        for (std::size_t j = 0; j < pose.joints.size() && j < m.wheelMeshes.size(); ++j) {
            if (pose.joints[j].kind != Joint::Wheel || !m.wheelMeshes[j] || !pose.transforms[j]) continue;
            vsg::ref_ptr<vsg::vec4Array> ubo;
            auto wheelSg = tireShaders_->createWheelInstance(m.wheelMeshes[j], ubo);
            if (!wheelSg) continue;
            if (compiler_ && !compiler_(wheelSg)) {
                LOG_WARN("world") << "could not compile detailed tire shader instance; keeping stock wheel";
                continue;
            }
            pose.transforms[j]->children = {wheelSg};
            pose.wheelUbos[j] = std::move(ubo);
            pose.wheelProfiles[j] = m.wheelProfiles[j];
        }
    }
    if (exhaust_ && exhaust_->valid()) {
        std::size_t k = 0;
        std::array<int, ipc::kTacticalMaxEnginesV1> seenEngine{};
        for (std::size_t j = 0; j < pose.joints.size() && k < Exhaust::kPerSlot; ++j) {
            if (pose.joints[j].kind != Joint::Afterburner) continue;
            auto flame = exhaust_->node(index, k);
            if (!flame) break;
            auto own = vsg::Group::create(); // the model's own flame, shown with the exhaust off
            own->children = pose.transforms[j]->children;
            auto sw = vsg::Switch::create();
            const bool hideAllFlames = tacviewEnabled_ || suppressStaticExhaust_;
            sw->addChild(!hideAllFlames && !exhaustOn_, own);
            sw->addChild(false, flame); // update() shows it while it has something to draw
            pose.transforms[j]->children = {sw};
            // made after the scene was compiled: compiled now (once; without a
            // compiler it is compiled with the scene it is part of)
            const std::size_t f = index * Exhaust::kPerSlot + k;
            bool flameReady = true;
            if (compiler_ && f < flameCompiled_.size() && !flameCompiled_[f]) {
                auto flameGrp = flame.cast<vsg::Group>();
                if (!flameGrp || !flameGrp->children.empty()) {
                    if (!compiler_(flame)) {
                        LOG_WARN("world") << "could not compile an engine's exhaust";
                        flameReady = false;
                    }
                }
                if (flameReady) flameCompiled_[f] = 1;
            }
            if (!flameReady) {
                sw->children[1].node = vsg::Group::create();
            }
            // B-57: legacy 8-engine GLBs (e.g. b52h.glb) repeat fsim:afterburner:0..3 for engines 4..7;
            // map the second occurrence of engine index e to logical engine e + 4 so all 8 engines operate independently.
            int logicalEngine = pose.joints[j].engine;
            if (logicalEngine >= 0 && logicalEngine < static_cast<int>(seenEngine.size())) {
                if (seenEngine[static_cast<std::size_t>(logicalEngine)] > 0 &&
                    logicalEngine + 4 < static_cast<int>(ipc::kTacticalMaxEnginesV1)) {
                    logicalEngine += 4;
                }
                if (logicalEngine < static_cast<int>(seenEngine.size()))
                    ++seenEngine[static_cast<std::size_t>(logicalEngine)];
            }
            pose.flames[j] = flameReady ? static_cast<int>(k) : -1;
            pose.flameEngines[j] = logicalEngine;
            pose.flameSwitches[j] = sw;
            ++k;
        }
        // B-59: manifest-placed turboshaft/turboprop/piston exhaust stacks (UH-1H, UH-60, C-130J, C172)
        // feed directly into world::Exhaust + WingVapour Gladstone-Dale heat-haze raymarching.
        for (const auto& jet : m.shape.jets) {
            if (!jet.exhaustStack || k >= Exhaust::kPerSlot) continue;
            const vsg::dvec3 dir = vsg::length(jet.direction) > 1e-6 ? vsg::normalize(jet.direction) : vsg::dvec3(-1.0, 0.0, 0.0);
            const vsg::dvec3 ref = std::abs(dir.z) < 0.9 ? vsg::dvec3(0.0, 0.0, 1.0) : vsg::dvec3(0.0, 1.0, 0.0);
            const vsg::dvec3 yAxis = vsg::normalize(vsg::cross(ref, dir));
            const vsg::dvec3 zAxis = vsg::normalize(vsg::cross(dir, yAxis));
            vsg::dmat4 inModel(dir.x, dir.y, dir.z, 0.0,
                               yAxis.x, yAxis.y, yAxis.z, 0.0,
                               zAxis.x, zAxis.y, zAxis.z, 0.0,
                               jet.exit.x, jet.exit.y, jet.exit.z, 1.0);
            Pose::PlacedFlame pf;
            pf.flameSlot = static_cast<int>(k);
            pf.engine = jet.engine;
            pf.radius = std::max(jet.radius, 0.05);
            pf.turbineExitK = jet.turbineExitK;
            pf.inModel = inModel;
            pose.placedFlames.push_back(pf);
            ++k;
        }
    }
    auto& children = highlight_[index]->children;
    children[0].node = normal;
    children[1].node = m.highlighted == m.normal ? normal : m.highlighted;
    buildSlotTacviewNode(index, m);
    if (index < segState_.size()) {
        vsg::ref_ptr<vsg::Node> geometry = m.geometry ? m.geometry : default_.geometry;
        if (m.geometry && !m.geometryRig.joints.empty()) {
            if (auto copy = m.geometryRig.copy(m.geometry, pose.transforms)) {
                pose.geometry = geometry = copy;
                pose.joints.insert(pose.joints.end(), m.geometryRig.joints.begin(), m.geometryRig.joints.end());
            }
        }
        segState_[index]->children.clear();
        if (geometry) segState_[index]->addChild(geometry);
    }
    pose.flames.resize(pose.transforms.size(), -1); // the segmentation copy's joints carry none
    pose.flameEngines.resize(pose.transforms.size(), -1);
    pose.flameSwitches.resize(pose.transforms.size());
    pose.wheelUbos.resize(pose.transforms.size());
    pose.wheelProfiles.resize(pose.transforms.size());
}

const std::string& VehicleVisuals::modelOf(std::size_t index) const {
    static const std::string none;
    return index < slotModel_.size() ? slotModel_[index] : none;
}

vsg::ref_ptr<vsg::Node> VehicleVisuals::modelNodeOf(std::size_t slot) const {
    if (slot >= slotModels_.size() || !slotModels_[slot]) return {};
    return slotModels_[slot]->normal;
}

vsg::vec3 VehicleVisuals::debrisTintOf(std::size_t slot) const noexcept {
    if (slot >= slotModel_.size() || slotModel_[slot].empty()) return vsg::vec3(0.45f, 0.48f, 0.52f);
    std::string key = slotModel_[slot];
    if (const auto pipe = key.find('|'); pipe != std::string::npos) key.resize(pipe);
    std::string stem = std::filesystem::path(key).stem().string();
    for (char& c : stem) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (stem == "uh60" || stem == "uh1h" || stem == "ah64" || stem == "ch47")
        return vsg::vec3(0.14f, 0.17f, 0.11f); // Army olive drab
    if (stem == "cf2" || stem == "iris")
        return vsg::vec3(0.11f, 0.12f, 0.13f); // matte carbon composite
    if (stem == "b52h" || stem == "f35a" || stem == "u2s" || stem == "b2a" || stem == "b1b" || stem == "f117")
        return vsg::vec3(0.16f, 0.17f, 0.19f); // dark charcoal / stealth grey
    if (stem == "c172")
        return vsg::vec3(0.62f, 0.63f, 0.65f); // civilian white aluminum
    if (stem == "su27s" || stem == "su30sm" || stem == "su35s" || stem == "j11b" || stem == "j16" || stem == "j20a")
        return vsg::vec3(0.35f, 0.41f, 0.47f); // air-superiority blue-grey
    if (stem == "skua" || stem == "rq4b" || stem == "mq9a" || stem == "e3g" || stem == "e7a" || stem == "kc46a" || stem == "kc135r" ||
        stem == "rc135w")
        return vsg::vec3(0.50f, 0.52f, 0.55f); // light grey composite / transport
    return vsg::vec3(0.44f, 0.47f, 0.51f);     // tactical fighter grey
}

std::vector<VehicleVisuals::SectionVisual> VehicleVisuals::sectionVisualsOf(std::size_t slot) const {
    if (slot >= slotModels_.size() || !slotModels_[slot]) return {};
    const Model& m = *slotModels_[slot];
    if (!m.sectionsBuilt) {
        m.sectionsBuilt = true;
        for (const auto& j : m.rig.joints) {
            if (j.kind != Joint::Section || !j.node) continue;
            // Measure section geometry bounds in body frame (skipping exhaust flames and radar bay covers).
            Extent ext;
            auto group = vsg::Group::create();
            for (const auto& ch : j.node->children) {
                if (!ch) continue;
                if (isExhaustNode(*ch)) continue;
                std::string cname;
                if (ch->getValue("name", cname)) {
                    if (cname.rfind("fsim:cover:", 0) == 0 || cname.rfind("fsim:station:", 0) == 0) continue;
                    // Skip extended landing-gear struts (g0 > 0.5 in rest pose) while keeping flush closed gear doors (g0 < 0.5)
                    // so detached fuselage sections do not show gaping rectangular belly holes.
                    Joint gj;
                    if (Joint::parse(cname, gj) && gj.kind == Joint::Gear && gj.g0 > 0.5) continue;
                }
                group->addChild(ch);
            }
            if (group->children.empty()) continue;
            auto measureXf = vsg::MatrixTransform::create(j.inModel);
            measureXf->addChild(group);
            measureXf->accept(ext);
            if (!ext.box.valid()) continue;
            const vsg::dvec3 ctr = 0.5 * (ext.box.min + ext.box.max);
            auto centered = vsg::MatrixTransform::create(vsg::translate(-ctr) * j.inModel);
            centered->addChild(group);
            SectionVisual sv;
            sv.section = j.section;
            sv.node = centered;
            sv.centroidBodyM = ctr;
            m.sections.push_back(std::move(sv));
        }
    }
    return m.sections;
}

void VehicleVisuals::setWeaponControls(const ms::WeaponControlSnapshotV1& sample) {
    rememberWeaponControls(sample,sample.sampleTimeS);
}
void VehicleVisuals::rememberWeaponControls(const ms::WeaponControlSnapshotV1& sample,double clock) {
    if(sample.slot>=poses_.size() || !std::isfinite(clock)) return;
    if(finHistory_.size()<poses_.size()) finHistory_.resize(poses_.size());
    if(finAngles_.size()<poses_.size()) finAngles_.resize(poses_.size());
    auto& history=finHistory_[sample.slot];
    if(!history.empty() && clock<history.back().clock) history.clear();
    if(!history.empty() && clock==history.back().clock) history.pop_back();
    FinFrame frame; frame.clock=clock; frame.entity=sample.entity; frame.generation=sample.generation;
    if(sample.available) for(const auto& fin:sample.fins)
        if(fin.valid && fin.id && std::isfinite(fin.actualRad)) frame.angles[fin.id]=fin.actualRad;
    history.push_back(std::move(frame));
    while(history.size()>12) history.pop_front(); // same bounded history as body interpolation (Interpolator::kRing)
}
void VehicleVisuals::setWeaponControlsFrame(double clock,const std::vector<ms::WeaponControlSnapshotV1>& samples) {
    if(!std::isfinite(clock)) { clearWeaponControls(); return; }
    for(std::size_t i=0;i<poses_.size();++i) {
        ms::WeaponControlSnapshotV1 missing; missing.slot=static_cast<std::uint32_t>(i);
        rememberWeaponControls(missing,clock);
    }
    for(const auto& sample:samples) rememberWeaponControls(sample,clock);
}
void VehicleVisuals::setWeaponControlsTime(double clock,bool interpolate) {
    finRenderClock_=clock; finInterpolate_=interpolate;
}
void VehicleVisuals::sampleWeaponControls(std::size_t slot,double clock) {
    if(slot>=finAngles_.size()) return;
    auto& out=finAngles_[slot]; out.clear();
    if(slot>=finHistory_.size() || finHistory_[slot].empty() || !std::isfinite(clock)) return;
    const auto& history=finHistory_[slot];
    if(!finInterpolate_ || clock>=history.back().clock) { out=history.back().angles; return; }
    if(clock<history.front().clock) return;
    if(clock==history.front().clock) { out=history.front().angles; return; }
    std::size_t hi=1;
    while(hi<history.size() && history[hi].clock<clock) ++hi;
    const auto& a=history[hi-1]; const auto& b=history[hi];
    if(clock==b.clock) { out=b.angles; return; }
    if(a.entity!=b.entity || a.generation!=b.generation) return;
    const double t=(clock-a.clock)/(b.clock-a.clock);
    for(const auto& [id,angle]:a.angles) {
        const auto found=b.angles.find(id);
        if(found!=b.angles.end()) out[id]=angle+(found->second-angle)*t;
    }
}
void VehicleVisuals::clearWeaponControls() {
    for(auto& values:finAngles_) values.clear();
    for(auto& history:finHistory_) history.clear();
    finRenderClock_=std::numeric_limits<double>::quiet_NaN(); finInterpolate_=true;
}

void VehicleVisuals::update(Span<const sim::VehicleState> states, const ipc::TacticalOverlayFrameV1* tactical) {
    advanceRetireRing();
    const std::size_t n = std::min(states.size(), transforms_.size());
    double clock = std::numeric_limits<double>::quiet_NaN();
    shownFlames_.clear();
    if (tactical) {
        std::fill(refuelBoomActive_.begin(), refuelBoomActive_.end(), 0u);
        for (const auto& rf : tactical->refuels) {
            if (rf.tankerSlot < refuelBoomActive_.size() &&
                rf.method == ipc::kTactRefuelMethodBoom &&
                rf.state != ipc::kTactRefuelStateStowed) {
                refuelBoomActive_[rf.tankerSlot] = 1u;
            }
        }
    }
    for (std::size_t i = 0; i < n; ++i) {
        const ipc::TacticalPropulsionExtWireV1* propExt = nullptr;
        if (tactical) {
            for (const auto& p : tactical->propulsion) {
                if (p.slot == i) {
                    propExt = &p;
                    break;
                }
            }
        }
        vsg::dmat4 m = bodyToEcef(states[i]);
        Pose& pose = poses_[i];
        sampleWeaponControls(i,std::isfinite(finRenderClock_)?finRenderClock_:states[i].simTime);
        pose.lastTireDeflectionM.fill(0.0);

        // Pre-pass for wheeled landing gear:
        //  (1) Compensate vertical live-CG vs empty-CG (model-origin) fuel/store shifts (e.g. high-wing
        //      transports C-17A/C-130J +0.6 m or low-wing tankers KC-46A/E-3G -0.5 m) and enforce an instant
        //      anti-penetration floor so NO tire ever sinks into or hovers above runways or terrain.
        //  (2) Split JSBSim compression into oleo stroke vs elastic tire deflection per wheel leg.
        const Model* slotModel = (i < slotModels_.size() && slotModels_[i]) ? slotModels_[i] : &default_;
        const bool gearNearGround =
            states[i].wheelCount > 0 && !states[i].crashed &&
            std::isfinite(states[i].gearPosition) && states[i].gearPosition >= 0.80 &&
            std::isfinite(states[i].altitudeAglM) && states[i].altitudeAglM <= 30.0;

        if (i < cgGroundOffsetM_.size()) {
            double cgDtS = 1.0 / 60.0;
            if (i < cgGroundLastSimTimeS_.size()) {
                if (std::isfinite(states[i].simTime) && std::isfinite(cgGroundLastSimTimeS_[i])) {
                    const double rawDt = states[i].simTime - cgGroundLastSimTimeS_[i];
                    if (rawDt > 0.0 && rawDt < 1.0) {
                        cgDtS = std::clamp(rawDt, 1e-4, 0.25);
                    } else if (rawDt < -0.5) {
                        // Replay seek backward or session reset: drop stale land ground offset cleanly.
                        cgGroundOffsetM_[i] = 0.0;
                        cgGroundHasOffset_[i] = 0u;
                    }
                }
                if (std::isfinite(states[i].simTime)) cgGroundLastSimTimeS_[i] = states[i].simTime;
            }
            double targetCgOffset = 0.0;
            bool hasGroundMeasure = false;
            bool hasPenetration = false;
            bool overCarrierDeck = false;
            if (gearNearGround && !pose.joints.empty() && ellipsoid_ && (carrierDeckQuery_ || groundQuery_)) {
                double minAnyBottomAgl = 1e9;
                double minGroundedBottomAgl = 1e9;
                bool anyMeasured = false;
                bool groundedMeasured = false;
                for (std::size_t j = 0; j < pose.joints.size(); ++j) {
                    const Joint& jt = pose.joints[j];
                    if (jt.kind != Joint::Wheel || jt.wheel < 0 || jt.wheel >= states[i].wheelCount ||
                        jt.wheel >= sim::VehicleState::kMaxWheels) continue;
                    const vsg::dvec3 axleBody(jt.inModel[3][0], jt.inModel[3][1], jt.inModel[3][2]);
                    const vsg::dvec3 axleEcef = m * axleBody;
                    const vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(axleEcef);
                    const double latRad = vsg::radians(lla.x);
                    const double lonRad = vsg::radians(lla.y);
                    // Carrier decks share exact analytical CarrierGeometry between JSBSim and CarrierVisuals
                    // with 0.000 m originEcef parity: NEVER apply visual CG snapping over carrier decks!
                    if (carrierDeckQuery_ && carrierDeckQuery_(latRad, lonRad).has_value()) {
                        overCarrierDeck = true;
                        break;
                    }
                    if (!groundQuery_) continue;
                    const std::size_t wi = static_cast<std::size_t>(jt.wheel);
                    const double R = std::max(jt.wheelRadius, 0.02);
                    const TireProfile& prof = (j < pose.wheelProfiles.size()) ? pose.wheelProfiles[j] : TireProfile{};
                    const double rimR = std::clamp(static_cast<double>(prof.rimRatio) * R, 0.32 * R, 0.66 * R);
                    const double sideH = std::max(R - rimR, 0.01);
                    const double maxDefl = std::clamp(static_cast<double>(prof.maxDeflSidewallFrac) * sideH, 0.004, 0.45 * sideH);
                    const double maxOleo = std::max(slotModel->maxOleoTravelM[wi], 0.05);
                    const double comp = std::isfinite(states[i].wheelCompressionM[wi]) ? std::max(0.0, states[i].wheelCompressionM[wi]) : 0.0;
                    double nomDefl = std::min(comp * static_cast<double>(prof.staticDeflShare), maxDefl);
                    if (comp > 0.002) nomDefl = std::max(nomDefl, std::min(comp * 0.5, 0.045 * sideH));
                    const double nomOleo = std::clamp(comp - nomDefl, 0.0, maxOleo);

                    if (const auto gh = groundQuery_(latRad, lonRad)) {
                        const double contactBottomAgl = (lla.z - *gh) + nomOleo - (R - nomDefl);
                        anyMeasured = true;
                        minAnyBottomAgl = std::min(minAnyBottomAgl, contactBottomAgl);
                        if (comp > 0.005) {
                            groundedMeasured = true;
                            minGroundedBottomAgl = std::min(minGroundedBottomAgl, contactBottomAgl);
                        }
                    }
                }
                if (!overCarrierDeck && anyMeasured) {
                    hasGroundMeasure = true;
                    if (minAnyBottomAgl < 0.0) {
                        // Strict anti-penetration lift on land terrain DEM LOD mismatch or raw-CG callers
                        hasPenetration = true;
                        targetCgOffset = std::min(-minAnyBottomAgl, 1.25);
                    } else if (states[i].onGround && groundedMeasured &&
                               minGroundedBottomAgl > 0.004 && minGroundedBottomAgl < 0.95) {
                        // Plant grounded wheels flush on land runway
                        targetCgOffset = -minGroundedBottomAgl;
                    } else if (states[i].onGround && minAnyBottomAgl > 0.004 && minAnyBottomAgl < 0.95) {
                        targetCgOffset = -minAnyBottomAgl;
                    }
                }
            }
            if (hasGroundMeasure) {
                if (!cgGroundHasOffset_[i]) {
                    cgGroundOffsetM_[i] = targetCgOffset;
                    cgGroundHasOffset_[i] = 1u;
                } else if (hasPenetration && targetCgOffset > cgGroundOffsetM_[i]) {
                    // Instant upward lift ONLY on real ground penetration (never when relaxing back to 0 airborne!)
                    cgGroundOffsetM_[i] = targetCgOffset;
                } else {
                    const double tauS = states[i].onGround ? 0.08 : 0.65;
                    const double alpha = 1.0 - std::exp(-cgDtS / tauS);
                    cgGroundOffsetM_[i] += (targetCgOffset - cgGroundOffsetM_[i]) * alpha;
                }
            } else if (std::abs(cgGroundOffsetM_[i]) > 1e-5) {
                // Frame-rate-independent smooth exponential decay back to zero once airborne or over carrier deck
                const double alpha = 1.0 - std::exp(-cgDtS / 0.65);
                cgGroundOffsetM_[i] *= (1.0 - alpha);
                if (std::abs(cgGroundOffsetM_[i]) < 1e-4) {
                    cgGroundOffsetM_[i] = 0.0;
                    cgGroundHasOffset_[i] = 0u;
                }
            }
            if (std::abs(cgGroundOffsetM_[i]) > 1e-5) {
                const vsg::dvec3 posEcef(m[3][0], m[3][1], m[3][2]);
                const double rLen = vsg::length(posEcef);
                if (rLen > 1.0) {
                    const vsg::dvec3 up = posEcef / rLen;
                    m[3][0] += up.x * cgGroundOffsetM_[i];
                    m[3][1] += up.y * cgGroundOffsetM_[i];
                    m[3][2] += up.z * cgGroundOffsetM_[i];
                }
            }
        }

        double visualScale = 1.0;
        if (tacviewEnabled_ && tacviewCamera_.valid) {
            const vsg::dvec3 posEcef(m[3][0], m[3][1], m[3][2]);
            const double distM = vsg::length(posEcef - tacviewCamera_.eyeEcef);
            const double reach = (slotModel && slotModel->shape.valid && slotModel->shape.reach() > 0.2)
                                     ? slotModel->shape.reach()
                                     : 7.5;
            const bool isMissile = (i < slotForce_.size() && slotForce_[i] == TacviewForce::Weapon) ||
                                   (slotModel && slotModel->shape.valid &&
                                    (!slotModel->shape.rockets.empty() || reach < 3.5));
            visualScale = computeTacviewScale(distM, tacviewCamera_.fovYRad, tacviewCamera_.viewportHeightPx, reach, isMissile);
        }
        if (i < slotVisualScale_.size()) slotVisualScale_[i] = visualScale;
        transforms_[i]->matrix = (visualScale > 1.0005) ? (m * vsg::scale(visualScale, visualScale, visualScale)) : m;
        if (i < segTransforms_.size()) segTransforms_[i]->matrix = m;
        if (tacviewEnabled_) {
            updateTacviewUbo(i);
            if (i < storeSwitch_.size()) {
                storeSwitch_[i]->children[0].mask = (visible(i) && visualScale <= 1.8) ? onMask_[i] : vsg::MASK_OFF;
            }
            for (std::size_t tj = 0; tj < pose.tacviewTransforms.size() && tj < pose.tacviewJoints.size(); ++tj) {
                Joint& tjnt = pose.tacviewJoints[tj];
                if (tjnt.kind == Joint::BreakCap) {
                    const bool showCap = !sectionOnly_[i].empty()
                                             ? (tjnt.section == sectionOnly_[i] || tjnt.section.empty())
                                             : (!sectionsGone_[i].empty() && (tjnt.section == "centre" || tjnt.section.empty()));
                    pose.tacviewTransforms[tj]->matrix = showCap ? tjnt.rest : vsg::scale(0.0, 0.0, 0.0);
                    continue;
                }
                if (tjnt.kind == Joint::Fin) {
                    tjnt.finAngleRad = std::numeric_limits<double>::quiet_NaN();
                    if (i < finAngles_.size()) {
                        const auto found = finAngles_[i].find(tjnt.finId);
                        if (found != finAngles_[i].end()) tjnt.finAngleRad = found->second;
                    }
                } else if (tjnt.kind == Joint::Station) {
                    const auto& shown = stationsShown_[i];
                    tjnt.shown = std::find(shown.begin(), shown.end(), tjnt.station) != shown.end();
                } else if (tjnt.kind == Joint::BayDoor) {
                    const auto at = bayOpen_[i].find(tjnt.bay);
                    tjnt.opening = at == bayOpen_[i].end() ? 0.0 : at->second;
                } else if (tjnt.kind == Joint::Tailhook) {
                    const auto& gone = sectionsGone_[i];
                    const bool tailGone = states[i].crashed ||
                                          (i < hullRetired_.size() && hullRetired_[i] != 0) ||
                                          std::find(gone.begin(), gone.end(), "tail") != gone.end();
                    if (tailGone) {
                        pose.tacviewTransforms[tj]->matrix = vsg::scale(0.0, 0.0, 0.0);
                        continue;
                    }
                    tjnt.opening = i < tailhookPos_.size() ? tailhookPos_[i] : 0.0;
                } else if (tjnt.kind == Joint::StowedBoom) {
                    tjnt.shown = !(i < refuelBoomActive_.size() && refuelBoomActive_[i] != 0u);
                } else if (tjnt.kind == Joint::Section) {
                    const auto& gone = sectionsGone_[i];
                    const bool hidden = !sectionOnly_[i].empty()
                                            ? tjnt.section != sectionOnly_[i]
                                            : std::find(gone.begin(), gone.end(), tjnt.section) != gone.end();
                    if (hidden) {
                        pose.tacviewTransforms[tj]->matrix = vsg::scale(0.0, 0.0, 0.0);
                        continue;
                    }
                }
                pose.tacviewTransforms[tj]->matrix = tjnt.matrix(states[i]);
            }
        }

        std::array<double, sim::VehicleState::kMaxWheels> legOleoLiftM{};
        std::array<WheelContactSolution, sim::VehicleState::kMaxWheels> legContact{};
        std::array<bool, sim::VehicleState::kMaxWheels> legHasMeasured{};
        std::array<double, sim::VehicleState::kMaxWheels> legMinAxleAglM{};
        std::array<double, sim::VehicleState::kMaxWheels> legRadiusM{};
        std::array<TireProfile, sim::VehicleState::kMaxWheels> legProfile{};
        legMinAxleAglM.fill(1e9);
        for (int k = 0; k < states[i].wheelCount && k < sim::VehicleState::kMaxWheels; ++k) {
            const double c = std::isfinite(states[i].wheelCompressionM[k]) ? std::max(0.0, states[i].wheelCompressionM[k]) : 0.0;
            legOleoLiftM[static_cast<std::size_t>(k)] = c;
        }
        if (gearNearGround && !pose.joints.empty()) {
            for (std::size_t j = 0; j < pose.joints.size(); ++j) {
                const Joint& jt = pose.joints[j];
                if (jt.kind != Joint::Wheel || jt.wheel < 0 || jt.wheel >= sim::VehicleState::kMaxWheels) continue;
                const std::size_t wi = static_cast<std::size_t>(jt.wheel);
                legRadiusM[wi] = std::max(legRadiusM[wi], jt.wheelRadius);
                if (j < pose.wheelProfiles.size()) legProfile[wi] = pose.wheelProfiles[j];
                if (ellipsoid_ && (carrierDeckQuery_ || groundQuery_)) {
                    const vsg::dvec3 axleBody(jt.inModel[3][0], jt.inModel[3][1], jt.inModel[3][2]);
                    const vsg::dvec3 axleEcef = m * axleBody;
                    const vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(axleEcef);
                    const double latRad = vsg::radians(lla.x);
                    const double lonRad = vsg::radians(lla.y);
                    std::optional<double> gh;
                    if (carrierDeckQuery_) gh = carrierDeckQuery_(latRad, lonRad);
                    if (!gh && groundQuery_) gh = groundQuery_(latRad, lonRad);
                    if (gh) {
                        legHasMeasured[wi] = true;
                        legMinAxleAglM[wi] = std::min(legMinAxleAglM[wi], lla.z - *gh);
                    }
                }
            }
            for (int k = 0; k < states[i].wheelCount && k < sim::VehicleState::kMaxWheels; ++k) {
                const std::size_t wi = static_cast<std::size_t>(k);
                if (!(legRadiusM[wi] > 0.0)) continue;
                const double comp = std::isfinite(states[i].wheelCompressionM[k]) ? std::max(0.0, states[i].wheelCompressionM[k]) : 0.0;
                const double maxOleo = slotModel->maxOleoTravelM[wi];
                legContact[wi] = solveWheelContact(comp, legRadiusM[wi], legProfile[wi], maxOleo,
                                                   legHasMeasured[wi], legMinAxleAglM[wi], states[i].onGround);
                legOleoLiftM[wi] = legContact[wi].oleoVerticalLiftM;
            }
        }

        liveInModelScratch_.resize(pose.transforms.size());
        auto& liveInModel = liveInModelScratch_;
        for (std::size_t j = 0; j < pose.transforms.size(); ++j) {
            const int flame = j < pose.flames.size() ? pose.flames[j] : -1;
            if (flame < 0 || !exhaustOn_) {
                Joint& joint = pose.joints[j];
                if (joint.kind == Joint::BreakCap) {
                    const bool showCap = !sectionOnly_[i].empty()
                                             ? (joint.section == sectionOnly_[i] || joint.section.empty())
                                             : (!sectionsGone_[i].empty() && (joint.section == "centre" || joint.section.empty()));
                    pose.transforms[j]->matrix = showCap ? joint.rest : vsg::scale(0.0, 0.0, 0.0);
                    liveInModel[j] = (joint.parentJoint >= 0 && static_cast<std::size_t>(joint.parentJoint) < j)
                                         ? (liveInModel[static_cast<std::size_t>(joint.parentJoint)] * joint.preJoint * pose.transforms[j]->matrix)
                                         : (joint.preJoint * pose.transforms[j]->matrix);
                    continue;
                }
                if(joint.kind==Joint::Fin) {
                    joint.finAngleRad=std::numeric_limits<double>::quiet_NaN();
                    if(i<finAngles_.size()) {
                        const auto found=finAngles_[i].find(joint.finId);
                        if(found!=finAngles_[i].end()) joint.finAngleRad=found->second;
                    }
                } else if (joint.kind == Joint::Station) {
                    const auto& shown = stationsShown_[i];
                    joint.shown = std::find(shown.begin(), shown.end(), joint.station) != shown.end();
                } else if (joint.kind == Joint::BayDoor) {
                    const auto at = bayOpen_[i].find(joint.bay);
                    joint.opening = at == bayOpen_[i].end() ? 0.0 : at->second;
                } else if (joint.kind == Joint::Tailhook) {
                    const auto& gone = sectionsGone_[i];
                    const bool tailGone = states[i].crashed ||
                                          (i < hullRetired_.size() && hullRetired_[i] != 0) ||
                                          std::find(gone.begin(), gone.end(), "tail") != gone.end();
                    if (tailGone) {
                        pose.transforms[j]->matrix = vsg::scale(0.0, 0.0, 0.0);
                        pose.tailhookTipValid = false;
                        liveInModel[j] = joint.inModel;
                        continue;
                    }
                    joint.opening = i < tailhookPos_.size() ? tailhookPos_[i] : 0.0;
                } else if (joint.kind == Joint::StowedBoom) {
                    joint.shown = !(i < refuelBoomActive_.size() && refuelBoomActive_[i] != 0u);
                } else if (joint.kind == Joint::Section) {
                    // a section gone from it (or, for a piece, every section but its own): drawn at no size, and all
                    // that is mounted on it with it. Plastic crumpling is applied continuously across section seams
                    // in applyPlasticMeshDeformation so surviving attached sections stay watertight with zero cracks.
                    const auto& gone = sectionsGone_[i];
                    const bool hidden = !sectionOnly_[i].empty() ? joint.section != sectionOnly_[i]
                                                                 : std::find(gone.begin(), gone.end(), joint.section) != gone.end();
                    if (hidden) {
                        pose.transforms[j]->matrix = vsg::scale(0.0, 0.0, 0.0);
                        liveInModel[j] = joint.inModel;
                        continue;
                    }
                }
                vsg::dmat4 jm;
                double wheelSpinRad = 0.0;
                const bool useGpuTireSpin = (joint.kind == Joint::Wheel && j < pose.wheelUbos.size() && pose.wheelUbos[j]);
                if (joint.kind == Joint::Tailhook) {
                    const vsg::dmat4 parentLivePre = (joint.parentJoint >= 0 && static_cast<std::size_t>(joint.parentJoint) < j)
                                                         ? (liveInModel[static_cast<std::size_t>(joint.parentJoint)] * joint.preJoint)
                                                         : joint.preJoint;
                    const double openFrac = std::clamp(joint.opening, 0.0, 1.0);
                    // Real carrier uplock tucks the stowed hook ~2.5 deg upward into the aft keel recess
                    // (0.0 -> -2.5 deg tucked, blending smoothly to exact physical angle as hook deploys).
                    constexpr double kStowedUplockRad = -2.5 * (3.14159265358979323846 / 180.0);
                    const double cmdAng = (openFrac < 0.06)
                        ? (kStowedUplockRad * (1.0 - openFrac / 0.06) + joint.gearRad * openFrac)
                        : (joint.gearRad * openFrac);
                    double clampedAng = cmdAng;
                    const TailhookGeomSpec hookSpec = slotModel ? resolveTailhookGeomSpec(slotModel->aircraftStem) : TailhookGeomSpec{};
                    const double hookL = (hookSpec.lengthM > 0.2) ? hookSpec.lengthM : 2.15;
                    // Analytical deck/runway anti-penetration clamp so the forged J-hook shoe rides flush
                    // ON TOP of the flight deck or runway (0.00 m through-deck clipping!)
                    if (cmdAng > 1e-4 && ellipsoid_ && (carrierDeckQuery_ || groundQuery_)) {
                        const vsg::dmat4 hingeToEcef = m * parentLivePre * joint.rest;
                        auto evalShoeBottomClearance = [&](double angRad, double& outTipAlt, double& outSurfH) -> bool {
                            const vsg::dmat4 rot = vsg::rotate(angRad, vsg::dvec3(1.0, 0.0, 0.0));
                            // Shoe bottom tip sits at local (0, hookL, 0.12) in buildArticulatedTailhookNode frame
                            const vsg::dvec3 shoeEcef = hingeToEcef * (rot * vsg::dvec3(0.0, hookL, 0.12));
                            const vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(shoeEcef);
                            const double latR = vsg::radians(lla.x);
                            const double lonR = vsg::radians(lla.y);
                            std::optional<double> sh;
                            if (carrierDeckQuery_) sh = carrierDeckQuery_(latR, lonR);
                            if (!sh && groundQuery_) sh = groundQuery_(latR, lonR);
                            if (!sh) return false;
                            outTipAlt = lla.z;
                            outSurfH = *sh;
                            return true;
                        };
                        double tipAlt = 0.0, surfH = 0.0;
                        if (evalShoeBottomClearance(cmdAng, tipAlt, surfH) && tipAlt < surfH + 0.025) {
                            double lo = 0.0, hi = cmdAng;
                            for (int iter = 0; iter < 8; ++iter) {
                                const double mid = 0.5 * (lo + hi);
                                double mAlt = 0.0, mSurf = 0.0;
                                if (evalShoeBottomClearance(mid, mAlt, mSurf) && mAlt < mSurf + 0.025) {
                                    hi = mid;
                                } else {
                                    lo = mid;
                                }
                            }
                            clampedAng = lo;
                        }
                    }
                    jm = joint.rest * vsg::rotate(clampedAng, vsg::dvec3(1.0, 0.0, 0.0));
                    const vsg::dmat4 hookToEcef = m * parentLivePre * jm;
                    // J-hook throat catch point sits at local (0, hookL, 0.08)
                    pose.tailhookTipEcef = hookToEcef * vsg::dvec3(0.0, hookL, 0.08);
                    pose.tailhookTipValid = (joint.opening > 0.01);
                } else if (joint.kind == Joint::Oleo && joint.wheel >= 0 &&
                    joint.wheel < states[i].wheelCount && joint.wheel < sim::VehicleState::kMaxWheels &&
                    !states[i].crashed && std::isfinite(states[i].gearPosition) && states[i].gearPosition >= 0.05) {
                    jm = joint.rest * vsg::translate(joint.gain * legOleoLiftM[static_cast<std::size_t>(joint.wheel)], 0.0, 0.0);
                } else if (useGpuTireSpin) {
                    // Keep the VSG wheel transform in its NON-SPINNING axle-centered rest frame and apply
                    // exact axial spin inside kTireVertGlsl so ground flattening & lighting never wobble
                    // from multi-frame GPU UBO latency even at 250 rad/s catapult speeds.
                    const bool wheelOk = joint.wheel >= 0 && joint.wheel < states[i].wheelCount;
                    const double v = wheelOk && std::isfinite(states[i].wheelSpeedMs[joint.wheel])
                                         ? states[i].wheelSpeedMs[joint.wheel]
                                         : 0.0;
                    const double perSecond = v / (2.0 * 3.14159265358979323846 * std::max(joint.wheelRadius, 0.01));
                    wheelSpinRad = 2.0 * 3.14159265358979323846 * joint.turn(perSecond, states[i].simTime);
                    jm = joint.rest;
                } else {
                    jm = joint.matrix(states[i]);
                }
                if (sectionOnly_[i].empty() && i < deform_.size() && deform_[i].overallDamage >= 0.08f) {
                    const double d = deform_[i].overallDamage;
                    const double sgn = ((j + deform_[i].seed) & 1u) ? 1.0 : -1.0;
                    if (joint.kind == Joint::Surface || joint.kind == Joint::LeadingEdge) {
                        jm = jm * vsg::rotate(sgn * 0.32 * d, 1.0, 0.0, 0.0);
                    } else if (joint.kind == Joint::Propeller || joint.kind == Joint::Blades) {
                        jm = jm * vsg::rotate(0.26 * d, 1.0, 0.0, 0.0) * vsg::scale(0.88, 0.88, 1.0 - 0.35 * d);
                    }
                }
                pose.transforms[j]->matrix = jm;
                const vsg::dmat4 parentLive = (joint.parentJoint >= 0 && static_cast<std::size_t>(joint.parentJoint) < j)
                                                  ? (liveInModel[static_cast<std::size_t>(joint.parentJoint)] * joint.preJoint)
                                                  : joint.preJoint;
                liveInModel[j] = parentLive * jm;

                // Update per-wheel GPU tire spin, contact-patch flattening & aviation PBR lighting UBO
                if (useGpuTireSpin) {
                    const vsg::dmat4 wheelToEcef = m * liveInModel[j];
                    auto unitCol = [](const vsg::dmat4& mat, std::size_t col, const vsg::dvec3& fb) noexcept {
                        const vsg::dvec3 c(mat[col][0], mat[col][1], mat[col][2]);
                        const double l = vsg::length(c);
                        return l > 1e-9 ? (c / l) : fb;
                    };
                    const vsg::dvec3 c0 = unitCol(wheelToEcef, 0u, vsg::dvec3(1.0, 0.0, 0.0));
                    const vsg::dvec3 c1 = unitCol(wheelToEcef, 1u, vsg::dvec3(0.0, 1.0, 0.0));
                    const vsg::dvec3 c2 = unitCol(wheelToEcef, 2u, vsg::dvec3(0.0, 0.0, 1.0));
                    const vsg::dvec3 axleEcef(wheelToEcef[3][0], wheelToEcef[3][1], wheelToEcef[3][2]);
                    const vsg::dvec3 upEcef = vsg::length2(axleEcef) > 1.0 ? vsg::normalize(axleEcef) : vsg::dvec3(0.0, 0.0, 1.0);
                    const vsg::dvec3 sunEcef = vsg::length2(sunDirEcef_) > 1e-6 ? vsg::normalize(sunDirEcef_) : upEcef;
                    auto toLocal = [&](const vsg::dvec3& v) noexcept {
                        const vsg::vec3 out(static_cast<float>(vsg::dot(c0, v)),
                                            static_cast<float>(vsg::dot(c1, v)),
                                            static_cast<float>(vsg::dot(c2, v)));
                        const float l = vsg::length(out);
                        return l > 1e-5f ? (out / l) : vsg::vec3(0.0f, 0.0f, 1.0f);
                    };

                    const TireProfile& prof = pose.wheelProfiles[j];
                    const double R = std::max(joint.wheelRadius, 0.02);
                    const double rimR = std::clamp(static_cast<double>(prof.rimRatio) * R, 0.32 * R, 0.66 * R);
                    const double sideH = std::max(R - rimR, 0.01);
                    const double maxDefl = std::clamp(static_cast<double>(prof.maxDeflSidewallFrac) * sideH, 0.004, 0.45 * sideH);

                    double deflM = 0.0;
                    double gOffsetM = 100.0;
                    if (gearNearGround && joint.wheel >= 0 && joint.wheel < sim::VehicleState::kMaxWheels) {
                        const std::size_t wi = static_cast<std::size_t>(joint.wheel);
                        if ((carrierDeckQuery_ || groundQuery_) && ellipsoid_) {
                            const vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(axleEcef);
                            const double latR = vsg::radians(lla.x);
                            const double lonR = vsg::radians(lla.y);
                            // Query moving carrier flight deck FIRST so carrier tire contact-patch flattening
                            // works identically to land runways!
                            std::optional<double> gh;
                            if (carrierDeckQuery_) gh = carrierDeckQuery_(latR, lonR);
                            if (!gh && groundQuery_) gh = groundQuery_(latR, lonR);
                            if (gh) {
                                const double liveAxleAgl = lla.z - *gh;
                                if (liveAxleAgl < R) {
                                    deflM = std::clamp(R - liveAxleAgl, 0.0, maxDefl);
                                    gOffsetM = liveAxleAgl;
                                }
                            } else {
                                deflM = legContact[wi].tireDeflectionM;
                                gOffsetM = legContact[wi].groundOffsetAlongNormalM;
                            }
                        } else {
                            deflM = legContact[wi].tireDeflectionM;
                            gOffsetM = legContact[wi].groundOffsetAlongNormalM;
                        }
                        pose.lastTireDeflectionM[wi] = std::max(pose.lastTireDeflectionM[wi], deflM);
                    }

                    const vsg::vec3 gN = toLocal(upEcef);
                    const vsg::vec3 sL = toLocal(sunEcef);
                    const vsg::vec3 uL = toLocal(upEcef);
                    auto& ubo = pose.wheelUbos[j];
                    ubo->set(0, vsg::vec4(gN.x, gN.y, gN.z, static_cast<float>(gOffsetM)));
                    ubo->set(1, vsg::vec4(static_cast<float>(R), static_cast<float>(rimR),
                                          static_cast<float>(deflM), prof.bulgeFactor));
                    ubo->set(2, vsg::vec4(sL.x, sL.y, sL.z, daylight_));
                    ubo->set(3, vsg::vec4(uL.x, uL.y, uL.z, 1.0f));
                    ubo->set(4, vsg::vec4(static_cast<float>(wheelSpinRad), static_cast<float>(maxDefl), 0.0f, 0.0f));
                    ubo->dirty();
                }
                continue;
            }
            liveInModel[j] = pose.joints[j].inModel;
            // the exhaust sizes itself: its node stays as the model placed it
            // (or as whatever turns it)
            const Joint& joint = pose.joints[j];
            const int logicalEngine = (j < pose.flameEngines.size() && pose.flameEngines[j] >= 0) ? pose.flameEngines[j] : joint.engine;
            pose.transforms[j]->matrix = joint.rest;
            Exhaust::Kind kind;
            double ry = joint.radiusY, rz = joint.radiusZ;
            if (i < slotModels_.size() && slotModels_[i]) {
                const auto& shapeRef = slotModels_[i]->shape;
                const auto findEngine = [&](const auto& table) {
                    auto it = table.find(logicalEngine);
                    if (it == table.end()) it = table.find(joint.engine);
                    return it;
                };
                if (const auto at = findEngine(shapeRef.engines); at != shapeRef.engines.end())
                    kind = Exhaust::Kind{at->second.first, at->second.second};
                if (const auto at = findEngine(shapeRef.engineRatings); at != shapeRef.engineRatings.end())
                    kind.dryThrustN = at->second[0], kind.reheatThrustN = at->second[1];
                if (const auto at = findEngine(shapeRef.engineExhaustK); at != shapeRef.engineExhaustK.end())
                    kind.turbineExitK = at->second;
                const auto& rockets = shapeRef.rockets;
                if (const auto at = rockets.find(joint.engine); at != rockets.end()) {
                    // a missile's motor: its node carries no flame to size it by; its exit is the manifest's
                    kind.rocket = true, kind.augmented = false;
                    kind.smoke = static_cast<Exhaust::Kind::Smoke>(std::clamp(at->second.smoke, 0, 2));
                    kind.peakThrustN = at->second.peakThrustN;
                    ry = rz = 0.5 * at->second.exitDiameterM;
                }
            }
            const bool hideAllFlames = tacviewEnabled_ || suppressStaticExhaust_;
            const bool shows = !hideAllFlames && visible(i) && !states[i].crashed &&
                               exhaust_->set(i, static_cast<std::size_t>(flame), ry, rz, states[i], logicalEngine, kind, propExt, &joint.inModel);
            // where it runs from: its node at rest in the body, the body in the world
            if (shows) shownFlames_.push_back({static_cast<std::uint32_t>(i * Exhaust::kPerSlot + static_cast<std::size_t>(flame)), m * joint.inModel});
            // (left out of the vehicles' depth pass: gas, and as costly again drawn there)
            pose.flameSwitches[j]->children[1].mask = shows ? render::Viewer::kNotInPrepass : vsg::MASK_OFF;
        }
        // B-59: manifest-placed turboshaft / turboprop / piston exhaust stacks (heat-haze shimmer via WingVapour)
        if (exhaust_ && exhaustOn_ && !tacviewEnabled_ && !suppressStaticExhaust_ && !pose.placedFlames.empty() && sectionOnly_[i].empty()) {
            for (const auto& pf : pose.placedFlames) {
                if (pf.flameSlot < 0) continue;
                Exhaust::Kind kind;
                kind.augmented = false;
                kind.exhaustStack = true;
                kind.turbineExitK = pf.turbineExitK;
                const bool shows = visible(i) && !states[i].crashed &&
                                   exhaust_->set(i, static_cast<std::size_t>(pf.flameSlot), pf.radius, pf.radius,
                                                 states[i], pf.engine, kind, propExt, &pf.inModel);
                if (shows) {
                    shownFlames_.push_back({static_cast<std::uint32_t>(i * Exhaust::kPerSlot + static_cast<std::size_t>(pf.flameSlot)),
                                            m * pf.inModel});
                }
            }
        }
        if (visible_[i] && !std::isfinite(clock) && std::isfinite(states[i].simTime)) clock = states[i].simTime;
    }
    if (exhaust_ && exhaustOn_) {
        exhaust_->setFrame(std::isfinite(clock) ? clock : 0.0, daylight_);
        exhaust_->commit();
    }
}

const Exhaust* VehicleVisuals::exhaustData() const noexcept { return exhaust_ && exhaust_->valid() ? exhaust_.get() : nullptr; }

void VehicleVisuals::updateFlameSwitches() {
    const bool hideAll = tacviewEnabled_ || suppressStaticExhaust_;
    for (auto& pose : poses_) {
        for (auto& sw : pose.flameSwitches) {
            if (!sw || sw->children.size() < 2) continue;
            sw->children[0].mask = (!hideAll && !exhaustOn_) ? vsg::MASK_ALL : vsg::MASK_OFF;
            if (hideAll || !exhaustOn_) sw->children[1].mask = vsg::MASK_OFF;
        }
    }
}

void VehicleVisuals::setExhaust(bool on) {
    on = on && exhaust_ && exhaust_->valid();
    if (on == exhaustOn_) return;
    exhaustOn_ = on;
    updateFlameSwitches();
}

void VehicleVisuals::setSuppressStaticExhaust(bool suppress) {
    if (suppress == suppressStaticExhaust_) return;
    suppressStaticExhaust_ = suppress;
    updateFlameSwitches();
}

double VehicleVisuals::computeTacviewScale(double distanceM,
                                           double fovYRad,
                                           double viewportHeightPx,
                                           double refRadiusM,
                                           bool isMissile) noexcept {
    if (!std::isfinite(distanceM) || distanceM <= 240.0) return 1.0;
    const double safeFov = std::clamp(std::isfinite(fovYRad) ? fovYRad : 0.7853981633974483, 0.08, 2.2);
    const double safeH = std::clamp(std::isfinite(viewportHeightPx) ? viewportHeightPx : 1080.0, 240.0, 8640.0);
    const double safeR = std::max(std::isfinite(refRadiusM) ? refRadiusM : 7.5, 1.35);

    // DPI-consistent visual span: 68 px on 1080p (~136 px on 4K) for fighters,
    // 84 px for heavy AWACS/tankers (refRadiusM > 14 m), 44 px for missiles, with gentle
    // perspective range cue and high BVR scale cap so silhouettes stay legible without bloating missiles.
    double baseTargetPx = isMissile ? 44.0 : (safeR > 14.0 ? 84.0 : 68.0);
    const double rangeFrac = std::clamp((distanceM - 2000.0) / 80000.0, 0.0, 1.0);
    const double depthCue = 1.08 - 0.16 * rangeFrac;
    const double dpiScale = std::clamp(safeH / 1080.0, 0.75, 2.5);
    const double targetFrac = (baseTargetPx * depthCue * dpiScale) / safeH;

    // Projected span = (2 * R * s) / (2 * d * tan(fovY / 2)) = targetFrac => s = d * tan(fovY/2) * targetFrac / R
    const double rawScale = (distanceM * std::tan(0.5 * safeFov) * targetFrac) / safeR;
    const double maxScale = isMissile ? 580.0 : 420.0;
    const double clamped = std::clamp(rawScale, 1.0, maxScale);

    // Smooth C1 ramp from 240 m to 480 m so carrier deck & close formation stay strictly 1:1
    const double u = std::clamp((distanceM - 240.0) / 240.0, 0.0, 1.0);
    const double taper = u * u * (3.0 - 2.0 * u);
    return 1.0 + (clamped - 1.0) * taper;
}

TacviewForce VehicleVisuals::classifyTacviewForce(const std::string& faction,
                                                  const std::string& role,
                                                  const std::string& type) noexcept {
    auto lower = [](std::string s) {
        for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return s;
    };
    const std::string f = lower(faction);
    const std::string r = lower(role);
    const std::string t = lower(type);
    const std::string comb = f + " " + t;
    if (r == "missile" || r == "weapon" || r == "munitions" || r == "bomb" ||
        comb.find("aim120") != std::string::npos || comb.find("aim9") != std::string::npos ||
        comb.find("aim54") != std::string::npos || comb.find("aim7") != std::string::npos ||
        comb.find("pl15") != std::string::npos || comb.find("pl10") != std::string::npos ||
        comb.find("pl12") != std::string::npos || comb.find("r77") != std::string::npos ||
        comb.find("r73") != std::string::npos || comb.find("r27") != std::string::npos ||
        comb.find("agm") != std::string::npos || comb.find("gbu") != std::string::npos ||
        comb.find("meteor") != std::string::npos || comb.find("mica") != std::string::npos ||
        comb.find("r37") != std::string::npos || comb.find("aim174") != std::string::npos ||
        comb.find("mk8") != std::string::npos || comb.find("missile") != std::string::npos) {
        return TacviewForce::Weapon;
    }
    auto hasWord = [](const std::string& hay, const char* word) {
        const std::size_t wlen = std::char_traits<char>::length(word);
        std::size_t pos = 0;
        while ((pos = hay.find(word, pos)) != std::string::npos) {
            const bool leftOk = (pos == 0) || !std::isalpha(static_cast<unsigned char>(hay[pos - 1]));
            const bool rightOk = (pos + wlen >= hay.size()) || !std::isalpha(static_cast<unsigned char>(hay[pos + wlen]));
            if (leftOk && rightOk) return true;
            pos += wlen;
        }
        return false;
    };
    if (hasWord(f, "red") || f.find("hostile") != std::string::npos ||
        f.find("enemy") != std::string::npos || f.find("opfor") != std::string::npos ||
        f.find("bandit") != std::string::npos || f.find("aggressor") != std::string::npos ||
        f.find("dragon") != std::string::npos || f.find("flanker") != std::string::npos ||
        f.find("fulcrum") != std::string::npos || f.find("felon") != std::string::npos ||
        f.find("plaaf") != std::string::npos || f.find("ruaf") != std::string::npos) {
        return TacviewForce::Red;
    }
    if (hasWord(f, "blue") || f.find("friendly") != std::string::npos ||
        hasWord(f, "ally") || f.find("allied") != std::string::npos ||
        f.find("blufor") != std::string::npos || f.find("viper") != std::string::npos ||
        f.find("eagle") != std::string::npos || f.find("raptor") != std::string::npos ||
        f.find("hornet") != std::string::npos || f.find("growler") != std::string::npos ||
        f.find("wedgetail") != std::string::npos || f.find("hawkeye") != std::string::npos ||
        f.find("tanker") != std::string::npos || hasWord(f, "usn") || hasWord(f, "usaf")) {
        return TacviewForce::Blue;
    }
    // Fallback to airframe type family when callsign carries no side prefix
    if (t.find("su27") != std::string::npos || t.find("su30") != std::string::npos ||
        t.find("su35") != std::string::npos || t.find("su57") != std::string::npos ||
        t.find("su25") != std::string::npos || t.find("mig29") != std::string::npos ||
        t.find("j10") != std::string::npos || t.find("j11") != std::string::npos ||
        t.find("j15") != std::string::npos || t.find("j16") != std::string::npos ||
        t.find("j20") != std::string::npos || t.find("kj500") != std::string::npos ||
        t.find("h6k") != std::string::npos || t.find("il78") != std::string::npos ||
        t.find("sam_s400") != std::string::npos || t.find("hq9") != std::string::npos ||
        t.find("yj91") != std::string::npos) {
        return TacviewForce::Red;
    }
    if (t.find("f22") != std::string::npos || t.find("f35") != std::string::npos ||
        t.find("fa18") != std::string::npos || t.find("ea18") != std::string::npos ||
        t.find("f15") != std::string::npos || t.find("f16") != std::string::npos ||
        t.find("e7a") != std::string::npos || t.find("e3g") != std::string::npos ||
        t.find("e2d") != std::string::npos || t.find("kc135") != std::string::npos ||
        t.find("kc46") != std::string::npos || t.find("b2a") != std::string::npos ||
        t.find("b52") != std::string::npos || t.find("c17a") != std::string::npos ||
        t.find("sam_patriot") != std::string::npos || t.find("mim104") != std::string::npos ||
        t.find("agm88") != std::string::npos) {
        return TacviewForce::Blue;
    }
    return TacviewForce::Neutral;
}

void VehicleVisuals::buildSlotTacviewNode(std::size_t index, const Model& m) {
    if (index >= poses_.size() || index >= highlight_.size()) return;
    Pose& pose = poses_[index];
    retireObject(pose.tacviewNode);
    retireObject(pose.tacviewState);
    pose.tacviewNode.reset();
    pose.tacviewState.reset();
    pose.tacviewUbo.reset();
    pose.tacviewUboValid = false;
    pose.tacviewJoints.clear();
    pose.tacviewTransforms.clear();

    auto& children = highlight_[index]->children;
    while (children.size() < 3) highlight_[index]->addChild(false, children[0].node);
    retireObject(children[2].node);

    vsg::ref_ptr<vsg::Node> geom = m.tacviewGeometry ? m.tacviewGeometry : default_.tacviewGeometry;
    const Rig& rig = m.tacviewGeometry ? m.tacviewRig : default_.tacviewRig;
    if (geom && tacviewShaders_ && tacviewShaders_->valid()) {
        vsg::ref_ptr<vsg::Node> slotGeom = geom;
        if (!rig.joints.empty()) {
            if (auto copy = rig.copy(geom, pose.tacviewTransforms)) {
                pose.tacviewNode = slotGeom = copy;
                pose.tacviewJoints = rig.joints;
            }
        }
        const TacviewForce force = index < slotForce_.size() ? slotForce_[index] : TacviewForce::Neutral;
        const bool isSel = (static_cast<int>(index) == selected_);
        const float scale = static_cast<float>(index < slotVisualScale_.size() ? slotVisualScale_[index] : 1.0);
        if (index < slotTacviewState_.size() && slotTacviewState_[index] && slotTacviewUbo_[index]) {
            // Reuse the slot's precompiled StateGroup + UBO descriptor set (compiled once at startup)
            // so spawning missiles or swapping already-loaded models never triggers runtime viewer.compile().
            for (auto& oldCh : slotTacviewState_[index]->children) retireObject(oldCh);
            slotTacviewState_[index]->children.assign(1, slotGeom);
            TacviewEntityShaderLibrary::writeEntityUbo(*slotTacviewUbo_[index], force, isSel, scale);
            pose.tacviewState = slotTacviewState_[index];
            pose.tacviewUbo = slotTacviewUbo_[index];
            pose.tacviewUboValid = true;
            pose.tacviewUboForce = force;
            pose.tacviewUboSelected = isSel;
            pose.tacviewUboScale = scale;
        } else {
            pose.tacviewState = tacviewShaders_->createEntityInstance(slotGeom, pose.tacviewUbo, force, isSel);
            if (pose.tacviewState && compiler_ && !compiler_(pose.tacviewState)) {
                LOG_WARN("world") << "could not compile Tacview 3-D entity state for slot " << index;
                pose.tacviewState.reset();
                pose.tacviewUbo.reset();
            }
            pose.tacviewUboValid = (pose.tacviewUbo != nullptr);
            pose.tacviewUboForce = force;
            pose.tacviewUboSelected = isSel;
            pose.tacviewUboScale = 1.0f;
            if (index < slotTacviewState_.size()) {
                slotTacviewState_[index] = pose.tacviewState;
                slotTacviewUbo_[index] = pose.tacviewUbo;
            }
        }
    }
    children[2].node = pose.tacviewState ? vsg::ref_ptr<vsg::Node>(pose.tacviewState) : children[0].node;
}

void VehicleVisuals::updateTacviewUbo(std::size_t index) {
    if (index >= poses_.size() || !poses_[index].tacviewUbo) return;
    auto& pose = poses_[index];
    const TacviewForce force = index < slotForce_.size() ? slotForce_[index] : TacviewForce::Neutral;
    const bool isSel = (static_cast<int>(index) == selected_);
    const float scale = static_cast<float>(index < slotVisualScale_.size() ? slotVisualScale_[index] : 1.0);
    if (pose.tacviewUboValid &&
        pose.tacviewUboForce == force &&
        pose.tacviewUboSelected == isSel &&
        std::abs(pose.tacviewUboScale - scale) <= 1e-4f) {
        return;
    }
    TacviewEntityShaderLibrary::writeEntityUbo(*pose.tacviewUbo, force, isSel, scale);
    pose.tacviewUboValid = true;
    pose.tacviewUboForce = force;
    pose.tacviewUboSelected = isSel;
    pose.tacviewUboScale = scale;
}

void VehicleVisuals::setTacviewMode(bool enabled, const TacviewCamera& camera) {
    tacviewCamera_ = camera;
    if (enabled == tacviewEnabled_) return;
    tacviewEnabled_ = enabled;
    if (!tacviewEnabled_) {
        std::fill(slotVisualScale_.begin(), slotVisualScale_.end(), 1.0);
    }
    for (std::size_t i = 0; i < highlight_.size(); ++i) {
        applySwitch(i);
        if (tacviewEnabled_) updateTacviewUbo(i);
    }
    updateFlameSwitches();
}

void VehicleVisuals::setSlotForce(std::size_t index, TacviewForce force) {
    if (index >= slotForce_.size()) return;
    if (slotForce_[index] == force) return;
    slotForce_[index] = force;
    updateTacviewUbo(index);
}

void VehicleVisuals::applySwitch(std::size_t index) {
    auto& sw = highlight_[index];
    const bool drawn = visible(index);
    std::size_t on = static_cast<int>(index) == selected_ ? 1 : 0;
    if (tacviewEnabled_ && sw->children.size() > 2) on = 2;
    for (std::size_t i = 0; i < sw->children.size(); ++i) sw->children[i].mask = (drawn && i == on) ? onMask_[index] : vsg::MASK_OFF;
    if (index < storeSwitch_.size()) {
        const bool hideStores = tacviewEnabled_ && index < slotVisualScale_.size() && slotVisualScale_[index] > 1.8;
        storeSwitch_[index]->children[0].mask = (drawn && !hideStores) ? onMask_[index] : vsg::MASK_OFF;
    }
    // The segmentation copy is never highlighted, but it hides and masks alike.
    if (index < segSwitch_.size()) segSwitch_[index]->children[0].mask = drawn ? onMask_[index] : vsg::MASK_OFF;
}

void VehicleVisuals::setMask(std::size_t index, vsg::Mask mask) {
    if (index >= onMask_.size() || onMask_[index] == mask) return;
    onMask_[index] = mask;
    applySwitch(index);
}

void VehicleVisuals::setSelected(int index) {
    if (selected_ == index) return;
    const int previous = selected_;
    selected_ = index;
    if (previous >= 0 && static_cast<std::size_t>(previous) < highlight_.size()) {
        applySwitch(static_cast<std::size_t>(previous));
        updateTacviewUbo(static_cast<std::size_t>(previous));
    }
    if (selected_ >= 0 && static_cast<std::size_t>(selected_) < highlight_.size()) {
        applySwitch(static_cast<std::size_t>(selected_));
        updateTacviewUbo(static_cast<std::size_t>(selected_));
    }
}

void VehicleVisuals::setAtmosphere(double seaLevelK, double seaLevelPa) noexcept {
    if (exhaust_) exhaust_->setAtmosphere(seaLevelK, seaLevelPa);
}

void VehicleVisuals::setVisible(std::size_t index, bool visible) {
    if(!visible && index<finAngles_.size()) finAngles_[index].clear();
    if(!visible && index<finHistory_.size()) finHistory_[index].clear();
    if (index >= visible_.size() || (visible_[index] != 0) == visible) return;
    visible_[index] = visible ? 1 : 0;
    applySwitch(index);
}

} // namespace fsim::world
