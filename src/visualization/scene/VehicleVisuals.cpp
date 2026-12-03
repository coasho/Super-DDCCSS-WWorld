#include "visualization/scene/VehicleVisuals.h"

#include "foundation/core/Log.h"
#include "visualization/render/Viewer.h"
#include "visualization/vfx/effects/Exhaust.h"
#include "visualization/scene/FlatGeometry.h"
#include "visualization/scene/Frames.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <set>
#include <sstream>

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

/// Move outboard wingtip appendage triangles (e.g. LAU-129 wingtip missile rails, wingtip EW pods,
/// winglets) that Hangar's 2-D wing-planform slicer left inside `fsim:section:centre` / `tail` / `nose`
/// onto `fsim:section:left-wing` or `fsim:section:right-wing` at load time, without modifying on-disk GLBs.
/// Artificial cut-cap triangles generated across those rails are dropped so detached wings keep intact
/// wingtip hardware and the parent fuselage leaves zero floating fragments behind.
void reparentOutboardWingtipIslands(vsg::Node& root) {
    struct SectionRef {
        std::string name;
        vsg::MatrixTransform* node = nullptr;
        vsg::dmat4 inModel;
    };
    struct CollectSections : public vsg::Visitor {
        std::vector<SectionRef> sections;
        vsg::dmat4 matrix;
        void apply(vsg::Object& o) override { o.traverse(*this); }
        void apply(vsg::MatrixTransform& t) override {
            const vsg::dmat4 outer = matrix;
            matrix = matrix * t.matrix;
            std::string name;
            if (t.getValue("name", name) && name.rfind("fsim:section:", 0) == 0)
                sections.push_back({name.substr(13), &t, matrix});
            t.traverse(*this);
            matrix = outer;
        }
    };
    CollectSections collect;
    root.accept(collect);

    const SectionRef* leftWing = nullptr;
    const SectionRef* rightWing = nullptr;
    for (const auto& s : collect.sections) {
        if (s.name == "left-wing") leftWing = &s;
        else if (s.name == "right-wing") rightWing = &s;
    }
    if (!leftWing || !rightWing) return;

    auto measureSectionBox = [](const SectionRef& sec) {
        vsg::dbox box;
        struct BoxWalk : public vsg::ConstVisitor {
            vsg::dbox& box;
            vsg::dmat4 matrix;
            explicit BoxWalk(vsg::dbox& b, const vsg::dmat4& m) : box(b), matrix(m) {}
            void apply(const vsg::Object& o) override { o.traverse(*this); }
            void apply(const vsg::Transform& t) override {
                const vsg::dmat4 outer = matrix;
                matrix = t.transform(matrix);
                t.traverse(*this);
                matrix = outer;
            }
            void apply(const vsg::MatrixTransform& t) override {
                std::string name;
                if (t.getValue("name", name) &&
                    (name.rfind("fsim:cover:", 0) == 0 || name.rfind("fsim:gear:", 0) == 0 ||
                     name.rfind("fsim:station:", 0) == 0 || isExhaustNode(t)))
                    return;
                apply(static_cast<const vsg::Transform&>(t));
            }
            void addArrays(const vsg::BufferInfoList& arrays) {
                if (arrays.empty() || !arrays[0] || !arrays[0]->data) return;
                auto verts = arrays[0]->data.cast<vsg::vec3Array>();
                if (!verts) return;
                for (const auto& v : *verts) box.add(matrix * vsg::dvec3(v.x, v.y, v.z));
            }
            void apply(const vsg::VertexIndexDraw& d) override { addArrays(d.arrays); }
            void apply(const vsg::VertexDraw& d) override { addArrays(d.arrays); }
            void apply(const vsg::Geometry& g) override { addArrays(g.arrays); }
        };
        BoxWalk walk(box, sec.inModel);
        for (const auto& ch : sec.node->children)
            if (ch) ch->accept(walk);
        return box;
    };

    const vsg::dbox leftBox = measureSectionBox(*leftWing);
    const vsg::dbox rightBox = measureSectionBox(*rightWing);
    if (!leftBox.valid() || !rightBox.valid()) return;

    const double halfSpan = 0.5 * (rightBox.max.y - leftBox.min.y);
    if (halfSpan < 2.0) return;
    const double centerY = 0.5 * (leftBox.min.y + rightBox.max.y);
    const double yCut = 0.88 * halfSpan;
    const double xMin = std::min(leftBox.min.x, rightBox.min.x) - 1.2;
    const double xMax = std::max(leftBox.max.x, rightBox.max.x) + 1.2;
    const double zMin = std::min(leftBox.min.z, rightBox.min.z) - 0.8;
    const double zMax = std::max(leftBox.max.z, rightBox.max.z) + 0.8;

    auto classifyPoint = [&](const vsg::dvec3& p) -> int {
        if (p.x < xMin || p.x > xMax || p.z < zMin || p.z > zMax) return 0;
        const double dy = p.y - centerY;
        if (dy < -yCut) return -1;
        if (dy > yCut) return 1;
        return 0;
    };

    auto attachMovedDraw = [](const SectionRef& wing, const vsg::dmat4& curMat,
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
        auto relXf = vsg::MatrixTransform::create(vsg::inverse(wing.inModel) * curMat);
        relXf->addChild(payload);
        wing.node->addChild(relXf);
    };

    auto splitDraw = [&](vsg::VertexIndexDraw& draw, const vsg::dmat4& curMat,
                         const std::vector<const vsg::StateGroup*>& sgStack) -> bool {
        if (draw.arrays.empty() || !draw.arrays[0] || !draw.arrays[0]->data) return false;
        if (!draw.indices || !draw.indices->data || draw.indexCount < 3) return false;
        auto verts = draw.arrays[0]->data.cast<vsg::vec3Array>();
        if (!verts || verts->empty()) return false;

        bool isCap = false;
        for (const auto* s : sgStack)
            if (isBreakCapStateGroup(*s)) isCap = true;

        auto runTyped = [&](const auto& arr) -> bool {
            using ArrayT = typename std::decay_t<decltype(arr)>::element_type;
            using IndexT = typename ArrayT::value_type;
            const std::size_t first = static_cast<std::size_t>(draw.firstIndex);
            const std::size_t count = static_cast<std::size_t>(draw.indexCount);
            if (first + count > arr->size()) return false;

            std::vector<IndexT> keepIdx, leftIdx, rightIdx;
            keepIdx.reserve(count);
            for (std::size_t i = 0; i + 2 < count; i += 3) {
                const IndexT ia = arr->at(first + i);
                const IndexT ib = arr->at(first + i + 1);
                const IndexT ic = arr->at(first + i + 2);
                const std::int64_t va = static_cast<std::int64_t>(ia) + draw.vertexOffset;
                const std::int64_t vb = static_cast<std::int64_t>(ib) + draw.vertexOffset;
                const std::int64_t vc = static_cast<std::int64_t>(ic) + draw.vertexOffset;
                if (va < 0 || vb < 0 || vc < 0 || static_cast<std::size_t>(va) >= verts->size() ||
                    static_cast<std::size_t>(vb) >= verts->size() || static_cast<std::size_t>(vc) >= verts->size()) {
                    keepIdx.push_back(ia);
                    keepIdx.push_back(ib);
                    keepIdx.push_back(ic);
                    continue;
                }
                const auto& a = verts->at(static_cast<std::size_t>(va));
                const auto& b = verts->at(static_cast<std::size_t>(vb));
                const auto& c = verts->at(static_cast<std::size_t>(vc));
                const int ca = classifyPoint(curMat * vsg::dvec3(a.x, a.y, a.z));
                const int cb = classifyPoint(curMat * vsg::dvec3(b.x, b.y, b.z));
                const int cc = classifyPoint(curMat * vsg::dvec3(c.x, c.y, c.z));
                if (ca < 0 && cb < 0 && cc < 0) {
                    leftIdx.push_back(ia);
                    leftIdx.push_back(ib);
                    leftIdx.push_back(ic);
                } else if (ca > 0 && cb > 0 && cc > 0) {
                    rightIdx.push_back(ia);
                    rightIdx.push_back(ib);
                    rightIdx.push_back(ic);
                } else {
                    keepIdx.push_back(ia);
                    keepIdx.push_back(ib);
                    keepIdx.push_back(ic);
                }
            }
            if (leftIdx.empty() && rightIdx.empty()) return false;

            if (!isCap) {
                auto emit = [&](const SectionRef& wing, const std::vector<IndexT>& moved) {
                    if (moved.empty()) return;
                    auto movedArr = ArrayT::create(moved.size());
                    std::copy(moved.begin(), moved.end(), movedArr->begin());
                    auto movedDraw = vsg::VertexIndexDraw::create();
                    movedDraw->arrays = draw.arrays;
                    movedDraw->assignIndices(movedArr);
                    movedDraw->indexCount = static_cast<std::uint32_t>(moved.size());
                    movedDraw->instanceCount = draw.instanceCount;
                    movedDraw->firstIndex = 0;
                    movedDraw->vertexOffset = draw.vertexOffset;
                    movedDraw->firstInstance = draw.firstInstance;
                    attachMovedDraw(wing, curMat, sgStack, movedDraw);
                };
                emit(*leftWing, leftIdx);
                emit(*rightWing, rightIdx);
            }

            if (keepIdx.empty()) return true; // remove emptied draw from parent
            auto keepArr = ArrayT::create(keepIdx.size());
            std::copy(keepIdx.begin(), keepIdx.end(), keepArr->begin());
            draw.assignIndices(keepArr);
            draw.indexCount = static_cast<std::uint32_t>(keepIdx.size());
            draw.firstIndex = 0;
            return false;
        };

        if (auto u16 = draw.indices->data.cast<vsg::ushortArray>()) return runTyped(u16);
        if (auto u32 = draw.indices->data.cast<vsg::uintArray>()) return runTyped(u32);
        return false;
    };

    std::function<bool(const vsg::ref_ptr<vsg::Node>&, const vsg::dmat4&, std::vector<const vsg::StateGroup*>&)> walk;
    walk = [&](const vsg::ref_ptr<vsg::Node>& node, const vsg::dmat4& curMat, std::vector<const vsg::StateGroup*>& sgStack) -> bool {
        if (!node) return false;
        if (auto mt = node.cast<vsg::MatrixTransform>()) {
            std::string name;
            if (mt->getValue("name", name) && isJointName(name)) return false; // never descend into mounted joints
            const vsg::dmat4 nextMat = curMat * mt->matrix;
            for (auto it = mt->children.begin(); it != mt->children.end();) {
                if (walk(*it, nextMat, sgStack)) it = mt->children.erase(it);
                else ++it;
            }
            return false;
        }
        if (auto sg = node.cast<vsg::StateGroup>()) {
            sgStack.push_back(sg.get());
            for (auto it = sg->children.begin(); it != sg->children.end();) {
                if (walk(*it, curMat, sgStack)) it = sg->children.erase(it);
                else ++it;
            }
            sgStack.pop_back();
            return false;
        }
        if (auto cn = node.cast<vsg::CullNode>()) {
            if (walk(cn->child, curMat, sgStack)) cn->child.reset();
            return !cn->child;
        }
        if (auto cg = node.cast<vsg::CullGroup>()) {
            for (auto it = cg->children.begin(); it != cg->children.end();) {
                if (walk(*it, curMat, sgStack)) it = cg->children.erase(it);
                else ++it;
            }
            return false;
        }
        if (auto grp = node.cast<vsg::Group>()) {
            for (auto it = grp->children.begin(); it != grp->children.end();) {
                if (walk(*it, curMat, sgStack)) it = grp->children.erase(it);
                else ++it;
            }
            return false;
        }
        if (auto vid = node.cast<vsg::VertexIndexDraw>()) return splitDraw(*vid, curMat, sgStack);
        return false;
    };

    std::vector<const vsg::StateGroup*> sgStack;
    for (const auto& src : collect.sections) {
        if (src.name == "left-wing" || src.name == "right-wing") continue;
        sgStack.clear();
        for (auto it = src.node->children.begin(); it != src.node->children.end();) {
            if (walk(*it, src.inModel, sgStack)) it = src.node->children.erase(it);
            else ++it;
        }
    }
}

void prepareLoadedModel(vsg::Node& model) {
    reparentOutboardWingtipIslands(model);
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
                if (joint.kind == VehicleVisuals::Joint::Afterburner) {
                    const vsg::dvec2 across = radiusAcrossX(t);
                    joint.radius = std::max(across.x, across.y);
                    joint.radiusY = across.x;
                    joint.radiusZ = across.y;
                }
                joints.push_back(joint);
                spine.insert(path_.begin(), path_.end());
                spine.insert(&t);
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

} // namespace

VehicleVisuals::VehicleVisuals(std::size_t count, const Settings& settings, vsg::ref_ptr<vsg::Options> options)
    : settings_(settings), options_(options) {
    root_ = vsg::Group::create();
    for (const auto& dir : settings.modelDirs) readStandIns(dir / "models.txt", standIns_); // the first directory wins
    if (settings.exhaust) {
        exhaust_ = std::make_unique<Exhaust>(count, options);
        exhaustOn_ = exhaust_->valid();
        flameCompiled_.assign(count * Exhaust::kPerSlot, 0);
    }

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
    default_.shape = measure(default_.normal, default_.rig, settings);
    default_.shape.valid = loaded;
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
    onMask_.assign(count, vsg::MASK_ALL);
    slotModel_.assign(count, std::string());
    sectionsGone_.assign(count, {});
    sectionOnly_.assign(count, std::string());
    pieceShapes_.assign(count, Shape{});
    slotModels_.assign(count, &default_);
    carried_.assign(count, {});
    stationsShown_.assign(count, {});
    bayOpen_.assign(count, {});
    for (std::size_t i = 0; i < count; ++i) {
        auto transform = vsg::MatrixTransform::create();
        // Shared subgraph under N transforms: one copy of the geometry on the GPU.
        auto sw = vsg::Switch::create();
        sw->addChild(true, default_.normal);
        sw->addChild(false, default_.highlighted);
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
    if (!default_.rig.joints.empty())
        for (std::size_t i = 0; i < count; ++i) assign(i, default_);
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
    if (kind == Station) return shown ? rest : rest * vsg::scale(1e-4, 1e-4, 1e-4);
    if (kind == Section || kind == BreakCap) return rest; // (whole)
    if (kind == BayDoor) return rest * vsg::rotate(gearRad * std::clamp(opening, 0.0, 1.0), vsg::dvec3(1.0, 0.0, 0.0));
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
    // "jsbsim:f16" -> f16; only characters safe in a file name.
    const auto colon = type.find(':');
    std::string name = type.substr(colon == std::string::npos ? 0 : colon + 1);
    for (char& c : name)
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || c == '.')) c = '_';
    if (name.empty()) return {};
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
        s.modelPath = key;
        if (const auto bar = key.rfind('|'); bar != std::string::npos) { // a stand-in, moved
            s.modelPath = key.substr(0, bar);
            std::string offset = key.substr(bar + 1);
            std::replace(offset.begin(), offset.end(), ',', ' ');
            std::istringstream(offset) >> s.modelOffset.x >> s.modelOffset.y >> s.modelOffset.z;
        }
        applyManifest(s);
        Model m;
        m.normal = loadModel(s, options_);
        if (m.normal) {
            prepareLoadedModel(*m.normal);
            m.highlighted = m.normal;
            m.rig = Rig::find(m.normal);
            m.shape = measure(m.normal, m.rig, s);
            m.shape.valid = true;
            if (!m.rig.joints.empty()) LOG_INFO("world") << "vehicle model: " << key << ": " << m.rig.joints.size() << " moving part(s)";
            if (compiler_ && !compiler_(m.normal)) LOG_WARN("world") << "could not compile vehicle model " << key;
            if (segRoot_) {
                m.geometry = stripState(m.normal);
                m.geometryRig = Rig::find(m.geometry);
                if (m.geometry && compiler_ && !compiler_(m.geometry))
                    LOG_WARN("world") << "could not compile the segmentation copy of " << key;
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

void VehicleVisuals::clearDestruction() {
    for (std::size_t i = 0; i < hullRetired_.size(); ++i) {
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

void VehicleVisuals::resetCarriage(std::size_t index) {
    if (index >= carried_.size()) return;
    carried_[index].clear();
    stationsShown_[index].clear();
    bayOpen_[index].clear();
    storeSwitch_[index]->children[0].node = vsg::Group::create();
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
    storeSwitch_[index]->children[0].node = group;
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
    pose = Pose{};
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
            sw->addChild(!exhaustOn_, own);
            sw->addChild(false, flame); // update() shows it while it has something to draw
            pose.transforms[j]->children = {sw};
            // made after the scene was compiled: compiled now (once; without a
            // compiler it is compiled with the scene it is part of)
            const std::size_t f = index * Exhaust::kPerSlot + k;
            if (compiler_ && f < flameCompiled_.size() && !flameCompiled_[f]) {
                if (!compiler_(flame)) LOG_WARN("world") << "could not compile an engine's exhaust";
                flameCompiled_[f] = 1;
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
            pose.flames[j] = static_cast<int>(k);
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
                if (ch->getValue("name", cname) &&
                    (cname.rfind("fsim:cover:", 0) == 0 || cname.rfind("fsim:gear:", 0) == 0 || cname.rfind("fsim:station:", 0) == 0))
                    continue;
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
    const std::size_t n = std::min(states.size(), transforms_.size());
    double clock = std::numeric_limits<double>::quiet_NaN();
    shownFlames_.clear();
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
        const vsg::dmat4 m = bodyToEcef(states[i]);
        transforms_[i]->matrix = m;
        if (i < segTransforms_.size()) segTransforms_[i]->matrix = m;
        Pose& pose = poses_[i];
        sampleWeaponControls(i,std::isfinite(finRenderClock_)?finRenderClock_:states[i].simTime);
        for (std::size_t j = 0; j < pose.transforms.size(); ++j) {
            const int flame = j < pose.flames.size() ? pose.flames[j] : -1;
            if (flame < 0 || !exhaustOn_) {
                Joint& joint = pose.joints[j];
                if (joint.kind == Joint::BreakCap) {
                    const bool showCap = !sectionOnly_[i].empty()
                                             ? (joint.section == sectionOnly_[i] || joint.section.empty())
                                             : (!sectionsGone_[i].empty() && (joint.section == "centre" || joint.section.empty()));
                    pose.transforms[j]->matrix = showCap ? joint.rest : vsg::scale(0.0, 0.0, 0.0);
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
                } else if (joint.kind == Joint::Section) {
                    // a section gone from it (or, for a piece, every section but its own): drawn at no size, and all
                    // that is mounted on it with it
                    const auto& gone = sectionsGone_[i];
                    const bool hidden = !sectionOnly_[i].empty() ? joint.section != sectionOnly_[i]
                                                                 : std::find(gone.begin(), gone.end(), joint.section) != gone.end();
                    if (hidden) {
                        pose.transforms[j]->matrix = vsg::scale(0.0, 0.0, 0.0);
                        continue;
                    }
                }
                pose.transforms[j]->matrix = joint.matrix(states[i]);
                continue;
            }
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
            const bool shows = visible(i) && !states[i].crashed &&
                               exhaust_->set(i, static_cast<std::size_t>(flame), ry, rz, states[i], logicalEngine, kind, propExt, &joint.inModel);
            // where it runs from: its node at rest in the body, the body in the world
            if (shows) shownFlames_.push_back({static_cast<std::uint32_t>(i * Exhaust::kPerSlot + static_cast<std::size_t>(flame)), m * joint.inModel});
            // (left out of the vehicles' depth pass: gas, and as costly again drawn there)
            pose.flameSwitches[j]->children[1].mask = shows ? render::Viewer::kNotInPrepass : vsg::MASK_OFF;
        }
        // B-59: manifest-placed turboshaft / turboprop / piston exhaust stacks (heat-haze shimmer via WingVapour)
        if (exhaust_ && exhaustOn_ && !pose.placedFlames.empty() && sectionOnly_[i].empty()) {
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

void VehicleVisuals::setExhaust(bool on) {
    on = on && exhaust_ && exhaust_->valid();
    if (on == exhaustOn_) return;
    exhaustOn_ = on;
    for (auto& pose : poses_)
        for (auto& sw : pose.flameSwitches)
            if (sw) {
                sw->children[0].mask = on ? vsg::MASK_OFF : vsg::MASK_ALL; // the model's own flame
                if (!on) sw->children[1].mask = vsg::MASK_OFF;
            }
}

void VehicleVisuals::applySwitch(std::size_t index) {
    auto& sw = highlight_[index];
    const bool drawn = visible(index);
    const std::size_t on = static_cast<int>(index) == selected_ ? 1 : 0;
    for (std::size_t i = 0; i < sw->children.size(); ++i) sw->children[i].mask = (drawn && i == on) ? onMask_[index] : vsg::MASK_OFF;
    if (index < storeSwitch_.size()) storeSwitch_[index]->children[0].mask = drawn ? onMask_[index] : vsg::MASK_OFF;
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
    if (previous >= 0 && static_cast<std::size_t>(previous) < highlight_.size()) applySwitch(static_cast<std::size_t>(previous));
    if (selected_ >= 0 && static_cast<std::size_t>(selected_) < highlight_.size()) applySwitch(static_cast<std::size_t>(selected_));
}

void VehicleVisuals::setVisible(std::size_t index, bool visible) {
    if(!visible && index<finAngles_.size()) finAngles_[index].clear();
    if(!visible && index<finHistory_.size()) finHistory_[index].clear();
    if (index >= visible_.size() || (visible_[index] != 0) == visible) return;
    visible_[index] = visible ? 1 : 0;
    applySwitch(index);
}

} // namespace fsim::world
