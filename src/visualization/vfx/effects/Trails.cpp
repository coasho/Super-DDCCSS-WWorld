#include "visualization/vfx/effects/Trails.h"
#include "visualization/vfx/effects/TacviewRibbon.h"

#include "visualization/scene/FlatGeometry.h"
#include "visualization/scene/Frames.h"

#include <algorithm>
#include <cmath>

namespace fsim::world {

namespace {

vsg::dvec3 unitTangent(const vsg::dvec3& prev, bool hasPrev, const vsg::dvec3& cur, const vsg::dvec3& next, bool hasNext) {
    vsg::dvec3 dPrev(0.0, 0.0, 0.0), dNext(0.0, 0.0, 0.0);
    bool okPrev = false, okNext = false;
    if (hasPrev) {
        const vsg::dvec3 v = cur - prev;
        const double len = vsg::length(v);
        if (len > 1e-4) { dPrev = v / len; okPrev = true; }
    }
    if (hasNext) {
        const vsg::dvec3 v = next - cur;
        const double len = vsg::length(v);
        if (len > 1e-4) { dNext = v / len; okNext = true; }
    }
    if (okPrev && okNext && vsg::dot(dPrev, dNext) > 0.0) {
        const vsg::dvec3 sum = dPrev + dNext;
        const double len = vsg::length(sum);
        if (len > 1e-6) return sum / len;
    }
    if (okNext) return dNext;
    if (okPrev) return dPrev;
    return vsg::dvec3(0.0, 0.0, 0.0);
}

vsg::dvec3 hermitePoint(const vsg::dvec3& p0, const vsg::dvec3& p1, const vsg::dvec3& t0, const vsg::dvec3& t1, double u) {
    const double segLen = vsg::length(p1 - p0);
    const vsg::dvec3 m0 = t0 * segLen;
    const vsg::dvec3 m1 = t1 * segLen;
    const double u2 = u * u, u3 = u2 * u;
    const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    const double h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;
    return p0 * h00 + m0 * h10 + p1 * h01 + m1 * h11;
}

} // namespace

Trails::Trails(std::size_t vehicles, std::size_t points, double sampleIntervalS, vsg::ref_ptr<const vsg::Options> options)
    : points_(std::max<std::size_t>(points, 2)), maxVertices_(points_ * 4 + 2), interval_(sampleIntervalS) {
    root_ = vsg::Switch::create();

    FlatGeometrySettings settings;
    settings.topology = VK_PRIMITIVE_TOPOLOGY_LINE_STRIP;
    settings.blending = true;
    settings.depthWrite = false; // translucent lines never occlude
    settings.cullBackFaces = false;
    auto state = createFlatStateGroup(settings, options);
    if (!state) return;

    controlScratch_.reserve(points_ + 1);
    trails_.resize(vehicles);
    for (auto& t : trails_) {
        t.vertices = vsg::vec3Array::create(static_cast<std::uint32_t>(maxVertices_), vsg::vec3(0.0f, 0.0f, 0.0f));
        t.colors = vsg::vec4Array::create(static_cast<std::uint32_t>(maxVertices_), vsg::vec4(1.0f, 1.0f, 1.0f, 0.0f));
        t.draw = createFlatDraw(t.vertices, t.colors, /*dynamic=*/true);
        t.draw->vertexCount = 0; // nothing until two samples exist
        t.transform = vsg::MatrixTransform::create();
        auto group = vsg::StateGroup::create();
        group->stateCommands = state->stateCommands; // share the pipeline binding
        group->prototypeArrayState = state->prototypeArrayState;
        group->addChild(t.draw);
        t.transform->addChild(group);
        root_->addChild(true, t.transform);
        t.ring.resize(points_);
    }
}

void Trails::setBodyOffset(std::size_t index, const vsg::dvec3& bodyOffsetM) {
    if (index < trails_.size()) trails_[index].bodyOffset = bodyOffsetM;
}

void Trails::update(Span<const sim::VehicleState> states, double simTime) {
    if (trails_.empty()) return;
    if (lastSample_ >= 0.0 && simTime < lastSample_ - 1e-6) { // simulation was reset: start over
        for (auto& t : trails_) {
            t.head = 0;
            t.count = 0;
            t.originSet = false;
            t.hasLiveHead = false;
            t.lastCommitTime = -1.0;
            t.lastCommitDir = vsg::dvec3(0.0, 0.0, 0.0);
            t.draw->vertexCount = 0;
        }
    }
    lastSample_ = simTime;

    const std::size_t n = std::min(states.size(), trails_.size());
    const double minTurnDt = std::min(interval_, 0.025);
    for (std::size_t i = 0; i < n; ++i) {
        Trail& t = trails_[i];
        if (!t.enabled) continue;
        if (states[i].diverged) {
            t.head = 0;
            t.count = 0;
            t.originSet = false;
            t.hasLiveHead = false;
            t.lastCommitTime = -1.0;
            t.lastCommitDir = vsg::dvec3(0.0, 0.0, 0.0);
            t.draw->vertexCount = 0;
            continue;
        }
        vsg::dvec3 p = positionEcef(states[i]);
        if (attachment_ != Attachment::Origin && vsg::length2(t.bodyOffset) > 0.0) p = bodyToEcef(states[i]) * t.bodyOffset;
        if (!t.originSet) {
            t.origin = p;
            t.originSet = true;
            t.transform->matrix = vsg::translate(p);
        }
        const bool hasCommitted = t.count > 0;
        const vsg::dvec3 lastPt = hasCommitted ? t.ring[(t.head + t.count - 1) % points_] : p;
        const double moved2 = hasCommitted ? vsg::length2(p - lastPt) : 1e9;
        vsg::dvec3 curDir = bodyAxisEcef(states[i], 0);
        if (hasCommitted && moved2 > 0.25) curDir = (p - lastPt) / std::sqrt(moved2);
        const double q = std::isfinite(states[i].angularRateBodyRadS[1]) ? states[i].angularRateBodyRadS[1] : 0.0;
        const double r = std::isfinite(states[i].angularRateBodyRadS[2]) ? states[i].angularRateBodyRadS[2] : 0.0;
        const double turnRate = std::hypot(q, r);
        const bool bent = vsg::length2(t.lastCommitDir) > 0.5 && vsg::dot(curDir, t.lastCommitDir) < 0.99966; // ~1.5 deg
        const double dt = t.lastCommitTime >= 0.0 ? (simTime - t.lastCommitTime) : 1e9;
        const bool commit = !hasCommitted || (moved2 > 1e-4 && (dt >= interval_ || (dt >= minTurnDt && (bent || turnRate > 0.25))));
        if (commit) {
            if (t.count == points_) {
                t.ring[t.head] = p;
                t.head = (t.head + 1) % points_;
            } else {
                t.ring[(t.head + t.count) % points_] = p;
                ++t.count;
            }
            t.lastCommitTime = simTime;
            t.lastCommitDir = curDir;
        }
        const bool headMoved = !t.hasLiveHead || vsg::length2(p - t.liveHead) > 1e-6;
        t.liveHead = p;
        t.hasLiveHead = true;
        const bool sel = static_cast<int>(i) == selected_;
        if (commit || headMoved || t.lastSelected != sel) rewrite(t, sel);
    }
}

void Trails::rewrite(Trail& t, bool selected) {
    t.lastSelected = selected;
    controlScratch_.clear();
    for (std::size_t k = 0; k < t.count; ++k) controlScratch_.push_back(t.ring[(t.head + k) % points_]);
    if (t.hasLiveHead && (controlScratch_.empty() || vsg::length2(t.liveHead - controlScratch_.back()) > 1e-4))
        controlScratch_.push_back(t.liveHead);

    const std::size_t nCtrl = controlScratch_.size();
    if (nCtrl < 2) {
        t.draw->vertexCount = 0;
        return;
    }

    const vsg::vec3 base = selected ? vsg::vec3(1.0f, 0.65f, 0.2f) : vsg::vec3(0.55f, 0.85f, 1.0f);
    const double invSpan = 1.0 / static_cast<double>(nCtrl - 1);
    std::uint32_t out = 0;
    const auto emit = [&](const vsg::dvec3& pos, double age) {
        if (out >= maxVertices_) return;
        const vsg::dvec3 rel = pos - t.origin;
        t.vertices->set(out, vsg::vec3(static_cast<float>(rel.x), static_cast<float>(rel.y), static_cast<float>(rel.z)));
        const float a = static_cast<float>(std::clamp(age, 0.0, 1.0));
        t.colors->set(out, vsg::vec4(base.x, base.y, base.z, 0.08f + 0.85f * a * a));
        ++out;
    };

    for (std::size_t k = 0; k + 1 < nCtrl; ++k) {
        const vsg::dvec3& p0 = controlScratch_[k];
        const vsg::dvec3& p1 = controlScratch_[k + 1];
        emit(p0, static_cast<double>(k) * invSpan);

        const vsg::dvec3 chord = p1 - p0;
        const double chordLen = vsg::length(chord);
        std::size_t subs = 1;
        vsg::dvec3 t0(0.0, 0.0, 0.0), t1(0.0, 0.0, 0.0);
        if (chordLen > 0.25) {
            t0 = unitTangent(k > 0 ? controlScratch_[k - 1] : p0, k > 0, p0, p1, true);
            t1 = unitTangent(p0, true, p1, k + 2 < nCtrl ? controlScratch_[k + 2] : p1, k + 2 < nCtrl);
            const vsg::dvec3 dSeg = chord / chordLen;
            const double cosMin = std::min(vsg::dot(t0, dSeg), vsg::dot(t1, dSeg));
            if (cosMin < 0.990) subs = 4;        // > ~8 deg bend
            else if (cosMin < 0.9975) subs = 3;  // > ~4 deg bend
            else if (cosMin < 0.9994) subs = 2;  // > ~2 deg bend
        }
        const std::size_t remaining = (nCtrl - 1) - k; // need at least `remaining` vertices after this segment's interior
        const std::size_t spare = out + remaining < maxVertices_ ? (maxVertices_ - out - remaining) : 0;
        const std::size_t interior = std::min(subs > 1 ? subs - 1 : 0, spare);
        for (std::size_t s = 1; s <= interior; ++s) {
            const double u = static_cast<double>(s) / static_cast<double>(interior + 1);
            emit(hermitePoint(p0, p1, t0, t1, u), (static_cast<double>(k) + u) * invSpan);
        }
    }
    emit(controlScratch_.back(), 1.0);

    t.vertices->dirty();
    t.colors->dirty();
    t.draw->vertexCount = out >= 2 ? out : 0u;
}

void Trails::setSlotVisible(std::size_t index, bool visible) noexcept {
    if (root_ && index < root_->children.size()) {
        root_->children[index].mask = visible ? vsg::MASK_ALL : vsg::MASK_OFF;
    }
}

void Trails::setEnabled(std::size_t index, bool enabled) {
    if (index >= trails_.size()) return;
    Trail& t = trails_[index];
    if (t.enabled == enabled) return;
    t.enabled = enabled;
    if (!enabled) {
        t.head = 0;
        t.count = 0;
        t.originSet = false;
        t.hasLiveHead = false;
        t.lastCommitTime = -1.0;
        t.lastCommitDir = vsg::dvec3(0.0, 0.0, 0.0);
        t.draw->vertexCount = 0;
    }
}

void Trails::clear() {
    lastSample_ = -1.0;
    for (auto& t : trails_) {
        t.head = 0;
        t.count = 0;
        t.originSet = false;
        t.hasLiveHead = false;
        t.lastCommitTime = -1.0;
        t.lastCommitDir = vsg::dvec3(0.0, 0.0, 0.0);
        if (t.draw) t.draw->vertexCount = 0;
    }
}

namespace {

vsg::vec3 lerpColor(const vsg::vec3& a, const vsg::vec3& b, float t) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f);
    return a * (1.0f - u) + b * u;
}

vsg::vec3 rampMulti(const vsg::vec3* stops, const float* keys, int count, float value) noexcept {
    if (value <= keys[0]) return stops[0];
    for (int i = 0; i + 1 < count; ++i) {
        if (value <= keys[i + 1]) {
            const float denom = std::max(1e-6f, keys[i + 1] - keys[i]);
            return lerpColor(stops[i], stops[i + 1], (value - keys[i]) / denom);
        }
    }
    return stops[count - 1];
}

void computeLocalEnu(const vsg::dvec3& posEcef, vsg::dvec3& east, vsg::dvec3& north, vsg::dvec3& up) noexcept {
    const double r = vsg::length(posEcef);
    up = r > 1.0 ? (posEcef / r) : vsg::dvec3(0.0, 0.0, 1.0);
    east = vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up);
    const double eLen = vsg::length(east);
    east = eLen > 1e-6 ? (east / eLen) : vsg::dvec3(1.0, 0.0, 0.0);
    north = vsg::cross(up, east);
}

constexpr int kGridHalfCells = 12;
constexpr int kGridLineSegs = 24;
constexpr int kGridRings = 3;
constexpr int kRingSegments = 72;
constexpr std::uint32_t kMaxGridLineVerts =
    static_cast<std::uint32_t>((kGridHalfCells * 2 + 1) * 4 * kGridLineSegs + kGridRings * kRingSegments * 2 + 16);

} // namespace

vsg::vec4 TacviewRibbon::evaluateColor(TacviewColorMode mode,
                                       TacviewSide side,
                                       float mach,
                                       float altitudeMslM,
                                       float loadFactorG,
                                       bool selected) noexcept {
    vsg::vec3 rgb(0.75f, 0.85f, 0.96f);
    switch (mode) {
    case TacviewColorMode::Faction: {
        switch (side) {
        case TacviewSide::Blue:   rgb = vsg::vec3(0.18f, 0.72f, 1.00f); break;
        case TacviewSide::Red:    rgb = vsg::vec3(1.00f, 0.28f, 0.26f); break;
        case TacviewSide::Weapon: rgb = vsg::vec3(1.00f, 0.76f, 0.16f); break;
        case TacviewSide::Neutral:
        default:                  rgb = vsg::vec3(0.70f, 0.82f, 0.94f); break;
        }
        if (selected) rgb = lerpColor(rgb, vsg::vec3(1.0f, 0.96f, 0.78f), 0.30f);
        break;
    }
    case TacviewColorMode::Mach: {
        static constexpr vsg::vec3 kStops[] = {
            {0.18f, 0.44f, 0.96f}, // M 0.3 subsonic blue
            {0.12f, 0.82f, 0.92f}, // M 0.75 high subsonic cyan
            {0.26f, 0.92f, 0.48f}, // M 1.0 transonic emerald
            {1.00f, 0.76f, 0.16f}, // M 1.5 supersonic amber
            {1.00f, 0.22f, 0.28f}, // M 2.2+ high supersonic crimson
        };
        static constexpr float kKeys[] = {0.30f, 0.75f, 1.00f, 1.50f, 2.20f};
        rgb = rampMulti(kStops, kKeys, 5, std::isfinite(mach) ? mach : 0.0f);
        break;
    }
    case TacviewColorMode::Altitude: {
        static constexpr vsg::vec3 kStops[] = {
            {0.22f, 0.86f, 0.44f}, // 0 m low altitude emerald
            {0.12f, 0.84f, 0.82f}, // 3 km teal
            {0.24f, 0.64f, 1.00f}, // 8 km sky blue
            {0.52f, 0.44f, 1.00f}, // 14 km indigo
            {0.92f, 0.36f, 0.96f}, // 20 km+ violet
        };
        static constexpr float kKeys[] = {0.0f, 3000.0f, 8000.0f, 14000.0f, 20000.0f};
        rgb = rampMulti(kStops, kKeys, 5, std::isfinite(altitudeMslM) ? altitudeMslM : 0.0f);
        break;
    }
    case TacviewColorMode::LoadG: {
        static constexpr vsg::vec3 kStops[] = {
            {0.22f, 0.78f, 0.96f}, // <= 1.5 G calm cruise cyan
            {0.34f, 0.92f, 0.44f}, // 3.0 G turning green
            {1.00f, 0.78f, 0.18f}, // 5.5 G hard pull amber
            {1.00f, 0.20f, 0.24f}, // 8.5 G+ max-G crimson
        };
        static constexpr float kKeys[] = {1.5f, 3.0f, 5.5f, 8.5f};
        const float gAbs = std::isfinite(loadFactorG) ? std::abs(loadFactorG) : 1.0f;
        rgb = rampMulti(kStops, kKeys, 4, gAbs);
        break;
    }
    }
    return vsg::vec4(rgb.x, rgb.y, rgb.z, 1.0f);
}

TacviewRibbon::TacviewRibbon(std::size_t vehicles,
                             std::size_t maxSamples,
                             double sampleIntervalS,
                             vsg::ref_ptr<const vsg::Options> options)
    : maxSamples_(std::max<std::size_t>(maxSamples, 4)),
      maxRibbonVerts_(maxSamples_ * 6 + 12),
      maxSpineVerts_(maxSamples_ + 4),
      maxCurtainVerts_(maxSamples_ * 6 + 12),
      maxDropVerts_((maxSamples_ / 2 + 16) * 2 + 16),
      interval_(std::max(0.05, sampleIntervalS)) {
    root_ = vsg::Switch::create();
    slotsGroup_ = vsg::Group::create();
    gridSwitch_ = vsg::Switch::create();

    FlatGeometrySettings triSettings;
    triSettings.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    triSettings.blending = true;
    triSettings.depthWrite = false;
    triSettings.cullBackFaces = false;
    triSettings.diffuse = vsg::vec4(1.0f, 1.0f, 1.0f, 1.0f);

    FlatGeometrySettings stripSettings = triSettings;
    stripSettings.topology = VK_PRIMITIVE_TOPOLOGY_LINE_STRIP;

    FlatGeometrySettings listSettings = triSettings;
    listSettings.topology = VK_PRIMITIVE_TOPOLOGY_LINE_LIST;

    auto triState = createFlatStateGroup(triSettings, options);
    auto stripState = createFlatStateGroup(stripSettings, options);
    auto listState = createFlatStateGroup(listSettings, options);

    auto wrapState = [](const vsg::ref_ptr<vsg::StateGroup>& proto, const vsg::ref_ptr<vsg::VertexDraw>& draw)
        -> vsg::ref_ptr<vsg::Node> {
        if (!proto) return draw;
        auto g = vsg::StateGroup::create();
        g->stateCommands = proto->stateCommands;
        g->prototypeArrayState = proto->prototypeArrayState;
        g->addChild(draw);
        return g;
    };

    // Build 3-D tactical ground reference grid + translucent dark-slate floor veil.
    gridTransform_ = vsg::MatrixTransform::create();
    gridFloorVerts_ = vsg::vec3Array::create(6u, vsg::vec3(0.0f, 0.0f, 0.0f));
    gridFloorCols_ = vsg::vec4Array::create(6u, vsg::vec4(0.03f, 0.06f, 0.10f, 0.36f));
    gridFloorDraw_ = createFlatDraw(gridFloorVerts_, gridFloorCols_, /*dynamic=*/true);
    gridFloorDraw_->vertexCount = 0;

    gridLineVerts_ = vsg::vec3Array::create(kMaxGridLineVerts, vsg::vec3(0.0f, 0.0f, 0.0f));
    gridLineCols_ = vsg::vec4Array::create(kMaxGridLineVerts, vsg::vec4(0.24f, 0.56f, 0.72f, 0.50f));
    gridLineDraw_ = createFlatDraw(gridLineVerts_, gridLineCols_, /*dynamic=*/true);
    gridLineDraw_->vertexCount = 0;

    gridTransform_->addChild(wrapState(triState, gridFloorDraw_));
    gridTransform_->addChild(wrapState(listState, gridLineDraw_));
    gridSwitch_->addChild(showGrid_, gridTransform_);

    scratch_.reserve(maxSamples_ + 2);
    slots_.resize(vehicles);
    for (auto& s : slots_) {
        s.ring.resize(maxSamples_);
        s.slotSwitch = vsg::Switch::create();
        s.transform = vsg::MatrixTransform::create();
        s.ribbonSwitch = vsg::Switch::create();
        s.curtainSwitch = vsg::Switch::create();

        s.ribbonVerts = vsg::vec3Array::create(static_cast<std::uint32_t>(maxRibbonVerts_), vsg::vec3(0.0f, 0.0f, 0.0f));
        s.ribbonCols = vsg::vec4Array::create(static_cast<std::uint32_t>(maxRibbonVerts_), vsg::vec4(1.0f, 1.0f, 1.0f, 0.0f));
        s.ribbonDraw = createFlatDraw(s.ribbonVerts, s.ribbonCols, /*dynamic=*/true);
        s.ribbonDraw->vertexCount = 0;

        s.spineVerts = vsg::vec3Array::create(static_cast<std::uint32_t>(maxSpineVerts_), vsg::vec3(0.0f, 0.0f, 0.0f));
        s.spineCols = vsg::vec4Array::create(static_cast<std::uint32_t>(maxSpineVerts_), vsg::vec4(1.0f, 1.0f, 1.0f, 0.0f));
        s.spineDraw = createFlatDraw(s.spineVerts, s.spineCols, /*dynamic=*/true);
        s.spineDraw->vertexCount = 0;

        s.curtainVerts = vsg::vec3Array::create(static_cast<std::uint32_t>(maxCurtainVerts_), vsg::vec3(0.0f, 0.0f, 0.0f));
        s.curtainCols = vsg::vec4Array::create(static_cast<std::uint32_t>(maxCurtainVerts_), vsg::vec4(1.0f, 1.0f, 1.0f, 0.0f));
        s.curtainDraw = createFlatDraw(s.curtainVerts, s.curtainCols, /*dynamic=*/true);
        s.curtainDraw->vertexCount = 0;

        s.dropVerts = vsg::vec3Array::create(static_cast<std::uint32_t>(maxDropVerts_), vsg::vec3(0.0f, 0.0f, 0.0f));
        s.dropCols = vsg::vec4Array::create(static_cast<std::uint32_t>(maxDropVerts_), vsg::vec4(1.0f, 1.0f, 1.0f, 0.0f));
        s.dropDraw = createFlatDraw(s.dropVerts, s.dropCols, /*dynamic=*/true);
        s.dropDraw->vertexCount = 0;

        s.ribbonSwitch->addChild(showRibbon_, wrapState(triState, s.ribbonDraw));
        s.ribbonSwitch->addChild(showRibbon_, wrapState(stripState, s.spineDraw));

        s.curtainSwitch->addChild(showCurtain_, wrapState(triState, s.curtainDraw));
        s.curtainSwitch->addChild(showCurtain_, wrapState(listState, s.dropDraw));

        s.transform->addChild(s.curtainSwitch);
        s.transform->addChild(s.ribbonSwitch);
        s.slotSwitch->addChild(true, s.transform);
        slotsGroup_->addChild(s.slotSwitch);
    }

    root_->addChild(visible_, gridSwitch_);
    root_->addChild(visible_, slotsGroup_);
}

void TacviewRibbon::setVisible(bool on) noexcept {
    if (visible_ == on) return;
    visible_ = on;
    if (root_) root_->setAllChildren(visible_);
    if (visible_) {
        gridDirty_ = true;
        for (auto& s : slots_) s.dirtyGeom = true;
    }
}

void TacviewRibbon::setShowRibbon(bool on) noexcept {
    if (showRibbon_ == on) return;
    showRibbon_ = on;
    for (auto& s : slots_) {
        if (s.ribbonSwitch) s.ribbonSwitch->setAllChildren(showRibbon_);
        if (showRibbon_) s.dirtyGeom = true;
    }
}

void TacviewRibbon::setShowCurtain(bool on) noexcept {
    if (showCurtain_ == on) return;
    showCurtain_ = on;
    for (auto& s : slots_) {
        if (s.curtainSwitch) s.curtainSwitch->setAllChildren(showCurtain_);
        if (showCurtain_) s.dirtyGeom = true;
    }
}

void TacviewRibbon::setShowGrid(bool on) noexcept {
    if (showGrid_ == on) return;
    showGrid_ = on;
    if (gridSwitch_) gridSwitch_->setAllChildren(showGrid_);
    if (showGrid_) gridDirty_ = true;
}

void TacviewRibbon::setColorMode(TacviewColorMode mode) noexcept {
    if (colorMode_ == mode) return;
    colorMode_ = mode;
    for (auto& s : slots_) s.dirtyGeom = true;
}

void TacviewRibbon::setHistorySeconds(double seconds) noexcept {
    const double clamped = std::clamp(std::isfinite(seconds) ? seconds : 60.0, 5.0, 240.0);
    if (std::abs(historySeconds_ - clamped) < 1e-3) return;
    historySeconds_ = clamped;
    for (auto& s : slots_) s.dirtyGeom = true;
}

void TacviewRibbon::setSlotSide(std::size_t index, TacviewSide side) noexcept {
    if (index >= slots_.size()) return;
    if (slots_[index].side != side) {
        slots_[index].side = side;
        slots_[index].dirtyGeom = true;
    }
}

void TacviewRibbon::setSlotWingspan(std::size_t index, double wingspanM) noexcept {
    if (index >= slots_.size()) return;
    const double clamped = (std::isfinite(wingspanM) && wingspanM > 0.5) ? std::clamp(wingspanM, 0.5, 90.0) : 14.0;
    if (std::abs(slots_[index].wingspanM - clamped) > 0.05) {
        slots_[index].wingspanM = clamped;
        slots_[index].dirtyGeom = true;
    }
}

void TacviewRibbon::setSlotVisible(std::size_t index, bool visible) noexcept {
    if (index >= slots_.size()) return;
    slots_[index].slotVisible = visible;
    if (slots_[index].slotSwitch) slots_[index].slotSwitch->setAllChildren(visible);
}

void TacviewRibbon::clearSlot(Slot& s) noexcept {
    s.head = 0;
    s.count = 0;
    s.hasLiveHead = false;
    s.originSet = false;
    s.lastCommitTime = -1.0;
    s.lastCommitDir = vsg::dvec3(0.0, 0.0, 0.0);
    s.lastCommitRight = vsg::dvec3(0.0, 0.0, 0.0);
    s.dirtyGeom = true;
    if (s.ribbonDraw) s.ribbonDraw->vertexCount = 0;
    if (s.spineDraw) s.spineDraw->vertexCount = 0;
    if (s.curtainDraw) s.curtainDraw->vertexCount = 0;
    if (s.dropDraw) s.dropDraw->vertexCount = 0;
}

void TacviewRibbon::setEnabled(std::size_t index, bool enabled) {
    if (index >= slots_.size()) return;
    Slot& s = slots_[index];
    if (s.enabled == enabled) return;
    s.enabled = enabled;
    if (!enabled) clearSlot(s);
}

void TacviewRibbon::clear() {
    lastSampleTime_ = -1.0;
    gridDirty_ = true;
    for (auto& s : slots_) clearSlot(s);
    if (gridFloorDraw_) gridFloorDraw_->vertexCount = 0;
    if (gridLineDraw_) gridLineDraw_->vertexCount = 0;
}

void TacviewRibbon::update(Span<const sim::VehicleState> states,
                           double simTime,
                           const vsg::dvec3& eyeEcef,
                           const vsg::dvec3& focusEcef,
                           double groundDatumM,
                           const vsg::EllipsoidModel* ellipsoid) {
    if (slots_.empty()) return;
    if (lastSampleTime_ >= 0.0 && simTime < lastSampleTime_ - 1e-6) {
        for (auto& s : slots_) clearSlot(s);
    }
    lastSampleTime_ = simTime;

    const std::size_t n = std::min(states.size(), slots_.size());
    const double minTurnDt = std::min(interval_, 0.04);
    const bool selChanged = (selected_ != lastSelected_);
    lastSelected_ = selected_;

    for (std::size_t i = 0; i < n; ++i) {
        Slot& s = slots_[i];
        if (!s.enabled) continue;
        const auto& st = states[i];
        const vsg::dvec3 p = positionEcef(st);
        const double pLen2 = vsg::length2(p);
        if (st.diverged || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || pLen2 < 1e10) {
            clearSlot(s);
            continue;
        }
        if (!s.originSet) {
            s.origin = p;
            s.originSet = true;
            if (s.transform) s.transform->matrix = vsg::translate(p);
        }

        const vsg::dvec3 upHat = p / std::sqrt(pLen2);
        vsg::dvec3 rightHat = bodyAxisEcef(st, 1);
        const double rLen = vsg::length(rightHat);
        if (rLen > 1e-4 && std::isfinite(rLen)) {
            rightHat /= rLen;
        } else {
            vsg::dvec3 e, no, u;
            computeLocalEnu(p, e, no, u);
            rightHat = e;
        }

        // Compute ground projection directly beneath the aircraft along the local vertical.
        double dropM = 0.0;
        if (std::isfinite(st.altitudeAglM) && st.altitudeAglM >= 0.0) {
            dropM = st.altitudeAglM;
        } else if (std::isfinite(st.altitudeMslM)) {
            dropM = std::max(0.0, st.altitudeMslM - groundDatumM);
        }
        const vsg::dvec3 groundEcef = p - upHat * std::min(dropM, 120000.0);

        Sample cur{};
        cur.posEcef = p;
        cur.rightEcef = rightHat;
        cur.groundEcef = groundEcef;
        cur.simTime = simTime;
        cur.mach = std::isfinite(st.mach) ? static_cast<float>(st.mach) : 0.0f;
        cur.altitudeMslM = std::isfinite(st.altitudeMslM) ? static_cast<float>(st.altitudeMslM) : 0.0f;
        cur.loadFactorG = std::isfinite(st.loadFactor) ? static_cast<float>(st.loadFactor) : 1.0f;

        const bool hasCommitted = s.count > 0;
        const vsg::dvec3 lastPt = hasCommitted ? s.ring[(s.head + s.count - 1) % maxSamples_].posEcef : p;
        const double moved2 = hasCommitted ? vsg::length2(p - lastPt) : 1e9;
        vsg::dvec3 curDir = bodyAxisEcef(st, 0);
        if (hasCommitted && moved2 > 0.25) curDir = (p - lastPt) / std::sqrt(moved2);
        const double pRate = std::isfinite(st.angularRateBodyRadS[0]) ? std::abs(st.angularRateBodyRadS[0]) : 0.0;
        const double qRate = std::isfinite(st.angularRateBodyRadS[1]) ? std::abs(st.angularRateBodyRadS[1]) : 0.0;
        const double rRate = std::isfinite(st.angularRateBodyRadS[2]) ? std::abs(st.angularRateBodyRadS[2]) : 0.0;
        const double rotRate = pRate + std::hypot(qRate, rRate);
        const bool dirBent = vsg::length2(s.lastCommitDir) > 0.5 && vsg::dot(curDir, s.lastCommitDir) < 0.9990;
        const bool rollBent = vsg::length2(s.lastCommitRight) > 0.5 && vsg::dot(rightHat, s.lastCommitRight) < 0.9962; // ~5 deg roll
        const double dt = s.lastCommitTime >= 0.0 ? (simTime - s.lastCommitTime) : 1e9;

        const bool commit = !hasCommitted ||
            (moved2 > 1e-4 && (dt >= interval_ || (dt >= minTurnDt && (dirBent || rollBent || rotRate > 0.22))));
        if (commit) {
            if (s.count == maxSamples_) {
                s.ring[s.head] = cur;
                s.head = (s.head + 1) % maxSamples_;
            } else {
                s.ring[(s.head + s.count) % maxSamples_] = cur;
                ++s.count;
            }
            s.lastCommitTime = simTime;
            s.lastCommitDir = curDir;
            s.lastCommitRight = rightHat;
            s.dirtyGeom = true;
        }
        const bool headMoved = !s.hasLiveHead || vsg::length2(p - s.liveHead.posEcef) > 1e-4;
        s.liveHead = cur;
        s.hasLiveHead = true;
        const double curEyeDist = (vsg::length2(eyeEcef) > 1e10) ? vsg::length(p - eyeEcef) : 1500.0;
        const bool eyeDistChanged = (s.lastEyeDist < 0.0) ||
            std::abs(curEyeDist - s.lastEyeDist) > std::max(45.0, s.lastEyeDist * 0.12);
        if (headMoved || selChanged || eyeDistChanged) s.dirtyGeom = true;

        if (visible_ && s.slotVisible && s.dirtyGeom) {
            s.lastEyeDist = curEyeDist;
            rewriteSlot(s, simTime, eyeEcef, static_cast<int>(i) == selected_);
            s.dirtyGeom = false;
        }
    }

    if (visible_ && showGrid_) {
        rebuildGrid(eyeEcef, focusEcef, groundDatumM, ellipsoid);
    }
}

void TacviewRibbon::rewriteSlot(Slot& s, double simTime, const vsg::dvec3& eyeEcef, bool selected) {
    scratch_.clear();
    const double cutoffTime = simTime - historySeconds_;
    for (std::size_t k = 0; k < s.count; ++k) {
        const Sample& pt = s.ring[(s.head + k) % maxSamples_];
        if (pt.simTime >= cutoffTime) scratch_.push_back(pt);
    }
    if (s.hasLiveHead && (scratch_.empty() || vsg::length2(s.liveHead.posEcef - scratch_.back().posEcef) > 1e-4)) {
        scratch_.push_back(s.liveHead);
    }

    const std::size_t m = scratch_.size();
    if (m < 2) {
        s.ribbonDraw->vertexCount = 0;
        s.spineDraw->vertexCount = 0;
        s.curtainDraw->vertexCount = 0;
        s.dropDraw->vertexCount = 0;
        return;
    }

    const bool isWeapon = (s.side == TacviewSide::Weapon);
    const double baseHalfSpan = isWeapon ? 2.2 : std::clamp(s.wingspanM * 0.5, 4.5, 42.0);
    const double eyeDist = (vsg::length2(eyeEcef) > 1e10) ? vsg::length(scratch_.back().posEcef - eyeEcef) : 1500.0;
    const double bvrBoost = std::clamp(std::max(0.0, eyeDist - 450.0) * (isWeapon ? 0.0008 : 0.0016),
                                       0.0, isWeapon ? 24.0 : 84.0);
    const double halfSpan = baseHalfSpan + bvrBoost;

    std::uint32_t rOut = 0;
    std::uint32_t sOut = 0;
    std::uint32_t cOut = 0;
    std::uint32_t dOut = 0;

    auto toLocal = [&](const vsg::dvec3& ecef) -> vsg::vec3 {
        const vsg::dvec3 rel = ecef - s.origin;
        return vsg::vec3(static_cast<float>(rel.x), static_cast<float>(rel.y), static_cast<float>(rel.z));
    };

    const double spanTime = std::max(1e-3, scratch_.back().simTime - scratch_.front().simTime);
    const double dropStepS = std::clamp(historySeconds_ / 28.0, 1.5, 5.0);
    double lastDropT = -1e9;

    for (std::size_t k = 0; k < m; ++k) {
        const Sample& pt = scratch_[k];
        const float age = static_cast<float>(std::clamp((pt.simTime - scratch_.front().simTime) / spanTime, 0.0, 1.0));
        const float fade = 0.14f + 0.86f * age * age;
        const vsg::vec4 baseCol = evaluateColor(colorMode_, s.side, pt.mach, pt.altitudeMslM, pt.loadFactorG, selected);

        // Spine centerline vertex
        if (showRibbon_ && sOut < maxSpineVerts_) {
            s.spineVerts->set(sOut, toLocal(pt.posEcef));
            const float spineAlpha = std::min(1.0f, (selected ? 0.96f : (isWeapon ? 0.70f : 0.86f)) * fade);
            s.spineCols->set(sOut, vsg::vec4(std::min(1.0f, baseCol.r + 0.18f),
                                             std::min(1.0f, baseCol.g + 0.18f),
                                             std::min(1.0f, baseCol.b + 0.18f),
                                             spineAlpha));
            ++sOut;
        }

        // Segment quads (ribbon + vertical curtain)
        if (k + 1 < m) {
            const Sample& nxt = scratch_[k + 1];
            const float ageNext = static_cast<float>(std::clamp((nxt.simTime - scratch_.front().simTime) / spanTime, 0.0, 1.0));
            const float fadeNext = 0.14f + 0.86f * ageNext * ageNext;
            const vsg::vec4 nxtCol = evaluateColor(colorMode_, s.side, nxt.mach, nxt.altitudeMslM, nxt.loadFactorG, selected);

            if (showRibbon_ && rOut + 6 <= maxRibbonVerts_) {
                const vsg::vec3 l0 = toLocal(pt.posEcef - pt.rightEcef * halfSpan);
                const vsg::vec3 r0 = toLocal(pt.posEcef + pt.rightEcef * halfSpan);
                const vsg::vec3 l1 = toLocal(nxt.posEcef - nxt.rightEcef * halfSpan);
                const vsg::vec3 r1 = toLocal(nxt.posEcef + nxt.rightEcef * halfSpan);

                const float ribBase = selected ? 0.40f : (isWeapon ? 0.19f : 0.29f);
                const float a0 = ribBase * fade;
                const float a1 = ribBase * fadeNext;
                const vsg::vec4 c0(baseCol.r, baseCol.g, baseCol.b, a0);
                const vsg::vec4 c1(nxtCol.r, nxtCol.g, nxtCol.b, a1);

                s.ribbonVerts->set(rOut + 0, l0); s.ribbonCols->set(rOut + 0, c0);
                s.ribbonVerts->set(rOut + 1, r0); s.ribbonCols->set(rOut + 1, c0);
                s.ribbonVerts->set(rOut + 2, r1); s.ribbonCols->set(rOut + 2, c1);
                s.ribbonVerts->set(rOut + 3, l0); s.ribbonCols->set(rOut + 3, c0);
                s.ribbonVerts->set(rOut + 4, r1); s.ribbonCols->set(rOut + 4, c1);
                s.ribbonVerts->set(rOut + 5, l1); s.ribbonCols->set(rOut + 5, c1);
                rOut += 6;
            }

            if (showCurtain_ && cOut + 6 <= maxCurtainVerts_) {
                const vsg::vec3 t0 = toLocal(pt.posEcef);
                const vsg::vec3 b0 = toLocal(pt.groundEcef);
                const vsg::vec3 t1 = toLocal(nxt.posEcef);
                const vsg::vec3 b1 = toLocal(nxt.groundEcef);

                const float curtTop = selected ? 0.15f : (isWeapon ? 0.07f : 0.12f);
                const float curtBot = isWeapon ? 0.008f : 0.018f;
                const vsg::vec4 ct0(baseCol.r, baseCol.g, baseCol.b, curtTop * fade);
                const vsg::vec4 cb0(baseCol.r, baseCol.g, baseCol.b, curtBot * fade);
                const vsg::vec4 ct1(nxtCol.r, nxtCol.g, nxtCol.b, curtTop * fadeNext);
                const vsg::vec4 cb1(nxtCol.r, nxtCol.g, nxtCol.b, curtBot * fadeNext);

                s.curtainVerts->set(cOut + 0, t0); s.curtainCols->set(cOut + 0, ct0);
                s.curtainVerts->set(cOut + 1, b0); s.curtainCols->set(cOut + 1, cb0);
                s.curtainVerts->set(cOut + 2, b1); s.curtainCols->set(cOut + 2, cb1);
                s.curtainVerts->set(cOut + 3, t0); s.curtainCols->set(cOut + 3, ct0);
                s.curtainVerts->set(cOut + 4, b1); s.curtainCols->set(cOut + 4, cb1);
                s.curtainVerts->set(cOut + 5, t1); s.curtainCols->set(cOut + 5, ct1);
                cOut += 6;
            }
        }

        // Periodic vertical drop-lines + live head vertical post & ground cross marker
        const bool isLast = (k + 1 == m);
        if (showCurtain_ && (isLast || (pt.simTime - lastDropT >= dropStepS))) {
            lastDropT = pt.simTime;
            if (dOut + 2 <= maxDropVerts_) {
                const float topA = isLast ? (selected ? 0.88f : (isWeapon ? 0.54f : 0.70f)) : ((isWeapon ? 0.18f : 0.30f) * fade);
                const float botA = isLast ? (isWeapon ? 0.34f : 0.50f) : ((isWeapon ? 0.06f : 0.12f) * fade);
                s.dropVerts->set(dOut + 0, toLocal(pt.posEcef));
                s.dropCols->set(dOut + 0, vsg::vec4(baseCol.r, baseCol.g, baseCol.b, topA));
                s.dropVerts->set(dOut + 1, toLocal(pt.groundEcef));
                s.dropCols->set(dOut + 1, vsg::vec4(baseCol.r, baseCol.g, baseCol.b, botA));
                dOut += 2;
            }
            if (isLast && dOut + 4 <= maxDropVerts_) {
                // Ground footprint cross reticle directly under the live aircraft
                vsg::dvec3 e, no, u;
                computeLocalEnu(pt.groundEcef, e, no, u);
                const double crossR = std::clamp(halfSpan * 1.4, 20.0, 260.0);
                const vsg::vec4 footCol(baseCol.r, baseCol.g, baseCol.b, selected ? 0.92f : 0.72f);
                s.dropVerts->set(dOut + 0, toLocal(pt.groundEcef - e * crossR)); s.dropCols->set(dOut + 0, footCol);
                s.dropVerts->set(dOut + 1, toLocal(pt.groundEcef + e * crossR)); s.dropCols->set(dOut + 1, footCol);
                s.dropVerts->set(dOut + 2, toLocal(pt.groundEcef - no * crossR)); s.dropCols->set(dOut + 2, footCol);
                s.dropVerts->set(dOut + 3, toLocal(pt.groundEcef + no * crossR)); s.dropCols->set(dOut + 3, footCol);
                dOut += 4;
            }
        }
    }

    s.ribbonVerts->dirty();
    s.ribbonCols->dirty();
    s.ribbonDraw->vertexCount = rOut;

    s.spineVerts->dirty();
    s.spineCols->dirty();
    s.spineDraw->vertexCount = sOut >= 2 ? sOut : 0u;

    s.curtainVerts->dirty();
    s.curtainCols->dirty();
    s.curtainDraw->vertexCount = cOut;

    s.dropVerts->dirty();
    s.dropCols->dirty();
    s.dropDraw->vertexCount = dOut;
}

void TacviewRibbon::rebuildGrid(const vsg::dvec3& eyeEcef,
                                const vsg::dvec3& focusEcef,
                                double groundDatumM,
                                const vsg::EllipsoidModel* ellipsoid) {
    const vsg::dvec3 refPos = (vsg::length2(focusEcef) > 1e10) ? focusEcef : eyeEcef;
    if (vsg::length2(refPos) < 1e10) return;

    const double camDist = (vsg::length2(eyeEcef) > 1e10) ? vsg::length(eyeEcef - refPos) : 15000.0;
    double spacingM = camDist < 8000.0   ? 1000.0
                    : camDist < 28000.0  ? 5000.0
                    : camDist < 90000.0  ? 10000.0
                    : camDist < 220000.0 ? 25000.0
                                         : 50000.0;
    // ±15% hysteresis around tier boundaries prevents grid chatter during gentle mouse-wheel zooming.
    if (!gridDirty_ && activeGridSpacingM_ > 0.0 && std::abs(spacingM - activeGridSpacingM_) >= 1.0) {
        const bool keepCurrent =
            (activeGridSpacingM_ == 1000.0  && camDist < 9200.0) ||
            (activeGridSpacingM_ == 5000.0  && camDist >= 6800.0   && camDist < 32200.0) ||
            (activeGridSpacingM_ == 10000.0 && camDist >= 23800.0  && camDist < 103500.0) ||
            (activeGridSpacingM_ == 25000.0 && camDist >= 76500.0  && camDist < 253000.0) ||
            (activeGridSpacingM_ == 50000.0 && camDist >= 187000.0);
        if (keepCurrent) spacingM = activeGridSpacingM_;
    }

    vsg::dvec3 anchorEcef = refPos;
    if (ellipsoid) {
        const vsg::dvec3 lla = ellipsoid->convertECEFToLatLongAltitude(refPos);
        const double degStepLat = spacingM / 111320.0;
        const double cosLat = std::max(0.15, std::cos(vsg::radians(lla.x)));
        const double degStepLon = spacingM / (111320.0 * cosLat);
        const double snapLat = std::round(lla.x / degStepLat) * degStepLat;
        const double snapLon = std::round(lla.y / degStepLon) * degStepLon;
        anchorEcef = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(snapLat, snapLon, groundDatumM + 0.40));
    } else {
        const vsg::dvec3 u = vsg::normalize(refPos);
        anchorEcef = u * (6378137.0 + groundDatumM + 0.40);
    }

    if (!gridDirty_ && std::abs(spacingM - activeGridSpacingM_) < 1.0 &&
        vsg::length(anchorEcef - lastGridAnchor_) < spacingM * 0.25) {
        return;
    }

    gridDirty_ = false;
    activeGridSpacingM_ = spacingM;
    lastGridAnchor_ = anchorEcef;
    gridTransform_->matrix = vsg::translate(anchorEcef);

    vsg::dvec3 east, north, up;
    computeLocalEnu(anchorEcef, east, north, up);

    const double halfExtent = spacingM * static_cast<double>(kGridHalfCells);
    double maxReliefM = 0.0;
    auto localPt = [&](double eM, double nM, double uM, bool drapeTerrain) -> vsg::vec3 {
        // Account subtly for Earth curvature and drape cleanly above mountain terrain ridges.
        const double horiz2 = eM * eM + nM * nM;
        const double drop = horiz2 / (2.0 * 6378137.0);
        double liftU = uM;
        if (drapeTerrain && groundQuery_ && ellipsoid) {
            const vsg::dvec3 probeEcef = anchorEcef + east * eM + north * nM - up * drop;
            const vsg::dvec3 probeLla = ellipsoid->convertECEFToLatLongAltitude(probeEcef);
            if (const auto h = groundQuery_(vsg::radians(probeLla.x), vsg::radians(probeLla.y)); h && std::isfinite(*h)) {
                const double relH = *h - groundDatumM;
                maxReliefM = std::max(maxReliefM, std::abs(relH));
                const double clearM = (*h > 2.0) ? std::max(uM, 18.0) : uM;
                liftU = std::max(liftU, relH + clearM);
            }
        }
        const vsg::dvec3 d = east * eM + north * nM + up * (liftU - drop);
        return vsg::vec3(static_cast<float>(d.x), static_cast<float>(d.y), static_cast<float>(d.z));
    };

    std::uint32_t out = 0;
    const vsg::vec4 minorCol(0.22f, 0.56f, 0.74f, 0.30f);
    const vsg::vec4 majorCol(0.36f, 0.78f, 0.94f, 0.56f);
    const vsg::vec4 axisCol(0.50f, 0.90f, 1.00f, 0.76f);

    const int segsPerLine = (groundQuery_ && ellipsoid) ? kGridLineSegs : 1;
    const double lineStep = (2.0 * halfExtent) / static_cast<double>(segsPerLine);
    for (int idx = -kGridHalfCells; idx <= kGridHalfCells; ++idx) {
        const double off = static_cast<double>(idx) * spacingM;
        const vsg::vec4 col = (idx == 0) ? axisCol : ((idx % 4 == 0) ? majorCol : minorCol);
        vsg::vec3 prevH = localPt(-halfExtent, off, 0.5, true);
        vsg::vec3 prevV = localPt(off, -halfExtent, 0.5, true);
        for (int seg = 0; seg < segsPerLine; ++seg) {
            const double t1 = -halfExtent + static_cast<double>(seg + 1) * lineStep;
            const vsg::vec3 curH = localPt(t1, off, 0.5, true);
            const vsg::vec3 curV = localPt(off, t1, 0.5, true);
            if (out + 4 <= kMaxGridLineVerts) {
                gridLineVerts_->set(out + 0, prevH); gridLineCols_->set(out + 0, col);
                gridLineVerts_->set(out + 1, curH);  gridLineCols_->set(out + 1, col);
                gridLineVerts_->set(out + 2, prevV); gridLineCols_->set(out + 2, col);
                gridLineVerts_->set(out + 3, curV);  gridLineCols_->set(out + 3, col);
                out += 4;
            }
            prevH = curH;
            prevV = curV;
        }
    }

    // Concentric tactical range rings (1x, 2x, 4x grid spacing) for instant BVR geometry reading.
    static constexpr double kRingMult[kGridRings] = {1.0, 2.0, 4.0};
    constexpr double kTwoPi = 6.28318530717958647692;
    const vsg::vec4 ringCol(0.36f, 0.86f, 0.96f, 0.50f);
    for (int ri = 0; ri < kGridRings; ++ri) {
        const double rad = spacingM * kRingMult[ri];
        const vsg::vec3 firstPt = localPt(rad, 0.0, 1.0, true);
        vsg::vec3 prevPt = firstPt;
        for (int seg = 0; seg < kRingSegments && out + 2 <= kMaxGridLineVerts; ++seg) {
            const vsg::vec3 curPt = (seg + 1 == kRingSegments)
                ? firstPt
                : localPt(rad * std::cos(kTwoPi * static_cast<double>(seg + 1) / static_cast<double>(kRingSegments)),
                          rad * std::sin(kTwoPi * static_cast<double>(seg + 1) / static_cast<double>(kRingSegments)),
                          1.0, true);
            gridLineVerts_->set(out + 0, prevPt);
            gridLineCols_->set(out + 0, ringCol);
            gridLineVerts_->set(out + 1, curPt);
            gridLineCols_->set(out + 1, ringCol);
            out += 2;
            prevPt = curPt;
        }
    }

    gridLineVerts_->dirty();
    gridLineCols_->dirty();
    gridLineDraw_->vertexCount = out;

    // Subtle dark tactical floor veil over flat ocean/plains only (skip over mountain relief so it never slices ridges).
    if (maxReliefM <= 40.0) {
        const vsg::vec4 floorCol(0.03f, 0.06f, 0.11f, 0.24f);
        const vsg::vec3 f0 = localPt(-halfExtent, -halfExtent, -0.35, false);
        const vsg::vec3 f1 = localPt( halfExtent, -halfExtent, -0.35, false);
        const vsg::vec3 f2 = localPt( halfExtent,  halfExtent, -0.35, false);
        const vsg::vec3 f3 = localPt(-halfExtent,  halfExtent, -0.35, false);
        gridFloorVerts_->set(0, f0); gridFloorCols_->set(0, floorCol);
        gridFloorVerts_->set(1, f1); gridFloorCols_->set(1, floorCol);
        gridFloorVerts_->set(2, f2); gridFloorCols_->set(2, floorCol);
        gridFloorVerts_->set(3, f0); gridFloorCols_->set(3, floorCol);
        gridFloorVerts_->set(4, f2); gridFloorCols_->set(4, floorCol);
        gridFloorVerts_->set(5, f3); gridFloorCols_->set(5, floorCol);
        gridFloorVerts_->dirty();
        gridFloorCols_->dirty();
        gridFloorDraw_->vertexCount = 6u;
    } else {
        gridFloorDraw_->vertexCount = 0u;
    }
}

std::size_t TacviewRibbon::sampleCount(std::size_t index) const noexcept {
    return index < slots_.size() ? slots_[index].count : 0u;
}
std::uint32_t TacviewRibbon::ribbonVertexCount(std::size_t index) const noexcept {
    return index < slots_.size() && slots_[index].ribbonDraw ? slots_[index].ribbonDraw->vertexCount : 0u;
}
std::uint32_t TacviewRibbon::spineVertexCount(std::size_t index) const noexcept {
    return index < slots_.size() && slots_[index].spineDraw ? slots_[index].spineDraw->vertexCount : 0u;
}
std::uint32_t TacviewRibbon::curtainVertexCount(std::size_t index) const noexcept {
    return index < slots_.size() && slots_[index].curtainDraw ? slots_[index].curtainDraw->vertexCount : 0u;
}
std::uint32_t TacviewRibbon::dropLineVertexCount(std::size_t index) const noexcept {
    return index < slots_.size() && slots_[index].dropDraw ? slots_[index].dropDraw->vertexCount : 0u;
}
std::uint32_t TacviewRibbon::gridLineVertexCount() const noexcept {
    return gridLineDraw_ ? gridLineDraw_->vertexCount : 0u;
}
vsg::ref_ptr<const vsg::vec3Array> TacviewRibbon::ribbonVertices(std::size_t index) const noexcept {
    if (index < slots_.size()) return slots_[index].ribbonVerts;
    return {};
}
vsg::ref_ptr<const vsg::vec4Array> TacviewRibbon::ribbonColors(std::size_t index) const noexcept {
    if (index < slots_.size()) return slots_[index].ribbonCols;
    return {};
}
vsg::ref_ptr<const vsg::vec3Array> TacviewRibbon::dropLineVertices(std::size_t index) const noexcept {
    if (index < slots_.size()) return slots_[index].dropVerts;
    return {};
}
vsg::dvec3 TacviewRibbon::origin(std::size_t index) const noexcept {
    return index < slots_.size() ? slots_[index].origin : vsg::dvec3(0.0, 0.0, 0.0);
}

} // namespace fsim::world
