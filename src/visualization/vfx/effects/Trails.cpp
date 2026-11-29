#include "visualization/vfx/effects/Trails.h"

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

} // namespace fsim::world
